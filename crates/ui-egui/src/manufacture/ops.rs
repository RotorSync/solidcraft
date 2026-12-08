//! `manufacture` — ops.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Op {
    Face,
    #[default]
    Pocket,
    Adaptive,
    Contour,
    /// A hand-drawn path: the cutter follows a line, an arc or a sketch's curves instead of the
    /// boundary of an area. This is the operation a slot's centreline, a scribed line or a
    /// drawing of a path is cut with — there is no region to give it, only a line.
    Trace,
    /// A drill: the face's own holes, or the plate holes picked on the table.
    Drill,
    /// Lettering at a stated groove width: the depth follows from the width and the bit's point.
    Engrave,
    /// Lettering at the depth the region's own width asks for: a V-bit cutting to a point.
    VCarve,
    /// A deburr: the rims the cuts ahead of it leave standing, broken by the bit's own flank.
    ///
    /// It cuts no area and follows no path the operator drew: its geometry is read off the stock
    /// the operations before it leave (`cam.edges`), which is why its form asks for the **break**
    /// and the **rims**, never a depth — the depth follows from the bit's point angle.
    Deburr,
    /// **The material a reference cutter could not reach.** Its region is derived as well, from
    /// the stock the row ahead left and the reach of that row's cutter — so the form asks for the
    /// **threshold**, where the leftover is read from and **which cutter's reach** defines it, and
    /// never a region or a depth: the floor is the one the row it finishes cut to.
    Rest,
    /// **A constant-Z pass over the part's own surface**, level by level: the section of the height
    /// map at each Z, offset by the cutter's radius. This is the pass that finishes a steep wall,
    /// where the stepdown — the level spacing — is the error and the cusp is not.
    Waterline,
    /// **A raster across the part's own surface**, the cutter's tip riding the height map row by
    /// row. This is the pass for shallow ground, where the cusp the stepover leaves is the error
    /// and the stepdown is not.
    Parallel,
    /// **A pass through the corners a stepover cannot take out**: it walks the band where the tip
    /// would have to stand above the surface for the cutter's flanks to clear the material beside
    /// it. This is the last pass, run behind a raster or a waterline.
    Pencil,
    /// **Level-set roughing**: the same height map the finishing passes follow, cut in terraces
    /// instead of walked. Each level is cleared at a constant radial engagement, the levels step
    /// down by the operation's stepdown, and the allowance it leaves is what a finishing pass
    /// takes off afterwards. It is the coarse pass that makes a surface finish affordable.
    Rough3D,
}

impl Op {
    /// The kinds the chooser offers: the ones this form can actually complete. Both cone
    /// operations are here because each one's form asks for the number it states — an engrave's
    /// groove width, a V-carve's region — rather than leaving a chip that would refuse every press.
    /// The three surface passes are here for the same reason: each states its own tolerance (the
    /// cell), and the planner plans them off the part's own surface. **Rough 3D** belongs to that
    /// family and is offered for the same reason — it reads the same cell, and its two numbers (the
    /// terrace height and the radial engagement) are the ones its own planner judges.
    pub(super) const ALL: [Op; 14] = [
        Op::Face,
        Op::Pocket,
        Op::Adaptive,
        Op::Contour,
        Op::Trace,
        Op::Drill,
        Op::Engrave,
        Op::VCarve,
        Op::Deburr,
        Op::Rest,
        Op::Waterline,
        Op::Parallel,
        Op::Pencil,
        Op::Rough3D,
    ];

    /// Every kind the panel has a name for. It is the chooser today; it is kept a separate list
    /// because a row of a kind the form cannot offer still has to name itself.
    const KINDS: [Op; 14] = Op::ALL;

    pub(super) fn id(self) -> &'static str {
        match self {
            Op::Face => "face",
            Op::Pocket => "pocket",
            Op::Adaptive => "adaptive",
            Op::Contour => "contour",
            Op::Trace => "trace",
            Op::Drill => "drill",
            Op::Engrave => "engrave",
            Op::VCarve => "vcarve",
            Op::Deburr => "deburr",
            Op::Rest => "rest",
            Op::Waterline => "waterline",
            Op::Parallel => "parallel",
            Op::Pencil => "pencil",
            Op::Rough3D => "rough3d",
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Op::Face => "ui.manufacture_op_face",
            Op::Pocket => "ui.manufacture_op_pocket",
            Op::Adaptive => "ui.manufacture_op_adaptive",
            Op::Contour => "ui.manufacture_op_contour",
            Op::Trace => "ui.manufacture_op_trace",
            Op::Drill => "ui.manufacture_op_drill",
            Op::Engrave => "ui.manufacture_op_engrave",
            Op::VCarve => "ui.manufacture_op_vcarve",
            Op::Deburr => "ui.manufacture_op_deburr",
            Op::Rest => "ui.manufacture_op_rest",
            // The engine's word for the raster is `parallel`; the chip says **Raster**, which is
            // what an operator calls the pass and what the form's own blurb explains.
            Op::Waterline => "ui.manufacture_op_waterline",
            Op::Parallel => "ui.manufacture_op_raster",
            Op::Pencil => "ui.manufacture_op_pencil",
            // The engine's word, and the operator's: the pass roughs in three dimensions, so the
            // chip says what it is rather than borrowing a planar pass's name.
            Op::Rough3D => "ui.manufacture_op_rough3d",
        }
    }

    /// The label of an operation kind as `cam.job` reports it, or `None` for a kind this panel has
    /// no form for.
    ///
    /// A row prints the engine's own word for a kind it has no form for (`bore`) rather than
    /// another operation's label: a trace used to read `Contour · slot`, and an operation named
    /// as something it is not is worse than one named in a word the panel does not translate.
    pub(super) fn label_of(kind: &str) -> Option<&'static str> {
        Self::KINDS.iter().find(|op| op.id() == kind).map(|op| op.label())
    }

    /// Whether the operation cuts to a depth rather than skimming the top.
    ///
    /// An engrave's depth follows from the groove width it is given, and a v-carve's from the
    /// region it cuts, so a depth row for either would be a second control for one number —
    /// two fields that can disagree is what `wants_depth` exists to prevent. A **deburr** is the
    /// third: the engine refuses a `depth` on one **by name** ("it takes the edge break it is
    /// asked for (`width`) and derives its depth from the cutter"), because at a given point angle
    /// the break and the depth are one number with two spellings. A **rest** pass is the fourth:
    /// its floor is the one the row it finishes cut to, and a depth of its own would be a second
    /// answer to where it stops.
    pub(super) fn wants_depth(self) -> bool {
        !matches!(self, Op::Face | Op::Engrave | Op::VCarve | Op::Deburr | Op::Rest)
    }

    /// Whether the operation follows a path rather than cutting a region: the form asks where the
    /// line is, not where on the face to cut.
    pub(super) fn follows_path(self) -> bool {
        self == Op::Trace
    }

    /// Whether the operation cuts with the bit's **point**: the two cone operations, whose depth is
    /// derived — an engrave's from the groove width it states, a V-carve's from the width of the
    /// region it fills — rather than commanded as a `depth`.
    pub(super) fn cuts_cone(self) -> bool {
        matches!(self, Op::Engrave | Op::VCarve)
    }

    /// Whether the operation is planned on **the part's own surface** rather than in a plane: the
    /// three finishing passes (`cam-core`'s `waterline`, `parallel` and `pencil`) and the level-set
    /// roughing pass that clears the ground in front of them. Those are the kinds that read a cell,
    /// the kinds whose region is the whole surface, and the kinds whose card prints the pass's
    /// tolerance sentence instead of an area.
    ///
    /// `rough3d` is the fourth for a reason the others do not share: it is a **roughing** pass, and
    /// it is the one that leaves an allowance which a finishing pass takes off afterwards. It reads
    /// the same map at the same cell — the engine builds the map once for whichever of these four
    /// the row names — so a rough and the finish behind it follow one surface, not two.
    pub(super) fn follows_surface(self) -> bool {
        matches!(self, Op::Waterline | Op::Parallel | Op::Pencil | Op::Rough3D)
    }
}

/// **A deburr's bevel, measured.** What a deburr card's *Check the edges* press found: the check's
/// own sentences about the rims this pass broke.
///
/// The check is `cam.verify` — the same one the post runs in front of the file — and it simulates
/// the whole program, so it is asked for on a press rather than every frame. What comes back is
/// what the pass really left: the bevel it measured on the simulated stock (the sentence `said`),
/// and, when the bit's flank ran out before the break did, one `edge_left` finding per rim naming
/// the rim and the length still square.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeCheck {
    /// The operation it judged, by id.
    pub op: String,
    /// What the check measured — the deburr `break` was measured on the simulated stock at 0.10 mm,
    /// and the bevel it left is `e1 0.25 mm`. Printed exactly as the check wrote it.
    pub said: Vec<String>,
    /// Every rim still square, as `(rim, the sentence naming it and the length standing)`.
    pub left: Vec<(String, String)>,
}

/// The row name of an operation `cam.job` reports, in the panel's own words.
///
/// A kind with no form here (`bore`) is printed as the engine names it: a row that borrowed
/// `contour`'s label for a drill of the plate's holes — or for a line the operator drew — named
/// the operation as something it is not.
pub(super) fn kind_label(kind: &str) -> String {
    Op::label_of(kind).map_or_else(|| kind.to_string(), |key| solidcraft_ui_text::tr(key).to_string())
}

/// One line for a trace's card: the pieces it follows, how long they are, and which side of the
/// line the cutter runs on.
fn trace_row(path: &Value) -> String {
    let pieces = path["pieces"].as_u64().unwrap_or(0);
    let mm = path["length_mm"].as_f64().unwrap_or(0.0);
    let side = match path["side"].as_str().unwrap_or("on") {
        "left" => solidcraft_ui_text::tr("ui.manufacture_trace_side_left"),
        "right" => solidcraft_ui_text::tr("ui.manufacture_trace_side_right"),
        _ => solidcraft_ui_text::tr("ui.manufacture_trace_side_on"),
    };
    solidcraft_ui_text::format("ui.manufacture_trace_follows", &[("pieces", &pieces.to_string()), ("mm", &format!("{mm:.1}")), ("side", side)])
}

/// One sketch of the design, as the trace form offers it: the feature id the engine resolves by,
/// the name History shows, and the ids of its curves.
#[derive(Clone, Debug)]
pub struct SketchRow {
    pub id: u64,
    pub name: String,
    pub curves: Vec<String>,
}

/// The choices an operation's own card holds open for editing: how it enters the material, the
/// leads it runs on and off the line, and the literal blocks spliced into its program.
///
/// The engine has taken all three since `cam.toolpath.set` existed; the panel had no control for
/// any of them, so a `M491` or a 2 mm arc lead meant hand-editing the document. Every field is a
/// string a person typed, and blank means "leave it as it is" — except a lead's kind, where blank
/// is `none` and says so with `clear_lead_in`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OpEdit {
    /// `auto`, `helix`, `ramp` or `plunge`.
    pub entry: String,
    /// The angle a ramp descends at, degrees; blank is the engine's own.
    pub ramp_angle: String,
    /// How far past the seam of a closed path it keeps cutting, mm — the blend that takes the
    /// witness mark of the entry out of the wall. Blank is the operation's own number.
    pub overlap: String,
    /// Empty for no lead, else `arc` or `line`.
    pub lead_in_kind: String,
    pub lead_in_size: String,
    /// `left` or `right`.
    pub lead_in_side: String,
    pub lead_out_kind: String,
    pub lead_out_size: String,
    pub lead_out_side: String,
    /// The literal lines, one per line of the box, at the operation's start.
    pub blocks_start: String,
    /// The same, after its last move.
    pub blocks_end: String,
}

impl OpEdit {
    /// What the operation on its card holds now, as this form shows it.
    pub(super) fn of(op: &Value) -> OpEdit {
        let lead = |value: Option<&Value>, kind: &mut String, size: &mut String, side: &mut String| {
            let Some(l) = value.filter(|l| !l.is_null()) else { return };
            *kind = l["kind"].as_str().unwrap_or_default().to_string();
            if let Some(mm) = l["size"].as_f64() {
                *size = trim(mm);
            }
            *side = l["side"].as_str().filter(|s| !s.is_empty()).unwrap_or("left").to_string();
        };
        let mut edit = OpEdit {
            entry: op["entry"].as_str().unwrap_or("auto").to_string(),
            ramp_angle: op["ramp_angle"].as_f64().map(trim).unwrap_or_default(),
            overlap: op["overlap"].as_f64().map(trim).unwrap_or_default(),
            lead_in_side: "left".to_string(),
            lead_out_side: "left".to_string(),
            ..OpEdit::default()
        };
        lead(op.get("lead_in"), &mut edit.lead_in_kind, &mut edit.lead_in_size, &mut edit.lead_in_side);
        lead(op.get("lead_out"), &mut edit.lead_out_kind, &mut edit.lead_out_size, &mut edit.lead_out_side);
        // The blocks by where they go, so pressing Apply without touching them re-posts the same
        // lines in the same order rather than moving them to the start.
        let mut start: Vec<&str> = Vec::new();
        let mut end: Vec<&str> = Vec::new();
        for group in op["block_groups"].as_array().into_iter().flatten() {
            let into = if group["when"].as_str() == Some("end") { &mut end } else { &mut start };
            into.extend(group["lines"].as_array().into_iter().flatten().filter_map(Value::as_str));
        }
        edit.blocks_start = start.join("\n");
        edit.blocks_end = end.join("\n");
        edit
    }

    /// The parameters this form posts to `cam.toolpath.set`, or the sentence saying which number
    /// could not be read.
    pub(super) fn params(&self) -> Result<Value, String> {
        let mut p = json!({ "entry": if self.entry.is_empty() { "auto" } else { self.entry.as_str() } });
        if !self.ramp_angle.trim().is_empty() {
            p["ramp_angle"] = json!(number("ui.manufacture_op_ramp_angle", &self.ramp_angle)?);
        }
        // A blend past the seam is only a trace's, and only a typed one: blank leaves the number the
        // operation already had rather than zeroing it on a contour whose entry blend is its own.
        if !self.overlap.trim().is_empty() {
            p["overlap"] = json!(number("ui.manufacture_op_overlap", &self.overlap)?);
        }
        for (key, kind, size, side) in [
            ("lead_in", &self.lead_in_kind, &self.lead_in_size, &self.lead_in_side),
            ("lead_out", &self.lead_out_kind, &self.lead_out_size, &self.lead_out_side),
        ] {
            if kind.is_empty() {
                p[format!("clear_{key}")] = json!(true);
            } else {
                p[key] = json!({
                    "kind": kind,
                    "size": number("ui.manufacture_lead_size", size)?,
                    "side": if side.is_empty() { "left" } else { side.as_str() },
                });
            }
        }
        let lines = |text: &str| -> Vec<String> { text.lines().map(str::trim).filter(|l| !l.is_empty()).map(str::to_string).collect() };
        let (start, end) = (lines(&self.blocks_start), lines(&self.blocks_end));
        if start.is_empty() && end.is_empty() {
            p["clear_blocks"] = json!(true);
        } else {
            let mut blocks = Vec::new();
            if !start.is_empty() {
                blocks.push(json!({ "when": "start", "lines": start }));
            }
            if !end.is_empty() {
                blocks.push(json!({ "when": "end", "lines": end }));
            }
            p["blocks"] = json!(blocks);
        }
        Ok(p)
    }
}

/// A number a person typed, or the sentence naming the row it is not in.
///
/// The field's own label goes into the sentence: the form has half a dozen numbers, and "that is
/// not a number" without knowing which one is a message the operator has to hunt for.
pub(super) fn number(label: &str, typed: &str) -> Result<f64, String> {
    match typed.trim().parse::<f64>() {
        Ok(v) if v.is_finite() => Ok(v),
        _ => Err(solidcraft_ui_text::format("ui.manufacture_not_a_number", &[("field", solidcraft_ui_text::tr(label))])),
    }
}

/// The trace form: where the line comes from, and which side of it the cutter runs.
///
/// A trace is the one operation whose geometry is not a face, so this asks for the drawing first:
/// a sketch of the design (and optionally which of its curves), or a line or an arc typed in the
/// job's own stock frame — X and Y from the centre of the blank, which is the frame `cam.job`
/// reports everything else in.
pub(super) fn trace_form(state: &mut State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    heading(ui, "ui.manufacture_trace_path");
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_trace_blurb")).size(t.font_small).color(t.text_dim)).wrap());
    if state.trace_side.is_empty() {
        state.trace_side = "on".to_string();
    }
    // A copy, so a click can change the selection while the chips are being drawn. A design holds
    // a handful of sketches, and the whole job is cloned to draw this panel anyway.
    let sketches = state.sketches.clone();
    ui.horizontal_wrapped(|ui| {
        for sketch in &sketches {
            let id = sketch.id;
            let on = state.trace_kind == "sketch" && state.trace_sketch == Some(id);
            let chip = crate::ui_kit::choice_chip(ui, &format!("trace_sketch:{id}"), sketch.name.as_str(), on);
            crate::scenario::publish_handle(&format!("manufacture:trace_sketch:{id}"), chip.rect.center());
            if chip.clicked() {
                state.trace_kind = "sketch".to_string();
                state.trace_sketch = Some(id);
                state.trace_curves.clear();
            }
        }
        // The typed path is one of the chips, not a mode behind a checkbox: what the form is
        // asking for is the first thing the operator has to see.
        for (kind, key) in [("line", "ui.manufacture_trace_line"), ("arc", "ui.manufacture_trace_arc")] {
            let on = state.trace_kind == kind || (kind == "line" && state.trace_kind.is_empty());
            let chip = crate::ui_kit::choice_chip(ui, key, &solidcraft_ui_text::tr(key), on);
            crate::scenario::publish_handle(&format!("manufacture:trace_kind:{kind}"), chip.rect.center());
            if chip.clicked() {
                state.trace_kind = kind.to_string();
                state.trace_sketch = None;
            }
        }
    });
    if sketches.is_empty() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_trace_no_sketch")).size(t.font_small).color(t.text_dim));
    }
    if state.trace_kind == "sketch" {
        let picked = state.trace_sketch.and_then(|id| sketches.iter().find(|s| s.id == id));
        match picked {
            Some(sketch) if sketch.curves.len() > 1 => {
                // Which curves: the whole drawing, or the ones that form one path. A drawing whose
                // curves do not meet is refused by the engine, naming the gap.
                let curves = sketch.curves.clone();
                ui.horizontal_wrapped(|ui| {
                    let all = crate::ui_kit::choice_chip(
                        ui,
                        "trace_all_curves",
                        &solidcraft_ui_text::tr("ui.manufacture_trace_all_curves"),
                        state.trace_curves.is_empty(),
                    );
                    crate::scenario::publish_handle("manufacture:trace_curve:all", all.rect.center());
                    if all.clicked() {
                        state.trace_curves.clear();
                    }
                    for curve in &curves {
                        let on = state.trace_curves.contains(curve);
                        let chip = crate::ui_kit::choice_chip(ui, curve, curve.as_str(), on);
                        crate::scenario::publish_handle(&format!("manufacture:trace_curve:{curve}"), chip.rect.center());
                        if chip.clicked() {
                            match state.trace_curves.iter().position(|c| c == curve) {
                                Some(at) => {
                                    state.trace_curves.remove(at);
                                }
                                None => state.trace_curves.push(curve.clone()),
                            }
                        }
                    }
                });
            }
            Some(_) => {}
            None => {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_trace_pick_sketch")).size(t.font_small).color(t.warning));
            }
        }
    } else if state.trace_kind == "arc" {
        // Stacked, one field per row: each asks for the panel's full width, and two of those side by
        // side in a 360 point panel leave the second with no width at all — a field that cannot be
        // typed into is worse than a longer form.
        field(ui, "ui.manufacture_trace_centre_x", "manufacture:field:trace_x", &mut state.trace_x);
        field(ui, "ui.manufacture_trace_centre_y", "manufacture:field:trace_y", &mut state.trace_y);
        field(ui, "ui.manufacture_trace_radius", "manufacture:field:trace_r", &mut state.trace_r);
        field(ui, "ui.manufacture_trace_sweep", "manufacture:field:trace_sweep", &mut state.trace_sweep);
        field(ui, "ui.manufacture_trace_start", "manufacture:field:trace_start", &mut state.trace_start);
    } else {
        field(ui, "ui.manufacture_trace_from_x", "manufacture:field:trace_x", &mut state.trace_x);
        field(ui, "ui.manufacture_trace_from_y", "manufacture:field:trace_y", &mut state.trace_y);
        field(ui, "ui.manufacture_trace_to_x", "manufacture:field:trace_x2", &mut state.trace_x2);
        field(ui, "ui.manufacture_trace_to_y", "manufacture:field:trace_y2", &mut state.trace_y2);
    }
    // Which side of the line the cutter's centre runs: on it for a slot, off it for a profile.
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_trace_side")).size(t.font_small).color(t.text_dim));
        for (word, key) in
            [("on", "ui.manufacture_trace_side_on"), ("left", "ui.manufacture_trace_side_left"), ("right", "ui.manufacture_trace_side_right")]
        {
            let on = state.trace_side == word;
            let chip = crate::ui_kit::choice_chip(ui, key, &solidcraft_ui_text::tr(key), on);
            crate::scenario::publish_handle(&format!("manufacture:trace_side:{word}"), chip.rect.center());
            if chip.clicked() {
                state.trace_side = word.to_string();
            }
        }
    });
    // A closed path's seam: how far past the start the cut runs on, so the entry's witness mark is
    // blended out instead of standing in the wall. Zero — the blank field — stops where the path
    // ends, which is what an open line does anyway.
    field(ui, "ui.manufacture_op_overlap", "manufacture:field:trace_overlap", &mut state.trace_overlap);
}

/// The `path` a trace is added with, from the form: the sketch the operator picked (and the curves
/// of it they named), or the line or arc typed in the job's stock frame.
pub(super) fn trace_path(state: &State) -> Result<Value, String> {
    if state.trace_kind == "sketch" {
        let sketch = state.trace_sketch.ok_or_else(|| solidcraft_ui_text::tr("ui.manufacture_trace_pick_sketch").to_string())?;
        let mut piece = json!({ "kind": "sketch", "sketch": sketch });
        if !state.trace_curves.is_empty() {
            piece["curves"] = json!(state.trace_curves);
        }
        return Ok(json!([piece]));
    }
    if state.trace_kind == "arc" {
        return Ok(json!([{
            "kind": "arc",
            "centre": [
                number("ui.manufacture_trace_centre_x", &state.trace_x)?,
                number("ui.manufacture_trace_centre_y", &state.trace_y)?,
            ],
            "radius": number("ui.manufacture_trace_radius", &state.trace_r)?,
            "start_deg": number("ui.manufacture_trace_start", &state.trace_start)?,
            "sweep_deg": number("ui.manufacture_trace_sweep", &state.trace_sweep)?,
        }]));
    }
    Ok(json!([{
        "kind": "line",
        "from": [
            number("ui.manufacture_trace_from_x", &state.trace_x)?,
            number("ui.manufacture_trace_from_y", &state.trace_y)?,
        ],
        "to": [
            number("ui.manufacture_trace_to_x", &state.trace_x2)?,
            number("ui.manufacture_trace_to_y", &state.trace_y2)?,
        ],
    }]))
}

/// The two cone operations' form: which drawing the cutter follows, which bit cuts it, and the one
/// number the operation states.
///
/// An **engrave** states the groove width at the surface — the number a drawing of lettering
/// carries — and the depth follows from the bit's point; a **V-carve** states nothing and its depth
/// is the region's own, capped by `flat_depth` when the operator wants a flat bottom. Neither takes
/// a depth row (`wants_depth` is false for both): at a given tip angle the width and the depth are
/// one number with two spellings, and two fields that can disagree is exactly what a derived depth
/// exists to prevent.
///
/// The region is a **sketch**, because that is how lettering is drawn: `sketch.text` builds the
/// letterforms as sketch geometry and the engine follows their closed profiles. The blurb names the
/// face's own height, because a text drawn at another z is refused by the engine by name — better to
/// say the number before the operator picks than after the press.
pub(super) fn cone_form(state: &mut State, ui: &mut egui::Ui, job: &Value) {
    let t = solidcraft_theme::Tokens::get();
    heading(ui, "ui.manufacture_lettering_region");
    let face_z = job["face_z"].as_f64().unwrap_or(0.0);
    ui.add(
        egui::Label::new(
            egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_lettering_blurb", &[("z", &format!("{face_z:.2}"))]))
                .size(t.font_small)
                .color(t.text_dim),
        )
        .wrap(),
    );
    // A copy, so a click can change the selection while the chips are being drawn.
    let sketches = state.sketches.clone();
    if sketches.is_empty() {
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_lettering_no_sketch")).size(t.font_small).color(t.text_dim)).wrap(),
        );
    }
    ui.horizontal_wrapped(|ui| {
        for sketch in &sketches {
            let id = sketch.id;
            let on = state.region_sketch == Some(id);
            let chip = crate::ui_kit::choice_chip(ui, &format!("region_sketch:{id}"), sketch.name.as_str(), on);
            crate::scenario::publish_handle(&format!("manufacture:region_sketch:{id}"), chip.rect.center());
            if chip.clicked() {
                state.region_sketch = Some(id);
            }
        }
    });
    if state.region_sketch.is_none() && !sketches.is_empty() {
        ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_lettering_pick")).size(t.font_small).color(t.warning)).wrap());
    }
    // **Which bit.** A V-bit, a chamfer mill and an engraving bit are the shapes that cut here, and
    // the setup's own word for the shape is printed beside the slot: `type_name` calls all three
    // `flat` (it is `cam-core`'s planning type), so a chip that named only the slot could not tell
    // them from the cutter beside them in the rack. The pointed shapes are listed first — a rack of
    // six pockets should not bury the one bit this operation can run with — and the engine refuses a
    // flat one by name when it is picked anyway, which is the answer that names what to mount.
    let mut tools: Vec<&Value> = job["tools"].as_array().map(|tools| tools.iter().collect()).unwrap_or_default();
    tools.sort_by_key(|tool| !is_cone_tool(tool));
    if !tools.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_lettering_tool")).size(t.font_small).color(t.text_dim));
            let current = state.cone_tool.or_else(|| tools.first().and_then(|tool| tool["slot"].as_i64()));
            for tool in &tools {
                let Some(slot) = tool["slot"].as_i64() else { continue };
                let on = Some(slot) == current;
                let name = solidcraft_ui_text::format(
                    "ui.manufacture_lettering_shape",
                    &[
                        ("slot", &slot.to_string()),
                        ("name", tool["name"].as_str().unwrap_or_default()),
                        ("shape", tool["shape"].as_str().unwrap_or_default()),
                    ],
                );
                let chip = crate::ui_kit::choice_chip(ui, &format!("next_tool:{slot}"), &name, on);
                crate::scenario::publish_handle(&format!("manufacture:next_tool:{slot}"), chip.rect.center());
                if chip.clicked() {
                    state.cone_tool = Some(slot);
                }
            }
        });
    }
    let chosen = state.cone_tool.or_else(|| tools.first().and_then(|tool| tool["slot"].as_i64()));
    let chosen_tool = tools.iter().copied().find(|tool| tool["slot"].as_i64() == chosen);
    match state.op {
        Op::Engrave => {
            labelled(ui, "ui.manufacture_lettering_width", &mut state.engrave_width);
            // **A groove the flat at the point cannot enter is said before the press.** The engine
            // refuses it too, naming the two numbers, but a refusal read after "Add" is a sentence
            // the operator has to act on twice; the number is already on the form, so it is checked
            // there. What is compared is the *flat*, not the waist: a 0.1 mm groove from a bit with
            // a 0.2 mm flat is a cut the flat makes as soon as it touches.
            if let Some(note) = groove_too_narrow(&state.engrave_width, chosen_tool) {
                ui.add(egui::Label::new(egui::RichText::new(note).size(t.font_small).color(t.warning)).wrap());
            }
        }
        Op::VCarve => {
            // Blank is the operation's own word: as deep as the widest part of the region asks for.
            labelled(ui, "ui.manufacture_lettering_flat_depth", &mut state.vcarve_flat_depth);
        }
        _ => {}
    }
}

/// Whether the setup's own word for the cutter's shape is a pointed one: the shapes `engrave` and
/// `vcarve` can run with. A `flat`, `ball`, `drill` or `thread_mill` has one width at every depth,
/// so it cannot cut a groove whose depth follows from its width.
fn is_cone_tool(tool: &Value) -> bool {
    matches!(tool["shape"].as_str().unwrap_or_default(), "engraving" | "chamfer")
}

/// The sentence for a groove narrower than the flat at the chosen bit's point, or `None` while the
/// width is unreadable, blank, or wide enough.
///
/// The words are the engine's own finding in miniature ("a 0.600 mm groove is narrower than the
/// Ø0.200 mm flat at T2's point"), because the panel and the refusal that would follow it should not
/// name the same two numbers in two different ways.
fn groove_too_narrow(width: &str, tool: Option<&Value>) -> Option<String> {
    let width: f64 = width.trim().parse::<f64>().ok().filter(|w| w.is_finite() && *w > 0.0)?;
    let tool = tool?;
    let tip = tool["tip_diameter"].as_f64()?;
    if width / 2.0 + 1e-9 >= tip / 2.0 {
        return None;
    }
    let slot = tool["slot"].as_i64().unwrap_or_default();
    Some(solidcraft_ui_text::format(
        "ui.manufacture_lettering_too_narrow",
        &[("width", &format!("{width:.3}")), ("tip", &format!("{tip:.3}")), ("tool", &format!("T{slot}"))],
    ))
}

/// The `region` an engrave or a V-carve is added with: the sketch the operator picked, whose closed
/// profiles the engine resolves into the loops the cutter follows.
///
/// Refused here, naming the chip, when nothing is picked. The engine's own answer to a cone
/// operation with no region is that there is no line to engrave, which does not tell the operator
/// that the letters are a drawing he has not chosen yet.
pub(super) fn cone_region(state: &State) -> Result<Value, String> {
    let sketch = state.region_sketch.ok_or_else(|| solidcraft_ui_text::tr("ui.manufacture_lettering_pick").to_string())?;
    Ok(json!({ "sketch": sketch }))
}

/// Whether the setup's own word for a cutter's shape is one that **makes a bevel**: a cone that
/// slopes back to its point (an engraving bit, a chamfer mill) or a ball.
///
/// A flat, a bull and a drill have no flank: they cut a slot of their own width at any depth, so a
/// "0.5 mm break" on one is a 0.5 mm step with the arris still standing on both sides of it. The
/// engine refuses them by name and says what to mount; this is the same judgement, made on the
/// picker so the shapes that can cut are the ones the operator sees first.
fn is_deburr_tool(tool: &Value) -> bool {
    matches!(tool["shape"].as_str().unwrap_or_default(), "engraving" | "chamfer" | "ball")
}

/// One rim as the picker prints it: its id, what it bounds, the dihedral at the arris, and how much
/// of it there is — the four numbers the card asks an operator to choose by.
///
/// The rim a cut left is a `cam.edges` record (`id`, `kind`, `dihedral_deg`, `length`, and the
/// pass that made it). A field that is missing prints nothing rather than a plausible zero: a rim
/// list that invented a length would be a list an operator ticks the wrong rim from.
fn rim_words(rim: &Value) -> String {
    let id = rim["id"].as_str().unwrap_or_default();
    let kind = rim["kind"].as_str().unwrap_or("rim");
    let dihedral = rim["dihedral_deg"].as_f64().unwrap_or(0.0);
    let length = rim["length"].as_f64().unwrap_or(0.0);
    let mut words = format!("{id} · {kind} · {dihedral:.0}° · {length:.1} mm");
    if let Some(by) = rim["created_by"].as_str().filter(|by| !by.is_empty()) {
        words.push_str(&format!(" · {by}"));
    }
    words
}

/// The **deburr** form: the break it is asked for, the bit that makes it, and the rims the cut left
/// for it to break.
///
/// A deburr's geometry is not an area and not a line the operator drew: it is read off the stock
/// the operations ahead of it leave, which `cam.edges` reports as rims (`e1`, `e2`, …). So the form
/// asks for the one number the operation states — the **edge break**, how much material comes off
/// across the corner — and which of those rims to break. No depth row: the depth follows from the
/// bit (`Tool::edge_break_depth`), and the engine refuses a `depth` on a deburr by name.
///
/// The bit picker lists the shapes that make a bevel first and prints the shape on every chip,
/// because `type_name` calls a V-bit a flat (it is `cam-core`'s planning type). A flat picked
/// anyway is said here in the warning colour, before the press: the engine refuses it too, naming
/// what to mount, but a refusal read after "Add" is a sentence the operator has to act on twice.
pub(super) fn deburr_form(state: &mut State, ui: &mut egui::Ui, job: &Value) {
    let t = solidcraft_theme::Tokens::get();
    heading(ui, "ui.manufacture_deburr_edges");
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_deburr_blurb")).size(t.font_small).color(t.text_dim)).wrap());
    // **The rims the cut left**, read by the page with `cam.edges` before this form is drawn. The
    // list is the engine's: the id, what the rim bounds, the dihedral through the material and the
    // rim's own length, with the pass that created it.
    let rims = state.deburr_rims.clone();
    if let Some(why) = state.deburr_rims_error.clone() {
        ui.add(
            egui::Label::new(
                egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_deburr_edges_failed", &[("why", &why)])).size(t.font_small).color(t.warning),
            )
            .wrap(),
        );
    } else if rims.is_empty() {
        ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_deburr_no_edges")).size(t.font_small).color(t.text_dim)).wrap());
    }
    // **No tick is every top rim.** That is the engine's own default, so the chip is the way back
    // to it rather than a mode hide behind a checkbox.
    ui.horizontal_wrapped(|ui| {
        let every = crate::ui_kit::choice_chip(
            ui,
            "deburr_every",
            &solidcraft_ui_text::tr("ui.manufacture_deburr_every"),
            state.deburr_edges.is_empty(),
        );
        crate::scenario::publish_handle("manufacture:edge:none", every.rect.center());
        if every.clicked() {
            state.deburr_edges.clear();
        }
    });
    for rim in &rims {
        let Some(id) = rim["id"].as_str().map(str::to_string) else { continue };
        let on = state.deburr_edges.iter().any(|ticked| *ticked == id);
        let words = rim_words(rim);
        let chip = crate::ui_kit::choice_chip(ui, &format!("deburr_edge:{id}"), &words, on);
        crate::scenario::publish_handle(&format!("manufacture:edge:{id}"), chip.rect.center());
        if chip.clicked() {
            match state.deburr_edges.iter().position(|ticked| *ticked == id) {
                Some(at) => {
                    state.deburr_edges.remove(at);
                }
                None => state.deburr_edges.push(id.clone()),
            }
        }
        // A rim standing under material is one no cutter can descend to without cutting that
        // material first. It is listed — it is a rim the cut left — and said to be out of reach,
        // because a tick on it is a pass the planner will plan and the machine cannot cut.
        if !rim["reachable"].as_bool().unwrap_or(true) {
            ui.label(
                egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_deburr_unreachable", &[("id", &id)])).size(t.font_small).color(t.warning),
            );
        }
    }
    let ticked = if state.deburr_edges.is_empty() {
        solidcraft_ui_text::tr("ui.manufacture_deburr_every").to_string()
    } else {
        solidcraft_ui_text::format("ui.manufacture_deburr_ticked", &[("ids", &state.deburr_edges.join(", "))])
    };
    ui.label(egui::RichText::new(ticked).size(t.font_small).color(t.text_dim));
    // **Which bit.** The pointed shapes and the ball are listed first, and the shape is on every
    // chip: a rack of six pockets should not bury the one bit this operation can run with, and a
    // chamfer mill and the flat beside it are the same word to `cam-core`.
    let mut tools: Vec<&Value> = job["tools"].as_array().map(|tools| tools.iter().collect()).unwrap_or_default();
    tools.sort_by_key(|tool| !is_deburr_tool(tool));
    // **The first cutter that can make a bevel is what the form starts on.** A rack whose first
    // pocket is a flat would otherwise post that pocket and be refused — the picker's whole job is
    // to put the shape that works in front of the operator, so the default is the one it lists
    // first rather than the job's first tool. A slot the rack no longer holds is the same case.
    let first = tools.first().and_then(|tool| tool["slot"].as_i64());
    let known = |slot: i64| tools.iter().any(|tool| tool["slot"].as_i64() == Some(slot));
    if state.deburr_tool.is_none_or(|slot| !known(slot)) {
        state.deburr_tool = first;
    }
    let chosen = state.deburr_tool;
    let chosen_tool = tools.iter().copied().find(|tool| tool["slot"].as_i64() == chosen);
    if !tools.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_deburr_tool")).size(t.font_small).color(t.text_dim));
            for tool in &tools {
                let Some(slot) = tool["slot"].as_i64() else { continue };
                let on = Some(slot) == chosen;
                let name = solidcraft_ui_text::format(
                    "ui.manufacture_lettering_shape",
                    &[
                        ("slot", &slot.to_string()),
                        ("name", tool["name"].as_str().unwrap_or_default()),
                        ("shape", tool["shape"].as_str().unwrap_or_default()),
                    ],
                );
                let chip = crate::ui_kit::choice_chip(ui, &format!("deburr_tool:{slot}"), &name, on);
                crate::scenario::publish_handle(&format!("manufacture:next_tool:{slot}"), chip.rect.center());
                if chip.clicked() {
                    state.deburr_tool = Some(slot);
                }
            }
        });
    }
    labelled(ui, "ui.manufacture_deburr_width", &mut state.deburr_width);
    // A flat has no flank to break an edge with, and the sentence says what to mount instead — the
    // same two answers the engine's own refusal names.
    if let Some(note) = deburr_bit_too_dull(chosen_tool) {
        ui.add(egui::Label::new(egui::RichText::new(note).size(t.font_small).color(t.warning)).wrap());
    }
}

/// **A rest pass's form**: the threshold under which a leftover is dust, where the leftover is
/// read from, and the cutter whose reach defines it.
///
/// There is no region row and no depth row, and both omissions are the form: the region is the
/// material the reference cutter's own reach leaves standing on the stock the row ahead cut, grown
/// by this pass's cutter — a boundary offered here would be a second control for the same answer —
/// and the floor is the one the row it finishes cut to (`wants_depth` is false). What the pass
/// measured is printed on its card once it exists.
pub(super) fn rest_form(state: &mut State, ui: &mut egui::Ui, job: &Value) {
    let t = solidcraft_theme::Tokens::get();
    heading(ui, "ui.manufacture_rest_source");
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rest_blurb")).size(t.font_small).color(t.text_dim)).wrap());
    // `previous` is the engine's default and the usual case: the pass finishes the row above it.
    // `stock` asks the other question — what the whole setup left, over every region its rows
    // cleared — and is the one to pick when several rows each missed a different corner.
    if state.rest_source.is_empty() {
        state.rest_source = "previous".to_string();
    }
    ui.horizontal_wrapped(|ui| {
        for (word, key) in [("previous", "ui.manufacture_rest_source_previous"), ("stock", "ui.manufacture_rest_source_stock")] {
            let on = state.rest_source == word;
            let chip = crate::ui_kit::choice_chip(ui, key, &solidcraft_ui_text::tr(key), on);
            crate::scenario::publish_handle(&format!("manufacture:rest_source:{word}"), chip.rect.center());
            if chip.clicked() {
                state.rest_source = word.to_string();
            }
        }
    });
    // **Which cutter's reach defines the leftover.** It starts on the cutter of the row ahead of
    // this one — the common case is a rest pass behind a rough — and a slot the rack no longer
    // holds falls back to that same row rather than posting a slot the job cannot resolve.
    let tools: Vec<&Value> = job["tools"].as_array().map(|tools| tools.iter().collect()).unwrap_or_default();
    let previous = job["operations"].as_array().and_then(|operations| operations.last()).and_then(|operation| operation["slot"].as_i64());
    let known = |slot: i64| tools.iter().any(|tool| tool["slot"].as_i64() == Some(slot));
    if state.rest_reference.is_none_or(|slot| !known(slot)) {
        state.rest_reference = previous.or_else(|| tools.first().and_then(|tool| tool["slot"].as_i64()));
    }
    // A rest pass with nothing before it has nothing to rest: the leftover is what a row left,
    // so the operator is told to cut one rather than the engine being asked to derive a pass from
    // an empty stock.
    if previous.is_none() && state.rest_source == "previous" {
        ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rest_no_previous")).size(t.font_small).color(t.warning)).wrap());
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rest_reference")).size(t.font_small).color(t.text_dim));
        for tool in &tools {
            let Some(slot) = tool["slot"].as_i64() else { continue };
            let on = Some(slot) == state.rest_reference;
            // The **diameter**, not the shape: what this pass finishes is the material the
            // reference's own reach left, and the reach is a disc — its size is the number that
            // says how much of a corner it could not square.
            let name = solidcraft_ui_text::format(
                "ui.manufacture_rest_tool",
                &[
                    ("slot", &slot.to_string()),
                    ("name", tool["name"].as_str().unwrap_or_default()),
                    ("diameter", &format!("{:.2}", tool["diameter"].as_f64().unwrap_or(0.0))),
                ],
            );
            let chip = crate::ui_kit::choice_chip(ui, &format!("rest_reference:{slot}"), &name, on);
            crate::scenario::publish_handle(&format!("manufacture:rest_reference:{slot}"), chip.rect.center());
            if chip.clicked() {
                state.rest_reference = Some(slot);
            }
        }
    });
    labelled(ui, "ui.manufacture_rest_ignore_below", &mut state.rest_ignore_below);
}

/// **The form for the passes that follow the part's own surface** — waterline, raster, pencil and
/// the level-set roughing pass. What each asks for is the number its own arithmetic is governed by:
/// a waterline by the level spacing, a raster by the stepover under a stated direction, a pencil by
/// the depth of corner it considers worth a line, and a `rough3d` by two numbers at once — the
/// terrace height the finishing pass after it has to eat (the stepdown) and the constant radial
/// engagement (the stepover). All four ask for the **cell**, the resolution the part is read at,
/// because that is the accuracy the pass is bought at and the number the report's cusp is
/// meaningful beside.
///
/// The floor (the `depth` box) is shared with every other cutting operation — it is where the pass
/// stops following the part downwards — and the level spacing, stepover and stock allowance are the
/// standard cut numbers below this form. The blurbs say which of them governs which pass, so the
/// operator is not left to guess that "stepdown" means "level spacing" here, or "terrace height" on
/// a roughing pass.
pub(super) fn finish_form(state: &mut State, ui: &mut egui::Ui, job: &Value) {
    let t = solidcraft_theme::Tokens::get();
    let op = state.op;
    let (heading_key, blurb_key) = match op {
        Op::Waterline => ("ui.manufacture_finish_waterline", "ui.manufacture_finish_waterline_blurb"),
        Op::Parallel => ("ui.manufacture_finish_raster", "ui.manufacture_finish_raster_blurb"),
        Op::Rough3D => ("ui.manufacture_rough3d_heading", "ui.manufacture_rough3d_blurb"),
        _ => ("ui.manufacture_finish_pencil", "ui.manufacture_finish_pencil_blurb"),
    };
    heading(ui, heading_key);
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr(blurb_key)).size(t.font_small).color(t.text_dim)).wrap());
    // **Which cutter follows the surface.** A ball is the shape a raster and a pencil are drawn
    // for, so the rack is listed with its balls first; a flat is the waterline's traditional
    // cutter and stays one chip away. **A roughing pass is the other way round**: terraces are a
    // flat's work — a ball rounds every corner of the stair and leaves the finishing pass a
    // different surface to eat — so `rough3d` lists the flats first and still offers the rest.
    // The shape is printed on every chip: a V-bit and a flat are both `flat` to the engine's
    // planning type, and the difference matters here.
    let mut tools: Vec<&Value> = job["tools"].as_array().map(|tools| tools.iter().collect()).unwrap_or_default();
    tools.sort_by_key(|tool| {
        let shape = tool["shape"].as_str().unwrap_or_default();
        match op {
            Op::Rough3D => shape != "flat",
            _ => !matches!(shape, "ball"),
        }
    });
    let first = tools.first().and_then(|tool| tool["slot"].as_i64());
    let known = |slot: i64| tools.iter().any(|tool| tool["slot"].as_i64() == Some(slot));
    if state.finish_tool.is_none_or(|slot| !known(slot)) {
        state.finish_tool = first;
    }
    let chosen = state.finish_tool;
    if !tools.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_op_tool")).size(t.font_small).color(t.text_dim));
            for tool in &tools {
                let Some(slot) = tool["slot"].as_i64() else { continue };
                let on = Some(slot) == chosen;
                let name = solidcraft_ui_text::format(
                    "ui.manufacture_lettering_shape",
                    &[
                        ("slot", &slot.to_string()),
                        ("name", tool["name"].as_str().unwrap_or_default()),
                        ("shape", tool["shape"].as_str().unwrap_or_default()),
                    ],
                );
                let chip = crate::ui_kit::choice_chip(ui, &format!("finish_tool:{slot}"), &name, on);
                crate::scenario::publish_handle(&format!("manufacture:finish_tool:{slot}"), chip.rect.center());
                if chip.clicked() {
                    state.finish_tool = Some(slot);
                }
            }
        });
    }
    // **A roughing pass's two numbers, named where they are used.** The stepdown box below is the
    // height of each terrace — the stair the finishing pass after this one has to eat — and the
    // stepover is the constant radial engagement each level is cleared at. Neither reads like what
    // it does from its own label, so the form says it here rather than leaving the operator to
    // learn it from a refusal. The allowance box matters on this pass too: it is the material left
    // standing on the surface and the walls for the finish, and the planning start of the deepest
    // level (`floor + allowance`), which is why a row asked for 0.20 stops 0.20 above its floor.
    if op == Op::Rough3D {
        let cutter = chosen.and_then(|slot| tools.iter().find(|tool| tool["slot"].as_i64() == Some(slot)));
        let diameter = cutter.and_then(|tool| tool["diameter"].as_f64());
        // The engagement this row will really run at: the number typed below, or — while the box is
        // empty — the cutter's own stepover, which is the hint the box already draws.
        let bite = state.op_form.stepover.trim().parse::<f64>().ok().or_else(|| cutter.and_then(|tool| tool["stepover"].as_f64()));
        let numbers = ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rough3d_numbers")).size(t.font_small).color(t.text_dim)).wrap(),
        );
        crate::scenario::publish_handle("manufacture:rough3d_numbers", numbers.rect.center());
        // **The one bite the planner refuses by name.** A stepover at or past the cutter's diameter
        // is the full-width slot an adaptive clear will not take, and `rough3d` says so by the two
        // numbers. Saying it on the form, before the press, is the same sentence without the wait.
        if let (Some(diameter), Some(bite)) = (diameter, bite)
            && bite >= diameter
        {
            let refused = ui.add(
                egui::Label::new(
                    egui::RichText::new(solidcraft_ui_text::format(
                        "ui.manufacture_rough3d_bite",
                        &[("stepover", &format!("{bite:.2}")), ("diameter", &format!("{diameter:.2}"))],
                    ))
                    .size(t.font_small)
                    .color(t.warning),
                )
                .wrap(),
            );
            crate::scenario::publish_handle("manufacture:rough3d_bite", refused.rect.center());
        }
    }
    if op == Op::Pencil {
        // The least material a corner is worth a line for. Blank is the engine's own default:
        // every concave cell, which on a real part is thousands of lines that take nothing off.
        field(ui, "ui.manufacture_finish_threshold", "manufacture:field:pencil_threshold", &mut state.pencil_threshold);
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_finish_threshold_note")).size(t.font_small).color(t.text_dim))
                .wrap(),
        );
    }
    if op == Op::Parallel {
        // **The direction is a sentence, not a control.** The planner has no rotated raster in
        // this build; a `Direction` chip would set a number nothing reads, which is worse than
        // saying plainly which way the rows run.
        let line = ui.add(
            egui::Label::new(
                egui::RichText::new(solidcraft_ui_text::format(
                    "ui.manufacture_finish_direction",
                    &[("direction", solidcraft_ui_text::tr("ui.manufacture_finish_direction_x"))],
                ))
                .size(t.font_small)
                .color(t.text_dim),
            )
            .wrap(),
        );
        crate::scenario::publish_handle("manufacture:finish_direction", line.rect.center());
    }
    // **The cell: the accuracy the pass is bought at.** Blank is the build's own 0.150 mm, which is
    // what every surface pass was planned at before this control existed; typing a number buys a
    // truer pass and a longer plan. The report prints the cell it really used, so a request the
    // part's triangulation could not honour is said rather than rounded away.
    field(ui, "ui.manufacture_finish_cell", "manufacture:field:finish_cell", &mut state.finish_cell);
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_finish_cell_note")).size(t.font_small).color(t.text_dim)).wrap());
    // What the row will report once it is planned, in the operator's own terms: the cell above is
    // only half of what a roughing pass is judged by, and the other half is the material it admits
    // it could not reach.
    if op == Op::Rough3D {
        ui.add(
            egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_rough3d_form_note")).size(t.font_small).color(t.text_dim)).wrap(),
        );
    }
}

/// The sentence for a bit that cannot make a bevel, or `None` while the chosen cutter can.
///
/// The words are the engine's own finding in miniature — `cam-core`'s deburr refuses a flat with
/// "a flat-ended cutter leaves a square-bottomed slot and no bevel … mount a V-bit or a chamfer
/// mill … or a ball nose" — because the panel's warning and the refusal that would follow it
/// should not name the same two shapes in two different ways.
fn deburr_bit_too_dull(tool: Option<&Value>) -> Option<String> {
    let tool = tool?;
    let shape = tool["shape"].as_str().unwrap_or_default();
    if matches!(shape, "engraving" | "chamfer" | "ball") {
        return None;
    }
    let slot = tool["slot"].as_i64().unwrap_or_default();
    Some(solidcraft_ui_text::format(
        "ui.manufacture_deburr_dull",
        // The sentence names the pocket itself ("T2 is a flat …"), so the number goes in bare: a
        // `T` typed here as well reads `TT2`, and the one thing a warning must do is name the
        // cutter the operator has to take out.
        &[("tool", &slot.to_string()), ("shape", shape)],
    ))
}

/// Whether a planned note is a **finding** — something the cut does not reach, or does not do as
/// asked — rather than a statement of what it cuts.
///
/// The engine's `notes` are one list, and the findings are the entries in it that say a groove, a
/// region or an edge was not fully cut: a band narrower than the flat at the bit's point, a cap
/// that flattened the bottom, a cone that ran out of flank, a break deeper than the wall under it,
/// a rim the field read instead of the drawing. They are printed in the warning colour because they
/// are the one thing on the card that says the program is not what the drawing asked for. The words
/// are the engine's own (`cam-core`'s engrave, vcarve and deburr reports, and the planner's own
/// sentences about the rims); a note that matches none of them is a statement of what the operation
/// does and prints as one.
pub(super) fn note_is_finding(note: &str) -> bool {
    const FINDING: [&str; 11] = [
        "narrower than",
        "left uncut",
        "no pass reaches",
        "past that the walls",
        "caps it",
        "stops there",
        // A deburr's own three: the bit's flank ran out before the break did, the break reaches
        // past the wall it is breaking, and the rim was read off the height field rather than the
        // drawing.
        "waist",
        "reaches past its floor",
        "read off the stock's own height field",
        // A surface pass's own two findings: material standing where the cutter cannot reach it
        // (the corner a pencil pass exists for) and ground too steep for the raster to ride.
        "cannot reach it",
        "stands steeper than",
    ];
    FINDING.iter().any(|words| note.contains(words))
}

/// The depths an operation's motion amounts to, as the card states them.
///
/// A path feeds at more heights than it cuts passes at: a through contour 10.025 mm deep at
/// `down 3.00` makes four passes, but the same path also lifts over its holding tabs and touches
/// down on the blank's top as it enters — six heights in the program, four of them passes. A
/// count of every height invites the operator to check it against the passes and find it wrong,
/// so the count is the **passes**, the tab bridge is named beside it, and the span is the whole
/// cut rather than one end of it. The entry needs no count of its own: it is the top of the span.
///
/// A ramped entry is why this cannot be a count of heights even when it is right: the ramp walks
/// down in dozens of short segments, so every one of them would be reported as a "level" it does
/// not cut.
#[derive(Clone, Copy)]
struct DepthSummary {
    /// Z levels the path cuts flat at, the tab bridge aside: the passes the program makes.
    levels: usize,
    /// The bridge over the holding tabs, mm, when the job holds tabs and the path lifts over them:
    /// a height it feeds at and cuts nothing at.
    tab_z: Option<f64>,
    /// The highest and lowest Z a cutting move reaches: from where the cut starts to its floor.
    top: f64,
    floor: f64,
}

/// Read one operation's cutting moves into the numbers the card prints, or `None` when the page
/// has no motion for it.
///
/// `tabs_top_z` is the tab bridge height the job reports (`cam.job`'s `operations[].tabs.top_z`),
/// which is what lets the height the cutter crosses at be told apart from a pass. `stepdown` is the
/// fallback for a path that never cuts flat at one height (a continuous helix): the level count is
/// the band it descends over, over the cutter's stepdown — the arithmetic the engine's own
/// `z_levels` uses, so the card and the plan cannot disagree about a spiral bore.
fn depth_summary(path: Option<&Path>, id: &str, tabs_top_z: Option<f64>, stepdown: f64) -> Option<DepthSummary> {
    let path = path?;
    let (_, run) = path.ops.iter().find(|(op, _)| op == id)?;
    let moves = path.moves.get(run.clone())?;
    let micron = |z: f64| (z * 1000.0).round() as i64;
    let (mut top, mut floor) = (f64::NEG_INFINITY, f64::INFINITY);
    // **A level is a Z the path cuts flat at**, never a distinct endpoint: a ramp or a helix
    // changes Z on every segment, so counting endpoints is what made an eleven-level pocket read
    // as sixty-one passes. The rule is the engine's `z_levels`: a cutting move that arrives at the
    // height the move before it ended at.
    let mut flats: Vec<i64> = Vec::new();
    let mut prev: Option<f64> = None;
    for m in moves {
        if !m.rapid {
            let z = m.to[2];
            top = top.max(z);
            floor = floor.min(z);
            let q = micron(z);
            if let Some(p) = prev
                && (z - p).abs() <= 1e-6
                && !flats.contains(&q)
            {
                flats.push(q);
            }
            prev = Some(z);
        } else {
            prev = Some(m.to[2]);
        }
    }
    if !top.is_finite() || !floor.is_finite() {
        return None;
    }
    // A helix never dwells at one height, so there is no flat to count: price the band it covers,
    // as the planner does.
    if flats.is_empty() {
        let levels = if stepdown > 1e-9 { ((top - floor) / stepdown).ceil().max(1.0) as usize } else { 1 };
        return Some(DepthSummary { levels, tab_z: None, top, floor });
    }
    // The bridge over the tabs runs flat too — over air. It is a height the program visits, not a
    // pass, so it comes out of the count and is named in its own right.
    let tab_z = tabs_top_z.filter(|z| flats.contains(&micron(*z)));
    let levels = flats.len() - usize::from(tab_z.is_some());
    Some(DepthSummary { levels, tab_z, top, floor })
}

/// A labelled number field, with the handle a script finds it by. Two rows that show the same
/// words ("Size, mm") are still two fields, so the handle is the caller's, never the label's.
fn field(ui: &mut egui::Ui, key: &str, handle: &str, value: &mut String) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    let f = crate::ui_kit::cell_editor(ui, ui.make_persistent_id(handle), value, "", false);
    crate::scenario::publish_handle(handle, f.rect.center());
}

/// A lead: none, an arc or a line, then its size and the side it leaves to.
fn lead_row(ui: &mut egui::Ui, key: &str, prefix: &str, kind: &mut String, size: &mut String, side: &mut String) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).strong().color(t.text_dim));
    ui.horizontal_wrapped(|ui| {
        for (word, label) in [("", "ui.manufacture_lead_none"), ("arc", "ui.manufacture_lead_arc"), ("line", "ui.manufacture_lead_line")] {
            let on = kind.as_str() == word;
            let chip = crate::ui_kit::choice_chip(ui, &format!("lead:{word}"), &solidcraft_ui_text::tr(label), on);
            crate::scenario::publish_handle(&format!("{prefix}:{word}"), chip.rect.center());
            if chip.clicked() {
                *kind = word.to_string();
            }
        }
    });
    if !kind.is_empty() {
        field(ui, "ui.manufacture_lead_size", &format!("{prefix}:size"), size);
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_lead_side")).size(t.font_small).color(t.text_dim));
            for (word, label) in [("left", "ui.manufacture_lead_left"), ("right", "ui.manufacture_lead_right")] {
                let on = if side.is_empty() { word == "left" } else { side == word };
                let chip = crate::ui_kit::choice_chip(ui, &format!("lead_side:{word}"), &solidcraft_ui_text::tr(label), on);
                crate::scenario::publish_handle(&format!("{prefix}:side:{word}"), chip.rect.center());
                if chip.clicked() {
                    *side = word.to_string();
                }
            }
        });
    }
}

/// One box of literal G-code lines: every line of it is written into the program in order.
fn block_field(ui: &mut egui::Ui, key: &str, handle: &str, value: &mut String) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    let f = crate::ui_kit::message_field(ui, ui.make_persistent_id(handle), value, "");
    crate::scenario::publish_handle(handle, f.rect.center());
}

/// An operation's own choices: the entry, the leads and the literal blocks, as `cam.toolpath.set`
/// takes them. Returns the parameters when Apply is pressed, and leaves the card open until the
/// engine has answered.
pub(super) fn op_edit_form(edit: &mut OpEdit, ui: &mut egui::Ui, prefix: &str, helix: bool, trace: bool) -> Option<Result<Value, String>> {
    let t = solidcraft_theme::Tokens::get();
    ui.separator();
    heading(ui, "ui.manufacture_op_entry_and_blocks");
    // **How it gets down.** `auto` is the material's policy; the other three are the operator's
    // word. A helix needs an area to spiral down in, so it is offered only where there is one —
    // a chip that always fails is not a choice.
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_op_entry")).size(t.font_small).color(t.text_dim));
        for (word, key) in [("auto", "ui.manufacture_entry_auto"), ("ramp", "ui.manufacture_entry_ramp"), ("plunge", "ui.manufacture_entry_plunge")] {
            let on = edit.entry == word || (word == "auto" && edit.entry.is_empty());
            let chip = crate::ui_kit::choice_chip(ui, key, &solidcraft_ui_text::tr(key), on);
            crate::scenario::publish_handle(&format!("{prefix}:entry:{word}"), chip.rect.center());
            if chip.clicked() {
                edit.entry = word.to_string();
            }
        }
        if helix {
            let on = edit.entry == "helix";
            let chip = crate::ui_kit::choice_chip(ui, "ui.manufacture_entry_helix", &solidcraft_ui_text::tr("ui.manufacture_entry_helix"), on);
            crate::scenario::publish_handle(&format!("{prefix}:entry:helix"), chip.rect.center());
            if chip.clicked() {
                edit.entry = "helix".to_string();
            }
        }
    });
    if edit.entry == "ramp" {
        field(ui, "ui.manufacture_op_ramp_angle", &format!("{prefix}:ramp_angle"), &mut edit.ramp_angle);
    }
    // A blend past the seam is a closed trace's own number: it is offered where the operation
    // follows a path, and nowhere else, because a pocket's entry blend is the planner's.
    if trace {
        field(ui, "ui.manufacture_op_overlap", &format!("{prefix}:overlap"), &mut edit.overlap);
    }
    ui.add_space(t.space_4);
    lead_row(ui, "ui.manufacture_op_lead_in", &format!("{prefix}:lead_in"), &mut edit.lead_in_kind, &mut edit.lead_in_size, &mut edit.lead_in_side);
    lead_row(
        ui,
        "ui.manufacture_op_lead_out",
        &format!("{prefix}:lead_out"),
        &mut edit.lead_out_kind,
        &mut edit.lead_out_size,
        &mut edit.lead_out_side,
    );
    ui.add_space(t.space_4);
    heading(ui, "ui.manufacture_op_blocks");
    ui.add(egui::Label::new(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_blocks_hint")).size(t.font_small).color(t.text_dim)).wrap());
    block_field(ui, "ui.manufacture_blocks_start", &format!("{prefix}:blocks:start"), &mut edit.blocks_start);
    block_field(ui, "ui.manufacture_blocks_end", &format!("{prefix}:blocks:end"), &mut edit.blocks_end);
    let apply = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_op_apply"), crate::ui_kit::Button::Normal);
    crate::scenario::publish_handle(&format!("{prefix}:apply"), apply.rect.center());
    apply.clicked().then(|| edit.params())
}

/// The proposal `cam.plan` makes, on the Toolpaths tab above the hand-built form.
///
/// The panel's default state is a **tooled plan**: one press asks the planner for the operations
/// this part needs, and every row that comes back already names the cutter it runs with, the depth,
/// the passes and the time, with the reason it is there in the operator's own language. Nothing on
/// the list is cut — a row is a proposal, and the button beside it is what puts it in the job — so
/// the press cannot change the program by itself.
///
/// Each row's cutter is a control, not a verdict: the chips under it post `cam.plan.set`, which
/// replans *that* operation on the chosen pocket and leaves the rest of the proposal alone. The
/// numbers beside the chip are the ones the new cutter gives, so "I don't like that tool" is a
/// priced choice; a cutter that cannot cut the feature is refused by the engine, and the refusal
/// (which names the widest that does fit) lands in the panel's error line.
///
/// The features the planner could not plan are listed under the rows in the warning colour, with
/// the reason. A hole nobody notices is not in the program, and this is the only place the operator
/// can notice it.
pub(super) fn plan_card(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>, job: &Value) {
    let t = solidcraft_theme::Tokens::get();
    let tools: Vec<Value> = job["tools"].as_array().cloned().unwrap_or_default();
    // **A plan computing beside the window** draws here, where its button was: the stage the planner
    // is in, the rows it has written, how long it has been going, and Stop. The window is not blocked
    // for any of it — this is the one card the operator waits on longest, and it used to be the one
    // that took the window away until it was done.
    if let Some(working) = state.planning.as_ref() {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(super::progress_words(working)).strong().color(t.accent));
            let stop = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_plan_stop"), crate::ui_kit::Button::Small);
            crate::scenario::publish_handle("manufacture:plan_stop", stop.rect.center());
            if stop.clicked() {
                actions.push(Action::PlanStop);
            }
        });
        ui.add_space(t.space_8);
        return;
    }
    let Some(plan) = state.plan.clone() else {
        // A plan that could not be made answers with a sentence, not a proposal. It is drawn here,
        // under the button that failed, in full — the status line above the panel is rewritten by
        // the next thing that happens, and a refusal that scrolls away is one the operator has to
        // reproduce to read again.
        if let Some(err) = state.plan_error.clone() {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_plan_refused")).strong().color(t.error));
            ui.add(egui::Label::new(egui::RichText::new(err).size(t.font_small).color(t.error)).wrap());
            ui.add_space(t.space_8);
        }
        // No proposal on screen: one button, and a sentence saying what it does and does not do.
        let key = if state.plan_error.is_some() { "ui.manufacture_plan_again" } else { "ui.manufacture_plan_make" };
        let plan_btn = crate::ui_kit::button(ui, solidcraft_ui_text::tr(key), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:plan", plan_btn.rect.center());
        if plan_btn.clicked() {
            actions.push(Action::Plan);
        }
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_plan_blurb")).size(t.font_small).color(t.text_dim));
        return;
    };
    let report = plan_report(&plan);
    ui.horizontal_wrapped(|ui| {
        // **Which setup the proposal is for.** On a two-sided job the rows on this card are one
        // program's, not the job's: a heading that said only "PLAN" would let side B's release cut
        // be read as side A's work. Side A is named too, once the job has a second setup.
        let site = plan["setup"].as_u64().unwrap_or(0);
        let heading_text = if state.setup_count() > 1 {
            format!("{} · {}", solidcraft_ui_text::tr("ui.manufacture_plan"), setup_letter(u8::try_from(site).unwrap_or(0)).to_ascii_uppercase())
        } else {
            solidcraft_ui_text::tr("ui.manufacture_plan").to_string()
        };
        ui.label(egui::RichText::new(heading_text).strong());
        ui.label(
            egui::RichText::new(format!("{} {}", plan["ops"].as_array().map(Vec::len).unwrap_or(0), solidcraft_ui_text::tr("ui.manufacture_plan_ops")))
                .size(t.font_small)
                .color(t.text_dim),
        );
        // **What the order costs.** The proposal is grouped one block per cutter before it is
        // offered, so the count here is the one the program will spend — and the hover says what
        // the feature order would have cost, so the saving is visible rather than claimed.
        let order = &plan["order"];
        let after = order["changes_after"].as_u64().unwrap_or(0);
        let before = order["changes_before"].as_u64().unwrap_or(after);
        ui.label(
            egui::RichText::new(format!("{after} {}", solidcraft_ui_text::tr("ui.manufacture_tool_changes"))).size(t.font_small).color(if after <= 1 {
                t.accent
            } else {
                t.text_dim
            }),
        )
        .on_hover_text(order["words"].as_str().unwrap_or_default());
        if order["moved"].as_bool().unwrap_or(false) && before > after {
            ui.label(egui::RichText::new(format!("· {before} → {after}")).size(t.font_small).color(t.text_dim));
        }
        if order["refused"].is_object() {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_order_refused")).size(t.font_small).color(t.warning))
                .on_hover_text(order["words"].as_str().unwrap_or_default());
        }
        ui.label(egui::RichText::new(plan["clock"].as_str().unwrap_or_default()).size(t.font_small).color(t.accent));
        let again = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_plan_again"), crate::ui_kit::Button::Small);
        crate::scenario::publish_handle("manufacture:plan_again", again.rect.center());
        if again.clicked() {
            actions.push(Action::Plan);
        }
    });
    // Coverage first: the answer to "did it do everything?", before any of the rows that say what
    // it did. A finishing pass is the second half of the pocket it finishes, so it is not counted:
    // the same count the planner puts in `summary`.
    ui.label(egui::RichText::new(&report.coverage).size(t.font_small).strong().color(if report.skipped.is_empty() { t.accent } else { t.warning }));
    let ops: Vec<Value> = plan["ops"].as_array().cloned().unwrap_or_default();
    let mut takeable = 0usize;
    for (i, op) in ops.iter().enumerate() {
        let id = op["id"].as_str().unwrap_or_default().to_string();
        let present = op["state"].as_str() == Some("present");
        if !present {
            takeable += 1;
        }
        let kind = op["kind"].as_str().unwrap_or_default();
        let slot = op["tool"].as_i64().unwrap_or_default();
        // One line an operator can read across: what it is, which pocket, how long, how deep.
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(kind.to_string()).size(t.font_small).strong().color(if present { t.text_dim } else { t.text }));
            ui.label(egui::RichText::new(format!("T{slot}")).size(t.font_small).color(if present { t.text_dim } else { t.accent }));
            ui.label(
                egui::RichText::new(format!(
                    "{:.2} mm · {} · {}",
                    op["depth"].as_f64().unwrap_or(0.0),
                    format!("{} {}", op["passes"].as_u64().unwrap_or(0), solidcraft_ui_text::tr("ui.manufacture_plan_passes")),
                    op["clock"].as_str().unwrap_or_default()
                ))
                .size(t.font_small)
                .color(t.text_dim),
            );
            // The operator's own cutter says so, so a replan is not mistaken for the planner
            // changing its mind.
            if op["tool_source"].as_str() == Some("operator") {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_plan_operator")).size(t.font_small).color(t.warning));
            }
        });
        // Why this operation is here, in the planner's own words.
        ui.label(egui::RichText::new(op["reason"].as_str().unwrap_or_default()).size(t.font_small).color(t.text_dim));
        if present {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_plan_present")).size(t.font_small).color(t.text_dim));
        } else {
            // The tool is a control: the rack's pockets, with the cost each one gives on this very
            // operation beside it. The chip is the engine's answer, not the panel's arithmetic.
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_op_tool")).size(t.font_small).color(t.text_dim));
                for tool in &tools {
                    let other = tool["slot"].as_i64().unwrap_or_default();
                    let on = other == slot;
                    let text = format!("T{other}");
                    let chip = crate::ui_kit::choice_chip(ui, &text, &text, on);
                    crate::scenario::publish_handle(&format!("manufacture:plan{i}:tool{other}"), chip.rect.center());
                    if chip.clicked() && !on {
                        actions.push(Action::PlanTool(id.clone(), other));
                    }
                }
                // The cost of the cutters that are *not* on the row, so a swap is informed: the
                // engine planned each one against this same feature.
                for alt in op["alternatives"].as_array().into_iter().flatten() {
                    let fits = alt["fits"].as_bool().unwrap_or(false);
                    let text = match alt["clock"].as_str() {
                        Some(clock) if fits => format!("T{} {clock}", alt["tool"].as_i64().unwrap_or_default()),
                        _ => format!("T{} ✕", alt["tool"].as_i64().unwrap_or_default()),
                    };
                    let color = if fits { t.text_dim } else { t.warning };
                    let note = alt["why"].as_str().unwrap_or(solidcraft_ui_text::tr("ui.manufacture_plan_alt_fits"));
                    ui.label(egui::RichText::new(text).size(t.font_small).color(color)).on_hover_text(note);
                }
            });
            let take = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_plan_take_one"), crate::ui_kit::Button::Small);
            crate::scenario::publish_handle(&format!("manufacture:plan_take:{id}"), take.rect.center());
            if take.clicked() {
                actions.push(Action::PlanTake(Some(id.clone())));
            }
        }
        ui.add_space(t.space_4);
    }
    if takeable > 1 {
        let all = crate::ui_kit::button(ui, format!("{} ({takeable})", solidcraft_ui_text::tr("ui.manufacture_plan_take_all")), crate::ui_kit::Button::Normal);
        crate::scenario::publish_handle("manufacture:plan_take_all", all.rect.center());
        if all.clicked() {
            actions.push(Action::PlanTake(None));
        }
    }
    // What it could not plan, and why — the list an operator has to be able to argue with. The
    // planner writes `why` for a person: the feature as he would point at it, the cutter he would
    // need, and what would put it in the program. It is printed whole, one feature per line with
    // its sentence under it, never counted.
    if !report.skipped.is_empty() {
        ui.add_space(t.space_8);
        ui.separator();
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_plan_skipped")).size(t.font_small).strong().color(t.warning));
        for (feature, why) in &report.skipped {
            ui.label(egui::RichText::new(format!("• {feature}")).size(t.font_small).strong().color(t.text));
            ui.add(egui::Label::new(egui::RichText::new(why).size(t.font_small).color(t.text_dim)).wrap());
        }
    }
    // Its decisions, the same way: "planned as a pocket on T1" is worth reading even though
    // nothing was refused, and a warning is not a second class of answer.
    if !report.warnings.is_empty() {
        ui.add_space(t.space_8);
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_plan_warnings")).size(t.font_small).strong().color(t.text));
        for warning in &report.warnings {
            ui.add(egui::Label::new(egui::RichText::new(format!("• {warning}")).size(t.font_small).color(t.text_dim)).wrap());
        }
    }
}

/// What the plan card prints besides its operations: the coverage line, every feature the plan
/// refused and the planner's reason, and every decision it wants the operator to know about.
///
/// Separate from the drawing so a unit test can hold it to the planner's own words: the card used
/// to print `2 not planned`, and a count is exactly what this type exists to make impossible to
/// fall back to.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanReport {
    /// `1 of 3 features planned` — the one line that answers "did it do everything?".
    pub coverage: String,
    /// Each refused feature as `(feature, why)`, in the planner's own words.
    pub skipped: Vec<(String, String)>,
    /// Each decision worth knowing, one sentence, as the planner wrote it.
    pub warnings: Vec<String>,
}

/// Read a `cam.plan` answer into the rows the card prints.
pub(super) fn plan_report(plan: &Value) -> PlanReport {
    // A finishing pass is the second half of the pocket it finishes, not a feature of its own:
    // this is `Plan::summary`'s count, kept the same so the panel and the planner's line agree.
    let ops = plan["ops"].as_array().map(Vec::as_slice).unwrap_or_default();
    let planned = ops.iter().filter(|op| op["stage"].as_str() != Some("finish")).count();
    let skipped: Vec<(String, String)> = plan["skipped"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|s| (s["feature"].as_str().unwrap_or_default().to_string(), s["why"].as_str().unwrap_or_default().to_string()))
        .collect();
    let total = planned + skipped.len();
    let coverage = if total == 0 {
        solidcraft_ui_text::tr("ui.manufacture_plan_nothing_to_cut").to_string()
    } else {
        solidcraft_ui_text::format("ui.manufacture_plan_coverage", &[("planned", &planned.to_string()), ("total", &total.to_string())])
    };
    let warnings: Vec<String> = plan["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str().map(str::to_string)).collect();
    PlanReport { coverage, skipped, warnings }
}

/// The mounting-hole form: pick plate holes on the table, say how deep, and which drill cuts them.
///
/// This is the whole of a mounting-hole job — no plan, no face to choose, no region — so it lives
/// beside the operation kinds rather than inside the planner. The ids shown are the ones the
/// engine resolved against the profile, so a hole picked here is a hole the program names.
pub(super) fn bed_holes_form(state: &mut State, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    heading(ui, "ui.manufacture_bed_holes");
    ui.horizontal_wrapped(|ui| {
        let armed = crate::ui_kit::choice_chip(ui, "bed_pick", &solidcraft_ui_text::tr("ui.manufacture_bed_pick"), state.bed_pick);
        crate::scenario::publish_handle("manufacture:bed_pick", armed.rect.center());
        if armed.clicked() {
            state.bed_pick = !state.bed_pick;
        }
        if !state.bed_holes.is_empty() {
            let clear = crate::ui_kit::button(
                ui,
                egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_bed_clear")).size(t.font_small),
                crate::ui_kit::Button::Small,
            );
            crate::scenario::publish_handle("manufacture:bed_clear", clear.rect.center());
            if clear.clicked() {
                state.bed_holes.clear();
            }
        }
    });
    if state.bed_pick {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_bed_picking")).size(t.font_small).color(t.text_dim));
    }
    // Which drill, from the rack: the bit's diameter is the hole's, so it is the one number a
    // mounting-hole job cannot infer from the geometry.
    let drills: Vec<(i64, String, f64)> = state
        .job
        .as_ref()
        .and_then(|j| j["tools"].as_array())
        .map(|tools| {
            tools
                .iter()
                .filter(|tool| tool["type_name"].as_str() == Some("drill"))
                .filter_map(|tool| Some((tool["slot"].as_i64()?, tool["name"].as_str().unwrap_or_default().to_string(), tool["diameter"].as_f64()?)))
                .collect()
        })
        .unwrap_or_default();
    if !drills.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_op_tool")).size(t.font_small).color(t.text_dim));
            let current = state.bed_tool.or_else(|| drills.first().map(|(slot, _, _)| *slot));
            for (slot, name, dia) in &drills {
                let on = Some(*slot) == current;
                let text = format!("T{slot} Ø{dia} {name}");
                let chip = crate::ui_kit::choice_chip(ui, &format!("bed_tool:{slot}"), &text, on);
                crate::scenario::publish_handle(&format!("manufacture:bed_tool:{slot}"), chip.rect.center());
                if chip.clicked() {
                    state.bed_tool = Some(*slot);
                }
            }
        });
    }
    let picked = state.bed_holes.len();
    let ids: Vec<&str> = state.bed_holes.iter().map(|(id, _)| id.as_str()).collect();
    let line = if picked == 0 {
        solidcraft_ui_text::tr("ui.manufacture_bed_none").to_string()
    } else {
        format!("{picked} {} · {}", solidcraft_ui_text::tr("ui.manufacture_bed_selected"), ids.join(", "))
    };
    ui.label(egui::RichText::new(line).size(t.font_small).color(if picked == 0 { t.text_dim } else { t.warning }));
    // One row per hole, in the order they were picked: the id, and a depth that overrides the
    // operation's for that hole only — a fixture does not always land on a flat.
    for (id, depth) in &mut state.bed_holes {
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(id.as_str()).strong().size(t.font_small).color(t.text));
            let hint = solidcraft_ui_text::tr("ui.manufacture_bed_hole_depth");
            let field = ui
                .scope(|ui| {
                    ui.set_max_width(150.0);
                    crate::ui_kit::cell_editor(ui, ui.make_persistent_id(("bed_hole_depth", id.as_str())), depth, hint, false)
                })
                .inner;
            crate::scenario::publish_handle(&format!("manufacture:bed_hole_depth:{id}"), field.rect.center());
        });
    }
}

/// One of an operation's six cut numbers, as the Toolpaths form shows it: the operator's own
/// number, or — while the box is empty — the number the plan will use and the owner it comes from.
///
/// The view exists because an empty box used to be indistinguishable from a zero: the operation
/// looked like it had no speeds at all, and "inherit the cutter's 1000 mm/min" and "run at 0"
/// were the same picture. The number is the engine's own — `cam.job` reports what each cutter was
/// resolved against — so the grey hint is what `operations[].cut` will report after the press,
/// not a second derivation from a library preset.
#[derive(Clone, Debug)]
pub(super) struct CutFieldView {
    /// The message id of the field's own label.
    pub key: &'static str,
    /// The operator's number, exactly as typed. Empty is "inherit".
    pub typed: String,
    /// The number the plan uses while the box is empty, and where it comes from. `None` when the
    /// job has no cutter to ask.
    pub inherited: Option<InheritedCut>,
}

/// The number an empty cut box runs at, and its owner: the cutter's own resolved number (`T1`),
/// or the job's answer for a number no cutter carries (`stock to leave`).
#[derive(Clone, Debug)]
pub(super) struct InheritedCut {
    /// The number, formatted as the operation card prints it: `1000`, `3.00`, `0.45`.
    pub value: String,
    /// The ATC slot whose own number this is, as `T1`; `None` for the job's answer.
    pub tool: Option<String>,
}

impl CutFieldView {
    /// The hint an empty box draws: `1000 (from T1)`, greyed. `None` when the box holds a number
    /// — an override prints in the box itself, so nothing is labelled inherited — and when the
    /// job has no cutter to ask.
    pub(super) fn hint(&self) -> Option<String> {
        if !self.typed.trim().is_empty() {
            return None;
        }
        let inherited = self.inherited.as_ref()?;
        Some(match inherited.tool.as_deref() {
            Some(tool) => solidcraft_ui_text::format("ui.manufacture_cut_inherited", &[("value", inherited.value.as_str()), ("tool", tool)]),
            None => solidcraft_ui_text::format("ui.manufacture_cut_inherited_job", &[("value", inherited.value.as_str())]),
        })
    }
}

/// The ATC slot the operation the form will add runs with: the cutter the form names for a cone
/// operation, a deburr or a plate drill, and the job's first cutter for everything else — the same
/// choice `cam.toolpath.add` makes when the request names no `tool`.
pub(super) fn next_cutter_slot(state: &State) -> Option<i64> {
    let job = state.job.as_ref()?;
    let tools = job["tools"].as_array()?;
    let chosen = match state.op {
        Op::Engrave | Op::VCarve => state.cone_tool,
        Op::Deburr => state.deburr_tool,
        // A surface pass names its cutter on its own form; the ball it lists first is not
        // necessarily the job's first pocket.
        Op::Waterline | Op::Parallel | Op::Pencil | Op::Rough3D => state.finish_tool,
        // The Add button sends `bed_tool` (or the first drill in the rack) for a plate drill, and
        // nothing for a drill of the part's own holes — which the engine plans on the first tool.
        Op::Drill if !state.bed_holes.is_empty() => {
            state.bed_tool.or_else(|| tools.iter().find(|t| t["type_name"].as_str() == Some("drill")).and_then(|t| t["slot"].as_i64()))
        }
        _ => None,
    };
    chosen.or_else(|| tools.first().and_then(|t| t["slot"].as_i64()))
}

/// The six cut fields as the form draws them for the operation it is about to add, with the
/// numbers an empty box will use.
///
/// `slot` is the cutter that operation will run with (see [`next_cutter_slot`]); its numbers are
/// `cam.job`'s `tools[]`, which are exactly what `cam.toolpath.add` plans an operation with when
/// the request gives it no cut field of its own. Formatting matches the operation card's own line
/// — `12000 rpm · 1000/200 mm/min · down 3.00 · over 0.45 mm` — so the two cannot read differently.
pub(super) fn cut_field_views(job: &Value, form: &OpForm, slot: Option<i64>) -> [CutFieldView; 6] {
    let tools = job["tools"].as_array();
    let tool = tools.and_then(|tools| match slot {
        Some(slot) => tools.iter().find(|t| t["slot"].as_i64() == Some(slot)),
        None => tools.first(),
    });
    let from = tool.and_then(|t| t["slot"].as_i64()).map(|slot| format!("T{slot}"));
    let number = |key: &str, places: usize| -> Option<InheritedCut> {
        let value = tool?[key].as_f64().filter(|v| v.is_finite())?;
        Some(InheritedCut { value: format!("{value:.places$}"), tool: from.clone() })
    };
    [
        CutFieldView { key: "ui.manufacture_op_feed", typed: form.feed.clone(), inherited: number("feed", 0) },
        CutFieldView { key: "ui.manufacture_op_plunge", typed: form.plunge.clone(), inherited: number("plunge", 0) },
        CutFieldView { key: "ui.manufacture_op_rpm", typed: form.rpm.clone(), inherited: number("rpm", 0) },
        CutFieldView { key: "ui.manufacture_op_stepdown", typed: form.stepdown.clone(), inherited: number("stepdown", 2) },
        CutFieldView { key: "ui.manufacture_op_stepover", typed: form.stepover.clone(), inherited: number("stepover", 2) },
        // **Zero is a real answer here, and an inherited one.** No cutter carries a stock to
        // leave: an operation that says nothing leaves the wall where the planner puts it, so the
        // box says `0.00 (from the job)` rather than staying blank and looking unreachable.
        CutFieldView {
            key: "ui.manufacture_op_stock_to_leave",
            typed: form.stock_to_leave.clone(),
            inherited: Some(InheritedCut { value: "0.00".to_string(), tool: None }),
        },
    ]
}

/// One cut number's box: its label, the operator's number, and the greyed inherited value while
/// it is empty.
///
/// It publishes the same handle `labelled` did (`manufacture:field:op_feed` and its neighbours),
/// so a script that typed a number into this form before this change still finds the box.
fn cut_field(ui: &mut egui::Ui, key: &str, value: &mut String, inherited: Option<String>) {
    let t = solidcraft_theme::Tokens::get();
    ui.label(egui::RichText::new(solidcraft_ui_text::tr(key)).size(t.font_small).color(t.text_dim));
    // The kit's editor paints the hint in the weak text colour, so an inherited number is
    // visually not the operator's own without a second colour to maintain.
    let hint = inherited.unwrap_or_default();
    let field = crate::ui_kit::cell_editor(ui, ui.make_persistent_id(key), value, &hint, false);
    crate::scenario::publish_handle(&format!("manufacture:field:{}", key.trim_start_matches("ui.manufacture_")), field.rect.center());
}

pub(super) fn toolpaths(state: &mut State, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
    let t = solidcraft_theme::Tokens::get();
    let Some(job) = state.job.clone() else {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_no_job")).size(t.font_small).color(t.text_dim));
        return;
    };
    plan_card(state, ui, actions, &job);
    ui.separator();
    // **The chooser folds inside the panel.** A `horizontal_wrapped` run laid out inside the panel's
    // scroll area measures itself against a width the scroll area does not really have, so it keeps
    // every chip on one line and the last few — `Pencil`, `Roughing` — land past the window's right
    // edge, where a click at the point they name is a click on nothing. Bound the row by the room it
    // will be painted in (the same rule the rack's row follows), so a chip is where it is drawn.
    let room = ui.clip_rect().right() - ui.cursor().left() - t.space_8;
    ui.scope(|ui| {
        if room.is_finite() && room > 0.0 {
            ui.set_max_width(room);
        }
        ui.horizontal_wrapped(|ui| {
            for op in Op::ALL {
                let tab = crate::ui_kit::choice_chip(ui, op.id(), &solidcraft_ui_text::tr(op.label()), state.op == op);
                crate::scenario::publish_handle(&format!("manufacture:kind:{}", op.id()), tab.rect.center());
                if tab.clicked() {
                    state.op = op;
                }
            }
        });
    });
    if state.op.follows_path() {
        trace_form(state, ui);
    }
    // **The two cone operations ask for their own numbers.** An engrave's depth follows from the
    // groove width it is given and a V-carve's from the region it fills, so neither has a depth row
    // (`wants_depth` is false for both) — this form is what takes that row's place.
    if state.op.cuts_cone() {
        cone_form(state, ui, &job);
    }
    // **A deburr asks for the break, not a depth**, and for the rims the cut left — which is the
    // geometry the engine reads off the stock rather than a region this form could offer.
    if state.op == Op::Deburr {
        deburr_form(state, ui, &job);
    }
    // **A rest pass has no region and no depth to ask for.** Its region is the material the
    // reference cutter's reach leaves standing — derived, not drawn — and its floor is the one the
    // row it finishes cut to; the form asks for the threshold, the source and that cutter instead.
    if state.op == Op::Rest {
        rest_form(state, ui, &job);
    }
    // **Waterline, raster and pencil follow the part's own surface.** Their forms ask for the
    // cutter, the cell the surface is read at, and whichever of the cut numbers governs that pass;
    // the floor is the depth box every cutting operation shares.
    if state.op.follows_surface() {
        finish_form(state, ui, &job);
    }
    if state.op.wants_depth() {
        let available = job["depth_available"].as_f64().unwrap_or(0.0);
        if state.depth.trim().is_empty() && available > 0.0 {
            state.depth = format!("{available:.2}");
        }
        labelled(ui, "ui.manufacture_depth", &mut state.depth);
    }
    // A drill of the machine's plate: the holes are picked on the table, not on the part, so the
    // selection and the bit that cuts it are the two things this operation needs.
    if state.op == Op::Drill {
        bed_holes_form(state, ui);
    }
    // What this operation runs at, when it is not what the job runs at: a pocket that has to
    // step down 0.5 mm in a corner, or a finishing contour at half the feed. Blank is the cutter's
    // number, which is what every operation has always run at — and the box now says which
    // cutter, and at what, instead of looking like an operation with no speeds at all.
    heading(ui, "ui.manufacture_op_numbers");
    let cut = cut_field_views(&job, &state.op_form, next_cutter_slot(state));
    let boxes = [
        &mut state.op_form.feed,
        &mut state.op_form.plunge,
        &mut state.op_form.rpm,
        &mut state.op_form.stepdown,
        &mut state.op_form.stepover,
        &mut state.op_form.stock_to_leave,
    ];
    for (view, value) in cut.iter().zip(boxes) {
        cut_field(ui, view.key, value, view.hint());
    }
    // Air, vacuum or the external port: a switch on this operation, not a rule in the post. The
    // chip that is lit is what will be added — for aluminium and plastics that is `air`, which is
    // the one default an operator is most likely to want and the one he must be able to see.
    let default_coolant = coolant_default(job["material"].as_str().unwrap_or("aluminum_6061"));
    let current_coolant = state.op_coolant.clone().unwrap_or_else(|| default_coolant.to_string());
    if let Some(word) = coolant_chips(ui, &current_coolant, "manufacture:next_coolant") {
        state.op_coolant = Some(word.to_string());
    }
    if default_coolant == "air" && state.op_coolant.is_none() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_coolant_default_air")).size(t.font_small).color(t.text_dim));
    }
    // A pocket is rarely on the face the job was built from, and a through profile needs its
    // holding tabs: both are the engine's business now, so the form has to be able to say them.
    labelled(ui, "ui.manufacture_face_index", &mut state.face_index);
    // Stacked, not in a row: each field asks for the panel's full width, and three of those side
    // by side collapse to nothing in a 360 point panel.
    if state.op == Op::Contour {
        labelled(ui, "ui.manufacture_tabs_count", &mut state.tabs_count);
        labelled(ui, "ui.manufacture_tabs_width", &mut state.tabs_width);
        labelled(ui, "ui.manufacture_tabs_height", &mut state.tabs_height);
    }
    ui.add_space(t.space_8);
    ui.separator();
    let ops = job["operations"].as_array().cloned().unwrap_or_default();
    if ops.is_empty() {
        ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_no_toolpath")).size(t.font_small).color(t.text_dim));
        return;
    }
    // **What the program costs in tool changes** — the number the ordering pass exists to bring
    // down, shown before the rows it is about. Every ATC call is a chance to seat the wrong tool,
    // run a stale length offset, drop a pull-stud or trip the carousel: an operator deciding
    // whether to spend one deserves to see how many he is spending.
    let changes = job["totals"]["tool_changes"].as_u64().unwrap_or(0);
    let pinned = state.order_pinned;
    ui.horizontal_wrapped(|ui| {
        ui.label(
            egui::RichText::new(format!(
                "{} · {} {}",
                solidcraft_ui_text::tr("ui.manufacture_order_now"),
                changes,
                solidcraft_ui_text::tr("ui.manufacture_tool_changes")
            ))
            .size(t.font_small)
            .strong()
            .color(if changes <= 1 { t.accent } else { t.text }),
        );
        if pinned {
            // The rows were moved by hand. The panel says so where the order is, and the button
            // that would re-sort them is not offered as a casual press: the operator asks for the
            // grouped order in so many words, which is what `force` is.
            ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_order_pinned")).size(t.font_small).color(t.warning))
                .on_hover_text(solidcraft_ui_text::tr("ui.manufacture_order_pinned_hint"));
        }
        let group = crate::ui_kit::button(ui, solidcraft_ui_text::tr("ui.manufacture_group_cutter"), crate::ui_kit::Button::Small);
        crate::scenario::publish_handle("manufacture:order", group.rect.center());
        if group.clicked() {
            // A job nobody moved is grouped on the press. A job the operator ordered by hand is
            // only *read* on the press — the sentence under the rows says what grouping would
            // cost — and a second press, with the count in front of him, takes it.
            actions.push(Action::Order { apply: true, force: pinned });
        }
        if let Some(note) = state.order_note.clone() {
            ui.label(egui::RichText::new(note).size(t.font_small).color(t.text_dim));
        }
    });
    let mut remove = None;
    let mut shift = None;
    let mut retool = None;
    let mut clear_region: Option<String> = None;
    let mut coolant_change: Option<(String, String)> = None;
    // The parameters one card's editor posted, by the operation's id (`cam.toolpath.set`).
    let mut set_op: Option<(String, Value)> = None;
    // The deburr whose **Check the edges** was pressed, by id (`cam.verify`).
    let mut check_edges: Option<String> = None;
    // The operation the viewport binds a picked loop to: read once, so the card's closure holds a
    // copy instead of a borrow of the panel's state.
    let current_id = state.current_op.clone();
    let mut pick_current: Option<String> = None;
    // Every pocket the job holds, for the picker on each card.
    let tools = job["tools"].as_array().cloned().unwrap_or_default();
    let count = ops.len();
    // The depths each operation's passes stand at, from the motion this page holds. Read once,
    // before the rows are drawn: a row's summary is where an operator decides about a V-carve, and
    // the count is the engine's own moves rather than the plan's sentence about them.
    let depth_rows: Vec<Option<DepthSummary>> = ops
        .iter()
        .map(|op| {
            depth_summary(
                state.path.as_ref(),
                op["id"].as_str().unwrap_or_default(),
                op["tabs"]["top_z"].as_f64(),
                op["cut"]["stepdown"].as_f64().unwrap_or(0.0),
            )
        })
        .collect();
    for (i, op) in ops.iter().enumerate() {
        egui::Frame::new().inner_margin(t.space_8).fill(t.panel_header).corner_radius(t.radius_sm).show(ui, |ui| {
            ui.horizontal(|ui| {
                let kind = op["op"].as_str().unwrap_or_default();
                let name = format!("{} · {}", kind_label(kind), op["id"].as_str().unwrap_or_default());
                let current = current_id.as_deref() == Some(op["id"].as_str().unwrap_or_default());
                // The card's name is a button: the operation it lights up is the one the viewport
                // binds a picked loop to, so choosing which operation to narrow is a click here
                // rather than a decision the panel makes behind the operator's back.
                let look = if current { crate::ui_kit::Button::SmallSelected } else { crate::ui_kit::Button::Ghost };
                let title = crate::ui_kit::button(ui, egui::RichText::new(name).strong(), look);
                crate::scenario::publish_handle(&format!("manufacture:op{}", i), title.rect.center());
                if let Some(id) = op["id"].as_str() {
                    crate::scenario::publish_handle(&format!("manufacture:opid:{id}"), title.rect.center());
                }
                if title.clicked() && !current {
                    pick_current = op["id"].as_str().map(str::to_string);
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if crate::ui_kit::button(ui, "✕", crate::ui_kit::Button::Small).clicked() {
                        remove = Some(i);
                    }
                    // The run order is the order of this list, and a pocket before or after a
                    // facing pass is a real decision, so the list is what moves it.
                    if i + 1 < count {
                        let down = crate::ui_kit::button(ui, "↓", crate::ui_kit::Button::Small);
                        crate::scenario::publish_handle(&format!("manufacture:op{i}:down"), down.rect.center());
                        if down.clicked() {
                            shift = Some((i, 1));
                        }
                    }
                    if i > 0 {
                        let up = crate::ui_kit::button(ui, "↑", crate::ui_kit::Button::Small);
                        crate::scenario::publish_handle(&format!("manufacture:op{i}:up"), up.rect.center());
                        if up.clicked() {
                            shift = Some((i, -1));
                        }
                    }
                });
            });
            ui.label(
                egui::RichText::new(format!(
                    "{} · {} {} · {} {:.1} mm",
                    op["clock"].as_str().unwrap_or_default(),
                    solidcraft_ui_text::tr("ui.manufacture_segments"),
                    op["segments"].as_u64().unwrap_or(0),
                    solidcraft_ui_text::tr("ui.manufacture_cut"),
                    op["cut_mm"].as_f64().unwrap_or(0.0),
                ))
                .size(t.font_small)
                .color(t.text_dim),
            );
            ui.label(
                egui::RichText::new(format!(
                    "{} {:.0} rpm · {:.0}/{:.0} mm/min · {} {:.2} · {} {:.2} mm",
                    solidcraft_ui_text::tr("ui.manufacture_op_rpm_short"),
                    op["cut"]["rpm"].as_f64().unwrap_or(0.0),
                    op["cut"]["feed"].as_f64().unwrap_or(0.0),
                    op["cut"]["plunge"].as_f64().unwrap_or(0.0),
                    solidcraft_ui_text::tr("ui.manufacture_stepdown_short"),
                    op["cut"]["stepdown"].as_f64().unwrap_or(0.0),
                    solidcraft_ui_text::tr("ui.manufacture_stepover_short"),
                    op["cut"]["stepover"].as_f64().unwrap_or(0.0),
                ))
                .size(t.font_small)
                .color(t.text_dim),
            );
            // **The span the cut runs over**: where the material it cuts starts, to its floor. Not
            // the job row's `min_z … max_z`, which pairs the floor with the height the machine
            // retracts to (10.00 mm above the blank on a through contour) — a range that spans
            // nothing the cutter cuts.
            let depths = depth_rows.get(i).copied().flatten();
            let (top, floor) =
                depths.map_or_else(|| (op["face_z"].as_f64().unwrap_or(0.0), op["min_z"].as_f64().unwrap_or(0.0)), |d| (d.top, d.floor));
            ui.label(egui::RichText::new(format!("Z {top:.2} … {floor:.2} mm")).size(t.font_small).color(t.text_dim));
            // **How many passes the operation makes.** A V-carve's passes are one level each,
            // derived from the region's own width where the cone enters — the `Z … …` range above
            // hides that a dozen separate levels are cut, which is the whole difference between a
            // carve and a trench. A through contour is the other trap: the path also lifts over
            // its holding tabs, so the heights it feeds at outnumber the passes it makes. The
            // count is the passes, and the tab bridge the program crosses is named beside it.
            if let Some(d) = depths.filter(|d| {
                // A raster's and a pencil's motion feeds at a different Z on every row or line:
                // counting those heights as "levels" would print a pass count that is the surface's
                // resolution, not the passes the program makes. A waterline really cuts levels.
                (d.levels > 1 || d.tab_z.is_some()) && !matches!(op["op"].as_str().unwrap_or_default(), "parallel" | "pencil")
            }) {
                let mut line = format!("{} {}", d.levels, solidcraft_ui_text::tr("ui.manufacture_z_levels"));
                if let Some(z) = d.tab_z {
                    line.push_str(&format!(" ({})", solidcraft_ui_text::format("ui.manufacture_z_tab", &[("z", &format!("{z:.2}"))])));
                }
                line.push_str(&format!(" · {:.2} … {:.2} mm", d.top, d.floor));
                ui.label(egui::RichText::new(line).size(t.font_small).color(t.text_dim));
            }
            // Where on its face this operation cuts. A whole-face operation says so; a narrowed one
            // names the loops it takes, which is the thing a caller asserts rather than infers from
            // the picture (`cam.job` reports the same words).
            let region = &op["region"];
            // A trace cuts no area at all, so its region would read "whole face" — the opposite of
            // what it does. It says what it follows instead: the pieces, their length and the side
            // of the line the cutter runs on.
            let traced = op.get("path").filter(|p| p.is_object());
            // A surface pass is not narrowed by a region at all: it follows the part from one end
            // to the other, and its "whole face" is the whole **surface**, which is what the row
            // says. (The engine reports the job's region for it because it has none of its own.)
            let surface_pass = matches!(op["op"].as_str().unwrap_or_default(), "waterline" | "parallel" | "pencil" | "rough3d");
            let where_on_face = if surface_pass {
                solidcraft_ui_text::tr("ui.manufacture_region_surface").to_string()
            } else {
                match traced {
                    Some(path) => trace_row(path),
                    None => match region["kind"].as_str().unwrap_or("face") {
                        "bed_holes" => {
                            let ids: Vec<String> =
                                op["bed_holes"].as_array().into_iter().flatten().filter_map(|h| h["id"].as_str()).map(str::to_string).collect();
                            format!("{} {}", solidcraft_ui_text::tr("ui.manufacture_bed_holes"), ids.join(", "))
                        }
                        "loops" => {
                            let loops: Vec<String> =
                                region["loops"].as_array().into_iter().flatten().filter_map(Value::as_u64).map(|n| n.to_string()).collect();
                            format!("{} {}", solidcraft_ui_text::tr("ui.manufacture_region_loops"), loops.join(", "))
                        }
                        "polygon" => {
                            format!("{} {:.1} mm²", solidcraft_ui_text::tr("ui.manufacture_region_polygon"), region["area"].as_f64().unwrap_or(0.0))
                        }
                        // A drawing: the engine has already resolved its closed profiles into the loops
                        // the cutter follows, so the row says how many of them the cut is made of. The
                        // sketch's id is not in `cam.job`'s region; the count is what says the lettering
                        // reached the plan at all rather than an empty sketch that resolved to nothing.
                        "sketch" => {
                            let loops = region["loops"].as_array().map_or(0, Vec::len);
                            solidcraft_ui_text::format("ui.manufacture_region_sketch", &[("loops", &loops.to_string())])
                        }
                        // A rest pass's region is derived from the material a reference cutter could
                        // not reach, so the row says the area it finished rather than a boundary the
                        // operator picked — there is no boundary to name.
                        "rest" => {
                            solidcraft_ui_text::format("ui.manufacture_region_rest", &[("area", &format!("{:.1}", region["area"].as_f64().unwrap_or(0.0)))])
                        }
                        _ => solidcraft_ui_text::tr("ui.manufacture_region_face").to_string(),
                    },
                }
            };
            let kind = region["kind"].as_str().unwrap_or("face");
            // A region that is not the whole face is what the accent is for. A sketch is one: it is
            // narrower than the face by construction, and the card says so in the accent colour so a
            // lettering row reads differently from a face-wide pocket.
            let narrowed = traced.is_none() && matches!(kind, "loops" | "polygon" | "sketch");
            // ... but only a choice of the face's loops or a drawn boundary has a "whole face" to go
            // back to. A cone operation's region *is* the drawing, and clearing it would leave the
            // engine no line to follow at all, so that way back is not offered for it.
            let revertible = matches!(kind, "loops" | "polygon");
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new(where_on_face).size(t.font_small).color(if narrowed { t.accent } else { t.text_dim }));
                // The way back to the whole face, on the card rather than only on the canvas: a
                // click that binds a loop is one thing, and undoing it should not need another
                // click somewhere on the drawing.
                if narrowed {
                    let op_id = op["id"].as_str().unwrap_or_default().to_string();
                    if revertible {
                        let back = crate::ui_kit::button(
                            ui,
                            egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_region_whole")).size(t.font_small),
                            crate::ui_kit::Button::Small,
                        );
                        crate::scenario::publish_handle(&format!("manufacture:region_face:{op_id}"), back.rect.center());
                        if back.clicked() {
                            clear_region = Some(op_id);
                        }
                    }
                }
            });
            // **The cell the pass was planned at, on its card.** A surface pass's whole error is
            // the two tolerances: the cell (how truly it can follow the part) and, on a raster,
            // the cusp the stepover leaves. The cell is drawn here from the document — a reopened
            // job shows the accuracy it was bought at rather than the build's default — and the
            // cusp and the material left standing are in the notes below, where the report wrote
            // them. `cell` is absent on a pass that never chose one, and the note then says the
            // default it was planned on.
            if surface_pass && let Some(cell) = op["cell"].as_f64().filter(|c| c.is_finite() && *c > 0.0) {
                let line = ui.add(
                    egui::Label::new(
                        egui::RichText::new(solidcraft_ui_text::format("ui.manufacture_surface_cell", &[("cell", &format!("{cell:.3}"))]))
                            .size(t.font_small)
                            .color(t.accent),
                    )
                    .wrap(),
                );
                crate::scenario::publish_handle(&format!("manufacture:op{i}:cell"), line.rect.center());
            }
            // **A rest pass's own numbers.** Which row it finishes, the threshold it was given,
            // and the cutter whose reach left the material; then the four areas the derivation
            // measured — what stands, what this pass cuts, what of that a cutter of its size can
            // square, and what lies in corners too narrow for it. The note says the same thing in
            // a sentence; the numbers are what an operator can check a pass against before it is
            // posted, and the corner area is material no cut of this size will take.
            if let Some(rest) = op.get("rest").filter(|rest| rest.is_object()) {
                let source = match rest["source"].as_str().unwrap_or("previous") {
                    "stock" => solidcraft_ui_text::tr("ui.manufacture_rest_source_stock"),
                    _ => solidcraft_ui_text::tr("ui.manufacture_rest_source_previous"),
                };
                ui.label(
                    egui::RichText::new(solidcraft_ui_text::format(
                        "ui.manufacture_rest_used",
                        &[
                            ("source", source),
                            ("threshold", &format!("{:.2}", rest["threshold"].as_f64().unwrap_or(0.0))),
                            ("reference", rest["reference"].as_str().unwrap_or("")),
                        ],
                    ))
                    .size(t.font_small)
                    .color(t.text_dim),
                );
                let area = |name: &str| format!("{:.2}", rest[name].as_f64().unwrap_or(0.0));
                let areas = ui.add(
                    egui::Label::new(
                        egui::RichText::new(solidcraft_ui_text::format(
                            "ui.manufacture_rest_areas",
                            &[
                                ("remove", &area("remove_area")),
                                ("cut", &area("cut_area")),
                                ("square", &area("square_area")),
                                ("corner", &area("corner_area")),
                            ],
                        ))
                        .size(t.font_small)
                        .color(t.text),
                    )
                    .wrap(),
                );
                crate::scenario::publish_handle(&format!("manufacture:op{i}:rest_areas"), areas.rect.center());
                // What the threshold deliberately left standing. It is a decision the operator
                // made, not a finding, so it is drawn dim rather than in the warning colour.
                let thin = rest["ignored_thin_area"].as_f64().unwrap_or(0.0);
                let narrow = rest["ignored_narrow_area"].as_f64().unwrap_or(0.0);
                if thin > 0.0 || narrow > 0.0 {
                    ui.label(
                        egui::RichText::new(solidcraft_ui_text::format(
                            "ui.manufacture_rest_ignored",
                            &[("thin", &format!("{thin:.2}")), ("narrow", &format!("{narrow:.2}"))],
                        ))
                        .size(t.font_small)
                        .color(t.text_dim),
                    );
                }
            }
            // **What the plan has to say about this operation.** An engrave's groove, a V-carve's
            // depth range and — the reason this is printed whole — the parts of a region the bit
            // could not reach. A finding is drawn in the warning colour: a row that cut less than
            // the drawing asked for and said nothing is the failure this line exists to prevent.
            for (n, note) in op["notes"].as_array().into_iter().flatten().filter_map(Value::as_str).enumerate() {
                let color = if note_is_finding(note) { t.warning } else { t.text_dim };
                let line = ui.add(egui::Label::new(egui::RichText::new(note).size(t.font_small).color(color)).wrap());
                // A handle on the sentence itself, so a script can bring the card far enough onto
                // the screen to read it: a label below the fold has a node and no ink, and the
                // colour it is drawn in is the whole point of the finding.
                crate::scenario::publish_handle(&format!("manufacture:op{i}:note:{n}"), line.rect.center());
            }
            // **A deburr's bevel, measured where it was cut.** `cam.verify` simulates the program
            // and says what the pass really left on the stock — the bevel on each rim, and every
            // rim whose arris is still square because the bit's flank ran out. It is a press and
            // not a poll (it simulates the whole program), and what it finds about an unfinished
            // edge is drawn in the warning colour: the part is whole, the pass is not done.
            if op["op"].as_str() == Some("deburr") {
                let deburred = op["id"].as_str().unwrap_or_default().to_string();
                let press = crate::ui_kit::button(
                    ui,
                    egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_deburr_check")).size(t.font_small),
                    crate::ui_kit::Button::Small,
                );
                crate::scenario::publish_handle(&format!("manufacture:op{i}:check_edges"), press.rect.center());
                if press.clicked() {
                    check_edges = Some(deburred.clone());
                }
                if let Some(found) = state.edges_check.as_ref().filter(|found| found.op == deburred) {
                    for line in &found.said {
                        ui.add(egui::Label::new(egui::RichText::new(line).size(t.font_small).color(t.text_dim)).wrap());
                    }
                    for (rim, words) in &found.left {
                        let line = ui.add(
                            egui::Label::new(
                                egui::RichText::new(format!("{} — {words}", solidcraft_ui_text::tr("ui.manufacture_deburr_left")))
                                    .size(t.font_small)
                                    .color(t.warning),
                            )
                            .wrap(),
                        );
                        crate::scenario::publish_handle(&format!("manufacture:op{i}:edge_left:{rim}"), line.rect.center());
                    }
                }
            }
            // The cutter this operation runs with, and the pockets it could run in: a card that
            // named no tool would leave the program's `M6` to be found in the post.
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_op_tool")).size(t.font_small).color(t.text_dim));
                let current = op["slot"].as_i64().unwrap_or_default();
                for tool in &tools {
                    let slot = tool["slot"].as_i64().unwrap_or_default();
                    let on = slot == current;
                    // **The shape, where the cutter has a point.** `type_name` is `flat` for a V-bit
                    // (it is `cam-core`'s planning type), so a chip that named only the slot could
                    // not tell a chamfer mill from the flat beside it. The setup's own word for the
                    // shape is what makes the cutter an engrave can run with visible on the card.
                    let shape = tool["shape"].as_str().unwrap_or_default();
                    // A ball is the third shape a bevel can be cut with, so it is named too: a
                    // deburr's card has to say which of the rack's cutters makes the break.
                    let text = if matches!(shape, "engraving" | "chamfer" | "ball") {
                        format!("T{slot} {} · {shape}", tool["name"].as_str().unwrap_or_default())
                    } else {
                        format!("T{slot} {}", tool["name"].as_str().unwrap_or_default())
                    };
                    let chip = crate::ui_kit::choice_chip(ui, &format!("op_tool:{slot}"), &text, on);
                    crate::scenario::publish_handle(&format!("manufacture:op{i}:tool{slot}"), chip.rect.center());
                    if chip.clicked() && !on {
                        retool = Some((op["id"].as_str().unwrap_or_default().to_string(), slot));
                    }
                }
            });
            // Air, vacuum, the external port or nothing, for this operation alone. Shown on every
            // card, not only where it is on: an operation that runs dry on a material that wants
            // air is the one an operator has to see before clamping the blank.
            let cooling = op["coolant"].as_str().unwrap_or("off");
            if let Some(word) = coolant_chips(ui, cooling, &format!("manufacture:op{i}")) {
                coolant_change = Some((op["id"].as_str().unwrap_or_default().to_string(), word.to_string()));
            }
            if cooling == "off" && default_coolant != "off" {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_coolant_dry")).size(t.font_small).color(t.warning));
            }
            // **The operation's own choices, opened on the card.** `entry`, the leads and the
            // literal blocks are per-operation in the engine and had no control here at all, so a
            // program that needed a `M491` round its probe was a program the operator had to
            // hand-edit — and a hand-edited program is not the one that was checked.
            let op_id = op["id"].as_str().unwrap_or_default().to_string();
            let open = state.edit_op.as_deref() == Some(op_id.as_str());
            let label = if open { "ui.manufacture_op_edit_close" } else { "ui.manufacture_op_edit" };
            let toggle = crate::ui_kit::button(
                ui,
                egui::RichText::new(solidcraft_ui_text::tr(label)).size(t.font_small),
                crate::ui_kit::Button::Small,
            );
            crate::scenario::publish_handle(&format!("manufacture:op{i}:edit"), toggle.rect.center());
            if toggle.clicked() {
                if open {
                    state.edit_op = None;
                    state.edit_reveal = None;
                } else {
                    state.edit_op = Some(op_id.clone());
                    state.edit = OpEdit::of(op);
                    // The form is drawn from this frame's click on the next one. It lands wherever
                    // the card happens to be, which on a job with a few rows is below the fold: the
                    // scroll below puts it in front of the operator on the frame it appears.
                    state.edit_reveal = Some(op_id.clone());
                }
            }
            if open {
                let editor_top = ui.cursor().min;
                // A helix needs an area to spiral down in: only a pocket or an adaptive pass has
                // one, so the chip is drawn only where the engine will take it.
                let helix = matches!(op["op"].as_str().unwrap_or_default(), "pocket" | "adaptive");
                let follows = op.get("path").is_some_and(serde_json::Value::is_object);
                if let Some(params) = op_edit_form(&mut state.edit, ui, &format!("manufacture:op{i}"), helix, follows) {
                    match params {
                        Ok(p) => set_op = Some((op_id.clone(), p)),
                        Err(e) => state.error = Some(e),
                    }
                }
                if state.edit_reveal.as_deref() == Some(op_id.as_str()) {
                    state.edit_reveal = None;
                    let band = ui.max_rect();
                    ui.scroll_to_rect(
                        egui::Rect::from_min_max(egui::pos2(band.left(), editor_top.y), egui::pos2(band.right(), ui.cursor().min.y)),
                        Some(egui::Align::Min),
                    );
                }
            }
            // A drill only plunges, so an operation that cuts sideways cannot run on one: the
            // panel says it where the picker is, not only when the command refuses the post.
            if let Some(tool) = tools.iter().find(|tool| tool["slot"].as_i64() == op["slot"].as_i64())
                && tool["type_name"].as_str() == Some("drill")
                && !matches!(op["op"].as_str().unwrap_or_default(), "drill" | "bore")
            {
                ui.label(egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_drill_sideways")).size(t.font_small).color(t.warning));
            }
        });
        ui.add_space(t.space_4);
    }
    if let Some(i) = remove {
        actions.push(Action::Remove(i));
    }
    if let Some(id) = pick_current {
        state.current_op = Some(id);
    }
    if let Some((i, delta)) = shift {
        actions.push(Action::Move(i, delta));
    }
    if let Some((id, slot)) = retool {
        actions.push(Action::Retool(id, slot));
    }
    if let Some((id, word)) = coolant_change {
        actions.push(Action::Coolant(id, word));
    }
    if let Some((id, params)) = set_op {
        actions.push(Action::Set(id, params));
    }
    if let Some(id) = check_edges {
        actions.push(Action::CheckEdges(id));
    }
    if let Some(id) = clear_region {
        actions.push(Action::ClearRegion(id));
    }
    ui.separator();
    let totals = &job["totals"];
    detail(ui, "ui.manufacture_total_time", totals["clock"].as_str().unwrap_or_default());
    // What the corners, ramps and reversals add over length ÷ feed, beside the clock they were
    // added to: an operator deciding whether to reorder a raster should see that cost, and a
    // straight cut (whose corner cost rounds to nothing) prints no row at all rather than `0s`.
    let corner = totals["corner_clock"].as_str().unwrap_or_default();
    if !corner.is_empty() {
        detail(ui, "ui.manufacture_total_corner", corner);
    }
    detail(ui, "ui.manufacture_total_cut", &format!("{:.1} mm", totals["cut_mm"].as_f64().unwrap_or(0.0)));
    detail(
        ui,
        "ui.manufacture_z_range",
        &format!("{:.2} … {:.2} mm", totals["min_z"].as_f64().unwrap_or(0.0), totals["max_z"].as_f64().unwrap_or(0.0)),
    );
    // The number above is a model of the planner, not a measurement of the machine: say which
    // planner it assumed, where those numbers came from, and what length ÷ feed would have said.
    let basis = totals["estimate_basis"].as_str().unwrap_or_default();
    if !basis.is_empty() {
        let t = solidcraft_theme::Tokens::get();
        ui.add(egui::Label::new(egui::RichText::new(basis).size(t.font_small).color(t.text_dim)).wrap());
    }
}
