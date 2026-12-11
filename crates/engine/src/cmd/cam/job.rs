//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

/// Whether `cam.job.create`'s parameters describe a cutter of their own.
///
/// The single-cutter fields are a *new* setup: a caller who names a diameter, a flute count, a
/// shank, a shape or a spindle speed is describing the cutter they just mounted, and that
/// description replaces the rack rather than merging with it. A job that names none of them asks
/// for a job, not a cutter — and keeps the rack the machine already holds (see
/// [`inherited_rack`]). The cut numbers (`feed`, `plunge`, `stepdown`, `stepover`) are not on this
/// list: they reach every inherited cutter as the job's own fallback, which is exactly what they
/// are for.
fn names_a_cutter(q: &CamJobParams) -> bool {
    q.tool_number.is_some()
        || q.tool_diameter.is_some()
        || q.shank.is_some()
        || q.flutes.is_some()
        || q.flute_length.is_some()
        || q.overall_length.is_some()
        || q.tip_angle.is_some()
        || q.corner_radius.is_some()
        || q.tip_diameter.is_some()
        || q.kind.is_some()
        || q.rpm.is_some()
}

/// The rack the session's job already holds, as `cam.job.create` parameters.
///
/// The flute count and the two lengths ride across unchanged — they are facts about the cutter in
/// the pocket, and nothing about a new blank changes them. The numbers a row runs at are *not* a
/// fact about the cutter: they were derived from the material the row was resolved for. A job on
/// the same material derives the same numbers again, so the row keeps what it had (including one
/// the operator typed); a job on another material must not keep them, or a PVC blank would run at
/// the aluminium preset's feed with a header that said `pvc` — the one thing worse than no header
/// at all.
fn inherited_rack(job: &CamJob, material: &str) -> Vec<CamToolParam> {
    let family = crate::tool_library::material_family;
    let new_family = family(material);
    let old_family = family(&job.material);
    job.tools
        .iter()
        .map(|t| {
            // A row that names the preset its numbers came from is judged by that preset; a row
            // with none (a typed cutter on an aluminium blank) by the blank the old job cut.
            let same_material = match t.material.as_deref() {
                Some(m) => family(m) == new_family,
                None => old_family == new_family,
            };
            CamToolParam {
                number: t.number,
                library: t.library.clone(),
                material: None,
                diameter: Some(t.tool.diameter),
                shank: Some(t.shank),
                flutes: Some(t.tool.flutes),
                flute_length: t.flute_length,
                overall_length: t.overall_length,
                tip_angle: t.tip_angle,
                corner_radius: t.corner_radius,
                tip_diameter: t.tip_diameter,
                rpm: Some(t.tool.rpm),
                feed: same_material.then_some(t.settings.feed),
                feed_per_rev: None,
                plunge: same_material.then_some(t.settings.plunge),
                stepdown: same_material.then_some(t.settings.stepdown),
                stepover: same_material.then_some(t.settings.stepover),
                kind: t.stated_shape.clone(),
                name: Some(t.name.clone()),
                // Whether a cutter is in a pocket or in the operator's hand is a fact about the
                // bench, like its flute count: re-creating the job does not put it back in the ATC.
                hand_loaded: t.hand_loaded,
            }
        })
        .collect()
}

/// **The rack rows a blank's new material re-prices, when `cam.job.set { material }` changes it.**
///
/// `cam.job.create` resolves a rack row's numbers once and writes them into the setup — that is
/// what a saved design needs, so a document reopened tomorrow plans the numbers it was set up
/// with. But those numbers were *derived* from the blank's material, and the blank is the one
/// thing `cam.job.set` changes on a program that already exists. Left alone, every derived number
/// stays pinned to the material the job was created on, while `setup.stock.material` — and the
/// panel's header, and the setup sheet — names the new one: a PVC blank cutting at the hardwood
/// preset's feed, documented as PVC.
///
/// So a **material-family change** drops the numbers the old material derived, the same judgement
/// [`inherited_rack`] makes when a job is created at a new material:
///
/// * a row that names a preset of its own, of another family, is the operator pinning that cutter
///   to that material, and is not touched;
/// * a row that names no material, or names the family the *old* blank was, was priced by that
///   blank rather than by a decision — a row created at `PVC` stores `material: "PVC"` only to
///   say where its numbers came from — so it is repriced (and its material cleared, so the new
///   blank's own material is the one it follows);
/// * repricing is `cut: None`, which [`resolve_tool`] reads afresh through `seeded_cut` for the
///   material the job now names.
///
/// The job-level fallback ([`CamSetup::cut`]) was derived from the old material too, so its fields
/// go back to the build's own default — except the ones `cut_typed` says the caller stated at
/// `cam.job.create`, which are a decision and stand exactly as they were. A per-row number the
/// caller stated in `cam.job.create { tools: [...] }` is dropped with the rest: it was priced for
/// the old material, and no document records which of a row's fields were stated, so a material
/// change is the one edit that cannot keep it. Within a family (`7075` → `6061`, `pvc_foam` →
/// `PVC`) nothing moves: those are the same numbers, so the row keeps what it had, including
/// anything the operator typed.
fn reprice_rack_material(setup: &mut solidcraft_doc::cam::CamSetup, old: &str, new: &str) {
    let family = crate::tool_library::material_family;
    if family(old) == family(new) {
        return;
    }
    // The fallback a row the library publishes nothing for would land on.
    let base = Settings::default();
    for (field, value) in [("feed", base.feed), ("plunge", base.plunge), ("stepdown", base.stepdown), ("stepover", base.stepover)] {
        if !setup.cut_typed.iter().any(|t| t == field) {
            match field {
                "feed" => setup.cut.feed = value,
                "plunge" => setup.cut.plunge = value,
                "stepdown" => setup.cut.stepdown = value,
                _ => setup.cut.stepover = value,
            }
        }
    }
    let old_family = family(old);
    let reprice = |t: &mut solidcraft_doc::cam::CamTool| {
        let own = t.material.trim();
        if own.is_empty() || family(own) == old_family {
            t.cut = None;
            if !own.is_empty() {
                t.material.clear();
            }
        }
    };
    for t in setup.tools.iter_mut() {
        reprice(t);
    }
    // A single-tool job keeps its cutter in `tool` and an empty `tools`, which is the form every
    // older document is written in: `setup.tools()` reads both, so both are repriced.
    if setup.tools.is_empty() {
        reprice(&mut setup.tool);
    }
}

/// Whether a material is one the tool library publishes cutting numbers for, and one this build
/// does not already have numbers for.
///
/// Aluminium is the one it already has: 800 mm/min at 12 000 rpm, 2 mm deep and 2 mm over are the
/// build's own aluminium numbers, the ones every program posted before a material could name a
/// preset cut at. Taking the library's aluminium preset instead (500 mm/min on the Ø3.175 O-flute
/// it publishes) would move every existing aluminium program for no benefit the operator asked
/// for, so the default stands and only the other materials borrow.
fn borrows_library_numbers(material: &str) -> bool {
    crate::tool_library::material_family(material) != crate::cmd::cam_verify::ALUMINUM_BAND.name
}

/// **The material preset one cutter of a saved rack is read for**: its own library row's numbers for
/// the material when it names a row, else the nearest cutter of the same shape the library publishes
/// for it (see [`crate::tool_library::material_numbers`]).
///
/// `None` when the material is one the library publishes nothing for, and then the caller keeps the
/// numbers the setup already had.
fn material_preset(t: &solidcraft_doc::cam::CamTool, material: &str) -> Option<crate::tool_library::ToolPreset> {
    let material = material.trim();
    if material.is_empty() {
        return None;
    }
    if let Ok(library) = crate::tool_library::library()
        && !t.library.trim().is_empty()
        && let Some(row) = library.tool(t.library.trim())
        // **The row for *this* material, not the row's first preset.** `LibraryTool::preset` falls
        // back to the tool's first preset when the material is not one it publishes, which for a
        // metal cutter asked about PVC would answer aluminum's numbers — the one answer certainly
        // wrong for the blank. No row is a better answer than another material's row.
        && let Some(preset) = row.presets.iter().find(|p| p.material.trim().eq_ignore_ascii_case(material))
    {
        return Some(preset.clone());
    }
    let kind = if t.kind.trim().is_empty() { "flat" } else { t.kind.trim() };
    crate::tool_library::material_numbers(material, kind, t.diameter).map(|(preset, _id)| preset)
}

/// **The numbers a cutter runs at when the document states none**, taken from its material preset
/// instead of the job-level fallback constant.
///
/// A `CamTool` whose `cut` is `None` used to plan with `setup.cut` — the numbers `cam.job.create`
/// was given, or the engine's own 800/200 — whatever the blank's material was. For an aluminium job
/// those *are* aluminium's numbers and nothing changes. For a PVC blank they are the wrong shape of
/// answer entirely: 800 mm/min at 12 000 rpm is 0.067 mm per tooth on a single flute where the
/// resin's own presets cut at 0.10, and a chip that thin rubs the wall warm and strings the swarf
/// out of the kerf instead of lifting it.
///
/// So the feed is derived from the material's chip ratio **at the speed the job runs** —
/// [`crate::tool_library::chip_feed`], `0.032 × Ø × flutes × rpm` for PVC, 1219 mm/min on a Ø3.175 mm
/// single flute at 12 000 rpm — and the plunge, the stepdown and the stepover come from the preset's
/// own row. A number the tool states still wins: this fills silence, it never argues.
fn seeded_cut(
    t: &solidcraft_doc::cam::CamTool,
    material: &str,
    rpm: f64,
    fallback: &solidcraft_doc::cam::CamCut,
    typed: &[String],
) -> solidcraft_doc::cam::CamCut {
    let mut cut = fallback.clone();
    let positive = |v: Option<f64>| v.filter(|f| f.is_finite() && *f > 0.0);
    let Some(preset) = material_preset(t, material) else { return cut };
    // A number the job's caller stated is the operator's, whatever the preset says.
    let stated = |field: &str| typed.iter().any(|t| t == field);
    let flutes = if t.flutes == 0 { 1 } else { t.flutes };
    // The cutter's own row for this material, read at the speed the job runs it; the material's
    // ratio for a cutter no row of its own was found for.
    let feed = crate::tool_library::feed_at(&preset, rpm)
        .or_else(|| crate::tool_library::chip_feed(material, t.diameter, u64::from(flutes), rpm));
    if let Some(feed) = feed
        && !stated("feed")
    {
        cut.feed = feed;
    }
    if let Some(plunge) = positive(preset.plunge)
        && !stated("plunge")
    {
        cut.plunge = plunge;
    }
    if let Some(stepdown) = positive(preset.stepdown)
        && !stated("stepdown")
    {
        cut.stepdown = stepdown;
    }
    if let Some(stepover) = positive(preset.stepover)
        && !stated("stepover")
    {
        cut.stepover = stepover;
    }
    cut
}

pub(crate) fn job_create(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.job.create";
    let q: CamJobParams = parse(CMD, p)?;
    let (body_name, mut face) = match &q.face {
        Some(f) => {
            let index = usize::try_from(f.index).map_err(|_| bad("cam.job.create", "the face index is too large"))?;
            if !f.body.trim().is_empty() {
                (f.body.clone(), index)
            } else {
                // The bare index `model.faces` prints: the body it belongs to is the one the
                // selection names, or the design's only body. Naming neither is ambiguous, and
                // is refused with the bodies that exist rather than guessed at.
                let bodies = s.world_state()?.bodies.iter().map(|b| b.name.clone()).collect::<Vec<_>>();
                let named = selected_face(s).ok().map(|(b, _)| b).or_else(|| (bodies.len() == 1).then(|| bodies[0].clone()));
                match named {
                    Some(body) => (body, index),
                    None => {
                        return Err(bad(
                            CMD,
                            format!(
                                "`face: {index}` is an index in one body's own face order, and this design has {}: name the body too — `face: {{body, index}}` — and `model.faces {{body}}` lists that body's faces",
                                if bodies.is_empty() { "no bodies".to_string() } else { format!("bodies {}", bodies.iter().map(|b| format!("`{b}`")).collect::<Vec<_>>().join(", ")) }
                            ),
                        ));
                    }
                }
            }
        }
        None => selected_face(s)?,
    };
    let state = s.world_state()?;
    let body =
        state.bodies.iter().find(|b| b.name == body_name).ok_or_else(|| bad("cam.job.create", format!("there is no body named `{body_name}`")))?;
    if face == usize::MAX {
        face = top_face(body, CMD)?;
    }
    let geometry = face_geometry(body, face, "cam.job.create").map_err(|e| match e {
        crate::EngineError::BadParams { msg, .. } => bad(CMD, format!("{msg}. {}", machinable_face_sentence(body))),
        other => other,
    })?;

    // **A body whose own tessellation is broken is not planned on**, whatever face was asked for:
    // the plan's floors, levels and heights are all read off that triangulation, and its height
    // map's parity reads a pair of no-area triangles as a wall and a hole at once. Refused here,
    // quoting `cam.machinability`'s own measurement, so a worker is told to re-export instead of
    // finding out in `cam.verify` that the plan described a part that does not exist.
    if q.allow_degenerate != Some(true) {
        super::refuse_degenerate_body(body, CMD)?;
    }

    // --- machine -------------------------------------------------------------
    // The profile is chosen before anything is computed from it: a job planned for a machine
    // that cannot hold its stock or its tool is refused here, naming the field.
    let profile = match &q.machine {
        Some(id) => machine::profile(id).map_err(|e| bad("cam.job.create", e))?,
        None => crate::cmd::machine::active(s)?,
    };

    // --- stock --------------------------------------------------------------
    let material = q.material.clone().unwrap_or_else(|| "aluminum_6061".to_string());
    let diameter = q.tool_diameter.unwrap_or(DEFAULT_TOOL_MM);
    if !diameter.is_finite() || diameter <= 0.0 {
        return Err(bad("cam.job.create", "tool_diameter must be a positive number of millimetres"));
    }
    let margin = q.margin.unwrap_or(diameter / 2.0 + DEFAULT_CLEARANCE);
    if !margin.is_finite() || margin < 0.0 {
        return Err(bad("cam.job.create", "margin must not be negative"));
    }
    // --- alignment ----------------------------------------------------------
    // `centre` or `front_left`, with a margin: the picker's two words instead of three numbers
    // whose zero means "centred". Naming it is what asks for the placement to be derived.
    let align = match q.align.as_deref().map(str::trim).filter(|w| !w.is_empty()) {
        None => None,
        Some(word) => Some(
            solidcraft_doc::cam::StockAlign::parse(word)
                .ok_or_else(|| bad("cam.job.create", format!("align is `centre` or `front_left`, not `{word}`")))?,
        ),
    };
    // The gap a corner-aligned blank is fitted with: the margin the caller named, else the
    // operator's 5 mm edge margin. A blank fitted with no alignment keeps the cutter-derived
    // margin every job derived before a picker existed.
    let fit_margin = match (q.margin, align) {
        (Some(m), _) => m,
        (None, Some(_)) => solidcraft_doc::cam::DEFAULT_EDGE_MARGIN,
        (None, None) => margin,
    };
    let allowance = q.face_allowance.unwrap_or(DEFAULT_ALLOWANCE);
    if !allowance.is_finite() || allowance < 0.0 {
        return Err(bad("cam.job.create", "face_allowance must not be negative"));
    }
    let part_w = geometry.max.x - geometry.min.x;
    let part_h = geometry.max.y - geometry.min.y;
    let part_t = geometry.max.z - geometry.min.z;
    // A rotary blank is defined by its own shape, not by the part's box: a cylinder Ø40 × 80 is
    // `[80, 40, 40]` in the stock frame, with the axis along X. The machine has to have a 4th axis
    // at all, and its centre is the profile's nominal unless the probe measured one.
    let (rotary, shape, section) = match &q.rotary {
        None => (None, "box".to_string(), None),
        Some(p) => {
            let Some(r) = &profile.rotary else {
                return Err(bad(
                    "cam.job.create",
                    format!(
                        "`rotary` asks for a 4th axis and `{}` has none: use a profile with `rotary.centre_x` (the C1 with the standard 4th axis is 46.0 mm), or drop `rotary` and clamp the blank flat",
                        profile.id
                    ),
                ));
            };
            if q.stock.is_some() {
                return Err(bad(
                    "cam.job.create",
                    "a rotary job's blank is `rotary.diameter` and `rotary.length`, so it cannot also be given as `stock`: give the cylinder's diameter and length, and the shape follows",
                ));
            }
            let shape = p.shape.as_deref().unwrap_or("cylinder").trim().to_ascii_lowercase();
            if !matches!(shape.as_str(), "cylinder" | "square" | "rect") {
                return Err(bad(
                    "cam.job.create",
                    format!(
                        "`rotary.shape` is `cylinder` (round stock), `square` (a square bar) or `rect` (a bar: `width` and `height`), not `{shape}`: a blank whose section this build does not model would be cut as if it were one it does"
                    ),
                ));
            }
            // The section, from the numbers the caller gave for **its own shape**: a diameter is
            // round stock's, a side is a square's, and a width and a height are a bar's. Giving
            // one shape's number to another is refused rather than reinterpreted — a 50 mm
            // "diameter" read as a 50 mm width is a different blank and a different program.
            let section = match shape.as_str() {
                "rect" => {
                    if p.diameter.is_some() {
                        return Err(bad(
                            "cam.job.create",
                            "a `rect` blank is `rotary.width` and `rotary.height` in mm; `rotary.diameter` is round stock's — give the bar's two sides, or say `shape: cylinder`",
                        ));
                    }
                    let (w, h) = (p.width.unwrap_or(part_w.max(part_h)), p.height.unwrap_or(part_t));
                    section::of_words("cam.job.create", "rect", Some(w), Some(h))?
                }
                "square" => {
                    if p.width.is_some() || p.height.is_some() {
                        return Err(bad(
                            "cam.job.create",
                            "a `square` blank is one side: give `rotary.side` (or `diameter`, which a square bar has always taken) — `width` and `height` are a `rect`'s",
                        ));
                    }
                    let side = p.side.or(p.diameter).unwrap_or(part_h.max(part_t).max(1.0));
                    section::of_words("cam.job.create", "square", Some(side), Some(side))?
                }
                _ => {
                    if p.width.is_some() || p.height.is_some() || p.side.is_some() {
                        return Err(bad(
                            "cam.job.create",
                            "a `cylinder` blank is its `rotary.diameter`: `width`/`height` describe a `rect` and `side` a `square` — give the round stock's diameter, or name the shape the numbers are for",
                        ));
                    }
                    let dia = p.diameter.unwrap_or(part_h.max(part_t).max(1.0));
                    section::of_words("cam.job.create", "cylinder", Some(dia), Some(dia))?
                }
            };
            let centre = [p.centre_y.unwrap_or(0.0), p.centre_z.unwrap_or(0.0)];
            if !centre[0].is_finite() || !centre[1].is_finite() {
                return Err(bad(
                    "cam.job.create",
                    "`rotary.centre_y` and `rotary.centre_z` are the blank's centre from the axis in mm, so they must be finite numbers",
                ));
            }
            let modelled = BlankSection { centre, ..section };
            let dia = modelled.width;
            let length = p.length.unwrap_or(part_w.max(1.0));
            if !dia.is_finite() || dia <= 0.0 || !length.is_finite() || length <= 0.0 {
                return Err(bad("cam.job.create", "`rotary.diameter`, `rotary.width`/`height` and `rotary.length` must be positive millimetres"));
            }
            if length > r.max_length + 1e-9 {
                return Err(bad(
                    "cam.job.create",
                    format!("the blank is {length:.2} mm long and the 4th axis tailstock takes {:.2} mm (`rotary.max_length`)", r.max_length),
                ));
            }
            // **The corner is what swings.** A bar turns on its diagonal: a 70 mm square sweeps a
            // Ø99 circle on the machine that swings Ø92, a 80 × 50 bar sweeps Ø94.34, and a blank
            // clamped 5 mm off the axis sweeps its farthest corner — which is the number the
            // tailstock meets. `cam.verify` reads the same `swept_radius`, so creation and the
            // check agree instead of one accepting a bar the other calls a collision.
            let swing = modelled.swept_radius() * 2.0;
            if swing > r.max_diameter + 1e-9 {
                // Where the blank sits, when that is part of why it does not fit: an 80 × 50 bar is
                // already past the swing on its own, and the same bar clamped 30 mm off the axis is
                // further past it. The number the operator has to change is the one the refusal
                // names.
                let offset = if centre == [0.0, 0.0] {
                    String::new()
                } else {
                    format!(" clamped {:+.2} mm along Y and {:+.2} mm along Z from the axis", centre[0], centre[1])
                };
                let words = if modelled.kind == section::SectionKind::Rect && (modelled.width - modelled.height).abs() > 1e-9 {
                    format!(
                        "the blank is a {}{offset}, so its corners swing Ø{swing:.2} mm, and the 4th axis swings Ø{:.2} mm (`rotary.max_diameter`): clamp a bar whose corners stay inside that circle, or clamp it nearer the axis",
                        modelled.words(),
                        r.max_diameter
                    )
                } else if modelled.kind == section::SectionKind::Rect {
                    format!(
                        "the blank is a {dia:.2} mm square{offset}, so its corners swing Ø{swing:.2} mm, and the 4th axis swings Ø{:.2} mm (`rotary.max_diameter`): use a square blank of {:.2} mm a side or less, or turn the part from a cylinder",
                        r.max_diameter,
                        r.max_diameter / std::f64::consts::SQRT_2
                    )
                } else if centre == [0.0, 0.0] {
                    format!("the blank is Ø{dia:.2} mm and the 4th axis swings Ø{:.2} mm (`rotary.max_diameter`)", r.max_diameter)
                } else {
                    format!(
                        "the blank is Ø{dia:.2} mm{offset}, so it sweeps Ø{swing:.2} mm, and the 4th axis swings Ø{:.2} mm (`rotary.max_diameter`): clamp it nearer the axis",
                        r.max_diameter
                    )
                };
                return Err(bad("cam.job.create", words));
            }
            let centre_x = p.centre_x.unwrap_or(r.centre_x);
            if !centre_x.is_finite() {
                return Err(bad("cam.job.create", "`rotary.centre_x` must be a finite number of millimetres"));
            }
            (
                Some(solidcraft_doc::cam::CamRotary {
                    axis: r.axis.clone(),
                    centre_x,
                    centre,
                    safe_y: r.safe_y,
                    max_length: r.max_length,
                    max_diameter: r.max_diameter,
                }),
                shape,
                Some(section),
            )
        }
    };
    let size = match (&rotary, q.stock) {
        (Some(_), _) => {
            // The stock's own three numbers: a cylinder's `[length, diameter, diameter]`, a
            // square's `[length, side, side]`, a bar's `[length, width, height]` — the section
            // says which, and the blank it is cut from is that shape, not a box drawn round it.
            let length = q.rotary.as_ref().and_then(|p| p.length).unwrap_or(part_w.max(1.0));
            let s = section.ok_or_else(|| bad("cam.job.create", "the rotary blank has no cross-section"))?;
            [length, s.width, s.height]
        }
        (None, Some(sz)) => {
            if sz.iter().any(|v| !v.is_finite() || *v <= 0.0) {
                return Err(bad("cam.job.create", "stock must be three positive numbers of millimetres"));
            }
            sz
        }
        (None, None) => solidcraft_doc::cam::fitted_stock([part_w, part_h, part_t], fit_margin, allowance),
    };
    if align.is_some() && rotary.is_some() {
        return Err(bad(
            "cam.job.create",
            "a rotary blank is centred on the 4th axis, so `align` is a flat blank's placement: drop `align`, or drop `rotary`",
        ));
    }
    // **The placement is one derivation.** A caller that names an alignment gets the offset
    // `part_offset_from_alignment` computes against the blank it just asked for; a caller that
    // states an offset keeps it word for word; a caller that names neither gets the centred blank
    // every job had. Z is carried from a stated offset only, because a corner says nothing about a
    // seat and an operator who wants the part on a sacrificial layer says so in `part_offset`.
    let stated = q.part_offset.unwrap_or([0.0; 3]);
    let part_offset = match align {
        Some(a) => {
            let mut derived = solidcraft_doc::cam::part_offset_from_alignment(size, [part_w, part_h, part_t], a, fit_margin);
            derived[2] = stated[2];
            derived
        }
        None => stated,
    };
    // Recorded beside the offset so the panel's picker can show the choice, and so a later
    // `cam.job.set {margin}` re-derives at the number this job was actually fitted with.
    let stock_align = align.map(|a| a.name().to_string()).unwrap_or_default();
    let stock_margin = match align {
        Some(_) => Some(fit_margin),
        None => q.margin,
    };
    // Where the blank sits on the bed. Omitted stays `None` — the plate's centre — so a setup that
    // never placed a blank keeps meaning exactly what it always did, whatever machine opens it,
    // and writes no field into the design. A placement the caller did give is stored as given: it
    // is a fact about the physical setup, not a default to be re-derived later.
    let blank_xy = match q.blank_xy {
        Some([x, y]) => {
            if !x.is_finite() || !y.is_finite() {
                return Err(bad(
                    "cam.job.create",
                    "blank_xy must be two numbers of millimetres, the blank's centre from the plate's front-left corner",
                ));
            }
            Some([x, y])
        }
        None => None,
    };
    // The numbers are resolved once, here, and then live on the setup: what a document saves is
    // the resolved setup, so a job reopened tomorrow plans with the numbers this one had, not
    // with whatever the defaults are by then.
    let base = Settings::default();
    let safe_z = q.safe_z.unwrap_or(base.safe_z);
    let retract_z = q.retract_z.unwrap_or(base.retract_z.max(safe_z));
    let mut cut = solidcraft_doc::cam::CamCut {
        feed: q.feed.unwrap_or(base.feed),
        plunge: q.plunge.unwrap_or(base.plunge),
        stepdown: q.stepdown.unwrap_or(base.stepdown),
        stepover: q.stepover.unwrap_or(base.stepover),
    };
    // **The blank's material is a decision about the cut, not a word in the header.** A material
    // the caller named decides the numbers the one cutter of this form runs at: the library's own
    // preset for that material, at this cutter's shape and size, which is the same table a library
    // tool is read from. A number the caller typed still wins, field by field; a job that names no
    // material keeps the engine's defaults, which is what every program posted before this did.
    //
    // Aluminium is the exception, and deliberately: the engine's defaults *are* this build's
    // aluminium numbers — 800 mm/min at 12 000 rpm, 2 mm deep and 2 mm over — and every program
    // posted before this one cut aluminium at them. Only a material that had no numbers of its own
    // borrows the library's (see [`crate::tool_library::material_numbers`]).
    //
    // The multi-tool form does not do it here: each cutter of that list borrows the numbers for
    // **its own** diameter and shape in `tool_from_param`, where its diameter is already known.
    let mut tool_rpm = q.rpm.unwrap_or(DEFAULT_RPM);
    // **The rack belongs to the machine, not to one job.** An operator who mounted a cutter, and
    // told the engine its flute count, its flute length and its overall length, does not have to
    // say it again because they re-created the job with a new blank — which is what used to
    // happen: `cam.job.create` built the single-cutter form from its own fields and dropped the
    // rack `cam.tools.set` had put on the job before it. The flute count, the flute length and the
    // overall length are exactly what the post's tool banner and `cam.verify`'s shank-and-holder
    // clearance are read from, so dropping them posted "1 flutes" and a check that said the shank
    // was never measured. A job that names a cutter of its own describes a new setup and inherits
    // nothing; a list of tools is the rack and replaces it.
    let inherited = match (&q.tools, names_a_cutter(&q)) {
        (None, false) => s.cam.as_ref().map(|job| inherited_rack(job, &material)),
        _ => None,
    };
    let listed = q.tools.as_ref().or(inherited.as_ref());
    if listed.is_none() && q.material.is_some() && borrows_library_numbers(&material) {
        let kind_word = q.kind.as_deref().map(normalize_kind).unwrap_or_else(|| "flat".to_string());
        if let Some((preset, _from)) = crate::tool_library::material_numbers(&material, &kind_word, diameter) {
            let positive = |v: Option<f64>| v.filter(|f| f.is_finite() && *f > 0.0);
            if q.rpm.is_none()
                && let Some(rpm) = positive(preset.rpm)
            {
                tool_rpm = rpm;
            }
            if q.feed.is_none()
                // The cutter's own row for this material, read at the speed this job was given:
                // the same cutter at a lower spindle at the published rate takes a thicker chip,
                // and one at a higher spindle a thinner one. The material's own ratio is the
                // fallback for a cutter the library publishes no row for.
                && let Some(feed) = crate::tool_library::feed_at(&preset, tool_rpm)
                    .or_else(|| crate::tool_library::chip_feed(&material, diameter, u64::from(q.flutes.unwrap_or(1)), tool_rpm))
            {
                cut.feed = feed;
            }
            if q.plunge.is_none()
                && let Some(plunge) = positive(preset.plunge)
            {
                cut.plunge = plunge;
            }
            if q.stepdown.is_none()
                && let Some(stepdown) = positive(preset.stepdown)
            {
                cut.stepdown = stepdown;
            }
            if q.stepover.is_none()
                && let Some(stepover) = positive(preset.stepover)
            {
                cut.stepover = stepover;
            }
        }
    }
    // The job's cutters. Two forms, one setup: the single cutter the fields above describe (what
    // every job did before a library existed, and what keeps the pinned program byte-identical),
    // or a list of tools each with its own ATC slot and, optionally, a library tool and material
    // preset behind it.
    let (tool, tools) = match listed {
        Some(list) => {
            if list.is_empty() {
                return Err(bad("cam.job.create", "tools is an empty list: a job cuts with at least one tool"));
            }
            let mut resolved = Vec::with_capacity(list.len());
            for (i, p) in list.iter().enumerate() {
                resolved.push(tool_from_param(i, p, &cut, &material, CMD)?);
            }
            let first = resolved.first().cloned().ok_or_else(|| bad("cam.job.create", "tools is an empty list"))?;
            (first, resolved)
        }
        None => (
            solidcraft_doc::cam::CamTool {
                number: q.tool_number.unwrap_or(1),
                diameter,
                shank: q.shank.unwrap_or(diameter),
                flutes: q.flutes.unwrap_or(1),
                // The single-cutter form can describe the tool's shape too, when the caller knows
                // it. Omitted stays `None`: the simulator draws what the job states and no more.
                flute_length: q.flute_length.filter(|f| f.is_finite() && *f > 0.0),
                overall_length: q.overall_length.filter(|f| f.is_finite() && *f > 0.0),
                tip_angle: q.tip_angle.filter(|a| a.is_finite() && *a > 0.0 && *a < 180.0),
                corner_radius: q.corner_radius.filter(|r| r.is_finite() && *r > 0.0),
                tip_diameter: q.tip_diameter.filter(|d| d.is_finite() && *d > 0.0),
                kind: q.kind.as_deref().map(normalize_kind).unwrap_or_default(),
                rpm: tool_rpm,
                hand_loaded: q.hand_loaded,
                ..solidcraft_doc::cam::CamTool::default()
            },
            Vec::new(),
        ),
    };
    // --- the cut numbers the caller typed ------------------------------------
    // A stepover or a stepdown the caller typed is judged where it is given, against the cutter
    // that would make it and the blank it is made in: a 1000 mm stepover on a Ø3.175 mm cutter is
    // not a pass, and the planner would otherwise cut at 95 % of the cutter while the job went on
    // saying 1000. A number the job *fills in* instead (the 2 mm stepover a rack with no material
    // preset gets) is not judged here: that one is the planner's to clamp as it always has been,
    // so a Ø1 mm cutter that names no numbers still opens and cuts exactly as it did.
    let mut typed: Vec<(usize, Option<f64>, Option<f64>)> = Vec::new();
    match listed {
        Some(list) => {
            for (i, p) in list.iter().enumerate() {
                let carried = tools.get(i).and_then(|t| t.cut.as_ref());
                // The job's own number reaches a tool only where the tool (and its preset) named
                // none: if the resolved value is the caller's, this cutter is the one it runs on.
                let stepover = p.stepover.or(q.stepover.filter(|v| carried.is_some_and(|c| c.stepover == *v)));
                let stepdown = p.stepdown.or(q.stepdown.filter(|v| carried.is_some_and(|c| c.stepdown == *v)));
                typed.push((i, stepover, stepdown));
            }
        }
        None => typed.push((0, q.stepover, q.stepdown)),
    }
    for (i, stepover, stepdown) in typed {
        let at_tool = tools.get(i).unwrap_or(&tool);
        let at = format!("tools[{i}] (T{})", at_tool.number);
        if let Some(v) = stepover {
            plan::check_stepover(CMD, &at, v, at_tool.diameter)?;
        }
        if let Some(v) = stepdown {
            plan::check_stepdown(CMD, &at, v, size[2])?;
        }
    }
    let setup = solidcraft_doc::cam::CamSetup {
        machine: profile.id.clone(),
        name: q.name.clone().unwrap_or_default(),
        body: body_name,
        face: face as u64,
        stock: solidcraft_doc::cam::CamStock { size, shape: shape.clone(), material: material.clone(), part_offset, align: stock_align, margin: stock_margin, blank_xy, allowance },
        tool,
        tools,
        // **The operator's drawer**, as `cam.job.create {loadable}` states it: the library cutters
        // this machine may be loaded with. `cam.plan`'s `auto_load` reads it and proposes nothing
        // outside it (`crate::cmd::cam_plan::choose_loads`), so a library cutter nobody declared is
        // never offered as a "loading" that would post an `M6` to an empty pocket.
        loadable: loadable_ids(&q.loadable, CMD)?,
        cut,
        // **Which of those numbers the caller stated.** The rest were derived — from the blank's
        // material preset, or from the engine's defaults — and a derived number is the one a rack
        // that states nothing runs at, so it has to be re-derivable when the job learns a material
        // (see `resolve_tool`). A typed number is a decision and is never re-derived.
        cut_typed: {
            let mut typed: Vec<String> = Vec::new();
            for (name, stated) in [
                ("feed", q.feed.is_some()),
                ("plunge", q.plunge.is_some()),
                ("stepdown", q.stepdown.is_some()),
                ("stepover", q.stepover.is_some()),
            ] {
                if stated {
                    typed.push(name.to_string());
                }
            }
            typed
        },
        safe_z,
        retract_z,
        // **How this job's operations get down into the material**, from `cam.job.create {entry}`:
        // a setup-wide preference an operation's own word overrides. Omitted is `auto` — empty —
        // which is what every job written before the field means, and it serialises nothing.
        entry: entry_word_of(CMD, q.entry.as_deref())?,
        // The 4th axis, when the blank is held in one: the machine's centre, its safe park and its
        // tailstock. A flat job carries none, and every field it writes is what it always was.
        rotary: rotary.clone(),
        // No origin chosen is the zero every program had before there was a choice: the blank's
        // bottom-left corner in X and Y, its top face in Z. A rotary job re-resolves this onto the
        // axis below, because its zero is the rotary centreline.
        origin: solidcraft_doc::cam::CamOrigin::default(),
        operations: Vec::new(),
        // A new job probes nothing: the routine is a thing the operator asks for, and every
        // program cut before it existed ran without one.
        probe: solidcraft_doc::cam::CamProbe::default(),
        // The no-go volumes: a clamp, a fixture, the chuck. None is a job with nothing on the
        // table but the blank, which is every job that has not declared one.
        keepouts: {
            let mut keepouts: Vec<solidcraft_doc::cam::CamKeepOut> = q.keepouts.iter().map(cam_keepout::of_spec).collect();
            if let (Some(r), Some(clear)) = (&rotary, q.rotary.as_ref().and_then(|p| p.chuck_clearance)) {
                if !clear.is_finite() || clear < 0.0 {
                    return Err(bad("cam.job.create", "`rotary.chuck_clearance` must be a non-negative number of millimetres"));
                }
                if !keepouts.iter().any(|k| k.name.eq_ignore_ascii_case("chuck")) {
                    let half_len = size[0] / 2.0;
                    let env_z = size[1].max(size[2]);
                    let axis_z = -env_z / 2.0 + r.centre[1];
                    let chuck_r = (r.max_diameter / 2.0).min(28.0);
                    keepouts.push(solidcraft_doc::cam::CamKeepOut {
                        name: "chuck".to_string(),
                        kind: "box".to_string(),
                        min: [-half_len - 60.0, -chuck_r, axis_z - chuck_r],
                        max: [-half_len + clear, chuck_r, axis_z + chuck_r],
                        ..Default::default()
                    });
                }
            }
            keepouts
        },
        // And the fixtures: the solids that really stand there. A job that declares none carries
        // an empty list, resolves to an empty bench and checks and posts exactly what it did
        // before.
        fixtures: q.fixtures.iter().map(cam_keepout::of_spec).collect(),
        // M3 unless the caller says otherwise: the direction every right-hand cutter runs at, and
        // the one every job built before a rotation could be chosen was planned for.
        spindle: q.spindle.clone(),
        // A new job has no proposal behind it yet, so nothing has been named as uncut: the list
        // arrives when a plan is accepted (`cam.plan.accept`).
        skipped: Vec::new(),
        residual: Vec::new(),
        // Nothing has been accepted: a new job has no check to have looked at, so every failure
        // still stops its first post.
        accepted: Vec::new(),
        // One setup, the blank as it is modelled: side A, unless the caller names placements —
        // and then the entry at 1, turned over, is side B.
        placements: q
            .placements
            .clone()
            .unwrap_or_default()
            .into_iter()
            .map(|p| solidcraft_doc::cam::SetupPlacement {
                blank_xy: p.blank_xy,
                // The two spellings of a pin pair — plate holes by id, or two positions the
                // operator measured — are one stored type; the conversion is the schema's own.
                pins: p.pins.as_ref().map(solidcraft_doc::cam::SetupPins::from),
                flip: p.flip,
                flip_axis: p.flip_axis.unwrap_or_default(),
                zero_corner: p.zero_corner.unwrap_or_default(),
                a_deg: p.a_deg.unwrap_or(0.0),
            })
            .collect(),
        // A new job's run order is nobody's yet: the planner's rows are grouped, and the flag that
        // says "the operator moved a row by hand" is set by `cam.toolpath.move`, not here.
        order_pinned: false,
    };
    let job = plan_job(s, &setup, Some(profile), CMD)?;
    // The next job in this session is planned for the machine this one was, unless it names one.
    s.cam_machine = Some(job.machine.clone());
    s.cam = Some(job);
    job_changed(s);
    s.cam_restore_error = None;
    write_setup(s);
    job_value(s)
}

/// `cam.job.set`: the job's own numbers — the blank, the part's place in it, where it is clamped,
/// the clearance heights and the material — **edited in place**.
///
/// This is the command `cam.job.create` is not. A blank is a fact about the block on the table, so
/// correcting one must not cost the program cut into the old one: the setup is edited, the
/// operations, their order, the origin, the rack and everything else the job declares are carried
/// across as they stand, and every operation is planned again on the stock as it now is — a deeper
/// blank gives a bore a longer reach, a thinner one a shallower floor, and the planner measures it
/// all from the blank as it stands.
///
/// **Nothing is written before the plan is made.** A blank that cannot contain the part (a side
/// narrower than the part, a thickness the part stands through, a face the stock no longer
/// reaches) is refused by [`plan_job`]'s own words, and the job — with its toolpaths — is exactly
/// what it was. That is the difference between this command and re-creating the job: there is no
/// state in which the blank has moved and the operations are gone.
pub(crate) fn job_set(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.job.set";
    let q: CamJobSetParams = parse(CMD, p)?;
    crate::cmd::cam::ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other("there is no CAM job to set up: run `cam.job.create` first, with the face to machine selected".to_string()));
    };
    if q.stock.is_none()
        && q.part_offset.is_none()
        && q.align.is_none()
        && q.margin.is_none()
        && q.blank_xy.is_none()
        && q.placements.is_none()
        && q.safe_z.is_none()
        && q.retract_z.is_none()
        && q.material.is_none()
        && q.entry.is_none()
        && q.loadable.is_none()
    {
        return Err(bad(
            CMD,
            "nothing to set: name the blank (`stock`), the part's place in it (`part_offset`), where it is clamped \
             (`blank_xy`), its setups (`placements`), a clearance height (`safe_z`, `retract_z`), the `material`, how \
             every operation should enter (`entry`), or the cutters the machine may be loaded with (`loadable`) — this \
             command edits a job it does not replace it, and `cam.job.create` is what starts a new one",
        ));
    }
    let mut setup = job.setup.clone();
    // **A margin on its own is not a request**: it is the number an alignment is derived at, and
    // with no alignment it would be a setting that moves nothing — the silent no-op this command's
    // "nothing to set" refusal exists to prevent. Refused by name, with the field that goes with it.
    if q.margin.is_some() && q.align.is_none() {
        return Err(bad(
            CMD,
            "`margin` is the gap an alignment is derived at, so it needs `align` beside it: \
             `{\"align\": \"front_left\", \"margin\": 6.35}`. To move the part by hand, name `part_offset`; to \
             re-size the blank, name `stock`",
        ));
    }
    // --- the blank -----------------------------------------------------------
    // A blank's three sides are the numbers everything else is derived from: the frame's centre
    // and top, the machine's check that the block fits its plate, and every Z the planner reads.
    // A side that is not a positive number is a typo, never a stock.
    if let Some(size) = q.stock {
        if size.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(bad(CMD, "stock must be three positive numbers of millimetres"));
        }
        setup.stock.size = size;
    }
    // Where the part sits in the blank. Judged by `plan_job` against the blank it now has, which
    // is the same arithmetic `cam.job.create` runs: the two commands cannot disagree about
    // whether a part fits.
    if let Some(offset) = q.part_offset {
        if offset.iter().any(|v| !v.is_finite()) {
            return Err(bad(CMD, "part_offset must be three numbers of millimetres"));
        }
        setup.stock.part_offset = offset;
    }
    // --- the alignment -------------------------------------------------------
    // The picker's two words and a margin, derived by the one function that owns that arithmetic.
    // Asking for an alignment is the only thing besides `part_offset` itself that moves a
    // placement a job already carries; a job that names neither keeps exactly what it has.
    if let Some(word) = q.align.as_deref().map(str::trim).filter(|w| !w.is_empty()) {
        let align = solidcraft_doc::cam::StockAlign::parse(word)
            .ok_or_else(|| bad(CMD, format!("align is `centre` or `front_left`, not `{word}`")))?;
        if setup.rotary.is_some() {
            return Err(bad(CMD, "a rotary blank is centred on the 4th axis, so `align` is a flat blank's placement"));
        }
        let margin = q
            .margin
            .or(setup.stock.margin)
            .unwrap_or(solidcraft_doc::cam::DEFAULT_EDGE_MARGIN);
        if !margin.is_finite() || margin < 0.0 {
            return Err(bad(CMD, "margin must not be negative"));
        }
        let seat = setup.stock.part_offset[2];
        let mut derived = solidcraft_doc::cam::part_offset_from_alignment(setup.stock.size, job.part_size, align, margin);
        // A corner says nothing about a seat: a job already standing on a sacrificial layer stays
        // standing on it.
        derived[2] = seat;
        setup.stock.part_offset = derived;
        setup.stock.align = align.name().to_string();
        setup.stock.margin = (align == solidcraft_doc::cam::StockAlign::FrontLeft).then_some(margin);
    }
    // Where the blank is clamped. A number the operator typed is stored as given — it is a fact
    // about the physical setup — and the machine's own placement check refuses one that is off the
    // plate altogether.
    if let Some([x, y]) = q.blank_xy {
        if !x.is_finite() || !y.is_finite() {
            return Err(bad(CMD, "blank_xy must be two numbers of millimetres, the blank's centre from the plate's front-left corner"));
        }
        setup.stock.blank_xy = Some([x, y]);
    }
    // --- the clearance heights ----------------------------------------------
    if let Some(v) = q.safe_z {
        if !v.is_finite() || v < 0.0 {
            return Err(bad(CMD, "safe_z is a height above the blank's top in millimetres, so it cannot be negative"));
        }
        setup.safe_z = v;
    }
    if let Some(v) = q.retract_z {
        if !v.is_finite() || v < 0.0 {
            return Err(bad(CMD, "retract_z is a height above the blank's top in millimetres, so it cannot be negative"));
        }
        setup.retract_z = v;
    }
    // A park below the height the rapids fly at is a collision the operator has just asked for:
    // `safe_z` exists to clear what is clamped to the table, and a program that retreats under it
    // is one whose retract is inside the clamp it was raised for.
    if setup.retract_z + 1e-9 < setup.safe_z {
        return Err(bad(
            CMD,
            format!(
                "retract_z ({:.2} mm) is below safe_z ({:.2} mm): the program parks at the retract height, so a retract \
                 under the height its rapids fly at would put the cutter inside whatever the safe height clears. Raise \
                 `retract_z`, or lower `safe_z`",
                setup.retract_z, setup.safe_z
            ),
        ));
    }
    if let Some(material) = q.material.as_deref().map(str::trim).filter(|m| !m.is_empty()) {
        let before = setup.stock.material.clone();
        // **A new blank is a new price.** The rack rows of an existing job carry the numbers the
        // material they were created on derived, and correcting the material here must move them,
        // or the panel (and the setup sheet, and the program's header) would name one material
        // while the program cut at another's feeds.
        reprice_rack_material(&mut setup, &before, material);
        setup.stock.material = material.to_string();
    }
    // **How every operation gets down**, set for the whole job at once. The word is read by the
    // same reader an operation's own `entry` goes through, so a typo is refused here by name; the
    // operations are replanned below, which is what makes the preference reach the paths.
    if let Some(word) = q.entry.as_deref() {
        setup.entry = entry_word_of(CMD, Some(word))?;
    }
    // **The drawer, set whole** — the list `cam.plan`'s `auto_load` is allowed to propose from.
    // Stored exactly as `cam.job.create` stores it (trimmed, every id checked against the
    // catalogue), and replanning below is what puts a newly-declared cutter back on the table; no
    // operation's tool changes, because this list is not a rack (t_5bcc74fd).
    if let Some(list) = &q.loadable {
        setup.loadable = loadable_ids(list, CMD)?;
    }
    // --- the setups: a job that was one-sided becomes two-sided here ----------
    //
    // This is the edit that used to be impossible without losing the program: `placements` was
    // `cam.job.create`'s alone, and a job that already carries its operations could not be given
    // the turned-over placement side B needs. The list is set whole (as the rack and the keep-outs
    // are), the operations keep the setup each one names, and everything is planned again below.
    if let Some(list) = &q.placements {
        let rotary = setup.rotary.is_some();
        if list.is_empty() {
            return Err(bad(
                CMD,
                "`placements` is the job's setups, one entry each: an empty list names no setup at all — `cam.job.create` \
                 with the face is what starts a job",
            ));
        }
        if !rotary && list.len() > 2 {
            return Err(bad(
                CMD,
                format!(
                    "`placements` names {} setups and a flat job has two: side A (entry 0) and side B (`flip: true`, entry 1). \
                     Give one entry for a one-sided job, two for a two-sided one",
                    list.len()
                ),
            ));
        }
        if !rotary && list.len() == 2 {
            if list[0].flip {
                return Err(bad(
                    CMD,
                    "`placements[0]` is side A, the part as it is modelled, so it cannot be `flip: true`: the turned-over \
                     blank is entry 1",
                ));
            }
            if !list[1].flip {
                return Err(bad(
                    CMD,
                    "`placements[1]` is the second side, and a second side is the blank turned over: set `flip: true` on it \
                     (a job whose second placement is not a flip has one setup, not two)",
                ));
            }
        }
        // The pins are named by the id printed on the plate, or by two positions the operator
        // measured in the plate's frame. Either way a pair that does not resolve would be stored
        // and then silently dropped by every reader — the flip plan, the setup sheet and the view
        // all resolve it against the machine's own bed — so it is refused here, while the caller
        // can still spell it.
        let machine = crate::cmd::machine::active(s)?;
        for (i, p) in list.iter().enumerate() {
            if let Some([x, y]) = p.blank_xy {
                if !x.is_finite() || !y.is_finite() {
                    return Err(bad(
                        CMD,
                        format!("`placements[{i}].blank_xy` must be two numbers of millimetres, the blank's centre from the plate's front-left corner"),
                    ));
                }
            }
            match &p.pins {
                Some(crate::schema::cam::CamFlipPinsParam::Plate(ids)) => {
                    for id in ids {
                        if !machine.bed.holes.iter().any(|h| h.id.eq_ignore_ascii_case(id.trim())) {
                            let mut names: Vec<String> = machine.bed.holes.iter().map(|h| format!("`{}`", h.id)).collect();
                            names.sort();
                            if names.len() > 24 {
                                names.truncate(24);
                                names.push(format!("… ({} holes on the plate)", machine.bed.holes.len()));
                            }
                            return Err(bad(
                                CMD,
                                format!(
                                    "`placements[{i}].pins` names `{id}`, which is not a hole on the `{}` plate: the plate has {}",
                                    machine.id,
                                    names.join(", ")
                                ),
                            ));
                        }
                    }
                }
                Some(crate::schema::cam::CamFlipPinsParam::Defined(points)) => {
                    // A position is checked for being one, and for being a *pair*: two identical
                    // points describe no line, so a flip folded about them has no axis at all —
                    // caught here rather than stored and refused by every reader afterwards.
                    let at = [[points[0].x, points[0].y], [points[1].x, points[1].y]];
                    for (k, pt) in at.iter().enumerate() {
                        if !(pt[0].is_finite() && pt[1].is_finite()) {
                            return Err(bad(
                                CMD,
                                format!(
                                    "`placements[{i}].pins[{k}]` is a position in the plate's frame, so both of its numbers have to be finite millimetres"
                                ),
                            ));
                        }
                    }
                    if (at[0][0] - at[1][0]).abs() <= 1e-9 && (at[0][1] - at[1][1]).abs() <= 1e-9 {
                        return Err(bad(
                            CMD,
                            format!(
                                "`placements[{i}].pins` names the same position twice, ({:.1}, {:.1}): a flip is the reflection about the line through its two pins, and two coincident points describe no line",
                                at[0][0], at[0][1]
                            ),
                        ));
                    }
                }
                None => {}
            }
        }
        setup.placements = list
            .iter()
            .map(|p| solidcraft_doc::cam::SetupPlacement {
                blank_xy: p.blank_xy,
                pins: p.pins.as_ref().map(solidcraft_doc::cam::SetupPins::from),
                flip: p.flip,
                flip_axis: p.flip_axis.clone().unwrap_or_default(),
                zero_corner: p.zero_corner.clone().unwrap_or_default(),
                a_deg: p.a_deg.unwrap_or(0.0),
            })
            .collect();
        // Side A's centre is the job's own clamp: `stock.blank_xy` is what every reader that
        // predates placements prints, so it follows entry 0 rather than keeping a second answer.
        if let Some(centre) = list[0].blank_xy {
            setup.stock.blank_xy = Some(centre);
        }
        // An operation in a setup the list does not name is one no program posts: it would vanish
        // from both files and from the sheet, and the caller would have deleted it without being
        // told. Refused by name instead.
        let count = if rotary {
            setup.placements.len().max(1)
        } else if setup.placements.iter().skip(1).any(|p| p.flip) {
            2
        } else {
            1
        };
        if let Some(op) = setup.operations.iter().find(|o| usize::from(o.setup) >= count) {
            return Err(bad(
                CMD,
                format!(
                    "`placements` names {count} setup{}, and operation `{}` runs in setup {}: it would belong to no program. \
                     Name the placement it needs (entry {}), or move the operation with `cam.toolpath.set`",
                    if count == 1 { "" } else { "s" },
                    op.id,
                    op.setup + 1,
                    op.setup
                ),
            ));
        }
    }
    // --- planned before anything is written ---------------------------------
    // The one line that makes this command safe: `plan_setup` reads the design and computes, and it
    // either produces the job or says why it cannot. `s.cam` is assigned from its answer, so a
    // refused blank leaves the job — and every toolpath in it — exactly as it was.
    let job = plan_setup(s, &setup, None, CMD)?;
    s.cam = Some(job);
    job_changed(s);
    write_setup(s);
    job_value(s)
}

/// The library is where a tool's *geometry* and its *material preset* come from; anything the
/// caller gives overrides it. The resolved numbers are written into the setup, so a design
/// reopened tomorrow plans with the numbers it was set up with even if the library moves.
///
/// A drill is the one case the pack leaves incomplete: its presets carry a spindle speed and a
/// plunge rate but **no cutting feed** (`use-feed-per-revolution` is off and there is no `v_f` in
/// any of the 240 drill presets). The drilling feed is therefore the plunge rate — which is what
/// a peck drill actually feeds at — and the job's `notes` say so rather than a number appearing
/// from nowhere. Where a library does publish a feed per revolution,
/// [`crate::tool_library::feed_mm_min`] applies `feed = rpm × feed_per_rev`.
///
/// `blank_material` is the job's own material, and it is what the preset is looked up by when the
/// cutter does not name one: a job for a CPVC blank cuts with CPVC's numbers even if the operator
/// only typed `library` on the tool. Before that, such a job fell back to the tool's *first*
/// preset — aluminum on most of the library — which is a worse answer than the blank's own resin.
pub(super) fn tool_from_param(
    index: usize,
    p: &CamToolParam,
    cut: &solidcraft_doc::cam::CamCut,
    blank_material: &str,
    cmd: &'static str,
) -> Result<solidcraft_doc::cam::CamTool> {
    let field = |name: &str| format!("tools[{index}].{name}");

    // The library is read once and held for the whole function: a tool borrowed from it is used
    // down to the row this builds, so the `Arc` has to outlive the borrow.
    let catalogue = crate::tool_library::library().map_err(|e| bad(cmd, e))?;
    let lib = match p.library.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => {
            let tool = catalogue.tool(id).ok_or_else(|| {
                bad(
                    cmd,
                    format!(
                        "{}: `{id}` is not a tool in the library: `tool.library` lists them by family and kind, and an id looks \
                         like `ball-endmills/makera-metal-1-3mm`",
                        field("library")
                    ),
                )
            })?;
            if !tool.usable() {
                return Err(bad(cmd, format!("{}: `{id}` is a {}, which a milling job cannot cut with", field("library"), tool.kind.as_str())));
            }
            Some(tool)
        }
        None => None,
    };

    // The preset: the material the tool names, else the blank's own (a CPVC job cuts CPVC's
    // numbers without the operator repeating it), else the tool's first. The material the numbers
    // came from is kept on the tool, so the setup sheet can print it.
    //
    // A cutter typed in by hand names no library entry, so it has no preset of its own. It is not
    // left at the engine's defaults then: the library publishes this material's numbers for the
    // nearest cutter of the same shape and size, and those are what it runs at (see
    // [`crate::tool_library::material_numbers`]). Without that, a `pvc` job and an
    // `aluminum_6061` job on the same typed-in Ø3.175 flat cut at the same feed, and the program's
    // header naming the material is the only place the choice showed.
    let wanted = p.material.as_deref().map(str::trim).filter(|m| !m.is_empty()).unwrap_or(blank_material);

    // **The shape, and the difference between "flat" and "not said".** A caller who names a kind
    // states it; a library tool publishes it; a caller who names neither has said nothing, and the
    // document keeps that silence (`CamTool.kind` empty, which the planner reads as a flat cutter —
    // see `tool_type`). Writing `flat` in for a cutter nobody described is how a program came to
    // call a named O-flute a flat one; the banner now quotes only what the entry states, so the
    // entry must not acquire a word it was never given. The *plan* still needs an answer, and
    // `plan_kind` below is that answer, kept apart from what is saved.
    let kind = match p.kind.as_deref().map(normalize_kind) {
        Some(k) => k,
        None => lib.map(|t| t.kind.as_str().to_string()).unwrap_or_default(),
    };
    if !kind.is_empty() && !matches!(kind.as_str(), "flat" | "ball" | "drill" | "engraving" | "chamfer" | "thread_mill") {
        return Err(bad(
            cmd,
            format!("{}: `{kind}` is not a tool shape a job plans with: flat, ball, drill, engraving, chamfer or thread_mill", field("kind")),
        ));
    }
    // What the planner cuts with. An unstated shape plans as a flat cutter, which is the reading
    // that never cuts outside what an unknown bit would — `resolve_tool` says the same thing.
    let plan_kind = if kind.is_empty() { "flat".to_string() } else { kind.clone() };
    let diameter = p.diameter.or(lib.and_then(|t| t.diameter)).unwrap_or(0.0);
    if !diameter.is_finite() || diameter <= 0.0 {
        return Err(bad(cmd, format!("{}: a tool needs a cutting diameter in millimetres", field("diameter"))));
    }
    // **A stated number is judged here too.** The `cam.job.create` rack is the same row a document
    // or an import can carry as a library entry, and this path used to `filter(is_finite && > 0)`
    // the negative away: `flute_length: -5` became cam-core's 12 mm default, so the job the
    // operator wrote and the cutter the planner used were two tools. Only a *stated* number is
    // judged — an absent one is the library's, or the planner's documented default.
    if let Some(shank) = p.shank
        && (!shank.is_finite() || shank < 0.0)
    {
        return Err(bad(
            cmd,
            format!("{}: a shank has to be a finite width of zero or more (0 holds the cutter by its own diameter), not {shank}", field("shank")),
        ));
    }
    for (name, v) in [("flute_length", p.flute_length), ("overall_length", p.overall_length)] {
        if let Some(v) = v
            && (!v.is_finite() || v <= 0.0)
        {
            return Err(bad(cmd, format!("{}: a length in millimetres has to be greater than zero, not {v}", field(name))));
        }
    }
    for (name, v) in [("corner_radius", p.corner_radius), ("tip_diameter", p.tip_diameter)] {
        if let Some(v) = v
            && (!v.is_finite() || v < 0.0)
        {
            return Err(bad(cmd, format!("{}: a width in millimetres has to be zero or more, not {v}", field(name))));
        }
    }
    if let Some(angle) = p.tip_angle
        && (!angle.is_finite() || !(0.0..180.0).contains(&angle))
    {
        return Err(bad(cmd, format!("{}: an included angle is between 0 and 180 degrees, not {angle}", field("tip_angle"))));
    }

    let is_aluminum = !wanted.trim().is_empty() && !borrows_library_numbers(wanted);
    let mut preset: Option<crate::tool_library::ToolPreset> = lib.and_then(|t| {
        if is_aluminum {
            // For aluminum jobs, never fall back to a Hardwood/Plastic first preset when a tool
            // publishes no aluminum row (e.g. `spiral-o-3-175-25mm`): match by aluminum material
            // family only, else leave `None` so aluminum numbers are derived from cutter geometry.
            let family = crate::tool_library::material_family(wanted);
            t.presets
                .iter()
                .find(|pr| pr.material.trim().eq_ignore_ascii_case(wanted.trim()))
                .or_else(|| t.presets.iter().find(|pr| crate::tool_library::material_family(&pr.material) == family))
        } else {
            t.preset(wanted)
        }
    }).cloned();
    if preset.is_none()
        && lib.is_none()
        && borrows_library_numbers(wanted)
        && let Some((numbers, _id)) = crate::tool_library::material_numbers(wanted, &plan_kind, diameter)
    {
        preset = Some(numbers);
    }
    let preset_material = preset.as_ref().map(|pr| pr.material.clone());
    let preset = preset.as_ref();
    let shank = p.shank.or(lib.and_then(|t| t.shaft)).unwrap_or(diameter);
    let flutes = p.flutes.or(lib.and_then(|t| t.flutes).and_then(|f| u32::try_from(f).ok())).unwrap_or(1);
    // The library is the only place a flute length is written down; carry it through, or every
    // tool in the 126-tool catalogue is held to the planner's 12 mm default and any cut deeper
    // than that is refused whatever bit the job picked.
    let flute_length = p.flute_length.or(lib.and_then(|t| t.flute_length)).filter(|f| f.is_finite() && *f > 0.0);
    // The rest of the cutter's shape comes from the same place and by the same rule: a number the
    // caller gave wins, else the library's, else nothing at all. *Nothing at all* is a real answer
    // — it is what the simulation draws as "this field is not in the library" instead of a
    // plausible-looking cutter that is not the job's tool.
    let overall_length = p.overall_length.or(lib.and_then(|t| t.overall_length)).filter(|f| f.is_finite() && *f > 0.0);
    let tip_angle = p.tip_angle.or(lib.and_then(|t| t.tip_angle)).filter(|a| a.is_finite() && *a > 0.0 && *a < 180.0);
    let corner_radius = p.corner_radius.or(lib.and_then(|t| t.corner_radius)).filter(|r| r.is_finite() && *r > 0.0);
    let tip_diameter = p.tip_diameter.or(lib.and_then(|t| t.tip_diameter)).filter(|d| d.is_finite() && *d > 0.0);
    let rpm = p.rpm.or(preset.and_then(|pr| pr.rpm)).unwrap_or(DEFAULT_RPM);
    // The feed per revolution — the chipload — is derived, not converted: both a chipload the
    // caller typed in and one the pack publishes mean millimetres of material per turn, and both
    // go through the one formula in `tool_library::feed_from_per_rev`:
    //
    //     feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]
    //
    // A chipload the caller gave is checked rather than silently dropped: zero or negative is a
    // setup mistake, not a feed of nothing.
    let feed_per_rev = match p.feed_per_rev {
        Some(v) if !v.is_finite() || v <= 0.0 => {
            return Err(bad(cmd, format!("{}: feed_per_rev is millimetres per revolution, so it must be a positive number", field("feed_per_rev"))));
        }
        Some(v) => Some(v),
        None => preset.and_then(|pr| pr.feed_per_rev).filter(|v| v.is_finite() && *v > 0.0),
    };
    let derived = feed_per_rev.and_then(|per_rev| crate::tool_library::feed_from_per_rev(rpm, per_rev));
    // **The material's own chip, at the speed this job turns the cutter.** A preset publishes a
    // *rate* beside the rpm it was computed for (`1520` mm/min at `15 000` rpm on the Ø3.175 O-flute
    // in PVC); taken as the rate at a lower spindle the same number is a thinner chip, and on a
    // thermoplastic a thin chip is heat in the wall rather than a lighter cut. So the feed is the
    // cutter's own row read at this job's rpm — 1 216 mm/min at 12 000 rpm for that cutter,
    // 0.1013 mm per tooth either way — and, for a cutter the library has no row for, the material's
    // own ratio at that speed (`chip_feed`). Aluminium keeps the library's rate (and, with no preset
    // at all, the job's own numbers): those are the numbers every aluminium program posted before a
    // material could name a preset cut at.
    let library_feed = if !wanted.trim().is_empty() && borrows_library_numbers(wanted) {
        preset
            .and_then(|pr| crate::tool_library::feed_at(pr, rpm))
            .or_else(|| crate::tool_library::chip_feed(wanted, diameter, u64::from(flutes), rpm))
    } else if is_aluminum && lib.is_some() && plan_kind == "flat" && diameter >= 3.175 - 1e-6 {
        // Derive stiffness- and diameter-scaled aluminum nominal feed from the engine's Ø3.175
        // baseline (`cut.feed`, 800 mm/min @ 12 000 rpm): long-reach 1/8" cutters (L/D > 6) derate
        // gently into the moderate ~770–800 mm/min band, while wider stiffer metal cutters (Ø4–Ø6)
        // scale smoothly with diameter instead of inheriting Makera's flat F500 copy-paste preset.
        let dia_scale = if diameter > 3.175 { (diameter / 3.175).powf(0.75) } else { 1.0 };
        let ld_scale = match flute_length {
            Some(fl) if fl / diameter > 6.0 => (6.0 / (fl / diameter)).powf(0.15),
            _ => 1.0,
        };
        let rpm_scale = (rpm / DEFAULT_RPM).clamp(0.25, 1.5);
        let geom_feed = ((cut.feed.max(1.0) * dia_scale * ld_scale * rpm_scale) / 10.0).round() * 10.0;
        let geom_feed = geom_feed.clamp(200.0, 1600.0);
        match preset.and_then(|pr| crate::tool_library::feed_mm_min(pr, rpm)) {
            Some(pf) => Some(pf.max(geom_feed)),
            None => Some(geom_feed),
        }
    } else {
        preset.and_then(|pr| crate::tool_library::feed_mm_min(pr, rpm))
    };
    // A drill's only cutting motion is its plunge, so a chipload becomes its plunge rate too.
    let plunge = p.plunge.or(if plan_kind == "drill" { derived } else { None }).or(preset.and_then(|pr| pr.plunge)).unwrap_or(cut.plunge);
    let feed = p
        .feed
        .or(if p.feed_per_rev.is_some() { derived } else { None })
        .or(library_feed)
        .unwrap_or_else(|| if plan_kind == "drill" { plunge } else { cut.feed });
    let stepdown = p
        .stepdown
        .or(preset.and_then(|pr| pr.stepdown).map(|sd| {
            // Matching the aluminum feed scaling above: wider stiffer Ø4–Ø6 aluminum flat mills
            // should not inherit Makera's 0.2 mm copy-paste slotting stepdown shallower than the
            // Ø3.175 baseline (`cut.stepdown`), which otherwise makes a Ø6 mill take 5× more levels
            // and run slower than a Ø3.175 cutter.
            if is_aluminum && lib.is_some() && plan_kind == "flat" && diameter > 3.175 + 1e-6 {
                sd.max(cut.stepdown)
            } else {
                sd
            }
        }))
        .unwrap_or(cut.stepdown);
    let stepover = p.stepover.or(preset.and_then(|pr| pr.stepover)).unwrap_or(cut.stepover);
    let name = p
        .name
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .or_else(|| lib.map(|t| t.name.clone()))
        .unwrap_or_else(|| format!("T{}", p.number));

    Ok(solidcraft_doc::cam::CamTool {
        number: p.number,
        diameter,
        shank,
        flutes,
        flute_length,
        overall_length,
        tip_angle,
        corner_radius,
        tip_diameter,
        feed_per_rev,
        rpm,
        name,
        kind,
        library: p.library.as_deref().map(str::trim).unwrap_or("").to_string(),
        material: preset_material.unwrap_or_default(),
        cut: Some(solidcraft_doc::cam::CamCut { feed, plunge, stepdown, stepover }),
        // Stated by the caller, never derived: a cutter is hand-loaded because somebody chucks it,
        // and no library entry, preset or machine profile can decide that.
        hand_loaded: p.hand_loaded,
    })
}

/// One cutter from the built-in library, resolved exactly as `cam.job.create` resolves it.
///
/// The planner's rack proposals come through here so the cutter a plan prices is the cutter
/// `cam.plan.accept` mounts: one resolution, not two that could disagree about a diameter, a
/// flute length or a material preset.
pub(crate) fn library_cutter(
    number: i64,
    library_id: &str,
    material: &str,
    cut: &solidcraft_doc::cam::CamCut,
    cmd: &'static str,
) -> Result<solidcraft_doc::cam::CamTool> {
    let p = CamToolParam { number, library: Some(library_id.to_string()), material: Some(material.to_string()), ..CamToolParam::default() };
    tool_from_param(0, &p, cut, material, cmd)
}

/// A cutter of a job's rack, resolved against the machine without building a job: the numbers it
/// runs at and what the machine says about holding it.
pub(crate) fn resolve_cutter(
    index: usize,
    profile: &MachineProfile,
    setup: &solidcraft_doc::cam::CamSetup,
    t: &solidcraft_doc::cam::CamTool,
    cmd: &'static str,
) -> Result<JobTool> {
    resolve_tool(index, profile, setup, t, cmd)
}

/// Whether the job's rack still holds every cutter its operations name.
///
/// This is the check that makes a rack proposal safe. A *plan* may name a cutter the machine does
/// not hold yet — that is the point of `needs_loading` — but a *program* may not: an operation
/// taken from a proposal onto a pocket that was never mounted posts an `M6 T<n>` the machine
/// cannot answer, or answers with a different cutter. `cam.plan.accept` mounts what it takes, so an
/// accepted plan passes; a software rack edited out from under its operations does not.
pub(crate) fn rack_matches(job: &CamJob) -> std::result::Result<(), String> {
    // The rack as the document spells it. `setup.tools` is empty for every single-tool job — the
    // common case, and every document written before a job could hold several — where the cutter is
    // `setup.tool` alone. Reading only `tools` made a fresh job "stale" against its own rack.
    let rack: Vec<&solidcraft_doc::cam::CamTool> = if job.setup.tools.is_empty() { vec![&job.setup.tool] } else { job.setup.tools.iter().collect() };
    for op in &job.setup.operations {
        let slot = op.tool.unwrap_or(job.setup.tool.number);
        if !rack.iter().any(|t| t.number == slot) {
            let slots: Vec<String> = rack.iter().map(|t| format!("T{}", t.number)).collect();
            return Err(format!(
                "`{}` runs on T{slot}, and this job's rack does not hold it (it holds {}): the program and the software rack \
                 disagree about which cutters are in the machine. Accept the plan that proposed it — `cam.plan.accept` mounts \
                 what it accepts — or add the cutter with `cam.tools.set`, then post",
                op.id,
                if slots.is_empty() { "nothing".to_string() } else { slots.join(", ") }
            ));
        }
    }
    for t in &job.tools {
        match rack.iter().find(|s| s.number == t.number) {
            Some(spec) if (spec.diameter - t.tool.diameter).abs() <= 1e-9 => {}
            Some(spec) => {
                return Err(format!(
                    "T{} is {:.3} mm in the job's tool table and {:.3} mm in the rack the program was planned on: the \
                     software rack is stale, or the pocket has been re-loaded without the program being re-planned. \
                     Set the rack again with `cam.tools.set` (or re-plan) before posting",
                    t.number, spec.diameter, t.tool.diameter
                ));
            }
            None => {
                return Err(format!(
                    "T{} is in the program's own rack and not in the job's tool table: the software rack is stale. \
                     Set it again with `cam.tools.set` before posting",
                    t.number
                ));
            }
        }
    }
    Ok(())
}

/// A tool kind as the setup spells it: `Drill`, `drill` and `DRILL` are one shape, and the
/// library's names (`engraving`, `thread_mill`) pass through.
pub(super) fn normalize_kind(text: &str) -> String {
    text.trim().to_ascii_lowercase().replace([' ', '-'], "_")
}

/// The cutter shape `cam-core` plans with, from the setup's own kind string.
///
/// A V-bit, a chamfer mill and an engraving bit are [`cam_core::ToolType::Cone`] — one shape, one
/// outline, read by the planner, the simulation and the verifier alike. Only a pointed tool whose
/// included angle nobody stated falls back to a flat cutter of its waist (see [`resolve_tool`]).
/// A thread mill stays flat: what it cuts is a helix and this build has no operation for one.
pub(super) fn tool_type(kind: &str) -> Option<cam_core::ToolType> {
    match normalize_kind(kind).as_str() {
        "" | "flat" | "thread_mill" => Some(cam_core::ToolType::Flat),
        "ball" => Some(cam_core::ToolType::Ball),
        "drill" => Some(cam_core::ToolType::Drill),
        // **A V-bit, a chamfer mill and an engraving bit are one shape: a cone.** Whether the
        // taper can be modelled is decided by the angle the setup states, not by the name: with
        // an included tip angle the cutter is [`ToolType::Cone`] and every consumer — planning,
        // simulation, verification — reads the same outline; without one there is no shape to
        // model and it stays a flat cutter of its waist, which is narrower than the cone at every
        // depth and so never cuts outside what the bit really would. `resolve_tool` says so in
        // the job's notes rather than leaving the operator to discover it.
        "engraving" | "chamfer" => Some(cam_core::ToolType::Cone),
        _ => None,
    }
}

/// **The operator's `loadable` list as a job stores it**: the library ids this machine may be
/// loaded with, trimmed, with blank entries dropped.
///
/// An id the catalogue does not hold is refused here rather than kept: `cam.plan` only proposes a
/// cutter this list names, so a typo would be a wish that can never be granted — `needs_loading`
/// would stay empty forever and nothing would say why (t_5bcc74fd). Judged only when the library
/// can be read at all; a library this build cannot open is `choose_loads`'s own sentence.
fn loadable_ids(list: &[String], cmd: &'static str) -> Result<Vec<String>> {
    let ids: Vec<String> = list.iter().map(|id| id.trim().to_string()).filter(|id| !id.is_empty()).collect();
    if let Ok(lib) = crate::tool_library::library()
        && let Some(unknown) = ids.iter().find(|id| !lib.tools.iter().any(|t| t.id == **id))
    {
        return Err(bad(
            cmd,
            format!(
                "loadable names `{unknown}`, which the tool library does not hold: name the ids `tool.library` lists \
                 (a Ø1.6 mm drill is `drill-bits/1-6-12mm-drill`), or leave `loadable` out and the plan proposes no \
                 cutter at all — the rack is what the machine really carries"
            ),
        ));
    }
    Ok(ids)
}

/// The slot rules of a job, checked once for the whole tool list.
///
/// This is where the library's *labels* stop and the machine's *pockets* begin. Three refusals,
/// each naming the field the caller has to change:
///
/// * more tools than the ATC has pockets (`tools`, against `atc.slots`),
/// * two tools in one pocket (`tools[i].number`) — the change would collide,
/// * a slot outside the rack (`tools[i].number`) — except a number the firmware takes as a **manual
///   change** ([`machine::ToolSlot::Manual`]). Any job, single- or multi-tool, may name one: the
///   program's `M6` stops the machine there, the operator swaps the bit by hand, and it carries on.
///   That is the workflow the operator already runs, and refusing it only hid a stop the firmware
///   knows how to make. What *is* still refused are the ambiguous racks: two rows in one pocket, a
///   number the profile will not take at all, and a row naming the empty spindle or the probe's dock.
/// * a **second hand-loaded** cutter (`tools[i].hand_loaded`) — one is fitted before the run and
///   both are in the operator's hands, so the program could not reach the second without a stop.
///
/// A hand-loaded row is exempt from every *pocket* rule: it is never fetched, so six ATC tools and
/// one hand-held cutter is a legal rack on a six-pocket machine, and the hand-loaded row's number
/// needs no pocket. The two numbers the machine physically reserves still keep their meaning —
/// `T0` is the empty spindle, and the probe's dock is not a cutter.
pub(super) fn check_tool_slots(profile: &MachineProfile, tools: &[solidcraft_doc::cam::CamTool], cmd: &'static str) -> Result<()> {
    let slots = i64::from(profile.atc.slots);
    // **Only the pocketed cutters count against the rack.** A hand-loaded row is not in a pocket:
    // the changer never fetches it, so a six-pocket machine can carry six ATC tools *and* the one
    // cutter in the operator's hand.
    let pocketed: Vec<&solidcraft_doc::cam::CamTool> = tools.iter().filter(|t| !t.hand_loaded).collect();
    if pocketed.len() as i64 > slots {
        return Err(bad(
            cmd,
            format!(
                "tools: this job names {} ATC tools and `{}` has {slots} ATC pockets (atc.slots): the changer cannot hold more, \
                 so drop {} or plan a second job",
                pocketed.len(),
                profile.id,
                pocketed.len() as i64 - slots
            ),
        ));
    }
    // **One hand-loaded cutter per program.** It is fitted before the run and zeroed by hand, and a
    // program that reached for a second one mid-run would have to stop for a change nobody planned
    // — so the second row is refused here rather than posted as a stop.
    if let Some(first_at) = tools.iter().position(|t| t.hand_loaded)
        && let Some(t) = tools[first_at + 1..].iter().find(|t| t.hand_loaded)
    {
        let first = tools[first_at].number;
        return Err(bad(
            cmd,
            format!(
                "tools: T{} and T{} are both hand-loaded, and a program can hold one cutter in the spindle at a time: a \
                 hand-loaded tool is fitted and zeroed before the run, so a second one would stop the program for a change \
                 the operator cannot make. Keep one hand-loaded cutter (T{first}) and give the other row an ATC pocket",
                first, t.number
            ),
        ));
    }
    for (i, t) in tools.iter().enumerate() {
        if t.hand_loaded {
            // A hand-loaded cutter has no pocket to be checked against, but its number is still the
            // word the program's comment prints and the id every reply uses, so the two numbers the
            // machine reserves keep their meaning: the probe's dock, and the empty spindle.
            match profile.slot_of(t.number) {
                Err(v) => return Err(bad(cmd, format!("tools[{i}].number: {v}"))),
                Ok(machine::ToolSlot::Empty) => {
                    return Err(bad(
                        cmd,
                        format!("tools[{i}].number: T{} is the empty spindle: name the cutter the hand-loaded row is", t.number),
                    ));
                }
                Ok(machine::ToolSlot::Probe) => {
                    return Err(bad(
                        cmd,
                        format!("tools[{i}].number: T{} is the wireless probe's dock: a hand-loaded row is a cutter, not the probe", t.number),
                    ));
                }
                // A pocket or a number outside the rack: neither means anything for a cutter that
                // is never fetched. The label is the operator's to choose.
                Ok(_) => {}
            }
            continue;
        }
        // The profile has the last word on a number: a rack pocket, a manual change, the probe
        // dock, or a number its firmware ALARMs on — and it says which in its own words.
        match profile.slot_of(t.number) {
            Ok(machine::ToolSlot::Rack(_)) => {}
            // **A manual change is a legal tool in any program.** The number is outside the rack,
            // so the firmware's `M6` stops the machine and waits for the operator to fit the bit
            // by hand — the workflow this shop already uses. A multi-tool job may lean on it just
            // as a single-tool one does; the stop is posted, and the post says what to fit (`post`);
            // refusing it here hid a stop the machine knows how to make.
            Ok(machine::ToolSlot::Manual(_)) => {}
            Ok(_) => {
                // The probe dock and the empty spindle: the cutter check has the right words for
                // both, and it is the check the job's own tools go through anyway.
                let shank = if t.shank > 0.0 { t.shank } else { t.diameter };
                match profile.check_cutter(t.number, shank) {
                    Err(v) => return Err(bad(cmd, format!("tools[{i}].number: {v}"))),
                    Ok(_) => {
                        return Err(bad(cmd, format!("tools[{i}].number: T{} is not a pocket a job can cut from", t.number)));
                    }
                }
            }
            Err(v) => return Err(bad(cmd, format!("tools[{i}].number: {v}"))),
        }
    }
    for (i, t) in tools.iter().enumerate() {
        if let Some(j) = tools[..i].iter().position(|o| o.number == t.number) {
            return Err(bad(
                cmd,
                format!(
                    "tools[{i}].number: T{} is already tools[{j}]'s slot, and two tools in one pocket collide at the change: \
                     renumber one of them (the library's own numbers are family labels — 85 of its tools say T1)",
                    t.number
                ),
            ));
        }
    }
    Ok(())
}

/// **The hand-loaded cutter is the one in the spindle when the program starts.**
///
/// The row exists so that the machine never fetches that cutter and never measures it: the operator
/// chucks it and touches Z off before the run. A program is one sequence of builds-up and cuts, so
/// the cutter in the spindle at the start is the cutter the first operation runs with. If a later
/// operation asks for the hand-loaded one, its change block is the `M6` this row exists to avoid —
/// and [`check_tool_slots`] allows at most one such cutter, so the answer is always the same: move
/// its operations to the front, or give it a pocket.
///
/// Checked per program, because a two-sided job is two files: each is loaded separately, so side B
/// may start with the hand-loaded cutter even when side A does not. A rotary job is one program over
/// every index, so it is checked as one sequence.
fn check_hand_loaded_order(job: &CamJob, cmd: &'static str) -> Result<()> {
    let Some(hand) = job.tools.iter().find(|t| t.hand_loaded) else { return Ok(()) };
    let programs: Vec<u8> = if job.is_rotary() {
        vec![0]
    } else {
        (0..job.setup.setup_count()).filter_map(|s| u8::try_from(s).ok()).collect()
    };
    for s in programs {
        // The order the **program** runs, which is the planned operations' order, not the order the
        // setup's rows were typed in: `cam.toolpath.set {index}` moves an operation in the program.
        let runs: Vec<(&str, &str)> = job
            .operations
            .iter()
            .filter(|op| job.is_rotary() || job.setup_of(&op.id) == s)
            .map(|op| (op.id.as_str(), op.tool.as_str()))
            .collect();
        let which = if job.is_rotary() || job.setup.setup_count() > 1 {
            format!("setup {}", super::view::setup_name(job, usize::from(s)))
        } else {
            "the program".to_string()
        };
        hand_loaded_in_order(hand.number, &which, &runs, cmd)?;
    }
    Ok(())
}

/// **The rule itself, over one program's operations in run order** — `(id, tool id)` pairs.
///
/// Split out from [`check_hand_loaded_order`] because an operation is also *inserted* into a job
/// without replanning it (`cam.toolpath.add`), and there the order exists only hypothetically
/// until the row is spliced in: the caller builds the list it would make and asks this.
pub(super) fn hand_loaded_in_order(hand: i64, which: &str, runs: &[(&str, &str)], cmd: &'static str) -> Result<()> {
    let hid = format!("T{hand}");
    // A program starts with its first operation's cutter. Nothing to compare for an empty program,
    // and nothing to refuse when the hand-loaded cutter is already first.
    let Some((first_id, first_tool)) = runs.first() else { return Ok(()) };
    if *first_tool == hid {
        return Ok(());
    }
    let Some(at) = runs.iter().position(|(_, t)| *t == hid) else { return Ok(()) };
    let before = runs.get(at - 1).map_or("", |(id, _)| *id);
    Err(bad(
        cmd,
        format!(
            "tools: T{hand} is hand-loaded, so it is the cutter in the spindle when {which} starts — but `{first_id}` runs \
             {first_tool} first, and `{before}` is the operation just before the one that asks for T{hand}. A change to it \
             in the middle of a program is exactly the `M6` a hand-loaded row exists to avoid: put the operations that run \
             T{hand} first, or give T{hand} an ATC pocket"
        ),
    ))
}

/// The flute and overall length the library publishes for a tool id, mm; `(None, None)` when the
/// setup names no library entry (or the catalogue cannot be read).
///
/// A setup written before those two fields existed — and any design re-opened from one — names its
/// cutter by library id alone. The numbers are in the library, and the assembly the keep-out clip,
/// the fixture sweep and the clearance report are all built from them: a rack entry with neither
/// length is a cutter with no shank and no collet, so a clamp the shank would have hit reads as
/// clear and the keep-out is quietly ignored. Filling them here is the same rule the planner
/// already applies to the flute length in `resolve_tool`.
fn library_lengths(id: &str) -> (Option<f64>, Option<f64>) {
    let positive = |v: Option<f64>| v.filter(|f| f.is_finite() && *f > 0.0);
    let id = id.trim();
    if id.is_empty() {
        return (None, None);
    }
    let Ok(catalogue) = crate::tool_library::library() else {
        return (None, None);
    };
    catalogue.tools.iter().find(|e| e.id == id).map_or((None, None), |e| (positive(e.flute_length), positive(e.overall_length)))
}

/// One tool of the setup, resolved against the machine: the cutter the planner uses, the numbers
/// it runs at, and what the machine says about it.
pub(super) fn resolve_tool(
    index: usize,
    profile: &MachineProfile,
    setup: &solidcraft_doc::cam::CamSetup,
    t: &solidcraft_doc::cam::CamTool,
    cmd: &'static str,
) -> Result<JobTool> {
    let at = format!("tools[{index}] (T{})", t.number);
    if !t.diameter.is_finite() || t.diameter <= 0.0 {
        return Err(bad(cmd, format!("{at}.diameter: a tool needs a positive cutting diameter in millimetres")));
    }
    // **A stated number is a measurement, and this is where it stops being filtered.** The setup is
    // a document a hand edit or an import can write, so a negative or NaN flute length reaches here
    // even when `tool.add` refuses the same row in the library. Dropping it with
    // `filter(is_finite && > 0)` made the job plan a cutter whose flute was cam-core's 12 mm default
    // and check the row that was written, which is the substitution this guard ends: the impossible
    // number is refused by name, in the field it was written in.
    if !t.shank.is_finite() || t.shank < 0.0 {
        return Err(bad(
            cmd,
            format!("{at}.shank: a shank has to be a finite width of zero or more (0 holds the cutter by its own diameter), not {}", t.shank),
        ));
    }
    for (field, v) in [("flute_length", t.flute_length), ("overall_length", t.overall_length)] {
        if let Some(v) = v
            && (!v.is_finite() || v <= 0.0)
        {
            return Err(bad(cmd, format!("{at}.{field}: a length in millimetres has to be greater than zero, not {v}")));
        }
    }
    for (field, v) in [("corner_radius", t.corner_radius), ("tip_diameter", t.tip_diameter)] {
        if let Some(v) = v
            && (!v.is_finite() || v < 0.0)
        {
            return Err(bad(cmd, format!("{at}.{field}: a width in millimetres has to be zero or more, not {v}")));
        }
    }
    if let Some(angle) = t.tip_angle
        && (!angle.is_finite() || !(0.0..180.0).contains(&angle))
    {
        return Err(bad(cmd, format!("{at}.tip_angle: an included angle is between 0 and 180 degrees, not {angle}")));
    }
    let Some(kind) = tool_type(&t.kind) else {
        return Err(bad(cmd, format!("{at}.kind: `{}` is not a tool shape a job plans with: flat, ball or drill", t.kind)));
    };
    // The shank is what the collet grips, not the cutting diameter; a setup that names none holds
    // the cutter by its own diameter.
    let shank = if t.shank > 0.0 { t.shank } else { t.diameter };
    // **The shape the planner and the simulation see.** A V-bit with an angle is a cone — the one
    // shape all three consumers read — and a pointed tool whose angle nobody wrote down has no
    // taper to model: it is planned as a flat cutter of its waist, which is narrower at every
    // depth than the cone is and so never cuts outside what the bit would. That fallback is said
    // in the job's notes, never left to be discovered on the part.
    let tip_angle = t.tip_angle.filter(|a| a.is_finite() && *a > 0.0 && *a < 180.0);
    let mut notes: Vec<String> = Vec::new();
    let kind = match (kind, tip_angle) {
        (cam_core::ToolType::Cone, Some(angle)) => {
            let mut c = Tool::cone(format!("T{}", t.number), t.diameter, angle, t.tip_diameter.unwrap_or(0.0));
            c.shank = Some(shank);
            c.flutes = if t.flutes == 0 { 1 } else { t.flutes };
            c
        }
        (cam_core::ToolType::Cone, None) => {
            notes.push(format!(
                "T{} is a {} with no included tip angle, so its taper cannot be modelled: it is planned as a flat \
                 cutter of its {:.3} mm waist, and an `engrave` or `vcarve` with it is refused. Give the tool its \
                 `tip_angle` to cut lettering",
                t.number,
                normalize_kind(&t.kind),
                t.diameter
            ));
            let mut f = Tool::new(format!("T{}", t.number), cam_core::ToolType::Flat, t.diameter);
            f.shank = Some(shank);
            f.flutes = if t.flutes == 0 { 1 } else { t.flutes };
            f
        }
        (k, _) => {
            let mut f = Tool::new(format!("T{}", t.number), k, t.diameter);
            f.shank = Some(shank);
            f.flutes = if t.flutes == 0 { 1 } else { t.flutes };
            f
        }
    };
    let mut tool = kind;
    // The assembly's heights: what the setup states, else what the library entry it names does.
    // The flute length is what decides whether a cutter can reach a deep floor, so it must be the
    // cutter's real one. A setup written before the field existed (or an imported document) names
    // the cutter by its library id and no length of its own; reading the library's entry is the
    // difference between refusing a 25.8 mm outline on a 32 mm-long cutter and cutting it.
    let (lib_flute, lib_overall) = library_lengths(&t.library);
    let flute = t.flute_length.filter(|f| *f > 0.0).or(lib_flute);
    if let Some(fl) = flute {
        tool.flute_length = fl;
    }
    tool.rpm = if t.rpm > 0.0 { t.rpm } else { DEFAULT_RPM };
    // **The corner the finishing passes read.** A bull nose is flat out to `radius − corner` and
    // rounded by its own corner from there, and that corner is what decides where a 3D finish can
    // reach. It is the tool's number, not the operation's: a Ø6 bull with a 1 mm corner finishes a
    // 1 mm fillet and leaves a 2 mm one standing. A bull nose whose corner nobody stated is planned
    // as a square corner — never wider than the real cutter — and the job says so by name.
    tool.corner_radius = match (tool.kind, t.corner_radius.filter(|c| c.is_finite() && *c > 0.0)) {
        (cam_core::ToolType::Bull, None) => {
            notes.push(format!(
                "T{} is a bull nose with no `corner_radius`, so it is planned as a square-cornered cutter of its {:.3} mm diameter: \
                 give the tool its corner radius and a waterline, parallel or pencil pass will follow a surface {} can actually reach",
                t.number, t.diameter, "it"
            ));
            None
        }
        (_, corner) => corner,
    };
    tool.validate().map_err(|e| bad(cmd, format!("{at}: {e}")))?;

    let material = if t.material.trim().is_empty() { setup.stock.material.as_str() } else { t.material.trim() };
    let cut = match &t.cut {
        Some(c) => c.clone(),
        // **Silence follows the material, and follows it every time the job is planned.** A number
        // the rack states is the operator's and stands; a number it does not state used to be the
        // job's own fallback for ever, frozen at whatever `cam.job.create` was told. The preset is
        // the answer that moves with the blank's material and with the library, which is what a
        // document that gains a material — or a library whose PVC rows are corrected — needs.
        None if !material.trim().is_empty() && borrows_library_numbers(material) => {
            seeded_cut(t, material, tool.rpm, &setup.cut, &setup.cut_typed)
        }
        None => setup.cut.clone(),
    };
    let settings = Settings {
        feed: cut.feed,
        plunge: cut.plunge,
        stepdown: cut.stepdown,
        stepover: cut.stepover,
        safe_z: setup.safe_z,
        retract_z: setup.retract_z,
        rpm: None,
        pin_feed: false,
    };
    settings.validate().map_err(|e| bad(cmd, format!("{at}: {e}")))?;

    // What the machine allows, in its own words: a slot outside its rack names `atc.slots`, a
    // shank no collet holds `spindle.collets`, a feed past the clamp `feeds.max_feed_xy`.
    let mut machine_notes = profile.check_cutter(t.number, shank).map_err(|v| bad(cmd, format!("{at}: {v}")))?;
    notes.append(&mut machine_notes);
    // **A hand-loaded cutter is not a manual change.** It is the whole point of the row that the
    // program does not ask the changer for it, so the firmware's "this number is outside the rack,
    // the job will stop for it" is replaced by what actually happens: the program posts no `M6` at
    // all, and nothing measures the tool. Said here rather than in the post, because this note is
    // what the setup sheet prints under the tool and what the panel shows before a file is posted.
    if t.hand_loaded {
        notes.retain(|n| !n.contains("manual change"));
        notes.push(format!(
            "T{} is hand-loaded (no ATC pocket): the program posts no `M6` for it, so nothing measures its length — there is no \
             `G43` in this firmware and the `M6` is what drives the fixed setter. Your own Z zero is the only length it has, \
             and an air cut is still the first article",
            t.number
        ));
    }
    profile.check_feed(settings.feed).map_err(|v| bad(cmd, format!("{at}.feed: {v}")))?;
    profile.check_plunge(settings.plunge).map_err(|v| bad(cmd, format!("{at}.plunge: {v}")))?;
    profile.check_rpm(tool.rpm).map_err(|v| bad(cmd, format!("{at}.rpm: {v}")))?;

    // The collet, derived from the shank by the profile's own table (S1 3.0 … S6 8.0 mm, 0.01 mm
    // tolerance). `collet_index_for` is the firmware's answer: it drops an index the controller
    // would silently ignore, so a shank whose only collet is dropped reports no collet here and
    // says so in `notes` from `check_cutter`.
    let collet = profile.collet_for(shank);
    if tool.is_drill() {
        // Where a chipload is known the number in the program is *derived*, and the note says the formula
        // rather than hiding a converted constant: `feed [mm/min] = rpm × feed_per_rev [mm/rev]`.
        // Where the pack publishes neither (every Makera drill preset) the drill feeds at its own
        // plunge rate, which is what the operator's own numbers say, and the note says that too.
        match t.feed_per_rev {
            Some(per_rev) => notes.push(format!(
                "T{} is a drill: its feed is derived from its chipload, rpm × feed_per_rev = {:.0} × {per_rev:.4} = \
                 {:.1} mm/min, and its plunge rate is the same number because a drill's only cutting motion is the plunge",
                t.number, t.rpm, settings.plunge
            )),
            None => notes.push(format!(
                "T{} is a drill: the library publishes no cutting feed for a drill, so this job feeds at its plunge rate \
                 ({:.0} mm/min) — a drill's only cutting motion is the plunge",
                t.number, settings.plunge
            )),
        }
    }

    Ok(JobTool {
        tool,
        number: t.number,
        shank,
        settings,
        collet: profile.collet_index_for(shank),
        collet_dia: collet.map(|c| c.dia),
        name: if t.name.trim().is_empty() { format!("T{}", t.number) } else { t.name.clone() },
        // **The rack's own name for the cutter**, and only when the entry carries one: a slot
        // number standing in for a name (`tool T1, "T1"`) is not worth printing in a program.
        rack_name: {
            let n = t.name.trim();
            (!n.is_empty() && n != format!("T{}", t.number)).then(|| n.to_string())
        },
        library: (!t.library.trim().is_empty()).then(|| t.library.clone()),
        material: (!t.material.trim().is_empty()).then(|| t.material.clone()),
        notes,
        hand_loaded: t.hand_loaded,
        shape: {
            let k = normalize_kind(&t.kind);
            if k.is_empty() { "flat".to_string() } else { k }
        },
        // What the entry itself said, kept beside the planning answer: `None` is a cutter the
        // setup never described, and the program's banner prints no shape word for it.
        stated_shape: {
            let k = normalize_kind(&t.kind);
            (!k.is_empty()).then_some(k)
        },
        flute_length: t.flute_length.filter(|f| f.is_finite() && *f > 0.0).or(lib_flute),
        overall_length: t.overall_length.filter(|f| f.is_finite() && *f > 0.0).or(lib_overall),
        tip_angle: t.tip_angle,
        corner_radius: t.corner_radius,
        tip_diameter: t.tip_diameter,
    })
}

/// The loops a **sketch** hands the cutter, in the job's stock frame.
///
/// Every closed profile of the sketch becomes a loop, projected from the sketch's own plane onto
/// the face: `sketch.text` builds the letterforms as sketch geometry, and what the planner follows
/// is these loops, read from the model as it stands now — so editing the text moves the cut rather
/// than leaving yesterday's letters in the program.
///
/// `plan_job` calls this for every operation the setup already holds. `cam.toolpath.add` calls it
/// for the one operation it is about to add: that operation is not in the setup yet, so the job's
/// map has never seen its sketch, and without this an engraving of a text sketch would be refused
/// as a bug in the engine rather than planned.
pub(super) fn sketch_region(
    state: &solidcraft_doc::ModelState,
    frame: &StockFrame,
    face_z: f64,
    face: usize,
    id: u64,
    op_id: &str,
    cmd: &'static str,
) -> Result<Region> {
    let found = state.sketches.iter().find(|s| s.feature == id).ok_or_else(|| {
        bad(
            cmd,
            format!("`{op_id}`: there is no sketch with feature id {id} to follow — every sketch command answers with the id of the sketch it made"),
        )
    })?;
    // A 2.5D plan cuts in one plane, so a sketch that is not parallel to the face has nothing this
    // job can machine: its loops lie at different heights and the cut cannot follow them.
    let normal = found.plane.normal();
    if normal.z.abs() < 1.0 - 1e-9 {
        return Err(bad(
            cmd,
            format!(
                "`{op_id}`: sketch {id} lies in a plane that is not parallel to the face (its normal is {:.3}, {:.3}, {:.3}): a job cuts in one plane, so draw the sketch on a plane parallel to the face it is engraved in",
                normal.x, normal.y, normal.z
            ),
        ));
    }
    let sketch_z = found.plane.origin.z - frame.top;
    if (sketch_z - face_z).abs() > 1e-6 {
        return Err(bad(
            cmd,
            format!(
                "`{op_id}`: sketch {id} is drawn at z = {sketch_z:.3} mm in the job's frame and face {face} is at z = {face_z:.3} mm: the drawing has to lie on the face it is engraved in, or the cut is somewhere other than the letters"
            ),
        ));
    }
    let mut loops: Vec<Vec<P2>> = Vec::new();
    for profile in &found.profiles {
        for ring in profile.region.loops() {
            let pts: Vec<P2> = ring
                .polyline(SKETCH_POLYLINE_MM)
                .into_iter()
                .filter(|p| p.x.is_finite() && p.y.is_finite())
                .map(|p| {
                    let w = found.plane.to_world(p);
                    P2::new(w.x - frame.centre.x, w.y - frame.centre.y)
                })
                .collect();
            if pts.len() >= 3 {
                loops.push(pts);
            }
        }
    }
    if loops.is_empty() {
        return Err(bad(
            cmd,
            format!(
                "`{op_id}`: sketch {id} encloses no closed profile, so there is no line to follow — a sketch has to close its loops (and a text that is only construction geometry has none)"
            ),
        ));
    }
    Region::resolved(loops).map_err(|e| bad(cmd, format!("`{op_id}`: sketch {id}: {e}")))
}

/// Plan a job from a setup: every number comes from `setup`, every cutter position from the
/// planners.
///
/// This is the one path `cam.job.create` and the document's own setup both take, so a job
/// reopened from a design cannot be planned differently from the one that was set up. It reads
/// the design and computes; it does not touch the session or the document.
pub(super) fn plan_job(s: &Session, setup: &solidcraft_doc::cam::CamSetup, known: Option<MachineProfile>, cmd: &'static str) -> Result<CamJob> {
    let state = s.world_state()?;
    let body = state.bodies.iter().find(|b| b.name == setup.body).ok_or_else(|| bad(cmd, format!("there is no body named `{}`", setup.body)))?;
    let face = usize::try_from(setup.face).map_err(|_| bad(cmd, "the face index is too large"))?;
    let bb = super::face::part_box(&body.body);
    let boxcentre = Vec2::new((bb.min.x + bb.max.x) / 2.0, (bb.min.y + bb.max.y) / 2.0);

    // --- the blank, and where the part sits in it ---------------------------
    let size = setup.stock.size;
    if size.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(bad(cmd, "stock must be three positive numbers of millimetres"));
    }
    let offset = setup.stock.part_offset;
    if offset.iter().any(|v| !v.is_finite()) {
        return Err(bad(cmd, "part_offset must be three numbers of millimetres"));
    }
    if setup.stock.allowance < 0.0 {
        return Err(bad(cmd, "face_allowance must not be negative"));
    }
    let part_w = bb.max.x - bb.min.x;
    let part_h = bb.max.y - bb.min.y;
    let part_t = bb.max.z - bb.min.z;

    // A rotary job turns the part about an axis along X through the blank's own centre. The frame
    // is the flat job's frame with the axis laid on it: Y centred on the axis, Z = 0 at the highest
    // the blank ever reaches (so cutting stays negative), and the work zero on the axis. The part's
    // own index 0 is read from the body turned to that index, which is the same body at A0.
    let rotary = setup.rotary.as_ref();
    // The blank's cross-section: what it really is, so a 50 × 20 bar is a bar and not a Ø50 box.
    // A design written before a section existed says `cylinder` or `square`, and both read exactly
    // as they always did — a square is a rect whose sides are equal, and a cylinder's section is
    // its own diameter at every index.
    let section = rotary.map(|r| {
        BlankSection::of_stock(&setup.stock.shape, size, r.centre)
            .unwrap_or_else(|| BlankSection::centred(section::SectionKind::Cylinder, size[1], size[2]))
    });
    let axis = rotary.map(|_| [boxcentre.y - offset[1], (bb.min.z + bb.max.z) / 2.0 - offset[2]]);
    let frame = if let Some(axis) = axis {
        // **Z = 0 is the highest the blank ever reaches.** A bar stands on its wide side at A0 and
        // on its narrow one a quarter turn later, and the tallest of those is the only datum that
        // keeps a cut depth negative wherever the machine is turned to. Round stock measures the
        // same at every index, so every number a rotary job already had is unchanged.
        let s = section.unwrap_or_else(|| BlankSection::centred(section::SectionKind::Cylinder, size[1], size[2]));
        let reach = s.reach((0..setup.setup_count()).map(|i| setup.index_of(i)));
        StockFrame { centre: Vec2::new(boxcentre.x - offset[0], axis[0]), top: axis[1] + reach }
    } else {
        // The frame: the stock's centre in the model, and the top of the stock. The part's offset
        // moves the stock around the part, which is what makes the placement reach the toolpath —
        // every coordinate in the job is measured from this origin.
        let stock_bottom = bb.min.z - offset[2];
        StockFrame { centre: Vec2::new(boxcentre.x - offset[0], boxcentre.y - offset[1]), top: stock_bottom + size[2] }
    };
    let a0 = setup.placement(0).a_deg;
    let geometry = match axis {
        Some([ay, az]) => {
            let turned = rotated_body_about(body, ay, az, a0, cmd)?;
            face_geometry(&turned, face, cmd)?
        }
        None => face_geometry(body, face, cmd)?,
    };
    let face_z = geometry.z - frame.top;
    if face_z > TOP_EPS {
        return Err(bad(cmd, format!("a {:.2} mm stock does not reach the selected face, which is {:.2} mm above its top", size[2], face_z)));
    }
    if axis.is_some() {
        // A part has to sit inside the **section** it is cut from, and inside the rotary's own
        // swing and length: a blank that does not hold it is the wrong blank, and one longer than
        // the tailstock is a setup the machine cannot take.
        //
        // The containment question is a 2D one and it is asked once: the part and the blank turn
        // together, so the index that reads the part against the section is every index.
        let s = section.unwrap_or_else(|| BlankSection::centred(section::SectionKind::Cylinder, size[1], size[2]));
        let (points, span) = part_about_axis(&body, axis.unwrap_or([0.0; 2]), cmd)?;
        let radial = points.iter().map(|(y, z)| y.hypot(*z)).fold(0.0_f64, f64::max);
        if let Some((y, z, out)) = s.first_point_outside(points.iter().copied()) {
            let words = match s.kind {
                // Round stock's refusal is the one it has always been, in the words it has always
                // used: a diameter and a part that reaches past its radius.
                section::SectionKind::Cylinder => format!(
                    "the part reaches {radial:.2} mm from the rotary axis, past the {:.2} mm radius of its Ø{:.2} mm stock: give the job a larger `rotary.diameter` (the part must fit the blank it is cut from)",
                    s.width.max(s.height) / 2.0,
                    s.width.max(s.height)
                ),
                // A bar is a box: the part has to be inside *both* of its sides, and the corner
                // that is out is the number worth naming.
                section::SectionKind::Rect => format!(
                    "the part reaches {:.2} mm and {:.2} mm from the rotary axis at its furthest point, and the {} blank's section is only {:.2} × {:.2} mm about the axis: it stands {out:.2} mm outside it — give the job a bigger bar, or move the part inside this one with `part_offset`",
                    y.abs(),
                    z.abs(),
                    s.words(),
                    s.width,
                    s.height
                ),
            };
            return Err(bad(cmd, words));
        }
        if span > size[0] + 1e-9 {
            return Err(bad(
                cmd,
                format!(
                    "the part is {span:.2} mm long along X, past the {:.2} mm `rotary.length` stock: give it a longer blank or a shorter part",
                    size[0]
                ),
            ));
        }
        if let Some(r) = rotary {
            if span > r.max_length + 1e-9 {
                return Err(bad(
                    cmd,
                    format!(
                        "the part is {span:.2} mm long along X, past the {:.2} mm the 4th axis tailstock takes (`rotary.max_length`): shorten the part or mount it differently",
                        r.max_length
                    ),
                ));
            }
            if radial * 2.0 > r.max_diameter + 1e-9 {
                return Err(bad(
                    cmd,
                    format!(
                        "the part sweeps to Ø{:.2} mm about the rotary axis, past the Ø{:.2} mm the 4th axis swings (`rotary.max_diameter`)",
                        radial * 2.0,
                        r.max_diameter
                    ),
                ));
            }
        }
    } else {
        // A part that does not fit the blank it is placed in is a wrong stock or a wrong placement,
        // not a cut: both numbers are named so the caller knows which one to change.
        for (i, part, axis_name) in [(0, part_w, "X"), (1, part_h, "Y")] {
            if part + 2.0 * offset[i].abs() > size[i] + 1e-9 {
                return Err(bad(
                    cmd,
                    format!(
                        "the part is {part:.2} mm on {axis_name} and sits {:+.2} mm from the stock's centre, which does not fit a {:.2} mm stock: widen `stock[{i}]` or move the part with `part_offset[{i}]`",
                        offset[i], size[i]
                    ),
                ));
            }
        }
        if offset[2] < -1e-9 {
            return Err(bad(
                cmd,
                format!("part_offset[2] is the part's bottom above the stock's bottom, so it cannot be negative (it is {:.2} mm)", offset[2]),
            ));
        }
        if offset[2] + part_t > size[2] + 1e-9 {
            return Err(bad(
                cmd,
                format!(
                    "the part is {part_t:.2} mm tall and sits {:.2} mm above the stock's floor, which is more than the {:.2} mm stock: thicken `stock[2]` or lower `part_offset[2]`",
                    offset[2], size[2]
                ),
            ));
        }
    }
    let area = area_in(&geometry, &frame, &setup.body, cmd)?;
    let face_z = area.z;

    // --- the machine, the cutter and the numbers ----------------------------
    let profile = match known {
        Some(p) => p,
        None if setup.machine.is_empty() => crate::cmd::machine::active(s)?,
        None => machine::profile(&setup.machine).map_err(|e| bad(cmd, e))?,
    };
    // --- every cutter, checked against the machine ---------------------------
    // The job's tools are the setup's list, or the one cutter a setup written before a job could
    // hold several has. Both forms end up in one list, so everything below — the slot checks, the
    // collet derivation, the planner's tool lookup — has a single shape to deal with.
    let setup_tools = setup.tools();
    check_tool_slots(&profile, &setup_tools, cmd)?;
    let mut warnings = Vec::new();
    let mut tools = Vec::with_capacity(setup_tools.len());
    for (i, t) in setup_tools.iter().enumerate() {
        let job_tool = resolve_tool(i, &profile, setup, t, cmd)?;
        warnings.extend(job_tool.notes.iter().cloned());
        tools.push(job_tool);
    }
    // The one tool the whole workspace reads: the first of the list. A single-tool job is exactly
    // this, which is what keeps its program identical to the one before a library existed.
    let primary = tools.first().cloned().ok_or_else(|| bad(cmd, "the setup has no tool"))?;
    let tool = primary.tool.clone();
    let tool_number = primary.number;
    let shank = primary.shank;
    let settings = primary.settings;

    // --- what the machine allows --------------------------------------------
    // Every refusal names the profile field the job broke, so the caller knows which machine
    // number to change or which part of the job to move.
    profile.check_stock(size).map_err(|v| bad(cmd, v.to_string()))?;
    // Where the blank sits on this machine's plate, resolved once: a setup that names no
    // placement is the blank centred on the plate, which is where every job before a placement
    // put it. A blank that hangs past the plate is a setup the picture exists to show, so it is
    // accepted and said out loud; one that is off the plate altogether is refused here, naming
    // the plate field.
    let plate = profile.plate();
    let centre = setup.stock.blank_xy.unwrap_or([plate[0] / 2.0, plate[1] / 2.0]);
    let blank = profile.place_stock([size[0], size[1]], centre).map_err(|v| bad(cmd, v.to_string()))?;
    if !blank.fits() {
        warnings.push(format!(
            "the blank hangs past the {} × {} mm bed: {} — clamp only what is on the plate",
            plate[0],
            plate[1],
            blank.overhang_words()
        ));
    }
    profile.check_clearance(settings.safe_z).map_err(|v| bad(cmd, v.to_string()))?;
    profile.check_clearance(settings.retract_z).map_err(|v| bad(cmd, v.to_string()))?;

    if area.open_chains > 0 {
        warnings.push(format!("{} boundary chain(s) of face {face} did not close and were left out of the area", area.open_chains));
    }
    if area.loops.len() > 1 {
        warnings.push(format!("the face has {} loops: the toolpath clears the area they enclose and leaves the holes alone", area.loops.len()));
    }
    // What the machine calls zero: resolved against the model as it stands, once per plan, so a
    // design edited (a part turned over, a hole moved) is zeroed where it now is. A rotary job's
    // zero is the centreline it turns about, whatever the document's pick says: an index changes
    // the meaning of every coordinate not measured from that line.
    let origin = match &setup.rotary {
        Some(_) => crate::cmd::cam_origin::ResolvedOrigin::rotary(size, &frame, [0.0, axis.map_or(-size[2] / 2.0, |a| a[1] - frame.top)]),
        None => crate::cmd::cam_origin::resolve(s, &state.bodies, &setup.body, &setup.origin, &frame, size, &blank, &profile, cmd)?,
    };
    // Operation ids are `<op>-<n>`, so the next one has to clear every number already used.
    let next_id = setup.operations.iter().filter_map(|o| o.id.rsplit('-').next().and_then(|n| n.parse::<usize>().ok())).max().unwrap_or(0);
    // The volumes the program must not enter, resolved against the design as it stands: a keep-out
    // that names a body follows that body's own box, and one given as a box or a cylinder is taken
    // exactly as the operator measured it. Refused here, by name, so a plan cannot be built out of
    // a keep-out nobody could draw.
    let model_to_stock = |p: [f64; 3]| [p[0] - frame.centre.x, p[1] - frame.centre.y, p[2] - frame.top];
    let body_box = |name: &str| {
        state.bodies.iter().find(|b| b.name == name).map(|b| {
            // A keep-out is a volume the program must not enter, so its box stays the **framing**
            // hull: that one holds every control point and stands outside the body, which is the
            // side a keep-out should err on. The part's own size and place never read it.
            let bb = b.body.outline_bounds();
            ([bb.min.x, bb.min.y, bb.min.z], [bb.max.x, bb.max.y, bb.max.z])
        })
    };
    // The plate's tapped holes in the stock frame — the same list `cam.verify` judges a clamp
    // against, so a volume bolted into `Q6` stands exactly where the check looks for it.
    let plate_holes: Vec<cam_verify::Hole> =
        profile.bed.holes.iter().map(|h| cam_verify::Hole { id: h.id.clone(), x: h.x - blank.centre[0], y: h.y - blank.centre[1], d: h.d }).collect();
    // **The loops a sketch hands a cutter.** A region can name a sketch instead of a face loop or
    // a polygon, which is how lettering becomes a toolpath: `sketch.text` builds the letterforms
    // as sketch geometry, and what the planner follows is the closed profiles of that sketch, read
    // from the model as it stands now — so editing the text moves the cut rather than leaving
    // yesterday's letters in the program.
    let mut sketch_regions: BTreeMap<u64, Region> = BTreeMap::new();
    for spec in &setup.operations {
        let Some(region) = spec.region.as_ref() else { continue };
        let Some(id) = region.sketch else { continue };
        if sketch_regions.contains_key(&id) {
            continue;
        }
        let resolved = sketch_region(&state, &frame, face_z, face, id, &spec.id, cmd)?;
        sketch_regions.insert(id, resolved);
    }
    let keepouts =
        cam_keepout::resolve(&setup.keepouts, size, &model_to_stock, &body_box, &plate_holes, cam_keepout::Role::KeepOut).map_err(|m| bad(cmd, m))?;
    // And the fixtures: the same algebra, resolved the same way, but read by the check rather than
    // by the planner. A job that declares none resolves to nothing at all and its plan is the plan
    // it always was.
    let fixtures =
        cam_keepout::resolve(&setup.fixtures, size, &model_to_stock, &body_box, &plate_holes, cam_keepout::Role::Fixture).map_err(|m| bad(cmd, m))?;
    Ok(CamJob {
        body: setup.body.clone(),
        name: setup.name.clone(),
        face,
        face_z,
        frame,
        region: area.region,
        outer: area.outer,
        loops: area.loops,
        part_size: [part_w, part_h, part_t],
        stock: Stock::new(size, setup.stock.material.clone()),
        // The section the blank is cut from, and the axis it turns about: what the planner asks
        // "what stands above this face at this index" and the fit check asks "does the part fit".
        rotary_blank: match (&section, axis) {
            (Some(s), Some(a)) => Some(RotaryBlank { axis: [0.0, a[1] - frame.top], section: *s }),
            _ => None,
        },
        tool,
        tool_number,
        shank,
        tools,
        machine: profile,
        blank,
        settings,
        material: setup.stock.material.clone(),
        allowance: setup.stock.allowance,
        setup: setup.clone(),
        origin,
        keepouts,
        fixtures,
        sketch_regions,
        operations: Vec::new(),
        // The rotation the setup commands. An unknown word is refused here, by name: a program
        // whose spindle is guessed cuts the mirror image of every pass in it.
        rotation: match setup.spindle.as_deref().map(str::trim).filter(|w| !w.is_empty()) {
            None => cam_core::direction::SpindleRotation::Clockwise,
            Some(word) => cam_core::direction::SpindleRotation::from_word(word).ok_or_else(|| {
                bad(
                    cmd,
                    format!(
                        "`spindle` is which way the cutter turns, so it is `m3` (clockwise seen from the spindle, the \
                         default) or `m4` — not `{word}`: every climb pass in this job is walked against it"
                    ),
                )
            })?,
        },
        placement: BTreeMap::new(),
        rebuild_declines: Vec::new(),
        verify_cache: std::sync::Arc::new(std::sync::Mutex::new(Vec::new())),
        warnings,
        next_id,
    })
}

/// **The cut edges a setup's program leaves standing** — the command behind `cam.edges`, and the
/// one reader a deburr's rim set is measured against.
///
/// The stock is rebuilt here the way the planner builds it: the blank (or the block the previous
/// setup left), then every operation of this setup in program order, each taking off the material
/// it is planned to remove. A field is kept after each one, so a rim can be attributed to the pass
/// that created it — a height field on its own knows that a wall exists, never who cut it.
pub(super) fn edges_state(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.edges";
    let q: CamEdgesParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(CMD, "there is no CAM job to read the edges of: create one with `cam.job.create`"));
    };
    if job.operations.is_empty() {
        return Err(bad(CMD, "the CAM job has no toolpath, so no cut has left an edge: add one with `cam.toolpath.add`"));
    }
    let setup = q.setup.unwrap_or(0);
    setup_index(job, setup, CMD)?;
    // The cutter that has to get down to a rim: the smallest in the rack, because the operator
    // picks the bit for the edge afterwards and an edge only one cutter reaches is still reachable.
    let reach = q.reach_mm.unwrap_or_else(|| job.tools.iter().map(|t| t.tool.radius()).fold(f64::INFINITY, f64::min));
    let start = start_stock(s, job, setup, CMD)?;
    let stock_from = start.words();
    let mut stock = start;
    let mut steps: Vec<(String, crate::cmd::cam_field::Field)> = vec![("the stock this setup starts on".to_string(), stock.surface_field())];
    for spec in &job.setup.operations {
        if spec.setup != setup {
            continue;
        }
        let Some(place) = job.placement.get(spec.id.as_str()) else { continue };
        // A level names a face rather than a region, and without that face's loops the model claims
        // nothing: the same rule the planner's own replay uses.
        let area = if spec.face.is_some() { plan::operation_area(s, job, spec.face, CMD).ok().flatten() } else { None };
        let swept = job.operations.iter().find(|o| o.id == spec.id).map_or(&[][..], |o| o.segments.as_slice());
        plan::take_material(&mut stock, job, spec, place, area.as_ref(), swept);
        steps.push((spec.id.clone(), stock.surface_field()));
    }
    let cell = steps.last().map_or(crate::cmd::cam_stock::PLAN_CELL_MM, |(_, f)| f.cell_size()[0]);
    let mut found = crate::cmd::cam_edges::attributed(&steps, reach);
    // The drawing's own line where one is behind the rim: a height field places a wall to its cell.
    let tol = cell * 4.0;
    let mut edges = Vec::with_capacity(found.len());
    for e in found.drain(..) {
        let mut e = e;
        if let Some(exact) = plan::snap_rim(&e.rim, &job.loops, tol) {
            e.length = rim_run_length(&exact);
            e.rim = exact;
            e.exact = true;
        }
        let c = plan::centroid(&e.rim);
        edges.push(CamCutEdge {
            id: e.id,
            kind: e.kind.as_str().to_string(),
            above: e.above,
            below: e.below,
            dihedral_deg: e.dihedral_deg,
            material: e.material.as_str().to_string(),
            reachable: e.reachable,
            exact: e.exact,
            length: e.length,
            wall_mm: e.above - e.below,
            centre: [c.x, c.y],
            created_by: e.created_by,
        });
    }
    let mut limits = vec![
        "a through hole's **lower** rim is not in this list: a height field holds the material's top, and the \
         bottom arris is under the stock's own floor — the upper rims are what a deburr reaches first"
            .to_string(),
    ];
    if setup > 0 {
        limits.push(format!(
            "setup {setup}'s rims are read off its own carried stock; the rims are snapped onto setup a's drawing, \
             so a rim with no exact line behind it keeps the field's own reading (`exact: false`)"
        ));
    }
    let result = CamEdgesResult { count: edges.len(), stock: stock_from, cell_mm: cell, edges, limits };
    to_value(result)
}

/// The length of a closed polyline the walk gave back, mm.
fn rim_run_length(rim: &[P2]) -> f64 {
    let n = rim.len();
    if n < 2 {
        return 0.0;
    }
    (0..n).map(|i| rim[i].dist(rim[(i + 1) % n])).sum()
}

/// **The stock a setup starts from**, read from the job's own sequence.
///
/// Setup A starts on the blank. A later setup starts on the block the setup before it left,
/// turned over by the flip — the same block, cut on its other side. The reading walks the
/// operations the job already holds in the order they run, so what A really took off (a facing
/// skim, three pockets, a bore, three drill groups) is what B is measured against, not a
/// proposal that may never have been accepted.
pub(crate) fn start_stock(s: &Session, job: &CamJob, setup: u8, cmd: &'static str) -> Result<StockModel> {
    if job.is_rotary() {
        let target_a = job.setup.index_of(usize::from(setup));
        if setup == 0 {
            return Ok(StockModel::blank_of(job, target_a));
        }
        let mut prior: Vec<(f64, crate::cmd::cam_field::Field)> = Vec::new();
        for index in 0..usize::from(setup) {
            let prev_a = job.setup.index_of(index);
            let mut prev_stock = StockModel::blank_of(job, prev_a);
            let mut applied = 0usize;
            for spec in &job.setup.operations {
                if usize::from(spec.setup) != index {
                    continue;
                }
                let Some(place) = job.placement.get(spec.id.as_str()) else { continue };
                let area = if spec.face.is_some() {
                    let body = super::plan::body_for_setup(s, job, index as u8, cmd).ok();
                    body.and_then(|b| super::plan::operation_area_on(&b, job, spec.face, cmd).ok())
                } else {
                    None
                };
                let swept = job.operations.iter().find(|o| o.id == spec.id).map_or(&[][..], |o| o.segments.as_slice());
                super::plan::take_material(&mut prev_stock, job, spec, place, area.as_ref(), swept);
                applied += 1;
            }
            if applied > 0 {
                prior.push((prev_a, prev_stock.into_field()));
            }
        }
        return Ok(StockModel::carried_from_rotary(job, &prior, target_a, setup));
    }
    let mut stock = StockModel::blank_of(job, job.setup.index_of(0));
    for index in 0..usize::from(setup) {
        let mut applied = 0usize;
        for spec in &job.setup.operations {
            if usize::from(spec.setup) != index {
                continue;
            }
            let Some(place) = job.placement.get(spec.id.as_str()) else { continue };
            // A level names a face rather than a region: its own pocket clears that face, and
            // without the face's loops the model claims nothing. Only the first setup's faces
            // are read here — a second carry is refused below, by name.
            let area = if spec.face.is_some() && index == 0 { operation_area(s, job, spec.face, cmd).ok().flatten() } else { None };
            let swept = job.operations.iter().find(|o| o.id == spec.id).map_or(&[][..], |o| o.segments.as_slice());
            super::plan::take_material(&mut stock, job, spec, place, area.as_ref(), swept);
            applied += 1;
        }
        let next = u8::try_from(index + 1).unwrap_or(u8::MAX);
        stock = carry_stock(job, &stock, next, cmd)?;
        // **Nothing has come off the far side yet.** A setup whose predecessor holds no operation
        // is the blank turned over, not "setup a's cut stock": the depths are the blank's, and a
        // sentence that claimed otherwise would be the one lie this model exists to prevent.
        if applied == 0 {
            let before = char::from(b'a' + (index.min(25) as u8));
            stock.restate(format!(
                "{} — setup {before} holds no operation yet, so nothing has come off the far side: these depths are the blank's, and planning and accepting side {before} is what turns them into the block it leaves",
                stock.words()
            ));
        }
    }
    Ok(stock)
}

/// **The flip, applied to the stock instead of to the part.** Setup `setup`'s stock is the
/// previous setup's cut stock turned over by [`crate::cmd::cam_flip::flip_matrix`] — the matrix
/// the view draws the turned part with — so the picture and the arithmetic are one flip.
///
/// A flip that cannot be resolved is a **refusal**, never a fall-back to the blank: a program
/// planned against the wrong block cuts air where the material is gone and rams it where the
/// block is deeper than the plan believes, and both look like a working program until the part
/// is scrap. The registration is the one the setup page judges: two declared pins have to be two
/// holes of this plate, or the page could not hold the blank either.
fn carry_stock(job: &CamJob, previous: &StockModel, setup: u8, cmd: &'static str) -> Result<StockModel> {
    let name = char::from(b'a' + setup.min(25));
    let before = char::from(b'a' + setup.saturating_sub(1).min(25));
    let placement = job.setup.placement(usize::from(setup));
    if !placement.flip {
        return Err(bad(
            cmd,
            format!(
                "setup {name} is not the blank turned over — its placement does not flip — so the stock it starts from is not setup {before}'s result and cannot be worked out from the plate: \
                 it is not planned against the blank either, because the blank is not the block setup {before} leaves on the pins. \
                 Give the placement `flip: true`, or plan setup {name} as its own first side"
            ),
        ));
    }
    if let Some(pins) = &placement.pins {
        let plate = &job.machine.bed.holes;
        match pins {
            solidcraft_doc::cam::SetupPins::Plate(ids) => {
                let found: Vec<bool> = ids.iter().map(|id| plate.iter().any(|h| h.id.eq_ignore_ascii_case(id.trim()))).collect();
                if !(found.iter().all(|f| *f)) {
                    return Err(bad(
                        cmd,
                        format!(
                            "setup {name} names {} to hold the flip, and this plate has {}: the flip cannot be resolved, so setup {name} is not planned — \
                             and it is not planned against the blank either, because the blank is not the block setup {before} leaves on the pins. \
                             Name two holes of the plate (`cam.flip.plan` lists them), or turn the blank about its own mid-line",
                            ids.iter().map(|i| format!("`{i}`")).collect::<Vec<_>>().join(" and "),
                            if found.iter().all(|f| *f) { "them" } else { "no such hole" }
                        ),
                    ));
                }
            }
            solidcraft_doc::cam::SetupPins::Defined(points) => {
                // A position needs no plate lookup, but it still has to be a pair: two identical
                // points have no line, and a coordinate that is not a number has no place on the
                // plate. Refused here as well as at `cam.job.set`, because a design can arrive
                // from disk without having been through either command.
                let at = [points[0].xy(), points[1].xy()];
                let wrong = at.iter().position(|p| !(p[0].is_finite() && p[1].is_finite()));
                if let Some(k) = wrong {
                    return Err(bad(
                        cmd,
                        format!(
                            "setup {name} names ({}, {}) as a pin position, and both of its numbers have to be finite millimetres: \
                             the flip cannot be resolved, so setup {name} is not planned",
                            at[k][0], at[k][1]
                        ),
                    ));
                }
                if (at[0][0] - at[1][0]).abs() <= 1e-9 && (at[0][1] - at[1][1]).abs() <= 1e-9 {
                    return Err(bad(
                        cmd,
                        format!(
                            "setup {name} names ({:.1}, {:.1}) twice as its two pin positions: a flip is the reflection about the line through its pins, \
                             and two coincident points describe no line",
                            at[0][0], at[0][1]
                        ),
                    ));
                }
            }
        }
    }
    StockModel::carried_from(previous, &job.frame, job.stock.size[2], placement.mirrors_y(), setup).ok_or_else(|| {
        bad(
            cmd,
            format!(
                "setup {name} cannot be planned: the stock setup {before} leaves cannot be turned over for it — a height map holds one face of one block, \
                 so a second flip (a third setup) has no stock model to plan against. Plan two sides, or start the third side from its own blank"
            ),
        )
    })
}

/// A whole setup planned: the job, and every operation of it in the order the setup keeps.
/// This is the one path a setup takes to a job, whether it arrived from `cam.job.create`, from a
/// design that was opened, or from an edit to the rack (`cam.tools.set`, `cam.toolpath.set`).
/// Every refusal an operation can raise comes through the same [`plan_operation`], so a retooled
/// operation cannot be planned more leniently than a new one.
pub(crate) fn plan_setup(s: &Session, setup: &solidcraft_doc::cam::CamSetup, known: Option<MachineProfile>, cmd: &'static str) -> Result<CamJob> {
    plan_setup_over(s, setup, None, 0, known, cmd)
}

/// **Plan this setup, keeping the rows before `resume_at` from the job that already ran it.**
///
/// Changing one operation's cutter used to re-plan the whole job: `cam.toolpath.set` sent the
/// edited setup back through [`plan_setup`], which walks every operation of every setup — twelve
/// minutes of planning on the operator's two-sided job for one slot changed. The report is exact
/// ("changing one operation's bit took over 10 minutes because it re-planned everything"), and so
/// is the waste: an operation is planned against the material left by the operations **before** it,
/// and a row before the edit saw exactly the same material it saw the first time. So those rows are
/// kept, their cuts are re-subtracted into the stock model (which is what the next row measures
/// against), and only the edited row and the rows after it are planned again.
///
/// The dependency is therefore positional, not global: **an operation depends on every operation
/// before it in its own setup, and on its own cutter** — never on a later row, and never on the
/// other side of a flip except through the carried stock, which is why side B's rows are re-planned
/// whenever side A's program changes at all (they are all after it in the run order).
///
/// `previous` is the job this setup was last planned into; `None` is the whole-programme path. A row
/// is only kept when the id it plans matches, so a setup whose earlier operations were also edited
/// falls back to planning them rather than reusing a row for a different operation.
pub(crate) fn plan_setup_over(
    s: &Session,
    setup: &solidcraft_doc::cam::CamSetup,
    previous: Option<&CamJob>,
    resume_at: usize,
    known: Option<MachineProfile>,
    cmd: &'static str,
) -> Result<CamJob> {
    let mut job = plan_job(s, setup, known, cmd)?;
    // Before a minute of planning is spent on a program that cannot be run: a hand-loaded cutter
    // is in the spindle at the start, so it has to be the cutter the program starts with.
    check_hand_loaded_order(&job, cmd)?;
    // The body each later setup sees: side B is the blank turned over on the plate, an index is the
    // blank turned about the 4th axis. Built at most once per setup, because turning a body is not
    // free and every operation of that setup reads the same one.
    let mut turned: Vec<Option<ModelBody>> = (0..job.setup.setup_count()).map(|_| None).collect();
    // The part's own surface, per **setup and cell**, for the operations held to it: a contour takes
    // one depth for the whole loop and is judged against the surface it would cut (see
    // `plan_operation`'s contour arm), and the three surface passes are planned on it at the cell
    // they state. Built at most once per setup and cell, because reading a part costs a
    // tessellation — a job of three waterlines at one cell reads the engine's surface once.
    // `Some(None)` is a setup+cells whose part was read and could not be: the answer is cached too,
    // so a job with three contours on one unreadable part is one tessellation and not three. The
    // key's cell is `0` for the operations that state none — one bucket, the check's default cell.
    let mut under: std::collections::BTreeMap<(usize, u64), Option<cam_verify::Target>> = std::collections::BTreeMap::new();
    // **The stock each setup starts from, advanced operation by operation.** Every cut is planned
    // against the material as it stands when that cut runs — a hole in a level a previous pocket
    // cleared is measured from the level's floor, not from the top of the blank. One model per
    // setup, rebuilt here from the sequence and never cached: a row that is reordered, re-depthed,
    // retooled or dropped changes the setup, and the setup is planned again.
    //
    // **A later setup starts on the block the earlier one left**, turned over by the same flip the
    // part is turned by — not on a second blank. A two-sided job is one block cut twice, so side
    // B's material is side A's result; planning B against a fresh blank measures every depth from
    // material the plate no longer holds. See [`start_stock`].
    //
    // The carry is made **when the first operation of that setup is planned**, not before the loop:
    // setup A's own cuts are taken off `stocks[0]` as it runs, and a carry made early would turn an
    // untouched blank over and call it setup A's result — a stock labelled carried with nothing cut
    // out of it, which is the exact failure the label exists to prevent.
    let mut stocks: Vec<Option<StockModel>> = (0..job.setup.setup_count()).map(|_| None).collect();
    if let Some(first) = stocks.first_mut() {
        *first = Some(StockModel::blank_of(&job, job.setup.index_of(0)));
    }
    // **Instrumented** where a saved job is planned back from its document: with
    // `SC_CAM_PLAN_STAGE` set each operation prints the seconds it took. That is the "first call
    // after opening takes four minutes" measurement — it is this loop, one operation at a time.
    let since = std::time::Instant::now();
    let mut kept_rows = 0usize;
    // **The rebuild only walks the saved rows; it does not judge them.** The program this walk makes
    // is handed back to `ensure_cam`, which settles it with the check's own pass
    // ([`settle_rebuilt`]) — judging here would judge a half-built job, in a frame the program is not
    // written in.
    for (index, spec) in setup.operations.iter().enumerate() {
        // **A restore stops where it stands.** Restoring a saved job is minutes of planning one
        // operation at a time (measured: five pocket operations on the operator's two-sided job are
        // eleven of its thirteen minutes), so a Stop pressed in the panel has to end the walk between
        // operations rather than after all of them: nothing is kept, and `cam.job` answers with the
        // stop. Checking at each operation is the coarsest point that cannot leave the window's
        // single CPU spinning on a job nobody is waiting for any more.
        if s.cam_progress.as_ref().is_some_and(|p| p.stopped()) {
            return Err(EngineError::Other(STOPPED.to_string()));
        }
        if std::env::var_os("SC_CAM_PLAN_STAGE").is_some() {
            eprintln!(
                "cam.job restore · {} {} · {:.2} s",
                spec.id,
                spec.op,
                since.elapsed().as_secs_f64()
            );
        }
        // A later setup's operation is resolved against the body as that setup leaves it, in the
        // same frame: the turn is in the body, so the loops and the face height that come back are
        // already that program's coordinates. The setup itself is judged first: a document on disk
        // can name one this job does not have, and an operation in it would never be cut.
        setup_index(&job, spec.setup, cmd)?;
        let slot = usize::from(spec.setup);
        let area = if spec.op.trim().eq_ignore_ascii_case("face") && !job.is_rotary() {
            // A facing pass names no face: it skims the whole footprint of the blank, and asking
            // for an area is refused by name. Its skim comes from the job's own top, which is the
            // same surface either way up the blank is cut from.
            None
        } else if spec.setup == 0 && !job.is_rotary() {
            // A saved operation that names the face the job was made on cut that face's region, not
            // the face's own boundary: the same reading `cam.toolpath.add` makes, so a job planned
            // from its document plans the program it had (see [`plan::named_face_area`]).
            super::plan::named_face_area(s, &job, spec.face, cmd)?
        } else {
            if turned[slot].is_none() {
                turned[slot] = Some(body_for_setup(s, &job, spec.setup, cmd)?);
            }
            match &turned[slot] {
                Some(body) => Some(operation_area_on(body, &job, spec.face, cmd)?),
                None => operation_area(s, &job, spec.face, cmd)?,
            }
        };
        if super::plan::reads_the_part(&spec.op, spec) {
            let key = (slot, spec.cell.map_or(0u64, f64::to_bits));
            if !under.contains_key(&key) {
                under.insert(key, part_under(s, &job, spec.setup, spec.cell, cmd));
            }
        }
        let cell_key = (slot, spec.cell.map_or(0u64, f64::to_bits));
        let part = if super::plan::reads_the_part(&spec.op, spec) { under.get(&cell_key).and_then(Option::as_ref) } else { None };
        // This setup's stock, carried from the one before it now that every cut of that one has
        // been taken off — or refused, if the flip cannot be resolved.
        if stocks.get(slot).is_some_and(Option::is_none) {
            let previous = stocks.get(slot.wrapping_sub(1)).and_then(Option::as_ref).ok_or_else(|| {
                bad(cmd, format!("setup {}'s stock cannot be read: the setup before it was never planned", char::from(b'a' + (slot.min(25) as u8))))
            })?;
            let carried = carry_stock(&job, previous, spec.setup, cmd)?;
            if let Some(at) = stocks.get_mut(slot) {
                *at = Some(carried);
            }
        }
        let stock = stocks.get(slot).and_then(Option::as_ref);
        // **The region this row really takes**, decided by the reader `cam.plan` measures it
        // through: on a level, the face's own region with the mouths of its holes filled in — see
        // `cleared_elsewhere`. A rebuilt job that planned the pocket round those mouths would cut
        // round them here too, and `take_material` below would then credit pillars as gone.
        // **A row the edit did not touch is kept, not planned again.** Everything before the edited
        // operation meets the same material in the same frame it met the first time, so its motion
        // is already right: the row is taken as it stands and its own cuts are subtracted into the
        // stock model here, which is the one thing the next row needs from it. Guarded by the id it
        // plans, so a row is only kept for the operation it was planned for.
        if index < resume_at
            && let Some(op) = previous.and_then(|p| p.operations.get(index))
            && op.id == spec.id
            && let Some(placement) = previous.and_then(|p| p.placement.get(&op.id))
        {
            if let Some(Some(stock)) = stocks.get_mut(slot) {
                take_material(stock, &job, spec, placement, area.as_ref(), &op.segments);
            }
            job.placement.insert(op.id.clone(), placement.clone());
            job.operations.push(op.clone());
            kept_rows += 1;
            continue;
        }
        let cleared = cleared_elsewhere(s, &job, spec, area.as_ref(), stock, cmd);
        let (operation, placement) = plan_operation(&job, spec, area.as_ref(), cleared.as_ref(), part, stock, cmd)?;
        if std::env::var_os("SC_CAM_REBUILD_TRACE").is_some() {
            // **The walk, watched** (`SC_CAM_REBUILD_TRACE=1`): what each saved row became before
            // anything is judged about it. A field report cannot be diagnosed from a verdict alone.
            eprintln!(
                "rebuild-gate: id={} op={} setup={} face={} depth={:?} region={} moves={}",
                spec.id,
                spec.op,
                spec.setup,
                placement.face,
                spec.depth,
                spec.region.is_some(),
                operation.segments.len()
            );
        }
        if let Some(Some(stock)) = stocks.get_mut(slot) {
            take_material(stock, &job, spec, &placement, area.as_ref(), &operation.segments);
        }
        job.placement.insert(operation.id.clone(), placement);
        job.operations.push(operation);
    }
    // **What the edit saved**, for the measurement and for anyone reading a slow re-tool: how many
    // rows of this walk were kept from the job that already ran them.
    if std::env::var_os("SC_CAM_PLAN_STAGE").is_some() && resume_at > 0 {
        eprintln!(
            "cam.walk · kept {kept_rows} of {} rows · planned the rest",
            setup.operations.len()
        );
    }
    Ok(job)
}

/// The job is not the one anything was said about any more: the simulation of it is stale, and so
/// is the note that the last program posted from it was an air cut, and the note that it was
/// posted over a failed check. One place, because a job that changed and a sheet still saying
/// `(AIR CUT …)` or `POSTED OVER A FAILED CHECK` would be the sheet describing a file nobody has.
pub(crate) fn job_changed(s: &mut Session) {
    s.cam_sim = None;
    s.cam_air = None;
    s.cam_post_override = None;
}

/// The program changed under the plan that named its uncut features, so the names are spent.
///
/// A skip is a statement about **one program**: `cam.plan` named the features it could not cut,
/// and `cam.plan.accept` saved that list with the job so the panel can still say what the program
/// is not. An operation added, dropped or re-tooled, or the rack swapped, changes the program —
/// possibly covering a feature that was named — and a list that still named it would be a claim
/// about neither the old program nor the new one. Accept is the one command that writes the list;
/// every other edit of the operations or the rack clears it, and the uncut check is what remains.
pub(crate) fn skips_spent(job: &mut CamJob, setup: u8) {
    job.setup.skipped.retain(|s| s.setup != setup);
    // A rebuild's own refusals are about the program it made from the saved rows; an edit to those
    // rows changes that program, so they are spent with the plan's list.
    job.rebuild_declines.retain(|s| s.setup != setup);
}

/// **The program this setup's acceptances were made about has changed, so they are spent.**
///
/// An acceptance is a decision about one place in one program: the material standing 3.89 mm over
/// a pocket floor because the rack's longest flute that fits has 3.00 mm. Edit the operations and
/// that number, that operation and that place may all be different — the acceptance would then
/// excuse a leftover nobody looked at, which is exactly what the per-place record exists to stop.
/// Cleared with the program, it has to be made again. A reopen is not an edit: nothing here runs
/// when a design is loaded, so a decision recorded yesterday still stands this morning.
pub(crate) fn accepts_spent(job: &mut CamJob, setup: u8) {
    job.setup.accepted.retain(|a| a.setup != setup);
}

/// The rack changed, which is every setup's program: no side's list survives it.
#[allow(dead_code)]
pub(crate) fn skips_spent_all(job: &mut CamJob) {
    job.setup.skipped.clear();
    job.rebuild_declines.clear();
}

/// **A row the level planner derived from a face of the part**, as opposed to one the operator
/// authored. Its `reason` says so in the planner's own words ("face 511 is a level of the part
/// 21.05 mm below the top of the blank …"), and `crates/engine/tests/cam_plan.rs` already sorts the
/// two kinds by that sentence.
///
/// The distinction matters because only a derived row claims to follow the design: it was inferred
/// from a face and planned against a cleared region re-derived from the carried stock, which is the
/// disagreement that put the e13g cutter 8.1 mm under a shelf. A row the operator drew or a test
/// authored carries no such claim — its depth is the operator's instruction, and quietly deleting it
/// because the design happens to keep material there would be a rebuild editing the program the
/// operator wrote. The check still reports those places; the rebuild does not touch their rows.
fn derived_level_row(spec: &solidcraft_doc::cam::CamOperation) -> bool {
    spec.depth.is_some() && spec.reason.contains("is a level of the part")
}

/// **Settle the program the rebuild just made: drop every row the check charges with cutting the
/// design.**
///
/// Called once, after [`plan_setup_over`] has planned a setup from the saved document, because the
/// rebuild's program is the one that posts (`t_68d05c9f`): a saved row keeps ten fields and no
/// motion, so `cam.verify`, `cam.post` and `cam.gcode.export` all reach the machine through a fresh
/// walk. Whatever a repaired `cam.plan.accept` decided is thrown away, which is why the e13g lid's
/// 8.10 mm gouge outlived two repairs aimed there.
///
/// **Judged by the check itself, not by a second opinion.** The first version of this gate read the
/// part's height map on its own and declined 48 of a 97-row program — rows the check does not charge
/// at all, because a row can cross ground an earlier row already took, and only the march knows what
/// is left standing at the move that matters. So the gate is the operator's own verdict: the same
/// program ([`cam_verify::program_of_setup`]), the same cell `cam.verify` uses
/// ([`CamJob::finest_surface_cell`] capped at [`crate::cmd::cam_verify::DEFAULT_CELL_MM`]) and the
/// same pass ([`super::checks::run_verify`]) — and a row is left out when a **`gouge` failure** names
/// it, and only then.
///
/// Rounds are bounded: taking a row out can uncover ground the row was walking over (a coarse level
/// pass that carried the tool through a shelf's shadow), and a second pass must be able to say so.
/// Three rounds is enough for a program whose rows are independent, and it terminates by construction:
/// each round drops at least one operation, and a round that drops none ends the loop.
pub(crate) fn settle_rebuilt(s: &mut Session) -> Result<()> {
    const ROUNDS: usize = 3;
    for _ in 0..ROUNDS {
        let Some(job) = s.cam.as_ref() else { return Ok(()) };
        if job.operations.is_empty() {
            return Ok(());
        }
        let setups = job.setup.setup_count();
        // **Only a setup whose program holds a row that clears ground.** A facing or contour pass
        // does not descend into the design, and paying for a check of every job's face cut on open
        // would slow the common case for a fault it cannot have.
        let height_clearing: Vec<usize> = (0..setups)
            .filter(|index| {
                job.setup
                    .operations
                    .iter()
                    .any(|spec| spec.setup as usize == *index && derived_level_row(spec))
            })
            .collect();
        if height_clearing.is_empty() {
            return Ok(());
        }
        let requested_cell = job.finest_surface_cell().map_or(
            crate::cmd::cam_field::DEFAULT_CELL_MM,
            |finest| finest.min(crate::cmd::cam_field::DEFAULT_CELL_MM),
        );
        let (cell, _) = super::util::fit_field_cell(requested_cell, job.stock_envelope());
        // **Every row the check charges, by id**, over every setup that clears ground — a finding
        // about a *place* (`missed_material`) names no row of the program and must never be read as
        // one (see `Finding::op_name`), so only a `gouge` failure counts.
        let mut charged: std::collections::BTreeMap<String, String> = std::collections::BTreeMap::new();
        for setup in height_clearing {
            let check = super::checks::run_verify(s, cell, None, cam_verify::NO_LIMIT, Some(setup as u8), 0.0)?;
            for finding in check.findings.iter().filter(|f| f.kind == "gouge" && f.severity == "failure") {
                charged.entry(finding.op.clone()).or_insert_with(|| finding.why.clone());
            }
        }
        if charged.is_empty() {
            return Ok(());
        }
        let Some(job) = s.cam.as_mut() else { return Ok(()) };
        let mut dropped = 0usize;
        for (id, why) in charged {
            let Some(pos) = job.operations.iter().position(|op| op.id == id) else { continue };
            let saved = job
                .setup
                .operations
                .iter()
                .find(|spec| spec.id == id)
                // **Only a derived level row is the rebuild's to drop.** A row the operator authored
                // carries its own depth as an instruction; the check still reports what it cuts, but
                // the rebuild does not edit the program the operator wrote (see
                // [`derived_level_row`]).
                .filter(|spec| derived_level_row(spec))
                .map(|spec| (spec.setup, spec.depth, format!("the saved `{}` row", spec.op)));
            let Some((setup_of, depth_mm, what)) = saved else { continue };
            job.operations.remove(pos);
            job.placement.remove(&id);
            job.rebuild_declines.push(solidcraft_doc::cam::CamSkip {
                setup: setup_of,
                feature: format!("`{id}` — {what}"),
                why: format!(
                    "this row is in the saved job and is left out of the program this rebuild writes: \
                     `cam.verify` charges its own path with cutting the design — {why}. The material \
                     it would have cleared is reported as standing, not cut"
                ),
                depth_mm,
                kind: String::from("level"),
                ..Default::default()
            });
            job.warnings.push(format!("`{id}` is left out of this program: {why}"));
            dropped += 1;
        }
        if dropped == 0 {
            return Ok(());
        }
        job_changed(s);
    }
    Ok(())
}

/// The document's setup, and the job planned from it, kept in step.
///
/// The document is the source of truth: it is what a save writes, what an undo restores and what
/// a design reopened elsewhere carries. The job in the session is the plan built from it, so a
/// command works on the document's setup — replanning when they disagree — and writes the setup
/// back after every change.
pub(crate) fn ensure_cam(s: &mut Session) -> Result<()> {
    const CMD: &str = "cam.job";
    let want = s.doc.cam.clone();
    let Some(setup) = want else {
        s.cam = None;
        job_changed(s);
        s.cam_restore_error = None;
        return Ok(());
    };
    if s.cam.as_ref().is_some_and(|job| job.setup == setup) {
        s.cam_restore_error = None;
        return Ok(());
    }
    // A design opened, or an undo/redo that took the setup back: plan it again, in the order the
    // setup keeps. Nothing here is a second planner — it is `cam.job.create`'s own path.
    match plan_setup(s, &setup, None, CMD) {
        Ok(job) => {
            s.cam = Some(job);
            // **The row that posts is the row this rebuild made, so the rebuild judges its own
            // program** — with `cam.verify`'s own pass, before anything is allowed to name it.
            settle_rebuilt(s)?;
            job_changed(s);
            s.cam_restore_error = None;
            Ok(())
        }
        Err(e) => {
            // The setup cannot be planned against the design as it now stands (a body renamed, a
            // face gone, a stock that no longer holds the part): say so once, keep no job, and
            // leave the setup in the document for the operator to correct.
            s.cam = None;
            job_changed(s);
            s.cam_restore_error = Some(e.to_string());
            Ok(())
        }
    }
}
