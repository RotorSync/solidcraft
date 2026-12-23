//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;
use crate::cmd::cam_stock::RegionBands;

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
        || q.stickout_mm.is_some()
        || q.substrate.is_some()
        || q.core_ratio.is_some()
        || q.holder_compliance_um_per_n.is_some()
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
                stickout_mm: t.calibration.stickout_mm,
                substrate: t.calibration.substrate.clone(),
                core_ratio: t.calibration.core_ratio,
                holder_compliance_um_per_n: t.calibration.holder_compliance_um_per_n,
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
    for op in &mut setup.operations {
        op.thermal_cut = None;
    }
    let old_family = family(old);
    let reprice = |t: &mut solidcraft_doc::cam::CamTool| {
        let own = t.material.trim();
        if own.is_empty() || family(own) == old_family {
            t.cut = None;
            t.step_pins = None;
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
                    tailstock: p.tailstock.unwrap_or(false),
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
    if q.tools.is_some() && (q.stickout_mm.is_some() || q.substrate.is_some() || q.core_ratio.is_some() || q.holder_compliance_um_per_n.is_some()) {
        return Err(bad(CMD, "supply calibration inside each tools entry when specifying a rack"));
    }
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
                let mut row = tool_from_param(i, p, &cut, &material, CMD)?;
                // Inherited numbers travel as parameters, but aren't fresh operator pins.
                if inherited.is_some() && p.stepover.is_some()
                    && let Some(old) = s.cam.as_ref()
                    && let Some(prev) = old.setup.tools().into_iter().find(|t| t.number == p.number)
                {
                    row.step_pins = prev.step_pins;
                    row.auto_rates = prev.auto_rates;
                }
                resolved.push(row);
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
                flute_length: q.flute_length,
                overall_length: q.overall_length,
                stickout_mm: q.stickout_mm,
                substrate: q.substrate.clone(),
                core_ratio: q.core_ratio,
                holder_compliance_um_per_n: q.holder_compliance_um_per_n,
                tip_angle: q.tip_angle.filter(|a| a.is_finite() && *a > 0.0 && *a < 180.0),
                corner_radius: q.corner_radius.filter(|r| r.is_finite() && *r > 0.0),
                tip_diameter: q.tip_diameter.filter(|d| d.is_finite() && *d > 0.0),
                kind: q.kind.as_deref().map(normalize_kind).unwrap_or_default(),
                rpm: tool_rpm,
                auto_rates: q.rpm.is_none() && q.feed.is_none() && q.plunge.is_none(),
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
        flex_fail_um: q.flex_fail_um,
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
        declined: Vec::new(),
        rebuild_declines: Vec::new(),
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
        && p.get("flex_fail_um").is_none()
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
    // Omit to retain the policy, explicit null clears it.
    if p.get("flex_fail_um").is_some() {
        setup.flex_fail_um = q.flex_fail_um;
    }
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
        if setup.rotary.as_ref()
            .and_then(|r| super::section::BlankSection::of_stock(&setup.stock.shape, size, r.centre))
            .is_some_and(|b| !b.is_bar())
            && (size[1] - size[2]).abs() > 1e-6
        {
            return Err(bad(CMD, "round rotary stock must have equal Y and Z dimensions"));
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
    // R10-P1-02: Job-level edits (stock, part_offset, placements, material, entry, loadable)
    // invalidate obsolete skips, per-place acceptances, and residual readings across all setups.
    invalidate_setup_doc(&mut setup, 0);
    let prev_cam = s.cam.clone();
    let job = plan_setup_over(s, &setup, prev_cam.as_ref(), 0, None, CMD)?;
    s.cam = Some(job);
    if let Err(e) = settle_rebuilt(s) {
        s.cam = prev_cam;
        job_changed(s);
        return Err(e);
    }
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
    if !kind.is_empty() && !matches!(kind.as_str(), "flat" | "ball" | "bull" | "drill" | "engraving" | "chamfer" | "thread_mill") {
        return Err(bad(
            cmd,
            format!("{}: `{kind}` is not a tool shape a job plans with: {SUPPORTED_TOOL_KINDS}", field("kind")),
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
        stickout_mm: p.stickout_mm,
        substrate: p.substrate.clone(),
        core_ratio: p.core_ratio,
        holder_compliance_um_per_n: p.holder_compliance_um_per_n,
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
        auto_rates: p.rpm.is_none() && p.feed.is_none() && p.plunge.is_none() && p.feed_per_rev.is_none(),
        step_pins: Some(
            [("stepover", p.stepover), ("stepdown", p.stepdown)]
                .into_iter()
                .filter_map(|(key, v)| v.map(|_| key.to_owned()))
                .collect(),
        ),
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
/// Shared human-readable list of every cutter shape accepted by `cam.tools.set` and `tool_type` (R23-P2-01).
const SUPPORTED_TOOL_KINDS: &str = "flat, ball, bull, drill, engraving, chamfer or thread_mill";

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
        "bull" => Some(cam_core::ToolType::Bull),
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
/// Authoritative program execution order of saved operations: stably grouped by `spec.setup`
/// (`0, 1, 2, ...`), preserving relative order within each setup. Matches `CamJob::toolpath_of`
/// and `CamJob::toolpath_program` identically so stock replay, release barriers, and incremental
/// rebuilds always follow the exact sequence the machine executes.
pub(crate) fn execution_order(ops: &[solidcraft_doc::cam::CamOperation]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..ops.len()).collect();
    order.sort_by_key(|&i| ops[i].setup);
    order
}

#[cfg(test)]
pub(crate) fn op_detaches_part(
    spec: &solidcraft_doc::cam::CamOperation,
    op: &Operation,
    stock_after: &StockModel,
    blank_z: f64,
    face_z: f64,
    is_rotary: bool,
) -> bool {
    op_detaches_part_with_side(spec, op, stock_after, blank_z, face_z, is_rotary, None)
}

/// R17-P1-03: Evaluates contour detachment honoring the authoritative `resolved_side` when known
/// (so an alternate-face outside contour on a recessed-primary job is NEVER discarded as inside!).
#[cfg(test)]
pub(crate) fn op_detaches_part_with_side(
    spec: &solidcraft_doc::cam::CamOperation,
    op: &Operation,
    stock_after: &StockModel,
    blank_z: f64,
    face_z: f64,
    is_rotary: bool,
    resolved_side: Option<cam_core::ops::contour::Side>,
) -> bool {
    let mut targets = Vec::new();
    contour_release_or_targets(spec, op, stock_after, blank_z, face_z, resolved_side, Some(&mut targets))
        || contour_targets_detached(stock_after, &targets, is_rotary, None)
}

/// Run the independent perimeter checks and collect the enclosed targets
/// for one stock query across all active contours.
fn contour_release_or_targets(
    spec: &solidcraft_doc::cam::CamOperation,
    op: &Operation,
    stock_after: &StockModel,
    blank_z: f64,
    face_z: f64,
    resolved_side: Option<cam_core::ops::contour::Side>,
    targets: Option<&mut Vec<Region>>,
) -> bool {
    if !spec.op.trim().eq_ignore_ascii_case("contour") {
        return false;
    }
    let is_inside = match resolved_side {
        Some(cam_core::ops::contour::Side::Inside) => true,
        Some(cam_core::ops::contour::Side::Outside) => false,
        None => {
            let release_ring = spec.region.as_ref().is_some_and(|r| r.silhouette);
            let implicit_inside = spec.side.as_deref().map(str::trim).filter(|s| !s.is_empty()).is_none()
                && !release_ring
                && (-face_z).max(0.0) > super::TOP_EPS;
            implicit_inside
                || spec
                    .side
                    .as_deref()
                    .is_some_and(|s| s.trim().eq_ignore_ascii_case("inside"))
        }
    };
    if is_inside {
        return false;
    }
    let has_tabs = spec.tabs.as_ref().is_some_and(|t| t.count > 0 && t.width > 0.0 && t.height > 0.0);
    let motion_depth = op
        .segments
        .iter()
        .filter_map(|s| match s {
            cam_core::model::Segment::Feed { to, .. } | cam_core::model::Segment::Arc { to, .. } => Some(-to[2]),
            cam_core::model::Segment::Rapid { .. } => None,
        })
        .fold(0.0_f64, f64::max);
    let eff_depth = spec.depth.filter(|d| d.is_finite() && *d > 0.0).unwrap_or(motion_depth);
    if eff_depth <= 1e-6 {
        return false;
    }
    let max_skin = crate::cmd::cam_hold::Limits::default().min_bridge_mm;
    let skin_tol = (0.2 + (-face_z).max(0.0) + 0.01).min(max_skin);
    if !has_tabs
        && (super::sequence::release_cut(&spec.op, spec.side.as_deref(), Some(eff_depth), false, blank_z)
            || eff_depth >= (blank_z.abs() - skin_tol).max(0.0))
    {
        return true;
    }
    if let Some(t) = spec.tabs.as_ref().filter(|t| t.count > 0 && t.width > 0.0 && t.height > 0.0) {
        let tab_top_depth = (eff_depth - t.height.max(0.0)).max(0.0);
        if tab_top_depth >= (blank_z.abs() - 0.25).max(0.0) {
            return true;
        }
    }
    // Always evaluate cumulative physical bridge survival against `stock_after` (both on a flat
    // blank with `floor_field == None` and on carried/rotary stock with `floor_field == Some(_)`),
    // catching staggered tabbed contours that eliminate each other's holding tabs as well as
    // opposing-side thinning!
    let top_field = stock_after.field();
    let [cw, ch] = top_field.cell_size();
    let cell = cw.max(ch).max(0.25);
    let step = (cell * 0.5).clamp(0.15, 0.5);
    let _ = blank_z;
    // Evaluate only segments on the final release pass (excluding shallower roughing/ramp entries).
    let min_eval_depth = if let Some(t) = spec.tabs.as_ref().filter(|t| t.count > 0 && t.width > 0.0) {
        (eff_depth - t.height.max(0.0) - 0.15).max(0.05)
    } else {
        (eff_depth - 0.15).max(0.05)
    };
    let sample_remaining = |x: f64, y: f64| -> f64 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let ci = (((x + top_field.width * 0.5) / cw).floor().clamp(0.0, (top_field.nx.saturating_sub(1)) as f64)) as usize;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let cj = (((y + top_field.height * 0.5) / ch).floor().clamp(0.0, (top_field.ny.saturating_sub(1)) as f64)) as usize;
        let idx = cj * top_field.nx + ci;
        stock_after.remaining_at_cell(idx)
    };
    let mut total_len = 0.0_f64;
    let mut severed_len = 0.0_f64;
    let mut surviving_len = 0.0_f64;
    let mut cur_surviving_run = 0.0_f64;
    let mut max_surviving_run = 0.0_f64;
    let mut prev: Option<[f64; 3]> = None;
    let mut seg_samples: Vec<([f64; 2], f64)> = Vec::new();
    for seg in &op.segments {
        let to = seg.to();
        let Some(from) = prev else {
            prev = Some(to);
            continue;
        };
        prev = Some(to);
        if !seg.is_cut() {
            cur_surviving_run = 0.0;
            continue;
        }
        if (-from[2]).max(-to[2]) < min_eval_depth {
            continue;
        }
        seg_samples.clear();
        sample_cut_segment_xy(from, seg, step, &mut seg_samples);
        for &([sx, sy], ds) in &seg_samples {
            let rem = sample_remaining(sx, sy);
            total_len += ds;
            if rem <= 0.25 {
                severed_len += ds;
                cur_surviving_run = 0.0;
            } else {
                surviving_len += ds;
                cur_surviving_run += ds;
                if cur_surviving_run > max_surviving_run {
                    max_surviving_run = cur_surviving_run;
                }
            }
        }
    }
    if total_len <= 1.0 {
        return false;
    }
    // Check true 2.5D vertical-overlap connectivity of each final-pass enclosed XY interior to the
    // blank border: extract ONE clean single-lap closed loop per final-depth pass (stopping on
    // closure before any entry-ramp overlap so the polygon never self-intersects or cancels under
    // even-odd parity!) and deflate inward past the cutter kerf so kerf cells are never misread as
    // intended part material.
    let loop_step = cell.max(0.5);
    let close_tol = loop_step * 1.5;
    let final_pass_min_d = (eff_depth - 0.15).max(min_eval_depth);
    let mut final_loops: Vec<Vec<P2>> = Vec::new();
    let mut cur_pts: Vec<P2> = Vec::new();
    let mut cur_walked = 0.0_f64;
    let mut cur_max_d = 0.0_f64;
    let mut cur_closed = false;
    let mut prev_p: Option<[f64; 3]> = None;
    let mut tmp_samples: Vec<([f64; 2], f64)> = Vec::new();
    let flush_loop = |pts: &mut Vec<P2>, max_d: &mut f64, walked: &mut f64, closed: &mut bool, out: &mut Vec<Vec<P2>>| {
        if pts.len() >= 6 && *max_d >= final_pass_min_d {
            out.push(std::mem::take(pts));
        } else {
            pts.clear();
        }
        *max_d = 0.0;
        *walked = 0.0;
        *closed = false;
    };
    for seg in &op.segments {
        let to = seg.to();
        let Some(from) = prev_p else {
            prev_p = Some(to);
            continue;
        };
        prev_p = Some(to);
        let seg_d = (-from[2]).max(-to[2]);
        if !seg.is_cut() || seg_d < min_eval_depth {
            flush_loop(&mut cur_pts, &mut cur_max_d, &mut cur_walked, &mut cur_closed, &mut final_loops);
            continue;
        }
        cur_max_d = cur_max_d.max(seg_d);
        if cur_closed {
            continue;
        }
        tmp_samples.clear();
        sample_cut_segment_xy(from, seg, loop_step, &mut tmp_samples);
        for &([sx, sy], ds) in &tmp_samples {
            let p = P2::new(sx, sy);
            if let Some(&p0) = cur_pts.first()
                && cur_walked >= 4.0
                && p.dist(p0) <= close_tol
            {
                cur_closed = true;
                break;
            }
            cur_pts.push(p);
            cur_walked += ds;
        }
    }
    flush_loop(&mut cur_pts, &mut cur_max_d, &mut cur_walked, &mut cur_closed, &mut final_loops);

    if let Some(targets) = targets {
        let stl = spec.cut.stock_to_leave.filter(|v| v.is_finite() && *v > 0.0).unwrap_or(0.0);
        for pts in final_loops {
            let kerf_r = pts.first().map_or(0.0, |p0| {
                stock_after
                    .field()
                    .subcell_capsules
                    .iter()
                    .filter(|cut| {
                        let (_, d_hi) = cut.depth_envelope();
                        d_hi >= final_pass_min_d - 0.1
                            && cut.radius > 1e-4
                            && pt_seg_dist_f64([p0.x, p0.y], cut.a, cut.b) <= cut.radius * 0.25 + 0.1
                    })
                    .map(|cut| cut.radius)
                    .fold(0.0_f64, f64::max)
            });
            let raw_enclosed = Region::new(vec![pts]);
            if raw_enclosed.area().abs() < 4.0 {
                continue;
            }
            let inset = kerf_r + stl;
            let target_enclosed = if inset > 1e-4 {
                let inner = raw_enclosed.inflate(-(inset + 0.05));
                if inner.area().abs() >= 4.0 {
                    inner
                } else {
                    let half_in = raw_enclosed.inflate(-(kerf_r * 0.5 + stl));
                    if half_in.area().abs() >= 4.0 { half_in } else { raw_enclosed }
                }
            } else {
                raw_enclosed
            };
            targets.push(target_enclosed);
        }
    }
    if has_tabs {
        // Detached if no physical holding bridge survives around the perimeter (e.g., all tabs
        // were milled away by an opposing-side cut, a staggered contour, or a subsequent trace/pocket).
        surviving_len < cell * 0.75 || (max_surviving_run < 0.75 && severed_len * 20.0 >= total_len * 19.0)
    } else {
        severed_len * 10.0 >= total_len * 9.0
    }
}

/// R7-P0-03: Arc-aware XY sampler for cutting segments (`Feed` linear, `Arc` exact circular
/// sweep including full 360-degree circles where `from_xy == to_xy`).
fn sample_cut_segment_xy(
    from: [f64; 3],
    seg: &cam_core::model::Segment,
    step: f64,
    out: &mut Vec<([f64; 2], f64)>,
) {
    match seg {
        cam_core::model::Segment::Rapid { .. } => {}
        cam_core::model::Segment::Feed { to, .. } => {
            let dx = to[0] - from[0];
            let dy = to[1] - from[1];
            let seg_len = dx.hypot(dy);
            if seg_len <= 1e-4 {
                return;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let steps = ((seg_len / step).ceil() as usize).clamp(1, 512);
            let ds = seg_len / (steps as f64);
            for k in 0..steps {
                let t = (k as f64 + 0.5) / (steps as f64);
                out.push(([from[0] + dx * t, from[1] + dy * t], ds));
            }
        }
        cam_core::model::Segment::Arc { to, arc, .. } => {
            let center = arc.center;
            let cw = arc.clockwise;
            let r = (from[0] - center[0]).hypot(from[1] - center[1]);
            if !r.is_finite() || r <= 1e-5 {
                return;
            }
            let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
            let a1 = (to[1] - center[1]).atan2(to[0] - center[0]);
            let tau = std::f64::consts::TAU;
            let chord = (to[0] - from[0]).hypot(to[1] - from[1]);
            let da = if chord <= 1e-5 {
                if cw { -tau } else { tau }
            } else if cw {
                let mut d = (a1 - a0).rem_euclid(tau) - tau;
                if d.abs() <= 1e-9 {
                    d = -tau;
                }
                d
            } else {
                let mut d = (a1 - a0).rem_euclid(tau);
                if d.abs() <= 1e-9 {
                    d = tau;
                }
                d
            };
            let arc_len = r * da.abs();
            if arc_len <= 1e-4 {
                return;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let steps = ((arc_len / step).ceil() as usize).clamp(1, 512);
            let ds = arc_len / (steps as f64);
            for k in 0..steps {
                let t = (k as f64 + 0.5) / (steps as f64);
                let ang = a0 + da * t;
                let (s, c) = ang.sin_cos();
                out.push(([center[0] + r * c, center[1] + r * s], ds));
            }
        }
    }
}

/// True when `spec` is an outside contour that establishes a holding perimeter (R16-P1-01:
/// uses authoritative `OpPlacement::contour_side` / `effective_contour_side` so an omitted-side
/// contour on a recessed face that resolved to `Inside` is NEVER misclassified as an outside release!).
pub(crate) fn is_outside_contour_in_job(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    placement: Option<&super::OpPlacement>,
) -> bool {
    if !spec.op.trim().eq_ignore_ascii_case("contour") {
        return false;
    }
    if let Some(side) = placement.and_then(|p| p.contour_side) {
        return side == cam_core::ops::contour::Side::Outside;
    }
    super::plan::effective_contour_side(job, spec) == Some(cam_core::ops::contour::Side::Outside)
}

/// R7-P0-04: Re-evaluate every previously established outside holding contour against `stock_after`
/// so a subsequent non-contour operation (trace, pocket, slot, opposing-side cut) that mills away
/// the last surviving holding bridge triggers the release barrier immediately.
pub(crate) fn any_active_contour_detached(
    active: &[(solidcraft_doc::cam::CamOperation, Operation)],
    stock_after: &StockModel,
    blank_z: f64,
    face_z: f64,
    is_rotary: bool,
) -> Option<String> {
    any_active_contour_detached_ex(active, stock_after, blank_z, face_z, is_rotary, false)
}

pub(crate) fn any_active_contour_detached_ex(
    active: &[(solidcraft_doc::cam::CamOperation, Operation)],
    stock_after: &StockModel,
    blank_z: f64,
    face_z: f64,
    is_rotary: bool,
    skip_stock_spa: bool,
) -> Option<String> {
    active_contour_release(active, stock_after, blank_z, face_z, is_rotary, skip_stock_spa, None)
}

fn active_contour_release(
    active: &[(solidcraft_doc::cam::CamOperation, Operation)],
    stock_after: &StockModel,
    blank_z: f64,
    face_z: f64,
    is_rotary: bool,
    skip_stock_spa: bool,
    cache: Option<&mut PrefixCells>,
) -> Option<String> {
    let mut targets = Vec::new();
    let mut groups = Vec::new();
    let mut perimeter_release = None;
    for (spec, op) in active {
        let start = targets.len();
        if contour_release_or_targets(
            spec, op, stock_after, blank_z, face_z,
            Some(cam_core::ops::contour::Side::Outside),
            (!skip_stock_spa).then_some(&mut targets),
        ) {
            perimeter_release = Some(spec.id.clone());
            targets.truncate(start);
            break;
        }
        if targets.len() > start {
            groups.push((&spec.id, start..targets.len()));
        }
    }
    let mut local = PrefixCells::default();
    let mut shared = match cache {
        Some(cells) => Some(cells),
        None => (!is_rotary && targets.len() > 1).then_some(&mut local),
    };
    if contour_targets_detached(stock_after, &targets, is_rotary, shared.as_deref_mut()) {
        // Only a failure needs per-operation attribution. Preserve the
        // original first-offender ordering, including the perimeter test.
        let single_group = groups.len() == 1;
        for (id, range) in groups {
            if single_group || contour_targets_detached(stock_after, &targets[range], is_rotary, shared.as_deref_mut()) {
                return Some(id.clone());
            }
        }
    }
    perimeter_release
}

/// R10-P0-02: Fallible holding decision so missing geometry, target-build failures, or unsampled
/// thin parts NEVER fail open as `Held`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Attachment {
    Held,
    Detached,
    Indeterminate(String),
}

impl Attachment {
    pub(crate) fn blocks_followup(&self) -> bool {
        !matches!(self, Attachment::Held)
    }

    fn followup_block(&self, after: &str, contour: impl FnOnce() -> Option<String>) -> Option<String> {
        if !self.blocks_followup() {
            return contour().map(|id| {
                format!("the part is detached at contour `{id}` after `{after}`")
            });
        }
        if let Self::Indeterminate(why) = self {
            Some(format!("attachment indeterminate after `{after}` ({why})"))
        } else {
            Some(format!("the part is detached from the blank after `{after}`"))
        }
    }
}

/// R25-P0-02: Single vertical ray-solid observation pairing an exact ray coordinate `xy` with its
/// own valid CAD depth span `[lo, hi]`, preserved intact across broad-phase interval merges so
/// attribution ALWAYS verifies XY proximity and depth overlap against the SAME witness!
#[derive(Clone, Copy, Debug)]
pub(crate) struct RayWitness {
    pub xy: [f64; 2],
    pub lo: f64,
    pub hi: f64,
}

/// R24-P0-02, R25-P0-02 & R26-P0-02: Broad-phase depth interval tagged with its connected 3D mesh
/// component `mesh_comp` and paired with per-ray `RayWitness` records.
#[derive(Clone, Debug)]
pub(crate) struct WitnessedSpan {
    pub lo: f64,
    pub hi: f64,
    pub mesh_comp: u32,
    pub witnesses: Vec<RayWitness>,
}

/// R28-P0-02: Sliced rotary CAD solid target retaining the rotated triangle mesh, per-triangle
/// solid component IDs, and spatial cell index so unmatched raw surviving stock fragments can be
/// attributed via reverse stock-to-CAD ray casting even when they lie strictly between witness rays!
#[derive(Clone)]
pub(crate) struct RotaryMeshTarget {
    pub witnessed: Vec<Vec<WitnessedSpan>>,
    pub turned: Vec<[[f64; 3]; 3]>,
    pub tri_comp: Vec<u32>,
    /// R33-P0-03: Authoritative sorted unique list of ALL validated solid component IDs
    /// present in `tri_comp`, so NO component can silently vanish before `Attachment::Held`!
    pub all_comps: Vec<u32>,
    pub cell_tri_lists: Vec<Vec<usize>>,
    /// R31-P0-03: Spatial index of ALL triangles (including vertical cavity/step walls!) per cell
    /// so rotary negative exclusion can never miss vertical walls lying between sample probes!
    pub cell_all_tri_lists: Vec<Vec<usize>>,
    pub stock: f64,
    pub ambig_cells: usize,
}

impl RotaryMeshTarget {
    /// R30-P1-02 & R31-P1-03: Exact 3D point-in-solid membership for solid component `mc` with
    /// 3-jitter consensus! Returns:
    /// - `Ok(Some([rx, ry]))`: ALL valid jitters agree `true`, returning the EXACT resolved ray XY
    ///   coordinate so callers evaluate stock survival at the EXACT SAME `(rx, ry, zp)`!
    /// - `Ok(None)`: ALL valid jitters agree `false`.
    /// - `Err(())`: boundary-sensitive disagreement across jitters OR persistent odd parity (`Indeterminate`).
    fn point_3d_in_comp(
        &self,
        kc: usize,
        mc: u32,
        px: f64,
        py: f64,
        zp: f64,
    ) -> std::result::Result<Option<[f64; 2]>, ()> {
        let tris_here = &self.cell_tri_lists[kc];
        if tris_here.is_empty() {
            return Ok(None);
        }
        let jitters = [(1.37e-5_f64, 2.11e-5_f64), (3.71e-5, -1.93e-5), (-2.57e-5, 4.13e-5)];
        let mut hits: Vec<f64> = Vec::new();
        let mut verdict: Option<bool> = None;
        let mut first_hit_xy: Option<[f64; 2]> = None;
        for &(ox, oy) in &jitters {
            let rx = px + ox;
            let ry = py + oy;
            hits.clear();
            for &ti in tris_here {
                if self.tri_comp[ti] != mc {
                    continue;
                }
                let [a, b, c] = self.turned[ti];
                let abx = b[0] - a[0];
                let aby = b[1] - a[1];
                let acx = c[0] - a[0];
                let acy = c[1] - a[1];
                let det = abx * acy - aby * acx;
                if !det.is_finite() || det.abs() <= 1e-12 {
                    continue;
                }
                let inv_det = 1.0 / det;
                let apx = rx - a[0];
                let apy = ry - a[1];
                let v = (apx * acy - apy * acx) * inv_det;
                if !(0.0..=1.0).contains(&v) {
                    continue;
                }
                let w = (abx * apy - aby * apx) * inv_det;
                if w < 0.0 || v + w > 1.0 {
                    continue;
                }
                let u = 1.0 - v - w;
                let z = u * a[2] + v * b[2] + w * c[2];
                hits.push((-z).clamp(0.0, self.stock));
            }
            hits.sort_by(f64::total_cmp);
            let mut clean: Vec<f64> = Vec::with_capacity(hits.len());
            for &d in &hits {
                if clean.last().is_none_or(|&prev| (d - prev).abs() > 1e-5) {
                    clean.push(d);
                }
            }
            if clean.len() % 2 != 0 {
                return Err(());
            }
            let mut inside = false;
            for m in 0..(clean.len() / 2) {
                let lo = clean[2 * m];
                let hi = clean[2 * m + 1];
                if hi - lo > 1e-4 && zp >= lo + 1e-6 && zp <= hi - 1e-6 {
                    inside = true;
                    break;
                }
            }
            if let Some(prev) = verdict {
                if prev != inside {
                    return Err(());
                }
            } else {
                verdict = Some(inside);
                if inside {
                    first_hit_xy = Some([rx, ry]);
                }
            }
        }
        match verdict {
            Some(true) => Ok(first_hit_xy),
            Some(false) => Ok(None),
            None => Err(()),
        }
    }

    /// R31-P0-03: Checks whether ANY triangle of `mc` in `cell_all_tri_lists[kc]` (INCLUDING
    /// vertical cavity/step walls!) intersects the 3D prism `cand × [za, zb]`, and optionally
    /// appends normal-offset probe points inside `cand` on both sides of any intersecting vertical
    /// wall edge so narrow cavity fingers are directly hit!
    fn any_tri_intersects_prism(
        &self,
        kc: usize,
        mc: u32,
        cand: &Region,
        za: f64,
        zb: f64,
        wall_probes: Option<&mut Vec<[f64; 2]>>,
    ) -> bool {
        let Some(bb) = cand.bounds() else {
            return false;
        };
        let segs_intersect = |p0: [f64; 2], p1: [f64; 2], q0: [f64; 2], q1: [f64; 2]| -> bool {
            let orient = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| -> f64 {
                (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            };
            let d1 = orient(p0, p1, q0);
            let d2 = orient(p0, p1, q1);
            let d3 = orient(q0, q1, p0);
            let d4 = orient(q0, q1, p1);
            if ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12))
                && ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12))
            {
                return true;
            }
            let on_seg = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| -> bool {
                c[0] >= a[0].min(b[0]) - 1e-7
                    && c[0] <= a[0].max(b[0]) + 1e-7
                    && c[1] >= a[1].min(b[1]) - 1e-7
                    && c[1] <= a[1].max(b[1]) + 1e-7
            };
            (d1.abs() <= 1e-12 && on_seg(p0, p1, q0))
                || (d2.abs() <= 1e-12 && on_seg(p0, p1, q1))
                || (d3.abs() <= 1e-12 && on_seg(q0, q1, p0))
                || (d4.abs() <= 1e-12 && on_seg(q0, q1, p1))
        };
        let mut wall_probes = wall_probes;
        let mut any_hit = false;
        for &ti in &self.cell_all_tri_lists[kc] {
            if self.tri_comp[ti] != mc {
                continue;
            }
            let [a, b, c] = self.turned[ti];
            let d0 = (-a[2]).clamp(0.0, self.stock);
            let d1 = (-b[2]).clamp(0.0, self.stock);
            let d2 = (-c[2]).clamp(0.0, self.stock);
            let td_lo = d0.min(d1).min(d2);
            let td_hi = d0.max(d1).max(d2);
            if td_hi <= za + 1e-5 || td_lo >= zb - 1e-5 {
                continue;
            }
            let tx0 = a[0].min(b[0]).min(c[0]);
            let tx1 = a[0].max(b[0]).max(c[0]);
            let ty0 = a[1].min(b[1]).min(c[1]);
            let ty1 = a[1].max(b[1]).max(c[1]);
            if tx1 < bb.min.x - 1e-5 || tx0 > bb.max.x + 1e-5 || ty1 < bb.min.y - 1e-5 || ty0 > bb.max.y + 1e-5 {
                continue;
            }
            let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            let mut hit_here = false;
            if det.is_finite() && det.abs() > 1e-12 {
                // R41-P1-01 & R42-P0-03: Exact per-component clipped 3D depth over `triangle ∩ cand`!
                // Any weld/loop collapse fails closed (`Err(()) => hit_here = true`).
                match tri_clip_region_3d_f64(
                    a,
                    b,
                    c,
                    [bb.min.x, bb.min.y, bb.max.x, bb.max.y],
                    cand,
                    self.stock,
                ) {
                    Err(()) => {
                        hit_here = true;
                    }
                    Ok(comps) if comps.is_empty() => {
                        if tri_overlaps_region_interior_f64([a[0], a[1]], [b[0], b[1]], [c[0], c[1]], cand) {
                            hit_here = true;
                        }
                    }
                    Ok(comps) => {
                        if comps.iter().any(|&(_, _, _, loc_lo, loc_hi)| loc_hi > za + 1e-5 && loc_lo < zb - 1e-5) {
                            hit_here = true;
                        }
                    }
                }
            } else {
                // R42-P0-02: Exact 2D filled-triangle intersection in the vertical `(s, depth)` plane!
                // Catches diagonal-split vertical walls whose interior crosses `(cand ∩ cell) × [za, zb]`
                // even when all three boundary edges stay outside the slab.
                let _ = &segs_intersect;
                let hits = vertical_tri_clip_region_slab_f64(
                    a,
                    b,
                    c,
                    [bb.min.x, bb.min.y, bb.max.x, bb.max.y],
                    cand,
                    za,
                    zb,
                    self.stock,
                );
                for (_, _, _, [p_lo, p_hi]) in hits {
                    hit_here = true;
                    if let Some(ref mut out) = wall_probes {
                        let elen = (p_hi.x - p_lo.x).hypot(p_hi.y - p_lo.y);
                        if elen > 1e-12 {
                            let nx_w = -(p_hi.y - p_lo.y) / elen;
                            let ny_w = (p_hi.x - p_lo.x) / elen;
                            for &t in &[0.5_f64, 0.25, 0.75] {
                                let bx = p_lo.x + (p_hi.x - p_lo.x) * t;
                                let by = p_lo.y + (p_hi.y - p_lo.y) * t;
                                for &sgn in &[-1.0_f64, 1.0] {
                                    let px = bx + sgn * nx_w * 2e-3;
                                    let py = by + sgn * ny_w * 2e-3;
                                    if cand.contains(P2::new(px, py)) {
                                        out.push([px, py]);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if hit_here {
                any_hit = true;
                if wall_probes.is_none() {
                    return true;
                }
            }
        }
        any_hit
    }
}

/// R10-P2-01 & R28-P0-02: Per-replay cache for base stock-frame part triangles and rotated per-setup
/// ray-solid witnessed targets (with spatial mesh index for reverse stock-to-CAD attribution).
pub(crate) struct RotaryIntervalCache {
    base_tris: Option<std::result::Result<Vec<[[f64; 3]; 3]>, String>>,
    per_setup: Vec<Option<std::result::Result<RotaryMeshTarget, String>>>,
    grid_key: Option<(usize, usize, i64, i64, i64)>,
}

impl RotaryIntervalCache {
    pub(crate) fn new(n_setups: usize) -> Self {
        Self {
            base_tris: None,
            per_setup: vec![None; n_setups],
            grid_key: None,
        }
    }
}

/// Exact vertical ray-solid slicing of closed rotated triangles `turned` into per-cell solid depth
/// intervals `[lo, hi]` (mm below stock top). Retains multiple vertical intervals per column for
/// parts with cavities or separated arms, and runs an adaptive 4×4 subcell fallback if no cell
/// center hits the mesh.
pub(crate) fn slice_solid_witnessed_checked(
    turned: &[[[f64; 3]; 3]],
    width: f64,
    height: f64,
    stock: f64,
    nx: usize,
    ny: usize,
) -> (Vec<Vec<WitnessedSpan>>, usize) {
    let target = slice_solid_target_checked(turned, width, height, stock, nx, ny);
    (target.witnessed, target.ambig_cells)
}

pub(crate) fn slice_solid_target_checked(
    turned: &[[[f64; 3]; 3]],
    width: f64,
    height: f64,
    stock: f64,
    nx: usize,
    ny: usize,
) -> RotaryMeshTarget {
    let n_cells = nx * ny;
    if n_cells == 0 || turned.is_empty() || width <= 0.0 || height <= 0.0 || stock <= 0.0 {
        return RotaryMeshTarget {
            witnessed: vec![Vec::new(); n_cells],
            turned: Vec::new(),
            tri_comp: Vec::new(),
            all_comps: Vec::new(),
            cell_tri_lists: vec![Vec::new(); n_cells],
            cell_all_tri_lists: vec![Vec::new(); n_cells],
            stock,
            ambig_cells: 0,
        };
    }
    let cw = width / (nx as f64);
    let ch = height / (ny as f64);
    let hw = width * 0.5;
    let hh = height * 0.5;

    let eval_ray = |px: f64, py: f64, cell_tris: &[usize], out_hits: &mut Vec<f64>| {
        out_hits.clear();
        for &ti in cell_tris {
            let [a, b, c] = turned[ti];
            let abx = b[0] - a[0];
            let aby = b[1] - a[1];
            let acx = c[0] - a[0];
            let acy = c[1] - a[1];
            let det = abx * acy - aby * acx;
            if !det.is_finite() || det.abs() <= 1e-12 {
                continue;
            }
            let inv_det = 1.0 / det;
            let apx = px - a[0];
            let apy = py - a[1];
            let v = (apx * acy - apy * acx) * inv_det;
            if !(0.0..=1.0).contains(&v) {
                continue;
            }
            let w = (abx * apy - aby * apx) * inv_det;
            if w < 0.0 || v + w > 1.0 {
                continue;
            }
            let u = 1.0 - v - w;
            let z = u * a[2] + v * b[2] + w * c[2];
            out_hits.push((-z).clamp(0.0, stock));
        }
        out_hits.sort_by(|x, y| x.total_cmp(y));
        let mut clean: Vec<f64> = Vec::with_capacity(out_hits.len());
        for &d in out_hits.iter() {
            if clean.last().is_none_or(|&prev| (d - prev).abs() > 1e-5) {
                clean.push(d);
            }
        }
        *out_hits = clean;
    };

    // Index non-vertical triangles into every grid cell their XY bbox touches AND precompute each
    // triangle's depth span `[d_lo, d_hi]` so vertically stacked / depth-separated subcell rotary
    // components are NEVER masked by an upper body hitting the cell center (R12-P0-04)!
    // R26-P0-02: Partition `turned` into connected 3D mesh components via O(T) union-find on
    // quantized vertex coordinates (`1e-4 mm`) so disjoint rotary solids occupying the same cell
    // and overlapping depths are NEVER collapsed into one certification obligation!
    let n_tris = turned.len();
    let mut uf_parent: Vec<usize> = (0..n_tris).collect();
    let uf_find = |parent: &mut [usize], mut x: usize| -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    };
    // R29-P1-01: Build shell connectivity through SHARED UNDIRECTED EDGES (not shared vertices!)
    // so two watertight solids touching only at a single vertex stay separate valid 2-manifold shells!
    let qv_key = |p: [f64; 3]| -> (i64, i64, i64) {
        ((p[0] * 1e4).round() as i64, (p[1] * 1e4).round() as i64, (p[2] * 1e4).round() as i64)
    };
    let mut edge_owner: std::collections::HashMap<((i64, i64, i64), (i64, i64, i64)), usize> =
        std::collections::HashMap::with_capacity(n_tris * 2);
    for (ti, tri) in turned.iter().enumerate() {
        let (ka, kb, kc) = (qv_key(tri[0]), qv_key(tri[1]), qv_key(tri[2]));
        if ka == kb || kb == kc || kc == ka {
            continue;
        }
        for (u, v) in [(ka, kb), (kb, kc), (kc, ka)] {
            let ekey = if u < v { (u, v) } else { (v, u) };
            if let Some(&first_ti) = edge_owner.get(&ekey) {
                let ra = uf_find(&mut uf_parent, first_ti);
                let rb = uf_find(&mut uf_parent, ti);
                if ra != rb {
                    uf_parent[rb] = ra;
                }
            } else {
                edge_owner.insert(ekey, ti);
            }
        }
    }
    struct ShellInfo {
        tris: Vec<usize>,
        nonvert_tris: Vec<usize>,
        bbox: [f64; 6], // [min_x, max_x, min_y, max_y, min_z, max_z]
        rep_pt: Option<[f64; 3]>,
    }
    let mut root_to_comp: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
    let mut shells: Vec<ShellInfo> = Vec::new();
    let mut tri_shell: Vec<usize> = vec![usize::MAX; n_tris];
    for ti in 0..n_tris {
        let [a, b, c] = turned[ti];
        let (ka, kb, kc) = (qv_key(a), qv_key(b), qv_key(c));
        if ka == kb || kb == kc || kc == ka {
            continue;
        }
        let r = uf_find(&mut uf_parent, ti);
        let sid = if let Some(&c) = root_to_comp.get(&r) {
            c
        } else {
            let next_id = shells.len();
            root_to_comp.insert(r, next_id);
            shells.push(ShellInfo {
                tris: Vec::new(),
                nonvert_tris: Vec::new(),
                bbox: [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY],
                rep_pt: None,
            });
            next_id
        };
        tri_shell[ti] = sid;
        let sh = &mut shells[sid];
        sh.tris.push(ti);
        let [a, b, c] = turned[ti];
        for p in [a, b, c] {
            sh.bbox[0] = sh.bbox[0].min(p[0]);
            sh.bbox[1] = sh.bbox[1].max(p[0]);
            sh.bbox[2] = sh.bbox[2].min(p[1]);
            sh.bbox[3] = sh.bbox[3].max(p[1]);
            sh.bbox[4] = sh.bbox[4].min(p[2]);
            sh.bbox[5] = sh.bbox[5].max(p[2]);
        }
        let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if det.is_finite() && det.abs() > 1e-12 {
            sh.nonvert_tris.push(ti);
            if sh.rep_pt.is_none() {
                sh.rep_pt = Some([
                    (a[0] + b[0] + c[0]) / 3.0,
                    (a[1] + b[1] + c[1]) / 3.0,
                    (a[2] + b[2] + c[2]) / 3.0,
                ]);
            }
        }
    }
    let n_shells = shells.len();
    // R28-P1-02: Verify exact topological 2-manifold closure (every undirected quantized edge
    // at 1e-4 mm tolerance MUST have exactly 1 forward and 1 reverse incident triangle). Any open
    // shell (e.g. a 10-triangle box missing one wall, or planar sheets without side walls) is
    // NEVER treated as a closed solid and immediately flags topology ambiguity (`Indeterminate`)!
    let mut topology_ambig = 0usize;
    let mut is_closed_shell: Vec<bool> = vec![false; n_shells];
    let qv = |p: [f64; 3]| -> (i64, i64, i64) {
        ((p[0] * 1e4).round() as i64, (p[1] * 1e4).round() as i64, (p[2] * 1e4).round() as i64)
    };
    for (s, sh) in shells.iter().enumerate() {
        if sh.tris.len() < 4 || sh.bbox[5] - sh.bbox[4] <= 1e-4 || sh.rep_pt.is_none() {
            topology_ambig += 1;
            continue;
        }
        let mut edges: std::collections::HashMap<((i64, i64, i64), (i64, i64, i64)), (u32, u32)> =
            std::collections::HashMap::with_capacity(sh.tris.len() * 2);
        for &ti in &sh.tris {
            let [a, b, c] = turned[ti];
            let (ka, kb, kc) = (qv(a), qv(b), qv(c));
            if ka == kb || kb == kc || kc == ka {
                continue;
            }
            for (u, v) in [(ka, kb), (kb, kc), (kc, ka)] {
                let (key, fwd) = if u < v { ((u, v), true) } else { ((v, u), false) };
                let e = edges.entry(key).or_insert((0, 0));
                if fwd { e.0 += 1; } else { e.1 += 1; }
            }
        }
        let edges_ok = !edges.is_empty() && edges.values().all(|&(f, r)| f == 1 && r == 1);
        let mut vertices_ok = edges_ok;
        if vertices_ok {
            // R29-P1-01: Validate every vertex link forms ONE single directed cycle (rejecting
            // non-manifold pinch/bowtie vertices where two surface fans touch at one vertex!).
            let mut v_next: std::collections::HashMap<((i64, i64, i64), (i64, i64, i64)), (i64, i64, i64)> =
                std::collections::HashMap::with_capacity(sh.tris.len() * 3);
            let mut v_deg: std::collections::HashMap<(i64, i64, i64), (usize, (i64, i64, i64))> =
                std::collections::HashMap::with_capacity(sh.tris.len());
            for &ti in &sh.tris {
                let [a, b, c] = turned[ti];
                let (ka, kb, kc) = (qv(a), qv(b), qv(c));
                if ka == kb || kb == kc || kc == ka {
                    continue;
                }
                for (v, u_from, u_to) in [(ka, kb, kc), (kb, kc, ka), (kc, ka, kb)] {
                    if v_next.insert((v, u_from), u_to).is_some() {
                        vertices_ok = false;
                        break;
                    }
                    let entry = v_deg.entry(v).or_insert((0, u_from));
                    entry.0 += 1;
                }
                if !vertices_ok {
                    break;
                }
            }
            if vertices_ok {
                for (&v, &(deg, start_nbr)) in &v_deg {
                    let mut cur = start_nbr;
                    let mut steps = 0usize;
                    while steps < deg {
                        let Some(&nxt) = v_next.get(&(v, cur)) else {
                            vertices_ok = false;
                            break;
                        };
                        cur = nxt;
                        steps += 1;
                        if cur == start_nbr {
                            break;
                        }
                    }
                    if !vertices_ok || steps != deg || cur != start_nbr {
                        vertices_ok = false;
                        break;
                    }
                }
            }
        }
        if vertices_ok {
            is_closed_shell[s] = true;
        } else {
            topology_ambig += 1;
        }
    }

    // R27-P1-02 & R28-P1-01: Classify closed-shell nesting via exact deduplicated 3D vertical ray
    // parity across ALL 3 deterministic jitters (preventing shared triangulation diagonals from
    // double-counting hits; any disagreement or persistent odd parity marks `topology_ambig`!).
    let nest_jitters = [(1.37e-5_f64, 2.11e-5_f64), (3.71e-5, -1.93e-5), (-2.57e-5, 4.13e-5)];
    let pt_inside_shell = |pt: [f64; 3], host: &ShellInfo| -> std::result::Result<bool, ()> {
        if pt[0] < host.bbox[0] - 1e-5
            || pt[0] > host.bbox[1] + 1e-5
            || pt[1] < host.bbox[2] - 1e-5
            || pt[1] > host.bbox[3] + 1e-5
            || pt[2] < host.bbox[4] - 1e-5
            || pt[2] > host.bbox[5] + 1e-5
        {
            return Ok(false);
        }
        let mut z_hits: Vec<f64> = Vec::new();
        let mut verdict: Option<bool> = None;
        for &(ox, oy) in &nest_jitters {
            let rx = pt[0] + ox;
            let ry = pt[1] + oy;
            z_hits.clear();
            for &ti in &host.nonvert_tris {
                let [a, b, c] = turned[ti];
                let d0x = b[0] - a[0];
                let d0y = b[1] - a[1];
                let d1x = c[0] - a[0];
                let d1y = c[1] - a[1];
                let det = d0x * d1y - d0y * d1x;
                if det.abs() <= 1e-12 {
                    continue;
                }
                let qx = rx - a[0];
                let qy = ry - a[1];
                let u = (qx * d1y - qy * d1x) / det;
                let v = (d0x * qy - d0y * qx) / det;
                if u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 {
                    let z = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]);
                    if z.is_finite() {
                        z_hits.push(z);
                    }
                }
            }
            z_hits.sort_by(f64::total_cmp);
            let mut clean: Vec<f64> = Vec::with_capacity(z_hits.len());
            for &z in &z_hits {
                if clean.last().is_none_or(|&prev| (z - prev).abs() > 1e-5) {
                    clean.push(z);
                }
            }
            if clean.len() % 2 == 0 {
                let above = clean.iter().filter(|&&z| z > pt[2] + 1e-7).count();
                let inside = above % 2 == 1;
                if let Some(prev) = verdict {
                    if prev != inside {
                        return Err(());
                    }
                } else {
                    verdict = Some(inside);
                }
            }
        }
        verdict.ok_or(())
    };

    let mut enclosing: Vec<Vec<usize>> = vec![Vec::new(); n_shells];
    let closed_ids: Vec<usize> = (0..n_shells).filter(|&s| is_closed_shell[s]).collect();
    if closed_ids.len() > 1 {
        for &sb in &closed_ids {
            let bb = shells[sb].bbox;
            let pt = shells[sb].rep_pt.unwrap();
            for &sa in &closed_ids {
                if sa == sb {
                    continue;
                }
                let ba = shells[sa].bbox;
                if ba[0] <= bb[0] + 1e-5
                    && ba[1] >= bb[1] - 1e-5
                    && ba[2] <= bb[2] + 1e-5
                    && ba[3] >= bb[3] - 1e-5
                    && ba[4] <= bb[4] + 1e-5
                    && ba[5] >= bb[5] - 1e-5
                {
                    match pt_inside_shell(pt, &shells[sa]) {
                        Ok(true) => enclosing[sb].push(sa),
                        Ok(false) => {}
                        Err(()) => topology_ambig += 1,
                    }
                }
            }
        }
    }
    let mut shell_solid_id: Vec<u32> = vec![0; n_shells];
    let mut next_solid_id = 0u32;
    for &s in &closed_ids {
        if enclosing[s].len() % 2 == 0 {
            shell_solid_id[s] = next_solid_id;
            next_solid_id += 1;
        }
    }
    for &s in &closed_ids {
        let depth = enclosing[s].len();
        if depth % 2 == 1 {
            let parent = enclosing[s]
                .iter()
                .copied()
                .find(|&a| enclosing[a].len() == depth - 1)
                .unwrap_or(enclosing[s][0]);
            shell_solid_id[s] = shell_solid_id[parent];
        }
    }
    // Every open/non-manifold shell gets its OWN distinct ID (NEVER paired by XY bbox!).
    for s in 0..n_shells {
        if !is_closed_shell[s] {
            shell_solid_id[s] = next_solid_id;
            next_solid_id += 1;
        }
    }
    let mut tri_comp: Vec<u32> = vec![u32::MAX; n_tris];
    for ti in 0..n_tris {
        if tri_shell[ti] != usize::MAX {
            tri_comp[ti] = shell_solid_id[tri_shell[ti]];
        }
    }

    let mut cell_tri_lists: Vec<Vec<usize>> = vec![Vec::new(); n_cells];
    let mut cell_all_tri_lists: Vec<Vec<usize>> = vec![Vec::new(); n_cells];
    let mut tri_d_span: Vec<(f64, f64)> = vec![(0.0, 0.0); turned.len()];
    let mut tri_centroid: Vec<(f64, f64)> = vec![(0.0, 0.0); turned.len()];
    let mut tri_xy_bbox: Vec<[f64; 4]> = vec![[0.0; 4]; turned.len()];
    for (ti, tri) in turned.iter().enumerate() {
        if tri_shell[ti] == usize::MAX {
            continue;
        }
        let [a, b, c] = *tri;
        let min_x = a[0].min(b[0]).min(c[0]);
        let max_x = a[0].max(b[0]).max(c[0]);
        let min_y = a[1].min(b[1]).min(c[1]);
        let max_y = a[1].max(b[1]).max(c[1]);
        if !min_x.is_finite() || !max_x.is_finite() || !min_y.is_finite() || !max_y.is_finite() {
            continue;
        }
        #[allow(clippy::cast_possible_truncation)]
        let i0 = (((min_x + hw) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let i1 = (((max_x + hw) / cw).ceil() as isize).clamp(0, nx as isize - 1) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let j0 = (((min_y + hh) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let j1 = (((max_y + hh) / ch).ceil() as isize).clamp(0, ny as isize - 1) as usize;
        for j in j0..=j1 {
            for i in i0..=i1 {
                cell_all_tri_lists[j * nx + i].push(ti);
            }
        }
        let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if !det.is_finite() || det.abs() <= 1e-12 {
            continue;
        }
        let d0 = (-a[2]).clamp(0.0, stock);
        let d1 = (-b[2]).clamp(0.0, stock);
        let d2 = (-c[2]).clamp(0.0, stock);
        tri_d_span[ti] = (d0.min(d1).min(d2), d0.max(d1).max(d2));
        tri_centroid[ti] = ((a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0);
        tri_xy_bbox[ti] = [min_x, min_y, max_x, max_y];
        for j in j0..=j1 {
            for i in i0..=i1 {
                cell_tri_lists[j * nx + i].push(ti);
            }
        }
    }

    let jitters = [(1.37e-5_f64, 2.11e-5_f64), (3.71e-5, -1.93e-5), (-2.57e-5, 4.13e-5)];
    let mut intervals: Vec<Vec<WitnessedSpan>> = vec![Vec::new(); n_cells];
    let mut hits: Vec<f64> = Vec::new();
    let mut unresolved_ambiguous_cells = 0usize;

    let merge_spans = |spans: &mut Vec<WitnessedSpan>| {
        if spans.len() <= 1 {
            return;
        }
        // R26-P0-02: Only merge spans belonging to the SAME connected 3D mesh component!
        spans.sort_by(|a, b| a.mesh_comp.cmp(&b.mesh_comp).then_with(|| a.lo.total_cmp(&b.lo)));
        let mut merged: Vec<WitnessedSpan> = Vec::with_capacity(spans.len());
        for sp in spans.drain(..) {
            if let Some(last) = merged.last_mut()
                && sp.mesh_comp == last.mesh_comp
                && sp.lo <= last.hi + 1e-5
            {
                last.hi = last.hi.max(sp.hi);
                for w in sp.witnesses {
                    if !last.witnesses.iter().any(|p| {
                        (p.xy[0] - w.xy[0]).abs() <= 1e-7
                            && (p.xy[1] - w.xy[1]).abs() <= 1e-7
                            && (p.lo - w.lo).abs() <= 1e-5
                            && (p.hi - w.hi).abs() <= 1e-5
                    }) {
                        last.witnesses.push(w);
                    }
                }
            } else {
                merged.push(sp);
            }
        }
        *spans = merged;
    };

    let depth_represented = |spans: &[WitnessedSpan], mc: u32, d_lo: f64, d_hi: f64| -> bool {
        spans.iter().any(|sp| sp.mesh_comp == mc && d_lo <= sp.hi + 1e-3 && d_hi >= sp.lo - 1e-3)
    };
    let tri_witnessed_near = |spans: &[WitnessedSpan], mc: u32, tx: f64, ty: f64, d_lo: f64, d_hi: f64, rad: f64| -> bool {
        spans.iter().any(|sp| {
            sp.mesh_comp == mc
                && sp.witnesses.iter().any(|w| {
                    d_lo <= w.hi + 1e-3
                        && d_hi >= w.lo - 1e-3
                        && (w.xy[0] - tx).hypot(w.xy[1] - ty) <= rad
                })
        })
    };

    // Shoot a ray against a single mesh component `mc` with backup jitters on odd parity.
    let shoot_comp = |px: f64, py: f64, mc: u32, tris_comp: &[usize], hits_buf: &mut Vec<f64>, dst: &mut Vec<WitnessedSpan>| -> (bool, bool) {
        let mut saw_odd = false;
        for &(ox, oy) in &jitters {
            let rx = px + ox;
            let ry = py + oy;
            eval_ray(rx, ry, tris_comp, hits_buf);
            if hits_buf.is_empty() {
                if !saw_odd {
                    return (false, false);
                }
                continue;
            }
            if hits_buf.len() % 2 == 0 {
                let mut added = false;
                for m in 0..(hits_buf.len() / 2) {
                    let lo = hits_buf[2 * m];
                    let hi = hits_buf[2 * m + 1];
                    if hi - lo > 1e-4 {
                        dst.push(WitnessedSpan {
                            lo,
                            hi,
                            mesh_comp: mc,
                            witnesses: vec![RayWitness { xy: [rx, ry], lo, hi }],
                        });
                        added = true;
                    }
                }
                return (added, false);
            }
            saw_odd = true;
        }
        (false, saw_odd)
    };

    let near_rad = 0.35 * cw.min(ch);
    let mut comp_groups: Vec<(u32, Vec<usize>)> = Vec::new();
    for j in 0..ny {
        let cy_base = -hh + (j as f64 + 0.5) * ch;
        let cy0 = -hh + (j as f64) * ch;
        let cy1 = cy0 + ch;
        for i in 0..nx {
            let k = j * nx + i;
            let tris_here = &cell_tri_lists[k];
            if tris_here.is_empty() {
                continue;
            }
            let cx_base = -hw + (i as f64 + 0.5) * cw;
            let cx0 = -hw + (i as f64) * cw;
            let cx1 = cx0 + cw;
            // Group `tris_here` by `mesh_comp` (fast single-component path when all tris share one ID).
            let first_mc = tri_comp[tris_here[0]];
            let single_mc = tris_here.iter().all(|&ti| tri_comp[ti] == first_mc);
            let mut persistent_odd = false;
            if !single_mc {
                comp_groups.clear();
                for &ti in tris_here {
                    let mc = tri_comp[ti];
                    if let Some((_, grp)) = comp_groups.iter_mut().find(|(c, _)| *c == mc) {
                        grp.push(ti);
                    } else {
                        comp_groups.push((mc, vec![ti]));
                    }
                }
            }
            let mut shoot_all = |px: f64, py: f64, dst: &mut Vec<WitnessedSpan>| -> (bool, bool) {
                if single_mc {
                    shoot_comp(px, py, first_mc, tris_here, &mut hits, dst)
                } else {
                    let mut any_even = false;
                    let mut any_odd = false;
                    for (mc, grp) in &comp_groups {
                        let (ev, od) = shoot_comp(px, py, *mc, grp, &mut hits, dst);
                        any_even |= ev;
                        any_odd |= od;
                    }
                    (any_even, any_odd)
                }
            };
            // 1. Primary cell-center ray with deterministic backup jitters on odd parity.
            let (_, center_ambig) = shoot_all(cx_base, cy_base, &mut intervals[k]);
            if center_ambig {
                persistent_odd = true;
            }
            merge_spans(&mut intervals[k]);

            // 2. R12-P0-04, R25-P0-02 & R26-P0-02: Trigger 4×4 subcell sampling whenever ANY
            //    candidate triangle has an unrepresented depth span for its `mesh_comp` OR does
            //    not cover the cell center spatially!
            let needs_subcell = intervals[k].is_empty()
                || !single_mc
                || tris_here.iter().any(|&ti| {
                    let (d_lo, d_hi) = tri_d_span[ti];
                    if !depth_represented(&intervals[k], tri_comp[ti], d_lo, d_hi) {
                        return true;
                    }
                    let [bx0, by0, bx1, by1] = tri_xy_bbox[ti];
                    bx0 > cx_base || bx1 < cx_base || by0 > cy_base || by1 < cy_base
                });
            if needs_subcell {
                for sy in 0..4 {
                    let py = cy0 + ((sy as f64 + 0.5) / 4.0) * ch;
                    for sx in 0..4 {
                        let px = cx0 + ((sx as f64 + 0.5) / 4.0) * cw;
                        let (_, sub_odd) = shoot_all(px, py, &mut intervals[k]);
                        if sub_odd {
                            persistent_odd = true;
                        }
                    }
                }
                merge_spans(&mut intervals[k]);
            }
            // 3. Fallback centroid probe for any ultra-thin (< 0.125 mm) triangle whose centroid
            //    lies inside this cell and is NOT yet spatially+vertically witnessed for its `mesh_comp`.
            for &ti in tris_here {
                let mc = tri_comp[ti];
                let (d_lo, d_hi) = tri_d_span[ti];
                let (tx, ty) = tri_centroid[ti];
                if tx < cx0 - 1e-6 || tx > cx1 + 1e-6 || ty < cy0 - 1e-6 || ty > cy1 + 1e-6 {
                    continue;
                }
                if tri_witnessed_near(&intervals[k], mc, tx, ty, d_lo, d_hi, near_rad) {
                    continue;
                }
                let (even_hit, odd_hit) = shoot_all(tx, ty, &mut intervals[k]);
                if even_hit {
                    merge_spans(&mut intervals[k]);
                }
                // R27-P1-01: NEVER let a valid even hit on one component conceal persistent odd
                // parity on another component in the same cell!
                if odd_hit {
                    persistent_odd = true;
                }
            }
            // R13-P1-02: ANY sampled location that hit persistent odd parity across all deterministic
            // jitter retries marks this cell ambiguously non-manifold regardless of whether another
            // ray elsewhere in the cell hit an unrelated even pair!
            if persistent_odd {
                unresolved_ambiguous_cells += 1;
            }
        }
    }
    let mut all_comps: Vec<u32> = tri_comp.clone();
    all_comps.sort_unstable();
    all_comps.dedup();
    RotaryMeshTarget {
        witnessed: intervals,
        turned: turned.to_vec(),
        tri_comp,
        all_comps,
        cell_tri_lists,
        cell_all_tri_lists,
        stock,
        ambig_cells: unresolved_ambiguous_cells + topology_ambig,
    }
}

pub(crate) fn slice_solid_intervals_checked(
    turned: &[[[f64; 3]; 3]],
    width: f64,
    height: f64,
    stock: f64,
    nx: usize,
    ny: usize,
) -> (Vec<Vec<(f64, f64)>>, usize) {
    let (w, ambig) = slice_solid_witnessed_checked(turned, width, height, stock, nx, ny);
    let plain = w
        .into_iter()
        .map(|cell| cell.into_iter().map(|sp| (sp.lo, sp.hi)).collect())
        .collect();
    (plain, ambig)
}

#[allow(dead_code)]
pub(crate) fn slice_solid_intervals(
    turned: &[[[f64; 3]; 3]],
    width: f64,
    height: f64,
    stock: f64,
    nx: usize,
    ny: usize,
) -> Vec<Vec<(f64, f64)>> {
    slice_solid_intervals_checked(turned, width, height, stock, nx, ny).0
}

/// R10-P0-01 & R10-P0-02: Depth-aware 2.5D multi-interval connectivity test over exact intended
/// CAD depth intervals `target_intervals` (`nx * ny`).
///
/// Key invariants:
/// 1. Every positive surviving stock depth span (`hi - lo > GONE_MM`) becomes a graph node so thin
///    surviving parts (`<= JOIN_MM`) are NEVER discarded from the graph.
/// 2. Anchor seeding and neighbor edges strictly require structural overlap `> JOIN_MM` (`0.25 mm`).
/// 3. A stock node belongs to the intended part IFF its depth interval physically overlaps a CAD
///    target interval in the same column (`node_hi.min(thi) > node_lo.max(tlo) + 1e-4`), so
///    vertically unrelated anchored waste rails in the same XY column can NEVER certify a detached
///    central rotary core!
/// 4. Intended-part nodes are partitioned into 3D connected components (over safe eroded-or-fallback
///    sample cells); if ANY intended-part component has zero anchored nodes -> `Attachment::Detached`.
/// Construct a 2D capsule polygon for segment `p0..p1` of radius `r`.
/// - `inscribed == false` (structural Phase 1): circumscribed (`r_out = r / cos(pi / (2*half_segs))`),
///   strictly containing the true Euclidean capsule `D(r) ⊆ P_out(r)` so holding bridges are never overstated.
/// - `inscribed == true` (R28-P0-01 raw surviving-material discovery): exact parallel tangent straight
///   sides at distance `r` and inscribed semicircular endcaps `P_in(r) ⊆ D(r)` so positive-width
///   surviving detached fragments are NEVER erased by polygon circumscription!
/// R33-P0-01: Certified Clipper2 `Milli` quantization safety margin (`2.0 µm` > `2 * √2 * 0.5 µm`).
/// Paired with single-pass unsimplified `difference_many_unsimplified`, guarantees that:
/// - Inscribed (`OuterSurvivor`) removal polygons strictly stay INSIDE the true cut after
///   nearest-micron vertex rounding and Boolean edge-intersection rounding (`quant(P_in) ⊆ C_true`),
///   independent of the number of subtracted chords.
/// - Circumscribed (`InnerCertified`/`Eroded`) removal polygons strictly CONTAIN the true cut
///   after nearest-micron rounding (`C_true ⊆ quant(P_out)`).
const CLIPPER_QUANT_EPS: f64 = 0.002;
/// Extra safety margin when `Region::inflate` (which applies `OFFSET_SIMPLIFY_MM = 0.001`) is used.
const CLIPPER_INFLATE_QUANT_EPS: f64 = 0.003;

fn capsule_region_poly_raw(p0: [f64; 2], p1: [f64; 2], r: f64, half_segs: usize, inscribed: bool, quant_pad: f64) -> Region {
    let r_poly = if inscribed {
        let r_c = r - quant_pad;
        if !r_c.is_finite() || r_c <= 1e-6 {
            return Region::new(Vec::new());
        }
        r_c
    } else {
        (r + quant_pad) / (std::f64::consts::PI / ((2 * half_segs) as f64)).cos()
    };
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let seg_len = dx.hypot(dy);
    let mut verts: Vec<P2> = Vec::with_capacity(2 * half_segs + 2);
    if seg_len <= 1e-7 {
        let n_pts = 2 * half_segs;
        for k in 0..n_pts {
            let ang = std::f64::consts::TAU * (k as f64) / (n_pts as f64);
            let (s, c) = ang.sin_cos();
            verts.push(P2::new(p0[0] + r_poly * c, p0[1] + r_poly * s));
        }
    } else {
        let a0 = (-dx).atan2(dy);
        for k in 0..=half_segs {
            let ang = a0 + std::f64::consts::PI * (k as f64) / (half_segs as f64);
            let (s, c) = ang.sin_cos();
            verts.push(P2::new(p1[0] + r_poly * c, p1[1] + r_poly * s));
        }
        for k in 0..=half_segs {
            let ang = a0 + std::f64::consts::PI + std::f64::consts::PI * (k as f64) / (half_segs as f64);
            let (s, c) = ang.sin_cos();
            verts.push(P2::new(p0[0] + r_poly * c, p0[1] + r_poly * s));
        }
    }
    Region::new(vec![verts])
}

fn capsule_region_poly(p0: [f64; 2], p1: [f64; 2], r: f64, half_segs: usize, inscribed: bool) -> Region {
    capsule_region_poly_raw(p0, p1, r, half_segs, inscribed, CLIPPER_QUANT_EPS)
}

fn rect_region_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
    Region::new(vec![vec![
        P2::new(x0, y0),
        P2::new(x1, y0),
        P2::new(x1, y1),
        P2::new(x0, y1),
    ]])
}

fn loop_signed_area(lp: &[P2]) -> f64 {
    let n = lp.len();
    if n < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for idx in 0..n {
        let p = lp[idx];
        let q = lp[(idx + 1) % n];
        a += p.x * q.y - q.x * p.y;
    }
    0.5 * a
}

fn pt_in_loop(pt: P2, lp: &[P2]) -> bool {
    let n = lp.len();
    let mut inside = false;
    let mut j = n.saturating_sub(1);
    for i in 0..n {
        let pi = lp[i];
        let pj = lp[j];
        if ((pi.y > pt.y) != (pj.y > pt.y))
            && (pt.x < (pj.x - pi.x) * (pt.y - pi.y) / (pj.y - pi.y) + pi.x)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// R31-P2-01: Single centralized polygon degeneracy floor shared across component splitting,
/// raw cell slicing, target cell admission, and Check A/B residual attribution.
const RAW_AREA_EPS: f64 = 1e-10;
const STRUCT_SIG_AREA_EPS: f64 = 1e-4;

/// R33-P0-02: Exact unquantized f64 segment-vs-segment intersection test (inclusive within `eps`).
fn segs_touch_f64(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2], eps: f64) -> bool {
    let ax0 = a0[0].min(a1[0]) - eps;
    let ax1 = a0[0].max(a1[0]) + eps;
    let ay0 = a0[1].min(a1[1]) - eps;
    let ay1 = a0[1].max(a1[1]) + eps;
    if b0[0].max(b1[0]) < ax0 || b0[0].min(b1[0]) > ax1 || b0[1].max(b1[1]) < ay0 || b0[1].min(b1[1]) > ay1 {
        return false;
    }
    let orient = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| -> f64 {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    let d1 = orient(a0, a1, b0);
    let d2 = orient(a0, a1, b1);
    let d3 = orient(b0, b1, a0);
    let d4 = orient(b0, b1, a1);
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }
    let pt_seg = |p: [f64; 2], s0: [f64; 2], s1: [f64; 2]| -> f64 {
        let dx = s1[0] - s0[0];
        let dy = s1[1] - s0[1];
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 1e-18 {
            (((p[0] - s0[0]) * dx + (p[1] - s0[1]) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p[0] - (s0[0] + dx * t)).hypot(p[1] - (s0[1] + dy * t))
    };
    pt_seg(a0, b0, b1) <= eps
        || pt_seg(a1, b0, b1) <= eps
        || pt_seg(b0, a0, a1) <= eps
        || pt_seg(b1, a0, a1) <= eps
}

/// R33-P0-02: Exact unquantized f64 proof that the ENTIRE continuous closed segment `a -> b`
/// is strictly disjoint from polygon `reg` (catching sub-micron slits that miss every discrete
/// point probe AND collapse under Clipper2 `Milli` rounding!).
fn segment_strictly_disjoint_from_region(a: [f64; 2], b: [f64; 2], reg: &Region) -> bool {
    if let Some(rb) = reg.bounds() {
        let sx0 = a[0].min(b[0]);
        let sx1 = a[0].max(b[0]);
        let sy0 = a[1].min(b[1]);
        let sy1 = a[1].max(b[1]);
        if sx1 < rb.min.x - 1e-9 || sx0 > rb.max.x + 1e-9 || sy1 < rb.min.y - 1e-9 || sy0 > rb.max.y + 1e-9 {
            return true;
        }
    }
    let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    if reg.contains(P2::new(a[0], a[1]))
        || reg.contains(P2::new(b[0], b[1]))
        || reg.contains(P2::new(mid[0], mid[1]))
    {
        return false;
    }
    for lp in reg.loops() {
        let n = lp.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let p = lp[i];
            let q = lp[(i + 1) % n];
            if segs_touch_f64(a, b, [p.x, p.y], [q.x, q.y], 1e-9) {
                return false;
            }
        }
    }
    crate::cmd::cam_stock::clip_segment_to_region(a, b, reg).is_empty()
}

/// R33-P0-03: Exact unquantized f64 2D triangle-vs-axis-aligned-box overlap test so positive-area
/// triangles whose vertices collapse onto the same Clipper2 integer micron are NEVER dropped from
/// rotary `unwitnessed_by_comp` admission!
fn tri_overlaps_box_f64(a: [f64; 2], b: [f64; 2], c: [f64; 2], x0: f64, y0: f64, x1: f64, y1: f64) -> bool {
    let tx0 = a[0].min(b[0]).min(c[0]);
    let tx1 = a[0].max(b[0]).max(c[0]);
    let ty0 = a[1].min(b[1]).min(c[1]);
    let ty1 = a[1].max(b[1]).max(c[1]);
    if tx1 < x0 - 1e-12 || tx0 > x1 + 1e-12 || ty1 < y0 - 1e-12 || ty0 > y1 + 1e-12 {
        return false;
    }
    for v in [a, b, c] {
        if v[0] >= x0 - 1e-12 && v[0] <= x1 + 1e-12 && v[1] >= y0 - 1e-12 && v[1] <= y1 + 1e-12 {
            return true;
        }
    }
    let pt_in_tri = |p: [f64; 2]| -> bool {
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let acx = c[0] - a[0];
        let acy = c[1] - a[1];
        let det = abx * acy - aby * acx;
        if det.abs() <= 1e-18 {
            return false;
        }
        let inv = 1.0 / det;
        let apx = p[0] - a[0];
        let apy = p[1] - a[1];
        let v = (apx * acy - apy * acx) * inv;
        let w = (abx * apy - aby * apx) * inv;
        v >= -1e-12 && w >= -1e-12 && v + w <= 1.0 + 1e-12
    };
    for corner in [[x0, y0], [x1, y0], [x1, y1], [x0, y1]] {
        if pt_in_tri(corner) {
            return true;
        }
    }
    let box_edges = [
        ([x0, y0], [x1, y0]),
        ([x1, y0], [x1, y1]),
        ([x1, y1], [x0, y1]),
        ([x0, y1], [x0, y0]),
    ];
    let tri_edges = [(a, b), (b, c), (c, a)];
    for (te0, te1) in tri_edges {
        for (be0, be1) in box_edges {
            if segs_touch_f64(te0, te1, be0, be1, 1e-12) {
                return true;
            }
        }
    }
    false
}

/// R34-P0-03 & R34-P0-04: Exact unquantized open-interior membership of `pt` in `reg`
/// (works for arbitrary nesting depth: `false` on any boundary within `1e-9 mm`).
fn reg_strictly_contains_f64(reg: &Region, pt: P2) -> bool {
    let mut inside_cnt = 0usize;
    for lp in reg.loops() {
        match cam_core::region::point_in_polygon(pt, lp) {
            cam_core::region::InOut::Boundary => return false,
            cam_core::region::InOut::Inside => inside_cnt += 1,
            cam_core::region::InOut::Outside => {}
        }
    }
    inside_cnt % 2 == 1
}

/// Push all exact `f64` intersection/collinear-endpoint parameters `t ∈ [0, 1]` along segment
/// `a0 -> a1` where it meets segment `b0 -> b1`.
fn collect_seg_seg_params_f64(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2], out: &mut Vec<f64>) {
    let dax = a1[0] - a0[0];
    let day = a1[1] - a0[1];
    let la2 = dax * dax + day * day;
    if la2 <= 1e-24 {
        return;
    }
    let dbx = b1[0] - b0[0];
    let dby = b1[1] - b0[1];
    let denom = dax * dby - day * dbx;
    let rx = b0[0] - a0[0];
    let ry = b0[1] - a0[1];
    if denom.abs() > 1e-18 {
        let t = (rx * dby - ry * dbx) / denom;
        let u = (rx * day - ry * dax) / denom;
        if t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9 {
            out.push(t.clamp(0.0, 1.0));
        }
    } else {
        // Parallel/collinear: project endpoints of `b` onto `a` when within 1e-9 mm of line `a`.
        let inv_la = 1.0 / la2.sqrt();
        let perp = (rx * day - ry * dax).abs() * inv_la;
        if perp <= 1e-9 {
            for bp in [b0, b1] {
                let t = ((bp[0] - a0[0]) * dax + (bp[1] - a0[1]) * day) / la2;
                if t >= -1e-9 && t <= 1.0 + 1e-9 {
                    out.push(t.clamp(0.0, 1.0));
                }
            }
        }
    }
}

/// Find a strictly interior point of `cand` belonging to positive-area outer loop `olp` (guaranteed
/// `reg_strictly_contains_f64(cand, pt)`). Returns `None` if no interior point can be certified.
fn find_strict_interior_pt_f64(cand: &Region, olp: &[P2]) -> Option<P2> {
    let n = olp.len();
    if n < 3 {
        return None;
    }
    // 1. Try inward normal nudges from edge midpoints at geometrically decreasing scales.
    for i in 0..n {
        let a = olp[i];
        let b = olp[(i + 1) % n];
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let len = dx.hypot(dy);
        if len <= 1e-12 {
            continue;
        }
        let mid = a.lerp(b, 0.5);
        let nx = -dy / len;
        let ny = dx / len;
        for &scale in &[1e-2_f64, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8] {
            let step = (len * 0.25).min(scale);
            if step <= 1e-10 {
                continue;
            }
            for sign in [1.0_f64, -1.0] {
                let pt = P2::new(mid.x + nx * step * sign, mid.y + ny * step * sign);
                if cam_core::region::point_in_polygon(pt, olp) == cam_core::region::InOut::Inside
                    && reg_strictly_contains_f64(cand, pt)
                {
                    return Some(pt);
                }
            }
        }
    }
    // 2. Try triangle centroids of consecutive vertex triples `(prev, cur, next)`.
    for i in 0..n {
        let p0 = olp[(i + n - 1) % n];
        let p1 = olp[i];
        let p2 = olp[(i + 1) % n];
        let c = P2::new((p0.x + p1.x + p2.x) / 3.0, (p0.y + p1.y + p2.y) / 3.0);
        if cam_core::region::point_in_polygon(c, olp) == cam_core::region::InOut::Inside
            && reg_strictly_contains_f64(cand, c)
        {
            return Some(c);
        }
    }
    None
}

/// R34-P0-03: Exact unquantized `f64` proof that `cand ⊆ reg` (ZERO Clipper2 micron quantization!).
/// Sufficient and mathematically sound:
///   1. Every vertex and edge sub-segment midpoint of `cand` lies in `reg`.
///   2. No vertex or edge sub-segment midpoint of `reg` lies strictly inside `int(cand)`
///      (`∂reg ∩ int(cand) = ∅`, so membership in `int(reg)` is constant on every component of `int(cand)`).
///   3. Every outer loop of `cand` has a certified strictly interior point lying strictly in `int(reg)`
///      (rejects a `cand` that coincides with a hole of `reg`!).
/// R39-P1-01: Single shared exact finite-segment distance (`l2 > 0.0` so short moves are 100%
/// direction-invariant; only an exactly zero-length segment takes the point fallback).
pub(crate) fn pt_seg_dist_f64(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - (a[0] + dx * t)).hypot(p[1] - (a[1] + dy * t))
}

/// Exact symbolic one-sided neighborhood test at a non-vertex point `m` on an oriented segment with
/// unit direction `dir` and target side unit normal `n_target`: returns `true` iff `reg` covers the
/// open half-ball on the `n_target` side of `m` (either `m ∈ int(reg)` OR `m` lies strictly inside
/// an edge of `∂reg` collinear with `dir` whose inward normal agrees with `n_target`).
fn side_covered_by_region_f64_near(
    m: P2,
    dir: [f64; 2],
    n_target: [f64; 2],
    reg: &Region,
    near_edges: &[(P2, P2, bool)],
) -> bool {
    if reg.is_empty() {
        return false;
    }
    for &(p, q, valid_side) in near_edges {
        if !valid_side {
            continue;
        }
        if m.x < p.x.min(q.x) - 1e-8
            || m.x > p.x.max(q.x) + 1e-8
            || m.y < p.y.min(q.y) - 1e-8
            || m.y > p.y.max(q.y) + 1e-8
        {
            continue;
        }
        let ex = q.x - p.x;
        let ey = q.y - p.y;
        let el = ex.hypot(ey);
        if el <= 1e-12 {
            continue;
        }
        let ux = ex / el;
        let uy = ey / el;
        if (ux * dir[1] - uy * dir[0]).abs() > 1e-5 {
            continue;
        }
        let rx = m.x - p.x;
        let ry = m.y - p.y;
        let n_in_reg = [-uy, ux];
        let signed_in = rx * n_in_reg[0] + ry * n_in_reg[1];
        let proj = rx * ux + ry * uy;
        if signed_in >= -1e-13 && signed_in <= 1e-9 && proj >= -1e-13 && proj <= el + 1e-13 {
            if signed_in > 1e-13 && !crate::cmd::cam_stock::region_contains_closed(reg, m) {
                continue;
            }
            if n_in_reg[0] * n_target[0] + n_in_reg[1] * n_target[1] > 0.999 {
                return true;
            }
        }
    }
    reg_strictly_contains_f64(reg, m)
}

fn side_covered_by_region_f64(m: P2, dir: [f64; 2], n_target: [f64; 2], reg: &Region) -> bool {
    if reg.is_empty() {
        return false;
    }
    if reg_strictly_contains_f64(reg, m) {
        return true;
    }
    // R40-P0-01: Every normalized `Region` has CCW exterior loops and CW hole loops,
    // so the filled material side of EVERY directed boundary edge is ALREADY its left side `[-uy, ux]`.
    for lp in reg.loops() {
        let n = lp.len();
        if n < 3 {
            continue;
        }
        let sa = loop_signed_area(lp);
        if sa.abs() <= 1e-10 {
            continue;
        }
        for i in 0..n {
            let p = lp[i];
            let q = lp[(i + 1) % n];
            if m.x < p.x.min(q.x) - 1e-8
                || m.x > p.x.max(q.x) + 1e-8
                || m.y < p.y.min(q.y) - 1e-8
                || m.y > p.y.max(q.y) + 1e-8
            {
                continue;
            }
            let ex = q.x - p.x;
            let ey = q.y - p.y;
            let el = ex.hypot(ey);
            if el <= 1e-12 {
                continue;
            }
            let ux = ex / el;
            let uy = ey / el;
            // Must be collinear with `dir`
            if (ux * dir[1] - uy * dir[0]).abs() > 1e-5 {
                continue;
            }
            // R41-P1-02: Signed inward coordinate `signed_in = (m - p) · n_in_reg`:
            // Reject ANY positive separation (`signed_in < -1e-13`, e.g. an 8e-10 mm uncovered moat!),
            // allowing only floating-point collinearity noise (`>= -1e-13`) or strictly inward overlap!
            let rx = m.x - p.x;
            let ry = m.y - p.y;
            let n_in_reg = [-uy, ux];
            let signed_in = rx * n_in_reg[0] + ry * n_in_reg[1];
            let proj = rx * ux + ry * uy;
            if signed_in >= -1e-13 && signed_in <= 1e-9 && proj >= -1e-13 && proj <= el + 1e-13 {
                if signed_in > 1e-13 && !crate::cmd::cam_stock::region_contains_closed(reg, m) {
                    continue;
                }
                if n_in_reg[0] * n_target[0] + n_in_reg[1] * n_target[1] > 0.999 {
                    return true;
                }
            }
        }
    }
    false
}

/// R40-P0-01 & R40-P0-03: Exact unquantized, unsimplified topological coverage proof
/// `cand ⊆ ⋃ regs` directly against the original polygons (ZERO Clipper2 union, ZERO
/// `OFFSET_SIMPLIFY_MM`, ZERO micron enlargement!).
/// Proves `int(cand) \ (⋃ regs) = ∅` using normalized left-side material normals (`[-dy, dx]`):
///   1. Every sub-segment of `∂cand` (partitioned by `⋃ ∂regs[i]`) has its inward side covered by some `regs[i]`.
///   2. For each `i`, every sub-segment of `∂regs[i]` strictly inside `int(cand)` has its outward side
///      covered by some `regs[j]` (`j != i`).
///   3. Every outer loop of `cand` has a strictly interior witness lying in some `regs[i]`.
pub(crate) fn poly_covered_by_union_f64(cand: &Region, regs: &[Region]) -> bool {
    if cand.is_empty() || regs.is_empty() {
        return false;
    }
    let Some(cb) = cand.bounds() else {
        return false;
    };
    let mut active: Vec<&Region> = Vec::with_capacity(regs.len());
    for r in regs {
        if let Some(rb) = r.bounds()
            && rb.max.x >= cb.min.x - 1e-6
            && rb.min.x <= cb.max.x + 1e-6
            && rb.max.y >= cb.min.y - 1e-6
            && rb.min.y <= cb.max.y + 1e-6
        {
            // Fast path: single region directly covers `cand`.
            if rb.min.x <= cb.min.x + 1e-13
                && rb.max.x >= cb.max.x - 1e-13
                && rb.min.y <= cb.min.y + 1e-13
                && rb.max.y >= cb.max.y - 1e-13
                && poly_covered_by_region_f64(cand, r)
            {
                return true;
            }
            active.push(r);
        }
    }
    if active.is_empty() {
        return false;
    }
    if active.len() == 1 {
        return poly_covered_by_region_f64(cand, active[0]);
    }
    let mut ts: Vec<f64> = Vec::with_capacity(24);
    let mut has_outer = false;

    // 1. Every sub-segment of `∂cand` must have its inward (left) side covered by some active region.
    for clp in cand.loops() {
        let n = clp.len();
        if n < 3 {
            continue;
        }
        let sa = loop_signed_area(clp);
        if sa.abs() <= 1e-10 {
            continue;
        }
        if sa > 1e-10 {
            has_outer = true;
        }
        for i in 0..n {
            let cp = clp[i];
            let cq = clp[(i + 1) % n];
            let ex = cq.x - cp.x;
            let ey = cq.y - cp.y;
            let el = ex.hypot(ey);
            if el <= 1e-12 {
                continue;
            }
            let dir = [ex / el, ey / el];
            let n_in = [-dir[1], dir[0]];
            ts.clear();
            ts.push(0.0);
            ts.push(1.0);
            for &other in &active {
                for olp in other.loops() {
                    let m = olp.len();
                    if m < 2 {
                        continue;
                    }
                    for j in 0..m {
                        let rp = olp[j];
                        let rq = olp[(j + 1) % m];
                        collect_seg_seg_params_f64([cp.x, cp.y], [cq.x, cq.y], [rp.x, rp.y], [rq.x, rq.y], &mut ts);
                    }
                }
            }
            ts.sort_by(|x, y| x.total_cmp(y));
            ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12);
            for w in ts.windows(2) {
                if w[1] - w[0] <= 1e-12 {
                    continue;
                }
                let mid = cp.lerp(cq, 0.5 * (w[0] + w[1]));
                if !active.iter().any(|&r| side_covered_by_region_f64(mid, dir, n_in, r)) {
                    return false;
                }
            }
        }
    }
    if !has_outer {
        return false;
    }

    // 2. For every active region `src_r`, every sub-segment of `∂src_r` strictly inside `int(cand)`
    //    must have its outward (right) side covered by some other active region.
    for (si, &src_r) in active.iter().enumerate() {
        for slp in src_r.loops() {
            let n = slp.len();
            if n < 3 {
                continue;
            }
            let sa = loop_signed_area(slp);
            if sa.abs() <= 1e-10 {
                continue;
            }
            for i in 0..n {
                let sp = slp[i];
                let sq = slp[(i + 1) % n];
                if sp.x.max(sq.x) < cb.min.x - 1e-6
                    || sp.x.min(sq.x) > cb.max.x + 1e-6
                    || sp.y.max(sq.y) < cb.min.y - 1e-6
                    || sp.y.min(sq.y) > cb.max.y + 1e-6
                {
                    continue;
                }
                let ex = sq.x - sp.x;
                let ey = sq.y - sp.y;
                let el = ex.hypot(ey);
                if el <= 1e-12 {
                    continue;
                }
                let dir = [ex / el, ey / el];
                let n_out = [dir[1], -dir[0]];
                ts.clear();
                ts.push(0.0);
                ts.push(1.0);
                for clp in cand.loops() {
                    let m = clp.len();
                    if m < 2 {
                        continue;
                    }
                    for j in 0..m {
                        let rp = clp[j];
                        let rq = clp[(j + 1) % m];
                        collect_seg_seg_params_f64([sp.x, sp.y], [sq.x, sq.y], [rp.x, rp.y], [rq.x, rq.y], &mut ts);
                    }
                }
                for (oi, &other_r) in active.iter().enumerate() {
                    if oi == si {
                        continue;
                    }
                    for rlp in other_r.loops() {
                        let m = rlp.len();
                        if m < 2 {
                            continue;
                        }
                        for j in 0..m {
                            let rp = rlp[j];
                            let rq = rlp[(j + 1) % m];
                            collect_seg_seg_params_f64([sp.x, sp.y], [sq.x, sq.y], [rp.x, rp.y], [rq.x, rq.y], &mut ts);
                        }
                    }
                }
                ts.sort_by(|x, y| x.total_cmp(y));
                ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12);
                for w in ts.windows(2) {
                    if w[1] - w[0] <= 1e-12 {
                        continue;
                    }
                    let mid = sp.lerp(sq, 0.5 * (w[0] + w[1]));
                    if reg_strictly_contains_f64(cand, mid)
                        && !active
                            .iter()
                            .enumerate()
                            .any(|(oi, &other_r)| oi != si && side_covered_by_region_f64(mid, dir, n_out, other_r))
                    {
                        return false;
                    }
                }
            }
        }
    }

    // 3. Every outer loop of `cand` must have a strictly interior witness in some active region.
    for clp in cand.loops() {
        if clp.len() < 3 || loop_signed_area(clp) <= 1e-10 {
            continue;
        }
        let Some(wp) = find_strict_interior_pt_f64(cand, clp) else {
            return false;
        };
        if !active.iter().any(|&r| crate::cmd::cam_stock::region_contains_closed(r, wp)) {
            return false;
        }
    }
    true
}

/// Exact unquantized, unsimplified topological coverage proof `cand ⊆ a ∪ b`
/// (wrapper around `poly_covered_by_union_f64` with normalized hole orientation).
pub(crate) fn poly_covered_by_pair_f64(cand: &Region, a: &Region, b: &Region) -> bool {
    if cand.is_empty() || (a.is_empty() && b.is_empty()) {
        return false;
    }
    if a.is_empty() {
        return poly_covered_by_region_f64(cand, b);
    }
    if b.is_empty() {
        return poly_covered_by_region_f64(cand, a);
    }
    poly_covered_by_union_f64(cand, &[a.clone(), b.clone()])
}

/// R41-P0-02: Exact unquantized 2D Sutherland-Hodgman clip of a convex polygon to `[x0, x1] × [y0, y1]`.
fn clip_poly_box_2d_f64(poly: &[P2], x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<P2> {
    let clip_hp = |pts: &[P2], eval: &dyn Fn(P2) -> f64| -> Vec<P2> {
        let n = pts.len();
        if n == 0 {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(n + 2);
        for i in 0..n {
            let a = pts[i];
            let b = pts[(i + 1) % n];
            let fa = eval(a);
            let fb = eval(b);
            let ina = fa >= -1e-12;
            let inb = fb >= -1e-12;
            if ina && inb {
                out.push(b);
            } else if ina && !inb {
                let d = fa - fb;
                if d.abs() > 1e-18 {
                    out.push(a.lerp(b, (fa / d).clamp(0.0, 1.0)));
                }
            } else if !ina && inb {
                let d = fa - fb;
                if d.abs() > 1e-18 {
                    out.push(a.lerp(b, (fa / d).clamp(0.0, 1.0)));
                }
                out.push(b);
            }
        }
        out
    };
    let p1 = clip_hp(poly, &|p| p.x - x0);
    let p2 = clip_hp(&p1, &|p| x1 - p.x);
    let p3 = clip_hp(&p2, &|p| p.y - y0);
    let p4 = clip_hp(&p3, &|p| y1 - p.y);
    // Dedup tiny consecutive vertices (`<= 1e-11`)
    let mut clean: Vec<P2> = Vec::with_capacity(p4.len());
    for pt in p4 {
        if clean.last().is_none_or(|prev| (prev.x - pt.x).hypot(prev.y - pt.y) > 1e-11) {
            clean.push(pt);
        }
    }
    if clean.len() > 1 && (clean[0].x - clean[clean.len() - 1].x).hypot(clean[0].y - clean[clean.len() - 1].y) <= 1e-11 {
        clean.pop();
    }
    clean
}

/// R41-P0-02: Exact unquantized circumscribed Minkowski sum `poly ⊕ B_2(r + quant_pad)` of a CCW
/// convex polygon in pure `f64` (ZERO Clipper2 input collapse even for sub-nanometer strips!).
/// Uses `max_arc_step` radians per corner arc (`PI / 16` for tight coverage tests, `PI / 8` for emission).
fn convex_poly_inflate_f64(poly: &[P2], r: f64, quant_pad: f64, max_arc_step: f64) -> Region {
    let n = poly.len();
    if n == 0 {
        return Region::empty();
    }
    if n == 1 {
        return capsule_region_poly_raw([poly[0].x, poly[0].y], [poly[0].x, poly[0].y], r, 16, false, quant_pad);
    }
    if n == 2 {
        return capsule_region_poly_raw([poly[0].x, poly[0].y], [poly[1].x, poly[1].y], r, 16, false, quant_pad);
    }
    let mut normals: Vec<[f64; 2]> = Vec::with_capacity(n);
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let ex = b.x - a.x;
        let ey = b.y - a.y;
        let el = ex.hypot(ey);
        if el <= 1e-12 {
            return capsule_region_poly_raw([poly[0].x, poly[0].y], [poly[n - 1].x, poly[n - 1].y], r, 16, false, quant_pad);
        }
        // CCW polygon: outward unit normal is on the RIGHT `[ey / el, -ex / el]`.
        normals.push([ey / el, -ex / el]);
    }
    let mut out: Vec<P2> = Vec::with_capacity(n * 4);
    for i in 0..n {
        let v = poly[i];
        let n_prev = normals[(i + n - 1) % n];
        let n_cur = normals[i];
        let ang0 = n_prev[1].atan2(n_prev[0]);
        let ang1 = n_cur[1].atan2(n_cur[0]);
        let mut da = ang1 - ang0;
        while da < -1e-12 {
            da += std::f64::consts::TAU;
        }
        if da <= 1e-9 || da >= std::f64::consts::TAU - 1e-9 {
            let rad = r + quant_pad;
            out.push(P2::new(v.x + rad * n_cur[0], v.y + rad * n_cur[1]));
        } else {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let steps = ((da / max_arc_step).ceil() as usize).max(1);
            let step = da / (steps as f64);
            let r_eff = (r + quant_pad) / (0.5 * step).cos();
            for k in 0..=steps {
                let ang = ang0 + step * (k as f64);
                let (s, c) = ang.sin_cos();
                out.push(P2::new(v.x + r_eff * c, v.y + r_eff * s));
            }
        }
    }
    Region::new(vec![out])
}

/// R41-P0-02 & R42-P2-02: Certify that the COMPLETE projected swept quadrilateral `conv(a0, b0, b1, a1)`
/// (clipped to `[win_x0, win_x1] × [win_y0, win_y1]` and inflated by `half_req + CLIPPER_QUANT_EPS`)
/// is covered inside cell `[rx0, rx1] × [ry0, ry1]` by `emitted`, or emit its full conservative
/// inflated polygon into `emitted` and `cut_polys`!
/// Returns `0` if covered/empty, `1` if a non-degenerate 2D swept quad was emitted, or `2` if a
/// degenerate segment fallback was emitted.
#[allow(clippy::too_many_arguments)]
fn recover_swept_edge_quad_in_cell_f64(
    a0: P2,
    b0: P2,
    dy_sweep: f64,
    win_x0: f64,
    win_y0: f64,
    win_x1: f64,
    win_y1: f64,
    half_req: f64,
    pad_emit: f64,
    rx0: f64,
    ry0: f64,
    rx1: f64,
    ry1: f64,
    emitted: &mut Vec<Region>,
    cut_polys: &mut Vec<Region>,
) -> u8 {
    let a1 = P2::new(a0.x, a0.y + dy_sweep);
    let b1 = P2::new(b0.x, b0.y + dy_sweep);
    let dx = (b0.x - a0.x).abs();
    let dy_abs = dy_sweep.abs();
    // Degenerate swept quad (vertical edge or zero Z-sweep): exact swept set is a single segment!
    if dx <= 1e-9 || dy_abs <= 1e-9 {
        let (u, v) = if dx <= 1e-9 {
            let xm = 0.5 * (a0.x + b0.x);
            let ymin = a0.y.min(b0.y).min(a1.y).min(b1.y);
            let ymax = a0.y.max(b0.y).max(a1.y).max(b1.y);
            (P2::new(xm, ymin), P2::new(xm, ymax))
        } else {
            (a0, b0)
        };
        if let Some((ta, tb)) = clip_seg_to_box_f64(u, v, win_x0, win_y0, win_x1, win_y1) {
            let pa = u.lerp(v, ta);
            let pb = u.lerp(v, tb);
            if !inflated_seg_covered_in_cell_f64(pa, pb, half_req, rx0, ry0, rx1, ry1, emitted) {
                let seg_cap = capsule_region_poly([pa.x, pa.y], [pb.x, pb.y], pad_emit, 8, false);
                if !seg_cap.is_empty() {
                    emitted.push(seg_cap.clone());
                    cut_polys.push(seg_cap);
                    return 2;
                }
            }
        }
        return 0;
    }
    let mut quad = [a0, b0, b1, a1];
    if loop_signed_area(&quad) < 0.0 {
        quad.reverse();
    }
    let q_clip = clip_poly_box_2d_f64(&quad, win_x0, win_y0, win_x1, win_y1);
    if q_clip.is_empty() {
        return 0;
    }
    if q_clip.len() < 3 {
        let pa = q_clip[0];
        let pb = q_clip[q_clip.len() - 1];
        if !inflated_seg_covered_in_cell_f64(pa, pb, half_req, rx0, ry0, rx1, ry1, emitted) {
            let seg_cap = capsule_region_poly([pa.x, pa.y], [pb.x, pb.y], pad_emit, 8, false);
            if !seg_cap.is_empty() {
                emitted.push(seg_cap.clone());
                cut_polys.push(seg_cap);
                return 2;
            }
        }
        return 0;
    }
    // Check if `q_clip` can even reach cell `[rx0, rx1] × [ry0, ry1]` after full inflation.
    let max_pad = half_req + CLIPPER_INFLATE_QUANT_EPS + 1e-6;
    let (mut qx0, mut qy0, mut qx1, mut qy1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for &pt in &q_clip {
        qx0 = qx0.min(pt.x);
        qy0 = qy0.min(pt.y);
        qx1 = qx1.max(pt.x);
        qy1 = qy1.max(pt.y);
    }
    if qx1 < rx0 - max_pad || qx0 > rx1 + max_pad || qy1 < ry0 - max_pad || qy0 > ry1 + max_pad {
        return 0;
    }
    let q_reg = Region::new(vec![q_clip.clone()]);
    let q_hits_cell = crate::cmd::cam_stock::region_overlaps_box_interior(&q_reg, rx0, ry0, rx1, ry1);
    if !q_hits_cell {
        let mut d_cell = f64::INFINITY;
        let qn = q_clip.len();
        for i in 0..qn {
            let u = q_clip[i];
            let v = q_clip[(i + 1) % qn];
            d_cell = d_cell
                .min(pt_box_dist([u.x, u.y], rx0, ry0, rx1, ry1))
                .min(seg_seg_dist_f64([u.x, u.y], [v.x, v.y], [rx0, ry0], [rx1, ry0]))
                .min(seg_seg_dist_f64([u.x, u.y], [v.x, v.y], [rx1, ry0], [rx1, ry1]))
                .min(seg_seg_dist_f64([u.x, u.y], [v.x, v.y], [rx1, ry1], [rx0, ry1]))
                .min(seg_seg_dist_f64([u.x, u.y], [v.x, v.y], [rx0, ry1], [rx0, ry0]));
        }
        if d_cell > max_pad {
            return 0;
        }
    }
    // Fast path (exact Euclidean interior-ball theorem for convex `q_clip` inside a single `r ∈ emitted`):
    let req_r = half_req + CLIPPER_QUANT_EPS + 1e-9;
    if !emitted.is_empty() {
        let ex0 = qx0 - req_r;
        let ex1 = qx1 + req_r;
        let ey0 = qy0 - req_r;
        let ey1 = qy1 + req_r;
        for r in emitted.iter() {
            let Some(rb) = r.bounds() else { continue };
            if rb.min.x > ex0 + 1e-9 || rb.max.x < ex1 - 1e-9 || rb.min.y > ey0 + 1e-9 || rb.max.y < ey1 - 1e-9 {
                continue;
            }
            if !q_clip.iter().all(|&pt| reg_strictly_contains_f64(r, pt)) {
                continue;
            }
            let mut clear = true;
            'qchk: for lp in r.loops() {
                let m = lp.len();
                if m < 2 {
                    continue;
                }
                for j in 0..m {
                    let rp = lp[j];
                    if crate::cmd::cam_stock::region_contains_closed(&q_reg, rp) {
                        clear = false;
                        break 'qchk;
                    }
                    let rq = lp[(j + 1) % m];
                    if rp.x.max(rq.x) < ex0 || rp.x.min(rq.x) > ex1 || rp.y.max(rq.y) < ey0 || rp.y.min(rq.y) > ey1 {
                        continue;
                    }
                    let qn = q_clip.len();
                    for qi in 0..qn {
                        let qu = q_clip[qi];
                        let qv = q_clip[(qi + 1) % qn];
                        if seg_seg_dist_f64([qu.x, qu.y], [qv.x, qv.y], [rp.x, rp.y], [rq.x, rq.y]) < req_r {
                            clear = false;
                            break 'qchk;
                        }
                    }
                }
            }
            if clear {
                return 0;
            }
        }
    }
    // General exact check: certify `convex_poly_inflate_f64(q_clip, half_req) ∩ cell_rect ⊆ ⋃ emitted`.
    let req_poly = convex_poly_inflate_f64(&q_clip, half_req, CLIPPER_QUANT_EPS, std::f64::consts::PI / 16.0);
    if !req_poly.is_empty() && !emitted.is_empty() {
        let cell_rect = rect_region_poly(rx0, ry0, rx1, ry1);
        if let Ok(req_in_cell) = req_poly.intersection_unsimplified(&cell_rect)
            && !req_in_cell.is_empty()
            && req_in_cell.area().abs() > 1e-10
            && poly_covered_by_union_f64(&req_in_cell, emitted)
        {
            return 0;
        }
    }
    let emit_poly = convex_poly_inflate_f64(&q_clip, pad_emit, CLIPPER_QUANT_EPS, std::f64::consts::PI / 8.0);
    if !emit_poly.is_empty() {
        emitted.push(emit_poly.clone());
        cut_polys.push(emit_poly);
        return 1;
    }
    0
}

/// R40-P0-02 & R40-P1-01: Certify that the FULL required structural exclusion envelope
/// `inflate(seg(pa, pb), half_req + CLIPPER_QUANT_EPS) ∩ [rx0, rx1] × [ry0, ry1]` is covered
/// by `emitted` before suppressing recovery! Fail-closed: returns `false` on any ambiguity.
fn inflated_seg_covered_in_cell_f64(
    pa: P2,
    pb: P2,
    half_req: f64,
    rx0: f64,
    ry0: f64,
    rx1: f64,
    ry1: f64,
    emitted: &[Region],
) -> bool {
    let seg_to_cell_dist = || -> f64 {
        if clip_seg_to_box_f64(pa, pb, rx0, ry0, rx1, ry1).is_some() {
            return 0.0;
        }
        pt_box_dist([pa.x, pa.y], rx0, ry0, rx1, ry1)
            .min(pt_box_dist([pb.x, pb.y], rx0, ry0, rx1, ry1))
            .min(seg_seg_dist_f64([pa.x, pa.y], [pb.x, pb.y], [rx0, ry0], [rx1, ry0]))
            .min(seg_seg_dist_f64([pa.x, pa.y], [pb.x, pb.y], [rx1, ry0], [rx1, ry1]))
            .min(seg_seg_dist_f64([pa.x, pa.y], [pb.x, pb.y], [rx1, ry1], [rx0, ry1]))
            .min(seg_seg_dist_f64([pa.x, pa.y], [pb.x, pb.y], [rx0, ry1], [rx0, ry0]))
    };
    let max_pad = half_req + CLIPPER_INFLATE_QUANT_EPS + 1e-6;
    // Fast path 1: segment cannot even reach cell `[rx0, rx1] × [ry0, ry1]` after full inflation.
    if pa.x.max(pb.x) < rx0 - max_pad
        || pa.x.min(pb.x) > rx1 + max_pad
        || pa.y.max(pb.y) < ry0 - max_pad
        || pa.y.min(pb.y) > ry1 + max_pad
        || seg_to_cell_dist() > max_pad
    {
        return true;
    }
    if emitted.is_empty() {
        return false;
    }
    // Fast path 2 (exact Euclidean theorem): if `pa ∈ int(r)` and `dist(seg(pa, pb), ∂r) >= req_r`,
    // then EVERY point within distance `req_r` of `seg(pa, pb)` lies strictly inside `r` — zero
    // Clipper2 polygon allocation or Boolean overhead on non-collapsed edges!
    let req_r = half_req + CLIPPER_QUANT_EPS + 1e-9;
    let sx0 = pa.x.min(pb.x) - req_r;
    let sx1 = pa.x.max(pb.x) + req_r;
    let sy0 = pa.y.min(pb.y) - req_r;
    let sy1 = pa.y.max(pb.y) + req_r;
    for r in emitted {
        let Some(rb) = r.bounds() else { continue };
        if rb.min.x > sx0 + 1e-9 || rb.max.x < sx1 - 1e-9 || rb.min.y > sy0 + 1e-9 || rb.max.y < sy1 - 1e-9 {
            continue;
        }
        if !reg_strictly_contains_f64(r, pa) {
            continue;
        }
        let mut all_clear = true;
        'edge_chk: for lp in r.loops() {
            let m = lp.len();
            if m < 2 {
                continue;
            }
            for j in 0..m {
                let rp = lp[j];
                let rq = lp[(j + 1) % m];
                if rp.x.max(rq.x) < sx0 || rp.x.min(rq.x) > sx1 || rp.y.max(rq.y) < sy0 || rp.y.min(rq.y) > sy1 {
                    continue;
                }
                if seg_seg_dist_f64([pa.x, pa.y], [pb.x, pb.y], [rp.x, rp.y], [rq.x, rq.y]) < req_r {
                    all_clear = false;
                    break 'edge_chk;
                }
            }
        }
        if all_clear {
            return true;
        }
    }
    // General exact fallback: certify `req_cap ∩ cell_rect ⊆ ⋃ emitted` in unquantized f64.
    let req_cap = capsule_region_poly_raw([pa.x, pa.y], [pb.x, pb.y], half_req, 16, false, CLIPPER_QUANT_EPS);
    if req_cap.is_empty() {
        return false;
    }
    let cell_rect = rect_region_poly(rx0, ry0, rx1, ry1);
    let Ok(req_in_cell) = req_cap.intersection_unsimplified(&cell_rect) else {
        return false;
    };
    if req_in_cell.is_empty() || req_in_cell.area().abs() <= 1e-10 {
        return seg_to_cell_dist() > max_pad;
    }
    poly_covered_by_union_f64(&req_in_cell, emitted)
}

/// R40-P0-02: Certify that the FULL inflated recovery rectangle
/// `[x0 - pad, x1 + pad] × [y0 - pad, y1 + pad] ∩ [rx0, rx1] × [ry0, ry1]` is covered by `emitted`.
fn inflated_rect_covered_in_cell_f64(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    pad: f64,
    rx0: f64,
    ry0: f64,
    rx1: f64,
    ry1: f64,
    emitted: &[Region],
) -> bool {
    let bx0 = (x0 - pad).max(rx0);
    let by0 = (y0 - pad).max(ry0);
    let bx1 = (x1 + pad).min(rx1);
    let by1 = (y1 + pad).min(ry1);
    if bx1 <= bx0 + 1e-9 || by1 <= by0 + 1e-9 {
        return true;
    }
    if emitted.is_empty() {
        return false;
    }
    let rec = rect_region_poly(bx0, by0, bx1, by1);
    poly_covered_by_union_f64(&rec, emitted)
}

/// R39-P0-02: Exact unquantized f64 half-plane split of a single simple loop when the split line
/// `x = coord` (or `y = coord`) crosses `∂lp` at most twice (guaranteeing both halves are simple
/// polygons with ZERO micron rounding loss on diagonal edges!).
pub(crate) fn split_single_loop_halfplane_f64(reg: &Region, split_x: bool, coord: f64) -> Option<(Region, Region)> {
    if reg.loops().len() != 1 {
        return None;
    }
    let lp = &reg.loops()[0];
    let n = lp.len();
    if n < 3 || loop_signed_area(lp) <= 1e-10 {
        return None;
    }
    let val = |p: P2| if split_x { p.x - coord } else { p.y - coord };
    // Count cyclic contiguous runs strictly on the `+` side (`val > 1e-12`) and strictly on the
    // `-` side (`val < -1e-12`). Requiring `pos_runs == 1 && neg_runs == 1` mathematically
    // guarantees BOTH half-planes are single simple polygons with ZERO bridges (even when a
    // C-shaped collar has an inner spine edge lying directly ON the split line!).
    let mut pos_runs = 0usize;
    let mut neg_runs = 0usize;
    for i in 0..n {
        let cur = val(lp[i]);
        let prev = val(lp[(i + n - 1) % n]);
        if cur > 1e-12 && prev <= 1e-12 {
            pos_runs += 1;
        }
        if cur < -1e-12 && prev >= -1e-12 {
            neg_runs += 1;
        }
    }
    if pos_runs != 1 || neg_runs != 1 {
        return None;
    }
    let clip_side = |keep_le: bool| -> Vec<P2> {
        let mut out = Vec::with_capacity(n + 2);
        let inside = |p: P2| -> f64 {
            let v = val(p);
            if keep_le { -v } else { v }
        };
        for i in 0..n {
            let a = lp[i];
            let b = lp[(i + 1) % n];
            let da = inside(a);
            let db = inside(b);
            let a_in = da >= -1e-12;
            let b_in = db >= -1e-12;
            if a_in {
                out.push(a);
                if !b_in {
                    let denom = da - db;
                    if denom.abs() > 1e-18 {
                        let t = (da / denom).clamp(0.0, 1.0);
                        out.push(a.lerp(b, t));
                    }
                }
            } else if b_in {
                let denom = da - db;
                if denom.abs() > 1e-18 {
                    let t = (da / denom).clamp(0.0, 1.0);
                    out.push(a.lerp(b, t));
                }
            }
        }
        // Remove near-duplicate consecutive vertices
        let mut clean: Vec<P2> = Vec::with_capacity(out.len());
        for pt in out {
            if clean.last().is_none_or(|prev| (prev.x - pt.x).hypot(prev.y - pt.y) > 1e-12) {
                clean.push(pt);
            }
        }
        if clean.len() >= 2 && (clean[0].x - clean[clean.len() - 1].x).hypot(clean[0].y - clean[clean.len() - 1].y) <= 1e-12 {
            clean.pop();
        }
        // Prune 180-degree collinear hairpin spikes (e.g. when splitting a non-convex L-shape
        // along a line collinear with one of its edges!) and duplicate consecutive vertices.
        loop {
            let mut changed = false;
            let m = clean.len();
            if m < 3 {
                break;
            }
            let mut i = 0;
            while i < clean.len() && clean.len() >= 3 {
                let len = clean.len();
                let prev = clean[(i + len - 1) % len];
                let cur = clean[i];
                let next = clean[(i + 1) % len];
                let ax = cur.x - prev.x;
                let ay = cur.y - prev.y;
                let bx = next.x - cur.x;
                let by = next.y - cur.y;
                let la = ax.hypot(ay);
                let lb = bx.hypot(by);
                if la <= 1e-12 || lb <= 1e-12 {
                    clean.remove(i);
                    changed = true;
                    continue;
                }
                let cross = (ax * by - ay * bx).abs();
                let dot = ax * bx + ay * by;
                // Remove 180-degree hairpin spike (`dot < 0`) or redundant collinear vertex
                if cross <= 1e-11 * la * lb && dot <= 0.0 {
                    clean.remove(i);
                    changed = true;
                    continue;
                }
                i += 1;
            }
            if !changed {
                break;
            }
        }
        clean
    };
    let la = clip_side(true);
    let lb = clip_side(false);
    if la.len() < 3 || lb.len() < 3 {
        return None;
    }
    let ra = Region::new(vec![la]);
    let rb = Region::new(vec![lb]);
    if ra.area().abs() <= 1e-10 || rb.area().abs() <= 1e-10 {
        return None;
    }
    Some((ra, rb))
}

/// R39-P1-02: Exact unquantized 3D depth extrema & 3 strictly-interior parity witness rays of
/// `triangle(a, b, c) ∩ cell_box ∩ sh_reg`, interpolating raw UNCLAMPED vertex depths before
/// clamping to `[0.0, stock]` and restricting strictly to the ACTUAL surviving polygon `sh_reg`
/// (including L-shapes, non-convex polygons, and holes — NEVER just `sh_bb`!).
/// R39-P1-02 & R40-P1-02: Compute the EXACT connected components of `triangle ∩ cell_box ∩ sh_reg`
/// in pure unquantized `f64` (preserving disconnected depth intervals across e.g. U-shaped `sh_reg`!),
/// R42-P0-02: Exact 2D filled-triangle intersection in the vertical `(s, depth)` plane of a
/// vertical triangle `(a, b, c)` (`|det_xy| <= 1e-12`) against `(clip_box ∩ reg) × [za, zb]`.
/// Keeps disconnected inside-`reg` runs independent (preventing U-shape depth-range merging)
/// and clips the FILLED `(s, depth)` triangle against each `[s0, s1] × [za, zb]` box so diagonal-
/// split vertical walls whose interior crosses `(za, zb)` are NEVER missed!
fn vertical_tri_clip_region_slab_f64(
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
    clip_box: [f64; 4],
    reg: &Region,
    za: f64,
    zb: f64,
    stock: f64,
) -> Vec<([f64; 4], f64, f64, [P2; 2])> {
    let za_c = za.max(0.0);
    let zb_c = zb.min(stock);
    if zb_c <= za_c + 1e-9 || reg.is_empty() {
        return Vec::new();
    }
    let pa = P2::new(a[0], a[1]);
    let pb = P2::new(b[0], b[1]);
    let pc = P2::new(c[0], c[1]);
    let pairs = [(pa, pb), (pb, pc), (pc, pa)];
    let mut best_len = 0.0_f64;
    let mut p_orig = pa;
    let mut p_end = pb;
    for (u, v) in pairs {
        let l = (v.x - u.x).hypot(v.y - u.y);
        if l > best_len {
            best_len = l;
            p_orig = u;
            p_end = v;
        }
    }
    if best_len <= 1e-12 {
        return Vec::new();
    }
    let dir_x = (p_end.x - p_orig.x) / best_len;
    let dir_y = (p_end.y - p_orig.y) / best_len;
    let proj_s = |p: P2| (p.x - p_orig.x) * dir_x + (p.y - p_orig.y) * dir_y;
    let sa = proj_s(pa);
    let sb = proj_s(pb);
    let sc = proj_s(pc);
    let mut tri_sd = [P2::new(sa, -a[2]), P2::new(sb, -b[2]), P2::new(sc, -c[2])];
    let area_sd = loop_signed_area(&tri_sd);
    if area_sd.abs() <= 1e-12 {
        return Vec::new();
    }
    if area_sd < 0.0 {
        tri_sd.reverse();
    }
    let s_min = sa.min(sb).min(sc);
    let s_max = sa.max(sb).max(sc);
    let s_span = s_max - s_min;
    if s_span <= 1e-12 {
        return Vec::new();
    }
    let q_lo = P2::new(p_orig.x + dir_x * s_min, p_orig.y + dir_y * s_min);
    let q_hi = P2::new(p_orig.x + dir_x * s_max, p_orig.y + dir_y * s_max);
    let Some((ta, tb)) = clip_seg_to_box_f64(q_lo, q_hi, clip_box[0], clip_box[1], clip_box[2], clip_box[3]) else {
        return Vec::new();
    };
    let ca = q_lo.lerp(q_hi, ta);
    let cb = q_lo.lerp(q_hi, tb);
    let sa_c = s_min + s_span * ta;
    let sb_c = s_min + s_span * tb;
    let mut v_ts: Vec<f64> = Vec::with_capacity(16);
    v_ts.push(0.0);
    v_ts.push(1.0);
    for lp in reg.loops() {
        let m = lp.len();
        if m < 2 {
            continue;
        }
        for j in 0..m {
            let rp = lp[j];
            let rq = lp[(j + 1) % m];
            collect_seg_seg_params_f64([ca.x, ca.y], [cb.x, cb.y], [rp.x, rp.y], [rq.x, rq.y], &mut v_ts);
        }
    }
    v_ts.sort_by(|x, y| x.total_cmp(y));
    v_ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12);
    let mut runs: Vec<(f64, f64)> = Vec::new();
    let mut cur_run: Option<(f64, f64)> = None;
    for w in v_ts.windows(2) {
        if w[1] - w[0] <= 1e-12 {
            continue;
        }
        let mid = ca.lerp(cb, 0.5 * (w[0] + w[1]));
        if crate::cmd::cam_stock::region_contains_closed(reg, mid) {
            match cur_run {
                Some((_, ref mut end_t)) => *end_t = w[1],
                None => cur_run = Some((w[0], w[1])),
            }
        } else if let Some(r) = cur_run.take() {
            runs.push(r);
        }
    }
    if let Some(r) = cur_run.take() {
        runs.push(r);
    }
    let mut out = Vec::new();
    for (t0, t1) in runs {
        let s0 = (sa_c + (sb_c - sa_c) * t0).min(sa_c + (sb_c - sa_c) * t1);
        let s1 = (sa_c + (sb_c - sa_c) * t0).max(sa_c + (sb_c - sa_c) * t1);
        if s1 - s0 <= 1e-12 {
            continue;
        }
        let clipped_sd = clip_poly_box_2d_f64(&tri_sd, s0, za_c, s1, zb_c);
        if clipped_sd.len() < 3 || loop_signed_area(&clipped_sd).abs() <= 1e-12 {
            continue;
        }
        let (mut cs_lo, mut cs_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut cd_lo, mut cd_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for pt in &clipped_sd {
            cs_lo = cs_lo.min(pt.x);
            cs_hi = cs_hi.max(pt.x);
            cd_lo = cd_lo.min(pt.y);
            cd_hi = cd_hi.max(pt.y);
        }
        let loc_d_lo = cd_lo.clamp(0.0, stock);
        let loc_d_hi = cd_hi.clamp(0.0, stock);
        if loc_d_hi > za + 1e-6 && loc_d_lo < zb - 1e-6 {
            let p_lo = P2::new(p_orig.x + dir_x * cs_lo, p_orig.y + dir_y * cs_lo);
            let p_hi = P2::new(p_orig.x + dir_x * cs_hi, p_orig.y + dir_y * cs_hi);
            let bb = [
                p_lo.x.min(p_hi.x),
                p_lo.y.min(p_hi.y),
                p_lo.x.max(p_hi.x),
                p_lo.y.max(p_hi.y),
            ];
            out.push((bb, loc_d_lo, loc_d_hi, [p_lo, p_hi]));
        }
    }
    out
}

/// returning independent `(comp_reg, rays3, local_bb, loc_d_lo, loc_d_hi)` per connected component,
/// or `Err(())` if ANY sub-component suffered vertex-weld / loop-trace / hole-nesting loss!
fn tri_clip_region_3d_f64(
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
    cell_box: [f64; 4],
    sh_reg: &Region,
    stock: f64,
) -> std::result::Result<Vec<(Region, [[f64; 2]; 3], [f64; 4], f64, f64)>, ()> {
    let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if det.abs() <= 1e-18 {
        return Ok(Vec::new());
    }
    let (da_raw, db_raw, dc_raw) = (-a[2], -b[2], -c[2]);
    let eval_depth_raw = |px: f64, py: f64| -> f64 {
        let u = ((px - a[0]) * (c[1] - a[1]) - (py - a[1]) * (c[0] - a[0])) / det;
        let v = ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) / det;
        let w = 1.0 - u - v;
        w * da_raw + u * db_raw + v * dc_raw
    };
    let mut tri3 = [[a[0], a[1], da_raw], [b[0], b[1], db_raw], [c[0], c[1], dc_raw]];
    if det < 0.0 {
        tri3.swap(1, 2);
    }
    let clipped_cell = clip_poly_box_3d_f64(&tri3, cell_box[0], cell_box[1], cell_box[2], cell_box[3]);
    if clipped_cell.len() < 3 {
        return Ok(Vec::new());
    }
    // Discard pure IEEE-754 trigonometric boundary-graze strips (e.g. `cos(90°) ~ 6e-17` pushing a
    // rotated box face `~1e-15 mm` into an adjacent exterior cell) so they never produce open edges.
    {
        let mut cc_area2 = 0.0_f64;
        let mut cc_perim = 0.0_f64;
        let cn0 = clipped_cell.len();
        for i in 0..cn0 {
            let p0 = clipped_cell[i];
            let p1 = clipped_cell[(i + 1) % cn0];
            cc_area2 += p0[0] * p1[1] - p1[0] * p0[1];
            cc_perim += (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
        }
        if cc_perim <= 1e-12 || (0.5 * cc_area2.abs()) <= 1e-13 * cc_perim {
            return Ok(Vec::new());
        }
    }
    let in_cc_strict = |px: f64, py: f64| -> bool {
        let cn = clipped_cell.len();
        for i in 0..cn {
            let p0 = clipped_cell[i];
            let p1 = clipped_cell[(i + 1) % cn];
            let len = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
            if len <= 1e-12 {
                continue;
            }
            let cr = (p1[0] - p0[0]) * (py - p0[1]) - (p1[1] - p0[1]) * (px - p0[0]);
            if cr <= 1e-11 * len {
                return false;
            }
        }
        true
    };

    // 1. Collect exact directed boundary edges of `clipped_cell ∩ sh_reg` (material on LEFT):
    //    (a) sub-segments of `∂clipped_cell` whose inward (left) side is covered by `sh_reg`
    //    (b) sub-segments of `∂sh_reg` lying strictly inside `int(clipped_cell)`
    let mut dir_edges: Vec<(P2, P2)> = Vec::with_capacity(32);
    let mut ts: Vec<f64> = Vec::with_capacity(16);
    let mut had_loss = false;
    let dist_to_reg_boundary = |p: P2| -> f64 {
        let mut best = f64::INFINITY;
        for lp in sh_reg.loops() {
            let m = lp.len();
            if m < 2 {
                continue;
            }
            for j in 0..m {
                let rp = lp[j];
                let rq = lp[(j + 1) % m];
                best = best.min(seg_seg_dist_f64([p.x, p.y], [p.x, p.y], [rp.x, rp.y], [rq.x, rq.y]));
            }
        }
        best
    };
    let in_cc_ultra = |px: f64, py: f64| -> bool {
        let cn = clipped_cell.len();
        for i in 0..cn {
            let p0 = clipped_cell[i];
            let p1 = clipped_cell[(i + 1) % cn];
            let len = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
            if len <= 1e-12 {
                continue;
            }
            let cr = (p1[0] - p0[0]) * (py - p0[1]) - (p1[1] - p0[1]) * (px - p0[0]);
            if cr <= 1e-13 * len {
                return false;
            }
        }
        true
    };
    let cn = clipped_cell.len();
    for i in 0..cn {
        let p0 = clipped_cell[i];
        let p1 = clipped_cell[(i + 1) % cn];
        let ex = p1[0] - p0[0];
        let ey = p1[1] - p0[1];
        let el = ex.hypot(ey);
        if el <= 1e-12 {
            continue;
        }
        let dir = [ex / el, ey / el];
        let n_in = [-dir[1], dir[0]];
        ts.clear();
        ts.push(0.0);
        ts.push(1.0);
        for lp in sh_reg.loops() {
            let m = lp.len();
            if m < 2 {
                continue;
            }
            for j in 0..m {
                let rp = lp[j];
                let rq = lp[(j + 1) % m];
                collect_seg_seg_params_f64([p0[0], p0[1]], [p1[0], p1[1]], [rp.x, rp.y], [rq.x, rq.y], &mut ts);
            }
        }
        ts.sort_by(|x, y| x.total_cmp(y));
        ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12);
        for w in ts.windows(2) {
            if w[1] - w[0] <= 1e-12 {
                continue;
            }
            let u = P2::new(p0[0] + ex * w[0], p0[1] + ey * w[0]);
            let v = P2::new(p0[0] + ex * w[1], p0[1] + ey * w[1]);
            let mid = u.lerp(v, 0.5);
            if side_covered_by_region_f64(mid, dir, n_in, sh_reg) {
                dir_edges.push((u, v));
            } else if sh_reg.contains(mid) && dist_to_reg_boundary(mid) > 1e-13 {
                // R42-P0-03: Sub-nanometer sliver strictly inside `sh_reg` (within `1e-9` of `∂sh_reg`)
                // cannot be traced reliably without loss -> fail closed!
                had_loss = true;
            }
        }
    }
    for lp in sh_reg.loops() {
        let m = lp.len();
        if m < 3 || loop_signed_area(lp).abs() <= 1e-10 {
            continue;
        }
        for j in 0..m {
            let rp = lp[j];
            let rq = lp[(j + 1) % m];
            if (rq.x - rp.x).hypot(rq.y - rp.y) <= 1e-12 {
                continue;
            }
            ts.clear();
            ts.push(0.0);
            ts.push(1.0);
            for i in 0..cn {
                let p0 = clipped_cell[i];
                let p1 = clipped_cell[(i + 1) % cn];
                collect_seg_seg_params_f64([rp.x, rp.y], [rq.x, rq.y], [p0[0], p0[1]], [p1[0], p1[1]], &mut ts);
            }
            ts.sort_by(|x, y| x.total_cmp(y));
            ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-12);
            for w in ts.windows(2) {
                if w[1] - w[0] <= 1e-12 {
                    continue;
                }
                let u = rp.lerp(rq, w[0]);
                let v = rp.lerp(rq, w[1]);
                let mid = u.lerp(v, 0.5);
                if in_cc_strict(mid.x, mid.y) {
                    dir_edges.push((u, v));
                } else if in_cc_ultra(mid.x, mid.y) {
                    had_loss = true;
                }
            }
        }
    }
    if had_loss {
        return Err(());
    }
    if dir_edges.is_empty() {
        return Ok(Vec::new());
    }

    // 2. R42-P0-03: Tighten vertex weld to `1e-11` AND fail closed (`Err(())`) on ANY edge collapse,
    //    unclosed walk, discarded sub-loop, or orphaned hole so a surviving arm NEVER masks a lost sliver!
    let mut verts: Vec<P2> = Vec::with_capacity(dir_edges.len() * 2);
    let mut get_vid = |p: P2| -> usize {
        for (idx, q) in verts.iter().enumerate() {
            if (q.x - p.x).hypot(q.y - p.y) <= 1e-11 {
                return idx;
            }
        }
        let id = verts.len();
        verts.push(p);
        id
    };
    let mut edges_idx: Vec<(usize, usize)> = Vec::with_capacity(dir_edges.len());
    for (u, v) in dir_edges {
        let seg_len = (v.x - u.x).hypot(v.y - u.y);
        let iu = get_vid(u);
        let iv = get_vid(v);
        if iu == iv {
            if seg_len > 1e-12 {
                had_loss = true;
            }
        } else if !edges_idx.contains(&(iu, iv)) {
            edges_idx.push((iu, iv));
        }
    }
    let mut outgoing: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for (ei, &(iu, _)) in edges_idx.iter().enumerate() {
        outgoing[iu].push(ei);
    }
    let mut used = vec![false; edges_idx.len()];
    let mut loops: Vec<Vec<P2>> = Vec::new();
    for start_e in 0..edges_idx.len() {
        if used[start_e] {
            continue;
        }
        let mut cur_e = start_e;
        let start_v = edges_idx[start_e].0;
        let mut poly: Vec<P2> = Vec::new();
        let mut closed = false;
        for _ in 0..=edges_idx.len() {
            used[cur_e] = true;
            let (u, v) = edges_idx[cur_e];
            poly.push(verts[u]);
            if v == start_v {
                closed = true;
                break;
            }
            let in_ang = (verts[u].y - verts[v].y).atan2(verts[u].x - verts[v].x);
            let mut best_e: Option<usize> = None;
            let mut best_ccw = f64::INFINITY;
            for &ne in &outgoing[v] {
                if used[ne] {
                    continue;
                }
                let nw = edges_idx[ne].1;
                let out_ang = (verts[nw].y - verts[v].y).atan2(verts[nw].x - verts[v].x);
                let mut diff = out_ang - in_ang;
                while diff <= 0.0 {
                    diff += std::f64::consts::TAU;
                }
                if diff < best_ccw {
                    best_ccw = diff;
                    best_e = Some(ne);
                }
            }
            let Some(ne) = best_e else {
                break;
            };
            cur_e = ne;
        }
        if closed && poly.len() >= 3 && loop_signed_area(&poly).abs() > 1e-12 {
            loops.push(poly);
        } else {
            had_loss = true;
        }
    }
    if used.iter().any(|&u| !u) {
        had_loss = true;
    }
    if had_loss {
        return Err(());
    }
    if loops.is_empty() {
        return Err(());
    }

    // 3. Group CCW outer loops with any enclosed CW hole loops into independent connected components.
    let mut outers: Vec<(Vec<P2>, f64)> = Vec::new();
    let mut holes: Vec<Vec<P2>> = Vec::new();
    for lp in loops {
        let sa = loop_signed_area(&lp);
        if sa > 1e-12 {
            outers.push((lp, sa));
        } else if sa < -1e-12 {
            holes.push(lp);
        }
    }
    if outers.is_empty() {
        return Err(());
    }
    let mut comp_loops: Vec<Vec<Vec<P2>>> = outers.iter().map(|(olp, _)| vec![olp.clone()]).collect();
    for hlp in holes {
        let hp = hlp[0];
        let mut best_idx: Option<usize> = None;
        let mut best_area = f64::INFINITY;
        for (oi, (olp, oa)) in outers.iter().enumerate() {
            let tmp_r = Region::new(vec![olp.clone()]);
            if crate::cmd::cam_stock::region_contains_closed(&tmp_r, hp) && *oa < best_area {
                best_area = *oa;
                best_idx = Some(oi);
            }
        }
        if let Some(oi) = best_idx {
            comp_loops[oi].push(hlp);
        } else {
            return Err(());
        }
    }

    // 4. Compute exact local bbox, raw-unclamped-then-clamped depth span, and 3 interior witness rays
    //    independently for EACH connected component!
    let mut results = Vec::with_capacity(comp_loops.len());
    for clps in comp_loops {
        let comp_reg = Region::new(clps.clone());
        let (mut lx0, mut ly0, mut lx1, mut ly1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let (mut ld0, mut ld1) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut all_v: Vec<P2> = Vec::new();
        for lp in &clps {
            for &p in lp {
                lx0 = lx0.min(p.x);
                ly0 = ly0.min(p.y);
                lx1 = lx1.max(p.x);
                ly1 = ly1.max(p.y);
                let d_raw = eval_depth_raw(p.x, p.y);
                ld0 = ld0.min(d_raw);
                ld1 = ld1.max(d_raw);
                all_v.push(p);
            }
        }
        let loc_d_lo = ld0.clamp(0.0, stock);
        let loc_d_hi = ld1.clamp(0.0, stock);
        let mut interior_pts: Vec<[f64; 2]> = Vec::with_capacity(4);
        let try_add = |pts: &mut Vec<[f64; 2]>, px: f64, py: f64| {
            if pts.len() >= 3 {
                return;
            }
            let p2 = P2::new(px, py);
            if in_cc_strict(px, py)
                && reg_strictly_contains_f64(&comp_reg, p2)
                && reg_strictly_contains_f64(sh_reg, p2)
                && pts.iter().all(|q| (q[0] - px).hypot(q[1] - py) > 1e-10)
            {
                pts.push([px, py]);
            }
        };
        if let Some(wp) = find_strict_interior_pt_f64(&comp_reg, &clps[0]) {
            try_add(&mut interior_pts, wp.x, wp.y);
            for &p in &all_v {
                try_add(&mut interior_pts, wp.x * 0.88 + p.x * 0.12, wp.y * 0.88 + p.y * 0.12);
                try_add(&mut interior_pts, wp.x * 0.96 + p.x * 0.04, wp.y * 0.96 + p.y * 0.04);
            }
        }
        if interior_pts.len() < 3 && !all_v.is_empty() {
            let inv_n = 1.0 / (all_v.len() as f64);
            let cx: f64 = all_v.iter().map(|p| p.x).sum::<f64>() * inv_n;
            let cy: f64 = all_v.iter().map(|p| p.y).sum::<f64>() * inv_n;
            try_add(&mut interior_pts, cx, cy);
            for &p in &all_v {
                try_add(&mut interior_pts, cx * 0.88 + p.x * 0.12, cy * 0.88 + p.y * 0.12);
            }
            let vn = all_v.len().min(16);
            for i in 0..vn {
                for j in (i + 1)..vn {
                    let mx = 0.5 * (all_v[i].x + all_v[j].x);
                    let my = 0.5 * (all_v[i].y + all_v[j].y);
                    try_add(&mut interior_pts, mx, my);
                    if interior_pts.len() >= 1 && interior_pts.len() < 3 {
                        let base = interior_pts[0];
                        try_add(&mut interior_pts, base[0] * 0.88 + all_v[i].x * 0.12, base[1] * 0.88 + all_v[i].y * 0.12);
                        try_add(&mut interior_pts, base[0] * 0.88 + all_v[j].x * 0.12, base[1] * 0.88 + all_v[j].y * 0.12);
                    }
                    if interior_pts.len() >= 3 {
                        break;
                    }
                }
                if interior_pts.len() >= 3 {
                    break;
                }
            }
        }
        let rays = if interior_pts.len() >= 3 {
            [interior_pts[0], interior_pts[1], interior_pts[2]]
        } else {
            [[f64::NAN, f64::NAN]; 3]
        };
        results.push((comp_reg, rays, [lx0, ly0, lx1, ly1], loc_d_lo, loc_d_hi));
    }
    Ok(results)
}

pub(crate) fn poly_covered_by_region_f64(cand: &Region, reg: &Region) -> bool {
    if cand.is_empty() || reg.is_empty() {
        return false;
    }
    let (Some(cb), Some(rb)) = (cand.bounds(), reg.bounds()) else {
        return false;
    };
    if cb.min.x < rb.min.x - 1e-13
        || cb.max.x > rb.max.x + 1e-13
        || cb.min.y < rb.min.y - 1e-13
        || cb.max.y > rb.max.y + 1e-13
    {
        return false;
    }
    // Pre-filter `∂reg` edges whose AABB intersects `cb ± 1e-8` ONCE (turns O(|cand| * |reg|)
    // into O(|reg| + |cand| * k) on dense circular rings like adapter-ring).
    // Fast single-vertex reject before walking `∂reg`: every vertex of a non-degenerate outer loop
    // of `cand` must lie in `closed(reg)` (1e-9 closed tolerance >> 1e-13 inward side tolerance).
    for clp in cand.loops() {
        if clp.len() >= 3 && loop_signed_area(clp) > 1e-10 {
            if !crate::cmd::cam_stock::region_contains_closed(reg, clp[0]) {
                return false;
            }
            break;
        }
    }

    let cb_x0 = cb.min.x - 1e-8;
    let cb_x1 = cb.max.x + 1e-8;
    let cb_y0 = cb.min.y - 1e-8;
    let cb_y1 = cb.max.y + 1e-8;
    let mut near_reg_edges: Vec<(P2, P2, bool)> = Vec::new();
    let rboxes = reg.loop_boxes();
    for (li, rlp) in reg.loops().iter().enumerate() {
        if let Some(lb) = rboxes.get(li)
            && (lb[2] < cb_x0 || lb[0] > cb_x1 || lb[3] < cb_y0 || lb[1] > cb_y1)
        {
            continue;
        }
        let m = rlp.len();
        if m < 2 {
            continue;
        }
        let valid_side = m >= 3 && loop_signed_area(rlp).abs() > 1e-10;
        for j in 0..m {
            let rp = rlp[j];
            let rq = rlp[(j + 1) % m];
            if rp.x.max(rq.x) < cb_x0
                || rp.x.min(rq.x) > cb_x1
                || rp.y.max(rq.y) < cb_y0
                || rp.y.min(rq.y) > cb_y1
            {
                continue;
            }
            near_reg_edges.push((rp, rq, valid_side));
        }
    }

    // Exact Jordan connectivity fast path: if NO edge of `∂reg` intersects `cb ± 1e-8`, the entire
    // convex bounding box `cb` lies in a single connected component of `ℝ² \ ∂reg`, so `cand ⊂ int(reg)`
    // iff `cand` has a valid outer loop and a single point of `cb` lies strictly inside `reg`.
    if near_reg_edges.is_empty() {
        let mut has_outer = false;
        for clp in cand.loops() {
            if clp.len() >= 3 && loop_signed_area(clp) > 1e-10 {
                has_outer = true;
                if find_strict_interior_pt_f64(cand, clp).is_none() {
                    return false;
                }
            }
        }
        if !has_outer {
            return false;
        }
        let sample = P2::new(0.5 * (cb.min.x + cb.max.x), 0.5 * (cb.min.y + cb.max.y));
        return reg_strictly_contains_f64(reg, sample);
    }

    let mut has_outer = false;
    let mut ts: Vec<f64> = Vec::with_capacity(16);

    // 1. R42-P1-01: Every sub-segment of `∂cand` must have its inward (left) side strictly covered
    //    by `reg` (signed normal coordinate `>= -1e-13`), rejecting ANY `6e-10 mm` inset gap!
    for clp in cand.loops() {
        let n = clp.len();
        if n < 3 {
            continue;
        }
        let sa = loop_signed_area(clp);
        if sa.abs() <= 1e-10 {
            continue;
        }
        if sa > 1e-10 {
            has_outer = true;
        }
        for i in 0..n {
            let cp = clp[i];
            let cq = clp[(i + 1) % n];
            let ex = cq.x - cp.x;
            let ey = cq.y - cp.y;
            let el = ex.hypot(ey);
            if el <= 1e-12 {
                continue;
            }
            let dir = [ex / el, ey / el];
            let n_in = [-dir[1], dir[0]];
            let cx0 = cp.x.min(cq.x) - 1e-8;
            let cx1 = cp.x.max(cq.x) + 1e-8;
            let cy0 = cp.y.min(cq.y) - 1e-8;
            let cy1 = cp.y.max(cq.y) + 1e-8;
            ts.clear();
            ts.push(0.0);
            ts.push(1.0);
            for &(rp, rq, _) in &near_reg_edges {
                if rp.x.max(rq.x) < cx0
                    || rp.x.min(rq.x) > cx1
                    || rp.y.max(rq.y) < cy0
                    || rp.y.min(rq.y) > cy1
                {
                    continue;
                }
                collect_seg_seg_params_f64([cp.x, cp.y], [cq.x, cq.y], [rp.x, rp.y], [rq.x, rq.y], &mut ts);
            }
            ts.sort_by(|a, b| a.total_cmp(b));
            ts.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
            for w in ts.windows(2) {
                if w[1] - w[0] <= 1e-12 {
                    continue;
                }
                let tm = 0.5 * (w[0] + w[1]);
                if !side_covered_by_region_f64_near(cp.lerp(cq, tm), dir, n_in, reg, &near_reg_edges) {
                    return false;
                }
            }
        }
    }
    if !has_outer {
        return false;
    }

    // 2. Verify `∂reg ∩ int(cand) = ∅` (no vertex or edge sub-segment of `reg` enters `int(cand)`).
    for &(rp, rq, _) in &near_reg_edges {
        if rp.x >= cb_x0 && rp.x <= cb_x1 && rp.y >= cb_y0 && rp.y <= cb_y1 && reg_strictly_contains_f64(cand, rp) {
            return false;
        }
        let rx0 = rp.x.min(rq.x) - 1e-8;
        let rx1 = rp.x.max(rq.x) + 1e-8;
        let ry0 = rp.y.min(rq.y) - 1e-8;
        let ry1 = rp.y.max(rq.y) + 1e-8;
        ts.clear();
        ts.push(0.0);
        ts.push(1.0);
        for clp in cand.loops() {
            let n = clp.len();
            if n < 2 {
                continue;
            }
            for i in 0..n {
                let cp = clp[i];
                let cq = clp[(i + 1) % n];
                if cp.x.max(cq.x) < rx0
                    || cp.x.min(cq.x) > rx1
                    || cp.y.max(cq.y) < ry0
                    || cp.y.min(cq.y) > ry1
                {
                    continue;
                }
                collect_seg_seg_params_f64([rp.x, rp.y], [rq.x, rq.y], [cp.x, cp.y], [cq.x, cq.y], &mut ts);
            }
        }
        ts.sort_by(|a, b| a.total_cmp(b));
        ts.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
        for w in ts.windows(2) {
            if w[1] - w[0] <= 1e-12 {
                continue;
            }
            let tm = 0.5 * (w[0] + w[1]);
            if reg_strictly_contains_f64(cand, rp.lerp(rq, tm)) {
                return false;
            }
        }
    }

    // 3. Verify a certified strictly interior point of EVERY outer loop of `cand` lies in `int(reg)`.
    for clp in cand.loops() {
        if loop_signed_area(clp) > 1e-10 {
            let Some(pt) = find_strict_interior_pt_f64(cand, clp) else {
                return false;
            };
            if !reg_strictly_contains_f64(reg, pt) {
                return false;
            }
        }
    }
    true
}

/// R34-P0-04: Exact unquantized `f64` open-interior overlap test between 2D triangle `(a, b, c)`
/// (or its 2D footprint if vertical) and `int(reg)`. Returns `false` for pure boundary tangency
/// (e.g. detached waste touching the outside vertical wall of a CAD box), while catching ANY
/// positive-area micron-collapsed tongue or vertical wall entering `int(reg)`!
pub(crate) fn tri_overlaps_region_interior_f64(a: [f64; 2], b: [f64; 2], c: [f64; 2], reg: &Region) -> bool {
    let Some(rb) = reg.bounds() else {
        return false;
    };
    let tx0 = a[0].min(b[0]).min(c[0]);
    let tx1 = a[0].max(b[0]).max(c[0]);
    let ty0 = a[1].min(b[1]).min(c[1]);
    let ty1 = a[1].max(b[1]).max(c[1]);
    if tx1 < rb.min.x - 1e-9 || tx0 > rb.max.x + 1e-9 || ty1 < rb.min.y - 1e-9 || ty0 > rb.max.y + 1e-9 {
        return false;
    }
    // 1. Triangle vertices, edge midpoints, or centroid strictly inside `reg`.
    let samples = [
        a,
        b,
        c,
        [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])],
        [0.5 * (b[0] + c[0]), 0.5 * (b[1] + c[1])],
        [0.5 * (c[0] + a[0]), 0.5 * (c[1] + a[1])],
        [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0],
    ];
    for s in samples {
        if reg_strictly_contains_f64(reg, P2::new(s[0], s[1])) {
            return true;
        }
    }
    // 2. Triangle edge sub-segments strictly inside `reg`.
    let tri_edges = [(a, b), (b, c), (c, a)];
    let mut ts: Vec<f64> = Vec::with_capacity(16);
    for (u, v) in tri_edges {
        if (v[0] - u[0]).hypot(v[1] - u[1]) <= 1e-12 {
            continue;
        }
        ts.clear();
        ts.push(0.0);
        ts.push(1.0);
        for lp in reg.loops() {
            let n = lp.len();
            if n < 2 {
                continue;
            }
            for i in 0..n {
                let p = lp[i];
                let q = lp[(i + 1) % n];
                collect_seg_seg_params_f64(u, v, [p.x, p.y], [q.x, q.y], &mut ts);
            }
        }
        ts.sort_by(|x, y| x.total_cmp(y));
        ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-9);
        for w in ts.windows(2) {
            let tm = 0.5 * (w[0] + w[1]);
            let pm = P2::new(u[0] + (v[0] - u[0]) * tm, u[1] + (v[1] - u[1]) * tm);
            if reg_strictly_contains_f64(reg, pm) {
                return true;
            }
        }
    }
    // 3. For non-vertical triangles, check `reg` vertices/edge sub-segments strictly inside triangle `(a, b, c)`.
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let acx = c[0] - a[0];
    let acy = c[1] - a[1];
    let det = abx * acy - aby * acx;
    if det.abs() > 1e-15 {
        let inv = 1.0 / det;
        let pt_strictly_in_tri = |p: [f64; 2]| -> bool {
            let apx = p[0] - a[0];
            let apy = p[1] - a[1];
            let v = (apx * acy - apy * acx) * inv;
            let w = (abx * apy - aby * apx) * inv;
            v > 1e-12 && w > 1e-12 && v + w < 1.0 - 1e-12
        };
        for lp in reg.loops() {
            let n = lp.len();
            if n < 2 {
                continue;
            }
            for i in 0..n {
                let p = lp[i];
                if pt_strictly_in_tri([p.x, p.y]) {
                    return true;
                }
                let q = lp[(i + 1) % n];
                ts.clear();
                ts.push(0.0);
                ts.push(1.0);
                for (u, v) in tri_edges {
                    collect_seg_seg_params_f64([p.x, p.y], [q.x, q.y], u, v, &mut ts);
                }
                ts.sort_by(|x, y| x.total_cmp(y));
                ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-9);
                for w in ts.windows(2) {
                    let tm = 0.5 * (w[0] + w[1]);
                    let pm = [p.x + (q.x - p.x) * tm, p.y + (q.y - p.y) * tm];
                    if pt_strictly_in_tri(pm) {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// R34-P0-01: Exact loop enclosure helper (`hole` inside `outer`) using area + bbox +
/// non-boundary vertex/midpoint containment.
fn hole_enclosed_by_outer(hole: &[P2], hole_abs_area: f64, outer: &[P2], outer_area: f64) -> bool {
    if outer_area <= hole_abs_area + 1e-12 {
        return false;
    }
    for &p in hole {
        match cam_core::region::point_in_polygon(p, outer) {
            cam_core::region::InOut::Inside => return true,
            cam_core::region::InOut::Outside => return false,
            cam_core::region::InOut::Boundary => {}
        }
    }
    let n = hole.len();
    for i in 0..n {
        let mid = hole[i].lerp(hole[(i + 1) % n], 0.5);
        match cam_core::region::point_in_polygon(mid, outer) {
            cam_core::region::InOut::Inside => return true,
            cam_core::region::InOut::Outside => return false,
            cam_core::region::InOut::Boundary => {}
        }
    }
    hole.first().is_some_and(|&pt| pt_in_loop(pt, outer))
}

/// R34-P0-01: Fallible component splitter returning `Err(())` if ANY negative-area hole loop
/// fails to attach to an enclosing positive-area outer loop (fail-closed against mis-normalized
/// thin annuli or malformed inputs).
#[cfg_attr(test, allow(dead_code))]
pub(crate) fn try_split_region_components(reg: &Region) -> std::result::Result<Vec<Region>, ()> {
    // Single normalized exterior loops already carry their bounds and
    // winding. Avoid rebuilding these for every raw and eroded slab.
    if let [lp] = reg.loops() && loop_signed_area(lp) > RAW_AREA_EPS {
        return Ok(vec![reg.clone()]);
    }
    let mut outers: Vec<(Vec<P2>, f64)> = Vec::new();
    let mut holes: Vec<(Vec<P2>, f64)> = Vec::new();
    for lp in reg.loops() {
        let sa = loop_signed_area(lp);
        if sa > RAW_AREA_EPS {
            outers.push((lp.clone(), sa));
        } else if sa < -RAW_AREA_EPS {
            holes.push((lp.clone(), -sa));
        }
    }
    if outers.is_empty() {
        return if holes.is_empty() { Ok(Vec::new()) } else { Err(()) };
    }
    let mut comps: Vec<(Vec<Vec<P2>>, f64)> = outers.into_iter().map(|(o, a)| (vec![o], a)).collect();
    for (h, ha) in holes {
        let mut best: Option<(usize, f64)> = None;
        for (ci, (c, oa)) in comps.iter().enumerate() {
            if hole_enclosed_by_outer(&h, ha, &c[0], *oa)
                && best.is_none_or(|(_, ba)| *oa < ba)
            {
                best = Some((ci, *oa));
            }
        }
        let Some((ci, _)) = best else {
            return Err(());
        };
        comps[ci].0.push(h);
    }
    Ok(comps.into_iter().map(|(loops, _)| Region::new(loops)).collect())
}

/// R35-P0-03 & R35-P1-01: Exact unquantized `f64` open-interior overlap predicate between two
/// arbitrary multi-component polygons with holes (`int(a) ∩ int(b) != ∅`). Necessary and
/// sufficient: returns `false` on pure boundary tangency and `true` for ANY positive-area overlap
/// down to sub-micron scale (zero Clipper2 `Milli` quantization!).
fn region_overlaps_region_interior_f64(a: &Region, b: &Region) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    let (Some(ab), Some(bb)) = (a.bounds(), b.bounds()) else {
        return false;
    };
    region_overlaps_bounded_f64(a, b, ab, bb)
}

fn region_overlaps_bounded_f64(
    a: &Region,
    b: &Region,
    ab: cam_core::geom::Bounds,
    bb: cam_core::geom::Bounds,
) -> bool {
    if ab.max.x <= bb.min.x + 1e-12
        || ab.min.x >= bb.max.x - 1e-12
        || ab.max.y <= bb.min.y + 1e-12
        || ab.min.y >= bb.max.y - 1e-12
    {
        return false;
    }
    let mut ts: Vec<f64> = Vec::with_capacity(16);
    // 1. Does `∂a` meet `int(b)`?
    for alp in a.loops() {
        let n = alp.len();
        if n < 2 {
            continue;
        }
        for i in 0..n {
            let p = alp[i];
            if p.x > bb.min.x && p.x < bb.max.x && p.y > bb.min.y && p.y < bb.max.y
                && reg_strictly_contains_f64(b, p)
            {
                return true;
            }
            let q = alp[(i + 1) % n];
            let ex0 = p.x.min(q.x);
            let ex1 = p.x.max(q.x);
            let ey0 = p.y.min(q.y);
            let ey1 = p.y.max(q.y);
            if ex1 < bb.min.x - 1e-9
                || ex0 > bb.max.x + 1e-9
                || ey1 < bb.min.y - 1e-9
                || ey0 > bb.max.y + 1e-9
            {
                continue;
            }
            ts.clear();
            ts.push(0.0);
            ts.push(1.0);
            for blp in b.loops() {
                let m = blp.len();
                if m < 2 {
                    continue;
                }
                for j in 0..m {
                    let bp = blp[j];
                    let bq = blp[(j + 1) % m];
                    if bp.x.max(bq.x) < ex0 - 1e-9
                        || bp.x.min(bq.x) > ex1 + 1e-9
                        || bp.y.max(bq.y) < ey0 - 1e-9
                        || bp.y.min(bq.y) > ey1 + 1e-9
                    {
                        continue;
                    }
                    collect_seg_seg_params_f64([p.x, p.y], [q.x, q.y], [bp.x, bp.y], [bq.x, bq.y], &mut ts);
                }
            }
            ts.sort_by(|x, y| x.total_cmp(y));
            ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-9);
            for w in ts.windows(2) {
                let tm = 0.5 * (w[0] + w[1]);
                let mp = p.lerp(q, tm);
                if mp.x > bb.min.x && mp.x < bb.max.x && mp.y > bb.min.y && mp.y < bb.max.y
                    && reg_strictly_contains_f64(b, mp)
                {
                    return true;
                }
            }
        }
    }
    // 2. Does `∂b` meet `int(a)`?
    for blp in b.loops() {
        let m = blp.len();
        if m < 2 {
            continue;
        }
        for j in 0..m {
            let p = blp[j];
            if p.x > ab.min.x && p.x < ab.max.x && p.y > ab.min.y && p.y < ab.max.y
                && reg_strictly_contains_f64(a, p)
            {
                return true;
            }
            let q = blp[(j + 1) % m];
            let ex0 = p.x.min(q.x);
            let ex1 = p.x.max(q.x);
            let ey0 = p.y.min(q.y);
            let ey1 = p.y.max(q.y);
            if ex1 < ab.min.x - 1e-9
                || ex0 > ab.max.x + 1e-9
                || ey1 < ab.min.y - 1e-9
                || ey0 > ab.max.y + 1e-9
            {
                continue;
            }
            ts.clear();
            ts.push(0.0);
            ts.push(1.0);
            for alp in a.loops() {
                let n = alp.len();
                if n < 2 {
                    continue;
                }
                for i in 0..n {
                    let ap = alp[i];
                    let aq = alp[(i + 1) % n];
                    if ap.x.max(aq.x) < ex0 - 1e-9
                        || ap.x.min(aq.x) > ex1 + 1e-9
                        || ap.y.max(aq.y) < ey0 - 1e-9
                        || ap.y.min(aq.y) > ey1 + 1e-9
                    {
                        continue;
                    }
                    collect_seg_seg_params_f64([p.x, p.y], [q.x, q.y], [ap.x, ap.y], [aq.x, aq.y], &mut ts);
                }
            }
            ts.sort_by(|x, y| x.total_cmp(y));
            ts.dedup_by(|x, y| (*x - *y).abs() <= 1e-9);
            for w in ts.windows(2) {
                let tm = 0.5 * (w[0] + w[1]);
                let mp = p.lerp(q, tm);
                if mp.x > ab.min.x && mp.x < ab.max.x && mp.y > ab.min.y && mp.y < ab.max.y
                    && reg_strictly_contains_f64(a, mp)
                {
                    return true;
                }
            }
        }
    }
    // 3. Neither boundary enters the other's open interior: check one strictly interior point
    //    of every wholly-nested outer loop of `a` against `int(b)` (and vice versa)!
    let loop_fits_in_box = |lp: &[P2], bx: &cam_core::geom::Bounds| -> bool {
        lp.iter().all(|pt| {
            pt.x >= bx.min.x - 1e-9
                && pt.x <= bx.max.x + 1e-9
                && pt.y >= bx.min.y - 1e-9
                && pt.y <= bx.max.y + 1e-9
        })
    };
    for alp in a.loops() {
        if loop_fits_in_box(alp, &bb)
            && loop_signed_area(alp) > RAW_AREA_EPS
            && let Some(pt) = find_strict_interior_pt_f64(a, alp)
            && reg_strictly_contains_f64(b, pt)
        {
            return true;
        }
    }
    for blp in b.loops() {
        if loop_fits_in_box(blp, &ab)
            && loop_signed_area(blp) > RAW_AREA_EPS
            && let Some(pt) = find_strict_interior_pt_f64(b, blp)
            && reg_strictly_contains_f64(a, pt)
        {
            return true;
        }
    }
    false
}

/// Liang-Barsky closed segment clip to closed box `[x0, x1] x [y0, y1]`, returning `(t0, t1)`
/// along `a -> b` when the segment intersects or touches the box.
/// R37-P0-04: Exact Euclidean distance between two finite 2D line segments `(pa, pb)` and `(sa, sb)`.
/// Returns `0.0` if they intersect (including transverse interior crossings!), otherwise the exact
/// minimum of the 4 endpoint-to-segment distances.
fn seg_seg_dist_f64(pa: [f64; 2], pb: [f64; 2], sa: [f64; 2], sb: [f64; 2]) -> f64 {
    let mut ts: Vec<f64> = Vec::new();
    collect_seg_seg_params_f64(pa, pb, sa, sb, &mut ts);
    if !ts.is_empty() {
        return 0.0;
    }
    let pt_seg = |p: [f64; 2], u: [f64; 2], v: [f64; 2]| -> f64 {
        let dx = v[0] - u[0];
        let dy = v[1] - u[1];
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 1e-18 {
            (((p[0] - u[0]) * dx + (p[1] - u[1]) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p[0] - (u[0] + dx * t)).hypot(p[1] - (u[1] + dy * t))
    };
    pt_seg(pa, sa, sb)
        .min(pt_seg(pb, sa, sb))
        .min(pt_seg(sa, pa, pb))
        .min(pt_seg(sb, pa, pb))
}

/// R38-P1-03: Exact analytical intersection interval `[t_lo, t_hi] ⊆ [0, 1]` of finite 2D segment
/// `(pa, pb)` with the closed swept capsule `{ x : dist(x, seg(sa, sb)) <= r }`.
/// Because the capsule is the convex union of disc(sa, r), disc(sb, r), and the oriented strip
/// rectangle along `sa -> sb` of half-width `r`, the intersection is ALWAYS a single closed interval!
fn clip_seg_to_capsule_f64(pa: [f64; 2], pb: [f64; 2], sa: [f64; 2], sb: [f64; 2], r: f64) -> Option<(f64, f64)> {
    if !r.is_finite() || r < 0.0 {
        return None;
    }
    let dx = pb[0] - pa[0];
    let dy = pb[1] - pa[1];
    let d2 = dx * dx + dy * dy;
    let r2 = r * r;
    let mut t_lo = f64::INFINITY;
    let mut t_hi = f64::NEG_INFINITY;
    let mut merge = |a: f64, b: f64| {
        let lo = a.clamp(0.0, 1.0);
        let hi = b.clamp(0.0, 1.0);
        if hi >= lo {
            t_lo = t_lo.min(lo);
            t_hi = t_hi.max(hi);
        }
    };
    let mut add_disc = |c: [f64; 2]| {
        let ox = pa[0] - c[0];
        let oy = pa[1] - c[1];
        if d2 <= 1e-24 {
            if ox * ox + oy * oy <= r2 + 1e-18 {
                merge(0.0, 1.0);
            }
            return;
        }
        let b_half = ox * dx + oy * dy;
        let cc = ox * ox + oy * oy - r2;
        let disc = b_half * b_half - d2 * cc;
        if disc >= 0.0 {
            let sd = disc.sqrt();
            let r0 = (-b_half - sd) / d2;
            let r1 = (-b_half + sd) / d2;
            if r1 >= 0.0 && r0 <= 1.0 {
                merge(r0, r1);
            }
        }
    };
    add_disc(sa);
    let sx = sb[0] - sa[0];
    let sy = sb[1] - sa[1];
    let slen = sx.hypot(sy);
    if slen > 1e-12 {
        add_disc(sb);
        // Oriented rectangle: u = (x - sa) · (s / slen) in [0, slen], v = (x - sa) · n in [-r, r]
        let ux = sx / slen;
        let uy = sy / slen;
        let nx = -uy;
        let ny = ux;
        let ox = pa[0] - sa[0];
        let oy = pa[1] - sa[1];
        let u0 = ox * ux + oy * uy;
        let du = dx * ux + dy * uy;
        let v0 = ox * nx + oy * ny;
        let dv = dx * nx + dy * ny;
        let mut r_lo = 0.0_f64;
        let mut r_hi = 1.0_f64;
        let clip_lin = |val0: f64, dval: f64, lo_lim: f64, hi_lim: f64, a: &mut f64, b: &mut f64| -> bool {
            if dval.abs() <= 1e-18 {
                return val0 >= lo_lim - 1e-12 && val0 <= hi_lim + 1e-12;
            }
            let t0 = (lo_lim - val0) / dval;
            let t1 = (hi_lim - val0) / dval;
            let (tmin, tmax) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
            *a = a.max(tmin);
            *b = b.min(tmax);
            *a <= *b + 1e-12
        };
        if clip_lin(u0, du, 0.0, slen, &mut r_lo, &mut r_hi)
            && clip_lin(v0, dv, -r, r, &mut r_lo, &mut r_hi)
            && r_lo <= r_hi + 1e-12
        {
            let mid = 0.5 * (r_lo + r_hi);
            merge(r_lo.min(mid), r_hi.max(mid));
        }
    }
    if t_hi >= t_lo {
        Some((t_lo, t_hi))
    } else {
        None
    }
}

/// R37-P1-02 & R38-P1-02: Exact Sutherland-Hodgman clipping of a 2D polygon carrying interpolated
/// per-vertex depth `[x, y, depth]` against axis-aligned box `[x0, x1] x [y0, y1]`.
fn clip_poly_box_3d_f64(poly: &[[f64; 3]], x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<[f64; 3]> {
    let clip_hp = |pts: &[[f64; 3]], inside: &dyn Fn([f64; 3]) -> f64| -> Vec<[f64; 3]> {
        let mut out = Vec::with_capacity(pts.len() + 1);
        let n = pts.len();
        if n == 0 {
            return out;
        }
        for i in 0..n {
            let a = pts[i];
            let b = pts[(i + 1) % n];
            let da = inside(a);
            let db = inside(b);
            let a_in = da >= -1e-12;
            let b_in = db >= -1e-12;
            if a_in {
                out.push(a);
                if !b_in {
                    let denom = da - db;
                    if denom.abs() > 1e-18 {
                        let t = (da / denom).clamp(0.0, 1.0);
                        out.push([
                            a[0] + (b[0] - a[0]) * t,
                            a[1] + (b[1] - a[1]) * t,
                            a[2] + (b[2] - a[2]) * t,
                        ]);
                    }
                }
            } else if b_in {
                let denom = da - db;
                if denom.abs() > 1e-18 {
                    let t = (da / denom).clamp(0.0, 1.0);
                    out.push([
                        a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t,
                        a[2] + (b[2] - a[2]) * t,
                    ]);
                }
            }
        }
        out
    };
    let p1 = clip_hp(poly, &|p| p[0] - x0);
    let p2 = clip_hp(&p1, &|p| x1 - p[0]);
    let p3 = clip_hp(&p2, &|p| p[1] - y0);
    clip_hp(&p3, &|p| y1 - p[1])
}

fn clip_seg_to_box_f64(a: P2, b: P2, x0: f64, y0: f64, x1: f64, y1: f64) -> Option<(f64, f64)> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p0, d, lo, hi) in [(a.x, dx, x0, x1), (a.y, dy, y0, y1)] {
        if d.abs() <= 1e-12 {
            if p0 < lo - 1e-12 || p0 > hi + 1e-12 {
                return None;
            }
        } else {
            let s1 = (lo - p0) / d;
            let s2 = (hi - p0) / d;
            t0 = t0.max(s1.min(s2));
            t1 = t1.min(s1.max(s2));
            if t0 > t1 + 1e-12 {
                return None;
            }
        }
    }
    let ta = t0.clamp(0.0, 1.0);
    let tb = t1.clamp(0.0, 1.0);
    (tb >= ta - 1e-12).then_some((ta, tb.max(ta)))
}

#[inline]
fn pt_box_dist(p: [f64; 2], x0: f64, y0: f64, x1: f64, y1: f64) -> f64 {
    let dx = (x0 - p[0]).max(0.0).max(p[0] - x1);
    let dy = (y0 - p[1]).max(0.0).max(p[1] - y1);
    dx.hypot(dy)
}

/// Exact O(1) X-projection of `capsule(a, b, r) ∩ { y ∈ [ys_lo, ys_hi] }` (zero Clipper2 calls!).
fn capsule_strip_x_proj(a: [f64; 2], b: [f64; 2], r: f64, ys_lo: f64, ys_hi: f64) -> Option<(f64, f64)> {
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    // 1. Endpoint discs `B(a, r)` and `B(b, r)` intersected with `y ∈ [ys_lo, ys_hi]`.
    for c in [a, b] {
        let yc = c[1].clamp(ys_lo, ys_hi);
        let dy = (yc - c[1]).abs();
        if dy <= r + 1e-9 {
            let h = (r * r - dy * dy).max(0.0).sqrt();
            xmin = xmin.min(c[0] - h);
            xmax = xmax.max(c[0] + h);
        }
    }
    // 2. Rotated rectangle `R_seg` between `a` and `b` intersected with `y ∈ [ys_lo, ys_hi]`.
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy);
    if len > 1e-12 {
        let nx = -dy / len * r;
        let ny = dx / len * r;
        let quad = [
            [a[0] - nx, a[1] - ny],
            [a[0] + nx, a[1] + ny],
            [b[0] + nx, b[1] + ny],
            [b[0] - nx, b[1] - ny],
        ];
        for i in 0..4 {
            let p = quad[i];
            let q = quad[(i + 1) % 4];
            if p[1] >= ys_lo - 1e-9 && p[1] <= ys_hi + 1e-9 {
                xmin = xmin.min(p[0]);
                xmax = xmax.max(p[0]);
            }
            let edy = q[1] - p[1];
            if edy.abs() > 1e-12 {
                for y_line in [ys_lo, ys_hi] {
                    let t = (y_line - p[1]) / edy;
                    if (-1e-9..=1.0 + 1e-9).contains(&t) {
                        let xh = p[0] + t.clamp(0.0, 1.0) * (q[0] - p[0]);
                        xmin = xmin.min(xh);
                        xmax = xmax.max(xh);
                    }
                }
            }
        }
    }
    (xmax > xmin + 1e-9).then_some((xmin, xmax))
}

/// R24-P1-03: Push `rect([cx0, cx1] × [oy0, oy1]) ⊕ B_2(0, half_req)` into `cut_polys` with
/// Euclidean `JoinType::Round` corners when any convex corner falls near/inside `[rx0, rx1] × [ry0, ry1]`,
/// and exact O(1) axis-aligned fast paths otherwise. Returns `true` if the entire cell is covered!
#[allow(clippy::too_many_arguments)]
fn push_inflated_rect(
    cx0: f64,
    oy0: f64,
    cx1: f64,
    oy1: f64,
    rx0: f64,
    ry0: f64,
    rx1: f64,
    ry1: f64,
    half_req: f64,
    cut_polys: &mut Vec<Region>,
) -> std::result::Result<bool, ()> {
    if cx1 <= cx0 + 1e-12 || oy1 <= oy0 + 1e-12 {
        return Ok(false);
    }
    if half_req <= 1e-9 {
        if cx0 <= rx0 + 1e-6 && cx1 >= rx1 - 1e-6 && oy0 <= ry0 + 1e-6 && oy1 >= ry1 - 1e-6 {
            return Ok(true);
        }
        cut_polys.push(rect_region_poly(cx0, oy0, cx1, oy1));
        return Ok(false);
    }
    // Convexity: cell is fully covered by `R ⊕ B_2(0, half_req)` IFF all 4 corners are within `half_req`.
    if pt_box_dist([rx0, ry0], cx0, oy0, cx1, oy1) <= half_req - 1e-6
        && pt_box_dist([rx1, ry0], cx0, oy0, cx1, oy1) <= half_req - 1e-6
        && pt_box_dist([rx0, ry1], cx0, oy0, cx1, oy1) <= half_req - 1e-6
        && pt_box_dist([rx1, ry1], cx0, oy0, cx1, oy1) <= half_req - 1e-6
    {
        return Ok(true);
    }
    // R25-P2-01: Round corner-influence guards OUTWARD (`+1e-5`) so any epsilon-boundary case
    // routes through exact Euclidean `JoinType::Round` inflation instead of the square fast path!
    let has_x0 = cx0 > rx0 - 1e-5 && cx0 < rx1 + half_req + 1e-5;
    let has_x1 = cx1 > rx0 - half_req - 1e-5 && cx1 < rx1 + 1e-5;
    let has_y0 = oy0 > ry0 - 1e-5 && oy0 < ry1 + half_req + 1e-5;
    let has_y1 = oy1 > ry0 - half_req - 1e-5 && oy1 < ry1 + 1e-5;
    if !(has_x0 || has_x1) || !(has_y0 || has_y1) {
        cut_polys.push(rect_region_poly(cx0 - half_req, oy0 - half_req, cx1 + half_req, oy1 + half_req));
    } else {
        let pad = 2.0 * half_req;
        let mut ax0 = cx0.max(rx0 - pad);
        let mut ax1 = cx1.min(rx1 + pad);
        let mut ay0 = oy0.max(ry0 - pad);
        let mut ay1 = oy1.min(ry1 + pad);
        if ax1 > ax0 + 1e-12 && ay1 > ay0 + 1e-12 {
            // R34-P0-02 & R34-P1-02: Ensure sub-2um rects cannot collapse on Clipper2's 1 um grid
            // before `try_inflate(half_req)` runs (conservative outward widening in Inner/Eroded!).
            if ax1 - ax0 < 0.002 {
                let xm = 0.5 * (ax0 + ax1);
                ax0 = xm - 0.001;
                ax1 = xm + 0.001;
            }
            if ay1 - ay0 < 0.002 {
                let ym = 0.5 * (ay0 + ay1);
                ay0 = ym - 0.001;
                ay1 = ym + 0.001;
            }
            let inf = rect_region_poly(ax0, ay0, ax1, ay1).try_inflate(half_req).map_err(|_| ())?;
            if !inf.is_empty() {
                cut_polys.push(inf);
            }
        }
    }
    Ok(false)
}

/// Exact vertical Minkowski sum `reg ⊕ ({0} × [0, dy])` of a 2D `Region` shifted along Y by `dy`:
/// returns `reg ∪ translate(reg, 0, dy) ∪ ⋃_edge quad(p, q, q + (0, dy), p + (0, dy))` (R23-P0-02).
fn sweep_region_y(reg: &Region, dy: f64) -> std::result::Result<Region, ()> {
    if reg.is_empty() || dy.abs() <= 1e-9 {
        return Ok(reg.clone());
    }
    let shifted = Region::new(
        reg.loops()
            .iter()
            .map(|lp| lp.iter().map(|pt| P2::new(pt.x, pt.y + dy)).collect())
            .collect(),
    );
    let mut acc = reg.union(&shifted).map_err(|_| ())?;
    for lp in reg.loops() {
        let n = lp.len();
        if n < 2 {
            continue;
        }
        for idx in 0..n {
            let p = lp[idx];
            let q = lp[(idx + 1) % n];
            if (q.x - p.x).abs() <= 1e-9 {
                continue;
            }
            let p2 = P2::new(p.x, p.y + dy);
            let q2 = P2::new(q.x, q.y + dy);
            let quad = if (q.x - p.x) * dy > 0.0 {
                Region::new(vec![vec![p, q, q2, p2]])
            } else {
                Region::new(vec![vec![p, p2, q2, q]])
            };
            acc = acc.union(&quad).map_err(|_| ())?;
        }
    }
    Ok(acc)
}

/// Conservative Z-slab `[za, zb]` target-plane outer envelope of a general-angle oblique stationary
/// `Tip::Ball` plunge (max hemisphere circle radius across `[za, zb]` + swept affine shank).
fn oblique_ball_slab_region(
    oc: crate::cmd::cam_field::ObliqueCut,
    za: f64,
    zb: f64,
    x_lo: f64,
    x_hi: f64,
    y_lo: f64,
    y_hi: f64,
    clip_reg: Option<&Region>,
    inscribed: bool,
) -> std::result::Result<Option<Region>, ()> {
    let crate::cmd::cam_field::Tip::Ball(ball) = oc.cut.tip else {
        return Ok(None);
    };
    if oc.cos_d.abs() <= 1e-6 || oc.sin_d.abs() <= 1e-9 {
        return Ok(None);
    }
    let z_lo = za.min(zb);
    let z_hi = za.max(zb);
    let r = ball.radius;
    let (d_lo, d_hi) = oc.cut.depth_envelope();
    let d_c = if oc.cut.flipped { d_lo + r } else { d_hi - r };
    let d_off_a = oc.axis_depth + (z_lo - oc.axis_depth) * oc.cos_d;
    let d_off_b = oc.axis_depth + (z_hi - oc.axis_depth) * oc.cos_d;
    let y_dc_a = (d_off_a - d_c) / oc.sin_d;
    let y_dc_b = (d_off_b - d_c) / oc.sin_d;
    let want_le = (!oc.cut.flipped && oc.sin_d > 0.0) || (oc.cut.flipped && oc.sin_d < 0.0);
    let mut ball_reg: Option<Region> = None;
    // 1. Exact isometric hemisphere circle evaluated at the closest depth `z_best ∈ [z_lo, z_hi]`
    //    to sphere center `dc_t` (strict maximum of `r_slice(z)` across the entire Z-slab!).
    let yc_t = oc.cut.a[1] * oc.cos_d - (d_c - oc.axis_depth) * oc.sin_d;
    let dc_t = oc.axis_depth + (d_c - oc.axis_depth) * oc.cos_d + oc.cut.a[1] * oc.sin_d;
    let z_best = dc_t.clamp(z_lo, z_hi);
    let dz = z_best - dc_t;
    let rem2 = r * r - dz * dz;
    if rem2 > 0.0 {
        let r_slice = rem2.sqrt();
        let circ = capsule_region_poly_raw([oc.cut.a[0], yc_t], [oc.cut.a[0], yc_t], r_slice, 24, inscribed, 0.0);
        let (hy0, hy1) = if want_le {
            (y_lo, y_hi.min(y_dc_a.max(y_dc_b)))
        } else {
            (y_lo.max(y_dc_a.min(y_dc_b)), y_hi)
        };
        if hy1 > hy0 + 1e-9 {
            let hw_box = rect_region_poly(x_lo, hy0, x_hi, hy1);
            let h_clip = circ.intersection(&hw_box).map_err(|_| ())?;
            if !h_clip.is_empty() {
                ball_reg = Some(h_clip);
            }
        }
    }
    // 2. Conservative swept affine cylindrical shank across `[z_lo, z_hi]`:
    let (sh_lo, sh_hi) = if oc.cut.flipped { (d_c, d_hi) } else { (d_lo, d_c) };
    if sh_hi > sh_lo + 1e-9 {
        let mut sy0 = f64::INFINITY;
        let mut sy1 = f64::NEG_INFINITY;
        for d_off in [d_off_a, d_off_b] {
            for sh_d in [sh_lo, sh_hi] {
                let yv = (d_off - sh_d) / oc.sin_d;
                sy0 = sy0.min(yv);
                sy1 = sy1.max(yv);
            }
        }
        sy0 = sy0.max(y_lo);
        sy1 = sy1.min(y_hi);
        if sy1 > sy0 + 1e-9 {
            let src_c = capsule_region_poly_raw(oc.cut.a, oc.cut.a, r, 24, inscribed, 0.0);
            let inv_c = 1.0 / oc.cos_d;
            let shift_a = (z_lo - oc.axis_depth) * oc.sin_d;
            let shift_b = (z_hi - oc.axis_depth) * oc.sin_d;
            let flip_w = inv_c < 0.0;
            let mapped_a = Region::new(
                src_c
                    .loops()
                    .iter()
                    .map(|lp| {
                        let mut pts: Vec<P2> = lp
                            .iter()
                            .map(|pt| P2::new(pt.x, (pt.y - shift_a) * inv_c))
                            .collect();
                        if flip_w {
                            pts.reverse();
                        }
                        pts
                    })
                    .collect(),
            );
            let dy_sweep = -(shift_b - shift_a) * inv_c;
            let swept = sweep_region_y(&mapped_a, dy_sweep)?;
            let sw_box = rect_region_poly(x_lo, sy0, x_hi, sy1);
            let s_clip = swept.intersection(&sw_box).map_err(|_| ())?;
            if !s_clip.is_empty() {
                ball_reg = Some(match ball_reg {
                    None => s_clip,
                    Some(acc) => acc.union(&s_clip).map_err(|_| ())?,
                });
            }
        }
    }
    if let Some(mut br) = ball_reg {
        if let Some(cr) = clip_reg {
            let inv_c = 1.0 / oc.cos_d;
            let shift_a = (z_lo - oc.axis_depth) * oc.sin_d;
            let shift_b = (z_hi - oc.axis_depth) * oc.sin_d;
            let flip_w = inv_c < 0.0;
            let cr_a = Region::new(
                cr.loops()
                    .iter()
                    .map(|lp| {
                        let mut pts: Vec<P2> = lp
                            .iter()
                            .map(|pt| P2::new(pt.x, (pt.y - shift_a) * inv_c))
                            .collect();
                        if flip_w {
                            pts.reverse();
                        }
                        pts
                    })
                    .collect(),
            );
            let cr_swept = sweep_region_y(&cr_a, -(shift_b - shift_a) * inv_c)?;
            br = br.intersection(&cr_swept).map_err(|_| ())?;
        }
        if !br.is_empty() {
            return Ok(Some(br));
        }
    }
    Ok(None)
}

/// R21-P1-01 / R22-P2-02: Exact closed-form 2D target-plane slice of a general-angle oblique
/// stationary `Tip::Ball` plunge (hemisphere sphere circle + affine cylindrical shank) clipped to
/// `[x_lo, x_hi] × [y_lo, y_hi]` and optional source-frame `clip_reg`. Zero X/Y sampling — catches
/// even `0.002 mm` tangent circles right at the critical depth!
#[cfg(test)]
pub(crate) fn oblique_ball_slice_region(
    oc: crate::cmd::cam_field::ObliqueCut,
    zm: f64,
    x_lo: f64,
    x_hi: f64,
    y_lo: f64,
    y_hi: f64,
    clip_reg: Option<&Region>,
) -> std::result::Result<Option<Region>, ()> {
    oblique_ball_slab_region(oc, zm, zm, x_lo, x_hi, y_lo, y_hi, clip_reg, false)
}


/// R28-P2-01: Instrumented attachment verification statistics (actual Phase-1 graph builds,
/// structural nodes allocated, raw cells reconstructed, and sparse target cells stored).
#[cfg(test)]
#[derive(Default, Clone, Copy, Debug)]
pub(crate) struct AttachmentStats {
    pub graph_builds: usize,
    pub raw_cells_reconstructed: usize,
    pub structural_nodes: usize,
    pub stored_target_cells: usize,
    pub unwitnessed_components_entered: usize,
    pub outward_inner_portals_tested: usize,
    pub outward_inner_portals_rejected: usize,
    pub oblique_arc_obstacles_processed: usize,
    pub oblique_arc_eroded_applied: usize,
    pub oblique_arc_inner_applied: usize,
    pub oblique_arc_outer_applied: usize,
    pub partial_obs_recovered: usize,
    pub orth_flat_obs_recovered: usize,
    pub orth_reg_obs_recovered: usize,
    pub gen_quad_obs_recovered: usize,
    pub stationary_ball_obs_recovered: usize,
    pub rotary_collapsed_tri_rejected: usize,
    pub flat_collapsed_cad_rejected: usize,
    pub vertical_landing_rejected: usize,
    pub step_m_seam_void_rejected: usize,
}

#[cfg(not(test))]
#[allow(dead_code)]
#[derive(Default, Clone, Copy, Debug)]
struct AttachmentStats {
    graph_builds: usize,
    raw_cells_reconstructed: usize,
    structural_nodes: usize,
    stored_target_cells: usize,
    unwitnessed_components_entered: usize,
    outward_inner_portals_tested: usize,
    outward_inner_portals_rejected: usize,
    oblique_arc_obstacles_processed: usize,
    oblique_arc_eroded_applied: usize,
    oblique_arc_inner_applied: usize,
    oblique_arc_outer_applied: usize,
    partial_obs_recovered: usize,
    orth_flat_obs_recovered: usize,
    orth_reg_obs_recovered: usize,
    gen_quad_obs_recovered: usize,
    stationary_ball_obs_recovered: usize,
    rotary_collapsed_tri_rejected: usize,
    flat_collapsed_cad_rejected: usize,
    vertical_landing_rejected: usize,
    step_m_seam_void_rejected: usize,
}

enum TargetQuery<'a> {
    /// R26-P1-03: Sparse cell index list (`O(|comp_cells|)` instead of dense `nx * ny` per island!).
    FlatComponent {
        cells: Vec<usize>,
        region: &'a Region,
        bands: RegionBands,
        blank_thick: f64,
    },
    RotaryWitnessed {
        spans: &'a [Vec<WitnessedSpan>],
        mesh: Option<&'a RotaryMeshTarget>,
    },
    #[cfg(test)]
    BareIntervals(&'a [Vec<(f64, f64)>]),
    #[cfg(test)]
    SliceProbe {
        ci: usize,
        cj: usize,
        za: f64,
        zb: f64,
        out: std::cell::RefCell<Option<(Option<Region>, Option<Region>, Option<Region>)>>,
    },
}

#[cfg(test)]
pub(crate) fn test_cell_raw_slices(
    stock_after: &StockModel,
    is_rotary: bool,
    ci: usize,
    cj: usize,
    za: f64,
    zb: f64,
) -> (Option<Region>, Option<Region>, Option<Region>, AttachmentStats) {
    let mut stats = AttachmentStats::default();
    let queries = [TargetQuery::SliceProbe {
        ci,
        cj,
        za,
        zb,
        out: std::cell::RefCell::new(None),
    }];
    let _ = stock_queries_attachment(stock_after, &queries, is_rotary, Some(&mut stats));
    let [TargetQuery::SliceProbe { out, .. }] = queries else {
        unreachable!()
    };
    let (e, i, o) = out.into_inner().unwrap_or((None, None, None));
    (e, i, o, stats)
}

#[cfg(test)]
pub(crate) fn stock_witnessed_intervals_attachment(
    stock_after: &StockModel,
    target_witnessed: &[Vec<WitnessedSpan>],
    is_rotary: bool,
) -> Attachment {
    stock_queries_attachment(
        stock_after,
        &[TargetQuery::RotaryWitnessed { spans: target_witnessed, mesh: None }],
        is_rotary,
        None,
    )
}

/// R28-P0-02: Full rotary mesh attachment check retaining the spatial triangle index for reverse
/// stock-to-CAD ray attribution of unmatched raw fragments between witness rays!
#[cfg(test)]
pub(crate) fn stock_rotary_mesh_attachment(
    stock_after: &StockModel,
    turned: &[[[f64; 3]; 3]],
    is_rotary: bool,
) -> Attachment {
    stock_rotary_mesh_attachment_inner(stock_after, turned, is_rotary).0
}

#[cfg(test)]
pub(crate) fn stock_rotary_mesh_attachment_with_stats(
    stock_after: &StockModel,
    turned: &[[[f64; 3]; 3]],
    is_rotary: bool,
) -> (Attachment, AttachmentStats) {
    stock_rotary_mesh_attachment_inner(stock_after, turned, is_rotary)
}

#[cfg(test)]
fn stock_rotary_mesh_attachment_inner(
    stock_after: &StockModel,
    turned: &[[[f64; 3]; 3]],
    is_rotary: bool,
) -> (Attachment, AttachmentStats) {
    let mut stats = AttachmentStats::default();
    let f = stock_after.field();
    let target = slice_solid_target_checked(turned, f.width, f.height, f.stock, f.nx, f.ny);
    if target.ambig_cells > 0 {
        return (
            Attachment::Indeterminate(format!(
                "rotary target mesh hit persistent ambiguity or non-manifold topology in {} shell/cell(s)",
                target.ambig_cells
            )),
            stats,
        );
    }
    if !target.witnessed.iter().any(|v| !v.is_empty()) {
        return (
            Attachment::Indeterminate("rotary target mesh produced an empty attachment footprint".to_string()),
            stats,
        );
    }
    let att = stock_queries_attachment(
        stock_after,
        &[TargetQuery::RotaryWitnessed { spans: &target.witnessed, mesh: Some(&target) }],
        is_rotary,
        Some(&mut stats),
    );
    (att, stats)
}

#[cfg(test)]
pub(crate) fn stock_intervals_attachment(
    stock_after: &StockModel,
    target_intervals: &[Vec<(f64, f64)>],
    is_rotary: bool,
) -> Attachment {
    stock_queries_attachment(stock_after, &[TargetQuery::BareIntervals(target_intervals)], is_rotary, None)
}

fn capsule_line_chord(a: [f64; 2], b: [f64; 2], r: f64, u_e: f64, seg_lo: f64, seg_hi: f64, horizontal: bool) -> Option<(f64, f64)> {
        // R41-P1-03: Canonicalize endpoint order for exact bit-for-bit direction symmetry,
        // and only use the parallel-line shortcut when `du == 0.0` (exact zero transverse delta)!
        let (p0, p1) = if a[0] < b[0] || (a[0] == b[0] && a[1] <= b[1]) { (a, b) } else { (b, a) };
        let (ua, va, ub, vb) = if horizontal { (p0[0], p0[1], p1[0], p1[1]) } else { (p0[1], p0[0], p1[1], p1[0]) };
        let mut vmin = f64::INFINITY;
        let mut vmax = f64::NEG_INFINITY;
        let da = (ua - u_e).abs();
        if da < r {
            let h = (r * r - da * da).max(0.0).sqrt();
            vmin = vmin.min(va - h);
            vmax = vmax.max(va + h);
        }
        let db = (ub - u_e).abs();
        if db < r {
            let h = (r * r - db * db).max(0.0).sqrt();
            vmin = vmin.min(vb - h);
            vmax = vmax.max(vb + h);
        }
        let du = ub - ua;
        let dv = vb - va;
        let len = du.hypot(dv);
        if len > 0.0 {
            if du == 0.0 {
                if da < r {
                    let h = (r * r - da * da).max(0.0).sqrt();
                    vmin = vmin.min(va.min(vb) - h);
                    vmax = vmax.max(va.max(vb) + h);
                }
            } else {
                let nu = -dv / len;
                let nv = du / len;
                for sign in [-1.0_f64, 1.0_f64] {
                    let t = (u_e - (ua + sign * r * nu)) / du;
                    if t.is_finite() && (0.0..=1.0).contains(&t) {
                        let v_hit = va + sign * r * nv + t * dv;
                        vmin = vmin.min(v_hit);
                        vmax = vmax.max(v_hit);
                    }
                }
            }
        }
        let lo = vmin.max(seg_lo);
        let hi = vmax.min(seg_hi);
        (hi > lo + 1e-9).then_some((lo, hi))
    }

#[cfg(test)]
pub(crate) fn test_capsule_line_chord(
    a: [f64; 2],
    b: [f64; 2],
    r: f64,
    u_e: f64,
    seg_lo: f64,
    seg_hi: f64,
    horizontal: bool,
) -> Option<(f64, f64)> {
    capsule_line_chord(a, b, r, u_e, seg_lo, seg_hi, horizontal)
}

fn region_line_chords(reg: &Region, u_e: f64, seg_lo: f64, seg_hi: f64, horizontal: bool, out: &mut Vec<(f64, f64)>) {
        let mut xs: Vec<f64> = Vec::new();
        for lp in reg.loops() {
            let n = lp.len();
            if n < 2 {
                continue;
            }
            for i in 0..n {
                let p = lp[i];
                let q = lp[(i + 1) % n];
                let (u0, v0, u1, v1) = if horizontal { (p.x, p.y, q.x, q.y) } else { (p.y, p.x, q.y, q.x) };
                if (u0 <= u_e && u1 > u_e) || (u1 <= u_e && u0 > u_e) {
                    let t = (u_e - u0) / (u1 - u0);
                    xs.push(v0 + t * (v1 - v0));
                }
            }
        }
        if xs.len() < 2 {
            return;
        }
        xs.sort_by(|a, b| a.total_cmp(b));
        for pair in xs.chunks_exact(2) {
            let lo = pair[0].max(seg_lo);
            let hi = pair[1].min(seg_hi);
            if hi > lo + 1e-9 {
                out.push((lo, hi));
            }
        }
}

    // R18-P1-01, R19-P1-01, R21-P1-01 & R21-P1-02: Exact 1D intersection chords of an `ObliqueCut`
    // on target plane `d_t == zm` with line `u == u_e`, returning `Err(())` if any subdivision
    // budget is exceeded (failing closed as `Attachment::Indeterminate`!).
fn oblique_cut_line_chords_fn(
    clip_regions: &[Region],
    oc: crate::cmd::cam_field::ObliqueCut,
    zm: f64,
    u_e: f64,
    seg_lo: f64,
    seg_hi: f64,
    horizontal: bool,
    x_half_pad: f64,
    out: &mut Vec<(f64, f64)>,
) -> std::result::Result<(), ()> {
        let cut = oc.cut;
        let x_pad_r = x_half_pad.max(0.0) + cut.chord_err.max(0.0);
        let r_pad = cut.radius + x_pad_r;
        let clip_reg = cut.clip_idx.and_then(|ci| clip_regions.get(ci));
        // R20-P1-01 & R26-P0-03: Exact unconstrained quadratic solution for `|a + t*(b - a) - (px, py)| <= R + x_half_pad`
        // with certified radial lower bound `off_lb = (off - x_half_pad).max(0.0)` applied uniformly
        // across Cone, Ball, Bull, and Flat profiles (plus C0 kink knots for unimodal `golden_max`)!
        let eval_src_pt_depth_interval = |px: f64, py: f64| -> Option<(f64, f64)> {
            let dx = cut.b[0] - cut.a[0];
            let dy = cut.b[1] - cut.a[1];
            let l2 = dx * dx + dy * dy;
            if !cut.is_sloping() || l2 <= 1e-12 {
                let off_near = pt_seg_dist_f64([px, py], cut.a, cut.b);
                if off_near > r_pad + 1e-6 {
                    return None;
                }
                let off_lb = (off_near - x_pad_r).max(0.0);
                let rise = cut.tip.rise(off_lb.min(cut.radius));
                let (d_lo, d_hi) = if cut.flipped {
                    (cut.d_lo_a.min(cut.d_lo_b) + rise, cut.d_hi_a.max(cut.d_hi_b))
                } else {
                    (cut.d_lo_a.min(cut.d_lo_b), cut.d_hi_a.max(cut.d_hi_b) - rise)
                };
                return (d_hi > d_lo + 1e-6).then_some((d_lo, d_hi));
            }
            let rx = cut.a[0] - px;
            let ry = cut.a[1] - py;
            let hb = rx * dx + ry * dy;
            let r_tol = r_pad + 1e-6;
            let c_q = rx * rx + ry * ry - r_tol * r_tol;
            let disc = hb * hb - l2 * c_q;
            if disc < 0.0 {
                return None;
            }
            let sd = disc.sqrt();
            let ta = ((-hb - sd) / l2).max(0.0);
            let tb = ((-hb + sd) / l2).min(1.0);
            if tb < ta - 1e-12 {
                return None;
            }
            let tb = tb.max(ta);

            let eval_at = |t: f64| -> (f64, f64) {
                let off = (rx + dx * t).hypot(ry + dy * t);
                let off_lb = (off - x_pad_r).max(0.0);
                let rise = cut.tip.rise(off_lb.min(cut.radius));
                let dl = cut.d_lo_a + (cut.d_lo_b - cut.d_lo_a) * t;
                let dh = cut.d_hi_a + (cut.d_hi_b - cut.d_hi_a) * t;
                if cut.flipped { (dl + rise, dh) } else { (dl, dh - rise) }
            };

            if matches!(cut.tip, crate::cmd::cam_field::Tip::Flat) {
                let (lo_a, hi_a) = eval_at(ta);
                let (lo_b, hi_b) = eval_at(tb);
                let best_lo = lo_a.min(lo_b);
                let best_hi = hi_a.max(hi_b);
                return (best_hi > best_lo + 1e-6).then_some((best_lo, best_hi));
            }

            let mut knots: Vec<f64> = vec![ta, tb];
            let mut push_r_knots = |rk: f64| {
                if rk > 1e-9 && rk < r_pad - 1e-6 {
                    let cw_k = rx * rx + ry * ry - rk * rk;
                    let dw = hb * hb - l2 * cw_k;
                    if dw > 0.0 {
                        let sdw = dw.sqrt();
                        for tk in [(-hb - sdw) / l2, (-hb + sdw) / l2] {
                            if tk > ta + 1e-9 && tk < tb - 1e-9 {
                                knots.push(tk);
                            }
                        }
                    }
                }
            };
            if x_pad_r > 1e-9 {
                push_r_knots(x_pad_r);
            }
            if let crate::cmd::cam_field::Tip::Cone(cone) = cut.tip
                && cone.cot > 1e-9
            {
                let waist_r = cone.tip_radius + cone.waist_rise / cone.cot + x_pad_r;
                push_r_knots(waist_r);
                if cone.tip_radius > 1e-9 {
                    push_r_knots(cone.tip_radius + x_pad_r);
                }
            }
            if let crate::cmd::cam_field::Tip::Bull(bull) = cut.tip
                && bull.flat_radius > 1e-9
            {
                push_r_knots(bull.flat_radius + x_pad_r);
            }
            knots.sort_by(|u, v| u.total_cmp(v));

            let golden_max = |mut u: f64, mut v: f64, f: &dyn Fn(f64) -> f64| -> f64 {
                let mut best = f(u).max(f(v));
                if v - u <= 1e-11 {
                    return best;
                }
                const INV_PHI: f64 = 0.618_033_988_749_894_9;
                const INV_PHI2: f64 = 0.381_966_011_250_105_1;
                let mut c = u + INV_PHI2 * (v - u);
                let mut d = u + INV_PHI * (v - u);
                let mut fc = f(c);
                let mut fd = f(d);
                best = best.max(fc).max(fd);
                for _ in 0..40 {
                    if fc < fd {
                        u = c;
                        c = d;
                        fc = fd;
                        d = u + INV_PHI * (v - u);
                        fd = f(d);
                        best = best.max(fd);
                    } else {
                        v = d;
                        d = c;
                        fd = fc;
                        c = u + INV_PHI2 * (v - u);
                        fc = f(c);
                        best = best.max(fc);
                    }
                }
                best.max(f(0.5 * (u + v)))
            };

            let mut best_lo = f64::INFINITY;
            let mut best_hi = f64::NEG_INFINITY;
            for w in knots.windows(2) {
                let (u, v) = (w[0], w[1]);
                if cut.flipped {
                    let piece_lo = -golden_max(u, v, &|t| -eval_at(t).0);
                    let piece_hi = eval_at(u).1.max(eval_at(v).1);
                    if piece_hi > piece_lo + 1e-6 {
                        best_lo = best_lo.min(piece_lo);
                        best_hi = best_hi.max(piece_hi);
                    }
                } else {
                    let piece_lo = eval_at(u).0.min(eval_at(v).0);
                    let piece_hi = golden_max(u, v, &|t| eval_at(t).1);
                    if piece_hi > piece_lo + 1e-6 {
                        best_lo = best_lo.min(piece_lo);
                        best_hi = best_hi.max(piece_hi);
                    }
                }
            }
            (best_hi > best_lo + 1e-6).then_some((best_lo, best_hi))
        };

        if oc.cos_d.abs() <= 1e-6 {
            if oc.sin_d.abs() <= 1e-9 {
                return Ok(());
            }
            // Exact 90° / 270° orthogonal slice: `y_src` is constant on plane `zm`.
            let y_src = (zm - oc.axis_depth) * oc.sin_d;
            if horizontal {
                if let Some(cr) = clip_reg
                    && !cr.contains(P2::new(u_e, y_src))
                {
                    return Ok(());
                }
                if let Some((eff_lo, eff_hi)) = eval_src_pt_depth_interval(u_e, y_src) {
                    let ya = (oc.axis_depth - eff_hi) / oc.sin_d;
                    let yb = (oc.axis_depth - eff_lo) / oc.sin_d;
                    let lo = ya.min(yb).max(seg_lo);
                    let hi = ya.max(yb).min(seg_hi);
                    if hi > lo + 1e-9 {
                        out.push((lo, hi));
                    }
                }
            } else {
                let d_src = oc.axis_depth - u_e * oc.sin_d;
                let mut pcs: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
                cut.try_slice_at_depth_pieces(d_src, &mut pcs)?;
                for (p0, p1, r_eff) in pcs {
                    if let Some((c0, c1)) = capsule_line_chord(p0, p1, r_eff, y_src, seg_lo, seg_hi, false) {
                        if let Some(cr) = clip_reg {
                            region_line_chords(cr, y_src, c0, c1, false, out);
                        } else {
                            out.push((c0, c1));
                        }
                    }
                }
            }
            return Ok(());
        } else if oc.sin_d.abs() > 1e-9 {
            // Exact general-angle oblique slice: ZERO bounding-box inflation, exact profile!
            if horizontal {
                let Some((ys_lo, ys_hi)) = capsule_line_chord(cut.a, cut.b, r_pad, u_e, -1e9, 1e9, true) else {
                    return Ok(());
                };
                let mut ys_spans: Vec<(f64, f64)> = Vec::new();
                if let Some(cr) = clip_reg {
                    region_line_chords(cr, u_e, ys_lo, ys_hi, true, &mut ys_spans);
                } else {
                    ys_spans.push((ys_lo, ys_hi));
                }
                let (d_lo, d_hi) = cut.depth_envelope();
                let y_slab_a = (oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d - d_hi) / oc.sin_d;
                let y_slab_b = (oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d - d_lo) / oc.sin_d;
                let y_slab_lo = y_slab_a.min(y_slab_b);
                let y_slab_hi = y_slab_a.max(y_slab_b);
                let flat_const = matches!(cut.tip, crate::cmd::cam_field::Tip::Flat) && !cut.is_sloping();
                for (ysa, ysb) in ys_spans {
                    let ta = (ysa - (zm - oc.axis_depth) * oc.sin_d) / oc.cos_d;
                    let tb = (ysb - (zm - oc.axis_depth) * oc.sin_d) / oc.cos_d;
                    let lo = ta.min(tb).max(y_slab_lo).max(seg_lo);
                    let hi = ta.max(tb).min(y_slab_hi).min(seg_hi);
                    if hi <= lo + 1e-9 {
                        continue;
                    }
                    if flat_const {
                        out.push((lo, hi));
                    } else if let crate::cmd::cam_field::Tip::Ball(ball) = cut.tip
                        && !cut.is_sloping()
                        && x_pad_r <= 1e-9
                    {
                        // R21-P1-01: Exact closed-form 3D sphere + horizontal-cylinder + vertical-shank
                        // intersection on line `(x = u_e, d_t = zm)` — ZERO sampling, exact to ~1e-12 mm
                        // even on 0.002 mm near-tangent oblique ball chords!
                        let r = ball.radius;
                        let d_c = if cut.flipped { d_lo + r } else { d_hi - r };
                        let d_off = oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d;
                        let y_off = (zm - oc.axis_depth) * oc.sin_d;
                        let y_dc = (d_off - d_c) / oc.sin_d;
                        // Half-space of `y_t` where point lies on the hemisphere side of `d_c`:
                        let clip_hemi_side = |a: f64, b: f64| -> Option<(f64, f64)> {
                            // `d_src(y_t) = d_off - y_t * sin_d`
                            // non-flipped: `d_src >= d_c` <=> `y_t * sin_d <= d_off - d_c`
                            // flipped:     `d_src <= d_c` <=> `y_t * sin_d >= d_off - d_c`
                            let want_le = (!cut.flipped && oc.sin_d > 0.0) || (cut.flipped && oc.sin_d < 0.0);
                            let (c0, c1) = if want_le {
                                (a.max(lo), b.min(y_dc).min(hi))
                            } else {
                                (a.max(y_dc).max(lo), b.min(hi))
                            };
                            (c1 > c0 + 1e-9).then_some((c0, c1))
                        };
                        let mut pieces_y: Vec<(f64, f64)> = Vec::new();
                        // 1. Cylindrical shank part (`d_src in [d_lo, d_c]` or `[d_c, d_hi]`):
                        let (shank_lo_d, shank_hi_d) = if cut.flipped { (d_c, d_hi) } else { (d_lo, d_c) };
                        if shank_hi_d > shank_lo_d + 1e-9 {
                            let s_a = (d_off - shank_hi_d) / oc.sin_d;
                            let s_b = (d_off - shank_lo_d) / oc.sin_d;
                            let c0 = s_a.min(s_b).max(lo);
                            let c1 = s_a.max(s_b).min(hi);
                            if c1 > c0 + 1e-9 {
                                pieces_y.push((c0, c1));
                            }
                        }
                        // 2. Endpoint hemisphere spheres at `cut.a` and `cut.b`:
                        for pt in [cut.a, cut.b] {
                            let yc_t = pt[1] * oc.cos_d - (d_c - oc.axis_depth) * oc.sin_d;
                            let dc_t = oc.axis_depth + (d_c - oc.axis_depth) * oc.cos_d + pt[1] * oc.sin_d;
                            let dx = u_e - pt[0];
                            let dz = zm - dc_t;
                            let rem2 = r * r - dx * dx - dz * dz;
                            if rem2 > 0.0 {
                                let dy = rem2.sqrt();
                                if let Some(iv) = clip_hemi_side(yc_t - dy, yc_t + dy) {
                                    pieces_y.push(iv);
                                }
                            }
                        }
                        // 3. Connecting horizontal half-cylinder between `cut.a` and `cut.b`:
                        let seg_dx = cut.b[0] - cut.a[0];
                        let seg_dy = cut.b[1] - cut.a[1];
                        let seg_len = seg_dx.hypot(seg_dy);
                        if seg_len > 1e-7 {
                            let tx = seg_dx / seg_len;
                            let ty = seg_dy / seg_len;
                            let ux = u_e - cut.a[0];
                            let y0_rel = y_off - cut.a[1];
                            let s0 = ux * tx + y0_rel * ty;
                            let s1 = oc.cos_d * ty;
                            let w0 = -ux * ty + y0_rel * tx;
                            let w1 = oc.cos_d * tx;
                            let v0 = d_off - d_c;
                            let v1 = -oc.sin_d;
                            let aq = w1 * w1 + v1 * v1;
                            let hbq = w0 * w1 + v0 * v1;
                            let cq = w0 * w0 + v0 * v0 - r * r;
                            if aq > 1e-12 {
                                let disc = hbq * hbq - aq * cq;
                                if disc > 0.0 {
                                    let sd = disc.sqrt();
                                    let mut y0 = (-hbq - sd) / aq;
                                    let mut y1 = (-hbq + sd) / aq;
                                    // Clip to `s(y_t) in [0, seg_len]`:
                                    if s1.abs() <= 1e-12 {
                                        if s0 < -1e-7 || s0 > seg_len + 1e-7 {
                                            y1 = y0 - 1.0;
                                        }
                                    } else {
                                        let r0 = -s0 / s1;
                                        let r1 = (seg_len - s0) / s1;
                                        y0 = y0.max(r0.min(r1));
                                        y1 = y1.min(r0.max(r1));
                                    }
                                    if y1 > y0 + 1e-9
                                        && let Some(iv) = clip_hemi_side(y0, y1)
                                    {
                                        pieces_y.push(iv);
                                    }
                                }
                            }
                        }
                        pieces_y.sort_by(|a, b| a.0.total_cmp(&b.0));
                        for (a, b) in pieces_y {
                            if let Some(last) = out.last_mut()
                                && a <= last.1 + 1e-7
                            {
                                last.1 = last.1.max(b);
                            } else {
                                out.push((a, b));
                            }
                        }
                    } else {
                        // R21-P1-01: Certified budget-checked subdivision (NO silent `.clamp(16, 1024)`!)
                        // with golden-section maximum probe on every sub-interval so tangent slivers
                        // cannot hide between endpoints; returns `Err(())` -> `Indeterminate` on overflow!
                        const MAX_OBLIQUE_SUBDIV: usize = 4096;
                        let margin_y = |yt: f64| -> f64 {
                            let ys = yt * oc.cos_d + (zm - oc.axis_depth) * oc.sin_d;
                            let ds = oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d - yt * oc.sin_d;
                            match eval_src_pt_depth_interval(u_e, ys) {
                                Some((elo, ehi)) => (ehi - ds).min(ds - elo),
                                None => -1.0,
                            }
                        };
                        let is_active_y = |yt: f64| -> bool { margin_y(yt) >= -1e-6 };
                        let bisect_edge = |mut a: f64, mut b: f64, a_active: bool| -> f64 {
                            for _ in 0..20 {
                                let m = 0.5 * (a + b);
                                if is_active_y(m) == a_active {
                                    a = m;
                                } else {
                                    b = m;
                                }
                            }
                            0.5 * (a + b)
                        };
                        let n_f = ((hi - lo) / 0.02).ceil();
                        if !n_f.is_finite() || n_f > MAX_OBLIQUE_SUBDIV as f64 {
                            return Err(());
                        }
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let n_sub = (n_f as usize).max(16);
                        let mut run_lo: Option<f64> = None;
                        let mut prev_y = lo;
                        let mut prev_act = is_active_y(lo);
                        if prev_act {
                            run_lo = Some(lo);
                        }
                        for k in 1..=n_sub {
                            let y1 = lo + (hi - lo) * (k as f64) / (n_sub as f64);
                            let act1 = is_active_y(y1);
                            if prev_act && act1 {
                                // Stay inside active chord.
                            } else if !prev_act && !act1 {
                                // Golden-section probe inside `[prev_y, y1]` to catch narrow interior peaks!
                                let (mut ga, mut gb) = (prev_y, y1);
                                let mut best_y = 0.5 * (ga + gb);
                                let mut best_m = margin_y(best_y);
                                if best_m < -1e-6 {
                                    const INV_PHI: f64 = 0.618_033_988_749_894_9;
                                    const INV_PHI2: f64 = 0.381_966_011_250_105_1;
                                    let mut c = ga + INV_PHI2 * (gb - ga);
                                    let mut d = ga + INV_PHI * (gb - ga);
                                    let mut fc = margin_y(c);
                                    let mut fd = margin_y(d);
                                    for _ in 0..16 {
                                        if fc < fd {
                                            ga = c;
                                            c = d;
                                            fc = fd;
                                            d = ga + INV_PHI * (gb - ga);
                                            fd = margin_y(d);
                                        } else {
                                            gb = d;
                                            d = c;
                                            fd = fc;
                                            c = ga + INV_PHI2 * (gb - ga);
                                            fc = margin_y(c);
                                        }
                                        if fc > best_m {
                                            best_m = fc;
                                            best_y = c;
                                        }
                                        if fd > best_m {
                                            best_m = fd;
                                            best_y = d;
                                        }
                                        if best_m >= -1e-6 {
                                            break;
                                        }
                                    }
                                }
                                if best_m >= -1e-6 {
                                    let rl = bisect_edge(prev_y, best_y, false);
                                    let rr = bisect_edge(best_y, y1, true);
                                    if rr > rl + 1e-9 {
                                        out.push((rl, rr));
                                    }
                                }
                            } else if !prev_act && act1 {
                                run_lo = Some(bisect_edge(prev_y, y1, false));
                            } else if prev_act && !act1 {
                                let rr = bisect_edge(prev_y, y1, true);
                                if let Some(rl) = run_lo.take()
                                    && rr > rl + 1e-9
                                {
                                    out.push((rl, rr));
                                }
                            }
                            prev_y = y1;
                            prev_act = act1;
                        }
                        if let Some(rl) = run_lo
                            && hi > rl + 1e-9
                        {
                            out.push((rl, hi));
                        }
                    }
                }
            } else {
                let y_src = u_e * oc.cos_d + (zm - oc.axis_depth) * oc.sin_d;
                let d_src = oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d - u_e * oc.sin_d;
                let mut pcs: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
                cut.try_slice_at_depth_pieces(d_src, &mut pcs)?;
                for (p0, p1, r_eff) in pcs {
                    if let Some((c0, c1)) = capsule_line_chord(p0, p1, r_eff, y_src, seg_lo, seg_hi, false) {
                        if let Some(cr) = clip_reg {
                            region_line_chords(cr, y_src, c0, c1, false, out);
                        } else {
                            out.push((c0, c1));
                        }
                    }
                }
            }
        }
        Ok(())
}

/// R28-P2-03: Direct test hook into the exact production `oblique_cut_line_chords_fn`!
#[cfg(test)]
pub(crate) fn test_oblique_cut_line_chords(
    clip_regions: &[Region],
    oc: crate::cmd::cam_field::ObliqueCut,
    zm: f64,
    u_e: f64,
    seg_lo: f64,
    seg_hi: f64,
    horizontal: bool,
    x_half_pad: f64,
) -> std::result::Result<Vec<(f64, f64)>, ()> {
    let mut out = Vec::new();
    oblique_cut_line_chords_fn(clip_regions, oc, zm, u_e, seg_lo, seg_hi, horizontal, x_half_pad, &mut out)?;
    Ok(out)
}

/// Preserve physical slab edges when the intersection is known without a
/// Boolean. In particular, a rotated blank can touch a rectangular target
/// along one edge and have non-micron Y endpoints on the other two.
fn unrounded_flat_intersection(work: &Region, cad: &Region) -> Option<Region> {
    if poly_covered_by_region_f64(work, cad) {
        return Some(work.clone());
    }
    // Bounds intersection is only an upper bound until BOTH operands cover
    // it. Limit this second check to quadrilaterals (no holes or islands).
    if !matches!(work.loops(), [lp] if lp.len() == 4)
        || !matches!(cad.loops(), [lp] if lp.len() == 4)
    {
        return None;
    }
    let (a, b) = (work.bounds()?, cad.bounds()?);
    let (x0, x1) = (a.min.x.max(b.min.x), a.max.x.min(b.max.x));
    let (y0, y1) = (a.min.y.max(b.min.y), a.max.y.min(b.max.y));
    if x0 >= x1 || y0 >= y1 {
        return None;
    }
    let overlap = rect_region_poly(x0, y0, x1, y1);
    (poly_covered_by_region_f64(&overlap, work) && poly_covered_by_region_f64(&overlap, cad))
        .then_some(overlap)
}

/// Cover the actual intersection in the input coordinate system. Between
/// consecutive vertex Xs, even-odd spans of either polygon are trapezoids
/// (including holes). Intersect each pair by taking max(lower), min(upper).
/// Break at line crossings for tightness. On each substrip even a misplaced
/// crossing can only enlarge the cover: either lower line is a lower bound,
/// and either upper line an upper bound throughout. Never discard a piece
/// because Region::new normalized away a tiny loop.
fn certify_flat_overlap(work: &Region, cad: &Region, mut prove: impl FnMut(&Region) -> bool) -> bool {
    let (Some(a), Some(b)) = (work.bounds(), cad.bounds()) else { return false };
    let left = a.min.x.max(b.min.x);
    let right = a.max.x.min(b.max.x);
    if left >= right {
        return false;
    }
    let mut xs = vec![left, right];
    let mut edges = [Vec::new(), Vec::new()];
    for (list, reg) in edges.iter_mut().zip([work, cad]) {
        for lp in reg.loops() {
            for (&p, &q) in lp.iter().zip(lp.iter().cycle().skip(1)) {
                if !p.x.is_finite() || !p.y.is_finite() {
                    return false;
                }
                if left < p.x && p.x < right {
                    xs.push(p.x);
                }
                let (l, r) = if p.x < q.x { (p, q) } else { (q, p) };
                if l.x < r.x && r.x > left && l.x < right {
                    list.push((l, r));
                }
            }
        }
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup();
    if xs.len() > 4096 {
        return false;
    }
    let mut certified = 0;
    let mut spans: [Vec<[f64; 2]>; 2] = [Vec::new(), Vec::new()];
    for strip in xs.windows(2) {
        let (x0, x1) = (strip[0], strip[1]);
        for (lines, list) in spans.iter_mut().zip(&edges) {
            lines.clear();
            for &(p, q) in list {
                if p.x <= x0 && q.x >= x1 {
                    let y = |x: f64| p.y + (q.y - p.y) * ((x - p.x) / (q.x - p.x));
                    lines.push([y(x0), y(x1)]);
                }
            }
            lines.sort_by(|u, v| (u[0] + u[1]).total_cmp(&(v[0] + v[1])));
            if lines.len() % 2 != 0 || lines.windows(2).any(|w| w[0][0] > w[1][0] + 1e-10 || w[0][1] > w[1][1] + 1e-10) {
                return false;
            }
        }
        for wa in spans[0].chunks_exact(2) {
            for ca in spans[1].chunks_exact(2) {
                let lines = [wa[0], ca[0], wa[1], ca[1]];
                let mut cuts = vec![0.0, 1.0];
                for i in 0..4 {
                    for j in 0..i {
                        let d = lines[i][0] - lines[j][0];
                        let e = lines[i][1] - lines[j][1];
                        if (d < 0.0 && e > 0.0) || (d > 0.0 && e < 0.0) {
                            cuts.push(d / (d - e));
                        }
                    }
                }
                cuts.sort_by(f64::total_cmp);
                cuts.dedup();
                for interval in cuts.windows(2) {
                    let (s, t) = (interval[0], interval[1]);
                    let m = (s + t) * 0.5;
                    let y = |i: usize, u: f64| lines[i][0] + u * (lines[i][1] - lines[i][0]);
                    let lo = if y(0, m) > y(1, m) { 0 } else { 1 };
                    let hi = if y(2, m) < y(3, m) { 2 } else { 3 };
                    let pad = 1e-10 + 32.0 * f64::EPSILON * lines.iter().flatten().fold(0.0_f64, |v, u| v.max(u.abs()));
                    // Clip the interval against the (outward padded) linear
                    // gap. A point contact at one end must not extend the
                    // residual all the way to the opposite end of this strip.
                    let gs = y(hi, s) - y(lo, s) + pad;
                    let gt = y(hi, t) - y(lo, t) + pad;
                    if gs < 0.0 && gt < 0.0 {
                        continue;
                    }
                    let s = if gs < 0.0 { s + (t - s) * (gs / (gs - gt)) } else { s };
                    let t = if gt < 0.0 { t - (t - s) * (gt / (gt - gs)) } else { t };
                    let (l, r) = (x0 + (x1 - x0) * s, x0 + (x1 - x0) * t);
                    let (ls, lt, hs, ht) = (y(lo, s), y(lo, t), y(hi, s), y(hi, t));
                    // A nearly empty or vertical strip still needs a proof.
                    let mut piece = Region::new(vec![vec![
                        P2::new(l, ls - pad),
                        P2::new(r, lt - pad),
                        P2::new(r, ht.max(lt) + pad),
                        P2::new(l, hs.max(ls) + pad),
                    ]]);
                    if piece.is_empty() || r <= l {
                        // Leave enough area for Region::new even if the box
                        // retry below retains just one quadrant at a corner.
                        let p = 0.00005 + pad;
                        piece = rect_region_poly(l - p, ls.min(lt) - p, r + p, hs.max(ht).max(ls).max(lt) + p);
                    }
                    if piece.is_empty() || certified >= 512 {
                        return false;
                    }
                    if !prove(&piece) {
                        // A padded triangle can have a closing edge too short to
                        // represent its swept quad. Retry with a rectangular cover,
                        // keeping the original input bounds at shared cell seams.
                        // The true overlap is inside all three boxes independently.
                        let Some(bb) = piece.bounds() else { return false };
                        let (x0, x1) = (bb.min.x.max(left), bb.max.x.min(right));
                        let (y0, y1) = (bb.min.y.max(a.min.y).max(b.min.y), bb.max.y.min(a.max.y).min(b.max.y));
                        if x0 >= x1 || y0 >= y1 {
                            return false;
                        }
                        let cover = rect_region_poly(x0, y0, x1, y1);
                        if cover.is_empty() || cover.loops() == piece.loops() || !prove(&cover) {
                            return false;
                        }
                    }
                    certified += 1;
                }
            }
        }
    }
    certified > 0
}

/// Every child must be certified and the original must be covered exactly.
/// This fallback only operates on convex pieces from the flat intersection.
fn certify_flat_piece(piece: &Region, mut prove: impl FnMut(&Region) -> bool) -> bool {
    let mut stack = vec![(piece.clone(), 0)];
    let mut remaining = 63;
    while let Some((part, depth)) = stack.pop() {
        if remaining == 0 {
            return false;
        }
        remaining -= 1;
        if prove(&part) {
            continue;
        }
        let Some(b) = part.bounds() else { return false };
        if depth >= 8 {
            return false;
        }
        let x = b.max.x - b.min.x >= b.max.y - b.min.y;
        let mid = if x { (b.min.x + b.max.x) * 0.5 } else { (b.min.y + b.max.y) * 0.5 };
        let Some((u, v)) = split_single_loop_halfplane_f64(&part, x, mid) else { return false };
        if u.is_empty() || v.is_empty() || !poly_covered_by_pair_f64(&part, &u, &v) {
            return false;
        }
        stack.push((u, depth + 1));
        stack.push((v, depth + 1));
    }
    true
}

fn region_exit_only(reg: &Region, bands: &RegionBands, bounds: cam_core::geom::Bounds, v: [f64; 2]) -> bool {
    let y0 = bounds.min.y - 1e-8;
    let y1 = bounds.max.y + 1e-8;
    let mut exit = false;
    let mut check = |(p, q): (P2, P2)| {
        if p.x.max(q.x) < bounds.min.x - 1e-8 || p.x.min(q.x) > bounds.max.x + 1e-8
            || p.y.max(q.y) < y0 || p.y.min(q.y) > y1
        {
            return true;
        }
        exit = true;
        (q.x - p.x) * v[1] - (q.y - p.y) * v[0] < -1e-10
    };
    let all_exit = if let Some(mut edges) = bands.edges_over_y(y0, y1) {
        edges.all(&mut check)
    } else {
        reg.loops().iter().all(|lp| {
            lp.iter().copied().zip(lp.iter().copied().cycle().skip(1)).all(&mut check)
        })
    };
    all_exit && exit
}

fn same_regions(a: &[Region], b: &[Region]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(p, q)| p.loops() == q.loops())
}

// A run is only a request for a stronger, full-span certificate. Preserve
// individual nodes for witness sampling and for retrying failed certificates.
fn extend_flat_run(
    run: &mut std::ops::Range<usize>,
    next: usize,
    anchored: &[bool],
    lo: &[f64],
    hi: &[f64],
    previous: &Region,
    current: &Region,
) -> bool {
    if run.end != next || !anchored[run.start] || !anchored[next]
        || hi[next - 1] != lo[next] || previous.loops() != current.loops()
    {
        return false;
    }
    run.end += 1;
    true
}

// The polygons are XY-only. No depth-dependent decision is stored here.
enum FlatAudit {
    Complete,
    Remainder(Region),
    Whole,
    Collapsed,
}

struct FlatCandidates {
    parts: Vec<Region>,
    audit: FlatAudit,
}

fn flat_candidates(work: &Region, cad: &Region, bands: Option<&RegionBands>) -> std::result::Result<FlatCandidates, &'static str> {
    let uniform = work.bounds().and_then(|b| {
        bands.and_then(|index| index.uniform([b.min.x, b.min.y, b.max.x, b.max.y]))
    });
    if uniform == Some(false) {
        return Ok(FlatCandidates { parts: Vec::new(), audit: FlatAudit::Complete });
    }
    let exact = if uniform == Some(true) {
        Some(work.clone())
    } else {
        unrounded_flat_intersection(work, cad)
    };
    let (inter, audit) = if let Some(inter) = exact {
        (inter, FlatAudit::Complete)
    } else {
        let inter = work.intersection_unsimplified(cad)
            .map_err(|_| "2D intersection failed during outer raw verification")?;
        let audit = if inter.loops() == work.loops() {
            FlatAudit::Complete
        } else if inter.area().abs() <= RAW_AREA_EPS {
            if region_overlaps_region_interior_f64(work, cad) { FlatAudit::Collapsed } else { FlatAudit::Complete }
        } else {
            // Both micron Booleans can drop material. Without a certified
            // partition, the entire unrounded intersection needs a proof.
            match work.difference_unsimplified(&inter) {
                Ok(rem) if poly_covered_by_pair_f64(work, &inter, &rem) => {
                    if region_overlaps_region_interior_f64(&rem, cad) {
                        FlatAudit::Remainder(rem)
                    } else {
                        FlatAudit::Complete
                    }
                }
                _ => FlatAudit::Whole,
            }
        };
        (inter, audit)
    };
    let parts = if inter.area().abs() <= RAW_AREA_EPS {
        Vec::new()
    } else {
        try_split_region_components(&inter).map_err(|_| "orphaned hole loop during outer CAD splitting")?
    };
    Ok(FlatCandidates { parts, audit })
}

fn outer_residual(shape: &Region, anchors: &[Region]) -> std::result::Result<Region, ()> {
    if anchors.is_empty() {
        return Ok(shape.clone());
    }
    let diff = shape.difference_many_unsimplified(anchors).map_err(|_| ())?;
    let mut cover = Vec::with_capacity(anchors.len() + 1);
    if diff.area().abs() > RAW_AREA_EPS {
        cover.push(diff.clone());
    }
    cover.extend_from_slice(anchors);
    // R40-P0-03. Never trust a micron subtraction that lost a wedge.
    Ok(if poly_covered_by_union_f64(shape, &cover) { diff } else { shape.clone() })
}

/// Candidate slabs only. Callers retain their exact overlap predicate.
/// Components of one slab may share identical endpoints.
fn z_candidates(
    lo: &[f64],
    hi: &[f64],
    start: usize,
    end: usize,
    sorted: bool,
    min_hi: f64,
    max_lo: f64,
) -> std::ops::Range<usize> {
    if !sorted || end.saturating_sub(start) < 16 {
        return start..end;
    }
    let first = start + hi[start..end].partition_point(|&h| h < min_hi);
    let last = start + lo[start..end].partition_point(|&l| l <= max_lo);
    first..last.max(first)
}

const JOIN_MM: f64 = 0.25;
const FLOOR_CLEARANCE_MM: f64 = JOIN_MM + 0.010 + 1e-9;

fn stock_queries_attachment(
    stock_after: &StockModel,
    queries: &[TargetQuery<'_>],
    is_rotary: bool,
    stats: Option<&mut AttachmentStats>,
) -> Attachment {
    stock_queries_attachment_ex(stock_after, queries, is_rotary, true, stats, None)
}

fn stock_queries_attachment_ex(
    stock_after: &StockModel,
    queries: &[TargetQuery<'_>],
    is_rotary: bool,
    tailstock_anchored: bool,
    mut stats: Option<&mut AttachmentStats>,
    prefix: Option<&mut PrefixCells>,
) -> Attachment {
    let field = stock_after.field();
    let (nx, ny) = (field.nx, field.ny);
    let n_cells = nx * ny;
    if nx < 3 || ny < 3 || queries.is_empty() {
        return Attachment::Indeterminate("stock planning grid is degenerate or mismatched".to_string());
    }
    for q in queries {
        let (len_ok, any_hit) = match q {
            TargetQuery::FlatComponent { cells, .. } => (cells.iter().all(|&k| k < n_cells), !cells.is_empty()),
            TargetQuery::RotaryWitnessed { spans: w, .. } => (w.len() == n_cells, w.iter().any(|v| !v.is_empty())),
            #[cfg(test)]
            TargetQuery::BareIntervals(iv) => (iv.len() == n_cells, iv.iter().any(|v| !v.is_empty())),
            #[cfg(test)]
            TargetQuery::SliceProbe { ci, cj, .. } => (*ci < nx && *cj < ny, true),
        };
        if !len_ok {
            return Attachment::Indeterminate("stock planning grid is degenerate or mismatched".to_string());
        }
        if !any_hit {
            return Attachment::Indeterminate("intended part geometry produced no samples on the planning grid".to_string());
        }
    }

    const MAT_MIN_MM: f64 = crate::cmd::cam_stock::GONE_MM;

    // R15-P0-01..R18-P1-02: Unified exact analytical obstacle engine (discs, sloping/ball/cone
    // SweptCuts with exact clipped intersection, exact ObliqueCuts & ObliqueRegions at all angles
    // honoring clip_regions, and partial subcell_regions) with tight row-corridor spatial binning,
    // unbounded <= 0.125 mm Z sampling (failing closed on budget overflow), exact 2D dual
    // percolation, and exact shared-boundary chord subtraction!
    let [cw, ch] = field.cell_size();

    // R23-P0-05: Always enforce the exact physical `JOIN_MM` (`0.25 mm`) structural width
    // regardless of grid pitch `cw`/`ch`! Scale the neighborhood reach dynamically so finer grids
    // (e.g. `10.26 mm` blanks or `field_on(0.25)`) produce identical verdicts.
    let half_req = JOIN_MM * 0.5;
    #[allow(clippy::cast_possible_truncation)]
    let reach_x = ((half_req / cw).ceil() as isize).max(1);
    #[allow(clippy::cast_possible_truncation)]
    let reach_y = ((half_req / ch).ceil() as isize).max(1);
    if reach_x > 8 || reach_y > 8 {
        return Attachment::Indeterminate(
            "stock planning grid is too fine for bounded structural neighborhood verification".to_string(),
        );
    }
    let half_fw = field.width * 0.5;
    let half_fh = field.height * 0.5;
    const MAX_Z_SUBDIV_STEPS: usize = 4096;

    let mut obstacles: Vec<ObsEntry> = Vec::with_capacity(
        field.subcell_holes.len()
            + field.subcell_capsules.len()
            + field.oblique_cuts.len()
            + field.subcell_regions.len()
            + field.oblique_regions.len(),
    );
    for &([hx, hy], hr, d_lo, d_hi) in &field.subcell_holes {
        if hr > 1e-6 && d_hi - d_lo > 1e-5 {
            obstacles.push(ObsEntry::Swept(crate::cmd::cam_field::SweptCut::flat_const(
                [hx, hy],
                [hx, hy],
                hr,
                d_lo,
                d_hi,
            )));
        }
    }
    for &cut in &field.subcell_capsules {
        let (lo, hi) = cut.depth_envelope();
        if cut.radius > 1e-6 && hi - lo > 1e-5 {
            obstacles.push(ObsEntry::Swept(cut));
        }
    }
    for &oc in &field.oblique_cuts {
        let (lo, hi) = oc.cut.depth_envelope();
        if oc.cut.radius > 1e-6 && hi - lo > 1e-5 {
            obstacles.push(ObsEntry::Oblique(oc));
        }
    }
    for (idx, (reg, d_lo, d_hi)) in field.subcell_regions.iter().enumerate() {
        if !reg.is_empty() && d_hi - d_lo > 1e-5 {
            obstacles.push(ObsEntry::Region { idx, d_lo: *d_lo, d_hi: *d_hi });
        }
    }
    for (idx, oreg) in field.oblique_regions.iter().enumerate() {
        if !oreg.region.is_empty() && oreg.d_hi - oreg.d_lo > 1e-5 {
            obstacles.push(ObsEntry::ObliqueRegion(idx));
        }
    }
    let has_obstacles = !obstacles.is_empty();
    let top_down = !is_rotary && stock_after.top_down_floor().is_some();

    let pt_seg_dist = pt_seg_dist_f64;
    let seg_box_dist = |a: [f64; 2], b: [f64; 2], cx0: f64, cy0: f64, cx1: f64, cy1: f64| -> f64 {
        let c0 = [a[0].clamp(cx0, cx1), a[1].clamp(cy0, cy1)];
        let c1 = [b[0].clamp(cx0, cx1), b[1].clamp(cy0, cy1)];
        let mut best = (a[0] - c0[0]).hypot(a[1] - c0[1]).min((b[0] - c1[0]).hypot(b[1] - c1[1]));
        if best > 0.0 {
            for q in [[cx0, cy0], [cx1, cy0], [cx0, cy1], [cx1, cy1], [(cx0 + cx1) * 0.5, (cy0 + cy1) * 0.5]] {
                best = best.min(pt_seg_dist(q, a, b));
            }
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let mut t_lo = 0.0_f64;
            let mut t_hi = 1.0_f64;
            let mut hit = true;
            for (p0, d, b0, b1) in [(a[0], dx, cx0, cx1), (a[1], dy, cy0, cy1)] {
                if d.abs() <= 1e-12 {
                    if p0 < b0 || p0 > b1 { hit = false; break; }
                } else {
                    let s1 = (b0 - p0) / d;
                    let s2 = (b1 - p0) / d;
                    t_lo = t_lo.max(s1.min(s2));
                    t_hi = t_hi.min(s1.max(s2));
                    if t_lo > t_hi { hit = false; break; }
                }
            }
            if hit { best = 0.0; }
        }
        best
    };

    let oblique_cut_line_chords = |oc: crate::cmd::cam_field::ObliqueCut,
                                   zm: f64,
                                   u_e: f64,
                                   seg_lo: f64,
                                   seg_hi: f64,
                                   horizontal: bool,
                                   x_half_pad: f64,
                                   out: &mut Vec<(f64, f64)>| -> std::result::Result<(), ()> {
        oblique_cut_line_chords_fn(&field.clip_regions, oc, zm, u_e, seg_lo, seg_hi, horizontal, x_half_pad, out)
    };

    // Spatial grid index with tight row-corridor binning for capsules.
    let mut cell_obs: Vec<Vec<usize>> = if has_obstacles { vec![Vec::new(); n_cells] } else { Vec::new() };
    if has_obstacles {
        for (oi, &entry) in obstacles.iter().enumerate() {
            match entry {
                ObsEntry::Swept(cut) => {
                    let (a, b, r) = (cut.a, cut.b, cut.radius + cut.chord_err.max(0.0));
                    let y0 = a[1].min(b[1]) - r;
                    let y1 = a[1].max(b[1]) + r;
                    #[allow(clippy::cast_possible_truncation)]
                    let j0 = ((y0 + half_fh) / ch).floor() as isize;
                    #[allow(clippy::cast_possible_truncation)]
                    let j1 = ((y1 + half_fh) / ch).floor() as isize;
                    let dy = b[1] - a[1];
                    let dx = b[0] - a[0];
                    for j in j0.max(0)..=j1.min(ny as isize - 1) {
                        let ju = j as usize;
                        let cy0 = -half_fh + (ju as f64) * ch;
                        let cy1 = cy0 + ch;
                        let (rx0, rx1) = if dy.abs() <= 1e-12 {
                            (a[0].min(b[0]) - r, a[0].max(b[0]) + r)
                        } else {
                            let s1 = ((cy0 - r) - a[1]) / dy;
                            let s2 = ((cy1 + r) - a[1]) / dy;
                            let t_lo = s1.min(s2).clamp(0.0, 1.0);
                            let t_hi = s1.max(s2).clamp(0.0, 1.0);
                            if t_lo > t_hi + 1e-9 {
                                continue;
                            }
                            let xa = a[0] + dx * t_lo;
                            let xb = a[0] + dx * t_hi;
                            (xa.min(xb) - r, xa.max(xb) + r)
                        };
                        #[allow(clippy::cast_possible_truncation)]
                        let i0 = ((rx0 + half_fw) / cw).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let i1 = ((rx1 + half_fw) / cw).floor() as isize;
                        let row = ju * nx;
                        for i in i0.max(0)..=i1.min(nx as isize - 1) {
                            cell_obs[row + (i as usize)].push(oi);
                        }
                    }
                }
                ObsEntry::Oblique(oc) => {
                    let (a, b, r) = (oc.cut.a, oc.cut.b, oc.cut.radius + oc.cut.chord_err.max(0.0));
                    let (d_lo, d_hi) = oc.cut.depth_envelope();
                    let ys_min = a[1].min(b[1]) - r;
                    let ys_max = a[1].max(b[1]) + r;
                    let mut yt_min = f64::INFINITY;
                    let mut yt_max = f64::NEG_INFINITY;
                    for &ys in &[ys_min, ys_max] {
                        for &ds in &[d_lo, d_hi] {
                            let yt = ys * oc.cos_d - (ds - oc.axis_depth) * oc.sin_d;
                            yt_min = yt_min.min(yt);
                            yt_max = yt_max.max(yt);
                        }
                    }
                    let x0 = a[0].min(b[0]) - r;
                    let x1 = a[0].max(b[0]) + r;
                    #[allow(clippy::cast_possible_truncation)]
                    let i0 = ((x0 + half_fw) / cw).floor() as isize;
                    #[allow(clippy::cast_possible_truncation)]
                    let i1 = ((x1 + half_fw) / cw).floor() as isize;
                    #[allow(clippy::cast_possible_truncation)]
                    let j0 = ((yt_min + half_fh) / ch).floor() as isize;
                    #[allow(clippy::cast_possible_truncation)]
                    let j1 = ((yt_max + half_fh) / ch).floor() as isize;
                    for j in j0.max(0)..=j1.min(ny as isize - 1) {
                        let row = (j as usize) * nx;
                        for i in i0.max(0)..=i1.min(nx as isize - 1) {
                            cell_obs[row + (i as usize)].push(oi);
                        }
                    }
                }
                ObsEntry::Region { idx, .. } => {
                    if let Some(b) = field.subcell_regions[idx].0.bounds() {
                        #[allow(clippy::cast_possible_truncation)]
                        let i0 = ((b.min.x + half_fw) / cw).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let i1 = ((b.max.x + half_fw) / cw).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let j0 = ((b.min.y + half_fh) / ch).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let j1 = ((b.max.y + half_fh) / ch).floor() as isize;
                        for j in j0.max(0)..=j1.min(ny as isize - 1) {
                            let row = (j as usize) * nx;
                            for i in i0.max(0)..=i1.min(nx as isize - 1) {
                                cell_obs[row + (i as usize)].push(oi);
                            }
                        }
                    }
                }
                ObsEntry::ObliqueRegion(idx) => {
                    let oreg = &field.oblique_regions[idx];
                    if let Some(b) = oreg.region.bounds() {
                        let mut yt_min = f64::INFINITY;
                        let mut yt_max = f64::NEG_INFINITY;
                        for &ys in &[b.min.y, b.max.y] {
                            for &ds in &[oreg.d_lo, oreg.d_hi] {
                                let yt = ys * oreg.cos_d - (ds - oreg.axis_depth) * oreg.sin_d;
                                yt_min = yt_min.min(yt);
                                yt_max = yt_max.max(yt);
                            }
                        }
                        #[allow(clippy::cast_possible_truncation)]
                        let i0 = ((b.min.x + half_fw) / cw).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let i1 = ((b.max.x + half_fw) / cw).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let j0 = ((yt_min + half_fh) / ch).floor() as isize;
                        #[allow(clippy::cast_possible_truncation)]
                        let j1 = ((yt_max + half_fh) / ch).floor() as isize;
                        for j in j0.max(0)..=j1.min(ny as isize - 1) {
                            let row = (j as usize) * nx;
                            for i in i0.max(0)..=i1.min(nx as isize - 1) {
                                cell_obs[row + (i as usize)].push(oi);
                            }
                        }
                    }
                }
            }
        }
    }

    let cell_has_mat_at = |ci: usize, cj: usize, zm: f64| -> bool {
        let mut ok = false;
        stock_after.for_each_non_disc_cell_interval(cj * nx + ci, |lo, hi| {
            if lo <= zm + 1e-5 && zm <= hi + 1e-5 && hi - lo > MAT_MIN_MM {
                ok = true;
            }
        });
        ok
    };

    // R21-P0-02 & R21-P0-03: Physical blank cross-section constraint & eroded-core (`half_req`)
    // per-component 2D topology inside every cell!
    let blank_sec = field.blank_section;
    let capsule_region = capsule_region_poly;
    let rect_region = rect_region_poly;

    let side_contacts = |shape: &CompShape, side: u8, out: &mut Vec<(f64, f64)>| {
        out.clear();
        match shape {
            CompShape::Rect { box4: [rx0, ry0, rx1, ry1], cell_box: [cx0, cy0, cx1, cy1] } => {
                match side {
                    0 => { if *rx0 <= *cx0 + 1e-4 { out.push((*ry0, *ry1)); } } // left
                    1 => { if *rx1 >= *cx1 - 1e-4 { out.push((*ry0, *ry1)); } } // right
                    2 => { if *ry0 <= *cy0 + 1e-4 { out.push((*rx0, *rx1)); } } // bottom
                    _ => { if *ry1 >= *cy1 - 1e-4 { out.push((*rx0, *rx1)); } } // top
                }
            }
            CompShape::Poly { left, right, bottom, top, .. } => {
                let src_v = match side {
                    0 => left,
                    1 => right,
                    2 => bottom,
                    _ => top,
                };
                out.extend_from_slice(src_v);
            }
        }
    };
    let intervals_overlap = |a: &[(f64, f64)], b: &[(f64, f64)]| -> bool {
        for &(a0, a1) in a {
            for &(b0, b1) in b {
                if a1.min(b1) - a0.max(b0) > 1e-5 {
                    return true;
                }
            }
        }
        false
    };
    let comp_shapes_overlap = |a: &CompShape, b: &CompShape| -> bool {
        match (a, b) {
            (CompShape::Rect { box4: ba, .. }, CompShape::Rect { box4: bb, .. }) => {
                (ba[2].min(bb[2]) - ba[0].max(bb[0]) > 1e-5)
                    && (ba[3].min(bb[3]) - ba[1].max(bb[1]) > 1e-5)
            }
            (CompShape::Poly { region: ra, .. }, CompShape::Rect { box4: bb, .. })
            | (CompShape::Rect { box4: bb, .. }, CompShape::Poly { region: ra, .. }) => {
                let rb = rect_region(bb[0], bb[1], bb[2], bb[3]);
                ra.intersection(&rb).is_ok_and(|r| r.area().abs() > 1e-6)
            }
            (CompShape::Poly { region: ra, .. }, CompShape::Poly { region: rb, .. }) => {
                ra.intersection(rb).is_ok_and(|r| r.area().abs() > 1e-6)
            }
        }
    };
    let comp_shapes_eq = |a: &CompShape, b: &CompShape| -> bool {
        match (a, b) {
            (CompShape::Rect { box4: ba, .. }, CompShape::Rect { box4: bb, .. }) => {
                (0..4).all(|idx| (ba[idx] - bb[idx]).abs() <= 1e-5)
            }
            _ => false,
        }
    };

    // R18-P1-02: Append Z-breakpoints with exact `<= 0.125 mm` spacing for sloping/curved/oblique
    // cuts and curved blank flanks up to `MAX_Z_SUBDIV_STEPS` (4096 = 512 mm), returning `Err` on
    // budget exhaustion so attachment fails closed as `Indeterminate`!
    let collect_z_breaks_for = |obs_list: &[usize],
                                cell_x0: f64,
                                cell_x1: f64,
                                cell_y0: f64,
                                cell_y1: f64,
                                lo: f64,
                                hi: f64,
                                z_breaks: &mut Vec<f64>|
     -> std::result::Result<(), ()> {
        let mut dense_lo = f64::INFINITY;
        let mut dense_hi = f64::NEG_INFINITY;
        let mut fine_lo = f64::INFINITY;
        let mut fine_hi = f64::NEG_INFINITY;
        let mut mark_dense = |a: f64, b: f64| {
            let ca = a.max(lo);
            let cb = b.min(hi);
            if cb > ca + 1e-6 {
                dense_lo = dense_lo.min(ca);
                dense_hi = dense_hi.max(cb);
            }
        };
        let mut mark_fine = |a: f64, b: f64| {
            let ca = a.max(lo);
            let cb = b.min(hi);
            if cb > ca + 1e-6 {
                fine_lo = fine_lo.min(ca);
                fine_hi = fine_hi.max(cb);
            }
        };
        let x_lo = cell_x0 - half_req;
        let x_hi = cell_x1 + half_req;
        let y_lo = cell_y0 - half_req;
        let y_hi = cell_y1 + half_req;
        let push_z = |z: f64, out: &mut Vec<f64>| {
            if z.is_finite() && z > lo + 1e-6 && z < hi - 1e-6 {
                out.push(z);
            }
        };
        // Collect all source-frame Y coordinates of a region's vertices & edge crossings within `[x_lo, x_hi]`.
        let push_region_ys = |reg: &Region, ys_out: &mut Vec<f64>| {
            for lp in reg.loops() {
                let n = lp.len();
                if n < 2 {
                    continue;
                }
                for idx in 0..n {
                    let p = lp[idx];
                    let q = lp[(idx + 1) % n];
                    if p.x.max(q.x) < x_lo - 1e-6 || p.x.min(q.x) > x_hi + 1e-6 {
                        continue;
                    }
                    if p.x >= x_lo - 1e-6 && p.x <= x_hi + 1e-6 {
                        ys_out.push(p.y);
                    }
                    if q.x >= x_lo - 1e-6 && q.x <= x_hi + 1e-6 {
                        ys_out.push(q.y);
                    }
                    let dx = q.x - p.x;
                    if dx.abs() > 1e-9 {
                        for xe in [x_lo, x_hi] {
                            let t = (xe - p.x) / dx;
                            if (0.0..=1.0).contains(&t) {
                                ys_out.push(p.y + t * (q.y - p.y));
                            }
                        }
                    }
                }
            }
        };
        let mut ys_events: Vec<f64> = Vec::new();
        if let Some(bs) = blank_sec {
            let covers_cell = |z_test: f64| -> bool {
                bs.y_span_at_depth(z_test).is_some_and(|(py0, py1)| {
                    py0 <= cell_y0 - half_req - 1e-4 && py1 >= cell_y1 + half_req + 1e-4
                })
            };
            if !covers_cell(lo) || !covers_cell(hi) || !covers_cell(0.5 * (lo + hi)) {
                mark_dense(lo, hi);
            }
        }
        for &oi in obs_list {
            match obstacles[oi] {
                ObsEntry::Swept(cut) => {
                    let (d_lo, d_hi) = cut.depth_envelope();
                    if d_hi <= lo + 1e-6 || d_lo >= hi - 1e-6 {
                        continue;
                    }
                    push_z(d_lo, z_breaks);
                    push_z(d_hi, z_breaks);
                    let tip_h = match cut.tip {
                        crate::cmd::cam_field::Tip::Flat => 0.0,
                        crate::cmd::cam_field::Tip::Ball(b) => b.radius,
                        crate::cmd::cam_field::Tip::Bull(b) => b.corner_radius,
                        crate::cmd::cam_field::Tip::Cone(c) => c.waist_rise,
                    };
                    if cut.is_sloping() {
                        mark_dense(d_lo, d_hi);
                        if tip_h > 1e-6 {
                            mark_fine(d_lo, d_hi);
                        }
                    } else if tip_h > 1e-6 {
                        // Constant-depth curved cutter: shank above waist is constant radius;
                        // ONLY the curved tip band `[waist, tip]` needs dense `0.0625 mm` slabs!
                        let (t_lo, t_hi) = if cut.flipped {
                            (d_lo, (d_lo + tip_h).min(d_hi))
                        } else {
                            ((d_hi - tip_h).max(d_lo), d_hi)
                        };
                        push_z(t_lo, z_breaks);
                        push_z(t_hi, z_breaks);
                        mark_fine(t_lo, t_hi);
                    }
                }
                ObsEntry::Oblique(oc) => {
                    mark_dense(lo, hi);
                    // R22-P0-03: Insert exact transformed critical Z events of the oblique sweep
                    // and its optional clip polygon so thin oblique cuts can NEVER fall between Z midpoints!
                    let (d_lo, d_hi) = oc.cut.depth_envelope();
                    let r = oc.cut.radius + oc.cut.chord_err.max(0.0);
                    ys_events.clear();
                    ys_events.extend_from_slice(&[
                        oc.cut.a[1],
                        oc.cut.b[1],
                        oc.cut.a[1] - r,
                        oc.cut.a[1] + r,
                        oc.cut.b[1] - r,
                        oc.cut.b[1] + r,
                    ]);
                    if let Some(ci) = oc.cut.clip_idx
                        && let Some(cr) = field.clip_regions.get(ci)
                    {
                        push_region_ys(cr, &mut ys_events);
                    }
                    if oc.cos_d.abs() <= 1e-6 && oc.sin_d.abs() > 1e-9 {
                        for &ys in &ys_events {
                            push_z(oc.axis_depth + ys / oc.sin_d, z_breaks);
                        }
                    } else if oc.cos_d.abs() > 1e-6 && oc.sin_d.abs() > 1e-9 {
                        for &ys in &ys_events {
                            for ds in [d_lo, d_hi] {
                                push_z(oc.axis_depth + (ds - oc.axis_depth) * oc.cos_d + ys * oc.sin_d, z_breaks);
                            }
                            for yt in [y_lo, y_hi] {
                                push_z(oc.axis_depth + (ys - yt * oc.cos_d) / oc.sin_d, z_breaks);
                            }
                        }
                        for yt in [y_lo, y_hi] {
                            for ds in [d_lo, d_hi] {
                                push_z(oc.axis_depth + (ds - oc.axis_depth + yt * oc.sin_d) / oc.cos_d, z_breaks);
                            }
                        }
                        if let crate::cmd::cam_field::Tip::Ball(ball) = oc.cut.tip {
                            let br = ball.radius;
                            let d_c = if oc.cut.flipped { d_lo + br } else { d_hi - br };
                            for y_end in [oc.cut.a[1], oc.cut.b[1]] {
                                let dc_t = oc.axis_depth + (d_c - oc.axis_depth) * oc.cos_d + y_end * oc.sin_d;
                                push_z(dc_t - br, z_breaks);
                                push_z(dc_t, z_breaks);
                                push_z(dc_t + br, z_breaks);
                            }
                        }
                    }
                }
                ObsEntry::ObliqueRegion(idx) => {
                    mark_dense(lo, hi);
                    // R22-P0-03: Insert exact transformed critical Z events of the oblique polygon!
                    let oreg = &field.oblique_regions[idx];
                    ys_events.clear();
                    push_region_ys(&oreg.region, &mut ys_events);
                    if oreg.cos_d.abs() <= 1e-6 && oreg.sin_d.abs() > 1e-9 {
                        for &ys in &ys_events {
                            push_z(oreg.axis_depth + ys / oreg.sin_d, z_breaks);
                        }
                    } else if oreg.cos_d.abs() > 1e-6 && oreg.sin_d.abs() > 1e-9 {
                        for &ys in &ys_events {
                            for ds in [oreg.d_lo, oreg.d_hi] {
                                push_z(oreg.axis_depth + (ds - oreg.axis_depth) * oreg.cos_d + ys * oreg.sin_d, z_breaks);
                            }
                            for yt in [y_lo, y_hi] {
                                push_z(oreg.axis_depth + (ys - yt * oreg.cos_d) / oreg.sin_d, z_breaks);
                            }
                        }
                        for yt in [y_lo, y_hi] {
                            for ds in [oreg.d_lo, oreg.d_hi] {
                                push_z(oreg.axis_depth + (ds - oreg.axis_depth + yt * oreg.sin_d) / oreg.cos_d, z_breaks);
                            }
                        }
                    }
                }
                ObsEntry::Region { d_lo, d_hi, .. } => {
                    if d_hi <= lo + 1e-6 || d_lo >= hi - 1e-6 {
                        continue;
                    }
                    push_z(d_lo, z_breaks);
                    push_z(d_hi, z_breaks);
                }
            }
            if z_breaks.len() > MAX_Z_SUBDIV_STEPS * 2 {
                z_breaks.sort_by(|a, b| a.total_cmp(b));
                z_breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-6);
                if z_breaks.len() > MAX_Z_SUBDIV_STEPS * 4 {
                    return Err(());
                }
            }
        }
        let dense_step = JOIN_MM * 0.5;
        if dense_hi > dense_lo + dense_step {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let steps = ((dense_hi - dense_lo) / dense_step).ceil() as usize;
            if steps > MAX_Z_SUBDIV_STEPS {
                return Err(());
            }
            for s in 1..steps.max(2) {
                z_breaks.push(dense_lo + (dense_hi - dense_lo) * (s as f64) / (steps.max(2) as f64));
            }
        }
        let fine_step = JOIN_MM * 0.25;
        if fine_hi > fine_lo + fine_step {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let steps = ((fine_hi - fine_lo) / fine_step).ceil() as usize;
            if steps > MAX_Z_SUBDIV_STEPS {
                return Err(());
            }
            for s in 1..steps.max(2) {
                z_breaks.push(fine_lo + (fine_hi - fine_lo) * (s as f64) / (steps.max(2) as f64));
            }
        }
        if z_breaks.len() > MAX_Z_SUBDIV_STEPS * 2 {
            z_breaks.sort_by(|a, b| a.total_cmp(b));
            z_breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-6);
            if z_breaks.len() > MAX_Z_SUBDIV_STEPS * 4 {
                return Err(());
            }
        }
        Ok(())
    };

    enum RawSlice {
        Rect([f64; 4]),
        Poly(Region),
    }

    // Build the conservative XY-eroded (`half_req`) surviving region inside cell `(i, j)` across
    // the ENTIRE Z-slab `[za, zb]` (guaranteed `⊆ ⋂_{z ∈ [za, zb]} phys_surv(z)`!) BEFORE exact 3D
    // Z-erosion (`E_z`) and connected-component splitting (R22-P0-02, R23-P0-02..05).
    // Returns `Err(())` if any subdivision budget or polygon boolean fails (failing closed!).
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum SliceBound {
        /// Phase-1 structural core: `inflate_r = half_req`, circumscribed `P_out`, outer Z-slab.
        Eroded,
        /// R29-P0-01 certified raw connectivity (`S_inner ⊆ S_true`): `inflate_r = 0.0`,
        /// circumscribed `P_out`, outer Z-slab, outer oblique -> ZERO fictitious passages!
        InnerCertified,
        /// R29-P0-01/02/03 raw survivor discovery (`S_true ⊆ S_outer`): `inflate_r = 0.0`,
        /// inscribed `P_in`, inner Z-slab (`try_slice_slab_inner_pieces`), full-slab regions,
        /// no oblique subtraction -> NEVER erases strips, ball-nose remnants, or curved corners!
        OuterSurvivor,
    }
    let grid_x = |col: usize| -> f64 { -field.width * 0.5 + (col as f64) * cw };
    let grid_y = |row: usize| -> f64 { -field.height * 0.5 + (row as f64) * ch };
    let diag_unwitnessed_entered = std::cell::Cell::new(0usize);
    let diag_outward_tested = std::cell::Cell::new(0usize);
    let diag_outward_rejected = std::cell::Cell::new(0usize);
    let diag_oblique_arcs = std::cell::Cell::new(0usize);
    let diag_oblique_arcs_eroded = std::cell::Cell::new(0usize);
    let diag_oblique_arcs_inner = std::cell::Cell::new(0usize);
    let diag_oblique_arcs_outer = std::cell::Cell::new(0usize);
    let diag_partial_obs_recovered = std::cell::Cell::new(0usize);
    let diag_orth_flat_obs_recovered = std::cell::Cell::new(0usize);
    let diag_orth_reg_obs_recovered = std::cell::Cell::new(0usize);
    let diag_gen_quad_obs_recovered = std::cell::Cell::new(0usize);
    let diag_stationary_ball_obs_recovered = std::cell::Cell::new(0usize);
    let diag_rotary_collapsed_tri = std::cell::Cell::new(0usize);
    let diag_flat_collapsed_cad = std::cell::Cell::new(0usize);
    let diag_vertical_landing_rejected = std::cell::Cell::new(0usize);
    let diag_step_m_seam_void_rejected = std::cell::Cell::new(0usize);
    #[derive(Default)]
    struct BooleanMemo {
        next: usize,
        slots: Vec<(Vec<u64>, Region)>,
        scratch: Vec<u64>,
    }
    impl BooleanMemo {
        fn rewind(&mut self) {
            self.next = 0;
        }
        fn eval(
            &mut self,
            subject: &Region,
            clips: &[Region],
            compute: impl FnOnce() -> std::result::Result<Region, ()>,
        ) -> std::result::Result<Region, ()> {
            const MAX_SLOTS: usize = 64;
            const MAX_KEY_WORDS: usize = 8192;
            let slot = self.next;
            self.next += 1;
            if slot >= MAX_SLOTS {
                return compute();
            }
            let key = &mut self.scratch;
            key.clear();
            key.push(clips.len() as u64);
            for region in std::iter::once(subject).chain(clips.iter()) {
                key.push(region.loops().len() as u64);
                for lp in region.loops() {
                    if lp.len() > MAX_KEY_WORDS || key.len() + 1 + 2 * lp.len() > MAX_KEY_WORDS {
                        return compute();
                    }
                    key.push(lp.len() as u64);
                    for p in lp {
                        key.push(p.x.to_bits());
                        key.push(p.y.to_bits());
                    }
                }
            }
            if key.len() > MAX_KEY_WORDS {
                return compute();
            }
            if let Some((old_key, result)) = self.slots.get(slot)
                && old_key.as_slice() == key.as_slice()
            {
                return Ok(result.clone());
            }
            let result = compute()?;
            if self.slots.len() <= slot {
                self.slots.resize_with(slot + 1, || (Vec::new(), Region::empty()));
            }
            let entry = &mut self.slots[slot];
            std::mem::swap(&mut entry.0, key);
            entry.1 = result.clone();
            Ok(result)
        }
    }
    #[derive(Clone, PartialEq)]
    enum AirCut {
        Rect([f64; 4]),
        Corner([f64; 2]),
        Rounded([f64; 4]),
    }
    type PieceKey = (usize, bool, [u64; 10]);
    #[derive(Default)]
    struct SliceWork {
        diag: AttachmentStats,
        coverage: std::collections::BTreeMap<(usize, [u64; 4]), bool>,
        windows: std::collections::BTreeMap<usize, Region>,
        pieces: std::collections::BTreeMap<PieceKey, (Vec<Region>, usize)>,
        component_windows: std::collections::BTreeMap<(usize, usize), Region>,
        difference_memo: BooleanMemo,
        // SliceWork belongs to one cell and one immutable SlabCuts plan.
        // Checkpoints end only at a completed subtraction batch.
        base: Option<(SliceBound, [u64; 4], Vec<AirCut>)>,
        checkpoints: Vec<(usize, Region)>,
    }
    let merge_slice_stats = |st_d: AttachmentStats| {
        diag_oblique_arcs.set(diag_oblique_arcs.get() + st_d.oblique_arc_obstacles_processed);
        diag_oblique_arcs_eroded.set(diag_oblique_arcs_eroded.get() + st_d.oblique_arc_eroded_applied);
        diag_oblique_arcs_inner.set(diag_oblique_arcs_inner.get() + st_d.oblique_arc_inner_applied);
        diag_oblique_arcs_outer.set(diag_oblique_arcs_outer.get() + st_d.oblique_arc_outer_applied);
        diag_partial_obs_recovered.set(diag_partial_obs_recovered.get() + st_d.partial_obs_recovered);
        diag_orth_flat_obs_recovered.set(diag_orth_flat_obs_recovered.get() + st_d.orth_flat_obs_recovered);
        diag_orth_reg_obs_recovered.set(diag_orth_reg_obs_recovered.get() + st_d.orth_reg_obs_recovered);
        diag_gen_quad_obs_recovered.set(diag_gen_quad_obs_recovered.get() + st_d.gen_quad_obs_recovered);
        diag_stationary_ball_obs_recovered
            .set(diag_stationary_ball_obs_recovered.get() + st_d.stationary_ball_obs_recovered);
    };
    // These depend on the input polygons alone. Share them across cells,
    // slabs and both survivor bounds. Invalid unused clips stay unevaluated.
    let clip_bands: Vec<_> = field.clip_regions.iter().map(RegionBands::new).collect();
    let region_bands: Vec<_> = field.subcell_regions.iter().map(|(r, _, _)| RegionBands::new(r)).collect();
    let clip_components: Vec<_> = field.clip_regions.iter().map(|_| std::sync::OnceLock::new()).collect();
    let region_components: Vec<_> = field.subcell_regions.iter().map(|_| std::sync::OnceLock::new()).collect();
    // Adjacent cells and repeated slabs ask for identical capsule polygons.
    // One bounded slot per obstacle and bound. The bit key also distinguishes
    // clipped endpoints, variable radii and the two tessellation resolutions.
    type CapSlot = std::sync::OnceLock<Box<([u64; 6], Region)>>;
    let caps: Vec<[CapSlot; 3]> = (0..obstacles.len().min(8192)).map(|_| Default::default()).collect();
    // Cull once per cell, retaining the original bins for all Z events,
    // witness tests and neighborhood queries. A long diagonal's row span
    // also includes the square corners outside the circular cutter ends.
    let prepare_cuts = |ids: &[usize], [x0, y0, x1, y1]: [f64; 4], expansion: f64| {
        let pad = expansion + CLIPPER_INFLATE_QUANT_EPS;
        let mut last_clip = None;
        let local = ids.iter().copied().filter(|&oi| {
            let ObsEntry::Swept(c) = obstacles[oi] else { return true };
            if seg_box_dist(c.a, c.b, x0, y0, x1, y1) >= c.radius + c.chord_err.max(0.0) + pad {
                return false;
            }
            let Some(ci) = c.clip_idx else { return true };
            if let Some((last, keep)) = last_clip && last == ci {
                return keep;
            }
            let keep = clip_bands.get(ci).and_then(|bands| {
                bands.uniform([x0 - pad, y0 - pad, x1 + pad, y1 + pad])
            }) != Some(false);
            last_clip = Some((ci, keep));
            keep
        }).collect();
        SlabCuts::new(local, &obstacles, is_rotary || blank_sec.is_some())
    };
    // Each quadrant is an entire closed box, never a sample. A convex
    // guaranteed cylinder containing its corners removes the whole box.
    // The minimum certified depth across the four boxes clears the cell.
    let cleared_slabs = |events: &[f64], obs: &[usize], rect: [f64; 4]| -> usize {
        if is_rotary || events.len() < 2 || obs.is_empty() {
            return 0;
        }
        let [x0, y0, x1, y1] = rect;
        let padded = [x0 - 0.002, y0 - 0.002, x1 + 0.002, y1 + 0.002];
        let [x0, y0, x1, y1] = padded;
        let mut depths = [events[0]; 4];
        let mut last_clip = None;
        for &oi in obs {
            if depths.iter().all(|&h| h >= events[events.len() - 1]) {
                return events.len() - 1;
            }
            match obstacles[oi] {
                ObsEntry::Swept(cut) => {
                    let Some((r, lo, hi)) = cut.guaranteed_cyl() else { continue };
                    if lo > events[0] || depths.iter().all(|&h| hi <= h) {
                        continue;
                    }
                    if let Some(ci) = cut.clip_idx {
                        let Some(cr) = field.clip_regions.get(ci) else { continue };
                        if !matches!(last_clip, Some((prev, _)) if prev == ci) {
                            let covers = clip_bands[ci].uniform(padded).unwrap_or_else(|| {
                                crate::cmd::cam_stock::region_strictly_covers_box_exact(cr, x0, y0, x1, y1)
                            });
                            last_clip = Some((ci, covers));
                        }
                        if last_clip != Some((ci, true)) {
                            continue;
                        }
                    }
                    extend_cleared_depths(&mut depths, padded, cut.a, cut.b, r, hi);
                }
                ObsEntry::Region { idx, d_lo, d_hi } if d_lo <= events[0] && depths.iter().any(|&h| d_hi > h) => {
                    if region_bands[idx].uniform(padded).unwrap_or_else(|| {
                        crate::cmd::cam_stock::region_strictly_covers_box_exact(
                            &field.subcell_regions[idx].0, x0, y0, x1, y1,
                        )
                    }) {
                        for h in &mut depths {
                            *h = h.max(d_hi);
                        }
                    }
                }
                _ => {}
            }
        }
        let cleared = depths.into_iter().fold(f64::INFINITY, f64::min);
        events.partition_point(|&z| z <= cleared).saturating_sub(1)
    };
    let attach_perf = std::env::var_os("SC_CAM_ATTACH_PERF").is_some();
    let reused_sweeps = std::sync::atomic::AtomicUsize::new(0);
    let subtractions = std::sync::atomic::AtomicUsize::new(0);
    let build_cell_raw_slice = |i: usize,
                                j: usize,
                                cell_x0: f64,
                                cell_y0: f64,
                                cell_x1: f64,
                                cell_y1: f64,
                                za: f64,
                                zb: f64,
                                plan: &SlabCuts,
                                bound: SliceBound,
                                work: &mut SliceWork|
     -> std::result::Result<Option<RawSlice>, ()> {
        let obs_list = &plan.ids;
        let SliceWork { diag: d, coverage, windows, pieces, component_windows, difference_memo, base, checkpoints } = work;
        difference_memo.rewind();
        let half_req = match bound {
            SliceBound::Eroded => half_req,
            SliceBound::InnerCertified | SliceBound::OuterSurvivor => 0.0,
        };
        let outer_survivor = bound == SliceBound::OuterSurvivor;
        // R33-P0-01 & R34-P1-02: Fallible directed micron-quantization rounding on ALL removal polygons:
        // - `OuterSurvivor`: contract by `-CLIPPER_INFLATE_QUANT_EPS` so `quant(cp) ⊆ C_true`.
        // - `InnerCertified`/`Eroded`: expand by `+(half_req + CLIPPER_INFLATE_QUANT_EPS)` so `C_true ⊆ quant(cp)`.
        let maybe_inflate = |r: Region| -> std::result::Result<Region, ()> {
            let delta = if outer_survivor {
                -CLIPPER_INFLATE_QUANT_EPS
            } else {
                half_req + CLIPPER_INFLATE_QUANT_EPS
            };
            r.try_inflate(delta).map_err(|_| ())
        };
        let eff_rect_inf = if outer_survivor { 0.0 } else { half_req + CLIPPER_QUANT_EPS };
        let zm = 0.5 * (za + zb);
        let mut rx0 = cell_x0;
        let mut rx1 = cell_x1;
        let mut ry0 = cell_y0;
        let mut ry1 = cell_y1;

        // R21-P0-02, R23-P0-03 & R30-P0-02: Enforce directional physical blank cross-section across `[za, zb]`!
        // - `InnerCertified` / `Eroded` (`S_inner ⊆ S_true`): exact slab INTERSECTION (`y_span_intersection_over_slab`)
        // - `OuterSurvivor` (`S_true ⊆ S_outer`): exact enclosing slab UNION (`y_span_union_over_slab`),
        //   so curved cylinder/bar remnants near the blank bottom are NEVER erased!
        if let Some(bs) = blank_sec {
            let span = if outer_survivor {
                bs.y_span_union_over_slab(za, zb)
            } else {
                bs.y_span_intersection_over_slab(za, zb)
            };
            let Some((phys_y0, phys_y1)) = span else {
                return Ok(None);
            };
            ry0 = ry0.max(phys_y0 + half_req);
            ry1 = ry1.min(phys_y1 - half_req);
            if ry1 <= ry0 + 1e-7 {
                return Ok(None);
            }
        }

        // Defer even neighbor polygons until the analytical pre-scan
        // succeeds. Preserve the original order for subtraction.
        let mut air = Vec::new();
        if half_req > 1e-9 {
            // Trim non-anchor empty cardinal boundaries by `half_req`.
            let left_air = if i == 0 { false } else { !cell_has_mat_at(i - 1, j, zm) };
            let right_air = if i + 1 == nx { false } else { !cell_has_mat_at(i + 1, j, zm) };
            let bot_air = if j == 0 { is_rotary } else { !cell_has_mat_at(i, j - 1, zm) };
            let top_air = if j + 1 == ny { is_rotary } else { !cell_has_mat_at(i, j + 1, zm) };
            if left_air { rx0 = rx0.max(cell_x0 + half_req); }
            if right_air { rx1 = rx1.min(cell_x1 - half_req); }
            if bot_air { ry0 = ry0.max(cell_y0 + half_req); }
            if top_air { ry1 = ry1.min(cell_y1 - half_req); }
            if rx1 <= rx0 + 1e-5 || ry1 <= ry0 + 1e-5 {
                return Ok(None);
            }
            // R23-P0-05: Subtract inflated (`+ half_req`) empty neighbor boxes across the FULL physical
            // neighborhood `(-reach_x..=reach_x, -reach_y..=reach_y)`.
            for dj in -reach_y..=reach_y {
            let nj = j as isize + dj;
            if nj < 0 || nj >= ny as isize {
                // Outside rotary Y-boundary is physical air: trim if within `half_req`!
                if is_rotary {
                    let ny0 = -half_fh + (nj as f64) * ch - half_req;
                    let ny1 = ny0 + ch + 2.0 * half_req;
                    if ny1 > ry0 + 1e-6 && ny0 < ry1 - 1e-6 {
                        if nj < 0 {
                            ry0 = ry0.max(ny1);
                        } else {
                            ry1 = ry1.min(ny0);
                        }
                        if ry1 <= ry0 + 1e-5 {
                            return Ok(None);
                        }
                    }
                }
                continue;
            }
            for di in -reach_x..=reach_x {
                if di == 0 && dj == 0 {
                    continue;
                }
                let ni = i as isize + di;
                if ni < 0 || ni >= nx as isize {
                    continue;
                }
                let (niu, nju) = (ni as usize, nj as usize);
                if !cell_has_mat_at(niu, nju, zm) {
                    let raw_nx0 = -half_fw + (niu as f64) * cw;
                    let raw_ny0 = -half_fh + (nju as f64) * ch;
                    let raw_nx1 = raw_nx0 + cw;
                    let raw_ny1 = raw_ny0 + ch;
                    let nx0 = raw_nx0 - half_req;
                    let ny0 = raw_ny0 - half_req;
                    let nx1 = raw_nx1 + half_req;
                    let ny1 = raw_ny1 + half_req;
                    if nx1 > rx0 + 1e-6 && nx0 < rx1 - 1e-6 && ny1 > ry0 + 1e-6 && ny0 < ry1 - 1e-6 {
                        if di == 0 || dj == 0 {
                            // Cardinal empty neighbor: Minkowski inflation along shared axis is an exact rectangle!
                            if nx0 <= rx0 + 1e-6 && nx1 >= rx1 - 1e-6 && ny0 <= ry0 + 1e-6 && ny1 >= ry1 - 1e-6 {
                                return Ok(None);
                            }
                            air.push(AirCut::Rect([nx0, ny0, nx1, ny1]));
                        } else if di.abs() == 1 && dj.abs() == 1 {
                            // Adjacent diagonal empty neighbor: exact Euclidean intrusion into cell `(i, j)`
                            // is the disk `B(shared_corner, half_req)` (NOT an L_inf square of radius √2·half_req!).
                            let cx_pt = if di < 0 { cell_x0 } else { cell_x1 };
                            let cy_pt = if dj < 0 { cell_y0 } else { cell_y1 };
                            air.push(AirCut::Corner([cx_pt, cy_pt]));
                        } else {
                            // Multi-cell diagonal neighbor on fine grids: exact Euclidean rounded inflation.
                            air.push(AirCut::Rounded([raw_nx0, raw_ny0, raw_nx1, raw_ny1]));
                        }
                    }
                }
            }
        }
        }

        if obs_list.is_empty() && air.is_empty() {
            return Ok(Some(RawSlice::Rect([rx0, ry0, rx1, ry1])));
        }

        // Collect inflated (`+ half_req`) obstacle polygons touching `[rx0, ry0, rx1, ry1]`.
        let win_x0 = cell_x0 - (reach_x as f64) * cw;
        let win_y0 = cell_y0 - (reach_y as f64) * ch;
        let win_x1 = cell_x1 + (reach_x as f64) * cw;
        let win_y1 = cell_y1 + (reach_y as f64) * ch;
        let win_reg = std::cell::LazyCell::new(|| rect_region(win_x0, win_y0, win_x1, win_y1));
        let mut pcs: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
        let mut tmp_chords: Vec<(f64, f64)> = Vec::new();

        let rect_fully_inside_capsule = |p0: [f64; 2], p1: [f64; 2], r_inf: f64| -> bool {
            let r_lim = r_inf - 1e-6;
            pt_seg_dist([rx0, ry0], p0, p1) <= r_lim
                && pt_seg_dist([rx1, ry0], p0, p1) <= r_lim
                && pt_seg_dist([rx0, ry1], p0, p1) <= r_lim
                && pt_seg_dist([rx1, ry1], p0, p1) <= r_lim
        };

        let make_base_rect = || {
            if outer_survivor {
                let sx0 = if i == 0 { (rx0 * 1000.0).floor() * 1e-3 } else { rx0 };
                let sx1 = if i + 1 == nx { (rx1 * 1000.0).ceil() * 1e-3 } else { rx1 };
                let sy0 = if j == 0 || blank_sec.is_some() { (ry0 * 1000.0).floor() * 1e-3 } else { ry0 };
                let sy1 = if j + 1 == ny || blank_sec.is_some() { (ry1 * 1000.0).ceil() * 1e-3 } else { ry1 };
                rect_region(sx0, sy0, sx1, sy1)
            } else {
                rect_region(rx0, ry0, rx1, ry1)
            }
        };
        // Cache per unique `clip_idx` whether `clip_regions[ci]` strictly covers the entire
        // expanded cell box `[rx0 - half_req, rx1 + half_req] × [ry0 - half_req, ry1 + half_req]`,
        // avoiding hundreds of redundant point-in-polygon tests on large pocket/facing clip regions.
        let cov_rect = [rx0 - half_req, ry0 - half_req, rx1 + half_req, ry1 + half_req];
        let mut clip_covers_box = |ci: usize, rect: [f64; 4]| -> bool {
            let key = (ci, rect.map(f64::to_bits));
            if let Some(&answer) = coverage.get(&key) {
                return answer;
            }
            let answer = field.clip_regions.get(ci).is_some_and(|cr| {
                clip_bands[ci].uniform(rect).unwrap_or_else(|| {
                    crate::cmd::cam_stock::region_strictly_covers_box_exact(cr, rect[0], rect[1], rect[2], rect[3])
                })
            });
            if coverage.len() < 4096 {
                coverage.insert(key, answer);
            }
            answer
        };
        // The cell and plan are fixed. The initial rectangle and every
        // neighbor intrusion must also match before a batch can be reused.
        let fixed = plan.fixed_prefix(za, zb);
        let rect_key = [rx0, ry0, rx1, ry1].map(f64::to_bits);
        if fixed == 0 {
            checkpoints.clear();
        } else if !matches!(base.as_ref(), Some((b, rect, cuts)) if *b == bound && *rect == rect_key && *cuts == air) {
            checkpoints.clear();
            *base = Some((bound, rect_key, air.clone()));
        }
        checkpoints.truncate(checkpoints.partition_point(|(end, _)| *end <= fixed));
        let start = checkpoints.last().map_or(0, |(end, _)| *end);
        if attach_perf && start > 0 {
            reused_sweeps.fetch_add(start, std::sync::atomic::Ordering::Relaxed);
        }
        if start > 0 {
            air.clear();
            if checkpoints.last().is_some_and(|(_, s)| s.is_empty()) {
                return Ok(None);
            }
        }
        let candidates = plan.candidates(start, za);
        // Fast zero-allocation pre-scan: if any single active obstacle completely clears
        // `[rx0, rx1] × [ry0, ry1]` over `[za, zb]`, return `Ok(None)` immediately without
        // constructing any intermediate capsule polygons or calling Clipper2!
        for &oi in candidates.clone() {
            match obstacles[oi] {
                ObsEntry::Swept(cut) => {
                    let (d_lo, d_hi) = cut.depth_envelope();
                    if zb > d_lo + 1e-6
                        && za < d_hi - 1e-6
                        && seg_box_dist(cut.a, cut.b, rx0, ry0, rx1, ry1) < cut.radius + cut.chord_err.max(0.0) + half_req + 1e-6
                    {
                        let clip_ok = match cut.clip_idx {
                            None => true,
                            Some(ci) => clip_covers_box(ci, cov_rect),
                        };
                        if clip_ok {
                            pcs.clear();
                            let ok_pcs = if outer_survivor {
                                cut.try_slice_slab_inner_pieces(za, zb, &mut pcs)
                            } else {
                                cut.try_slice_slab_pieces(za, zb, &mut pcs)
                            };
                            if ok_pcs.is_ok() {
                                for &(p0, p1, r_eff) in &pcs {
                                    if rect_fully_inside_capsule(p0, p1, r_eff + half_req) {
                                        return Ok(None);
                                    }
                                }
                            }
                        }
                    }
                }
                ObsEntry::Region { idx, d_lo, d_hi } => {
                    let z_active = if outer_survivor {
                        d_lo <= za + 1e-6 && d_hi >= zb - 1e-6
                    } else {
                        zb > d_lo + 1e-6 && za < d_hi - 1e-6
                    };
                    if z_active {
                        let reg = &field.subcell_regions[idx].0;
                        let margin = if outer_survivor { 0.0025 } else { 0.0 };
                        if region_bands[idx].uniform([rx0 - margin, ry0 - margin, rx1 + margin, ry1 + margin])
                            .unwrap_or_else(|| crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                reg, rx0 - margin, ry0 - margin, rx1 + margin, ry1 + margin,
                            ))
                        {
                            return Ok(None);
                        }
                    }
                }
                _ => {}
            }
        }
        let mut cut_polys = Vec::new();
        for intrusion in air {
            cut_polys.push(match intrusion {
                AirCut::Rect([x0, y0, x1, y1]) => rect_region(x0, y0, x1, y1),
                AirCut::Corner(p) => capsule_region(p, p, half_req, 8, false),
                AirCut::Rounded([x0, y0, x1, y1]) => rect_region(x0, y0, x1, y1).try_inflate(half_req).map_err(|_| ())?,
            });
        }
        let mut subtract_chunk = |subject: &Region, chunk: &[Region]| -> std::result::Result<Region, ()> {
            let compute = || {
                if attach_perf {
                    subtractions.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                }
                subject.difference_many_unsimplified(chunk).map_err(|_| ())
            };
            if bound == SliceBound::Eroded || !plan.full_depths.is_empty() {
                difference_memo.eval(subject, chunk, compute)
            } else {
                compute()
            }
        };
        let mut surv_acc = checkpoints.last().map(|(_, s)| s.clone());
        let subject_box = |s: Option<&Region>| {
            s.and_then(Region::bounds)
                .map_or([rx0, ry0, rx1, ry1], |b| [b.min.x, b.min.y, b.max.x, b.max.y])
        };
        let mut remaining = subject_box(surv_acc.as_ref());
        for (offset, &oi) in candidates.enumerate() {
            match obstacles[oi] {
                ObsEntry::Swept(cut) => {
                    let (d_lo, d_hi) = cut.depth_envelope();
                    if zb <= d_lo + 1e-6 || za >= d_hi - 1e-6 {
                        continue;
                    }
                    if seg_box_dist(cut.a, cut.b, rx0, ry0, rx1, ry1) >= cut.radius + cut.chord_err.max(0.0) + half_req + 1e-6 {
                        continue;
                    }
                    pcs.clear();
                    // R29-P0-01/02/03:
                    // - `OuterSurvivor` (`S_true ⊆ S_outer`): certified INNER Z-slab pieces
                    //   (`try_slice_slab_inner_pieces`) + inscribed capsules (`inscribed = true`),
                    //   so ZERO positive-volume strips, ball-nose remnants, or corners can ever vanish!
                    // - `Eroded` / `InnerCertified` (`S_inner ⊆ S_true`): certified OUTER Z-slab pieces
                    //   (`try_slice_slab_pieces`) + circumscribed capsules (`inscribed = false`),
                    //   so ZERO fictitious passages can ever appear!
                    if outer_survivor {
                        cut.try_slice_slab_inner_pieces(za, zb, &mut pcs)?;
                    } else {
                        cut.try_slice_slab_pieces(za, zb, &mut pcs)?;
                    }
                    let cap_segs = if bound == SliceBound::Eroded { 16 } else { 24 };
                    let cap = |p: [f64; 2], q: [f64; 2], radius: f64, segs: usize| {
                        let build = || capsule_region(p, q, radius, segs, outer_survivor);
                        if let Some(slots) = caps.get(oi) {
                            let key = [p[0].to_bits(), p[1].to_bits(), q[0].to_bits(), q[1].to_bits(), radius.to_bits(), segs as u64];
                            let saved = slots[bound as usize].get_or_init(|| Box::new((key, build())));
                            if saved.0 == key {
                                return saved.1.clone();
                            }
                        }
                        build()
                    };
                    let direct_cap = |p, q, radius| {
                        let poly = cap(p, q, radius, cap_segs);
                        if plan.ids.len() >= 16 {
                            local_capsule(&poly, remaining)
                        } else {
                            poly
                        }
                    };
                    let clip_reg = cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                    let clip_covers_whole = cut.clip_idx.is_some_and(|ci| clip_covers_box(ci, cov_rect));
                    for &(p0, p1, r_eff) in &pcs {
                        let r_inf = r_eff + half_req;
                        if seg_box_dist(p0, p1, rx0, ry0, rx1, ry1) >= r_inf + 1e-6 {
                            continue;
                        }
                        if let (Some(ci), Some(cr)) = (cut.clip_idx, clip_reg) {
                            let sx0 = (p0[0].min(p1[0]) - r_inf).max(rx0 - half_req);
                            let sx1 = (p0[0].max(p1[0]) + r_inf).min(rx1 + half_req);
                            let sy0 = (p0[1].min(p1[1]) - r_inf).max(ry0 - half_req);
                            let sy1 = (p0[1].max(p1[1]) + r_inf).min(ry1 + half_req);
                            if sx1 > sx0 + 1e-6
                                && sy1 > sy0 + 1e-6
                                && (clip_covers_whole || clip_covers_box(ci, [sx0, sy0, sx1, sy1]))
                            {
                                if rect_fully_inside_capsule(p0, p1, r_inf) {
                                    return Ok(None);
                                }
                                let cap_p = direct_cap(p0, p1, r_inf);
                                if !cap_p.is_empty() {
                                    cut_polys.push(cap_p);
                                }
                            } else {
                                let piece_key: PieceKey = (
                                    ci,
                                    outer_survivor,
                                    [p0[0], p0[1], p1[0], p1[1], r_eff, half_req, rx0, ry0, rx1, ry1].map(f64::to_bits),
                                );
                                if let Some((polys, recovered)) = pieces.get(&piece_key) {
                                    cut_polys.extend_from_slice(polys);
                                    d.partial_obs_recovered += *recovered;
                                    continue;
                                }
                                let piece_start = cut_polys.len();
                                let recovered_before = d.partial_obs_recovered;
                                let cap_reg = cap(p0, p1, r_eff, 24);
                                if cap_reg.is_empty() {
                                    if pieces.len() < 2048 {
                                        pieces.insert(piece_key, (Vec::new(), 0));
                                    }
                                    continue;
                                }
                                if outer_survivor {
                                    let cr_loc: &Region = match windows.entry(ci) {
                                        std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
                                        std::collections::btree_map::Entry::Vacant(e) => {
                                            e.insert(cr.intersection(&win_reg).map_err(|_| ())?)
                                        }
                                    };
                                    if !cr_loc.is_empty() {
                                        let clipped = cap_reg.intersection(cr_loc).map_err(|_| ())?;
                                        if !clipped.is_empty() {
                                            let adj = maybe_inflate(clipped)?;
                                            // R35-P0-02: Certify EVERY proposed OuterSurvivor removal component
                                            // lies inside the exact unquantized `cr` (including all holes!)!
                                            for piece in try_split_region_components(&adj)? {
                                                if poly_covered_by_region_f64(&piece, cr) {
                                                    cut_polys.push(piece);
                                                }
                                            }
                                        }
                                    }
                                } else {
                                    // R35-P0-01: Per-component conservative clipped-sweep intersection!
                                    let exp_x0 = rx0 - half_req;
                                    let exp_y0 = ry0 - half_req;
                                    let exp_x1 = rx1 + half_req;
                                    let exp_y1 = ry1 + half_req;
                                    let pad = half_req + CLIPPER_INFLATE_QUANT_EPS;
                                    let comps = clip_components[ci].get_or_init(|| try_split_region_components(cr))
                                        .as_ref().map_err(|_| ())?;
                                    for (component_idx, cr_comp) in comps.iter().enumerate() {
                                        if crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(
                                            cr_comp, exp_x0, exp_y0, exp_x1, exp_y1,
                                        ) {
                                            continue;
                                        }
                                        let cr_loc: &Region = match component_windows.entry((ci, component_idx)) {
                                            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
                                            std::collections::btree_map::Entry::Vacant(e) => {
                                                e.insert(cr_comp.intersection(&win_reg).map_err(|_| ())?)
                                            }
                                        };
                                        let mut adj = Region::empty();
                                        if !cr_loc.is_empty() && cr_loc.area().abs() > RAW_AREA_EPS {
                                            let clipped = cap_reg.intersection(cr_loc).map_err(|_| ())?;
                                            if !clipped.is_empty() && clipped.area().abs() > RAW_AREA_EPS {
                                                adj = maybe_inflate(clipped)?;
                                                if !adj.is_empty() {
                                                    cut_polys.push(adj.clone());
                                                }
                                            }
                                        }
                                        // R35-P0-01 & R41-P1-04: Always clip edges directly to the physical
                                        // cutter capsule (even when `cr_loc` collapsed!), so recovery NEVER
                                        // removes remote clip material outside actual cutter support!
                                        let mut emitted_sw: Vec<Region> = Vec::new();
                                        if !adj.is_empty() {
                                            emitted_sw.push(adj.clone());
                                        }
                                        for lp in cr_comp.loops() {
                                            if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                                continue;
                                            }
                                            let n = lp.len();
                                            for k in 0..n {
                                                let a_pt = lp[k];
                                                let b_pt = lp[(k + 1) % n];
                                                if let Some((ta, tb)) = clip_seg_to_box_f64(a_pt, b_pt, exp_x0, exp_y0, exp_x1, exp_y1) {
                                                    let qa = a_pt.lerp(b_pt, ta);
                                                    let qb = a_pt.lerp(b_pt, tb);
                                                    let Some((ca, cb)) = clip_seg_to_capsule_f64([qa.x, qa.y], [qb.x, qb.y], p0, p1, r_eff + 1e-6) else {
                                                        continue;
                                                    };
                                                    let pa = qa.lerp(qb, ca);
                                                    let pb = qa.lerp(qb, cb);
                                                    if !inflated_seg_covered_in_cell_f64(pa, pb, half_req, rx0, ry0, rx1, ry1, &emitted_sw) {
                                                        d.partial_obs_recovered += 1;
                                                        let seg_cap = capsule_region([pa.x, pa.y], [pb.x, pb.y], pad, 8, false);
                                                        if !seg_cap.is_empty() {
                                                            emitted_sw.push(seg_cap.clone());
                                                            cut_polys.push(seg_cap);
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                        // Fallback ONLY if no edge entered the cutter capsule (e.g. `cr_comp`
                                        // completely encloses the capsule), clamped strictly to cutter support!
                                        if emitted_sw.is_empty() && region_overlaps_region_interior_f64(cr_comp, &cap_reg) {
                                            d.partial_obs_recovered += 1;
                                            let Some(cb) = cr_comp.bounds() else { return Err(()) };
                                            let cx0_cap = p0[0].min(p1[0]) - r_eff;
                                            let cx1_cap = p0[0].max(p1[0]) + r_eff;
                                            let cy0_cap = p0[1].min(p1[1]) - r_eff;
                                            let cy1_cap = p0[1].max(p1[1]) + r_eff;
                                            let bx0 = cb.min.x.max(win_x0).max(cx0_cap);
                                            let by0 = cb.min.y.max(win_y0).max(cy0_cap);
                                            let bx1 = cb.max.x.min(win_x1).min(cx1_cap);
                                            let by1 = cb.max.y.min(win_y1).min(cy1_cap);
                                            if bx1 > bx0 + 1e-12
                                                && by1 > by0 + 1e-12
                                                && push_inflated_rect(
                                                    bx0, by0, bx1, by1, rx0, ry0, rx1, ry1, pad, &mut cut_polys,
                                                )?
                                            {
                                                return Ok(None);
                                            }
                                        }
                                    }
                                }
                                if pieces.len() < 2048 {
                                    let emitted = cut_polys[piece_start..].to_vec();
                                    let recovered = d.partial_obs_recovered - recovered_before;
                                    pieces.insert(piece_key, (emitted, recovered));
                                }
                            }
                        } else {
                            if rect_fully_inside_capsule(p0, p1, r_inf) {
                                return Ok(None);
                            }
                            let cap_p = direct_cap(p0, p1, r_inf);
                            if !cap_p.is_empty() {
                                cut_polys.push(cap_p);
                            }
                        }
                    }
                }
                ObsEntry::Region { idx, d_lo, d_hi } => {
                    let active_reg = if outer_survivor {
                        d_lo <= za + 1e-6 && d_hi >= zb - 1e-6
                    } else {
                        d_lo < zb - 1e-6 && d_hi > za + 1e-6
                    };
                    if active_reg {
                        let reg = &field.subcell_regions[idx].0;
                        let exp_x0 = rx0 - half_req;
                        let exp_y0 = ry0 - half_req;
                        let exp_x1 = rx1 + half_req;
                        let exp_y1 = ry1 + half_req;
                        if region_bands[idx].uniform([exp_x0, exp_y0, exp_x1, exp_y1])
                            .map_or_else(|| crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(
                                reg, exp_x0, exp_y0, exp_x1, exp_y1,
                            ), |inside| !inside)
                        {
                            continue;
                        }
                        if crate::cmd::cam_stock::region_strictly_covers_box_exact(reg, rx0, ry0, rx1, ry1) {
                            return Ok(None);
                        }
                        if outer_survivor {
                            // R35-P0-02: In `OuterSurvivor`, NEVER push a micron-quantized removal
                            // polygon that protrudes outside `reg` or filled a sub-micron hole of `reg`!
                            // Certify un-contracted `loc` pieces FIRST (preserving exact 1 um gaps with
                            // zero artificial shrinkage), and contract only pieces that fail exact `f64`
                            // containment — re-certifying after contraction!
                            let loc = reg.intersection(&win_reg).map_err(|_| ())?;
                            if !loc.is_empty() && loc.area().abs() > RAW_AREA_EPS {
                                for piece in try_split_region_components(&loc)? {
                                    if poly_covered_by_region_f64(&piece, reg) {
                                        cut_polys.push(piece);
                                    } else {
                                        let adj = maybe_inflate(piece)?;
                                        for sub in try_split_region_components(&adj)? {
                                            if poly_covered_by_region_f64(&sub, reg) {
                                                cut_polys.push(sub);
                                            }
                                        }
                                    }
                                }
                            }
                        } else {
                            // R35-P0-01: Per-component AND per-edge conservative recovery so a
                            // surviving second loop or broad body can NEVER suppress recovery of a
                            // collapsed sub-micron slit or thin appendage in the same `Region`!
                            let pad = half_req + CLIPPER_INFLATE_QUANT_EPS;
                            let comps = region_components[idx].get_or_init(|| try_split_region_components(reg))
                                .as_ref().map_err(|_| ())?;
                            for comp in comps {
                                if crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(
                                    comp, exp_x0, exp_y0, exp_x1, exp_y1,
                                ) {
                                    continue;
                                }
                                if crate::cmd::cam_stock::region_strictly_covers_box_exact(comp, rx0, ry0, rx1, ry1) {
                                    return Ok(None);
                                }
                                let loc = comp.intersection(&win_reg).map_err(|_| ())?;
                                let mut adj = Region::empty();
                                if !loc.is_empty() && loc.area().abs() > RAW_AREA_EPS {
                                    adj = maybe_inflate(loc)?;
                                    if !adj.is_empty() {
                                        cut_polys.push(adj.clone());
                                    }
                                }
                                if adj.is_empty() {
                                    d.partial_obs_recovered += 1;
                                    let Some(rb) = comp.bounds() else { return Err(()) };
                                    let bx0 = rb.min.x.max(win_x0);
                                    let by0 = rb.min.y.max(win_y0);
                                    let bx1 = rb.max.x.min(win_x1);
                                    let by1 = rb.max.y.min(win_y1);
                                    if bx1 > bx0 + 1e-12 && by1 > by0 + 1e-12 {
                                        if push_inflated_rect(
                                            bx0, by0, bx1, by1, rx0, ry0, rx1, ry1, pad, &mut cut_polys,
                                        )? {
                                            return Ok(None);
                                        }
                                    } else {
                                        return Err(());
                                    }
                                } else {
                                    let mut emitted_rg: Vec<Region> = Vec::new();
                                    if !adj.is_empty() {
                                        emitted_rg.push(adj.clone());
                                    }
                                    for lp in comp.loops() {
                                        if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                            continue;
                                        }
                                        let n = lp.len();
                                        for k in 0..n {
                                            let a_pt = lp[k];
                                            let b_pt = lp[(k + 1) % n];
                                            if let Some((ta, tb)) = clip_seg_to_box_f64(a_pt, b_pt, exp_x0, exp_y0, exp_x1, exp_y1) {
                                                let pa = a_pt.lerp(b_pt, ta);
                                                let pb = a_pt.lerp(b_pt, tb);
                                                if !inflated_seg_covered_in_cell_f64(pa, pb, half_req, rx0, ry0, rx1, ry1, &emitted_rg) {
                                                    d.partial_obs_recovered += 1;
                                                    let seg_cap = capsule_region([pa.x, pa.y], [pb.x, pb.y], pad, 8, false);
                                                    if !seg_cap.is_empty() {
                                                        emitted_rg.push(seg_cap.clone());
                                                        cut_polys.push(seg_cap);
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                ObsEntry::Oblique(oc) => {
                    let ce = oc.cut.chord_err.max(0.0);
                    let is_arc_oblique = oc.cut.arc.is_some() || ce > 1e-9;
                    if is_arc_oblique {
                        d.oblique_arc_obstacles_processed += 1;
                    }
                    let polys_before_obl = cut_polys.len();
                    let mut mark_obl_applied = |_is_outer: bool| {
                        if is_arc_oblique {
                            match bound {
                                SliceBound::Eroded => {
                                    d.oblique_arc_eroded_applied += 1;
                                }
                                SliceBound::InnerCertified => {
                                    d.oblique_arc_inner_applied += 1;
                                }
                                SliceBound::OuterSurvivor => {
                                    d.oblique_arc_outer_applied += 1;
                                }
                            }
                        }
                    };
                    if outer_survivor {
                        // R30 & R32-P0-02: Certified INNER subset `C_in(oc) ⊆ ⋂_{z∈[za,zb]} cut(z)`
                        // using `r_in = (radius - chord_err).max(0.0)` so chorded oblique arcs NEVER
                        // over-remove surviving stock in `S_outer`!
                        let r_in = (oc.cut.radius - ce).max(0.0);
                        if r_in > 1e-6
                            && matches!(oc.cut.tip, crate::cmd::cam_field::Tip::Flat)
                            && oc.cut.is_exact_const()
                        {
                            let (d_lo, d_hi) = oc.cut.depth_envelope();
                            let clip_reg_opt = oc.cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                            if oc.cos_d.abs() <= 1e-6 && oc.sin_d.abs() > 1e-9 {
                                let ysa = (za - oc.axis_depth) * oc.sin_d;
                                let ysb = (zb - oc.axis_depth) * oc.sin_d;
                                let ys_lo = ysa.min(ysb);
                                let ys_hi = ysa.max(ysb);
                                let ya = (oc.axis_depth - d_hi) / oc.sin_d;
                                let yb = (oc.axis_depth - d_lo) / oc.sin_d;
                                let oy0 = ya.min(yb);
                                let oy1 = ya.max(yb);
                                let cy0 = oy0.max(ry0);
                                let cy1 = oy1.min(ry1);
                                if cy1 > cy0 + 1e-6
                                    && let Some((xa0, xa1)) = capsule_line_chord(oc.cut.a, oc.cut.b, r_in, ysa, rx0 - 1e-3, rx1 + 1e-3, false)
                                    && let Some((xb0, xb1)) = capsule_line_chord(oc.cut.a, oc.cut.b, r_in, ysb, rx0 - 1e-3, rx1 + 1e-3, false)
                                {
                                    let ux0 = xa0.max(xb0);
                                    let ux1 = xa1.min(xb1);
                                    let cx0 = ux0.max(rx0);
                                    let cx1 = ux1.min(rx1);
                                    let clip_ok = clip_reg_opt.is_none_or(|cr| {
                                        crate::cmd::cam_stock::region_strictly_covers_box_exact(cr, cx0, ys_lo, cx1, ys_hi)
                                    });
                                    if cx1 > cx0 + 1e-6 && clip_ok {
                                        if ux0 <= rx0 - 1e-9
                                            && ux1 >= rx1 + 1e-9
                                            && oy0 <= ry0 - 1e-9
                                            && oy1 >= ry1 + 1e-9
                                            && clip_reg_opt.is_none_or(|cr| {
                                                crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                                    cr,
                                                    rx0 - 1e-8,
                                                    ys_lo,
                                                    rx1 + 1e-8,
                                                    ys_hi,
                                                )
                                            })
                                        {
                                            mark_obl_applied(true);
                                            return Ok(None);
                                        }
                                        let qx0 = cx0 + CLIPPER_QUANT_EPS;
                                        let qx1 = cx1 - CLIPPER_QUANT_EPS;
                                        let qy0 = cy0 + CLIPPER_QUANT_EPS;
                                        let qy1 = cy1 - CLIPPER_QUANT_EPS;
                                        if qx1 > qx0 + 1e-6 && qy1 > qy0 + 1e-6 {
                                            cut_polys.push(rect_region(qx0, qy0, qx1, qy1));
                                        }
                                    }
                                }
                            } else if oc.sin_d.abs() <= 1e-9 && oc.cos_d.abs() > 1e-6 && clip_reg_opt.is_none() {
                                // Exact 0° or 180° flip!
                                let (z_src_lo, z_src_hi) = if oc.cos_d > 0.0 {
                                    (za, zb)
                                } else {
                                    (2.0 * oc.axis_depth - zb, 2.0 * oc.axis_depth - za)
                                };
                                if d_lo <= z_src_lo + 1e-6 && d_hi >= z_src_hi - 1e-6 {
                                    let (p0, p1) = if oc.cos_d > 0.0 {
                                        (oc.cut.a, oc.cut.b)
                                    } else {
                                        ([oc.cut.a[0], -oc.cut.a[1]], [oc.cut.b[0], -oc.cut.b[1]])
                                    };
                                    if rect_fully_inside_capsule(p0, p1, r_in) {
                                        mark_obl_applied(true);
                                        return Ok(None);
                                    }
                                    let cap_p = capsule_region(p0, p1, r_in, 24, true);
                                    if !cap_p.is_empty() {
                                        cut_polys.push(cap_p);
                                    }
                                }
                            }
                        }
                        if cut_polys.len() > polys_before_obl {
                            mark_obl_applied(true);
                        }
                        continue;
                    }
                    // Build conservative 2D oblique obstacle outer envelope across the ENTIRE
                    // Z-slab `[za, zb]` inside `[win_x0, win_y0, win_x1, win_y1]` (R23-P0-02/04, R32-P0-02)!
                    let r_out = oc.cut.radius + ce;
                    let x_lo = (rx0 - half_req).max(win_x0);
                    let x_hi = (rx1 + half_req).min(win_x1);
                    let y_lo = (ry0 - half_req).max(win_y0);
                    let y_hi = (ry1 + half_req).min(win_y1);
                    // A quarter-turn maps this depth slab to a source Y strip.
                    // Only subtract a clipped sweep where it can actually touch
                    // the strip. Otherwise the narrow-slab fallback can carve
                    // fictitious gaps outside the source pocket. Bound the
                    // complete entry and tool envelope before any quantization.
                    if oc.cos_d.abs() < 1e-12 && oc.sin_d.abs() > 0.999999999999 {
                        let margin = 0.005 + (y_lo.abs().max(y_hi.abs()) + oc.axis_depth.abs() + zb.abs()) * 1e-11;
                        let ya = (za - oc.axis_depth) * oc.sin_d;
                        let yb = (zb - oc.axis_depth) * oc.sin_d;
                        let (sy0, sy1) = (ya.min(yb) - margin, ya.max(yb) + margin);
                        let (sx0, sx1) = (x_lo - margin, x_hi + margin);
                        if oc.cut.a[1].min(oc.cut.b[1]) - r_out > sy1
                            || oc.cut.a[1].max(oc.cut.b[1]) + r_out < sy0
                            || seg_box_dist(oc.cut.a, oc.cut.b, sx0, sy0, sx1, sy1) > r_out + margin
                        {
                            continue;
                        }
                        if let Some(cr) = oc.cut.clip_idx.and_then(|ci| field.clip_regions.get(ci))
                            && crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(cr, sx0, sy0, sx1, sy1)
                        {
                            continue;
                        }
                    }
                    if oc.cos_d.abs() <= 1e-6 && oc.sin_d.abs() > 1e-9 && matches!(oc.cut.tip, crate::cmd::cam_field::Tip::Flat) && !oc.cut.is_sloping() {
                        // Exact 90°/270° swept X-projection of `(capsule ∩ clip_reg)` over `y_src ∈ [ys_lo, ys_hi]`!
                        let ysa = (za - oc.axis_depth) * oc.sin_d;
                        let ysb = (zb - oc.axis_depth) * oc.sin_d;
                        let ys_lo = ysa.min(ysb);
                        let ys_hi = ysa.max(ysb);
                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                        let ya = (oc.axis_depth - d_hi) / oc.sin_d;
                        let yb = (oc.axis_depth - d_lo) / oc.sin_d;
                        let oy0 = ya.min(yb);
                        let oy1 = ya.max(yb);
                        if oy1 > y_lo && oy0 < y_hi
                            && seg_box_dist(oc.cut.a, oc.cut.b, x_lo, ys_lo, x_hi, ys_hi) <= r_out + 1e-6
                        {
                            if let Some(ci) = oc.cut.clip_idx
                                && let Some(cr) = field.clip_regions.get(ci)
                            {
                                let pad_orth = eff_rect_inf.max(half_req + CLIPPER_INFLATE_QUANT_EPS);
                                let req_pad_orth = half_req + CLIPPER_QUANT_EPS;
                                if let Some((px0, px1)) = capsule_strip_x_proj(oc.cut.a, oc.cut.b, r_out, ys_lo, ys_hi) {
                                    let cx0 = px0.max(x_lo);
                                    let cx1 = px1.min(x_hi);
                                    if cx1 > cx0 + 1e-12 {
                                        if crate::cmd::cam_stock::region_strictly_covers_box_exact(cr, cx0, ys_lo, cx1, ys_hi) {
                                            // R42-P0-01: Unquantized fast path — narrow slab (`ys_hi - ys_lo < 0.002 mm`)
                                            // covered by `cr` bypasses Clipper2 `strip_box` collapse completely!
                                            if push_inflated_rect(cx0, oy0, cx1, oy1, rx0, ry0, rx1, ry1, pad_orth, &mut cut_polys)? {
                                                mark_obl_applied(false);
                                                return Ok(None);
                                            }
                                        } else {
                                            let strip_box = rect_region(x_lo, ys_lo, x_hi, ys_hi);
                                            let cap = capsule_region(oc.cut.a, oc.cut.b, r_out, 24, false);
                                            let inter_cap = cap.intersection(&strip_box).map_err(|_| ())?;
                                            let mut emitted_orth: Vec<Region> = Vec::new();
                                            if !inter_cap.is_empty() {
                                                let inter_cr = inter_cap.intersection(cr).map_err(|_| ())?;
                                                for comp in try_split_region_components(&inter_cr)? {
                                                    if let Some(cb) = comp.bounds() {
                                                        let pre_len = cut_polys.len();
                                                        if push_inflated_rect(cb.min.x, oy0, cb.max.x, oy1, rx0, ry0, rx1, ry1, pad_orth, &mut cut_polys)? {
                                                            mark_obl_applied(false);
                                                            return Ok(None);
                                                        }
                                                        if cut_polys.len() > pre_len {
                                                            emitted_orth.push(cut_polys[cut_polys.len() - 1].clone());
                                                        }
                                                    }
                                                }
                                            }
                                            // R41-P0-01 & R42-P0-01: Certify BOTH unquantized interior chords (immune
                                            // to `strip_box` collapse on narrow slabs!) AND clipped boundary edges
                                            // against the ACTUAL emitted 2D polygons!
                                            if crate::cmd::cam_stock::region_overlaps_box_interior(cr, cx0, ys_lo, cx1, ys_hi) {
                                                let ys_mid = 0.5 * (ys_lo + ys_hi);
                                                let cap_mid_x = if inter_cap.is_empty() {
                                                    Some((cx0, cx1))
                                                } else {
                                                    capsule_line_chord(oc.cut.a, oc.cut.b, r_out, ys_mid, cx0, cx1, false)
                                                };
                                                if let Some((mx0, mx1)) = cap_mid_x {
                                                    let mut mid_chords: Vec<(f64, f64)> = Vec::new();
                                                    region_line_chords(cr, ys_mid, mx0, mx1, false, &mut mid_chords);
                                                    for &(ix0, ix1) in &mid_chords {
                                                        if !inflated_rect_covered_in_cell_f64(ix0, oy0, ix1, oy1, req_pad_orth, rx0, ry0, rx1, ry1, &emitted_orth) {
                                                            d.partial_obs_recovered += 1;
                                                            d.orth_flat_obs_recovered += 1;
                                                            let pre_len = cut_polys.len();
                                                            if push_inflated_rect(ix0 - 1e-4, oy0, ix1 + 1e-4, oy1, rx0, ry0, rx1, ry1, pad_orth, &mut cut_polys)? {
                                                                mark_obl_applied(false);
                                                                return Ok(None);
                                                            }
                                                            if cut_polys.len() > pre_len {
                                                                emitted_orth.push(cut_polys[cut_polys.len() - 1].clone());
                                                            }
                                                        }
                                                    }
                                                }
                                                for lp in cr.loops() {
                                                    if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                                        continue;
                                                    }
                                                    let n = lp.len();
                                                    for k in 0..n {
                                                        let a_pt = lp[k];
                                                        let b_pt = lp[(k + 1) % n];
                                                        if let Some((ta, tb)) = clip_seg_to_box_f64(a_pt, b_pt, x_lo, ys_lo, x_hi, ys_hi) {
                                                            let qa = a_pt.lerp(b_pt, ta);
                                                            let qb = a_pt.lerp(b_pt, tb);
                                                            // R38-P1-03: Clip directly to the exact physical capsule!
                                                            let Some((ca, cb)) = clip_seg_to_capsule_f64([qa.x, qa.y], [qb.x, qb.y], oc.cut.a, oc.cut.b, r_out + 1e-6) else {
                                                                continue;
                                                            };
                                                            let pa = qa.lerp(qb, ca);
                                                            let pb = qa.lerp(qb, cb);
                                                            let ex0 = pa.x.min(pb.x);
                                                            let ex1 = pa.x.max(pb.x);
                                                            if !inflated_rect_covered_in_cell_f64(ex0, oy0, ex1, oy1, req_pad_orth, rx0, ry0, rx1, ry1, &emitted_orth) {
                                                                d.partial_obs_recovered += 1;
                                                                d.orth_flat_obs_recovered += 1;
                                                                let pre_len = cut_polys.len();
                                                                if push_inflated_rect(ex0 - 1e-4, oy0, ex1 + 1e-4, oy1, rx0, ry0, rx1, ry1, pad_orth, &mut cut_polys)? {
                                                                    mark_obl_applied(false);
                                                                    return Ok(None);
                                                                }
                                                                if cut_polys.len() > pre_len {
                                                                    emitted_orth.push(cut_polys[cut_polys.len() - 1].clone());
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                                if emitted_orth.is_empty() {
                                                    d.partial_obs_recovered += 1;
                                                    d.orth_flat_obs_recovered += 1;
                                                    if push_inflated_rect(cx0, oy0, cx1, oy1, rx0, ry0, rx1, ry1, pad_orth, &mut cut_polys)? {
                                                        mark_obl_applied(false);
                                                        return Ok(None);
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            } else if let Some((px0, px1)) = capsule_strip_x_proj(oc.cut.a, oc.cut.b, r_out, ys_lo, ys_hi) {
                                let cx0 = px0.max(x_lo);
                                let cx1 = px1.min(x_hi);
                                if cx1 > cx0 + 1e-9
                                    && push_inflated_rect(cx0, oy0, cx1, oy1, rx0, ry0, rx1, ry1, eff_rect_inf, &mut cut_polys)?
                                {
                                    mark_obl_applied(false);
                                    return Ok(None);
                                }
                            }
                        }
                    } else if oc.cos_d.abs() > 1e-6
                        && oc.sin_d.abs() > 1e-9
                        && matches!(oc.cut.tip, crate::cmd::cam_field::Tip::Flat)
                        && !oc.cut.is_sloping()
                    {
                        // Conservative exact vertical-translation Minkowski sweep of flat oblique capsule across `[za, zb]`!
                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                        let mut ys0 = f64::INFINITY;
                        let mut ys1 = f64::NEG_INFINITY;
                        for z_e in [za, zb] {
                            for d_e in [d_lo, d_hi] {
                                let yv = (oc.axis_depth + (z_e - oc.axis_depth) * oc.cos_d - d_e) / oc.sin_d;
                                ys0 = ys0.min(yv);
                                ys1 = ys1.max(yv);
                            }
                        }
                        let slab_y0 = y_lo.max(ys0);
                        let slab_y1 = y_hi.min(ys1);
                        let inv_c = 1.0 / oc.cos_d;
                        let shift_a = (za - oc.axis_depth) * oc.sin_d;
                        let shift_b = (zb - oc.axis_depth) * oc.sin_d;
                        let src_x0 = oc.cut.a[0].min(oc.cut.b[0]) - r_out;
                        let src_x1 = oc.cut.a[0].max(oc.cut.b[0]) + r_out;
                        let src_y0 = oc.cut.a[1].min(oc.cut.b[1]) - r_out;
                        let src_y1 = oc.cut.a[1].max(oc.cut.b[1]) + r_out;
                        let yt0 = ((src_y0 - shift_a) * inv_c)
                            .min((src_y0 - shift_b) * inv_c)
                            .min((src_y1 - shift_a) * inv_c)
                            .min((src_y1 - shift_b) * inv_c);
                        let yt1 = ((src_y0 - shift_a) * inv_c)
                            .max((src_y0 - shift_b) * inv_c)
                            .max((src_y1 - shift_a) * inv_c)
                            .max((src_y1 - shift_b) * inv_c);
                        if slab_y1 > slab_y0
                            && src_x1 >= x_lo - 1e-6
                            && src_x0 <= x_hi + 1e-6
                            && yt1 >= slab_y0 - 1e-6
                            && yt0 <= slab_y1 + 1e-6
                        {
                            let cap_unclipped = capsule_region(oc.cut.a, oc.cut.b, r_out, 24, false);
                            let src_cap = if let Some(ci) = oc.cut.clip_idx
                                && let Some(cr) = field.clip_regions.get(ci)
                            {
                                cap_unclipped.intersection(cr).map_err(|_| ())?
                            } else {
                                cap_unclipped.clone()
                            };
                            let dy_sweep = -(shift_b - shift_a) * inv_c;
                            let mut adj_obl = Region::empty();
                            if !src_cap.is_empty() {
                                let flip_w = inv_c < 0.0;
                                let mapped_a = Region::new(
                                    src_cap
                                        .loops()
                                        .iter()
                                        .map(|lp| {
                                            let mut pts: Vec<P2> = lp
                                                .iter()
                                                .map(|pt| P2::new(pt.x, (pt.y - shift_a) * inv_c))
                                                .collect();
                                            if flip_w {
                                                pts.reverse();
                                            }
                                            pts
                                        })
                                        .collect(),
                                );
                                let swept = sweep_region_y(&mapped_a, dy_sweep)?;
                                let slab_win = rect_region(x_lo, slab_y0, x_hi, slab_y1);
                                let clipped = swept.intersection(&slab_win).map_err(|_| ())?;
                                if !clipped.is_empty() {
                                    adj_obl = maybe_inflate(clipped)?;
                                    if !adj_obl.is_empty() {
                                        cut_polys.push(adj_obl.clone());
                                    }
                                }
                            }
                            // R36-P0-01/02: Conservative unquantized recovery if `cr` or `sweep_region_y`
                            // lost a sub-micron clipped oblique sweep loop/edge!
                            if let Some(ci) = oc.cut.clip_idx
                                && let Some(cr) = field.clip_regions.get(ci)
                            {
                                let pad_g = half_req + CLIPPER_INFLATE_QUANT_EPS;
                                let mut emitted_gf: Vec<Region> = Vec::new();
                                if !adj_obl.is_empty() {
                                    emitted_gf.push(adj_obl.clone());
                                }
                                for lp in cr.loops() {
                                    if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                        continue;
                                    }
                                    let n = lp.len();
                                    for k in 0..n {
                                        let raw_a = lp[k];
                                        let raw_b = lp[(k + 1) % n];
                                        // R37-P0-04 & R38-P1-03: Clip directly to the exact physical capsule!
                                        let Some((ca, cb)) = clip_seg_to_capsule_f64([raw_a.x, raw_a.y], [raw_b.x, raw_b.y], oc.cut.a, oc.cut.b, r_out + 1e-6) else {
                                            continue;
                                        };
                                        let a_s = raw_a.lerp(raw_b, ca);
                                        let b_s = raw_a.lerp(raw_b, cb);
                                        let a0 = P2::new(a_s.x, (a_s.y - shift_a) * inv_c);
                                        let b0 = P2::new(b_s.x, (b_s.y - shift_a) * inv_c);
                                        // R41-P0-02 & R42-P2-02: Recover COMPLETE projected swept quadrilateral `quad(a0, b0, b1, a1)`!
                                        let rc_q = recover_swept_edge_quad_in_cell_f64(
                                            a0, b0, dy_sweep, x_lo, slab_y0, x_hi, slab_y1,
                                            half_req, pad_g, rx0, ry0, rx1, ry1,
                                            &mut emitted_gf, &mut cut_polys,
                                        );
                                        if rc_q > 0 {
                                            d.partial_obs_recovered += 1;
                                            if rc_q == 1 {
                                                d.gen_quad_obs_recovered += 1;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    } else if oc.cos_d.abs() > 1e-6
                        && oc.sin_d.abs() > 1e-9
                        && matches!(oc.cut.tip, crate::cmd::cam_field::Tip::Ball(_))
                        && !oc.cut.is_sloping()
                        && ce <= 1e-9
                        && (oc.cut.a[0] - oc.cut.b[0]).hypot(oc.cut.a[1] - oc.cut.b[1]) <= 1e-6
                    {
                        let clip_ref = oc.cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                        let mut adj_ball = Region::empty();
                        if let Some(br) = oblique_ball_slab_region(oc, za, zb, x_lo, x_hi, y_lo, y_hi, clip_ref, false)? {
                            adj_ball = maybe_inflate(br)?;
                            if !adj_ball.is_empty() {
                                cut_polys.push(adj_ball.clone());
                            }
                        }
                        // R37-P0-03: Recover any sub-micron loop/slit of `cr` lost inside `oblique_ball_slab_region`!
                        if let Some(cr) = clip_ref {
                            let inv_c = 1.0 / oc.cos_d;
                            let shift_a = (za - oc.axis_depth) * oc.sin_d;
                            let shift_b = (zb - oc.axis_depth) * oc.sin_d;
                            let dy_s = -(shift_b - shift_a) * inv_c;
                            let (d_lo_e, d_hi_e) = oc.cut.depth_envelope();
                            let pad_b = half_req + CLIPPER_INFLATE_QUANT_EPS;
                            let mut emitted_ball: Vec<Region> = Vec::new();
                            if !adj_ball.is_empty() {
                                emitted_ball.push(adj_ball.clone());
                            }
                            for lp in cr.loops() {
                                if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                    continue;
                                }
                                let n = lp.len();
                                for k in 0..n {
                                    let raw_a = lp[k];
                                    let raw_b = lp[(k + 1) % n];
                                    // R38-P1-03: Clip edge strictly to the stationary ball's physical disc!
                                    let Some((ca, cb)) = clip_seg_to_capsule_f64([raw_a.x, raw_a.y], [raw_b.x, raw_b.y], oc.cut.a, oc.cut.b, r_out + 1e-6) else {
                                        continue;
                                    };
                                    let a_s = raw_a.lerp(raw_b, ca);
                                    let b_s = raw_a.lerp(raw_b, cb);
                                    let dmin = seg_seg_dist_f64([a_s.x, a_s.y], [b_s.x, b_s.y], oc.cut.a, oc.cut.b);
                                    let rise = oc.cut.tip.rise((dmin - ce).max(0.0).min(oc.cut.radius));
                                    let (d0_c, d1_c) = if oc.cut.flipped { (d_lo_e + rise, d_hi_e) } else { (d_lo_e, d_hi_e - rise) };
                                    if d1_c <= d0_c + 1e-9 {
                                        continue;
                                    }
                                    let mut ys0_b = f64::INFINITY;
                                    let mut ys1_b = f64::NEG_INFINITY;
                                    for z_e in [za, zb] {
                                        for d_e in [d0_c, d1_c] {
                                            let yv = (oc.axis_depth + (z_e - oc.axis_depth) * oc.cos_d - d_e) / oc.sin_d;
                                            ys0_b = ys0_b.min(yv);
                                            ys1_b = ys1_b.max(yv);
                                        }
                                    }
                                    let sy0 = y_lo.max(ys0_b);
                                    let sy1 = y_hi.min(ys1_b);
                                    if sy1 <= sy0 {
                                        continue;
                                    }
                                    let a0 = P2::new(a_s.x, (a_s.y - shift_a) * inv_c);
                                    let b0 = P2::new(b_s.x, (b_s.y - shift_a) * inv_c);
                                    // R41-P0-02 & R42-P2-02: Recover COMPLETE projected swept quadrilateral `quad(a0, b0, b1, a1)`!
                                    let rc_b = recover_swept_edge_quad_in_cell_f64(
                                        a0, b0, dy_s, x_lo, sy0, x_hi, sy1,
                                        half_req, pad_b, rx0, ry0, rx1, ry1,
                                        &mut emitted_ball, &mut cut_polys,
                                    );
                                    if rc_b > 0 {
                                        d.partial_obs_recovered += 1;
                                        d.stationary_ball_obs_recovered += 1;
                                        if rc_b == 1 {
                                            d.gen_quad_obs_recovered += 1;
                                        }
                                    }
                                }
                            }
                        }
                    } else if oc.cos_d.abs() <= 1e-6 && oc.sin_d.abs() > 1e-9 {
                        // R23-P0-04: Conservative 90°/270° curved/sloping oblique strip × Z-slab envelope!
                        // Across `[za, zb]`, `y_src ∈ [ys_lo, ys_hi]`. On every X-strip `[xa, xb]`,
                        // intersect with `clip_reg` (if any) to get tight box `[bxa, bxb] × [bysa, bysb]`,
                        // then compute the CONSERVATIVE MAXIMUM cut depth over that ENTIRE 2D box
                        // (using exact `seg_box_dist` for non-sloping tips and `half_diag`-reduced
                        // offset for sloping tips — clip-edge extrema ALWAYS govern removal!).
                        let ysa = (za - oc.axis_depth) * oc.sin_d;
                        let ysb = (zb - oc.axis_depth) * oc.sin_d;
                        let ys_lo = ysa.min(ysb);
                        let ys_hi = ysa.max(ysb);
                        let clip_ref = oc.cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                        let mut x_breaks: Vec<f64> = Vec::new();
                        let strip_y_box = rect_region(x_lo, ys_lo, x_hi, ys_hi);
                        // R42-P0-01: Never allow Clipper2 `strip_y_box` quantization collapse on narrow
                        // slabs (`ys_hi - ys_lo < 0.002 mm`) to drop a broad or tight clip!
                        let clip_covers_strip = clip_ref.is_some_and(|cr| {
                            crate::cmd::cam_stock::region_strictly_covers_box_exact(cr, x_lo, ys_lo, x_hi, ys_hi)
                        });
                        let mut exact_x_ivs: Option<Vec<(f64, f64)>> = None;
                        let clip_in_slab: Option<Region> = if clip_covers_strip {
                            None
                        } else if let Some(cr) = clip_ref {
                            let inter = cr.intersection(&strip_y_box).map_err(|_| ())?;
                            if inter.is_empty() {
                                if crate::cmd::cam_stock::region_overlaps_box_interior(cr, x_lo, ys_lo, x_hi, ys_hi) {
                                    let mut raw_ivs: Vec<(f64, f64)> = Vec::new();
                                    region_line_chords(cr, 0.5 * (ys_lo + ys_hi), x_lo, x_hi, false, &mut raw_ivs);
                                    for lp in cr.loops() {
                                        let n = lp.len();
                                        if n < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                            continue;
                                        }
                                        for k in 0..n {
                                            let a_pt = lp[k];
                                            let b_pt = lp[(k + 1) % n];
                                            if let Some((ta, tb)) = clip_seg_to_box_f64(a_pt, b_pt, x_lo, ys_lo, x_hi, ys_hi) {
                                                let pa = a_pt.lerp(b_pt, ta);
                                                let pb = a_pt.lerp(b_pt, tb);
                                                raw_ivs.push((pa.x.min(pb.x), pa.x.max(pb.x)));
                                            }
                                        }
                                    }
                                    raw_ivs.sort_by(|a, b| a.0.total_cmp(&b.0));
                                    let mut merged_ivs: Vec<(f64, f64)> = Vec::new();
                                    for (u0, u1) in raw_ivs {
                                        if let Some(last) = merged_ivs.last_mut()
                                            && u0 <= last.1 + 1e-7
                                        {
                                            last.1 = last.1.max(u1);
                                        } else {
                                            merged_ivs.push((u0, u1));
                                        }
                                    }
                                    for &(u0, u1) in &merged_ivs {
                                        if u0 > x_lo + 1e-6 && u0 < x_hi - 1e-6 {
                                            x_breaks.push(u0);
                                        }
                                        if u1 > x_lo + 1e-6 && u1 < x_hi - 1e-6 {
                                            x_breaks.push(u1);
                                        }
                                    }
                                    if !merged_ivs.is_empty() {
                                        exact_x_ivs = Some(merged_ivs);
                                    }
                                }
                                None
                            } else {
                                for lp in inter.loops() {
                                    for pt in lp {
                                        if pt.x > x_lo + 1e-6 && pt.x < x_hi - 1e-6 {
                                            x_breaks.push(pt.x);
                                        }
                                    }
                                }
                                Some(inter)
                            }
                        } else {
                            None
                        };
                        let mut emitted_orth_curved = Region::empty();
                        if clip_ref.is_none() || clip_covers_strip || clip_in_slab.is_some() || exact_x_ivs.is_some() {
                            let n_f = ((x_hi - x_lo) / 0.025).ceil();
                            if !n_f.is_finite() || n_f > 1024.0 {
                                return Err(());
                            }
                            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                            let n_u = (n_f as usize).max(8);
                            for sx in 0..=n_u {
                                x_breaks.push(x_lo + (x_hi - x_lo) * (sx as f64) / (n_u as f64));
                            }
                            let cr_rad = r_out;
                            for xe in [
                                oc.cut.a[0],
                                oc.cut.b[0],
                                oc.cut.a[0] - cr_rad,
                                oc.cut.a[0] + cr_rad,
                                oc.cut.b[0] - cr_rad,
                                oc.cut.b[0] + cr_rad,
                            ] {
                                if xe > x_lo + 1e-6 && xe < x_hi - 1e-6 {
                                    x_breaks.push(xe);
                                }
                            }
                            x_breaks.sort_by(|a, b| a.total_cmp(b));
                            x_breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-6);
                            if x_breaks.len() > 2048 {
                                return Err(());
                            }
                            let mut strips: Option<Region> = None;
                            let (d_lo_env, d_hi_env) = oc.cut.depth_envelope();
                            let dx_seg = oc.cut.b[0] - oc.cut.a[0];
                            let dy_seg = oc.cut.b[1] - oc.cut.a[1];
                            let l2_seg = dx_seg * dx_seg + dy_seg * dy_seg;
                            for xw in x_breaks.windows(2) {
                                let (xa, xb) = (xw[0], xw[1]);
                                if xb - xa <= 1e-6 {
                                    continue;
                                }
                                let (bxa, bxb, bysa, bysb) = if let Some(ref cr_slab) = clip_in_slab {
                                    let sb = rect_region(xa, ys_lo, xb, ys_hi);
                                    let sub = cr_slab.intersection(&sb).map_err(|_| ())?;
                                    let Some(bb) = sub.bounds() else {
                                        continue;
                                    };
                                    (bb.min.x, bb.max.x, bb.min.y, bb.max.y)
                                } else if let Some(ref ivs) = exact_x_ivs {
                                    let xm = 0.5 * (xa + xb);
                                    if !ivs.iter().any(|&(u0, u1)| xm >= u0 - 1e-9 && xm <= u1 + 1e-9) {
                                        continue;
                                    }
                                    (xa, xb, ys_lo, ys_hi)
                                } else {
                                    (xa, xb, ys_lo, ys_hi)
                                };
                                let eff_iv: Option<(f64, f64)> = if !oc.cut.is_sloping() || l2_seg <= 1e-12 {
                                    // Exact minimum offset from segment `(a, b)` to 2D box `[bxa, bxb] × [bysa, bysb]`!
                                    let off_min = seg_box_dist(oc.cut.a, oc.cut.b, bxa, bysa, bxb, bysb);
                                    if off_min <= r_out + 1e-9 {
                                        let rise = oc.cut.tip.rise((off_min - ce).max(0.0).min(oc.cut.radius));
                                        let (el, eh) = if oc.cut.flipped {
                                            (d_lo_env + rise, d_hi_env)
                                        } else {
                                            (d_lo_env, d_hi_env - rise)
                                        };
                                        (eh > el + 1e-6).then_some((el, eh))
                                    } else {
                                        None
                                    }
                                } else if seg_box_dist(oc.cut.a, oc.cut.b, bxa, bysa, bxb, bysb) <= r_out + 1e-9 {
                                    // R24-P0-03 & R24-P1-01: Exact finite-segment intersection followed by
                                    // certified interval branch-and-bound over `t ∈ [t0, t1]`!
                                    let xc = 0.5 * (bxa + bxb);
                                    let yc = 0.5 * (bysa + bysb);
                                    let half_diag = 0.5 * (bxb - bxa).hypot(bysb - bysa);
                                    let r_eff_lim = r_out + half_diag;
                                    let rx = oc.cut.a[0] - xc;
                                    let ry = oc.cut.a[1] - yc;
                                    let qa = l2_seg;
                                    let qb = 2.0 * (rx * dx_seg + ry * dy_seg);
                                    let qc = rx * rx + ry * ry - r_eff_lim * r_eff_lim;
                                    let disc = qb * qb - 4.0 * qa * qc;
                                    if disc >= 0.0 {
                                        let sd = disc.sqrt();
                                        let r_lo = (-qb - sd) / (2.0 * qa);
                                        let r_hi = (-qb + sd) / (2.0 * qa);
                                        if r_hi < -1e-9 || r_lo > 1.0 + 1e-9 {
                                            None
                                        } else {
                                            let t0 = r_lo.clamp(0.0, 1.0);
                                            let t1 = r_hi.clamp(0.0, 1.0);
                                            let pt_at = |t: f64| -> [f64; 2] {
                                                [oc.cut.a[0] + dx_seg * t, oc.cut.a[1] + dy_seg * t]
                                            };
                                            let d_lo_at = |t: f64| oc.cut.d_lo_a + (oc.cut.d_lo_b - oc.cut.d_lo_a) * t;
                                            let d_hi_at = |t: f64| oc.cut.d_hi_a + (oc.cut.d_hi_b - oc.cut.d_hi_a) * t;
                                            // Certified outer depth envelope on sub-interval `[ta, tb]`.
                                            let eval_iv = |ta: f64, tb: f64| -> Option<(f64, f64)> {
                                                let off_min = seg_box_dist(pt_at(ta), pt_at(tb), bxa, bysa, bxb, bysb);
                                                if off_min > r_out + 1e-9 {
                                                    return None;
                                                }
                                                let rise_lb = oc.cut.tip.rise((off_min - ce).max(0.0).min(oc.cut.radius));
                                                let dl_min = d_lo_at(ta).min(d_lo_at(tb));
                                                let dh_max = d_hi_at(ta).max(d_hi_at(tb));
                                                let (el, eh) = if oc.cut.flipped {
                                                    (dl_min + rise_lb, dh_max)
                                                } else {
                                                    (dl_min, dh_max - rise_lb)
                                                };
                                                (eh > el + 1e-6).then_some((el, eh))
                                            };
                                            // Exact achievable point value at `t` (using closest point in box `B`).
                                            let eval_pt = |t: f64| -> Option<(f64, f64)> {
                                                let off = pt_box_dist(pt_at(t), bxa, bysa, bxb, bysb);
                                                if off > r_out + 1e-9 {
                                                    return None;
                                                }
                                                let rise = oc.cut.tip.rise((off - ce).max(0.0).min(oc.cut.radius));
                                                let dl = d_lo_at(t);
                                                let dh = d_hi_at(t);
                                                let (el, eh) = if oc.cut.flipped {
                                                    (dl + rise, dh)
                                                } else {
                                                    (dl, dh - rise)
                                                };
                                                (eh > el + 1e-6).then_some((el, eh))
                                            };
                                            let mut active: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(32);
                                            if let Some((el, eh)) = eval_iv(t0, t1) {
                                                active.push((t0, t1, el, eh));
                                            }
                                            let mut ach_hi = f64::NEG_INFINITY;
                                            let mut ach_lo = f64::INFINITY;
                                            for t_init in [t0, 0.5 * (t0 + t1), t1] {
                                                if let Some((el, eh)) = eval_pt(t_init) {
                                                    ach_lo = ach_lo.min(el);
                                                    ach_hi = ach_hi.max(eh);
                                                }
                                            }
                                            let mut iters = 0usize;
                                            while !active.is_empty() && iters < 128 {
                                                let pick = if oc.cut.flipped {
                                                    active
                                                        .iter()
                                                        .enumerate()
                                                        .min_by(|(_, a), (_, b)| a.2.total_cmp(&b.2))
                                                        .map(|(idx, _)| idx)
                                                } else {
                                                    active
                                                        .iter()
                                                        .enumerate()
                                                        .max_by(|(_, a), (_, b)| a.3.total_cmp(&b.3))
                                                        .map(|(idx, _)| idx)
                                                }
                                                .unwrap();
                                                let (ta, tb, el, eh) = active[pick];
                                                let converged = if oc.cut.flipped {
                                                    ach_lo.is_finite() && (ach_lo - el) <= 0.0005
                                                } else {
                                                    ach_hi.is_finite() && (eh - ach_hi) <= 0.0005
                                                };
                                                if converged || (tb - ta) <= 1e-6 {
                                                    break;
                                                }
                                                active.swap_remove(pick);
                                                let tm = 0.5 * (ta + tb);
                                                if let Some((pl, ph)) = eval_pt(tm) {
                                                    ach_lo = ach_lo.min(pl);
                                                    ach_hi = ach_hi.max(ph);
                                                }
                                                if let Some((ll, lh)) = eval_iv(ta, tm) {
                                                    active.push((ta, tm, ll, lh));
                                                }
                                                if let Some((rl, rh)) = eval_iv(tm, tb) {
                                                    active.push((tm, tb, rl, rh));
                                                }
                                                iters += 1;
                                            }
                                            if active.is_empty() {
                                                None
                                            } else {
                                                let mut cert_lo = f64::INFINITY;
                                                let mut cert_hi = f64::NEG_INFINITY;
                                                for &(_, _, el, eh) in &active {
                                                    cert_lo = cert_lo.min(el);
                                                    cert_hi = cert_hi.max(eh);
                                                }
                                                if iters >= 128 {
                                                    let gap = if oc.cut.flipped {
                                                        if ach_lo.is_finite() { (ach_lo - cert_lo).abs() } else { f64::INFINITY }
                                                    } else if ach_hi.is_finite() {
                                                        (cert_hi - ach_hi).abs()
                                                    } else {
                                                        f64::INFINITY
                                                    };
                                                    if gap > 0.05 {
                                                        return Err(());
                                                    }
                                                }
                                                (cert_hi > cert_lo + 1e-6).then_some((cert_lo, cert_hi))
                                            }
                                        }
                                    } else {
                                        None
                                    }
                                } else {
                                    None
                                };
                                if let Some((eff_lo, eff_hi)) = eff_iv {
                                    let ya = (oc.axis_depth - eff_hi) / oc.sin_d;
                                    let yb = (oc.axis_depth - eff_lo) / oc.sin_d;
                                    let lo_y = ya.min(yb).max(y_lo);
                                    let hi_y = ya.max(yb).min(y_hi);
                                    if hi_y > lo_y + 1e-9 {
                                        let r_strip = rect_region(bxa, lo_y, bxb, hi_y);
                                        strips = Some(match strips {
                                            None => r_strip,
                                            Some(acc) => acc.union(&r_strip).map_err(|_| ())?,
                                        });
                                    }
                                }
                            }
                            if let Some(st_reg) = strips
                                && !st_reg.is_empty()
                            {
                                let adj_st = maybe_inflate(st_reg)?;
                                if !adj_st.is_empty() {
                                    emitted_orth_curved = adj_st.clone();
                                    cut_polys.push(adj_st);
                                }
                            }
                        }
                        // R38-P0-01 & R38-P1-03: Check every unquantized `cr` edge clipped to the
                        // exact physical capsule AFTER primary emission against the ACTUAL emitted
                        // obstacle `emitted_orth_curved` (never the quantized clip polygon!), so
                        // sub-micron grazing contact (e.g. X=4.6254 vs cutter X=4.8252, r=0.20) is
                        // always recovered for Ball/Bull/Cone/sloping cuts without erasing remote rails!
                        if let Some(cr) = clip_ref
                            && crate::cmd::cam_stock::region_overlaps_box_interior(cr, x_lo, ys_lo, x_hi, ys_hi)
                        {
                            let pad_c = eff_rect_inf.max(half_req + CLIPPER_INFLATE_QUANT_EPS);
                            let mut emitted_oc: Vec<Region> = Vec::new();
                            if !emitted_orth_curved.is_empty() {
                                emitted_oc.push(emitted_orth_curved.clone());
                            }
                            for lp in cr.loops() {
                                if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                    continue;
                                }
                                let n = lp.len();
                                for k in 0..n {
                                    let a_pt = lp[k];
                                    let b_pt = lp[(k + 1) % n];
                                    if let Some((ta, tb)) = clip_seg_to_box_f64(a_pt, b_pt, x_lo, ys_lo, x_hi, ys_hi) {
                                        let qa = a_pt.lerp(b_pt, ta);
                                        let qb = a_pt.lerp(b_pt, tb);
                                        let Some((ca, cb)) = clip_seg_to_capsule_f64([qa.x, qa.y], [qb.x, qb.y], oc.cut.a, oc.cut.b, r_out + 1e-6) else {
                                            continue;
                                        };
                                        let pa = qa.lerp(qb, ca);
                                        let pb = qa.lerp(qb, cb);
                                        let ex0 = pa.x.min(pb.x);
                                        let ex1 = pa.x.max(pb.x);
                                        let (d_lo_e, d_hi_e) = if oc.cut.is_sloping() {
                                            let sx = oc.cut.b[0] - oc.cut.a[0];
                                            let sy = oc.cut.b[1] - oc.cut.a[1];
                                            let sl2 = sx * sx + sy * sy;
                                            if sl2 > 0.0 {
                                                let slen = sl2.sqrt();
                                                let proj = |p: P2| ((p.x - oc.cut.a[0]) * sx + (p.y - oc.cut.a[1]) * sy) / sl2;
                                                let pad_t = (r_out + 1e-6) / slen;
                                                let t0 = (proj(pa).min(proj(pb)) - pad_t).clamp(0.0, 1.0);
                                                let t1 = (proj(pa).max(proj(pb)) + pad_t).clamp(0.0, 1.0);
                                                let dl0 = oc.cut.d_lo_a + (oc.cut.d_lo_b - oc.cut.d_lo_a) * t0;
                                                let dl1 = oc.cut.d_lo_a + (oc.cut.d_lo_b - oc.cut.d_lo_a) * t1;
                                                let dh0 = oc.cut.d_hi_a + (oc.cut.d_hi_b - oc.cut.d_hi_a) * t0;
                                                let dh1 = oc.cut.d_hi_a + (oc.cut.d_hi_b - oc.cut.d_hi_a) * t1;
                                                (dl0.min(dl1), dh0.max(dh1))
                                            } else {
                                                oc.cut.depth_envelope()
                                            }
                                        } else {
                                            oc.cut.depth_envelope()
                                        };
                                        let dmin = seg_seg_dist_f64([pa.x, pa.y], [pb.x, pb.y], oc.cut.a, oc.cut.b);
                                        let rise = oc.cut.tip.rise((dmin - ce).max(0.0).min(oc.cut.radius));
                                        let (d0_c, d1_c) = if oc.cut.flipped { (d_lo_e + rise, d_hi_e) } else { (d_lo_e, d_hi_e - rise) };
                                        if d1_c <= d0_c + 1e-9 {
                                            continue;
                                        }
                                        let ya_r = (oc.axis_depth - d1_c) / oc.sin_d;
                                        let yb_r = (oc.axis_depth - d0_c) / oc.sin_d;
                                        let oy0_r = ya_r.min(yb_r).max(y_lo);
                                        let oy1_r = ya_r.max(yb_r).min(y_hi);
                                        if oy1_r <= oy0_r + 1e-9 {
                                            continue;
                                        }
                                        // R40-P0-02: Certify the FULL inflated exclusion envelope inside `[rx0, rx1] × [ry0, ry1]`!
                                        let req_pad = half_req + CLIPPER_QUANT_EPS;
                                        if !inflated_rect_covered_in_cell_f64(ex0, oy0_r, ex1, oy1_r, req_pad, rx0, ry0, rx1, ry1, &emitted_oc) {
                                            d.partial_obs_recovered += 1;
                                            let pre_len = cut_polys.len();
                                            if push_inflated_rect(ex0 - 1e-4, oy0_r, ex1 + 1e-4, oy1_r, rx0, ry0, rx1, ry1, pad_c, &mut cut_polys)? {
                                                mark_obl_applied(false);
                                                return Ok(None);
                                            }
                                            if cut_polys.len() > pre_len {
                                                emitted_oc.push(cut_polys[cut_polys.len() - 1].clone());
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    } else if oc.sin_d.abs() > 1e-9 {
                        // General-angle curved/sloping oblique cut (R24-P1-02 & R25-P0-03):
                        // Build the conservative 2D unclipped cut envelope across `[za, zb]` AND
                        // intersect it in 2D with the exact swept clip polygon `cr_clip_reg` via
                        // Clipper2 — so a curved capsule / sloping clip-edge intersection can NEVER
                        // slip between discrete X probes!
                        if oc.cos_d.abs() < 1e-3 {
                            return Err(());
                        }
                        let clip_ref = oc.cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                        let mut x_breaks: Vec<f64> = Vec::new();
                        let mut cr_clip_reg: Option<Region> = None;
                        let mut skip_cut = false;
                        if let Some(cr) = clip_ref {
                            let inv_c = 1.0 / oc.cos_d;
                            let shift_a = (za - oc.axis_depth) * oc.sin_d;
                            let shift_b = (zb - oc.axis_depth) * oc.sin_d;
                            let flip_w = inv_c < 0.0;
                            let cr_a = Region::new(
                                cr.loops()
                                    .iter()
                                    .map(|lp| {
                                        let mut pts: Vec<P2> = lp
                                            .iter()
                                            .map(|pt| P2::new(pt.x, (pt.y - shift_a) * inv_c))
                                            .collect();
                                        if flip_w {
                                            pts.reverse();
                                        }
                                        pts
                                    })
                                    .collect(),
                            );
                            let dy_gc = -(shift_b - shift_a) * inv_c;
                            let cr_swept = sweep_region_y(&cr_a, dy_gc)?;
                            let cell_win = rect_region(x_lo, y_lo, x_hi, y_hi);
                            let cr_clip = cr_swept.intersection(&cell_win).map_err(|_| ())?;
                            if cr_clip.is_empty() {
                                skip_cut = true;
                            } else {
                                for lp in cr_clip.loops() {
                                    for pt in lp {
                                        if pt.x > x_lo + 1e-6 && pt.x < x_hi - 1e-6 {
                                            x_breaks.push(pt.x);
                                        }
                                    }
                                }
                                cr_clip_reg = Some(cr_clip);
                            }
                        }
                        if !skip_cut {
                            let n_f = ((x_hi - x_lo) / 0.025).ceil();
                            if !n_f.is_finite() || n_f > 1024.0 {
                                return Err(());
                            }
                            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                            let n_u = (n_f as usize).max(8);
                            for sx in 0..=n_u {
                                x_breaks.push(x_lo + (x_hi - x_lo) * (sx as f64) / (n_u as f64));
                            }
                            let cr_rad = r_out;
                            for xe in [
                                oc.cut.a[0],
                                oc.cut.b[0],
                                oc.cut.a[0] - cr_rad,
                                oc.cut.a[0] + cr_rad,
                                oc.cut.b[0] - cr_rad,
                                oc.cut.b[0] + cr_rad,
                            ] {
                                if xe > x_lo + 1e-6 && xe < x_hi - 1e-6 {
                                    x_breaks.push(xe);
                                }
                            }
                            x_breaks.sort_by(|a, b| a.total_cmp(b));
                            x_breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-6);
                            if x_breaks.len() > 2048 {
                                return Err(());
                            }
                            // R24-P1-02: Exact inverse-transform Z-slab depth/Y padding across `[za, zb]`!
                            let half_dz = 0.5 * (zb - za);
                            let d_pad = half_dz / oc.cos_d.abs() + 1e-6;
                            let dy_pad = half_dz * (oc.sin_d / oc.cos_d).abs() + 1e-6;
                            if !d_pad.is_finite() || !dy_pad.is_finite() || d_pad > 2.0 || dy_pad > 2.0 {
                                return Err(());
                            }
                            let seg_len = (oc.cut.b[0] - oc.cut.a[0]).hypot(oc.cut.b[1] - oc.cut.a[1]);
                            let slope_rate = if oc.cut.is_sloping() && seg_len > 1e-9 {
                                (oc.cut.d_hi_b - oc.cut.d_hi_a)
                                    .abs()
                                    .max((oc.cut.d_lo_b - oc.cut.d_lo_a).abs())
                                    / seg_len
                            } else {
                                0.0
                            };
                            let mut strips: Option<Region> = None;
                            for xw in x_breaks.windows(2) {
                                let (xa, xb) = (xw[0], xw[1]);
                                if xb - xa <= 1e-6 {
                                    continue;
                                }
                                let half_dx = 0.5 * (xb - xa);
                                let x_pad = half_dx * slope_rate;
                                let mut oc_pad = oc;
                                // R25-P0-03: Evaluate UNCLIPPED obstacle over `[xa, xb]`; intersect
                                // with exact 2D `cr_clip_reg` afterwards!
                                // R25-P0-03 & R26-P0-03: Evaluate UNCLIPPED obstacle at `xm` with
                                // certified radial strip lower bound `x_half_pad = half_dx` across
                                // Flat, Cone, Ball, and Bull (plus endpoints for exact coverage),
                                // then intersect the 2D obstacle with `cr_clip_reg`!
                                oc_pad.cut.clip_idx = None;
                                oc_pad.cut.d_lo_a -= d_pad + x_pad;
                                oc_pad.cut.d_lo_b -= d_pad + x_pad;
                                oc_pad.cut.d_hi_a += d_pad + x_pad;
                                oc_pad.cut.d_hi_b += d_pad + x_pad;
                                let xm = 0.5 * (xa + xb);
                                for (x_s, pad_r) in [(xm, half_dx), (xa, 0.0), (xb, 0.0)] {
                                    tmp_chords.clear();
                                    oblique_cut_line_chords(oc_pad, zm, x_s, y_lo - dy_pad, y_hi + dy_pad, true, pad_r, &mut tmp_chords)?;
                                    for &(c0, c1) in &tmp_chords {
                                        let r_strip = rect_region(xa, (c0 - dy_pad).max(y_lo), xb, (c1 + dy_pad).min(y_hi));
                                        strips = Some(match strips {
                                            None => r_strip,
                                            Some(acc) => acc.union(&r_strip).map_err(|_| ())?,
                                        });
                                    }
                                }
                            }
                            if let Some(mut st_reg) = strips
                                && !st_reg.is_empty()
                            {
                                if let Some(ref cr_clip) = cr_clip_reg {
                                    st_reg = st_reg.intersection(cr_clip).map_err(|_| ())?;
                                }
                                if !st_reg.is_empty() {
                                    let adj_gc = maybe_inflate(st_reg)?;
                                    if !adj_gc.is_empty() {
                                        cut_polys.push(adj_gc);
                                    }
                                }
                            }
                        }
                        // R38-P0-01 & R38-P1-03: Check unquantized `cr` edges clipped strictly to
                        // the physical capsule against ACTUAL emitted obstacles (`cut_polys[polys_before_obl..]`)!
                        if let Some(cr) = clip_ref {
                            let inv_c = 1.0 / oc.cos_d;
                            let shift_a = (za - oc.axis_depth) * oc.sin_d;
                            let shift_b = (zb - oc.axis_depth) * oc.sin_d;
                            let dy_gc = -(shift_b - shift_a) * inv_c;
                            let pad_gc = half_req + CLIPPER_INFLATE_QUANT_EPS;
                            let mut emitted_gc = cut_polys[polys_before_obl..].to_vec();
                            // R39-P1-03: Exact source-space Y image of the current target cell/slab
                            // `[x_lo, x_hi] × [y_lo, y_hi] × [za, zb]` so sloping ramp depths are
                            // ALWAYS computed strictly locally (1-segment == 12-segment invariance!).
                            let mut ys_cell_lo = f64::INFINITY;
                            let mut ys_cell_hi = f64::NEG_INFINITY;
                            for yt_e in [y_lo, y_hi] {
                                for zt_e in [za, zb] {
                                    let ys_v = yt_e * oc.cos_d + (zt_e - oc.axis_depth) * oc.sin_d;
                                    ys_cell_lo = ys_cell_lo.min(ys_v);
                                    ys_cell_hi = ys_cell_hi.max(ys_v);
                                }
                            }
                            for lp in cr.loops() {
                                if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                    continue;
                                }
                                let n = lp.len();
                                for k in 0..n {
                                    let raw_a = lp[k];
                                    let raw_b = lp[(k + 1) % n];
                                    // Clip to target cell/slab source image FIRST (R39-P1-03),
                                    // THEN to the exact physical cutter capsule (R38-P1-03)!
                                    let Some((ba, bb)) = clip_seg_to_box_f64(raw_a, raw_b, x_lo, ys_cell_lo, x_hi, ys_cell_hi) else {
                                        continue;
                                    };
                                    let loc_a = raw_a.lerp(raw_b, ba);
                                    let loc_b = raw_a.lerp(raw_b, bb);
                                    let Some((ca, cb)) = clip_seg_to_capsule_f64([loc_a.x, loc_a.y], [loc_b.x, loc_b.y], oc.cut.a, oc.cut.b, r_out + 1e-6) else {
                                        continue;
                                    };
                                    let a_s = loc_a.lerp(loc_b, ca);
                                    let b_s = loc_a.lerp(loc_b, cb);
                                    let (d_lo_e, d_hi_e) = if oc.cut.is_sloping() {
                                        let sx = oc.cut.b[0] - oc.cut.a[0];
                                        let sy = oc.cut.b[1] - oc.cut.a[1];
                                        let sl2 = sx * sx + sy * sy;
                                        if sl2 > 0.0 {
                                            let slen = sl2.sqrt();
                                            let proj = |p: P2| ((p.x - oc.cut.a[0]) * sx + (p.y - oc.cut.a[1]) * sy) / sl2;
                                            let pad_t = (r_out + 1e-6) / slen;
                                            let t0 = (proj(a_s).min(proj(b_s)) - pad_t).clamp(0.0, 1.0);
                                            let t1 = (proj(a_s).max(proj(b_s)) + pad_t).clamp(0.0, 1.0);
                                            let dl0 = oc.cut.d_lo_a + (oc.cut.d_lo_b - oc.cut.d_lo_a) * t0;
                                            let dl1 = oc.cut.d_lo_a + (oc.cut.d_lo_b - oc.cut.d_lo_a) * t1;
                                            let dh0 = oc.cut.d_hi_a + (oc.cut.d_hi_b - oc.cut.d_hi_a) * t0;
                                            let dh1 = oc.cut.d_hi_a + (oc.cut.d_hi_b - oc.cut.d_hi_a) * t1;
                                            (dl0.min(dl1), dh0.max(dh1))
                                        } else {
                                            oc.cut.depth_envelope()
                                        }
                                    } else {
                                        oc.cut.depth_envelope()
                                    };
                                    let dmin = seg_seg_dist_f64([a_s.x, a_s.y], [b_s.x, b_s.y], oc.cut.a, oc.cut.b);
                                    let rise = oc.cut.tip.rise((dmin - ce).max(0.0).min(oc.cut.radius));
                                    let (d0_c, d1_c) = if oc.cut.flipped { (d_lo_e + rise, d_hi_e) } else { (d_lo_e, d_hi_e - rise) };
                                    if d1_c <= d0_c + 1e-9 {
                                        continue;
                                    }
                                    let mut ys0_g = f64::INFINITY;
                                    let mut ys1_g = f64::NEG_INFINITY;
                                    for z_e in [za, zb] {
                                        for d_e in [d0_c, d1_c] {
                                            let yv = (oc.axis_depth + (z_e - oc.axis_depth) * oc.cos_d - d_e) / oc.sin_d;
                                            ys0_g = ys0_g.min(yv);
                                            ys1_g = ys1_g.max(yv);
                                        }
                                    }
                                    let sy0 = y_lo.max(ys0_g);
                                    let sy1 = y_hi.min(ys1_g);
                                    if sy1 <= sy0 {
                                        continue;
                                    }
                                    let a0 = P2::new(a_s.x, (a_s.y - shift_a) * inv_c);
                                    let b0 = P2::new(b_s.x, (b_s.y - shift_a) * inv_c);
                                    // R41-P0-02 & R42-P2-02: Recover COMPLETE projected swept quadrilateral `quad(a0, b0, b1, a1)`!
                                    let rc_gc = recover_swept_edge_quad_in_cell_f64(
                                        a0, b0, dy_gc, x_lo, sy0, x_hi, sy1,
                                        half_req, pad_gc, rx0, ry0, rx1, ry1,
                                        &mut emitted_gc, &mut cut_polys,
                                    );
                                    if rc_gc > 0 {
                                        d.partial_obs_recovered += 1;
                                        if rc_gc == 1 {
                                            d.gen_quad_obs_recovered += 1;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if cut_polys.len() > polys_before_obl {
                        mark_obl_applied(false);
                    }
                }
                ObsEntry::ObliqueRegion(idx) => {
                    if outer_survivor {
                        // R30: Certified INNER subset `C_in(oreg) ⊆ ⋂_{z∈[za,zb]} oreg(z)` for
                        // `90°/270°` and `0°/180°` oblique regions (verified via exact
                        // `region_strictly_covers_box`, 100% sound for non-convex polygons!).
                        let oreg = &field.oblique_regions[idx];
                        if oreg.cos_d.abs() <= 1e-6 && oreg.sin_d.abs() > 1e-9 {
                            let ysa = (za - oreg.axis_depth) * oreg.sin_d;
                            let ysb = (zb - oreg.axis_depth) * oreg.sin_d;
                            let ys_lo = ysa.min(ysb);
                            let ys_hi = ysa.max(ysb);
                            let ya = (oreg.axis_depth - oreg.d_hi) / oreg.sin_d;
                            let yb = (oreg.axis_depth - oreg.d_lo) / oreg.sin_d;
                            let oy0 = ya.min(yb);
                            let oy1 = ya.max(yb);
                            let cy0 = oy0.max(ry0);
                            let cy1 = oy1.min(ry1);
                            if cy1 > cy0 + 1e-6 {
                                let mut ca: Vec<(f64, f64)> = Vec::new();
                                let mut cb: Vec<(f64, f64)> = Vec::new();
                                region_line_chords(&oreg.region, ysa, rx0 - 1e-3, rx1 + 1e-3, false, &mut ca);
                                region_line_chords(&oreg.region, ysb, rx0 - 1e-3, rx1 + 1e-3, false, &mut cb);
                                for &(a0, a1) in &ca {
                                    for &(b0, b1) in &cb {
                                        let ux0 = a0.max(b0);
                                        let ux1 = a1.min(b1);
                                        let cx0 = ux0.max(rx0);
                                        let cx1 = ux1.min(rx1);
                                        if cx1 > cx0 + 1e-6
                                            && crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                                &oreg.region,
                                                cx0,
                                                ys_lo,
                                                cx1,
                                                ys_hi,
                                            )
                                        {
                                            if ux0 <= rx0 - 1e-9
                                                && ux1 >= rx1 + 1e-9
                                                && oy0 <= ry0 - 1e-9
                                                && oy1 >= ry1 + 1e-9
                                                && crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                                    &oreg.region,
                                                    rx0 - 1e-8,
                                                    ys_lo,
                                                    rx1 + 1e-8,
                                                    ys_hi,
                                                )
                                            {
                                                return Ok(None);
                                            }
                                            let qx0 = cx0 + CLIPPER_QUANT_EPS;
                                            let qx1 = cx1 - CLIPPER_QUANT_EPS;
                                            let qy0 = cy0 + CLIPPER_QUANT_EPS;
                                            let qy1 = cy1 - CLIPPER_QUANT_EPS;
                                            if qx1 > qx0 + 1e-6 && qy1 > qy0 + 1e-6 {
                                                cut_polys.push(rect_region(qx0, qy0, qx1, qy1));
                                            }
                                        }
                                    }
                                }
                            }
                        } else if oreg.sin_d.abs() <= 1e-9 && oreg.cos_d.abs() > 1e-6 {
                            let (z_src_lo, z_src_hi) = if oreg.cos_d > 0.0 {
                                (za, zb)
                            } else {
                                (2.0 * oreg.axis_depth - zb, 2.0 * oreg.axis_depth - za)
                            };
                            if oreg.d_lo <= z_src_lo + 1e-6 && oreg.d_hi >= z_src_hi - 1e-6 {
                                let reg_mapped = if oreg.cos_d > 0.0 {
                                    oreg.region.clone()
                                } else {
                                    Region::new(
                                        oreg.region
                                            .loops()
                                            .iter()
                                            .map(|lp| {
                                                let mut pts: Vec<P2> = lp.iter().map(|p| P2::new(p.x, -p.y)).collect();
                                                pts.reverse();
                                                pts
                                            })
                                            .collect(),
                                    )
                                };
                                if crate::cmd::cam_stock::region_strictly_covers_box_exact(&reg_mapped, rx0, ry0, rx1, ry1) {
                                    return Ok(None);
                                }
                                let loc = reg_mapped.intersection(&win_reg).map_err(|_| ())?;
                                if !loc.is_empty() && loc.area().abs() > RAW_AREA_EPS {
                                    let adj = maybe_inflate(loc)?;
                                    for piece in try_split_region_components(&adj)? {
                                        if poly_covered_by_region_f64(&piece, &reg_mapped) {
                                            cut_polys.push(piece);
                                        }
                                    }
                                }
                            }
                        }
                        continue;
                    }
                    let oreg = &field.oblique_regions[idx];
                    let x_lo = (rx0 - half_req).max(win_x0);
                    let x_hi = (rx1 + half_req).min(win_x1);
                    let y_lo = (ry0 - half_req).max(win_y0);
                    let y_hi = (ry1 + half_req).min(win_y1);
                    if oreg.cos_d.abs() <= 1e-6 && oreg.sin_d.abs() > 1e-9 {
                        // R23-P0-02: Exact swept X-projection of `oreg.region ∩ ([x_lo, x_hi] × [ys_lo, ys_hi])`
                        // across the ENTIRE Z-slab `[za, zb]` — diagonal separators can NEVER leave a
                        // midpoint sampling tunnel!
                        let ysa = (za - oreg.axis_depth) * oreg.sin_d;
                        let ysb = (zb - oreg.axis_depth) * oreg.sin_d;
                        let ys_lo = ysa.min(ysb);
                        let ys_hi = ysa.max(ysb);
                        let ya = (oreg.axis_depth - oreg.d_hi) / oreg.sin_d;
                        let yb = (oreg.axis_depth - oreg.d_lo) / oreg.sin_d;
                        let oy0 = ya.min(yb);
                        let oy1 = ya.max(yb);
                        if oy1 > y_lo && oy0 < y_hi {
                            // R42-P1-03: Exact 4-corner axis-aligned rectangle fast path ONLY (never
                            // approximate area, which can swallow a small notch on a large rectangle!).
                            let mut handled_rect = false;
                            if oreg.region.loops().len() == 1
                                && let Some(rb) = oreg.region.bounds()
                            {
                                let lp = &oreg.region.loops()[0];
                                let rect_area = (rb.max.x - rb.min.x).max(0.0) * (rb.max.y - rb.min.y).max(0.0);
                                let is_exact_rect = lp.len() == 4
                                    && rb.max.x > rb.min.x + 1e-12
                                    && rb.max.y > rb.min.y + 1e-12
                                    && (loop_signed_area(lp).abs() - rect_area).abs() <= 1e-11 * rect_area.max(1.0)
                                    && lp.iter().all(|p| {
                                        ((p.x - rb.min.x).abs() <= 1e-12 || (p.x - rb.max.x).abs() <= 1e-12)
                                            && ((p.y - rb.min.y).abs() <= 1e-12 || (p.y - rb.max.y).abs() <= 1e-12)
                                    });
                                if is_exact_rect {
                                    handled_rect = true;
                                    if rb.max.y > ys_lo + 1e-9 && rb.min.y < ys_hi - 1e-9 {
                                        let cx0 = rb.min.x.max(x_lo);
                                        let cx1 = rb.max.x.min(x_hi);
                                        if cx1 > cx0 + 1e-9
                                            && push_inflated_rect(cx0, oy0, cx1, oy1, rx0, ry0, rx1, ry1, eff_rect_inf, &mut cut_polys)?
                                        {
                                            return Ok(None);
                                        }
                                    }
                                }
                            }
                            if !handled_rect {
                                let strip_box = rect_region(x_lo, ys_lo, x_hi, ys_hi);
                                for src_comp in try_split_region_components(&oreg.region)? {
                                    if crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(
                                        &src_comp, x_lo, ys_lo, x_hi, ys_hi,
                                    ) {
                                        continue;
                                    }
                                    let pad_or_orth = eff_rect_inf.max(half_req + CLIPPER_INFLATE_QUANT_EPS);
                                    let req_pad_or = half_req + CLIPPER_QUANT_EPS;
                                    // R42-P0-01: Unquantized fast path when `src_comp` strictly covers the narrow strip!
                                    if crate::cmd::cam_stock::region_strictly_covers_box_exact(&src_comp, x_lo, ys_lo, x_hi, ys_hi) {
                                        if push_inflated_rect(x_lo, oy0, x_hi, oy1, rx0, ry0, rx1, ry1, pad_or_orth, &mut cut_polys)? {
                                            return Ok(None);
                                        }
                                        continue;
                                    }
                                    let inter = src_comp.intersection(&strip_box).map_err(|_| ())?;
                                    let mut emitted_or_orth: Vec<Region> = Vec::new();
                                    for comp in try_split_region_components(&inter)? {
                                        if let Some(cb) = comp.bounds() {
                                            let pre_len = cut_polys.len();
                                            if push_inflated_rect(cb.min.x, oy0, cb.max.x, oy1, rx0, ry0, rx1, ry1, pad_or_orth, &mut cut_polys)? {
                                                return Ok(None);
                                            }
                                            if cut_polys.len() > pre_len {
                                                emitted_or_orth.push(cut_polys[cut_polys.len() - 1].clone());
                                            }
                                        }
                                    }
                                    // R41-P0-01 & R42-P0-01: Certify BOTH unquantized interior chords AND
                                    // clipped boundary edges against actual emitted 2D polygons!
                                    if crate::cmd::cam_stock::region_overlaps_box_interior(&src_comp, x_lo, ys_lo, x_hi, ys_hi) {
                                        let mut mid_chords: Vec<(f64, f64)> = Vec::new();
                                        region_line_chords(&src_comp, 0.5 * (ys_lo + ys_hi), x_lo, x_hi, false, &mut mid_chords);
                                        for &(ix0, ix1) in &mid_chords {
                                            if !inflated_rect_covered_in_cell_f64(ix0, oy0, ix1, oy1, req_pad_or, rx0, ry0, rx1, ry1, &emitted_or_orth) {
                                                d.partial_obs_recovered += 1;
                                                d.orth_reg_obs_recovered += 1;
                                                let pre_len = cut_polys.len();
                                                if push_inflated_rect(ix0 - 1e-4, oy0, ix1 + 1e-4, oy1, rx0, ry0, rx1, ry1, pad_or_orth, &mut cut_polys)? {
                                                    return Ok(None);
                                                }
                                                if cut_polys.len() > pre_len {
                                                    emitted_or_orth.push(cut_polys[cut_polys.len() - 1].clone());
                                                }
                                            }
                                        }
                                        for lp in src_comp.loops() {
                                            if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                                continue;
                                            }
                                            let n = lp.len();
                                            for k in 0..n {
                                                let a_pt = lp[k];
                                                let b_pt = lp[(k + 1) % n];
                                                if let Some((ta, tb)) = clip_seg_to_box_f64(a_pt, b_pt, x_lo, ys_lo, x_hi, ys_hi) {
                                                    let pa = a_pt.lerp(b_pt, ta);
                                                    let pb = a_pt.lerp(b_pt, tb);
                                                    let ex0 = pa.x.min(pb.x);
                                                    let ex1 = pa.x.max(pb.x);
                                                    if !inflated_rect_covered_in_cell_f64(ex0, oy0, ex1, oy1, req_pad_or, rx0, ry0, rx1, ry1, &emitted_or_orth) {
                                                        d.partial_obs_recovered += 1;
                                                        d.orth_reg_obs_recovered += 1;
                                                        let pre_len = cut_polys.len();
                                                        if push_inflated_rect(ex0 - 1e-4, oy0, ex1 + 1e-4, oy1, rx0, ry0, rx1, ry1, pad_or_orth, &mut cut_polys)? {
                                                            return Ok(None);
                                                        }
                                                        if cut_polys.len() > pre_len {
                                                            emitted_or_orth.push(cut_polys[cut_polys.len() - 1].clone());
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                        if emitted_or_orth.is_empty() {
                                            d.partial_obs_recovered += 1;
                                            d.orth_reg_obs_recovered += 1;
                                            let Some(rb) = src_comp.bounds() else { return Err(()) };
                                            let cx0 = rb.min.x.max(x_lo);
                                            let cx1 = rb.max.x.min(x_hi);
                                            if cx1 > cx0 + 1e-12
                                                && push_inflated_rect(cx0, oy0, cx1, oy1, rx0, ry0, rx1, ry1, pad_or_orth, &mut cut_polys)?
                                            {
                                                return Ok(None);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    } else if oreg.sin_d.abs() > 1e-9 {
                        // R23-P0-02: Exact vertical-translation Minkowski sweep of `oreg.region` across `[za, zb]`!
                        let mut ys0 = f64::INFINITY;
                        let mut ys1 = f64::NEG_INFINITY;
                        for z_e in [za, zb] {
                            for d_e in [oreg.d_lo, oreg.d_hi] {
                                let yv = (oreg.axis_depth + (z_e - oreg.axis_depth) * oreg.cos_d - d_e) / oreg.sin_d;
                                ys0 = ys0.min(yv);
                                ys1 = ys1.max(yv);
                            }
                        }
                        let slab_y0 = y_lo.max(ys0);
                        let slab_y1 = y_hi.min(ys1);
                        let inv_c = 1.0 / oreg.cos_d;
                        let shift_a = (za - oreg.axis_depth) * oreg.sin_d;
                        let shift_b = (zb - oreg.axis_depth) * oreg.sin_d;
                        let oreg_hits_slab = oreg.region.bounds().is_some_and(|rb| {
                            let yt0 = ((rb.min.y - shift_a) * inv_c)
                                .min((rb.min.y - shift_b) * inv_c)
                                .min((rb.max.y - shift_a) * inv_c)
                                .min((rb.max.y - shift_b) * inv_c);
                            let yt1 = ((rb.min.y - shift_a) * inv_c)
                                .max((rb.min.y - shift_b) * inv_c)
                                .max((rb.max.y - shift_a) * inv_c)
                                .max((rb.max.y - shift_b) * inv_c);
                            rb.max.x >= x_lo - 1e-6
                                && rb.min.x <= x_hi + 1e-6
                                && yt1 >= slab_y0 - 1e-6
                                && yt0 <= slab_y1 + 1e-6
                        });
                        if slab_y1 > slab_y0 && oreg_hits_slab {
                            let flip_winding = inv_c < 0.0;
                            let mapped_a = Region::new(
                                oreg.region
                                    .loops()
                                    .iter()
                                    .map(|lp| {
                                        let mut pts: Vec<P2> = lp
                                            .iter()
                                            .map(|pt| P2::new(pt.x, (pt.y - shift_a) * inv_c))
                                            .collect();
                                        if flip_winding {
                                            pts.reverse();
                                        }
                                        pts
                                    })
                                    .collect(),
                            );
                            let dy_sweep = -(shift_b - shift_a) * inv_c;
                            let swept = sweep_region_y(&mapped_a, dy_sweep)?;
                            let slab_win = rect_region(x_lo, slab_y0, x_hi, slab_y1);
                            let clipped = swept.intersection(&slab_win).map_err(|_| ())?;
                            let mut adj_oreg = Region::empty();
                            if !clipped.is_empty() {
                                adj_oreg = maybe_inflate(clipped)?;
                                if !adj_oreg.is_empty() {
                                    cut_polys.push(adj_oreg.clone());
                                }
                            }
                            // R36-P0-01: Check EVERY positive loop/edge of the ORIGINAL unquantized
                            // `mapped_a` + exact vertical sweep `dy_sweep` so a sub-micron slit
                            // that vanished inside `sweep_region_y` (or a multi-loop region where
                            // another loop survived) is always conservatively recovered!
                            let pad_or = half_req + CLIPPER_INFLATE_QUANT_EPS;
                            let mut emitted_oreg: Vec<Region> = Vec::new();
                            if !adj_oreg.is_empty() {
                                emitted_oreg.push(adj_oreg.clone());
                            }
                            for lp in mapped_a.loops() {
                                if lp.len() < 3 || loop_signed_area(lp).abs() <= RAW_AREA_EPS {
                                    continue;
                                }
                                let (mut lx0, mut lx1, mut ly0, mut ly1) =
                                    (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                                for pt in lp {
                                    lx0 = lx0.min(pt.x);
                                    lx1 = lx1.max(pt.x);
                                    ly0 = ly0.min(pt.y).min(pt.y + dy_sweep);
                                    ly1 = ly1.max(pt.y).max(pt.y + dy_sweep);
                                }
                                if lx1 < x_lo - 1e-9 || lx0 > x_hi + 1e-9 || ly1 < slab_y0 - 1e-9 || ly0 > slab_y1 + 1e-9 {
                                    continue;
                                }
                                let n = lp.len();
                                let mut had_edge_inside = false;
                                for k in 0..n {
                                    let a0 = lp[k];
                                    let b0 = lp[(k + 1) % n];
                                    let mut q_test = [a0, b0, P2::new(b0.x, b0.y + dy_sweep), P2::new(a0.x, a0.y + dy_sweep)];
                                    if loop_signed_area(&q_test) < 0.0 {
                                        q_test.reverse();
                                    }
                                    if !clip_poly_box_2d_f64(&q_test, x_lo, slab_y0, x_hi, slab_y1).is_empty()
                                        || clip_seg_to_box_f64(a0, b0, x_lo, slab_y0, x_hi, slab_y1).is_some()
                                    {
                                        had_edge_inside = true;
                                        let rc_or = recover_swept_edge_quad_in_cell_f64(
                                            a0, b0, dy_sweep, x_lo, slab_y0, x_hi, slab_y1,
                                            half_req, pad_or, rx0, ry0, rx1, ry1,
                                            &mut emitted_oreg, &mut cut_polys,
                                        );
                                        if rc_or > 0 {
                                            d.partial_obs_recovered += 1;
                                            if rc_or == 1 {
                                                d.gen_quad_obs_recovered += 1;
                                            }
                                        }
                                    }
                                }
                                if !had_edge_inside && adj_oreg.is_empty() {
                                    // R37-P1-01: Test enclosure against the COMPLETE `mapped_a`
                                    // (preserving ALL hole loops!) so a protected uncut rail inside
                                    // a hole-bearing cutting region is NEVER filled!
                                    let mid_pt = P2::new(0.5 * (x_lo + x_hi), 0.5 * (slab_y0 + slab_y1));
                                    let hit_mid = crate::cmd::cam_stock::region_contains_closed(&mapped_a, mid_pt)
                                        || crate::cmd::cam_stock::region_contains_closed(&mapped_a, P2::new(mid_pt.x, mid_pt.y - dy_sweep))
                                        || crate::cmd::cam_stock::region_contains_closed(&mapped_a, P2::new(mid_pt.x, mid_pt.y - 0.5 * dy_sweep));
                                    if hit_mid {
                                        d.partial_obs_recovered += 1;
                                        let bx0 = lx0.max(x_lo);
                                        let by0 = ly0.max(slab_y0);
                                        let bx1 = lx1.min(x_hi);
                                        let by1 = ly1.min(slab_y1);
                                        if bx1 > bx0 + 1e-12
                                            && by1 > by0 + 1e-12
                                            && push_inflated_rect(bx0, by0, bx1, by1, rx0, ry0, rx1, ry1, pad_or, &mut cut_polys)?
                                        {
                                            return Ok(None);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            // Exact integer-grid chunked subtraction: prevents O(K^2) Clipper2 BuildIntersectList
            // blowup when a helical bore or dense circular pocket puts hundreds of overlapping
            // capsules in one cell, and early-exits the moment the cell is completely cleared!
            if cut_polys.len() >= 16 {
                let end = start + offset + 1;
                let mut s = surv_acc.take().unwrap_or_else(make_base_rect);
                for chunk in cut_polys.chunks(16) {
                    s = subtract_chunk(&s, chunk)?;
                    if s.is_empty() || s.area().abs() <= RAW_AREA_EPS {
                        if end <= fixed && checkpoints.len() < 512 {
                            checkpoints.push((end, Region::empty()));
                        }
                        return Ok(None);
                    }
                }
                cut_polys.clear();
                remaining = subject_box(Some(&s));
                if end <= fixed && checkpoints.len() < 512 {
                    checkpoints.push((end, s.clone()));
                }
                surv_acc = Some(s);
            }
        }

        if cut_polys.is_empty() {
            return match surv_acc {
                Some(s) => Ok(Some(RawSlice::Poly(s))),
                None => Ok(Some(RawSlice::Rect([rx0, ry0, rx1, ry1]))),
            };
        }

        // R33-P0-01: In `OuterSurvivor`, round the initial cell rectangle OUTWARD to integer
        // microns so non-micron blank/cell boundaries can NEVER shrink away a real survivor!
        // Subtract `cut_polys` in small unsimplified chunks (exact integer-grid set difference,
        // zero simplification nibble, O(K) instead of O(K^2) on dense helix/arc toolpaths!).
        let mut surv = surv_acc.unwrap_or_else(make_base_rect);
        for chunk in cut_polys.chunks(16) {
            surv = subtract_chunk(&surv, chunk)?;
            if surv.is_empty() || surv.area().abs() <= RAW_AREA_EPS {
                return Ok(None);
            }
        }
        Ok(Some(RawSlice::Poly(surv)))
    };

    #[cfg(test)]
    if let [TargetQuery::SliceProbe { ci, cj, za, zb, out }] = queries {
        let raw_to_reg = |rs: Option<RawSlice>| -> Option<Region> {
            match rs? {
                RawSlice::Rect(b) => Some(rect_region_poly(b[0], b[1], b[2], b[3])),
                RawSlice::Poly(r) => Some(r),
            }
        };
        let cx0 = grid_x(*ci);
        let cy0 = grid_y(*cj);
        let cx1 = grid_x(*ci + 1);
        let cy1 = grid_y(*cj + 1);
        let obs_k = cell_obs.get(*cj * nx + *ci).map(|v| v.as_slice()).unwrap_or(&[]);
        let plan = prepare_cuts(obs_k, [cx0, cy0, cx1, cy1], half_req);
        let mut probe_work = SliceWork::default();
        let s_eroded = build_cell_raw_slice(*ci, *cj, cx0, cy0, cx1, cy1, *za, *zb, &plan, SliceBound::Eroded, &mut probe_work)
            .ok()
            .and_then(raw_to_reg);
        let s_inner = build_cell_raw_slice(*ci, *cj, cx0, cy0, cx1, cy1, *za, *zb, &plan, SliceBound::InnerCertified, &mut probe_work)
            .ok()
            .and_then(raw_to_reg);
        let s_outer = build_cell_raw_slice(*ci, *cj, cx0, cy0, cx1, cy1, *za, *zb, &plan, SliceBound::OuterSurvivor, &mut probe_work)
            .ok()
            .and_then(raw_to_reg);
        merge_slice_stats(probe_work.diag);
        *out.borrow_mut() = Some((s_eroded, s_inner, s_outer));
        if let Some(st) = stats.as_deref_mut() {
            st.oblique_arc_obstacles_processed += diag_oblique_arcs.get();
            st.oblique_arc_eroded_applied += diag_oblique_arcs_eroded.get();
            st.oblique_arc_inner_applied += diag_oblique_arcs_inner.get();
            st.oblique_arc_outer_applied += diag_oblique_arcs_outer.get();
            st.partial_obs_recovered += diag_partial_obs_recovered.get();
            st.orth_flat_obs_recovered += diag_orth_flat_obs_recovered.get();
            st.orth_reg_obs_recovered += diag_orth_reg_obs_recovered.get();
            st.gen_quad_obs_recovered += diag_gen_quad_obs_recovered.get();
            st.stationary_ball_obs_recovered += diag_stationary_ball_obs_recovered.get();
        }
        return Attachment::Held;
    }

    // Intersect two XY-eroded raw slices (used for exact 3D Z-erosion `E_z` over `[z - half_z, z + half_z]`).
    let intersect_raw_slices = |a: &RawSlice, b: &RawSlice, memo: &mut BooleanMemo| -> std::result::Result<Option<RawSlice>, ()> {
        match (a, b) {
            (RawSlice::Rect(ba), RawSlice::Rect(bb)) => {
                let x0 = ba[0].max(bb[0]);
                let y0 = ba[1].max(bb[1]);
                let x1 = ba[2].min(bb[2]);
                let y1 = ba[3].min(bb[3]);
                if x1 > x0 + 1e-5 && y1 > y0 + 1e-5 {
                    Ok(Some(RawSlice::Rect([x0, y0, x1, y1])))
                } else {
                    Ok(None)
                }
            }
            (RawSlice::Poly(ra), RawSlice::Rect(bb)) | (RawSlice::Rect(bb), RawSlice::Poly(ra)) => {
                let rb = rect_region(bb[0], bb[1], bb[2], bb[3]);
                let inter = memo.eval(ra, std::slice::from_ref(&rb), || ra.intersection(&rb).map_err(|_| ()))?;
                if inter.area().abs() > RAW_AREA_EPS {
                    Ok(Some(RawSlice::Poly(inter)))
                } else {
                    Ok(None)
                }
            }
            (RawSlice::Poly(ra), RawSlice::Poly(rb)) => {
                let inter = memo.eval(ra, std::slice::from_ref(rb), || ra.intersection(rb).map_err(|_| ()))?;
                if inter.area().abs() > RAW_AREA_EPS {
                    Ok(Some(RawSlice::Poly(inter)))
                } else {
                    Ok(None)
                }
            }
        }
    };

    // Split a 3D-eroded (`E_xy ⊗ E_z`) slice into connected `CompShape`s with Clipper2 `Milli`-safe
    // boundary portals, merging consecutive identical single-Rect slices to keep the graph compact.
    let split_raw_to_comps = |raw: &RawSlice,
                              cell_x0: f64,
                              cell_y0: f64,
                              cell_x1: f64,
                              cell_y1: f64,
                              out: &mut Vec<CompShape>| -> std::result::Result<(), ()> {
        out.clear();
        match raw {
            RawSlice::Rect(box4) => {
                out.push(CompShape::Rect {
                    box4: *box4,
                    cell_box: [cell_x0, cell_y0, cell_x1, cell_y1],
                });
            }
            RawSlice::Poly(surv) => {
                // R31-P0-02: Both adjacent cells share the EXACT same bit-for-bit seam coordinate
                // (`grid_x(i+1)` / `grid_y(j+1)`), which Clipper2 `Milli` quantizes to the EXACT same
                // integer micron `q = (seam * 1000.0).round() * 1e-3`. Probing symmetrically at
                // `q ± 2.5e-4` eliminates the `1.5 µm` floor/ceil drift completely so NO `>= 1 µm`
                // air gap straddling a non-integral seam can ever be bridged!
                let probe_l = (cell_x0 * 1000.0).round() * 1e-3 + 2.5e-4;
                let probe_r = (cell_x1 * 1000.0).round() * 1e-3 - 2.5e-4;
                let probe_b = (cell_y0 * 1000.0).round() * 1e-3 + 2.5e-4;
                let probe_t = (cell_y1 * 1000.0).round() * 1e-3 - 2.5e-4;
                let ok_l = probe_l < cell_x1 - 1e-4;
                let ok_r = probe_r > cell_x0 + 1e-4;
                let ok_b = probe_b < cell_y1 - 1e-4;
                let ok_t = probe_t > cell_y0 + 1e-4;
                for comp in try_split_region_components(surv)? {
                    if comp.area().abs() <= RAW_AREA_EPS {
                        continue;
                    }
                    let mut left = Vec::new();
                    let mut right = Vec::new();
                    let mut bottom = Vec::new();
                    let mut top = Vec::new();
                    if ok_l {
                        region_line_chords(&comp, probe_l, cell_y0, cell_y1, true, &mut left);
                    }
                    if ok_r {
                        region_line_chords(&comp, probe_r, cell_y0, cell_y1, true, &mut right);
                    }
                    if ok_b {
                        region_line_chords(&comp, probe_b, cell_x0, cell_x1, false, &mut bottom);
                    }
                    if ok_t {
                        region_line_chords(&comp, probe_t, cell_x0, cell_x1, false, &mut top);
                    }
                    out.push(CompShape::Poly { region: comp, left, right, bottom, top });
                }
            }
        }
        Ok(())
    };

    // R27-P0-01: Single shared Z-breakpoint finalization helper (sort + dedup + exact `hi` pin)
    // used by BOTH structural Phase 1 AND un-eroded raw connectivity verification!
    let finalize_z_breaks = |zb: &mut Vec<f64>, hi: f64| {
        zb.sort_by(f64::total_cmp);
        zb.dedup_by(|a, b| (*a - *b).abs() <= 1e-5);
        if let Some(last) = zb.last_mut() {
            *last = hi;
        }
    };
    let half_z = JOIN_MM * 0.5;
    let mut cell_start = vec![0usize; n_cells + 1];
    let mut cell_has_raw_stock = vec![false; n_cells];
    let mut node_lo: Vec<f64> = Vec::with_capacity(n_cells);
    let mut node_hi: Vec<f64> = Vec::with_capacity(n_cells);
    let mut node_cell: Vec<usize> = Vec::with_capacity(n_cells);
    let mut node_shape: Vec<CompShape> = Vec::with_capacity(n_cells);
    fn ordered_cells<T: Send, E>(
        n: usize,
        build: impl Fn(usize) -> T + Send + Sync,
        mut commit: impl FnMut(usize, T) -> std::result::Result<(), E>,
    ) -> std::result::Result<(), E> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            use rayon::prelude::*;
            const BATCH: usize = 8192;
            for start in (0..n).step_by(BATCH) {
                let end = start.saturating_add(BATCH).min(n);
                let out: Vec<T> = (start..end)
                    .into_par_iter()
                    .with_max_len(4)
                    .map(&build)
                    .collect();
                for (offset, item) in out.into_iter().enumerate() {
                    commit(start + offset, item)?;
                }
            }
        }
        #[cfg(target_arch = "wasm32")]
        for k in 0..n {
            commit(k, build(k))?;
        }
        Ok(())
    }

    let attach_t0 = std::time::Instant::now();
    if attach_perf {
        solidcraft_geom::note!(
            "[attach-perf] structural-start cells={n_cells} rotary={is_rotary} obs={has_obstacles} sweeps={} regions={} max_bin={}",
            field.subcell_capsules.len(), field.subcell_regions.len(), cell_obs.iter().map(Vec::len).max().unwrap_or(0)
        );
        if let Some((k, ids)) = cell_obs.iter().enumerate().max_by_key(|(_, ids)| ids.len())
            && ids.len() >= 32
        {
            let (i, j) = (k % nx, k / nx);
            let plan = prepare_cuts(ids, [grid_x(i), grid_y(j), grid_x(i + 1), grid_y(j + 1)], 0.0);
            let mut ramps = 0usize;
            let mut arcs = 0usize;
            let mut clipped = 0usize;
            for &oi in ids {
                if let ObsEntry::Swept(c) = obstacles[oi] {
                    ramps += usize::from(!c.is_exact_const());
                    arcs += usize::from(c.arc.is_some());
                    clipped += usize::from(c.clip_idx.is_some());
                }
            }
            solidcraft_geom::note!(
                "[attach-perf] densest cell=({i},{j}) ramps={ramps} arcs={arcs} clipped={clipped} raw_candidates={} flat_prefix={}",
                plan.ids.len(), plan.full_depths.len()
            );
        }
    }
    let unchanged = prefix.as_ref().map(|p| p.unchanged(stock_after, &cell_obs, reach_x, reach_y)).unwrap_or_default();
    if !is_rotary && unchanged.len() == n_cells && unchanged.iter().all(|&clean| clean)
        && let Some(cache) = prefix.as_ref()
        && let Some(prev) = &cache.prior
        && let Some((targets, result)) = &cache.last
        && prev.top_down_floor().is_some() == top_down
        && prev.field().subcell_capsules.len() == field.subcell_capsules.len()
        && prev.field().subcell_holes.len() == field.subcell_holes.len()
        && prev.field().subcell_regions.len() == field.subcell_regions.len()
        && targets.len() == queries.len()
        && targets.iter().zip(queries).all(|(old, q)| {
            matches!(q, TargetQuery::FlatComponent { region, .. } if old.loops() == region.loops())
        })
    {
        return result.clone();
    }
    // R28-P2-01: Record actual Phase-1 3D stock graph construction (never hardcoded!).
    if let Some(st) = stats.as_deref_mut() {
        st.graph_builds += 1;
    }
    let mut next_cells = prefix.as_ref().map(|_| Vec::with_capacity(n_cells));
    let build_core = |k: usize| -> std::result::Result<(bool, Vec<(f64, f64, CompShape)>, AttachmentStats), Attachment> {
        if let Some(cell) = prefix.as_ref().and_then(|p| p.cells.get(k)).filter(|_| unchanged.get(k) == Some(&true)) {
            return Ok(cell.clone());
        }
        let mut work = SliceWork::default();
        let mut has_raw = false;
        let mut nodes: Vec<(f64, f64, CompShape)> = Vec::new();
        let mut z_breaks: Vec<f64> = Vec::new();
        let mut e_breaks: Vec<f64> = Vec::new();
        let mut obs_idx_buf: Vec<usize> = Vec::new();
        let mut raw_slices: Vec<(f64, f64, RawSlice)> = Vec::new();
        let mut slice_comps: Vec<CompShape> = Vec::new();
        let mut budget_exceeded = false;
        let (i, j) = (k % nx, k / nx);
        let cell_x0 = grid_x(i);
        let cell_y0 = grid_y(j);
        let cell_x1 = grid_x(i + 1);
        let cell_y1 = grid_y(j + 1);
        obs_idx_buf.clear();
        if has_obstacles {
            for dj in -reach_y..=reach_y {
                let nj = j as isize + dj;
                if nj < 0 || nj >= ny as isize {
                    continue;
                }
                let row = (nj as usize) * nx;
                for di in -reach_x..=reach_x {
                    let ni = i as isize + di;
                    if ni < 0 || ni >= nx as isize {
                        continue;
                    }
                    obs_idx_buf.extend_from_slice(&cell_obs[row + ni as usize]);
                }
            }
            obs_idx_buf.sort_unstable();
            obs_idx_buf.dedup();
        }
        let plan = prepare_cuts(&obs_idx_buf, [cell_x0, cell_y0, cell_x1, cell_y1], half_req);
        let local_obs = plan.ids.as_slice();
        let need_3x3_base = !obs_idx_buf.is_empty() || reach_x > 1 || reach_y > 1;
        raw_slices.clear();

        stock_after.for_each_non_disc_cell_interval(k, |lo, hi| {
            if hi - lo <= MAT_MIN_MM || budget_exceeded {
                return;
            }
            has_raw = true;
            let blank_fully_covers = blank_sec.is_none_or(|bs| {
                bs.y_span_intersection_over_slab(lo, hi)
                    .is_some_and(|(by0, by1)| by0 <= cell_y0 - half_req - 1e-6 && by1 >= cell_y1 + half_req + 1e-6)
            });
            if !need_3x3_base && blank_fully_covers {
                // Fast O(1) path ONLY when all 8 surrounding cells have constant full material over `[lo, hi]`.
                let zm = 0.5 * (lo + hi);
                let mut nb_has_inner_break = false;
                let mut diag_empty = false;
                for dj in -1isize..=1 {
                    let nj = j as isize + dj;
                    if nj < 0 || nj >= ny as isize {
                        continue;
                    }
                    for di in -1isize..=1 {
                        if di == 0 && dj == 0 {
                            continue;
                        }
                        let ni = i as isize + di;
                        if ni < 0 || ni >= nx as isize {
                            continue;
                        }
                        let (niu, nju) = (ni as usize, nj as usize);
                        stock_after.for_each_non_disc_cell_interval(nju * nx + niu, |nlo, nhi| {
                            if (nlo > lo + 1e-6 && nlo < hi - 1e-6) || (nhi > lo + 1e-6 && nhi < hi - 1e-6) {
                                nb_has_inner_break = true;
                            }
                        });
                        if di != 0 && dj != 0 && !cell_has_mat_at(niu, nju, zm) {
                            diag_empty = true;
                        }
                    }
                }
                if !nb_has_inner_break && !diag_empty {
                    let mut rx0 = cell_x0;
                    let mut rx1 = cell_x1;
                    let mut ry0 = cell_y0;
                    let mut ry1 = cell_y1;
                    if i > 0 && !cell_has_mat_at(i - 1, j, zm) { rx0 += half_req; }
                    if i + 1 < nx && !cell_has_mat_at(i + 1, j, zm) { rx1 -= half_req; }
                    if (j == 0 && is_rotary) || (j > 0 && !cell_has_mat_at(i, j - 1, zm)) { ry0 += half_req; }
                    if (j + 1 == ny && is_rotary) || (j + 1 < ny && !cell_has_mat_at(i, j + 1, zm)) { ry1 -= half_req; }
                    if rx1 > rx0 + 1e-5 && ry1 > ry0 + 1e-5 {
                        raw_slices.push((lo, hi, RawSlice::Rect([rx0, ry0, rx1, ry1])));
                    }
                    return;
                }
            }
            z_breaks.clear();
            z_breaks.push(lo);
            z_breaks.push(hi);
            // Include neighbor material Z endpoints across `(-reach_x..=reach_x, -reach_y..=reach_y)`!
            for dj in -reach_y..=reach_y {
                let nj = j as isize + dj;
                if nj < 0 || nj >= ny as isize {
                    continue;
                }
                for di in -reach_x..=reach_x {
                    if di == 0 && dj == 0 {
                        continue;
                    }
                    let ni = i as isize + di;
                    if ni < 0 || ni >= nx as isize {
                        continue;
                    }
                    stock_after.for_each_non_disc_cell_interval((nj as usize) * nx + (ni as usize), |nlo, nhi| {
                        if nlo > lo + 1e-6 && nlo < hi - 1e-6 { z_breaks.push(nlo); }
                        if nhi > lo + 1e-6 && nhi < hi - 1e-6 { z_breaks.push(nhi); }
                    });
                }
            }
            if collect_z_breaks_for(&obs_idx_buf, cell_x0, cell_x1, cell_y0, cell_y1, lo, hi, &mut z_breaks).is_err() {
                budget_exceeded = true;
                return;
            }
            finalize_z_breaks(&mut z_breaks, hi);
            let skip = cleared_slabs(&z_breaks, local_obs, [cell_x0, cell_y0, cell_x1, cell_y1]);
            let z_breaks = &z_breaks[skip..];
            let mut push_raw = |za: f64, zb: f64, raw: RawSlice| {
                // Merge consecutive identical Rect raw slices before Z-erosion.
                if let (Some(last), RawSlice::Rect(b_new)) = (raw_slices.last_mut(), &raw)
                    && (last.1 - za).abs() <= 1e-5
                    && let RawSlice::Rect(b_old) = &last.2
                    && (0..4).all(|idx| (b_old[idx] - b_new[idx]).abs() <= 1e-5)
                {
                    last.1 = zb;
                } else {
                    raw_slices.push((za, zb, raw));
                }
            };
            #[cfg(not(target_arch = "wasm32"))]
            let use_par_slabs = !is_rotary
                && z_breaks.len() > 64
                && plan.full_depths.len() < 32
                && local_obs.len() >= 64
                && local_obs
                    .iter()
                    .all(|&oi| matches!(obstacles[oi], ObsEntry::Swept(_) | ObsEntry::Region { .. }));
            #[cfg(target_arch = "wasm32")]
            let use_par_slabs = false;
            if use_par_slabs {
                #[cfg(not(target_arch = "wasm32"))]
                {
                    use rayon::prelude::*;
                    const SLAB_BLOCK: usize = 32;
                    let n_slabs = z_breaks.len() - 1;
                    let n_blocks = n_slabs.div_ceil(SLAB_BLOCK);
                    let blocks: Vec<std::result::Result<(Vec<(f64, f64, RawSlice)>, usize), ()>> = (0..n_blocks)
                        .into_par_iter()
                        .with_max_len(1)
                        .map(|blk| {
                            let mut local = SliceWork::default();
                            let s0 = blk * SLAB_BLOCK;
                            let s1 = (s0 + SLAB_BLOCK).min(n_slabs);
                            let mut out = Vec::with_capacity(s1 - s0);
                            for idx in s0..s1 {
                                let za = z_breaks[idx];
                                let zb = z_breaks[idx + 1];
                                if zb - za <= 1e-6 {
                                    continue;
                                }
                                match build_cell_raw_slice(
                                    i,
                                    j,
                                    cell_x0,
                                    cell_y0,
                                    cell_x1,
                                    cell_y1,
                                    za,
                                    zb,
                                    &plan,
                                    SliceBound::Eroded,
                                    &mut local,
                                ) {
                                    Ok(Some(raw)) => out.push((za, zb, raw)),
                                    Ok(None) => {}
                                    Err(()) => return Err(()),
                                }
                            }
                            Ok((out, local.diag.partial_obs_recovered))
                        })
                        .collect();
                    for blk in blocks {
                        match blk {
                            Ok((rows, rec)) => {
                                work.diag.partial_obs_recovered += rec;
                                for (za, zb, raw) in rows {
                                    push_raw(za, zb, raw);
                                }
                            }
                            Err(()) => {
                                budget_exceeded = true;
                                return;
                            }
                        }
                    }
                }
            } else {
                for win in z_breaks.windows(2) {
                    let (za, zb) = (win[0], win[1]);
                    if zb - za <= 1e-6 {
                        continue;
                    }
                    match build_cell_raw_slice(i, j, cell_x0, cell_y0, cell_x1, cell_y1, za, zb, &plan, SliceBound::Eroded, &mut work) {
                        Ok(Some(raw)) => push_raw(za, zb, raw),
                        Ok(None) => {}
                        Err(()) => {
                            budget_exceeded = true;
                            return;
                        }
                    }
                }
            }
        });
        if budget_exceeded {
            return Err(Attachment::Indeterminate(
                "sloping/oblique Z or cutter subdivision exceeded attachment verification budget".to_string(),
            ));
        }

        // R22-P0-02: Exact 3D Z-erosion `E_z(z) = ⋂_{z' ∈ [z - half_z, z + half_z]} S(z')`!
        // Every surviving point `(x, y, z)` in the emitted graph is the center of a full
        // `JOIN_MM × JOIN_MM × JOIN_MM` (`0.25 × 0.25 × 0.25 mm`) 3D solid core inside surviving
        // physical stock, so sub-`JOIN_MM` thin floors/membranes/lips inside a single cell OR across
        // cell boundaries can NEVER certify a false holding bridge!
        let mut prev_slice_range: Option<(usize, usize)> = None;
        let mut r0 = 0usize;
        while r0 < raw_slices.len() {
            let mut r1 = r0 + 1;
            while r1 < raw_slices.len() && raw_slices[r1].0 <= raw_slices[r1 - 1].1 + 1e-5 {
                r1 += 1;
            }
            let run_lo = raw_slices[r0].0;
            let run_hi = raw_slices[r1 - 1].1;
            let ez_lo = run_lo + half_z;
            let ez_hi = run_hi - half_z;
            if ez_hi > ez_lo + 1e-5 {
                if r1 - r0 == 1 {
                    if split_raw_to_comps(&raw_slices[r0].2, cell_x0, cell_y0, cell_x1, cell_y1, &mut slice_comps).is_err() {
                        return Err(Attachment::Indeterminate("surviving slice contained an orphaned hole loop".to_string()));
                    }
                    let cur_start = nodes.len();
                    for sh in slice_comps.drain(..) {
                        nodes.push((ez_lo, ez_hi, sh));
                    }
                    let cur_end = nodes.len();
                    if cur_end > cur_start {
                        prev_slice_range = Some((cur_start, cur_end));
                    }
                } else {
                    e_breaks.clear();
                    e_breaks.push(ez_lo);
                    e_breaks.push(ez_hi);
                    for s in r0..(r1 - 1) {
                        let zb = raw_slices[s].1;
                        let bm = zb - half_z;
                        let bp = zb + half_z;
                        if bm > ez_lo + 1e-6 && bm < ez_hi - 1e-6 {
                            e_breaks.push(bm);
                        }
                        if bp > ez_lo + 1e-6 && bp < ez_hi - 1e-6 {
                            e_breaks.push(bp);
                        }
                    }
                    e_breaks.sort_by(|a, b| a.total_cmp(b));
                    e_breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-5);
                    if let Some(last) = e_breaks.last_mut() {
                        *last = ez_hi;
                    }
                    // A run of identical input polygons can span hundreds
                    // of neighboring ramp events. Skip repeats only AFTER
                    // the actual Boolean has reached a fixed point.
                    let mut same_until = vec![r1; r1 - r0];
                    for k in (r0..(r1 - 1)).rev() {
                        same_until[k - r0] = match (&raw_slices[k].2, &raw_slices[k + 1].2) {
                            (RawSlice::Poly(a), RawSlice::Poly(b)) if a.loops() == b.loops() => same_until[k + 1 - r0],
                            _ => k + 1,
                        };
                    }
                    let mut intersection_memo = BooleanMemo::default();
                    // Within a run the windows advance monotonically. Retire
                    // expired slabs once, preserving Boolean order and both
                    // original strict overlap tests.
                    let ordered = raw_slices[r0..r1].windows(2).all(|w| w[0].0 <= w[1].0);
                    let mut first_live = r0;
                    for ew in e_breaks.windows(2) {
                        let (ea, eb) = (ew[0], ew[1]);
                        if eb - ea <= 1e-5 {
                            continue;
                        }
                        intersection_memo.rewind();
                        let ezm = 0.5 * (ea + eb);
                        let wlo = ezm - half_z;
                        let whi = ezm + half_z;
                        let mut acc: Option<RawSlice> = None;
                        let mut first = true;
                        while first_live < r1 && raw_slices[first_live].1 <= wlo + 1e-6 {
                            first_live += 1;
                        }
                        let mut idx = first_live;
                        while idx < r1 {
                            let (sa, sb, sraw) = &raw_slices[idx];
                            let run_end = same_until[idx - r0];
                            idx += 1;
                            if ordered && *sa >= whi - 1e-6 {
                                break;
                            }
                            if *sb <= wlo + 1e-6 || *sa >= whi - 1e-6 {
                                continue;
                            }
                            if first {
                                acc = Some(match sraw {
                                    RawSlice::Rect(b) => RawSlice::Rect(*b),
                                    RawSlice::Poly(r) => RawSlice::Poly(r.clone()),
                                });
                                first = false;
                            } else if let Some(cur) = acc.take() {
                                match intersect_raw_slices(&cur, sraw, &mut intersection_memo) {
                                    Ok(next) => {
                                        if idx < run_end
                                            && let (RawSlice::Poly(a), Some(RawSlice::Poly(b))) = (&cur, &next)
                                            && a.loops() == b.loops()
                                        {
                                            idx = run_end;
                                        }
                                        acc = next;
                                        if acc.is_none() {
                                            break;
                                        }
                                    }
                                    Err(()) => {
                                        budget_exceeded = true;
                                        break;
                                    }
                                }
                            }
                        }
                        if budget_exceeded {
                            break;
                        }
                        if let Some(eroded_raw) = acc {
                            if split_raw_to_comps(&eroded_raw, cell_x0, cell_y0, cell_x1, cell_y1, &mut slice_comps).is_err() {
                                return Err(Attachment::Indeterminate("eroded slice contained an orphaned hole loop".to_string()));
                            }
                            if slice_comps.len() == 1
                                && let Some((ps, pe)) = prev_slice_range
                                && pe - ps == 1
                                && (nodes[ps].1 - ea).abs() <= 1e-5
                                && comp_shapes_eq(&nodes[ps].2, &slice_comps[0])
                            {
                                nodes[ps].1 = eb;
                                continue;
                            }
                            let cur_start = nodes.len();
                            for sh in slice_comps.drain(..) {
                                nodes.push((ea, eb, sh));
                            }
                            let cur_end = nodes.len();
                            prev_slice_range = if cur_end > cur_start { Some((cur_start, cur_end)) } else { None };
                        }
                    }
                }
            }
            if budget_exceeded {
                return Err(Attachment::Indeterminate(
                    "3D structural Z-erosion exceeded attachment verification budget".to_string(),
                ));
            }
            r0 = r1;
        }
        Ok((has_raw, nodes, work.diag))
    };
    if let Err(err) = ordered_cells(
        n_cells,
        build_core,
        |k, output| -> std::result::Result<(), Attachment> {
            let cell = output?;
            if let Some(next) = &mut next_cells {
                next.push(cell.clone());
            }
            let (has_raw, nodes, diag) = cell;
            merge_slice_stats(diag);
            cell_start[k] = node_lo.len();
            cell_has_raw_stock[k] = has_raw;
            for (lo, hi, shape) in nodes {
                node_lo.push(lo);
                node_hi.push(hi);
                node_cell.push(k);
                node_shape.push(shape);
            }
            Ok(())
        },
    ) {
        return err;
    }
    let mut shared_raw = Vec::<RawCell>::new();
    let raw_cache = if let (Some(cache), Some(cells)) = (prefix, next_cells) {
        cache.raw.resize_with(n_cells, Default::default);
        for (k, row) in cache.raw.iter_mut().enumerate() {
            if unchanged.get(k) != Some(&true) {
                *row = Default::default();
            }
        }
        cache.last = None;
        cache.prior = Some(stock_after.clone());
        cache.counts = cell_obs.iter().map(Vec::len).collect();
        cache.cells = cells;
        cache.raw.as_slice()
    } else {
        if queries.len() > 1 {
            shared_raw.resize_with(n_cells, Default::default);
        }
        shared_raw.as_slice()
    };
    cell_start[n_cells] = node_lo.len();
    let n_nodes = node_lo.len();
    if let Some(st) = stats.as_deref_mut() {
        st.structural_nodes += n_nodes;
    }
    if n_nodes == 0 {
        if cell_has_raw_stock.iter().any(|&b| b) {
            return Attachment::Detached;
        }
        return Attachment::Indeterminate("no surviving stock remains on the planning grid".to_string());
    }

    // R21-P0-03 & R22-P0-02: Precompute exact same-cell vertical adjacency ONCE on the 3D-eroded
    // (`E_xy ⊗ E_z`) nodes — requires touching Z intervals AND actual 2D overlap of eroded-core shapes!
    let sorted_core: Vec<_> = cell_start.windows(2).map(|w| {
        let (s, e) = (w[0], w[1]);
        e - s >= 16 && node_lo[s..e].windows(2).all(|z| z[0] <= z[1])
            && node_hi[s..e].windows(2).all(|z| z[0] <= z[1])
    }).collect();
    let core_candidates = |k: usize, lo: f64, hi: f64| {
        z_candidates(&node_lo, &node_hi, cell_start[k], cell_start[k + 1], sorted_core[k], lo, hi)
    };
    let mut same_cell_adj: Vec<Vec<usize>> = vec![Vec::new(); n_nodes];
    for k in 0..n_cells {
        let s0 = cell_start[k];
        let s1 = cell_start[k + 1];
        if s0 == s1 {
            continue;
        }
        for u in s0..s1 {
            let u_hi = node_hi[u];
            for v in (u + 1)..s1 {
                if node_lo[v] > u_hi + 1e-5 {
                    break;
                }
                if node_hi[v] >= node_lo[u] - 1e-5
                    && comp_shapes_overlap(&node_shape[u], &node_shape[v])
                {
                    same_cell_adj[u].push(v);
                    same_cell_adj[v].push(u);
                }
            }
        }
    }

    // R32-P1-01 & R33-P0-02: Shared three-way point classifier AND continuous 1D normal-segment
    // survival certifier (exact unquantized f64 intersection against all 4 obstacle types & blank_sec!).
    let pt_class_for_obstacles = |ids: &[usize], px: f64, py: f64, zp: f64| -> crate::cmd::cam_field::CutPtClass {
        if !has_obstacles {
            return crate::cmd::cam_field::CutPtClass::Survives;
        }
        let mut any_unknown = false;
        let mut last_clip = None;
        for &oi in ids {
            match obstacles[oi] {
                ObsEntry::Swept(cut) => {
                    // Preserve chord uncertainty and near-stationary padding.
                    // Exact arcs use their own classifier, never a chord box.
                    let (lo, hi) = cut.depth_envelope();
                    if zp < lo - 1e-5 || zp > hi + 1e-5 {
                        continue;
                    }
                    if cut.arc.is_none() {
                        let r = cut.radius + cut.chord_err.max(0.0) + 1e-5;
                        if px < cut.a[0].min(cut.b[0]) - r || px > cut.a[0].max(cut.b[0]) + r
                            || py < cut.a[1].min(cut.b[1]) - r || py > cut.a[1].max(cut.b[1]) + r
                        {
                            continue;
                        }
                    }
                    let cls = cut.classify_3d_pt(px, py, zp);
                    if matches!(cls, crate::cmd::cam_field::CutPtClass::Survives) {
                        continue;
                    }
                    if let Some(ci) = cut.clip_idx
                        && let Some(cr) = field.clip_regions.get(ci)
                    {
                        if !matches!(last_clip, Some((prev, _)) if prev == ci) {
                            last_clip = Some((ci, cr.contains(P2::new(px, py))));
                        }
                        if last_clip == Some((ci, false)) {
                            continue;
                        }
                    }
                    match cls {
                        crate::cmd::cam_field::CutPtClass::Removed => {
                            return crate::cmd::cam_field::CutPtClass::Removed;
                        }
                        crate::cmd::cam_field::CutPtClass::Unknown => any_unknown = true,
                        crate::cmd::cam_field::CutPtClass::Survives => {}
                    }
                }
                ObsEntry::Region { idx, d_lo, d_hi } => {
                    if zp >= d_lo + 1e-7
                        && zp <= d_hi - 1e-7
                        && field.subcell_regions[idx].0.contains(P2::new(px, py))
                    {
                        return crate::cmd::cam_field::CutPtClass::Removed;
                    }
                }
                ObsEntry::Oblique(oc) => {
                    let y_src = py * oc.cos_d + (zp - oc.axis_depth) * oc.sin_d;
                    let d_src = oc.axis_depth + (zp - oc.axis_depth) * oc.cos_d - py * oc.sin_d;
                    let cls = oc.cut.classify_3d_pt(px, y_src, d_src);
                    if matches!(cls, crate::cmd::cam_field::CutPtClass::Survives) {
                        continue;
                    }
                    let clip_ok = oc.cut.clip_idx.is_none_or(|ci| {
                        field.clip_regions.get(ci).is_some_and(|cr| cr.contains(P2::new(px, y_src)))
                    });
                    if clip_ok {
                        match cls {
                            crate::cmd::cam_field::CutPtClass::Removed => {
                                return crate::cmd::cam_field::CutPtClass::Removed;
                            }
                            crate::cmd::cam_field::CutPtClass::Unknown => any_unknown = true,
                            crate::cmd::cam_field::CutPtClass::Survives => {}
                        }
                    }
                }
                ObsEntry::ObliqueRegion(idx) => {
                    let oreg = &field.oblique_regions[idx];
                    let y_src = py * oreg.cos_d + (zp - oreg.axis_depth) * oreg.sin_d;
                    let d_src = oreg.axis_depth + (zp - oreg.axis_depth) * oreg.cos_d - py * oreg.sin_d;
                    if d_src >= oreg.d_lo + 1e-7
                        && d_src <= oreg.d_hi - 1e-7
                        && oreg.region.contains(P2::new(px, y_src))
                    {
                        return crate::cmd::cam_field::CutPtClass::Removed;
                    }
                }
            }
        }
        if any_unknown {
            crate::cmd::cam_field::CutPtClass::Unknown
        } else {
            crate::cmd::cam_field::CutPtClass::Survives
        }
    };
    let segment_strictly_survives_in_cells = |cells: &[usize], sa: [f64; 2], sb: [f64; 2], zm: f64| -> bool {
        let bx0 = sa[0].min(sb[0]);
        let bx1 = sa[0].max(sb[0]);
        let by0 = sa[1].min(sb[1]);
        let by1 = sa[1].max(sb[1]);
        if let Some(bs) = blank_sec {
            let Some((bs_y0, bs_y1)) = bs.y_span_intersection_over_slab(zm - 1e-7, zm + 1e-7) else {
                return false;
            };
            if by0 < bs_y0 + 1e-7 || by1 > bs_y1 - 1e-7 {
                return false;
            }
        }
        if !has_obstacles {
            return true;
        }
        for &ck in cells {
            for &oi in &cell_obs[ck] {
                match obstacles[oi] {
                    ObsEntry::Swept(cut) => {
                        let (d_lo, d_hi) = cut.depth_envelope();
                        if zm <= d_lo - 1e-7 || zm >= d_hi + 1e-7 {
                            continue;
                        }
                        let ce = cut.chord_err.max(0.0);
                        let r_out = cut.radius + ce + 1e-7;
                        let d_min = seg_box_dist(cut.a, cut.b, bx0, by0, bx1, by1);
                        if d_min >= r_out {
                            continue;
                        }
                        if !cut.is_sloping() {
                            let rise_min = cut.tip.rise((d_min - ce).max(0.0).min(cut.radius));
                            if (cut.flipped && zm <= d_lo + rise_min - 1e-7)
                                || (!cut.flipped && zm >= d_hi - rise_min + 1e-7)
                            {
                                continue;
                            }
                        }
                        if let Some(ci) = cut.clip_idx
                            && let Some(cr) = field.clip_regions.get(ci)
                            && segment_strictly_disjoint_from_region(sa, sb, cr)
                        {
                            continue;
                        }
                        return false;
                    }
                    ObsEntry::Region { idx, d_lo, d_hi } => {
                        if zm <= d_lo - 1e-7 || zm >= d_hi + 1e-7 {
                            continue;
                        }
                        if !segment_strictly_disjoint_from_region(sa, sb, &field.subcell_regions[idx].0) {
                            return false;
                        }
                    }
                    ObsEntry::Oblique(oc) => {
                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                        let ya_s = sa[1] * oc.cos_d + (zm - oc.axis_depth) * oc.sin_d;
                        let yb_s = sb[1] * oc.cos_d + (zm - oc.axis_depth) * oc.sin_d;
                        let da_s = oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d - sa[1] * oc.sin_d;
                        let db_s = oc.axis_depth + (zm - oc.axis_depth) * oc.cos_d - sb[1] * oc.sin_d;
                        let sd0 = da_s.min(db_s);
                        let sd1 = da_s.max(db_s);
                        if sd1 <= d_lo - 1e-7 || sd0 >= d_hi + 1e-7 {
                            continue;
                        }
                        let src_a = [sa[0], ya_s];
                        let src_b = [sb[0], yb_s];
                        let ce = oc.cut.chord_err.max(0.0);
                        let r_out = oc.cut.radius + ce + 1e-7;
                        let d_min = seg_box_dist(
                            oc.cut.a,
                            oc.cut.b,
                            src_a[0].min(src_b[0]),
                            src_a[1].min(src_b[1]),
                            src_a[0].max(src_b[0]),
                            src_a[1].max(src_b[1]),
                        );
                        if d_min >= r_out {
                            continue;
                        }
                        if !oc.cut.is_sloping() {
                            let rise_min = oc.cut.tip.rise((d_min - ce).max(0.0).min(oc.cut.radius));
                            if (oc.cut.flipped && sd1 <= d_lo + rise_min - 1e-7)
                                || (!oc.cut.flipped && sd0 >= d_hi - rise_min + 1e-7)
                            {
                                continue;
                            }
                        }
                        if let Some(ci) = oc.cut.clip_idx
                            && let Some(cr) = field.clip_regions.get(ci)
                            && segment_strictly_disjoint_from_region(src_a, src_b, cr)
                        {
                            continue;
                        }
                        return false;
                    }
                    ObsEntry::ObliqueRegion(idx) => {
                        let oreg = &field.oblique_regions[idx];
                        let ya_s = sa[1] * oreg.cos_d + (zm - oreg.axis_depth) * oreg.sin_d;
                        let yb_s = sb[1] * oreg.cos_d + (zm - oreg.axis_depth) * oreg.sin_d;
                        let da_s = oreg.axis_depth + (zm - oreg.axis_depth) * oreg.cos_d - sa[1] * oreg.sin_d;
                        let db_s = oreg.axis_depth + (zm - oreg.axis_depth) * oreg.cos_d - sb[1] * oreg.sin_d;
                        if da_s.max(db_s) <= oreg.d_lo - 1e-7 || da_s.min(db_s) >= oreg.d_hi + 1e-7 {
                            continue;
                        }
                        if !segment_strictly_disjoint_from_region([sa[0], ya_s], [sb[0], yb_s], &oreg.region) {
                            return false;
                        }
                    }
                }
            }
        }
        true
    };

    // R24-P0-04: Exact structural connectivity test between two adjacent cells `ku, kv` (shared
    // across BOTH Phase 1 anchor propagation AND Phase 2 target-subset component decomposition!).
    let edges_structurally_connected = |u: usize, v: usize, horizontal: bool| -> bool {
        let ov_lo = node_lo[u].max(node_lo[v]);
        let ov_hi = node_hi[u].min(node_hi[v]);
        if ov_hi - ov_lo <= 1e-5 {
            return false;
        }
        let ku = node_cell[u];
        let kv = node_cell[v];
        let (iu, ju) = (ku % nx, ku / nx);
        let (iv, jv) = (kv % nx, kv / nx);
        let (side_u, side_v) = if horizontal {
            if iu < iv { (1u8, 0u8) } else { (0u8, 1u8) }
        } else if ju < jv {
            (3u8, 2u8)
        } else {
            (2u8, 3u8)
        };
        let mut cu: Vec<(f64, f64)> = Vec::new();
        let mut cv: Vec<(f64, f64)> = Vec::new();
        side_contacts(&node_shape[u], side_u, &mut cu);
        if cu.is_empty() {
            return false;
        }
        side_contacts(&node_shape[v], side_v, &mut cv);
        if !intervals_overlap(&cu, &cv) {
            return false;
        }
        // R31-P0-02, R32-P1-01 & R33-P0-02: If either side was trimmed by obstacles, certify that
        // at least one portal location has a CONTINUOUS surviving normal segment bridging from
        // `seam_q - 2.5e-4` across `seam` and `seam_q` to `seam_q + 2.5e-4` with ZERO intersection
        // with ANY active analytical obstacle (catching sub-micron slits between discrete probes!).
        if has_obstacles && (!cell_obs[ku].is_empty() || !cell_obs[kv].is_empty()) {
            let seam = if horizontal {
                grid_x(iu.max(iv))
            } else {
                grid_y(ju.max(jv))
            };
            let seam_q = (seam * 1000.0).round() * 1e-3;
            let u_lo = seam.min(seam_q) - 5.0e-4;
            let u_hi = seam.max(seam_q) + 5.0e-4;
            let zm = 0.5 * (ov_lo + ov_hi);
            let mut any_open = false;
            'seam_chk: for &(a0, a1) in &cu {
                for &(b0, b1) in &cv {
                    let p0 = a0.max(b0);
                    let p1 = a1.min(b1);
                    if p1 - p0 <= 1e-5 {
                        continue;
                    }
                    for &frac in &[0.5_f64, 0.25, 0.75] {
                        let pm = p0 + frac * (p1 - p0);
                        let (sa, sb) = if horizontal {
                            ([u_lo, pm], [u_hi, pm])
                        } else {
                            ([pm, u_lo], [pm, u_hi])
                        };
                        if segment_strictly_survives_in_cells(&[ku, kv], sa, sb, zm) {
                            any_open = true;
                            break 'seam_chk;
                        }
                    }
                }
            }
            if !any_open {
                return false;
            }
        }
        true
    };

    // R32-P0-04 & R33-P0-02: Analytical continuous normal-segment certification for outward
    // blank-edge anchor seeding! Rejects ANY disconnected boundary rail or sub-micron slit
    // anywhere along the continuous segment from the component's inward portal probe to the
    // exact physical stock boundary `edge`.
    let outward_edge_certified = |k: usize,
                                  shape: &CompShape,
                                  side: u8,
                                  za: f64,
                                  zb: f64,
                                  outer_bound: bool,
                                  buf: &mut Vec<(f64, f64)>|
     -> bool {
        side_contacts(shape, side, buf);
        if buf.is_empty() {
            return false;
        }
        if !has_obstacles || cell_obs[k].is_empty() {
            return true;
        }
        let (edge, horiz, inward_dir) = match side {
            0 => (-half_fw, true, 1.0_f64),
            1 => (half_fw, true, -1.0_f64),
            2 => (-half_fh, false, 1.0_f64),
            _ => (half_fh, false, -1.0_f64),
        };
        if outer_bound {
            // For `S_outer`, NEVER discard an anchor on finite point samples! Reject ONLY if
            // EVERY portal segment `(edge, [p0, p1]) × [za, zb]` is 100% analytically covered
            // by a single convex flat non-arc obstacle or region!
            let seg_fully_cut = |p0: f64, p1: f64| -> bool {
                let (e0, e1) = if horiz { ([edge, p0], [edge, p1]) } else { ([p0, edge], [p1, edge]) };
                for &oi in &cell_obs[k] {
                    match obstacles[oi] {
                        ObsEntry::Swept(cut)
                            if matches!(cut.tip, crate::cmd::cam_field::Tip::Flat)
                                && cut.is_exact_const()
                                && cut.arc.is_none()
                                && cut.clip_idx.is_none() =>
                        {
                            let r_in = (cut.radius - cut.chord_err.max(0.0)).max(0.0);
                            let (d_lo, d_hi) = cut.depth_envelope();
                            if r_in > 1e-6
                                && d_lo <= za + 1e-6
                                && d_hi >= zb - 1e-6
                                && pt_seg_dist(e0, cut.a, cut.b) <= r_in - 1e-6
                                && pt_seg_dist(e1, cut.a, cut.b) <= r_in - 1e-6
                            {
                                return true;
                            }
                        }
                        ObsEntry::Region { idx, d_lo, d_hi } => {
                            if d_lo <= za + 1e-6 && d_hi >= zb - 1e-6 {
                                let reg = &field.subcell_regions[idx].0;
                                let (bx0, by0, bx1, by1) = if horiz {
                                    (edge - 1e-7, p0.min(p1), edge + 1e-7, p0.max(p1))
                                } else {
                                    (p0.min(p1), edge - 1e-7, p0.max(p1), edge + 1e-7)
                                };
                                if crate::cmd::cam_stock::region_strictly_covers_box_exact(reg, bx0, by0, bx1, by1) {
                                    return true;
                                }
                            }
                        }
                        _ => {}
                    }
                }
                false
            };
            return buf.iter().any(|&(p0, p1)| p1 - p0 > 1e-5 && !seg_fully_cut(p0, p1));
        }
        diag_outward_tested.set(diag_outward_tested.get() + 1);
        let edge_q = (edge * 1000.0).round() * 1e-3;
        let inward = edge_q + inward_dir * 2.5e-4;
        let u_lo = inward.min(edge).min(edge_q);
        let u_hi = inward.max(edge).max(edge_q);
        let zm = 0.5 * (za + zb);
        for &(p0, p1) in buf.iter() {
            if p1 - p0 <= 1e-5 {
                continue;
            }
            for &frac in &[0.5_f64, 0.25, 0.75] {
                let pm = p0 + frac * (p1 - p0);
                let (sa, sb) = if horiz {
                    ([u_lo, pm], [u_hi, pm])
                } else {
                    ([pm, u_lo], [pm, u_hi])
                };
                if segment_strictly_survives_in_cells(&[k], sa, sb, zm) {
                    return true;
                }
            }
        }
        diag_outward_rejected.set(diag_outward_rejected.get() + 1);
        false
    };

    if attach_perf {
        solidcraft_geom::note!(
            "[attach-perf] structural-done nodes={n_nodes} elapsed_ms={} differences={} reused_sweeps={}",
            attach_t0.elapsed().as_millis(), subtractions.load(std::sync::atomic::Ordering::Relaxed),
            reused_sweeps.load(std::sync::atomic::Ordering::Relaxed)
        );
    }
    // R22-P0-01 & R32-P0-04: Backwards-BFS seeded ONLY from outer-cell components that possess an
    // analytically certified outward boundary portal on the physical stock boundary (`i==0 -> left`,
    // `i+1==nx -> right`, and on flat blanks `j==0 -> bottom`, `j+1==ny -> top`)!
    let mut node_anchored = vec![false; n_nodes];
    let mut stack: Vec<usize> = Vec::new();
    let mut anchor_c: Vec<(f64, f64)> = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            let mut out_sides = [u8::MAX; 4];
            let mut n_out = 0usize;
            if i == 0 {
                out_sides[n_out] = 0; // left stock/chuck boundary
                n_out += 1;
            }
            if (!is_rotary || tailstock_anchored) && i + 1 == nx {
                out_sides[n_out] = 1; // right flat boundary or engaged tailstock
                n_out += 1;
            }
            if !is_rotary && j == 0 {
                out_sides[n_out] = 2; // bottom flat blank boundary
                n_out += 1;
            }
            if !is_rotary && j + 1 == ny {
                out_sides[n_out] = 3; // top flat blank boundary
                n_out += 1;
            }
            if n_out > 0 {
                let k = j * nx + i;
                for u in cell_start[k]..cell_start[k + 1] {
                    if !node_anchored[u] {
                        let touches_outward = out_sides[..n_out].iter().any(|&sd| {
                            outward_edge_certified(k, &node_shape[u], sd, node_lo[u], node_hi[u], false, &mut anchor_c)
                        });
                        if touches_outward {
                            node_anchored[u] = true;
                            stack.push(u);
                        }
                    }
                }
            }
        }
    }
    while let Some(u) = stack.pop() {
        let k = node_cell[u];
        let (i, j) = (k % nx, k / nx);
        let mut neighbors = [(usize::MAX, false); 4];
        let mut nc = 0usize;
        if i > 0 {
            neighbors[nc] = (k - 1, true);
            nc += 1;
        }
        if i + 1 < nx {
            neighbors[nc] = (k + 1, true);
            nc += 1;
        }
        if j > 0 {
            neighbors[nc] = (k - nx, false);
            nc += 1;
        }
        if j + 1 < ny {
            neighbors[nc] = (k + nx, false);
            nc += 1;
        }
        // Same-cell continuous vertical solid column adjacency (precomputed exact 2D shape overlap!).
        for &v in &same_cell_adj[u] {
            if !node_anchored[v] {
                node_anchored[v] = true;
                stack.push(v);
            }
        }
        for &(nb, horiz) in &neighbors[..nc] {
            for v in core_candidates(nb, node_lo[u], node_hi[u]) {
                if !node_anchored[v] && edges_structurally_connected(u, v, horiz) {
                    node_anchored[v] = true;
                    stack.push(v);
                }
            }
        }
    }

    // Phase 2 (R25-P1-03): Evaluate each independent target query against the single immutable
    // stock graph and anchor table constructed above (`Detached` > `Indeterminate` > `Held`)!
    if attach_perf {
        solidcraft_geom::note!("[attach-perf] structural-flood elapsed_ms={}", attach_t0.elapsed().as_millis());
    }
    let dist_pt_to_shape = |sh: &CompShape, wx: f64, wy: f64| -> f64 {
        match sh {
            CompShape::Rect { box4: b, .. } => pt_box_dist([wx, wy], b[0], b[1], b[2], b[3]),
            CompShape::Poly { region, .. } => {
                if region.contains(P2::new(wx, wy)) {
                    return 0.0;
                }
                let mut best = f64::INFINITY;
                for lp in region.loops() {
                    let n = lp.len();
                    for idx in 0..n {
                        let p = lp[idx];
                        let q = lp[(idx + 1) % n];
                        best = best.min(pt_seg_dist([wx, wy], [p.x, p.y], [q.x, q.y]));
                    }
                }
                best
            }
        }
    };
    let shape_area = |sh: &CompShape| -> f64 {
        match sh {
            CompShape::Rect { box4: b, .. } => (b[2] - b[0]).max(0.0) * (b[3] - b[1]).max(0.0),
            CompShape::Poly { region, .. } => region.area().abs(),
        }
    };
    let node_target_xy_overlap = |u: usize, t_xy: &Region, bands: Option<&RegionBands>| -> std::result::Result<(bool, f64, bool), ()> {
        let uniform = bands.and_then(|index| match &node_shape[u] {
            CompShape::Rect { box4, .. } => index.uniform(*box4),
            CompShape::Poly { region, .. } => region.bounds().and_then(|b| {
                index.uniform([b.min.x, b.min.y, b.max.x, b.max.y])
            }),
        });
        let (area, exact_overlap) = match &node_shape[u] {
            _ if uniform == Some(false) => (0.0, false),
            _ if uniform == Some(true) => (shape_area(&node_shape[u]), true),
            CompShape::Rect { box4: b, .. } => {
                if !crate::cmd::cam_stock::region_overlaps_box_interior(t_xy, b[0], b[1], b[2], b[3]) {
                    (0.0, false)
                } else if crate::cmd::cam_stock::region_strictly_covers_box_exact(t_xy, b[0], b[1], b[2], b[3]) {
                    ((b[2] - b[0]).max(0.0) * (b[3] - b[1]).max(0.0), true)
                } else {
                    let r = rect_region(b[0], b[1], b[2], b[3]);
                    (r.intersection(t_xy).map_err(|_| ())?.area().abs(), true)
                }
            }
            CompShape::Poly { region, .. } => {
                if let Some(rb) = region.bounds() {
                    if crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(
                        t_xy, rb.min.x, rb.min.y, rb.max.x, rb.max.y,
                    ) {
                        (0.0, false)
                    } else if crate::cmd::cam_stock::region_strictly_covers_box_exact(
                        t_xy, rb.min.x, rb.min.y, rb.max.x, rb.max.y,
                    ) {
                        let a = region.area().abs();
                        let ex = if a > RAW_AREA_EPS { true } else { region_overlaps_region_interior_f64(region, t_xy) };
                        (a, ex)
                    } else {
                        let a = region.intersection(t_xy).map_err(|_| ())?.area().abs();
                        let ex = if a > RAW_AREA_EPS { true } else { region_overlaps_region_interior_f64(region, t_xy) };
                        (a, ex)
                    }
                } else {
                    (0.0, false)
                }
            }
        };
        // R35-P0-03: If exact unquantized positive-area overlap with flat CAD exists yet Clipper2
        // collapsed the intersection on an unanchored structural node, signal `collapsed_unanchored`
        // (so definite `Detached` on full nodes still takes priority, while never returning `Held`!).
        if area <= RAW_AREA_EPS && exact_overlap {
            if !node_anchored[u] {
                diag_flat_collapsed_cad.set(diag_flat_collapsed_cad.get() + 1);
                return Ok((false, 0.0, true));
            }
            // R36-P1-01: Preserve exact anchored overlap so an intact entirely sub-micron
            // flat CAD component is registered in `full_stock_nodes` (Held) rather than
            // falling through to the empty-node `Detached` branch!
            return Ok((true, 0.0, false));
        }
        Ok((area > RAW_AREA_EPS, area, false))
    };

    // R26-P1-03: Single reusable generation-stamped cell->target-range table (`O(nx*ny)` total
    // regardless of how many CAD islands exist, and `O(|comp_cells|)` per island!).
    let mut cell_t_gen = vec![0u32; n_cells];
    let mut cell_t_s0 = vec![0usize; n_cells];
    let mut cell_t_s1 = vec![0usize; n_cells];
    let mut cur_gen = 0u32;
    let mut t_lo: Vec<f64> = Vec::new();
    let mut t_hi: Vec<f64> = Vec::new();
    let mut t_cell: Vec<usize> = Vec::new();
    let mut t_comp_id: Vec<u32> = Vec::new();
    let mut t_witnesses: Vec<&[RayWitness]> = Vec::new();
    let mut t_stack: Vec<usize> = Vec::new();
    let mut comp_nodes_buf: Vec<usize> = Vec::new();
    let mut comp_cell_mask = vec![false; n_cells];
    let mut node_in_comp = vec![false; n_nodes];
    let mut sub_vis = vec![false; n_nodes];
    let mut sub_stack: Vec<usize> = Vec::new();
    let mut first_indeterminate: Option<String> = None;

    for query in queries {
        let target_bands = match query {
            TargetQuery::FlatComponent { bands, .. } => Some(bands),
            _ => None,
        };
        cur_gen = cur_gen.wrapping_add(1);
        if cur_gen == 0 {
            cell_t_gen.fill(0);
            cur_gen = 1;
        }
        t_lo.clear();
        t_hi.clear();
        t_cell.clear();
        t_comp_id.clear();
        t_witnesses.clear();
        let (target_xy, has_witnesses, rotary_mesh) = match query {
            TargetQuery::FlatComponent { cells, region, blank_thick, .. } => {
                if *blank_thick > 1e-4 {
                    for &k in cells {
                        let s0 = t_lo.len();
                        t_lo.push(0.0);
                        t_hi.push(*blank_thick);
                        t_cell.push(k);
                        t_comp_id.push(0);
                        cell_t_gen[k] = cur_gen;
                        cell_t_s0[k] = s0;
                        cell_t_s1[k] = s0 + 1;
                    }
                }
                (Some(*region), false, None)
            }
            TargetQuery::RotaryWitnessed { spans: tw, mesh } => {
                for k in 0..n_cells {
                    if tw[k].is_empty() {
                        continue;
                    }
                    let s0 = t_lo.len();
                    for sp in &tw[k] {
                        if sp.hi - sp.lo > 1e-4 {
                            t_lo.push(sp.lo);
                            t_hi.push(sp.hi);
                            t_cell.push(k);
                            t_comp_id.push(sp.mesh_comp);
                            t_witnesses.push(sp.witnesses.as_slice());
                        }
                    }
                    if t_lo.len() > s0 {
                        cell_t_gen[k] = cur_gen;
                        cell_t_s0[k] = s0;
                        cell_t_s1[k] = t_lo.len();
                    }
                }
                (None, true, *mesh)
            }
            #[cfg(test)]
            TargetQuery::BareIntervals(iv) => {
                for k in 0..n_cells {
                    if iv[k].is_empty() {
                        continue;
                    }
                    let s0 = t_lo.len();
                    for &(lo, hi) in &iv[k] {
                        if hi - lo > 1e-4 {
                            t_lo.push(lo);
                            t_hi.push(hi);
                            t_cell.push(k);
                            t_comp_id.push(0);
                        }
                    }
                    if t_lo.len() > s0 {
                        cell_t_gen[k] = cur_gen;
                        cell_t_s0[k] = s0;
                        cell_t_s1[k] = t_lo.len();
                    }
                }
                (None, false, None)
            }
            #[cfg(test)]
            TargetQuery::SliceProbe { .. } => unreachable!(),
        };
        // R30-P0-03 & R31-P1-01: Collect cells containing positive-area projected CAD triangles
        // of any component `mc` that missed forward ray witnesses as pure raw-inspection metadata,
        // completely separate from witnessed structural target BFS (so a single-cell sloping prism
        // on untouched stock can NEVER manufacture a synthetic detached structural component!).
        let mut unwitnessed_by_comp: std::collections::HashMap<u32, Vec<usize>> =
            std::collections::HashMap::new();
        if let Some(m) = rotary_mesh {
            for k in 0..n_cells {
                if m.cell_all_tri_lists[k].is_empty() || !cell_has_raw_stock[k] {
                    continue;
                }
                let (ci, cj) = (k % nx, k / nx);
                let (cx0, cx1) = (grid_x(ci), grid_x(ci + 1));
                let (cy0, cy1) = (grid_y(cj), grid_y(cj + 1));
                let mut seen_mc: Vec<u32> = Vec::new();
                for &ti in &m.cell_all_tri_lists[k] {
                    let mc = m.tri_comp[ti];
                    if seen_mc.contains(&mc) {
                        continue;
                    }
                    let already_in_cell = cell_t_gen[k] == cur_gen
                        && (cell_t_s0[k]..cell_t_s1[k]).any(|idx| t_comp_id[idx] == mc);
                    if already_in_cell {
                        seen_mc.push(mc);
                        continue;
                    }
                    // R33-P0-03: Exact unquantized floating-point triangle-vs-box overlap test!
                    // Preserves positive-area triangles whose XY coordinates collapse under
                    // Clipper2 `Milli` quantization (e.g. `X ∈ [0.0401, 0.0404]`).
                    let [a, b, c] = m.turned[ti];
                    if tri_overlaps_box_f64([a[0], a[1]], [b[0], b[1]], [c[0], c[1]], cx0, cy0, cx1, cy1) {
                        seen_mc.push(mc);
                        unwitnessed_by_comp.entry(mc).or_default().push(k);
                    }
                }
            }
        }
        let n_tnodes = t_lo.len();
        let mut t_vis = vec![false; n_tnodes];
        let mut raw_checked_comps: std::collections::HashSet<u32> = std::collections::HashSet::new();

        for start_t in 0..n_tnodes {
            if t_vis[start_t] {
                continue;
            }
            let this_mc = t_comp_id[start_t];
            t_stack.clear();
            comp_nodes_buf.clear();
            t_vis[start_t] = true;
            t_stack.push(start_t);
            while let Some(tu) = t_stack.pop() {
                comp_nodes_buf.push(tu);
                let k = t_cell[tu];
                comp_cell_mask[k] = true;
                let (lo_t, hi_t) = (t_lo[tu], t_hi[tu]);
                let (i, j) = (k % nx, k / nx);
                let mut neighbors = [usize::MAX; 4];
                let mut nc = 0usize;
                if i > 0 {
                    neighbors[nc] = k - 1;
                    nc += 1;
                }
                if i + 1 < nx {
                    neighbors[nc] = k + 1;
                    nc += 1;
                }
                if j > 0 {
                    neighbors[nc] = k - nx;
                    nc += 1;
                }
                if j + 1 < ny {
                    neighbors[nc] = k + nx;
                    nc += 1;
                }
                for &nb in &neighbors[..nc] {
                    if cell_t_gen[nb] != cur_gen {
                        continue;
                    }
                    for tv in cell_t_s0[nb]..cell_t_s1[nb] {
                        // R26-P0-02: Only connect rotary target nodes with the SAME `mesh_comp`!
                        if !t_vis[tv]
                            && t_comp_id[tv] == this_mc
                            && hi_t.min(t_hi[tv]) > lo_t.max(t_lo[tv]) + 1e-4
                        {
                            t_vis[tv] = true;
                            t_stack.push(tv);
                        }
                    }
                }
            }

            let mut full_stock_nodes: Vec<usize> = Vec::new();
            let mut full_node_area: std::collections::HashMap<usize, f64> = std::collections::HashMap::new();
            let mut full_total_anchored = 0usize;
            let mut comp_has_raw_stock = false;
            let mut comp_ambiguous_waste = false;
            let mut comp_flat_collapsed = false;
            let mut bool_err = false;
            for &tu in &comp_nodes_buf {
                let k = t_cell[tu];
                let (lo_t, hi_t) = (t_lo[tu], t_hi[tu]);
                if cell_has_raw_stock[k] {
                    stock_after.for_each_non_disc_cell_interval(k, |rlo, rhi| {
                        if rhi - rlo > MAT_MIN_MM && rhi.min(hi_t) > rlo.max(lo_t) + 1e-4 {
                            comp_has_raw_stock = true;
                        }
                    });
                }
                let mut z_overlap_nodes: Vec<usize> = Vec::new();
                for u in cell_start[k]..cell_start[k + 1] {
                    if (node_hi[u] + half_z).min(hi_t) > (node_lo[u] - half_z).max(lo_t) + 1e-4 {
                        z_overlap_nodes.push(u);
                    }
                }
                if let Some(t_xy) = target_xy {
                    for u in z_overlap_nodes {
                        if !node_in_comp[u] {
                            let Ok((hit, area, collapsed_unanch)) = node_target_xy_overlap(u, t_xy, target_bands) else {
                                bool_err = true;
                                break;
                            };
                            if collapsed_unanch {
                                comp_flat_collapsed = true;
                            }
                            if hit {
                                node_in_comp[u] = true;
                                full_stock_nodes.push(u);
                                full_node_area.insert(u, area);
                                if node_anchored[u] {
                                    full_total_anchored += 1;
                                }
                            }
                        }
                    }
                    if bool_err {
                        break;
                    }
                } else if has_witnesses {
                    // R25-P0-02: Require BOTH XY proximity (`< half_req - 1e-3`) AND own-depth
                    // overlap against the SAME `RayWitness`! A vertically unrelated lower rail
                    // beneath witness A can NEVER borrow depth from witness B in a merged span!
                    let w_pts = t_witnesses[tu];
                    let max_d = (half_req - 1e-3).max(1e-4);
                    for u in z_overlap_nodes {
                        if !node_in_comp[u] {
                            let u_lo = node_lo[u] - half_z;
                            let u_hi = node_hi[u] + half_z;
                            let matched = w_pts.iter().any(|w| {
                                u_hi.min(w.hi) > u_lo.max(w.lo) + 1e-4
                                    && dist_pt_to_shape(&node_shape[u], w.xy[0], w.xy[1]) < max_d
                            });
                            if matched {
                                node_in_comp[u] = true;
                                full_stock_nodes.push(u);
                                full_node_area.insert(u, shape_area(&node_shape[u]));
                                if node_anchored[u] {
                                    full_total_anchored += 1;
                                }
                            }
                        }
                    }
                } else {
                    let [cx, cy] = field.cell_centre(k % nx, k / nx);
                    let mut any_ctr = false;
                    for &u in &z_overlap_nodes {
                        if dist_pt_to_shape(&node_shape[u], cx, cy) <= 1e-6 {
                            any_ctr = true;
                            break;
                        }
                    }
                    if any_ctr {
                        for u in z_overlap_nodes {
                            if !node_in_comp[u] && dist_pt_to_shape(&node_shape[u], cx, cy) <= 1e-6 {
                                node_in_comp[u] = true;
                                full_stock_nodes.push(u);
                                full_node_area.insert(u, shape_area(&node_shape[u]));
                                if node_anchored[u] {
                                    full_total_anchored += 1;
                                }
                            }
                        }
                    } else {
                        let any_a = z_overlap_nodes.iter().any(|&u| node_anchored[u]);
                        let any_u = z_overlap_nodes.iter().any(|&u| !node_anchored[u]);
                        if any_a && any_u {
                            comp_ambiguous_waste = true;
                        }
                        for u in z_overlap_nodes {
                            if !node_in_comp[u] {
                                node_in_comp[u] = true;
                                full_stock_nodes.push(u);
                                full_node_area.insert(u, shape_area(&node_shape[u]));
                                if node_anchored[u] {
                                    full_total_anchored += 1;
                                }
                            }
                        }
                    }
                }
            }
            for &u in &full_stock_nodes {
                node_in_comp[u] = false;
            }
            if bool_err {
                for &tu in &comp_nodes_buf {
                    comp_cell_mask[t_cell[tu]] = false;
                }
                if first_indeterminate.is_none() {
                    first_indeterminate = Some(
                        "2D boolean intersection failed while attributing intended part material".to_string(),
                    );
                }
                continue;
            }

            let eroded_tu: Vec<usize> = comp_nodes_buf
                .iter()
                .copied()
                .filter(|&tu| {
                    let k = t_cell[tu];
                    let (i, j) = (k % nx, k / nx);
                    i > 0
                        && i + 1 < nx
                        && j > 0
                        && j + 1 < ny
                        && comp_cell_mask[k - 1]
                        && comp_cell_mask[k + 1]
                        && comp_cell_mask[k - nx]
                        && comp_cell_mask[k + nx]
                })
                .collect();
            let mut eroded_stock_nodes: Vec<usize> = Vec::new();
            let mut eroded_total_anchored = 0usize;
            if eroded_tu.len() >= 4 {
                for &tu in &eroded_tu {
                    let k = t_cell[tu];
                    let (lo_t, hi_t) = (t_lo[tu], t_hi[tu]);
                    for u in cell_start[k]..cell_start[k + 1] {
                        if !node_in_comp[u]
                            && (node_hi[u] + half_z).min(hi_t) > (node_lo[u] - half_z).max(lo_t) + 1e-4
                            && full_node_area.contains_key(&u)
                        {
                            node_in_comp[u] = true;
                            eroded_stock_nodes.push(u);
                            if node_anchored[u] {
                                eroded_total_anchored += 1;
                            }
                        }
                    }
                }
                for &u in &eroded_stock_nodes {
                    node_in_comp[u] = false;
                }
            }

            for &tu in &comp_nodes_buf {
                comp_cell_mask[t_cell[tu]] = false;
            }

            if full_stock_nodes.is_empty() {
                if comp_has_raw_stock {
                    return Attachment::Detached;
                }
                if first_indeterminate.is_none() {
                    first_indeterminate = Some(
                        "an intended part component has no surviving stock on the planning grid".to_string(),
                    );
                }
                continue;
            }

            let mut has_detached_subset = |nodes: &[usize], total_anchored: usize, is_eroded: bool| -> bool {
                if nodes.is_empty() {
                    return false;
                }
                if total_anchored == 0 {
                    return true;
                }
                if total_anchored == nodes.len() {
                    return false;
                }
                for &u in nodes {
                    node_in_comp[u] = true;
                }
                let mut sub_detached = false;
                for &start_u in nodes {
                    if sub_vis[start_u] {
                        continue;
                    }
                    sub_stack.clear();
                    sub_vis[start_u] = true;
                    sub_stack.push(start_u);
                    let mut sub_cells: std::collections::HashSet<usize> = std::collections::HashSet::new();
                    let mut sub_cell_area: std::collections::HashMap<usize, f64> = std::collections::HashMap::new();
                    let mut sub_anchored = 0usize;
                    while let Some(u) = sub_stack.pop() {
                        let kc = node_cell[u];
                        sub_cells.insert(kc);
                        let a = full_node_area.get(&u).copied().unwrap_or(0.0);
                        let entry = sub_cell_area.entry(kc).or_insert(0.0);
                        if a > *entry {
                            *entry = a;
                        }
                        if node_anchored[u] {
                            sub_anchored += 1;
                        }
                        let (i, j) = (kc % nx, kc / nx);
                        let mut neighbors = [(usize::MAX, false); 4];
                        let mut nc = 0usize;
                        if i > 0 {
                            neighbors[nc] = (kc - 1, true);
                            nc += 1;
                        }
                        if i + 1 < nx {
                            neighbors[nc] = (kc + 1, true);
                            nc += 1;
                        }
                        if j > 0 {
                            neighbors[nc] = (kc - nx, false);
                            nc += 1;
                        }
                        if j + 1 < ny {
                            neighbors[nc] = (kc + nx, false);
                            nc += 1;
                        }
                        for &v in &same_cell_adj[u] {
                            if node_in_comp[v] && !sub_vis[v] {
                                sub_vis[v] = true;
                                sub_stack.push(v);
                            }
                        }
                        for &(nb, horiz) in &neighbors[..nc] {
                            for v in core_candidates(nb, node_lo[u], node_hi[u]) {
                                if node_in_comp[v]
                                    && !sub_vis[v]
                                    && edges_structurally_connected(u, v, horiz)
                                {
                                    sub_vis[v] = true;
                                    sub_stack.push(v);
                                }
                            }
                        }
                    }
                    let total_sub_area: f64 = sub_cell_area.values().sum();
                    let significant = if target_xy.is_some() {
                        total_sub_area > STRUCT_SIG_AREA_EPS
                    } else if has_witnesses {
                        !sub_cells.is_empty()
                    } else {
                        is_eroded || sub_cells.len() >= 2
                    };
                    if significant && sub_anchored == 0 {
                        if attach_perf {
                            let k = node_cell[start_u];
                            solidcraft_geom::note!("[attach-perf] isolated cells={} of {} near x={} y={} depth={}..{} eroded={is_eroded}",
                                sub_cells.len(), nodes.len(), grid_x(k % nx), grid_y(k / nx), node_lo[start_u], node_hi[start_u]);
                        }
                        sub_detached = true;
                        break;
                    }
                }
                for &u in nodes {
                    node_in_comp[u] = false;
                    sub_vis[u] = false;
                }
                sub_detached
            };

            if !eroded_stock_nodes.is_empty() && has_detached_subset(&eroded_stock_nodes, eroded_total_anchored, true) {
                if let Some(st) = stats.as_deref_mut() {
                    st.unwitnessed_components_entered += diag_unwitnessed_entered.get();
                    st.outward_inner_portals_tested += diag_outward_tested.get();
                    st.outward_inner_portals_rejected += diag_outward_rejected.get();
                    st.oblique_arc_obstacles_processed += diag_oblique_arcs.get();
                    st.oblique_arc_eroded_applied += diag_oblique_arcs_eroded.get();
                    st.oblique_arc_inner_applied += diag_oblique_arcs_inner.get();
                    st.oblique_arc_outer_applied += diag_oblique_arcs_outer.get();
                    st.partial_obs_recovered += diag_partial_obs_recovered.get();
                    st.orth_flat_obs_recovered += diag_orth_flat_obs_recovered.get();
                    st.orth_reg_obs_recovered += diag_orth_reg_obs_recovered.get();
                    st.gen_quad_obs_recovered += diag_gen_quad_obs_recovered.get();
                    st.stationary_ball_obs_recovered += diag_stationary_ball_obs_recovered.get();
                    st.rotary_collapsed_tri_rejected += diag_rotary_collapsed_tri.get();
                    st.flat_collapsed_cad_rejected += diag_flat_collapsed_cad.get();
                    st.vertical_landing_rejected += diag_vertical_landing_rejected.get();
                    st.step_m_seam_void_rejected += diag_step_m_seam_void_rejected.get();
                }
                return Attachment::Detached;
            }
            if has_detached_subset(&full_stock_nodes, full_total_anchored, false) {
                if let Some(st) = stats.as_deref_mut() {
                    st.unwitnessed_components_entered += diag_unwitnessed_entered.get();
                    st.outward_inner_portals_tested += diag_outward_tested.get();
                    st.outward_inner_portals_rejected += diag_outward_rejected.get();
                    st.oblique_arc_obstacles_processed += diag_oblique_arcs.get();
                    st.oblique_arc_eroded_applied += diag_oblique_arcs_eroded.get();
                    st.oblique_arc_inner_applied += diag_oblique_arcs_inner.get();
                    st.oblique_arc_outer_applied += diag_oblique_arcs_outer.get();
                    st.partial_obs_recovered += diag_partial_obs_recovered.get();
                    st.orth_flat_obs_recovered += diag_orth_flat_obs_recovered.get();
                    st.orth_reg_obs_recovered += diag_orth_reg_obs_recovered.get();
                    st.gen_quad_obs_recovered += diag_gen_quad_obs_recovered.get();
                    st.stationary_ball_obs_recovered += diag_stationary_ball_obs_recovered.get();
                    st.rotary_collapsed_tri_rejected += diag_rotary_collapsed_tri.get();
                    st.flat_collapsed_cad_rejected += diag_flat_collapsed_cad.get();
                    st.vertical_landing_rejected += diag_vertical_landing_rejected.get();
                    st.step_m_seam_void_rejected += diag_step_m_seam_void_rejected.get();
                }
                return Attachment::Detached;
            }
            if comp_flat_collapsed && first_indeterminate.is_none() {
                first_indeterminate = Some(
                    "flat structural CAD overlap collapsed under micron quantization".to_string(),
                );
            }
            // R29-P0-01/02/03/04 & R29-P1-02: Exact Two-Bound Sandwich Raw Verification!
            // 1. `S_inner ⊆ S_true` (`SliceBound::InnerCertified`: circumscribed caps, outer Z-slabs):
            //    connectivity flood-fill runs EXCLUSIVELY on `S_inner` so ZERO fictitious passages exist.
            // 2. Check A: any unanchored `S_inner` component overlapping intended CAD material (exact 2D
            //    polygon intersection on flat; exact 2D triangle-projection intersection on rotary) -> `Detached`.
            // 3. `S_true ⊆ S_outer` (`SliceBound::OuterSurvivor`: inscribed caps, inner Z-slabs):
            //    preserves EVERY positive-volume surviving strip, ball-nose remnant, and curved corner!
            // 4. Check B: for every `S_outer` component in `inspect_cells` disjoint from `inner_anchored`:
            //    restrict to intended CAD material FIRST (`cand`), then certify complete single-capsule
            //    removal (Step B1), exact 3D survival vs `S_outer` connectivity (Step B2), or fail closed
            //    `Attachment::Indeterminate` (Step B3 — ZERO `0.01 mm²` exemption!).
            if target_xy.is_some() || has_witnesses {
                let mut inspect_cells: Vec<usize> = Vec::new();
                let mut inspect_set: std::collections::HashSet<usize> = std::collections::HashSet::new();
                for &tu in &comp_nodes_buf {
                    let kc = t_cell[tu];
                    if !cell_has_raw_stock[kc] || inspect_set.contains(&kc) {
                        continue;
                    }
                    // Local version of the floor certificate after breakthrough
                    // elsewhere. Only a full, anchored rectangular core in the
                    // terminal slab qualifies. Every survivor in this column can
                    // descend to it. Never infer this from the outer graph.
                    if top_down && target_xy.is_some() && has_obstacles
                        && cell_obs[kc].iter().all(|&oi| match obstacles[oi] {
                            ObsEntry::Swept(cut) => cut.depth_envelope().1 < field.stock - FLOOR_CLEARANCE_MM,
                            ObsEntry::Region { d_hi, .. } => d_hi < field.stock - FLOOR_CLEARANCE_MM,
                            _ => false,
                        })
                        && (cell_start[kc]..cell_start[kc + 1]).any(|u| {
                            node_anchored[u] && full_node_area.contains_key(&u)
                                && node_hi[u] >= field.stock - half_z
                                && matches!(&node_shape[u], CompShape::Rect { box4, cell_box } if box4 == cell_box)
                        })
                    {
                        continue;
                    }
                    let cell_plain_xy = (!has_obstacles || cell_obs[kc].is_empty()) && blank_sec.is_none();
                    let mut all_z_covered = cell_plain_xy;
                    if all_z_covered {
                        stock_after.for_each_non_disc_cell_interval(kc, |rlo, rhi| {
                            if rhi - rlo > MAT_MIN_MM {
                                let covered = (cell_start[kc]..cell_start[kc + 1]).any(|u| {
                                    full_node_area.contains_key(&u)
                                        && node_anchored[u]
                                        && (node_lo[u] - half_z) <= rlo + 1e-4
                                        && (node_hi[u] + half_z) >= rhi - 1e-4
                                });
                                if !covered {
                                    all_z_covered = false;
                                }
                            }
                        });
                    }
                    if !all_z_covered && inspect_set.insert(kc) {
                        inspect_cells.push(kc);
                    }
                }
                if has_witnesses && raw_checked_comps.insert(this_mc) {
                    if let Some(extra_cells) = unwitnessed_by_comp.remove(&this_mc) {
                        for kc in extra_cells {
                            if cell_has_raw_stock[kc] && inspect_set.insert(kc) {
                                inspect_cells.push(kc);
                            }
                        }
                    }
                }
                if !inspect_cells.is_empty() {
                    let mut raw_cells: Vec<usize> = inspect_cells.clone();
                    let mut raw_cell_idx: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
                    for (idx, &kc) in inspect_cells.iter().enumerate() {
                        raw_cell_idx.insert(kc, idx);
                    }
                    for &kc in &inspect_cells {
                        let (i, j) = (kc % nx, kc / nx);
                        let nbs = [
                            (i > 0).then(|| kc - 1),
                            (i + 1 < nx).then(|| kc + 1),
                            (j > 0).then(|| kc - nx),
                            (j + 1 < ny).then(|| kc + nx),
                        ];
                        for nb in nbs.into_iter().flatten() {
                            if !raw_cell_idx.contains_key(&nb)
                                && (cell_start[nb]..cell_start[nb + 1]).any(|u| node_anchored[u])
                            {
                                let idx = raw_cells.len();
                                raw_cell_idx.insert(nb, idx);
                                raw_cells.push(nb);
                            }
                        }
                    }

                    // Helper: extract guaranteed interior scanline midpoints (plus corner-nudged witnesses) of a `Region`.
                    let region_witness_points = |reg: &Region, include_corners: bool, pts_out: &mut Vec<[f64; 2]>| {
                        pts_out.clear();
                        let Some(b) = reg.bounds() else { return };
                        let mut chords: Vec<(f64, f64)> = Vec::new();
                        for &frac in &[0.5_f64, 0.25, 0.75, 0.10, 0.90] {
                            let yp = b.min.y + frac * (b.max.y - b.min.y);
                            chords.clear();
                            region_line_chords(reg, yp, b.min.x - 1e-4, b.max.x + 1e-4, false, &mut chords);
                            for &(xa, xb) in &chords {
                                if xb - xa > 1e-6 {
                                    pts_out.push([0.5 * (xa + xb), yp]);
                                }
                            }
                        }
                        if include_corners {
                            let mut anchor_pt = pts_out.first().copied();
                            if anchor_pt.is_none() {
                                anchor_pt = Some([0.5 * (b.min.x + b.max.x), 0.5 * (b.min.y + b.max.y)]);
                            }
                            if let Some([ax, ay]) = anchor_pt {
                                for lp in reg.loops() {
                                    for p in lp {
                                        let vx = ax - p.x;
                                        let vy = ay - p.y;
                                        let d = vx.hypot(vy);
                                        if d > 1e-6 {
                                            let step = (1e-4_f64).min(0.25 * d);
                                            let cand = [p.x + vx * (step / d), p.y + vy * (step / d)];
                                            if reg.contains(P2::new(cand[0], cand[1])) {
                                                pts_out.push(cand);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    };
                    let shape_to_region = |sh: &CompShape| -> Region {
                        match sh {
                            CompShape::Rect { box4, .. } => rect_region(box4[0], box4[1], box4[2], box4[3]),
                            CompShape::Poly { region, .. } => region.clone(),
                        }
                    };

                    // Helper: build a raw connectivity graph (`InnerCertified` or `OuterSurvivor`) over `raw_cells`
                    // and flood-fill from anchored structural cores & blank anchor borders!
                    struct RawGraph {
                        lo: Vec<f64>,
                        hi: Vec<f64>,
                        cell: Vec<usize>,
                        shape: Vec<CompShape>,
                        anchored: Vec<bool>,
                        cell_start: Vec<usize>,
                        cell_z_sorted: Vec<bool>,
                    }
                    let append_cells_to_graph = |g: &mut RawGraph, new_cells: &[usize], bound: SliceBound, count_stats: bool, st_opt: &mut Option<&mut AttachmentStats>| -> std::result::Result<(), ()> {
                        let RawGraph { lo: g_lo, hi: g_hi, cell: g_cell, shape: g_shape, anchored: g_anchored, cell_start: g_cell_start, cell_z_sorted: g_z_sorted } = g;
                        let mut r_anchor_c: Vec<(f64, f64)> = Vec::new();
                        if g_cell_start.is_empty() {
                            g_cell_start.push(0);
                        }
                        let fill = |kc: usize, work: &mut SliceWork, rows: &mut Vec<(f64, f64, CompShape)>| -> std::result::Result<(), ()> {
                            let mut r_z_breaks: Vec<f64> = Vec::new();
                            let mut r_comps_buf: Vec<CompShape> = Vec::new();
                            let (i, j) = (kc % nx, kc / nx);
                            let cell_x0 = grid_x(i);
                            let cell_y0 = grid_y(j);
                            let cell_x1 = grid_x(i + 1);
                            let cell_y1 = grid_y(j + 1);
                            let r_obs_buf: &[usize] = if has_obstacles { &cell_obs[kc] } else { &[] };
                            let plan = prepare_cuts(r_obs_buf, [cell_x0, cell_y0, cell_x1, cell_y1], 0.0);
                            let mut cell_ivs: Vec<(f64, f64)> = Vec::new();
                            stock_after.for_each_non_disc_cell_interval(kc, |lo, hi| {
                                if hi - lo > MAT_MIN_MM {
                                    cell_ivs.push((lo, hi));
                                }
                            });
                            cell_ivs.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
                            for (lo, hi) in cell_ivs {
                                r_z_breaks.clear();
                                r_z_breaks.push(lo);
                                r_z_breaks.push(hi);
                                if !r_obs_buf.is_empty() || blank_sec.is_some() {
                                    collect_z_breaks_for(r_obs_buf, cell_x0, cell_x1, cell_y0, cell_y1, lo, hi, &mut r_z_breaks)?;
                                }
                                finalize_z_breaks(&mut r_z_breaks, hi);
                                let skip = cleared_slabs(&r_z_breaks, &plan.ids, [cell_x0, cell_y0, cell_x1, cell_y1]);
                                for zw in r_z_breaks[skip..].windows(2) {
                                    let (za, zb) = (zw[0], zw[1]);
                                    if zb - za <= 1e-6 {
                                        continue;
                                    }
                                    let Some(raw_sl) = build_cell_raw_slice(i, j, cell_x0, cell_y0, cell_x1, cell_y1, za, zb, &plan, bound, work)? else {
                                        continue;
                                    };
                                    split_raw_to_comps(&raw_sl, cell_x0, cell_y0, cell_x1, cell_y1, &mut r_comps_buf)?;
                                    for sh in r_comps_buf.drain(..) {
                                        if shape_area(&sh) <= RAW_AREA_EPS {
                                            continue;
                                        }
                                        rows.push((za, zb, sh));
                                    }
                                }
                            }
                            Ok(())
                        };
                        let build_raw = |p: usize| {
                            let kc = new_cells[p];
                            let slot = raw_cache.get(kc).map(|pair| &pair[usize::from(bound == SliceBound::OuterSurvivor)]);
                            if let Some(saved) = slot.and_then(|s| s.get()) {
                                return (saved.0.clone(), saved.1, Ok(()), false);
                            }
                            let mut work = SliceWork::default();
                            let mut rows = Vec::new();
                            let status = fill(kc, &mut work, &mut rows);
                            if status.is_ok() && let Some(slot) = slot {
                                let _ = slot.set(Box::new((rows.clone(), work.diag)));
                            }
                            (rows, work.diag, status, true)
                        };
                        ordered_cells(new_cells.len(), build_raw, |p, (rows, diag, status, built)| {
                            let kc = new_cells[p];
                            let (i, j) = (kc % nx, kc / nx);
                            if built && count_stats && let Some(st) = st_opt.as_deref_mut() {
                                st.raw_cells_reconstructed += 1;
                            }
                            merge_slice_stats(diag);
                            for (za, zb, sh) in rows {
                                let mut seeded = false;
                                for u in core_candidates(kc, za - half_z, zb + half_z) {
                                    if node_anchored[u]
                                        && (node_hi[u] + half_z).min(zb) > (node_lo[u] - half_z).max(za) + 1e-5
                                        && comp_shapes_overlap(&node_shape[u], &sh)
                                    {
                                        seeded = true;
                                        break;
                                    }
                                }
                                if !seeded {
                                    let is_outer_b = bound == SliceBound::OuterSurvivor;
                                    if i == 0 && outward_edge_certified(kc, &sh, 0, za, zb, is_outer_b, &mut r_anchor_c) {
                                        seeded = true;
                                    }
                                    if !seeded && (!is_rotary || tailstock_anchored) && i + 1 == nx && outward_edge_certified(kc, &sh, 1, za, zb, is_outer_b, &mut r_anchor_c) {
                                        seeded = true;
                                    }
                                    if !seeded && !is_rotary && j == 0 && outward_edge_certified(kc, &sh, 2, za, zb, is_outer_b, &mut r_anchor_c) {
                                        seeded = true;
                                    }
                                    if !seeded && !is_rotary && j + 1 == ny && outward_edge_certified(kc, &sh, 3, za, zb, is_outer_b, &mut r_anchor_c) {
                                        seeded = true;
                                    }
                                }
                                g_lo.push(za);
                                g_hi.push(zb);
                                g_cell.push(kc);
                                g_shape.push(sh);
                                g_anchored.push(seeded);
                            }
                            status?;
                            let c0 = *g_cell_start.last().unwrap_or(&0);
                            let c1 = g_lo.len();
                            let z_ok = g_lo[c0..c1].windows(2).all(|w| w[0] <= w[1])
                                && g_hi[c0..c1].windows(2).all(|w| w[0] <= w[1]);
                            g_z_sorted.push(z_ok);
                            g_cell_start.push(c1);
                            Ok(())
                        })
                    };
                    let flood_raw_graph = |g: &mut RawGraph, cells_map: &std::collections::HashMap<usize, usize>, bound: SliceBound| {
                        let RawGraph { lo: g_lo, hi: g_hi, cell: g_cell, shape: g_shape, anchored: g_anchored, cell_start: g_cell_start, cell_z_sorted: g_z_sorted } = g;
                        if g_anchored.iter().all(|&seeded| seeded) {
                            return;
                        }
                        let mut r_stack: Vec<usize> = (0..g_lo.len()).filter(|&u| g_anchored[u]).collect();
                        let mut r_cu: Vec<(f64, f64)> = Vec::new();
                        let mut r_cv: Vec<(f64, f64)> = Vec::new();
                        while let Some(u) = r_stack.pop() {
                            let kc = g_cell[u];
                            let rci = cells_map[&kc];
                            for v in z_candidates(
                                g_lo,
                                g_hi,
                                g_cell_start[rci],
                                g_cell_start[rci + 1],
                                g_z_sorted[rci],
                                g_lo[u] - 1e-5,
                                g_hi[u] + 1e-5,
                            ) {
                                if !g_anchored[v]
                                    && g_hi[v] >= g_lo[u] - 1e-5
                                    && g_lo[v] <= g_hi[u] + 1e-5
                                    && comp_shapes_overlap(&g_shape[u], &g_shape[v])
                                {
                                    g_anchored[v] = true;
                                    r_stack.push(v);
                                }
                            }
                            let (i, j) = (kc % nx, kc / nx);
                            let nbs = [
                                (i > 0).then(|| (kc - 1, 0u8, 1u8)),
                                (i + 1 < nx).then(|| (kc + 1, 1u8, 0u8)),
                                (j > 0).then(|| (kc - nx, 2u8, 3u8)),
                                (j + 1 < ny).then(|| (kc + nx, 3u8, 2u8)),
                            ];
                            for (nb_cell, su, sv) in nbs.into_iter().flatten() {
                                let Some(&nb_rci) = cells_map.get(&nb_cell) else {
                                    continue;
                                };
                                side_contacts(&g_shape[u], su, &mut r_cu);
                                if r_cu.is_empty() {
                                    continue;
                                }
                                for v in z_candidates(
                                    g_lo,
                                    g_hi,
                                    g_cell_start[nb_rci],
                                    g_cell_start[nb_rci + 1],
                                    g_z_sorted[nb_rci],
                                    g_lo[u] + 1e-5,
                                    g_hi[u] - 1e-5,
                                ) {
                                    let ov_lo = g_lo[u].max(g_lo[v]);
                                    let ov_hi = g_hi[u].min(g_hi[v]);
                                    if !g_anchored[v] && ov_hi > ov_lo + 1e-5 {
                                        side_contacts(&g_shape[v], sv, &mut r_cv);
                                        if intervals_overlap(&r_cu, &r_cv) {
                                            let mut seam_ok = true;
                                            if bound != SliceBound::OuterSurvivor
                                                && has_obstacles
                                                && (!cell_obs[kc].is_empty() || !cell_obs[nb_cell].is_empty())
                                            {
                                                let horizontal = su <= 1;
                                                let (ni, nj) = (nb_cell % nx, nb_cell / nx);
                                                let seam = if horizontal { grid_x(i.max(ni)) } else { grid_y(j.max(nj)) };
                                                let seam_q = (seam * 1000.0).round() * 1e-3;
                                                let u_lo = seam.min(seam_q) - 5.0e-4;
                                                let u_hi = seam.max(seam_q) + 5.0e-4;
                                                let zm = 0.5 * (ov_lo + ov_hi);
                                                let mut any_open = false;
                                                'r_seam: for &(a0, a1) in &r_cu {
                                                    for &(b0, b1) in &r_cv {
                                                        let p0 = a0.max(b0);
                                                        let p1 = a1.min(b1);
                                                        if p1 - p0 <= 1e-5 {
                                                            continue;
                                                        }
                                                        for &frac in &[0.5_f64, 0.25, 0.75] {
                                                            let pm = p0 + frac * (p1 - p0);
                                                            let (sa, sb) = if horizontal {
                                                                ([u_lo, pm], [u_hi, pm])
                                                            } else {
                                                                ([pm, u_lo], [pm, u_hi])
                                                            };
                                                            if segment_strictly_survives_in_cells(&[kc, nb_cell], sa, sb, zm) {
                                                                any_open = true;
                                                                break 'r_seam;
                                                            }
                                                        }
                                                    }
                                                }
                                                seam_ok = any_open;
                                            }
                                            if seam_ok {
                                                g_anchored[v] = true;
                                                r_stack.push(v);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    };
                    let build_and_flood = |cells_list: &[usize], cells_map: &std::collections::HashMap<usize, usize>, bound: SliceBound, count_stats: bool, st_opt: &mut Option<&mut AttachmentStats>| -> std::result::Result<RawGraph, ()> {
                        let mut g = RawGraph {
                            lo: Vec::new(),
                            hi: Vec::new(),
                            cell: Vec::new(),
                            shape: Vec::new(),
                            anchored: Vec::new(),
                            cell_start: Vec::with_capacity(cells_list.len() + 1),
                            cell_z_sorted: Vec::with_capacity(cells_list.len()),
                        };
                        append_cells_to_graph(&mut g, cells_list, bound, count_stats, st_opt)?;
                        flood_raw_graph(&mut g, cells_map, bound);
                        Ok(g)
                    };

                    // Exact rotary intended-material overlap check (`R29-P0-04`, `R30-P0-03`, `R30-P1-02`):
                    // Clips `sh_reg` to the EXACT 2D union of non-vertical triangles of `this_mc` in
                    // `mesh.cell_tri_lists[kc]` and clamps `[za, zb]` to `[za_cad, zb_cad]`, so
                    // adjacent waste outside `this_mc`'s XY/Z footprint can NEVER contaminate `cand`!
                    let rotary_overlap_regions = |kc: usize, sh_reg: &Region, za: f64, zb: f64, allow_superset: bool, diag_rotary_collapsed_tri: &std::cell::Cell<usize>| -> std::result::Result<Option<(Region, f64, f64, bool)>, ()> {
                        let Some(mesh) = rotary_mesh else {
                            return Ok(None);
                        };
                        let Some(sh_bb) = sh_reg.bounds() else {
                            return Ok(None);
                        };
                        let mut cad_xy: Option<Region> = None;
                        let mut d_min = f64::INFINITY;
                        let mut d_max = f64::NEG_INFINITY;
                        let mut coll_nv_tris: Vec<([[f64; 2]; 3], [f64; 4], f64, f64)> = Vec::new();
                        let mut coll_vert_spans: Vec<([f64; 4], f64, f64)> = Vec::new();
                        for &ti in &mesh.cell_all_tri_lists[kc] {
                            if mesh.tri_comp[ti] != this_mc {
                                continue;
                            }
                            let [a, b, c] = mesh.turned[ti];
                            let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                            if !det.is_finite() {
                                return Err(());
                            }
                            let tx0 = a[0].min(b[0]).min(c[0]);
                            let tx1 = a[0].max(b[0]).max(c[0]);
                            let ty0 = a[1].min(b[1]).min(c[1]);
                            let ty1 = a[1].max(b[1]).max(c[1]);
                            if tx1 < sh_bb.min.x - 1e-5
                                || tx0 > sh_bb.max.x + 1e-5
                                || ty1 < sh_bb.min.y - 1e-5
                                || ty0 > sh_bb.max.y + 1e-5
                            {
                                continue;
                            }
                            let mut td_lo = f64::INFINITY;
                            let mut td_hi = f64::NEG_INFINITY;
                            for pt in [a, b, c] {
                                let d = (-pt[2]).clamp(0.0, mesh.stock);
                                td_lo = td_lo.min(d);
                                td_hi = td_hi.max(d);
                            }
                            let ux = b[0] - a[0];
                            let uy = b[1] - a[1];
                            let uz = b[2] - a[2];
                            let vx = c[0] - a[0];
                            let vy = c[1] - a[1];
                            let vz = c[2] - a[2];
                            let nx3 = uy * vz - uz * vy;
                            let ny3 = uz * vx - ux * vz;
                            let n3_len = (nx3 * nx3 + ny3 * ny3 + det * det).sqrt();
                            let is_vertical_wall = det.abs() <= 1e-12
                                || (n3_len > 1e-12 && det.abs() <= 1e-8 * n3_len);
                            if is_vertical_wall {
                                if td_hi > za + 1e-6
                                    && td_lo < zb - 1e-6
                                    && tri_overlaps_region_interior_f64([a[0], a[1]], [b[0], b[1]], [c[0], c[1]], sh_reg)
                                {
                                    // R42-P0-02: Exact 2D filled-triangle intersection in `(s, depth)` plane!
                                    let (ci_k, cj_k) = (kc % nx, kc / nx);
                                    let cell_b = [grid_x(ci_k), grid_y(cj_k), grid_x(ci_k + 1), grid_y(cj_k + 1)];
                                    for (vbb, loc_lo, loc_hi, _) in vertical_tri_clip_region_slab_f64(
                                        a, b, c, cell_b, sh_reg, za, zb, mesh.stock,
                                    ) {
                                        coll_vert_spans.push((vbb, loc_lo, loc_hi));
                                    }
                                }
                                continue;
                            }
                            // R41-P1-01 & R42-P0-03: ALWAYS decompose `triangle ∩ cell_kc ∩ sh_reg` into exact
                            // unquantized connected components! Any weld/loop collapse fails closed into `coll_nv_tris`.
                            let (ci_k, cj_k) = (kc % nx, kc / nx);
                            let cell_b = [grid_x(ci_k), grid_y(cj_k), grid_x(ci_k + 1), grid_y(cj_k + 1)];
                            match tri_clip_region_3d_f64(a, b, c, cell_b, sh_reg, mesh.stock) {
                                Err(()) => {
                                    coll_nv_tris.push(([[f64::NAN, f64::NAN]; 3], [tx0, ty0, tx1, ty1], td_lo, td_hi));
                                    continue;
                                }
                                Ok(comps_3d) if comps_3d.is_empty() => {
                                    if tri_overlaps_region_interior_f64([a[0], a[1]], [b[0], b[1]], [c[0], c[1]], sh_reg) {
                                        coll_nv_tris.push(([[f64::NAN, f64::NAN]; 3], [tx0, ty0, tx1, ty1], td_lo, td_hi));
                                    }
                                    continue;
                                }
                                Ok(comps_3d) => {
                                    for (comp_reg, rays3, local_bb, loc_d_lo, loc_d_hi) in comps_3d {
                                        let inter_c = sh_reg.intersection_unsimplified(&comp_reg).map_err(|_| ())?;
                                        if inter_c.area().abs() <= RAW_AREA_EPS {
                                            coll_nv_tris.push((rays3, local_bb, loc_d_lo, loc_d_hi));
                                        } else {
                                            d_min = d_min.min(loc_d_lo);
                                            d_max = d_max.max(loc_d_hi);
                                            cad_xy = match cad_xy {
                                                None => Some(inter_c),
                                                Some(acc) => Some(acc.union_unsimplified(&inter_c).map_err(|_| ())?),
                                            };
                                        }
                                    }
                                }
                            }
                        }
                        // R35-P1-03: Evaluate collapsed triangles using ONLY their local depth spans
                        // (and matching vertical-wall Z spans near those collapsed triangles):
                        let mut collapsed_overlaps_slab = false;
                        for &(rays3, tb, td_lo, td_hi) in &coll_nv_tris {
                            if zb.min(td_hi) > za.max(td_lo) + 1e-6 {
                                collapsed_overlaps_slab = true;
                                break;
                            }
                            // Horizontal cap of a collapsed tongue: check if a vertical wall of the
                            // same local feature (touching `tb` within 2 um) spans `(za, zb)`!
                            if coll_vert_spans.iter().any(|&(vb, vlo, vhi)| {
                                vb[2] >= tb[0] - 2e-3
                                    && vb[0] <= tb[2] + 2e-3
                                    && vb[3] >= tb[1] - 2e-3
                                    && vb[1] <= tb[3] + 2e-3
                                    && zb.min(vhi) > za.max(vlo) + 1e-6
                            }) {
                                collapsed_overlaps_slab = true;
                                break;
                            }
                            // R36-P1-02, R37-P1-02 & R38-P1-02: Exact 3-ray convex-interior consensus
                            // vertical parity inside `mesh.cell_tri_lists[kc]`. Every ray is guaranteed
                            // strictly inside BOTH the clipped triangle AND cell `kc`!
                            if !rays3[0][0].is_finite() || !rays3[0][1].is_finite() {
                                collapsed_overlaps_slab = true;
                                break;
                            }
                            let mut ray_hits: Vec<f64> = Vec::new();
                            let mut consensus_overlap: Option<bool> = None;
                            let mut all_j_valid = true;
                            for &[rx, ry] in &rays3 {
                                ray_hits.clear();
                                for &ti2 in &mesh.cell_tri_lists[kc] {
                                    if mesh.tri_comp[ti2] != this_mc {
                                        continue;
                                    }
                                    let [va, vb, vc] = mesh.turned[ti2];
                                    let abx = vb[0] - va[0];
                                    let aby = vb[1] - va[1];
                                    let acx = vc[0] - va[0];
                                    let acy = vc[1] - va[1];
                                    let d2 = abx * acy - aby * acx;
                                    if !d2.is_finite() || d2.abs() <= 1e-12 {
                                        continue;
                                    }
                                    let inv_d = 1.0 / d2;
                                    let apx = rx - va[0];
                                    let apy = ry - va[1];
                                    let vv = (apx * acy - apy * acx) * inv_d;
                                    if !(0.0..=1.0).contains(&vv) {
                                        continue;
                                    }
                                    let ww = (abx * apy - aby * apx) * inv_d;
                                    if ww < 0.0 || vv + ww > 1.0 {
                                        continue;
                                    }
                                    let uu = 1.0 - vv - ww;
                                    let zz = uu * va[2] + vv * vb[2] + ww * vc[2];
                                    ray_hits.push((-zz).clamp(0.0, mesh.stock));
                                }
                                ray_hits.sort_by(f64::total_cmp);
                                let mut clean_h: Vec<f64> = Vec::with_capacity(ray_hits.len());
                                for &d in &ray_hits {
                                    if clean_h.last().is_none_or(|&prev| (d - prev).abs() > 1e-5) {
                                        clean_h.push(d);
                                    }
                                }
                                if clean_h.is_empty() || clean_h.len() % 2 != 0 {
                                    all_j_valid = false;
                                    break;
                                }
                                let mut j_ov = false;
                                for m in 0..(clean_h.len() / 2) {
                                    let lo_h = clean_h[2 * m];
                                    let hi_h = clean_h[2 * m + 1];
                                    if zb.min(hi_h) > za.max(lo_h) + 1e-6 {
                                        j_ov = true;
                                        break;
                                    }
                                }
                                if let Some(prev) = consensus_overlap {
                                    if prev != j_ov {
                                        all_j_valid = false;
                                        break;
                                    }
                                } else {
                                    consensus_overlap = Some(j_ov);
                                }
                            }
                            if !all_j_valid || consensus_overlap != Some(false) {
                                collapsed_overlaps_slab = true;
                            }
                            if collapsed_overlaps_slab {
                                break;
                            }
                        }
                        if !collapsed_overlaps_slab && cad_xy.is_none() && !coll_vert_spans.is_empty() {
                            // `coll_vert_spans` only contains vertical walls that ALREADY overlap `(za, zb)`.
                            collapsed_overlaps_slab = true;
                        }
                        let mut used_collapsed = false;
                        if collapsed_overlaps_slab {
                            if allow_superset {
                                used_collapsed = true;
                                if let Some(mut acc) = cad_xy.take() {
                                    for &(_, tb, _, _) in &coll_nv_tris {
                                        let pad_box = rect_region(tb[0] - 2e-3, tb[1] - 2e-3, tb[2] + 2e-3, tb[3] + 2e-3);
                                        if let Ok(cov) = sh_reg.intersection_unsimplified(&pad_box)
                                            && cov.area().abs() > RAW_AREA_EPS
                                            && let Ok(u) = acc.union_unsimplified(&cov)
                                        {
                                            acc = u;
                                        }
                                    }
                                    d_min = d_min.min(za);
                                    d_max = d_max.max(zb);
                                    cad_xy = Some(acc);
                                } else {
                                    d_min = za;
                                    d_max = zb;
                                    cad_xy = Some(sh_reg.clone());
                                }
                            } else {
                                diag_rotary_collapsed_tri.set(diag_rotary_collapsed_tri.get() + 1);
                                return Err(());
                            }
                        }
                        if let Some(cad_reg) = cad_xy {
                            let za_c = za.max(d_min);
                            let zb_c = zb.min(d_max);
                            if zb_c > za_c + 1e-6 && cad_reg.area().abs() > RAW_AREA_EPS {
                                return Ok(Some((cad_reg, za_c, zb_c, used_collapsed)));
                            }
                        }
                        Ok(None)
                    };

                    // Candidate order is immaterial to a positive removal proof.
                    // Index only dense flat cells. Retain all original cuts for
                    // point classification, including chord uncertainty bands.
                    let removal_bins: Vec<std::sync::OnceLock<Vec<usize>>> =
                        (0..raw_cells.len()).map(|_| Default::default()).collect();
                    let end_depth = |oi: usize| match obstacles[oi] {
                        ObsEntry::Swept(c) => c.depth_envelope().1,
                        ObsEntry::Region { d_hi, .. } => d_hi,
                        _ => f64::INFINITY,
                    };
                    let removal_candidates = |kc: usize, zb: f64| -> &[usize] {
                        if !has_obstacles {
                            return &[];
                        }
                        let ids = &cell_obs[kc];
                        if ids.len() < 32 || !top_down {
                            return ids;
                        }
                        let sorted = removal_bins[raw_cell_idx[&kc]].get_or_init(|| {
                            let mut sorted = ids.clone();
                            sorted.sort_by(|&i, &j| end_depth(j).total_cmp(&end_depth(i)));
                            sorted
                        });
                        &sorted[..sorted.partition_point(|&oi| end_depth(oi) >= zb - 1e-6)]
                    };
                    // Helper: exact 3D physical survival check at `(px, py, zp)` against `blank_sec`
                    // AND EVERY obstacle in `cell_obs[cell_k]` (`R30-P0-02`, `R30-P1-03`).
                    let pt_class_3d = |cell_k: usize, px: f64, py: f64, zp: f64| -> crate::cmd::cam_field::CutPtClass {
                        if let Some(bs) = blank_sec
                            && !bs.contains_yz(py, zp)
                        {
                            return crate::cmd::cam_field::CutPtClass::Removed;
                        }
                        pt_class_for_obstacles(removal_candidates(cell_k, zp - 1e-5), px, py, zp)
                    };

                    if attach_perf {
                        solidcraft_geom::note!("[attach-perf] raw-start cells={} elapsed_ms={}", raw_cells.len(), attach_t0.elapsed().as_millis());
                    }
                    // Step 1: Build certified inner graph `S_inner ⊆ S_true` and flood-fill!
                    let Ok(inner_g) = build_and_flood(&raw_cells, &raw_cell_idx, SliceBound::InnerCertified, true, &mut stats) else {
                        return Attachment::Indeterminate(
                            "certified inner raw connectivity graph exceeded budget".to_string(),
                        );
                    };
                    let mut r_pts_buf: Vec<[f64; 2]> = Vec::new();

                    if attach_perf {
                        solidcraft_geom::note!(
                            "[attach-perf] inner-done nodes={} elapsed_ms={} total_differences={} total_reused_sweeps={}",
                            inner_g.lo.len(), attach_t0.elapsed().as_millis(),
                            subtractions.load(std::sync::atomic::Ordering::Relaxed),
                            reused_sweeps.load(std::sync::atomic::Ordering::Relaxed)
                        );
                    }
                    // R30-P0-02 & R31-P1-04: Build `outer_g` whenever curved/oblique/blank bounds can
                    // differ OR when any unanchored `inner_g` node has an open portal leaving `raw_cells`
                    // (so narrow outside-CAD raw corridors are traced before ever claiming definite `Detached`!).
                    let mut any_inner_open_frontier = false;
                    let mut tmp_sc: Vec<(f64, f64)> = Vec::new();
                    for u in 0..inner_g.lo.len() {
                        if inner_g.anchored[u] {
                            continue;
                        }
                        let kc = inner_g.cell[u];
                        let (ci, cj) = (kc % nx, kc / nx);
                        let nbs = [
                            (ci > 0).then(|| (kc - 1, 0u8)),
                            (ci + 1 < nx).then(|| (kc + 1, 1u8)),
                            (cj > 0).then(|| (kc - nx, 2u8)),
                            (cj + 1 < ny).then(|| (kc + nx, 3u8)),
                        ];
                        for (nb, side) in nbs.into_iter().flatten() {
                            if !raw_cell_idx.contains_key(&nb) && cell_has_raw_stock[nb] {
                                side_contacts(&inner_g.shape[u], side, &mut tmp_sc);
                                if !tmp_sc.is_empty() {
                                    any_inner_open_frontier = true;
                                    break;
                                }
                            }
                        }
                        if any_inner_open_frontier {
                            break;
                        }
                    }
                    let needs_outer_graph = blank_sec.is_some()
                        || any_inner_open_frontier
                        || inspect_cells.iter().any(|&kc| has_obstacles && !cell_obs[kc].is_empty());

                    let mut outer_cells: Vec<usize> = raw_cells.clone();
                    let mut outer_cell_idx: std::collections::HashMap<usize, usize> = raw_cell_idx.clone();
                    let mut outer_truncated = false;
                    let outer_g_opt = if needs_outer_graph {
                        let Ok(mut og) = build_and_flood(&outer_cells, &outer_cell_idx, SliceBound::OuterSurvivor, false, &mut stats) else {
                            return Attachment::Indeterminate(
                                "outer raw survivor discovery graph exceeded budget".to_string(),
                            );
                        };
                        // R31-P1-04: Lazily expand `outer_g` across reachable outside-CAD raw portals
                        // until every unanchored outer component closes or reaches an anchor (capped at
                        // 512 extra waste cells; sets `outer_truncated = true` -> fail-closed Indeterminate!).
                        const MAX_OUTER_EXTRA: usize = 512;
                        let base_len = outer_cells.len();
                        let mut frontier: Vec<usize> = Vec::new();
                        let mut frontier_seen = std::collections::HashSet::new();
                        let mut first_new = 0;
                        let mut f_sc: Vec<(f64, f64)> = Vec::new();
                        loop {
                            frontier.clear();
                            // Previously visited portals either led into the
                            // graph already or were added on the previous pass.
                            // Flooding can only *increase* the anchored set.
                            for u in first_new..og.lo.len() {
                                if og.anchored[u] {
                                    continue;
                                }
                                let kc = og.cell[u];
                                let (ci, cj) = (kc % nx, kc / nx);
                                let nbs = [
                                    (ci > 0).then(|| (kc - 1, 0u8)),
                                    (ci + 1 < nx).then(|| (kc + 1, 1u8)),
                                    (cj > 0).then(|| (kc - nx, 2u8)),
                                    (cj + 1 < ny).then(|| (kc + nx, 3u8)),
                                ];
                                for (nb, side) in nbs.into_iter().flatten() {
                                    if !outer_cell_idx.contains_key(&nb)
                                        && cell_has_raw_stock[nb]
                                        && !frontier_seen.contains(&nb)
                                    {
                                        side_contacts(&og.shape[u], side, &mut f_sc);
                                        if !f_sc.is_empty() {
                                            frontier_seen.insert(nb);
                                            frontier.push(nb);
                                        }
                                    }
                                }
                            }
                            if frontier.is_empty() {
                                break;
                            }
                            if (outer_cells.len() - base_len) + frontier.len() > MAX_OUTER_EXTRA {
                                outer_truncated = true;
                                break;
                            }
                            first_new = og.lo.len();
                            let prev_len = outer_cells.len();
                            for nb in frontier.drain(..) {
                                let idx = outer_cells.len();
                                outer_cell_idx.insert(nb, idx);
                                outer_cells.push(nb);
                            }
                            if append_cells_to_graph(&mut og, &outer_cells[prev_len..], SliceBound::OuterSurvivor, false, &mut stats).is_err() {
                                outer_truncated = true;
                                break;
                            }
                            flood_raw_graph(&mut og, &outer_cell_idx, SliceBound::OuterSurvivor);
                        }
                        if attach_perf {
                            solidcraft_geom::note!(
                                "[attach-perf] outer-done nodes={} elapsed_ms={} total_differences={} total_reused_sweeps={}",
                                og.lo.len(), attach_t0.elapsed().as_millis(),
                                subtractions.load(std::sync::atomic::Ordering::Relaxed),
                                reused_sweeps.load(std::sync::atomic::Ordering::Relaxed)
                            );
                        }
                        Some(og)
                    } else {
                        None
                    };

                    let mut inner_pcs_buf: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
                        // Step B1: Certified complete removal of `cand × [za_c, zb_c]` by ANY SINGLE active obstacle!
                        let flip_y_region = |reg: &Region| -> Region {
                            let loops = reg
                                .loops()
                                .iter()
                                .map(|lp| lp.iter().rev().map(|pt| P2::new(pt.x, -pt.y)).collect())
                                .collect();
                            Region::new(loops)
                        };
                        let certified_removed_by_single_obs = |kc: usize, za_c: f64, zb_c: f64, cand: &Region, pcs_buf: &mut Vec<([f64; 2], [f64; 2], f64)>| -> std::result::Result<bool, &'static str> {
                            if !has_obstacles {
                                return Ok(false);
                            }
                            let Some(bb) = cand.bounds() else { return Ok(false) };
                            let mut clip_cover = None;
                            for &oi in removal_candidates(kc, zb_c) {
                                match obstacles[oi] {
                                    ObsEntry::Swept(cut) => {
                                        let (d_lo, d_hi) = cut.depth_envelope();
                                        if d_lo > za_c + 1e-6 || d_hi < zb_c - 1e-6 {
                                            continue;
                                        }
                                        // A single obstacle must contain the WHOLE candidate.
                                        // Reject by its largest possible XY envelope before
                                        // slicing. Check the clip only after capsule coverage.
                                        let r = cut.radius + cut.chord_err.max(0.0) + 1e-5;
                                        if bb.min.x < cut.a[0].min(cut.b[0]) - r
                                            || bb.max.x > cut.a[0].max(cut.b[0]) + r
                                            || bb.min.y < cut.a[1].min(cut.b[1]) - r
                                            || bb.max.y > cut.a[1].max(cut.b[1]) + r
                                        {
                                            continue;
                                        }
                                        pcs_buf.clear();
                                        if cut.try_slice_slab_inner_pieces(za_c, zb_c, pcs_buf).is_err() {
                                            if cut.clip_idx.is_some_and(|ci| !field.clip_regions.get(ci)
                                                .is_some_and(|cr| poly_covered_by_region_f64(cand, cr)))
                                            {
                                                continue;
                                            }
                                            return Err("inner swept slab subdivision exceeded budget");
                                        }
                                        for &(p0, p1, r_min) in pcs_buf.iter() {
                                            if r_min <= 1e-6 {
                                                continue;
                                            }
                                            let mut has_verts = false;
                                            let mut all_inside = true;
                                            for lp in cand.loops() {
                                                for v in lp {
                                                    has_verts = true;
                                                    if pt_seg_dist([v.x, v.y], p0, p1) > r_min + 1e-9 {
                                                        all_inside = false;
                                                        break;
                                                    }
                                                }
                                                if !all_inside {
                                                    break;
                                                }
                                            }
                                            if has_verts && all_inside {
                                                if let Some(ci) = cut.clip_idx {
                                                    let Some(cr) = field.clip_regions.get(ci) else { continue };
                                                    if !matches!(clip_cover, Some((prev, _)) if prev == ci) {
                                                        let covered = clip_bands[ci].uniform([bb.min.x, bb.min.y, bb.max.x, bb.max.y])
                                                            .unwrap_or_else(|| poly_covered_by_region_f64(cand, cr));
                                                        clip_cover = Some((ci, covered));
                                                    }
                                                    if clip_cover != Some((ci, true)) {
                                                        continue;
                                                    }
                                                }
                                                return Ok(true);
                                            }
                                        }
                                    }
                                    ObsEntry::Region { idx, d_lo, d_hi } => {
                                        if d_lo <= za_c + 1e-6
                                            && d_hi >= zb_c - 1e-6
                                            && region_bands[idx].uniform([bb.min.x, bb.min.y, bb.max.x, bb.max.y])
                                                .unwrap_or_else(|| poly_covered_by_region_f64(cand, &field.subcell_regions[idx].0))
                                        {
                                            return Ok(true);
                                        }
                                    }
                                    ObsEntry::Oblique(oc) if oc.sin_d.abs() <= 1e-9 && oc.cos_d.abs() > 1e-6 => {
                                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                                        let (z_src_lo, z_src_hi) = if oc.cos_d > 0.0 {
                                            (za_c, zb_c)
                                        } else {
                                            (2.0 * oc.axis_depth - zb_c, 2.0 * oc.axis_depth - za_c)
                                        };
                                        if d_lo > z_src_lo + 1e-6 || d_hi < z_src_hi - 1e-6 {
                                            continue;
                                        }
                                        let flip_y = oc.cos_d < 0.0;
                                        if let Some(ci) = oc.cut.clip_idx {
                                            let Some(cr) = field.clip_regions.get(ci) else { continue };
                                            let cand_src = if flip_y { Some(flip_y_region(cand)) } else { None };
                                            if !poly_covered_by_region_f64(cand_src.as_ref().unwrap_or(cand), cr) {
                                                continue;
                                            }
                                        }
                                        pcs_buf.clear();
                                        if oc.cut.try_slice_slab_inner_pieces(z_src_lo, z_src_hi, pcs_buf).is_err() {
                                            return Err("inner oblique swept slab subdivision exceeded budget");
                                        }
                                        for &(p0, p1, r_min) in pcs_buf.iter() {
                                            if r_min <= 1e-6 {
                                                continue;
                                            }
                                            let mut has_verts = false;
                                            let mut all_inside = true;
                                            for lp in cand.loops() {
                                                for v in lp {
                                                    has_verts = true;
                                                    let y_src = if flip_y { -v.y } else { v.y };
                                                    if pt_seg_dist([v.x, y_src], p0, p1) > r_min + 1e-9 {
                                                        all_inside = false;
                                                        break;
                                                    }
                                                }
                                                if !all_inside {
                                                    break;
                                                }
                                            }
                                            if has_verts && all_inside {
                                                return Ok(true);
                                            }
                                        }
                                    }
                                    ObsEntry::Oblique(oc)
                                        if oc.cut.is_exact_const()
                                            && oc.cut.clip_idx.is_none()
                                            && oc.cut.arc.is_none()
                                            && oc.cut.chord_err <= 1e-9 =>
                                    {
                                        let mut has_verts = false;
                                        let mut all_in = true;
                                        'obl_chk: for lp in cand.loops() {
                                            for v in lp {
                                                has_verts = true;
                                                for zp in [za_c, zb_c] {
                                                    let y_src = v.y * oc.cos_d + (zp - oc.axis_depth) * oc.sin_d;
                                                    let d_src = oc.axis_depth + (zp - oc.axis_depth) * oc.cos_d - v.y * oc.sin_d;
                                                    if !oc.cut.exact_contains_3d_pt(v.x, y_src, d_src) {
                                                        all_in = false;
                                                        break 'obl_chk;
                                                    }
                                                }
                                            }
                                        }
                                        if has_verts && all_in {
                                            return Ok(true);
                                        }
                                    }
                                    ObsEntry::ObliqueRegion(idx) => {
                                        let oreg = &field.oblique_regions[idx];
                                        if oreg.sin_d.abs() <= 1e-9 && oreg.cos_d.abs() > 1e-6 {
                                            let (z_src_lo, z_src_hi) = if oreg.cos_d > 0.0 {
                                                (za_c, zb_c)
                                            } else {
                                                (2.0 * oreg.axis_depth - zb_c, 2.0 * oreg.axis_depth - za_c)
                                            };
                                            if oreg.d_lo <= z_src_lo + 1e-6 && oreg.d_hi >= z_src_hi - 1e-6 {
                                                let cand_src = if oreg.cos_d < 0.0 { Some(flip_y_region(cand)) } else { None };
                                                if poly_covered_by_region_f64(cand_src.as_ref().unwrap_or(cand), &oreg.region) {
                                                    return Ok(true);
                                                }
                                            }
                                        } else if let Some(bb) = cand.bounds() {
                                            let mut ys_min = f64::INFINITY;
                                            let mut ys_max = f64::NEG_INFINITY;
                                            let mut ds_min = f64::INFINITY;
                                            let mut ds_max = f64::NEG_INFINITY;
                                            for py in [bb.min.y, bb.max.y] {
                                                for zp in [za_c, zb_c] {
                                                    let ys = py * oreg.cos_d + (zp - oreg.axis_depth) * oreg.sin_d;
                                                    let ds = oreg.axis_depth + (zp - oreg.axis_depth) * oreg.cos_d - py * oreg.sin_d;
                                                    ys_min = ys_min.min(ys);
                                                    ys_max = ys_max.max(ys);
                                                    ds_min = ds_min.min(ds);
                                                    ds_max = ds_max.max(ds);
                                                }
                                            }
                                            if ds_min >= oreg.d_lo + 1e-6
                                                && ds_max <= oreg.d_hi - 1e-6
                                                && crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                                    &oreg.region,
                                                    bb.min.x,
                                                    ys_min,
                                                    bb.max.x,
                                                    ys_max,
                                                )
                                            {
                                                return Ok(true);
                                            }
                                        }
                                    }
                                    _ => {}
                                }
                            }
                            Ok(false)
                        };

                        // Fix C: Multi-obstacle removal cover via exact-coverage bisection (depth <= 5).
                        // Cleanly discharges measure-zero tangent seams between touching cuts (e.g.
                        // two R3 sweeps 6.000 mm apart exposed by `-CLIPPER_QUANT_EPS` in `S_outer`)
                        // while NEVER discharging any real surviving pin/strip (> 1e-8 mm)!
                        let certified_removed_by_obs_cover = |kc: usize, za_c: f64, zb_c: f64, cand: &Region, pcs_buf: &mut Vec<([f64; 2], [f64; 2], f64)>| -> std::result::Result<bool, &'static str> {
                            if certified_removed_by_single_obs(kc, za_c, zb_c, cand, pcs_buf)? {
                                return Ok(true);
                            }
                            let mut stack: Vec<(Region, u8)> = vec![(cand.clone(), 0)];
                            let mut pops = 0usize;
                            while let Some((piece, depth)) = stack.pop() {
                                pops += 1;
                                if pops > 96 {
                                    return Ok(false);
                                }
                                if piece.area().abs() <= RAW_AREA_EPS {
                                    continue;
                                }
                                if pops > 1 && certified_removed_by_single_obs(kc, za_c, zb_c, &piece, pcs_buf)? {
                                    continue;
                                }
                                if depth >= 5 {
                                    return Ok(false);
                                }
                                let Some(bb) = piece.bounds() else { continue };
                                let dx = bb.max.x - bb.min.x;
                                let dy = bb.max.y - bb.min.y;
                                if dx.max(dy) <= 0.002 + 1e-6 {
                                    return Ok(false);
                                }
                                let try_axis_split = |split_x: bool| -> Option<(Region, Region)> {
                                    let coord = if split_x {
                                        0.5 * (bb.min.x + bb.max.x)
                                    } else {
                                        0.5 * (bb.min.y + bb.max.y)
                                    };
                                    // R39-P0-02: Prefer exact unquantized f64 half-plane split (ZERO
                                    // Clipper2 rounding loss on diagonal edges!), and ALWAYS certify
                                    // `piece ⊆ pa ∪ pb` directly against the unsimplified children via
                                    // `poly_covered_by_pair_f64` (NEVER simplified Clipper2 `union`!).
                                    if let Some((pa, pb)) = split_single_loop_halfplane_f64(&piece, split_x, coord)
                                        && poly_covered_by_pair_f64(&piece, &pa, &pb)
                                    {
                                        return Some((pa, pb));
                                    }
                                    let (box_a, box_b) = if split_x {
                                        let mx_q = (coord * 1000.0).round() * 1e-3;
                                        if mx_q <= bb.min.x + 1e-6 || mx_q >= bb.max.x - 1e-6 {
                                            return None;
                                        }
                                        (
                                            rect_region(bb.min.x - 1e-3, bb.min.y - 1e-3, mx_q + 1e-3, bb.max.y + 1e-3),
                                            rect_region(mx_q - 1e-3, bb.min.y - 1e-3, bb.max.x + 1e-3, bb.max.y + 1e-3),
                                        )
                                    } else {
                                        let my_q = (coord * 1000.0).round() * 1e-3;
                                        if my_q <= bb.min.y + 1e-6 || my_q >= bb.max.y - 1e-6 {
                                            return None;
                                        }
                                        (
                                            rect_region(bb.min.x - 1e-3, bb.min.y - 1e-3, bb.max.x + 1e-3, my_q + 1e-3),
                                            rect_region(bb.min.x - 1e-3, my_q - 1e-3, bb.max.x + 1e-3, bb.max.y + 1e-3),
                                        )
                                    };
                                    let pa = piece.intersection_unsimplified(&box_a).ok()?;
                                    let pb = piece.intersection_unsimplified(&box_b).ok()?;
                                    if !poly_covered_by_pair_f64(&piece, &pa, &pb) {
                                        return None;
                                    }
                                    Some((pa, pb))
                                };
                                // Check if splitting along the shorter axis (e.g. X=0 on a tall skinny
                                // tangent strip `[-0.002, +0.002] x [0, 0.5]`) immediately discharges
                                // both halves; otherwise alternate X/Y across bisection depths!
                                let short_x = dx < dy;
                                if let Some((sa, sb)) = try_axis_split(short_x)
                                    && certified_removed_by_single_obs(kc, za_c, zb_c, &sa, pcs_buf)?
                                    && certified_removed_by_single_obs(kc, za_c, zb_c, &sb, pcs_buf)?
                                {
                                    continue;
                                }
                                let primary_x = if depth % 2 == 0 { dx >= dy } else { dx < dy };
                                let Some((pa, pb)) = try_axis_split(primary_x).or_else(|| try_axis_split(!primary_x)) else {
                                    return Ok(false);
                                };
                                let Ok(pa_subs) = try_split_region_components(&pa) else { return Err("orphaned hole loop during removal cover split") };
                                let Ok(pb_subs) = try_split_region_components(&pb) else { return Err("orphaned hole loop during removal cover split") };
                                for sub in pa_subs {
                                    if sub.area().abs() > RAW_AREA_EPS {
                                        stack.push((sub, depth + 1));
                                    }
                                }
                                for sub in pb_subs {
                                    if sub.area().abs() > RAW_AREA_EPS {
                                        stack.push((sub, depth + 1));
                                    }
                                }
                            }
                            Ok(true)
                        };

                    // On tessellated curved rotary STEP meshes (chord tolerance half-cell, up to 0.25 mm),
                    // circular toolpaths can shave off an isolated sub-chord (<0.02mm) triangle
                    // corner along a hole wall even while the solid component is massively anchored
                    // in the 3D eroded graph. Never mistake a <0.02mm chord shaving for part release!
                    let is_rotary_chord_shaving = |reg: &Region, z0: f64, z1: f64| -> bool {
                        if rotary_mesh.is_none() || eroded_stock_nodes.is_empty() {
                            return false;
                        }
                        if (z1 - z0) > 0.05 || reg.area().abs() > 1e-4 {
                            return false;
                        }
                        let Some(bb) = reg.bounds() else { return false };
                        (bb.max.x - bb.min.x) <= 0.02 && (bb.max.y - bb.min.y) <= 0.02
                    };
                    // Check A: Inspect EVERY unanchored `S_inner` component in `inspect_set`
                    // (R30-P0-04: ZERO per-cell `1e-4 mm²` area exemption — `1e-10` degeneracy floor only;
                    //  R30-P1-01: when `outer_g` exists, emit definite `Detached` ONLY if ALSO unanchored
                    //  in `outer_g`; when bounds disagree, record `Indeterminate`!).
                    for u in 0..inner_g.lo.len() {
                        if inner_g.anchored[u] {
                            continue;
                        }
                        let kc = inner_g.cell[u];
                        if !inspect_set.contains(&kc) {
                            continue;
                        }
                        let za = inner_g.lo[u];
                        let zb = inner_g.hi[u];
                        let sh_reg = shape_to_region(&inner_g.shape[u]);
                        if is_rotary_chord_shaving(&sh_reg, za, zb) {
                            continue;
                        }
                        if matches!(certified_removed_by_obs_cover(kc, za, zb, &sh_reg, &mut inner_pcs_buf), Ok(true)) {
                            continue;
                        }
                        let mut has_cad_material = false;
                        if let Some(t_xy) = target_xy {
                            if let Some(rb) = sh_reg.bounds()
                                && crate::cmd::cam_stock::region_strictly_disjoint_from_box_exact(
                                    t_xy, rb.min.x, rb.min.y, rb.max.x, rb.max.y,
                                )
                            {
                                // strictly disjoint from target XY
                            } else if let Some(rb) = sh_reg.bounds()
                                && crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                    t_xy, rb.min.x, rb.min.y, rb.max.x, rb.max.y,
                                )
                            {
                                if sh_reg.area().abs() > RAW_AREA_EPS {
                                    has_cad_material = true;
                                } else if region_overlaps_region_interior_f64(&sh_reg, t_xy) {
                                    diag_flat_collapsed_cad.set(diag_flat_collapsed_cad.get() + 1);
                                    if first_indeterminate.is_none() {
                                        first_indeterminate = Some(
                                            "flat inner raw CAD overlap collapsed under micron quantization".to_string(),
                                        );
                                    }
                                }
                            } else {
                                let Ok(inter) = sh_reg.intersection(t_xy) else {
                                    return Attachment::Indeterminate(
                                        "2D intersection failed during inner raw verification".to_string(),
                                    );
                                };
                                if inter.area().abs() > RAW_AREA_EPS {
                                    has_cad_material = true;
                                } else if region_overlaps_region_interior_f64(&sh_reg, t_xy) {
                                    diag_flat_collapsed_cad.set(diag_flat_collapsed_cad.get() + 1);
                                    if first_indeterminate.is_none() {
                                        first_indeterminate = Some(
                                            "flat inner raw CAD overlap collapsed under micron quantization".to_string(),
                                        );
                                    }
                                }
                            }
                        } else if has_witnesses {
                            if is_rotary_chord_shaving(&sh_reg, za, zb) {
                                continue;
                            }
                            match rotary_overlap_regions(kc, &sh_reg, za, zb, false, &diag_rotary_collapsed_tri) {
                                Ok(Some((cad_reg, za_cad, zb_cad, _))) => {
                                    let Some(mesh) = rotary_mesh else { continue };
                                    region_witness_points(&cad_reg, true, &mut r_pts_buf);
                                    let zm = 0.5 * (za_cad + zb_cad);
                                    let z_eps = (1e-4_f64).min(0.25 * (zb_cad - za_cad));
                                    let z_probes = [za_cad + z_eps, zm, zb_cad - z_eps];
                                    let prism_has_wall = mesh.any_tri_intersects_prism(
                                        kc,
                                        this_mc,
                                        &cad_reg,
                                        za_cad,
                                        zb_cad,
                                        Some(&mut r_pts_buf),
                                    );
                                    let mut found_3d = false;
                                    let mut any_err = false;
                                    'rot_a: for &[px, py] in r_pts_buf.iter() {
                                        for &zp in &z_probes {
                                            match mesh.point_3d_in_comp(kc, this_mc, px, py, zp) {
                                                Ok(Some([rx, ry])) => {
                                                    if cad_reg.contains(P2::new(rx, ry)) {
                                                        match pt_class_3d(kc, rx, ry, zp) {
                                                            crate::cmd::cam_field::CutPtClass::Survives => {
                                                                found_3d = true;
                                                                break 'rot_a;
                                                            }
                                                            crate::cmd::cam_field::CutPtClass::Unknown => any_err = true,
                                                            crate::cmd::cam_field::CutPtClass::Removed => {}
                                                        }
                                                    }
                                                }
                                                Ok(None) => {}
                                                Err(()) => any_err = true,
                                            }
                                        }
                                    }
                                    if found_3d {
                                        has_cad_material = true;
                                    } else if any_err || prism_has_wall {
                                        if first_indeterminate.is_none() {
                                            first_indeterminate = Some(
                                                "rotary inner raw 3D membership was ambiguous or crossed a vertical wall".to_string(),
                                            );
                                        }
                                    }
                                }
                                Ok(None) => {}
                                Err(()) => {
                                    let anchored_in_outer_err = if let Some(ref og) = outer_g_opt {
                                        let rci = outer_cell_idx[&kc];
                                        (og.cell_start[rci]..og.cell_start[rci + 1]).any(|ov| {
                                            og.anchored[ov]
                                                && og.hi[ov] >= za - 1e-5
                                                && og.lo[ov] <= zb + 1e-5
                                                && comp_shapes_overlap(&og.shape[ov], &inner_g.shape[u])
                                        })
                                    } else {
                                        false
                                    };
                                    if !anchored_in_outer_err && first_indeterminate.is_none() {
                                        first_indeterminate = Some(
                                            "rotary inner raw attribution failed or was ambiguous".to_string(),
                                        );
                                    }
                                }
                            }
                        }
                        if has_cad_material {
                            let anchored_in_outer = if let Some(ref og) = outer_g_opt {
                                let rci = outer_cell_idx[&kc];
                                (og.cell_start[rci]..og.cell_start[rci + 1]).any(|ov| {
                                    og.anchored[ov]
                                        && og.hi[ov] >= za - 1e-5
                                        && og.lo[ov] <= zb + 1e-5
                                        && comp_shapes_overlap(&og.shape[ov], &inner_g.shape[u])
                                })
                            } else {
                                false
                            };
                            if !anchored_in_outer {
                                if outer_truncated {
                                    if first_indeterminate.is_none() {
                                        first_indeterminate = Some(
                                            "outer raw connectivity search truncated outside intended CAD footprint".to_string(),
                                        );
                                    }
                                    continue;
                                }
                                if let Some(st) = stats.as_deref_mut() {
                                    st.unwitnessed_components_entered += diag_unwitnessed_entered.get();
                                    st.outward_inner_portals_tested += diag_outward_tested.get();
                                    st.outward_inner_portals_rejected += diag_outward_rejected.get();
                                    st.oblique_arc_obstacles_processed += diag_oblique_arcs.get();
                                    st.oblique_arc_eroded_applied += diag_oblique_arcs_eroded.get();
                                    st.oblique_arc_inner_applied += diag_oblique_arcs_inner.get();
                                    st.oblique_arc_outer_applied += diag_oblique_arcs_outer.get();
                                    st.partial_obs_recovered += diag_partial_obs_recovered.get();
                    st.orth_flat_obs_recovered += diag_orth_flat_obs_recovered.get();
                    st.orth_reg_obs_recovered += diag_orth_reg_obs_recovered.get();
                    st.gen_quad_obs_recovered += diag_gen_quad_obs_recovered.get();
                    st.stationary_ball_obs_recovered += diag_stationary_ball_obs_recovered.get();
                                    st.rotary_collapsed_tri_rejected += diag_rotary_collapsed_tri.get();
                                    st.flat_collapsed_cad_rejected += diag_flat_collapsed_cad.get();
                                    st.vertical_landing_rejected += diag_vertical_landing_rejected.get();
                                    st.step_m_seam_void_rejected += diag_step_m_seam_void_rejected.get();
                                }
                                return Attachment::Detached;
                            }
                            if first_indeterminate.is_none() {
                                first_indeterminate = Some(
                                    "certified inner stock is disconnected while outer stock bound remains connected".to_string(),
                                );
                            }
                        }
                    }

                    // Check B: Full Two-Bound Residual Verification on `outer_g` (`R30-P0-01/02/03`,
                    // `R30-P1-02/03`). ZERO wholesale `outer_direct_inner` / `v_stack` / 1-hop clearance!
                    if let Some(outer_g) = outer_g_opt {

                        // Helper: exact Minkowski sum `Minkowski(reg, segment(0, (dx, dy)))` formed by
                        // R37-P1-03: Exact unquantized swept corridor pieces (`reg`, `shifted`, and
                        // every non-degenerate edge parallelogram `[p, q, q+d, p+d]`) with ZERO
                        // Clipper2 Boolean union or simplification loss!
                        let swept_pieces_exact = |reg: &Region, shifted: &Region, dx: f64, dy: f64| -> Vec<Region> {
                            let mut pcs = Vec::with_capacity(8);
                            pcs.push(reg.clone());
                            pcs.push(shifted.clone());
                            for lp in reg.loops() {
                                let n = lp.len();
                                if n < 2 {
                                    continue;
                                }
                                for idx in 0..n {
                                    let p = lp[idx];
                                    let q = lp[(idx + 1) % n];
                                    let area2 = (q.x - p.x) * dy - (q.y - p.y) * dx;
                                    if area2.abs() <= 1e-12 {
                                        continue;
                                    }
                                    let mut quad = vec![
                                        P2::new(p.x, p.y),
                                        P2::new(q.x, q.y),
                                        P2::new(q.x + dx, q.y + dy),
                                        P2::new(p.x + dx, p.y + dy),
                                    ];
                                    if area2 < 0.0 {
                                        quad.reverse();
                                    }
                                    pcs.push(Region::new(vec![quad]));
                                }
                            }
                            pcs
                        };

                        let translate_region = |reg: &Region, dx: f64, dy: f64| -> Region {
                            Region::new(
                                reg.loops()
                                    .iter()
                                    .map(|lp| lp.iter().map(|p| P2::new(p.x + dx, p.y + dy)).collect())
                                    .collect(),
                            )
                        };

                        // Exact analytical piecewise-linear Voronoi directional-derivative certificate
                        // (`R30-P0-01`): returns `true` IFF `(x - proj_{AB}(x)) · v >= 1e-7` for EVERY
                        // point `x ∈ u_comp`, which by convexity of `dist(·, AB)` mathematically proves
                        // `dist(x + t*v, AB) >= dist(x, AB)` for ALL `t >= 0` and ALL `x ∈ u_comp`!
                        let capsule_monotone_along = |reg: &Region, a: [f64; 2], b: [f64; 2], v: [f64; 2]| -> bool {
                            let dx = b[0] - a[0];
                            let dy = b[1] - a[1];
                            let l2 = dx * dx + dy * dy;
                            let eval_h = |px: f64, py: f64| -> f64 {
                                let t = if l2 > 0.0 {
                                    (((px - a[0]) * dx + (py - a[1]) * dy) / l2).clamp(0.0, 1.0)
                                } else {
                                    0.0
                                };
                                let qx = a[0] + dx * t;
                                let qy = a[1] + dy * t;
                                (px - qx) * v[0] + (py - qy) * v[1]
                            };
                            let mut any_v = false;
                            for lp in reg.loops() {
                                let n = lp.len();
                                for idx in 0..n {
                                    any_v = true;
                                    let p = lp[idx];
                                    if eval_h(p.x, p.y) < -1e-9 {
                                        return false;
                                    }
                                    if l2 > 0.0 && n >= 2 {
                                        let q = lp[(idx + 1) % n];
                                        for anchor in [a, b] {
                                            let f0 = (p.x - anchor[0]) * dx + (p.y - anchor[1]) * dy;
                                            let f1 = (q.x - anchor[0]) * dx + (q.y - anchor[1]) * dy;
                                            if (f0 < 0.0 && f1 > 0.0) || (f0 > 0.0 && f1 < 0.0) {
                                                let s = f0 / (f0 - f1);
                                                let mx = p.x + (q.x - p.x) * s;
                                                let my = p.y + (q.y - p.y) * s;
                                                if eval_h(mx, my) < -1e-9 {
                                                    return false;
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                            any_v
                        };

                        // Helper: collect exact guaranteed anchored `inner_g` region covering ALL `z ∈ [z_lo, z_hi]`
                        // in `cell_k`. When `cell_k` has finer or offset Z-breakpoints splitting `[z_lo, z_hi]` into
                        // multiple slabs, intersects the anchored union of each sub-slab (100% sound!).
                        // R40-P0-03: Preserve exact original anchored polygons with ZERO simplifying
                        // `union` / `intersection`! When only one Z-subinterval exists (99%+ of cells),
                        // returns the exact unmodified shapes; across multiple Z-subintervals, uses
                        // `intersection_unsimplified` AND certifies every output piece against the
                        // exact originals via `poly_covered_by_region_f64` (never enlarging area!).
                        let inner_anchored_pieces_in_cell = |cell_k: usize, z_lo: f64, z_hi: f64| -> Option<Vec<Region>> {
                            let &rci = raw_cell_idx.get(&cell_k)?;
                            let start = inner_g.cell_start[rci];
                            let end = inner_g.cell_start[rci + 1];
                            let mut z_pts: Vec<f64> = vec![z_lo, z_hi];
                            let z_range = z_candidates(
                                &inner_g.lo,
                                &inner_g.hi,
                                start,
                                end,
                                inner_g.cell_z_sorted[rci],
                                z_lo + 1e-5,
                                z_hi - 1e-5,
                            );
                            for iv in z_range.clone() {
                                if inner_g.anchored[iv]
                                    && inner_g.hi[iv] > z_lo + 1e-5
                                    && inner_g.lo[iv] < z_hi - 1e-5
                                {
                                    if inner_g.lo[iv] > z_lo + 1e-5 && inner_g.lo[iv] < z_hi - 1e-5 {
                                        z_pts.push(inner_g.lo[iv]);
                                    }
                                    if inner_g.hi[iv] > z_lo + 1e-5 && inner_g.hi[iv] < z_hi - 1e-5 {
                                        z_pts.push(inner_g.hi[iv]);
                                    }
                                }
                            }
                            z_pts.sort_by(f64::total_cmp);
                            z_pts.dedup_by(|a, b| (*a - *b).abs() <= 1e-5);
                            let mut overall: Option<Vec<Region>> = None;
                            for w in z_pts.windows(2) {
                                let (sa, sb) = (w[0], w[1]);
                                if sb - sa <= 1e-5 {
                                    continue;
                                }
                                let mut sub_pcs: Vec<Region> = Vec::new();
                                for iv in z_candidates(
                                    &inner_g.lo,
                                    &inner_g.hi,
                                    z_range.start,
                                    z_range.end,
                                    inner_g.cell_z_sorted[rci],
                                    sb - 1e-5,
                                    sa + 1e-5,
                                ) {
                                    if inner_g.anchored[iv]
                                        && inner_g.lo[iv] <= sa + 1e-5
                                        && inner_g.hi[iv] >= sb - 1e-5
                                    {
                                        let r = shape_to_region(&inner_g.shape[iv]);
                                        if !r.is_empty() {
                                            sub_pcs.push(r);
                                        }
                                    }
                                }
                                if sub_pcs.is_empty() {
                                    return None;
                                }
                                overall = match overall {
                                    None => Some(sub_pcs),
                                    Some(prev_pcs) if same_regions(&prev_pcs, &sub_pcs) => Some(prev_pcs),
                                    Some(prev_pcs) => {
                                        let mut next_pcs: Vec<Region> = Vec::new();
                                        for a_r in &prev_pcs {
                                            for b_r in &sub_pcs {
                                                let inter = a_r.intersection_unsimplified(b_r).ok()?;
                                                if inter.area().abs() <= 1e-10 {
                                                    continue;
                                                }
                                                let comps = try_split_region_components(&inter).ok()?;
                                                for comp in comps {
                                                    if comp.area().abs() <= 1e-10 {
                                                        continue;
                                                    }
                                                    if poly_covered_by_region_f64(&comp, a_r)
                                                        && poly_covered_by_region_f64(&comp, b_r)
                                                    {
                                                        next_pcs.push(comp);
                                                    } else if let Ok(shrunk) = comp.try_inflate(-CLIPPER_QUANT_EPS) {
                                                        if let Ok(s_comps) = try_split_region_components(&shrunk) {
                                                            for sc in s_comps {
                                                                if sc.area().abs() > 1e-10
                                                                    && poly_covered_by_region_f64(&sc, a_r)
                                                                    && poly_covered_by_region_f64(&sc, b_r)
                                                                {
                                                                    next_pcs.push(sc);
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                        if next_pcs.is_empty() {
                                            return None;
                                        }
                                        Some(next_pcs)
                                    }
                                };
                            }
                            overall
                        };

                        // R31-P0-01: Authoritative continuous surviving stock-domain check across
                        // `stock_after` (including `split_intervals` / `non_disc_intervals`) so Step M
                        // can NEVER jump across an internal stock void absent from the obstacle list!
                        let cell_has_continuous_stock = |cell_k: usize, z0: f64, z1: f64| -> bool {
                            let mut covered = false;
                            stock_after.for_each_non_disc_cell_interval(cell_k, |lo, hi| {
                                if hi - lo > MAT_MIN_MM && lo <= z0 + 1e-5 && hi >= z1 - 1e-5 {
                                    covered = true;
                                }
                            });
                            covered
                        };

                        let check_b_t0 = std::time::Instant::now();
                        if attach_perf {
                            solidcraft_geom::note!(
                                "[attach-perf] check-b-start outer_nodes={} inspect_cells={} elapsed_ms={}",
                                outer_g.lo.len(),
                                inspect_set.len(),
                                attach_t0.elapsed().as_millis()
                            );
                        }
                        // The graph appends one contiguous range per cell. Keep its
                        // order for deterministic diagnostics and first-detached priority.
                        let check_cells: Vec<usize> = outer_cells.iter().enumerate()
                            .filter_map(|(i, kc)| (inspect_set.contains(kc)
                                && outer_g.cell_start[i] < outer_g.cell_start[i + 1]).then_some(i))
                            .collect();
                        #[derive(Default)]
                        struct CheckBPerf {
                            nodes: usize,
                            runs: usize,
                            attempts: usize,
                            retries: usize,
                            refinements: usize,
                            certified: usize,
                        }
                        type CheckBResult = (bool, Option<String>, [usize; 4], CheckBPerf);
                        let check_b_cell = |index: usize| -> CheckBResult {
                            let ci = check_cells[index];
                            let kc = outer_cells[ci];
                            let cb_start = outer_g.cell_start[ci];
                            let cb_end = outer_g.cell_start[ci + 1];
                            let mut cb_detached = false;
                            let mut first_indeterminate: Option<String> = None;
                            let diag_rotary_collapsed_tri = std::cell::Cell::new(0usize);
                            let diag_flat_collapsed_cad = std::cell::Cell::new(0usize);
                            let diag_vertical_landing_rejected = std::cell::Cell::new(0usize);
                            let diag_step_m_seam_void_rejected = std::cell::Cell::new(0usize);
                            let mut r_pts_buf: Vec<[f64; 2]> = Vec::new();
                            let mut inner_pcs_buf: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();

                        // All pieces of a given slab search the same landing depths.
                        // Only the source endpoint facing the landing affects this list.
                        type LandingList = std::rc::Rc<Vec<(f64, f64)>>;
                        let last_slabs = std::cell::RefCell::new([None::<(f64, LandingList)>, None]);
                        let landing_slabs = |rci: usize, za: f64, zb: f64, going_down: bool| {
                            let dir = usize::from(going_down);
                            let edge = if going_down { zb } else { za };
                            if let Some((z, list)) = &last_slabs.borrow()[dir]
                                && *z == edge
                            {
                                return list.clone();
                            }
                            // A sorted cell has monotone lower AND upper endpoints,
                            // so only the last accepted pair can be a duplicate.
                            let mut cand_slabs: Vec<(f64, f64)> = Vec::new();
                            for iv in inner_g.cell_start[rci]..inner_g.cell_start[rci + 1] {
                                if !inner_g.anchored[iv] {
                                    continue;
                                }
                                let (s_lo, s_hi) = if going_down {
                                    (inner_g.lo[iv].max(zb), inner_g.hi[iv])
                                } else {
                                    (inner_g.lo[iv], inner_g.hi[iv].min(za))
                                };
                                if s_hi > s_lo + 1e-5
                                    && !cand_slabs.iter().rev().take(if inner_g.cell_z_sorted[rci] { 1 } else { usize::MAX })
                                        .any(|&(a, b)| (a - s_lo).abs() <= 1e-5 && (b - s_hi).abs() <= 1e-5)
                                {
                                    cand_slabs.push((s_lo, s_hi));
                                }
                            }
                            if going_down {
                                cand_slabs.sort_by(|a, b| a.0.total_cmp(&b.0));
                            } else {
                                cand_slabs.sort_by(|a, b| b.1.total_cmp(&a.1));
                            }
                            let list = std::rc::Rc::new(cand_slabs);
                            last_slabs.borrow_mut()[dir] = Some((edge, list.clone()));
                            list
                        };
                        // These are the unsimplified originals used by the proof,
                        // never a rounded union. The cache lives for just this cell.
                        let landings = std::cell::RefCell::new(std::collections::HashMap::<u64, std::rc::Rc<Vec<Region>>>::new());
                        let landing_at = |z_land: f64| {
                            let key = z_land.to_bits();
                            if let Some(saved) = landings.borrow().get(&key) {
                                return saved.clone();
                            }
                            let (ci_v, cj_v) = (kc % nx, kc / nx);
                            let mut adj_pieces: Vec<Region> = Vec::new();
                            for dj in -1isize..=1 {
                                let nj = cj_v as isize + dj;
                                if nj < 0 || nj >= ny as isize {
                                    continue;
                                }
                                for di in -1isize..=1 {
                                    let ni = ci_v as isize + di;
                                    if ni < 0 || ni >= nx as isize {
                                        continue;
                                    }
                                    let nk = (nj as usize) * nx + (ni as usize);
                                    if let Some(&nrci) = raw_cell_idx.get(&nk) {
                                        for iv in z_candidates(
                                            &inner_g.lo, &inner_g.hi, inner_g.cell_start[nrci], inner_g.cell_start[nrci + 1],
                                            inner_g.cell_z_sorted[nrci], z_land - 1e-5, z_land + 1e-5,
                                        ) {
                                            if inner_g.anchored[iv]
                                                && inner_g.lo[iv] <= z_land + 1e-5
                                                && inner_g.hi[iv] >= z_land - 1e-5
                                            {
                                                let r = shape_to_region(&inner_g.shape[iv]);
                                                if !r.is_empty() {
                                                    adj_pieces.push(r);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                            let result = std::rc::Rc::new(adj_pieces);
                            if landings.borrow().len() < 4096 {
                                landings.borrow_mut().insert(key, result.clone());
                            }
                            result
                        };
                        // Helper: check if `u_comp` has an exact vertical `+Z` or `-Z` monotone escape
                        // into an adjacent slab's anchored `inner_g` within cell `kc`!
                        let vertical_monotone_escape_ok = |kc: usize, za: f64, zb: f64, u_comp: &Region| -> bool {
                            let Some(bb) = u_comp.bounds() else { return false };
                            let &rci = match raw_cell_idx.get(&kc) {
                                Some(r) => r,
                                None => return false,
                            };
                            // R34-convex-blank: Every `BlankSectionConstraint` (Cylinder / RotatedRect)
                            // is convex in `(y, z)`. If `[bb.min.y, bb.max.y]` lies inside `bs` at
                            // landing depth `z_land` inside `target_adj`, then for EVERY physically
                            // surviving point `(x, y, z) ∈ (u_comp × [za, zb]) ∩ bs`, the ENTIRE
                            // vertical segment `[(x, y, z), (x, y, z_land)]` lies strictly inside `bs`!
                            let blank_contains_at_z = |z_land: f64| -> bool {
                                if let Some(bs) = blank_sec {
                                    bs.contains_yz(bb.min.y, z_land) && bs.contains_yz(bb.max.y, z_land)
                                } else {
                                    true
                                }
                            };
                            for going_down in [true, false] {
                                // Collect distinct target Z-slabs `(t_lo, t_hi)` of anchored `inner_g` in `kc`
                                // below `zb` (for `+Z`) or above `za` (for `-Z`), sorted closest-first!
                                // Because monotone `+Z`/`-Z` obstacle shrinking holds across MULTIPLE consecutive
                                // curved-tip slabs (e.g. a 3-slab Ball/Bull floor sitting above solid anchored stock),
                                // escaping straight down/up into ANY anchored slab in `kc` is 100% sound whenever
                                // the blank and every active obstacle along `[za, target_lo]` (or `[target_hi, zb]`)
                                // are monotone!
                                let cand_slabs = landing_slabs(rci, za, zb, going_down);
                                // R39-P1-04(vert): Exact physical + quantized cell domain lookup
                                // matching horizontal Step M (`touches_q || touches_p`, zero inset)!
                                let v_ix0 = (((bb.min.x - 1e-3 + half_fw) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
                                let v_ix1 = (((bb.max.x + 1e-3 + half_fw) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
                                let v_iy0 = (((bb.min.y - 1e-3 + half_fh) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
                                let v_iy1 = (((bb.max.y + 1e-3 + half_fh) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
                                let qm_v = |v: f64| (v * 1000.0).round() * 1e-3;
                                let mut v_cells: Vec<usize> = Vec::with_capacity(4);
                                v_cells.push(kc);
                                for cy_i in v_iy0..=v_iy1 {
                                    for cx_i in v_ix0..=v_ix1 {
                                        let ck = cy_i * nx + cx_i;
                                        if v_cells.contains(&ck) {
                                            continue;
                                        }
                                        let (px0, py0, px1, py1) = (grid_x(cx_i), grid_y(cy_i), grid_x(cx_i + 1), grid_y(cy_i + 1));
                                        let (qx0, qy0, qx1, qy1) = (qm_v(px0), qm_v(py0), qm_v(px1), qm_v(py1));
                                        if crate::cmd::cam_stock::region_overlaps_box_interior(u_comp, qx0, qy0, qx1, qy1)
                                            || crate::cmd::cam_stock::region_overlaps_box_interior(u_comp, px0, py0, px1, py1)
                                        {
                                            v_cells.push(ck);
                                        }
                                    }
                                }
                                // At most one union per vertical corridor, built only
                                // after finding an actual landing. Filter the XY tube
                                // here, but use the FULL travel depth for each probe.
                                let v_obs = std::cell::LazyCell::new(|| {
                                    let mut ids = Vec::new();
                                    for &ck in &v_cells {
                                        ids.extend_from_slice(&cell_obs[ck]);
                                    }
                                    ids.sort_unstable();
                                    ids.dedup();
                                    ids.retain(|&oi| match obstacles[oi] {
                                        ObsEntry::Swept(c) => seg_box_dist(c.a, c.b, bb.min.x, bb.min.y, bb.max.x, bb.max.y)
                                            < c.radius + c.chord_err.max(0.0) + 1e-5,
                                        _ => true,
                                    });
                                    ids
                                });
                                let mut failed_xy: Option<std::rc::Rc<Vec<Region>>> = None;
                                for &(adj_lo, adj_hi) in cand_slabs.iter() {
                                    // Probe both ends of the anchored slab (near end first, then far end
                                    // when a neighboring cell's sloped cone/ball floor lands deeper inside
                                    // the same anchored slab); every monotone & continuity guard is checked
                                    // over the full span `[za, z_land]` / `[z_land, zb]`!
                                    let eps_z = (1e-4_f64).min(0.25 * (adj_hi - adj_lo));
                                    let z_probes = if going_down {
                                        [adj_lo + eps_z, adj_hi - eps_z]
                                    } else {
                                        [adj_hi - eps_z, adj_lo + eps_z]
                                    };
                                    for z_land in z_probes {
                                    // R40-P0-03: Collect exact original anchored landing polygons across
                                    // the 3x3 neighborhood of `kc` with ZERO simplifying Clipper2 union,
                                    // and verify `u_comp ⊆ ⋃ adj_pieces` directly in exact unquantized f64!
                                    let adj_pieces = landing_at(z_land);
                                    if adj_pieces.is_empty() {
                                        continue;
                                    }
                                    if failed_xy.as_ref().is_some_and(|prev| same_regions(prev, &adj_pieces)) {
                                        continue;
                                    }
                                    if !poly_covered_by_union_f64(u_comp, &adj_pieces) {
                                        failed_xy = Some(adj_pieces);
                                        diag_vertical_landing_rejected.set(diag_vertical_landing_rejected.get() + 1);
                                        continue;
                                    }
                                    let z_span_lo = if going_down { za } else { z_land };
                                    let z_span_hi = if going_down { z_land } else { zb };
                                    // R31-P0-01: Every physically surviving point `(x, y, z) ∈ (ck ∩ u_comp) × [za, zb]`
                                    // in EVERY touched cell `ck` must lie in ONE continuous surviving interval
                                    // reaching `z_land` (a neighbor cell already 100% cut away above `zb` or `rlo > za`
                                    // has zero material above `rlo`, while any split-band/overhang gap sets `ok = false`!).
                                    let cell_surviving_reaches_land = |ck: usize| -> bool {
                                        let mut ok = true;
                                        stock_after.for_each_non_disc_cell_interval(ck, |rlo, rhi| {
                                            if rhi > za + 1e-6 && rlo < zb - 1e-6 {
                                                if going_down {
                                                    if rhi < z_land - 1e-5 {
                                                        ok = false;
                                                    }
                                                } else if rlo > z_land + 1e-5 {
                                                    ok = false;
                                                }
                                            }
                                        });
                                        ok
                                    };
                                    if !v_cells.iter().all(|&ck| cell_surviving_reaches_land(ck)) {
                                        continue;
                                    }
                                    if !blank_contains_at_z(z_land) {
                                        continue;
                                    }
                                    let mut obs_ok = true;
                                    // top_down_floor checked every interval and cutter. In
                                    // this direction all footprints can only shrink with Z.
                                    if has_obstacles && !(top_down && going_down) {
                                        for &oi in v_obs.iter() {
                                            match obstacles[oi] {
                                                ObsEntry::Swept(cut) => {
                                                    let (d_lo, d_hi) = cut.depth_envelope();
                                                    if z_span_hi <= d_lo + 1e-6 || z_span_lo >= d_hi - 1e-6 {
                                                        continue;
                                                    }
                                                    let mono = if going_down {
                                                        !cut.flipped && cut.d_lo_a <= za + 1e-7 && cut.d_lo_b <= za + 1e-7
                                                    } else {
                                                        (cut.flipped && cut.d_hi_a >= zb - 1e-7 && cut.d_hi_b >= zb - 1e-7)
                                                            || (matches!(cut.tip, crate::cmd::cam_field::Tip::Flat)
                                                                && cut.is_exact_const()
                                                                && cut.d_hi_a >= zb - 1e-7)
                                                    };
                                                    if !mono {
                                                        obs_ok = false;
                                                        break;
                                                    }
                                                }
                                                ObsEntry::Region { idx, d_lo, d_hi } => {
                                                    if d_hi <= z_span_lo + 1e-6 || d_lo >= z_span_hi - 1e-6 {
                                                        continue;
                                                    }
                                                    if !crate::cmd::cam_stock::region_overlaps_box_interior(
                                                        &field.subcell_regions[idx].0,
                                                        bb.min.x,
                                                        bb.min.y,
                                                        bb.max.x,
                                                        bb.max.y,
                                                    ) {
                                                        continue;
                                                    }
                                                    let mono = if going_down { d_lo <= za + 1e-7 } else { d_hi >= zb - 1e-7 };
                                                    if !mono {
                                                        obs_ok = false;
                                                        break;
                                                    }
                                                }
                                                ObsEntry::Oblique(oc) => {
                                                    if oc.sin_d.abs() <= 1e-9 && oc.cos_d.abs() > 1e-6 {
                                                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                                                        let (z_t_lo, z_t_hi) = if oc.cos_d > 0.0 {
                                                            (d_lo, d_hi)
                                                        } else {
                                                            (2.0 * oc.axis_depth - d_hi, 2.0 * oc.axis_depth - d_lo)
                                                        };
                                                        if z_t_hi <= z_span_lo + 1e-6 || z_t_lo >= z_span_hi - 1e-6 {
                                                            continue;
                                                        }
                                                        let (p0, p1) = if oc.cos_d > 0.0 {
                                                            (oc.cut.a, oc.cut.b)
                                                        } else {
                                                            ([oc.cut.a[0], -oc.cut.a[1]], [oc.cut.b[0], -oc.cut.b[1]])
                                                        };
                                                        if seg_box_dist(p0, p1, bb.min.x, bb.min.y, bb.max.x, bb.max.y) >= oc.cut.radius + oc.cut.chord_err.max(0.0) + 1e-5 {
                                                            continue;
                                                        }
                                                        let eff_flipped = if oc.cos_d > 0.0 { oc.cut.flipped } else { !oc.cut.flipped };
                                                        let (z_lo_a, z_lo_b, z_hi_a, z_hi_b) = if oc.cos_d > 0.0 {
                                                            (oc.cut.d_lo_a, oc.cut.d_lo_b, oc.cut.d_hi_a, oc.cut.d_hi_b)
                                                        } else {
                                                            (
                                                                2.0 * oc.axis_depth - oc.cut.d_hi_a,
                                                                2.0 * oc.axis_depth - oc.cut.d_hi_b,
                                                                2.0 * oc.axis_depth - oc.cut.d_lo_a,
                                                                2.0 * oc.axis_depth - oc.cut.d_lo_b,
                                                            )
                                                        };
                                                        let mono = if going_down {
                                                            (!eff_flipped && z_lo_a <= za + 1e-7 && z_lo_b <= za + 1e-7)
                                                                || (matches!(oc.cut.tip, crate::cmd::cam_field::Tip::Flat)
                                                                    && oc.cut.is_exact_const()
                                                                    && z_lo_a <= za + 1e-7)
                                                        } else {
                                                            (eff_flipped && z_hi_a >= zb - 1e-7 && z_hi_b >= zb - 1e-7)
                                                                || (matches!(oc.cut.tip, crate::cmd::cam_field::Tip::Flat)
                                                                    && oc.cut.is_exact_const()
                                                                    && z_hi_a >= zb - 1e-7)
                                                        };
                                                        if mono {
                                                            continue;
                                                        }
                                                    } else if oc.cos_d.abs() <= 1e-6 && oc.sin_d.abs() > 1e-9 {
                                                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                                                        let ya = (oc.axis_depth - d_hi) / oc.sin_d;
                                                        let yb = (oc.axis_depth - d_lo) / oc.sin_d;
                                                        if bb.max.y <= ya.min(yb) - 1e-5 || bb.min.y >= ya.max(yb) + 1e-5 {
                                                            continue;
                                                        }
                                                        let ysa = (z_span_lo - oc.axis_depth) * oc.sin_d;
                                                        let ysb = (z_span_hi - oc.axis_depth) * oc.sin_d;
                                                        if seg_box_dist(
                                                            oc.cut.a,
                                                            oc.cut.b,
                                                            bb.min.x,
                                                            ysa.min(ysb),
                                                            bb.max.x,
                                                            ysa.max(ysb),
                                                        ) >= oc.cut.radius + oc.cut.chord_err.max(0.0) + 1e-5
                                                        {
                                                            continue;
                                                        }
                                                        // Exact 90°/270° moving strictly away from AB (or circle `ag`) in y_src
                                                        // (Clipped Capsule / Arc Monotone Escape Lemma):
                                                        let ys_dir = if going_down { oc.sin_d } else { -oc.sin_d };
                                                        let ys_start_lo = ((za - oc.axis_depth) * oc.sin_d).min((zb - oc.axis_depth) * oc.sin_d);
                                                        let ys_start_hi = ((za - oc.axis_depth) * oc.sin_d).max((zb - oc.axis_depth) * oc.sin_d);
                                                        let y_away = if let Some(ag) = oc.cut.arc {
                                                            (ys_dir > 0.0 && ys_start_lo >= ag.center[1] + ag.radius - 1e-9)
                                                                || (ys_dir < 0.0 && ys_start_hi <= ag.center[1] - ag.radius + 1e-9)
                                                        } else if oc.cut.chord_err <= 1e-9 {
                                                            let ab_y_lo = oc.cut.a[1].min(oc.cut.b[1]);
                                                            let ab_y_hi = oc.cut.a[1].max(oc.cut.b[1]);
                                                            (ys_dir > 0.0 && ys_start_lo >= ab_y_hi - 1e-9)
                                                                || (ys_dir < 0.0 && ys_start_hi <= ab_y_lo + 1e-9)
                                                        } else {
                                                            false
                                                        };
                                                        if y_away {
                                                            let clip_ok = oc.cut.clip_idx.is_none_or(|ci| {
                                                                field.clip_regions.get(ci).is_some_and(|cr| {
                                                                    crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                                                        cr, bb.min.x, ys_start_lo, bb.max.x, ys_start_hi,
                                                                    )
                                                                })
                                                            });
                                                            if clip_ok {
                                                                continue;
                                                            }
                                                        }
                                                    }
                                                    obs_ok = false;
                                                    break;
                                                }
                                                ObsEntry::ObliqueRegion(idx) => {
                                                    let oreg = &field.oblique_regions[idx];
                                                    let mut ys_min = f64::INFINITY;
                                                    let mut ys_max = f64::NEG_INFINITY;
                                                    let mut ds_min = f64::INFINITY;
                                                    let mut ds_max = f64::NEG_INFINITY;
                                                    for py in [bb.min.y, bb.max.y] {
                                                        for zp in [z_span_lo, z_span_hi] {
                                                            let ys = py * oreg.cos_d + (zp - oreg.axis_depth) * oreg.sin_d;
                                                            let ds = oreg.axis_depth + (zp - oreg.axis_depth) * oreg.cos_d - py * oreg.sin_d;
                                                            ys_min = ys_min.min(ys);
                                                            ys_max = ys_max.max(ys);
                                                            ds_min = ds_min.min(ds);
                                                            ds_max = ds_max.max(ds);
                                                        }
                                                    }
                                                    if ds_max <= oreg.d_lo - 1e-5
                                                        || ds_min >= oreg.d_hi + 1e-5
                                                        || !crate::cmd::cam_stock::region_overlaps_box_interior(
                                                            &oreg.region, bb.min.x, ys_min, bb.max.x, ys_max,
                                                        )
                                                    {
                                                        continue;
                                                    }
                                                    if oreg.sin_d.abs() <= 1e-9 && oreg.cos_d.abs() > 1e-6 {
                                                        let (z_t_lo, z_t_hi) = if oreg.cos_d > 0.0 {
                                                            (oreg.d_lo, oreg.d_hi)
                                                        } else {
                                                            (2.0 * oreg.axis_depth - oreg.d_hi, 2.0 * oreg.axis_depth - oreg.d_lo)
                                                        };
                                                        let mono = if going_down { z_t_lo <= za + 1e-7 } else { z_t_hi >= zb - 1e-7 };
                                                        if mono {
                                                            continue;
                                                        }
                                                    }
                                                    obs_ok = false;
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                    if obs_ok {
                                        return true;
                                    }
                                    }
                                }
                            }
                            false
                        };

                        let vertical_landing_targets = |kc: usize, za: f64, zb: f64| -> Vec<Region> {
                            let mut out = Vec::new();
                            let Some(&rci) = raw_cell_idx.get(&kc) else { return out };
                            for going_down in [true, false] {
                                let cand_slabs = landing_slabs(rci, za, zb, going_down);
                                // Check up to the 2 nearest slabs (handles both direct ramp step and next deeper tab slab)
                                for &(adj_lo, adj_hi) in cand_slabs.iter().take(2) {
                                    let eps_z = (1e-4_f64).min(0.25 * (adj_hi - adj_lo));
                                    let z_probes = if going_down {
                                        [adj_lo + eps_z, adj_hi - eps_z]
                                    } else {
                                        [adj_hi - eps_z, adj_lo + eps_z]
                                    };
                                    for z_land in z_probes {
                                    let mut adj_reg: Option<Region> = None;
                                    for r in landing_at(z_land).iter() {
                                        adj_reg = match adj_reg {
                                            None => Some(r.clone()),
                                            Some(prev) => prev.union_unsimplified(r).ok(),
                                        };
                                    }
                                    if let Some(reg) = adj_reg {
                                        out.push(reg);
                                    }
                                    }
                                }
                            }
                            out
                        };

                        // Helper: exact XY + Z Monotone-Escape Certificate (`R30-P0-01`) with optional
                        // depth <= 2 bisection so curved crescents wrapping a corner certify cleanly,
                        // while any boxed-in detached tongue (like Codex's R8 counterexample) FAILS!
                        let obs_rect_cache = std::cell::RefCell::new(std::collections::BTreeMap::<[usize; 4], Vec<usize>>::new());
                        let cert_lateral_escape_single = |kc: usize, za: f64, zb: f64, u_comp: &Region, i_anch_local: &[Region], pcs_buf: &mut Vec<([f64; 2], [f64; 2], f64)>| -> bool {
                            let Some(bb) = u_comp.bounds() else { return false };
                            let hw = field.width * 0.5;
                            let hh = field.height * 0.5;
                            let blank_y_in = if let Some(bs) = blank_sec {
                                let Some(ys) = bs.y_span_intersection_over_slab(za, zb) else {
                                    return false;
                                };
                                ys
                            } else {
                                (-hh, hh)
                            };
                            let cx_u = 0.5 * (bb.min.x + bb.max.x);
                            let cy_u = 0.5 * (bb.min.y + bb.max.y);
                            let mut dirs: Vec<[f64; 2]> = Vec::new();
                            let mut normals: Vec<[f64; 2]> = Vec::new();
                            if has_obstacles {
                                for &oi in &cell_obs[kc] {
                                    if normals.len() == 8 {
                                        break;
                                    }
                                    let seg_opt = match obstacles[oi] {
                                        ObsEntry::Swept(cut) => {
                                            let (d_lo, d_hi) = cut.depth_envelope();
                                            if zb > d_lo + 1e-6 && za < d_hi - 1e-6 {
                                                if let Some(ag) = cut.arc {
                                                    let rx = cx_u - ag.center[0];
                                                    let ry = cy_u - ag.center[1];
                                                    let rl = rx.hypot(ry);
                                                    if rl > 1e-9 && normals.len() < 8 {
                                                        let u_dir = [rx / rl, ry / rl];
                                                        if !normals.iter().any(|p| (p[0] - u_dir[0]).abs() < 1e-3 && (p[1] - u_dir[1]).abs() < 1e-3) {
                                                            normals.push(u_dir);
                                                            dirs.push(u_dir);
                                                        }
                                                    }
                                                }
                                                Some((cut.a, cut.b))
                                            } else {
                                                None
                                            }
                                        }
                                        ObsEntry::Oblique(oc) if oc.sin_d.abs() <= 1e-9 && oc.cos_d.abs() > 1e-6 => {
                                            let (p0, p1) = if oc.cos_d > 0.0 {
                                                (oc.cut.a, oc.cut.b)
                                            } else {
                                                ([oc.cut.a[0], -oc.cut.a[1]], [oc.cut.b[0], -oc.cut.b[1]])
                                            };
                                            Some((p0, p1))
                                        }
                                        _ => None,
                                    };
                                    if let Some((a, b)) = seg_opt {
                                        let dx = b[0] - a[0];
                                        let dy = b[1] - a[1];
                                        let l2 = dx * dx + dy * dy;
                                        let t = if l2 > 0.0 {
                                            (((cx_u - a[0]) * dx + (cy_u - a[1]) * dy) / l2).clamp(0.0, 1.0)
                                        } else {
                                            0.0
                                        };
                                        let nx_v = cx_u - (a[0] + dx * t);
                                        let ny_v = cy_u - (a[1] + dy * t);
                                        let nl = nx_v.hypot(ny_v);
                                        if nl > 1e-9 && normals.len() < 8 {
                                            let u_dir = [nx_v / nl, ny_v / nl];
                                            if !normals.iter().any(|p| (p[0] - u_dir[0]).abs() < 1e-3 && (p[1] - u_dir[1]).abs() < 1e-3) {
                                                normals.push(u_dir);
                                                dirs.push(u_dir);
                                            }
                                        }
                                    }
                                }
                            }
                            for a_i in 0..normals.len() {
                                for b_i in (a_i + 1)..normals.len() {
                                    let sx = normals[a_i][0] + normals[b_i][0];
                                    let sy = normals[a_i][1] + normals[b_i][1];
                                    let sl = sx.hypot(sy);
                                    if sl > 1e-4 {
                                        dirs.push([sx / sl, sy / sl]);
                                    }
                                }
                            }
                            let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
                            dirs.extend_from_slice(&[
                                [1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0],
                                [inv_s2, inv_s2], [-inv_s2, inv_s2], [inv_s2, -inv_s2], [-inv_s2, -inv_s2],
                            ]);
                            let mut clip_cover_cache = std::collections::BTreeMap::<(usize, bool), bool>::new();
                            let mut covers_piece = |clip_idx: Option<usize>, flip_y: bool| -> bool {
                                clip_idx.is_none_or(|ci| {
                                    *clip_cover_cache.entry((ci, flip_y)).or_insert_with(|| {
                                        field.clip_regions.get(ci).is_some_and(|cr| {
                                            if flip_y {
                                                let flipped = flip_y_region(u_comp);
                                                poly_covered_by_region_f64(&flipped, cr)
                                            } else {
                                                clip_bands[ci].uniform([bb.min.x, bb.min.y, bb.max.x, bb.max.y])
                                                    .unwrap_or_else(|| poly_covered_by_region_f64(u_comp, cr))
                                            }
                                        })
                                    })
                                })
                            };

                            let mut step_caps = std::collections::BTreeMap::new();
                            let separated = |piece: &Region, [nx, ny, limit]: [f64; 3]| {
                                piece.loops().iter().flatten().all(|p| p.x * nx + p.y * ny > limit)
                            };
                            let mut swept_hits_capsule = |p0: [f64; 2],
                                                          p1: [f64; 2],
                                                          radius: f64,
                                                          swept: &[Region],
                                                          swept_bounds: &[Option<cam_core::geom::Bounds>]|
                             -> bool {
                                let key = [p0[0], p0[1], p1[0], p1[1], radius].map(f64::to_bits);
                                if step_caps.len() >= 512 && !step_caps.contains_key(&key) {
                                    step_caps.clear();
                                }
                                let (cap, cap_bounds, original_hit, plane) = step_caps.entry(key).or_insert_with(|| {
                                    let cap = capsule_region(p0, p1, radius, 24, false);
                                    let cap_bounds = cap.bounds();
                                    // Bore chords generate many near misses. Cache a separating
                                    // plane using the *actual padded polygon*, never just radius.
                                    let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
                                    let t = (((cx_u - p0[0]) * dx + (cy_u - p0[1]) * dy)
                                        / (dx * dx + dy * dy).max(1e-20)).clamp(0., 1.);
                                    let (x, y) = (cx_u - p0[0] - t * dx, cy_u - p0[1] - t * dy);
                                    let len = x.hypot(y).max(1e-12);
                                    let (nx, ny) = (x / len, y / len);
                                    let limit = cap.loops().iter().flatten()
                                        .map(|p| p.x * nx + p.y * ny).fold(f64::NEG_INFINITY, f64::max);
                                    let plane = [nx, ny, limit + 1e-8];
                                    let original_hit = !separated(u_comp, plane) && region_overlaps_region_interior_f64(u_comp, &cap);
                                    (cap, cap_bounds, original_hit, plane)
                                });
                                if *original_hit {
                                    return true;
                                }
                                let Some(cb) = *cap_bounds else {
                                    return false;
                                };
                                swept.iter().zip(swept_bounds.iter()).skip(1).any(|(sp, sb)| {
                                    sb.is_some_and(|b| !separated(sp, *plane) && region_overlaps_bounded_f64(sp, cap, b, cb))
                                })
                            };
                            for v in dirs {
                                let mut p_min = f64::INFINITY;
                                let mut p_max = f64::NEG_INFINITY;
                                for lp in u_comp.loops() {
                                    for p in lp {
                                        let pr = p.x * v[0] + p.y * v[1];
                                        p_min = p_min.min(pr);
                                        p_max = p_max.max(pr);
                                    }
                                }
                                let span_v = (p_max - p_min).max(0.0);
                                let max_step = cw.max(ch) + 0.05;
                                let step_cands = [
                                    span_v + 0.002,
                                    (span_v + 0.015).min(max_step),
                                    (span_v * 1.5 + 0.035).min(max_step),
                                    (span_v * 2.5 + 0.09).min(max_step),
                                    (max_step * 0.5).min(max_step),
                                    (max_step * 0.75).min(max_step),
                                ];
                                for d_step in step_cands {
                                    if d_step > max_step {
                                        continue;
                                    }
                                    let dx = d_step * v[0];
                                    let dy = d_step * v[1];
                                    let u_shifted = translate_region(u_comp, dx, dy);
                                    // M2 (R37-P1-03 & R40-P0-03): Exact unquantized terminal landing directly
                                    // against original anchored polygons (ZERO simplifying Clipper2 union)!
                                    if !poly_covered_by_union_f64(&u_shifted, i_anch_local) {
                                        continue;
                                    }
                                    let swept_pcs = swept_pieces_exact(u_comp, &u_shifted, dx, dy);
                                    if swept_pcs.iter().any(Region::is_empty) {
                                        continue;
                                    }
                                    let swept_bounds: Vec<Option<cam_core::geom::Bounds>> = swept_pcs.iter().map(Region::bounds).collect();
                                    let hb = cam_core::geom::Bounds::new(
                                        P2::new(bb.min.x.min(bb.min.x + dx), bb.min.y.min(bb.min.y + dy)),
                                        P2::new(bb.max.x.max(bb.max.x + dx), bb.max.y.max(bb.max.y + dy)),
                                    );
                                    // M1: Swept corridor strictly inside guaranteed inner blank over `[za, zb]`.
                                    if hb.min.x < -hw - 1e-7
                                        || hb.max.x > hw + 1e-7
                                        || hb.min.y < blank_y_in.0 - 1e-7
                                        || hb.max.y > blank_y_in.1 + 1e-7
                                    {
                                        continue;
                                    }
                                    // M3: Continuous surviving stock domain across EVERY traversed cell (R31-P0-01)
                                    // + exact monotone escape / disjointness from EVERY obstacle touching `h_hull`.
                                    let mut all_obs_ok = true;
                                    // R38-P1-04: Expand index enumeration by +/- 1e-3 so EVERY
                                    // cell whose quantized `base_rect` (`[qm(grid_x), qm(grid_y)]`,
                                    // the exact gap-free R^2 partition used by `build_cell_raw_slice`)
                                    // overlaps `hb` is guaranteed to be enumerated and tested!
                                    let ix0 = (((hb.min.x - 1e-3 + hw) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
                                    let ix1 = (((hb.max.x + 1e-3 + hw) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
                                    let iy0 = (((hb.min.y - 1e-3 + hh) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
                                    let iy1 = (((hb.max.y + 1e-3 + hh) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
                                    let qm = |v: f64| (v * 1000.0).round() * 1e-3;
                                    'stock_dom: for cy_i in iy0..=iy1 {
                                        for cx_i in ix0..=ix1 {
                                            let ck = cy_i * nx + cx_i;
                                            if cell_has_continuous_stock(ck, za, zb) {
                                                continue;
                                            }
                                            let (px0, py0, px1, py1) = (grid_x(cx_i), grid_y(cy_i), grid_x(cx_i + 1), grid_y(cy_i + 1));
                                            let (qx0, qy0, qx1, qy1) = (qm(px0), qm(py0), qm(px1), qm(py1));
                                            let touches_q = swept_pcs.iter().any(|sp| {
                                                crate::cmd::cam_stock::region_overlaps_box_interior(sp, qx0, qy0, qx1, qy1)
                                            });
                                            let touches_p = swept_pcs.iter().any(|sp| {
                                                crate::cmd::cam_stock::region_overlaps_box_interior(sp, px0, py0, px1, py1)
                                            });
                                            let touches_cell = touches_q || touches_p;
                                            if touches_cell {
                                                if touches_p && !touches_q {
                                                    diag_step_m_seam_void_rejected.set(diag_step_m_seam_void_rejected.get() + 1);
                                                }
                                                all_obs_ok = false;
                                                break 'stock_dom;
                                            }
                                        }
                                    }
                                    if all_obs_ok && has_obstacles {
                                        let obs_key = [ix0, ix1, iy0, iy1];
                                        let mut cache = obs_rect_cache.borrow_mut();
                                        if cache.len() >= 64 && !cache.contains_key(&obs_key) {
                                            cache.clear();
                                        }
                                        let seen_obs = cache.entry(obs_key).or_insert_with(|| {
                                            let mut ids = Vec::new();
                                            for row in iy0..=iy1 {
                                                for col in ix0..=ix1 {
                                                    ids.extend_from_slice(&cell_obs[row * nx + col]);
                                                }
                                            }
                                            ids.sort_unstable();
                                            ids.dedup();
                                            ids.sort_by(|&i, &j| end_depth(j).total_cmp(&end_depth(i)));
                                            ids
                                        });
                                        // A corridor must check ALL cells it crosses. Never
                                        // restrict these obstacles to the starting fragment.
                                        let active = seen_obs.partition_point(|&oi| end_depth(oi) >= za);
                                        let mut exit_clip = None;
                                        for &oi in &seen_obs[..active] {
                                            match obstacles[oi] {
                                                ObsEntry::Swept(cut) => {
                                                    let (d_lo, d_hi) = cut.depth_envelope();
                                                    if zb <= d_lo + 1e-6 || za >= d_hi - 1e-6 {
                                                        continue;
                                                    }
                                                    let r = cut.radius + cut.chord_err.max(0.0) + 1e-5;
                                                    if cut.a[0].max(cut.b[0]) + r < hb.min.x || cut.a[0].min(cut.b[0]) - r > hb.max.x
                                                        || cut.a[1].max(cut.b[1]) + r < hb.min.y || cut.a[1].min(cut.b[1]) - r > hb.max.y
                                                        || seg_box_dist(cut.a, cut.b, hb.min.x, hb.min.y, hb.max.x, hb.max.y) >= r
                                                    {
                                                        continue;
                                                    }
                                                    // R36-P0-03: Use exact unquantized `poly_covered_by_region_f64`
                                                    // so a sub-micron uncut island (hole in `cr`) can NEVER collapse
                                                    // and falsely authorize monotone escape through removed stock!
                                                    // Outside a clip, a survivor must never enter it.
                                                    // Inside, it still needs the cutter distance proof.
                                                    let clip_safe = covers_piece(cut.clip_idx, false)
                                                        || (top_down && cut.clip_idx.is_some_and(|i| {
                                                            if !matches!(exit_clip, Some((prev, _)) if prev == i) {
                                                                let exits = field.clip_regions.get(i).is_some_and(|cr| region_exit_only(cr, &clip_bands[i], hb, v));
                                                                exit_clip = Some((i, exits));
                                                            }
                                                            exit_clip == Some((i, true))
                                                        }));
                                                    if clip_safe {
                                                        if let Some(ag) = cut.arc {
                                                            // Exact Finite-Arc Monotone Escape Lemma (exact for BOTH
                                                            // constant-depth circular AND helical sloping arcs!):
                                                            // `max_{q ∈ arc} (q - c)·v` is attained at endpoints `a, b`
                                                            // or at angle `atan2(v[1], v[0])` iff inside `[a0, a0 + sweep]`.
                                                            // If `(x - c)·v >= arc_max_proj` for every `x ∈ u_comp`, then
                                                            // `(x - q)·v >= 0` for EVERY `q ∈ arc` -> `dist(x + t*v, arc)`
                                                            // is strictly non-decreasing for all `t >= 0`!
                                                            let r_tol = ag.r_tol.max(0.0);
                                                            let mut arc_max = ((cut.a[0] - ag.center[0]) * v[0]
                                                                + (cut.a[1] - ag.center[1]) * v[1])
                                                                .max(
                                                                    (cut.b[0] - ag.center[0]) * v[0]
                                                                        + (cut.b[1] - ag.center[1]) * v[1],
                                                                )
                                                                + r_tol;
                                                            let theta_v = v[1].atan2(v[0]);
                                                            let tau = std::f64::consts::TAU;
                                                            let delta = if ag.sweep >= 0.0 {
                                                                (theta_v - ag.a0).rem_euclid(tau)
                                                            } else {
                                                                (ag.a0 - theta_v).rem_euclid(tau)
                                                            };
                                                            if ag.sweep.abs() >= tau - 1e-9 || delta <= ag.sweep.abs() + 1e-9 {
                                                                arc_max = arc_max.max(ag.radius + r_tol);
                                                            }
                                                            let mut all_outside_arc = false;
                                                            let mut ok_arc = true;
                                                            for lp in u_comp.loops() {
                                                                for pt in lp {
                                                                    all_outside_arc = true;
                                                                    let proj = (pt.x - ag.center[0]) * v[0]
                                                                        + (pt.y - ag.center[1]) * v[1];
                                                                    if proj < arc_max - 1e-9 {
                                                                        ok_arc = false;
                                                                        break;
                                                                    }
                                                                }
                                                                if !ok_arc {
                                                                    break;
                                                                }
                                                            }
                                                            if all_outside_arc && ok_arc {
                                                                continue;
                                                            }
                                                        } else if cut.chord_err <= 1e-9 {
                                                            if cut.is_exact_const() && capsule_monotone_along(u_comp, cut.a, cut.b, v) {
                                                                continue;
                                                            }
                                                            // Exact Z-active sub-segment `[t0, t1] ⊆ [0, 1]` of `cut`
                                                            // that actually reaches slab `[za, zb]` (`d_hi(t) >= za` AND
                                                            // `d_lo(t) <= zb`). For `t ∉ [t0, t1]`, the cut never enters
                                                            // `[za, zb]` anywhere; for `t ∈ [t0, t1]`, if the active
                                                            // sub-segment lies strictly behind `u_comp` along `v`
                                                            // (`max(a_act·v, b_act·v) <= p_min`), then `dist(x + s*v, p(t))`
                                                            // is strictly non-decreasing for EVERY active `t` and ALL `s >= 0`!
                                                            let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
                                                            let mut active_nonempty = true;
                                                            // Constraint 1: d_hi_a + (d_hi_b - d_hi_a) * t >= za - 1e-7
                                                            let ddh = cut.d_hi_b - cut.d_hi_a;
                                                            if ddh.abs() <= 1e-12 {
                                                                if cut.d_hi_a.max(cut.d_hi_b) < za - 1e-7 {
                                                                    active_nonempty = false;
                                                                }
                                                            } else {
                                                                let t_lim = (za - 1e-7 - cut.d_hi_a) / ddh;
                                                                if ddh > 0.0 {
                                                                    t0 = t0.max(t_lim);
                                                                } else {
                                                                    t1 = t1.min(t_lim);
                                                                }
                                                            }
                                                            // Constraint 2: d_lo_a + (d_lo_b - d_lo_a) * t <= zb + 1e-7
                                                            let ddl = cut.d_lo_b - cut.d_lo_a;
                                                            if ddl.abs() <= 1e-12 {
                                                                if cut.d_lo_a.min(cut.d_lo_b) > zb + 1e-7 {
                                                                    active_nonempty = false;
                                                                }
                                                            } else {
                                                                let t_lim = (zb + 1e-7 - cut.d_lo_a) / ddl;
                                                                if ddl > 0.0 {
                                                                    t1 = t1.min(t_lim);
                                                                } else {
                                                                    t0 = t0.max(t_lim);
                                                                }
                                                            }
                                                            if !active_nonempty || t0 > t1 + 1e-12 {
                                                                continue;
                                                            }
                                                            let t0c = t0.clamp(0.0, 1.0);
                                                            let t1c = t1.clamp(t0c, 1.0);
                                                            let a_act = [
                                                                cut.a[0] + (cut.b[0] - cut.a[0]) * t0c,
                                                                cut.a[1] + (cut.b[1] - cut.a[1]) * t0c,
                                                            ];
                                                            let b_act = [
                                                                cut.a[0] + (cut.b[0] - cut.a[0]) * t1c,
                                                                cut.a[1] + (cut.b[1] - cut.a[1]) * t1c,
                                                            ];
                                                            if seg_box_dist(a_act, b_act, hb.min.x, hb.min.y, hb.max.x, hb.max.y)
                                                                >= cut.radius + 1e-5
                                                            {
                                                                continue;
                                                            }
                                                            let ab_max_v = (a_act[0] * v[0] + a_act[1] * v[1])
                                                                .max(b_act[0] * v[0] + b_act[1] * v[1]);
                                                            if ab_max_v <= p_min + 1e-9 {
                                                                continue;
                                                            }
                                                        }
                                                    }
                                                    // Check if outer slab pieces (clipped if needed) are strictly disjoint from `h_hull`:
                                                    pcs_buf.clear();
                                                    if cut.try_slice_slab_pieces(za, zb, pcs_buf).is_err() {
                                                        all_obs_ok = false;
                                                        break;
                                                    }
                                                    let clip_reg = cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                                                    for &(p0, p1, r_eff) in pcs_buf.iter() {
                                                        if seg_box_dist(p0, p1, hb.min.x, hb.min.y, hb.max.x, hb.max.y) >= r_eff + 1e-5 {
                                                            continue;
                                                        }
                                                        if !swept_hits_capsule(p0, p1, r_eff, &swept_pcs, &swept_bounds) {
                                                            continue;
                                                        }
                                                        if let Some(cr) = clip_reg
                                                            && !swept_pcs.iter().any(|sp| region_overlaps_region_interior_f64(sp, cr))
                                                        {
                                                            continue;
                                                        }
                                                        all_obs_ok = false;
                                                        break;
                                                    }
                                                    if !all_obs_ok {
                                                        break;
                                                    }
                                                }
                                                ObsEntry::Region { idx, d_lo, d_hi } => {
                                                    if d_hi <= za + 1e-6 || d_lo >= zb - 1e-6 {
                                                        continue;
                                                    }
                                                    let reg = &field.subcell_regions[idx].0;
                                                    if !region_bands[idx].uniform([hb.min.x, hb.min.y, hb.max.x, hb.max.y])
                                                        .unwrap_or_else(|| crate::cmd::cam_stock::region_overlaps_box_interior(
                                                            reg, hb.min.x, hb.min.y, hb.max.x, hb.max.y,
                                                        ))
                                                    {
                                                        continue;
                                                    }
                                                    // A survivor may start in a collar straddling a planar
                                                    // cut. If every boundary in the entire corridor faces
                                                    // out along v, no trajectory can enter that cut. Region
                                                    // orients material left, including around holes.
                                                    if top_down && region_exit_only(reg, &region_bands[idx], hb, v) {
                                                        continue;
                                                    }
                                                    if swept_pcs.iter().any(|sp| region_overlaps_region_interior_f64(sp, reg)) {
                                                        all_obs_ok = false;
                                                        break;
                                                    }
                                                }
                                                ObsEntry::Oblique(oc) => {
                                                    if oc.sin_d.abs() <= 1e-9 && oc.cos_d.abs() > 1e-6 {
                                                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                                                        let (z_src_lo, z_src_hi) = if oc.cos_d > 0.0 {
                                                            (za, zb)
                                                        } else {
                                                            (2.0 * oc.axis_depth - zb, 2.0 * oc.axis_depth - za)
                                                        };
                                                        if z_src_hi <= d_lo + 1e-6 || z_src_lo >= d_hi - 1e-6 {
                                                            continue;
                                                        }
                                                        let flip_y = oc.cos_d < 0.0;
                                                        let (p0, p1) = if !flip_y {
                                                            (oc.cut.a, oc.cut.b)
                                                        } else {
                                                            ([oc.cut.a[0], -oc.cut.a[1]], [oc.cut.b[0], -oc.cut.b[1]])
                                                        };
                                                        if seg_box_dist(p0, p1, hb.min.x, hb.min.y, hb.max.x, hb.max.y) >= oc.cut.radius + oc.cut.chord_err.max(0.0) + 1e-5 {
                                                            continue;
                                                        }
                                                        let clip_contains_u = covers_piece(oc.cut.clip_idx, flip_y);
                                                        if clip_contains_u {
                                                            if let Some(ag) = oc.cut.arc {
                                                                let cy_t = if !flip_y { ag.center[1] } else { -ag.center[1] };
                                                                let (a0_t, sweep_t) = if !flip_y {
                                                                    (ag.a0, ag.sweep)
                                                                } else {
                                                                    (-ag.a0, -ag.sweep)
                                                                };
                                                                let r_tol = ag.r_tol.max(0.0);
                                                                let mut arc_max = ((p0[0] - ag.center[0]) * v[0]
                                                                    + (p0[1] - cy_t) * v[1])
                                                                    .max(
                                                                        (p1[0] - ag.center[0]) * v[0]
                                                                            + (p1[1] - cy_t) * v[1],
                                                                    )
                                                                    + r_tol;
                                                                let theta_v = v[1].atan2(v[0]);
                                                                let tau = std::f64::consts::TAU;
                                                                let delta = if sweep_t >= 0.0 {
                                                                    (theta_v - a0_t).rem_euclid(tau)
                                                                } else {
                                                                    (a0_t - theta_v).rem_euclid(tau)
                                                                };
                                                                if sweep_t.abs() >= tau - 1e-9 || delta <= sweep_t.abs() + 1e-9 {
                                                                    arc_max = arc_max.max(ag.radius + r_tol);
                                                                }
                                                                let mut has_pt = false;
                                                                let mut ok_arc = true;
                                                                for lp in u_comp.loops() {
                                                                    for pt in lp {
                                                                        has_pt = true;
                                                                        let proj = (pt.x - ag.center[0]) * v[0] + (pt.y - cy_t) * v[1];
                                                                        if proj < arc_max - 1e-9 {
                                                                            ok_arc = false;
                                                                            break;
                                                                        }
                                                                    }
                                                                    if !ok_arc {
                                                                        break;
                                                                    }
                                                                }
                                                                if has_pt && ok_arc {
                                                                    continue;
                                                                }
                                                            } else if oc.cut.chord_err <= 1e-9 {
                                                                if oc.cut.is_exact_const() && capsule_monotone_along(u_comp, p0, p1, v) {
                                                                    continue;
                                                                }
                                                                let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
                                                                let mut active_nonempty = true;
                                                                let ddh = oc.cut.d_hi_b - oc.cut.d_hi_a;
                                                                if ddh.abs() <= 1e-12 {
                                                                    if oc.cut.d_hi_a.max(oc.cut.d_hi_b) < z_src_lo - 1e-7 {
                                                                        active_nonempty = false;
                                                                    }
                                                                } else {
                                                                    let t_lim = (z_src_lo - 1e-7 - oc.cut.d_hi_a) / ddh;
                                                                    if ddh > 0.0 { t0 = t0.max(t_lim); } else { t1 = t1.min(t_lim); }
                                                                }
                                                                let ddl = oc.cut.d_lo_b - oc.cut.d_lo_a;
                                                                if ddl.abs() <= 1e-12 {
                                                                    if oc.cut.d_lo_a.min(oc.cut.d_lo_b) > z_src_hi + 1e-7 {
                                                                        active_nonempty = false;
                                                                    }
                                                                } else {
                                                                    let t_lim = (z_src_hi + 1e-7 - oc.cut.d_lo_a) / ddl;
                                                                    if ddl > 0.0 { t1 = t1.min(t_lim); } else { t0 = t0.max(t_lim); }
                                                                }
                                                                if !active_nonempty || t0 > t1 + 1e-12 {
                                                                    continue;
                                                                }
                                                                let t0c = t0.clamp(0.0, 1.0);
                                                                let t1c = t1.clamp(t0c, 1.0);
                                                                let a_act = [p0[0] + (p1[0] - p0[0]) * t0c, p0[1] + (p1[1] - p0[1]) * t0c];
                                                                let b_act = [p0[0] + (p1[0] - p0[0]) * t1c, p0[1] + (p1[1] - p0[1]) * t1c];
                                                                if seg_box_dist(a_act, b_act, hb.min.x, hb.min.y, hb.max.x, hb.max.y) >= oc.cut.radius + 1e-5 {
                                                                    continue;
                                                                }
                                                                let ab_max_v = (a_act[0] * v[0] + a_act[1] * v[1])
                                                                    .max(b_act[0] * v[0] + b_act[1] * v[1]);
                                                                if ab_max_v <= p_min + 1e-9 {
                                                                    continue;
                                                                }
                                                            }
                                                        }
                                                        pcs_buf.clear();
                                                        if oc.cut.try_slice_slab_pieces(z_src_lo, z_src_hi, pcs_buf).is_err() {
                                                            all_obs_ok = false;
                                                            break;
                                                        }
                                                        let clip_reg = oc.cut.clip_idx.and_then(|ci| field.clip_regions.get(ci));
                                                        let mut hit_any = false;
                                                        for &(sp0, sp1, r_eff) in pcs_buf.iter() {
                                                            let (tp0, tp1) = if !flip_y {
                                                                (sp0, sp1)
                                                            } else {
                                                                ([sp0[0], -sp0[1]], [sp1[0], -sp1[1]])
                                                            };
                                                            if seg_box_dist(tp0, tp1, hb.min.x, hb.min.y, hb.max.x, hb.max.y) >= r_eff + 1e-5 {
                                                                continue;
                                                            }
                                                            if !swept_hits_capsule(tp0, tp1, r_eff, &swept_pcs, &swept_bounds) {
                                                                continue;
                                                            }
                                                            if let Some(cr) = clip_reg {
                                                                let overlaps_cr = if flip_y {
                                                                    swept_pcs.iter().any(|sp| {
                                                                        let sp_f = flip_y_region(sp);
                                                                        region_overlaps_region_interior_f64(&sp_f, cr)
                                                                    })
                                                                } else {
                                                                    swept_pcs.iter().any(|sp| region_overlaps_region_interior_f64(sp, cr))
                                                                };
                                                                if !overlaps_cr {
                                                                    continue;
                                                                }
                                                            }
                                                            hit_any = true;
                                                            break;
                                                        }
                                                        if !hit_any {
                                                            continue;
                                                        }
                                                    } else if oc.cos_d.abs() <= 1e-6 && oc.sin_d.abs() > 1e-9 {
                                                        let (d_lo, d_hi) = oc.cut.depth_envelope();
                                                        let ya = (oc.axis_depth - d_hi) / oc.sin_d;
                                                        let yb = (oc.axis_depth - d_lo) / oc.sin_d;
                                                        let cy0 = ya.min(yb);
                                                        let cy1 = ya.max(yb);
                                                        if hb.max.y <= cy0 - 1e-5 || hb.min.y >= cy1 + 1e-5 {
                                                            continue;
                                                        }
                                                        let ysa = (za - oc.axis_depth) * oc.sin_d;
                                                        let ysb = (zb - oc.axis_depth) * oc.sin_d;
                                                        if seg_box_dist(
                                                            oc.cut.a,
                                                            oc.cut.b,
                                                            hb.min.x,
                                                            ysa.min(ysb),
                                                            hb.max.x,
                                                            ysa.max(ysb),
                                                        ) >= oc.cut.radius + oc.cut.chord_err.max(0.0) + 1e-5
                                                        {
                                                            continue;
                                                        }
                                                        // Exact 90°/270° monotone escape along ±Y (moving deeper past `d_hi`
                                                        // at fixed `(x, y_src)` when already past `d_lo`, valid even when clipped!)
                                                        // or along ±X (moving strictly away from `AB` / circle `ag`!).
                                                        if v[0].abs() <= 1e-9 && -v[1] * oc.sin_d > 0.0 {
                                                            let ds_start = (oc.axis_depth - bb.min.y * oc.sin_d)
                                                                .min(oc.axis_depth - bb.max.y * oc.sin_d);
                                                            if !oc.cut.flipped && oc.cut.d_lo_a <= ds_start + 1e-7 && oc.cut.d_lo_b <= ds_start + 1e-7 {
                                                                continue;
                                                            }
                                                        }
                                                        if v[1].abs() <= 1e-9 {
                                                            let x_away = if let Some(ag) = oc.cut.arc {
                                                                (v[0] > 0.0 && bb.min.x >= ag.center[0] + ag.radius - 1e-9)
                                                                    || (v[0] < 0.0 && bb.max.x <= ag.center[0] - ag.radius + 1e-9)
                                                            } else if oc.cut.chord_err <= 1e-9 {
                                                                let ab_x_lo = oc.cut.a[0].min(oc.cut.b[0]);
                                                                let ab_x_hi = oc.cut.a[0].max(oc.cut.b[0]);
                                                                (v[0] > 0.0 && bb.min.x >= ab_x_hi - 1e-9)
                                                                    || (v[0] < 0.0 && bb.max.x <= ab_x_lo + 1e-9)
                                                            } else {
                                                                false
                                                            };
                                                            if x_away {
                                                                let ys_lo = ysa.min(ysb);
                                                                let ys_hi = ysa.max(ysb);
                                                                let clip_ok = oc.cut.clip_idx.is_none_or(|ci| {
                                                                    field.clip_regions.get(ci).is_some_and(|cr| {
                                                                        crate::cmd::cam_stock::region_strictly_covers_box_exact(
                                                                            cr, bb.min.x, ys_lo, bb.max.x, ys_hi,
                                                                        )
                                                                    })
                                                                });
                                                                if clip_ok {
                                                                    continue;
                                                                }
                                                            }
                                                        }
                                                    }
                                                    all_obs_ok = false;
                                                    break;
                                                }
                                                ObsEntry::ObliqueRegion(idx) => {
                                                    let oreg = &field.oblique_regions[idx];
                                                    let mut ys_min = f64::INFINITY;
                                                    let mut ys_max = f64::NEG_INFINITY;
                                                    let mut ds_min = f64::INFINITY;
                                                    let mut ds_max = f64::NEG_INFINITY;
                                                    for py in [hb.min.y, hb.max.y] {
                                                        for zp in [za, zb] {
                                                            let ys = py * oreg.cos_d + (zp - oreg.axis_depth) * oreg.sin_d;
                                                            let ds = oreg.axis_depth + (zp - oreg.axis_depth) * oreg.cos_d - py * oreg.sin_d;
                                                            ys_min = ys_min.min(ys);
                                                            ys_max = ys_max.max(ys);
                                                            ds_min = ds_min.min(ds);
                                                            ds_max = ds_max.max(ds);
                                                        }
                                                    }
                                                    if ds_max <= oreg.d_lo - 1e-5
                                                        || ds_min >= oreg.d_hi + 1e-5
                                                        || !crate::cmd::cam_stock::region_overlaps_box_interior(
                                                            &oreg.region, hb.min.x, ys_min, hb.max.x, ys_max,
                                                        )
                                                    {
                                                        continue;
                                                    }
                                                    if oreg.sin_d.abs() <= 1e-9 && oreg.cos_d.abs() > 1e-6 {
                                                        let flip_y = oreg.cos_d < 0.0;
                                                        let overlaps_or = if flip_y {
                                                            swept_pcs.iter().any(|sp| {
                                                                let sp_f = flip_y_region(sp);
                                                                region_overlaps_region_interior_f64(&sp_f, &oreg.region)
                                                            })
                                                        } else {
                                                            swept_pcs.iter().any(|sp| region_overlaps_region_interior_f64(sp, &oreg.region))
                                                        };
                                                        if !overlaps_or {
                                                            continue;
                                                        }
                                                    }
                                                    if oreg.cos_d.abs() <= 1e-6
                                                        && oreg.sin_d.abs() > 1e-9
                                                        && v[0].abs() <= 1e-9
                                                        && -v[1] * oreg.sin_d > 0.0
                                                    {
                                                        let ds_start = (oreg.axis_depth - bb.min.y * oreg.sin_d)
                                                            .min(oreg.axis_depth - bb.max.y * oreg.sin_d);
                                                        if oreg.d_lo <= ds_start + 1e-7 {
                                                            continue;
                                                        }
                                                    }
                                                    all_obs_ok = false;
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                    if all_obs_ok {
                                        return true;
                                    }
                                }
                            }
                            false
                        };

                        // Exact-coverage decomposition wrapper: checks complete removal OR monotone
                        // escape on `u_comp`, and if needed decomposes via:
                        //   1. active `ObsEntry::Region` cut boundary (`piece ∩ reg` vs `piece \ reg`)
                        //   2. interior `i_anch_local` bounding-box edges (cleanly splits L/U/C/O
                        //      `0.003 mm` collars into bars + corners up to 4 bbox splits)
                        //   3. midpoint bisection along longer bbox axis (up to 2 levels)
                        // Every split MUST pass the exact Clipper2 coverage certificate `rem <= BOOL_COV_EPS`.
                        // The recursive splitter only considers polygon obstacles.
                        // Preserve their original order even in dense sweep bins.
                        let split_obstacles = std::cell::LazyCell::new(|| {
                            cell_obs[kc].iter().copied().filter(|&oi| {
                                matches!(obstacles[oi], ObsEntry::Region { .. } | ObsEntry::ObliqueRegion(_))
                            }).collect::<Vec<_>>()
                        });
                        let certify_uncertain_piece = |kc: usize, za_c: f64, zb_c: f64, za_slab: f64, zb_slab: f64, u_comp: &Region, i_anch_local: Option<&[Region]>, pcs_buf: &mut Vec<([f64; 2], [f64; 2], f64)>| -> bool {
                            // Only the bbox splitter needs these Boolean intersections.
                            let ial_bb = std::cell::LazyCell::new(|| i_anch_local.and_then(|ial_pcs| {
                                let ubb = u_comp.bounds()?;
                                let clip_box = rect_region(ubb.min.x, ubb.min.y, ubb.max.x, ubb.max.y);
                                let mut min_x = f64::INFINITY;
                                let mut min_y = f64::INFINITY;
                                let mut max_x = f64::NEG_INFINITY;
                                let mut max_y = f64::NEG_INFINITY;
                                for r in ial_pcs {
                                    if let Ok(clipped) = r.intersection_unsimplified(&clip_box)
                                        && let Some(cb) = clipped.bounds()
                                    {
                                        min_x = min_x.min(cb.min.x);
                                        min_y = min_y.min(cb.min.y);
                                        max_x = max_x.max(cb.max.x);
                                        max_y = max_y.max(cb.max.y);
                                    }
                                }
                                if min_x.is_finite() {
                                    Some(cam_core::geom::Bounds::new(P2::new(min_x, min_y), P2::new(max_x, max_y)))
                                } else {
                                    None
                                }
                            }));
                            let mut v_targets_cache: Option<Vec<Region>> = None;
                            let mut stack: Vec<(Region, u8, u8)> = vec![(u_comp.clone(), 0, 0)];
                            let mut pops = 0usize;
                            while let Some((piece, bbox_depth, mid_depth)) = stack.pop() {
                                pops += 1;
                                if pops > 32 {
                                    return false;
                                }
                                if piece.area().abs() <= 1e-10 {
                                    continue;
                                }
                                // Both callers already tried single removal and vertical
                                // escape for the root before collecting nearby anchors.
                                // Every newly split child needs its own independent checks.
                                if pops > 1 && (matches!(certified_removed_by_single_obs(kc, za_c, zb_c, &piece, pcs_buf), Ok(true))
                                    || vertical_monotone_escape_ok(kc, za_slab, zb_slab, &piece))
                                {
                                    continue;
                                }
                                if let Some(ial) = i_anch_local
                                    && cert_lateral_escape_single(kc, za_slab, zb_slab, &piece, ial, pcs_buf)
                                {
                                    continue;
                                }
                                // 1. If an active `ObsEntry::Region` partially overlaps `piece`
                                // (e.g. a `±0.003 mm` `OuterSurvivor \ InnerCertified` wall collar),
                                // split directly along `reg` into `piece ∩ reg` and `piece \ reg`.
                                let mut chosen_split: Option<(Region, Region, u8, u8)> = None;
                                if has_obstacles && mid_depth < 2 {
                                    for &oi in split_obstacles.iter() {
                                        let split_reg_owned: Option<Region>;
                                        let split_reg_opt: Option<&Region> = match obstacles[oi] {
                                            ObsEntry::Region { idx, d_lo, d_hi }
                                                if d_lo <= za_c + 1e-6 && d_hi >= zb_c - 1e-6 =>
                                            {
                                                Some(&field.subcell_regions[idx].0)
                                            }
                                            ObsEntry::ObliqueRegion(idx) => {
                                                let oreg = &field.oblique_regions[idx];
                                                if oreg.sin_d.abs() <= 1e-9 && oreg.cos_d.abs() > 1e-6 {
                                                    let (z_src_lo, z_src_hi) = if oreg.cos_d > 0.0 {
                                                        (za_c, zb_c)
                                                    } else {
                                                        (2.0 * oreg.axis_depth - zb_c, 2.0 * oreg.axis_depth - za_c)
                                                    };
                                                    if oreg.d_lo <= z_src_lo + 1e-6 && oreg.d_hi >= z_src_hi - 1e-6 {
                                                        if oreg.cos_d < 0.0 {
                                                            split_reg_owned = Some(flip_y_region(&oreg.region));
                                                            split_reg_owned.as_ref()
                                                        } else {
                                                            Some(&oreg.region)
                                                        }
                                                    } else {
                                                        None
                                                    }
                                                } else {
                                                    None
                                                }
                                            }
                                            _ => None,
                                        };
                                        if let Some(reg) = split_reg_opt {
                                            if let (Ok(pin), Ok(pout)) = (piece.intersection_unsimplified(reg), piece.difference_unsimplified(reg))
                                                && pin.area().abs() > 1e-10
                                                && pout.area().abs() > 1e-10
                                                && poly_covered_by_pair_f64(&piece, &pin, &pout)
                                            {
                                                chosen_split = Some((pin, pout, bbox_depth, mid_depth + 1));
                                                break;
                                            }
                                            // Exact f64 half-plane split along `reg`'s bbox edges when
                                            // Clipper2 rounding of a diagonal fillet rejected `pin/pout`!
                                            if let (Some(pb_b), Some(rb)) = (piece.bounds(), reg.bounds()) {
                                                for &(is_x, coord) in &[
                                                    (true, rb.min.x),
                                                    (true, rb.max.x),
                                                    (false, rb.min.y),
                                                    (false, rb.max.y),
                                                ] {
                                                    let inside_span = if is_x {
                                                        coord > pb_b.min.x + 1e-6 && coord < pb_b.max.x - 1e-6
                                                    } else {
                                                        coord > pb_b.min.y + 1e-6 && coord < pb_b.max.y - 1e-6
                                                    };
                                                    if inside_span
                                                        && let Some((a, b)) = split_single_loop_halfplane_f64(&piece, is_x, coord)
                                                        && poly_covered_by_pair_f64(&piece, &a, &b)
                                                    {
                                                        chosen_split = Some((a, b, bbox_depth, mid_depth + 1));
                                                        break;
                                                    }
                                                }
                                                if chosen_split.is_some() {
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                }
                                // 1b. If `piece` straddles an adjacent vertical landing target
                                // (e.g. a sloping tab-ramp crescent overhanging a contour wall by 0.003 mm),
                                // split into `piece ∩ vt` and `piece \ vt_shrunk` ONLY when `pa ∪ pb`
                                // covers 100% of `piece` in EXACT unquantized f64!
                                if chosen_split.is_none() && mid_depth < 2 {
                                    let vts = v_targets_cache.get_or_insert_with(|| vertical_landing_targets(kc, za_slab, zb_slab));
                                    for vt in vts.iter() {
                                        let vt_in = vt.inflate(-0.002);
                                        let in_mask = if vt_in.is_empty() { vt } else { &vt_in };
                                        if let Ok(pin) = piece.intersection_unsimplified(in_mask)
                                            && pin.area().abs() > RAW_AREA_EPS
                                            && pin.area().abs() < piece.area().abs() - RAW_AREA_EPS
                                        {
                                            let vt_sh = vt.inflate(-0.004);
                                            let sub_mask = if vt_sh.is_empty() { in_mask } else { &vt_sh };
                                            if let Ok(pout) = piece.difference_unsimplified(sub_mask)
                                                && pout.area().abs() > RAW_AREA_EPS
                                                && pout.area().abs() < piece.area().abs() - RAW_AREA_EPS
                                                && poly_covered_by_pair_f64(&piece, &pin, &pout)
                                            {
                                                chosen_split = Some((pin, pout, bbox_depth, mid_depth + 1));
                                                break;
                                            }
                                        }
                                    }
                                }
                                let Some(bb) = piece.bounds() else { return false };
                                // 2. Split along an interior bounding-box edge of `i_anch_local` so
                                // L-, U-, C-, and O-shaped `0.003 mm` collars decompose into bars
                                // and corners that each escape monotonically into `i_anch_local`.
                                if chosen_split.is_none() && bbox_depth < 4 {
                                    let (ci_s, cj_s) = (kc % nx, kc / nx);
                                    let mut x_cands: Vec<f64> = vec![grid_x(ci_s), grid_x(ci_s + 1)];
                                    let mut y_cands: Vec<f64> = vec![grid_y(cj_s), grid_y(cj_s + 1)];
                                    if let Some(ib) = ial_bb.as_ref() {
                                        x_cands.push(ib.min.x);
                                        x_cands.push(ib.max.x);
                                        y_cands.push(ib.min.y);
                                        y_cands.push(ib.max.y);
                                    }
                                    for &cx in &x_cands {
                                        if cx > bb.min.x + 5e-5 && cx < bb.max.x - 5e-5 {
                                            if let Some((a, b)) = split_single_loop_halfplane_f64(&piece, true, cx)
                                                && poly_covered_by_pair_f64(&piece, &a, &b)
                                            {
                                                chosen_split = Some((a, b, bbox_depth + 1, mid_depth));
                                                break;
                                            }
                                            let cx_q = (cx * 1000.0).round() * 1e-3;
                                            if cx_q > bb.min.x + 5e-5 && cx_q < bb.max.x - 5e-5 {
                                                // Try exact zero-overlap `cx_q` first so C/U-shaped collars
                                                // cleanly sever their arms at `ib.min.x`/`ib.max.x` without
                                                // leaving 1 um ears; fall back to `cx_q +/- 1e-3` only if needed.
                                                for ov in [0.0_f64, 1e-3] {
                                                    if ov > 0.0 && (cx_q + ov >= bb.max.x - 1e-6 || cx_q - ov <= bb.min.x + 1e-6) {
                                                        continue;
                                                    }
                                                    let box_a = rect_region(bb.min.x - 1e-3, bb.min.y - 1e-3, cx_q + ov, bb.max.y + 1e-3);
                                                    let box_b = rect_region(cx_q - ov, bb.min.y - 1e-3, bb.max.x + 1e-3, bb.max.y + 1e-3);
                                                    if let (Ok(a), Ok(b)) = (piece.intersection_unsimplified(&box_a), piece.intersection_unsimplified(&box_b))
                                                        && a.area().abs() > 1e-10
                                                        && b.area().abs() > 1e-10
                                                        && poly_covered_by_pair_f64(&piece, &a, &b)
                                                    {
                                                        chosen_split = Some((a, b, bbox_depth + 1, mid_depth));
                                                        break;
                                                    }
                                                }
                                                if chosen_split.is_some() {
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                    if chosen_split.is_none() {
                                        for &cy in &y_cands {
                                            if cy > bb.min.y + 5e-5 && cy < bb.max.y - 5e-5 {
                                                if let Some((a, b)) = split_single_loop_halfplane_f64(&piece, false, cy)
                                                    && poly_covered_by_pair_f64(&piece, &a, &b)
                                                {
                                                    chosen_split = Some((a, b, bbox_depth + 1, mid_depth));
                                                    break;
                                                }
                                                let cy_q = (cy * 1000.0).round() * 1e-3;
                                                if cy_q > bb.min.y + 5e-5 && cy_q < bb.max.y - 5e-5 {
                                                    for ov in [0.0_f64, 1e-3] {
                                                        if ov > 0.0 && (cy_q + ov >= bb.max.y - 1e-6 || cy_q - ov <= bb.min.y + 1e-6) {
                                                            continue;
                                                        }
                                                        let box_a = rect_region(bb.min.x - 1e-3, bb.min.y - 1e-3, bb.max.x + 1e-3, cy_q + ov);
                                                        let box_b = rect_region(bb.min.x - 1e-3, cy_q - ov, bb.max.x + 1e-3, bb.max.y + 1e-3);
                                                        if let (Ok(a), Ok(b)) = (piece.intersection_unsimplified(&box_a), piece.intersection_unsimplified(&box_b))
                                                            && a.area().abs() > 1e-10
                                                            && b.area().abs() > 1e-10
                                                            && poly_covered_by_pair_f64(&piece, &a, &b)
                                                        {
                                                            chosen_split = Some((a, b, bbox_depth + 1, mid_depth));
                                                            break;
                                                        }
                                                    }
                                                    if chosen_split.is_some() {
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                                // 3. Fallback: midpoint bisection along longer bbox axis (up to 2 levels).
                                let (pa, pb, next_bbox, next_mid) = if let Some(s) = chosen_split {
                                    s
                                } else {
                                    let max_mid = if piece.area().abs() <= 0.02 { 3 } else { 2 };
                                    if mid_depth >= max_mid {
                                        if matches!(certified_removed_by_obs_cover(kc, za_c, zb_c, &piece, pcs_buf), Ok(true)) {
                                            continue;
                                        }
                                        return false;
                                    }
                                    let dx = bb.max.x - bb.min.x;
                                    let dy = bb.max.y - bb.min.y;
                                    let split_x = if dx >= dy * 4.0 {
                                        true
                                    } else if dy >= dx * 4.0 {
                                        false
                                    } else if mid_depth % 2 == 0 {
                                        dx >= dy
                                    } else if dx < dy {
                                        dx > 0.004 + 1e-6
                                    } else {
                                        dy <= 0.004 + 1e-6
                                    };
                                    let coord = if split_x {
                                        0.5 * (bb.min.x + bb.max.x)
                                    } else {
                                        0.5 * (bb.min.y + bb.max.y)
                                    };
                                    if let Some((a, b)) = split_single_loop_halfplane_f64(&piece, split_x, coord) {
                                        (a, b, bbox_depth, mid_depth + 1)
                                    } else {
                                        let (box_a, box_b) = if split_x {
                                            let mx_q = (coord * 1000.0).round() * 1e-3;
                                            (
                                                rect_region(bb.min.x - 1e-3, bb.min.y - 1e-3, mx_q + 1e-3, bb.max.y + 1e-3),
                                                rect_region(mx_q - 1e-3, bb.min.y - 1e-3, bb.max.x + 1e-3, bb.max.y + 1e-3),
                                            )
                                        } else {
                                            let my_q = (coord * 1000.0).round() * 1e-3;
                                            (
                                                rect_region(bb.min.x - 1e-3, bb.min.y - 1e-3, bb.max.x + 1e-3, my_q + 1e-3),
                                                rect_region(bb.min.x - 1e-3, my_q - 1e-3, bb.max.x + 1e-3, bb.max.y + 1e-3),
                                            )
                                        };
                                        let Ok(a) = piece.intersection_unsimplified(&box_a) else { return false };
                                        let Ok(b) = piece.intersection_unsimplified(&box_b) else { return false };
                                        (a, b, bbox_depth, mid_depth + 1)
                                    }
                                };
                                // R39-P0-02: Exact unquantized, unsimplified coverage invariant
                                // `piece ⊆ pa ∪ pb` directly against the actual certified children
                                // (ZERO Clipper2 union simplification, ZERO `BOOL_COV_EPS` loss!).
                                if !poly_covered_by_pair_f64(&piece, &pa, &pb) {
                                    return false;
                                }
                                for child in [pa, pb] {
                                    if child.loops().len() == 1 {
                                        if child.area().abs() > 1e-10 {
                                            stack.push((child, next_bbox, next_mid));
                                        }
                                    } else {
                                        let Ok(subs) = try_split_region_components(&child) else { return false };
                                        for sub in subs {
                                            if sub.area().abs() > 1e-10 {
                                                stack.push((sub, next_bbox, next_mid));
                                            }
                                        }
                                    }
                                }
                            }
                            true
                        };

                        // Helper: verify one unanchored/uncertain CAD-restricted candidate polygon `cand`:
                        // - Step B1: certified complete removal over `[za_c, zb_c]`
                        // - Step B2: exact analytical 3D survival + joint rotary CAD membership at `(px, py, zp)`
                        // - Step B3: fail-closed `Attachment::Indeterminate` (ZERO area exemption!)
                        let verify_cand = |kc: usize, za_c: f64, zb_c: f64, cand: &Region, outer_connected: bool, is_rotary_cad: bool, pts_buf: &mut Vec<[f64; 2]>, removal: std::result::Result<bool, &'static str>| -> Option<Attachment> {
                            match removal {
                                Ok(true) => return None,
                                Err(msg) => return Some(Attachment::Indeterminate(msg.to_string())),
                                Ok(false) => {}
                            }
                            // Step B2: Exact analytical 3D survival + joint CAD membership at the EXACT
                            // resolved ray coordinate (`R30-P0-02`, `R30-P1-02`, `R31-P0-03`, `R31-P1-03`)!
                            region_witness_points(cand, true, pts_buf);
                            let prism_has_wall = if is_rotary_cad {
                                rotary_mesh.is_some_and(|mesh| {
                                    mesh.any_tri_intersects_prism(kc, this_mc, cand, za_c, zb_c, Some(pts_buf))
                                })
                            } else {
                                false
                            };
                            if pts_buf.is_empty() {
                                return Some(Attachment::Indeterminate(
                                    "cannot sample interior witness of unanchored CAD fragment".to_string(),
                                ));
                            }
                            let zm = 0.5 * (za_c + zb_c);
                            let z_eps = (1e-4_f64).min(0.25 * (zb_c - za_c));
                            let z_probes = [za_c + z_eps, zm, zb_c - z_eps];
                            let mut any_real_survivor = false;
                            let mut any_unknown_3d = false;
                            let mut any_cad_ambig = false;
                            let mut any_cad_hit = false;
                            for &[px, py] in pts_buf.iter() {
                                for &zp in &z_probes {
                                    if is_rotary_cad {
                                        let Some(mesh) = rotary_mesh else {
                                            return Some(Attachment::Indeterminate("missing rotary mesh".to_string()));
                                        };
                                        match mesh.point_3d_in_comp(kc, this_mc, px, py, zp) {
                                            Ok(Some([rx, ry])) => {
                                                any_cad_hit = true;
                                                if cand.contains(P2::new(rx, ry)) {
                                                    match pt_class_3d(kc, rx, ry, zp) {
                                                        crate::cmd::cam_field::CutPtClass::Survives => {
                                                            any_real_survivor = true;
                                                            break;
                                                        }
                                                        crate::cmd::cam_field::CutPtClass::Unknown => {
                                                            any_unknown_3d = true;
                                                        }
                                                        crate::cmd::cam_field::CutPtClass::Removed => {}
                                                    }
                                                }
                                            }
                                            Ok(None) => {}
                                            Err(()) => any_cad_ambig = true,
                                        }
                                    } else {
                                        any_cad_hit = true;
                                        match pt_class_3d(kc, px, py, zp) {
                                            crate::cmd::cam_field::CutPtClass::Survives => {
                                                any_real_survivor = true;
                                                break;
                                            }
                                            crate::cmd::cam_field::CutPtClass::Unknown => {
                                                any_unknown_3d = true;
                                            }
                                            crate::cmd::cam_field::CutPtClass::Removed => {}
                                        }
                                    }
                                }
                                if any_real_survivor {
                                    break;
                                }
                            }
                            if any_real_survivor {
                                if is_rotary_chord_shaving(cand, za_c, zb_c) {
                                    return None;
                                }
                                if !outer_connected && !outer_truncated {
                                    return Some(Attachment::Detached);
                                }
                                return Some(Attachment::Indeterminate(format!(
                                    "uncertain CAD fragment could not be certified attached (cell=({},{}) z=[{:.4},{:.4}] area={:.6})",
                                    kc % nx,
                                    kc / nx,
                                    za_c,
                                    zb_c,
                                    cand.area().abs()
                                )));
                            }
                            if any_unknown_3d {
                                return Some(Attachment::Indeterminate(
                                    "unanchored CAD witness fell inside swept chord-error uncertainty band".to_string(),
                                ));
                            }
                            // R31-P0-03: Exclude rotary cavity air ONLY when ZERO witnesses hit `this_mc`,
                            // ZERO boundary ambiguity occurred, AND ZERO triangles of ANY orientation
                            // (including vertical walls!) intersect `cand × [za_c, zb_c]`!
                            if is_rotary_cad && !any_cad_hit && !any_cad_ambig && !prism_has_wall {
                                return None;
                            }
                            // Step B3: ZERO area exemption — fail closed `Indeterminate`!
                            Some(Attachment::Indeterminate(
                                "unanchored CAD fragment could not be certified completely removed".to_string(),
                            ))
                        };

                        // Iterate EVERY `outer_g` node in `inspect_set`:
                        // - Zone 2 (`!outer_g.anchored[u]`): disconnected even in `S_outer` -> restrict to CAD & verify_cand!
                        // - Zone 3 (`outer_g.anchored[u]`): subtract certified `I_anch` in `(kc, [za, zb])`,
                        //   restrict uncertain residual to CAD, and require Step B1 OR Step M (Monotone-Escape)
                        //   — NEVER discharge an entire outer component just because it overlaps `I_anch`!
                        let mut runs: Vec<(std::ops::Range<usize>, std::result::Result<Region, ()>)> = Vec::new();
                        let mut last_xy: Option<(Region, Vec<Region>, std::result::Result<Region, ()>)> = None;
                        for u in cb_start..cb_end {
                            let za = outer_g.lo[u];
                            let zb = outer_g.hi[u];
                            let outer_conn = outer_g.anchored[u];

                            // Fast path for identical anchored `Rect` / `Poly` matching `inner_g` exactly:
                            if outer_conn {
                                let rci = raw_cell_idx[&kc];
                                if let CompShape::Rect { box4: ob, .. } = outer_g.shape[u] {
                                    let exact_rect_match = z_candidates(
                                        &inner_g.lo, &inner_g.hi, inner_g.cell_start[rci], inner_g.cell_start[rci + 1],
                                        inner_g.cell_z_sorted[rci], zb - 1e-5, za + 1e-5,
                                    ).any(|iv| {
                                        inner_g.anchored[iv]
                                            && inner_g.lo[iv] <= za + 1e-5
                                            && inner_g.hi[iv] >= zb - 1e-5
                                            && matches!(inner_g.shape[iv], CompShape::Rect { box4: ib, .. }
                                                if (ib[0] - ob[0]).abs() <= 1e-9
                                                    && (ib[1] - ob[1]).abs() <= 1e-9
                                                    && (ib[2] - ob[2]).abs() <= 1e-9
                                                    && (ib[3] - ob[3]).abs() <= 1e-9)
                                    });
                                    if exact_rect_match {
                                        continue;
                                    }
                                }
                            }

                            let sh_reg = shape_to_region(&outer_g.shape[u]);
                            let i_anch_cell = if outer_conn {
                                inner_anchored_pieces_in_cell(kc, za, zb)
                            } else {
                                None
                            };
                            let anchors = i_anch_cell.unwrap_or_default();
                            let result = if let Some((shape, old, work)) = &last_xy
                                && shape.loops() == sh_reg.loops() && same_regions(old, &anchors)
                            {
                                work.clone()
                            } else {
                                let work = outer_residual(&sh_reg, &anchors);
                                last_xy = Some((sh_reg, anchors, work.clone()));
                                work
                            };
                            if let Ok(work) = &result {
                                if work.area().abs() <= RAW_AREA_EPS {
                                    continue;
                                }
                                // Each subtraction was audited at its OWN depth. We can
                                // now prove the same residual over the combined prism.
                                if top_down && target_xy.is_some()
                                    && let Some((run, Ok(prev))) = runs.last_mut()
                                    && extend_flat_run(run, u, &outer_g.anchored, &outer_g.lo, &outer_g.hi, prev, work)
                                {
                                    continue;
                                }
                            }
                            runs.push((u..u + 1, result));
                        }

                        let anchored_near = |z0: f64, z1: f64| -> Option<Vec<Region>> {
                            let (ci, cj) = (kc % nx, kc / nx);
                            let mut acc: Vec<Region> = Vec::new();
                            for dj in -1isize..=1 {
                                let nj = cj as isize + dj;
                                if nj < 0 || nj >= ny as isize {
                                    continue;
                                }
                                for di in -1isize..=1 {
                                    let ni = ci as isize + di;
                                    if ni < 0 || ni >= nx as isize {
                                        continue;
                                    }
                                    let nk = (nj as usize) * nx + (ni as usize);
                                    if let Some(pcs) = inner_anchored_pieces_in_cell(nk, z0, z1) {
                                        acc.extend(pcs);
                                    }
                                }
                            }
                            (!acc.is_empty()).then_some(acc)
                        };
                        let floor_lo = field.stock - 0.0001;
                        let bottom = std::cell::LazyCell::new(|| anchored_near(floor_lo, field.stock));
                        // For one-sided stock the destination prism is fixed. Only
                        // cache that proof, never the source slab's escape/removal.
                        let floor_tests = std::cell::RefCell::new(Vec::<(Region, bool)>::new());
                        let lands_on_floor = |part: &Region, buf: &mut Vec<([f64; 2], [f64; 2], f64)>| {
                            let Some(anchors) = bottom.as_deref() else { return false };
                            if let Some((_, ok)) = floor_tests.borrow().iter().rev()
                                .find(|(r, _)| r.loops() == part.loops())
                            {
                                return *ok;
                            }
                            let ok = poly_covered_by_union_f64(part, anchors)
                                || vertical_monotone_escape_ok(kc, floor_lo, field.stock, part)
                                || cert_lateral_escape_single(kc, floor_lo, field.stock, part, anchors, buf);
                            let mut cache = floor_tests.borrow_mut();
                            if cache.len() == 128 {
                                cache.clear();
                            }
                            cache.push((part.clone(), ok));
                            ok
                        };
                        let mut perf = CheckBPerf {
                            nodes: cb_end - cb_start,
                            runs: runs.len(),
                            ..Default::default()
                        };
                        // Multiple components can interleave in the same slab. Reuse the
                        // exact XY partition even when their depth proofs must stay separate.
                        let mut partitions: Vec<(Region, FlatCandidates)> = Vec::new();
                        'runs: for (run, result) in runs {
                            let Ok(work_reg) = result else {
                                first_indeterminate.get_or_insert_with(|| "2D difference failed while isolating uncertain outer stock".to_string());
                                continue;
                            };
                            let flat_xy = if let Some(cad) = target_xy {
                                let idx = if let Some(i) = partitions.iter().rposition(|(reg, _)| reg.loops() == work_reg.loops()) {
                                    i
                                } else {
                                    let xy = match flat_candidates(&work_reg, cad, target_bands) {
                                        Ok(xy) => xy,
                                        Err(msg) => {
                                            first_indeterminate.get_or_insert_with(|| msg.to_string());
                                            continue;
                                        }
                                    };
                                    if partitions.len() == 8 {
                                        partitions.remove(0);
                                    }
                                    partitions.push((work_reg.clone(), xy));
                                    partitions.len() - 1
                                };
                                Some(&partitions[idx].1)
                            } else {
                                None
                            };
                            let outer_conn = outer_g.anchored[run.start];
                            let mut pending = vec![run];
                            while let Some(span) = pending.pop() {
                                perf.attempts += 1;
                                let mut retry = false;
                                let za = outer_g.lo[span.start];
                                let zb = outer_g.hi[span.end - 1];
                                let combined = span.len() > 1;
                                let mut span_issue: Option<String> = None;

                                // Lazily collect 3x3 local anchored original polygons (`ZERO` simplifying union!)
                                // shared across partial/full collapsed-CAD certification and `c_comps` verification.
                                let nearby = std::cell::LazyCell::new(|| anchored_near(za, zb));
                                // Use the same complete slab proofs for unrounded covers and
                                // ordinary candidates. A disconnected outer node can only be
                                // discharged here by proving removal over the full Z interval.
                                let certify_slab = |piece: &Region,
                                                    buf: &mut Vec<([f64; 2], [f64; 2], f64)>| {
                                    if outer_conn {
                                        if matches!(certified_removed_by_single_obs(kc, za, zb, piece, buf), Ok(true))
                                            || vertical_monotone_escape_ok(kc, za, zb, piece)
                                        {
                                            return true;
                                        }
                                        if certify_uncertain_piece(kc, za, zb, za, zb, piece, nearby.as_deref(), buf) {
                                            return true;
                                        }
                                    }
                                    matches!(certified_removed_by_obs_cover(kc, za, zb, piece, buf), Ok(true))
                                };
                                // A micron Boolean can both lose actual CAD and include adjacent
                                // waste. Resolve only the original f64 overlap, over its full depth.
                                // For one-sided stock, every survivor also reaches the bottom band.
                                // It still needs an independently anchored landing or a certified
                                // lateral path there, even when the outer graph is connected.
                                let refine_flat = |work: &Region, cad: &Region| {
                                    let mut buf = Vec::new();
                                    certify_flat_overlap(work, cad, |piece| {
                                        certify_flat_piece(piece, |part| {
                                            if matches!(certified_removed_by_single_obs(kc, za, zb, part, &mut buf), Ok(true)) {
                                                return true;
                                            }
                                            if !outer_conn {
                                                return false;
                                            }
                                            if vertical_monotone_escape_ok(kc, za, zb, part) {
                                                return true;
                                            }
                                            if top_down && floor_lo > za && lands_on_floor(part, &mut buf) {
                                                return true;
                                            }
                                            nearby.as_deref().is_some_and(|anchors| {
                                                poly_covered_by_union_f64(part, anchors)
                                                    || cert_lateral_escape_single(kc, za, zb, part, anchors, &mut buf)
                                            })
                                        }) || certify_slab(piece, &mut buf)
                                    })
                                };

                                // The same whole overlap can be requested by the partition
                                // audit and by several rounded candidate components.
                                let mut whole_proof = None;
                                let mut refine_whole = |cad: &Region| {
                                    *whole_proof.get_or_insert_with(|| {
                                        let certified = refine_flat(&work_reg, cad);
                                        perf.refinements += 1;
                                        if certified {
                                            perf.certified += 1;
                                        } else if attach_perf && !combined && perf.refinements == 1 {
                                            solidcraft_geom::note!(
                                                "[attach-perf] flat-refine cell=({},{}) z=[{za:.4},{zb:.4}] work_area={:.6} top_down={top_down} certified=false bb={:?}",
                                                kc % nx, kc / nx, work_reg.area().abs(), work_reg.bounds()
                                            );
                                        }
                                        certified
                                    })
                                };
                                // Restrict `work_reg` to intended CAD FIRST (`R29-P1-02` & `R30-P1-02`)!
                                let mut used_collapsed = false;
                                let rotary_parts;
                                let (c_comps, za_c, zb_c, is_rotary_cad) = if let (Some(t_xy), Some(xy)) = (target_xy, flat_xy) {
                                    let residual_ok = match &xy.audit {
                                        FlatAudit::Complete => true,
                                        FlatAudit::Remainder(rem) => refine_flat(rem, t_xy),
                                        FlatAudit::Whole => refine_whole(t_xy),
                                        FlatAudit::Collapsed => {
                                            certify_slab(&work_reg, &mut inner_pcs_buf)
                                                || refine_whole(t_xy)
                                        }
                                    };
                                    if !residual_ok && (matches!(&xy.audit, FlatAudit::Collapsed)
                                        || !certify_slab(&work_reg, &mut inner_pcs_buf))
                                    {
                                        if !combined {
                                            diag_flat_collapsed_cad.set(diag_flat_collapsed_cad.get() + 1);
                                        }
                                        span_issue = Some(if matches!(&xy.audit, FlatAudit::Collapsed) {
                                            "flat outer raw CAD overlap collapsed under micron quantization".to_string()
                                        } else {
                                            format!(
                                                "flat CAD overlap partially collapsed under micron quantization (cell=({},{}) z=[{za:.4},{zb:.4}] outer_conn={outer_conn} bb={:?})",
                                                kc % nx, kc / nx, work_reg.bounds()
                                            )
                                        });
                                    }
                                    (&xy.parts, za, zb, false)
                                } else if has_witnesses {
                                    // Fast exact superset certification BEFORE expensive 71k-tri rotary clipping:
                                    // If the ENTIRE superset `work_reg` is already certified removed or
                                    // monotonically attached to `ial`, then EVERY subset `work_reg ∩ CAD`
                                    // inside it is provably certified too (eliminates 100k+ redundant curved-STEP
                                    // triangle clips on anchored wall collars while preserving 100% soundness!).
                                    if certify_slab(&work_reg, &mut inner_pcs_buf) {
                                        continue;
                                    }
                                    match rotary_overlap_regions(kc, &work_reg, za, zb, outer_conn, &diag_rotary_collapsed_tri) {
                                        Ok(Some((creg, zac, zbc, uc))) => {
                                            used_collapsed = uc;
                                            let Ok(parts) = try_split_region_components(&creg) else {
                                                first_indeterminate.get_or_insert_with(|| "orphaned hole loop during outer CAD splitting".to_string());
                                                continue;
                                            };
                                            rotary_parts = parts;
                                            (&rotary_parts, zac, zbc, true)
                                        }
                                        Ok(None) => continue,
                                        Err(()) => {
                                            if first_indeterminate.is_none() {
                                                first_indeterminate = Some(
                                                    "rotary outer raw attribution failed or was ambiguous".to_string(),
                                                );
                                            }
                                            continue;
                                        }
                                    }
                                } else {
                                    continue;
                                };
                                for c_comp in c_comps {
                                    if c_comp.area().abs() <= RAW_AREA_EPS {
                                        continue;
                                    }
                                    if outer_conn {
                                        // Fast check: Step B1 complete removal OR vertical +Z/-Z escape before building 3x3 union!
                                        if matches!(certified_removed_by_single_obs(kc, za_c, zb_c, c_comp, &mut inner_pcs_buf), Ok(true)) {
                                            continue;
                                        }
                                        if vertical_monotone_escape_ok(kc, za, zb, c_comp) {
                                            continue;
                                        }
                                        if certify_uncertain_piece(kc, za_c, zb_c, za, zb, c_comp, nearby.as_deref(), &mut inner_pcs_buf) {
                                            continue;
                                        }
                                    }
                                    if used_collapsed {
                                        diag_rotary_collapsed_tri.set(diag_rotary_collapsed_tri.get() + 1);
                                        if span_issue.is_none() {
                                            span_issue = Some(
                                                "rotary outer raw attribution failed or was ambiguous".to_string(),
                                            );
                                        }
                                        continue;
                                    }
                                    // Try a multi-cutter cover before refining every strip.
                                    // Pass the same result through to witness classification.
                                    let removal = certified_removed_by_obs_cover(kc, za_c, zb_c, c_comp, &mut inner_pcs_buf);
                                    if matches!(removal, Ok(true)) {
                                        continue;
                                    }
                                    if outer_conn && target_xy.is_some_and(&mut refine_whole) {
                                        // This proof covered the entire unquantized intersection.
                                        break;
                                    }
                                    if combined {
                                        // A failed combined proof is never a verdict. Do not
                                        // sample witnesses at synthetic merged depths.
                                        retry = true;
                                        break;
                                    }
                                    match verify_cand(kc, za_c, zb_c, c_comp, outer_conn, is_rotary_cad, &mut r_pts_buf, removal) {
                                        Some(Attachment::Detached) => {
                                            cb_detached = true;
                                            break 'runs;
                                        }
                                        Some(Attachment::Indeterminate(why)) => {
                                            if span_issue.is_none() {
                                                span_issue = Some(why);
                                            }
                                        }
                                        _ => {}
                                    }
                                }
                                if combined && (retry || span_issue.is_some()) {
                                    perf.retries += 1;
                                    let mid = span.start + span.len() / 2;
                                    pending.push(mid..span.end);
                                    pending.push(span.start..mid);
                                } else if let Some(issue) = span_issue {
                                    first_indeterminate.get_or_insert(issue);
                                    // Connected outer stock can only add uncertainty.
                                    // Never skip other runs, especially disconnected ones.
                                    break;
                                }
                            }
                        }
                        (
                            cb_detached,
                            first_indeterminate,
                            [
                                diag_rotary_collapsed_tri.get(),
                                diag_flat_collapsed_cad.get(),
                                diag_vertical_landing_rejected.get(),
                                diag_step_m_seam_void_rejected.get(),
                            ],
                            perf,
                        )
                        };
                        let mut totals = CheckBPerf::default();
                        let check_b_result = ordered_cells(
                            check_cells.len(),
                            check_b_cell,
                            |_, (cb_det, cb_why, [rot, flat, vertical, seam], perf)| -> std::result::Result<(), ()> {
                                totals.nodes += perf.nodes;
                                totals.runs += perf.runs;
                                totals.attempts += perf.attempts;
                                totals.retries += perf.retries;
                                totals.refinements += perf.refinements;
                                totals.certified += perf.certified;
                                diag_rotary_collapsed_tri.set(diag_rotary_collapsed_tri.get() + rot);
                                diag_flat_collapsed_cad.set(diag_flat_collapsed_cad.get() + flat);
                                diag_vertical_landing_rejected.set(diag_vertical_landing_rejected.get() + vertical);
                                diag_step_m_seam_void_rejected.set(diag_step_m_seam_void_rejected.get() + seam);
                                if first_indeterminate.is_none() {
                                    first_indeterminate = cb_why;
                                }
                                if cb_det { Err(()) } else { Ok(()) }
                            },
                        );
                        if attach_perf {
                            solidcraft_geom::note!(
                                "[attach-perf] check-b-done detached={} check_b_ms={} total_ms={} inspected_nodes={} residual_runs={} attempts={} retries={} refinements={} certified={}",
                                check_b_result.is_err(),
                                check_b_t0.elapsed().as_millis(),
                                attach_t0.elapsed().as_millis(),
                                totals.nodes, totals.runs, totals.attempts, totals.retries, totals.refinements, totals.certified
                            );
                        }
                        if check_b_result.is_err() {
                            if let Some(st) = stats.as_deref_mut() {
                                st.unwitnessed_components_entered += diag_unwitnessed_entered.get();
                                st.outward_inner_portals_tested += diag_outward_tested.get();
                                st.outward_inner_portals_rejected += diag_outward_rejected.get();
                                st.oblique_arc_obstacles_processed += diag_oblique_arcs.get();
                                st.oblique_arc_eroded_applied += diag_oblique_arcs_eroded.get();
                                st.oblique_arc_inner_applied += diag_oblique_arcs_inner.get();
                                st.oblique_arc_outer_applied += diag_oblique_arcs_outer.get();
                                st.partial_obs_recovered += diag_partial_obs_recovered.get();
                                st.orth_flat_obs_recovered += diag_orth_flat_obs_recovered.get();
                                st.orth_reg_obs_recovered += diag_orth_reg_obs_recovered.get();
                                st.gen_quad_obs_recovered += diag_gen_quad_obs_recovered.get();
                                st.stationary_ball_obs_recovered += diag_stationary_ball_obs_recovered.get();
                                st.rotary_collapsed_tri_rejected += diag_rotary_collapsed_tri.get();
                                st.flat_collapsed_cad_rejected += diag_flat_collapsed_cad.get();
                                st.vertical_landing_rejected += diag_vertical_landing_rejected.get();
                                st.step_m_seam_void_rejected += diag_step_m_seam_void_rejected.get();
                            }
                            return Attachment::Detached;
                        }
                    }
                }
            }
            if comp_ambiguous_waste && eroded_stock_nodes.is_empty() && first_indeterminate.is_none() {
                first_indeterminate = Some(
                    "cannot disambiguate intended part from adjacent anchored waste on the planning grid".to_string(),
                );
            }
        }
        // R31-P1-01, R32-P0-03 & R33-P0-03: Authoritative component reconciliation across EVERY
        // validated solid `mc ∈ m.all_comps`! No rotary CAD component may silently vanish before
        // `Attachment::Held` — any unwitnessed component is certified ONLY if every touched
        // surviving cell is 100% obstacle-free, full-blank, full-cell uncut anchored stock!
        if let Some(m) = rotary_mesh {
            for &mc in &m.all_comps {
                if raw_checked_comps.contains(&mc) {
                    continue;
                }
                diag_unwitnessed_entered.set(diag_unwitnessed_entered.get() + 1);
                let Some(cells) = unwitnessed_by_comp.get(&mc) else {
                    // Component had zero witnesses AND zero unquantized stock-cell overlaps:
                    // confirm whether ANY cell touching `mc` still has raw stock; if so, fail closed!
                    let any_stock_cell = (0..n_cells).any(|kc| {
                        cell_has_raw_stock[kc]
                            && m.cell_all_tri_lists[kc].iter().any(|&ti| m.tri_comp[ti] == mc)
                    });
                    if any_stock_cell && first_indeterminate.is_none() {
                        first_indeterminate = Some(
                            "validated rotary CAD component was unaccounted for during attachment check".to_string(),
                        );
                    }
                    continue;
                };
                if first_indeterminate.is_none() {
                    let any_uncertified = cells.iter().any(|&kc| {
                        if !cell_has_raw_stock[kc] {
                            return false;
                        }
                        if has_obstacles && !cell_obs[kc].is_empty() {
                            return true;
                        }
                        let (ci, cj) = (kc % nx, kc / nx);
                        let (cx0, cx1) = (grid_x(ci), grid_x(ci + 1));
                        let (cy0, cy1) = (grid_y(cj), grid_y(cj + 1));
                        let mut all_z_full_rect = true;
                        stock_after.for_each_non_disc_cell_interval(kc, |rlo, rhi| {
                            if rhi - rlo > MAT_MIN_MM {
                                let full_blank = blank_sec.is_none_or(|bs| {
                                    bs.y_span_intersection_over_slab(rlo, rhi)
                                        .is_some_and(|(by0, by1)| by0 <= cy0 + 1e-6 && by1 >= cy1 - 1e-6)
                                });
                                let covered = full_blank
                                    && (cell_start[kc]..cell_start[kc + 1]).any(|u| {
                                        node_anchored[u]
                                            && (node_lo[u] - half_z) <= rlo + 1e-4
                                            && (node_hi[u] + half_z) >= rhi - 1e-4
                                            && matches!(node_shape[u], CompShape::Rect { box4: b, .. }
                                                if b[0] <= cx0 + 1e-4
                                                    && b[1] <= cy0 + 1e-4
                                                    && b[2] >= cx1 - 1e-4
                                                    && b[3] >= cy1 - 1e-4)
                                    });
                                if !covered {
                                    all_z_full_rect = false;
                                }
                            }
                        });
                        !all_z_full_rect
                    });
                    if any_uncertified {
                        first_indeterminate = Some(
                            "completely unwitnessed rotary CAD component could not be certified attached".to_string(),
                        );
                    }
                }
            }
        }
    }
    if let Some(st) = stats.as_deref_mut() {
        st.unwitnessed_components_entered += diag_unwitnessed_entered.get();
        st.outward_inner_portals_tested += diag_outward_tested.get();
        st.outward_inner_portals_rejected += diag_outward_rejected.get();
        st.oblique_arc_obstacles_processed += diag_oblique_arcs.get();
        st.oblique_arc_eroded_applied += diag_oblique_arcs_eroded.get();
        st.oblique_arc_inner_applied += diag_oblique_arcs_inner.get();
        st.oblique_arc_outer_applied += diag_oblique_arcs_outer.get();
        st.partial_obs_recovered += diag_partial_obs_recovered.get();
                    st.orth_flat_obs_recovered += diag_orth_flat_obs_recovered.get();
                    st.orth_reg_obs_recovered += diag_orth_reg_obs_recovered.get();
                    st.gen_quad_obs_recovered += diag_gen_quad_obs_recovered.get();
                    st.stationary_ball_obs_recovered += diag_stationary_ball_obs_recovered.get();
        st.rotary_collapsed_tri_rejected += diag_rotary_collapsed_tri.get();
        st.flat_collapsed_cad_rejected += diag_flat_collapsed_cad.get();
        st.vertical_landing_rejected += diag_vertical_landing_rejected.get();
        st.step_m_seam_void_rejected += diag_step_m_seam_void_rejected.get();
    }
    match first_indeterminate {
        Some(why) => Attachment::Indeterminate(why),
        None => Attachment::Held,
    }
}

/// R10-P0-02A, R24-P0-01, R25-P0-01 & R25-P1-03: Fallible 2D-region attachment check.
/// Splits `part_region` into independent connected CAD components, builds each component's exact
/// positive-area cell mask (center fast path + exact `rect.intersection(comp)` for EVERY boundary /
/// subcell cell so narrow extensions on center-sampled components are NEVER missed!), and queries
/// ALL components against a SINGLE shared 3D stock graph!
pub(crate) fn stock_part_attachment(
    stock_after: &StockModel,
    part_region: &Region,
    mirror_x: bool,
    mirror_y: bool,
    is_rotary: bool,
) -> Attachment {
    stock_part_attachment_inner(stock_after, part_region, mirror_x, mirror_y, is_rotary, None, true).0
}

/// Force the graph verifier for diagnostics, including on stock that would
/// qualify for the continuous-floor shortcut in production.
#[cfg(test)]
pub(crate) fn stock_part_attachment_with_stats(
    stock_after: &StockModel,
    part_region: &Region,
    mirror_x: bool,
    mirror_y: bool,
    is_rotary: bool,
) -> (Attachment, AttachmentStats) {
    stock_part_attachment_inner(stock_after, part_region, mirror_x, mirror_y, is_rotary, None, false)
}

fn stock_part_attachment_inner(
    stock_after: &StockModel,
    part_region: &Region,
    mirror_x: bool,
    mirror_y: bool,
    is_rotary: bool,
    prefix: Option<&mut PrefixCells>,
    allow_floor: bool,
) -> (Attachment, AttachmentStats) {
    let stats = AttachmentStats::default();
    let field = stock_after.field();
    let (nx, ny) = (field.nx, field.ny);
    if nx < 3 || ny < 3 {
        return (Attachment::Indeterminate("stock planning grid is too small".to_string()), stats);
    }
    if part_region.is_empty() {
        return (Attachment::Indeterminate("intended part region is empty".to_string()), stats);
    }
    let flip_winding = mirror_x ^ mirror_y;
    let mirrored;
    let target_xy_region = if mirror_x || mirror_y {
        mirrored = Region::new(
            part_region
                .loops()
                .iter()
                .map(|lp| {
                    let mut pts: Vec<P2> = lp
                        .iter()
                        .map(|pt| P2::new(if mirror_x { -pt.x } else { pt.x }, if mirror_y { -pt.y } else { pt.y }))
                        .collect();
                    if flip_winding {
                        pts.reverse();
                    }
                    pts
                })
                .collect(),
        );
        &mirrored
    } else {
        part_region
    };
    let Ok(cad_components) = try_split_region_components(target_xy_region) else {
        return (
            Attachment::Indeterminate("intended part region contains an orphaned hole loop".to_string()),
            stats,
        );
    };
    if cad_components.is_empty() {
        return (Attachment::Indeterminate("intended part region has no exterior loops".to_string()), stats);
    }
    flat_components_attachment(stock_after, &cad_components, is_rotary, prefix, allow_floor)
}

/// Keep loop targets independent (nested targets must not turn into holes).
/// Only definite detachment triggers this auxiliary contour heuristic. On
/// inconclusive batch errors, preserve the individual checks for other loops.
fn contour_targets_detached(
    stock: &StockModel,
    targets: &[Region],
    rotary: bool,
    mut cache: Option<&mut PrefixCells>,
) -> bool {
    if targets.is_empty() {
        return false;
    }
    let mut components = Vec::new();
    for target in targets {
        let Ok(mut pieces) = try_split_region_components(target) else {
            return targets.iter().any(|t| stock_part_attachment(stock, t, false, false, rotary) == Attachment::Detached);
        };
        components.append(&mut pieces);
    }
    match flat_components_attachment(stock, &components, rotary, cache.as_deref_mut(), true).0 {
        Attachment::Held => false,
        Attachment::Detached => true,
        Attachment::Indeterminate(_) => targets.len() > 1 && targets.iter().any(|t| {
            stock_part_attachment_inner(stock, t, false, false, rotary, cache.as_deref_mut(), true).0 == Attachment::Detached
        }),
    }
}

fn flat_components_attachment(
    stock_after: &StockModel,
    cad_components: &[Region],
    is_rotary: bool,
    prefix: Option<&mut PrefixCells>,
    allow_floor: bool,
) -> (Attachment, AttachmentStats) {
    let mut stats = AttachmentStats::default();
    let field = stock_after.field();
    let (nx, ny) = (field.nx, field.ny);
    if nx < 3 || ny < 3 || cad_components.is_empty() {
        return (Attachment::Indeterminate("missing flat stock or CAD component".into()), stats);
    }
    let blank_thick = field.stock.abs();
    let [cw, ch] = field.cell_size();
    let hw = field.width * 0.5;
    let hh = field.height * 0.5;
    // FlatComponent is a full-depth extrusion. Every surviving point
    // therefore has a vertical path to the same perimeter-anchored slab.
    // Require every component to lie on the blank, and reserve 10 microns
    // beyond the physical join width. Graph diagnostics request a full run.
    if allow_floor && !is_rotary && cw >= JOIN_MM / 16.0 && ch >= JOIN_MM / 16.0
        && hw > JOIN_MM && hh > JOIN_MM
        && stock_after.top_down_floor().is_some_and(|h| h > FLOOR_CLEARANCE_MM)
        && cad_components.iter().all(|comp| {
            comp.area() > RAW_AREA_EPS && comp.bounds().is_some_and(|b| {
                b.min.x >= -hw && b.max.x <= hw && b.min.y >= -hh && b.max.y <= hh
            })
        })
    {
        if std::env::var_os("SC_CAM_ATTACH_PERF").is_some() {
            solidcraft_geom::note!("[attach-perf] continuous-floor components={}", cad_components.len());
        }
        return (Attachment::Held, stats);
    }
    let mut queries: Vec<TargetQuery<'_>> = Vec::with_capacity(cad_components.len());
    let mut first_indeterminate: Option<String> = None;
    for comp in cad_components {
        let Some(b) = comp.bounds() else {
            if first_indeterminate.is_none() {
                first_indeterminate = Some("intended part component has empty bounds".to_string());
            }
            continue;
        };
        #[allow(clippy::cast_possible_truncation)]
        let i0 = (((b.min.x + hw) / cw).floor() as isize - 1).clamp(0, nx as isize - 1) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let i1 = (((b.max.x + hw) / cw).ceil() as isize + 1).clamp(0, nx as isize - 1) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let j0 = (((b.min.y + hh) / ch).floor() as isize - 1).clamp(0, ny as isize - 1) as usize;
        #[allow(clippy::cast_possible_truncation)]
        let j1 = (((b.max.y + hh) / ch).ceil() as isize + 1).clamp(0, ny as isize - 1) as usize;
        let bands = RegionBands::new(comp);
        let mut comp_cells: Vec<usize> = Vec::new();
        // R25-P0-01 & R26-P1-03: Sparse cell collection (`O(|comp_cells|)`) with center fast path
        // and exact positive-area polygon intersection for EVERY non-disjoint boundary/subcell cell!
        for j in j0..=j1 {
            let cy0 = -hh + (j as f64) * ch;
            let cy1 = cy0 + ch;
            for i in i0..=i1 {
                let cx0 = -hw + (i as f64) * cw;
                let cx1 = cx0 + cw;
                let [x, y] = field.cell_centre(i, j);
                if bands.uniform([cx0, cy0, cx1, cy1]).unwrap_or_else(|| {
                    comp.contains(P2::new(x, y))
                        || crate::cmd::cam_stock::region_overlaps_box_interior(comp, cx0, cy0, cx1, cy1)
                }) {
                    comp_cells.push(j * nx + i);
                }
            }
        }
        if comp_cells.is_empty() {
            if first_indeterminate.is_none() {
                first_indeterminate = Some(
                    "an intended part component could not be sampled on the planning grid".to_string(),
                );
            }
            continue;
        }
        queries.push(TargetQuery::FlatComponent {
            cells: comp_cells,
            region: comp,
            bands,
            blank_thick,
        });
    }
    if queries.is_empty() {
        return (
            Attachment::Indeterminate(
                first_indeterminate
                    .unwrap_or_else(|| "intended part components produced no samples on the planning grid".to_string()),
            ),
            stats,
        );
    }
    stats.stored_target_cells = queries
        .iter()
        .map(|q| match q {
            TargetQuery::FlatComponent { cells, .. } => cells.len(),
            _ => 0,
        })
        .sum();
    let att = match prefix {
        None => stock_queries_attachment(stock_after, &queries, is_rotary, Some(&mut stats)),
        Some(cells) => {
            let result = stock_queries_attachment_ex(stock_after, &queries, is_rotary, true, Some(&mut stats), Some(cells));
            // Only cache a completed proof with every target represented.
            // An early build error may still leave the previous graph intact.
            if !is_rotary && first_indeterminate.is_none() && stats.structural_nodes > 0 {
                cells.last = Some((cad_components.to_vec(), result.clone()));
            }
            result
        }
    };
    let att = match (att, first_indeterminate) {
        (Attachment::Held, Some(why)) => Attachment::Indeterminate(why),
        (result, _) => result,
    };
    (att, stats)
}

/// Backwards-compatible boolean wrapper for unit tests (`true` when detached or indeterminate).
#[cfg(test)]
pub(crate) fn stock_part_detached(
    stock_after: &StockModel,
    part_region: &Region,
    mirror_x: bool,
    mirror_y: bool,
    is_rotary: bool,
) -> bool {
    stock_part_attachment(stock_after, part_region, mirror_x, mirror_y, is_rotary).blocks_followup()
}

/// R10-P0-01/02 & R10-P2-01: Fallible, depth-aware attachment check for `job` on `setup`.
/// Uses cached rotated ray-solid CAD depth intervals on rotary jobs so vertically unrelated waste
/// rails can NEVER certify a detached central core, and target-build failures NEVER fail open!
pub(crate) fn job_stock_attachment_cached(
    s: &Session,
    job: &CamJob,
    setup: u8,
    stock_after: &StockModel,
    cache: Option<&mut RotaryIntervalCache>,
) -> Attachment {
    if job.is_rotary() {
        let field = stock_after.field();
        let (nx, ny) = (field.nx, field.ny);
        if nx < 3 || ny < 3 {
            return Attachment::Indeterminate("rotary stock planning grid is degenerate".to_string());
        }
        let key = (
            nx,
            ny,
            (field.width * 1000.0).round() as i64,
            (field.height * 1000.0).round() as i64,
            (field.stock * 1000.0).round() as i64,
        );
        let slot = usize::from(setup);
        let a_deg = job.setup.index_of(slot);
        let cell = field.cell_size()[0].max(field.cell_size()[1]).max(0.25);

        let build_base = || -> std::result::Result<Vec<[[f64; 3]; 3]>, String> {
            let state = s.world_state().map_err(|e| format!("world state unavailable for rotary attachment check: {e}"))?;
            let body = state
                .bodies
                .iter()
                .find(|b| b.name == job.body)
                .ok_or_else(|| format!("body `{}` is missing from the design during rotary attachment check", job.body))?;
            super::checks::part_triangles(body, job, cell, job.setup.stock.part_offset)
        };

        let slice_for_setup = |tris: &[[[f64; 3]; 3]]| -> std::result::Result<RotaryMeshTarget, String> {
            let axis_z = job.rotary_axis_z();
            let turned: Vec<[[f64; 3]; 3]> = tris
                .iter()
                .map(|t| t.map(|p| super::face::rotate_about_x(p, 0.0, axis_z, a_deg)))
                .collect();
            let target = slice_solid_target_checked(&turned, field.width, field.height, field.stock, nx, ny);
            if target.ambig_cells > 0 {
                return Err(format!(
                    "rotated part geometry at A{a_deg:.0}° hit persistent odd-parity ray ambiguity or non-manifold topology in {} shell/cell(s)",
                    target.ambig_cells
                ));
            }
            if !target.witnessed.iter().any(|v| !v.is_empty()) {
                return Err(format!(
                    "rotated part geometry at A{a_deg:.0}° produced an empty attachment footprint on the planning grid"
                ));
            }
            Ok(target)
        };

        if let Some(c) = cache {
            if c.grid_key != Some(key) {
                for entry in &mut c.per_setup {
                    *entry = None;
                }
                c.grid_key = Some(key);
            }
            if slot >= c.per_setup.len() {
                c.per_setup.resize_with(slot + 1, || None);
            }
            if c.per_setup[slot].is_none() {
                if c.base_tris.is_none() {
                    c.base_tris = Some(build_base());
                }
                let res = match c.base_tris.as_ref().unwrap() {
                    Ok(tris) => slice_for_setup(tris),
                    Err(e) => Err(e.clone()),
                };
                c.per_setup[slot] = Some(res);
            }
            let tailstock_anchored = job.setup.rotary.as_ref().is_some_and(|r| r.tailstock);
            return match c.per_setup[slot].as_ref().unwrap() {
                Ok(target) => stock_queries_attachment_ex(
                    stock_after,
                    &[TargetQuery::RotaryWitnessed { spans: &target.witnessed, mesh: Some(target) }],
                    true,
                    tailstock_anchored,
                    None,
                    None,
                ),
                Err(why) => Attachment::Indeterminate(why.clone()),
            };
        } else {
            let tailstock_anchored = job.setup.rotary.as_ref().is_some_and(|r| r.tailstock);
            return match build_base().and_then(|tris| slice_for_setup(&tris)) {
                Ok(target) => stock_queries_attachment_ex(
                    stock_after,
                    &[TargetQuery::RotaryWitnessed { spans: &target.witnessed, mesh: Some(&target) }],
                    true,
                    tailstock_anchored,
                    None,
                    None,
                ),
                Err(why) => Attachment::Indeterminate(why),
            };
        }
    }
    let (mirror_x, mirror_y) = if setup > 0 {
        let placement = job.setup.placement(usize::from(setup));
        crate::cmd::cam_flip::stock_axes(&job.frame, job.stock.size[2], placement.mirrors_y())
    } else {
        (false, false)
    };
    stock_part_attachment(stock_after, &job.region, mirror_x, mirror_y, false)
}

pub(crate) fn job_stock_attachment(
    s: &Session,
    job: &CamJob,
    setup: u8,
    stock_after: &StockModel,
) -> Attachment {
    job_stock_attachment_cached(s, job, setup, stock_after, None)
}

/// Shared flat-setup prefix detachment checker used by single-operation append (`ops::commit`) and
/// auto-deburr planning (`propose_auto_deburr`): verifies carried stock BEFORE the first op on a
/// flipped setup (`R9-P1-04`) as well as after every existing op on `setup`.
pub(crate) fn check_flat_prefix_detached(
    s: &Session,
    job: &CamJob,
    setup: u8,
    cmd: &'static str,
) -> Result<Option<String>> {
    check_flat_prefix_detached_with_final(s, job, setup, None, cmd)
}

pub(crate) fn check_flat_prefix_detached_with_final(
    s: &Session,
    job: &CamJob,
    setup: u8,
    prebuilt_final: Option<&StockModel>,
    cmd: &'static str,
) -> Result<Option<String>> {
    let blank_z = job.stock_envelope()[2];
    let mut active_contours: Vec<(solidcraft_doc::cam::CamOperation, Operation)> = Vec::new();
    let mut applied: Vec<(solidcraft_doc::cam::CamOperation, Operation, Option<super::face::FaceArea>)> = Vec::new();

    let op_cuts_through = |es: &solidcraft_doc::cam::CamOperation, op: &Operation| -> bool {
        let seg_d = op
            .segments
            .iter()
            .filter_map(|sg| match sg {
                cam_core::model::Segment::Feed { to, .. } | cam_core::model::Segment::Arc { to, .. } => Some(-to[2]),
                cam_core::model::Segment::Rapid { .. } => None,
            })
            .fold(0.0_f64, f64::max);
        let d = es.depth.filter(|v| v.is_finite()).unwrap_or(0.0).max(seg_d);
        d >= (blank_z.abs() - FLOOR_CLEARANCE_MM).max(0.0)
    };
    let setup_ops_brief: Vec<(&solidcraft_doc::cam::CamOperation, &Operation)> = job
        .operations
        .iter()
        .filter_map(|existing| {
            job.setup
                .operations
                .iter()
                .find(|o| o.id == existing.id && o.setup == setup)
                .map(|es| (es, existing))
        })
        .collect();
    let has_mid_through_cut = setup > 0
        || setup_ops_brief
            .iter()
            .take(setup_ops_brief.len().saturating_sub(1))
            .any(|&(es, op)| op_cuts_through(es, op));
    let all_silhouette_contours = |contours: &[(solidcraft_doc::cam::CamOperation, Operation)]| -> bool {
        contours.iter().all(|(c, _)| c.region.as_ref().is_some_and(|r| r.silhouette))
    };

    let mut prechecked = None;
    // With an intermediate breakthrough a later operation can consume
    // a previously detached fragment. Walk those prefixes exactly once,
    // including the final one. Do not build a throwaway final graph first.
    if !has_mid_through_cut && let Some(stock) = prebuilt_final {
        for &(es, existing) in &setup_ops_brief {
            if is_outside_contour_in_job(job, es, job.placement.get(&existing.id)) {
                active_contours.push((es.clone(), existing.clone()));
            }
        }
        if setup_ops_brief.is_empty() {
            return Ok(None);
        }
        let att = job_stock_attachment(s, job, setup, stock);
        if att == Attachment::Held && any_active_contour_detached_ex(
            &active_contours, stock, blank_z, job.face_z, false, all_silhouette_contours(&active_contours),
        ).is_none() {
            return Ok(None);
        }
        prechecked = Some(att);
        active_contours.clear();
    }
    let base_stock = start_stock(s, job, setup, cmd)?;
    if setup > 0 {
        match job_stock_attachment(s, job, setup, &base_stock) {
            Attachment::Held => {}
            Attachment::Detached => {
                let prev = super::view::setup_name(job, usize::from(setup.saturating_sub(1)));
                return Ok(Some(format!("setup {prev}")));
            }
            Attachment::Indeterminate(why) => {
                return Err(bad(cmd, format!("cannot verify flat carried-stock attachment: {why}")));
            }
        }
    }
    let mut stock = base_stock.clone();
    let mut cache = PrefixCells::default();
    for (es, existing) in setup_ops_brief {
        if is_outside_contour_in_job(job, es, job.placement.get(&existing.id)) {
            active_contours.push((es.clone(), existing.clone()));
        }
        let area = if es.face.is_some() {
            super::plan::body_for_setup(s, job, es.setup, cmd)
                .ok()
                .and_then(|b| super::plan::operation_area_on(&b, job, es.face, cmd).ok())
        } else {
            None
        };
        if prechecked.is_none() && let Some(pl) = job.placement.get(&existing.id) {
            super::plan::take_material(&mut stock, job, es, pl, area.as_ref(), &existing.segments);
        }
        if has_mid_through_cut {
            if active_contour_release(
                &active_contours, &stock, blank_z, job.face_z, false, false,
                (setup == 0 && !job.is_rotary()).then_some(&mut cache),
            ).is_some() {
                return Ok(Some(es.id.clone()));
            }
            let att = if setup == 0 && !job.is_rotary() {
                stock_part_attachment_inner(&stock, &job.region, false, false, false, Some(&mut cache), true).0
            } else {
                job_stock_attachment(s, job, setup, &stock)
            };
            match att {
                Attachment::Held => {}
                Attachment::Detached => return Ok(Some(es.id.clone())),
                Attachment::Indeterminate(why) => {
                    return Err(bad(cmd, format!("cannot verify part attachment after `{}`: {why}", es.id)));
                }
            }
        } else {
            applied.push((es.clone(), existing.clone(), area));
        }
    }
    if has_mid_through_cut || applied.is_empty() {
        return Ok(None);
    }
    let final_att = if let Some(att) = prechecked {
        att
    } else {
        let att = job_stock_attachment(s, job, setup, &stock);
        if att == Attachment::Held && any_active_contour_detached_ex(
            &active_contours, &stock, blank_z, job.face_z, false, all_silhouette_contours(&active_contours),
        ).is_none() {
            return Ok(None);
        }
        att
    };
    if std::env::var_os("SC_CAM_ATTACH_PERF").is_some() {
        solidcraft_geom::note!("[attach-perf] check-flat-prefix final_att={final_att:?} applied={}", applied.len());
    }
    // Attribute a final failure, probing K-1 first.
    let eval_prefix = |len: usize| -> Result<Option<String>> {
        let mut replay_stock = base_stock.clone();
        let mut replay_contours: Vec<(solidcraft_doc::cam::CamOperation, Operation)> = Vec::new();
        for (es, existing, area) in &applied[..len] {
            if is_outside_contour_in_job(job, es, job.placement.get(&existing.id)) {
                replay_contours.push((es.clone(), existing.clone()));
            }
            if let Some(pl) = job.placement.get(&existing.id) {
                super::plan::take_material(&mut replay_stock, job, es, pl, area.as_ref(), &existing.segments);
            }
        }
        let last_id = applied[len - 1].0.id.clone();
        if any_active_contour_detached(&replay_contours, &replay_stock, blank_z, job.face_z, false).is_some() {
            return Ok(Some(last_id));
        }
        match job_stock_attachment(s, job, setup, &replay_stock) {
            Attachment::Held => Ok(None),
            Attachment::Detached => Ok(Some(last_id)),
            Attachment::Indeterminate(why) => {
                Err(bad(cmd, format!("cannot verify part attachment after `{last_id}`: {why}")))
            }
        }
    };
    let final_result = || -> Result<Option<String>> {
        match &final_att {
            Attachment::Held => Ok(applied.last().map(|(es, _, _)| es.id.clone())),
            Attachment::Detached => Ok(applied.last().map(|(es, _, _)| es.id.clone())),
            Attachment::Indeterminate(why) => {
                if let Some((es, _, _)) = applied.last() {
                    Err(bad(cmd, format!("cannot verify part attachment after `{}`: {why}", es.id)))
                } else {
                    Err(bad(cmd, format!("cannot verify part attachment: {why}")))
                }
            }
        }
    };
    let k = applied.len();
    if k == 1 {
        return final_result();
    }
    // Common case: the last operation (e.g. outer release contour) is the first offender.
    let (mut hi, mut hi_res) = match eval_prefix(k - 1) {
        Ok(None) => return final_result(),
        other => (k - 1, other),
    };
    let mut lo = 1usize;
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        match eval_prefix(mid) {
            Ok(None) => lo = mid + 1,
            other => {
                hi = mid;
                hi_res = other;
            }
        }
    }
    hi_res
}

pub(crate) fn check_hand_loaded_order(job: &CamJob, cmd: &'static str) -> Result<()> {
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
    // All uses of a hand-loaded cutter must form a single contiguous prefix starting at the first
    // operation (never `T_hand -> T_other -> T_hand`, which cannot re-mount T_hand without M6).
    let after_prefix = runs.iter().position(|(_, t)| *t != hid).unwrap_or(runs.len());
    let Some(rel_at) = runs[after_prefix..].iter().position(|(_, t)| *t == hid) else { return Ok(()) };
    let at = after_prefix + rel_at;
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
        return Err(bad(cmd, format!("{at}.kind: `{}` is not a tool shape a job plans with: {SUPPORTED_TOOL_KINDS}", t.kind)));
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

    let calibration = crate::schema::cam::CamFlexTool {
        tool: t.number,
        stickout_mm: t.stickout_mm,
        substrate: t.substrate.clone(),
        core_ratio: t.core_ratio,
        holder_compliance_um_per_n: t.holder_compliance_um_per_n,
    };
    let flex = crate::cmd::cam_hold::ResolvedToolFlex::resolve(
        &calibration, None, profile.spindle.holder_compliance_um_per_n, tool.flute_length, t.overall_length.or(lib_overall),
    ).map_err(|why| bad(cmd, format!("{at}: {why}")))?;
    Ok(JobTool {
        calibration,
        flex,
        tool,
        number: t.number,
        shank,
        settings,
        auto_rates: t.auto_rates && !setup.cut_typed.iter().any(|name| matches!(name.as_str(), "rpm" | "feed" | "plunge")),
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
    if setup.flex_fail_um.is_some_and(|v| !v.is_finite() || v <= 0.) {
        return Err(bad(cmd, "flex_fail_um must be finite and positive"));
    }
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
        declined_ids: std::collections::BTreeSet::new(),
        program_revision: std::sync::Arc::new(()),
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
    let mut steps: Vec<(String, crate::cmd::cam_field::Field)> = vec![("the stock this setup starts on".to_string(), stock.near_surface_field())];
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
        steps.push((spec.id.clone(), stock.near_surface_field()));
    }
    let last_field = steps.last().map(|(_, f)| f);
    let cell = last_field.map_or(crate::cmd::cam_stock::PLAN_CELL_MM, |f| f.cell_size()[0]);
    let mut found = crate::cmd::cam_edges::attributed(&steps, reach);
    // The drawing's own line where one is behind the rim: tightened & validated against the live
    // field so standing roughing stock is never misreported as an exact CAD edge.
    let tol = (cell * 0.55).min(0.28).max(0.15);
    let mut edges = Vec::with_capacity(found.len());
    let mut used_snap_loops: Vec<usize> = Vec::new();
    for e in found.drain(..) {
        let mut e = e;
        let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
        if let Some((loop_idx, exact)) = plan::snap_rim_unique(&e.rim, &job.loops, tol, &used_snap_loops) {
            if let Ok(prior_r) = plan::prior_cutter_radius_for_rim(job, setup, job.face, e.above, &exact, None, is_hole) {
                let fillet_collapsed = prior_r.is_some()
                    && cam_core::ops::deburr::filleted_rims_checked(&exact, is_hole, prior_r).1;
                let eff_fillet_r = if fillet_collapsed { 0.0 } else { prior_r.unwrap_or(0.0) };
                let live_ok = last_field.is_none_or(|f| {
                    plan::validate_snapped_rim_on_field_with_fillet(f, &exact, is_hole, e.above, 0.1, 0.0, cell, eff_fillet_r)
                        && plan::snapped_rim_reachable_on_field(f, &exact, e.above, reach.max(cell))
                });
                let swept_ok = plan::snapped_rim_swept_by_prior_ops_checked(job, setup, &exact, is_hole, e.above, 0.1, cell, !fillet_collapsed)
                    && (fillet_collapsed || plan::filleted_rim_swept_by_prior_ops(job, setup, &exact, is_hole, prior_r, e.above, 0.1, cell));
                if live_ok && swept_ok {
                    used_snap_loops.push(loop_idx);
                    e.length = rim_run_length(&exact);
                    e.rim = exact;
                    e.exact = true;
                }
            }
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

/// Radius of a coaxial opening proven clear to this depth by one physical sweep.
/// Raster cells may straddle a wall. A cutter cylinder containing the axis
/// instead guarantees a full concentric disc, bounded by every clipping edge.
/// A conservative lower bound is sufficient: never skip work on an uncertain rim.
pub(crate) fn swept_bore_radius(stock: &StockModel, centre: P2, depth: f64) -> f64 {
    if !(depth.is_finite() && depth > 0.0 && centre.x.is_finite() && centre.y.is_finite()) {
        return 0.0;
    }
    let field = stock.field();
    let axis = [centre.x, centre.y];
    let mut clear = 0.0_f64;
    for &(xy, radius, lo, hi) in &field.subcell_holes {
        if lo <= 0.0 && hi >= depth && radius.is_finite() {
            clear = clear.max(radius - centre.dist(P2::new(xy[0], xy[1])));
        }
    }
    for cut in &field.subcell_capsules {
        let Some((radius, lo, hi)) = cut.guaranteed_cyl() else { continue };
        if !(lo <= 0.0 && hi >= depth && radius > clear) {
            continue;
        }
        let mut r = radius - pt_seg_dist_f64(axis, cut.a, cut.b);
        if r <= clear {
            continue;
        }
        if let Some(ci) = cut.clip_idx {
            let Some(clip) = field.clip_regions.get(ci) else { continue };
            if !clip.contains(centre) {
                continue;
            }
            for ring in clip.loops() {
                for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                    r = r.min(pt_seg_dist_f64(axis, [a.x, a.y], [b.x, b.y]));
                }
            }
        }
        clear = clear.max(r);
    }
    clear
}

/// **The stock a setup starts from**, read from the job's own sequence.
///
/// Setup A starts on the blank. A later setup starts on the block the setup before it left,
/// turned over by the flip — the same block, cut on its other side. The reading walks the
/// operations the job already holds in the order they run, so what A really took off (a facing
/// skim, three pockets, a bore, three drill groups) is what B is measured against, not a
/// proposal that may never have been accepted.
/// Replay an ordered prefix of rotary operations across all indexes (identical to `plan_setup_over`)
/// and return the projected [`StockModel`] for `target_setup` (merging any earlier cuts on `target_setup`
/// when `include_target_self_cuts` is true).
pub(crate) fn replay_rotary_prefix_checked(
    s: &Session,
    job: &CamJob,
    prefix: &[solidcraft_doc::cam::CamOperation],
    target_setup: u8,
    include_target_self_cuts: bool,
    check_release: bool,
    cmd: &'static str,
) -> (StockModel, Option<String>) {
    let (rotary_cuts, detached_by) = replay_rotary_cuts_checked(s, job, prefix, target_setup, include_target_self_cuts, check_release, cmd);
    let t_slot = usize::from(target_setup);
    let prior: Vec<(f64, crate::cmd::cam_field::Field)> = (0..t_slot.min(rotary_cuts.len()))
        .filter_map(|i| rotary_cuts[i].as_ref().map(|st| (job.setup.index_of(i), st.field().clone())))
        .collect();
    let mut out = StockModel::carried_from_rotary(job, &prior, job.setup.index_of(t_slot), target_setup);
    if include_target_self_cuts
        && let Some(self_cuts) = rotary_cuts.get(t_slot).and_then(Option::as_ref)
    {
        out.merge_cuts_from(self_cuts.field());
    }
    (out, detached_by)
}

/// Prove attachment once in the first setup's frame, including every
/// recorded cut. The proof belongs to this stock prefix only. Repeating
/// the 3D erosion in another frame can split a narrow surviving rib.
/// Perimeter and tab checks still need each contour's own cutting frame.
pub(crate) fn rotary_followup_block(
    job: &CamJob,
    cuts: &[Option<StockModel>],
    contours: &[Vec<(solidcraft_doc::cam::CamOperation, Operation)>],
    after: &str,
    attachment: impl FnOnce(u8, &StockModel) -> Attachment,
) -> Option<String> {
    let project = |slot: usize| {
        let prior: Vec<_> = cuts.iter().enumerate()
            .filter(|(i, _)| *i != slot)
            .filter_map(|(i, st)| st.as_ref().map(|st| (job.setup.index_of(i), st.field().clone())))
            .collect();
        let setup = u8::try_from(slot).unwrap_or(u8::MAX);
        let mut projected = StockModel::carried_from_rotary(job, &prior, job.setup.index_of(slot), setup);
        if let Some(Some(own)) = cuts.get(slot) {
            projected.merge_cuts_from(own.field());
        }
        projected
    };
    let reference = project(0);
    let certificate = attachment(0, &reference);
    let check = |slot: usize, stock: &StockModel| {
        certificate.followup_block(after, || {
            any_active_contour_detached_ex(&contours[slot], stock, job.stock_envelope()[2], job.face_z, true, true)
        }).map(|reason| format!("{reason} (checked in {})", super::view::setup_name(job, slot)))
    };
    // A detached or indeterminate reference always blocks, even without
    // an active contour. Only a positive proof reaches the other frames.
    if let Some(reason) = check(0, &reference) {
        return Some(reason);
    }
    contours.iter().enumerate().skip(1)
        .filter(|(_, active)| !active.is_empty())
        .find_map(|(slot, _)| check(slot, &project(slot)))
}

/// A nominal row, rapid or air feed cannot establish removed material.
/// A profile additionally needs cutting travel along the rim.
pub(super) fn rotary_cut_bottom(job: &CamJob, angle: f64, radius: f64, segments: &[Segment], profile: bool) -> Option<f64> {
    use crate::cmd::cam_field::BlankSectionConstraint as Section;
    if !radius.is_finite() || radius <= 0. { return None; }
    let blank = job.blank_section()?;
    let [cy, cz] = blank.centre;
    // Turn the section a further -90°: the slab query's depth is now
    // physical Y, and its upper ordinate is Z relative to the rotary axis.
    let (s, c) = angle.to_radians().sin_cos();
    let section = if blank.is_bar() {
        Section::Rect { axis_depth: 0., sa: -c, ca: s, cy, cz, hw: blank.width / 2., hh: blank.height / 2. }
    } else {
        Section::Cylinder { axis_depth: 0., y_c: cy*s + cz*c, z_c: cz*s - cy*c, radius: blank.width / 2. }
    };
    let half_length = job.stock.size[0] / 2.;
    segments.windows(2).filter_map(|pair| {
        let from = pair[0].to();
        let to = pair[1].to();
        let arc = match &pair[1] {
            Segment::Feed { feed, air_reentry: false, .. } if *feed > 0. => false,
            Segment::Arc { feed, .. } if feed.is_none_or(|f| f > 0.) => true,
            _ => return None,
        };
        let depth = from[2].min(to[2]);
        let travel = arc || from[..2] != to[..2] || (!profile && to[2] < from[2]);
        if !travel || !depth.is_finite() || depth >= job.blank_top_at(angle) - 1e-9 { return None; }
        let mut bounds = cam_core::geom::Bounds::from_points(&[P2::new(from[0], from[1]), P2::new(to[0], to[1])])?;
        if let Segment::Arc { arc, .. } = &pair[1] {
            let (start, sweep, r) = arc_sweep([from[0], from[1]], [to[0], to[1]], arc.center, arc.clockwise)?;
            for k in 0..4 {
                let a = f64::from(k) * std::f64::consts::FRAC_PI_2;
                if ((a - start) * sweep.signum()).rem_euclid(std::f64::consts::TAU) <= sweep.abs() {
                    let [x, y] = arc_point(arc.center, r, a);
                    bounds = bounds.include(P2::new(x, y));
                }
            }
        }
        if bounds.max.x + radius <= -half_length || bounds.min.x - radius >= half_length { return None; }
        let axis_z = job.rotary_axis_z();
        let (_, max_high) = section.y_span_union_over_slab(bounds.min.y - radius, bounds.max.y + radius)?;
        if depth >= axis_z + max_high - 1e-9 { return None; }
        let check_station = |x: f64, y: f64, z: f64| -> Option<f64> {
            let dx = (x.abs() - half_length).max(0.);
            if dx >= radius { return None; }
            let r_y = (radius * radius - dx * dx).max(0.).sqrt();
            let (_, high) = section.y_span_union_over_slab(y - r_y, y + r_y)?;
            (z < axis_z + high - 1e-9).then_some(z)
        };
        if let Segment::Arc { arc, .. } = &pair[1] {
            let (start, sweep, r) = arc_sweep([from[0], from[1]], [to[0], to[1]], arc.center, arc.clockwise)?;
            let arc_len = (r * sweep.abs()).hypot(to[2] - from[2]);
            let steps = ((arc_len / 0.25).ceil() as usize).max(4);
            (0..=steps).filter_map(|k| {
                let t = k as f64 / steps as f64;
                let [x, y] = arc_point(arc.center, r, start + sweep * t);
                let z = from[2] + (to[2] - from[2]) * t;
                check_station(x, y, z)
            }).min_by(f64::total_cmp)
        } else {
            let len = ((to[0] - from[0]).hypot(to[1] - from[1])).hypot(to[2] - from[2]);
            let steps = ((len / 0.25).ceil() as usize).max(1);
            (0..=steps).filter_map(|k| {
                let t = k as f64 / steps as f64;
                let x = from[0] + (to[0] - from[0]) * t;
                let y = from[1] + (to[1] - from[1]) * t;
                let z = from[2] + (to[2] - from[2]) * t;
                check_station(x, y, z)
            }).min_by(f64::total_cmp)
        }
    }).min_by(f64::total_cmp)
}

/// Record each index's cuts in its own frame, before projection. A whole-job check can
/// reuse these fields for each successive prefix without replaying the earlier toolpaths.
pub(super) fn replay_rotary_cuts_checked(
    s: &Session,
    job: &CamJob,
    prefix: &[solidcraft_doc::cam::CamOperation],
    target_setup: u8,
    include_target_self_cuts: bool,
    check_release: bool,
    cmd: &'static str,
) -> (Vec<Option<StockModel>>, Option<String>) {
    let n_setups = job.setup.setup_count().max(usize::from(target_setup) + 1);
    let env = job.stock_envelope();
    let mut rotary_cuts: Vec<Option<StockModel>> = vec![None; n_setups];
    let mut active_contours: Vec<Vec<(solidcraft_doc::cam::CamOperation, Operation)>> = vec![Vec::new(); n_setups];
    let mut detached_by: Option<String> = None;
    let mut interval_cache = RotaryIntervalCache::new(n_setups);
    let op_map: std::collections::HashMap<&str, &Operation> = job
        .operations
        .iter()
        .map(|o| (o.id.as_str(), o))
        .collect();
    let exec_order = execution_order(prefix);
    let mut applied_specs = Vec::with_capacity(exec_order.len());
    // Both the fast pass and first-detachment replay use the same actual sweep.
    let sweep = |stock: &mut StockModel, op: &Operation, tool: &JobTool, clip: Option<&Region>| {
        let tip = crate::cmd::cam_field::Tip::of(&tool.tool);
        if let Some(region) = clip {
            crate::cmd::cam_plan::take_swept(stock, &op.segments, tool.tool.diameter, tip, Some(region));
        } else {
            stock.cut_operation(&op.segments, tool.tool.radius(), tip);
        }
    };

    for spec_idx in exec_order {
        let spec = &prefix[spec_idx];
        // R7-P0-01: Never replay future rotary setups past `target_setup` (and when
        // `!include_target_self_cuts`, stop strictly before `target_setup`).
        if include_target_self_cuts {
            if spec.setup > target_setup {
                continue;
            }
        } else if spec.setup >= target_setup {
            continue;
        }
        let Some(place) = job.placement.get(spec.id.as_str()) else { continue };
        let slot = usize::from(spec.setup);
        if slot >= n_setups {
            continue;
        }
        let Some(op_built) = op_map.get(spec.id.as_str()).copied() else { continue };
        let Some(tool) = job.tool_for(Some(place.tool)) else { continue };
        if rotary_cut_bottom(job, job.setup.index_of(slot), tool.tool.radius(), &op_built.segments, false).is_none() {
            continue;
        }
        let clip = match spec.op.as_str() {
            "pocket" | "adaptive" | "rest" if !place.planned.is_empty() => Some(place.planned.clone()),
            "rest" => Some(place.area.clone()),
            "pocket" | "adaptive" => {
                let area = spec.face.and_then(|face| {
                    let body = super::plan::body_for_setup(s, job, spec.setup, cmd).ok()?;
                    super::plan::operation_area_on(&body, job, Some(face), cmd).ok()
                });
                if spec.face.is_some() && area.is_none() && place.area.is_empty() { continue; }
                let Some(region) = super::plan::cleared_region(job, place, area.as_ref()) else { continue };
                Some(region)
            }
            _ => None,
        };
        let cut_rec = rotary_cuts[slot].get_or_insert_with(|| StockModel::blank(env));
        sweep(cut_rec, op_built, tool, clip.as_ref());
        if check_release && is_outside_contour_in_job(job, spec, Some(place)) {
            active_contours[slot].push((spec.clone(), op_built.clone()));
        }
        applied_specs.push((spec_idx, op_built, tool, clip));
    }

    // Exact material-removal monotonicity fast-path: cutting operations only shrink stock
    // (`S_1 ⊇ S_2 ⊇ ... ⊇ S_K`) and grow `active_contours`. If the final prefix state `S_K`
    // is held in the reference frame and all active contours pass, the prefix can proceed.
    // Only when `S_K` fails do we replay sequentially (reusing `interval_cache`) to attribute
    // the exact first offending `spec.id` (turns O(N^2) prefix verification into O(1) on valid jobs!).
    if check_release && !applied_specs.is_empty() {
        let check_slots = |cuts: &[Option<StockModel>],
                           contours: &[Vec<(solidcraft_doc::cam::CamOperation, Operation)>],
                           spec_id: &str,
                           cache: &mut RotaryIntervalCache|
         -> Option<String> {
            rotary_followup_block(job, cuts, contours, spec_id, |setup, stock| {
                job_stock_attachment_cached(s, job, setup, stock, Some(cache))
            })
        };

        let last_id = prefix[applied_specs.last().unwrap().0].id.as_str();
        if let Some(final_err) = check_slots(&rotary_cuts, &active_contours, last_id, &mut interval_cache) {
            if applied_specs.len() == 1 {
                detached_by = Some(final_err);
            } else {
                let mut step_cuts: Vec<Option<StockModel>> = vec![None; n_setups];
                let mut step_contours: Vec<Vec<(solidcraft_doc::cam::CamOperation, Operation)>> = vec![Vec::new(); n_setups];
                for &(spec_idx, op_built, tool, ref clip) in &applied_specs {
                    let spec = &prefix[spec_idx];
                    let Some(place) = job.placement.get(spec.id.as_str()) else { continue };
                    let slot = usize::from(spec.setup);
                    let cut_rec = step_cuts[slot].get_or_insert_with(|| StockModel::blank(env));
                    sweep(cut_rec, op_built, tool, clip.as_ref());
                    if is_outside_contour_in_job(job, spec, Some(place)) {
                        step_contours[slot].push((spec.clone(), op_built.clone()));
                    }
                    if let Some(err) = check_slots(&step_cuts, &step_contours, &spec.id, &mut interval_cache) {
                        detached_by = Some(err);
                        break;
                    }
                }
                if detached_by.is_none() {
                    detached_by = Some(final_err);
                }
            }
        }
    }

    (rotary_cuts, detached_by)
}

pub(crate) fn replay_rotary_prefix(
    s: &Session,
    job: &CamJob,
    prefix: &[solidcraft_doc::cam::CamOperation],
    target_setup: u8,
    include_target_self_cuts: bool,
    cmd: &'static str,
) -> StockModel {
    replay_rotary_prefix_checked(s, job, prefix, target_setup, include_target_self_cuts, false, cmd).0
}

pub(crate) fn start_stock(s: &Session, job: &CamJob, setup: u8, cmd: &'static str) -> Result<StockModel> {
    if job.is_rotary() {
        let prior_specs: Vec<solidcraft_doc::cam::CamOperation> = job
            .setup
            .operations
            .iter()
            .filter(|o| o.setup < setup)
            .cloned()
            .collect();
        return Ok(replay_rotary_prefix(s, job, &prior_specs, setup, false, cmd));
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
    if let Some(sites) = crate::cmd::cam_flip::declared_sites(&job.machine, &placement)
        && !crate::cmd::cam_flip::pin_axis_matches(sites[0].at, sites[1].at, placement.mirrors_y())
    {
        return Err(bad(cmd, "pin line must be parallel to the machining flip_axis"));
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
fn declined_ids_of(job: &CamJob) -> std::collections::BTreeSet<String> {
    let mut out = job.declined_ids.clone();
    for skip in &job.rebuild_declines {
        if let Some(rest) = skip.feature.strip_prefix('`')
            && let Some((id, _)) = rest.split_once('`')
        {
            out.insert(id.to_string());
        }
    }
    out
}

type StagedSource<'a> = (&'a CamJob, &'a super::plan::StagedInputs);

#[cfg(test)]
std::thread_local! {
    pub(crate) static STAGED_HITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

// A staged suffix is valid only behind the identical, already accepted
// prefix. The live canonical walk still performs all attachment checks.
fn staged_matches(
    (source, inputs): StagedSource<'_>,
    job: &CamJob,
    previous: Option<&CamJob>,
    prefix: usize,
    order: &[usize],
    exclude: &std::collections::BTreeSet<String>,
) -> bool {
    let specs = &job.setup.operations;
    let Some(rows) = specs.get(prefix..) else { return false };
    !job.is_rotary()
        && job.setup.setup_count() == 1
        && exclude.is_empty()
        && source.declined_ids.is_empty()
        && source.rebuild_declines.is_empty()
        && job.setup.declined.is_empty()
        && job.setup.rebuild_declines.is_empty()
        && source.setup == job.setup
        && source.machine == job.machine
        && source.body == job.body
        && source.face == job.face
        && source.face_z.to_bits() == job.face_z.to_bits()
        && [source.frame.centre.x, source.frame.centre.y, source.frame.top].map(f64::to_bits)
            == [job.frame.centre.x, job.frame.centre.y, job.frame.top].map(f64::to_bits)
        && source.region.same_bits(&job.region)
        && source.outer.same_bits(&job.outer)
        && source.loops == job.loops
        && source.stock == job.stock
        && source.stock.size.map(f64::to_bits) == job.stock.size.map(f64::to_bits)
        && source.part_size == job.part_size
        && source.blank == job.blank
        && source.origin == job.origin
        && source.material == job.material
        && source.allowance.to_bits() == job.allowance.to_bits()
        && source.tool == job.tool
        && source.tool_number == job.tool_number
        && source.tools == job.tools
        && source.shank == job.shank
        && source.settings == job.settings
        && source.rotation == job.rotation
        && source.keepouts == job.keepouts
        && source.fixtures == job.fixtures
        && source.sketch_regions == job.sketch_regions
        && order.iter().copied().eq(0..specs.len())
        && specs.iter().all(|spec| spec.setup == 0 && source.placement.contains_key(&spec.id))
        && source.placement.len() == specs.len()
        && source.operations.iter().map(|o| &o.id).eq(specs.iter().map(|s| &s.id))
        && (prefix == 0
            || previous.is_some_and(|prev| {
                std::sync::Arc::ptr_eq(&prev.program_revision, &source.program_revision)
                    && prev.setup.operations.as_slice() == &specs[..prefix]
                    && prev.operations.as_slice() == &source.operations[..prefix]
                    && prev.placement.len() == prefix
                    && prev.placement.iter().all(|(id, p)| source.placement.get(id) == Some(p))
                    && prev.declined_ids.is_empty()
                    && prev.rebuild_declines.is_empty()
            }))
        && inputs.rows.len() == rows.len()
        && inputs
            .rows
            .iter()
            .zip(rows)
            .all(|(input, spec)| !input.fallback && input.spec == *spec)
}

pub(crate) fn plan_setup_over(
    s: &Session,
    setup: &solidcraft_doc::cam::CamSetup,
    previous: Option<&CamJob>,
    resume_at: usize,
    known: Option<MachineProfile>,
    cmd: &'static str,
) -> Result<CamJob> {
    plan_setup_staged(s, setup, previous, resume_at, known, cmd, None)
}

pub(crate) fn plan_setup_staged(
    s: &Session,
    setup: &solidcraft_doc::cam::CamSetup,
    previous: Option<&CamJob>,
    resume_at: usize,
    known: Option<MachineProfile>,
    cmd: &'static str,
    staged: Option<StagedSource<'_>>,
) -> Result<CamJob> {
    let mut exclude: std::collections::BTreeSet<String> = setup.declined.iter().cloned().collect();
    if let Some(prev) = previous {
        exclude.extend(declined_ids_of(prev));
    }
    let mut rebuilt = walk_setup(s, setup, previous, resume_at, known, &exclude, cmd, staged)?;
    rebuilt.declined_ids = exclude
        .into_iter()
        .filter(|id| setup.operations.iter().any(|o| o.id == *id))
        .collect();
    rebuilt.setup.declined = rebuilt.declined_ids.iter().cloned().collect();
    // R12-P1-03: `setup.rebuild_declines` is the authoritative staged document state — never
    // resurrect invalidated diagnostics from `previous.rebuild_declines`! Also drop any decline
    // whose operation spec was edited relative to `previous`.
    rebuilt.rebuild_declines = setup
        .rebuild_declines
        .iter()
        .filter(|sk| {
            sk.feature
                .strip_prefix('`')
                .and_then(|r| r.split_once('`'))
                .is_some_and(|(id, _)| {
                    let Some(cur_op) = setup.operations.iter().find(|o| o.id == id) else {
                        return false;
                    };
                    if let Some(prev) = previous
                        && let Some(prev_op) = prev.setup.operations.iter().find(|o| o.id == id)
                        && prev_op != cur_op
                    {
                        return false;
                    }
                    true
                })
        })
        .cloned()
        .collect();
    rebuilt.setup.rebuild_declines = rebuilt.rebuild_declines.clone();
    Ok(rebuilt)
}

pub(crate) fn plan_setup_over_excluding(
    s: &Session,
    setup: &solidcraft_doc::cam::CamSetup,
    previous: Option<&CamJob>,
    resume_at: usize,
    known: Option<MachineProfile>,
    exclude: &std::collections::BTreeSet<String>,
    cmd: &'static str,
) -> Result<CamJob> {
    walk_setup(s, setup, previous, resume_at, known, exclude, cmd, None)
}

fn walk_setup(
    s: &Session,
    setup: &solidcraft_doc::cam::CamSetup,
    previous: Option<&CamJob>,
    resume_at: usize,
    known: Option<MachineProfile>,
    exclude: &std::collections::BTreeSet<String>,
    cmd: &'static str,
    staged: Option<StagedSource<'_>>,
) -> Result<CamJob> {
    let mut flat_cache = PrefixCells::default();
    match plan_setup_over_excluding_inner(s, setup, previous, resume_at, known.clone(), exclude, cmd, true, &mut flat_cache, staged) {
        Ok(job) => Ok(job),
        Err(PlanWalkErr::RetryExact) => {
            match plan_setup_over_excluding_inner(s, setup, previous, resume_at, known, exclude, cmd, false, &mut flat_cache, None) {
                Ok(job) => Ok(job),
                Err(PlanWalkErr::Err(e)) => Err(e),
                Err(PlanWalkErr::RetryExact) => unreachable!(),
            }
        }
        Err(PlanWalkErr::Err(e)) => Err(e),
    }
}

enum PlanWalkErr {
    Err(EngineError),
    RetryExact,
}

impl From<EngineError> for PlanWalkErr {
    fn from(e: EngineError) -> Self {
        Self::Err(e)
    }
}

fn plan_setup_over_excluding_inner(
    s: &Session,
    setup: &solidcraft_doc::cam::CamSetup,
    previous: Option<&CamJob>,
    resume_at: usize,
    known: Option<MachineProfile>,
    exclude: &std::collections::BTreeSet<String>,
    cmd: &'static str,
    defer_attach: bool,
    flat_cache: &mut PrefixCells,
    staged: Option<StagedSource<'_>>,
) -> std::result::Result<CamJob, PlanWalkErr> {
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
    let mut floor_caches = std::collections::BTreeMap::new();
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
    let mut rotary_cuts: Vec<Option<StockModel>> = (0..job.setup.setup_count()).map(|_| None).collect();
    let env_for_rotary = job.stock_envelope();
    if let Some(first) = stocks.first_mut() {
        *first = Some(if job.is_rotary() {
            StockModel::carried_from_rotary(&job, &[], job.setup.index_of(0), 0)
        } else {
            StockModel::blank_of(&job, job.setup.index_of(0))
        });
    }
    // **Instrumented** where a saved job is planned back from its document: with
    // `SC_CAM_PLAN_STAGE` set each operation prints the seconds it took. That is the "first call
    // after opening takes four minutes" measurement — it is this loop, one operation at a time.
    let since = std::time::Instant::now();
    let mut kept_rows = 0usize;
    let mut detached_by: Vec<Option<String>> = vec![None; job.setup.setup_count()];
    let mut rotary_detached_by: Option<String> = None;
    let mut active_contours: Vec<Vec<(solidcraft_doc::cam::CamOperation, Operation)>> =
        vec![Vec::new(); job.setup.setup_count()];
    let mut rotary_interval_cache = RotaryIntervalCache::new(job.setup.setup_count());
    let blank_z = job.stock_envelope()[2];
    // Walk operations in authoritative setup-grouped execution order (matching `CamJob::toolpath_of`
    // and `CamJob::toolpath_program`), and only reuse cached rows from `previous` up to the first
    // point of divergence in execution order (also honoring `resume_at`).
    let exec_order = execution_order(&setup.operations);
    let prev_ops: std::collections::HashMap<&str, &Operation> = previous
        .map(|p| p.operations.iter().map(|o| (o.id.as_str(), o)).collect())
        .unwrap_or_default();
    let reuse_prefix_len = if resume_at == 0 {
        0
    } else if let Some(prev) = previous {
        let same_job_params = prev.setup.stock == setup.stock
            && prev.setup.tool == setup.tool
            && prev.setup.tools == setup.tools
            && prev.setup.cut == setup.cut
            && prev.setup.safe_z == setup.safe_z
            && prev.setup.retract_z == setup.retract_z
            && prev.setup.entry == setup.entry
            && prev.setup.rotary == setup.rotary
            && prev.setup.origin == setup.origin
            && prev.setup.keepouts == setup.keepouts
            && prev.setup.spindle == setup.spindle
            && prev.setup.placements == setup.placements;
        if !same_job_params {
            0
        } else {
            let prev_order = execution_order(&prev.setup.operations);
            let mut matched = 0usize;
            for (k, &next_idx) in exec_order.iter().enumerate() {
                if next_idx >= resume_at {
                    break;
                }
                let Some(&prev_idx) = prev_order.get(k) else { break };
                if prev.setup.operations[prev_idx] != setup.operations[next_idx] {
                    break;
                }
                let id = &setup.operations[next_idx].id;
                if exclude.contains(id) != prev.declined_ids.contains(id) {
                    break;
                }
                matched = k + 1;
            }
            matched
        }
    } else {
        0
    };
    let mut staged = staged.filter(|source| {
        s.cached_world_state().is_some_and(|state| source.1.world.ptr_eq(&std::sync::Arc::downgrade(&state)))
            && staged_matches(*source, &job, previous, reuse_prefix_len, &exec_order, exclude)
    });
    let active_positions: Vec<usize> = exec_order
        .iter()
        .enumerate()
        .filter(|&(_, &idx)| !exclude.contains(&setup.operations[idx].id))
        .map(|(ep, _)| ep)
        .collect();
    let penult_active_pos = if active_positions.len() >= 2 {
        Some(active_positions[active_positions.len() - 2])
    } else {
        None
    };
    let mut skipped_any_attach = false;
    // **The rebuild only walks the saved rows; it does not judge them.** The program this walk makes
    // is handed back to `ensure_cam`, which settles it with the check's own pass
    // ([`settle_rebuilt`]) — judging here would judge a half-built job, in a frame the program is not
    // written in.
    for (exec_pos, &index) in exec_order.iter().enumerate() {
        let spec = &setup.operations[index];
        if exclude.contains(&spec.id) {
            continue;
        }
        // **A restore stops where it stands.** Restoring a saved job is minutes of planning one
        // operation at a time (measured: five pocket operations on the operator's two-sided job are
        // eleven of its thirteen minutes), so a Stop pressed in the panel has to end the walk between
        // operations rather than after all of them: nothing is kept, and `cam.job` answers with the
        // stop. Checking at each operation is the coarsest point that cannot leave the window's
        // single CPU spinning on a job nobody is waiting for any more.
        if s.cam_progress.as_ref().is_some_and(|p| p.stopped()) {
            return Err(PlanWalkErr::Err(EngineError::Other(STOPPED.to_string())));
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
        let mut resolved = None;
        let area = if !spec.member_faces.is_empty() {
            let (face, clear) = super::plan::resolve_stepped(floor_caches.entry(slot).or_default(), s, &job, spec, cmd)?;
            resolved = Some(clear);
            Some(face)
        } else if spec.op.trim().eq_ignore_ascii_case("face") && !job.is_rotary() {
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
            let carried = if job.is_rotary() {
                let prior: Vec<(f64, crate::cmd::cam_field::Field)> = (0..job.setup.setup_count())
                    .filter(|&i| i != slot)
                    .filter_map(|i| {
                        rotary_cuts
                            .get(i)
                            .and_then(Option::as_ref)
                            .map(|st| (job.setup.index_of(i), st.field().clone()))
                    })
                    .collect();
                let mut base = StockModel::carried_from_rotary(&job, &prior, job.setup.index_of(slot), spec.setup);
                if let Some(Some(prev_self)) = rotary_cuts.get(slot) {
                    base.merge_cuts_from(prev_self.field());
                }
                base
            } else {
                let previous = stocks.get(slot.wrapping_sub(1)).and_then(Option::as_ref).ok_or_else(|| {
                    bad(cmd, format!("setup {}'s stock cannot be read: the setup before it was never planned", char::from(b'a' + (slot.min(25) as u8))))
                })?;
                let carried_flat = carry_stock(&job, previous, spec.setup, cmd)?;
                // R9-P1-04: Evaluate carried-stock connectivity immediately upon flip, BEFORE
                // planning the first cut on setup B, so a part already released on setup A is caught.
                if detached_by[slot].is_none() {
                    match job_stock_attachment(s, &job, spec.setup, &carried_flat) {
                        Attachment::Held => {}
                        Attachment::Detached => {
                            detached_by[slot] = detached_by[slot.saturating_sub(1)]
                                .clone()
                                .or_else(|| Some(format!("the part is detached after setup {}", super::view::setup_name(&job, slot.saturating_sub(1)))));
                        }
                        Attachment::Indeterminate(why) => {
                            return Err(PlanWalkErr::Err(bad(cmd, format!("cannot verify flat carried-stock attachment: {why}"))));
                        }
                    }
                }
                carried_flat
            };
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
        if let Some(reason) = if job.is_rotary() {
            rotary_detached_by.as_ref()
        } else {
            detached_by.get(slot).and_then(|d| d.as_ref())
        } {
            return Err(PlanWalkErr::Err(bad(
                cmd,
                format!(
                    "`{}` cannot run on setup {} because {reason}",
                    spec.id,
                    super::view::setup_name(&job, slot)
                ),
            )));
        }
        if exec_pos < reuse_prefix_len
            && let Some(&op) = prev_ops.get(spec.id.as_str())
            && let Some(placement) = previous.and_then(|p| p.placement.get(&op.id))
        {
            if is_outside_contour_in_job(&job, spec, Some(placement)) {
                active_contours[slot].push((spec.clone(), op.clone()));
            }
            let next_active_pos = active_positions.iter().copied().find(|&p| p > exec_pos);
            let check_now = if next_active_pos.is_none() {
                false
            } else if defer_attach {
                if job.is_rotary() {
                    Some(exec_pos) == penult_active_pos
                } else {
                    let next_changes_setup = next_active_pos
                        .is_none_or(|np| job.setup.operations[exec_order[np]].setup != spec.setup);
                    Some(exec_pos) == penult_active_pos || next_changes_setup
                }
            } else {
                let next_changes_setup = next_active_pos
                    .is_none_or(|np| job.setup.operations[exec_order[np]].setup != spec.setup);
                exec_pos + 1 == reuse_prefix_len || next_changes_setup
            };
            if !check_now && next_active_pos.is_some() {
                skipped_any_attach = true;
            }
            if job.is_rotary() {
                let cut_rec = rotary_cuts[slot].get_or_insert_with(|| StockModel::blank(env_for_rotary));
                take_material(cut_rec, &job, spec, placement, area.as_ref(), &op.segments);
            }
            if let Some(Some(stock)) = stocks.get_mut(slot) {
                take_material(stock, &job, spec, placement, area.as_ref(), &op.segments);
                if check_now && !job.is_rotary() {
                    let att_here = if slot == 0 {
                        stock_part_attachment_inner(stock, &job.region, false, false, false, Some(flat_cache), true).0
                    } else {
                        job_stock_attachment_cached(s, &job, spec.setup, stock, None)
                    };
                    if let Some(tag) = att_here.followup_block(&spec.id, || {
                        let contours = &active_contours[slot];
                        let skip = contours.iter().all(|(c, _)| c.region.as_ref().is_some_and(|r| r.silhouette));
                        active_contour_release(contours, stock, blank_z, job.face_z, false, skip, (slot == 0).then_some(&mut *flat_cache))
                    }) {
                        if defer_attach && skipped_any_attach {
                            return Err(PlanWalkErr::RetryExact);
                        }
                        detached_by[slot] = Some(tag);
                    }
                }
            }
            if job.is_rotary() {
                if check_now && rotary_detached_by.is_none()
                    && let Some(tag) = rotary_followup_block(&job, &rotary_cuts, &active_contours, &spec.id, |setup, stock| {
                        job_stock_attachment_cached(s, &job, setup, stock, Some(&mut rotary_interval_cache))
                    })
                {
                    if defer_attach && skipped_any_attach {
                        return Err(PlanWalkErr::RetryExact);
                    }
                    rotary_detached_by = Some(tag);
                }
                for (other, entry) in stocks.iter_mut().enumerate() {
                    if other != slot {
                        *entry = None;
                    }
                }
            }
            job.placement.insert(op.id.clone(), placement.clone());
            job.operations.push(op.clone());
            kept_rows += 1;
            continue;
        }
        let cleared = match resolved {
            Some(clear) => Some(clear),
            None => cleared_elsewhere(s, &job, spec, area.as_ref(), stock, cmd)?,
        };
        let rotary_top_z = if job.is_rotary() && spec.op.trim().eq_ignore_ascii_case("face") {
            turned[slot].as_ref().and_then(|b| super::plan::rotary_part_top_z(b, &job))
        } else {
            None
        };
        // The general rest pass reads actual remaining corners. The planning
        // raster pads pocket sweeps by half a cell, enough to erase a narrow
        // pencil stroke. Project the other indexes, then replay this index
        // with physical cutter radii just as the flat rest planner does.
        let exact_rest = if job.is_rotary() && spec.op == "rest" && spec.member_faces.is_empty() {
            let carried = start_stock(s, &job, spec.setup, cmd)?;
            Some(crate::cmd::cam_rest::in_process_stock(&job, spec.setup, &carried))
        } else {
            None
        };
        // Compare the complete incoming stock once. Thereafter the stock
        // is identical by induction: each hit replays the same spec, face,
        // placement, tool and segments through take_material below. A single
        // miss retires the entire suffix, including downstream rest passes.
        let pair = staged.and_then(|(source, inputs)| {
            let offset = exec_pos.checked_sub(reuse_prefix_len)?;
            let input = inputs.rows.get(offset)?;
            if (offset == 0 && stock != Some(inputs.initial.as_ref()))
                || input.area.as_ref() != area.as_ref() || input.cleared.as_ref() != cleared.as_ref()
                || input.target.as_deref() != part || job.operations.len() != exec_pos
                || spec.after.as_ref().is_some_and(|id| !job.placement.contains_key(id))
            {
                return None;
            }
            Some((source.operations.get(exec_pos)?.clone(), source.placement.get(&spec.id)?.clone()))
        });
        let (operation, placement) = if let Some(pair) = pair {
            #[cfg(test)]
            STAGED_HITS.with(|n| n.set(n.get() + 1));
            pair
        } else {
            staged = None;
            plan_operation(&job, spec, area.as_ref(), cleared.as_ref(), part, exact_rest.as_ref().or(stock), rotary_top_z, cmd)?
        };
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
        if is_outside_contour_in_job(&job, spec, Some(&placement)) {
            active_contours[slot].push((spec.clone(), operation.clone()));
        }
        let next_active_pos = active_positions.iter().copied().find(|&p| p > exec_pos);
        let check_now = if next_active_pos.is_none() {
            false
        } else if defer_attach {
            if job.is_rotary() {
                Some(exec_pos) == penult_active_pos
            } else {
                let next_changes_setup = next_active_pos
                    .is_none_or(|np| job.setup.operations[exec_order[np]].setup != spec.setup);
                Some(exec_pos) == penult_active_pos || next_changes_setup
            }
        } else {
            true
        };
        if !check_now && next_active_pos.is_some() {
            skipped_any_attach = true;
        }
        if job.is_rotary() {
            let cut_rec = rotary_cuts[slot].get_or_insert_with(|| StockModel::blank(env_for_rotary));
            take_material(cut_rec, &job, spec, &placement, area.as_ref(), &operation.segments);
        }
        if let Some(Some(stock)) = stocks.get_mut(slot) {
            take_material(stock, &job, spec, &placement, area.as_ref(), &operation.segments);
            if check_now && !job.is_rotary() {
                let att_here = if slot == 0 {
                    stock_part_attachment_inner(stock, &job.region, false, false, false, Some(flat_cache), true).0
                } else {
                    job_stock_attachment_cached(s, &job, spec.setup, stock, None)
                };
                if let Some(tag) = att_here.followup_block(&spec.id, || {
                    let contours = &active_contours[slot];
                    let skip = contours.iter().all(|(c, _)| c.region.as_ref().is_some_and(|r| r.silhouette));
                    active_contour_release(contours, stock, blank_z, job.face_z, false, skip, (slot == 0).then_some(&mut *flat_cache))
                }) {
                    if defer_attach && skipped_any_attach {
                        return Err(PlanWalkErr::RetryExact);
                    }
                    detached_by[slot] = Some(tag);
                }
            }
        }
        if job.is_rotary() {
            if check_now && rotary_detached_by.is_none()
                && let Some(tag) = rotary_followup_block(&job, &rotary_cuts, &active_contours, &spec.id, |setup, stock| {
                    job_stock_attachment_cached(s, &job, setup, stock, Some(&mut rotary_interval_cache))
                })
            {
                if defer_attach && skipped_any_attach {
                    return Err(PlanWalkErr::RetryExact);
                }
                rotary_detached_by = Some(tag);
            }
            for (other, entry) in stocks.iter_mut().enumerate() {
                if other != slot {
                    *entry = None;
                }
            }
        }
        job.placement.insert(operation.id.clone(), placement);
        job.operations.push(operation);
    }
    join_flat_operations(&mut job);
    // Validate hand-loaded cutter ordering against the actually rebuilt program operations.
    check_hand_loaded_order(&job, cmd)?;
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
    if let Some(job) = &mut s.cam {
        job.program_revision = std::sync::Arc::new(());
    }
    s.cam_sim = None;
    s.cam_air = None;
    s.cam_post_override = None;
    s.cam_post_resume = Default::default();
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
    job.setup.rebuild_declines.retain(|s| s.setup != setup);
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

pub(crate) fn residuals_spent(job: &mut CamJob, setup: u8) {
    job.setup.residual.retain(|r| r.setup != setup);
}

/// R9-P1-03 & R9-P1-05: Centralized invalidation of saved skips, per-place acceptances, and
/// residual readings from `from_setup` through every downstream setup.
pub(crate) fn invalidate_from_setup(job: &mut CamJob, from_setup: u8) {
    let count = u8::try_from(job.setup.setup_count()).unwrap_or(u8::MAX);
    for st in from_setup..count {
        skips_spent(job, st);
        accepts_spent(job, st);
        residuals_spent(job, st);
    }
}

/// Same invalidation applied directly to a mutable `CamSetup` document before rebuilding.
pub(crate) fn invalidate_setup_doc(setup: &mut solidcraft_doc::cam::CamSetup, from_setup: u8) {
    setup.skipped.retain(|s| s.setup < from_setup);
    setup.accepted.retain(|a| a.setup < from_setup);
    setup.residual.retain(|r| r.setup < from_setup);
    setup.rebuild_declines.retain(|s| s.setup < from_setup);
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
    let orig_for_rollback = s.cam.clone();
    for round in 0..=ROUNDS {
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
            let check = super::checks::verify_settlement(s, cell, setup as u8)?;
            if check.verdict == "UNKNOWN" || check.checked.triangles == 0 {
                s.cam = orig_for_rollback;
                job_changed(s);
                return Err(EngineError::Other(format!(
                    "program settlement could not verify setup {} against the target model (verdict={}, target_triangles={}); refusing to accept unverified derived level rows",
                    setup + 1,
                    check.verdict,
                    check.checked.triangles
                )));
            }
            for finding in check.findings.iter().filter(|f| f.kind == "gouge" && f.severity == "failure") {
                charged.entry(finding.op.clone()).or_insert_with(|| finding.why.clone());
            }
        }
        if charged.is_empty() {
            return Ok(());
        }
        let (orig_job, earliest_drop, new_declines, new_warnings) = {
            let Some(job) = s.cam.as_ref() else { return Ok(()) };
            let mut earliest: Option<usize> = None;
            let mut declines: Vec<solidcraft_doc::cam::CamSkip> = Vec::new();
            let mut warns: Vec<String> = Vec::new();
            for (id, why) in charged {
                if !job.operations.iter().any(|op| op.id == id) {
                    continue;
                }
                let saved = job
                    .setup
                    .operations
                    .iter()
                    .enumerate()
                    .find(|(_, spec)| spec.id == id)
                    .filter(|(_, spec)| derived_level_row(spec))
                    .map(|(spec_idx, spec)| (spec_idx, spec.setup, spec.depth, format!("the saved `{}` row", spec.op)));
                let Some((spec_idx, setup_of, depth_mm, what)) = saved else { continue };
                earliest = Some(earliest.map_or(spec_idx, |m| m.min(spec_idx)));
                declines.push(solidcraft_doc::cam::CamSkip {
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
                warns.push(format!("`{id}` is left out of this program: {why}"));
            }
            (job.clone(), earliest, declines, warns)
        };
        let Some(resume_at) = earliest_drop else {
            return Ok(());
        };
        if round == ROUNDS {
            s.cam = orig_for_rollback;
            job_changed(s);
            return Err(EngineError::Other(format!(
                "program settlement did not reach a verified gouge-free fixed point after {ROUNDS} rebuild rounds"
            )));
        }
        let mut combined_declines = orig_job.rebuild_declines.clone();
        combined_declines.extend(new_declines);
        let mut combined_warnings = orig_job.warnings.clone();
        combined_warnings.extend(new_warnings);
        let mut exclude = declined_ids_of(&orig_job);
        for sk in &combined_declines {
            if let Some(rest) = sk.feature.strip_prefix('`')
                && let Some((id, _)) = rest.split_once('`')
            {
                exclude.insert(id.to_string());
            }
        }
        let rebuilt = match plan_setup_over_excluding(
            s,
            &orig_job.setup,
            Some(&orig_job),
            resume_at,
            Some(orig_job.machine.clone()),
            &exclude,
            "cam.verify",
        ) {
            Ok(mut r) => {
                r.next_id = orig_job.next_id;
                r.declined_ids = exclude;
                r.setup.declined = r.declined_ids.iter().cloned().collect();
                r.setup.rebuild_declines = combined_declines.clone();
                r.rebuild_declines = combined_declines;
                r.warnings = combined_warnings;
                r
            }
            Err(e) => {
                s.cam = orig_for_rollback;
                job_changed(s);
                return Err(e);
            }
        };
        s.cam = Some(rebuilt);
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
    let Some(mut setup) = want else {
        s.cam = None;
        job_changed(s);
        s.cam_restore_error = None;
        return Ok(());
    };
    // machine.set is session-only until the next setup edit. Compare and
    // rebuild the live job with that profile even if the document predates it.
    if let Some(profile) = &s.cam_machine {
        setup.machine.clone_from(&profile.id);
    }
    if s.cam.as_ref().is_some_and(|job| job.setup == setup) {
        s.cam_restore_error = None;
        return Ok(());
    }
    // A design opened, or an undo/redo that took the setup back: plan it again, in the order the
    // setup keeps. Nothing here is a second planner — it is `cam.job.create`'s own path.
    match plan_setup(s, &setup, None, CMD) {
        Ok(job) => {
            s.cam = Some(job);
            if let Err(e) = settle_rebuilt(s) {
                s.cam = None;
                job_changed(s);
                s.cam_restore_error = Some(e.to_string());
                return Err(e);
            }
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

#[derive(Clone)]
enum CompShape {
    Rect { box4: [f64; 4], cell_box: [f64; 4] },
    Poly { region: Region, left: Vec<(f64, f64)>, right: Vec<(f64, f64)>, bottom: Vec<(f64, f64)>, top: Vec<(f64, f64)> },
}

/// One flat setup replay. A later prefix reuses an eroded cell only if
/// every input of the cell and its structural neighbourhood is unchanged.
/// Connectivity and attribution run again for every changed state.
/// An identical query can reuse the previous three-valued result.
type StockRows = Vec<(f64, f64, CompShape)>;
type PrefixCell = (bool, StockRows, AttachmentStats);

// Geometry only. Seeding, flood, CAD attribution and outer frontier
// expansion depend on the current stock and target, and are never copied
// between distinct queries. Store the two survivor bounds separately.
type RawCell = [std::sync::OnceLock<Box<(StockRows, AttachmentStats)>>; 2];

#[derive(Default)]
struct PrefixCells {
    prior: Option<StockModel>,
    counts: Vec<usize>,
    cells: Vec<PrefixCell>,
    raw: Vec<RawCell>,
    last: Option<(Vec<Region>, Attachment)>,
}

impl PrefixCells {
    fn unchanged(&self, stock: &StockModel, bins: &[Vec<usize>], rx: isize, ry: isize) -> Vec<bool> {
        let Some(prev) = &self.prior else { return Vec::new() };
        let (a, b) = (prev.field(), stock.field());
        // A bin count is sufficient only for append-only edits. In particular,
        // an in-place depth merge, a changed clip or a reordered cut forces
        // a fresh build even when the same number of cuts enters the bin.
        if (a.nx, a.ny, a.width, a.height, a.stock) != (b.nx, b.ny, b.width, b.height, b.stock)
            || a.blank_section.is_some()
            || b.blank_section.is_some()
            || !a.oblique_cuts.is_empty()
            || !b.oblique_cuts.is_empty()
            || !a.oblique_regions.is_empty()
            || !b.oblique_regions.is_empty()
            || !b.subcell_holes.starts_with(&a.subcell_holes)
            || !b.subcell_capsules.starts_with(&a.subcell_capsules)
            || a.subcell_capsules.iter().any(|cut| cut.clip_idx.is_some_and(|ci| ci >= a.clip_regions.len()))
            || b.clip_regions.len() < a.clip_regions.len()
            || a.clip_regions.iter().zip(&b.clip_regions).any(|(u, v)| u.loops() != v.loops())
            || b.subcell_regions.len() < a.subcell_regions.len()
            || a.subcell_regions.iter().zip(&b.subcell_regions).any(|((u, x, y), (v, w, z))| x != w || y != z || u.loops() != v.loops())
        {
            return Vec::new();
        }
        let (nx, ny) = (b.nx, b.ny);
        let (dx, dy) = (rx.unsigned_abs(), ry.unsigned_abs());
        let mut clean = vec![true; nx * ny];
        let mut before = Vec::new();
        let mut after = Vec::new();
        for k in 0..nx * ny {
            before.clear();
            after.clear();
            prev.for_each_non_disc_cell_interval(k, |lo, hi| before.push((lo, hi)));
            stock.for_each_non_disc_cell_interval(k, |lo, hi| after.push((lo, hi)));
            if before == after && self.counts.get(k).copied().unwrap_or(0) == bins.get(k).map_or(0, Vec::len) {
                continue;
            }
            let (i, j) = (k % nx, k / nx);
            for row in j.saturating_sub(dy)..=(j + dy).min(ny - 1) {
                let start = row * nx + i.saturating_sub(dx);
                let end = row * nx + (i + dx).min(nx - 1);
                clean[start..=end].fill(false);
            }
        }
        clean
    }
}

/// Shorten a convex capsule before batch subtraction. For each side of
/// the subject box, replace a run strictly beyond that side by the chord
/// between its first and last vertex. The whole change lies in one open
/// half-plane disjoint from the subject, even after micron rounding. No
/// intersection points are computed or rounded along an active edge.
fn local_capsule(cap: &Region, [x0, y0, x1, y1]: [f64; 4]) -> Region {
    let [lp] = cap.loops() else { return cap.clone() };
    let mut pts = lp.clone();
    for (axis, sign, limit) in [
        (0, -1.0, -x0), (0, 1.0, x1), (1, -1.0, -y0), (1, 1.0, y1),
    ] {
        let outside = |p: P2| {
            let v = if axis == 0 { p.x } else { p.y };
            sign * v > limit + CLIPPER_INFLATE_QUANT_EPS
        };
        let n = pts.len();
        let first = outside(pts[0]);
        let mut prev = outside(pts[n - 1]);
        let mut kept = 0;
        for i in 0..n {
            let current = outside(pts[i]);
            let next = if i + 1 == n { first } else { outside(pts[i + 1]) };
            if !(prev && current && next) {
                pts[kept] = pts[i];
                kept += 1;
            }
            prev = current;
        }
        if kept == 0 {
            return Region::empty();
        }
        pts.truncate(kept);
    }
    let local = Region::new(vec![pts]);
    if local.is_empty() { cap.clone() } else { local }
}

fn extend_cleared_depths(
    depths: &mut [f64; 4],
    [x0, y0, x1, y1]: [f64; 4],
    a: [f64; 2],
    b: [f64; 2],
    r: f64,
    hi: f64,
) {
    let xm = (x0 + x1) * 0.5;
    let ym = (y0 + y1) * 0.5;
    let inside = |p| pt_seg_dist_f64(p, a, b) < r - 1e-5;
    if !inside([xm, ym]) {
        return;
    }
    for (row, y) in [y0, y1].into_iter().enumerate() {
        if !inside([xm, y]) {
            continue;
        }
        for (col, x) in [x0, x1].into_iter().enumerate() {
            let depth = &mut depths[2 * row + col];
            if hi > *depth && inside([x, y]) && inside([x, ym]) {
                *depth = hi;
            }
        }
    }
}

// Only the polygon builder uses this order. Keep every original obstacle
// for Z events, analytical witnesses, seam checks and prefix invalidation.
struct SlabCuts {
    ids: Vec<usize>,
    full_depths: Vec<f64>,
    suffix_max: Vec<f64>,
}

impl SlabCuts {
    fn new(mut ids: Vec<usize>, obstacles: &[ObsEntry], rotary: bool) -> Self {
        let mut full_depths = Vec::new();
        if !rotary && ids.len() >= 32 {
            // For a top-down flat chord the directed slab envelopes are
            // invariant until the shallower endpoint. This includes ramps,
            // but never the slab that clips a ramp at an interior parameter.
            let depth = |oi: usize| match obstacles[oi] {
                ObsEntry::Swept(c) if matches!(c.tip, crate::cmd::cam_field::Tip::Flat)
                    && !c.flipped && c.d_lo_a == 0.0 && c.d_lo_b == 0.0
                    && c.d_hi_a.is_finite() && c.d_hi_b.is_finite() => c.d_hi_a.min(c.d_hi_b),
                _ => f64::NEG_INFINITY,
            };
            // Cache only this slab's candidates. Stable sorting preserves the
            // input order of equal-depth ramps, including duplicate chords.
            let mut ranked: Vec<_> = ids.drain(..).map(|oi| (oi, depth(oi))).collect();
            ranked.sort_by(|a, b| b.1.total_cmp(&a.1));
            let mut deepest = rustc_hash::FxHashMap::<_, _>::default();
            for (oi, d) in ranked {
                if d > 0.0 && let ObsEntry::Swept(c) = obstacles[oi] {
                    // Same directed chord and clip, same effective radii on
                    // BOTH bounds. Endpoint containment implies containment at
                    // every t. Never combine the depths of two crossing ramps.
                    let key = ([c.a[0], c.a[1], c.b[0], c.b[1], c.radius, c.chord_err].map(f64::to_bits), c.clip_idx);
                    let prior = deepest.entry(key).or_insert((f64::NEG_INFINITY, f64::NEG_INFINITY));
                    if prior.0 >= c.d_hi_a && prior.1 >= c.d_hi_b {
                        continue;
                    }
                    *prior = (c.d_hi_a, c.d_hi_b);
                    full_depths.push(d);
                }
                ids.push(oi);
            }
        }
        // A ramp can stay active after the end of its invariant range.
        // Bound the whole remaining suffix by BOTH endpoint depths.
        let mut suffix_max = vec![0.0; full_depths.len()];
        let mut max_hi = 0.0_f64;
        for i in (0..full_depths.len()).rev() {
            if let ObsEntry::Swept(c) = obstacles[ids[i]] {
                max_hi = max_hi.max(c.d_hi_a).max(c.d_hi_b);
            }
            suffix_max[i] = max_hi;
        }
        Self { ids, full_depths, suffix_max }
    }

    fn candidates(&self, start: usize, za: f64) -> impl Iterator<Item = &usize> + Clone {
        let stop = self.suffix_max.partition_point(|&h| h > za);
        self.ids[start..stop.max(start)].iter().chain(&self.ids[self.full_depths.len()..])
    }

    fn fixed_prefix(&self, za: f64, zb: f64) -> usize {
        if za < 0.0 || zb <= za + 1e-6 {
            return 0;
        }
        self.full_depths.partition_point(|&d| d >= zb)
    }
}

#[derive(Clone, Copy)]
enum ObsEntry {
    Swept(crate::cmd::cam_field::SweptCut),
    Oblique(crate::cmd::cam_field::ObliqueCut),
    Region { idx: usize, d_lo: f64, d_hi: f64 },
    ObliqueRegion(usize),
}

#[cfg(test)]
pub(crate) fn flat_prefix_readings(stocks: &[StockModel], part: &Region) -> Vec<Attachment> {
    let mut cache = PrefixCells::default();
    stocks.iter().map(|s| stock_part_attachment_inner(s, part, false, false, false, Some(&mut cache), true).0).collect()
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod wave6_tests {
    use super::*;

    #[test]
    fn wave6_flat_runs_require_contiguous_connected_identical_residuals() {
        let cell = rect_region_poly(0.0, 0.0, 1.0, 1.0);
        let left = rect_region_poly(0.0, 0.0, 0.5, 1.0);
        let right = rect_region_poly(0.5, 0.0, 1.0, 1.0);
        let a = outer_residual(&cell, &[left]).unwrap();
        let b = outer_residual(&cell, &[right]).unwrap();
        let z = [1.0, 1.002, 1.004, 1.006, 1.008];
        let (lo, hi) = (&z[..4], &z[1..]);
        let mut run = 0..1;
        assert!(extend_flat_run(&mut run, 1, &[true; 4], lo, hi, &a, &a));
        assert!(!extend_flat_run(&mut run, 2, &[true; 4], lo, hi, &a, &b));
        assert!(!extend_flat_run(&mut run, 2, &[true, true, false, true], lo, hi, &a, &a));
        assert!(!extend_flat_run(&mut run, 3, &[true; 4], lo, hi, &a, &a));
        let mut gap = z;
        gap[2] += 1e-9;
        assert!(!extend_flat_run(&mut run, 2, &[true; 4], &gap, hi, &a, &a));
        assert_eq!(run, 0..2);
    }

    #[test]
    fn wave6_flat_partition_keeps_the_unrounded_cad_audit() {
        let work = rect_region_poly(0.0, 0.0, 1.0, 1.0);
        // Keep the top edge 0.4 microns above the rounded intersection.
        // The extra corner outside the cell rules out the rectangle shortcut.
        let cad = Region::new(vec![vec![
            P2::new(-0.1, -0.1), P2::new(0.5, -0.1), P2::new(0.5, 0.1254),
            P2::new(-0.05, 0.1254), P2::new(-0.1, 0.1),
        ]]);
        let xy = flat_candidates(&work, &cad, None).unwrap();
        assert!(!xy.parts.is_empty());
        assert!(matches!(xy.audit, FlatAudit::Remainder(_) | FlatAudit::Whole));
    }

    #[test]
    fn wave8_slab_depth_order_and_duplicate_chords() {
        use crate::cmd::cam_field::SweptCut;
        let chord = SweptCut::flat_const([0.0, 0.0], [1.0, 0.0], 0.6, 0.0, 2.0);
        let mut rising = chord;
        rising.d_hi_b = 5.0;
        let mut deep = chord;
        deep.d_hi_a = 4.0;
        deep.d_hi_b = 3.0;
        let mut other = chord;
        other.clip_idx = Some(1);
        let mut obs = vec![ObsEntry::Swept(chord); 34];
        obs.extend([other, rising, deep, rising].map(ObsEntry::Swept));
        obs.push(ObsEntry::ObliqueRegion(0));
        let ids: Vec<_> = (0..obs.len()).rev().collect();
        let plan = SlabCuts::new(ids.clone(), &obs, false);
        assert_eq!(plan.ids, [36, 37, 34, 38]);
        assert_eq!(plan.full_depths, [3.0, 2.0, 2.0]);
        assert_eq!(plan.suffix_max, [5.0, 5.0, 2.0]);
        assert_eq!(SlabCuts::new(ids.clone(), &obs, true).ids, ids);
        assert_eq!(SlabCuts::new(ids[..31].to_vec(), &obs, false).ids, ids[..31]);
    }

    #[test]
    fn wave6_dense_sweeps_preserve_crossing_ramps_and_clips() {
        use crate::cmd::cam_field::SweptCut;
        let level = SweptCut::flat_const([0.0, 0.0], [1.0, 0.0], 0.6, 0.0, 2.0);
        let mut rising = level;
        rising.d_hi_b = 4.0;
        let mut falling = level;
        falling.d_hi_a = 4.0;
        let mut other_clip = level;
        other_clip.clip_idx = Some(1);
        let mut chord = level;
        chord.chord_err = 0.002;
        let mut blind = level;
        blind.d_lo_a = 1.0;
        blind.d_lo_b = 1.0;
        let mut obs = vec![ObsEntry::Swept(level); 128];
        obs.extend([rising, falling, other_clip, chord, blind].map(ObsEntry::Swept));
        let ids: Vec<_> = (0..obs.len()).collect();
        let plan = SlabCuts::new(ids.clone(), &obs, false);
        assert!(plan.ids.len() <= 6);
        assert!((128..133).all(|id| plan.ids.contains(&id)));
        assert_eq!(plan.fixed_prefix(1.0, 2.0), plan.ids.len() - 1);
        assert_eq!(plan.fixed_prefix(2.0, 2.0000015), 0);
        let active: Vec<_> = plan.candidates(0, 3.0).copied().collect();
        assert!(active.contains(&128) && active.contains(&129));
        assert_eq!(plan.candidates(0, 4.1).copied().collect::<Vec<_>>(), vec![132]);
        assert_eq!(SlabCuts::new(ids.clone(), &obs, true).ids, ids);
    }

    #[test]
    fn wave6_joint_clearance_requires_every_corner_and_depth() {
        let cell = [0.0, 0.0, 1.0, 1.0];
        let mut depths = [0.0; 4];
        extend_cleared_depths(&mut depths, cell, [0.25, 0.0], [0.25, 1.0], 0.26, 3.0);
        assert_eq!(depths, [3.0, 0.0, 3.0, 0.0]);
        // Leave an uncut strip along the right edge.
        extend_cleared_depths(&mut depths, cell, [0.74, 0.0], [0.74, 1.0], 0.2599, 3.0);
        assert_eq!(depths, [3.0, 0.0, 3.0, 0.0]);
        extend_cleared_depths(&mut depths, cell, [0.75, 0.0], [0.75, 1.0], 0.26, 1.0);
        assert_eq!(depths, [3.0, 1.0, 3.0, 1.0]);
    }

    #[test]
    fn wave6_local_capsule_keeps_both_directed_boundaries() {
        let cell = rect_region_poly(0.0, 0.0, 0.5, 0.5);
        for inscribed in [false, true] {
            for (p, q) in [
                ([-6.0, -0.8], [6.0, -0.8]),
                ([-0.8, -0.2], [-0.8, -0.2]),
                ([-4.0, -5.1], [4.0, 2.9]),
            ] {
                let cap = capsule_region_poly(p, q, 1.0, 24, inscribed);
                let local = local_capsule(&cap, [0.0, 0.0, 0.5, 0.5]);
                assert!(local.loops()[0].len() < cap.loops()[0].len());
                let before = cell.difference_unsimplified(&cap).unwrap();
                let after = cell.difference_unsimplified(&local).unwrap();
                assert!(!before.is_empty());
                assert!(poly_covered_by_region_f64(&before, &after));
                assert!(poly_covered_by_region_f64(&after, &before));
            }
        }
    }

    #[test]
    fn wave6_dense_stepdowns_keep_a_real_through_slot() {
        use crate::cmd::cam_field::SweptCut;
        let blank = StockModel::blank([12.0, 12.0, 4.0]);
        let part = rect_region_poly(-1.5, -1.5, 1.5, 1.5);
        for (depth, expected) in [(3.0, Attachment::Held), (4.0, Attachment::Detached)] {
            let mut field = blank.field().clone();
            for i in 0..48 {
                let s = 2.0 + f64::from(i) * 0.001;
                let z = depth - f64::from(i) * 0.01;
                let path = [[-s, -s], [s, -s], [s, s], [-s, s], [-s, -s]];
                for pair in path.windows(2) {
                    field.push_swept_cut(SweptCut::flat_const(pair[0], pair[1], 0.32, 0.0, z));
                }
            }
            let stock = StockModel::from_field(field);
            let (att, stats) = stock_part_attachment_with_stats(&stock, &part, false, false, false);
            assert_eq!(stats.graph_builds, 1);
            assert_eq!(att, expected);
        }
    }

    #[test]
    fn wave6_continuous_floor_and_fallbacks() {
        let mut stock = StockModel::blank([12.0, 12.0, 4.0]);
        let part = rect_region_poly(-2.0, -2.0, 2.0, 2.0);
        let trench = rect_region_poly(-3.0, -3.0, 3.0, 3.0).difference(&part).unwrap();
        stock.cut_disc(P2::new(0.0, 0.0), 0.43, 2.0);
        stock.cut_region(&trench, 3.7);
        let check = |s: &StockModel, r: &Region| stock_part_attachment_inner(s, r, false, false, false, None, true);
        let (att, stats) = check(&stock, &part);
        assert_eq!(att, Attachment::Held);
        assert_eq!(stats.graph_builds, 0);
        let outside = rect_region_poly(7.0, 7.0, 8.0, 8.0);
        let mixed = Region::new(vec![part.loops()[0].clone(), outside.loops()[0].clone()]);
        assert!(check(&stock, &mixed).0.blocks_followup());

        let mut split = stock.field().clone();
        split.split_bands.insert(1, vec![(0.0, 1.0), (2.0, 4.0)]);
        assert_eq!(check(&StockModel::from_field(split), &part).1.graph_builds, 1);
        let mut blind = stock.field().clone();
        blind.subcell_regions.push((part.clone(), 1.0, 2.0));
        assert_eq!(check(&StockModel::from_field(blind), &part).1.graph_builds, 1);

        stock.cut_region(&trench, 3.745);
        assert_eq!(check(&stock, &part).1.graph_builds, 1);
        stock.cut_region(&trench, 4.0);
        let (att, stats) = check(&stock, &part);
        assert_eq!(stats.graph_builds, 1);
        assert_eq!(att, Attachment::Detached);
    }

    #[test]
    fn wave6_preserves_unrounded_rotary_landings() {
        let cad = rect_region_poly(-3.0, -3.0, 3.0, 3.0);
        let work = rect_region_poly(-3.0, -2.1450874519703995, -2.5, -2.020305089104421);
        let rounded = work.intersection_unsimplified(&cad).unwrap();
        assert!(!poly_covered_by_region_f64(&work, &rounded));
        let exact = unrounded_flat_intersection(&work, &cad).unwrap();
        assert_eq!(exact.loops(), work.loops());

        let crossing = rect_region_poly(-3.0, -3.0145, -2.5, -2.90475);
        let clipped = unrounded_flat_intersection(&crossing, &cad).unwrap();
        let bb = clipped.bounds().unwrap();
        assert_eq!((bb.min.y, bb.max.y), (-3.0, -2.90475));

        let hole = rect_region_poly(-2.8004, -2.10, -2.8001, -2.05);
        let pierced = Region::new(vec![cad.loops()[0].clone(), hole.loops()[0].clone()]);
        assert!(unrounded_flat_intersection(&work, &pierced).is_none());
    }

    #[test]
    fn wave6_bore_wedge_needs_a_complete_landing() {
        // A sloped hole edge leaves a triangular collar touching the cell seam.
        let work = rect_region_poly(-2.007, 0.0, -1.928, 0.502);
        let plate = rect_region_poly(-15.0, -15.0, 15.0, 15.0);
        let hole = vec![
            P2::new(-2.007, 0.0),
            P2::new(0.0, -2.0),
            P2::new(2.0, 0.0),
            P2::new(0.0, 2.0),
            P2::new(-1.928, 0.502),
        ];
        let cad = Region::new(vec![plate.loops()[0].clone(), hole]);
        assert!(unrounded_flat_intersection(&work, &cad).is_none());
        // The padded wedge extends outside the cell. Its tight enclosing box
        // can land exactly, but a real gap anywhere inside the wedge must fail.
        assert!(certify_flat_overlap(&work, &cad, |p| poly_covered_by_region_f64(p, &work)));
        let gap = rect_region_poly(-2.0004, 0.25, -2.0001, 0.27);
        let landing = Region::new(vec![work.loops()[0].clone(), gap.loops()[0].clone()]);
        assert!(!certify_flat_overlap(&work, &cad, |p| poly_covered_by_region_f64(p, &landing)));
    }

    #[test]
    fn wave6_partial_collapse_only_certifies_actual_cad() {
        let work = rect_region_poly(0.0, 0.0, 1.0, 1.0);
        let cad = rect_region_poly(-0.1, -0.1, 0.5, 0.1254);
        let inter = work.intersection_unsimplified(&cad).unwrap();
        let rest = work.difference_unsimplified(&inter).unwrap();
        assert!(!inter.is_empty() && region_overlaps_region_interior_f64(&rest, &cad));
        let removed = rect_region_poly(-0.01, 0.124, 0.51, 0.126);
        assert!(!poly_covered_by_region_f64(&rest, &removed));
        assert!(certify_flat_overlap(&rest, &cad, |piece| poly_covered_by_region_f64(piece, &removed)));
        // This void is wholly in the dropped 0.4 micron strip.
        let island = rect_region_poly(0.2, 0.1251, 0.3, 0.1253);
        let cut = Region::new(vec![removed.loops()[0].clone(), island.loops()[0].clone()]);
        assert!(!certify_flat_overlap(&rest, &cad, |piece| poly_covered_by_region_f64(piece, &cut)));

        // Diagonal boundary touches only a wedge at the right end.
        let slope = Region::new(vec![vec![P2::new(0.0, -0.8), P2::new(1.0, -0.8), P2::new(1.0, 0.2)]]);
        let end = rect_region_poly(0.799, -0.001, 1.001, 0.201);
        assert!(certify_flat_overlap(&work, &slope, |p| poly_covered_by_region_f64(p, &end)));
    }

    #[test]
    fn wave6_unrounded_collar_needs_full_depth_cover_or_escape() {
        use crate::cmd::cam_field::SweptCut;
        let collar = rect_region_poly(0.0, 0.0, 0.1103, 0.01);
        assert!((collar.area() - 0.001103).abs() < 1e-12);
        let covered = |depth| {
            let cuts = [
                SweptCut::flat_const([0.027575, 0.005], [0.027575, 0.005], 0.029, 0.0, 1.5),
                SweptCut::flat_const([0.082725, 0.005], [0.082725, 0.005], 0.029, 0.0, depth),
            ];
            certify_flat_piece(&collar, |piece| {
                cuts.iter().any(|cut| {
                    let mut pcs = Vec::new();
                    cut.try_slice_slab_inner_pieces(0.5, 1.5, &mut pcs).unwrap();
                    pcs.iter().any(|&(a, b, r)| piece.loops()[0].iter().all(|p| pt_seg_dist_f64([p.x, p.y], a, b) < r))
                })
            })
        };
        assert!(covered(1.5));
        assert!(!covered(1.4999));
        let wall = rect_region_poly(-1.0, -1.0, 0.0004, 1.0);
        assert!(region_exit_only(&wall, &RegionBands::new(&wall), collar.bounds().unwrap(), [1.0, 0.0]));
        assert!(!region_exit_only(&wall, &RegionBands::new(&wall), collar.bounds().unwrap(), [-1.0, 0.0]));
    }

    #[test]
    fn wave6_real_circular_corners_still_block() {
        let part = rect_region_poly(-6.5, -6.5, 6.5, 6.5);
        let mut stock = StockModel::blank([20.0, 20.0, 10.0]);
        stock.cut_along(&[P2::ORIGIN, P2::ORIGIN], 6.0, 10.0);
        let outer = rect_region_poly(5.90, 0.20, 6.10, 0.50);
        let inner = rect_region_poly(5.984, 0.280, 5.990, 0.420);
        stock.cut_region(&Region::new(vec![outer.loops()[0].clone(), inner.loops()[0].clone()]), 10.0);
        assert_eq!(stock_part_attachment(&stock, &part, false, false, false), Attachment::Detached);

        let mut stock = StockModel::blank([30.0, 30.0, 10.0]);
        stock.cut_along(&[P2::new(-10.0, 0.0), P2::new(0.2, 0.0)], 8.0, 10.0);
        for cut in [
            rect_region_poly(8.180, 0.000, 8.352, 0.100),
            rect_region_poly(8.193, 0.200, 8.352, 0.350),
            rect_region_poly(8.202, 0.000, 8.352, 0.350),
        ] {
            stock.cut_region(&cut, 10.0);
        }
        let broad = rect_region_poly(-12.0, -12.0, 12.0, 12.0);
        assert!(stock_part_attachment(&stock, &broad, false, false, false).blocks_followup());
    }

    #[test]
    fn wave6_index_defers_at_edges_and_holes() {
        let ring = |r: f64| {
            (0..64)
                .map(|i| {
                    let angle = f64::from(i) * std::f64::consts::TAU / 64.0;
                    P2::new(r * angle.cos(), r * angle.sin())
                })
                .collect::<Vec<_>>()
        };
        let region = Region::new(vec![ring(4.0), ring(1.0)]);
        let bands = RegionBands::new(&region);
        assert_eq!(bands.uniform([-0.1, -0.1, 0.1, 0.1]), Some(false));
        assert_eq!(bands.uniform([1.5, -0.1, 1.6, 0.1]), Some(true));
        assert_eq!(bands.uniform([0.99999, -0.1, 1.1, 0.1]), None);
        // The inner and outer walls of the annulus have opposite exit directions.
        for (x, dx) in [(1.0, -1.0), (4.0, 1.0)] {
            let bb = rect_region_poly(x - 0.01, -0.01, x + 0.01, 0.01).bounds().unwrap();
            assert!(region_exit_only(&region, &bands, bb, [dx, 0.0]));
            assert!(!region_exit_only(&region, &bands, bb, [-dx, 0.0]));
        }
        for j in -18..18 {
            for i in -18..18 {
                let (x, y) = (f64::from(i) * 0.25, f64::from(j) * 0.25);
                if let Some(hit) = bands.uniform([x, y, x + 0.25, y + 0.25]) {
                    assert_eq!(hit, crate::cmd::cam_stock::region_overlaps_box_interior(&region, x, y, x + 0.25, y + 0.25));
                    assert_eq!(hit, crate::cmd::cam_stock::region_strictly_covers_box_exact(&region, x, y, x + 0.25, y + 0.25));
                }
            }
        }
    }

    #[test]
    fn wave6_prepared_cells_reuse_and_invalidation() {
        let mut stock = StockModel::blank([12.0, 12.0, 4.0]);
        let part = rect_region_poly(-2.0, -2.0, 2.0, 2.0);
        stock.cut_disc(P2::new(4.0, 0.0), 0.5, 4.0);
        let mut cache = PrefixCells::default();
        let mut check = |s: &StockModel| stock_part_attachment_inner(s, &part, false, false, false, Some(&mut cache), true);
        let (first, stats) = check(&stock);
        assert_eq!(first, Attachment::Held);
        assert_eq!(stats.graph_builds, 1);
        let (again, stats) = check(&stock);
        assert_eq!(again, first);
        assert_eq!(stats.graph_builds, 0);
        let ring = rect_region_poly(-3.0, -3.0, 3.0, 3.0).difference(&part).unwrap();
        stock.cut_region(&ring, 4.0);
        let (changed, stats) = check(&stock);
        assert_eq!(stats.graph_builds, 1);
        assert_eq!(changed, Attachment::Detached);
        let (repeat, stats) = check(&stock);
        assert_eq!(repeat, changed);
        assert_eq!(stats.graph_builds, 0);
    }

    #[test]
    fn wave6_distinct_followup_reasons() {
        let reason = |att: Attachment| att.followup_block("pocket", || None);
        assert!(reason(Attachment::Held).is_none());
        let detached = reason(Attachment::Detached).unwrap();
        assert!(detached.contains("detached") && !detached.contains("tabless"));
        let unsure = reason(Attachment::Indeterminate("missing witness".into())).unwrap();
        assert!(unsure.contains("indeterminate") && unsure.contains("missing witness"));
        assert!(!unsure.contains("detached") && !unsure.contains("tabless"));
        assert!(Attachment::Held.followup_block("trace", || Some("rim".into())).unwrap().contains("rim"));
    }
}

/// Change the shared motion before simulation, estimation, verify or post.
/// A flat blank, part and its tabs all end at or below zero. With no
/// fixtures or keep-outs the whole safe plane is a clear XY corridor.
pub(super) fn join_flat_operations(job: &mut CamJob) {
    use cam_core::model::Segment::Rapid;
    let full = job.settings.retract_z;
    let safe = job.settings.safe_z;
    if !(safe >= 1.0 && full > safe) || job.is_rotary() {
        return;
    }
    // A prefix reused after deleting/changing its successor must regain
    // its original exit. Re-evaluate every join in actual execution order.
    for op in &mut job.operations {
        if op.settings.retract_z == safe
            && let Some(Rapid { to }) = op.segments.last_mut()
            && to[2] == safe
        {
            to[2] = full;
            op.settings.retract_z = full;
        }
    }
    if !job.keepouts.is_empty() || !job.fixtures.is_empty() || job.setup.setup_count() != 1 {
        return;
    }
    for i in 1..job.operations.len() {
        let (before, after) = job.operations.split_at_mut(i);
        let (Some(prev), Some(next)) = (before.last_mut(), after.first_mut()) else { continue };
        if prev.tool != next.tool
            || prev.settings.safe_z != safe
            || next.settings.safe_z != safe
            || prev.settings.retract_z != full
            || [prev.id.as_str(), next.id.as_str()].iter().any(|id| {
                job.setup
                    .operations
                    .iter()
                    .find(|s| s.id == *id)
                    .is_none_or(|s| !allows_flat_link(s))
            })
        {
            continue;
        }
        if join_flat_motion(&mut prev.segments, &mut next.segments, full, safe) {
            prev.settings.retract_z = safe;
        }
    }
}

pub(crate) fn allows_flat_link(spec: &solidcraft_doc::cam::CamOperation) -> bool {
    spec.efficient_links && spec.blocks.is_empty() && spec.tabs.is_none() && spec.setup == 0
}

/// Apply the same safe-plane link to accepted operations and proposal motion.
pub(crate) fn join_flat_motion(
    prev: &mut [cam_core::model::Segment], next: &mut Vec<cam_core::model::Segment>, full: f64, safe: f64,
) -> bool {
    use cam_core::model::Segment::Rapid;
    let Some(Rapid { to: end }) = prev.last_mut() else { return false };
    let Some(Rapid { to: start }) = next.first_mut() else { return false };
    if end[2] != full || !(start[2] == full || start[2] == safe) {
        return false;
    }
    end[2] = safe;
    start[2] = safe;
    if matches!(next.as_slice(), [Rapid { to: a }, Rapid { to: b }, ..] if a == b) {
        next.remove(0);
    }
    true
}
