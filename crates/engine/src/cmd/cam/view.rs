//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

/// `cam.render`: which path the Manufacture viewport draws the simulated stock with.
///
/// The choice is the window's, like the view (`cam.view.set`), but unlike the view it is kept
/// here so the window has one place to read it from and a headless run can be told which path to
/// describe. Nothing in the job or the field changes with it: the painter and the GPU path draw
/// the same cells at the same depths.
pub(super) fn render_set(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.render";
    let q: CamRenderParams = parse(cmd, p)?;
    let before = s.cam_render;
    if let Some(name) = q.mode.as_deref() {
        let Some(want) = StockRender::parse(name) else {
            return Err(bad(
                cmd,
                format!(
                    "mode must be `gpu` or `painter`, not `{name}`: `gpu` draws the simulated stock as its own \
                     geometry through the GPU renderer, `painter` as flat quads — pass mode: \"gpu\" or mode: \
                     \"painter\", or leave it out to hear which one is in use"
                ),
            ));
        };
        s.cam_render = want;
    }
    to_value(CamRenderResult { mode: s.cam_render.as_str().to_string(), changed: s.cam_render != before })
}

/// `cam.view`: which parts of the Manufacture viewport are drawn over the stock.
///
/// The flags are the window's, like the orbit (`cam.view.set`) and the render path
/// (`cam.render`), and they are kept here for the same reason: one place for the viewport to
/// read, and a headless run can be told which frame a capture of the stock is in. Nothing in
/// the job, the field or the stock's material changes with them — a stock-only frame is the
/// same pixels the overlay was drawn over, which is what makes it a reference for a comparison.
pub(super) fn view(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.view";
    let q: CamViewParams = parse(cmd, p)?;
    let before = s.cam_view.clone();
    if let Some(on) = q.toolpaths {
        s.cam_view.toolpaths = on;
    }
    if let Some(on) = q.stock {
        s.cam_view.stock = on;
    }
    if let Some(on) = q.table {
        s.cam_view.table = on;
    }
    if let Some(on) = q.tool {
        s.cam_view.tool = on;
    }
    if let Some(on) = q.labels {
        s.cam_view.labels = on;
    }
    if let Some(on) = q.region {
        s.cam_view.region = on;
    }
    if let Some(on) = q.rotary {
        s.cam_view.rotary = on;
    }
    if let Some(on) = q.envelope {
        s.cam_view.envelope = on;
    }
    if let Some(ops) = q.ops {
        // An id the job does not hold is a typo, and a call that silently ignored it would
        // leave the caller believing it had hidden an operation it had not named.
        let known: Vec<String> = s.cam.as_ref().map(|job| job.operations.iter().map(|op| op.id.clone()).collect()).unwrap_or_default();
        for id in ops.keys() {
            if !known.iter().any(|k| k == id) {
                return Err(bad(
                    cmd,
                    if known.is_empty() {
                        format!(
                            "`ops` names `{id}`, and there is no CAM job with operations to hide: create one with `cam.job.create` and add a toolpath first"
                        )
                    } else {
                        format!("`ops` names `{id}`, which is not an operation of this job: the job has {}", known.join(", "))
                    },
                ));
            }
        }
        for (id, on) in ops {
            s.cam_view.ops.insert(id, on);
        }
    }
    let ops = s.cam.as_ref().map(|job| job.operations.iter().map(|op| (op.id.clone(), s.cam_view.op_shown(&op.id))).collect()).unwrap_or_default();
    let changed = s.cam_view != before;
    to_value(CamViewResult {
        toolpaths: s.cam_view.toolpaths,
        stock: s.cam_view.stock,
        table: s.cam_view.table,
        tool: s.cam_view.tool,
        labels: s.cam_view.labels,
        region: s.cam_view.region,
        rotary: s.cam_view.rotary,
        envelope: s.cam_view.envelope,
        ops,
        changed,
    })
}

pub(super) fn view_set(_s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.view.set";
    let q: CamViewSetParams = parse(cmd, p)?;
    if q.yaw.is_none() && q.pitch.is_none() && q.zoom.is_none() && q.pan.is_none() {
        return Err(bad(
            cmd,
            "name at least one of yaw, pitch, zoom or pan: the call aims the Manufacture view, and there is nothing in \
             it to aim",
        ));
    }
    let mut clamped = false;
    let yaw = match q.yaw {
        Some(v) if v.is_finite() && v.abs() <= 3600.0 => Some(v),
        Some(v) => return Err(bad(cmd, format!("yaw must be finite degrees within ±3600, not {v}"))),
        None => None,
    };
    let pitch = match q.pitch {
        Some(v) if v.is_finite() => {
            let kept = v.clamp(VIEW_MIN_PITCH_DEG, 90.0);
            clamped |= (kept - v).abs() > 1e-9;
            Some(kept)
        }
        Some(v) => return Err(bad(cmd, format!("pitch must be finite degrees, not {v}"))),
        None => None,
    };
    let zoom = match q.zoom {
        Some(v) if v.is_finite() && v > 0.0 => {
            let kept = v.clamp(VIEW_ZOOM[0], VIEW_ZOOM[1]);
            clamped |= (kept - v).abs() > 1e-9;
            Some(kept)
        }
        Some(v) => return Err(bad(cmd, format!("zoom must be a positive magnification, not {v}"))),
        None => None,
    };
    let pan = match q.pan {
        Some(v) if v.len() == 2 && v.iter().all(|n| n.is_finite() && n.abs() <= 100_000.0) => Some([v[0], v[1]]),
        Some(v) => {
            return Err(bad(cmd, format!("pan must be two finite offsets in points, within ±100000, not {v:?}")));
        }
        None => None,
    };
    to_value(CamViewSetResult { yaw, pitch, zoom, pan, clamped })
}

/// `4 × Ø3.175 mm` — the holes a `drill` or a `bore` cuts, or nothing when it cuts none.
pub(super) fn holes_summary(holes: &[Hole]) -> Option<String> {
    let first = holes.first()?;
    let same = holes.iter().all(|h| (h.diameter - first.diameter).abs() <= 1e-9);
    Some(if same {
        format!("{} × Ø{} mm", holes.len(), trimmed(first.diameter))
    } else {
        let lo = holes.iter().map(|h| h.diameter).fold(f64::INFINITY, f64::min);
        let hi = holes.iter().map(|h| h.diameter).fold(f64::NEG_INFINITY, f64::max);
        format!("{} holes, Ø{}–Ø{} mm", holes.len(), trimmed(lo), trimmed(hi))
    })
}

/// A setup's name in the words a refusal uses: `a`/`b` for a two-sided job, the index for a
/// rotary one (`A0`), and the index number for anything else.
pub(crate) fn setup_name(job: &CamJob, index: usize) -> String {
    if job.is_rotary() {
        let a = job.setup.index_of(index);
        format!("{} at A{}", char::from(b'a' + u8::try_from(index).unwrap_or(0).min(25)), trimmed(a))
    } else {
        match index {
            0 => "A".to_string(),
            1 => "B".to_string(),
            n => n.to_string(),
        }
    }
}

/// A length with its trailing zeros off, for prose (`3.175`, `6`, `0.5`).
pub(super) fn trimmed(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".to_string() } else { s.to_string() }
}

/// One tool of a job as every reply describes it.
///
/// The collet is read from the **job's** machine rather than from what was resolved when the job
/// was planned: `machine.set` re-points a job at another profile without replanning it, and a view
/// that kept the old machine's collet would tell an operator to fit an `S` the firmware drops — or
/// to fit a change the new profile cannot make at all.
pub(super) fn tool_view(job: &CamJob, t: &JobTool) -> CamToolView {
    CamToolView {
        stickout_mm: t.calibration.stickout_mm,
        substrate: t.calibration.substrate.clone(),
        core_ratio: t.calibration.core_ratio,
        holder_compliance_um_per_n: t.calibration.holder_compliance_um_per_n,
        flex: t.flex.view(),
        id: t.tool.id.clone(),
        name: t.name.clone(),
        library: t.library.clone(),
        material: t.material.clone(),
        diameter: t.tool.diameter,
        number: t.number,
        slot: t.number,
        shank: t.shank,
        collet: job.machine.collet_index_for(t.shank).map(u64::from),
        collet_dia: job.machine.collet_for(t.shank).map(|c| c.dia),
        flutes: u64::from(t.tool.flutes),
        flute_length: t.flute_length,
        overall_length: t.overall_length,
        tip_angle: t.tip_angle,
        corner_radius: t.corner_radius,
        tip_diameter: t.tip_diameter,
        rpm: t.tool.rpm,
        type_name: t.tool.kind.as_str().to_string(),
        shape: t.shape.clone(),
        feed: t.settings.feed,
        plunge: t.settings.plunge,
        stepdown: t.settings.stepdown,
        stepover: t.settings.stepover,
        notes: t.notes.clone(),
        hand_loaded: t.hand_loaded,
        manual_change: matches!(job.machine.slot_of(t.number), Ok(crate::machine::ToolSlot::Manual(_))) && !t.hand_loaded,
    }
}

/// A traced path, summarised for the view: the line's length and whether it closes, so a caller can
/// see that the operation follows the curve it drew without reading every coordinate back.
fn path_view(spec: &solidcraft_doc::cam::CamOperation) -> Option<crate::schema::cam::CamOpPathView> {
    let pieces = &spec.path;
    if pieces.is_empty() {
        return None;
    }
    let closed = pieces.first().zip(pieces.last()).is_some_and(|(a, b)| {
        let (s, e) = (a.start(), b.end());
        (s[0] - e[0]).abs() < 1e-3 && (s[1] - e[1]).abs() < 1e-3
    });
    // `side` is the operation's own word for a trace (`on`, `left`, `right`); a trace that names
    // none runs on the line, which is what the view says rather than nothing.
    let side = match spec.side.as_deref().map(str::trim).unwrap_or("").to_ascii_lowercase().as_str() {
        "" => "on".to_string(),
        other => other.to_string(),
    };
    Some(crate::schema::cam::CamOpPathView {
        pieces: u64::try_from(pieces.len()).unwrap_or(u64::MAX),
        length_mm: pieces.iter().map(solidcraft_doc::cam::CamPathPiece::length).sum(),
        closed,
        side,
    })
}

/// The leads, in one sentence: `in arc r1.50 left, out line 2.00 mm`.
fn leads_view(spec: &solidcraft_doc::cam::CamOperation) -> Option<String> {
    let one = |l: &solidcraft_doc::cam::CamLead| {
        let side = if l.side.is_empty() { "left" } else { l.side.as_str() };
        if l.kind == "line" { format!("line {} mm {side}", l.size) } else { format!("arc r{} {side}", l.size) }
    };
    let mut said: Vec<String> = Vec::new();
    if let Some(l) = &spec.lead_in {
        said.push(format!("in {}", one(l)));
    }
    if let Some(l) = &spec.lead_out {
        said.push(format!("out {}", one(l)));
    }
    (!said.is_empty()).then(|| said.join(", "))
}

/// One lead as the panel edits it: the word, the number and the side, never a sentence.
///
/// `side` is always spelled out — an operation that never chose one runs on the left, and a form
/// whose side chip was lit on nothing would post a different lead from the one it showed.
fn lead_view(l: &solidcraft_doc::cam::CamLead) -> crate::schema::cam::CamLeadView {
    crate::schema::cam::CamLeadView {
        kind: if l.kind.is_empty() { "arc".to_string() } else { l.kind.clone() },
        size: l.size,
        side: if l.side.is_empty() { "left".to_string() } else { l.side.clone() },
    }
}

impl CamJobView {
    /// Everything the Manufacture workspace draws, computed once from the planned job.
    pub fn of(job: &CamJob) -> CamJobView {
        // The document's own record of each operation, by id: which setup it runs in, the reason
        // it is here and the hole size it was asked for. One map, because the alternative — a
        // search of the setup's operation list per operation — makes the view of a job of ten
        // thousand operations a hundred million comparisons, on every reply.
        let specs: BTreeMap<&str, &solidcraft_doc::cam::CamOperation> = job.setup.operations.iter().map(|s| (s.id.as_str(), s)).collect();
        let setup_of = |id: &str| specs.get(id).map_or(0, |s| s.setup);
        // Each setup is its own program, so each is estimated on its own and the totals are the
        // two programs added: a side-B pass is not cheaper for sharing a blank with side A.
        // Estimated over the job's own operations: building a `Toolpath` for this would copy
        // every segment of every operation on every reply. The machine's own planner numbers go
        // in with them: the number a machinist plans around is what the controller will do in
        // the corners, not length ÷ feed.
        let limits = job.machine.planner_limits();
        let mut estimate = cam_core::estimate::estimate_ops(
            job.operations.iter().filter(|o| setup_of(&o.id) == 0),
            cam_core::estimate::DEFAULT_RAPID_MM_MIN,
            cam_core::estimate::DEFAULT_TOOL_CHANGE_SECONDS,
            limits,
        );
        for s in 1..job.setup.setup_count() {
            let i = u8::try_from(s).unwrap_or(u8::MAX);
            let e = cam_core::estimate::estimate_ops(
                job.operations.iter().filter(|o| setup_of(&o.id) == i),
                cam_core::estimate::DEFAULT_RAPID_MM_MIN,
                cam_core::estimate::DEFAULT_TOOL_CHANGE_SECONDS,
                limits,
            );
            estimate.operations.extend(e.operations);
            estimate.total_seconds += e.total_seconds;
            estimate.cut_seconds += e.cut_seconds;
            estimate.rapid_seconds += e.rapid_seconds;
            estimate.at_feed_seconds += e.at_feed_seconds;
            estimate.at_feed_cut_seconds += e.at_feed_cut_seconds;
            estimate.corner_seconds += e.corner_seconds;
        }
        let by_id: BTreeMap<&str, &cam_core::estimate::OperationEstimate> = estimate.operations.iter().map(|o| (o.id.as_str(), o)).collect();
        let mut operations = Vec::with_capacity(job.operations.len());
        let (mut cut_mm, mut rapid_mm, mut min_z, mut max_z) = (0.0, 0.0, f64::INFINITY, f64::NEG_INFINITY);
        for op in &job.operations {
            let e = by_id.get(op.id.as_str()).copied();
            let placement = job.placement.get(op.id.as_str());
            let face = placement.map_or(job.face, |p| p.face);
            let face_z = placement.map_or(job.face_z, |p| p.face_z);
            // Where on the face this operation cuts, as it was planned: the whole face, a choice of
            // its loops, or a polygon — reported rather than inferred from the motion. A region
            // defined by a sketch also says **which** sketch (`region.sketch`), because the loops
            // the view lists are the ones that sketch resolved to and cannot be handed back as face
            // loops: the sketch is the definition, and it is what `cam.toolpath.add` reads.
            let own = specs.get(op.id.as_str()).and_then(|s| s.region.as_ref());
            let sketched = own.and_then(|r| r.sketch);
            // **The boundary itself, so a region can be handed back whole.** A traced release ring
            // is not one of the model's loops, and it is far too long to be worth retyping: the
            // points are the only way a caller can add the same cut again, and `cam.toolpath.add`
            // reads them straight back out of this object.
            let points: Vec<[f64; 2]> = own.map(|r| r.polygon.clone()).unwrap_or_default();
            let region = placement.map_or_else(
                || CamOpRegionView {
                    kind: "face".to_string(),
                    loops: Vec::new(),
                    points: Vec::new(),
                    sketch: sketched,
                    column: false,
                    area: job.region.area().abs(),
                    bounds: [0.0; 4],
                },
                |p| CamOpRegionView {
                    kind: p.region.kind.to_string(),
                    loops: p.region.loops.clone(),
                    points,
                    sketch: sketched,
                    // The word that makes this boundary a column of stock in a hole rather than a
                    // patch of the face: without it the printed object is a region that would be
                    // refused if handed back, so `region: op.region` did not re-add this cut.
                    column: own.is_some_and(|r| r.column),
                    area: p.region.area,
                    bounds: p.region.bounds,
                },
            );
            let hole_diameter = specs.get(op.id.as_str()).and_then(|s| s.hole_diameter);
            let rapid = op
                .segments
                .iter()
                .scan(None::<[f64; 3]>, |prev, seg| {
                    let to = seg.to();
                    let step = prev.map(|p| ((p[0] - to[0]).powi(2) + (p[1] - to[1]).powi(2) + (p[2] - to[2]).powi(2)).sqrt());
                    *prev = Some(to);
                    Some(match seg {
                        Segment::Rapid { .. } => step.unwrap_or(0.0),
                        _ => 0.0,
                    })
                })
                .sum::<f64>();
            let op_max_z = op.segments.iter().map(|s| s.to()[2]).fold(f64::NEG_INFINITY, f64::max);
            let op_min_z = if op.segments.is_empty() { 0.0 } else { op.min_z() };
            let cut = op.feed_length();
            let seconds = e.map_or(0.0, |e| e.seconds);
            let at_feed_seconds = e.map_or(0.0, |e| e.at_feed_seconds);
            let corner_seconds = e.map_or(0.0, |e| e.corner_seconds);
            cut_mm += cut;
            rapid_mm += rapid;
            min_z = min_z.min(op_min_z);
            max_z = max_z.max(op_max_z);
            operations.push(CamOpView {
                id: op.id.clone(),
                // **A rest pass names itself.** Its motion is a pocket's — the clearing arithmetic
                // that takes a leftover is the pocket planner's, deliberately, so the motion's kind
                // says `pocket` — but the operation the document holds is a `rest`, and that is what
                // was asked for. The panel keys the row's name, its edit form and its entry chips on
                // this word (a rest pass takes a plunge and never a helix, because its region is a
                // ring of leftovers a fraction of a millimetre wide), so an operator who added a
                // rest pass must not read `Pocket · rest-1`. Every other kind reports the motion's
                // own word, exactly as it always did.
                op: specs
                    .get(op.id.as_str())
                    .map(|spec| spec.op.as_str())
                    .filter(|word| *word == "rest")
                    .unwrap_or_else(|| op.kind.as_str())
                    .to_string(),
                // The cell this pass was bought at, when it states one: the form's control, read
                // back from the document, so a reopened job shows the tolerance it was planned at.
                cell: specs.get(op.id.as_str()).and_then(|s| s.cell),
                // Which setup the operation runs in — the index it is turned to.
                setup: if job.is_rotary() {
                    char::from(b'a' + setup_of(&op.id).min(25)).to_string()
                } else if setup_of(&op.id) == 0 {
                    "a".to_string()
                } else {
                    "b".to_string()
                },
                a_deg: job.setup.index_of(usize::from(setup_of(&op.id))),
                tool: op.tool.clone(),
                slot: placement.map_or(job.tool_number, |p| p.tool),
                holes: placement.and_then(|p| holes_summary(&p.holes)),
                bed_holes: placement
                    .map(|p| {
                        p.bed_holes
                            .iter()
                            .map(|h| crate::schema::cam::CamBedHoleView { id: h.id.clone(), at: h.at, depth: h.depth, bore: h.bore })
                            .collect()
                    })
                    .unwrap_or_default(),
                cut: CamOpCutView {
                    feed: placement.map_or(op.settings.feed, |p| p.nominal_feed),
                    plunge: op.settings.plunge,
                    // The speed an operation turns at is its own, else the speed of the tool it runs with —
                    // not the job's first tool: a drill in T2 turns at its own rpm, and the program
                    // posts exactly that (`M3 S9000` after `M6 T2`).
                    rpm: op
                        .settings
                        .rpm
                        .unwrap_or_else(|| job.tool_for(Some(placement.map_or(job.tool_number, |p| p.tool))).map_or(job.tool.rpm, |t| t.tool.rpm)),
                    stepdown: op.settings.stepdown,
                    stepover: op.settings.stepover,
                    stock_to_leave: placement.map_or(0.0, |p| p.stock_to_leave),
                },
                effective_feed: op.settings.feed,
                face: face as u64,
                face_z,
                region,
                // **The floor and the boundary side as the request gave them**, beside the resolved
                // region: these are what `cam.toolpath.add` reads back, so an operation copied out of
                // this view is added as the operation it was, not as one retyped from `min_z`.
                depth: specs.get(op.id.as_str()).and_then(|s| s.depth),
                side: specs.get(op.id.as_str()).and_then(|s| s.side.clone()),
                // The cone's own two numbers, as the design states them: the groove an `engrave`
                // was asked for and the floor a `vcarve` may not cut below. Absent on every other
                // operation, and absent on a cone operation that states neither.
                width: specs.get(op.id.as_str()).and_then(|s| s.width),
                flat_depth: specs.get(op.id.as_str()).and_then(|s| s.flat_depth),
                hole_diameter,
                entry: specs.get(op.id.as_str()).map_or_else(
                    || "auto".to_string(),
                    |s| {
                        if s.entry.is_empty() { "auto".to_string() } else { s.entry.clone() }
                    },
                ),
                path: specs.get(op.id.as_str()).and_then(|s| path_view(s)),
                leads: specs.get(op.id.as_str()).and_then(|s| leads_view(s)),
                lead_in: specs.get(op.id.as_str()).and_then(|s| s.lead_in.as_ref()).map(lead_view),
                lead_out: specs.get(op.id.as_str()).and_then(|s| s.lead_out.as_ref()).map(lead_view),
                corner_feed: specs.get(op.id.as_str()).filter(|s| s.corner_feed).map(|_| true),
                transition_feed: specs.get(op.id.as_str()).filter(|s| s.transition_feed).map(|_| true),
                step_up_mm: specs.get(op.id.as_str()).and_then(|s| s.step_up_mm),
                rest_3d: specs.get(op.id.as_str()).and_then(|s| s.rest_3d.then_some(true)),
                residual_tolerance_mm: specs.get(op.id.as_str()).and_then(|s| s.residual_tolerance_mm),
                parallel_mode: specs.get(op.id.as_str()).and_then(|s| s.parallel_mode.clone()),
                corner_relief: specs.get(op.id.as_str()).filter(|s| s.corner_relief).map(|_| true),
                smart_seam: specs.get(op.id.as_str()).filter(|s| s.smart_seam).map(|_| true),
                finish_leads: specs.get(op.id.as_str()).filter(|s| s.finish_leads).map(|_| true),
                overlap: specs.get(op.id.as_str()).map(|s| s.overlap).filter(|v| *v != 0.0),
                strategy: specs.get(op.id.as_str()).and_then(|s| match s.op.as_str() {
                    "adaptive" => Some("adaptive".into()),
                    "pocket" if s.raster => Some("raster".into()),
                    _ => None,
                }),
                ramp_angle: specs.get(op.id.as_str()).and_then(|s| s.ramp_angle),
                blocks: specs.get(op.id.as_str()).map(|s| s.blocks.iter().flat_map(|b| b.lines.iter().cloned()).collect()).unwrap_or_default(),
                // The same lines, kept with where each group goes: the sheet prints the flat list,
                // and the panel has to be able to open an operation's blocks for editing without
                // guessing which of them run before the cut.
                block_groups: specs
                    .get(op.id.as_str())
                    .map(|s| {
                        s.blocks
                            .iter()
                            .map(|b| crate::schema::cam::CamBlockView {
                                when: if b.when.is_empty() { "start".to_string() } else { b.when.clone() },
                                lines: b.lines.clone(),
                            })
                            .collect()
                    })
                    .unwrap_or_default(),
                tabs: placement.and_then(|p| p.tabs).map(|t| CamTabsView {
                    count: t.count as u64,
                    width: t.width,
                    height: t.height,
                    start_deg: t.start_deg,
                    top_z: (op_min_z + t.height).min(0.0),
                }),
                segments: op.segments.len() as u64,
                cut_mm: cut,
                rapid_mm: rapid,
                min_z: op_min_z,
                max_z: op_max_z,
                seconds,
                clock: cam_core::estimate::format_clock(seconds),
                at_feed_seconds,
                at_feed_clock: cam_core::estimate::format_clock(at_feed_seconds),
                corner_seconds,
                reason: specs.get(op.id.as_str()).map(|s| s.reason.clone()).filter(|r| !r.is_empty()),
                // What the operation has to say about the cut it planned: a groove's width and
                // depth, a carve's depth range, a region the bit cannot reach. Recomputed with
                // the plan, so it is the same sentence a reopened design gives.
                notes: placement.map(|p| p.notes.clone()).unwrap_or_default(),
                // **What a rest pass decided**, for the row that made the decision. The region
                // above is the site the planner was given; this is the leftover itself.
                rest: placement.and_then(|p| p.rest.as_ref()).map(|r| crate::schema::cam::CamRestView {
                    source: r.source.clone(),
                    reference: r.reference.clone(),
                    floor: r.floor,
                    threshold: r.threshold,
                    remove_area: r.remove_area,
                    reach_area: r.reach_area,
                    cut_area: r.cut_area,
                    places: r.blobs as u64,
                    square_area: r.square_area,
                    corner_area: r.corner_area,
                    ignored_thin_area: r.thin_area,
                    ignored_narrow_area: r.narrow_area,
                    feed_mm: r.feed_mm,
                    cut_mm: r.cut_mm,
                    air_mm: r.air_mm,
                    rapid_at_depth_mm: r.rapid_at_depth_mm,
                    plan: r.plan.clone(),
                    strokes: r.strokes as u64,
                    stroke_mm: r.stroke_mm,
                    descents: r.descents,
                    descent_mm: r.descent_mm,
                    descent_mm3: r.descent_mm3,
                }),
                // What the passes actually are, from the report the plan carries — never from what
                // the caller asked for, because a forced span makes those two different.
                direction: op.direction.as_ref().map(|d| d.label()),
                spindle: op.direction.as_ref().map(|d| d.spindle.m_code().to_string()),
                direction_forced: op.direction.as_ref().map(|d| d.forced_notes()).unwrap_or_default(),
                // The operation's own coolant choice, in the word the panel and the sheet print:
                // `off` for an operation that never set one, which is every operation written
                // before this field existed.
                coolant: specs.get(op.id.as_str()).and_then(|s| cam_post::model::Coolant::of_word(&s.coolant)).unwrap_or_default().word().to_string(),
                coolant_codes: specs.get(op.id.as_str()).and_then(|s| cam_post::model::Coolant::of_word(&s.coolant)).and_then(|c| c.describe()),
            });
        }
        if !operations.is_empty() {
            min_z = min_z.min(operations.iter().map(|o| o.min_z).fold(f64::INFINITY, f64::min));
        }
        let bounds = job.region.bounds();
        let region = CamRegionView {
            area: job.region.area().abs(),
            loops: job.region.loops().len() as u64,
            outline_length: job.outer.total_length(),
            bounds: bounds.map_or([0.0; 4], |b| [b.min.x, b.min.y, b.max.x, b.max.y]),
        };
        // The face's loops, in the ordinals a region names them by: what a caller asserts a picked
        // region against, and what the viewport draws and lets a click bind to.
        let loops: Vec<CamLoopView> = (0..job.loops.len())
            .map(|i| {
                let b = job.loops.bounds(i);
                let c = job.loops.centroid(i).unwrap_or(P2::ORIGIN);
                CamLoopView {
                    ordinal: i as u64 + 1,
                    depth: job.loops.depth(i) as u64,
                    hole: job.loops.is_hole(i),
                    area: job.loops.area(i),
                    bounds: b.map_or([0.0; 4], |b| [b.min.x, b.min.y, b.max.x, b.max.y]),
                    centroid: [c.x, c.y],
                    points: job.loops.loop_at(i).map_or_else(Vec::new, |l| l.iter().map(|p| [p.x, p.y]).collect()),
                }
            })
            .collect();
        CamJobView {
            flex_fail_um: job.setup.flex_fail_um,
            body: job.body.clone(),
            name: job.name.clone(),
            // The setups this job holds: side A always, side B when the part is cut on both
            // faces. The arithmetic is `cam.flip.plan`'s own, so the panel and the planner cannot
            // disagree about where the blank is.
            setups: crate::cmd::cam_flip::setup_views(job),
            face: job.face as u64,
            face_z: job.face_z,
            face_loops: job.loops.len() as u64,
            face_area: region.area,
            depth_available: job.depth_available(),
            needs_depth: job.needs_depth(),
            material: job.material.clone(),
            // How this job's operations enter unless they say otherwise — the same word the rows
            // were planned from, so a panel can show it and a caller can assert it.
            entry: job.setup.entry.clone(),
            stock: CamStockView {
                size: job.stock.size,
                shape: job.setup.stock.shape.clone(),
                material: job.stock.material.clone(),
                part_offset: job.setup.stock.part_offset,
                align: job.setup.stock.align.clone(),
                margin: job.setup.stock.margin,
                edge_margins: {
                    let [sx, sy, _] = job.stock.size;
                    let [px, py, _] = job.part_size;
                    let [ox, oy, _] = job.setup.stock.part_offset;
                    [
                        sx / 2.0 + ox - px / 2.0,
                        sy / 2.0 + oy - py / 2.0,
                        sx / 2.0 - ox - px / 2.0,
                        sy / 2.0 - oy - py / 2.0,
                    ]
                },
                part_size: job.part_size,
                blank_xy: job.blank.centre,
                past_edges: job.blank.past,
            },
            rotary: job.setup.rotary.as_ref().map(|r| crate::schema::cam::CamRotaryView {
                axis: r.axis.clone(),
                centre_x: r.centre_x,
                axis_at: [job.rotary_axis_y(), job.rotary_axis_z()],
                centre: r.centre,
                safe_y: r.safe_y,
                max_length: r.max_length,
                max_diameter: r.max_diameter,
                macros: job.machine.rotary.as_ref().map_or_else(Vec::new, |p| vec![p.check.clone(), p.enable.clone()]),
            }),
            tool: tool_view(job, &job.tools[0]),
            tools: job.tools.iter().map(|t| tool_view(job, t)).collect(),
            // The operator's drawer, as the job declares it: what `cam.plan` may propose loading.
            loadable: job.setup.loadable.clone(),
            clearance: CamClearanceView {
                safe_z: job.settings.safe_z,
                retract_z: job.settings.retract_z,
                // The post parks no lower than its proven 25 mm, so this is what the program
                // actually lifts to before it ends.
                park_z: job.settings.safe_z.max(cam_post::carvera::Z_CHANGE),
            },
            region,
            loops,
            operations,
            origin: crate::schema::cam::CamOriginView {
                kind: job.origin.kind.clone(),
                default: job.origin.default,
                corner: job.setup.origin.corner.clone(),
                side: job.setup.origin.side.clone(),
                zero: job.origin.zero,
                at: job.origin.at,
                label: job.origin.label.clone(),
            },
            probe: crate::cmd::cam_probe::view(job),
            keepouts: job.keepouts.iter().map(KeepOut::view).collect(),
            fixtures: job.fixtures.iter().map(KeepOut::view).collect(),
            totals: CamTotalsView {
                cut_mm,
                rapid_mm,
                seconds: estimate.total_seconds,
                clock: estimate.clock(),
                at_feed_seconds: estimate.at_feed_seconds,
                at_feed_clock: estimate.at_feed_clock(),
                corner_seconds: estimate.corner_seconds,
                // `0s` is not a cornering cost, it is a program that has no corners: the row is
                // left out (an empty string) unless the ramps add up to a whole second.
                corner_clock: if estimate.corner_seconds >= 0.5 { cam_core::estimate::format_clock(estimate.corner_seconds) } else { String::new() },
                // The number is a model, and it says so where it is quoted: which planner it
                // assumed, where those numbers came from, and what length ÷ feed would have said.
                estimate_basis: format!(
                    "modelled with {} — a model of how the planner runs the program, not a measurement; \
                     the same moves at length ÷ feed come to {}",
                    job.machine.planner_basis(),
                    estimate.at_feed_clock()
                ),
                min_z: if min_z.is_finite() { min_z } else { 0.0 },
                max_z: if max_z.is_finite() { max_z } else { 0.0 },
                tool_changes: tool_changes(job),
            },
            // The features the plan named as ones it could not cut, as it named them: saved on
            // the setup, so a design reopened tomorrow still says what its program is not — and,
            // behind them, the rows **this** rebuild had to leave out because their own path ran
            // through the design (`CamJob::rebuild_declines`). Both are statements about the same
            // program, so they are one list to the operator.
            skipped: job
                .setup
                .skipped
                .iter()
                .chain(job.rebuild_declines.iter())
                .map(|s| crate::schema::cam_plan::CamPlanSkipView {
                    feature: s.feature.clone(),
                    why: s.why.clone(),
                    setup: u64::from(s.setup),
                    depth_mm: s.depth_mm,
                    kind: s.kind.clone(),
                    face: s.face,
                    area_mm2: s.area_mm2,
                    opens_to_mm: s.opens_to_mm,
                    footprint: s.footprint.map(Into::into),
                    width_mm: s.width_mm,
                })
                .collect(),
            warnings: job.warnings.clone(),
        }
    }
}

/// **How many tool changes the job's programs call for**, counted per setup.
///
/// A change is a row whose cutter is not the cutter of the row before it *in the same program*: a
/// two-setup job posts side A and side B as two files, between which the blank is turned over and
/// the machine re-zeroed by hand, so the jump from the last row of one program to the first of the
/// other is not an ATC call and must not be counted as one. This is the number the ordering pass
/// exists to bring down, and the number the panel shows.
pub(crate) fn tool_changes(job: &CamJob) -> u32 {
    let mut changes = 0;
    let mut last: Option<(u8, i64)> = None;
    for (index, _) in job.operations.iter().enumerate() {
        let Some(spec) = job.setup.operations.get(index) else { continue };
        let row = (spec.setup, spec.tool.unwrap_or_default());
        if let Some(prev) = last
            && prev.0 == row.0
            && prev.1 != row.1
        {
            changes += 1;
        }
        last = Some(row);
    }
    changes
}

/// **One program's own numbers**, from the plan it is posted from: the clock, the cut distance, the
/// Z range it commands, the tool changes in its run order and the tabs it leaves standing.
///
/// `cam.gcode.export` reports this beside the file so the POST card can say what the button will
/// write before it writes it. `setup` is the program: `Some(s)` is one setup of the job, `None` is
/// every index of a rotary job — the same pairing the post itself takes. The estimate is made with
/// the machine's planner numbers and the same constants `cam.job` estimates with, so the card's
/// clock and the workspace's totals are one model, and a single-setup job's two figures agree.
pub(crate) fn program_view(job: &CamJob, setup: Option<u8>) -> CamProgramView {
    let ops: Vec<&Operation> = match setup {
        Some(s) => job.operations_of(s).collect(),
        None => job.operations.iter().collect(),
    };
    let estimate = cam_core::estimate::estimate_ops(
        ops.iter().copied(),
        cam_core::estimate::DEFAULT_RAPID_MM_MIN,
        cam_core::estimate::DEFAULT_TOOL_CHANGE_SECONDS,
        job.machine.planner_limits(),
    );
    let (mut cut_mm, mut min_z, mut max_z, mut tabs, mut changes, mut last) = (0.0, f64::INFINITY, f64::NEG_INFINITY, 0u64, 0u32, None::<i64>);
    let mut slots: Vec<i64> = Vec::with_capacity(ops.len());
    for op in &ops {
        let placement = job.placement.get(op.id.as_str());
        cut_mm += op.feed_length();
        // A program's deepest cut and its highest approach: the two ends of the Z range a reader
        // holds the file to. An operation with no motion (`segments` empty) contributes neither.
        if !op.segments.is_empty() {
            min_z = min_z.min(op.min_z());
            max_z = max_z.max(op.segments.iter().map(|s| s.to()[2]).fold(f64::NEG_INFINITY, f64::max));
        }
        tabs = tabs.saturating_add(placement.and_then(|p| p.tabs).map_or(0, |t| t.count as u64));
        // A change is a row whose cutter is not the cutter of the row before it — counted per
        // program, exactly as the job's own number is, because the jump between a two-setup job's
        // two files is a hand re-zero rather than an ATC call.
        let slot = placement.map_or(job.tool_number, |p| p.tool);
        if last.is_some_and(|prev| prev != slot) {
            changes += 1;
        }
        last = Some(slot);
        slots.push(slot);
    }
    CamProgramView {
        seconds: estimate.total_seconds,
        clock: estimate.clock(),
        cut_mm,
        min_z: if min_z.is_finite() { min_z } else { 0.0 },
        max_z: if max_z.is_finite() { max_z } else { 0.0 },
        tool_changes: changes,
        slots,
        tabs,
    }
}
