//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

/// A sketch an operation names has to be resolved **before** the operation is planned.
///
/// The job's map of sketch loops is built by `plan_job` from the operations the setup already
/// holds, and the one `cam.toolpath.add` is about to add is not one of them yet — so a region
/// naming a sketch would be refused as a bug in the engine. Resolving it here, into the job the
/// add is planned against, is the same resolution a replan of the saved setup performs, from the
/// same code; the operation it is for is only the name the refusal would use.
fn resolve_sketch_region(s: &mut Session, sketch: Option<u64>, op_id: &str, cmd: &'static str) -> Result<()> {
    let Some(id) = sketch else { return Ok(()) };
    let Some(job) = s.cam.as_ref() else { return Ok(()) };
    if job.sketch_regions.contains_key(&id) {
        return Ok(());
    }
    let (frame, face_z, face) = (job.frame, job.face_z, job.face);
    let state = s.world_state()?;
    let region = super::job::sketch_region(&state, &frame, face_z, face, id, op_id, cmd)?;
    if let Some(job) = s.cam.as_mut() {
        job.sketch_regions.insert(id, region);
    }
    Ok(())
}

/// One batch entry with the request's shared fields folded in, **on the JSON**, so that only what
/// the entry actually wrote competes with what the request wrote.
///
/// A typed merge cannot tell "the entry said `None`" from "the entry said nothing": every field it
/// would fall back to the request's is also a field with a default, so a request that states
/// `stepdown: 0.517` beside `ops` would be overridden by the entry's default `stepdown: 1.0` in a
/// way nobody wrote. Presence is the only honest signal, and only the JSON carries it.
///
/// The fields that identify one operation — `id`, `index`, `path`, `region`, `tabs`, `edges`,
/// `bed_holes`, `blocks` — are never inherited: two operations cannot share one id, one run-order
/// position, one sketch or one set of drilled holes. `cut` is folded key by key, the entry's own
/// number winning where it states one.
fn merge_entry(
    shared: &serde_json::Map<String, Value>,
    entry: &Value,
) -> std::result::Result<Value, String> {
    const IDENTITY: [&str; 9] = ["ops", "id", "index", "path", "region", "tabs", "edges", "bed_holes", "blocks"];
    let own = entry
        .as_object()
        .ok_or_else(|| format!("one operation is an object, not `{}`", kind_word(entry)))?;
    let mut merged = serde_json::Map::new();
    for (key, value) in shared {
        if IDENTITY.contains(&key.as_str()) {
            continue;
        }
        match (key.as_str(), value, own.get(key)) {
            // `cut` is a record of five numbers, so it folds one number at a time.
            ("cut", Value::Object(base), Some(Value::Object(mine))) => {
                let mut cut = base.clone();
                for (k, v) in mine {
                    cut.insert(k.clone(), v.clone());
                }
                merged.insert(key.clone(), Value::Object(cut));
            }
            // An entry that states the key at all — even as `null` — has spoken.
            (_, _, Some(_)) => {}
            (_, _, None) => {
                merged.insert(key.clone(), value.clone());
            }
        }
    }
    for (key, value) in own {
        if key != "ops" {
            merged.insert(key.clone(), value.clone());
        }
    }
    Ok(Value::Object(merged))
}

/// The word for what a JSON value is, for a refusal nobody has to decode: `null`, `true`, `3`,
/// `"rough"`, `[…]`, `{…}`.
fn kind_word(v: &Value) -> &'static str {
    match v {
        Value::Null => "null",
        Value::Bool(_) => "a boolean",
        Value::Number(_) => "a number",
        Value::String(_) => "a string",
        Value::Array(_) => "a list",
        Value::Object(_) => "an object",
    }
}

pub(super) fn toolpath_add(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.toolpath.add";
    let q: CamAddParams = parse(CMD, p)?;
    // **A copy of a saved operation is one request, and it is the whole operation.** It goes down
    // its own path before any hand-built field is read, so there is no subset of the source that
    // could be left behind — `face` included.
    if let Some(src) = q.copy.clone() {
        let src = src.trim().to_string();
        if src.is_empty() {
            return Err(bad(
                CMD,
                "`copy` names no operation: give the id of an operation this job already holds (`cam.job` lists them), \
                 or describe the operation by hand without `copy`",
            ));
        }
        if !q.ops.is_empty() {
            return Err(bad(
                CMD,
                "`copy` is one operation at a time: `ops` is a list of operations described field by field, and a copy \
                 of a saved operation is one request of its own — send it on its own",
            ));
        }
        copy_beside(CMD, p, &src)?;
        add_copy(s, &src, q.id.as_deref(), q.index, CMD)?;
        return job_value(s);
    }
    if q.ops.is_empty() {
        add_one(s, q, CMD)?;
    } else {
        // A batch: the request is a list of the operations, and the fields beside it are the ones
        // they all share. Each entry is the request with its own fields laid over the shared ones,
        // so `setup`, `depth`, `tool`, `cut`, … are stated once instead of once per operation —
        // and an entry that states one of them itself wins.
        //
        // The merge is done on the JSON, before the entry is parsed: a typed merge would read a
        // field the entry never wrote as the default and take the shared one away, so a batch that
        // states `stepdown` once beside `ops` would silently plan every entry at the default grid.
        // What an entry states is what it states; what it leaves out is the request's, if the
        // request stated it at all.
        //
        // The list is planned whole before any of it joins the job (`add_many`), so a batch that
        // fails at its fiftieth operation leaves the job exactly as it was.
        let shared = p.as_object().ok_or_else(|| bad(CMD, "the request is not an object"))?;
        let mut plan: Vec<CamAddParams> = Vec::with_capacity(q.ops.len());
        for (i, entry) in q.ops.iter().enumerate() {
            if entry.get("ops").is_some_and(|v| !v.is_null()) {
                return Err(bad(
                    CMD,
                    format!("`ops[{i}]` is one operation, not a batch: put its fields beside its own `op`, without `ops` inside it"),
                ));
            }
            let merged = merge_entry(shared, entry)
                .map_err(|why| bad(CMD, format!("`ops[{i}]` is not one operation: {why}")))?;
            let merged: CamAddParams = parse(CMD, &merged)?;
            let merged = if merged.op.trim().is_empty() {
                return Err(bad(
                    CMD,
                    format!(
                        "`ops[{i}]` names no `op`: give each entry its own (`pocket`, `contour`, …), or state it once beside `ops` as the kind every entry that omits one runs"
                    ),
                ));
            } else {
                merged
            };
            plan.push(merged);
        }
        add_many(s, &plan, CMD)?;
    }
    job_value(s)
}

/// The region an operation keeps, from the region the caller gave — `None` is the whole face.
///
/// `cam.job` prints a whole-face operation's region as `{"kind": "face", "area": …, "bounds":
/// […], "loops": []}`, and that is the spelling this reads: the view's word for "the whole face"
/// is the request's word for it, so an operation copied out of its own view narrows nothing and is
/// added back as the operation it was. A region that calls itself `face` — the whole of it — and
/// also names loops or a boundary is two answers to one question, and is refused rather than
/// guessed at; the refusal for a region that names nothing in any other words is the planner's,
/// and is not loosened here.
fn region_field(cmd: &'static str, r: &CamRegionParam) -> Result<Option<solidcraft_doc::cam::CamRegion>> {
    if r.whole_face() {
        return Ok(None);
    }
    // **A column is the mouth of an opening, and nothing else.** The word changes how the boundary
    // is read — stock standing in a hole rather than a patch of the face — so a request that pairs
    // it with loops or a sketch is asking for two different cuts: refuse both spellings rather than
    // pick one and silently drop the other.
    if r.column {
        let mut beside: Vec<&str> = Vec::new();
        if !r.loops.is_empty() {
            beside.push("`loops`");
        }
        if r.sketch.is_some() {
            beside.push("`sketch`");
        }
        if r.kind.as_deref() == Some("silhouette") {
            beside.push("`kind: \"silhouette\"`");
        }
        if !beside.is_empty() {
            return Err(bad(
                cmd,
                format!(
                    "`region` says `column: true` — the mouth of an opening right through the part — and also names {}: a column is a boundary \
                     over a void, so give its own `points`/`polygon` and nothing else",
                    beside.join(", ")
                ),
            ));
        }
        if r.polygon.is_empty() && r.points.is_empty() {
            return Err(bad(
                cmd,
                "`region` says `column: true` and names no boundary: a column is the mouth of an opening right through the part — give the \
                 mouth's `points` (`[[x, y], …]`, mm in the stock frame), which is what `cam.job` prints for one",
            ));
        }
    }
    if r.kind.as_deref() == Some("face") {
        let mut named: Vec<&str> = Vec::new();
        if !r.loops.is_empty() {
            named.push("loops");
        }
        if !r.polygon.is_empty() {
            named.push("a polygon");
        }
        if r.sketch.is_some() {
            named.push("a sketch");
        }
        return Err(bad(
            cmd,
            format!(
                "`region` says `kind: \"face\"`, which is the whole face, and also names {}: give the whole face as \
                 `{{\"kind\": \"face\", \"loops\": []}}` (the way `cam.job` prints it) or name the part it cuts without \
                 the word \"face\"",
                named.join(", ")
            ),
        ));
    }
    Ok(crate::schema::cam::region_of(r))
}

/// **A caller's `column: true`, proved against the part before it buys anything.**
///
/// `CamRegion::column` makes a boundary mean the stock standing in a hole of the part rather than a
/// patch of the machined face: the on-face test is skipped, and a cut deeper than the cutter's
/// flutes is forgiven because there is no wall for the body above them to grind. Both are right for
/// a mouth the planner has read and empty for a wall, so the word is not taken from a request on
/// trust. This asks the planner's own question again — [`crate::cmd::cam_plan::ThroughOpen::of`]
/// over the part as this setup leaves it — and refuses the row if anything of the part stands
/// anywhere in its boundary. One proof decides the word, whoever writes it: the planner proving its
/// own mouth, or an operation copied out of its view and added back.
fn certify_column(s: &Session, job: &CamJob, spec: &solidcraft_doc::cam::CamOperation, cmd: &'static str) -> Result<()> {
    let Some(region) = spec.region.as_ref().filter(|r| r.column) else { return Ok(()) };
    let id = spec.id.as_str();
    let ring: Vec<P2> = region.polygon.iter().map(|p| P2::new(p[0], p[1])).collect();
    if ring.len() < 3 {
        return Err(bad(
            cmd,
            format!(
                "`{id}`: `region.column` says this boundary is the stock standing in a hole of the part, and a hole's mouth is a closed \
                 boundary — give its own `points`/`polygon` (`[[x, y], …]`, mm in the stock frame)"
            ),
        ));
    }
    let body = super::plan::body_for_setup(s, job, spec.setup, cmd)?;
    let surface = crate::cmd::cam_plan::PartSurface::of_body(&body, job)
        .map_err(|why| bad(cmd, format!("`{id}`: `region.column` has to be proved against the part, and it cannot be read here: {why}")))?;
    // The mouth's z is only stated beside the ring (the proof asks the whole height of the part),
    // so the job's own face is the honest reading here: the ring is the hole, not the plate.
    if crate::cmd::cam_plan::ThroughOpen::of(&ring, job.face_z, &surface).is_none() {
        return Err(bad(
            cmd,
            format!(
                "`{id}`: `region.column` says this boundary is the stock standing in a hole of the part, and either the part has material \
                 standing inside it or the boundary is too small to be the mouth of one (a mouth is at least Ø1 mm over 1 mm²): a column is a \
                 mouth with nothing in it at any height (the planner reads one off the part's own faces, and `cam.verify` charges a pillar left \
                 in a hole to both setups). Cut it as a pocket over the face's material — `region` with the face's `loops`, or a `polygon` — or, \
                 when it really is an opening with material over it, cut that material first"
            ),
        ));
    }
    Ok(())
}

/// One operation: planned against the job as it stands, then put in it.
pub(super) fn add_one(s: &mut Session, q: CamAddParams, cmd: &'static str) -> Result<()> {
    ensure_cam(s)?;
    // Before the job is borrowed to plan against: a sketch region is read from the model here so
    // the operation being added plans against the same loops a replanned setup would give it.
    let name = q.id.clone().unwrap_or_else(|| q.op.clone());
    resolve_sketch_region(s, q.region.as_ref().and_then(|r| r.sketch), &name, cmd)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other("there is no CAM job yet: run `cam.job.create` first, with the face to machine selected".to_string()));
    };
    let taken: BTreeMap<String, String> = job.setup.operations.iter().map(|o| (o.id.clone(), o.op.clone())).collect();
    let mut next_id = job.next_id;
    let (index, operation, placement, spec) = prepare_add(s, job, q, &taken, &mut next_id, job.operations.len(), cmd)?;
    commit(s, index, operation, placement, spec, next_id, cmd)
}

/// **Put a planned operation into the job**, in the one place that owns the order rule.
///
/// `cam.toolpath.add`'s hand-built path and its [`add_copy`] path both commit here, so a copy is
/// held to the same hand-loaded-cutter order as a row typed out by hand, spends the same id
/// counter, and takes the same stale-plan bookkeeping with it.
fn commit(
    s: &mut Session,
    index: usize,
    operation: Operation,
    placement: OpPlacement,
    spec: solidcraft_doc::cam::CamOperation,
    next_id: usize,
    cmd: &'static str,
) -> Result<()> {
    let orig = s
        .cam
        .as_ref()
        .ok_or_else(|| EngineError::Other("the CAM job went away while the operation was planned".to_string()))?
        .clone();
    let added_setup = spec.setup;
    let affects_later_setup = orig.setup.operations.iter().any(|o| o.setup > added_setup);
    if index < orig.operations.len() || affects_later_setup {
        let mut next_setup = orig.setup.clone();
        let spec_idx = if index < orig.operations.len() {
            let target_id = orig.operations[index].id.clone();
            let pos = orig
                .setup
                .operations
                .iter()
                .position(|o| o.id == target_id)
                .ok_or_else(|| bad(cmd, format!("cannot locate saved specification for `{target_id}`")))?;
            next_setup.operations.insert(pos, spec);
            pos
        } else {
            let pos = next_setup.operations.len();
            next_setup.operations.push(spec);
            pos
        };
        let machine = orig.machine.clone();
        let mut rebuilt = super::job::plan_setup_over(s, &next_setup, Some(&orig), spec_idx, Some(machine), cmd)?;
        rebuilt.next_id = next_id;
        super::job::invalidate_from_setup(&mut rebuilt, added_setup);
        s.cam = Some(rebuilt);
        if let Err(e) = super::job::settle_rebuilt(s) {
            s.cam = Some(orig);
            job_changed(s);
            return Err(e);
        }
        job_changed(s);
        write_setup(s);
        return Ok(());
    }
    // Fast-path append onto the highest setup: replay carried stock and enforce release barriers.
    if orig.is_rotary() {
        let (_, detached) = super::job::replay_rotary_prefix_checked(
            s,
            &orig,
            &orig.setup.operations,
            added_setup,
            true,
            true,
            cmd,
        );
        if let Some(rel_id) = detached {
            return Err(bad(
                cmd,
                format!(
                    "`{}` cannot be added on setup {} because {rel_id}",
                    spec.id,
                    super::view::setup_name(&orig, usize::from(added_setup)),
                ),
            ));
        }
    } else if let Some(rel_id) = super::job::check_flat_prefix_detached(s, &orig, added_setup, cmd)? {
        return Err(bad(
            cmd,
            format!(
                "`{}` cannot be added on setup {} after `{rel_id}` detached the part from the blank",
                spec.id,
                super::view::setup_name(&orig, usize::from(added_setup)),
            ),
        ));
    }
    let Some(job) = s.cam.as_mut() else {
        return Err(EngineError::Other("the CAM job went away while the operation was planned".to_string()));
    };
    if let Some(hand) = job.tools.iter().find(|t| t.hand_loaded) {
        let rotary = job.is_rotary();
        let mut runs: Vec<(String, String)> = Vec::new();
        for op in &job.operations {
            if rotary || job.setup_of(&op.id) == spec.setup {
                runs.push((op.id.clone(), op.tool.clone()));
            }
        }
        runs.push((operation.id.clone(), operation.tool.clone()));
        let refs: Vec<(&str, &str)> = runs.iter().map(|(id, tool)| (id.as_str(), tool.as_str())).collect();
        let which = if rotary || job.setup.setup_count() > 1 {
            format!("setup {}", super::view::setup_name(job, usize::from(spec.setup)))
        } else {
            "the program".to_string()
        };
        super::job::hand_loaded_in_order(hand.number, &which, &refs, cmd)?;
    }
    job.placement.insert(operation.id.clone(), placement);
    job.operations.push(operation);
    job.setup.operations.push(spec);
    job.next_id = next_id;
    super::job::invalidate_from_setup(job, added_setup);
    job_changed(s);
    write_setup(s);
    Ok(())
}

/// Many operations in one request, planned together and put in the job only when every one of
/// them plans: a batch that fails at its fiftieth operation leaves the job exactly as it was.
///
/// The operations are planned against the job as it stands, before any of them is in it. Nothing
/// in planning reads the operations already planned — an operation is planned from the job's
/// face, stock, rack and keep-outs — so this is the same plan the same operations get one request
/// at a time, without the copy of the job that rolling back a half-applied batch would need.
pub(super) fn add_many(s: &mut Session, list: &[CamAddParams], cmd: &'static str) -> Result<()> {
    ensure_cam(s)?;
    // Every sketch the batch names, resolved before the job is borrowed to plan against. A sketch
    // read that fails refuses the batch before any of it is planned, which is the same all-or-
    // nothing rule the rest of a batch follows.
    for q in list {
        let name = q.id.clone().unwrap_or_else(|| q.op.clone());
        resolve_sketch_region(s, q.region.as_ref().and_then(|r| r.sketch), &name, cmd)?;
    }
    let Some(orig_job) = s.cam.as_ref() else {
        return Err(EngineError::Other("there is no CAM job yet: run `cam.job.create` first, with the face to machine selected".to_string()));
    };
    // Stage onto a cloned working job so each operation in the batch sees the exact material,
    // placements, and tab keepouts created by earlier operations in the same batch, and roll back
    // atomically (leaving `s.cam` untouched) if any operation fails.
    let orig = orig_job.clone();
    let mut staged = orig.clone();
    let mut taken: BTreeMap<String, String> = staged.setup.operations.iter().map(|o| (o.id.clone(), o.op.clone())).collect();
    let mut next_id = staged.next_id;
    let mut setups: Vec<u8> = Vec::with_capacity(list.len());
    let mut earliest_spec_pos: usize = orig.setup.operations.len();
    for (i, q) in list.iter().enumerate() {
        let cur_len = staged.operations.len();
        let (index, operation, placement, spec) = prepare_add(s, &staged, q.clone(), &taken, &mut next_id, cur_len, cmd).map_err(|e| match e {
            EngineError::BadParams { msg, .. } => bad(cmd, format!("ops[{i}] could not be planned, so none of the {} was added: {msg}", list.len())),
            other => other,
        })?;
        let at = index.min(staged.operations.len());
        // P1-02: Map built insertion position to `setup.operations` by operation ID (never drift
        // across declined specs!).
        let spec_at = if at < staged.operations.len() {
            let target_id = staged.operations[at].id.as_str();
            staged
                .setup
                .operations
                .iter()
                .position(|o| o.id == target_id)
                .ok_or_else(|| bad(cmd, format!("cannot locate saved specification for `{target_id}`")))?
        } else {
            staged.setup.operations.len()
        };
        earliest_spec_pos = earliest_spec_pos.min(spec_at);
        taken.insert(spec.id.clone(), spec.op.clone());
        setups.push(spec.setup);
        staged.placement.insert(operation.id.clone(), placement);
        staged.operations.insert(at, operation);
        staged.setup.operations.insert(spec_at, spec);
    }
    // R4-P0-01: Run authoritative program-order `plan_setup_over` UNCONDITIONALLY on every batch
    // (including append-only batches!) so release barriers, opposing-side thinning, rotary
    // cross-index detachment, and hand-loaded order are enforced identically across all paths.
    let setup_snapshot = staged.setup.clone();
    let machine = orig.machine.clone();
    let mut final_job = super::job::plan_setup_over(s, &setup_snapshot, Some(&orig), earliest_spec_pos, Some(machine), cmd)?;
    final_job.next_id = next_id;
    if let Some(min_setup) = setups.iter().copied().min() {
        super::job::invalidate_from_setup(&mut final_job, min_setup);
    }
    s.cam = Some(final_job);
    if let Err(e) = super::job::settle_rebuilt(s) {
        s.cam = Some(orig);
        job_changed(s);
        return Err(e);
    }
    job_changed(s);
    write_setup(s);
    Ok(())
}

/// **The id a new operation joins the job under**, from the id the caller gave or the job's own
/// counter, and the one refusal both spellings share.
///
/// A given id is held to `operation_id`'s rule (a label a program comment can carry) and may not
/// re-use a name the job already holds: an id names one operation in `cam.job`, `cam.toolpath.set`,
/// `cam.toolpath.remove` and the program's comments. A generated one steps over the names the job
/// holds as well as the counter — a hand-named operation can be called `face-1`, and the counter
/// does not move for an explicit id — so a caller who left `id` out is not told to leave `id` out.
fn pick_id(
    cmd: &'static str,
    op: &str,
    given: Option<&str>,
    taken: &BTreeMap<String, String>,
    next_id: &mut usize,
) -> Result<String> {
    let id = match given {
        Some(id) => operation_id(cmd, id)?,
        // The counter is only moved when the operation is committed: a refused add does not use
        // up a number, so the job's names stay the ones a caller can predict.
        None => loop {
            let n = next_id.saturating_add(1);
            let candidate = format!("{op}-{n}");
            *next_id = n;
            if !taken.contains_key(&candidate) {
                break candidate;
            }
            if n == usize::MAX {
                return Err(bad(cmd, format!("every number from 1 to {n} is taken: the job cannot name this {op} operation")));
            }
        },
    };
    if let Some(twin) = taken.get(&id) {
        return Err(bad(
            cmd,
            format!(
                "id `{id}` is already this job's {twin} operation: an id names one operation in `cam.job`, \
                 `cam.toolpath.set` and the program's comments, so give this one its own — or leave `id` \
                 out and the job names it `{op}-<n>`"
            ),
        ));
    }
    Ok(id)
}

/// **Nothing may be stated beside `copy` but the copy's own name and place.**
///
/// A copy of a saved operation is only faithful if it is the *whole* operation: a request that
/// said `copy: "socket-rough"` and also `depth: 6.35` would be a hand-built twin wearing the saved
/// row's name, and whichever of the two the engine chose the other would be a silent lie. So the
/// fields are refused by name rather than merged, and the caller is pointed at the edit that
/// keeps the copy a copy.
fn copy_beside(cmd: &'static str, p: &Value, src: &str) -> Result<()> {
    const ALLOWED: [&str; 3] = ["copy", "id", "index"];
    let mut beside: Vec<&str> = Vec::new();
    if let Some(obj) = p.as_object() {
        for (key, value) in obj {
            if ALLOWED.contains(&key.as_str()) {
                continue;
            }
            // An empty `ops` list says nothing; one with an entry is a batch, which is refused
            // before this check.
            if key == "ops" && value.as_array().is_some_and(Vec::is_empty) {
                continue;
            }
            beside.push(key.as_str());
        }
    }
    if beside.is_empty() {
        return Ok(());
    }
    beside.sort_unstable();
    let words = beside.iter().map(|key| format!("`{key}`")).collect::<Vec<_>>().join(", ");
    Err(bad(
        cmd,
        format!(
            "`copy` makes a second operation out of `{src}` whole, and {words} cannot be given beside it: a copy that also \
             stated its own depth or face would be a different operation wearing the saved row's name, and one of the two \
             would be silently ignored. Name the copy with `id` and place it with `index`, change it after it is added \
             (`cam.toolpath.set {{id: …}}`), or describe the operation by hand without `copy`"
        ),
    ))
}

/// **A saved operation, copied whole.** Every field of the record the document keeps — the face it
/// is planned on, its region, depth, entry, leads, tabs, numbers and blocks — joins the job as a
/// second operation, and it is planned by [`prepare_spec`], the same path a hand-built row takes.
///
/// This is the command that makes a copy of a faced operation *stay* faced: a caller who read the
/// view's fields and retyped the subset it thought mattered could leave `face` behind, and the same
/// depths then cut another surface (`t_9cba40c0`'s 5.00 mm gouge). Here there is no subset to get
/// wrong — the record is moved across, not re-described.
fn add_copy(s: &mut Session, src: &str, id: Option<&str>, index: Option<u64>, cmd: &'static str) -> Result<()> {
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other(
            "there is no CAM job yet: run `cam.job.create` first, with the face to machine selected".to_string(),
        ));
    };
    let Some(source) = job.setup.operations.iter().find(|o| o.id == src).cloned() else {
        let ids: Vec<String> = job.setup.operations.iter().map(|o| format!("`{}`", o.id)).collect();
        return Err(bad(
            cmd,
            format!(
                "`copy` names `{src}`, and this job holds no operation by that id: it holds {}. A copy takes a saved \
                 operation whole — run `cam.job` for the ids it has",
                if ids.is_empty() { "no operations yet".to_string() } else { ids.join(", ") }
            ),
        ));
    };
    // A sketch-backed region is read from the model before the job is borrowed to plan against, so
    // the copy plans against the same loops the operation it was copied from did.
    resolve_sketch_region(s, source.region.as_ref().and_then(|r| r.sketch), &source.id, cmd)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other("the CAM job went away while the copy was being read".to_string()));
    };
    let taken: BTreeMap<String, String> = job.setup.operations.iter().map(|o| (o.id.clone(), o.op.clone())).collect();
    let mut next_id = job.next_id;
    let mut spec = source;
    // The only two things a copy decides for itself: what it is called and where it runs.
    spec.id = pick_id(cmd, &spec.op, id, &taken, &mut next_id)?;
    let (index, operation, placement, spec) = prepare_spec(s, job, spec, index, job.operations.len(), cmd)?;
    commit(s, index, operation, placement, spec, next_id, cmd)
}

/// Everything `cam.toolpath.add` checks and plans for one operation, without putting it in the
/// job: `(where it goes, its plan, where it was placed, the record the document keeps)`.
pub(super) fn prepare_add(
    s: &Session,
    job: &CamJob,
    q: CamAddParams,
    taken: &BTreeMap<String, String>,
    next_id: &mut usize,
    len: usize,
    cmd: &'static str,
) -> Result<(usize, Operation, OpPlacement, solidcraft_doc::cam::CamOperation)> {
    if !q.ops.is_empty() {
        return Err(bad(cmd, "`ops` cannot hold `ops`: give one list of operations, with no nesting"));
    }
    if q.op.trim().is_empty() {
        return Err(bad(
            cmd,
            "no operation given: `op` is face, pocket, adaptive, contour, trace, drill or bore — or `ops`: [<one such object>, …] \
             for several at once",
        ));
    }
    let mut op = q.op.trim().to_ascii_lowercase();
    let raster = pocket_strategy(cmd, &mut op, q.strategy.as_deref())?;
    if !matches!(
        op.as_str(),
        "face"
            | "pocket"
            | "adaptive"
            | "contour"
            | "trace"
            | "engrave"
            | "vcarve"
            | "deburr"
            | "drill"
            | "bore"
            | "waterline"
            | "parallel"
            | "pencil"
            | "rough3d"
            | "rest"
    ) {
        return Err(bad(
            cmd,
            format!(
                "`{op}` is not an operation this workspace plans: use face, pocket, adaptive, contour, trace, engrave, vcarve, deburr, drill, bore, rest — or the passes that follow the part's surface, waterline, parallel and pencil, or the level-set roughing pass `rough3d`"
            ),
        ));
    }
    // **A measured whole face cannot be wider than the face it is planned on.** `cam.job` prints a
    // region with `area` and `bounds` — measurements of the surface it was read from — and an
    // operation's own region object is meant to be handed back whole. The `area` is a statement
    // about that surface, so a whole-face region handed back with no `face` can still be checked
    // against the surface this add will use: no region of a face is larger than the face. An echo
    // that measures more than the job's own face was therefore read on another surface, and
    // planning it here would cut that surface's cut on this one — `face` was the field that said
    // which, and it is the field a hand-built copy can leave out (`t_9cba40c0`).
    if q.face.is_none()
        && q.setup.unwrap_or(0) == 0
        && let Some(r) = q.region.as_ref()
        && r.kind.as_deref() == Some("face")
        && let Some(echoed) = r.area.filter(|a| a.is_finite())
    {
        let own = job.region.area().abs();
        if echoed > own * 1.01 + 0.5 {
            return Err(bad(
                cmd,
                format!(
                    "`region` measures {echoed:.1} mm² of a whole face, and face {} — the one this operation would be \
                     planned on — is {own:.1} mm²: no region of a face is larger than the face, so these measurements \
                     were read on another surface and the request names no `face` to say which. Name the face the \
                     region was read on (`face`), drop the measurement and give the boundary this face carries, or copy \
                     the saved operation whole (`copy: \"<id>\"`), which brings its face with it",
                    job.face
                ),
            ));
        }
    }
    // **The cell a surface pass reads the part at, judged at both ends.** It is the accuracy the
    // pass is bought at, so it has to be a cell the part can actually be sampled at: the same
    // bound `cam.verify` and `cam.sim.reset` judge their fields by, said in this operation's own
    // word (`cell`, not `cell_mm`). No other operation reads a cell, so giving one there is
    // refused by name rather than stored and ignored.
    if let Some(cell) = q.cell {
        if !matches!(op.as_str(), "waterline" | "parallel" | "pencil" | "rough3d") {
            return Err(bad(
                cmd,
                format!(
                    "`cell` is the size of one sample of the part's surface, which a `waterline`, `parallel`, `pencil` or `rough3d` pass is planned on, and `{op}` cuts in a plane where no cell is read: give it to one of those passes, or drop it"
                ),
            ));
        }
        super::util::check_field_cell(cmd, cell, job.stock.size).map_err(|e| bad(cmd, format!("{e}").replace("cell_mm", "`cell`")))?;
    }
    // **The groove numbers belong to the two cone operations and nowhere else.** `width` is what an
    // engraving cuts and what a deburr breaks the edge by; on any other operation it would be a
    // number that means nothing, so it is refused by name rather than ignored.
    if q.width.is_some() && !matches!(op.as_str(), "engrave" | "deburr") {
        return Err(bad(
            cmd,
            format!(
                "`width` is the groove an `engrave` cuts and the edge break a `deburr` takes off, and `{op}` does \
                 neither: give it to one of those, or drop it"
            ),
        ));
    }
    // **A deburr's depth is derived, never commanded.** The break the operator asks for is the
    // number; the Z that produces it follows from the cutter's own shape, and a depth given beside
    // the width would be a second answer to the same question.
    if q.depth.is_some() && op == "deburr" {
        return Err(bad(
            cmd,
            "a `deburr` takes the edge break it is asked for (`width`) and derives its depth from the cutter — \
             give `width`, not `depth`: a depth that does not match the bit's flank is a pass that barely \
             scratches the edge or cuts a step past it",
        ));
    }
    if q.flat_depth.is_some() && op != "vcarve" {
        return Err(bad(
            cmd,
            format!(
                "`flat_depth` is how deep a `vcarve` may go into a wide region, and `{op}` does not carve one: give it to a `vcarve` operation, or drop it"
            ),
        ));
    }
    if !q.bed_holes.is_empty() && op != "drill" {
        return Err(bad(cmd, format!("`bed_holes` names holes of the machine's plate, and only a `drill` plunges into them: `{op}` does not")));
    }
    // The id is checked where it enters, not only where a program is written: an id carrying a
    // line break would end the comment the post writes it in and the rest of it would be read as
    // G-code, so such an id is refused here and never becomes part of the job at all.
    let id = pick_id(cmd, &op, q.id.as_deref(), taken, next_id)?;
    // The literal blocks are checked before the record is built, so the refusal names the line the
    // caller would count to and a refused add never leaves a half-made operation behind.
    let blocks = blocks_doc(cmd, &id, &q.blocks)?;
    // **The numbers this operation runs at**, whether they were given one at a time beside `op` or
    // as the `cut` object `cam.job` reports. One resolver for both, so an operation copied from a
    // view is planned from exactly the numbers the view showed it running at.
    let cut = cut_numbers(cmd, &q)?;
    // **The slot, in either spelling the view prints.** `tool` is the ATC number or its `T1` word,
    // and `slot` is the number the view states beside it. Two spellings that disagree are two
    // answers to one question, so they are refused by both values rather than guessed at — the
    // same rule one number spelled twice in `cut` follows.
    let tool = match (q.tool, q.slot) {
        (Some(word), Some(number)) if word != number => {
            return Err(bad(
                cmd,
                format!("`tool` is the slot {word} and `slot` is {number}: an operation runs in one ATC slot, not two"),
            ));
        }
        (Some(one), _) | (None, Some(one)) => Some(one),
        (None, None) => None,
    };
    // The operation as the document keeps it: what the caller asked for, with nothing planned
    // yet. Planning happens below and again whenever the document is replanned, from this.
    let spec = solidcraft_doc::cam::CamOperation {
        id,
        op,
        face: q.face.as_ref().map(|f| f.index),
        member_faces: Vec::new(),
        // Side A unless the caller puts the operation in the second setup.
        setup: q.setup.unwrap_or(0),
        tool,
        region: match q.region.as_ref() {
            Some(r) => region_field(cmd, r)?,
            None => None,
        },
        hole_diameter: q.hole_diameter,
        // **The holes the face draws no loop of.** Carried as the row stated them: the planner
        // reads the same list when the row is planned again, so an operation added by hand and
        // one proposed by `cam.plan` cut the same holes (t_be097478).
        holes: q
            .holes
            .iter()
            .map(|h| solidcraft_doc::cam::CamHolePoint { at: h.at, diameter: h.diameter })
            .collect(),
        bed_holes: q.bed_holes.iter().map(|h| solidcraft_doc::cam::CamBedHole { id: h.id.trim().to_string(), depth: h.depth }).collect(),
        peck: q.peck,
        depth: q.depth,
        // The cell this pass was bought at. A surface pass stores its tolerance; the planner reads
        // the part at it, and nothing re-derives it later.
        cell: q.cell,
        // A row added by hand follows nothing: a finishing pair is the planner's own record.
        after: None,
        skim: q.skim,
        side: q.side.clone(),
        // What the caller asked the passes to do against the cutter's rotation. `None` is climb,
        // which is every operation written before the choice existed.
        direction: q.direction.clone(),
        // Air, vacuum or the external port, in the one word the post writes. `off` and an absent
        // field are both the empty string: nothing is written, so the operation posts as it did.
        coolant: coolant_word(cmd, q.coolant.as_deref())?,
        // **The path, the entry, the leads and the literal blocks** — the four things that make an
        // operation one the operator drew rather than one the planner proposed.
        path: path_pieces(cmd, &q.path, s, &job.frame)?,
        entry: entry_word_of(cmd, q.entry.as_deref())?,
        lead_in: lead_doc(cmd, "lead_in", q.lead_in.as_ref())?,
        lead_out: lead_doc(cmd, "lead_out", q.lead_out.as_ref())?,
        overlap: q.overlap.unwrap_or(0.0),
        corner_feed: q.corner_feed.unwrap_or_default(),
        corner_relief: q.corner_relief.unwrap_or_default(),
        transition_feed: q.transition_feed.unwrap_or_default(),
        parallel_mode: q.parallel_mode.clone().filter(|s| !s.is_empty()),
        smart_seam: q.smart_seam.unwrap_or_default(),
        finish_leads: q.finish_leads.unwrap_or_default(),
        power_feed: None,
        thermal_cut: None,
        ramp_angle: q.ramp_angle,
        raster,
        efficient_links: true,
        blocks,
        tabs: q.tabs.as_ref().map(|t| solidcraft_doc::cam::CamTabs {
            count: t.count,
            width: t.width,
            height: t.height,
            start_deg: t.start_deg.unwrap_or(0.0),
        }),
        cut: solidcraft_doc::cam::CamOverrides {
            feed: cut.feed,
            plunge: cut.plunge,
            rpm: cut.rpm,
            stepdown: cut.stepdown,
            stepover: cut.stepover,
            stock_to_leave: cut.stock_to_leave,
        },
        // **Which of those numbers the caller stated**, by name. Everything in `cut` came from the
        // request, so the list is its own field names; a number the request never said is absent
        // from both, which is how it follows the cutter's preset now and how a later
        // `refresh_cut` knows which numbers nobody decided.
        cut_typed: cut.field_names(),
        // Built by the caller, not proposed by a planner: no reason to print and no operator
        // choice to defend, which is exactly what an empty pair means.
        reason: String::new(),
        tool_source: String::new(),
        // The cone's own two numbers: the groove an `engrave` was asked for, and the floor a
        // `vcarve` may not cut below. `None` on every operation that has no cone.
        width: q.width,
        flat_depth: q.flat_depth,
        // The rims a `deburr` breaks, by the ids `cam.edges` reports. Empty is the default: every
        // reachable top rim of the stock this row is planned against.
        edges: q.edges.clone().unwrap_or_default(),
        edge_targets: Vec::new(),
        // **What a rest pass finishes and what it refuses to chase.** The cutter whose reach defines
        // the leftover, where that leftover is read from, and the `ignore_below` threshold. All three
        // are absent on every other operation, and on a rest pass that names none the reference is
        // the row before it and the threshold is zero.
        reference_tool: q.reference_tool,
        rest_source: q.rest_source.clone().unwrap_or_default(),
        ignore_below: q.ignore_below,
        step_up_mm: q.step_up_mm,
        rest_3d: q.rest_3d.unwrap_or_default(),
        residual_tolerance_mm: q.residual_tolerance_mm,
        clip_shelves: false,
    };
    if let Some(f) = &q.face
        // A bare index carries no body: the view's own spelling, read against this job's body.
        && !f.body.is_empty()
        && f.body != job.body
    {
        return Err(bad(
            cmd,
            format!(
                "`{}` is not the body this job machines (`{}`): an operation is planned on a face of the job's own body, in the job's stock frame",
                f.body, job.body
            ),
        ));
    }
    prepare_spec(s, job, spec, q.index, len, cmd)
}

/// **Everything a record needs to become a planned operation**, and the one place that decides it.
///
/// The hand-built request and the engine's own [`add_copy`] both end here, so a copy of a saved
/// operation is planned by exactly the rules an add is: the same setup check, the same column
/// proof, the same face area, the same stock ahead of it in the run order, and the same refusals.
/// A copy cannot quietly become a different cut because the path that plans it is not a second one.
pub(super) fn prepare_spec(
    s: &Session,
    job: &CamJob,
    spec: solidcraft_doc::cam::CamOperation,
    want_index: Option<u64>,
    len: usize,
    cmd: &'static str,
) -> Result<(usize, Operation, OpPlacement, solidcraft_doc::cam::CamOperation)> {
    // Which setup the operation runs in has to be one the job has: a job has one (side A), two
    // when `cam.job.create` was given a flipped placement, or one per index on a rotary job. A
    // setup past the end is not "the outer side of a job that has no outer side".
    setup_index(job, spec.setup, cmd)?;
    // **A boundary handed in as a column of stock is proved against the part here**, before the
    // plan spends a toolpath on it: the word relaxes the on-face test and the flute-depth refusal,
    // and those relaxations are only sound for a mouth with nothing standing in it.
    certify_column(s, job, &spec, cmd)?;
    // The plan is made against the job as it stands, then put where the caller asked for it: an
    // operation's position is the order the program runs them in.
    let elsewhere = if spec.op.trim().eq_ignore_ascii_case("face") && !job.is_rotary() {
        // A facing pass skims the whole footprint of the blank and names no face: there is no area
        // to resolve, and asking for one is refused by name ("it cannot be planned on another
        // face"). On a later setup its skim still comes from the job's own top, which the pass
        // faces either way up the blank it is cut from.
        None
    } else if spec.setup == 0 && !job.is_rotary() {
        // The job's own face, named or not: one area, one path (see [`plan::named_face_area`]).
        super::plan::named_face_area(s, job, spec.face, cmd)?
    } else {
        // A later setup is planned against the part as that setup leaves it: turned over for side
        // B, or turned to its index on the 4th axis. The face that is on top there is read from
        // that body, and naming no face means its top — never setup 0's face, which is now
        // underneath or round the side.
        let body = body_for_setup(s, job, spec.setup, cmd)?;
        Some(operation_area_on(&body, job, spec.face, cmd)?)
    };
    let rotary_top_z = if job.is_rotary() && spec.op.trim().eq_ignore_ascii_case("face") {
        let body = body_for_setup(s, job, spec.setup, cmd)?;
        super::plan::rotary_part_top_z(&body, job)
    } else {
        None
    };
    // The part's own surface, read only for the operations held to it: a contour takes one depth
    // for the whole loop and is judged against the surface under it, a level clear has to leave the
    // ground standing above its floor, and the three surface passes are *planned* on it. Reading it
    // costs a tessellation, so no other operation pays for it.
    let part = if super::plan::reads_the_part(&spec.op, &spec) { part_under(s, job, spec.setup, spec.cell, cmd) } else { None };
    // The stock the operations ahead of this one leave: a hand-built row is measured against the
    // material the program has already taken off, exactly as the next row of a saved setup is.
    let index = match want_index {
        Some(i) => usize::try_from(i).unwrap_or(usize::MAX),
        None => len,
    };
    // R7-P0-01: Build the execution-order prefix strictly preceding the insertion point:
    // all operations on earlier setups (`< spec.setup`), plus same-setup operations before `index`.
    let prior_specs: Vec<solidcraft_doc::cam::CamOperation> = {
        let same_setup_stop_id = if index < job.operations.len() {
            Some(job.operations[index].id.as_str())
        } else {
            None
        };
        let mut out = Vec::new();
        let mut reached_stop = false;
        for &i in &super::job::execution_order(&job.setup.operations) {
            let o = &job.setup.operations[i];
            if o.setup > spec.setup {
                continue;
            }
            if same_setup_stop_id == Some(o.id.as_str()) {
                reached_stop = true;
            }
            if o.setup < spec.setup || !reached_stop {
                out.push(o.clone());
            }
        }
        out
    };
    let prior_slice = prior_specs.as_slice();
    if !spec.member_faces.is_empty() && spec.op == "rest" && !prior_slice.iter().any(|o| crate::cmd::cam_rest::is_level_reference(&spec, o)) {
        return Err(bad(cmd, "a stepped rest must follow its reference pass on the same floor"));
    }
    let stock = if job.is_rotary() {
        // Authoritative execution-order prefix replay (never credits future setups > spec.setup).
        if spec.op == "rest" && spec.member_faces.is_empty() {
            let carried = super::job::replay_rotary_prefix(s, job, prior_slice, spec.setup, false, cmd);
            crate::cmd::cam_rest::swept_prefix(job, spec.setup, &carried, prior_slice)
        } else {
            super::job::replay_rotary_prefix(s, job, prior_slice, spec.setup, true, cmd)
        }
    } else {
        let mut st = if spec.setup == 0 {
            StockModel::blank_of(job, job.setup.index_of(0))
        } else {
            super::job::start_stock(s, job, spec.setup, cmd)?
        };
        for prior in prior_slice.iter().filter(|o| o.setup == spec.setup) {
            if let Some(place) = job.placement.get(&prior.id) {
                let swept = job.operations.iter().find(|o| o.id == prior.id).map_or(&[][..], |o| o.segments.as_slice());
                take_material(&mut st, job, prior, place, None, swept);
            }
        }
        st
    };
    // **The region this row really takes**, from the same reader `cam.plan` measures with: on a
    // level, its face region with the hole mouths filled in (`cleared_elsewhere`), so a row added
    // by hand cuts the mouths its neighbours do.
    let cleared = cleared_elsewhere(s, job, &spec, elsewhere.as_ref(), Some(&stock), cmd)?;
    let (operation, placement) = match plan_operation(job, &spec, elsewhere.as_ref(), cleared.as_ref(), part.as_ref(), Some(&stock), rotary_top_z, cmd) {
        Ok(v) => v,
        // The clipped region is a proposal the planner may decline (a sliver, a passage the cutter
        // cannot enter where the face let it ride in). The feature the row was drawn for is the
        // unclipped reading, so a clip that will not plan is dropped rather than the row.
        Err(first) => {
            let full = cleared_elsewhere(s, job, &spec, elsewhere.as_ref(), None, cmd)?;
            match plan_operation(job, &spec, elsewhere.as_ref(), full.as_ref(), part.as_ref(), Some(&stock), rotary_top_z, cmd) {
                Ok(v) => v,
                Err(_) => return Err(first),
            }
        }
    };
    if index > len {
        return Err(bad(cmd, format!("index {index} is past the last operation: the job has {len}, so a new one goes at {len}")));
    }
    Ok((index, operation, placement, spec))
}

/// **The numbers one operation runs at, resolved from both spellings `cam.toolpath.add` accepts.**
///
/// `feed`, `plunge`, `rpm`, `stepdown`, `stepover` and `stock_to_leave` may be given beside `op`,
/// inside the `cut` object `cam.job` reports for an operation, or — because the job's own number
/// stands in — not at all. The object is what makes an operation the job already holds
/// re-describable: its `cut`, handed back unchanged, is the same six numbers the planner used.
///
/// A number given in both places is one number with two spellings. It is refused unless the two
/// agree, rather than quietly preferring one: a request that states two feeds has no answer to
/// which one the operation runs at, and choosing would make the other a lie in the reply.
fn cut_numbers(cmd: &'static str, q: &CamAddParams) -> Result<solidcraft_doc::cam::CamOverrides> {
    let inside = q.cut.as_ref();
    let one = |field: &str, beside: Option<f64>, in_cut: Option<f64>| -> Result<Option<f64>> {
        match (beside, in_cut) {
            (Some(a), Some(b)) if a != b => Err(bad(
                cmd,
                format!(
                    "`{field}` is {a} and `cut.{field}` is {b}: they are one number with two spellings, so give it \
                     once or make the two agree — an operation runs at one {field}"
                ),
            )),
            (a, b) => Ok(a.or(b)),
        }
    };
    Ok(solidcraft_doc::cam::CamOverrides {
        feed: one("feed", q.feed, inside.and_then(|c| c.feed))?,
        plunge: one("plunge", q.plunge, inside.and_then(|c| c.plunge))?,
        rpm: one("rpm", q.rpm, inside.and_then(|c| c.rpm))?,
        stepdown: one("stepdown", q.stepdown, inside.and_then(|c| c.stepdown))?,
        stepover: one("stepover", q.stepover, inside.and_then(|c| c.stepover))?,
        stock_to_leave: one("stock_to_leave", q.stock_to_leave, inside.and_then(|c| c.stock_to_leave))?,
    })
}

pub(super) fn toolpath_remove(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.toolpath.remove";
    let q: CamRemoveParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let (orig, next_setup, removed_setup, resume_at, has_downstream) = {
        let Some(job) = s.cam.as_ref() else {
            return Err(EngineError::Other("there is no CAM job to remove an operation from".to_string()));
        };
        let position = operation_position(job, q.id.as_deref(), q.index, CMD, "drop")?;
        let removed_id = job.operations[position].id.clone();
        let spec_pos = job
            .setup
            .operations
            .iter()
            .position(|o| o.id == removed_id)
            .ok_or_else(|| bad(CMD, format!("saved specification for `{removed_id}` not found")))?;
        let removed_setup = job.setup.operations.get(spec_pos).map_or(0, |o| o.setup);
        let mut next_setup = job.setup.clone();
        if spec_pos < next_setup.operations.len() {
            next_setup.operations.remove(spec_pos);
        }
        let has_downstream = spec_pos < next_setup.operations.len()
            || next_setup.operations.iter().any(|o| o.setup > removed_setup);
        (job.clone(), next_setup, removed_setup, spec_pos, has_downstream)
    };
    let prev_cam = orig.clone();
    let mut updated = if has_downstream {
        let machine = orig.machine.clone();
        let mut rebuilt = super::job::plan_setup_over(s, &next_setup, Some(&orig), resume_at, Some(machine), CMD)?;
        rebuilt.next_id = orig.next_id;
        rebuilt
    } else {
        let mut trimmed = orig;
        let position = operation_position(&trimmed, q.id.as_deref(), q.index, CMD, "drop")?;
        let removed = trimmed.operations.remove(position);
        trimmed.placement.remove(&removed.id);
        trimmed.setup = next_setup;
        // The former penultimate operation now owns the final retract.
        // Reuse the rebuild's exit policy even on this fast removal path.
        super::job::join_flat_operations(&mut trimmed);
        trimmed
    };
    super::job::invalidate_from_setup(&mut updated, removed_setup);
    s.cam = Some(updated);
    if has_downstream
        && let Err(e) = super::job::settle_rebuilt(s)
    {
        s.cam = Some(prev_cam);
        return Err(e);
    }
    job_changed(s);
    write_setup(s);
    job_value(s)
}

/// The parameters of `cam.toolpath.move`: an operation's place in the run order is part of the
/// job, so moving one is a job edit like adding or dropping it — and it survives a re-render,
/// because the panel reads the order back from the job instead of keeping one of its own.
pub(super) fn toolpath_move(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.toolpath.move";
    let q: CamMoveParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let move_plan = {
        let Some(job) = s.cam.as_ref() else {
            return Err(EngineError::Other("there is no CAM job to move an operation in".to_string()));
        };
        let from = operation_position(job, q.id.as_deref(), q.index, CMD, "move")?;
        let last = job.operations.len().saturating_sub(1);
        let to = match usize::try_from(q.to) {
            Ok(t) if t <= last => t,
            _ => {
                return Err(bad(
                    CMD,
                    format!("to {} is past the last operation: the job has {}, so its positions are 0 to {last}", q.to, job.operations.len()),
                ));
            }
        };
        if from == to {
            None
        } else {
            let moved_id = job.operations[from].id.clone();
            let spec_from = job
                .setup
                .operations
                .iter()
                .position(|o| o.id == moved_id)
                .ok_or_else(|| bad(CMD, format!("saved specification for `{moved_id}` not found")))?;
            let target_id = job.operations[to].id.clone();
            let spec_to = job
                .setup
                .operations
                .iter()
                .position(|o| o.id == target_id)
                .ok_or_else(|| bad(CMD, format!("saved specification for `{target_id}` not found")))?;
            let mut next_setup = job.setup.clone();
            let spec = next_setup.operations.remove(spec_from);
            let ins = spec_to.min(next_setup.operations.len());
            next_setup.operations.insert(ins, spec);
            next_setup.order_pinned = true;
            let earliest = spec_from.min(ins);
            let min_setup = next_setup
                .operations
                .get(earliest..)
                .and_then(|sl| sl.iter().map(|o| o.setup).min())
                .unwrap_or(0);
            Some((job.clone(), next_setup, earliest, min_setup))
        }
    };
    if let Some((orig, next_setup, earliest, min_setup)) = move_plan {
        let prev_cam = orig.clone();
        let machine = orig.machine.clone();
        let mut rebuilt = super::job::plan_setup_over(s, &next_setup, Some(&orig), earliest, Some(machine), CMD)?;
        rebuilt.next_id = orig.next_id;
        super::job::invalidate_from_setup(&mut rebuilt, min_setup);
        s.cam = Some(rebuilt);
        if let Err(e) = super::job::settle_rebuilt(s) {
            s.cam = Some(prev_cam);
            return Err(e);
        }
        job_changed(s);
    }
    write_setup(s);
    job_value(s)
}

/// Which operation a command means, by id or by position, with the refusals both of them share.
pub(super) fn operation_position(job: &CamJob, id: Option<&str>, index: Option<u64>, cmd: &'static str, verb: &str) -> Result<usize> {
    let id = id.map(str::trim).filter(|s| !s.is_empty());
    let index = index.map(|i| usize::try_from(i).unwrap_or(usize::MAX));
    match (id, index) {
        (Some(id), _) => job
            .operations
            .iter()
            .position(|o| o.id == id)
            .ok_or_else(|| bad(cmd, format!("no operation of this job matches `{id}`: run `cam.job` for the list"))),
        (None, Some(i)) if i < job.operations.len() => Ok(i),
        (None, Some(i)) => Err(bad(cmd, format!("the job has {} operation(s), so there is no position {i}", job.operations.len()))),
        (None, None) => Err(bad(cmd, format!("give the operation to {verb}: `id` or `index`"))),
    }
}

/// `cam.tools.set`: the job's rack, replaced whole, with every operation replanned on it.
///
/// The panel edits a rack a row at a time, and a row is not a command: the rack is what the job
/// holds, so a change to it is one edit of the whole list. What makes this different from
/// `cam.job.create` is that the operations stay: they keep the slot each one names, and an
/// operation left in a pocket the new rack does not hold is refused by name (with the pockets the
/// rack does hold), because silently retooling a pocket onto another cutter would change the
/// program's tool changes without saying so.
pub(super) fn tools_set(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.tools.set";
    let q: CamToolsSetParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other(
            "there is no CAM job to give tools to: run `cam.job.create` first, with the face to machine selected".to_string(),
        ));
    };
    if q.tools.is_empty() {
        return Err(bad(CMD, "tools is an empty list: a job cuts with at least one tool"));
    }
    let cut = job.setup.cut.clone();
    // The blank's material is the rack's default too: re-tooling a CPVC job with a library cutter
    // that names no material gives it CPVC's numbers, not the tool's first preset.
    let blank_material = job.setup.stock.material.clone();
    let mut resolved = Vec::with_capacity(q.tools.len());
    for (i, t) in q.tools.iter().enumerate() {
        resolved.push(tool_from_param(i, t, &cut, &blank_material, CMD)?);
    }
    // The rack's own rules come first: two tools in one pocket, a slot the changer does not have,
    // more tools than pockets. A list that is not a rack yet has no "pockets it holds" to name in
    // a stranding refusal, so its own refusal — which names the profile field — is the one the
    // caller gets.
    check_tool_slots(&job.machine, &resolved, CMD)?;
    // Nothing is planned yet: first, every operation this rack would cut with a different cutter
    // than it runs on now. Two shapes, one answer. An operation that names no slot runs on the
    // job's first cutter, so a rack that puts another tool first moves it; an operation that names
    // a slot the rack does not hold has nowhere to run at all. Either would change the program's
    // tool changes — a different radius, flute count and speed — with a reply that said only `ok`.
    // Both are refused here, before anything is planned, naming every stranded operation and the
    // edit that resolves it. The second shape would be caught by `plan_operation` too, but that
    // refusal is about a slot the *job* lacks and does not name the operation that runs on it; an
    // operator with five toolpaths needs to see which ones, not bisect them.
    let old_first = job.setup.tool.number;
    let Some(new_first) = resolved.first().map(|t| t.number) else {
        return Err(bad(CMD, "tools is an empty list: a job cuts with at least one tool"));
    };
    let held: Vec<i64> = resolved.iter().map(|t| t.number).collect();
    let mut on_first: Vec<&str> = Vec::new();
    let mut on_slot: Vec<(&str, i64)> = Vec::new();
    for spec in &job.setup.operations {
        match spec.tool {
            None if new_first != old_first => on_first.push(spec.id.as_str()),
            Some(n) if !held.contains(&n) => on_slot.push((spec.id.as_str(), n)),
            _ => {}
        }
    }
    if !on_first.is_empty() || !on_slot.is_empty() {
        return Err(bad(CMD, stranded(&on_first, &on_slot, old_first, new_first, &held)));
    }
    let mut setup = job.setup.clone();
    setup.tool = resolved.first().cloned().ok_or_else(|| bad(CMD, "tools is an empty list"))?;
    setup.tools = resolved;
    for op in &mut setup.operations {
        op.thermal_cut = None;
    }
    // A different rack is a different program, on every setup it cuts: skips, per-place
    // acceptances, and residual readings from the previous rack are all spent.
    super::job::invalidate_setup_doc(&mut setup, 0);
    // Planned before anything is written: a refused rack leaves the job alone, so a mistyped
    // speed cannot empty the panel's toolpaths on its way to an error message.
    let prev_cam = s.cam.clone();
    let job = plan_setup_over(s, &setup, prev_cam.as_ref(), 0, None, CMD)?;
    s.cam = Some(job);
    if let Err(e) = super::job::settle_rebuilt(s) {
        s.cam = prev_cam;
        job_changed(s);
        return Err(e);
    }
    job_changed(s);
    write_setup(s);
    job_value(s)
}

/// The refusal `cam.tools.set` gives when the new rack would cut an operation with a different
/// cutter than it runs on now: every stranded operation named, why it is stranded, and the one
/// edit that resolves it.
///
/// `on_first` are the operations that name no slot: they run on the job's first cutter, so a rack
/// that puts another tool first moves them. `on_slot` are the operations that name a slot the new
/// rack does not hold. Both are in the order the job keeps its operations, so the sentence reads
/// like `cam.job` does.
fn stranded(on_first: &[&str], on_slot: &[(&str, i64)], old_first: i64, new_first: i64, held: &[i64]) -> String {
    let mut clauses: Vec<String> = Vec::new();
    if !on_first.is_empty() {
        let one = on_first.len() == 1;
        clauses.push(format!(
            "{} name{} no slot, so {} run{} on the job's first cutter, T{old_first}: this rack puts T{new_first} \
             first, which would move {} to another cutter without saying so",
            prose(&on_first.iter().map(|id| format!("`{id}`")).collect::<Vec<_>>()),
            if one { "s" } else { "" },
            if one { "it" } else { "they" },
            if one { "s" } else { "" },
            if one { "it" } else { "them" },
        ));
    }
    if !on_slot.is_empty() {
        let what = prose(&on_slot.iter().map(|(id, n)| format!("`{id}` runs on T{n}")).collect::<Vec<_>>());
        let holds = prose(&held.iter().map(|n| format!("T{n}")).collect::<Vec<_>>());
        clauses.push(format!("{what}, which this rack does not hold: it holds {holds}"));
    }
    // The caller's operations are what the advice is about, so the one-operation form names the
    // operation it means and the many-operation form does not pretend to.
    let total = on_first.len() + on_slot.len();
    let keep = match (on_first.is_empty(), on_slot.first()) {
        (false, None) => format!("T{old_first} first"),
        (true, Some((_, n))) if on_slot.len() == 1 => format!("T{n}"),
        _ => "those cutters".to_string(),
    };
    let (advice, tail) = if total == 1 {
        let id = on_first.first().map(|id| *id).or_else(|| on_slot.first().map(|(id, _)| *id)).unwrap_or("");
        ("move the operation yourself".to_string(), format!("{id}"))
    } else {
        ("move each of them yourself".to_string(), "<operation>".to_string())
    };
    format!("{}. Keep {keep} in the rack, or {advice} with `cam.toolpath.set {{id: \"{tail}\", tool: <slot>}}`.", clauses.join("; "),)
}

/// Items as prose: `a`; `a` and `b`; `a`, `b` and `c`.
fn prose(items: &[String]) -> String {
    match items {
        [] => String::new(),
        [one] => one.clone(),
        [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
    }
}

/// `cam.toolpath.set`: the tool an operation runs with, and the plan replanned on it.
///
/// The operation's own numbers (feed, depth, stepover) stay as they were; only the slot changes,
/// and `plan_operation` decides whether the cutter in it can make the cut at all — a drill given a
/// pocket is refused with "a drill only plunges", not planned into a broken program.
pub(super) fn toolpath_set(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.toolpath.set";
    let q: CamToolpathSetParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other("there is no CAM job to re-tool: run `cam.job.create` first".to_string()));
    };
    // The frame the job is planned in: a sketch piece given here is read into it, the same frame
    // the plan will use, so a path re-given after the fact lands where the first one did.
    let frame = job.frame;
    // **`refresh_cut` with nothing named is the whole set-up's** — the shape a document that has
    // grown under-fed actually needs, because its hundreds of rows are not going to be spelled out
    // one at a time. Every operation is asked for its own cutter's preset (each may run on a
    // different tool, and a tool may name a different material), and the reply lists what moved
    // operation by operation.
    //
    // Nothing else may ride along: a refresh sets no geometry and no slot, so a request that also
    // names a region or a tool has an operation it means and must say which one.
    let whole = q.refresh_cut && q.id.as_deref().map_or(true, |s| s.trim().is_empty()) && q.index.is_none();
    if whole {
        let beside = q.tool.is_some()
            || q.region.is_some()
            || q.clear_region
            || q.hole_diameter.is_some()
            || q.clear_hole_diameter
            || q.bed_holes.is_some()
            || q.clear_bed_holes
            || q.coolant.is_some()
            || q.path.is_some()
            || q.entry.is_some()
            || q.lead_in.is_some()
            || q.clear_lead_in
            || q.lead_out.is_some()
            || q.clear_lead_out
            || q.corner_feed.is_some()
            || q.corner_relief.is_some() || q.transition_feed.is_some() || q.parallel_mode.is_some()
            || q.step_up_mm.is_some() || q.rest_3d.is_some() || q.residual_tolerance_mm.is_some()
            || q.smart_seam.is_some()
            || q.finish_leads.is_some()
            || q.overlap.is_some()
            || q.strategy.is_some()
            || q.ramp_angle.is_some()
            || q.blocks.is_some()
            || q.clear_blocks
            || q.tabs.is_some()
            || q.clear_tabs
            || q.cut.is_some()
            || q.face.is_some();
        if beside {
            return Err(bad(
                CMD,
                "`refresh_cut` with no `id` or `index` re-derives every operation's numbers and sets nothing else — \
                 name the operation (`id`) to change it beside the numbers, or send the refresh on its own",
            ));
        }
        let mut setup = job.setup.clone();
        let mut ops: Vec<Value> = Vec::new();
        let mut untouched: Vec<Value> = Vec::new();
        for position in 0..setup.operations.len() {
            match cut_refresh(&mut setup, &job.tools, position, CMD) {
                Ok(note) => ops.push(note),
                // An operation whose every stated number was typed — or one the rack no longer
                // holds — is reported beside the rest rather than stopping the whole refresh: the
                // rows that *can* follow the preset must be able to, even in a document where a
                // handful were hand-dialled.
                Err(e) => {
                    untouched.push(serde_json::json!({
                        "op": setup.operations[position].id.clone(),
                        "why": e.to_string(),
                    }));
                }
            }
        }
        // R9-P1-03: Refreshing cut numbers changes program parameters across all setups, so prior
        // skips, per-place acceptances, and residual readings are invalidated consistently.
        super::job::invalidate_setup_doc(&mut setup, 0);
        let prev_cam = s.cam.clone();
        let planned = plan_setup_over(s, &setup, prev_cam.as_ref(), 0, None, CMD)?;
        s.cam = Some(planned);
        if let Err(e) = super::job::settle_rebuilt(s) {
            s.cam = prev_cam;
            job_changed(s);
            return Err(e);
        }
        job_changed(s);
        write_setup(s);
        let mut reply = job_value(s)?;
        if let Some(obj) = reply.as_object_mut() {
            obj.insert(
                "cut_refresh".to_string(),
                serde_json::json!({
                    "whole": true,
                    "count": ops.len(),
                    "ops": ops,
                    "untouched": untouched,
                }),
            );
        }
        return Ok(reply);
    }
    let op_position = operation_position(job, q.id.as_deref(), q.index, CMD, "re-tool")?;
    let target_op_id = job.operations[op_position].id.clone();
    let position = job
        .setup
        .operations
        .iter()
        .position(|o| o.id == target_op_id)
        .ok_or_else(|| bad(CMD, format!("saved specification for `{target_op_id}` not found")))?;
    if q.tool.is_none()
        && q.region.is_none()
        && !q.clear_region
        && q.hole_diameter.is_none()
        && !q.clear_hole_diameter
        && q.bed_holes.is_none()
        && !q.clear_bed_holes
        && q.coolant.is_none()
        && q.path.is_none()
        && q.entry.is_none()
        && q.lead_in.is_none()
        && !q.clear_lead_in
        && q.lead_out.is_none()
        && !q.clear_lead_out
        && q.corner_feed.is_none()
        && q.corner_relief.is_none() && q.transition_feed.is_none() && q.parallel_mode.is_none()
            && q.step_up_mm.is_none() && q.rest_3d.is_none() && q.residual_tolerance_mm.is_none()
        && q.smart_seam.is_none()
        && q.finish_leads.is_none()
        && q.overlap.is_none()
        && q.strategy.is_none()
        && q.ramp_angle.is_none()
        && q.blocks.is_none()
        && !q.clear_blocks
        && q.tabs.is_none()
        && !q.clear_tabs
        && q.cut.is_none()
        && q.face.is_none()
        && !q.refresh_cut
    {
        return Err(bad(
            CMD,
            "nothing to set: give `tool` (the ATC slot it runs in), `face` (the horizontal face it is planned on, which \
             needs `region`/`clear_region` with it), `region` (the part of its face it cuts, `{\"kind\": \"silhouette\"}` for the part's own release ring, or `clear_region`), \
             `hole_diameter` (which holes a drill takes, or `clear_hole_diameter`), `bed_holes` (the plate holes it drills, or \
             `clear_bed_holes`), `coolant` (`air`, `vacuum`, `auto_vacuum`, `external` or `off`), `path` (the line a `trace` \
             follows), `entry` (how the cutter gets down), `lead_in`/`lead_out` (how it gets on and off the line, or \
             `clear_lead_in`/`clear_lead_out`), `overlap`, `ramp_angle`, `blocks` (literal lines, or `clear_blocks`), \
             `tabs` (the holding tabs a contour leaves standing, or `clear_tabs`), `cut` (the numbers it runs at), or \
             `refresh_cut` (re-derive the numbers nobody typed from the cutter's material preset)",
        ));
    }
    if q.lead_in.is_some() && q.clear_lead_in {
        return Err(bad(CMD, "`lead_in` and `clear_lead_in` say opposite things: give the lead, or clear the one it has"));
    }
    if q.lead_out.is_some() && q.clear_lead_out {
        return Err(bad(CMD, "`lead_out` and `clear_lead_out` say opposite things: give the lead, or clear the one it has"));
    }
    if q.blocks.is_some() && q.clear_blocks {
        return Err(bad(CMD, "`blocks` and `clear_blocks` say opposite things: give the lines, or clear the ones it has"));
    }
    if q.tabs.is_some() && q.clear_tabs {
        return Err(bad(
            CMD,
            "`tabs` and `clear_tabs` say opposite things: give the holding tabs to leave standing, or clear the ones it has",
        ));
    }
    // **Holding tabs are a profile's.** Only a `contour` cuts one, so the refusal is by name here
    // rather than left to the planner, which would say the same thing after a whole setup had been
    // measured for nothing.
    if let Some(t) = &q.tabs {
        let op_now = job.setup.operations[position].op.trim().to_ascii_lowercase();
        if op_now != "contour" {
            return Err(bad(
                CMD,
                format!(
                    "`{}` is a `{op_now}` operation, and tabs are holding bridges left across a profile: only a `contour` takes them",
                    job.setup.operations[position].id
                ),
            ));
        }
        // A tab the plan cannot use is a number the operator cannot see the effect of: the count is
        // how many there are, and the width and height are millimetres of material it leaves.
        if t.count == 0 {
            return Err(bad(CMD, "`tabs.count` is how many tabs the pass leaves standing, so it is at least 1 — or use `clear_tabs` to leave none"));
        }
        if t.count > cam_core::ops::contour::MAX_TABS as u64 {
            return Err(bad(
                CMD,
                format!(
                    "`tabs.count` ({}) exceeds the maximum supported tab count ({})",
                    t.count,
                    cam_core::ops::contour::MAX_TABS
                ),
            ));
        }
        if !t.width.is_finite() || t.width <= 0.0 {
            return Err(bad(
                CMD,
                format!("`tabs.width` is how much of the profile one tab holds, in mm, so it is positive — not {}", t.width),
            ));
        }
        if !t.height.is_finite() || t.height <= 0.0 {
            return Err(bad(
                CMD,
                format!("`tabs.height` is how far the cutter lifts across a tab, above the floor it cuts, in mm — not {}", t.height),
            ));
        }
    }
    if q.region.is_some() && q.clear_region {
        return Err(bad(CMD, "`region` and `clear_region` say opposite things: give the region to cut, or clear the one it has"));
    }
    if q.hole_diameter.is_some() && q.clear_hole_diameter {
        return Err(bad(CMD, "`hole_diameter` and `clear_hole_diameter` say opposite things: give the size to take, or clear the filter"));
    }
    if q.bed_holes.is_some() && q.clear_bed_holes {
        return Err(bad(CMD, "`bed_holes` and `clear_bed_holes` say opposite things: give the holes to drill, or clear the selection"));
    }
    let mut setup = job.setup.clone();
    // The job's first tool is the one an operation that names no slot runs with, so pointing an
    // operation at it is written as "no slot": the program's tool change is the first tool's
    // either way, and a setup stays readable by a reader that only knows the single-tool form.
    let first = setup.tool.number;
    if q.tool.is_some() || q.face.is_some() || q.region.is_some() || q.clear_region || q.entry.is_some() || q.corner_feed.is_some() {
        setup.operations[position].thermal_cut = None;
    }
    if let Some(tool) = q.tool {
        setup.operations[position].tool = if tool == first { None } else { Some(tool) };
    }
    // **Moving an operation to another face.** The face is the surface everything else about the
    // operation was measured on: the area its region clips, the height its depth is read against.
    // A move is allowed here — it is the repair for a row that ended up on the wrong surface — but
    // only as a move the caller can see, with the region stated again on the new face. Carrying
    // the old region across would be the silent re-targeting `cam.toolpath.add` refuses.
    if let Some(f) = &q.face {
        if !f.body.is_empty() && f.body != job.body {
            return Err(bad(
                CMD,
                format!(
                    "`{}` is not the body this job machines (`{}`): an operation is planned on a face of the job's own body, in the job's stock frame",
                    f.body, job.body
                ),
            ));
        }
        let old = &setup.operations[position];
        let old_face = old.face.or(if old.setup == 0 { Some(job.face as u64) } else { None });
        if old_face != Some(f.index) && q.region.is_none() && !q.clear_region {
            return Err(bad(
                CMD,
                format!(
                    "`face` moves `{}` from face {} to face {}, and the request names no region: the loops it cuts are \
                     numbered on the face it cut before, so carrying them across would re-target the cut without saying \
                     so. Give the region on the new face (`region`), cut its whole face (`clear_region: true`), or leave \
                     the operation where it is",
                    old.id,
                    old_face.map_or_else(|| "its own".to_string(), |n| n.to_string()),
                    f.index
                ),
            ));
        }
        setup.operations[position].face = Some(f.index);
    }
    if q.face.is_some() || q.clear_region || q.region.is_some() {
        setup.operations[position].member_faces.clear();
    }
    if q.clear_region {
        setup.operations[position].region = None;
    }
    if let Some(r) = &q.region {
        setup.operations[position].region = region_field(CMD, r)?;
        // The same proof an add is held to: a column swallowed here would otherwise be the one way
        // to excuse a wall from the flute-depth refusal. Only a region this request states is
        // judged — a stored row's own column was proved when the plan made it, and a model edited
        // since then must not make the operation impossible to re-tool.
        certify_column(s, job, &setup.operations[position], CMD)?;
    }
    if q.clear_hole_diameter {
        setup.operations[position].hole_diameter = None;
    }
    if let Some(d) = q.hole_diameter {
        setup.operations[position].hole_diameter = Some(d);
    }
    if q.clear_bed_holes {
        setup.operations[position].bed_holes.clear();
    }
    if let Some(holes) = &q.bed_holes {
        setup.operations[position].bed_holes =
            holes.iter().map(|h| solidcraft_doc::cam::CamBedHole { id: h.id.trim().to_string(), depth: h.depth }).collect();
    }
    // Air, vacuum or the external port for this operation alone. `off` clears the field, so the
    // setup keeps no key and the operation goes back to posting exactly what it posted before.
    if let Some(word) = q.coolant.as_deref() {
        setup.operations[position].coolant = coolant_word(CMD, Some(word))?;
    }
    // **The line itself, and how the cutter gets on and off it.** A `path` replaces the pieces a
    // trace follows; the entry, the leads, the overlap and the ramp angle replace the words it had.
    if let Some(path) = &q.path {
        setup.operations[position].path = path_pieces(CMD, path, s, &frame)?;
    }
    if let Some(strategy) = q.strategy.as_deref() {
        let row = &mut setup.operations[position];
        row.raster = pocket_strategy(CMD, &mut row.op, Some(strategy))?;
        if row.op == "adaptive" {
            row.corner_feed = true;
        }
    }
    if let Some(word) = q.entry.as_deref() {
        setup.operations[position].entry = entry_word_of(CMD, Some(word))?;
    }
    if q.clear_lead_in {
        setup.operations[position].lead_in = None;
    }
    if let Some(lead) = &q.lead_in {
        setup.operations[position].lead_in = lead_doc(CMD, "lead_in", Some(lead))?;
    }
    if q.clear_lead_out {
        setup.operations[position].lead_out = None;
    }
    if let Some(lead) = &q.lead_out {
        setup.operations[position].lead_out = lead_doc(CMD, "lead_out", Some(lead))?;
    }
    if let Some(v) = q.corner_feed {
        setup.operations[position].corner_feed = v;
    }
    if let Some(v) = q.transition_feed {
        setup.operations[position].transition_feed = v;
    }
    if let Some(v) = q.step_up_mm {
        setup.operations[position].step_up_mm = Some(v);
    }
    if let Some(v) = q.rest_3d {
        setup.operations[position].rest_3d = v;
    }
    if let Some(v) = q.residual_tolerance_mm {
        setup.operations[position].residual_tolerance_mm = Some(v);
    }
    if let Some(v) = &q.parallel_mode {
        setup.operations[position].parallel_mode = (!v.is_empty()).then(|| v.clone());
    }
    if let Some(v) = q.corner_relief {
        setup.operations[position].corner_relief = v;
    }
    if let Some(v) = q.smart_seam {
        setup.operations[position].smart_seam = v;
    }
    if let Some(v) = q.finish_leads {
        setup.operations[position].finish_leads = v;
    }
    if let Some(v) = q.overlap {
        setup.operations[position].overlap = v;
    }
    if let Some(v) = q.ramp_angle {
        setup.operations[position].ramp_angle = Some(v);
    }
    if q.clear_blocks {
        setup.operations[position].blocks.clear();
    }
    if let Some(blocks) = &q.blocks {
        let id = setup.operations[position].id.clone();
        setup.operations[position].blocks = blocks_doc(CMD, &id, blocks)?;
    }
    // **The hold the pass leaves.** Tabs are the operation's own record, so the plan and the
    // program that follow are made from them — `cam_core::ops::contour` places one bridge at the
    // same place at every depth, and across a rough and a finish over the same wall (measured round
    // the part's own boundary, not round each pass's offset path).
    if q.clear_tabs {
        setup.operations[position].tabs = None;
    }
    if let Some(t) = &q.tabs {
        setup.operations[position].tabs = Some(solidcraft_doc::cam::CamTabs {
            count: t.count,
            width: t.width,
            height: t.height,
            start_deg: t.start_deg.unwrap_or(0.0),
        });
    }
    // **The numbers the pass runs at, replaced where the caller states them.** A number given here
    // is a decision, so it joins `cut_typed` and a later `refresh_cut` leaves it alone; a number the
    // object does not mention keeps the operation's own.
    if let Some(c) = &q.cut {
        let op_ref = &mut setup.operations[position];
        op_ref.thermal_cut = None;
        for (name, value) in [
            ("feed", c.feed),
            ("plunge", c.plunge),
            ("rpm", c.rpm),
            ("stepdown", c.stepdown),
            ("stepover", c.stepover),
            ("stock_to_leave", c.stock_to_leave),
        ] {
            let Some(v) = value else { continue };
            match name {
                "feed" => {
                    op_ref.power_feed = None;
                    op_ref.cut.feed = Some(v);
                }
                "plunge" => op_ref.cut.plunge = Some(v),
                "rpm" => op_ref.cut.rpm = Some(v),
                "stepdown" => op_ref.cut.stepdown = Some(v),
                "stepover" => op_ref.cut.stepover = Some(v),
                _ => op_ref.cut.stock_to_leave = Some(v),
            }
            if !op_ref.cut_typed.iter().any(|t| t == name) {
                op_ref.cut_typed.push(name.to_string());
            }
        }
    }
    // **A refresh of the numbers nobody decided.** An operation stores the numbers it was added
    // with; a number the request stated is the operator's and stands, and a number it did not state
    // is a snapshot of the job's numbers at that moment — which is exactly the number that stays
    // under-fed for ever when the job later learns its blank is PVC. Letting the unstated ones go
    // hands the operation back to its cutter's material preset, and the reply says what moved so
    // the change is auditable rather than silent.
    let mut refreshed: Option<Value> = None;
    if q.refresh_cut {
        refreshed = Some(cut_refresh(&mut setup, &job.tools, position, CMD)?);
    }
    // Re-tooling or re-aiming an operation is a different program: a feature the plan named as
    // uncut may now be covered, and one it covered may not be any more. Only this operation's own
    // setup is affected — the other side's program is untouched.
    let aim_setup = setup.operations[position].setup;
    super::job::invalidate_setup_doc(&mut setup, aim_setup);
    // **Only the edited operation and the ones after it are planned again.** This command changes one
    // slot — or one region, one lead, one coolant word — of one operation, so every row before it in
    // the run order meets exactly the material it met the first time, and its motion is already
    // right. Those rows are kept and their own cuts are subtracted into the stock model, which is
    // what the edited row measures against; the rows after it are planned against the new stock, and
    // any later setup's rows come after it too (they start on the stock this one leaves), so the
    // ticket is positional and exact. On the operator's job this is the difference between a
    // twelve-minute walk of ninety-three operations for one cutter and a walk that starts at the
    // operation he touched — his report, "changing one operation's bit took over 10 minutes because
    // it re-planned everything" (see [`plan_setup_over`]).
    let prev_cam = s.cam.clone();
    let planned = plan_setup_over(s, &setup, prev_cam.as_ref(), position, None, CMD)?;
    s.cam = Some(planned);
    if let Err(e) = super::job::settle_rebuilt(s) {
        s.cam = prev_cam;
        job_changed(s);
        return Err(e);
    }
    job_changed(s);
    write_setup(s);
    let mut reply = job_value(s)?;
    if let Some(note) = refreshed
        && let Some(obj) = reply.as_object_mut()
    {
        obj.insert("cut_refresh".to_string(), note);
    }
    Ok(reply)
}

/// **Let go of one operation's numbers that nobody decided, and say what moved.**
///
/// A number an operation states was either typed by the operator (`CamOperation::cut_typed`) or
/// captured from the job when the operation was added — and the captured one is the number that
/// keeps a PVC row at aluminium's rate for ever, because nothing in the document records that it
/// was never a decision. This drops every stated number that was *not* typed, so the operation
/// falls back to its cutter's own settings (which `resolve_tool` reads from the material preset at
/// the speed the job runs), and reports each number that moved, from → to.
///
/// Errors, in words the caller can act on:
///
/// * every stated number was typed — there is nothing a refresh may re-derive, and quietly
///   re-imposing the preset on a hand-dialled operation would undo the operator's own edit;
/// * the operation runs on a slot the rack no longer holds, so there is no cutter preset to read.
///
/// `position` indexes `setup.operations`, and `tools` is the planned job's rack: the settings this
/// returns are the ones the next plan will use, not a second derivation of them.
fn cut_refresh(setup: &mut solidcraft_doc::cam::CamSetup, tools: &[JobTool], position: usize, cmd: &'static str) -> Result<Value> {
    let op = &setup.operations[position];
    let slot = op.tool.unwrap_or(setup.tool.number);
    let tool = tools.iter().find(|t| t.number == slot).ok_or_else(|| {
        bad(
            cmd,
            format!(
                "`{}` runs on T{slot} and this job's rack does not hold that slot: the preset it would be refreshed from is the cutter's own",
                op.id
            ),
        )
    })?;
    // A linked outline's radial allowance defines the wall for the next
    // cutter path. It is geometry, independent of the rack's cutting rates.
    let paired_outline = op.op == "contour" && (op.after.is_some() || setup.operations.iter().any(|next| {
        next.op == "contour" && next.setup == op.setup && next.after.as_deref() == Some(op.id.as_str())
    }));
    let typed = op.cut_typed.clone();
    let stated: Vec<String> = op.cut.field_names();
    if !stated.is_empty() && stated.iter().all(|f| typed.contains(f)) {
        return Err(bad(
            cmd,
            format!(
                "every number `{}` states was given when it was added ({}), so a refresh has nothing to \
                 re-derive: a typed number is a decision. Change them with the operation's `cut` object, or \
                 clear one and this command will follow the cutter's material preset for it",
                op.id,
                stated.join(", ")
            ),
        ));
    }
    let before = op_settings(tool, op, cmd)?;
    let before_rpm = before.rpm.unwrap_or(tool.tool.rpm);
    setup.operations[position].thermal_cut = None;
    let mut released: Vec<String> = Vec::new();
    {
        let cut = &mut setup.operations[position].cut;
        for field in cut.field_names() {
            if paired_outline && field == "stock_to_leave" {
                continue;
            }
            if !typed.iter().any(|t| t == &field) && cut.release(&field) {
                released.push(field);
            }
        }
    }
    if released.iter().any(|name| name == "feed") {
        setup.operations[position].power_feed = None;
    }
    // **The job's own numbers are not refreshed here.** `setup.cut` is a `CamCut` — four concrete
    // numbers, not overridable slots — and it is no longer the number a silent operation plans at:
    // `resolve_tool` re-reads the material preset for every field the job's caller never typed
    // (`CamSetup::cut_typed`), so a job that learned it is PVC already plans at the preset and the
    // stale `setup.cut` reaches nothing. Re-deriving it here would move the numbers of every other
    // operation in the set-up to fix one.
    let after = op_settings(tool, &setup.operations[position], cmd)?;
    let after_rpm = after.rpm.unwrap_or(tool.tool.rpm);
    let mut moved: Vec<Value> = Vec::new();
    for (field, from, to) in [
        ("rpm", before_rpm, after_rpm),
        ("feed", before.feed, after.feed),
        ("plunge", before.plunge, after.plunge),
        ("stepdown", before.stepdown, after.stepdown),
        ("stepover", before.stepover, after.stepover),
    ] {
        if (from - to).abs() > 1e-9 {
            moved.push(serde_json::json!({ "field": field, "from": from, "to": to }));
        }
    }
    let kept: Vec<String> = typed.iter().filter(|f| stated.contains(f)).cloned().collect();
    Ok(serde_json::json!({
        "op": setup.operations[position].id.clone(),
        "tool": slot,
        // The numbers the operation stopped stating: the ones nobody typed, which now follow the
        // preset, and the ones it kept, which are the operator's.
        "released": released,
        "kept": kept,
        "moved": moved,
    }))
}

fn pocket_strategy(cmd: &'static str, op: &mut String, strategy: Option<&str>) -> Result<bool> {
    let Some(word) = strategy else { return Ok(false) };
    if !matches!(op.as_str(), "pocket" | "adaptive") {
        return Err(bad(cmd, "strategy requires a pocket or adaptive operation"));
    }
    match word {
        "adaptive" => *op = "adaptive".into(),
        "offset" | "raster" => *op = "pocket".into(),
        "auto" => {}
        _ => return Err(bad(cmd, "strategy must be auto, offset, raster or adaptive")),
    }
    Ok(word == "raster")
}
