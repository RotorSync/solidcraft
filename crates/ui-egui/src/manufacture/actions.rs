//! `manufacture` — actions.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// What a click asked for, applied after the panel has been drawn (a command needs the whole
/// app, which the drawing borrows).
pub(super) enum Action {
    Create,
    /// Create the job again **after** the operator has been told what it costs (`CreateNow`), or
    /// leave it alone (`KeepJob`). `Action::Create` on a job that holds toolpaths puts the question
    /// up instead of answering it: an operator who has cut a contour should never lose it to a
    /// stock edit, and the panel is where they find out — the engine's `cam.job.create` cannot ask.
    CreateNow,
    KeepJob,
    /// Set the job's own numbers in place (`cam.job.set`): the blank, the part's place in it, where
    /// it is clamped, a clearance height. Built where the field was committed, so only the field
    /// the operator finished with is sent.
    SetJob(Value),
    Add,
    Remove(usize),
    /// Move an operation up (`-1`) or down (`+1`) the run order.
    Move(usize, i32),
    /// Group the job's operations one block per cutter (`cam.order`). `apply` writes the order;
    /// without it the pass only reports what it would do. `force` overrides an order the operator
    /// set by hand with the arrows above.
    Order {
        apply: bool,
        force: bool,
    },
    /// Post the job as the POST card holds it. `true` is **Post anyway**: the same export with
    /// `force: true`, asked for only from the findings panel a refusal puts on the card.
    Export(bool),
    /// **Accept one leftover place**, with the reason typed on the card: `cam.verify.accept` records
    /// it in the job, so the post stops refusing that place and carries the decision — and the
    /// reason — in its header and on the sheet. One place per press; a category-wide switch is
    /// exactly what this control is not.
    /// Accept one leftover place (`cam.verify.accept`). `at_tol` is the box the place has to be
    /// named in: the panel clicks the check's own coordinates, so it hands the command the record's
    /// own radius and a place that has a neighbour closer than the sheet's half millimetre is still
    /// one decision — two cells of one narrow channel are accepted by two clicks, never one.
    Accept { at: [f64; 2], reason: String, at_tol: Option<f64> },
    /// Compute this page's toolpath (`cam.path`), from the POST card: the path the card draws and
    /// the simulator plays, when this window has not computed it yet. Not a gate — the post plans
    /// from the job's own operations — so this is the "see it here first" press.
    ComputePath,
    /// Show one of the workspace's panels, the way its tab does.
    Show(Panel),
    /// One of the whole-view layers turned on or off (`cam.view {toolpaths: false}`).
    Layer(Layer, bool),
    /// One operation's toolpath shown or hidden (`cam.view {ops: {"pocket-1": false}}`).
    Op(String, bool),
    /// Post the rack as the form holds it (`cam.tools.set`), keeping the operations.
    Rack,
    /// Add a pocket in the next free slot, then post the rack.
    AddTool,
    /// Drop the row at this place in the list, then post the rack. An operation left in its pocket
    /// is refused by name.
    RemoveTool(usize),
    /// Show one family of the library in the open picker.
    LibFamily(String),
    /// Take a library tool (or a material preset of the tool already picked) for a pocket, then
    /// post the rack.
    PickTool {
        slot: i64,
        id: Option<String>,
        material: Option<String>,
    },
    /// Plan one operation again on another pocket (`cam.toolpath.set`).
    Retool(String, i64),
    /// Ask the planner for the operations this part needs (`cam.plan`): the proposal, with a tool
    /// and a reason on every operation, and nothing cut.
    Plan,
    /// Re-tool one proposed operation on another pocket (`cam.plan.set`), leaving the rest of the
    /// proposal alone. The choice is the operator's, and a replan keeps it.
    PlanTool(String, i64),
    /// Take one proposed operation into the job (`cam.plan.accept {ids}`), or — with `None` — every
    /// operation the proposal still has on the table.
    PlanTake(Option<String>),
    /// **Stop the plan computing beside the window.** Sets the planner's own stop flag: it answers
    /// with an error, nothing of it is applied, and the card goes back to its button.
    PlanStop,
    /// Put one operation back on its face's whole area (`cam.toolpath.set {clear_region: true}`).
    ClearRegion(String),
    /// One operation's own choices (`cam.toolpath.set`): how it enters the material, the leads it
    /// runs on and off the line, and the literal blocks spliced into its program. The parameters
    /// are the engine's own, built by the card's editor.
    Set(String, Value),
    /// **Check the edges** (`cam.verify`): the check the post runs in front of the file, asked for
    /// by hand from a deburr's card. What comes back is the bevel it measured on the simulated
    /// stock and every rim it found still square — a measurement an operator cannot read off the
    /// picture, and the finding that says the pass did not finish its rim.
    CheckEdges(String),
    /// What keeps one operation cool (`cam.toolpath.set {id, coolant}`): `air`, `vacuum`,
    /// `auto_vacuum`, `external` or `off`. It applies to that operation only and brackets it.
    Coolant(String, String),
    /// Write the operator's setup sheet (`cam.setup.sheet`).
    Sheet,
    /// Show one setup of a two-sided job: `0` is side A, `1` the blank turned over. The plan, the
    /// next operation and the post all follow it.
    Setup(u8),
    /// Set the job's zero (`cam.job.origin`), with the command's own parameters: a corner, a
    /// face, a hole (of the part or of the machine's plate), an edge, a feature, or the selection.
    Origin(Value),
}

/// The layers `cam.view` turns on and off, in the order the panel lists them.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Layer {
    Toolpaths,
    Stock,
    Table,
    /// The 4th axis's chuck on a rotary job: the body and the jaws holding the blank.
    Rotary,
    Tool,
    Labels,
    /// The face's region: the loops an operation can be narrowed to, and the one it targets.
    Region,
    /// The clearance sweep's boxes — the padded envelopes `cam.verify` walks round the nose.
    /// Off unless asked for: a diagnostic, not the machine.
    Envelope,
}

impl Layer {
    /// The key `cam.view` takes for it — also the widget's handle name, `sim:<key>`.
    pub(super) fn key(self) -> &'static str {
        match self {
            Layer::Toolpaths => "toolpaths",
            Layer::Stock => "stock",
            Layer::Table => "table",
            Layer::Rotary => "rotary",
            Layer::Tool => "tool",
            Layer::Labels => "labels",
            Layer::Region => "region",
            Layer::Envelope => "envelope",
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Layer::Toolpaths => "ui.manufacture_show_toolpaths",
            Layer::Stock => "ui.manufacture_show_stock",
            Layer::Table => "ui.manufacture_show_table",
            Layer::Rotary => "ui.manufacture_show_rotary",
            Layer::Tool => "ui.manufacture_show_tool",
            Layer::Labels => "ui.manufacture_show_labels",
            Layer::Region => "ui.manufacture_show_region",
            Layer::Envelope => "ui.manufacture_show_envelope",
        }
    }
}

/// How wide the controls are, clamped so a narrow window still shows the stock.
pub(super) const SIDE_WIDTH: f32 = 360.0;

pub(super) fn apply(app: &mut SolveApp, actions: Vec<Action>) {
    for action in actions {
        match action {
            Action::Create => {
                // **A job with toolpaths in it is not replaced by a click.** `cam.job.create` plans a
                // new job from scratch, and the one it replaces loses every operation, the work
                // origin and the rack's own lengths. That is the right thing for "start a new job",
                // and the wrong thing to do silently at a button beside the blank fields — so the
                // operator is told what it costs and chooses.
                let ops = app.manufacture.job.as_ref().and_then(|j| j["operations"].as_array()).map_or(0, Vec::len);
                if ops > 0 {
                    app.manufacture.confirm_create = Some(ops);
                    app.manufacture.error = None;
                    continue;
                }
                create_job(app);
            }
            Action::CreateNow => {
                app.manufacture.confirm_create = None;
                create_job(app);
            }
            Action::KeepJob => {
                app.manufacture.confirm_create = None;
                app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_create_kept").to_string());
            }
            Action::SetJob(p) => match app.run("cam.job.set", p) {
                Ok(v) => {
                    adopt_job(app, &v);
                    app.manufacture.error = None;
                    app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_job_set").to_string());
                }
                // A refused blank (one the part does not fit) is the field's own answer, and the
                // number that was refused is still in the box it was typed into: `adopt_job` is not
                // reached, so nothing overwrites it.
                Err(e) => app.manufacture.error = Some(e),
            },
            Action::Rack => post_rack(app),
            Action::AddTool => {
                let had = app.manufacture.setup_form.tools.len();
                add_pocket(app);
                app.manufacture.picker = None;
                post_rack(app);
                // A rack the machine cannot hold (no free pocket, too many rows) does not gain a
                // row: the refusal is in the error line, not an empty pocket in the table.
                if app.manufacture.error.is_some() {
                    app.manufacture.setup_form.tools.truncate(had);
                }
            }
            Action::RemoveTool(at) => {
                // A refused removal puts the pocket back where it was: the job still holds it, and
                // a row that silently disappears while the rack did not change is how an operator
                // ends up editing a card that is not there. Removed by its **place in the list**,
                // not by a slot number the row only claims: a row whose slot reads `ten` has no
                // number to be matched by, and its neighbors do.
                let rows = &mut app.manufacture.setup_form.tools;
                let gone = (at < rows.len()).then(|| rows.remove(at));
                post_rack(app);
                if app.manufacture.error.is_some()
                    && let Some(row) = gone
                {
                    let rows = &mut app.manufacture.setup_form.tools;
                    rows.insert(at.min(rows.len()), row);
                }
            }
            Action::LibFamily(family) => {
                if let Some(library) = app.manufacture.library.as_mut() {
                    library.family = family;
                }
            }
            Action::PickTool { slot, id, material } => {
                let before = app
                    .manufacture
                    .setup_form
                    .tools
                    .iter()
                    .position(|row| row.number() == Some(slot))
                    .map(|i| (i, app.manufacture.setup_form.tools[i].clone()));
                if let Some(row) = app.manufacture.setup_form.tools.iter_mut().find(|row| row.number() == Some(slot)) {
                    if let Some(id) = id {
                        // A new cutter: its numbers are the library's, so the row's overrides go and
                        // the preset that comes back fills them in.
                        row.library = id;
                        row.mounted_slot = None;
                        row.name.clear();
                        row.kind.clear();
                        clear_numbers(row);
                    }
                    if let Some(material) = material {
                        row.material = material;
                        clear_numbers(row);
                    }
                    // The row is now the operator's: its fields, not the job's old numbers, are what
                    // the rack must post.
                    row.edited = true;
                }
                // Choosing a tool ends the choice: the picker closes on its own, so the row is
                // what the operator sees next, not a list of 25 tools still hanging under it.
                app.manufacture.picker = None;
                post_rack(app);
                // Same rule as a refused removal: a cutter the engine would not take stays the one
                // the job holds, so no row is left wearing a tool that is not in the rack — and the
                // picker stays open, because a list that closes over a pocket that did not change
                // is a click that looks as if it did nothing at all (#t_14232f02).
                if app.manufacture.error.is_some() {
                    if let Some((i, row)) = before {
                        if let Some(cell) = app.manufacture.setup_form.tools.get_mut(i) {
                            *cell = row;
                        }
                    }
                    app.manufacture.picker = Some(slot);
                }
            }
            Action::Retool(id, slot) => match app.run("cam.toolpath.set", json!({ "id": id, "tool": slot })) {
                Ok(v) => {
                    adopt_job(app, &v);
                    app.manufacture.error = None;
                    app.manufacture.status = Some(format!("{} T{slot}", solidcraft_ui_text::tr("ui.manufacture_retooled")));
                }
                Err(e) => app.manufacture.error = Some(e),
            },
            Action::ClearRegion(id) => match app.run("cam.toolpath.set", json!({ "id": id, "clear_region": true })) {
                Ok(v) => {
                    adopt_job(app, &v);
                    app.manufacture.error = None;
                    app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_region_face").to_string());
                }
                Err(e) => app.manufacture.error = Some(e),
            },
            Action::Coolant(id, word) => match app.run("cam.toolpath.set", json!({ "id": id, "coolant": word })) {
                Ok(v) => {
                    adopt_job(app, &v);
                    app.manufacture.error = None;
                    app.manufacture.status = Some(format!("{} {word}", solidcraft_ui_text::tr("ui.manufacture_coolant_set")));
                }
                Err(e) => app.manufacture.error = Some(e),
            },
            Action::Set(id, params) => {
                let mut params = params;
                params["id"] = json!(id);
                match app.run("cam.toolpath.set", params) {
                    Ok(v) => {
                        adopt_job(app, &v);
                        app.manufacture.error = None;
                        app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_op_applied").to_string());
                        // The card shows the job again: what was written is read back from
                        // `cam.job`, not left as the strings it was typed in.
                        app.manufacture.edit_op = None;
                    }
                    // A refusal names the field, and often the line: the editor stays open on it so
                    // the number can be corrected without losing the rest of what was typed.
                    Err(e) => app.manufacture.error = Some(e),
                }
            }
            Action::CheckEdges(id) => {
                // The cell the picture is drawn at, so the check measures the field the operator is
                // looking at rather than one of its own; the command's default when the panel has
                // no field yet (a job that has never been simulated). `cam.verify` takes the grid,
                // the stock's box and a list limit and nothing else — the setup is the job's own,
                // and a `setup` here is refused by name (`unknown field`).
                let mut params = json!({});
                let [cw, ch] = app.manufacture.sim.grid.cell_size();
                let cell = cw.max(ch);
                if cell > 0.0 {
                    params["cell_mm"] = json!(cell);
                }
                match app.run("cam.verify", params) {
                    Ok(v) => {
                        let mut found = EdgeCheck { op: id.clone(), ..EdgeCheck::default() };
                        // What it measured: the check's own line per deburr, which names the bevel
                        // on every rim it followed. A job with no deburr says nothing here.
                        for line in v["limits"].as_array().into_iter().flatten().filter_map(Value::as_str) {
                            if line.contains("was measured on the simulated stock") {
                                found.said.push(line.to_string());
                            }
                        }
                        // Every rim left square, for **this** operation: the engine attributes a
                        // finding to the operation that made the move, so one card does not show
                        // another deburr's rims.
                        for finding in v["findings"].as_array().into_iter().flatten() {
                            if finding["kind"] != "edge_left" || finding["op"] != json!(id) {
                                continue;
                            }
                            let why = finding["why"].as_str().unwrap_or_default().to_string();
                            let rim = why.split('`').nth(1).unwrap_or_default().to_string();
                            found.left.push((rim, why));
                        }
                        app.manufacture.edges_check = Some(found);
                        app.manufacture.error = None;
                        app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_deburr_checked").to_string());
                    }
                    Err(e) => {
                        app.manufacture.edges_check = None;
                        app.manufacture.error = Some(e);
                    }
                }
            }
            Action::Sheet => write_sheet(app),
            Action::Setup(index) => {
                // Switching pages drops the proposal: it was made for the setup it names, and a
                // side-A row under a side-B heading is the page lying about the program.
                if app.manufacture.setup != index {
                    app.manufacture.setup = index;
                    app.manufacture.plan = None;
                    app.manufacture.plan_error = None;
                    // The flip is read for the setup on screen; clearing the key makes the next
                    // frame ask `cam.flip.plan` for this one.
                    app.manufacture.flip_of.clear();
                    let letter = char::from(b'a' + index.min(25)).to_ascii_uppercase();
                    app.manufacture.status = Some(format!("{} {letter}", solidcraft_ui_text::tr("ui.manufacture_setup_showing")));
                    // **The page's motion and its stock are this setup's.** Side B's program runs
                    // in side B's frame and cuts side A's block turned over; leaving side A's path
                    // (or its blank) on the page would draw a program that is not the one on screen.
                    super::refresh_path(app);
                }
            }
            Action::Origin(p) => match app.run("cam.job.origin", p) {
                Ok(v) => {
                    adopt_job(app, &v);
                    app.manufacture.error = None;
                    let label = v["job"]["origin"]["label"].as_str().unwrap_or_default().to_string();
                    app.manufacture.status = Some(format!("{} {label}", solidcraft_ui_text::tr("ui.manufacture_origin_set")));
                }
                Err(e) => app.manufacture.error = Some(e),
            },
            Action::Plan => {
                // The plan is for the setup on screen: side B's rows belong to the second program,
                // and the engine stamps them with it.
                let p = if app.manufacture.setup == 0 { json!({}) } else { json!({ "setup": app.manufacture.setup }) };
                // **Beside the window.** Ten to fifteen minutes on the operator's job, and the window
                // said "not responding" for the whole of it: the planner runs on a worker, the card
                // draws its stage, and Stop abandons it without applying anything. The synchronous
                // path below stays for the hosts with no worker (the browser).
                if super::start_plan(app, "cam.plan", p.clone()) {
                    app.manufacture.plan_error = None;
                    app.manufacture.error = None;
                    continue;
                }
                match app.run("cam.plan", p) {
                    Ok(v) => {
                        app.manufacture.plan_error = None;
                        let report = plan_report(&v);
                        app.manufacture.plan = Some(v.clone());
                        app.manufacture.error = None;
                        // The line that answers "did it do everything?": the count of features, not the
                        // count of operations the planner happened to split them into.
                        app.manufacture.status = Some(report.coverage.clone());
                    }
                    Err(e) => {
                        app.manufacture.plan = None;
                        // Kept in the card, where the button that failed is, and not only in the
                        // status line the next action overwrites.
                        app.manufacture.plan_error = Some(e);
                        app.manufacture.error = None;
                        app.manufacture.status = None;
                    }
                }
            }
            Action::PlanTool(id, slot) => {
                // **One row re-tooled, beside the window.** It is the operation the operator waits on
                // while he changes his mind, and on the operator's job the re-measuring of one row
                // took minutes because the part was read again for it.
                let p = json!({ "id": id, "tool": slot });
                if super::start_plan(app, "cam.plan.set", p.clone()) {
                    app.manufacture.error = None;
                    continue;
                }
                match app.run("cam.plan.set", p) {
                    Ok(v) => {
                        app.manufacture.plan = Some(v);
                        app.manufacture.error = None;
                        app.manufacture.status = Some(format!("{} T{slot}", solidcraft_ui_text::tr("ui.manufacture_plan_retooled")));
                    }
                    Err(e) => app.manufacture.error = Some(e),
                }
            }
            Action::PlanStop => super::stop_plan(app),
            Action::PlanTake(id) => {
                let p = match &id {
                    Some(id) => json!({ "ids": [id] }),
                    None => json!({}),
                };
                // **Accepting plans the rows it takes in**, and on the operator's job that was minutes
                // of engine work behind one click on side B. Beside the window, the same command; the
                // answer is adopted whole, so the operations that join the job are the ones the plan
                // and its check described.
                if super::start_plan(app, "cam.plan.accept", p.clone()) {
                    app.manufacture.error = None;
                    continue;
                }
                match app.run("cam.plan.accept", p) {
                    Ok(v) => {
                        adopt_job(app, &v);
                        app.manufacture.error = None;
                        // What is still on the table is read back as a proposal again, so the row
                        // just taken says "in the job" and the rest stay takeable.
                        let left = v["remaining"].as_array().map(Vec::len).unwrap_or(0);
                        let again = if app.manufacture.setup == 0 { json!({}) } else { json!({ "setup": app.manufacture.setup }) };
                        app.manufacture.plan = if left > 0 { app.run("cam.plan", again).ok() } else { None };
                        app.manufacture.status = Some(format!(
                            "{} {}",
                            solidcraft_ui_text::tr("ui.manufacture_plan_taken"),
                            v["accepted"].as_array().map(|a| a.len()).unwrap_or(0)
                        ));
                    }
                    Err(e) => app.manufacture.error = Some(e),
                }
            }
            Action::Add => {
                let cone = app.manufacture.op.cuts_cone();
                let bed_drill = app.manufacture.op == Op::Drill && !app.manufacture.bed_holes.is_empty();
                let depth: Option<f64> = app.manufacture.depth.trim().parse().ok();
                let mut p = json!({ "op": app.manufacture.op.id() });
                // A hand-built operation joins the setup on screen: on side B it belongs to the
                // second program, and the engine plans it against the part as the flip leaves it.
                if app.manufacture.setup != 0 {
                    p["setup"] = json!(app.manufacture.setup);
                }
                // **A cone's depth is derived, not commanded.** An engrave's follows from the groove
                // width on the form and a V-carve's from its region; the box this number comes from
                // is still holding the allowance it was filled with for a pocket, and the engine
                // would rightly refuse it as a second answer to the same question. A **deburr** is
                // the same case with a third spelling: it states the edge break and derives the
                // depth from the bit, and the engine refuses a `depth` on one by name.
                if let Some(d) = depth
                    && app.manufacture.op.wants_depth()
                {
                    p["depth"] = json!(d);
                }
                let parse = |s: &str| -> Option<f64> { s.trim().parse().ok() };
                // The numbers this operation runs at: only the ones that were typed, so a blank
                // field is the job's number and not a zero.
                let f = app.manufacture.op_form.clone();
                for (key, value) in [
                    ("feed", parse(&f.feed)),
                    ("plunge", parse(&f.plunge)),
                    ("rpm", parse(&f.rpm)),
                    ("stepdown", parse(&f.stepdown)),
                    ("stepover", parse(&f.stepover)),
                    ("stock_to_leave", parse(&f.stock_to_leave)),
                ] {
                    if let Some(v) = value {
                        p[key] = json!(v);
                    }
                }
                // What keeps this operation cool. The panel lights the material's default before the
                // operator touches it, so what is sent is the chip that was on screen — this is a
                // form value, not something the post infers.
                p["coolant"] = json!(app.manufacture.op_coolant.clone().unwrap_or_else(|| {
                    coolant_default(app.manufacture.job.as_ref().and_then(|j| j["material"].as_str()).unwrap_or("aluminum_6061")).to_string()
                }));
                if let Ok(index) = app.manufacture.face_index.trim().parse::<u64>() {
                    let body = app.manufacture.job.as_ref().and_then(|j| j["body"].as_str()).unwrap_or_default().to_owned();
                    p["face"] = json!({ "body": body, "index": index });
                }
                // **A trace follows a line, not a region.** Its path is the form's, in the job's
                // stock frame — a sketch's curves or a line or arc typed there — and its side is
                // the chip that is lit. The engine resolves a sketch into literal pieces here, so
                // the operation keeps cutting the line that was drawn.
                if app.manufacture.op.follows_path() {
                    match trace_path(&app.manufacture) {
                        Ok(path) => {
                            p["path"] = path;
                            p["side"] = json!(if app.manufacture.trace_side.is_empty() { "on" } else { app.manufacture.trace_side.as_str() });
                            // The seam blend, when the operator typed one: blank is the engine's
                            // zero, i.e. the cut stops where the path ends.
                            if !app.manufacture.trace_overlap.trim().is_empty() {
                                match app.manufacture.trace_overlap.trim().parse::<f64>() {
                                    Ok(mm) if mm.is_finite() => p["overlap"] = json!(mm),
                                    _ => {
                                        app.manufacture.error = Some(solidcraft_ui_text::format(
                                            "ui.manufacture_not_a_number",
                                            &[("field", solidcraft_ui_text::tr("ui.manufacture_op_overlap"))],
                                        ));
                                        continue;
                                    }
                                }
                            }
                        }
                        Err(e) => {
                            app.manufacture.error = Some(e);
                            continue;
                        }
                    }
                }
                // **The two cone operations**: the drawing the cutter follows, and the one number
                // the operation states. An engrave is given the groove width its drawing carries
                // (the depth follows from it), a V-carve optionally a floor; both run with the bit
                // the form names, because the job's first cutter may be a flat one the engine would
                // refuse. A blank width is refused here, naming the field, rather than posted as an
                // engraving with nothing to cut by.
                if cone {
                    match cone_region(&app.manufacture) {
                        Ok(region) => p["region"] = region,
                        Err(e) => {
                            app.manufacture.error = Some(e);
                            continue;
                        }
                    }
                    if app.manufacture.op == Op::Engrave {
                        match number("ui.manufacture_lettering_width", &app.manufacture.engrave_width) {
                            Ok(width) => p["width"] = json!(width),
                            Err(e) => {
                                app.manufacture.error = Some(e);
                                continue;
                            }
                        }
                    }
                    if app.manufacture.op == Op::VCarve && !app.manufacture.vcarve_flat_depth.trim().is_empty() {
                        match number("ui.manufacture_lettering_flat_depth", &app.manufacture.vcarve_flat_depth) {
                            Ok(flat_depth) => p["flat_depth"] = json!(flat_depth),
                            Err(e) => {
                                app.manufacture.error = Some(e);
                                continue;
                            }
                        }
                    }
                    if let Some(slot) = app.manufacture.cone_tool {
                        p["tool"] = json!(slot);
                    }
                }
                // **A deburr: the break, and the rims the cut left.** Its geometry is not a region and
                // not a line the operator drew — the engine reads the rims off the stock the
                // operations ahead of it leave, by the ids `cam.edges` reported. A blank break is
                // refused here, naming the field, rather than posted as a pass with nothing to cut
                // by; no tick is the engine's own default, every top rim.
                if app.manufacture.op == Op::Deburr {
                    match number("ui.manufacture_deburr_width", &app.manufacture.deburr_width) {
                        Ok(width) => p["width"] = json!(width),
                        Err(e) => {
                            app.manufacture.error = Some(e);
                            continue;
                        }
                    }
                    if !app.manufacture.deburr_edges.is_empty() {
                        p["edges"] = json!(app.manufacture.deburr_edges);
                    }
                    if let Some(slot) = app.manufacture.deburr_tool {
                        p["tool"] = json!(slot);
                    }
                }
                // **A rest pass: the threshold, where the leftover is read from, and the cutter
                // whose reach defines it.** Its region is derived — the material the reference
                // cutter could not reach on the stock the row ahead cut — so no region and no depth
                // are posted: the floor is the one the row it finishes cut to. A blank threshold is
                // the engine's own zero, i.e. ignore nothing.
                if app.manufacture.op == Op::Rest {
                    if !app.manufacture.rest_ignore_below.trim().is_empty() {
                        match number("ui.manufacture_rest_ignore_below", &app.manufacture.rest_ignore_below) {
                            Ok(mm) => p["ignore_below"] = json!(mm),
                            Err(e) => {
                                app.manufacture.error = Some(e);
                                continue;
                            }
                        }
                    }
                    p["rest_source"] = json!(if app.manufacture.rest_source.is_empty() { "previous" } else { app.manufacture.rest_source.as_str() });
                    if let Some(slot) = app.manufacture.rest_reference {
                        p["reference_tool"] = json!(slot);
                    }
                }
                // **A surface pass: the cell it reads the part at, the cutter, and the pencil's
                // threshold.** The cell is the tolerance the pass is bought at — blank leaves the
                // build's own 0.150 mm — and it is a number the engine judges at both ends, so an
                // unreadable one is refused here, naming its own box, rather than posted. A blank
                // threshold is the engine's default: every concave cell the map can resolve.
                if app.manufacture.op.follows_surface() {
                    if !app.manufacture.finish_cell.trim().is_empty() {
                        match number("ui.manufacture_finish_cell", &app.manufacture.finish_cell) {
                            Ok(mm) => p["cell"] = json!(mm),
                            Err(e) => {
                                app.manufacture.error = Some(e);
                                continue;
                            }
                        }
                    }
                    if let Some(slot) = app.manufacture.finish_tool {
                        p["tool"] = json!(slot);
                    }
                    if app.manufacture.op == Op::Pencil && !app.manufacture.pencil_threshold.trim().is_empty() {
                        match number("ui.manufacture_finish_threshold", &app.manufacture.pencil_threshold) {
                            Ok(mm) => p["ignore_below"] = json!(mm),
                            Err(e) => {
                                app.manufacture.error = Some(e);
                                continue;
                            }
                        }
                    }
                }
                // A drill of the plate: the picked ids, and each hole's own floor where the
                // operator typed one. The coordinates are the engine's to read off the bed.
                if bed_drill {
                    let holes: Vec<Value> = app
                        .manufacture
                        .bed_holes
                        .iter()
                        .map(|(id, depth)| match depth.trim().parse::<f64>() {
                            Ok(mm) if mm > 0.0 => json!({ "id": id, "depth": mm }),
                            _ => json!({ "id": id }),
                        })
                        .collect();
                    p["bed_holes"] = json!(holes);
                    if let Some(slot) = app.manufacture.bed_tool.or_else(|| {
                        app.manufacture
                            .job
                            .as_ref()
                            .and_then(|j| j["tools"].as_array())
                            .and_then(|t| t.iter().find(|t| t["type_name"].as_str() == Some("drill")))
                            .and_then(|t| t["slot"].as_i64())
                    }) {
                        p["tool"] = json!(slot);
                    }
                }
                let (count, width, height) =
                    (app.manufacture.tabs_count.trim().parse::<u64>().ok(), parse(&app.manufacture.tabs_width), parse(&app.manufacture.tabs_height));
                if let (Some(count), Some(width), Some(height)) = (count, width, height) {
                    p["tabs"] = json!({ "count": count, "width": width, "height": height });
                }
                match app.run("cam.toolpath.add", p) {
                    Ok(v) => {
                        adopt_job(app, &v);
                        app.manufacture.error = None;
                        // The next operation starts from the material's default again: this one's
                        // coolant is on this one, and the form does not inherit it.
                        app.manufacture.op_coolant = None;
                        // A trace says what was added, by the id the job gave it: the row is the
                        // next thing the operator looks for, and it is named `Trace · <id>`.
                        if let Some(id) = v["job"]["operations"].as_array().and_then(|ops| ops.last()).and_then(|op| op["id"].as_str()) {
                            let key = if app.manufacture.op.follows_path() {
                                Some("ui.manufacture_trace_added")
                            } else if cone {
                                Some("ui.manufacture_lettering_added")
                            } else if app.manufacture.op == Op::Deburr {
                                Some("ui.manufacture_deburr_added")
                            } else if app.manufacture.op == Op::Rest {
                                Some("ui.manufacture_rest_added")
                            } else if app.manufacture.op == Op::Rough3D {
                                // A roughing pass is in the surface family (it reads the same cell),
                                // but "added the surface pass" would name it as a finish. It gets the
                                // word for what it is.
                                Some("ui.manufacture_rough3d_added")
                            } else if app.manufacture.op.follows_surface() {
                                Some("ui.manufacture_finish_added")
                            } else {
                                None
                            };
                            if let Some(key) = key {
                                app.manufacture.status = Some(format!("{} {id}", solidcraft_ui_text::tr(key)));
                            }
                        }
                        if bed_drill {
                            let count = v["job"]["operations"]
                                .as_array()
                                .and_then(|ops| ops.last())
                                .and_then(|op| op["bed_holes"].as_array())
                                .map_or(0, Vec::len);
                            app.manufacture.bed_holes.clear();
                            app.manufacture.bed_pick = false;
                            app.manufacture.status = Some(format!("{} {count}", solidcraft_ui_text::tr("ui.manufacture_bed_added")));
                        }
                        // A deburr's ticks are that pass's rims: the next one starts from the
                        // engine's own default — every top rim a cutter can reach — rather than
                        // silently inheriting the last job's choice.
                        if app.manufacture.op == Op::Deburr {
                            app.manufacture.deburr_edges.clear();
                        }
                    }
                    Err(e) => app.manufacture.error = Some(e),
                }
            }
            Action::Remove(index) => match app.run("cam.toolpath.remove", json!({ "index": index })) {
                Ok(v) => {
                    adopt_job(app, &v);
                    app.manufacture.error = None;
                }
                Err(e) => app.manufacture.error = Some(e),
            },
            Action::Move(index, delta) => {
                let count = app.manufacture.job.as_ref().and_then(|j| j["operations"].as_array()).map_or(0, Vec::len);
                let to = if delta < 0 { index.saturating_sub(1) } else { (index + 1).min(count.saturating_sub(1)) };
                if to == index {
                    // Already first or last: nothing to say, and nothing to change.
                    continue;
                }
                match app.run("cam.toolpath.move", json!({ "index": index, "to": to })) {
                    Ok(v) => {
                        adopt_job(app, &v);
                        app.manufacture.error = None;
                    }
                    Err(e) => app.manufacture.error = Some(e),
                }
            }
            Action::Order { apply, force } => {
                let setup = app.manufacture.setup;
                let mut p = json!({ "apply": apply, "force": force, "setup": setup });
                if !apply {
                    // Reading only: the panel is asking what grouping would cost, which is the
                    // `advice` reading — never applied, and never a nag on a job the operator
                    // ordered by hand.
                    p["advice"] = json!(true);
                }
                match app.run("cam.order", p) {
                    Ok(v) => {
                        adopt_job(app, &v);
                        // What the pass said, kept on the panel: the counts either way and, when
                        // it refused, the row and the surface. A silent re-sort is the bug this
                        // card exists to prevent, so the sentence the engine wrote is shown.
                        app.manufacture.order_note = v["order"]["words"].as_str().map(str::to_string);
                        app.manufacture.order_pinned = v["order"]["pinned"].as_bool().unwrap_or(false);
                        app.manufacture.error = None;
                    }
                    Err(e) => app.manufacture.error = Some(e),
                }
            }
            Action::Layer(layer, on) => {
                let r = app.run("cam.view", json!({ layer.key(): on }));
                if let Err(e) = r {
                    app.manufacture.error = Some(e);
                }
                // The frame that follows this one draws what the command just said, not the
                // panel's stale copy of it.
                app.manufacture.layers = app.session.cam_view.clone();
            }
            Action::Op(id, on) => {
                let mut ops = serde_json::Map::new();
                ops.insert(id, Value::Bool(on));
                if let Err(e) = app.run("cam.view", json!({ "ops": Value::Object(ops) })) {
                    app.manufacture.error = Some(e);
                }
                app.manufacture.layers = app.session.cam_view.clone();
            }
            Action::Accept { at, reason, at_tol } => {
                // The setup on screen: an acceptance is about one setup's program, and a two-sided
                // job's sides are two blocks. A one-setup job answers "a" with setup 0.
                let mut params = json!({ "at": at, "reason": reason });
                if let Some(tol) = at_tol {
                    params["at_tol_mm"] = json!(tol);
                }
                if app.manufacture.setup_count() > 1 {
                    params["setup"] = json!(char::from(b'a' + app.manufacture.setup.min(25)).to_string());
                }
                match app.run("cam.verify.accept", params) {
                    Ok(v) => {
                        app.manufacture.error = None;
                        app.manufacture.accept_reason.clear();
                        let blocking = v["blocking_count"].as_u64().unwrap_or(0);
                        let key = if blocking == 1 {
                            "ui.manufacture_accept_done_one"
                        } else {
                            "ui.manufacture_accept_done_many"
                        };
                        app.manufacture.status =
                            Some(solidcraft_ui_text::format(key, &[("count", &blocking.to_string())]));
                        app.set_status(solidcraft_ui_text::tr("ui.manufacture_accept_leftover").to_string(), false);
                        // The findings on the card are the ones the gate was built from, and one of
                        // them has just stopped being a failure the post refuses over: drop the
                        // gate and the preflight so the next frame asks the check again.
                        app.manufacture.gate = None;
                        app.manufacture.preflight = None;
                        app.manufacture.preflight_of = None;
                    }
                    Err(e) => app.manufacture.error = Some(e.to_string()),
                }
            }
            Action::Export(force) => {
                // The parameters the card's preflight was built from: one builder, so the file this
                // writes is the program the block above the button described. A path that cannot be
                // meant and a lift that is not a number are refused before anything is sent.
                let params = match export_params(&app.manufacture, force, false) {
                    Ok(params) => params,
                    Err(e) => {
                        app.manufacture.error = Some(e);
                        continue;
                    }
                };
                let path = params["path"].as_str().unwrap_or_default().to_string();
                // **A two-sided job is two programs.** The post writes the setup on screen, into a
                // file whose name says which one, and the engine's header line says it too: two
                // `cam.post` calls, two files, neither mistaken for the whole job.
                let two_sided = app.manufacture.setup_count() > 1;
                match app.run("cam.gcode.export", params) {
                    Ok(v) => {
                        app.manufacture.error = None;
                        // **The preflight is a file now.** The block above the button keeps its
                        // numbers — they came from this same post — and gains the stamp the
                        // filesystem puts on the program: what is on the card is what is on disk,
                        // and the card says when it was written. A dry run's file is the twin, not
                        // the path the box names, so the stamp follows the reply's own `path`.
                        let written_path = v["path"].as_str().unwrap_or(&path).to_string();
                        if let Some(mut preflight) = Preflight::of(&v) {
                            preflight.written = file_written(&written_path);
                            let key = preflight_key(&app.manufacture);
                            app.manufacture.preflight = Some(preflight);
                            app.manufacture.preflight_reason = None;
                            app.manufacture.preflight_of = key;
                        }
                        // What the check said about the file just written: the marker when the
                        // program went out over a failing finding, and nothing at all when it
                        // passed. The lines are the ones the header and the sheet carry, so the
                        // card says exactly what the file does.
                        let check = v["check"].clone();
                        app.manufacture.gate = gate_of_reply(&check);
                        app.manufacture.post_warnings =
                            check["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str().map(str::to_string)).collect();
                        // The reply reports the lift it used and where the file's deepest point
                        // reaches: the panel says the air cut was written, not only that a file
                        // was, because that is the fact the operator takes to the machine. A dry
                        // run names the twin, which is the file that actually appeared.
                        let lift = v["air_cut"]["lift_mm"].as_f64().unwrap_or(0.0);
                        let air = v["air_cut"]["enabled"].as_bool().unwrap_or(false);
                        let dry = v["dry_run"].as_bool().unwrap_or(false);
                        let line = if dry {
                            format!(" · {} · {written_path}", solidcraft_ui_text::format("ui.manufacture_dry_run_line", &[("lift", &trim(lift))]))
                        } else if air {
                            format!(" · (AIR CUT — nothing is cut, Z shifted +{} mm)", trim(lift))
                        } else {
                            String::new()
                        };
                        // A forced post says so in the status line too, in the same words as the
                        // marker under the button and the file's own header.
                        let forced = match app.manufacture.gate.as_ref() {
                            Some(gate) if gate.forced => {
                                let key = if gate.failures == 1 { "ui.manufacture_post_forced_one" } else { "ui.manufacture_post_forced_many" };
                                format!(" · {}", solidcraft_ui_text::format(key, &[("verdict", &gate.verdict), ("count", &gate.failures.to_string())]))
                            }
                            _ => String::new(),
                        };
                        app.manufacture.status = Some(format!(
                            "{}: {} {}{line}{forced}{}",
                            solidcraft_ui_text::tr("ui.manufacture_exported"),
                            v["lines"].as_u64().unwrap_or(0),
                            solidcraft_ui_text::tr("ui.manufacture_lines"),
                            // Which file, and which setup, when the job has two: the operator has to
                            // carry this one to the machine before the flip, and that one after it.
                            if two_sided && !dry {
                                let letter = char::from(b'a' + app.manufacture.setup.min(25)).to_ascii_uppercase();
                                format!(
                                    " · {} {letter} · {}",
                                    solidcraft_ui_text::tr("ui.manufacture_setup_group"),
                                    program_path(&path, letter.to_ascii_lowercase())
                                )
                            } else {
                                String::new()
                            }
                        ));
                        app.set_status(solidcraft_ui_text::tr("ui.manufacture_exported").to_string(), false);
                    }
                    Err(e) => {
                        // A refusal by the check is not a broken export: it is a verdict the
                        // operator can read, row by row, and overrule from this card. Everything
                        // else — a path that cannot be written, a post that does not exist — stays
                        // the error line it has always been.
                        match gate_refusal(&e) {
                            Some(gate) => {
                                app.manufacture.status = Some(solidcraft_ui_text::format(
                                    "ui.manufacture_post_status_refused",
                                    &[("verdict", &gate.verdict), ("count", &gate.failures.to_string())],
                                ));
                                app.manufacture.error = None;
                                app.manufacture.post_warnings.clear();
                                app.manufacture.gate = Some(gate);
                            }
                            None => app.manufacture.error = Some(e),
                        }
                    }
                }
            }
            // The POST card's **Compute the toolpath**: this page's own `cam.path`, the same call
            // the panel makes when the job changes, and `adopt_path` takes the reply as the picture.
            Action::ComputePath => super::compute_path(app),
            // A card that names the panel its missing piece is on, and opens it.
            Action::Show(panel) => app.manufacture.show(panel),
        }
    }
}

/// Start a new job from the setup form (`cam.job.create`).
///
/// The job is created with the **whole rack** and not with one cutter picked out of it: a job
/// created from the single-cutter fields would hold one tool however many pockets the panel shows,
/// which is the data loss this panel stopped doing. What it does *not* do is keep the previous
/// job's toolpaths — it is "start a new job", and the confirmation in front of it says so.
///
/// The blank, the part's place in it and the clearance heights are sent as the form holds them, so
/// an operator who types a stock and then asks for a new job gets that blank — the same numbers
/// `cam.job.set` would have applied to the job they already had.
pub(super) fn create_job(app: &mut SolveApp) {
    let f = app.manufacture.setup_form.clone();
    let num = |s: &str| -> Option<f64> { s.trim().parse::<f64>().ok().filter(|v| v.is_finite()) };
    let mut p = json!({ "tools": rack_params(&f.tools, app.manufacture.job.as_ref()) });
    // The stock's margin is derived from the cutter's diameter, so the first cutter's diameter
    // still has to be named for a blank built from the part.
    if let Some(diameter) = f.tools.first().and_then(|t| num(&t.diameter)) {
        p["tool_diameter"] = json!(diameter);
    }
    for (key, value) in
        [("safe_z", num(&f.safe_z)), ("retract_z", num(&f.retract_z)), ("margin", num(&f.margin)), ("face_allowance", num(&f.allowance))]
    {
        if let Some(v) = value {
            p[key] = json!(v);
        }
    }
    // The blank is all three numbers or none: a half-typed stock falls back to the derived one
    // rather than becoming a stock with a guessed side.
    let stock = [num(&f.stock[0]), num(&f.stock[1]), num(&f.stock[2])];
    if let [Some(x), Some(y), Some(z)] = stock {
        p["stock"] = json!([x, y, z]);
    }
    // The part's place in the blank, a blank read as 0 — the centred, on-the-floor default the
    // panel spells out.
    let offset = [num(&f.offset[0]), num(&f.offset[1]), num(&f.offset[2])];
    p["part_offset"] = json!([offset[0].unwrap_or(0.0), offset[1].unwrap_or(0.0), offset[2].unwrap_or(0.0)]);
    // The alignment the panel shows is the placement's own word: sending it makes the engine derive
    // the offset from the blank, the footprint and the margin, so a new job starts corner-placed
    // with the margin the form names instead of centred on a blank nobody fitted.
    if !f.align.trim().is_empty() {
        p["align"] = json!(f.align.trim());
    }
    // Where the blank sits on the bed: both numbers or neither. Neither leaves the placement out,
    // which the engine reads as the plate's centre — the same blank a job created before
    // placements existed is.
    if let [Some(x), Some(y)] = [num(&f.blank[0]), num(&f.blank[1])] {
        p["blank_xy"] = json!([x, y]);
    }
    // **The blank's material, when the panel names one.** A job created from this button used to be
    // aluminium whatever the operator meant, because the material was the one field of the blank
    // nobody could set. Empty still sends nothing: the engine's own default is the job every flow
    // before this control created, and a job created by a script is not changed by it.
    let material = f.material.trim();
    if !material.is_empty() {
        p["material"] = json!(material);
    }
    match app.run("cam.job.create", p) {
        Ok(v) => {
            adopt_job(app, &v);
            app.manufacture.error = None;
            app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_job_created").to_string());
        }
        Err(e) => app.manufacture.error = Some(e),
    }
}

/// The file a two-sided job's program for one setup is written to: `-setup-a` or `-setup-b` before
/// the extension, so the two files sit side by side on the card and neither overwrites the other.
/// A path with no extension gets the suffix at the end; a dot inside a directory name is not an
/// extension, so `v1.2/out` is not rewritten into `v1-setup-a.2/out`.
pub(super) fn program_path(path: &str, letter: char) -> String {
    let suffix = format!("-setup-{letter}");
    match path.rsplit_once('.') {
        Some((stem, ext)) if !stem.is_empty() && !ext.contains('/') && !ext.contains('\\') && !ext.contains(' ') => {
            format!("{stem}{suffix}.{ext}")
        }
        _ => format!("{path}{suffix}"),
    }
}
