//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

/// Where the previous operation's cut stopped, for the boundary lift `lift_before` writes.
///
/// The file ends every operation with a bare Z lift to `retract_z`
/// (`vendor/solidcraft-cam/post/src/program.rs:457`); the travel that opens the next operation
/// therefore happens up there, not along a diagonal from wherever the last cut stopped.
/// `cam_verify` applies the same rule to the moves it judges, so what the viewer draws, what the
/// playback runs and what the checker blesses are the same motion.
fn last_cut(cur: Option<[f64; 3]>, op: &Operation, slot: i64, radius: f64, seg: Option<u32>) -> Option<LastCut> {
    let (end, seg) = (cur?, seg?);
    Some(LastCut {
        end,
        op: op.id.clone(),
        slot,
        radius,
        seg,
        retract: retract_of(op),
    })
}

pub(super) fn path_state(s: &mut Session, p: &Value) -> Result<Value> {
    let q: CamPathParams = parse("cam.path", p)?;
    let chord = q.chord.unwrap_or(PATH_CHORD);
    if !chord.is_finite() || chord <= 0.0 {
        return Err(bad("cam.path", "chord must be a positive number of millimetres"));
    }
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else { return Err(bad("cam.path", "there is no CAM job yet: create one with `cam.job.create`")) };
    if job.operations.is_empty() {
        return Err(bad("cam.path", "the CAM job has no operation yet: add one with `cam.toolpath.add`"));
    }
    let mut moves = Vec::new();
    let mut cur = None;
    let mut seconds = 0.0;
    let mut cur_index: Option<f64> = None;
    let mut last: Option<LastCut> = None;
    // Which setup's paths: the viewer draws the face it is showing. A flat job has one setup and
    // the default is it; a rotary setup's moves are in that index's frame already. `all` is the
    // playback's whole program — every index, in order, each move tagged with its own `a`.
    let only = q.setup.or(if job.is_rotary() && !q.all.unwrap_or(false) { Some(0) } else { None });
    for op in &job.operations {
        if only.is_some_and(|s| job.setup_of(&op.id) != s) {
            continue;
        }
        // The tool the operation runs with: its ATC slot and that cutter's radius, so a viewer
        // can draw the tool the move belongs to and the field can sweep its own disc.
        let slot = job.placement.get(op.id.as_str()).map_or(job.tool_number, |p| p.tool);
        let radius = job.radius_of_slot(slot);
        // A rotary setup's moves are in that index's own frame — the frame the machine is in with
        // the part turned to it, the face that setup cuts pointing up. The field below is rebuilt
        // from the blank at each turn (`boundaries`), so the picture at an index is that face as
        // the cutter leaves it, never the previous face re-cut on top of it. A height map has one
        // upward direction: it cannot hold four faces at once, and pretending otherwise would put
        // an A90 wall in an A0 top.
        let a = job.a_of_op(&op.id);
        if cur_index.is_some_and(|i| (i - a).abs() > 1e-9) {
            cur = None;
            last = None;
        }
        cur_index = Some(a);
        let mut mine: Vec<CamMoveView> = Vec::new();
        let mut segs: Vec<u32> = Vec::new();
        seconds += push_moves(op, slot, radius, &mut cur, chord, &mut mine, &mut segs);
        // The post lifts to `retract_z` at the end of every operation, so this operation's first
        // rapid leaves from that height and not from where the last one finished. Same rule as
        // `cam_verify`, so the picture, the playback and the check are all of the program the
        // machine runs.
        if lift_before(&mut mine, Some(&mut segs), last.as_ref())
            && let Some(lift) = mine.first()
        {
            seconds += lift.seconds;
        }
        if let Some(cut) = last_cut(cur, op, slot, radius, segs.last().copied()) {
            last = Some(cut);
        }
        // Every move of a rotary job says which index it runs at: the viewer turns with the
        // program, and a flat job's reply has no such field at all.
        if job.is_rotary() {
            for m in &mut mine {
                m.a = Some(a);
            }
        }
        moves.extend(mine);
    }
    let cut_z = moves.iter().filter(|m| m.kind != "rapid").map(|m| m.end[2]).fold(f64::NEG_INFINITY, f64::max).min(0.0);
    to_value(CamPathResult { moves, seconds, clock: cam_core::estimate::format_clock(seconds), tool_radius: job.tool.diameter / 2.0, cut_z })
}

// ---------------------------------------------------------------- the simulator

/// The job's planned motion, as the simulator plays it: every move `cam.path` describes, timed
/// from the start of the job, so the field is swept along exactly the chords a viewer is shown.
pub(super) fn timed_moves(job: &CamJob) -> (Vec<Move>, f64, Vec<f64>, Vec<f64>) {
    timed_moves_of(job, None)
}

/// The same simulation, for **one setup's program** only: the moves a two-sided job's second
/// program makes, in that setup's own frame and starting from the block its predecessor left.
///
/// The difference from [`timed_moves`] is not only which operations are walked: a rotary setup's
/// moves are left at the index they were planned at instead of being turned back to A0, because a
/// caller walking one setup is building that setup's own field — the frame its moves are written in.
pub(super) fn timed_moves_of(job: &CamJob, only: Option<u8>) -> (Vec<Move>, f64, Vec<f64>, Vec<f64>) {
    let (moves, t, index, boundaries, _) = timed_moves_of_with_starts(job, only);
    (moves, t, index, boundaries)
}

pub(super) fn timed_moves_of_with_starts(
    job: &CamJob,
    only: Option<u8>,
) -> (Vec<Move>, f64, Vec<f64>, Vec<f64>, std::collections::HashMap<String, f64>) {
    let mut views = Vec::new();
    let mut index: Vec<f64> = Vec::new();
    // The cutter shape that cut each move, alongside `index`: a cone is swept as a cone, not as
    // the disc of its waist, so the field has to carry the shape from the operation that planned
    // the move to the loop that plays it.
    let mut cones: Vec<Tip> = Vec::new();
    let mut boundaries: Vec<f64> = Vec::new();
    let mut op_first_view: Vec<(String, usize)> = Vec::new();
    let mut cur = None;
    let mut cur_index: Option<f64> = None;
    let mut last: Option<LastCut> = None;
    for op in &job.operations {
        if only.is_some_and(|s| job.setup_of(&op.id) != s) {
            continue;
        }
        op_first_view.push((op.id.clone(), views.len()));
        // The cutter each operation runs with, so a job whose roughing pass and finishing pass
        // use different tools sweeps a different disc for each.
        let slot = job.placement.get(op.id.as_str()).map_or(job.tool_number, |p| p.tool);
        let r = job.radius_of_slot(slot);
        // **The shape that radius belongs to.** A V-bit is a cone, and the field must sweep the
        // cone it is — its flank is what leaves the sloped wall and the depth that varies with
        // the region. A cylinder keeps `None`, which is the sweep every other operation has
        // always had.
        let tip = job.tool_for(Some(slot)).map_or(Tip::Flat, |t| Tip::of(&t.tool));
        // The field is the part at A0: a rotary setup's moves come back from the index it ran at.
        let a = job.a_of_op(&op.id);
        if cur_index.is_some_and(|i| (i - a).abs() > 1e-9) {
            cur = None;
            last = None;
        }
        cur_index = Some(a);
        let mut mine = Vec::new();
        let mut segs = Vec::new();
        push_moves(op, slot, r, &mut cur, PATH_CHORD, &mut mine, &mut segs);
        // The same boundary lift the checker walks: without it the playback would fly the travel
        // that opens this operation out of the previous cut, through the part.
        lift_before(&mut mine, Some(&mut segs), last.as_ref());
        if let Some(cut) = last_cut(cur, op, slot, r, segs.last().copied()) {
            last = Some(cut);
        }
        index.extend(std::iter::repeat_n(a, mine.len()));
        cones.extend(std::iter::repeat_n(tip, mine.len()));
        views.extend(mine);
    }
    let mut moves = Vec::with_capacity(views.len());
    let mut t = 0.0;
    for (k, m) in views.into_iter().enumerate() {
        // The first move of a job has no start: the toolpath does not record where the tool was
        // before it, so the move is drawn from its own end, as the viewer does.
        let from = m.start.unwrap_or(m.end);
        let radius = m.radius;
        let tip = cones.get(k).copied().unwrap_or(Tip::Flat);
        moves.push(Move { from, to: m.end, rapid: m.kind == "rapid", t0: t, t1: t + m.seconds, radius, tip });
        t += m.seconds;
    }
    // Every point the 4th axis turns: the field takes its picture from the blank again there.
    for i in 1..moves.len() {
        if (index[i] - index[i - 1]).abs() > 1e-9 {
            boundaries.push(moves[i].t0);
        }
    }
    let mut starts = std::collections::HashMap::with_capacity(op_first_view.len());
    for (id, idx) in op_first_view {
        let t0 = moves.get(idx).map_or(t, |m| m.t0);
        starts.insert(id, t0);
    }
    (moves, t, index, boundaries, starts)
}

/// The job a `cam.sim.*` call simulates, or the reason there is nothing to simulate.
pub(super) fn sim_job<'a>(s: &'a Session, cmd: &'static str) -> Result<&'a CamJob> {
    let job = s.cam.as_ref().ok_or_else(|| bad(cmd, "there is no CAM job yet: create one with `cam.job.create`"))?;
    if job.operations.is_empty() {
        return Err(bad(cmd, "the CAM job has no toolpath yet: add one with `cam.toolpath.add` before simulating it"));
    }
    Ok(job)
}

/// A simulation, or the reason there is none.
pub(super) fn sim_of<'a>(s: &'a Session, cmd: &'static str) -> Result<&'a CamSim> {
    s.cam_sim.as_ref().ok_or_else(|| bad(cmd, "there is no simulation yet: build one with `cam.sim.reset` first"))
}

/// What a `cam.sim.*` reply says about the field, without the field itself.
pub(super) fn sim_state(sim: &mut CamSim, clamped: bool, air: bool) -> Result<Value> {
    let frame = sim.frame();
    let [cw, ch] = frame.grid.cell_size();
    let counted = air.then(|| sim.air());
    to_value(CamSimState {
        time: frame.time,
        seconds: sim.seconds,
        nx: u64::try_from(frame.grid.nx).unwrap_or(u64::MAX),
        ny: u64::try_from(frame.grid.ny).unwrap_or(u64::MAX),
        cell: [cw, ch],
        stock: sim.stock,
        removed_pct: frame.removed * 100.0,
        min_z: frame.min_z,
        checksum: format!("{:016x}", frame.grid.checksum()),
        moves: u64::try_from(sim.moves.len()).unwrap_or(u64::MAX),
        played: u64::try_from(frame.played).unwrap_or(u64::MAX),
        cut_moves: u64::try_from(frame.cut_moves).unwrap_or(u64::MAX),
        air_moves: counted.map(|a| u64::try_from(a.air).unwrap_or(u64::MAX)),
        engaged_moves: counted.map(|a| u64::try_from(a.engaged).unwrap_or(u64::MAX)),
        // The index the playback is inside: the one the move just played ran at. A job with no
        // index has an empty list and this stays absent; so does a clock that has played nothing
        // yet — before the first move the machine is wherever the operator left it, and the next
        // index in the file is not a claim about now.
        a_deg: if frame.played == 0 { None } else { sim.index.get(frame.played - 1).copied() },
        clamped,
        setup: sim.setup as u64,
        stock_from: sim.stock_from.clone(),
    })
}

pub(super) fn sim_reset(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.sim.reset";
    let q: CamSimResetParams = parse(cmd, p)?;
    ensure_cam(s)?;
    let cell = q.cell_mm.unwrap_or(DEFAULT_CELL_MM);
    let stock = match q.stock {
        Some(v) => {
            if !v.iter().all(|n| n.is_finite() && *n > 0.0) {
                return Err(bad(cmd, format!("stock must be three positive sizes in millimetres, not {v:?}")));
            }
            v
        }
        // The job's own blank, at the box a height map needs to hold it at every index: a bar
        // turned a quarter is taller than it is wide, and a grid the size of its narrow side would
        // clip the material the machine swings to.
        None => sim_job(s, cmd)?.stock_envelope(),
    };
    // Both ends of the cell range, judged where the field is about to be built: the coarsest cell
    // a stock can use (a 1e12 mm cell over a 160 mm blank is a 2 x 2 field, and `removed_pct`
    // from it means nothing) and the finest the cell cap allows, in one place, so `cam.verify`
    // cannot take a cell this refuses.
    check_field_cell(cmd, cell, stock)?;
    let job = sim_job(s, cmd)?;
    let count = job.setup_count();
    let setup = usize::from(setup_choice(q.setup.map(|s| s.to_string()).as_deref(), count, cmd)?.unwrap_or(0));
    // **Which block this setup is cut out of.** Setup A is the blank. A later setup is the block
    // the setup before it left, turned over — measured, not assumed: the field it starts from is
    // the carried stock, with setup A's cuts already out of it. Falling back to the blank here would
    // draw a plate that does not exist on the machine, and every number reported from it would be
    // about that plate; a flip that cannot be resolved is therefore a refusal, not a fallback.
    let start = if setup == 0 {
        StockModel::blank_of(job, job.setup.index_of(0))
    } else {
        if q.stock.is_some() {
            return Err(bad(
                cmd,
                format!(
                    "setup {setup} starts on the stock setup {} left, so its field cannot be the box a caller names: \
                     simulate it on the job's own stock, or simulate a setup 0",
                    setup - 1
                ),
            ));
        }
        crate::cmd::cam::start_stock(s, job, u8::try_from(setup).unwrap_or(u8::MAX), cmd)?
    };
    let stock_from = start.words();
    // The program this field is of: the setup's own operations, in their run order. A two-setup
    // job's two programs are two frames — side A's moves would cut side B's field in side A's
    // coordinates, which is not a cut on this block at all.
    let mut job = job.clone();
    // The fingerprint is taken **before** the filter below, because it is compared against
    // `sim_job` — the job the session holds, with every setup in it. Fingerprinting the filtered
    // copy made every multi-setup simulation permanently stale: a 4-index job's field was recorded
    // as one operation and compared against four, so the first `cam.sim.run` after a reset refused
    // with "the CAM job changed since `cam.sim.reset`". Every other part of the field is built
    // from the filtered copy on purpose; only this one number is about the whole job.
    let fingerprint = job_fingerprint(&job);
    // **Only a flipped job's program is cut per side.** A rotary job's "setups" are its index
    // turns of one program — the sim walks A through them inside a single field (`index` and
    // `boundaries` below), so filtering its operations to one index leaves a field that only ever
    // reaches A0 and can never turn. A two-sided flat job genuinely has two programs, and side
    // A's moves do not cut side B's block.
    if count > 1 && !job.is_rotary() {
        let mine: std::collections::HashSet<String> =
            job.operations.iter().filter(|o| usize::from(job.setup_of(&o.id)) == setup).map(|o| o.id.clone()).collect();
        job.operations.retain(|o| mine.contains(&o.id));
        if job.operations.is_empty() {
            return Err(bad(cmd, format!("setup {setup} has no operation in the job: there is nothing to simulate on this side")));
        }
    }
    let (moves, seconds, index, boundaries) = timed_moves(&job);
    if moves.is_empty() {
        return Err(bad(cmd, "the job's operations plan no move: there is nothing for the cutter to sweep along"));
    }
    let mut sim = CamSim {
        moves,
        index,
        boundaries,
        seg: 0,
        radius: job.tool.diameter / 2.0,
        seconds,
        cell_mm: cell,
        stock,
        // A caller that passed its own `stock` is checked against that box, whatever the blank
        // really is: the field is then the box it asked for, and the section is not read.
        rotary: if q.stock.is_some() { None } else { job.rotary_blank },
        time: 0.0,
        fingerprint,
        start: (setup > 0).then(|| start.field_on(cell)),
        setup,
        stock_from,
        carried: None,
    };
    let value = sim_state(&mut sim, false, false)?;
    s.cam_sim = Some(sim);
    Ok(value)
}

pub(super) fn sim_run(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.sim.run";
    let q: CamSimRunParams = parse(cmd, p)?;
    let (total, fingerprint) = {
        let sim = sim_of(s, cmd)?;
        (sim.seconds, sim.fingerprint.clone())
    };
    // A field built for the job as it was would describe a job that no longer exists.
    let now = job_fingerprint(sim_job(s, cmd)?);
    if now != fingerprint {
        return Err(bad(
            cmd,
            "the CAM job changed since `cam.sim.reset` (its stock, tool or a toolpath differs): reset the \
             simulation before running it again",
        ));
    }
    let asked = match q.to {
        None => total,
        Some(CamSimTo::Seconds(t)) => t,
        Some(CamSimTo::Fraction { fraction }) => {
            if !fraction.is_finite() || !(0.0..=1.0).contains(&fraction) {
                return Err(bad(cmd, format!("to.fraction must be a share of the motion between 0 and 1, not {fraction}")));
            }
            fraction * total
        }
    };
    if !asked.is_finite() || asked < 0.0 {
        return Err(bad(cmd, format!("to must be a time in seconds of 0 or more, not {asked}")));
    }
    let clamped = asked > total;
    let t = asked.min(total);
    let Some(sim) = s.cam_sim.as_mut() else {
        return Err(bad(cmd, "there is no simulation yet: build one with `cam.sim.reset` first"));
    };
    sim.time = t;
    sim_state(sim, clamped, q.air.unwrap_or(false))
}

/// The most samples `cam.sim.field` carries, and the most rows.
pub(super) const MAX_SAMPLES: usize = 4096;
pub(super) const MAX_ROWS: usize = 512;

/// How many values `n` cells take at `stride`.
pub(super) fn sampled(n: usize, stride: usize) -> usize {
    if stride <= 1 { n } else { 1 + (n - 1) / stride }
}

pub(super) fn sim_field(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "cam.sim.field";
    let q: CamSimFieldParams = parse(cmd, p)?;
    let sim = s.cam_sim.as_mut().ok_or_else(|| bad(cmd, "there is no simulation yet: build one with `cam.sim.reset` first"))?;
    let z_min = q.z_min.unwrap_or(0.0);
    let z_max = q.z_max.unwrap_or(sim.stock[2]);
    if !z_min.is_finite() || !z_max.is_finite() || z_min < 0.0 || z_max < z_min {
        return Err(bad(
            cmd,
            format!(
                "z_min and z_max are depths below the top of the stock, in millimetres, with 0 <= z_min <= z_max: \
                 {z_min} and {z_max} are not"
            ),
        ));
    }
    let frame = sim.frame();
    let field = &frame.grid;
    let [cw, ch] = field.cell_size();
    // The samples asked for, and the stride that actually fits: the reply covers the whole field
    // rather than its first few thousand cells.
    let asked = usize::try_from(q.stride.unwrap_or(0)).unwrap_or(usize::MAX);
    let mut stride = asked;
    if stride > 0 {
        while sampled(field.nx, stride).saturating_mul(sampled(field.ny, stride)) > MAX_SAMPLES {
            stride += 1;
        }
    }
    let mut samples = Vec::new();
    if stride > 0 {
        for j in (0..field.ny).step_by(stride) {
            for i in (0..field.nx).step_by(stride) {
                let depth = field.depth[j * field.nx + i];
                if depth + 1e-9 < z_min || depth > z_max + 1e-9 {
                    continue;
                }
                samples.push(CamSimSample {
                    i: u64::try_from(i).unwrap_or(u64::MAX),
                    j: u64::try_from(j).unwrap_or(u64::MAX),
                    at: field.cell_centre(i, j),
                    depth,
                    end: field.end_at(j * field.nx + i),
                });
            }
        }
    }
    // One row out of however many rows the field has, so the reply fits.
    let row_stride = sampled(field.ny, MAX_ROWS).max(1);
    let mut rows = Vec::new();
    for j in (0..field.ny).step_by(row_stride) {
        let deepest = field.depth[j * field.nx..(j + 1) * field.nx].iter().copied().fold(0.0_f64, f64::max);
        rows.push(CamSimRow {
            j: u64::try_from(j).unwrap_or(u64::MAX),
            y: field.cell_centre(0, j)[1],
            digest: format!("{:08x}", field.row_digest(j) & 0xffff_ffff),
            deepest,
        });
    }
    // What has been cut, as the box its cells span: the one number that says where the cutter
    // went without listing every cell it went through.
    let (mut i_lo, mut i_hi, mut j_lo, mut j_hi) = (usize::MAX, 0usize, usize::MAX, 0usize);
    for j in 0..field.ny {
        for i in 0..field.nx {
            if field.depth[j * field.nx + i] > 1e-9 {
                i_lo = i_lo.min(i);
                i_hi = i_hi.max(i);
                j_lo = j_lo.min(j);
                j_hi = j_hi.max(j);
            }
        }
    }
    let cut = (i_lo != usize::MAX).then(|| CamSimCut {
        cells: u64::try_from(field.cut_cells()).unwrap_or(u64::MAX),
        min: field.cell_centre(i_lo, j_lo),
        max: field.cell_centre(i_hi, j_hi),
    });
    let mut notes = Vec::new();
    if stride > asked {
        notes.push(format!("samples every {stride} cells instead of {asked}: {MAX_SAMPLES} is the most a reply carries"));
    }
    if row_stride > 1 {
        notes.push(format!("every {row_stride}th row of {}: {MAX_ROWS} is the most a reply carries", field.ny));
    }
    to_value(CamSimFieldResult {
        time: frame.time,
        seconds: sim.seconds,
        nx: u64::try_from(field.nx).unwrap_or(u64::MAX),
        ny: u64::try_from(field.ny).unwrap_or(u64::MAX),
        cell: [cw, ch],
        stock: sim.stock,
        removed_pct: frame.removed * 100.0,
        min_z: frame.min_z,
        checksum: format!("{:016x}", field.checksum()),
        cells: u64::try_from(field.depth.len()).unwrap_or(u64::MAX),
        cut_cells: u64::try_from(field.cut_cells()).unwrap_or(u64::MAX),
        deepest: field.deepest(),
        cut,
        rows,
        row_stride: u64::try_from(row_stride).unwrap_or(u64::MAX),
        samples,
        sample_stride: u64::try_from(stride).unwrap_or(u64::MAX),
        capped: stride > asked || row_stride > 1,
        note: (!notes.is_empty()).then(|| notes.join("; ")),
    })
}

/// **Is the played-out stock the part?** The Simulate panel's verdict, and the one sentence a
/// percentage cannot say.
///
/// The panel draws a height field, and at the end of a program that field is whatever the program
/// removed. A lid with its face off and three pockets roughed looks like a finished lid, and the
/// only number the panel had was `removed_pct` — a fraction of the blank, not a statement about
/// the part. This command asks the **uncut check** (`cam_verify::uncut_places`, the same one
/// `cam.verify` refuses a post with) the question the picture cannot: where does the design want
/// void and the field still have material standing?
///
/// The reply is a verdict — `complete`, `incomplete` or `unknown` — the places themselves with
/// their footprint in the stock frame (what the viewport draws in the warning colour the keep-outs
/// use), the features the job's own plan named as ones it could not cut, and what the check does
/// not model. `places_found` is the number of places, not the number listed: a reply lists at
/// most `limit` of them.
///
/// The field is built here from the blank, at the cell asked for, swept to the end of the program
/// exactly as `cam.sim.reset` + `cam.sim.run` sweep it — so the verdict is about the picture the
/// panel plays, and a caller with no simulation open still gets one. It is rebuilt rather than
/// read from `s.cam_sim` because the panel's clock may be anywhere, and a verdict is about the
/// **finished** program: a program that has played 60 % of the way is not a part either, and the
/// check is not the thing to ask about it.
pub(super) fn sim_check(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.sim.check";
    let started = std::time::Instant::now();
    let q: CamSimCheckParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let job = sim_job(s, CMD)?.clone();
    let stock = job.stock.size;
    let count = job.setup_count();
    let setup = setup_choice(q.setup.map(|s| s.to_string()).as_deref(), count, CMD)?.unwrap_or(0);
    // The finest cell the caller asked for that this build will sweep, judged here so the check
    // and `cam.sim.reset` refuse the same cells.
    let cell = q.cell_mm.unwrap_or(DEFAULT_CELL_MM);
    check_field_cell(CMD, cell, stock)?;
    let limit = usize::try_from(q.limit.unwrap_or(DEFAULT_LIMIT as u64)).unwrap_or(MAX_LIMIT).clamp(1, MAX_LIMIT);
    let mut limits: Vec<String> = Vec::new();
    let mut unknown: Vec<String> = Vec::new();
    // The features the plan named, from the saved setup: what a field can never show, because a
    // feature nobody planned is a feature no program reaches.
    let skipped: Vec<crate::schema::cam_plan::CamPlanSkipView> = job
        .skips_of(setup)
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
        .collect();
    // **A rotary job is not judged.** One index cuts only the face it presents, and the stock the
    // other indexes remove stands in this index's field and always should: the uncut check would
    // refuse every rotary job for the work it is about to do. The sentence is `cam.verify`'s own.
    if job.is_rotary() {
        unknown.push(
            "the uncut check is not made on a rotary job: each index cuts only the face it presents, so the stock the other indexes are there to remove would read as material left standing — check a flat setup, or measure the finished part"
                .to_string(),
        );
        return to_value(CamSimCheckResult {
            verdict: "unknown".to_string(),
            places: Vec::new(),
            places_found: 0,
            cells: 0,
            cell_mm: cell,
            stock,
            seconds: 0.0,
            checksum: String::new(),
            skipped,
            limits,
            unknown,
            ms: started.elapsed().as_secs_f64() * 1000.0,
        });
    }
    // One program, swept from the blank to its end. A two-sided job's field is one face at a time:
    // the other setup's moves belong to the program that cuts the other side, and a height field
    // holds the face that is up.
    let mut one = job.clone();
    if job.setup_count() > 1 {
        one.operations.retain(|o| job.setup_of(&o.id) == setup);
        limits.push(format!(
            "this verdict judges setup {}'s program alone: the job has {} setups, each cutting one face, and a height field holds the face that is up",
            char::from(b'A' + setup.min(25)),
            job.setup_count()
        ));
    }
    let (moves, seconds, _index, _turns) = timed_moves(&one);
    if moves.is_empty() {
        return Err(bad(CMD, "this setup's program plans no move: there is nothing for the cutter to sweep along, so there is no stock to judge"));
    }
    // **The field this setup's program is swept over.** Setup A starts on the blank; a later setup
    // starts on the block the setup before it left, turned over, with the other side's cuts already
    // out of it. A field from the blank would report every opening setup A took as material still
    // standing — a refusal about a hole that is open through the plate in the operator's hand.
    let mut field = match setup {
        0 => Field::at_cell(stock, cell),
        _ => {
            let carried = crate::cmd::cam::start_stock(s, &job, setup, CMD)?;
            limits.push(format!("the field starts on {}", carried.words()));
            carried.field_on(cell)
        }
    };
    cam_field::advance(&moves, &mut field, 0.0, seconds);
    let checksum = format!("{:016x}", field.checksum());
    // The part, the bench, and the cell the part's own map was built at: `cam.verify`'s own
    // construction, so the two checks cannot disagree about what the design says.
    let provenance = super::post::provenance_of(s, &job, cam_post::Role::Cut);
    let program = cam_verify::program_of_setup_lines(&job, Some(setup), move_program_lines(&job, setup, Some(&provenance)).as_ref(), 0.0);
    let order: Vec<String> = program.ops.iter().map(|o| o.id.clone()).collect();
    let Judgement { target, .. } = super::checks::judgement(s, &job, stock, cell, Some(setup), &order, &mut unknown, &mut limits);
    let (places, cells, places_found) = match &target {
        Some(target) => cam_verify::uncut_places(target, &field, stock[2], &program, limit),
        None => (Vec::new(), 0, 0),
    };
    let out: Vec<CamSimUncutPlace> = places
        .into_iter()
        .map(|place| CamSimUncutPlace {
            feature: format!("material still standing at ({:.2}, {:.2}), {:.2} mm above the part", place.at[0], place.at[1], place.into_mm),
            at: place.at,
            into_mm: place.into_mm,
            cells: u64::try_from(place.cells).unwrap_or(u64::MAX),
            area_mm2: place.cells as f64 * place.cell_mm * place.cell_mm,
            bounds: place.bounds,
            severity: place.severity.to_string(),
            op: place.op_id,
            line: u64::from(place.line),
            why: place.why,
            fix: place.fix,
        })
        .collect();
    // **The verdict.** `complete` is a statement that the finished stock is the part: no place the
    // design wants void still has material, and the job's plan named nothing it could not cut. A
    // plan that named a feature is not a complete part even when the height field cannot see it —
    // the two are the same fact, said by the two things that can know it.
    let judged = target.is_some();
    let verdict = if !judged {
        "unknown"
    } else if places_found > 0 || !skipped.is_empty() {
        "incomplete"
    } else {
        "complete"
    };
    if judged && places_found == 0 && !skipped.is_empty() {
        limits.push(format!(
            "the field shows no material left standing inside the part, but the plan named {} feature(s) it could not cut: the stock is not the part even where this check cannot see the difference — a feature thinner than a cell, or one outside the part's own footprint in this map, is not in the field",
            skipped.len()
        ));
    }
    to_value(CamSimCheckResult {
        verdict: verdict.to_string(),
        places: out,
        places_found: u64::try_from(places_found).unwrap_or(u64::MAX),
        cells: u64::try_from(cells).unwrap_or(u64::MAX),
        cell_mm: field.cell_size()[0].max(field.cell_size()[1]),
        stock,
        seconds,
        checksum,
        skipped,
        limits,
        unknown,
        ms: started.elapsed().as_secs_f64() * 1000.0,
    })
}

/// The line each move of one setup's posted program is written on, or `None` when the program
/// cannot be rendered — the check then reports `line: 0` rather than a line it made up.
fn move_program_lines(job: &CamJob, setup: u8, provenance: Option<&cam_post::Provenance>) -> Option<cam_verify::Lines> {
    move_lines(job, Some(setup), None, provenance)
}
