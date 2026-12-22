//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;
use cam_core::model::OpType;
use crate::cmd::cam_stock::RotaryFrame;

/// A lifted, executable outside profile defines a finite prism, in its
/// own index frame. Clip a verification ray against all three local slabs.
struct Bridge<'a> {
    tab: &'a cam_core::ops::deburr::TabKeepout,
    angle: f64,
    bottom: f64,
}

impl<'a> Bridge<'a> {
    fn certified(tab: &'a cam_core::ops::deburr::TabKeepout, angle: f64, bottom: f64, axis_z: f64) -> Option<Self> {
        let bridge = Self { tab, angle, bottom };
        let x = (tab.from.x + tab.to.x + tab.kerf_normal.x * tab.kerf_width) * 0.5;
        let y = (tab.from.y + tab.to.y + tab.kerf_normal.y * tab.kerf_width) * 0.5;
        let normal = tab.kerf_normal.x.hypot(tab.kerf_normal.y);
        if ![x, y, normal, tab.top_z, bottom].iter().all(|n| n.is_finite()) || (normal - 1.).abs() > 1e-6 {
            return None;
        }
        bridge.span(x, y, angle, axis_z)?;
        Some(bridge)
    }

    fn span(&self, x: f64, y: f64, angle: f64, axis_z: f64) -> Option<(f64, f64)> {
        let t = self.tab;
        let dx = t.to.x - t.from.x;
        let dy = t.to.y - t.from.y;
        let len = dx.hypot(dy);
        if len <= 1e-9 || t.kerf_width <= 0. || self.bottom >= t.top_z { return None; }
        let (sin, cos) = (self.angle - angle).to_radians().sin_cos();
        let u = x - t.from.x;
        let v = y * cos + axis_z * sin - t.from.y;
        let mut lo = 0_f64;
        let mut hi = f64::INFINITY;
        for (base, rate, extent) in [
            ((u * dx + v * dy) / len, sin * dy / len, len),
            (u * t.kerf_normal.x + v * t.kerf_normal.y, sin * t.kerf_normal.y, t.kerf_width),
            (axis_z + y * sin - axis_z * cos - self.bottom, -cos, t.top_z - self.bottom),
        ] {
            if rate.abs() < 1e-12 {
                if base < -1e-9 || base > extent + 1e-9 { return None; }
            } else {
                let a = -base / rate;
                let b = (extent - base) / rate;
                lo = lo.max(a.min(b));
                hi = hi.min(a.max(b));
                if lo >= hi { return None; }
            }
        }
        Some((lo, hi))
    }
}

#[test]
fn wave19_air_profile_and_invalid_span_cannot_certify_a_bridge() {
    use cam_core::geom::P2;
    let mut tab = cam_core::ops::deburr::TabKeepout {
        from: P2::new(1., 2.), to: P2::new(7., 2.), radius: 0.,
        kerf_normal: P2::new(0., 1.), kerf_width: 3., top_z: -16.,
    };
    let session = super::rotary_tests::bar_in_a_bar();
    let job = session.cam.as_ref().unwrap();
    let bottom = |z| rotary_cut_bottom(job, 0., 1., &[
        Segment::Rapid { to: [1., 2., z] },
        Segment::Feed { to: [7., 2., z], feed: 300., air_reentry: false },
    ], true);
    assert_eq!(bottom(-14.), None);
    let cut = bottom(-18.).unwrap();
    assert!(Bridge::certified(&tab, 0., cut, job.rotary_axis_z()).is_some());
    tab.to = tab.from;
    assert!(Bridge::certified(&tab, 0., cut, job.rotary_axis_z()).is_none());
}

#[test]
fn wave19_retaining_bridge_is_a_finite_rotated_prism() {
    let tab = cam_core::ops::deburr::TabKeepout {
        from: cam_core::geom::P2::new(1., 2.), to: cam_core::geom::P2::new(7., 2.), radius: 0.,
        kerf_normal: cam_core::geom::P2::new(0., 1.), kerf_width: 3., top_z: -4.,
    };
    let bridge = Bridge { tab: &tab, angle: 0., bottom: -9. };
    assert_eq!(bridge.span(4., 3., 0., -10.), Some((4., 9.)));
    assert_eq!(bridge.span(8., 3., 0., -10.), None);
    assert_eq!(bridge.span(4., 6., 0., -10.), None);
    assert_eq!(bridge.span(4., 0., 90., -10.), None);
    let (lo, hi) = bridge.span(4., -3., 90., -10.).unwrap();
    assert!((lo - 5.).abs() < 1e-8 && (hi - 8.).abs() < 1e-8);
}

pub(crate) fn chuck_box(job: &CamJob) -> Option<&solidcraft_doc::cam::CamKeepOut> {
    let left = -job.stock.size[0] / 2.;
    job.setup.keepouts.iter().find(|k| k.kind == "box" && k.name.eq_ignore_ascii_case("chuck")
        && k.min[0] <= left && k.max[0] >= left && k.max[0] < -left
        && k.min[1] <= 0. && k.max[1] >= 0.
        && k.min[2] <= job.rotary_axis_z() && k.max[2] >= job.rotary_axis_z())
}

/// Native, independent sweeps. Never feed a finished projection back into
/// chronological safety checks or credit an intended pocket without motion.
struct RotaryCutSet {
    bins: Vec<Vec<Vec<usize>>>,
    width: f64,
    fields: Vec<(f64, crate::cmd::cam_field::Field)>,
}

impl RotaryCutSet {
    fn new(job: &CamJob, cell: f64, frame: RotaryFrame) -> std::result::Result<Self, String> {
        let shift = job.rotary_axis_z() - frame.axis_z;
        use crate::cmd::cam_field::{Field, Tip};
        let mut fields = Vec::new();
        for index in 0..job.setup.setup_count() {
            let angle = job.setup.index_of(index);
            let mut stock = None;
            for spec in job.setup.operations.iter().filter(|op| usize::from(op.setup) == index) {
                let Some(op) = job.operations.iter().find(|op| op.id == spec.id) else { continue };
                let Some(tool) = job.placement.get(&op.id).and_then(|place| job.tool_for(Some(place.tool))) else {
                    return Err(format!("Missing rotary cutter for {}", op.id));
                };
                // Express the actual posted motion in the verification datum.
                // The chronological replay stays in the original machine frame.
                let mut motion = std::borrow::Cow::Borrowed(op.segments.as_slice());
                if shift != 0. {
                    for segment in motion.to_mut() {
                        let (Segment::Rapid { to } | Segment::Feed { to, .. } | Segment::Arc { to, .. }) = segment;
                        to[2] -= shift;
                    }
                }
                stock.get_or_insert_with(|| StockModel::from_field(Field::at_cell(frame.size, cell)))
                    .cut_operation(&motion, tool.tool.radius(), Tip::of(&tool.tool));
            }
            if let Some(stock) = stock {
                fields.push((angle, stock.into_field()));
            }
        }
        let width = job.stock_envelope()[0];
        let mut set = Self { fields, width, bins: Vec::new() };
        for (_, field) in &set.fields {
            let mut bins = vec![Vec::new(); 256];
            let [cw,ch] = field.cell_size();
            for (i, cut) in field.subcell_capsules.iter().enumerate() {
                let r = cut.radius + cw.hypot(ch);
                let a = set.bin(cut.a[0].min(cut.b[0]) - r);
                let b = set.bin(cut.a[0].max(cut.b[0]) + r);
                for bin in &mut bins[a..=b] { bin.push(i); }
            }
            set.bins.push(bins);
        }
        Ok(set)
    }
    /// Resolve projection stair steps against the native cutter, including the
    /// return index. A chord's guaranteed cylinder is convex. Both ends of
    /// the questioned interval must fit the same sweep, with only the native
    /// cell's lateral uncertainty (no extra axial allowance).
    fn covered(&self, x: f64, y: f64, lo: f64, hi: f64, angle: f64, axis: f64) -> bool {
        for (index, (a, field)) in self.fields.iter().enumerate() {
            let [cw, ch] = field.cell_size();
            let pad = 0.5 * cw.hypot(ch);
            let p = rotate_about_x([x,y,-lo], 0., axis, a-angle);
            let q = rotate_about_x([x,y,-hi], 0., axis, a-angle);
            let bin = self.bin(x);
            for &i in &self.bins[index][bin] {
                let cut = &field.subcell_capsules[i];
                let Some((r, z0, z1)) = cut.guaranteed_cyl() else { continue };
                if -p[2].max(q[2]) < z0 || -p[2].min(q[2]) > z1 { continue; }
                let [ax,ay] = cut.a;
                let dx = cut.b[0]-ax;
                let dy = cut.b[1]-ay;
                let within = |v: f64| {
                    let t = (((x-ax)*dx+(v-ay)*dy)/(dx*dx+dy*dy).max(1e-20)).clamp(0.,1.);
                    (x-ax-t*dx).hypot(v-ay-t*dy) <= r + pad
                };
                if within(p[1]) && within(q[1]) { return true; }
            }
        }
        false
    }

    fn bin(&self, x: f64) -> usize {
        (((x / self.width + 0.5) * 256.) as usize).min(255)
    }

}

pub(super) fn verify_state(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.verify";
    let q: CamVerifyParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let stock = q.stock; // `None` = the job's own blank; `run_verify` reads both the field's box and
    // the blank's section from it, so a caller who overrides the stock is checking that stock.
    let field_size = stock.unwrap_or_else(|| s.cam.as_ref().map_or([1.0; 3], |j| j.stock_envelope()));
    // **The part is read at the accuracy the program was planned at.** A surface pass follows a
    // height map at its own cell, and judging it against a target coarser than that map is judging
    // it against another surface — see [`CamJob::finest_surface_cell`]. An explicit `cell_mm` is
    // still the caller's (and refused if it exceeds `MAX_CELLS`), while an omitted `cell_mm` fits
    // the default inside the 1.5 M-cell (24 MB) field budget and records the coarsened resolution.
    let (cell, coarsened_from) = match q.cell_mm {
        Some(explicit) => (explicit, None),
        None => {
            let wanted = s
                .cam
                .as_ref()
                .and_then(CamJob::finest_surface_cell)
                .map_or(DEFAULT_CELL_MM, |finest| finest.min(DEFAULT_CELL_MM));
            let (mut fitted, _) = fit_field_cell(wanted, field_size);
            if let Some(job) = s.cam.as_ref().filter(|job| job.is_rotary()) {
                fitted = fit_field_cell(fitted, RotaryFrame::verification(job).size).0;
            }
            let coarsened = fitted > wanted;
            (fitted, coarsened.then_some(wanted))
        }
    };
    // The same cell `cam.sim.reset` builds a field at, judged the same way at both ends: a cell
    // this build cannot resolve is refused here rather than silently rounded to a 2 x 2 field and
    // reported back as the cell it used.
    check_field_cell(CMD, cell, field_size)?;
    let limit = usize::try_from(q.limit.unwrap_or(DEFAULT_LIMIT as u64)).unwrap_or(MAX_LIMIT).clamp(1, MAX_LIMIT);
    // **Which program.** A two-sided job is two programs in two frames, and checking the whole job
    // at once judges side B's cuts against side A's map — a clean second program reads as a gouge,
    // which is why posting it needed `force`. Naming the setup checks that program against the part
    // as that setup sees it (the body turned over, for side B).
    let count = s.cam.as_ref().map_or(1, |j| j.setup.setup_count());
    let setup = setup_choice(q.setup.as_deref(), count, CMD)?;
    if q.flex_fail_um.is_some_and(|v| !v.is_finite() || v <= 0.) {
        return Err(bad(CMD, "flex_fail_um must be finite and positive"));
    }
    let mut seen = std::collections::HashSet::new();
    for v in &q.flex_tools {
        if s.cam.as_ref().and_then(|j| j.tool_for(Some(v.tool))).is_none() {
            return Err(bad(CMD, format!("unknown flex tool T{}", v.tool)));
        }
        if !seen.insert(v.tool) {
            return Err(bad(CMD, format!("duplicate flex entry for T{}", v.tool)));
        }
    }
    let mut result = verify_configured(s, cell, stock, limit, setup, 0.0, true, &q.flex_tools, q.flex_fail_um, true)?;
    if let Some(wanted) = coarsened_from {
        result.limits.push(format!(
            "checked at {cell:.3} mm rather than the default {wanted:.3} mm so the {:.1} x {:.1} mm stock fits the \
             {MAX_CELLS}-cell (24 MB) field budget: features narrower than {cell:.3} mm are below this check's resolution",
            field_size[0], field_size[1]
        ));
    }
    to_value(result)
}

/// One resume point: the line an operator's `goto` lands on, and what runs from there.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ResumePoint {
    /// The line number as a text editor counts it, from 1 at the file's first line.
    pub line: u64,
    /// The operation that starts there.
    pub op: String,
    /// The ATC slot its cutter sits in.
    pub slot: i64,
}

/// The resume points of the program one setup posts, read off the rendered text.
///
/// The post writes a `( resume <id> <kind> :: tool <T>, … )` comment immediately before every
/// operation's first move (see `cam_post::model::resume_prefix`), so the index is a scan of the
/// program that will actually be on the card — not a reconstruction of it. An operation whose line
/// is missing is **not** silently dropped: it is returned with `line = 0` so the sheet can say the
/// program has no resume point there, which is a fact about the file worth printing.
pub(crate) fn resume_points(
    job: &CamJob,
    setup: u8,
    air: Option<f64>,
    notes: &[String],
    provenance: Option<&cam_post::Provenance>,
) -> Vec<ResumePoint> {
    let target_setup = if job.is_rotary() { None } else { Some(setup) };
    let Ok(document) = document_of(job, target_setup) else {
        return Vec::new();
    };
    let post_name = job.machine.post.trim().to_ascii_lowercase();
    let mut header = notes.to_vec();
    header.extend(setup_notes(job, setup));
    let Ok(text) = render_document(job, &document, &post_name, air, &header, provenance) else {
        return Vec::new();
    };
    rendered_resume_points(&document, &text)
}

pub(super) fn rendered_resume_points(document: &cam_post::model::Toolpath, text: &str) -> Vec<ResumePoint> {
    let lines: Vec<&str> = text.lines().collect();
    document
        .operations
        .iter()
        .map(|op| {
            let prefix = cam_post::emit::sanitise_comment(&cam_post::model::resume_prefix(&op.id, &op.kind, &op.tool));
            let found = lines.iter().position(|l| l.contains(&prefix)).map(|i| i as u64 + 1).unwrap_or(0);
            ResumePoint { line: found, op: op.id.clone(), slot: op.tool.strip_prefix('T').and_then(|n| n.parse::<i64>().ok()).unwrap_or(0) }
        })
        .collect()
}

/// Two things the profile carries are deliberately **not** pushed into the post, because its own
/// documentation refuses them and the refusal is cited there: the work offset (`G54` is written
/// nowhere by default — every machine-proven file selects its offset out of band) and `G43`,
/// which the controller does not implement at all — a tool length is probed, and the profile's
/// `tool_length.mode` says so.
///
/// Which probing block the profile asks for: `off` posts a plain 3-axis program.
pub(super) fn probe_style(machine: &MachineProfile) -> cam_post::ProbeStyle {
    match machine.probe.style.trim().to_ascii_lowercase().as_str() {
        "prerun" => cam_post::ProbeStyle::Prerun,
        "in_file" | "in-file" => cam_post::ProbeStyle::InFile,
        _ => cam_post::ProbeStyle::None,
    }
}

/// The assembly sweep reads the raster top. A cut through a planner cell's centre
/// can leave a wall at its edge, so use the surviving bands over the whole cell.
/// `field_on` already unions these over every overlapping planner cell. Promote
/// only its sparse overrides, including the deeper bands a later cut can expose.
fn rotary_verification_field(stock: &StockModel, cell_mm: f64) -> crate::cmd::cam_field::Field {
    let mut field = stock.field_on(cell_mm);
    for (cell, bands) in std::mem::take(&mut field.non_disc_intervals) {
        let Some(&(top, bottom)) = bands.first() else { continue };
        field.depth[cell] = top;
        field.material[cell] = 1;
        if let Some(ends) = &mut field.end {
            ends[cell] = bottom;
        }
        if bands.len() > 1 {
            field.split_bands.insert(cell, bands);
        } else {
            field.split_bands.remove(&cell);
        }
    }
    field
}

/// The 4th axis's programs checked one index at a time.
///
/// A height field is a picture of the part taken from straight above. At A90 the machine is above
/// a face that the field cannot see — so verify turns the **part** to the index instead of turning
/// the moves back to A0, and each setup is judged against the face that setup is actually cutting.
/// The findings' operation and move indices are mapped back onto the whole job, so the report
/// names the operation the operator would name.
#[allow(clippy::too_many_arguments)]
pub(super) fn rotary_report(
    inputs: &[crate::cmd::cam_hold::ResolvedToolFlex],
    fail_um: Option<f64>,
    s: &Session,
    job: &CamJob,
    stock: [f64; 3],
    cell_mm: f64,
    limit: usize,
    limits: &mut Vec<String>,
    only: Option<u8>,
    lift: f64,
    unknown: &mut Vec<String>,
) -> cam_verify::Report {
    // An unavailable target disables surface comparison only. Keep the indexed stock,
    // workpiece compliance and measured-tool policy in the same sweep.
    let triangles = s.world_state().map_err(|e| e.to_string()).and_then(|state| {
        let body = state.bodies.iter().find(|b| b.name == job.body)
            .ok_or_else(|| format!("the body `{}` the job machines is not in the design any more, so no cut was compared with the part", job.body))?;
        part_triangles(body, job, cell_mm, job.setup.stock.part_offset)
    }).inspect_err(|why| {
        if !unknown.contains(why) {
            unknown.push(why.clone());
        }
    }).ok();
    let axis_z = job.rotary_axis_z();
    let whole = (only.is_none() || job.setup.setup_count() == 1) && lift == 0. && stock == job.stock_envelope();
    let frame = RotaryFrame::verification(job);
    let shift = axis_z - frame.axis_z;
    let finished = if whole {
        RotaryCutSet::new(job, cell_mm, frame).map_err(|why| unknown.push(why)).ok()
    } else {
        limits.push("Partial rotary check: whole-part coverage was not evaluated".into());
        None
    };
    use crate::cmd::cam_access::{physical_angle, rotary_views};
    let mut scanned = Vec::new();
    let mut merged = cam_verify::Report {
        flex: Vec::new(),
        findings: Vec::new(),
        more: 0,
        warnings: 0,
        failures: 0,
        clearance: Vec::new(),
        moves: 0,
        rapid_moves: 0,
        cells: 0,
        cell_mm: 0.0,
        gouge_moves: 0,
        gouge_cells: 0,
        granular_cells: 0,
        clearance_moves: 0,
        clearance_cells: 0,
        below_table_moves: 0,
        obstacle_moves: 0,
        fixture_moves: 0,
        missed_cells: 0,
        missed_places: 0,
        swept: None,
        ms: 0.0,
    };
    let mut base_moves = 0usize;
    // Replay once through the last setup's predecessors. A lifted program removes
    // nothing, and the job's fields cannot describe a different caller-supplied blank.
    let last = only.unwrap_or_else(|| u8::try_from(job.setup.setup_count().saturating_sub(1)).unwrap_or(u8::MAX));
    let carry = lift <= 0.0 && stock == job.stock_envelope();
    let mut cuts =
        if carry && last > 0 { replay_rotary_cuts_checked(s, job, &job.setup.operations, last, false, false, "cam.verify").0 } else { Vec::new() };
    let mut bridges = Vec::new();
    let chuck = chuck_box(job);
    if whole && job.setup.operations.iter().any(|o| o.tabs.is_some()) {
        let (_, reason) = replay_rotary_cuts_checked(s, job, &job.setup.operations, last, true, true, "cam.verify");
        if let Some(reason) = reason {
            unknown.push(reason);
        } else {
            for spec in &job.setup.operations {
                if spec.setup != last || spec.op != "contour" || spec.side.as_deref() != Some("outside") || spec.tabs.is_none() { continue; }
                let angle = job.setup.index_of(usize::from(spec.setup));
                if let Some(place) = job.placement.get(&spec.id)
                    && let Some(op) = job.operations.iter().find(|o| o.id == spec.id)
                    && let Some(tool) = job.tool_for(Some(place.tool))
                    && let Some(bottom) = rotary_cut_bottom(job, angle, tool.tool.radius(), &op.segments, true)
                {
                    bridges.extend(place.tab_keepouts.iter().filter_map(|tab| Bridge::certified(tab, angle, bottom, axis_z)));
                }
            }
        }
    }
    if whole && last > 0 && (job.setup.index_of(usize::from(last)) - job.setup.index_of(0)).rem_euclid(360.) == 0.
        && bridges.is_empty()
    {
        unknown.push("The return index has no certified outside profile with retaining tabs".into());
    }
    // Never let a named fixture suppress stock over the design. X is
    // invariant under indexing. Use the current body's exact bound.
    let part_min_x = s.world_state().ok().and_then(|state| {
        let body = state.bodies.iter().find(|b| b.name == job.body)?;
        Some(body.body.exact_bounds().ok()?.min.x - job.frame.centre.x)
    }).unwrap_or(f64::NEG_INFINITY);
    let scan = |cuts: &RotaryCutSet, target: &cam_verify::Target, a: f64, setup: u8,
                program: &cam_verify::Program, report: &mut cam_verify::Report| {
        let projected = StockModel::project_in_frame(job, &cuts.fields, a, setup, cell_mm, frame);
        let field = projected.field_on(cell_mm);
        let places = cam_verify::rotary_uncut(target, &field, program, &|i, need| {
            let [x, y] = field.cell_centre(i % field.nx, i / field.nx);
            let mut covered = true;
            projected.for_each_cell_interval(i, |lo, hi| {
                let end = hi.min(need) - cam_verify::MISSED_TOL_MM;
                if end <= lo { return; }
                if x < part_min_x && chuck.is_some_and(|k| x < k.max[0] && y >= k.min[1] && y <= k.max[1]
                    && shift - lo <= k.max[2] && shift - end >= k.min[2]) { return; }
                if bridges.iter().any(|b| b.span(x,y,a,axis_z).is_some_and(|(u,v)| lo >= u + shift && end <= v + shift)) { return; }
                if !cuts.covered(x,y,lo,end,a,frame.axis_z) { covered = false; }
            });
            covered
        });
        for mut place in places {
            place.why = format!("A{a}°: {}", place.why);
            place.op_label = Some(String::new());
            // Component severity for one setup can be advisory for a
            // tool-radius fillet. This is a whole-job residual after
            // every approach and the physical exemptions above.
            place.severity = "failure";
            place.line = 0;
            place.mover = 0;
            report.missed_cells += place.cells;
            report.missed_places += 1;
            report.splice(vec![place.finding()]);
        }
    };
    let mut prior = Vec::new();
    for setup in 0..=last {
        let index = usize::from(setup);
        // Even when checking only one setup, include every earlier cut, never this
        // setup's own or a later one. Keep the original angle until projection.
        if index > 0
            && let Some(cut) = cuts.get_mut(index - 1).and_then(Option::take)
        {
            prior.push((job.setup.index_of(index - 1), cut.into_field()));
        }
        if only.is_some_and(|s| s != setup) {
            continue;
        }
        let a = job.setup.index_of(index);
        let (program, walls) = cam_verify::program_of_setup_at_lift(job, setup, lift);
        let target = triangles.as_ref().and_then(|mesh| {
            let turned: Vec<_> = mesh.iter().map(|t| t.map(|p| rotate_about_x(p, 0.0, axis_z, a))).collect();
            let (target, note) = cam_verify::Target::build(&turned, stock, cell_mm)
                .inspect_err(|why| unknown.push(format!("A{a}°: {why}"))).ok()?;
            let mut target = target.planned_at(job.finest_surface_cell().unwrap_or(cell_mm));
            if let Some(note) = note {
                limits.push(note);
            }
            let local_order: Vec<String> = program.ops.iter().map(|o| o.id.clone()).collect();
            intend_cone_ops(&mut target, job, &local_order, limits);
            Some(target)
        });
        // The machine under the work is the 4th axis, not a table: a chuck and a tailstock, checked
        // by `rotary_checks`, not a bed the blank rests on.
        //
        // **One frame, so the volumes are read as declared — at every index.** `body_for_setup`
        // turns the blank about the axis *inside* the stock frame and the plan emits stock-frame
        // moves; `target` above is that same turn applied to the part's triangles; and a keep-out
        // is declared in the stock frame too (the sheet prints it from the blank's bottom-left
        // corner). Nothing in this loop is in a frame the blank has carried round, so a clamp's
        // numbers are its numbers at A0, A90 and A180 alike — and applying them at **every** index
        // is the fix here: before this the bench was handed over only for `index == 0`, so the A90
        // pass ran against an empty bench and a move into a vise jaw was a pass.
        //
        // (The audit's counter-rotation reading — that a bolted volume has to be turned by −a into
        // the pass's frame — assumes the plan is in the turned blank's frame. It is not: at A90 the
        // raster spans the bar's 20 mm side in stock numbers, which is the side the bar *shows* once
        // it is turned, and the pass sits at the old +Y face's material. A turned volume would be
        // judged 90° from the iron, the very failure the audit set out to prevent. The test that
        // pins this is `a_volume_on_the_bench_is_checked_at_every_index_it_is_placed_in`.)
        let (keepouts, fixtures) = (job.keepouts.clone(), job.fixtures.clone());
        let bench = cam_verify::Bench {
            table_z: None,
            plate: None,
            holes: Vec::new(),
            travel_z: Some(job.machine.envelope.z_check),
            material: job.material.clone(),
            machine: job.machine.id.clone(),
            max_feed_xy: Some(job.machine.feeds.max_feed_xy),
            // The profile publishes no Z clamp (the C1 does not), so the `Option` is passed through
            // as it is: wrapping it in `Some` would claim a clamp the machine never stated.
            max_feed_z: job.machine.feeds.max_feed_z,
            min_rpm: Some(job.machine.spindle.min_rpm),
            max_rpm: Some(job.machine.spindle.max_rpm),
            // The spindle's own rating, read out of the same profile as the clamps above: a cut is
            // priced against the machine the job was planned for, not against a constant here.
            power_w: Some(job.machine.spindle.power_w).filter(|p| p.is_finite() && *p > 0.0),
            keepouts,
            fixtures,
        };
        let physical = carry.then(|| StockModel::carried_from_rotary(job, &prior, a, setup));
        let start = physical.as_ref().map(|stock| rotary_verification_field(stock, cell_mm));
        // Stock and motion are both already in the presented index frame.
        let cfg = cam_verify::FlexSetup {
            walls: &walls,
            setup, tools: inputs, fail_um, stock: physical.as_ref(),
            cantilever: job.setup.rotary.as_ref().is_some_and(|r| !r.tailstock),
            modulus: crate::cmd::cam_plan::axial_modulus(s, &job.material),
        };
        let mut report = cam_verify::verify_flex(&program, stock, cell_mm, target.as_ref(), limit, &bench, false, start.as_ref(), &[], cfg);
        let angle = physical_angle(a);
        if let (Some(cuts), Some(target)) = (&finished, &target)
            && frame.size == stock && shift == 0.
            && !scanned.contains(&angle)
        {
            scanned.push(angle);
            scan(cuts, target, angle, setup, &program, &mut report);
        }
        let map: Vec<usize> = program.ops.iter().map(|o| job.operations.iter().position(|g| g.id == o.id).unwrap_or(0)).collect();
        for f in &mut report.findings {
            f.op = map.get(f.op).copied().unwrap_or(0);
            f.mover += base_moves;
        }
        merged.append_flex(&mut report, base_moves, |i| map.get(i).copied().unwrap_or(i));
        base_moves += program.moves.len();
        merged.findings.extend(report.findings);
        merged.more += report.more;
        merged.warnings += report.warnings;
        merged.failures += report.failures;
        // The clearance is per tool and per index — the same cutter clears a different face by a
        // different amount — so each line carries the index it was measured at.
        merged.clearance.extend(report.clearance.iter().map(|l| format!("A{a:.0}° · {l}")));
        merged.moves += report.moves;
        merged.rapid_moves += report.rapid_moves;
        merged.cells += report.cells;
        merged.cell_mm = merged.cell_mm.max(report.cell_mm);
        merged.gouge_moves += report.gouge_moves;
        merged.gouge_cells += report.gouge_cells;
        merged.granular_cells += report.granular_cells;
        merged.clearance_moves += report.clearance_moves;
        merged.clearance_cells += report.clearance_cells;
        merged.below_table_moves += report.below_table_moves;
        merged.obstacle_moves += report.obstacle_moves;
        merged.fixture_moves += report.fixture_moves;
        merged.missed_cells += report.missed_cells;
        merged.missed_places += report.missed_places;
        // One sentence per setup, each naming its own cells: a band forgiven on side A is not
        // forgiven on side B, and the headers are per setup, so the gate for a setup carries its
        // own note rather than a shared one.
        if merged.swept.is_none() {
            merged.swept = report.swept.clone();
        }
        merged.ms += report.ms;
    }
    // Missing views and views that need a larger datum share one final
    // projection. Never feed this expanded frame into machine safety checks.
    if let (Some(cuts), Some(mesh)) = (&finished, &triangles) {
        for a in rotary_views(job).into_iter().filter(|a| !scanned.contains(a)) {
            let turned: Vec<_> = mesh.iter().map(|t| t.map(|p| {
                let mut q = rotate_about_x(p, 0., axis_z, a);
                q[2] -= shift;
                q
            })).collect();
            match cam_verify::Target::build(&turned, frame.size, cell_mm) {
                Ok((target, note)) => {
                    limits.extend(note);
                    scan(cuts, &target, a, 0, &cam_verify::Program::default(), &mut merged);
                }
                Err(why) => unknown.push(format!("A{a}°: {why}")),
            }
        }
    }
    merged
}

/// The part and the bench a program is judged against, built in one place.
///
/// The part is read out of the design's own triangulation into the height map `cam_verify` sweeps;
/// the bench is the machine profile the job carries and the blank's place on its plate — the
/// table's surface (the blank's underside), the plate's extent, the tapped holes a clamp bolts
/// into, the material's chip-load band, the profile's feed clamps and spindle ceiling, and the
/// job's declared keep-outs.
///
/// It is one function because two programs are judged with it now: the plan, by `cam.verify` and
/// the post's gate, and the **file that was posted from the plan**, by
/// [`crate::cmd::cam_readback`]. Two constructions would be two benches, and a finding that
/// appeared only because the field was built at another cell or the plate was placed at another
/// corner is exactly the kind of false difference that teaches an operator to ignore the check.
pub(crate) struct Judgement {
    pub target: Option<cam_verify::Target>,
    pub bench: cam_verify::Bench,
    /// The plate's size, mm, for the reply's own words.
    pub plate: [f64; 2],
    /// The part's triangles in this setup's stock frame, when the target could be built from them.
    /// Kept so the undercut scan reads **the same tessellation** the target was rasterised from,
    /// rather than triangulating the body a second time.
    pub part: Option<Vec<[[f64; 3]; 3]>>,
}

pub(super) fn judgement(
    s: &Session,
    job: &CamJob,
    stock: [f64; 3],
    cell_mm: f64,
    setup: Option<u8>,
    // The operation ids of the program about to be judged, in its own order: what a finding's `op`
    // indexes, and so what a declaration must be keyed by (see [`intend_cone_ops`]).
    order: &[String],
    unknown: &mut Vec<String>,
    limits: &mut Vec<String>,
) -> Judgement {
    let mut target: Option<cam_verify::Target> = None;
    let mut part: Option<Vec<[[f64; 3]; 3]>> = None;
    // **The part as the program being judged meets it.** A flip job's second setup is cut from
    // the other side of the blank: its moves are written in the frame the blank has after the
    // turn, so judging them against the part as the first setup left it reads every legitimate
    // cut as a gouge — 201 862 of them on E13g's release cut. The part is turned the same way
    // `body_for_setup` turns it for planning, and its place in the blank turns with it
    // ([`part_offset_of`]).
    let site = setup.filter(|_| !job.is_rotary()).unwrap_or(0);
    let body = if site > 0 {
        match crate::cmd::cam_flip::flipped_body(s, job, "cam.verify") {
            Ok(b) => Some(b),
            Err(e) => {
                unknown.push(e.to_string());
                None
            }
        }
    } else {
        s.world_state().ok().and_then(|st| st.bodies.iter().find(|b| b.name == job.body).cloned())
    };
    if site > 0 {
        limits.push(
            "this is the second setup: the part is judged turned over as the flip leaves it, in the frame the second \
             program is written in — the keep-outs and fixtures are read in the first setup's frame, and a clamp that \
             moved for the second one is not re-declared here"
                .to_string(),
        );
    }
    match body {
        None => {
            if site == 0 {
                unknown.push(format!("the body `{}` the job machines is not in the design any more, so no cut was compared with the part", job.body));
            }
        }
        Some(body) => match part_target(&body, job, cell_mm, part_offset_of(job, site), limits) {
            Ok((mut t, tris)) => {
                intend_cone_ops(&mut t, job, order, limits);
                target = Some(t);
                part = Some(tris);
            }
            Err(why) => unknown.push(why),
        },
    }
    let [bx, by] = job.blank.centre;
    let plate = job.machine.plate();
    let bench = cam_verify::Bench {
        table_z: Some(-stock[2]),
        plate: Some([-bx, -by, plate[0] - bx, plate[1] - by]),
        holes: job.machine.bed.holes.iter().map(|h| cam_verify::Hole { id: h.id.clone(), x: h.x - bx, y: h.y - by, d: h.d }).collect(),
        travel_z: Some(job.machine.envelope.z_check),
        material: job.material.clone(),
        // The machine the program runs on, by id, and the four numbers a spindle or a feed can
        // break: its feed clamps and its spindle's ceiling. Read out of the profile the job carries
        // rather than repeated here, so a finding cites the same file the plan was made for.
        machine: job.machine.id.clone(),
        max_feed_xy: Some(job.machine.feeds.max_feed_xy),
        max_feed_z: job.machine.feeds.max_feed_z,
        min_rpm: Some(job.machine.spindle.min_rpm),
        max_rpm: Some(job.machine.spindle.max_rpm),
        // The spindle's rating, from the profile the job carries: the power check prices a cut
        // against the machine it was planned for, and a profile that states none is not guessed at.
        power_w: Some(job.machine.spindle.power_w).filter(|p| p.is_finite() && *p > 0.0),
        // The volumes the program must not enter, exactly as the planner routed around them: the
        // same resolved list, read in the frame they were declared in, so a move the planner
        // cleared and a move the check judges are held to one bench.
        keepouts: job.keepouts.clone(),
        // The fixtures the setup declares, on the bench the check sweeps against: a job that
        // declares none passes an empty list, and its check is the check it always was.
        fixtures: job.fixtures.clone(),
    };
    Judgement { target, bench, plate, part }
}

/// **Material the height field cannot hold, reported rather than assumed away.**
///
/// A `cam.verify` target is a height field: one top and one bottom per column, which is the right
/// model for a 2.5-D job and the wrong one for a sideways groove. Before this, such a groove was
/// neither simulated nor named — the preview showed a solid wall and the plan believed it — so an
/// operator could post a program that could not make the part and hear nothing about it.
///
/// This runs [`machinability::hidden_regions`] over **the very triangles the target was built
/// from** (one tessellation, so the finding and the judgement cannot disagree about the surface),
/// and turns every run of columns holding material under a void into a finding with a name, the
/// area, the depth of its roof and the thickness of the band it hides.
///
/// It is a **warning**, and that is a decision rather than an oversight: an undercut cannot be
/// removed by the program a 3-axis job can write, so refusing every post that contains one would
/// refuse jobs whose groove is cut by hand afterwards, or on the fourth axis in another setup —
/// and a check operators learn to force is a check that stops catching the real thing. What is not
/// negotiable is silence: the finding is in `findings` with `severity: warning`, and `limits` says
/// what the scan walked and what it cost on every check.
///
/// The scan is the price of the honesty and it is measured, not estimated: `scan.ms` over
/// `scan.columns` columns is printed in `limits`, so an operator — or the next card that considers
/// a volumetric model — can weigh it against the verdict it buys.
fn add_undercuts(report: &mut cam_verify::Report, triangles: &[[[f64; 3]; 3]], cell_mm: f64, limits: &mut Vec<String>, frame_note: &str) {
    let Some(scan) = super::machinability::hidden_regions(triangles, cell_mm) else {
        limits.push(
            "the undercut scan was not made: the part's own box is smaller than one cell, so there are no columns to read — a \
             sideways groove in it would be neither simulated nor reported"
                .to_string(),
        );
        return;
    };
    let named = scan.regions.len();
    let listed = named.min(MAX_UNDERCUTS);
    let mut found: Vec<cam_verify::Finding> = Vec::new();
    for (n, r) in scan.regions.iter().take(listed).enumerate() {
        found.push(cam_verify::Finding {
            op_name: None,
            kind: "undercut",
            severity: "warning",
            op: 0,
            mover: 0,
            at: [r.x, r.y, r.ceiling],
            into: r.thickness(),
            obstacle: None,
            fixture: None,
            part: None,
            line: 0,
            why: format!(
                "undercut-{}: {:.2} mm² of the part sits under a void — its roof {:.2} mm below the stock top, the band it hides {:.2} mm \
                 thick and its underside {:.2} mm down — and the height map this program is planned and judged on holds one top per column, \
                 so no pass in the program is planned to take it off",
                n + 1,
                r.area_mm2,
                r.roof_depth(),
                r.thickness(),
                -r.floor
            ),
            fix: "cut it in a setup that shows the opening — turn the part over, or index it on the fourth axis, and plan a pass on the \
                  face the groove opens through; from above, a flat, ball, cone or drill profile has no reach into material its own shank \
                  cannot follow, and a T-slot or lollipop cutter that could needs a side-entry move this planner does not write"
                .to_string(),
        });
    }
    // The count of undercut places past the list is added with the rest of the scan's tally below.
    // **The silhouette class, on the same scan.** A re-entrant wall — a shelf, a ledge, a dovetail
    // in profile — holds exactly one band per column, so the runs above cannot see it; what makes
    // it an undercut is that its own face points down over air with the part's material above it.
    // Named with the same `undercut-N` scheme and numbered on from the banded places, because they
    // are one class of fact to the operator even though two readers found them.
    let over_named = scan.overhangs.len();
    let over_listed = over_named.min(MAX_UNDERCUTS);
    for (n, r) in scan.overhangs.iter().take(over_listed).enumerate() {
        found.push(cam_verify::Finding {
            op_name: None,
            kind: "undercut",
            severity: "warning",
            op: 0,
            mover: 0,
            at: [r.x, r.y, r.z],
            into: 0.0,
            obstacle: None,
            fixture: None,
            part: None,
            line: 0,
            why: format!(
                "undercut-{}: {:.2} mm² of the part faces down over open air — that face {:.2} mm below the stock top, with the part's own \
                 material above it — so a cutter dropping from above meets the part before it can reach it, and no pass in the program is \
                 planned to reach under",
                named + n + 1,
                r.area_mm2,
                r.depth()
            ),
            fix: "cut it in a setup that shows the opening — turn the part over, or index it on the fourth axis, and plan a pass on the \
                  face it exposes; from above, no flat, ball, cone or drill profile can get under material it has to cut through first, \
                  and a T-slot or lollipop cutter that could needs a side-entry move this planner does not write"
                .to_string(),
        });
    }
    // **`warnings` and `more` must describe one population.** `more` counts every finding past the
    // list — the undercut places past `MAX_UNDERCUTS` included — so `warnings` has to count every
    // undercut found, not only the ones spliced into the reply. Counting only the listed ones made
    // the two tallies disagree by the unlisted undercuts, and the post gate's count then read that
    // difference as failures nobody had listed: on the cover lid's side B, 3 places under a void and
    // 14 re-entrant faces were reported as 11 warnings with 6 counted only in `more`, and the gate
    // refused a program whose every failure was accepted.
    //
    // Both numbers now go through the report's own doors (one per finding listed, one per finding it
    // could not list), so no splice can move the list without moving the tallies with it.
    let tally = undercut_tally(named, over_named);
    // Every undercut found is either printed or counted past the list: the two tallies together are
    // the whole population this scan contributes.
    debug_assert_eq!(tally.found, found.len().saturating_add(tally.more), "an undercut is neither listed nor counted");
    report.conceal("warning", tally.more);
    report.splice(found);
    let frame = if frame_note.is_empty() { String::new() } else { format!(" ({frame_note})") };
    limits.push(format!(
        "the undercut scan is made on this part at {:.3} mm{frame} — {} columns of its own tessellation walked in {:.0} ms{} — and every run of \
         columns holding material under a void, and every run of faces whose underside is over open air with the part's own material above \
         it (a shelf, a ledge, a dovetail in profile), is reported by name, area and depth: a height field cannot cut one and this check \
         does not pretend it can, so {} place{} under a void and {} re-entrant face{} {} reported as {} warning{}{}",
        scan.cell_mm,
        scan.columns,
        scan.ms,
        if scan.cell_mm > cell_mm + 1e-9 { ", coarsened from the cell asked for so the column count stays sane" } else { "" },
        named,
        if named == 1 { "" } else { "s" },
        over_named,
        if over_named == 1 { "" } else { "s" },
        if named + over_named == 1 { "was" } else { "were" },
        listed + over_listed,
        if listed + over_listed == 1 { "" } else { "s" },
        if named + over_named > listed + over_listed {
            format!(", the {} largest named and the rest counted", listed + over_listed)
        } else {
            String::new()
        }
    ));
}

/// How many undercut places one check lists. Few enough to read; the count of the rest rides in
/// the finding's own `why` line through `more`.
const MAX_UNDERCUTS: usize = 8;

/// The three counts one undercut scan contributes to a reply.
struct UndercutTally {
    /// Every undercut the scan found, both classes together: the number `warnings` must rise by.
    found: usize,
    /// Every one that rides past the reply's list: the number `more` must rise by.
    more: usize,
}

/// **One function decides both numbers**, because they are read against each other: the post gate
/// subtracts a reply's `warnings` from its findings to learn how many failures the list could not
/// carry, so a `more` that counts the unlisted undercuts beside a `warnings` that counts only the
/// listed ones reads as failures that were never found.
fn undercut_tally(regions: usize, overhangs: usize) -> UndercutTally {
    let listed = regions.min(MAX_UNDERCUTS) + overhangs.min(MAX_UNDERCUTS);
    let found = regions + overhangs;
    UndercutTally { found, more: found.saturating_sub(listed) }
}

#[cfg(test)]
mod report_tally_tests {
    use super::cam_verify::{Finding, Report};

    /// A report with an empty list and no tally, ready to be filled through its own doors.
    fn report() -> Report {
        Report {
            flex: Vec::new(),
            findings: Vec::new(),
            more: 0,
            warnings: 0,
            failures: 0,
            clearance: Vec::new(),
            moves: 0,
            rapid_moves: 0,
            cells: 0,
            cell_mm: 0.0,
            gouge_moves: 0,
            gouge_cells: 0,
            granular_cells: 0,
            clearance_moves: 0,
            clearance_cells: 0,
            below_table_moves: 0,
            obstacle_moves: 0,
            fixture_moves: 0,
            missed_cells: 0,
            missed_places: 0,
            swept: None,
            ms: 0.0,
        }
    }

    fn finding(severity: &'static str) -> Finding {
        Finding {
            kind: "missed_material",
            severity,
            op: 0,
            op_name: None,
            mover: 0,
            at: [0.0; 3],
            into: 1.0,
            obstacle: None,
            fixture: None,
            part: None,
            line: 0,
            why: String::new(),
            fix: String::new(),
        }
    }

    /// **A finding spliced in after the cut is counted with the list it joins.** The refusal quoted
    /// its number off `warnings` and the list's length; a warning that arrived without raising
    /// `warnings` read as a failure nobody had listed (`t_eab3fe5a`).
    #[test]
    fn a_spliced_finding_is_counted_in_the_tally_of_its_own_severity() {
        let mut r = report();
        r.splice(vec![finding("failure"), finding("warning")]);
        assert_eq!(r.failures, 1);
        assert_eq!(r.warnings, 1);
        assert!(r.accounted(), "one failure and one warning, both listed");
        // Three findings the scan listed none of: they ride in `more`, counted by severity.
        r.conceal("warning", 3);
        assert_eq!(r.warnings, 4);
        assert_eq!(r.more, 3);
        assert!(r.accounted(), "the concealed warnings are in the population too");
        r.conceal("failure", 2);
        assert_eq!(r.failures, 3);
        assert!(r.accounted());
    }

    /// The invariant is what makes the gate's count trustworthy: the list plus its overflow is every
    /// finding the check found, and the two severity tallies are all of them.
    #[test]
    fn a_report_leaves_with_its_population_accounted() {
        let mut r = report();
        r.splice(vec![finding("failure"); 2]);
        r.conceal("warning", 619);
        r.conceal("failure", 737);
        assert!(r.accounted());
        let listed_failures = r.findings.iter().filter(|f| f.severity == "failure").count();
        assert_eq!(listed_failures + r.more, r.failures + r.warnings, "the list plus its overflow is every finding found");
    }
}

#[cfg(test)]
mod undercut_tally_tests {
    use super::{undercut_tally, MAX_UNDERCUTS};

    /// The cover lid's side B, measured 2026-11-23: 3 places under a void and 14 re-entrant faces
    /// were reported as 11 warnings, and the 6 the list could not carry went into `more` alone —
    /// which `unlisted_failures` read as 6 failures nobody had listed.
    #[test]
    fn every_undercut_rides_in_both_tallies() {
        let t = undercut_tally(3, 14);
        assert_eq!(t.found, 17, "all seventeen undercuts are warnings");
        assert_eq!(t.more, 6, "the fourteen faces past the list of eight ride in `more`");
        assert_eq!(undercut_tally(3, 4).more, 0, "a scan under the cap hides nothing");
        assert_eq!(undercut_tally(0, 0).found, 0);
        assert_eq!(undercut_tally(9, 0).more, 9 - MAX_UNDERCUTS);
        assert!(t.found >= t.more, "what rides past the list is part of what was found");
    }
}

/// **Teach the part what its own lettering and breaking operations are meant to take off.**
///
/// The target is read out of the design solid, and a groove, a carve or an edge break is material
/// the drawing removes but does not model — so on a lettering job every correct pass reads as a
/// gouge of the plate it is cut into (194 of them on `HI` at 0.6 mm). The plan knows better: a
/// cone's depth is its own arithmetic, not a number typed by the operator, so the surface each of
/// those operations leaves is declared on the target here and the check holds **that operation's**
/// moves to it ([`cam_verify::Target::intend_along`], [`cam_verify::Target::intend_region`]).
///
/// Only the three cone operations are declared. Every other operation cuts to the part's own
/// surface, which is what the target already holds, and a cut of theirs below it is a gouge exactly
/// as it always was. The cutter's numbers are read from the job — the same `Tool` the plan was made
/// with — so the declaration cannot disagree with the program it describes.
///
/// What was declared is said in `limits`, per operation and with its numbers: an operator reading a
/// clean verdict has to be able to see which cuts were excused and down to what.
///
/// **`order` is the program's own operation list**, the one `VerifyMove::op` indexes and the one a
/// finding names — not the job's. They are two different lists the moment a job has more than one
/// setup: `cam.verify {setup: "b"}` checks the *second* program, whose rows are numbered from 0 in
/// it, while they sit after every side-A row in `job.operations`. Declaring a groove at the job's
/// position and then judging a move by its program position hands that groove to whichever row
/// happens to hold that number — and takes it away from the row that declared it, whose own
/// correct cut then reads as a gouge. Which row is blamed then changed when an unrelated row was
/// removed, because a removal renumbers both lists. Passing the program's own order is what makes a
/// declaration belong to its operation and only its operation.
fn intend_cone_ops(target: &mut cam_verify::Target, job: &CamJob, order: &[String], limits: &mut Vec<String>) {
    for (index, id) in order.iter().enumerate() {
        let Some(op) = job.operations.iter().find(|o| &o.id == id) else { continue };
        let Some(place) = job.placement.get(&op.id) else { continue };
        let Some(tool) = job.tool_for(Some(place.tool)) else { continue };
        // **The depth the plan itself reaches**: the deepest Z any segment of this operation
        // commands. A cone's depth is derived rather than typed (`(width/2 − tip_radius)/tan(α/2)`
        // for an engrave, the region's own width for a carve, the break relation for a deburr), so
        // reading it off the plan is what makes this the same number the planner cut to.
        let depth = -op.min_z();
        if !(depth.is_finite() && depth > 0.0) {
            continue;
        }
        let profile = match tool.tool.half_angle() {
            Some(half) if tool.tool.is_cone() => {
                let tan = half.tan();
                if !(tan.is_finite() && tan > 1e-9) {
                    continue;
                }
                cam_verify::Profile::Cone { tip_r: tool.tool.tip_radius(), cot: 1.0 / tan, radius: tool.tool.radius() }
            }
            _ if tool.shape == "ball" => cam_verify::Profile::Ball { r: tool.tool.radius() },
            // A flat or a drill is not what any of these three operations is planned with, and a
            // cone with no angle has no flank to derive a surface from: no declaration, and the
            // gouge check judges the moves against the part as it always did.
            _ => continue,
        };
        match op.kind {
            OpType::Engrave => {
                // The planner runs the cutter's centre `tip_radius` *inside* the drawn line (so the
                // groove's outer wall is the line), and its own cut is that centre line swept by
                // the cone: the declaration is the same inset, swept by the same flank.
                let eroded = place.area.erode(profile.tip_radius());
                let axis = if eroded.is_empty() { place.area.clone() } else { eroded };
                if axis.is_empty() {
                    continue;
                }
                let loops = axis.loops().len();
                target.intend_along(index, axis.loops(), profile, depth);
                let width = 2.0 * tool.tool.half_width_at(depth).unwrap_or(profile.tip_radius());
                limits.push(format!(
                    "`{}` is an engraving, so the check is told the groove its own plan cuts: {width:.3} mm wide and {depth:.3} mm deep \
                     along {loops} loop(s) of its region. A cut inside that groove down to its own floor is the drawing — the drawn line is not \
                     a face the part carries — and a cut below the floor is still a gouge",
                    op.id
                ));
            }
            OpType::VCarve => {
                let (cells, step) = target.intend_region(index, &place.area, profile, depth);
                if cells == 0 {
                    continue;
                }
                limits.push(format!(
                    "`{}` is a V-carve, so the check is told the surface its own plan leaves: (R − tip_radius) / tan(α/2) at every cell of \
                     its region, capped at the {depth:.3} mm its widest pass reaches. The cone meeting the letters' own walls is the drawing; \
                     a cut below that surface is still a gouge",
                    op.id
                ));
                if step > 1 {
                    limits.push(format!(
                        "that carve's own depth was measured every {step} cells rather than at every one: its region and its drawing are too \
                         large to measure at the map's own cell inside one check, so a cell's allowed depth is its neighbour's within {step} cells"
                    ));
                }
            }
            OpType::Deburr => {
                let spec_width = job
                    .setup
                    .operations
                    .iter()
                    .find(|s| s.id == op.id)
                    .and_then(|s| s.width);
                let mut loops = 0usize;
                for e in &place.edges {
                    if e.rim.len() < 3 {
                        continue;
                    }
                    // Independent verification (Finding 1): compute the allowed bevel strictly
                    // from the CAD/as-cut rim, explicit material side, and requested break width —
                    // NEVER by calling `deburr::offset_rim_for`, so an outward-offset hole deburr
                    // or inward-offset outer deburr is immediately caught as a `gouge`.
                    let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
                    let material_inside = !is_hole;
                    let width = spec_width
                        .unwrap_or_else(|| 2.0 * tool.tool.half_width_at(depth).unwrap_or(profile.tip_radius()));
                    let top_leg = (width / 2.0).max(1e-6);
                    let wall_leg = if tool.tool.is_cone() {
                        tool.tool.half_angle().map_or(depth, |h| top_leg / h.tan().max(1e-6))
                    } else {
                        tool.tool.edge_break_depth(width).unwrap_or(depth)
                    };
                    let rims = cam_core::ops::deburr::filleted_rims_for(&e.rim, is_hole, e.prior_cutter_radius);
                    for rim in rims {
                        if rim.len() >= 3 {
                            target.intend_bevel(index, place.deburr_coverage.get(&e.id), &rim, material_inside, e.above, top_leg, wall_leg, profile);
                            loops += 1;
                        }
                    }
                }
                if loops == 0 {
                    continue;
                }
                limits.push(format!(
                    "`{}` is a deburr, so the check is told the break its own plan takes off: {loops} rim(s), {depth:.3} mm deep and \
                     {:.3} mm across the corner. The band its flank cuts is the pass working — the design carries that corner square — \
                     and a cut below the break is still a gouge",
                    op.id,
                    spec_width.unwrap_or_else(|| 2.0 * tool.tool.half_width_at(depth).unwrap_or(profile.tip_radius()))
                ));
            }
            _ => {}
        }
    }
    // Said once, when anything was declared, because the verdict is read by an operator who has to
    // know that a clean gouge result is one that was told what the drawing removes.
    if target.declared_operations() > 0 {
        limits.push(
            "a cut is judged against the surface its own operation's plan leaves where that operation declared one (an engraving's groove, a \
             V-carve's region, a deburr's break), and against the part's own surface everywhere else: the design does not model the material \
             those passes remove, so without the declaration every correct one of their moves would read as a gouge"
                .to_string(),
        );
    }
}

/// **Every depth one skip's refusal stands for**, as the `DeclinedLevel` rows the uncut check joins
/// against (t_d206004d).
///
/// The skip quotes the ground its own words are about — for a mouth refused as a tapered wall that
/// is the wall's foot, and the void under the mouth's centre carries on to `opens_to_mm`, which is
/// where `cam.verify` prices the material still standing in the bore. One refusal, two honest
/// depths, so the check finds the plan's own sentence for a place at either of them instead of
/// charging the nearest passing row for ground it was never planned to cross.
fn declined_levels(skip: &solidcraft_doc::cam::CamSkip) -> Vec<cam_verify::DeclinedLevel> {
    let mut out: Vec<cam_verify::DeclinedLevel> = Vec::new();
    for depth in [skip.depth_mm, skip.opens_to_mm].into_iter().flatten() {
        out.push(cam_verify::DeclinedLevel {
            depth_mm: depth,
            why: skip.why.clone(),
            kind: skip.kind.clone(),
            label: skip.feature.clone(),
            // Both depths of one refusal stand for the same loop, so both carry its footprint: a
            // place at the foot and a place in the bore are the same mouth's (t_c271aceb).
            footprint: skip.footprint,
            ambiguous: false,
            // The plan's own measurement of the ground this refusal stands for, when it wrote one:
            // the check's fit test runs on its own grid, and a cell cannot settle a passage
            // narrower than the narrowest mill by less than a cell (t_67ec2a83).
            width_mm: skip.width_mm,
        });
    }
    out
}

/// The one check a program is held to before it is posted: [`cam_verify`] run on this session's
/// job, with the part read out of the design's own geometry and the bench out of the machine
/// profile.
///
/// The part's triangles are taken from the body the job was planned on, in the job's own stock
/// frame, and become a height map over the same grid the simulation sweeps. The bench — the
/// table's surface (the blank's underside), the plate the profile publishes, the holes a clamp
/// bolts into, and the blank's material — is what the table, clamp and chip-load checks need, and
/// every one of them is stated in `limits` so the reply never implies a check it did not run. A
/// design that has changed since the job was planned, a part that cannot be triangulated and a
/// cutter smaller than a cell are all reported in `unknown` rather than passed over: `UNKNOWN` is
/// a verdict this check gives on purpose.
///
/// On a rotary job the field is rebuilt per index and the part is turned to meet it: see
/// [`rotary_report`].
/// One program, or one setup's program: `setup` narrows the check to the moves the program being
/// posted actually contains, so a post of side A is not refused for something only side B does.
/// A rotary job keeps its per-index sweep either way (a height map cannot hold a wall).
///
/// `lift` is the **air cut** the caller is about to write, mm: every move is judged at the height
/// the file commands (`Z + lift`), which is the only way a verdict can describe the file — posting
/// an air cut of a program the check refuses must not be refused for the cut the air cut is a
/// rehearsal of. `0.0` is the program that cuts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct VerifyCacheKey {
    mounts: Vec<(i64, u64, bool, bool, u64, u64)>,
    fail_bits: Option<u64>,
    revision: u64,
    doc_writes: u64,
    ops: Vec<(String, usize)>,
    rotary_job: Option<String>,
    declines: usize,
    cell_bits: u64,
    stock_bits: [u64; 3],
    limit: usize,
    setup: Option<u8>,
    lift_bits: u64,
    measure_deburr: bool,
}

pub(crate) fn run_verify(s: &Session, cell_mm: f64, stock: Option<[f64; 3]>, limit: usize, setup: Option<u8>, lift: f64) -> Result<CamVerifyResult> {
    run_verify_ex(s, cell_mm, stock, limit, setup, lift, true)
}

pub(crate) fn run_verify_ex(s: &Session, cell_mm: f64, stock: Option<[f64; 3]>, limit: usize, setup: Option<u8>, lift: f64, measure_deburr: bool) -> Result<CamVerifyResult> {
    verify_configured(s, cell_mm, stock, limit, setup, lift, measure_deburr, &[], None, true)
}

// Settlement runs every verification check but consumes no public access
// report. Its partial reply must never escape via the public cache.
pub(super) fn verify_settlement(s: &Session, cell: f64, side: u8) -> Result<CamVerifyResult> {
    verify_configured(s, cell, None, cam_verify::NO_LIMIT, Some(side), 0.0, false, &[], None, false)
}

// Validate the placement and registration with the standard carry first.
// For micro-machining replay the actual program at verification resolution,
// just as sides_meet does. Upsampling the planning field can put material
// back around a through bore, especially at a conical exit.
pub(super) fn verification_carry(s: &Session, job: &CamJob, side: u8, stock: [f64; 3], cell: f64, cmd: &'static str) -> Result<StockModel> {
    let planned = crate::cmd::cam::start_stock(s, job, side, cmd)?;
    if side != 1 || job.micro_cell().is_none() || stock != job.stock.size {
        return Ok(planned);
    }
    let (moves, ..) = super::sim::timed_moves_of(job, Some(0));
    let blank = crate::cmd::cam_field::Field::at_cell(stock, cell);
    let cut = crate::cmd::cam_field::build(&moves, &blank, f64::INFINITY).grid;
    StockModel::carried_from_cut(&cut, &job.frame, stock[2], job.setup.placement(1).mirrors_y(), side)
        .ok_or_else(|| bad(cmd, "could not carry Side A's simulated stock into Side B"))
}

#[allow(clippy::too_many_arguments)]
fn verify_configured(s: &Session, cell_mm: f64, stock: Option<[f64; 3]>, limit: usize, setup: Option<u8>,
    lift: f64, measure_deburr: bool, inputs: &[crate::schema::cam::CamFlexTool], threshold: Option<f64>, public: bool) -> Result<CamVerifyResult> {
    const CMD: &str = "cam.verify";
    let started = std::time::Instant::now();
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(CMD, "there is no CAM job to check: create one with `cam.job.create`"));
    };
    let blank = stock.unwrap_or(job.stock.size);
    let stock = stock.unwrap_or_else(|| job.stock_envelope());
    if stock.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(bad(CMD, format!("stock must be three positive sizes in millimetres, not {stock:?}")));
    }
    // A small override changes the simulation, never the inventory grid.
    // Check here too for non-command callers such as planning and posting.
    if job.is_rotary() {
        check_field_cell(CMD, cell_mm, RotaryFrame::verification(job).size)?;
    }
    let cacheable = public && inputs.is_empty() && threshold.is_none();
    let fail_um = threshold.or(job.setup.flex_fail_um);
    let mounts = job.tools.iter().map(|t| {
        let Some(runtime) = inputs.iter().find(|v| v.tool == t.number) else {
            return Ok(t.flex);
        };
        crate::cmd::cam_hold::ResolvedToolFlex::resolve(
            &t.calibration, Some(runtime), job.machine.spindle.holder_compliance_um_per_n, t.tool.flute_length, t.overall_length,
        ).map_err(|why| bad(CMD, format!("T{}: {why}", t.number)))
    }).collect::<Result<Vec<_>>>()?;
    if job.operations.is_empty() {
        return Err(bad(CMD, "the CAM job has no toolpath to check: add one with `cam.toolpath.add`"));
    }
    let cache_key = VerifyCacheKey {
        mounts: mounts.iter().map(|m| (m.tool, m.length.to_bits(), m.measured, m.hss, m.core.to_bits(), m.holder.to_bits())).collect(),
        fail_bits: fail_um.map(f64::to_bits),
        revision: s.revision,
        doc_writes: s.doc_writes,
        ops: job.operations.iter().map(|o| (o.id.clone(), o.segments.len())).collect(),
        rotary_job: (cacheable && job.is_rotary()).then(|| crate::cmd::cam_plan::job_fingerprint(s)),
        declines: job.rebuild_declines.len(),
        cell_bits: cell_mm.to_bits(),
        stock_bits: [stock[0].to_bits(), stock[1].to_bits(), stock[2].to_bits()],
        limit,
        setup,
        lift_bits: lift.to_bits(),
        measure_deburr,
    };
    if cacheable && let Ok(cache) = job.verify_cache.lock()
        && let Some((_, hit)) = cache.iter().find(|(k, _)| *k == cache_key)
    {
        return Ok(hit.clone());
    }
    let mut unknown: Vec<String> = Vec::new();
    let mut limits: Vec<String> = Vec::new();
    // **Each side in its own material frame.** A two-sided job is two programs written in two
    // frames: side B's moves are in the blank as it lies after the turn. Judging them against side
    // A's map — which is what a whole-job check that built one program from both setups did —
    // manufactured 54,533 phantom gouges on the operator's lid. A failure count like that teaches
    // an operator to force past the real findings, which is worse than having no check at all. So a
    // whole-job check of a flat multi-setup job is the **union of its setups**, each judged in the
    // frame it was planned in, and the reply says so.
    let count = job.setup.setup_count();
    let every_setup = !job.is_rotary() && setup.is_none() && count > 1;
    // Set by whichever branch below runs; a plain declaration keeps the compiler from warning that
    // the empty vector was never read.
    let op_ids: Vec<String>;
    let tools: Vec<cam_verify::ToolDims>;
    let have_spindle: bool;
    let plate: [f64; 2];
    let target_cell: Option<f64>;
    let triangles: usize;
    let mut report = if every_setup {
        limits.push(format!(
            "the whole job is checked one setup at a time: this is {count} programs written in {count} frames, and a side's cuts judged \
             against the other side's map are phantom gouges rather than defects. Each setup is judged against the part as that side sees it \
             (the blank turned over, for side B) on the stock that setup starts from, and this verdict is the worst of them"
        ));
        let merged = verify_every_setup(&mounts, fail_um, s, job, stock, cell_mm, limit, lift, &mut unknown, &mut limits)?;
        op_ids = merged.op_ids;
        tools = merged.tools;
        have_spindle = merged.spindle;
        plate = merged.plate;
        target_cell = merged.target_cell;
        triangles = merged.triangles;
        merged.report
    } else {
        // **The program first, then the map it is judged on.** The check declares each cone
        // operation's own surface on the target, and a declaration is keyed by the operation's
        // position **in this program** — the list a finding names. Building the program first is
        // what lets the map be told that list, so a two-setup job's second program is not declared
        // against side A's row numbers (see `intend_cone_ops`).
        let air = (lift > 0.0).then_some(lift);
        let program = {
            // The lines of the file this program will be posted as: a finding that names a line is a
            // finding the operator can open. Rendering it here costs one pass over the program, and a
            // job too broken to render simply gets no lines (`program_of_setup_lines` keeps 0). For an
            // air cut the file rendered is the lifted one, so the lines are the lifted file's too.
            let provenance = super::post::provenance_of(s, job, if lift > 0.0 { cam_post::Role::DryRun { lift_mm: lift } } else { cam_post::Role::Cut });
            let lines = move_lines(job, setup, air, Some(&provenance));
            cam_verify::program_of_setup_lines(job, setup, lines.as_ref(), lift)
        };
        op_ids = program.ops.iter().map(|o| o.id.clone()).collect();
        let Judgement { target, bench, plate: bed, part, .. } = judgement(s, job, stock, cell_mm, setup, &op_ids, &mut unknown, &mut limits);
        plate = bed;
        target_cell = target.as_ref().map(|t| t.cell_mm);
        triangles = target.as_ref().map_or(0, |t| t.up_faces + t.down_faces);
        // The cell the program was planned on, as the target carries it: what bounds the one-cell
        // excuse, and what the limit line below says out loud when any cell is excused.
        let plan_cell_mm = target.as_ref().and_then(|t| t.plan_cell_mm).unwrap_or(cell_mm);
        tools = program.tools.clone();
        have_spindle = program.spindle.is_some();
        // **The stock this program starts from.** Setup A is the blank. A later setup is the block the
        // setup before it left, turned over — and the check is made on that block, not on a second
        // blank: a field built from the blank reports every opening the other side took as material
        // still standing, which is a refusal about a hole that is open through the plate in the
        // operator's hand. A flip that cannot be resolved is a refusal here too, never a fallback.
        let start = match setup.unwrap_or(0) {
            0 => None,
            index if !job.is_rotary() => {
                let carried = verification_carry(s, job, index, stock, cell_mm, CMD)?;
                limits.push(format!(
                    "the field starts on {} — the block this setup is cut out of, with the previous setup's cuts already in it, not on a second blank",
                    carried.words()
                ));
                Some(carried.field_on(cell_mm))
            }
            _ => None,
        };
        let mut edges = if measure_deburr && lift == 0.0 { DeburrSweep::new(job, &program, setup, &op_ids) } else { None };
        let mut report = if job.is_rotary() {
            // One field per index, the part turned to meet it: a 2.5D field cannot hold a wall, and a
            // face cut at A90 is a wall in the part's own frame. `setup: Some(i)` is the post gate
            // checking just the program it is about to write; `None` is the whole job.
            rotary_report(&mounts, fail_um, s, job, stock, cell_mm, limit, &mut limits, setup, lift, &mut unknown)
        } else {
            // **An air cut removes nothing, and the check is told so.** Every other question this pass
            // asks — a gouge, a collision, a rapid into material, a cut below the table or through the
            // stock, a clamp the tool runs into — is asked of the heights the file commands, so lifting
            // the moves answers them for the lifted file. The uncut check is not one of them: it asks
            // whether the finished stock is the part, and a file that cuts nothing leaves all of it
            // standing. Asking it would refuse every air cut of every real job, which is the false
            // block this card is about. `verify_on_with(..., uncut = false)` is that sentence, and the
            // limit below says it out loud.
            // **Told what the plan declined.** A level no cutter in the rack can clear is in
            // `job.setup.skipped`, and so is a level the plan cleared while keeping a passage no
            // cutter can enter — and `job.rebuild_declines` holds a row the *rebuilt* program could
            // not post because its own path ran through the design. The material any of them leaves
            // standing is the operator's accepted trade: the
            // uncut pass reports it as that decision (a warning naming the plan's own reason) instead of
            // refusing the post over a passage no re-path can open. The join is the level's depth below
            // the top of the blank, written by the planner and measured again here from the height map;
            // it is a tolerance around two readings, not a claim that the plan accounted for every place
            // its skip names (see `DeclinedLevel`).
            let declined: Vec<cam_verify::DeclinedLevel> =
                job.setup.skipped.iter().chain(job.rebuild_declines.iter()).flat_map(declined_levels).collect();
            cam_verify::verify_observed(&program, stock, cell_mm, target.as_ref(), limit, &bench, lift <= 0.0, start.as_ref(), &declined,
                cam_verify::FlexSetup { walls: &[], setup: setup.unwrap_or(0), tools: &mounts, fail_um, stock: None, cantilever: false, modulus: None },
                edges.as_mut().map(|e| e as &mut dyn cam_verify::SweepObserver))
        };
        // **What the map could not place.** A shaped flank inside a cell of ground the raster cannot
        // resolve is the plan's own resolution, and the check counts it apart from the gouges rather
        // than refusing a file over it (see `Target::granular_here`). Said out loud, because a check
        // that stays silent about what it excused reads as a check that never saw it.
        if report.granular_cells > 0 {
            limits.push(format!(
                "{} cells were cut into ground this map can place only to a cell ({:.3} mm), by no more than the cell the pass was planned on ({:.3} mm): a shaped flank riding the foot of a steep face is inside the resolution the pass was planned at, so those cells are counted apart from any gouge (only a cutter that rises beside its own point — a ball or a cone — is excused this way, and only on ground that is not dead level)",
                report.granular_cells, report.cell_mm, plan_cell_mm
            ));
        } else if target.is_some() && program.ops.iter().any(|o| matches!(o.kind.as_str(), "parallel" | "waterline" | "pencil")) {
            // With aligned grids there may be no sub-cell contacts. Make
            // the distinction between zero exemptions and no surface check explicit.
            limits.push(format!(
                "{} shaped-flank contacts were excused on ground this map can place only to a cell ({:.3} mm). The effective flank tolerance was {:.3} mm.",
                report.granular_cells, report.cell_mm, plan_cell_mm
            ));
        }
        // **The sequence, checked on the operations themselves.** A roughing pass can leave an allowance
        // the simulation cannot see — a wall is vertical and a height map places it to a cell — so the
        // program is asked directly whether every pass that leaves stock is followed by one that takes
        // it off. It is a fact about the cutting sequence, not about a file that cuts nothing, so an
        // air cut is not refused for it either; the limit says which program was judged.
        if lift > 0.0 {
            limits.push(format!(
                "this check judged the **air cut**: every move at the Z the file commands, {lift} mm above the cutting program's, \
                 so a finding about a cut is about the file that will be run. The uncut-material and unfinished-allowance checks \
                 were not made — an air cut removes nothing, so material left standing is a fact about the cutting program, which \
                 `cam.verify` reports on the program that cuts"
            ));
        } else {
            let unfinished = cam_verify::unfinished_allowances(&program);
            if !unfinished.is_empty() {
                report.splice(unfinished);
            }
            // **The bevel a deburr was asked for, measured on the stock it left.** A chamfer is the one
            // thing in this workspace whose whole result a height field can hold — a band of material
            // taken off along a rim — so the check measures it rather than trusting the plan: the width
            // of the break at each rim, and the length of rim that is still a square corner.
            if measure_deburr {
                let (edge_findings, edge_limits) = edges.and_then(|e| e.result).unwrap_or_else(|| deburr_measured(job, stock, cell_mm, start.as_ref(), setup, &op_ids));
                if !edge_findings.is_empty() {
                    report.splice(edge_findings);
                }
                limits.extend(edge_limits);
            }
        }
        // **The one thing the map cannot hold, said out loud.** An undercut is material under a
        // void: the target keeps one top per column, so no pass can be planned to remove it and the
        // preview would show a solid wall. It is scanned on the same tessellation the target was
        // built from and reported by name, area and depth — as a warning, because a 3-axis program
        // cannot take it off and a refusal would only be forced past (see `add_undercuts`).
        if let Some(tris) = part.as_ref() {
            if job.is_rotary() && job.setup.setup_count() > 1 && setup.is_none() {
                limits.push(format!(
                    "the single-direction A0 undercut scan is omitted on this {}-index rotary job because features on the sides and underside are presented to the spindle at their own index angles",
                    job.setup.setup_count()
                ));
            } else {
                let frame = if job.is_rotary() { "the part as A0 presents it; an index that turns this face to the spindle cuts it in that index's program" } else { "" };
                add_undercuts(&mut report, tris, cell_mm, &mut limits, frame);
            }
        }
        report
    };
    // **Do the two sides meet?** Neither setup's own check can see the wafer between them — see
    // `cam_verify::through_wafers` — so it is a whole-job question, asked only when both programs
    // are being judged and only on the cutting program (an air cut leaves the block it is a
    // rehearsal of untouched, so a wafer in it says nothing about the file).
    if every_setup && lift <= 0.0 {
        let wafers = sides_meet(s, job, stock, cell_mm, limit, &mut unknown, &mut limits);
        if !wafers.is_empty() {
            report.splice_wafers(wafers, limit);
        }
    }
    // **A default the check inherits, said out loud.** A setup that states no flute length is
    // planned with `cam_core::Tool::new`'s 12 mm default, and `cam_verify` now sweeps that same
    // height rather than treating the cutter as having no shank. Which tools that is belongs in
    // `limits`: an operator reading a clean report deserves to know the cutter was measured against
    // a number the job never stated, and can put the real one in the rack.
    for t in &job.tools {
        if t.flute_length.is_none() {
            limits.push(format!(
                "T{} states no flute length: the plan and this check both use the planner's {:.1} mm default, not a number off the cutter",
                t.number, t.tool.flute_length
            ));
        }
    }
    // The 4th axis's own envelope: the part has to sit inside the blank it is cut from and inside
    // the machine's tailstock swing. These are checked against the **stock the caller is checking**
    // (a deliberately wrong diameter has to fail) and against the profile's rotary limits (a part
    // too big for the tailstock has to fail even on a generous blank).
    let rotary_findings = rotary_checks(s, job, blank);
    if job.is_rotary() {
        limits.push(
            "each index is checked with the 4th axis under the work, not the table: the chuck, the tailstock and anything else bolted to the bed are held to `rotary.max_diameter` and `rotary.max_length`, not modelled as shapes; the job's keep-outs and fixtures are given once, in the blank's frame with the axis at A0, and every index is checked against them as given — a clamp is bolted to the table and the index turns the blank, so its numbers do not move with it. Before this, only the A0 pass was checked against them at all"
                .to_string(),
        );
    }
    // Said every time, because they are true every time.
    if !job.is_rotary() {
        limits.push(format!(
            "the table is taken as the blank's own underside (z = {:.2} mm) and the plate as the profile's {} × {} mm bed: a fixture that stands the blank off the table, or a vise jaw the profile does not describe, is not in it",
            -stock[2], plate[0], plate[1]
        ));
    }
    limits.push(
        "clamps are judged by the plate's tapped holes, and only below the blank's own top: a clamp that stands taller than the blank, and a bolt head the profile does not describe, are not modelled"
            .to_string(),
    );
    limits.push(format!(
        "the part is judged as a height field: a gouge thinner than one {:.2} mm cell, or one that never reaches a cell centre, is not seen",
        report.cell_mm
    ));
    limits.push(
        "a cut that shaves the part's own silhouette is not claimed as a gouge: the wall is vertical and the map places it to a cell, so a tool clearing the outside is judged by where its axis is, not by its edge".to_string(),
    );
    limits.push(format!(
        "material left standing is judged over the part's own footprint against the part minus the stock: a ridge thinner than one {:.2} mm cell, material left beside the part in the blank's margin (which a job may leave as offcut), and material below the part's own underside are not claimed; material a round cutter's own radius cannot reach in an internal corner is reported as advice, not as a refusal, because no path with that cutter could take it",
        report.cell_mm
    ));
    // The spindle and the feed ceilings: what was judged, and the one thing about the spindle that
    // is modelled but not judged.
    if have_spindle {
        limits.push(
            "the spindle is judged from the program's own `M3`/`M4`/`M5` and `S` words, at the move each one precedes: a spindle word written *inside* a move is not seen, and a program that turns the spindle by a road other than those words (`S` alone, a macro) is judged stopped"
                .to_string(),
        );
        limits.push(
            "the `G4` dwell after each spindle word is carried with the word but not judged: the C1's spindle is closed-loop and no source publishes the time it takes to reach speed, so a longer or shorter dwell is not a finding"
                .to_string(),
        );
    } else {
        limits.push(
            "the program describes no spindle words, so a cut with the spindle stopped was not judged — `cam.verify` on a job always models them, and only a hand-built program does not"
                .to_string(),
        );
    }
    limits.push(format!(
        "a feed is held to this machine's own clamps — `{}` mm/min in X and Y, and {} in Z — and to the heaviest chip the cutter's library presets publish; the material's chip-load band is advice and never blocks, and the tool's ceiling is its own number, not the band's",
        job.machine.feeds.max_feed_xy,
        job.machine
            .feeds
            .max_feed_z
            .map_or_else(|| "the same clamp where the profile publishes no Z rate".to_string(), |m| format!("{m:.0} mm/min"))
    ));
    // The keep-outs are the operator's declarations, and the check is only as good as they are: a
    // clamp nobody declared is not in the model, so this says what was and was not looked for.
    if job.keepouts.is_empty() {
        limits.push(
            "no keep-out is declared, so only the part, the blank and the plate's own holes were checked: a clamp, a fixture or a chuck that stands in the tool's path is not in the design and was not seen"
                .to_string(),
        );
    } else {
        limits.push(format!(
            "keep-outs are the volumes the job declares — {} — each held to its own margin with the whole tool envelope, holder included; anything standing on the table that the job does not declare was not seen",
            job.keepouts.iter().map(|k| k.words()).collect::<Vec<_>>().join("; ")
        ));
    }
    // The fixtures are the other half of the bench: the solids that really stand on the table. A
    // job that declares none is checked against nothing but the part, the blank and its keep-outs,
    // which is what every job this build checked before — so that case says nothing extra and
    // changes no reply. A job that declares them is told exactly which solids were swept.
    if !job.fixtures.is_empty() {
        limits.push(format!(
            "fixtures are the solids the job declares — {} — each swept by the **whole tool stack**: the tip, the flutes, the shank above them and the collet and holder above that, as one composite. Anything standing on the table that the job does not declare was not seen",
            job.fixtures.iter().map(|k| k.words()).collect::<Vec<_>>().join("; ")
        ));
    }
    if cam_verify::band_for(&job.material).is_none() {
        limits.push(format!(
            "the blank's material `{}` has no chip-load band in this build — aluminum, plastic, PVC, CPVC and ABS do — so its chip load was not judged",
            job.material
        ));
    }
    // **A cutter fitted by hand is never measured.** The file carries no `M6` for it — that is
    // what a hand-loaded row is — and in this dialect the `M6` is what drives the fixed setter:
    // there is no `G43` to read a length back from. So the check says it in `limits`, every time,
    // because a clean verdict over an unmeasured cutter is the one thing this card must not hide.
    for t in job.tools.iter().filter(|t| t.hand_loaded) {
        limits.push(format!(
            "T{} is hand-loaded: the program posts no `M6` for it, and there is no `G43` in this firmware — the `M6` is what \
             drives the fixed setter — so **no tool length was measured**. The Z zero the operator set with the cutter in \
             the spindle is its only length, and this verdict says nothing about whether that zero is right: an air cut is \
             the first article",
            t.number
        ));
    }
    for t in &tools {
        if t.flutes.is_none() {
            limits.push(format!(
                "T{}'s flute count is the engine's default, not something the setup stated, so its chip load was not judged — give the tool `flutes` (or pick it from the library) to have it checked",
                t.number
            ));
        }
        // A cut is priced against the spindle only for a material this build holds a specific
        // cutting force for. Silence would read as "inside the spindle's power", so a material with
        // no constant says so in `limits` — with the rating it was not judged against.
        let watts = job.machine.spindle.power_w;
        let rated = watts.is_finite() && watts > 0.0;
        if rated
            && crate::cmd::cam_verify::power_for(&job.material).is_none()
            && !limits.iter().any(|l| l.starts_with("the cut was not priced against the spindle"))
        {
            limits.push(format!(
                "the cut was not priced against the spindle's {watts:.0} W (`spindle.power_w`): this build holds no \
                 specific cutting force for `{}`, and applying another material's number to it would be a guess",
                job.material
            ));
        }
        for op in &job.operations {
            let kind = op.kind.as_str();
            if rated && !crate::cmd::cam_verify::power_judges(kind) && crate::cmd::cam_verify::power_for(&job.material).is_some() {
                let said = format!(
                    "`{}` is a `{kind}`: a drill's thrust is not the side-milling power model, so its cut was not priced against the \
                     spindle's watts",
                    op.id
                );
                if !limits.contains(&said) {
                    limits.push(said);
                }
            }
        }
        match (t.flute_length, t.preset_stepdown.or(t.preset_stepover)) {
            (None, _) => limits.push(format!("T{}'s flute length is not stated, so its shank was not checked against the stock", t.number)),
            (_, None) => limits.push(format!("T{} is not a library tool, so its cut is not compared with a material preset", t.number)),
            _ => {}
        }
        if t.stickout_mm.or(t.overall_length).is_none() {
            limits.push(format!("T{}'s overall length is not stated and no projection was measured, so its collet and holder were not checked", t.number));
        }
        match &t.holder {
            // The machine's nose, body by body: what the check swept instead of one cylinder.
            Some(h) => limits.push(format!(
                "T{}'s collet and holder are the machine's own measured nose — {} — so the check sweeps the collar and the cartridge boss the part really meets, not one cylinder of the widest collet",
                t.number,
                h.words()
            )),
            None if t.holder_radius - t.shank_radius > 1e-9 => limits.push(format!(
                "T{}'s collet and holder are checked at Ø{:.2} mm — the widest collet this spindle takes — because this machine's profile carries no measured nose and no source publishes the nut's outside diameter. A real nut is wider than its bore",
                t.number,
                t.holder_radius * 2.0
            )),
            None => {}
        }
        if let Some(h) = &t.holder {
            for unknown in &h.unknowns {
                let said = format!("the holder model: {unknown}");
                if !limits.contains(&said) {
                    limits.push(said);
                }
            }
        }
        if t.radius - 0.5 * report.cell_mm <= 0.0 {
            unknown.push(format!(
                "T{} is Ø{:.3} mm on a {:.2} mm field: it is smaller than a cell, so its cuts are not resolved",
                t.number,
                t.radius * 2.0,
                report.cell_mm
            ));
        }
    }
    // The verdict is the worst **failure**. A warning is listed with it, counted in `warnings`,
    // and never turns a runnable program into a refused one.
    const FAILURES: &[&str] = &[
        "stock",
        "obstacle",
        "fixture",
        "gouge",
        // A wafer left between the two sides is the decisive finding of a two-sided job: the opening
        // is not open, the material is inside the block, and no pass can reach it. It outranks the
        // per-side material standing it explains.
        "wafer",
        "missed_material",
        "unfinished_allowance",
        // A deburr that left the arris standing is unfinished in the same way — the edge is still
        // sharp, the pass is still to be run — so it reads with the other unfinished work.
        "edge_left",
        "deburr_no_edge",
        "spindle",
        "collision",
        "rapid_into_material",
        "below_table",
        "through",
        "exceeds_flute",
        "spindle_speed",
        "feed_ceiling",
        // A cut past the spindle's watts: the motor stalls or the work burns, which is the same
        // class of stop as a feed the controller clips — and, like every other failure here, it is
        // the gate `cam.post` refuses on rather than a second, private one.
        "power",
        "flex",
    ];
    let verdict: String = if rotary_findings.iter().any(|f| f.severity == "failure") {
        "STOCK".to_string()
    } else {
        FAILURES
            .iter()
            .filter(|k| !job.is_rotary() || **k != "missed_material")
            .chain(std::iter::once(&"missed_material"))
            .find(|k| report.findings.iter().any(|f| f.severity == "failure" && f.kind == **k))
            .map(|k| k.to_ascii_uppercase())
            .or_else(|| {
                report
                    .findings
                    .iter()
                    .find(|f| f.severity == "failure")
                    .map(|f| f.kind.to_ascii_uppercase())
            })
            .or_else(|| (report.failures > 0).then(|| "FAILURE".to_string()))
            .unwrap_or_else(|| if unknown.is_empty() { "OK".to_string() } else { "UNKNOWN".to_string() })
    };
    // **The two counts the gate reads, folded into one population with the list.**
    //
    // The rotary checks run before the field walk and their findings are prepended to this reply's
    // list, so they belong in the totals: a finding printed in the list and absent from the tallies
    // is precisely the mismatch that made a refusal quote a number the reply contradicted. The
    // `accounted` assertion below makes that structural rather than a habit — a future check that
    // adds a finding without saying so fails here in debug and is caught by the tests.
    let rotary_failures = rotary_findings.iter().filter(|f| f.severity == "failure").count();
    let rotary_warnings = rotary_findings.len().saturating_sub(rotary_failures);
    let failures = report.failures.saturating_add(rotary_failures);
    let warnings = report.warnings.saturating_add(rotary_warnings);
    let findings: Vec<CamFinding> = rotary_findings
        .iter()
        .cloned()
        .chain(report.findings.iter().map(|f| CamFinding {
            kind: f.kind.to_string(),
            severity: f.severity.to_string(),
            // **The place may name no operation at all.** A place no row of the program crosses is
            // the plan's refusal, not a neighbouring row's omission: `op_name` carries the skip's
            // own label (or the empty string when the plan never named the region), and indexing
            // the program's rows for it would hand the operator a pass that never went there.
            op: f.op_name.clone().unwrap_or_else(|| op_ids.get(f.op).cloned().unwrap_or_else(|| "the two sides".to_string())),
            r#move: u64::try_from(f.mover).unwrap_or(u64::MAX),
            at: f.at,
            into_mm: f.into,
            obstacle: f.obstacle.clone(),
            fixture: f.fixture.clone(),
            part: f.part.map(|p| p.name().to_string()),
            line: (f.line > 0).then(|| u64::from(f.line)),
            why: f.why.clone(),
            fix: f.fix.clone(),
        }))
        .collect();
    // **Everything found is the list plus what the list could not carry.** Asserted here, at the one
    // point a reply leaves this module, because the gate's count is read off `failures` alone: a
    // check that adds a finding without saying so would make that count a lie, and this fails in
    // debug (every test) rather than printing a number nobody can reconcile.
    debug_assert!(
        findings.len().saturating_add(report.more) == failures.saturating_add(warnings),
        "the reply lists {} findings and counts {} more, but its tallies say {} failures and {} warnings — \
         the gate's count is read off those two numbers and would be wrong",
        findings.len(),
        report.more,
        failures,
        warnings
    );
    if !report.flex.is_empty() {
        limits.push("Flex is an average milling load estimate with per-tool calibration. Defaults are 80% core, carbide, flute length plus 3 mm (bounded by overall length) and machine holder compliance or zero. Axial thrust and vibration are excluded.".into());
    }
    let mut access = if public {
        super::super::cam_access::report(
            s,
            job,
            &job.setup.operations.iter().filter(|op| setup.is_none_or(|n| n == op.setup) && op_ids.contains(&op.id)).cloned().collect::<Vec<_>>(),
            verdict == "OK" && lift == 0.,
        )
    } else {
        Default::default()
    };
    if public && job.is_rotary() {
        access.part_complete &= (setup.is_none() || job.setup.setup_count() == 1) && stock == job.stock_envelope() && report.missed_places == 0;
        super::super::cam_access::rotary_inventory(s, job, &mut access, &findings, cell_mm).map_err(|why| bad(CMD, why))?;
    }
    let ms = started.elapsed().as_secs_f64() * 1000.0;
    let result = CamVerifyResult {
        access,
        flex: crate::schema::cam::CamFlex {
            radial_wall_error_um: report.flex.iter().filter_map(|p| p.radial_wall_error_um)
                .max_by(|a, b| a.abs().total_cmp(&b.abs())),
            target_um: crate::cmd::cam_hold::FLEX_LIMIT_MM * 1000.,
            max_um: report.flex.iter().map(|p| p.total_um).fold(0., f64::max),
            operations: report.flex,
        },
        verdict: verdict.to_string(),
        findings,
        more: u64::try_from(report.more).unwrap_or(u64::MAX),
        warnings: u64::try_from(warnings).unwrap_or(u64::MAX),
        failures: u64::try_from(failures).unwrap_or(u64::MAX),
        checked: CamVerifyCounts {
            moves: u64::try_from(report.moves).unwrap_or(u64::MAX),
            rapid_moves: u64::try_from(report.rapid_moves).unwrap_or(u64::MAX),
            cells: u64::try_from(report.cells).unwrap_or(u64::MAX),
            cell_mm: report.cell_mm,
            target_cell_mm: target_cell.unwrap_or(report.cell_mm),
            triangles: u64::try_from(triangles).unwrap_or(u64::MAX),
            gouge_moves: u64::try_from(report.gouge_moves).unwrap_or(u64::MAX),
            gouge_cells: u64::try_from(report.gouge_cells).unwrap_or(u64::MAX),
            clearance_moves: u64::try_from(report.clearance_moves).unwrap_or(u64::MAX),
            clearance_cells: u64::try_from(report.clearance_cells).unwrap_or(u64::MAX),
            below_table_moves: u64::try_from(report.below_table_moves).unwrap_or(u64::MAX),
            obstacle_moves: u64::try_from(report.obstacle_moves).unwrap_or(u64::MAX),
            fixture_moves: u64::try_from(report.fixture_moves).unwrap_or(u64::MAX),
            missed_material_cells: u64::try_from(report.missed_cells).unwrap_or(u64::MAX),
            missed_material_places: u64::try_from(report.missed_places).unwrap_or(u64::MAX),
            ms,
        },
        clearance: report.clearance,
        swept: report.swept.clone(),
        limits,
        unknown,
    };
    if cacheable && let Ok(mut cache) = job.verify_cache.lock() {
        if cache.len() >= 8 {
            cache.remove(0);
        }
        cache.push((cache_key, result.clone()));
    }
    Ok(result)
}

/// **One whole-job check, run as the sum of its sides.**
///
/// A flat multi-setup job is N programs written in N material frames (the blank as clamped, then
/// the block turned over). Judging them as one program — which a whole-job `cam.verify` used to do —
/// compares side B's cuts with side A's map and reports every one of them as a gouge; on the
/// operator's lid that was 54,533 phantom gouges, and a count that means nothing is why the check
/// got ignored. Here each setup is judged on its own terms and the replies are merged:
///
/// * the part as **that** side sees it (`judgement` with its own setup: turned over for B),
/// * the stock that setup **starts from** (the blank for A, the block A left turned over for B),
/// * its own program, its own skipped levels, its own unfinished allowances and its own deburr
///   measurement — all read off the moves that program contains.
///
/// Findings are re-based onto the merged program (operation index and move index), because the
/// reply names operations by id and moves by their place in the program the operator will run.
/// What a whole-job check over several setups hands back: the merged report, and the few per-run
/// facts the reply needs that are not part of it.
struct Merged {
    report: cam_verify::Report,
    /// Every operation's id, in the order the merged findings index them.
    op_ids: Vec<String>,
    /// The tool dimensions, from the first setup's program (the tool rack is the job's own, so any
    /// setup's program carries all of it).
    tools: Vec<cam_verify::ToolDims>,
    /// The machine's plate, as the check read it.
    plate: [f64; 2],
    /// Whether the program describes its spindle words.
    spindle: bool,
    /// The part map's own cell, when a side's part could be read at all.
    target_cell: Option<f64>,
    /// How many triangles the first side's part map was built from.
    triangles: usize,
}

#[allow(clippy::too_many_arguments)]
fn verify_every_setup(
    inputs: &[crate::cmd::cam_hold::ResolvedToolFlex],
    fail_um: Option<f64>,
    s: &Session,
    job: &CamJob,
    stock: [f64; 3],
    cell_mm: f64,
    limit: usize,
    lift: f64,
    unknown: &mut Vec<String>,
    limits: &mut Vec<String>,
) -> Result<Merged> {
    const CMD: &str = "cam.verify";
    let count = job.setup.setup_count();
    let mut merged = cam_verify::Report {
        flex: Vec::new(),
        findings: Vec::new(),
        more: 0,
        warnings: 0,
        failures: 0,
        clearance: Vec::new(),
        moves: 0,
        rapid_moves: 0,
        cells: 0,
        cell_mm: 0.0,
        gouge_moves: 0,
        gouge_cells: 0,
        granular_cells: 0,
        clearance_moves: 0,
        clearance_cells: 0,
        below_table_moves: 0,
        obstacle_moves: 0,
        fixture_moves: 0,
        missed_cells: 0,
        missed_places: 0,
        swept: None,
        ms: 0.0,
    };
    let mut op_ids: Vec<String> = Vec::new();
    let mut dims: Vec<cam_verify::ToolDims> = Vec::new();
    let mut spindle = true;
    let mut plate = [0.0_f64; 2];
    let mut base_moves = 0usize;
    let mut target_cell: Option<f64> = None;
    let mut triangles = 0usize;
    for index in 0..count {
        let Ok(side) = u8::try_from(index) else { break };
        let letters = char::from(b'a' + side);
        // The program first: its own operation list is what the map's declarations are keyed by.
        let air = (lift > 0.0).then_some(lift);
        let program = {
            let provenance = super::post::provenance_of(s, job, if lift > 0.0 { cam_post::Role::DryRun { lift_mm: lift } } else { cam_post::Role::Cut });
            let lines = move_lines(job, Some(side), air, Some(&provenance));
            cam_verify::program_of_setup_lines(job, Some(side), lines.as_ref(), lift)
        };
        let side_ids: Vec<String> = program.ops.iter().map(|o| o.id.clone()).collect();
        let Judgement { target, bench, plate: bed, part, .. } = judgement(s, job, stock, cell_mm, Some(side), &side_ids, unknown, limits);
        if index == 0 {
            plate = bed;
        }
        if index == 0 {
            dims = program.tools.clone();
            spindle = program.spindle.is_some();
            target_cell = target.as_ref().map(|t| t.cell_mm);
            triangles = target.as_ref().map_or(0, |t| t.up_faces + t.down_faces);
        }
        let base_op = op_ids.len();
        op_ids.extend(program.ops.iter().map(|o| o.id.clone()));
        if program.moves.is_empty() {
            // A setup with no operation is not a side that cuts nothing to complain about, but the
            // job is not finished either: the material on that side is the blank's, and a verdict
            // that called the part complete would be the one lie this check must not tell. Said as
            // an `unknown`, which is what it is — nothing was cut there, so nothing was judged.
            unknown.push(format!(
                "setup {letters} holds no operation, so that side of the part was not judged: the stock it was meant to cut is still the blank, \
                 and this verdict is about the sides that do have a program"
            ));
            continue;
        }
        let plan_cell_mm = target.as_ref().and_then(|t| t.plan_cell_mm).unwrap_or(cell_mm);
        let start = if side == 0 {
            None
        } else {
            let carried = verification_carry(s, job, side, stock, cell_mm, CMD)?;
            limits.push(format!(
                "setup {letters}'s field starts on {} — the block this setup is cut out of, with the previous setup's cuts already in it, not on a second blank",
                carried.words()
            ));
            Some(carried.field_on(cell_mm))
        };
        let mut edges = if lift == 0.0 { DeburrSweep::new(job, &program, Some(side), &side_ids) } else { None };
        let mut report = {
            let declined: Vec<cam_verify::DeclinedLevel> = job
                .setup
                .skipped
                .iter()
                .chain(job.rebuild_declines.iter())
                .filter(|k| usize::try_from(k.setup).unwrap_or(0) == index)
                .flat_map(|k| declined_levels(k))
                .collect();
            cam_verify::verify_observed(&program, stock, cell_mm, target.as_ref(), limit, &bench, lift <= 0.0, start.as_ref(), &declined,
                cam_verify::FlexSetup { walls: &[], setup: side, tools: inputs, fail_um, stock: None, cantilever: false, modulus: None },
                edges.as_mut().map(|e| e as &mut dyn cam_verify::SweepObserver))
        };
        if report.granular_cells > 0 {
            limits.push(format!(
                "setup {letters}: {} cells were cut into ground this map can place only to a cell ({:.3} mm), by no more than the cell the pass was planned on ({:.3} mm): a shaped flank riding the foot of a steep face is inside the resolution the pass was planned at, so those cells are counted apart from any gouge",
                report.granular_cells, report.cell_mm, plan_cell_mm
            ));
        } else if target.is_some() && program.ops.iter().any(|o| matches!(o.kind.as_str(), "parallel" | "waterline" | "pencil")) {
            // With aligned grids there may be no sub-cell contacts. Make
            // the distinction between zero exemptions and no surface check explicit.
            limits.push(format!(
                "On setup {letters}, {} shaped-flank contacts were excused on ground this map can place only to a cell ({:.3} mm). The effective flank tolerance was {:.3} mm.",
                report.granular_cells, report.cell_mm, plan_cell_mm
            ));
        }
        if lift <= 0.0 {
            let unfinished = cam_verify::unfinished_allowances(&program);
            if !unfinished.is_empty() {
                report.splice(unfinished);
            }
            let (edge_findings, edge_limits) = edges.and_then(|e| e.result).unwrap_or_else(|| deburr_measured(job, stock, cell_mm, start.as_ref(), Some(side), &side_ids));
            if !edge_findings.is_empty() {
                report.splice(edge_findings);
            }
            limits.extend(edge_limits);
        }
        // The hidden-material scan is a fact about the part, not about one side's program: made
        // once, on side A's reading of it, because a groove hidden from one side is usually hidden
        // from the other — listing the same place twice would only teach the operator to skim.
        if index == 0 && let Some(tris) = part.as_ref() {
            add_undercuts(
                &mut report,
                tris,
                cell_mm,
                limits,
                "the part as side a presents it: the scan is made once per job, and a repeat of the same place on the other side is not listed twice",
            );
        }
        for f in &mut report.findings {
            f.op += base_op;
            f.mover += base_moves;
        }
        merged.append_flex(&mut report, base_moves, |i| base_op + i);
        base_moves += program.moves.len();
        merged.findings.extend(report.findings);
        merged.more += report.more;
        merged.warnings += report.warnings;
        merged.failures += report.failures;
        merged.clearance.extend(report.clearance.into_iter().map(|l| format!("setup {letters} · {l}")));
        merged.moves += report.moves;
        merged.rapid_moves += report.rapid_moves;
        merged.cells += report.cells;
        merged.cell_mm = merged.cell_mm.max(report.cell_mm);
        merged.gouge_moves += report.gouge_moves;
        merged.gouge_cells += report.gouge_cells;
        merged.granular_cells += report.granular_cells;
        merged.clearance_moves += report.clearance_moves;
        merged.clearance_cells += report.clearance_cells;
        merged.below_table_moves += report.below_table_moves;
        merged.obstacle_moves += report.obstacle_moves;
        merged.fixture_moves += report.fixture_moves;
        merged.missed_cells += report.missed_cells;
        merged.missed_places += report.missed_places;
        // One sentence per setup, each naming its own cells: a band forgiven on side A is not
        // forgiven on side B, and the headers are per setup, so the gate for a setup carries its
        // own note rather than a shared one.
        if merged.swept.is_none() {
            merged.swept = report.swept.clone();
        }
        merged.ms += report.ms;
    }
    if lift > 0.0 {
        limits.push(format!(
            "this check judged the **air cut**: every move at the Z the file commands, {lift} mm above the cutting program's, \
             so a finding about a cut is about the file that will be run. The uncut-material and unfinished-allowance checks \
             were not made — an air cut removes nothing, so material left standing is a fact about the cutting program, which \
             `cam.verify` reports on the program that cuts"
        ));
    }
    Ok(Merged { report: merged, op_ids, tools: dims, plate, spindle, target_cell, triangles })
}

/// How much material may stand between the two sides before it is a wafer rather than the map's own
/// resolution, mm.
///
/// Both sides are measured on a height map, and a map places a wall to a cell; the two readings in
/// a through-opening can disagree by a fraction of the cell the check ran at without any cutter
/// having left anything. Two hundredths of a micron this is not: the case that must be caught is a
/// pair of blind pockets authored to nearly meet, which is tenths of a millimetre and more.
const WAFER_TOL_MM: f64 = 0.10;

/// **Whether a place between the two sides is narrower than every mill this job mounts.**
///
/// `opening_mm` is the narrower of the place's two spans as `through_wafers` measured it, `cell_mm`
/// the field's cell (the map places a wall to a cell, so one cell of slack is allowed the place),
/// and `narrowest_mm` the smallest mounted **mill's** diameter — `None` when the rack holds no end
/// mill at all. The comparison is strict: a place exactly one cutter wide is one a cutter can
/// enter. This is the measured basis of `sides_meet`'s "declined by the tooling" warning; the wafer
/// itself is unchanged either way (t_c149ac5e).
fn open_place_needs_narrower_mill(opening_mm: f64, cell_mm: f64, narrowest_mm: Option<f64>) -> bool {
    narrowest_mm.is_some_and(|diameter| diameter > opening_mm + cell_mm)
}

/// **Do the two setups' cuts meet, or is there a wafer of part between them?**
///
/// This is the one question neither per-side check can answer: side A's field ends where A's cut
/// stopped and side B's begins on the block A left, so a column both sides only *nearly* opened is
/// clean on each side's own map and a scrap part in the operator's hand. It is measured here by
/// simulating each program on its own starting stock — A on the blank, B on the block A left,
/// turned over — and asking [`cam_verify::through_wafers`] about the material trapped between them
/// in every column the design leaves open through the part.
///
/// Findings are reported in **side A's** stock frame (the frame every other finding of a flat job
/// is in), with the wafer's own thickness as the depth. The check is a **failure** by default: the
/// material is inside the block, no pass of the program reaches it, and the answer the operator
/// needs is "this part is scrap", not "add another pass". Two dispositions turn it into a
/// **warning** instead, both of them decisions the plan or the tooling has already made rather than
/// fresh refusals: a `kind:"void"` skip from the planner whose footprint holds the place
/// (t_8c6a7260), and a place narrower than the smallest mill this job mounts, which no program this
/// rack can post could enter (t_c149ac5e).
fn sides_meet(
    s: &Session,
    job: &CamJob,
    stock: [f64; 3],
    cell_mm: f64,
    limit: usize,
    unknown: &mut Vec<String>,
    limits: &mut Vec<String>,
) -> Vec<cam_verify::Finding> {
    if job.setup.setup_count() != 2 {
        limits.push(
            "the sides are not compared for a wafer between them: this build reads the meeting of exactly two setups (side a and the \
             blank turned over for b), and this job has another count"
                .to_string(),
        );
        return Vec::new();
    }
    // The part as setup B sees it: turned over, with its place in the blank turned with it.
    let mut their_unknown = Vec::new();
    let mut their_limits = Vec::new();
    let Judgement { target: target_b, .. } = judgement(s, job, stock, cell_mm, Some(1), &cam_verify::checked_op_ids(job, Some(1)), &mut their_unknown, &mut their_limits);
    let Some(target_b) = target_b else {
        unknown.extend(their_unknown);
        limits.push(
            "the sides were not compared for a wafer between them: the part could not be read as setup b sees it, so the two removals \
             have no common reference"
                .to_string(),
        );
        return Vec::new();
    };
    let thickness = job.stock.size[2];
    let declared_flip = job.setup.placement(1).mirrors_y();
    let (moves_a, ..) = super::sim::timed_moves_of(job, Some(0));
    let (moves_b, ..) = super::sim::timed_moves_of(job, Some(1));
    if moves_a.is_empty() || moves_b.is_empty() {
        limits.push("the sides were not compared for a wafer between them: one of the two programs holds no cutting move".to_string());
        return Vec::new();
    }
    // **Side A**, simulated on the blank it starts from.
    let blank = crate::cmd::cam_field::Field::at_cell(stock, cell_mm);
    let field_a = crate::cmd::cam_field::build(&moves_a, &blank, f64::INFINITY).grid;
    // **Side B**, simulated on the block A left, turned over — the same carry the planner and the
    // per-side check use, read here from A's simulated field rather than from the plan's intent.
    let Some(carried) = crate::cmd::cam_stock::StockModel::carried_from_cut(&field_a, &job.frame, thickness, declared_flip, 1) else {
        limits.push(
            "the sides were not compared for a wafer between them: the block setup a leaves cannot be turned over for setup b, so there is \
             no common frame to read the two removals in"
                .to_string(),
        );
        return Vec::new();
    };
    let field_b = crate::cmd::cam_field::build(&moves_b, &carried.field_on(cell_mm), f64::INFINITY).grid;
    let (wafers, cells) = cam_verify::through_wafers(&field_b, &target_b, WAFER_TOL_MM);
    if wafers.is_empty() {
        limits.push(
            "both sides' removals were compared where the design opens the part through: they meet, with no material left standing \
             between them (a wafer of more than a tenth of a millimetre would be reported)"
                .to_string(),
        );
        return Vec::new();
    }
    if wafers.len() > limit {
        limits.push(format!("{cells} cells stand between the two sides across {} places; up to {limit} are listed, failures first", wafers.len()));
    }
    let (mirror_x, mirror_y) = crate::cmd::cam_flip::stock_axes(&job.frame, thickness, declared_flip);
    // **A place the plan declined by name is the plan's decision, not a fresh refusal.** The
    // reconciliation pass records a surplus place it could not cut — "kind: void" — with its own
    // footprint, in the declining setup's frame. A wafer whose place lies in such a footprint is
    // reported as a warning quoting the plan's words, exactly as a declined level is on one side's
    // own check: the operator can see where it is and why it is there, and no post is stopped for a
    // trade the plan declared (t_8c6a7260).
    let declined: Vec<(u8, &solidcraft_doc::cam::CamSkip)> =
        job.skips_of(0).chain(job.skips_of(1)).filter(|s| s.kind == "void" && s.footprint.is_some()).map(|s| (s.setup, s)).collect();
    // **Is the place wide enough for any cutter this job mounts?** A through-opening narrower than
    // the smallest mill in the rack cannot be entered by any program this tooling can post: the
    // cutter that would take the fin does not fit between its walls, so the material is a property
    // of the design's slot width against the tooling and not a miss in either pass. That is the
    // same class the planner declines as "a rim place is declined, not chased" (cam_plan.rs) — and
    // the planner cannot name these itself: its grid is the plan's (half a millimetre), which
    // renders a one-millimetre slit as a wall, while this check reads the part at the field's own
    // cell and does resolve it (measured: t_c149ac5e). So the disposition is made here, on the
    // reading that found it, and the sheet reports a warning with the measurement rather than
    // charging the operator's part as scrap.
    let narrowest_mill = job
        .tools
        .iter()
        .filter(|t| matches!(t.tool.kind, cam_core::ToolType::Flat | cam_core::ToolType::Ball | cam_core::ToolType::Bull))
        .min_by(|a, b| a.tool.diameter.total_cmp(&b.tool.diameter));
    wafers
        .iter()
        .map(|w| {
            // The wafer's place turned back into side A's stock frame: the flip reflects one axis,
            // and the upper face of the material (in A's frame) is where side B's material ended.
            let x = if mirror_x { -w.at[0] } else { w.at[0] };
            let y = if mirror_y { -w.at[1] } else { w.at[1] };
            // Side B's frame for the same place: the flip is its own inverse, applied the same way.
            let (bx, by) = (if mirror_x { -x } else { x }, if mirror_y { -y } else { y });
            let declined_here = declined.iter().find(|(setup, skip)| {
                let (qx, qy) = if *setup == 0 { (x, y) } else { (bx, by) };
                skip.footprint.is_some_and(|f| f.holds(qx, qy, cam_verify::DECLINED_TOL_MM))
            });
            // **An opening narrower than the narrowest mounted mill is declined by name.** The
            // place's own extent is the reading: `through_wafers` grows it over interior void cells,
            // so the narrower of its two spans is the widest corridor a cutter would have to enter.
            // One cell of slack is allowed the other way — the map places a wall to a cell — and the
            // test is "strictly narrower than the cutter", never "close to it" (t_c149ac5e).
            let (pw, ph) = (w.bounds[2] - w.bounds[0], w.bounds[3] - w.bounds[1]);
            let opening = pw.min(ph);
            let too_narrow = narrowest_mill.filter(|t| open_place_needs_narrower_mill(opening, cell_mm, Some(t.tool.diameter)));
            let (severity, why, fix) = match (declined_here, too_narrow) {
                (Some((_, skip)), _) => (
                    "warning",
                    format!(
                        "{:.2} mm of material stands between the two sides here: the design leaves this place open through the part \
                         and no row of either face claimed it, so the stock in it was never anybody's cut. The place is {:.2} × {:.2} mm \
                         and {} cell(s) of the map. The plan declined it by name when the job was planned, in these words: `{}` — {}",
                        w.thickness_mm,
                        w.bounds[2] - w.bounds[0],
                        w.bounds[3] - w.bounds[1],
                        w.cells,
                        skip.feature,
                        skip.why
                    ),
                    "mount a cutter that fits the place and re-plan, or open the place in the design to at least the cutter's \
                     diameter, and the reconciliation pass will plan its row — the material is named on this sheet, not hidden"
                        .to_string(),
                ),
                (None, Some(tool)) => (
                    "warning",
                    format!(
                        "{:.2} mm of material stands between the two sides here: the design leaves this place open through the part, and \
                         no pass of either program can enter it — the place is {pw:.2} × {ph:.2} mm ({} cell(s) of the map), and the \
                         narrowest mill this job mounts is T{} at Ø{:.3} mm, wider than the place's {opening:.2} mm opening. To take the \
                         fin off, a cutter has to sit between its walls, and this rack has none that fits: the material is a \
                         consequence of the design's slot width against the tooling, not of a depth either side stopped at. It is named \
                         here, with its size, rather than left to be found after the part is cut",
                        w.thickness_mm,
                        w.cells,
                        tool.number,
                        tool.tool.diameter
                    ),
                    format!(
                        "open the place in the design to at least the smallest mounted cutter's diameter (T{} is Ø{:.3} mm) and re-plan, \
                         or mount a mill that fits the opening — the reconciliation pass plans a row for a place a cutter can enter, \
                         and then the two sides meet",
                        tool.number,
                        tool.tool.diameter
                    )
                        .to_string(),
                ),
                (None, None) => (
                    "failure",
                    format!(
                        "{:.2} mm of material stands between the two sides here: side a's cut ends where side b's material began, and side b's \
                         cut stops {:.2} mm short of it, so the design's opening is not open — it is two blind pockets {:.2} mm apart. The place is \
                         {:.2} × {:.2} mm and {} cell(s) of the map",
                        w.thickness_mm,
                        w.thickness_mm,
                        w.thickness_mm,
                        w.bounds[2] - w.bounds[0],
                        w.bounds[3] - w.bounds[1],
                        w.cells
                    ),
                    "open the feature: cut one side through to where the other side's material ends (the depth the first setup reached is \
                     on its measured reading), or plan the opening from one side and turn the block only for the face that needs it. A wafer \
                     inside the block cannot be taken off after the part is finished"
                        .to_string(),
                ),
            };
            cam_verify::Finding {
                op_name: None,
                kind: "wafer",
                severity,
                op: usize::MAX,
                mover: 0,
                at: [x, y, w.far_mm - thickness],
                into: w.thickness_mm,
                obstacle: None,
                fixture: None,
                part: None,
                line: 0,
                why,
                fix,
            }
        })
        .collect()
    // `cells` counts the covered cells even when `limit` lists fewer places; it is in the reply
    // through the findings' own counts and the limit line the caller prints when it is large.
}

/// The 4th axis's envelope, as `cam.verify` findings: the part inside the blank it is cut from,
/// and inside the machine's tailstock swing and length.
///
/// A rotation about X sweeps every point of the part once per index, so the volume the part needs
/// is the cylinder its largest radius describes. A part that reaches past the blank is cut out of
/// air on one index and buried on the next; one that reaches past the machine's swing hits the
/// tailstock or the chuck as it comes round. Both are failures, not warnings: they are not a
/// judgement about a cut, they are a setup the machine cannot take.
pub(super) fn rotary_checks(s: &Session, job: &CamJob, stock: [f64; 3]) -> Vec<CamFinding> {
    let Some(rotary) = &job.setup.rotary else { return Vec::new() };
    let Ok(state) = s.world_state() else { return Vec::new() };
    let Some(body) = state.bodies.iter().find(|b| b.name == job.body) else { return Vec::new() };
    let size = body.body.size();
    let Ok(mesh) = body.body.mesh(&solidcraft_kernel::MeshTolerance::chord((size * 2e-3).max(1e-6))) else { return Vec::new() };
    let axis_z = job.rotary_axis_z();
    let (mut radial, mut lo, mut hi) = (0.0_f64, f64::INFINITY, f64::NEG_INFINITY);
    for p in &mesh.positions {
        let y = p.y - job.frame.centre.y;
        let z = p.z - job.frame.top;
        radial = radial.max(y.hypot(z - axis_z));
        lo = lo.min(p.x);
        hi = hi.max(p.x);
    }
    if !radial.is_finite() || !lo.is_finite() || !hi.is_finite() {
        return Vec::new();
    }
    let span = hi - lo;
    let mut out = Vec::new();
    // **The section the job is checked against**, from the size the caller handed in (which is the
    // job's own blank unless `cam.verify` was given another): a cylinder's radius, a square's
    // diagonal, a bar's two sides. The shape is the job's, because a caller changing the blank's
    // size is not also changing what was clamped in the 4th axis.
    let checked = BlankSection::of_stock(&job.setup.stock.shape, stock, job.blank_section().map_or([0.0; 2], |s| s.centre))
        .unwrap_or_else(|| BlankSection::centred(section::SectionKind::Cylinder, stock[1], stock[2]));
    let stock_radius = checked.swept_radius();
    // What the part has to fit is the blank's own sweep: a square bar's corners reach √2 times
    // half its side, a bar's reach half its diagonal, round stock only its radius. The part is cut
    // from the blank, so it cannot reach further than the blank does.
    let within_blank = stock_radius;
    if radial > within_blank + 1e-6 {
        out.push(CamFinding {
            kind: "stock".to_string(),
            severity: "failure".to_string(),
            op: String::new(),
            r#move: 0,
            at: [0.0, 0.0, axis_z],
            into_mm: radial - within_blank,
            obstacle: None,
            fixture: None,
            part: None,
            line: None,
            why: format!(
                "the part reaches {radial:.3} mm from the rotary axis, past the {stock_radius:.3} mm the {words} blank reaches (half its diagonal for a bar, its radius for round stock): at some index it would be cut out of air where the blank is not",
                words = checked.words()
            ),
            fix: format!(
                "check the job against the blank it is set up on (a {} blank), or turn the part down to fit before the indexed setups run",
                checked.words()
            ),
        });
    }
    if span > stock[0] + 1e-6 {
        out.push(CamFinding {
            kind: "stock".to_string(),
            severity: "failure".to_string(),
            op: String::new(),
            r#move: 0,
            at: [0.0, 0.0, axis_z],
            into_mm: span - stock[0],
            obstacle: None,
            fixture: None,
            part: None,
            line: None,
            why: format!("the part is {span:.3} mm long along the rotary axis, past the {:.3} mm blank", stock[0]),
            fix: "give the job a longer `rotary.length`, or mount the part so it fits the blank".to_string(),
        });
    }
    if let Some(profile) = &job.machine.rotary {
        // **The blank has to swing too.** A bar turns on its corners and a square on its diagonal:
        // when that sweep is past what the 4th axis and its tailstock clear, the machine meets the
        // blank before the first index — the number creation refuses a new job with, checked again
        // here for a job whose blank was changed after it was planned.
        let blank_swing = stock_radius * 2.0;
        if blank_swing > profile.max_diameter + 1e-6 {
            out.push(CamFinding {
                kind: "stock".to_string(),
                severity: "failure".to_string(),
                op: String::new(),
                r#move: 0,
                at: [0.0, 0.0, axis_z],
                into_mm: blank_swing - profile.max_diameter,
                obstacle: None,
                fixture: None,
                part: None,
                line: None,
                why: format!(
                    "the {} blank sweeps Ø{blank_swing:.3} mm about the rotary axis, past the Ø{:.3} mm the 4th axis and its tailstock swing clear (`rotary.max_diameter`)",
                    checked.words(),
                    profile.max_diameter
                ),
                fix: format!(
                    "clamp a blank whose corners stay inside Ø{:.1} mm, or clamp it nearer the axis",
                    profile.max_diameter
                ),
            });
        }
        if radial * 2.0 > profile.max_diameter + 1e-6 {
            let last = job.setup.index_of(job.setup.setup_count().saturating_sub(1));
            out.push(CamFinding {
                kind: "stock".to_string(),
                severity: "failure".to_string(),
                op: String::new(),
                r#move: 0,
                at: [0.0, 0.0, axis_z],
                into_mm: radial * 2.0 - profile.max_diameter,
                obstacle: None,
                fixture: None,
                part: None,
                line: None,
                why: format!(
                    "the part sweeps to Ø{:.3} mm about the rotary axis; the 4th axis and its tailstock clear Ø{:.3} mm, so the rotation to A{} would sweep it through the tailstock",
                    radial * 2.0,
                    profile.max_diameter,
                    trimmed(last)
                ),
                fix: format!(
                    "turn the part down to Ø{:.1} mm or less before it is indexed, or mount it so its axis is {:.1} mm or less from the rotary centre",
                    profile.max_diameter,
                    profile.max_diameter / 2.0
                ),
            });
        }
        if span > profile.max_length + 1e-6 {
            out.push(CamFinding {
                kind: "stock".to_string(),
                severity: "failure".to_string(),
                op: String::new(),
                r#move: 0,
                at: [0.0, 0.0, axis_z],
                into_mm: span - profile.max_length,
                obstacle: None,
                fixture: None,
                part: None,
                line: None,
                why: format!(
                    "the part reaches {span:.3} mm along X from the rotary centre, past the {:.3} mm the tailstock takes (`rotary.max_length`)",
                    profile.max_length
                ),
                fix: "shorten the part, or set it up so less of it reaches past the chuck".to_string(),
            });
        }
    }
    let _ = rotary;
    out
}

/// The part's own surface as the check compares against, in the job's stock frame.
///
/// The body is tessellated at half a cell — finer than the field can tell apart, and no finer —
/// and its up-facing triangles become [`cam_verify::Target`]. A design whose box or placement no
/// longer matches the job's frame is refused by name: comparing a program with a part that has
/// moved would be a verdict about neither.
pub(crate) fn part_target(
    body: &ModelBody,
    job: &CamJob,
    cell_mm: f64,
    offset: [f64; 3],
    limits: &mut Vec<String>,
) -> std::result::Result<(cam_verify::Target, Vec<[[f64; 3]; 3]>), String> {
    let triangles = part_triangles(body, job, cell_mm, offset)?;
    let (target, note) = cam_verify::Target::build(&triangles, job.stock_envelope(), cell_mm)?;
    // **The cell the program was planned on**, which is what bounds the check's one-cell excuse:
    // a surface pass's map is the only accuracy its plan could have had ([`CamJob::finest_surface_cell`]),
    // and a post gate that samples at another cell must judge the cut against the map the pass
    // actually read, not against its own resolution.
    let target = target.planned_at(job.finest_surface_cell().unwrap_or(cell_mm));
    if let Some(note) = note {
        limits.push(note);
    }
    Ok((target, triangles))
}

/// The part's place in the blank, as **one setup** sees it.
///
/// A flat job's first setup is the job's own `part_offset`. A later flat setup is the blank turned
/// over, so the part's place turns with it: the blank's thickness less the part's own height, less
/// the offset the first setup had above the part (the material that was under the part is over it
/// now), and the lateral offset mirrored in the axis the turn mirrors. Reading the first setup's
/// offset for the second is what made a flipped setup look like **a design that had changed** to
/// every caller that builds a surface (`part_target`) — and a cut against the wrong side of the
/// part read as a gouge to the ones that do not.
pub(crate) fn part_offset_of(job: &CamJob, setup: u8) -> [f64; 3] {
    let o = job.setup.stock.part_offset;
    if job.is_rotary() || setup == 0 {
        return o;
    }
    let mirrors_y = job.setup.placement(1).mirrors_y();
    let (x, y) = if mirrors_y { (o[0], -o[1]) } else { (-o[0], o[1]) };
    [x, y, job.stock.size[2] - job.part_size[2] - o[2]]
}

/// **The chord tolerance the CAM path tessellates a part at**, for a surface cell of
/// `cell_mm`: `part_triangles`, its A0 target and every caller that has to read the same
/// triangles this planner reads.
///
/// One number, named once: a body read at a different chord is a different triangulation, and
/// a defect measured on one of them is not a statement about the other.
pub(crate) fn part_tessellation_tol(cell_mm: f64) -> f64 {
    (cell_mm * 0.5).clamp(0.02, 0.25)
}

/// The part's triangles in one setup's stock frame, at half a cell: what the A0 target, a rotary
/// setup's turned target and a flipped setup's turned target are all made of.
///
/// `offset` is that setup's own place for the part — see [`part_offset_of`]. The body has to be in
/// the same turn as the offset: `body_for_setup` and `cam_flip::flipped_body` are what put it there.
pub(crate) fn part_triangles(body: &ModelBody, job: &CamJob, cell_mm: f64, offset: [f64; 3]) -> std::result::Result<Vec<[[f64; 3]; 3]>, String> {
    let bounds = super::face::part_box(&body.body);
    let size = [bounds.max.x - bounds.min.x, bounds.max.y - bounds.min.y, bounds.max.z - bounds.min.z];
    let centre = Vec2::new((bounds.min.x + bounds.max.x) / 2.0 - offset[0], (bounds.min.y + bounds.max.y) / 2.0 - offset[1]);
    // A rotary job's stock is centred on the part's own axis, so its top is half the blank above
    // the part's centre; a flat job's stock stands on the part's bottom.
    let top = if job.is_rotary() {
        // The stock's top in the model is the job's own datum: the frame was built so that Z = 0
        // is the highest the blank ever reaches, which for a bar is a corner above the face its
        // sections are planned on.
        job.frame.top
    } else {
        bounds.min.z - offset[2] + job.stock.size[2]
    };
    let moved = (0..3).any(|i| (size[i] - job.part_size[i]).abs() > 0.05)
        || (centre.x - job.frame.centre.x).abs() > 0.05
        || (centre.y - job.frame.centre.y).abs() > 0.05
        || (top - job.frame.top).abs() > 0.05;
    if moved {
        return Err(format!(
            "the design has changed since the job was planned: `{}` is {:.2} x {:.2} x {:.2} mm at ({:.2}, {:.2}) but the job was planned for {:.2} x {:.2} x {:.2} mm at ({:.2}, {:.2}); plan the job again and then check it",
            job.body,
            size[0],
            size[1],
            size[2],
            centre.x,
            centre.y,
            job.part_size[0],
            job.part_size[1],
            job.part_size[2],
            job.frame.centre.x,
            job.frame.centre.y
        ));
    }
    let tol = part_tessellation_tol(cell_mm);
    let mesh = body
        .body
        .mesh(&solidcraft_kernel::MeshTolerance::chord(tol))
        .map_err(|e| format!("the part's own surfaces could not be triangulated: {e}"))?;
    let mut triangles: Vec<[[f64; 3]; 3]> = Vec::with_capacity(mesh.triangles.len());
    for t in &mesh.triangles {
        let (Some(a), Some(b), Some(c)) = (mesh.positions.get(t[0] as usize), mesh.positions.get(t[1] as usize), mesh.positions.get(t[2] as usize))
        else {
            continue;
        };
        let put = |p: &Vec3| [p.x - job.frame.centre.x, p.y - job.frame.centre.y, p.z - job.frame.top];
        triangles.push([put(a), put(b), put(c)]);
    }
    Ok(triangles)
}

/// Everything a job asks of one machine, checked in one place: its stock, its tool and every
/// planned operation's deepest point.
///
/// Creation, a machine switch (`machine.set`) and export all call this, so a job cannot be
/// accepted where it was built and refused later for a reason the caller could have been told
/// at the start.
pub(crate) fn check_job(profile: &MachineProfile, job: &CamJob) -> machine::Checked {
    profile.check_stock(job.stock.size)?;
    // The same placement question the plan asked, against the profile this job is being run on:
    // `machine.set` can re-point a job at a machine with a smaller plate, and a blank that would
    // then be in the air has to be refused there rather than at the first cut.
    profile.place_stock([job.stock.size[0], job.stock.size[1]], job.blank.centre)?;
    // Every cutter, not only the first: a job that cuts with three tools has three shanks to
    // hold, three numbers the rack has to reach and three sets of numbers to survive.
    for t in &job.tools {
        profile.check_cutter(t.number, t.shank)?;
        profile.check_feed(t.settings.feed)?;
        profile.check_plunge(t.settings.plunge)?;
        profile.check_rpm(t.tool.rpm)?;
    }
    profile.check_clearance(job.settings.safe_z)?;
    profile.check_clearance(job.settings.retract_z)?;
    profile.check_plan(job.deepest(), job.stock_envelope()[2])
}

/// How an arc is chorded for a viewer: the middle of the circle between two angles.
pub(super) fn arc_point(centre: [f64; 2], radius: f64, angle: f64) -> [f64; 2] {
    [centre[0] + radius * angle.cos(), centre[1] + radius * angle.sin()]
}

/// The sweep of an arc from `start` to `end` about `centre`, radians, signed (clockwise is
/// negative), or `None` when the endpoints do not sit on one circle.
pub(super) fn arc_sweep(start: [f64; 2], end: [f64; 2], centre: [f64; 2], clockwise: bool) -> Option<(f64, f64, f64)> {
    let radius = ((start[0] - centre[0]).powi(2) + (start[1] - centre[1]).powi(2)).sqrt();
    let r_end = ((end[0] - centre[0]).powi(2) + (end[1] - centre[1]).powi(2)).sqrt();
    if radius <= 1e-9 || (radius - r_end).abs() > radius * 1e-3 + 1e-6 {
        return None;
    }
    let a0 = (start[1] - centre[1]).atan2(start[0] - centre[0]);
    let a1 = (end[1] - centre[1]).atan2(end[0] - centre[0]);
    let tau = std::f64::consts::TAU;
    let mut sweep = if clockwise { a0 - a1 } else { a1 - a0 };
    while sweep <= 0.0 {
        sweep += tau;
    }
    if (start[0] - end[0]).abs() < 1e-9 && (start[1] - end[1]).abs() < 1e-9 {
        sweep = tau;
    }
    Some((a0, if clockwise { -sweep } else { sweep }, radius))
}

/// The height the post retreats to after `op`, above the blank's top.
///
/// Every operation's segments are followed by a bare Z move to this height
/// (`vendor/solidcraft-cam/post/src/program.rs:457`), so the next operation's first rapid begins
/// here and **not** where the previous cut stopped. The checker and the simulator both read it
/// so they judge the motion the file contains: joining two operations end to end invents a
/// diagonal through the part that the machine never makes.
pub(crate) fn retract_of(op: &Operation) -> f64 {
    if op.settings.retract_z.is_finite() {
        op.settings.retract_z
    } else {
        crate::cmd::cam_readback::DEFAULT_RETRACT_Z
    }
}

/// The last cut of an operation, as the boundary lift needs it: where the tool stopped and what
/// wrote it there.
#[derive(Clone, Debug)]
pub(crate) struct LastCut {
    /// The point the cut stopped at, in the operation's own frame.
    pub end: [f64; 3],
    /// The operation the cut belongs to — the lift is attributed to it, because the post writes
    /// the lift at the end of that operation and the line map keys moves by operation and segment.
    pub op: String,
    pub slot: i64,
    pub radius: f64,
    /// The index of that operation's last segment, which the line map resolves the lift through.
    pub seg: u32,
    /// The height its operation retreats to (`retract_of`), which is where the lift ends.
    pub retract: f64,
}

/// The bare Z lift the post writes **between** two operations, as a move the check can walk: from
/// the point the previous cut stopped, straight up to the height that operation retreats to.
///
/// This is the move `em.rapid_z` writes after an operation's last segment
/// (`vendor/solidcraft-cam/post/src/program.rs:457`). It has no planned segment of its own, so the
/// caller attributes it to the operation that just finished; its purpose in the stream is that the
/// travel which opens the next operation starts at this plane instead of along a diagonal from the
/// bottom of the last cut.
///
/// `None` when the last cut already stands at or above the plane: the post's `rapid_z` then writes
/// nothing, and a program whose operations end above the retract plane stays exactly as it was.
pub(crate) fn retract_move(from: [f64; 3], plane: f64, op: &str, slot: i64, radius: f64) -> Option<CamMoveView> {
    if from[2] >= plane - 1e-9 {
        return None;
    }
    let rise = plane - from[2];
    Some(CamMoveView {
        start: Some(from),
        end: [from[0], from[1], plane],
        kind: "rapid".to_string(),
        feed: DEFAULT_RAPID_MM_MIN,
        seconds: rise / DEFAULT_RAPID_MM_MIN * 60.0,
        op: op.to_string(),
        slot,
        radius,
        a: None,
    })
}

/// Put the post's boundary lift in front of the operation that follows `last`.
///
/// The lift is the bare `G0 Z<retract>` the post writes at the end of every operation, made a move
/// so that the checker, the simulator and the viewer walk the same stream the machine runs. The
/// operation's first move then starts at the top of it — the cutter is up there when the file
/// reaches that travel — so the rapid is no longer joined to the previous cut as a diagonal through
/// the part.
///
/// `segs` is parallel to `mine` and keys the line map. A lift inserted in front needs its own entry
/// (`last.seg`, the segment of the operation that just finished), or every move after it would be
/// attributed to the segment before it and a finding would name the wrong line.
///
/// Returns whether a lift was inserted. Nothing is inserted when the last cut already stood at or
/// above the retract plane, when there is no previous operation, or when the operation has no move
/// to lift away from.
pub(crate) fn lift_before(
    mine: &mut Vec<CamMoveView>,
    segs: Option<&mut Vec<u32>>,
    last: Option<&LastCut>,
) -> bool {
    let Some(last) = last else { return false };
    // An operation with no move has nothing to lift away from: a `drill` that matched no hole
    // plans no segment, and lifting here would put a bare Z in the stream for a tool that never
    // went down — and attribute it to that empty operation, whose segment index is not its own.
    if mine.is_empty() {
        return false;
    }
    let Some(lift) = retract_move(last.end, last.retract, &last.op, last.slot, last.radius) else {
        return false;
    };
    let top = lift.end;
    if let Some(first) = mine.first_mut() {
        // The first move now leaves from the top of the lift, where the machine stands when the
        // post reaches it. Its own start was the previous cut's end, which the lift has replaced.
        first.start = Some(top);
    }
    mine.insert(0, lift);
    if let Some(segs) = segs {
        segs.insert(0, last.seg);
    }
    true
}

/// The moves of one operation, timed at the rates the engine itself gave them, carrying the ATC
/// slot and the cutter radius of the tool the operation runs with.
pub(crate) fn push_moves(
    op: &Operation,
    slot: i64,
    radius: f64,
    cur: &mut Option<[f64; 3]>,
    chord: f64,
    out: &mut Vec<CamMoveView>,
    segs: &mut Vec<u32>,
) -> f64 {
    let mut total = 0.0;
    for (seg_index, seg) in op.segments.iter().enumerate() {
        let seg_index = u32::try_from(seg_index).unwrap_or(u32::MAX);
        let to = seg.to();
        let from = *cur;
        // An arc is chorded for the viewer only; the post emits the real G2/G3.
        if let Segment::Arc { to, arc, feed } = seg {
            if let Some(p) = from {
                if let Some((a0, sweep, arc_r)) = arc_sweep([p[0], p[1]], [to[0], to[1]], arc.center, arc.clockwise) {
                    let step = if arc_r > chord { 2.0 * (1.0 - (chord / arc_r).min(1.0)).acos() } else { std::f64::consts::FRAC_PI_2 };
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
                    let n = ((sweep.abs() / step.max(1e-3)).ceil() as u32).clamp(1, 128);
                    let rate = feed.filter(|f| f.is_finite() && *f > 0.0).unwrap_or(op.settings.feed);
                    let mut prev: [f64; 3] = p;
                    for k in 1..=n {
                        #[allow(clippy::cast_precision_loss)]
                        let f = f64::from(k) / f64::from(n);
                        let xy = arc_point(arc.center, arc_r, a0 + sweep * f);
                        let z = p[2] + (to[2] - p[2]) * f;
                        let end = [xy[0], xy[1], z];
                        let len = ((end[0] - prev[0]).powi(2) + (end[1] - prev[1]).powi(2) + (end[2] - prev[2]).powi(2)).sqrt();
                        let seconds = if rate > 0.0 { len / rate * 60.0 } else { 0.0 };
                        total += seconds;
                        out.push(CamMoveView {
                            start: Some(prev),
                            end,
                            kind: "arc".to_string(),
                            feed: rate,
                            seconds,
                            op: op.id.clone(),
                            slot,
                            radius,
                            a: None,
                        });
                        segs.push(seg_index);
                        prev = end;
                    }
                    *cur = Some(prev);
                    continue;
                }
            }
        }
        let (kind, rate) = match seg {
            Segment::Rapid { .. } => ("rapid", DEFAULT_RAPID_MM_MIN),
            Segment::Feed { feed, .. } => ("feed", *feed),
            Segment::Arc { feed, .. } => (
                "arc",
                feed.filter(|f| f.is_finite() && *f > 0.0).unwrap_or(op.settings.feed),
            ),
        };
        let len = from.map_or(0.0, |p| ((to[0] - p[0]).powi(2) + (to[1] - p[1]).powi(2) + (to[2] - p[2]).powi(2)).sqrt());
        let seconds = if rate > 0.0 { len / rate * 60.0 } else { 0.0 };
        total += seconds;
        out.push(CamMoveView { start: from, end: to, kind: kind.to_string(), feed: rate, seconds, op: op.id.clone(), slot, radius, a: None });
        segs.push(seg_index);
        *cur = Some(to);
    }
    total
}

/// **The bevel a deburr was asked for, measured on the stock it left.**
///
/// This is the check the card exists for: "did the deburr work?" has to be answerable, and it is
/// answered by measuring the mesh rather than by trusting the plan. For every rim the plan recorded,
/// the simulated field is sampled along the rim's **material** side — the side the bevel is cut into
/// — and the width of the band the pass really took off is read off it:
///
/// * a band at least as wide as the break asked for (to one cell, the field's own resolution) is the
///   bevel the plan promised;
/// * a band narrower than that is an arris **still standing**, and the length of rim it stands
///   along is the number the operator needs: it is what happens when the bit's flank cannot reach
///   the depth the break needs (a point too blunt, a waist too narrow) or when the pass was driven
///   past the flank so the groove's walls went vertical.
///
/// One finding per edge whose arris is standing over a measurable length, naming the edge, the
/// length still square, and the width the pass managed; and one line per deburr saying what was
/// measured, because a check that finds nothing has to say what it looked at.
pub(super) fn deburr_measured(
    job: &CamJob,
    stock: [f64; 3],
    cell_mm: f64,
    base: Option<&crate::cmd::cam_field::Field>,
    only: Option<u8>,
    // The operation ids of the program being checked, in its own order: a finding's `op` indexes
    // this list, and a row of another setup is not in it at all.
    order: &[String],
) -> (Vec<cam_verify::Finding>, Vec<String>) {
    use crate::cmd::cam_field::{self, Field};

    let planned = deburr_passes(job, order);
    if planned.is_empty() {
        return Default::default();
    }
    // The stock as the program leaves it: one more pass over the moves, at the cell the caller
    // asked the check to be made at.
    let (moves, _, _, _, op_starts) = sim::timed_moves_of_with_starts(job, only);
    let start = base.cloned().unwrap_or_else(|| Field::at_cell(stock, cell_mm));
    let mut cur_grid = start.clone();
    let mut cur_t = 0.0_f64;
    let mut probes = Vec::with_capacity(planned.len());
    for pass in &planned {
        let id = &pass.1;
        let t_before = op_starts.get(id).copied().unwrap_or(0.0);
        if t_before < cur_t {
            probes.push(probe_edges(job, pass, &cam_field::build(&moves, &start, t_before).grid));
        } else {
            if t_before > cur_t {
                cam_field::advance(&moves, &mut cur_grid, cur_t, t_before);
                cur_t = t_before;
            }
            probes.push(probe_edges(job, pass, &cur_grid));
        }
    }
    cam_field::advance(&moves, &mut cur_grid, cur_t, f64::INFINITY);
    finish_deburr(job, planned, probes, &cur_grid)
}

type DeburrPass = (usize, String, f64, f64, f64, cam_core::tool::Tool);
type EdgeProbe = (usize, crate::cmd::cam_edges::CutEdge, f64, Option<[f64; 3]>);
type EdgeReport = (Vec<cam_verify::Finding>, Vec<String>);

fn deburr_passes(job: &CamJob, order: &[String]) -> Vec<DeburrPass> {
    // Which operations are deburrs, with the break each was asked for and the depth the relation
    // gives for it. Read from the document's operation, through the same `Tool` the plan read.
    let mut planned: Vec<DeburrPass> = Vec::new();
    for op in &job.operations {
        // **The position in the program, not in the job.** A finding's `op` is read back as an
        // index into the list of the program being checked (`checks.rs`'s `op_ids`), so a row's
        // position in the job hands its finding to whichever row of *this* program holds that
        // number — and after a row anywhere in the job is removed, that is a different row.
        let Some(index) = order.iter().position(|id| id == &op.id) else {
            continue;
        };
        let Some(place) = job.placement.get(&op.id) else { continue };
        if place.edges.is_empty() {
            continue;
        }
        let spec = job.setup.operations.iter().find(|s| s.id == op.id);
        let Some(width) = spec.and_then(|s| s.width) else { continue };
        let Some(tool) = job.tool_for(spec.and_then(|s| s.tool)) else {
            continue;
        };
        let tip_off = tool.tool.default_chamfer_tip_offset(width / 2.0);
        let Some((_, wall_leg)) = tool.tool.edge_break_legs_at_offset(width, tip_off) else {
            continue;
        };
        let tip_depth = tool.tool.edge_break_depth_at_offset(width, tip_off).unwrap_or(wall_leg);
        planned.push((index, op.id.clone(), width, wall_leg, tip_depth, tool.tool.clone()));
    }
    planned
}

fn probe_edges(job: &CamJob, pass: &DeburrPass, before_grid: &crate::cmd::cam_field::Field) -> Vec<EdgeProbe> {
    let (_, id, width, depth, tip_depth, tool) = pass;
    let Some(place) = job.placement.get(id) else { return Vec::new() };
    let (top_leg, depth, tip_depth) = (*width / 2.0, *depth, *tip_depth);
    let cell = before_grid.cell_size()[0].max(1e-6);
    let mut probes = Vec::new();
    for (edge, e) in place.edges.iter().enumerate() {
        if e.rim.len() < 3 {
            continue;
        }
        // When the deburr followed an as-cut filleted rim (due to a prior cylindrical cutter
        // leaving concave corner fillets), evaluate both the pre-cut edge check and the bevel
        // measurement along EVERY surviving filleted loop (handling narrow-neck splits) with
        // explicit hole/outer classification.
        let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
        let eval_edges: Vec<_> = if let Some(paths) = place.deburr_coverage.get(&e.id) {
            paths
                .spans
                .iter()
                .map(|path| {
                    let mut span = e.open_span(path);
                    if let Some((_, inside)) = &paths.cad_parent {
                        span.material = if *inside {
                            crate::cmd::cam_edges::Material::Inside
                        } else {
                            crate::cmd::cam_edges::Material::Outside
                        };
                    }
                    span
                })
                .collect()
        } else if e.prior_cutter_radius.is_some() {
            let rims = cam_core::ops::deburr::filleted_rims_for(&e.rim, is_hole, e.prior_cutter_radius);
            if rims.is_empty() {
                vec![e.clone()]
            } else {
                rims.into_iter()
                    .map(|filleted| {
                        let mut len = 0.0;
                        for pair in filleted.windows(2) {
                            len += pair[0].dist(pair[1]);
                        }
                        if let (Some(a), Some(b)) = (filleted.first(), filleted.last()) {
                            len += a.dist(*b);
                        }
                        let mut ce = e.clone();
                        ce.rim = filleted;
                        ce.length = len;
                        ce
                    })
                    .collect()
            }
        } else {
            vec![e.clone()]
        };
        // Expand active holding-tab bridges by the chamfer cone radius at each tab's top plus
        // a tight 0.20 mm margin (matching the planner's 0.15 mm clearance) so `edge_bevel`
        // skips ONLY genuine holding tabs and never suppresses `edge_left` on non-tab rims.
        let z_cut = e.above - tip_depth;
        let expanded_keepouts: Vec<_> = e
            .tab_keepouts
            .iter()
            .filter(|t| t.top_z.is_finite() && z_cut < t.top_z - 1e-4)
            .map(|t| {
                let h = (t.top_z - z_cut).max(0.0);
                let cone_r = tool.half_width_at(h).unwrap_or_else(|| tool.radius());
                cam_core::ops::deburr::TabKeepout {
                    from: t.from,
                    to: t.to,
                    radius: t.radius + cone_r + 0.20,
                    top_z: t.top_z,
                    kerf_normal: t.kerf_normal,
                    kerf_width: t.kerf_width,
                }
            })
            .collect();
        for mut eval_edge in eval_edges {
            eval_edge.tab_keepouts = expanded_keepouts.clone();
            // Verify that this rim was actually a cut edge on the stock *before* this deburr ran:
            // if both sides of the rim are still uncut solid stock at `e.above`, the chamfer bit
            // is cutting a V-groove into a flat face instead of breaking a cut arris.
            let (groove, first_groove) = edge_uncut_length(before_grid, &eval_edge, top_leg, depth, cell);
            probes.push((edge, eval_edge, groove, first_groove));
        }
    }
    probes
}

fn finish_deburr(job: &CamJob, planned: Vec<DeburrPass>, probes: Vec<Vec<EdgeProbe>>, field: &crate::cmd::cam_field::Field) -> EdgeReport {
    let mut findings: Vec<cam_verify::Finding> = Vec::new();
    let mut said: Vec<String> = Vec::new();
    if planned.is_empty() {
        return (findings, said);
    }
    // Said first, because every deburr triggers it: the design's corner is square, and a chamfer the
    // design does not carry is material the check is right to call removed from the part — which is
    // why the band the pass takes off is declared on the target, and only a cut below the break is
    // still a gouge.
    said.push(
        "a deburr takes material off a corner the design carries as square, so the break it cuts is never a `gouge` of the part: the band \
         the flank removes, along each rim it follows and down to the depth the break relation gives, is declared to the check — a move \
         below that break is the one that would be claimed, and every other operation is still judged against the part's own surface"
            .to_string(),
    );
    let cell = field.cell_size()[0].max(1e-6);
    for ((index, id, width, depth, _, _), edges) in planned.into_iter().zip(probes) {
        let Some(place) = job.placement.get(&id) else { continue };
        let top_leg = width / 2.0;
        let mut legs: Vec<(String, f64)> = Vec::new();
        for (edge, eval_edge, groove, first_groove) in edges {
            let e = &place.edges[edge];
            let groove_threshold = 0.5_f64.max(eval_edge.length * 0.10);
            if groove > groove_threshold {
                let at = first_groove.unwrap_or([0.0, 0.0, e.above]);
                findings.push(cam_verify::Finding {
                    op_name: None,
                    kind: "deburr_no_edge",
                    severity: "failure",
                    op: index,
                    mover: 0,
                    at,
                    into: groove,
                    obstacle: None,
                    fixture: None,
                    part: None,
                    line: 0,
                    why: format!(
                        "`{}` ({}, {:.2} mm long) is not a cut edge on the stock before `{id}` runs: both sides of \
                             the rim are still uncut material at z = {:.2} mm over {groove:.2} mm of its length, so the \
                             chamfer bit would cut a groove into the face instead of breaking an edge",
                        e.id,
                        e.kind.as_str(),
                        eval_edge.length,
                        e.above
                    ),
                    fix: format!(
                        "cut the feature that creates `{}` before `{id}`, or use `edges: […]` from `cam.edges` \
                             (which follows the actual cut walls on the stock) instead of an uncut CAD face loop",
                        e.id
                    ),
                });
            }
            let (mean, standing, first_standing) = edge_bevel(field, &eval_edge, top_leg, depth, cell);
            legs.push((e.id.clone(), mean));
            // An edge is reported when a measurable length of it is still square: half a millimetre,
            // or a twentieth of it, whichever is larger — one cell of noise is not a finding.
            let threshold = 0.5_f64.max(eval_edge.length * 0.05);
            if standing > threshold {
                let at = first_standing.unwrap_or([0.0, 0.0, e.above]);
                findings.push(cam_verify::Finding {
                    op_name: None,
                    kind: "edge_left",
                    severity: "failure",
                    op: index,
                    mover: 0,
                    at,
                    into: standing,
                    obstacle: None,
                    fixture: None,
                    part: None,
                    line: 0,
                    why: format!(
                        "`{}` ({}, {:.2} mm long, the {:.1}° arris between z = {:.2} and z = {:.2} mm) is still a \
                             square corner over {standing:.2} mm of its length: the pass breaks {mean:.2} mm of the \
                             {top_leg:.2} mm a {width:.2} mm edge break asks for",
                        e.id,
                        e.kind.as_str(),
                        eval_edge.length,
                        e.dihedral_deg,
                        e.above,
                        e.below
                    ),
                    fix: format!(
                        "the bit's flank does not reach the depth a {width:.2} mm break needs ({depth:.3} mm): mount a \
                             sharper point or a wider waist, or ask `cam.edges` which rim this is and cut it at the break \
                             that bit can make"
                    ),
                });
            }
        }
        let list = legs
            .iter()
            .map(|(id, mm)| format!("{id} {mm:.2} mm"))
            .collect::<Vec<_>>()
            .join(", ");
        said.push(format!(
            "the deburr `{id}` was measured on the simulated stock at {cell:.2} mm: the bevel it left is {list}, and a \
             {:.2} mm break asks for {top_leg:.2} mm of it (one cell of the field is {cell:.2} mm, so a band narrower \
             than two cells is measured to one)",
            width
        ));
    }
    (findings, said)
}

struct DeburrSweep<'a> {
    job: &'a CamJob,
    planned: Vec<DeburrPass>,
    boundaries: Vec<usize>,
    end: usize,
    probes: Vec<Vec<EdgeProbe>>,
    result: Option<EdgeReport>,
}

#[cfg(test)]
pub(super) fn observed_deburr(job: &CamJob, cell: f64, full: bool) -> Option<EdgeReport> {
    let mut program = cam_verify::program_of_setup(job, 0);
    if full {
        program.ops.first_mut()?.tab_height = Some(0.2);
    }
    let order: Vec<_> = program.ops.iter().map(|op| op.id.clone()).collect();
    let mut edges = DeburrSweep::new(job, &program, Some(0), &order)?;
    let _ = cam_verify::verify_observed(
        &program,
        job.stock.size,
        cell,
        None,
        cam_verify::NO_LIMIT,
        &cam_verify::Bench::default(),
        true,
        None,
        &[],
        cam_verify::FlexSetup {
            walls: &[], setup: 0, fail_um: None,
            tools: &[],
            stock: None,
            cantilever: false,
            modulus: None,
        },
        Some(&mut edges),
    );
    edges.result
}

impl<'a> DeburrSweep<'a> {
    fn new(job: &'a CamJob, program: &cam_verify::Program, only: Option<u8>, order: &[String]) -> Option<Self> {
        if job.is_rotary() || !job.placement.values().any(|p| !p.edges.is_empty()) {
            return None;
        }
        let planned = deburr_passes(job, order);
        if planned.is_empty() || planned.windows(2).any(|w| w[0].0 >= w[1].0) {
            return None;
        }
        // A boundary lift belongs to the preceding op in verification, but
        // playback puts it at the start of the next row. Match the actual
        // simulation clock and cutter profiles, including zero-time moves.
        let (moves, _, _, _, starts) = sim::timed_moves_of_with_starts(job, only);
        if moves.len() != program.moves.len() || program.moves.windows(2).any(|w| w[0].op > w[1].op) {
            return None;
        }
        let mut boundaries = Vec::new();
        let mut last = 0.0;
        for pass in &planned {
            let t = *starts.get(&pass.1)?;
            if !t.is_finite() || t < last {
                return None;
            }
            boundaries.push(moves.partition_point(|m| m.t0 < t));
            last = t;
        }
        for (m, v) in moves.iter().zip(&program.moves) {
            if !m.t1.is_finite() || m.t1 < m.t0 || m.from != v.from || m.to != v.to {
                return None;
            }
            // Advance interpolates the endpoint even for a whole move.
            // Near the stock plane use replay if its skip differs from
            // the verifier's conservative above-stock guard.
            let (z0, z1) = (m.from[2], m.to[2]);
            let cuts = z0 < -1e-9 || z0 + (z1 - z0) < -1e-9;
            if !cuts {
                let guard = 8.0 * f64::EPSILON * (1.0 + z0.abs() + z1.abs());
                if !guard.is_finite() || z0.min(z1) < -1e-9 + guard {
                    return None;
                }
                continue;
            }
            if m.radius != v.radius.max(1e-6)
                || m.tip != cam_verify::sweep_tip(program.tools.get(v.slot))
                || (m.t1 == m.t0 && (m.t0 == 0.0 || planned.iter().any(|p| starts[&p.1] == m.t0)))
            {
                return None;
            }
        }
        Some(Self {
            job,
            planned,
            boundaries,
            end: moves.len(),
            probes: Vec::new(),
            result: None,
        })
    }
}

// Both probes read only material, depth and end_at. DepthOnly updates the
// same depth against the same fixed ends on unsplit stock. Split bands and
// tabs already force Full. Neither probe reads cover or subcell intervals.
impl cam_verify::SweepObserver for DeburrSweep<'_> {
    fn before_move(&mut self, index: usize, field: &crate::cmd::cam_field::Field) {
        while self.boundaries.get(self.probes.len()) == Some(&index) {
            self.probes.push(probe_edges(self.job, &self.planned[self.probes.len()], field));
        }
        if index == self.end && self.probes.len() == self.planned.len() {
            self.result = Some(finish_deburr(
                self.job,
                std::mem::take(&mut self.planned),
                std::mem::take(&mut self.probes),
                field,
            ));
        }
    }
}

/// **How one rim's bevel measures**, mm: the mean width of the band the pass left along it, how
/// much of its length is still a square corner, and where the first of that length is.
///
/// The rim is walked in steps of two cells — a shorter step would read the field's own resolution
/// twice over — and at every sample the band is measured on the **material's** side of the line.
/// The material's side is the loop's outward normal or inward one, which the rim's own record
/// already decided: a pocket is broken from the top face inward across the line, an island from
/// the island outward.
pub(super) fn edge_bevel(
    field: &crate::cmd::cam_field::Field,
    e: &crate::cmd::cam_edges::CutEdge,
    top_leg: f64,
    depth: f64,
    cell: f64,
) -> (f64, f64, Option<[f64; 3]>) {
    use crate::cmd::cam_edges::Material;
    // **The walk is by arc length, not by point.** A rim a cut leaves is a fine polyline — the bore
    // of the card's fixture is 540 points 0.035 mm apart — and stepping once per point while adding
    // a whole sampling step to the standing length reported 108 mm of a rim 18.849 mm long. One
    // sample every `step` millimetres along the line is what the sentence ("still a square corner
    // over N mm of its length") counts, and it cannot exceed the rim.
    let n = e.rim.len();
    if n < 2 {
        return (0.0, 0.0, None);
    }
    let area = if e.closed { rim_area(&e.rim) } else if e.material == Material::Outside { -1.0 } else { 1.0 };
    let mut seg_len = Vec::with_capacity(n);
    let mut total = 0.0_f64;
    for k in 0..if e.closed { n } else { n - 1 } {
        let l = e.rim[k].dist(e.rim[(k + 1) % n]);
        seg_len.push(l);
        total += l;
    }
    if total <= 1e-9 {
        return (0.0, 0.0, None);
    }
    let step = (cell * 2.0).max(0.2).min(total);
    let mut standing = 0.0_f64;
    let mut measured = 0.0_f64;
    let mut samples = 0usize;
    let mut first_standing: Option<[f64; 3]> = None;
    let mut s = 0.0_f64;
    let mut k = 0usize;
    let mut seg_at = 0.0_f64;
    while s < total {
        while k + 1 < seg_len.len() && s >= seg_at + seg_len[k] {
            seg_at += seg_len[k];
            k += 1;
        }
        let a = e.rim[k];
        let b = e.rim[(k + 1) % n];
        let len = seg_len[k];
        if len <= 1e-12 {
            s += step;
            continue;
        }
        let d = ((b.x - a.x) / len, (b.y - a.y) / len);
        let t = (s - seg_at).clamp(0.0, len);
        let p = (a.x + d.0 * t, a.y + d.1 * t);
        if !e.tab_keepouts.is_empty() {
            let pt = cam_core::geom::P2::new(p.0, p.1);
            let on_tab = e
                .tab_keepouts
                .iter()
                .any(|tab| cam_core::ops::deburr::dist_to_tab_keepout(pt, tab) <= tab.radius);
            if on_tab {
                s += step;
                continue;
            }
        }
        let outward = if area >= 0.0 { (d.1, -d.0) } else { (-d.1, d.0) };
        let into = if e.material == Material::Outside { outward } else { (-outward.0, -outward.1) };
        let (leg, fine) = bevel_leg(field, p, into, top_leg, depth, cell);
        let span = step.min(total - s);
        if fine {
            measured += leg;
            samples += 1;
        } else {
            standing += span;
            if first_standing.is_none() {
                let z = field_depth(field, p.0, p.1);
                first_standing = Some([p.0, p.1, -z]);
            }
        }
        s += step;
    }
    let mean = if samples > 0 { measured / samples as f64 } else { 0.0 };
    (mean, standing, first_standing)
}

/// **How wide the band the pass really took off is at one point**, mm along `into` (the material's
/// side of the rim), and whether that is the break that was asked for to within a cell.
///
/// The band is read against the **surface it was cut into**: the shallowest cell across the strip
/// is the top face, and a cell is part of the bevel when it stands at least a quarter of the break's
/// depth below that face. The last such cell, plus half a cell for where the band really ends
/// between two samples, is the leg.
fn bevel_leg(field: &crate::cmd::cam_field::Field, at: (f64, f64), into: (f64, f64), top_leg: f64, depth: f64, cell: f64) -> (f64, bool) {
    let reach = (top_leg * 2.0).max(cell * 3.0);
    let steps = ((reach / (cell * 0.5)).ceil() as usize).max(2);
    let mut probe: Vec<(f64, f64)> = Vec::with_capacity(steps + 1);
    let mut shallowest = f64::INFINITY;
    for k in 0..=steps {
        #[allow(clippy::cast_precision_loss)]
        let x = reach * k as f64 / steps as f64;
        let z = field_depth(field, at.0 + into.0 * x, at.1 + into.1 * x);
        shallowest = shallowest.min(z);
        probe.push((x, z));
    }
    if !shallowest.is_finite() {
        return (0.0, false);
    }
    // Any cut at all beyond the field's own rounding counts as part of the band: the threshold is
    // the step the walk itself calls a wall (`MIN_STEP_MM`), not a share of the break's depth — a
    // share of the depth would cut a triangular groove short and report a correct pass as standing.
    let floor = shallowest + (depth * 0.02).max(crate::cmd::cam_edges::MIN_STEP_MM);
    let mut last = 0.0_f64;
    for (x, z) in &probe {
        if *z >= floor {
            last = *x;
        }
    }
    let leg = (last + cell * 0.5).min(reach);
    (leg, leg + cell >= top_leg)
}

/// **How much of a rim has no cut wall on either side yet**, mm, on the stock *before* a deburr
/// runs. A real arris has material on `into` and a cut (or air outside the stock) on `-into`;
/// when both sides sit at `e.above`, running a chamfer bit on the line cuts a groove into a flat
/// face.
fn edge_uncut_length(
    before: &crate::cmd::cam_field::Field,
    e: &crate::cmd::cam_edges::CutEdge,
    top_leg: f64,
    depth: f64,
    cell: f64,
) -> (f64, Option<[f64; 3]>) {
    use crate::cmd::cam_edges::Material;
    let n = e.rim.len();
    if n < 2 {
        return (0.0, None);
    }
    let area = if e.closed { rim_area(&e.rim) } else if e.material == Material::Outside { -1.0 } else { 1.0 };
    let mut seg_len = Vec::with_capacity(n);
    let mut total = 0.0_f64;
    for k in 0..if e.closed { n } else { n - 1 } {
        let l = e.rim[k].dist(e.rim[(k + 1) % n]);
        seg_len.push(l);
        total += l;
    }
    if total <= 1e-9 {
        return (0.0, None);
    }
    let step = (cell * 2.0).max(0.2).min(total);
    let probe = top_leg.max(cell * 1.1);
    let face_d = (-e.above).max(0.0);
    let drop_tol = (depth * 0.5).max(crate::cmd::cam_edges::MIN_STEP_MM);
    let mut groove = 0.0_f64;
    let mut first_groove: Option<[f64; 3]> = None;
    let mut s = 0.0_f64;
    let mut k = 0usize;
    let mut seg_at = 0.0_f64;
    while s < total {
        while k + 1 < seg_len.len() && s >= seg_at + seg_len[k] {
            seg_at += seg_len[k];
            k += 1;
        }
        let a = e.rim[k];
        let b = e.rim[(k + 1) % n];
        let len = seg_len[k];
        if len <= 1e-12 {
            s += step;
            continue;
        }
        let d = ((b.x - a.x) / len, (b.y - a.y) / len);
        let t = (s - seg_at).clamp(0.0, len);
        let p = (a.x + d.0 * t, a.y + d.1 * t);
        if !e.tab_keepouts.is_empty() {
            let pt = cam_core::geom::P2::new(p.0, p.1);
            let on_tab = e
                .tab_keepouts
                .iter()
                .any(|tab| cam_core::ops::deburr::dist_to_tab_keepout(pt, tab) <= tab.radius);
            if on_tab {
                s += step;
                continue;
            }
        }
        let outward = if area >= 0.0 { (d.1, -d.0) } else { (-d.1, d.0) };
        let into = if e.material == Material::Outside { outward } else { (-outward.0, -outward.1) };
        let air = (-into.0, -into.1);
        let d_air = field_depth_or_air(before, p.0 + air.0 * probe, p.1 + air.1 * probe);
        let d_mat = field_depth_or_air(before, p.0 + into.0 * probe, p.1 + into.1 * probe);
        let span = step.min(total - s);
        if d_air < face_d + drop_tol && d_mat < face_d + drop_tol {
            groove += span;
            if first_groove.is_none() {
                first_groove = Some([p.0, p.1, e.above]);
            }
        }
        s += step;
    }
    (groove, first_groove)
}

/// The depth the field stands at `(x, y)` in stock coordinates, treating points outside the stock
/// or cut all the way through as full stock depth (air).
fn field_depth_or_air(field: &crate::cmd::cam_field::Field, x: f64, y: f64) -> f64 {
    if field.nx == 0 || field.ny == 0 {
        return field.stock;
    }
    let [cw, ch] = field.cell_size();
    let gx = (x + field.width / 2.0) / cw;
    let gy = (y + field.height / 2.0) / ch;
    if gx < 0.0 || gy < 0.0 || gx >= field.nx as f64 || gy >= field.ny as f64 {
        return field.stock;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i = (gx.floor() as usize).min(field.nx - 1);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j = (gy.floor() as usize).min(field.ny - 1);
    let idx = j * field.nx + i;
    if field.material.get(idx).copied().unwrap_or(1) == 0 {
        return field.stock;
    }
    let d = field.depth[idx];
    // On a flipped carried stock, a thin skin left by Setup A has `end_at(idx) < field.stock`
    // (air below the skin). Once Setup B cuts through the skin (`d >= end_at(idx) - 1e-6`), the
    // entire column is open air through to the bottom of the stock.
    if d >= field.end_at(idx) - 1e-6 {
        return field.stock;
    }
    d
}

/// The depth the field stands at one point in the stock frame, mm below the top.
fn field_depth(field: &crate::cmd::cam_field::Field, x: f64, y: f64) -> f64 {
    if field.nx == 0 || field.ny == 0 {
        return 0.0;
    }
    let [cw, ch] = field.cell_size();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i = (((x + field.width / 2.0) / cw).floor() as isize).clamp(0, field.nx as isize - 1) as usize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j = (((y + field.height / 2.0) / ch).floor() as isize).clamp(0, field.ny as isize - 1) as usize;
    field.depth[j * field.nx + i]
}

/// The signed area of a closed polyline, mm²: positive when it runs anticlockwise.
fn rim_area(rim: &[cam_core::geom::P2]) -> f64 {
    let n = rim.len();
    if n < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..n {
        let p = rim[i];
        let q = rim[(i + 1) % n];
        a += p.x * q.y - q.x * p.y;
    }
    a / 2.0
}

#[cfg(test)]
mod wafer_narrow_opening_tests {
    use super::open_place_needs_narrower_mill;

    /// A place the narrowest mounted mill cannot enter is declined by name; a place a cutter fits
    /// is still a failure; and a rack with no mill declines nothing by tooling. Exactly cutter-wide
    /// is the boundary the strict comparison protects: that place can be cut, so it is not waived.
    #[test]
    fn a_place_narrower_than_the_narrowest_mill_is_declined_by_the_tooling() {
        let cell = 0.091;
        let eighth_inch = 25.4 / 8.0;
        assert!(
            open_place_needs_narrower_mill(1.866, cell, Some(eighth_inch)),
            "a slit narrower than the smallest mounted mill has no cutter that can enter it"
        );
        assert!(
            !open_place_needs_narrower_mill(8.382, cell, Some(eighth_inch)),
            "a slot wider than the mill is not a tooling limit: the mill fits"
        );
        assert!(
            !open_place_needs_narrower_mill(2.987, cell, None),
            "with no mill in the rack there is no tooling limit to decline against"
        );
        let exactly = eighth_inch - cell;
        assert!(
            !open_place_needs_narrower_mill(exactly, cell, Some(eighth_inch)),
            "a place exactly one cutter wide is cuttable, not declined"
        );
    }
}
