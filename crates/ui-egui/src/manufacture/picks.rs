//! `manufacture` — picks.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// How far above the surface a callout's keyline starts, in mm. The line leaves the *material* the
/// callout names; a label lying in the cut it names is a label covering its own subject.
pub(super) const CALLOUT_LIFT_MM: f64 = 4.0;
/// The clear space between an operation's cut and the callout naming it, in points.
pub(super) const CALLOUT_GAP: f32 = 12.0;
/// The least clear space between two things a person has to read: two callouts, or a callout and a
/// tool's chip.
pub(super) const CALLOUT_SEP: f32 = 4.0;

/// One operation callout, laid out and waiting for a place on the frame.
pub(super) struct Callout {
    /// The text, already laid out: its size is its box, and the box is what gets placed.
    pub(super) galley: Arc<egui::Galley>,
    /// The point on the cut it names, on the surface — the dot at the foot of the keyline.
    pub(super) on_surface: Pos2,
    /// The same point lifted off the material, where the keyline leaves the stock.
    pub(super) lifted: Pos2,
    /// The screen box of everything this operation cut: the callout is placed outside it, never in
    /// the middle of the moves it is naming.
    pub(super) cut: Rect,
    /// How near the camera the point it names is. The nearer callout takes a contested place.
    pub(super) nearness: f32,
}

/// Where a callout's box goes: outside the work if there is room, outside its own cut always, clear
/// of every box already on the frame and of the frame's own furniture, and inside the viewport.
///
/// `None` when there is nowhere left. Two labels drawn through each other are two labels nobody
/// can read, so the caller drops the one that lost the place rather than stacking it on top of the
/// winner — the operation keeps its dot, and the cut still says which operation made it.
pub(super) fn place_callout(size: Vec2, cut: Rect, work: Rect, anchor: Pos2, taken: &[Rect], r: Rect) -> Option<Rect> {
    let frame = r.shrink(CALLOUT_SEP);
    // The clamp keeps a box on the frame; it is only ever applied along the axis *parallel* to the
    // cut's edge, because clamping the other axis is what would push the box back into the cut.
    let clamp_x = |left: f32| left.clamp(frame.left(), (frame.right() - size.x).max(frame.left()));
    let clamp_y = |top: f32| top.clamp(frame.top(), (frame.bottom() - size.y).max(frame.top()));
    let clear = |b: &Rect| frame.contains_rect(*b) && taken.iter().all(|o| !o.expand(CALLOUT_SEP).intersects(*b));
    let cx = clamp_x(anchor.x - size.x * 0.5);
    let cy = clamp_y(anchor.y - size.y * 0.5);
    // Two rounds. Off *all* the work first — a callout belongs off the material it describes, and a
    // whole-face pass covers the plate, so "outside my own cut" is not enough to keep it off
    // somebody else's moves. Then, when the frame has no margin left (a blank that fills it), off
    // its own cut alone: on another pass's ink is readable, a label lost off the edge is not.
    for around in [work, cut] {
        // Above the cut first — a callout is read before the work it names, and up is where the
        // eye goes — then below it, then beside it. Each side is offered at four distances: the
        // further ones are what separates two callouts whose cuts share an edge, and the
        // row-by-row drift is what keeps a callout off the one already placed above its neighbour.
        // The clear ones are tried nearest the point they name, so the keyline is as short as the
        // margin allows.
        let mut tries: Vec<(f32, Rect)> = Vec::new();
        for step in 0..4 {
            let step = step as f32 * (size.y + CALLOUT_SEP);
            for b in [
                Rect::from_min_size(pos2(cx, around.top() - CALLOUT_GAP - step - size.y), size),
                Rect::from_min_size(pos2(cx, around.bottom() + CALLOUT_GAP + step), size),
                Rect::from_min_size(pos2(around.left() - CALLOUT_GAP - size.x, clamp_y(cy + step)), size),
                Rect::from_min_size(pos2(around.right() + CALLOUT_GAP, clamp_y(cy - step)), size),
            ] {
                let reach = b.clamp(anchor) - anchor;
                tries.push((reach.length_sq(), b));
            }
        }
        tries.sort_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, found)) = tries.into_iter().find(|(_, b)| clear(b)) {
            return Some(found);
        }
    }
    None
}

/// The operation callouts: what each operation cut, at what depth, on the face it cut.
///
/// Drawn last, and placed rather than stamped: every callout sits outside the screen box of its
/// own operation's moves, with a keyline that leaves the surface and meets the box's nearest edge.
/// They are drawn in two passes — the keylines of all of them, then the boxes of all of them — so a
/// leader that has to cross another callout passes *under* it and is hidden by it instead of being
/// drawn through its text.
///
/// `taken` is the frame's other ink that a label must not cover: the tool's chip, and the legend.
pub(super) fn draw_callouts(
    painter: &egui::Painter,
    view: &CamView,
    fitted: &View3,
    job: &Value,
    path: &Path,
    size: [f64; 3],
    panel: Panel,
    sim_min_z: f64,
    r: Rect,
    taken: &[Rect],
    t: &solidcraft_theme::Tokens,
) {
    let simulating = panel == Panel::Simulate;
    let mut calls: Vec<Callout> = Vec::new();
    // A whole-sheet job has tens of thousands of moves and the box is all this asks of them, so
    // the moves are sampled: a box within one move's width of the true one is a box nothing can
    // see the difference in, and a per-frame pass over every move is not free.
    let stride = (path.moves.len() / 512).max(1);
    for op in job["operations"].as_array().into_iter().flatten() {
        let Some(z) = op["min_z"].as_f64() else {
            continue;
        };
        let id = op["id"].as_str().unwrap_or_default();
        // Part way through the program the deeper cuts have not happened yet, and a callout
        // pointing at a floor that is still solid stock is a callout that lies.
        if simulating && sim_min_z > z + 0.05 {
            continue;
        }
        let (mut cut, mut floor) = (Rect::NOTHING, Vec::new());
        for (i, m) in path.moves.iter().enumerate().step_by(stride) {
            if m.rapid || path.op_of(i) != id {
                continue;
            }
            for p in [m.from, m.to] {
                cut = cut.union(Rect::from_min_size(view.at(p[0], p[1], p[2]), Vec2::ZERO));
            }
            if m.to[2] <= z + 0.01 {
                floor.push(m.to);
            }
        }
        // The point it names: the middle of the moves that reach the operation's own depth — the
        // cut itself, not the approach to it.
        let Some(p) = floor.get(floor.len() / 2).copied() else {
            continue;
        };
        if !cut.is_finite() {
            continue;
        }
        let through = (size[2] + z).abs() < 0.05;
        let what = if through { "cut through" } else { "floor" };
        let label = format!("{id} · {what} {z:.2} mm");
        let galley = painter.layout_no_wrap(label, egui::FontId::proportional(t.font_label), t.text);
        calls.push(Callout {
            galley,
            on_surface: view.at(p[0], p[1], z),
            lifted: view.at(p[0], p[1], z + CALLOUT_LIFT_MM),
            cut,
            nearness: fitted.nearness(p[0], p[1], z),
        });
    }
    // The nearer callout is placed first, so when two cuts leave one clear place between them the
    // one in front keeps it and the one behind gives way.
    calls.sort_by(|a, b| b.nearness.total_cmp(&a.nearness));
    // All the work on the frame, as one box: the first thing a callout tries to stand clear of.
    let work = calls.iter().fold(Rect::NOTHING, |b, c| b.union(c.cut));
    let mut occupied: Vec<Rect> = taken.to_vec();
    let mut shown: Vec<(Rect, &Callout)> = Vec::new();
    // Cap simultaneous floating callouts so large jobs (e.g. 84 ops) stay legible rather than
    // burying the stock in dozens of leader lines.
    const MAX_CALLOUTS: usize = 8;
    for c in &calls {
        if shown.len() >= MAX_CALLOUTS {
            break;
        }
        let size = c.galley.size() + vec2(12.0, 6.0);
        if let Some(place) = place_callout(size, c.cut, work, c.lifted, &occupied, r) {
            occupied.push(place);
            shown.push((place, c));
        }
    }
    // Keylines first, boxes second: a leader that crosses another label is then under it.
    for (place, c) in &shown {
        let end = pos2(c.lifted.x.clamp(place.left(), place.right()), c.lifted.y.clamp(place.top(), place.bottom()));
        painter.circle_filled(c.on_surface, 2.5, t.accent);
        painter.add(egui::Shape::line(vec![c.on_surface, c.lifted, end], egui::Stroke::new(1.0, t.accent.gamma_multiply(0.8))));
    }
    for (place, c) in &shown {
        painter.rect_filled(place.expand(1.0), 0, t.border);
        painter.rect_filled(*place, 0, crate::manufacture::scene_palette::SCENE.label_plate);
        painter.galley(place.min + vec2(6.0, 3.0), c.galley.clone(), t.text);
    }
}

/// One loop of the machined face as `cam.job` reports it: the boundary, and where its label sits.
#[derive(Clone)]
pub(super) struct LoopPick {
    pub(super) ordinal: u64,
    pub(super) depth: u64,
    pub(super) points: Vec<[f64; 2]>,
    pub(super) centroid: [f64; 2],
    /// Where a click on this loop means it: the centroid unless that falls inside a deeper loop —
    /// the centre of a plate with a pocket in it is inside the pocket — in which case the nearest
    /// point of the loop's own material.
    pub(super) spot: [f64; 2],
}

/// A loop a click bound, and the operation it binds it to: what [`draw_region`] hands to
/// [`apply_region_pick`] once the frame it was picked from is drawn.
pub(super) struct RegionPick {
    pub(super) id: String,
    pub(super) ordinal: u64,
    /// Where the click landed, in the job's own frame, and the face height it is resolved at.
    pub(super) spot: [f64; 2],
    pub(super) face_z: f64,
}

/// Toggle one plate hole in the mounting-hole selection.
///
/// A plain click is "this hole, and only this one" — unless it is already chosen, where it means
/// "not this one" — and shift-click is "add that one too", which is how a short run of three holes
/// is picked without re-picking the first two. The pair kept is the id on the plate and the
/// operator's own depth for it (empty: the operation's depth).
pub(super) fn toggle_bed_hole(picked: &mut Vec<(String, String)>, id: &str, extend: bool) {
    if let Some(i) = picked.iter().position(|(have, _)| have.eq_ignore_ascii_case(id)) {
        picked.remove(i);
        return;
    }
    if !extend {
        picked.clear();
    }
    picked.push((id.to_string(), String::new()));
}

/// Draw the face's loops over the stock, highlight the current operation's region, and report the
/// loop a click bound.
///
/// Painted **under** the toolpaths ([`Paint::Region`]): the region is context for the work, and a
/// highlight that dims the moves inside it hides the thing it is a highlight for. Binding the loop
/// is not done here — that changes the plan, and the plan is not changed half way through a frame;
/// this only says which loop the click meant.
///
/// The loops are `cam.job`'s own (`loops[].points`, in the ordinals a region names), so the picture
/// and the plan cannot disagree about which loop is which. Loop 1 is the face's outline — clicking
/// its material puts the operation back on the whole face — and every other loop bounds a void: a
/// pocket's mouth or a hole, which is the part of a face you actually want to cut.
pub(super) fn draw_region(
    app: &SolveApp,
    painter: &egui::Painter,
    view: &View3,
    r: Rect,
    click: Option<Pos2>,
    t: &solidcraft_theme::Tokens,
) -> Option<RegionPick> {
    let job = app.manufacture.job.as_ref()?;
    let face_z = job["face_z"].as_f64().unwrap_or(0.0);
    let loops: Vec<LoopPick> = {
        let mut built: Vec<LoopPick> = job["loops"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|l| {
                let points: Vec<[f64; 2]> = l["points"].as_array()?.iter().filter_map(|p| Some([p.get(0)?.as_f64()?, p.get(1)?.as_f64()?])).collect();
                if points.len() < 3 {
                    return None;
                }
                let c = l["centroid"].as_array()?;
                let centroid = [c.first()?.as_f64()?, c.get(1)?.as_f64()?];
                Some(LoopPick { ordinal: l["ordinal"].as_u64()?, depth: l["depth"].as_u64().unwrap_or(0), points, centroid, spot: centroid })
            })
            .collect();
        // The spot a click on a loop means, resolved against the whole nesting: a plate's centre
        // is the middle of its pocket, so loop 1's handle cannot be there.
        for i in 0..built.len() {
            let (points, centroid, depth) = (built[i].points.clone(), built[i].centroid, built[i].depth);
            let deeper: Vec<Vec<[f64; 2]>> = built.iter().filter(|o| o.depth > depth).map(|o| o.points.clone()).collect();
            let swallowed = |p: [f64; 2]| deeper.iter().any(|d| inside_polygon(d, p[0], p[1]));
            if !swallowed(centroid) {
                continue;
            }
            // A grid over the loop's own box, nearest the centroid first: material, not void.
            let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for p in &points {
                x0 = x0.min(p[0]);
                y0 = y0.min(p[1]);
                x1 = x1.max(p[0]);
                y1 = y1.max(p[1]);
            }
            let mut best: Option<([f64; 2], f64)> = None;
            for i in 1..8 {
                for j in 1..8 {
                    let p = [x0 + (x1 - x0) * f64::from(i) / 8.0, y0 + (y1 - y0) * f64::from(j) / 8.0];
                    if !inside_polygon(&points, p[0], p[1]) || swallowed(p) {
                        continue;
                    }
                    let d = (p[0] - centroid[0]).powi(2) + (p[1] - centroid[1]).powi(2);
                    if best.is_none_or(|(_, b)| d < b) {
                        best = Some((p, d));
                    }
                }
            }
            if let Some((p, _)) = best {
                built[i].spot = p;
            }
        }
        built
    };
    if loops.is_empty() {
        return None;
    }
    // The operation the panel is showing, and the loops it already targets (empty for the whole
    // face). Read here and owned: the click below asks the engine to change the plan. With no
    // operation picked yet it is the newest one, which is the rule the panel's own card list
    // applies — a job built by a script is on no card, and the viewport still has to bind to it.
    let current: Option<String> = app
        .manufacture
        .current_op
        .clone()
        .or_else(|| job["operations"].as_array().and_then(|ops| ops.last()).and_then(|op| op["id"].as_str()).map(str::to_string));
    // **A rest pass derives its region; it does not take one.** Its leftover is the material a
    // reference cutter's reach left on the stock, so binding a face loop to it would be a second
    // control for the same answer — and one the engine refuses. The loops stay drawn (they are the
    // face's geometry, not this operation's), but the bind target is dropped, which is what makes
    // the canvas offer no region for the pass at all.
    let current = current.filter(|id| {
        job["operations"]
            .as_array()
            .into_iter()
            .flatten()
            .find(|op| op["id"].as_str() == Some(id.as_str()))
            .is_none_or(|op| op["op"].as_str() != Some("rest"))
    });
    let target: Vec<u64> = current
        .as_deref()
        .and_then(|id| job["operations"].as_array()?.iter().find(|o| o["id"].as_str() == Some(id)))
        .and_then(|op| op["region"]["loops"].as_array())
        .map(|a| a.iter().filter_map(Value::as_u64).collect())
        .unwrap_or_default();
    let hit = click.filter(|at| r.contains(*at)).and_then(|at| view.unproject(at, face_z)).and_then(|(x, y)| {
        // The deepest loop that holds the point: inside a pocket's mouth both loop 1 and the
        // mouth hold it, and the mouth is the one the click means.
        loops.iter().enumerate().filter(|(_, l)| inside_polygon(&l.points, x, y)).max_by_key(|(_, l)| l.depth).map(|(i, _)| i)
    });

    for lp in &loops {
        let pts: Vec<Pos2> = lp.points.iter().map(|p| view.at(p[0], p[1], face_z)).collect();
        let targeted = target.contains(&lp.ordinal);
        // A void is drawn brighter than the outline: the openings are the places with something to
        // pick. The targeted loop is drawn in the warning colour, not the accent: the toolpaths are
        // drawn in the accent, and a highlight the same colour as the thing it has to stand out
        // from is no highlight at all.
        let color = if targeted {
            t.warning
        } else if lp.depth % 2 == 1 {
            t.text_dim.gamma_multiply(0.75)
        } else {
            t.text_dim.gamma_multiply(0.4)
        };
        let mut closed = pts.clone();
        if let Some(first) = pts.first() {
            closed.push(*first);
        }
        if targeted {
            // A dark casing under the highlight, so the loop reads over the thousands of blue
            // moves it has to be visible against.
            painter.add(egui::Shape::line(closed.clone(), egui::Stroke::new(4.5, t.panel.gamma_multiply(0.85))));
            veil(painter, &pts, t.warning.gamma_multiply(0.20));
        }
        painter.add(egui::Shape::line(closed, egui::Stroke::new(if targeted { 2.0 } else { 1.0 }, color)));
        crate::scenario::publish_handle(&format!("manufacture:loop:{}", lp.ordinal), view.at(lp.spot[0], lp.spot[1], face_z));
    }

    let (Some(id), Some(picked)) = (current, hit) else { return None };
    let lp = loops.get(picked)?;
    Some(RegionPick { id, ordinal: lp.ordinal, spot: lp.spot, face_z })
}

/// Bind the loop a click picked to the operation, once the frame that click was made on is drawn.
///
/// Separate from [`draw_region`] because the overlay is painted *under* the work: it has to run
/// before the toolpaths, while changing the plan asks for `&mut SolveApp` and re-plans the job —
/// which is the end of the frame's business, not the middle of its drawing.
pub(super) fn apply_region_pick(app: &mut SolveApp, view: &View3, pick: RegionPick) {
    // What the click resolved to, as a handle a script can read: a click that missed every loop
    // binds nothing, and a caller asserting a selection should be able to tell the two apart
    // without a picture.
    crate::scenario::publish_handle("manufacture:region_hit", view.at(pick.spot[0], pick.spot[1], pick.face_z));
    let on_face = app
        .manufacture
        .job
        .as_ref()
        .and_then(|job| {
            let op = job["operations"].as_array()?.iter().find(|o| o["id"].as_str() == Some(pick.id.as_str()))?;
            Some(op["face"].as_u64().unwrap_or(0) == job["face"].as_u64().unwrap_or(0))
        })
        .unwrap_or(false);
    if !on_face {
        app.manufacture.status = Some(solidcraft_ui_text::tr("ui.manufacture_region_other_face").to_string());
        return;
    }
    let ordinal = pick.ordinal;
    // Loop 1 is the face itself: binding it is how an operation goes back to cutting all of it.
    let params =
        if ordinal == 1 { json!({ "id": pick.id, "clear_region": true }) } else { json!({ "id": pick.id, "region": { "loops": [ordinal] } }) };
    match app.run("cam.toolpath.set", params) {
        Ok(v) => {
            adopt_job(app, &v);
            app.manufacture.error = None;
            app.manufacture.status = Some(format!("{} {ordinal}", solidcraft_ui_text::tr("ui.manufacture_region_bound")));
        }
        Err(e) => app.manufacture.error = Some(e),
    }
}

/// Fill a closed screen-space polygon with a translucent veil, by even-odd scan lines.
///
/// egui fills only convex paths, and a face's outline is not one. Rows a few pixels apart are the
/// honest way to shade an arbitrary simple polygon without carrying a triangulator for a highlight.
pub(super) fn veil(painter: &egui::Painter, points: &[Pos2], fill: Color32) {
    if points.len() < 3 {
        return;
    }
    const STEP: f32 = 4.0;
    let mut y0 = f32::INFINITY;
    let mut y1 = f32::NEG_INFINITY;
    for p in points {
        y0 = y0.min(p.y);
        y1 = y1.max(p.y);
    }
    let mut y = y0;
    while y <= y1 {
        let mut xs: Vec<f32> = Vec::new();
        for i in 0..points.len() {
            let a = points[i];
            let b = points[(i + 1) % points.len()];
            if (a.y <= y) != (b.y <= y) {
                let t = (y - a.y) / (b.y - a.y);
                xs.push(a.x + (b.x - a.x) * t);
            }
        }
        xs.sort_by(f32::total_cmp);
        let mut i = 0;
        while i + 1 < xs.len() {
            painter.line_segment([pos2(xs[i], y), pos2(xs[i + 1], y)], egui::Stroke::new(STEP, fill));
            i += 2;
        }
        y += STEP;
    }
}

/// Whether a point is inside a closed polygon, by the even-odd rule.
pub(super) fn inside_polygon(points: &[[f64; 2]], x: f64, y: f64) -> bool {
    let mut inside = false;
    let n = points.len();
    for i in 0..n {
        let (ax, ay) = (points[i][0], points[i][1]);
        let (bx, by) = (points[(i + 1) % n][0], points[(i + 1) % n][1]);
        if (ay > y) != (by > y) {
            let at = ax + (y - ay) / (by - ay) * (bx - ax);
            if at > x {
                inside = !inside;
            }
        }
    }
    inside
}
