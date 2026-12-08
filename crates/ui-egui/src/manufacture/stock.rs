//! `manufacture` — stock.rs, moved out of the one 8 000-line file; see `super`.
//!
//! `draw_stock` is the CAM canvas, and it paints in passes: the input that turns the view, the
//! frame the picture is fitted into and the machine table under it, the painter's own stock
//! surface (`stock_surface.rs`), the overlays the operator checks the program against, the
//! furniture over the work, and the picks applied once the frame they were made on is drawn.
//! Each pass takes the frame it draws and hands back the layers it painted, so the order of the
//! picture is the order of the calls and nothing reads a value a later pass changes.

use super::*;

/// What `draw_stock` derives once and every pass reads: the blank, the machine under it, the
/// fitted camera and what the input made of this frame.
///
/// A struct rather than a pile of arguments because the passes are not functions of one value
/// each: the block's lighting wants the orbit the operator aimed, and the picks want the plate
/// hole the pointer was last over. The frame is built once and never written after, so a pass
/// cannot read a stale copy of one.
pub(super) struct Frame {
    /// The job's blank, mm.
    pub(super) size: [f64; 3],
    /// The machine the job reports, when the `table` layer is on.
    pub(super) machine: Option<MachineFrame>,
    /// The line the 4th axis turns about, in the stock frame: the axis's Y and Z, mm. The angle
    /// in force is the camera's own (`Frame::turned`), so it has one home and the sort key cannot
    /// be handed a different angle from the pixels.
    pub(super) axis_at: [f64; 2],
    /// The projection the blank is fitted to — the **machine's** camera, which the table, the
    /// origin and the cutter are drawn with.
    pub(super) fitted: View3,
    /// The same projection as the path drawing this frame reads it: the painter's or the GPU's.
    pub(super) view: CamView,
    /// The same camera turned by the 4th axis: what the stock, its walls and its toolpaths are
    /// drawn with. Equal to `view` on every flat job.
    pub(super) turned: CamView,
    /// The view the operator aimed; the block's own lighting reads it.
    pub(super) orbit: Orbit,
    /// Whether the GPU draws the stock this frame.
    pub(super) wide_gpu: bool,
    /// The stock's level of detail, in field cells per drawn cell.
    pub(super) lod: usize,
    /// Half the blank's X and Y, mm.
    pub(super) half_w: f64,
    pub(super) half_h: f64,
    /// The plate hole under the pointer, by the id printed on the plate, and where it is drawn.
    pub(super) bed_hover: Option<String>,
    pub(super) bed_chip: Option<Pos2>,
}

impl Frame {
    /// The camera turned to the index `deg` about the axis: what a move that ran at that index is
    /// drawn with. Each move is written in the frame its own index turned the machine to, so a
    /// trail that crosses a turn has two frames in it, not one.
    pub(super) fn spun(&self, deg: f64) -> CamView {
        self.view.turned(Spin { deg, at: self.axis_at })
    }
}

/// The 4th axis's line in the stock frame, mm: the Y and Z the engine resolved for the job.
fn axis_of(job: Option<&Value>) -> Option<[f64; 2]> {
    let a = job?.get("rotary")?.get("axis_at")?.as_array()?;
    Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?])
}

/// The program time the stock mesh on screen actually represents: once the simulation worker has
/// produced a frame, the cutter, its trail, its depth gauge, and the rotary turn all read
/// `sim.shown_time` so the tool never runs ahead of the material being removed. Before the first
/// worker frame (or in headless tests that set `sim.time` directly without spawning a worker),
/// `sim.time` is used.
fn drawn_sim_time(app: &SolveApp) -> f64 {
    if app.manufacture.sim.shown.is_some() {
        app.manufacture.sim.shown_time
    } else {
        app.manufacture.sim.time
    }
}

/// The turn the picture is drawn at: the index the program is inside at the sim clock, or the
/// blank's clamped index (A0) in every panel but the simulator, where the clock plays no part.
fn turn_of(app: &SolveApp) -> Spin {
    let Some(at) = axis_of(app.manufacture.job.as_ref()) else { return Spin::NONE };
    let Some(path) = app.manufacture.path.as_ref() else { return Spin::NONE };
    let t = if app.manufacture.panel == Panel::Simulate { drawn_sim_time(app) } else { 0.0 };
    Spin { deg: path.index_at(t).unwrap_or(0.0), at }
}

/// The stock, the material the simulation has taken off, the path and the tool — drawn as a
/// solid that can be turned by dragging, so depth reads as depth and not as a shade.
pub(super) fn draw_stock(app: &mut SolveApp, ui: &mut egui::Ui) {
    let t = solidcraft_theme::Tokens::get();
    let area = ui.max_rect();
    let top = area.top() + crate::toolbar::ribbon_height(app.preferences.ribbon_labels);
    let r = Rect::from_min_max(pos2(area.left(), top), pos2(area.right() - SIDE_WIDTH, area.bottom()));
    // Painted in the workspace's own layer rather than a foreground one: a foreground layer
    // sits above the ribbon's menus, so an open drop-down was drawn underneath this canvas and
    // the top bar looked dead.
    let painter = ui.painter().with_clip_rect(r);
    // The CAM canvas: the theme's page at the tone the block's faces are judged against, and the
    // same colour `stock_palette` derives the material from (see `cam_page`).
    painter.rect_filled(r, 0, cam_page(t.viewport_top));

    let (click, mods) = input(app, ui, r);
    let Some((frame, mut order)) = canvas_frame(app, ui, &painter, r, click, mods, &t) else {
        return;
    };

    let (deepest, mut surface_layers) = paint_surface(app, &painter, &frame, &t);
    order.append(&mut surface_layers);
    let (mut layers, region_pick, legend) = annotate(app, &painter, &frame, &t, r, click);
    order.append(&mut layers);
    let (mut layers, chips) = paths(app, &painter, &frame, &t);
    order.append(&mut layers);
    let mut layers = furniture(app, ui, &painter, &frame, &t, r, deepest, legend);
    order.append(&mut layers);
    let mut layers = picks(app, &painter, &frame, &t, r, click, &chips, region_pick, legend);
    order.append(&mut layers);

    app.manufacture.paint_order = order;
}

/// The canvas's own input: the pointer, wheel, trackpad and pinch turn, pan and zoom the picture
/// with the exact same bindings, signs and preferences the modelling viewport uses (`navigation.rs`),
/// so the two views never disagree. A click that is not a drag is handed back, because what it
/// lands on is decided at the end of the frame.
fn input(app: &mut SolveApp, ui: &mut egui::Ui, r: Rect) -> (Option<Pos2>, egui::Modifiers) {
    let turn = ui.interact(r, egui::Id::unique("manufacture_orbit"), egui::Sense::click_and_drag());
    let click = turn.clicked().then(|| turn.interact_pointer_pos()).flatten();
    let (hover, mods, primary_down, middle_double) = ui.input(|i| {
        (
            i.pointer.hover_pos(),
            i.modifiers,
            i.pointer.primary_down(),
            i.pointer.button_double_clicked(egui::PointerButton::Middle),
        )
    });
    let inside = turn.hovered() && hover.is_some_and(|p| r.contains(p));
    let mut orbit = app.manufacture.view;
    let orbit_sign = crate::prefs::orbit_sign(app) as f32;
    let pan_sign_x = crate::prefs::pan_sign_x(app);
    let pan_sign_y = crate::prefs::pan_sign_y(app);
    let zoom_sign = crate::prefs::zoom_sign(app);
    let apply_orbit = |orbit: &mut Orbit, dx: f32, dy: f32| {
        // Match `Camera::orbit` in `crates/viewport/src/camera.rs`:
        // - `Camera::orbit` adds `+dx * 0.008` to a CW-from-top yaw so dragging right moves the
        //   near face right. `View3::raw_spun` uses a CCW-from-top yaw (`back_xy = (-cosY, -sinY)`),
        //   so subtracting `dx * 0.008` moves the near face right identically.
        // - Both `Camera.pitch` and `View3.pitch` are elevation (0° horizon, 90° top view), so
        //   adding `+dy * 0.008` tips the view over the top when dragging down, identically.
        orbit.yaw = (orbit.yaw - dx * 0.008 * orbit_sign) % std::f32::consts::TAU;
        orbit.pitch = (orbit.pitch + dy * 0.008 * orbit_sign).clamp(PITCH_MIN, PITCH_MAX);
    };

    // Middle double-click fits the view, matching `navigation::middle_double_click`.
    if inside && middle_double {
        orbit = Orbit::default();
    }

    // 3D mouse (direct HID `device_motion` and 3DxWare bridge `bridge_motion`), using the exact
    // same rates and signs as `navigation::device_camera` and `navigation::bridge_camera`.
    if let Some(queued) = app.viewport.device_motion.take()
        && queued.seconds > 0.0
        && queued.seconds.is_finite()
    {
        let seconds = queued.seconds;
        let [x, y, z] = queued.motion.translation;
        let [rx, ry, _rz] = queued.motion.rotation;
        let h = f64::from(r.height().max(1.0));
        orbit.pan += vec2((x * h * 0.6 * seconds) as f32, (z * h * 0.6 * seconds) as f32);
        if y != 0.0 {
            let k = (y * 1.5 * seconds).exp() as f32;
            orbit = zoom_about(orbit, k, r.center(), r.center(), false);
        }
        let dx = (ry * 250.0 * seconds) as f32;
        let dy = (rx * 250.0 * seconds) as f32;
        if dx != 0.0 || dy != 0.0 {
            orbit.yaw = (orbit.yaw - dx * 0.008) % std::f32::consts::TAU;
            orbit.pitch = (orbit.pitch + dy * 0.008).clamp(PITCH_MIN, PITCH_MAX);
        }
    }
    if let Some(queued) = app.viewport.bridge_motion.take() {
        let motion = crate::space_mouse::BridgeMotion::default().plus(queued);
        let [px, py] = motion.pan;
        let [ox, oy] = motion.orbit;
        if ox != 0.0 || oy != 0.0 {
            orbit.yaw = (orbit.yaw - ox as f32 * 0.008) % std::f32::consts::TAU;
            orbit.pitch = (orbit.pitch + oy as f32 * 0.008).clamp(PITCH_MIN, PITCH_MAX);
        }
        if px != 0.0 || py != 0.0 {
            orbit.pan += vec2(px as f32, py as f32);
        }
        if motion.zoom != 0.0 {
            let zsign = if app.preferences.zoom_reverse { -1.0 } else { 1.0 };
            let k = (motion.zoom * zsign * 0.08).exp() as f32;
            orbit = zoom_about(orbit, k, r.center(), r.center(), false);
        }
    }

    // Wheel, trackpad two-finger pan/orbit, pinch-to-zoom, and two-finger twist — driven through
    // the exact same `navigation.rs` helpers and preferences as the Design viewport.
    let trackpad_pan = app.preferences.trackpad_pans();
    if !app.preferences.smooth_wheel_zoom {
        app.viewport.wheel_zoom_raw_until_idle = true;
    } else if !ui.input(|i| i.is_scrolling()) {
        app.viewport.wheel_zoom_raw_until_idle = false;
    }
    let options = ui.ctx().options(|o| o.input_options);
    let page_height = ui.ctx().viewport_rect().height();
    let scroll_mode = if trackpad_pan { app.preferences.trackpad_scroll() } else { crate::prefs::TrackpadScroll::Pans };
    let trackpad_orbit = scroll_mode.modes_differ();
    let zoom_modifier = app.preferences.trackpad_zoom_modifier.modifiers();
    let raw = ui.input(|i| {
        crate::navigation::immediate_wheel(
            i,
            options,
            page_height,
            &mut app.viewport.trackpad_gesture,
            &mut app.viewport.trackpad_gesture_bracketed,
            &mut app.viewport.trackpad_coast,
            scroll_mode,
            zoom_modifier,
        )
    });
    if raw.modifier_scroll {
        app.viewport.wheel_zoom_raw_until_idle = true;
    }
    if trackpad_pan && (raw.pan != egui::Vec2::ZERO || raw.shift_pan != egui::Vec2::ZERO) {
        app.viewport.trackpad_until_idle = true;
    } else if !ui.input(|i| i.is_scrolling()) {
        app.viewport.trackpad_until_idle = false;
        if !app.viewport.trackpad_gesture_bracketed {
            app.viewport.trackpad_gesture = false;
        }
    }
    let (pan_points, orbit_points) = match scroll_mode {
        crate::prefs::TrackpadScroll::Pans => (raw.pan + raw.shift_pan, egui::Vec2::ZERO),
        crate::prefs::TrackpadScroll::ShiftOrbits => (raw.pan, raw.shift_pan),
        crate::prefs::TrackpadScroll::BareOrbits => (raw.shift_pan, raw.pan),
    };
    let smooth_scroll = crate::navigation::wheel_delta(ui);
    let scroll = if app.viewport.wheel_zoom_raw_until_idle || (trackpad_pan && app.viewport.trackpad_until_idle) {
        raw.zoom + if trackpad_pan { 0.0 } else { raw.point_zoom }
    } else {
        smooth_scroll
    } + raw.modifier_zoom;
    let pinch = ui.input(|i| crate::navigation::pinch_factor(i, options, page_height, zoom_modifier));
    let twist = ui.input(crate::navigation::twist_radians);

    if turn.hovered() {
        let at = crate::navigation::wheel_zoom_at(ui, r);
        if pinch.is_finite() && pinch > 0.0 && (pinch - 1.0).abs() > 1e-6 {
            let k = f64::from(pinch).powf(zoom_sign) as f32;
            orbit = zoom_about(orbit, k, at, r.center(), app.preferences.zoom_to_cursor);
        }
        if scroll.is_finite() && scroll != 0.0 {
            let k = crate::navigation::wheel_zoom_factor(app, scroll).recip() as f32;
            orbit = zoom_about(orbit, k, at, r.center(), app.preferences.zoom_to_cursor);
        }
        let pan = if trackpad_pan { pan_points } else { egui::Vec2::ZERO } + raw.mouse_pan;
        if pan.is_finite() && pan != egui::Vec2::ZERO {
            orbit.pan += vec2(pan.x * pan_sign_x, pan.y * pan_sign_y);
        }
        if trackpad_orbit && orbit_points.is_finite() && orbit_points != egui::Vec2::ZERO {
            apply_orbit(&mut orbit, orbit_points.x, orbit_points.y);
        }
        if app.preferences.trackpad_twist_turns && twist.is_finite() && twist != 0.0 {
            orbit.yaw = (orbit.yaw - twist as f32) % std::f32::consts::TAU;
        }
    }

    // Space + Left-drag momentary hand pan (same as Design viewport).
    let space_pan = (inside || primary_down) && !ui.ctx().text_edit_focused() && ui.input(|i| i.key_down(egui::Key::Space));
    if space_pan {
        ui.ctx().set_cursor_icon(if primary_down { egui::CursorIcon::Grabbing } else { egui::CursorIcon::Grab });
    }

    let drag_zoom_sign = if crate::prefs::nav_preset(&app.preferences.nav).reverse_drag_zoom { -1.0 } else { 1.0 };
    for pointer in egui::PointerButton::ALL {
        if !turn.dragged_by(pointer) {
            continue;
        }
        let delta = turn.drag_delta();
        let button = crate::prefs::NavButton::of_pointer(pointer);
        let nav = if pointer == egui::PointerButton::Primary && space_pan {
            Some(crate::viewport::NavMode::Pan)
        } else if pointer == egui::PointerButton::Primary && (mods.ctrl || mods.command) && !mods.shift && !mods.alt {
            // Ctrl/Cmd + left-drag orbits in every preset, matching `navigation.rs`.
            crate::prefs::nav_mode(app, button, mods).or(Some(crate::viewport::NavMode::Orbit))
        } else {
            crate::prefs::nav_mode(app, button, mods)
        };
        match nav {
            Some(crate::viewport::NavMode::Orbit) => apply_orbit(&mut orbit, delta.x, delta.y),
            Some(crate::viewport::NavMode::Pan) => {
                orbit.pan += vec2(delta.x * pan_sign_x, delta.y * pan_sign_y);
            }
            Some(crate::viewport::NavMode::Zoom) => {
                let at = hover.unwrap_or_else(|| r.center());
                // Match `navigation.rs`: dragging up (`delta.y < 0`) zooms in unless reversed.
                let k = (-f64::from(delta.y) * 0.01 * drag_zoom_sign * zoom_sign).exp() as f32;
                orbit = zoom_about(orbit, k, at, r.center(), app.preferences.zoom_to_cursor);
            }
            None => {}
        }
        break;
    }

    // Keyboard view controls matching `navigation::view_key`:
    // Arrow keys orbit 15° (Shift: 90°), Ctrl/Cmd+Arrows pan 10% of the canvas,
    // PageUp/+ zoom in 1.25× and PageDown/- zoom out 1/1.25×.
    let keys_blocked = ui.ctx().text_edit_focused()
        || egui::Popup::is_any_open(ui.ctx())
        || app.ui.palette_open
        || app.prefs_window.shell.open;
    if !keys_blocked && !mods.alt {
        let ctrl = mods.command || mods.ctrl;
        let step_deg = if mods.shift { 90.0_f32 } else { 15.0_f32 };
        let step_rad = step_deg.to_radians();
        let pan_step = r.height().max(1.0) * 0.10;
        ui.input(|i| {
            for ev in &i.events {
                let egui::Event::Key { key, pressed: true, repeat, modifiers, .. } = ev else { continue };
                if *repeat {
                    continue;
                }
                let ev_ctrl = modifiers.command || modifiers.ctrl;
                if !ev_ctrl {
                    match key {
                        egui::Key::PageUp | egui::Key::Plus | egui::Key::Equals => {
                            orbit = zoom_about(orbit, 1.25, r.center(), r.center(), false);
                            continue;
                        }
                        egui::Key::PageDown | egui::Key::Minus => {
                            orbit = zoom_about(orbit, 1.0 / 1.25, r.center(), r.center(), false);
                            continue;
                        }
                        _ => {}
                    }
                }
                let (dx, dy) = match key {
                    egui::Key::ArrowLeft => (-1.0_f32, 0.0_f32),
                    egui::Key::ArrowRight => (1.0_f32, 0.0_f32),
                    egui::Key::ArrowUp => (0.0_f32, -1.0_f32),
                    egui::Key::ArrowDown => (0.0_f32, 1.0_f32),
                    _ => continue,
                };
                if ctrl || ev_ctrl {
                    orbit.pan += vec2(dx * pan_step * pan_sign_x, dy * pan_step * pan_sign_y);
                } else {
                    orbit.yaw = (orbit.yaw - dx * step_rad * orbit_sign) % std::f32::consts::TAU;
                    orbit.pitch = (orbit.pitch + dy * step_rad * orbit_sign).clamp(PITCH_MIN, PITCH_MAX);
                }
            }
        });
    }

    app.manufacture.view = orbit;
    (click, mods)
}

/// The frame the picture is drawn in: the blank's size, the machine under it, the fitted view,
/// the level of detail, the table and its plate holes, and — on the GPU path — the stock itself.
///
/// `None` when there is no job to draw: the canvas has said so in words and has nothing else to
/// paint. The paint order is published in that case too, because it is the last frame's order
/// that a test reads.
#[allow(clippy::too_many_arguments)]
fn canvas_frame(
    app: &mut SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    r: Rect,
    click: Option<Pos2>,
    mods: egui::Modifiers,
    t: &solidcraft_theme::Tokens,
) -> Option<(Frame, Vec<Paint>)> {
    // The stock the job was planned on. Taken before anything is drawn, and the job's own borrow
    // let go with it: the GPU branch below needs the app mutably (its scene slot and its stats),
    // while every overlay below needs the job.
    let Some(size) = app.manufacture.job.as_ref().map(job_stock_size) else {
        // A setup the document still carries but the engine cannot plan is not "no job yet": the
        // Setup page says why and what to fix, and inviting a selection here would offer the very
        // step that failed. Only a design with no setup at all is waiting for one.
        let words = if app.manufacture.job_error.is_some() {
            solidcraft_ui_text::tr("ui.manufacture_canvas_unrestorable")
        } else {
            solidcraft_ui_text::tr("ui.manufacture_no_job")
        };
        painter.text(r.center(), egui::Align2::CENTER_CENTER, words, egui::FontId::proportional(t.font_body), t.text_dim);
        return None;
    };
    // Which path draws the stock. The session's choice (`cam.render`), and only when the window
    // has a GPU to draw it with: the painter is not a fallback in name only — it is the picture
    // every measurement of this project was taken on, so it stays reachable and working.
    let wide_gpu = app.session.cam_render == StockRender::Gpu && app.viewport.gpu.is_some();
    // The machine under the stock, from the profile the job reports — and only when the `table`
    // layer is on, so `cam.view {table: false}` frames exactly what this workspace framed before
    // the machine existed. Its bounds go into the fit: a table you can only see part of cannot say
    // where the blank sits on it.
    let machine = app
        .manufacture
        .machine
        .as_ref()
        .and_then(|profile| {
            let stock = app.manufacture.job.as_ref()?.get("stock")?;
            MachineFrame::of(size, stock, profile)
        })
        .filter(|_| app.manufacture.layers.table);
    // The 4th axis's turn, and the chuck the blank is held in. Both are the job's own numbers:
    // the index comes from the path the panel prints, read at the sim clock; the chuck comes from
    // the machine profile's measured `rotary.chuck` block, placed against the blank's own chuck
    // end. The stock is drawn in the blank's frame and turned by the *camera*, which is also why
    // the field no longer has to be re-read per index to draw it.
    let chuck = app
        .manufacture
        .job
        .as_ref()
        .zip(app.manufacture.machine.as_ref())
        .and_then(|(job, machine)| ChuckFrame::of(job, machine))
        .filter(|_| app.manufacture.layers.rotary);
    let spin = turn_of(app);
    app.manufacture.rotary_deg = spin.deg;
    // The blank alone sizes and centres the picture, whether or not the table is drawn: the view
    // turns about the part, and the part is what the frame is for. The machine hangs off it and
    // may run off the edge — zoom out to see all of it. Sizing the fit off the machine was what
    // made a drag both turn the part and bring it closer.
    //
    // The one exception is the warning itself: a blank that hangs past the plate is only legible
    // against the plate's edge, so that frame holds the plate's own footprint as well (not its
    // 135 mm cage, which would shrink the blank to a postage stamp). Nothing else about the fit
    // changes, and a fitting blank frames exactly as it always did.
    //
    // The chuck is the second exception, and for the same reason: a picture of a part that does
    // not show what is holding it is the picture this card is about. Its box goes into the fit
    // only while the layer is on, so turning the chuck off frames exactly the blank it did.
    let (mut lo, mut hi) = frame_bounds(size, machine.as_ref());
    if let Some(chuck) = &chuck {
        let (clo, chi) = chuck.bounds();
        for k in 0..3 {
            lo[k] = lo[k].min(clo[k]);
            hi[k] = hi[k].max(chi[k]);
        }
    }
    let fitted = View3::fit_bounds(lo, hi, r, app.manufacture.view);
    // The stock's level of detail, read off the projection: a field cell covers `field_cell_mm`
    // millimetres and the frame puts `fitted.scale` pixels on a millimetre, so at this framing a
    // cell is `cell_mm * scale` pixels across. The machine's view draws it at a fifth of a pixel
    // and still meshed 814 k triangles for it; below a pixel the stock is meshed over a gathered
    // field instead, and the detail the operator can see is unchanged.
    let lod = stock_lod((field_cell_mm(size) * f64::from(fitted.scale)) as f32);
    app.manufacture.sim.set_lod(lod);
    let view = if wide_gpu { CamView::Gpu(GpuCam::fitted(fitted, size, r)) } else { CamView::Painter(fitted) };
    let turned = view.turned(spin);
    // The frame's layers, recorded in the order they are painted — [`Paint`] *is* the order, and
    // this list is what the last frame's order is read from.
    let mut order: Vec<Paint> = Vec::new();
    // The table goes in before the stock, so the blank paints over it and the layer stays behind
    // the subject of the frame on both render paths.
    // The machine's plate holes: the operator's mounting-hole selection.
    //
    // The pointer names the hole under it, by the id printed on the plate, so the picture can be
    // cross-checked against the table; a click while picking is armed toggles that hole in the
    // selection (shift-click extends it). Nothing is planned here: the selection becomes an
    // operation when the panel adds one.
    let mut bed_hover: Option<String> = None;
    let mut bed_chip: Option<Pos2> = None;
    if let Some(m) = &machine {
        let pointer = ui.input(|i| i.pointer.hover_pos());
        let mut best: Option<(f32, &BedHoleFrame)> = None;
        for h in &m.holes {
            let Some(p) = pointer else { break };
            // The hole is aimed at where it *enters the stock*, not at the plate's own height: the
            // blank covers the plate, so the circle an operator can see (and click) is the one on
            // the top face.
            let at = view.at(h.x, h.y, 0.0);
            let reach = ((h.d * 0.5 * f64::from(fitted.scale)) as f32).max(6.0);
            let d = p.distance(at);
            if d <= reach && best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, h));
            }
        }
        if let Some((_, h)) = best {
            bed_hover = Some(h.id.clone());
            bed_chip = Some(view.at(h.x, h.y, 0.0));
        }
        if app.manufacture.bed_pick
            && let Some(id) = bed_hover.clone()
            && click.is_some_and(|at| r.contains(at))
        {
            toggle_bed_hole(&mut app.manufacture.bed_holes, &id, mods.shift);
        }
        let picked: Vec<String> = app.manufacture.bed_holes.iter().map(|(id, _)| id.clone()).collect();
        draw_table(&painter, &view, m, size, &t, &picked, bed_hover.as_deref(), app.manufacture.bed_pick, app.manufacture.layers.envelope);
        order.push(Paint::Table);
    }
    // The chuck goes on before the stock: its jaws' grip faces end where the blank's faces begin,
    // so everything the chuck adds is outside the blank's silhouette, and the stock painted over
    // it covers the jaws behind the part instead of the part being covered by them.
    if let Some(chuck) = &chuck {
        draw_chuck(&painter, &view, chuck, spin.deg, &t);
        order.push(Paint::Rotary);
    }
    if let CamView::Gpu(cam) = turned
        && app.manufacture.layers.stock
    {
        draw_stock_gpu(app, &painter, r, &cam, size);
        order.push(Paint::Stock);
    }
    if app.manufacture.job.is_none() {
        app.manufacture.paint_order = order;
        return None;
    }
    let frame = Frame {
        size,
        machine,
        axis_at: spin.at,
        fitted,
        view,
        turned,
        orbit: app.manufacture.view,
        wide_gpu,
        lod,
        half_w: size[0] / 2.0,
        half_h: size[1] / 2.0,
        bed_hover,
        bed_chip,
    };
    Some((frame, order))
}

/// The overlays that sit over the stock and under the paths — the keep-outs and the machine's
/// own marks — the face's region veil, and the legend's box.
///
/// The veil is painted here, not last, so the moves inside a highlighted region are not dimmed
/// by the highlight. The legend's box is computed here because two things read it: the legend
/// itself, and the callouts, which must never be placed over it.
///
/// Returns the region pick the click made, applied after the frame it was picked from is drawn.
#[allow(clippy::type_complexity)]
fn annotate(
    app: &SolveApp,
    painter: &egui::Painter,
    frame: &Frame,
    t: &solidcraft_theme::Tokens,
    r: Rect,
    click: Option<Pos2>,
) -> (Vec<Paint>, Option<Option<RegionPick>>, Option<(f32, Rect)>) {
    let Some(job) = app.manufacture.job.as_ref() else {
        return (Vec::new(), None, None);
    };
    let view = frame.view;
    let fitted = frame.fitted;
    let size = frame.size;
    let machine = frame.machine.as_ref();
    let mut order: Vec<Paint> = Vec::new();

    // The keep-outs, over the stock and under the paths: the volumes the program must not enter,
    // drawn where the operator declared them. A no-go zone nobody can see is a no-go zone nobody
    // can check — and the path bending round one is the picture that says the plan is honouring it.
    if job["keepouts"].as_array().is_some_and(|a| !a.is_empty()) {
        draw_keepouts(&painter, &view, job, &t, app.manufacture.layers.labels);
        order.push(Paint::KeepOut);
    }
    // **The places the played-out program never reached**, over the stock at the end of playback:
    // the verdict's list drawn where it can be compared with the face, in the warning colour the
    // keep-outs use. Absent until the program has been judged, and absent for a job that is the
    // part — a complete program draws nothing here.
    if let Some(verdict) = uncut_to_draw(app) {
        draw_uncut(&painter, &view, verdict, &t, app.manufacture.layers.labels);
        order.push(Paint::Uncut);
    }
    if let Some(m) = &machine {
        let (zero, on_the_part) = job_origin(job);
        draw_machine_over(&painter, &view, m, size, r, app.manufacture.layers.labels, &t, zero, on_the_part);
        order.push(Paint::Machine);
    }

    // The face's region: painted here, under the work, and its click applied at the end of the
    // frame. It used to be the last thing drawn, which put its amber veil over the toolpaths —
    // a highlight that dims the moves inside it is a highlight that hides its own subject.
    //
    // While plate-hole picking is armed, the click belongs to the table: a hole sits under the
    // blank as well as around it, and one click cannot mean both a mounting hole and a region.
    let region_pick = (app.manufacture.layers.region && !app.manufacture.bed_pick).then(|| draw_region(app, &painter, &fitted, r, click, &t));
    if app.manufacture.layers.region {
        order.push(Paint::Region);
    }

    let legend = app.manufacture.layers.labels.then(|| {
        let total_rows = 1 + job["operations"].as_array().map_or(0, |a| a.len());
        // Two lines of machine and origin when the table is drawn, and none when it is not: the
        // panel keeps the height it had before the machine existed, so `cam.view {table: false}`
        // is the same picture down to the pixel, legend box included.
        let head = if machine.is_some() { 67.0 } else { 52.0 };
        // Cap the legend height so large jobs (e.g. 84 ops) never overflow the viewport or push
        // the view buttons off the bottom of the screen.
        let max_rows = (((r.height() * 0.42 - head - 24.0) / 21.0).floor() as usize).clamp(4, 14);
        let shown_rows = total_rows.min(max_rows);
        (head, egui::Rect::from_min_size(egui::pos2(r.right() - 18.0 - 272.0, r.top() + 16.0), egui::vec2(272.0, head + 21.0 * shown_rows as f32 + 24.0)))
    });
    (order, region_pick, legend)
}

/// The path at the Z it was planned at, the tool that owns the move under the playhead, and the
/// tool's own tip label. Returns the boxes the tool's ink took, so a callout is not placed on
/// top of a tool's name.
fn paths(app: &SolveApp, painter: &egui::Painter, frame: &Frame, t: &solidcraft_theme::Tokens) -> (Vec<Paint>, Vec<Rect>) {
    let Some(job) = app.manufacture.job.as_ref() else {
        return (Vec::new(), Vec::new());
    };
    // The moves are the work's, so they turn with it; the cutter is the machine's, so it does not.
    // That one asymmetry is what makes a rotary playback read as an index: the part comes round
    // under a tool that stays where the head is.
    let view = frame.turned;
    let machine_view = frame.view;
    let mut order: Vec<Paint> = Vec::new();
    // The chip of the cutter and the callout pass's record of it: a callout must not be placed on
    // top of a tool's name, so the tool's own ink is collected as it is drawn.
    let mut chips: Vec<Rect> = Vec::new();
    // The path, at the Z it was planned at, so a deep pass sits below the rim of the stock. In
    // the simulation only the last couple of seconds of it are drawn: the whole program at once
    // is 16,000 lines lying over the face it is cutting, and it buries the work. What is left on
    // screen is the cut, the tool, and the track it has just left.
    if let Some(path) = app.manufacture.path.as_ref() {
        let simulating = app.manufacture.panel == Panel::Simulate;
        let sim_t = drawn_sim_time(app);
        let now = if simulating { sim_t } else { f64::INFINITY };
        // The overlay, the one thing this workspace drew before it could be turned off. Off with
        // `cam.view {toolpaths: false}`, and per operation with `cam.view {ops: {"pocket-1":
        // false}}` — a hidden operation's moves are skipped by the range the engine's own `op`
        // name gives them, so what is left is the cuts the caller asked to see.
        if app.manufacture.layers.toolpaths {
            order.push(Paint::Paths);
            // A finished program leaves no track: the last arc of it hanging in the air over a
            // cut that is already done reads as a stray line, not as the tool's recent work.
            let finished = path.moves.last().map(|m| m.t1).unwrap_or(0.0) <= now + 1e-9;
            // The trail is the start of the window, so an infinite one shows the entire program:
            // that is right in Setup, where the whole path is the thing being looked at, and wrong
            // at the end of a simulation, where it is 16,000 blue arcs over a finished cut.
            let trail = if simulating { (now - 2.0).max(0.0) } else { f64::NEG_INFINITY };
            let draw_path = !(simulating && finished);
            let head = if simulating { path.at(now) } else { None };
            // A rotary program's moves are four faces in four work frames: drawn together they
            // would lie on top of each other. Outside a simulation the overlay shows the face the
            // blank is clamped at (A0); during one, the trail already stops at the playhead, so
            // what stays on screen is the face being cut.
            let keep = if simulating || path.index.len() != path.moves.len() { None } else { path.index_at(0.0) };
            // Each move is drawn at **its own** index: a move is written in the frame the machine
            // was in when it ran, so a trail that crosses a turn carries the last index's few
            // moves round with it rather than leaving them lying in the new index's frame.
            let mut move_view = view;
            let mut move_at: Option<f64> = None;
            for (i, m) in path.moves.iter().enumerate() {
                if !draw_path {
                    break;
                }
                if keep.is_some_and(|k| path.index.get(i).is_some_and(|a| (a - k).abs() > 1e-9)) {
                    continue;
                }
                if m.t0 > now {
                    break;
                }
                if m.t1 < trail {
                    continue;
                }
                if !app.manufacture.layers.op_shown(path.op_of(i)) {
                    continue;
                }
                if let Some(a) = path.index.get(i)
                    && move_at != Some(*a)
                {
                    move_view = frame.spun(*a);
                    move_at = Some(*a);
                }
                let mut b = move_view.at(m.to[0], m.to[1], m.to[2]);
                // The move the tool is part way along ends where the tool is, not where it will be.
                let head_now = if m.t1 > now { head } else { None };
                if let Some((p, _)) = head_now {
                    b = move_view.at(p[0], p[1], p[2]);
                }
                let a = move_view.at(m.from[0], m.from[1], m.from[2]);
                let stroke = if m.rapid { egui::Stroke::new(1.0, t.text_dim.gamma_multiply(0.6)) } else { egui::Stroke::new(1.4, t.accent) };
                painter.line_segment([a, b], stroke);
                if m.t1 > now {
                    break;
                }
            }
        }
        // The tool, as the job describes it: the tip at the cut, the flutes to the flute length
        // the library publishes, the shank to the overall length, the collet above it. The tool
        // drawn is the one that owns the move under the playhead — on a rack job the shape has to
        // change as playback crosses from T1 to T2 — and its label names the ATC pocket it sits
        // in. `cam.view {tool: false}` leaves it out: the stock a reference frame is compared
        // against has no cutter standing in it.
        if app.manufacture.layers.tool
            && let Some((at, _rapid)) = path.at(sim_t)
        {
            let slot = path.slot_at(sim_t);
            let tools = job["tools"].as_array().filter(|list| !list.is_empty());
            let shape = tools
                .into_iter()
                .flatten()
                .map(ToolShape::of)
                .find(|s| s.number == slot)
                .or_else(|| tools.into_iter().flatten().map(ToolShape::of).next())
                .or_else(|| job.get("tool").filter(|t| !t.is_null()).map(ToolShape::of));
            if let Some(shape) = shape {
                // The machine the job names, as the profile declares it: the same section list
                // the collision check sweeps, so the nose drawn is the nose cleared.
                let nose = app.manufacture.machine.as_ref().and_then(Nose::of);
                if let Some(chip) = draw_tool(
                    &painter,
                    &machine_view,
                    at,
                    &shape,
                    app.manufacture.layers.labels,
                    &t,
                    40,
                    nose.as_ref(),
                    app.manufacture.layers.envelope,
                ) {
                    chips.push(chip);
                    if nose.is_none() {
                        // No measured nose in the profile: the nut above is a stand-in, and the
                        // picture says so rather than passing for the machine.
                        chips.push(painter.text(
                            chip.left_bottom() + vec2(0.0, 3.0),
                            egui::Align2::LEFT_TOP,
                            solidcraft_ui_text::tr("ui.manufacture_nose_unmeasured"),
                            egui::FontId::proportional(t.font_micro),
                            t.text_dim,
                        ));
                    }
                }
                order.push(Paint::Tool);
            }
            // **How far the tip stands from the blank's top face.** The badge beside the tip gives
            // the played-out Z; this draws that same number down to the surface it is measured from.
            // Without it a 10 mm rapid reads as a cutter resting on the work, because the picture
            // has no other depth cue over the middle of a flat block — and the operator then cannot
            // tell a clearance move from a cut. Above the face it is daylight; below it is how deep
            // the tool has buried itself in the material it is standing in.
            //
            // It is drawn in the stock's own ink, not the UI's text colour: the gauge stands over a
            // pale machined face, and the theme's near-white text on it measured no contrast at all
            // — the card's "Z 10.00 with the tip on the face" was a gauge nobody could see. The
            // label rides a dark plate for the same reason the tool chip does.
            // Where the gauge's own number was drawn, so the tip's `Z` badge can stand aside
            // from it: both label the same height, one from the face and one from the tip.
            let mut gauge_label: Option<Rect> = None;
            if app.manufacture.layers.labels
                && let Some((face, tip)) = standoff(at, job_stock_size(job))
            {
                let foot = machine_view.at(face[0], face[1], face[2]);
                let head = machine_view.at(tip[0], tip[1], tip[2]);
                let d = head - foot;
                let len = d.length();
                if len > 4.0 {
                    let along = d / len;
                    let mut run = 0.0_f32;
                    let rule = egui::Stroke::new(2.0, super::palette::GAUGE_INK);
                    while run < len {
                        let end = (run + 4.0).min(len);
                        painter.line_segment([foot + along * run, foot + along * end], rule);
                        run += 7.0;
                    }
                    // A tick at each end, so where the measurement starts and stops are marks on
                    // the stock and on the tool rather than where a dotted line happens to fade.
                    let across = egui::vec2(along.y, -along.x) * 5.0;
                    painter.line_segment([foot - across, foot + across], rule);
                    painter.line_segment([head - across * 0.7, head + across * 0.7], rule);
                    // The tip's footprint on the face. A plumb line alone still asks the operator
                    // to believe that the tick at its lower end is on the stock; a shadow at the
                    // exact X/Y under the tip is the depth cue the flat face does not otherwise
                    // give — the gap between the tip and **its own shadow** is the standoff, read
                    // without trusting a label. It is drawn only above the face: a buried cutter
                    // casts nothing on a surface it has already cut through.
                    if at[2] > 0.02 {
                        let r = job
                            .get("tool")
                            .and_then(|t| t.get("diameter"))
                            .and_then(Value::as_f64)
                            .filter(|d| d.is_finite() && *d > 0.0)
                            .map_or(1.5875, |d| d * 0.5)
                            .max(0.3);
                        let ring: Vec<egui::Pos2> = (0..24)
                            .map(|i| {
                                let a = std::f64::consts::TAU * f64::from(i) / 24.0;
                                machine_view.at(at[0] + r * a.cos(), at[1] + r * a.sin(), 0.0)
                            })
                            .collect();
                        painter.add(egui::Shape::convex_polygon(
                            ring.clone(),
                            crate::manufacture::scene_palette::SCENE.stock_shade,
                            egui::Stroke::NONE,
                        ));
                        painter.add(egui::Shape::closed_line(
                            ring,
                            egui::Stroke::new(1.0, crate::manufacture::scene_palette::SCENE.stock_shade_edge),
                        ));
                    }
                    let what = if at[2] >= 0.0 { "clear" } else { "deep" };
                    // Down at the face end of the measure, never at its middle: the tool's own
                    // chip and the tip's `Z` label both live at the tip, and a 6 mm-deep gauge's
                    // midpoint is exactly where they sit (the "6.00 mm deep" and "Z -6.00" frames
                    // printed on top of each other). At 32 % from the face the number stays clear
                    // of both, and it reads next to the datum it is measured from.
                    let words = format!("{:.2} mm {what}", at[2].abs());
                    let galley = painter.layout_no_wrap(words, egui::FontId::monospace(t.font_small), t.text);
                    // Ten percent of the way off the face, not a third: the measure is read from
                    // the surface it is written against. On a buried cutter the tip is the far end
                    // of that measure and the tip's own `Z` label sits just beyond it, so the two
                    // plates are pushed apart at draw time (see the badge below) rather than one of
                    // the numbers being given up.
                    let anchor = foot + (head - foot) * 0.10;
                    let plate = Rect::from_min_size(anchor + vec2(-9.0 - galley.size().x, -galley.size().y * 0.5), galley.size())
                        .expand2(vec2(4.0, 2.0));
                    painter.rect_filled(plate, 0, super::palette::GAUGE_PLATE);
                    painter.galley(plate.min + vec2(4.0, 2.0), galley, t.text);
                    gauge_label = Some(plate);
                }
            }
            // The tip's own Z is a label, so it goes with the rest of them: a stock-only frame
            // carries no text at all. It rides a plate like the gauge, because the face it is
            // printed over is pale: the card's unreadable "Z 10.00" was this text in near-white
            // over the machined top, with nothing behind it.
            if app.manufacture.layers.labels {
                let tip = machine_view.at(at[0], at[1], at[2]);
                let galley = painter.layout_no_wrap(
                    format!("Z {:.2}", at[2]),
                    egui::FontId::monospace(t.font_small),
                    t.text,
                );
                let mut pos = tip + vec2(-14.0, -10.0) - galley.size();
                let mut plate = Rect::from_min_size(pos, galley.size()).expand2(vec2(3.0, 2.0));
                // Lift the badge over the gauge's plate when the two would touch: a 6 mm-deep
                // gauge is only about two plates tall, so the numbers were printed on top of each
                // other and neither could be read. The badge is the one that moves; it has empty
                // air above it, while the gauge's number belongs to the face it measures from.
                if let Some(gp) = gauge_label
                    && plate.expand2(vec2(0.0, 3.0)).intersects(gp)
                {
                    let lift = gp.top() - 4.0 - plate.bottom();
                    if lift < 0.0 {
                        pos += vec2(0.0, lift);
                        plate = plate.translate(vec2(0.0, lift));
                    }
                }
                painter.rect_filled(plate, 0, super::palette::GAUGE_PLATE);
                painter.galley(pos, galley, t.text);
                chips.push(plate);
            }
        }
    }

    (order, chips)
}

/// The two ends of the tip's height over the blank: the point on the stock's top face under the
/// tool, and the tip itself. `None` when the tip is all but on the face (no gap to draw) or when
/// it is not over the blank at all (there is no face under it to measure from).
///
/// The face is `z = 0` in the CAM frame — the datum the job's own Z numbers use, and the plane the
/// legend calls the stock top. Both ends are the tip's own X/Y: a vertical is the shortest honest
/// line between a moving point and the surface its Z is written against.
pub(super) fn standoff(at: [f64; 3], size: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
    if !at.iter().all(|v| v.is_finite()) || at[2].abs() <= 0.02 {
        return None;
    }
    if at[0].abs() > size[0] * 0.5 || at[1].abs() > size[1] * 0.5 {
        return None;
    }
    Some(([at[0], at[1], 0.0], at))
}

/// The furniture over the work: the legend, the stock's outline, the caption and the view
/// buttons. Painted after the paths so a long program's moves never run through the key that
/// explains them.
fn furniture(
    app: &mut SolveApp,
    ui: &mut egui::Ui,
    painter: &egui::Painter,
    frame: &Frame,
    t: &solidcraft_theme::Tokens,
    r: Rect,
    deepest: f64,
    legend: Option<(f32, Rect)>,
) -> Vec<Paint> {
    let Some(job) = app.manufacture.job.as_ref() else {
        return Vec::new();
    };
    let view = frame.view;
    let size = frame.size;
    let (half_w, half_h) = (frame.half_w, frame.half_h);
    let machine = frame.machine.as_ref();
    let mut order: Vec<Paint> = Vec::new();
    // What the tones mean, in words. A part machined out of one block is one material, so shade
    // is the only thing that says how deep a surface sits. The rows are the job's own operations,
    // so a label cannot drift away from what is actually being cut. Painted with the furniture,
    // over the work: a long program's moves must not run through the key that explains them.
    if let Some((head, panel)) = legend {
        // A linear ramp puts a 3 mm pocket within four levels of the untouched top, and the
        // shallow cut is the one a person most needs to find. Raising the fraction to 0.45 keeps
        // the two deep floors apart while buying back the contrast where it is thin.
        let chip = |depth: f64| -> egui::Color32 {
            let f = (depth / deepest).clamp(0.0, 1.0) as f32;
            let sink = 1.0 - 0.32 * f.powf(0.45);
            super::palette::stock_shaded(sink)
        };
        let mut rows: Vec<(egui::Color32, String)> = Vec::new();
        rows.push((chip(0.0), "not cut - stock top, z 0".to_owned()));
        for op in job["operations"].as_array().into_iter().flatten() {
            let id = op["id"].as_str().unwrap_or("op");
            let z = op["min_z"].as_f64().unwrap_or(0.0);
            // A cut that reaches the bottom of the stock does not leave a floor: what is left
            // is an opening, and calling it a floor there would be a lie about the part.
            let what = if (size[2] + z).abs() < 0.05 { "cut through" } else { "floor" };
            rows.push((chip(-z), format!("{id} - {what}, z {z:.2}")));
        }
        painter.rect_filled(panel.expand(1.0), 0, t.border);
        painter.rect_filled(panel, 0, crate::manufacture::scene_palette::SCENE.plate);
        painter.text(
            egui::pos2(panel.left() + 14.0, panel.top() + 8.0),
            egui::Align2::LEFT_TOP,
            format!("stock {:.1} x {:.1} x {:.2} mm", size[0], size[1], size[2]),
            egui::FontId::proportional(t.font_body),
            t.text_dim,
        );
        // The machine the blank is clamped to, in the numbers the profile is checked against: the
        // work area and the firmware's Z limit, not the marketed 140.
        if let Some(m) = &machine {
            let model = app.manufacture.machine.as_ref().and_then(|p| p["model"].as_str()).unwrap_or("machine");
            painter.text(
                egui::pos2(panel.left() + 14.0, panel.top() + 25.0),
                egui::Align2::LEFT_TOP,
                format!("{model} · {:.0} × {:.0} mm table · Z {:.0} mm", m.area[0], m.area[1], m.top - m.z),
                egui::FontId::proportional(t.font_small),
                t.text_dim,
            );
            // The datum the arrows mark, in words: which zero this job's program is written from, in the
            // job's own label (a corner of the blank, a face's centre, a hole's axis, a bed hole).
            painter.text(
                egui::pos2(panel.left() + 14.0, panel.top() + 41.0),
                egui::Align2::LEFT_TOP,
                format!("zero {} · axes X, Y, Z", job_origin_words(job)),
                egui::FontId::proportional(t.font_small),
                t.text_dim,
            );
        }
        let mut y = panel.top() + head;
        let max_rows = (((panel.height() - head - 24.0) / 21.0).round() as usize).max(1);
        let overflow = rows.len() > max_rows;
        let visible = if overflow { max_rows.saturating_sub(1) } else { rows.len() };
        for (colour, label) in rows.iter().take(visible) {
            painter.rect_filled(egui::Rect::from_min_size(egui::pos2(panel.left() + 14.0, y), egui::vec2(14.0, 14.0)), 0, *colour);
            painter.text(egui::pos2(panel.left() + 36.0, y), egui::Align2::LEFT_TOP, label, egui::FontId::proportional(t.font_button), t.text);
            y += 21.0;
        }
        if overflow {
            let hidden = rows.len() - visible;
            painter.text(
                egui::pos2(panel.left() + 36.0, y),
                egui::Align2::LEFT_TOP,
                format!("+{hidden} more operations"),
                egui::FontId::proportional(t.font_small),
                t.text_dim,
            );
        }
        painter.text(
            egui::pos2(panel.left() + 14.0, panel.bottom() - 20.0),
            egui::Align2::LEFT_TOP,
            format!("shade is depth - deepest cut {:.2} mm", deepest),
            egui::FontId::proportional(t.font_small),
            t.text_dim,
        );
    }

    // The stock's own outline, drawn as one 1 px line on its top face. It is an annotation, not
    // geometry — the arrises the shading turns are the stock's, this is a pen mark over them — so
    // a stock-only capture (`cam.view {labels: false}`) leaves it out.
    if app.manufacture.layers.labels {
        painter.add(egui::Shape::closed_line(
            vec![view.at(-half_w, -half_h, 0.0), view.at(half_w, -half_h, 0.0), view.at(half_w, half_h, 0.0), view.at(-half_w, half_h, 0.0)],
            egui::Stroke::new(1.0, t.border),
        ));
    }

    // What the stock is, and the reminder that it turns.
    let captions = app.manufacture.layers.labels;
    if captions {
        painter.text(
            r.left_top() + vec2(t.space_12 + 4.0, t.space_12),
            egui::Align2::LEFT_TOP,
            format!("{:.1} × {:.1} × {:.1} mm", size[0], size[1], size[2]),
            egui::FontId::proportional(t.font_small),
            t.text_dim,
        );
        // The hint is the preset's own description, the same words Preferences shows, so the view
        // never advertises a binding the rest of the program does not use.
        painter.text(
            r.left_bottom() + vec2(t.space_12 + 4.0, -t.space_12),
            egui::Align2::LEFT_BOTTOM,
            format!("{} · wheel zooms", crate::prefs::nav_preset(&app.preferences.nav).help),
            egui::FontId::proportional(t.font_small),
            t.text_dim.gamma_multiply(0.8),
        );
    }

    // The view buttons sit over the viewport, where the thing they change is. One oblique angle
    // makes a person rebuild the part in their head; from the top it reads the way it would on a
    // drawing, and a ring pocket, a kerf and the uncut face stop being shades of the same grey.
    // Under the legend, right-aligned. The bottom of this rect runs under the history bar and the
    // top left sits under the browser panel: a button in either place draws, publishes a handle,
    // and cannot be clicked, because nothing in that strip takes pointer input.
    //
    // They go with the labels (`cam.view {labels: false}`): they are furniture drawn over the
    // canvas, and a frame taken to be compared with a reference has none of it.
    // The view buttons sit directly under the legend (which is height-capped so these never fall
    // off the bottom of the screen): Top, Front, Iso, and Fit.
    let legend_bottom = legend.map_or(r.top() + 16.0, |(_, panel)| panel.bottom());
    if app.manufacture.layers.labels {
        let btn_w = 64.0;
        let gap = 5.0;
        let total_w = btn_w * 4.0 + gap * 3.0;
        let x0 = r.right() - 18.0 - total_w;
        let y0 = (legend_bottom + 8.0).min(r.bottom() - 34.0);
        let top_at = egui::Rect::from_min_size(egui::pos2(x0, y0), egui::vec2(btn_w, 22.0));
        let top = crate::ui_kit::button_at(
            ui,
            "manufacture:view_top",
            top_at,
            egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_view_top")).size(t.font_body),
            crate::ui_kit::Button::Small,
        );
        crate::scenario::publish_handle("manufacture:view_top", top.rect.center());
        if top.clicked() {
            app.manufacture.view.pitch = std::f32::consts::FRAC_PI_2;
            app.manufacture.view.yaw = std::f32::consts::FRAC_PI_2;
        }
        let front_at = top_at.translate(egui::vec2(btn_w + gap, 0.0));
        let front = crate::ui_kit::button_at(
            ui,
            "manufacture:view_front",
            front_at,
            egui::RichText::new("Front").size(t.font_body),
            crate::ui_kit::Button::Small,
        );
        crate::scenario::publish_handle("manufacture:view_front", front.rect.center());
        if front.clicked() {
            app.manufacture.view.pitch = PITCH_MIN;
            app.manufacture.view.yaw = std::f32::consts::FRAC_PI_2;
        }
        let iso_at = front_at.translate(egui::vec2(btn_w + gap, 0.0));
        let iso = crate::ui_kit::button_at(
            ui,
            "manufacture:view_iso",
            iso_at,
            egui::RichText::new(solidcraft_ui_text::tr("ui.manufacture_view_iso")).size(t.font_body),
            crate::ui_kit::Button::Small,
        );
        crate::scenario::publish_handle("manufacture:view_iso", iso.rect.center());
        if iso.clicked() {
            app.manufacture.view.pitch = std::f32::consts::FRAC_PI_6;
            app.manufacture.view.yaw = std::f32::consts::FRAC_PI_4;
        }
        let fit_at = iso_at.translate(egui::vec2(btn_w + gap, 0.0));
        let fit = crate::ui_kit::button_at(
            ui,
            "manufacture:view_fit",
            fit_at,
            egui::RichText::new("Fit").size(t.font_body),
            crate::ui_kit::Button::Small,
        );
        crate::scenario::publish_handle("manufacture:view_fit", fit.rect.center());
        if fit.clicked() {
            app.manufacture.view.zoom = 1.0;
            app.manufacture.view.pan = Vec2::ZERO;
        }
    }

    // The readouts are on the frame: the legend, the stock's outline, the captions and the view
    // buttons. Furniture is painted over the work, so a long program's moves never run through the
    // key that explains them.
    if app.manufacture.layers.labels {
        order.push(Paint::Furniture);
    }
    order
}

/// The picks the frame was drawn for, applied now that it is: the operation callouts, the origin
/// pick, and the loop a region click bound. Binding either re-plans the job, which is not done
/// half way through a frame — that is why the overlays are painted under the work.
#[allow(clippy::too_many_arguments)]
fn picks(
    app: &mut SolveApp,
    painter: &egui::Painter,
    frame: &Frame,
    t: &solidcraft_theme::Tokens,
    r: Rect,
    click: Option<Pos2>,
    chips: &[Rect],
    region_pick: Option<Option<RegionPick>>,
    legend: Option<(f32, Rect)>,
) -> Vec<Paint> {
    let Some(job) = app.manufacture.job.as_ref() else {
        return Vec::new();
    };
    let view = frame.view;
    let fitted = frame.fitted;
    let size = frame.size;
    let machine = frame.machine.as_ref();
    let (bed_hover, bed_chip) = (frame.bed_hover.as_deref(), frame.bed_chip);
    let mut order: Vec<Paint> = Vec::new();
    let chips = chips.to_vec();
    // Point at where each operation cut. The job knows what it cut and how deep; the picture knows
    // where that landed on screen; between them a person should not have to work out which ring of
    // grey is the pocket and which is the kerf. Drawn last, and placed outside the cut each one
    // names — see [`draw_callouts`] — so an annotation is legible without covering the work or
    // another label. Off with `cam.view {labels: false}`: a callout is an annotation over the
    // stock, and the frame a comparison to a reference is made on has none.
    let mut taken = chips.clone();
    if let Some((_, panel)) = legend {
        taken.push(panel);
    }
    if app.manufacture.layers.labels
        && let Some(path) = app.manufacture.path.as_ref()
    {
        draw_callouts(&painter, &view, &fitted, job, path, size, app.manufacture.panel, app.manufacture.sim.min_z, r, &taken, &t);
        order.push(Paint::Callouts);
    }

    // An armed origin pick: while the mode is on, ring the holes a click can take; a click turns
    // into the job's zero. Applied after the frame, because it re-plans the job like a region pick.
    let mut origin_hit = None;
    if let Some(armed) = app.manufacture.origin_pick.clone() {
        origin_hit = draw_origin_pick(app, &painter, &view, r, click, &armed, &t);
        order.push(Paint::Region);
    }

    // The loop a click on the region bound, applied now that the frame it was picked from is
    // drawn: binding a region re-plans the job, and the plan is not changed half way through a
    // frame — which is why the overlay above can be painted under the work.
    if let Some(hit) = origin_hit {
        apply_origin_pick(app, &view, hit);
    }
    if let Some(pick) = region_pick.flatten() {
        apply_region_pick(app, &fitted, pick);
    }

    if app.manufacture.layers.table
        && let Some(m) = &machine
    {
        // The picked holes again, on the stock's *top face*: the plate's own circles are under the
        // blank, so a ring drawn at the plate's height is hidden by the very material the drill has
        // to pass through. Where the drill enters the stock is what the operator aims at, and the
        // ids printed beside the marks are the plate's own — the cross-check against the real table.
        let armed = app.manufacture.bed_pick;
        for h in &m.holes {
            let at = view.at(h.x, h.y, 0.0);
            if !r.contains(at) {
                continue;
            }
            let on = app.manufacture.bed_holes.iter().any(|(id, _)| *id == h.id);
            if on {
                let mark = ((h.d * 0.5 * f64::from(fitted.scale)) as f32).max(4.5);
                painter.circle_filled(at, mark, t.warning.gamma_multiply(0.30));
                painter.circle_stroke(at, mark, egui::Stroke::new(1.6, t.warning));
                painter.circle_filled(at, 1.8, t.warning);
                painter.text(at + vec2(mark + 3.0, -mark), egui::Align2::LEFT_BOTTOM, &h.id, egui::FontId::proportional(t.font_small), t.warning);
            } else if armed {
                painter.circle_stroke(at, 3.0, egui::Stroke::new(1.0, t.text_dim));
            }
        }
    }

    // The plate-hole pick's own words, painted last so a label is never under the stock: the hole
    // under the pointer, by the id printed on the plate, and — while picking — how many are chosen
    // and which. This is the operator's cross-check against the real table.
    if app.manufacture.layers.table {
        if let (Some(at), Some(id)) = (bed_chip, bed_hover.as_deref()) {
            halo_text(&painter, at + vec2(11.0, -11.0), id, t.warning, t.font_body, egui::Align2::LEFT_BOTTOM);
        }
    }

    order
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Event, Modifiers, MouseWheelUnit, TouchPhase, pos2, vec2};

    /// The canvas's rectangle, laid out as [`draw_stock`] does: under the ribbon, left of the panel.
    fn canvas_rect(app: &SolveApp) -> Rect {
        let area = Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0));
        let top = area.top() + crate::toolbar::ribbon_height(app.preferences.ribbon_labels);
        Rect::from_min_max(pos2(area.left(), top), pos2(area.right() - SIDE_WIDTH, area.bottom()))
    }

    /// One 40-point wheel notch over the CAM canvas in a headless context, run until egui has
    /// spent its smoothing tail. Returns the picture's zoom ratio for the whole notch, the pan it
    /// left, the canvas rectangle and the pointer position.
    fn notch(speed: f64, reverse: bool, zoom_to_cursor: bool) -> (f32, Vec2, Rect, Pos2) {
        let mut app = crate::SolveApp::new(solidcraft_engine::Session::default(), crate::Services::default());
        crate::prefs::set(
            &mut app,
            &serde_json::json!({
                "wheel_zoom_speed": speed,
                "zoom_reverse": reverse,
                "zoom_to_cursor": zoom_to_cursor,
            }),
        )
        .unwrap();
        let r = canvas_rect(&app);
        let at = r.center() + vec2(60.0, -30.0);
        let ctx = crate::fonts::test_context();
        let mut time = 0.0;
        let mut frame = |app: &mut crate::SolveApp, events: Vec<Event>| {
            time += 1.0 / 60.0;
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0))),
                time: Some(time),
                focused: true,
                events,
                ..Default::default()
            };
            let mut out = ctx.run_ui(raw, |ui| draw_stock(app, ui));
            out.textures_delta.clear();
        };
        frame(&mut app, vec![Event::PointerMoved(at)]);
        assert_eq!(app.manufacture.view.zoom, 1.0, "the view starts at its fit");
        frame(
            &mut app,
            vec![Event::MouseWheel { unit: MouseWheelUnit::Point, delta: vec2(0.0, 40.0), modifiers: Modifiers::NONE, phase: TouchPhase::Move, source: egui::MouseWheelSource::Wheel }],
        );
        // A 40-point wheel is smoothed over several frames; add every delta the canvas actually
        // saw, so the comparison is against one whole notch and not one frame of its tail.
        let mut points = ctx.input(|i| i.smooth_scroll_delta.y);
        for _ in 0..120 {
            if ctx.input(|i| i.smooth_scroll_delta.y).abs() < 1e-4 {
                break;
            }
            frame(&mut app, Vec::new());
            points += ctx.input(|i| i.smooth_scroll_delta.y);
        }
        assert!((points - 40.0).abs() < 0.5, "egui delivered the notch whole: {points} points");
        (app.manufacture.view.zoom, app.manufacture.view.pan, r, at)
    }

    /// The canvas's wheel is the viewport's wheel: `wheel_zoom_speed` scales it, `zoom_sign`
    /// reverses it, and the picture takes the reciprocal of the camera's factor because it scales
    /// a picture where the camera scales a distance. The rate is pinned as a literal here, so this
    /// fails if either side changes the number the other one copies.
    #[test]
    fn a_wheel_notch_on_the_cam_canvas_zooms_by_the_navigation_rate() {
        for (speed, reverse) in [(1.0_f64, false), (2.0, false), (1.0, true)] {
            let (zoom, pan, _, _) = notch(speed, reverse, false);
            let sign = if reverse { -1.0 } else { 1.0 };
            let want = (40.0_f64 * 0.0015 * speed * sign).exp() as f32;
            assert!((zoom - want).abs() < 1e-4, "speed {speed}, reverse {reverse}: zoom {zoom}, want {want}");
            assert_eq!(pan, Vec2::ZERO, "with zoom_to_cursor off the picture does not slide");
        }
    }

    /// With `zoom_to_cursor` on, the point under the pointer is the one the notch keeps still —
    /// the canvas's own anchor, read from the same place the viewport reads its.
    #[test]
    fn the_cam_canvas_keeps_the_pointer_still_when_zoom_to_cursor_is_on() {
        let (zoom, pan, r, at) = notch(1.0, false, true);
        let want = (at - r.center()) * (1.0 - zoom);
        assert!((pan - want).length() < 1e-3, "zoom {zoom}: pan {pan:?}, want {want:?} about the pointer");
    }

    /// The angle the picture is drawn at is the **program's** angle, not a timer's: the index
    /// `path.index_at` names at the sim clock, read once per frame. This is the number `ui.inspect`
    /// publishes as `rotary_deg`, so pinning it here is what makes a capture's A0/A90/A180
    /// assertion a check rather than a guess at the pixels.
    #[test]
    fn the_drawn_angle_is_the_index_the_program_is_at() {
        let v = serde_json::json!({
            "moves": [
                {"start": null, "end": [0.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
                 "op": "a0", "slot": 1, "radius": 1.5, "a": 0.0},
                {"start": [0.0, 0.0, 1.0], "end": [1.0, 0.0, -1.0], "kind": "feed", "feed": 900.0, "seconds": 0.2,
                 "op": "a90", "slot": 1, "radius": 1.5, "a": 90.0},
                {"start": [1.0, 0.0, -1.0], "end": [2.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
                 "op": "a180", "slot": 1, "radius": 1.5, "a": 180.0}
            ],
            "seconds": 0.4, "clock": "0s", "tool_radius": 1.5, "cut_z": -1.0
        });
        let path = Path::parse(&v).expect("a path");
        let mut app = crate::SolveApp::new(solidcraft_engine::Session::default(), crate::Services::default());
        app.manufacture.job = Some(serde_json::json!({
            "rotary": {"axis": "A", "centre_x": 46.0, "axis_at": [0.0, -5.0]},
            "stock": {"size": [27.499, 20.498, 9.525], "shape": "rect"},
        }));
        app.manufacture.panel = Panel::Simulate;
        for (t, want) in [(0.05, 0.0), (0.15, 90.0), (0.35, 180.0)] {
            app.manufacture.sim.time = t;
            app.manufacture.path = Some(path.clone());
            let spin = turn_of(&app);
            assert_eq!(spin.deg, want, "at {t} s");
            assert_eq!(spin.at, [0.0, -5.0], "the axis is the line the engine resolved, not one re-derived here");
            assert_eq!(Some(spin.deg), path.index_at(t), "the drawn angle is the path's angle at {t} s");
        }
        // Every panel but the simulator shows the blank at A0: only playback has a clock.
        app.manufacture.sim.time = 0.35;
        app.manufacture.path = Some(path);
        app.manufacture.panel = Panel::Setup;
        assert_eq!(turn_of(&app).deg, 0.0, "the setup picture is not part way through the program");
        // And a job with no axis draws flat however far the clock has run.
        app.manufacture.job = Some(serde_json::json!({"stock": {"size": [100.0, 100.0, 10.0]}}));
        app.manufacture.panel = Panel::Simulate;
        assert_eq!(turn_of(&app), Spin::NONE, "a flat job has no axis to turn about");
    }

    /// Once the simulation worker has produced a stock frame, `drawn_sim_time` locks the tool and
    /// trail to `shown_time` so the cutter never runs ahead of the material being removed.
    #[test]
    fn drawn_sim_time_locks_to_shown_time_when_stock_frame_exists() {
        let mut app = crate::SolveApp::new(solidcraft_engine::Session::default(), crate::Services::default());
        app.manufacture.sim.time = 230.0;
        app.manufacture.sim.shown_time = 105.0;
        // Before any worker frame, fall back to `sim.time`.
        assert_eq!(drawn_sim_time(&app), 230.0);
        // Once a worker frame is present, lock to `shown_time`.
        app.manufacture.sim.shown = Some(Field::for_stock([100.0, 100.0, 10.0]));
        assert_eq!(drawn_sim_time(&app), 105.0);
    }

    /// Orbiting right moves the near face of the stock to the right on screen (matching
    /// `Camera::orbit`), and orbiting down increases pitch toward the top view.
    #[test]
    fn manufacture_orbit_matches_design_camera_directions() {
        let area = Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0));
        let lo = [-50.0, -50.0, -10.0];
        let hi = [50.0, 50.0, 0.0];
        let start = Orbit::default();
        let v0 = View3::fit_bounds(lo, hi, area, start);
        let b0 = v0.back();
        // A point on the near side of the stock (in the direction toward the camera).
        let near = [f64::from(b0[0]) * 40.0, f64::from(b0[1]) * 40.0, 0.0];
        let p0 = v0.at(near[0], near[1], near[2]);

        // Drag right (+dx): near point must move right (+screen X), matching `Camera::orbit`.
        let right = Orbit { yaw: (start.yaw - 20.0 * 0.008) % std::f32::consts::TAU, ..start };
        let p_right = View3::fit_bounds(lo, hi, area, right).at(near[0], near[1], near[2]);
        assert!(p_right.x > p0.x, "drag right moved near point left: {} -> {}", p0.x, p_right.x);

        // Drag down (+dy): view must tilt more toward top-down (larger back.z), matching `Camera::orbit`.
        let down = Orbit { pitch: (start.pitch + 20.0 * 0.008).clamp(PITCH_MIN, PITCH_MAX), ..start };
        let b_down = View3::fit_bounds(lo, hi, area, down).back();
        assert!(b_down[2] > b0[2], "drag down tilted away from top view: {} -> {}", b0[2], b_down[2]);
    }

    /// 3D mouse motion (direct HID `device_motion` and bridge `bridge_motion`) pans, zooms and
    /// orbits the Manufacture canvas and consumes the queued motion, matching `navigation::device`.
    #[test]
    fn space_mouse_moves_the_manufacture_canvas() {
        use crate::space_mouse::{BridgeMotion, DeviceMotion, Motion};
        let mut app = crate::SolveApp::new(solidcraft_engine::Session::default(), crate::Services::default());
        let ctx = crate::fonts::test_context();
        let before = app.manufacture.view;
        app.viewport.device_motion = Some(DeviceMotion {
            motion: Motion { translation: [0.5, 0.4, -0.3], rotation: [0.2, 0.3, 0.0] },
            seconds: 0.05,
        });
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(800.0, 600.0))),
            focused: true,
            ..Default::default()
        };
        let mut out = ctx.run_ui(raw.clone(), |ui| draw_stock(&mut app, ui));
        out.textures_delta.clear();
        assert!(app.viewport.device_motion.is_none(), "manufacture canvas must consume device_motion");
        let after = app.manufacture.view;
        assert_ne!(after.yaw, before.yaw, "3D mouse ry must orbit yaw");
        assert_ne!(after.pitch, before.pitch, "3D mouse rx must orbit pitch");
        assert!(after.zoom > before.zoom, "3D mouse +y must zoom in");
        assert!(after.pan.x > 0.0 && after.pan.y < 0.0, "3D mouse x/z must pan: {:?}", after.pan);

        let before_bridge = app.manufacture.view;
        app.viewport.bridge_motion = Some(BridgeMotion { orbit: [10.0, 5.0], pan: [12.0, -8.0], zoom: 1.0 });
        let mut out = ctx.run_ui(raw, |ui| draw_stock(&mut app, ui));
        out.textures_delta.clear();
        assert!(app.viewport.bridge_motion.is_none(), "manufacture canvas must consume bridge_motion");
        assert_ne!(app.manufacture.view.yaw, before_bridge.yaw);
        assert!(app.manufacture.view.zoom > before_bridge.zoom);
    }
}
