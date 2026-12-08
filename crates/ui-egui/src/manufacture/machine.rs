//! `manufacture` — machine.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// The work table's plate, its drafting grid and its outline: cool steel, deliberately not the
/// blank's warm alloy. A machine surface drawn in the stock's own hue reads as part of the part,
/// which is the one thing this layer must not do, so the plate is a different colour family and
/// well under the blank's brightness — the stock stays the subject of the frame. Every tone goes
/// through [`separate_from_page`], so the layer still reads on a light theme.
pub(super) const TABLE_PLATE: Color32 = crate::manufacture::scene_palette::SCENE.table_plate;
pub(super) const TABLE_GRID: Color32 = crate::manufacture::scene_palette::SCENE.table_grid;
pub(super) const TABLE_EDGE: Color32 = crate::manufacture::scene_palette::SCENE.table_edge;
/// A tapped hole in the plate: darker than the plate, so the plate reads as drilled rather than
/// painted, and light enough to stay a cue at the machine's framing.
pub(super) const TABLE_HOLE: Color32 = crate::manufacture::scene_palette::SCENE.table_hole;
/// The ring round a hole a two-sided job pins into. The only mark on the plate that is not just a
/// property of the machine: it is what the flip turns the blank about.
pub(super) const DOWEL_RING: Color32 = crate::manufacture::scene_palette::SCENE.dowel_ring;
/// The travel envelope's wireframe: dimmer than the table's edge and dashed, because it is a
/// limit and not a surface — a solid box round the blank would read as something the part sits
/// inside of.
pub(super) const ENVELOPE_EDGE: Color32 = crate::manufacture::scene_palette::SCENE.envelope_edge;
/// The warning a blank the machine cannot take is drawn in: hot orange, far from both the page's
/// blue-grey and the alloy, so "this is wrong" lands before a word of the banner is read.
pub(super) const MACHINE_WARN: Color32 = crate::manufacture::scene_palette::SCENE.warn;
/// The work origin's three arrows, in the convention every CAM package draws them in — X red, Y
/// green, Z blue — lifted bright enough to read on the dark page.
pub(super) const AXIS_X: Color32 = crate::manufacture::scene_palette::SCENE.axis_x;
pub(super) const AXIS_Y: Color32 = crate::manufacture::scene_palette::SCENE.axis_y;
pub(super) const AXIS_Z: Color32 = crate::manufacture::scene_palette::SCENE.axis_z;
/// The ring round a zero that is a point of the part — a face's centre, a hole's axis, an edge's
/// midpoint. Warm white: it has to read against alloy, against a cut floor and against the page,
/// and it must not be mistaken for one of the three axes.
pub(super) const AXIS_RING: Color32 = crate::manufacture::scene_palette::SCENE.axis_ring;
/// The table's grid pitch, mm. The Carvera's bed is a drilled plate, and **its hole pattern is
/// unknown**: `CARVERA_SPEC.md` §10.5 records it as UNKNOWN, and the DXF that exists gives only
/// the 14.02 × 9.45 in outline with no hole centres on it. So this is a *stated* 20 mm drafting
/// grid — 18 × 12 squares over 360 × 240 mm — as a scale cue and nothing more. It is not a guess
/// at the real holes, and drawing a plausible hole grid here would be inventing machine geometry,
/// which this viewport does nowhere else either.
pub(super) const TABLE_GRID_MM: f64 = 20.0;
/// How much of the plate's thickness shows under its own top surface, mm: only the near edge of
/// it, and only so the table cannot read as a sheet of paper lying on the page.
pub(super) const TABLE_THICKNESS_MM: f64 = 3.0;

/// The machine the stock is clamped to, as this viewport draws it: the plate's outline, the
/// firmware's Z soft limit, and how far the blank hangs past either.
///
/// The numbers are the ones `cam.job` reports for the job — `envelope.x` / `envelope.y` for the
/// table (360 × 240 mm on a Carvera C1) and `envelope.z_check` for its height, which is the
/// firmware's **135 mm** soft limit and not the marketed 140: past it the controller trips a soft
/// limit with the tool still in the stock, so the envelope drawn here is the one a job is checked
/// against.
///
/// The frame is the job's own (X and Y centred on the **blank**, Z = 0 at its top), because that
/// is the frame every move, toolpath and overlay in this file is in, and the post's X0 Y0 is the
/// blank's bottom-left corner. The plate is therefore drawn where the setup says it is under that
/// blank: a blank clamped at the plate's centre puts the plate's centre on the origin, and a blank
/// clamped 40 mm off it puts the plate 40 mm the other way. That is the whole point of the layer —
/// the operator's clamp, the picture and the program's touch-off corner are one story.
pub(super) struct MachineFrame {
    /// The plate's own outline, mm.
    pub(super) area: [f64; 2],
    /// Where the plate's centre sits in the CAM frame, mm: the plate's centre less the blank's
    /// placement, so a blank clamped at the plate's centre lands on the origin.
    pub(super) centre: [f64; 2],
    /// The table surface in the CAM frame, mm: the bottom of the blank.
    pub(super) z: f64,
    /// The top of the travel envelope in the CAM frame, mm: `z` plus the firmware's Z limit.
    pub(super) top: f64,
    /// How much of the blank hangs past each edge of the plate, mm, in the order the reply gives
    /// it: −X, −Y, +X, +Y.
    pub(super) past: [f64; 4],
    /// How much of the blank's height is past the firmware's Z travel, mm.
    pub(super) over_z: f64,
    /// The plate's tapped holes in the CAM frame, mm: the machine's own positions shifted by the
    /// blank's placement, which is how the table is drawn.
    pub(super) holes: Vec<BedHoleFrame>,
    /// Where the blank's centre sits on the plate, mm from its front-left corner: the numbers the
    /// legend and the banner read back.
    pub(super) blank_xy: [f64; 2],
}

/// One tapped hole, placed for drawing: where it is in the CAM frame, how wide, and whether it is
/// one of the pinning holes.
pub(super) struct BedHoleFrame {
    /// The id printed beside the hole on the plate (`P3`), so a hover can name it and a pick can
    /// send the engine the same name the operator reads.
    pub(super) id: String,
    pub(super) x: f64,
    pub(super) y: f64,
    pub(super) d: f64,
    pub(super) dowel: bool,
}

impl MachineFrame {
    /// The frame to draw, from the `cam.job` reply. `None` when the reply carries no usable work
    /// area: a picture is not improved by inventing a machine.
    ///
    /// `stock` is the reply's own `stock` object: `blank_xy` (resolved, so a job that never named a
    /// placement arrives with the plate's centre) and `past_edges` (the machine's verdict). Both
    /// come from the engine rather than being recomputed here, so the drawing, the setup sheet and
    /// the job's warnings cannot disagree about where the blank is.
    pub(super) fn of(size: [f64; 3], stock: &Value, machine: &Value) -> Option<MachineFrame> {
        let env = machine.get("envelope")?;
        let num = |k: &str| env.get(k).and_then(Value::as_f64).filter(|v| v.is_finite() && *v > 0.0);
        let travel_z = num("z_check")?;
        let bed = machine.get("bed");
        let plate = |k: &str| bed.and_then(|b| b.get(k)).and_then(Value::as_f64).filter(|v| v.is_finite() && *v > 0.0);
        // The plate is the profile's measured bed when it has one, else the work area, which is
        // the same rectangle on a Carvera. The engine reads its placement against the same pair.
        let area = [plate("x").or_else(|| num("x"))?, plate("y").or_else(|| num("y"))?];
        let placed = |k: &str, i: usize| stock.get(k).and_then(|v| v.get(i)).and_then(Value::as_f64);
        // Omitted is the plate's centre, which is what the engine resolves too.
        let blank_xy = [placed("blank_xy", 0).unwrap_or(area[0] * 0.5), placed("blank_xy", 1).unwrap_or(area[1] * 0.5)];
        let past = [0, 1, 2, 3].map(|i| placed("past_edges", i).unwrap_or(0.0));
        let z = -size[2];
        let holes = bed
            .and_then(|b| b.get("holes"))
            .cloned()
            .map(|h| {
                h.as_array()
                    .map(Vec::as_slice)
                    .unwrap_or_default()
                    .iter()
                    .filter_map(|hole| {
                        Some(BedHoleFrame {
                            id: hole.get("id")?.as_str()?.to_string(),
                            x: hole.get("x")?.as_f64()? - blank_xy[0],
                            y: hole.get("y")?.as_f64()? - blank_xy[1],
                            d: hole.get("d")?.as_f64().unwrap_or(0.0),
                            dowel: hole.get("dowel").and_then(Value::as_bool).unwrap_or(false),
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        Some(MachineFrame {
            area,
            centre: [area[0] * 0.5 - blank_xy[0], area[1] * 0.5 - blank_xy[1]],
            z,
            top: z + travel_z,
            past,
            over_z: (size[2] - travel_z).max(0.0),
            holes,
            blank_xy,
        })
    }

    pub(super) fn half(&self) -> [f64; 2] {
        [self.area[0] / 2.0, self.area[1] / 2.0]
    }

    /// How much of the blank is past the plate per axis, mm: both sides added, the same sum the
    /// engine's `BlankPlacement::over` reports.
    pub(super) fn over(&self) -> [f64; 2] {
        [self.past[0] + self.past[2], self.past[1] + self.past[3]]
    }

    /// How much is past, in words, from the engine's one formatter.
    pub(super) fn overhang_words(&self) -> String {
        BlankPlacement { centre: self.blank_xy, past: self.past }.overhang_words()
    }

    /// Whether the blank fits the machine where it is clamped.
    pub(super) fn fits(&self) -> bool {
        self.over() == [0.0, 0.0] && self.over_z == 0.0
    }

    // There is deliberately no `bounds` method here any more: the camera used to hold the whole
    // machine, and centring and scaling on that box made an orbit drag both turn the part and pull
    // it closer. The frame is the blank's; the machine hangs off it and may run off the edge —
    // except when the blank is wrong, where `frame_bounds` holds the plate too so the overhang is
    // visible.
}

/// The box the camera holds for a job: the blank, and — only when the blank hangs past the plate —
/// the plate's footprint as well.
///
/// The blank alone sizes the picture, whether or not the table is drawn: the view turns about the
/// part, and the part is what the frame is for. Sizing the fit off the machine was what made a drag
/// both turn the part and bring it closer.
///
/// The exception is the warning itself: a blank that hangs past the plate is only legible against
/// the plate's edge, so that frame holds the plate's own footprint too — not its 135 mm cage, which
/// would shrink the blank to a postage stamp. A fitting blank frames exactly as it always did.
pub(super) fn frame_bounds(size: [f64; 3], machine: Option<&MachineFrame>) -> ([f64; 3], [f64; 3]) {
    let (lo, hi) = ([-size[0] / 2.0, -size[1] / 2.0, -size[2]], [size[0] / 2.0, size[1] / 2.0, 0.0]);
    match machine {
        Some(m) if !m.fits() => {
            let [hx, hy] = m.half();
            ([lo[0].min(m.centre[0] - hx), lo[1].min(m.centre[1] - hy), lo[2]], [hi[0].max(m.centre[0] + hx), hi[1].max(m.centre[1] + hy), hi[2]])
        }
        _ => (lo, hi),
    }
}

/// The table and the travel envelope, drawn *under* the stock: one plate with a stated grid, its
/// own outline, and — when the diagnostic layer asks for it — the envelope's dashed cage. Static
/// geometry, drawn once per frame from the same camera the stock is drawn with — a few hundred
/// painter segments, no GPU scene, and nothing rebuilt when the cut moves. The plate is drawn where
/// the setup clamps it, which is why it can be off the origin: `m.centre` is the plate's centre in
/// the blank's frame.
///
/// `envelope` is the viewport's diagnostic layer (`Layer::Envelope`), off by default: the cage is
/// the firmware's *movement* limit, not a body of the machine, and on a three-quarter frame its
/// dashed top and verticals read as a second bounding box hanging over the work. It is drawn when
/// the operator asks for the diagnostic, and the plate and the job's zero never depend on it.
pub(super) fn draw_table(
    painter: &egui::Painter,
    view: &CamView,
    m: &MachineFrame,
    size: [f64; 3],
    t: &solidcraft_theme::Tokens,
    picked: &[String],
    hovered: Option<&str>,
    armed: bool,
    envelope: bool,
) {
    let page = cam_page(t.viewport_top);
    let plate = separate_from_page(TABLE_PLATE, page);
    let grid = separate_from_page(TABLE_GRID, page);
    let edge = separate_from_page(TABLE_EDGE, page);
    let limit = separate_from_page(ENVELOPE_EDGE, page);
    let [hx, hy] = m.half();
    let (cx, cy) = (m.centre[0], m.centre[1]);
    let (x0, x1, y0, y1) = (cx - hx, cx + hx, cy - hy, cy + hy);
    let corner = |z: f64| [view.at(x0, y0, z), view.at(x1, y0, z), view.at(x1, y1, z), view.at(x0, y1, z)];
    // The plate's own edge first, and only the sides that face the camera: four faces painted in
    // any order would leave a far one over a near one.
    let under = m.z - TABLE_THICKNESS_MM.min(size[2].max(1.0));
    let side = scaled(plate, 0.72);
    let cam = view.back();
    for (n, a, b) in
        [([0.0_f64, -1.0], [x0, y0], [x1, y0]), ([1.0, 0.0], [x1, y0], [x1, y1]), ([0.0, 1.0], [x1, y1], [x0, y1]), ([-1.0, 0.0], [x0, y1], [x0, y0])]
    {
        if n[0] * f64::from(cam[0]) + n[1] * f64::from(cam[1]) <= 0.0 {
            continue;
        }
        painter.add(egui::Shape::convex_polygon(
            vec![view.at(a[0], a[1], m.z), view.at(b[0], b[1], m.z), view.at(b[0], b[1], under), view.at(a[0], a[1], under)],
            side,
            egui::Stroke::NONE,
        ));
    }
    let base = corner(m.z);
    painter.add(egui::Shape::convex_polygon(base.to_vec(), plate, egui::Stroke::NONE));
    // The grid, at the stated pitch: a scale cue, never a claim about the bed's holes.
    let line = egui::Stroke::new(1.0, grid);
    let mut x = x0 + TABLE_GRID_MM;
    while x < x1 - 1e-6 {
        painter.line_segment([view.at(x, y0, m.z), view.at(x, y1, m.z)], line);
        x += TABLE_GRID_MM;
    }
    let mut y = y0 + TABLE_GRID_MM;
    while y < y1 - 1e-6 {
        painter.line_segment([view.at(x0, y, m.z), view.at(x1, y, m.z)], line);
        y += TABLE_GRID_MM;
    }
    // Makera's own holes, where Makera taps them. A plate nobody measured has none here, which is
    // why the grid above stays a scale cue: holes are drawn from the profile, never from a pitch.
    if !m.holes.is_empty() {
        let hole = separate_from_page(TABLE_HOLE, page);
        let ring = separate_from_page(DOWEL_RING, page);
        for h in &m.holes {
            let c = view.at(h.x, h.y, m.z);
            // The hole's radius as the projection draws it, measured rather than assumed, so a
            // hole stays the size the plate says at any yaw or zoom without the painter needing a
            // scale the GPU path does not have.
            let r = (view.at(h.x + h.d * 0.5, h.y, m.z) - c).length().max(1.1);
            painter.circle_filled(c, r, hole);
            // A handle per hole, so a script (or the screenshot rig) can aim at the id it means
            // without working out where the plate put it.
            crate::scenario::publish_handle(&format!("manufacture:bed_hole:{}", h.id), c);
            if h.dowel {
                painter.circle_stroke(c, r + 2.0, egui::Stroke::new(1.4, ring));
            }
            // The mounting-hole selection: a picked hole is ringed in the warning colour and its
            // bore filled with it, so it reads as chosen at a glance; the hole under the pointer is
            // ringed brighter still. While picking is armed every hole gets a faint ring, which is
            // how the plate says "these are the things a click can take".
            let chosen = picked.iter().any(|p| p.eq_ignore_ascii_case(&h.id));
            let under = hovered.is_some_and(|p| p.eq_ignore_ascii_case(&h.id));
            if chosen {
                let mark = t.warning;
                painter.circle_filled(c, r.max(3.0), mark.gamma_multiply(0.55));
                painter.circle_stroke(c, r.max(3.0) + 2.0, egui::Stroke::new(2.0, mark));
            } else if armed || under {
                painter.circle_stroke(
                    c,
                    r + 1.0,
                    egui::Stroke::new(if under { 2.0 } else { 1.0 }, t.accent.gamma_multiply(if under { 0.95 } else { 0.45 })),
                );
            }
        }
    }
    painter.add(egui::Shape::closed_line(base.to_vec(), egui::Stroke::new(1.5, edge)));
    // The firmware's travel envelope: the work area up to the Z soft limit, as a dashed cage with
    // no top surface and no bottom. Its four verticals stand on the table's own corners, so the
    // plate reads as the floor of the volume the machine will move in — when the diagnostic layer
    // is on. Off by default: it is the movement limit, not a body of the machine, and the card
    // reported its dashed top and leader-like verticals as construction debris over the work.
    if envelope {
        let dash = egui::Stroke::new(1.0, limit);
        let top = corner(m.top);
        for i in 0..4 {
            let j = (i + 1) % 4;
            painter.extend(egui::Shape::dashed_line(&[top[i], top[j]], dash, 7.0, 5.0));
            painter.extend(egui::Shape::dashed_line(&[base[i], top[i]], dash, 7.0, 5.0));
        }
    }
}

/// The job's zero and its words, from the `cam.job` reply: `([x, y, z], on the part?)` in the CAM
/// frame every move is in. A reply from a build that carries no origin is the blank's bottom-left
/// corner at its top, which is what every program had before an origin could be picked.
pub(super) fn job_origin(job: &Value) -> ([f64; 3], bool) {
    let read = |k: &str, i: usize| job.get("origin").and_then(|o| o.get(k)).and_then(|v| v.get(i)).and_then(Value::as_f64);
    let size = |i: usize| job.get("stock").and_then(|s| s.get("size")).and_then(|v| v.get(i)).and_then(Value::as_f64).unwrap_or(0.0);
    let zero = [read("zero", 0).unwrap_or(-size(0) / 2.0), read("zero", 1).unwrap_or(-size(1) / 2.0), read("zero", 2).unwrap_or(0.0)];
    let on_the_part = job.get("origin").and_then(|o| o.get("kind")).and_then(Value::as_str).is_some_and(|k| k != "stock_corner");
    (zero, on_the_part)
}

/// The job's zero, in the words the legend prints: where the arrows stand, in the job's own words.
pub(super) fn job_origin_words(job: &Value) -> String {
    job.get("origin")
        .and_then(|o| o.get("label"))
        .and_then(Value::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| "at the blank's bottom-left corner, Z0 on its top face".to_string())
}

/// The keep-outs: the volumes the program must not enter — a clamp, a fixture plate, the chuck.
///
/// Drawn as translucent prisms in the warning tone with a wireframe and the operator's own name,
/// so they read as *not part of the part*: nothing else in the frame is that colour, nothing else
/// is a wireframe, and the label is the name the finding and the setup sheet use. The volume drawn
/// is the volume the check uses — the declared box or cylinder grown by its stated margin — so the
/// picture cannot promise more room than the program has.
///
/// `labels` off (`cam.view {labels: false}`) draws the volumes without their chips, which is the
/// frame a comparison to a reference is made on.
pub(super) fn draw_keepouts(painter: &egui::Painter, view: &CamView, job: &Value, t: &solidcraft_theme::Tokens, labels: bool) {
    let ink = t.warning;
    // A transparent solid: enough tint to read as an object over the stock and over the page,
    // nowhere near enough to hide the toolpaths that bend round it (which are drawn after it).
    let fill = ink.gamma_multiply(0.16);
    let wire = egui::Stroke::new(1.2, ink.gamma_multiply(0.85));
    let faint = egui::Stroke::new(1.0, ink.gamma_multiply(0.45));
    let cam = view.back();
    let num = |v: Option<&Value>, i: usize| v.and_then(|a| a.get(i)).and_then(Value::as_f64);
    for k in job["keepouts"].as_array().into_iter().flatten() {
        let name = k["name"].as_str().unwrap_or("keep-out");
        let margin = k["margin"].as_f64().unwrap_or(0.0).max(0.0);
        // The two rings the prism is built from: the same four corners for a box, a 24-gon for a
        // cylinder. A prism is prism either way, so one pass draws both shapes.
        let (ring, z0, z1) = match k["kind"].as_str().unwrap_or("box") {
            "cylinder" => {
                let (cx, cy) = (num(k.get("centre"), 0).unwrap_or(0.0), num(k.get("centre"), 1).unwrap_or(0.0));
                let r = (k["diameter"].as_f64().unwrap_or(0.0) / 2.0 + margin).max(0.01);
                let (zb, zt) = (num(k.get("z"), 0).unwrap_or(0.0), num(k.get("z"), 1).unwrap_or(0.0));
                let mut ring: Vec<(f64, f64)> = Vec::with_capacity(24);
                for i in 0..24 {
                    #[allow(clippy::cast_precision_loss)]
                    let a = std::f64::consts::TAU * (i as f64) / 24.0;
                    ring.push((cx + r * a.cos(), cy + r * a.sin()));
                }
                (ring, zb - margin, zt + margin)
            }
            _ => {
                let (x0, y0, zz0) = (num(k.get("min"), 0).unwrap_or(0.0), num(k.get("min"), 1).unwrap_or(0.0), num(k.get("min"), 2).unwrap_or(0.0));
                let (x1, y1, zz1) = (num(k.get("max"), 0).unwrap_or(0.0), num(k.get("max"), 1).unwrap_or(0.0), num(k.get("max"), 2).unwrap_or(0.0));
                let ring = vec![(x0 - margin, y0 - margin), (x1 + margin, y0 - margin), (x1 + margin, y1 + margin), (x0 - margin, y1 + margin)];
                (ring, zz0 - margin, zz1 + margin)
            }
        };
        if z1 <= z0 || ring.len() < 3 {
            continue;
        }
        let n = ring.len();
        let bottom: Vec<Pos2> = ring.iter().map(|(x, y)| view.at(*x, *y, z0)).collect();
        let top: Vec<Pos2> = ring.iter().map(|(x, y)| view.at(*x, *y, z1)).collect();
        // Every face, far ones first: a translucent solid reads in depth, and a near face painted
        // over a far one in the wrong order would read as a solid lid.
        let mut faces: Vec<(f32, Vec<Pos2>)> = Vec::with_capacity(n + 2);
        for i in 0..n {
            let j = (i + 1) % n;
            let face = vec![bottom[i], bottom[j], top[j], top[i]];
            let (mx, my) = ((ring[i].0 + ring[j].0) / 2.0, (ring[i].1 + ring[j].1) / 2.0);
            faces.push((view.nearness(mx, my, (z0 + z1) / 2.0), face));
        }
        faces.push((
            view.nearness(ring.iter().map(|p| p.0).sum::<f64>() / n as f64, ring.iter().map(|p| p.1).sum::<f64>() / n as f64, z1),
            top.clone(),
        ));
        faces.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, face) in faces {
            painter.add(egui::Shape::convex_polygon(face, fill, egui::Stroke::NONE));
        }
        // The wireframe: the two rings and the uprights that face the camera, so the solid has an
        // edge to read at every yaw.
        painter.add(egui::Shape::closed_line(top.clone(), wire));
        painter.add(egui::Shape::closed_line(bottom.clone(), faint));
        for i in 0..n {
            let j = (i + 1) % n;
            // The outward normal of this side in XY, against the direction the eye looks from.
            let (dx, dy) = (ring[j].0 - ring[i].0, ring[j].1 - ring[i].1);
            let (nx, ny) = (dy, -dx);
            if nx * f64::from(cam[0]) + ny * f64::from(cam[1]) <= 0.0 {
                continue;
            }
            painter.line_segment([bottom[i], top[i]], faint);
            painter.line_segment([bottom[j], top[j]], faint);
        }
        // The name, on the solid's top face: the operator's own words, which is what the finding
        // and the setup sheet print too.
        let at = view.at(ring.iter().map(|p| p.0).sum::<f64>() / n as f64, ring.iter().map(|p| p.1).sum::<f64>() / n as f64, z1);
        crate::scenario::publish_handle(&format!("manufacture:keepout:{name}"), at);
        if labels {
            halo_text(painter, at + egui::vec2(0.0, -6.0), &format!("NO-GO · {name}"), ink, 12.0, egui::Align2::CENTER_BOTTOM);
        }
    }
}

/// The work origin and the machine's verdict on the blank, drawn *over* the stock: X, Y and Z
/// arrows at the **job's zero** — the point `cam.job` reports the program's X0 Y0 Z0 to be, which
/// is the blank's bottom-left corner at its top for a job that picked nothing, and a picked face,
/// hole, edge or bed hole for one that did — and, when the blank does not fit, the stock itself in
/// the warning colour with a banner saying by how much.
///
/// The arrows used to stand at the CAM frame's own origin (the blank's top centre) whatever the
/// program did, which told an operator to touch off 30 mm from where the file cut. They stand on
/// the zero now, and the legend says which zero it is.
#[allow(clippy::too_many_arguments)]
pub(super) fn draw_machine_over(
    painter: &egui::Painter,
    view: &CamView,
    m: &MachineFrame,
    size: [f64; 3],
    r: Rect,
    labels: bool,
    t: &solidcraft_theme::Tokens,
    zero: [f64; 3],
    on_the_part: bool,
) {
    let page = cam_page(t.viewport_top);
    // The offending blank: a box's projection is the convex hull of its eight corners, so this
    // tints the blank and nothing around it.
    if !m.fits() {
        let (w, h) = (size[0] / 2.0, size[1] / 2.0);
        let mut pts = Vec::with_capacity(8);
        for x in [-w, w] {
            for y in [-h, h] {
                for z in [-size[2], 0.0] {
                    pts.push(view.at(x, y, z));
                }
            }
        }
        let hull = silhouette(&pts);
        let tint = crate::manufacture::scene_palette::wash(MACHINE_WARN, 104);
        painter.add(egui::Shape::convex_polygon(hull.clone(), tint, egui::Stroke::NONE));
        painter.add(egui::Shape::closed_line(hull, egui::Stroke::new(2.0, MACHINE_WARN)));
        warning(painter, r, m, size, t);
    }
    let o = view.at(zero[0], zero[1], zero[2]);
    // A ring round the datum when it is a point of the part: the arrows say which way X, Y and Z
    // run, and this says *which* point they run from — a face's centre, a hole's axis, an edge's
    // midpoint. On a blank corner the corner already says it, so nothing is drawn over the stock.
    if on_the_part && labels {
        let page = cam_page(t.viewport_top);
        let ring = separate_from_page(AXIS_RING, page);
        let r_mm = (size[0].max(size[1]) * 0.035).clamp(0.8, 4.0);
        let mut pts = Vec::with_capacity(25);
        for k in 0..24 {
            let a = std::f64::consts::TAU * f64::from(k) / 24.0;
            pts.push(view.at(zero[0] + r_mm * a.cos(), zero[1] + r_mm * a.sin(), zero[2]));
        }
        painter.add(egui::Shape::closed_line(pts, egui::Stroke::new(2.0, ring)));
        // A dot at the point itself, so the ring has a centre when the axes are behind it.
        painter.circle_filled(o, 3.0, ring);
    }
    // Long enough to clear the blank's own face and short enough never to run off the plate: a
    // triad that scaled with the window would lie about a length the machine does not have.
    let arm = (size[0].max(size[1]) * 0.5).clamp(8.0, 40.0).min(m.area[0] * 0.25);
    for (dir, colour, letter) in [([1.0, 0.0, 0.0], AXIS_X, "X"), ([0.0, 1.0, 0.0], AXIS_Y, "Y"), ([0.0, 0.0, 1.0], AXIS_Z, "Z")] {
        let tone = separate_from_page(colour, page);
        let tip = view.at(arm * dir[0], arm * dir[1], arm * dir[2]);
        let v = tip - o;
        let d = v / v.length().max(1e-3);
        // A dark edge under each shaft: the arrow crosses the blank's own top face as well as the
        // page, and a red line on the pale alloy is a red line on a pale ground without it.
        painter.line_segment([o, tip - d * 11.0], egui::Stroke::new(4.0, crate::manufacture::scene_palette::SCENE.shade_soft));
        painter.line_segment([o, tip - d * 11.0], egui::Stroke::new(2.0, tone));
        let n = vec2(-d.y, d.x);
        painter.add(egui::Shape::convex_polygon(vec![tip, tip - d * 12.0 + n * 4.5, tip - d * 12.0 - n * 4.5], tone, egui::Stroke::NONE));
        if labels {
            halo_text(painter, tip + d * 14.0, letter, tone, 15.0, egui::Align2::CENTER_CENTER);
        }
    }
    // The datum itself is the three arrows: they meet at X0 Y0 Z0, which is the blank's own top
    // centre, and the legend says so in words. A chip on the canvas here only crowded the arrow
    // roots.
}

/// The banner naming what the machine cannot take, in words, so a red blank is not a puzzle.
pub(super) fn warning(painter: &egui::Painter, r: Rect, m: &MachineFrame, size: [f64; 3], t: &solidcraft_theme::Tokens) {
    let why = overhang_note(m, size);
    let galley = painter.layout_no_wrap(why, egui::FontId::proportional(t.font_heading), MACHINE_WARN);
    let at = r.left_top() + vec2(16.0, 46.0);
    let box_ = egui::Rect::from_min_size(at, galley.size() + vec2(18.0, 12.0));
    painter.rect_filled(box_.expand(1.0), 3.0, t.border);
    painter.rect_filled(box_, 3.0, crate::manufacture::scene_palette::SCENE.shade_warm);
    painter.galley(at + vec2(9.0, 6.0), galley, MACHINE_WARN);
}

/// What the banner says: by how much, and past which edge. Said in the machine's own numbers and
/// in the plate's own frame, so the fix — slide the blank, or change it — is readable off the
/// sentence and lands in the field that set it (`blank_xy`).
pub(super) fn overhang_note(m: &MachineFrame, size: [f64; 3]) -> String {
    let mut why = String::new();
    if !m.past.iter().all(|p| *p == 0.0) {
        why.push_str(&format!(
            "blank {:.1} × {:.1} mm on the {:.0} × {:.0} mm table hangs {}",
            size[0],
            size[1],
            m.area[0],
            m.area[1],
            m.overhang_words()
        ));
    }
    if m.over_z > 0.0 {
        if !why.is_empty() {
            why.push_str("; ");
        }
        why.push_str(&format!("blank {:.1} mm tall is {:.1} mm past the {:.0} mm Z travel", size[2], m.over_z, m.top - m.z));
    }
    why
}

/// Text over the picture with its own dark backing: an arrow tip lands on the blank's bright top
/// face as often as on the page, and a letter drawn straight onto either is unreadable on one of
/// them.
pub(super) fn halo_text(painter: &egui::Painter, at: Pos2, text: &str, colour: Color32, size: f32, align: egui::Align2) {
    let galley = painter.layout_no_wrap(text.to_owned(), egui::FontId::monospace(size), colour);
    let rect = align.anchor_size(at, galley.size());
    painter.rect_filled(rect.expand(3.0), 2.0, crate::manufacture::scene_palette::SCENE.shade_plate);
    painter.galley(rect.min, galley, colour);
}

/// The convex hull of a point set, counter-clockwise (monotone chain). Eight projected corners of
/// a box are its silhouette, so a fill shaped by this covers the blank exactly and nothing else.
pub(super) fn silhouette(points: &[Pos2]) -> Vec<Pos2> {
    let mut p = points.to_vec();
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    p.dedup_by(|a, b| (a.x - b.x).abs() < 1e-4 && (a.y - b.y).abs() < 1e-4);
    if p.len() < 3 {
        return p;
    }
    let cross = |o: Pos2, a: Pos2, b: Pos2| (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    let mut lower: Vec<Pos2> = Vec::new();
    for q in &p {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], *q) <= 0.0 {
            lower.pop();
        }
        lower.push(*q);
    }
    let mut upper: Vec<Pos2> = Vec::new();
    for q in p.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], *q) <= 0.0 {
            upper.pop();
        }
        upper.push(*q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// **The places the played-out program never reached**, drawn in the warning colour the keep-outs
/// use: material the design wants void, standing where the simulation left it.
///
/// The verdict is a list; the thing being judged is a picture. A list cannot be compared with the
/// stock on screen, so each place is drawn as the block of material that should not be there — its
/// footprint from the check's own `bounds`, its height the depth the stock stands above the part —
/// with its name on it. This is the layer that stops a lid with three pockets roughed from reading
/// as a finished lid.
pub(super) fn draw_uncut(painter: &egui::Painter, view: &CamView, verdict: &Value, t: &solidcraft_theme::Tokens, labels: bool) {
    let ink = t.warning;
    // More opaque than a keep-out: a keep-out is a volume the tool must avoid, and a place the
    // program never reached is a defect in the part. It has to read as wrong from across the room.
    let fill = ink.gamma_multiply(0.34);
    let wire = egui::Stroke::new(1.6, ink);
    let faint = egui::Stroke::new(1.0, ink.gamma_multiply(0.5));
    let num = |v: Option<&Value>, i: usize| v.and_then(|a| a.get(i)).and_then(Value::as_f64);
    for (i, place) in verdict["places"].as_array().into_iter().flatten().enumerate() {
        let (Some(x0), Some(y0), Some(x1), Some(y1)) =
            (num(place.get("bounds"), 0), num(place.get("bounds"), 1), num(place.get("bounds"), 2), num(place.get("bounds"), 3))
        else {
            continue;
        };
        let Some(z_top) = num(place.get("at"), 2) else { continue };
        // The material standing: from the surface the field left to the part's own surface below
        // it. A place with no measured height still gets a visible slab rather than a decal.
        let into = place["into_mm"].as_f64().unwrap_or(0.0).max(0.05);
        let z_bot = z_top - into;
        let ring = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
        let top: Vec<Pos2> = ring.iter().map(|(x, y)| view.at(*x, *y, z_top)).collect();
        let bottom: Vec<Pos2> = ring.iter().map(|(x, y)| view.at(*x, *y, z_bot)).collect();
        // The sides, far ones first: a translucent block reads in depth, and a near face painted
        // over a far one in the wrong order reads as a solid lid.
        let mut faces: Vec<(f32, Vec<Pos2>)> = Vec::with_capacity(6);
        for k in 0..4 {
            let j = (k + 1) % 4;
            let (mx, my) = ((ring[k].0 + ring[j].0) / 2.0, (ring[k].1 + ring[j].1) / 2.0);
            faces.push((view.nearness(mx, my, (z_top + z_bot) / 2.0), vec![bottom[k], bottom[j], top[j], top[k]]));
        }
        let (cx, cy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        faces.push((view.nearness(cx, cy, z_top), top.clone()));
        faces.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, face) in faces {
            painter.add(egui::Shape::convex_polygon(face, fill, egui::Stroke::NONE));
        }
        painter.add(egui::Shape::closed_line(top.clone(), wire));
        painter.add(egui::Shape::closed_line(bottom.clone(), faint));
        for k in 0..4 {
            painter.line_segment([bottom[k], top[k]], faint);
        }
        let at = view.at(cx, cy, z_top);
        crate::scenario::publish_handle(&format!("manufacture:uncut:{i}"), at);
        if labels {
            halo_text(painter, at + egui::vec2(0.0, -6.0), &format!("NEVER CUT · {into:.1} mm"), ink, 12.0, egui::Align2::CENTER_BOTTOM);
        }
    }
}
