//! `manufacture` — rotary.rs: the 4th axis's chuck, and the blank it holds.
//!
//! A rotary job used to draw exactly like a flat one: a blank floating over the bed, with the
//! panel's `A180.0` row the only sign that anything turns. This module draws the machine the
//! blank is actually held in — the chuck's body and the jaws gripping the stock at its chuck end
//! — and `viewport::Spin` turns the stock (and the jaws with it) as the program turns the axis.
//!
//! Every number here comes from the machine profile's `rotary.chuck` block, which was measured
//! off Makera's own STEP (`source` on the block says which file and which measurement); nothing
//! is drawn at a size this file invented, exactly as the table's holes are not. A profile with no
//! chuck block draws no chuck.
//!
//! ## Which way the jaws face
//!
//! The jaws are on the chuck, and the chuck turns with the part: the spindle assembly is one
//! rigid body. So the jaws are drawn at their home angle **plus** the index in force, which is
//! what keeps their grip faces on the blank's faces at every index — including on a bar whose
//! section is not square, where a jaw left behind in machine space would float a few millimetres
//! off the turned stock. Four identical jaws every 90° make the turn itself invisible at the
//! indexes a program uses; it is the grip that it matters for.

use super::*;

/// How many strips the body's cylinder is cut into. Enough that its silhouette is a circle at
/// any zoom this viewport frames a 63 mm chuck at, and no more: each strip is a quad the painter
/// sorts by hand.
const BODY_FACES: usize = 40;

/// The chuck the job is held in, read from the machine profile and placed against the blank.
pub(super) struct ChuckFrame {
    /// The body, mm: outside diameter and how deep it runs behind its face.
    pub(super) body_d: f64,
    pub(super) body_depth: f64,
    /// Where the axis is in the stock frame: Y and Z, mm.
    pub(super) centre: [f64; 2],
    /// Where the chuck's face is along X, mm: the blank's own chuck end.
    pub(super) face_x: f64,
    /// A jaw's tangential width, axial length and how far it stands in front of the face, mm.
    pub(super) width: f64,
    pub(super) length: f64,
    pub(super) proud: f64,
    /// The radius the STEP draws the grip face at, mm: the position the jaw's staircase is
    /// measured from. A jaw is a rigid block that slides radially, so its steps move with the
    /// face by `grip - closed`; at `closed` itself the drawing is the measured section exactly.
    pub(super) closed: f64,
    /// The jaws in the blank's own A0 frame: the angle each sits at, and the radius its grip
    /// face is drawn at — the blank's half-extent in that direction, held between the jaws'
    /// own meeting radius (`width / 2`) and the profile's `modelled` opening.
    pub(super) jaws: Vec<(f64, f64)>,
    /// The radial staircase from the jaw's back: `(radius, from_back, to_back)`, mm.
    pub(super) steps: Vec<(f64, f64, f64)>,
}

impl ChuckFrame {
    /// The chuck for `job` on `machine`, or `None` when either says nothing to draw: a flat job
    /// has no chuck, and a profile that never measured one draws none rather than one guessed.
    pub(super) fn of(job: &Value, machine: &Value) -> Option<ChuckFrame> {
        let chuck = machine.get("rotary")?.get("chuck")?;
        let rotary = job.get("rotary").filter(|r| !r.is_null())?;
        let stock = job.get("stock")?;
        let size: Vec<f64> = stock.get("size")?.as_array()?.iter().filter_map(Value::as_f64).collect();
        if size.len() != 3 {
            return None;
        }
        let num = |v: &Value, k: &str| v.get(k).and_then(Value::as_f64).filter(|n| n.is_finite());
        let body = chuck.get("body")?;
        let jaws = chuck.get("jaws")?;
        let grip = jaws.get("grip")?;
        let body_d = num(body, "diameter")?;
        let body_depth = num(body, "depth")?;
        let modelled = num(grip, "modelled")?;
        // Where the STEP draws the grip face: the datum the jaw's staircase is measured from. The
        // profile carries it as `inner` (spelled `closed` in some dumps), and a profile that
        // states neither is one whose jaws are drawn at the opening.
        let closed = num(grip, "closed").or_else(|| num(grip, "inner")).unwrap_or(modelled);
        let width = num(jaws, "width")?;
        let length = num(jaws, "length")?;
        let proud = num(jaws, "proud")?;
        // The floor a grip face may slide to. The jaws are `width` mm wide on a square bolt
        // circle, so at radius `width / 2` a jaw's corner meets the face of the jaw beside it and
        // nearer than that they would interpenetrate. That is the only hard stop the measurement
        // gives: the STEP draws this chuck closed on a Ø20.5 workpiece (`grip.closed`), which is
        // where the jaws sit in the assembly, not the end of their travel — a 9.5 mm plate still
        // has to look held, and clamping at 10.25 drew its jaws 5.5 mm off the stock.
        let inner = width / 2.0;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let count = jaws.get("count").and_then(Value::as_u64).unwrap_or(4).clamp(1, 12) as usize;
        let steps: Vec<(f64, f64, f64)> =
            jaws.get("steps")?.as_array()?.iter().filter_map(|s| Some((num(s, "radius")?, num(s, "from_back")?, num(s, "to_back")?))).collect();
        if body_d <= 0.0 || body_depth <= 0.0 || width <= 0.0 || length <= 0.0 || steps.is_empty() {
            return None;
        }
        // Where the axis is: reported by the engine in the stock frame, because the frame's Z = 0
        // is the highest the blank ever reaches and that is not the axis on a bar that stands
        // taller at one index than at another.
        let at = rotary.get("axis_at").and_then(Value::as_array);
        let centre = match (at.and_then(|a| a.first()).and_then(Value::as_f64), at.and_then(|a| a.get(1)).and_then(Value::as_f64)) {
            (Some(y), Some(z)) if y.is_finite() && z.is_finite() => [y, z],
            _ => [0.0, -size[2] / 2.0],
        };
        // The blank's own half-extent in each jaw's direction, so a stock narrower than the
        // modelled opening is **gripped** rather than floating inside it: a 20.5 mm bar in jaws
        // set for Ø35.2 closes onto the bar.
        let (half_y, half_z) = (size[1] / 2.0, size[2] / 2.0);
        let cylinder = stock.get("shape").and_then(Value::as_str).is_none_or(|s| s.eq_ignore_ascii_case("cylinder"));
        let half_at = |deg: f64| {
            if cylinder {
                return half_y;
            }
            // The distance from the centre to a rectangular section's boundary along a ray: the
            // nearest of the two faces it can meet, which is the face a jaw grips.
            let (s, c) = deg.to_radians().sin_cos();
            let ty = if c.abs() > 1e-9 { half_y / c.abs() } else { f64::INFINITY };
            let tz = if s.abs() > 1e-9 { half_z / s.abs() } else { f64::INFINITY };
            ty.min(tz)
        };
        let jaws: Vec<(f64, f64)> = (0..count)
            .map(|k| {
                let deg = k as f64 * 360.0 / count as f64;
                (deg, half_at(deg).clamp(inner, modelled))
            })
            .collect();
        Some(ChuckFrame {
            body_d,
            body_depth,
            centre,
            // The blank's chuck end: the work zero the setup sheet names, `X0` on the face.
            face_x: -size[0] / 2.0,
            width,
            length,
            proud,
            closed,
            jaws,
            steps,
        })
    }

    /// The box the chuck and its jaws occupy, in the stock frame: what the view has to hold so
    /// the machine holding the part is on screen with it.
    pub(super) fn bounds(&self) -> ([f64; 3], [f64; 3]) {
        // The outermost thing on the chuck is a jaw's front step, which has slid with its grip
        // face: the block is rigid, so the envelope moves with it.
        let outer = self.steps.iter().map(|s| s.0).fold(0.0, f64::max);
        let reach = self.jaws.iter().map(|&(_, grip)| outer + (grip - self.closed)).fold(self.body_d / 2.0, f64::max).max(self.width / 2.0);
        (
            [self.face_x - self.body_depth, self.centre[0] - reach, self.centre[1] - reach],
            [self.face_x + self.proud.max(0.0), self.centre[0] + reach, self.centre[1] + reach],
        )
    }

    /// A point of the machine's frame at radius `r`, tangential offset `s` and axial `x`, seen
    /// from `deg` round the axis. The jaws are drawn through this, so their angle is the only
    /// thing the index changes.
    fn point(&self, x: f64, deg: f64, r: f64, s: f64) -> [f64; 3] {
        let (sn, cs) = deg.to_radians().sin_cos();
        [x, self.centre[0] + r * cs - s * sn, self.centre[1] + r * sn + s * cs]
    }

    /// The radial direction at `deg`: the way a jaw's grip face faces, and its step faces.
    fn radial(deg: f64) -> [f32; 3] {
        let (sn, cs) = deg.to_radians().sin_cos();
        [0.0, cs as f32, sn as f32]
    }
}

/// One face of the drawing: where it sorts, its screen polygon and its colour.
type Face = (f32, Vec<Pos2>, Color32);

/// Push one face, keyed where its own middle is: the painter's depth order, computed on the same
/// camera that draws it.
fn push(faces: &mut Vec<Face>, view: &CamView, pts: &[[f64; 3]], normal: [f32; 3], colour: Color32) {
    if pts.len() < 3 {
        return;
    }
    #[allow(clippy::cast_precision_loss)]
    let n = pts.len() as f64;
    let mid = [pts.iter().map(|p| p[0]).sum::<f64>() / n, pts.iter().map(|p| p[1]).sum::<f64>() / n, pts.iter().map(|p| p[2]).sum::<f64>() / n];
    let near = view.nearness(mid[0], mid[1], mid[2]);
    let screen: Vec<Pos2> = pts.iter().map(|p| view.at(p[0], p[1], p[2])).collect();
    faces.push((near, screen, lit(colour, normal)));
}

/// A ring of points at `radius`, one per body face, at axial `x`.
fn ring(chuck: &ChuckFrame, x: f64, radius: f64) -> Vec<[f64; 3]> {
    (0..BODY_FACES)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)]
            let deg = i as f64 * 360.0 / BODY_FACES as f64;
            chuck.point(x, deg, radius, 0.0)
        })
        .collect()
}

/// The body: its outside, and the two discs. The face the jaws stand on is the one the blank's
/// chuck end is measured against, so it is drawn in the paler tone: it is what a person lines the
/// stock up against.
fn draw_body(faces: &mut Vec<Face>, view: &CamView, chuck: &ChuckFrame, body: Color32, face: Color32) {
    let rb = chuck.body_d / 2.0;
    let xf = chuck.face_x;
    let xb = xf - chuck.body_depth;
    for i in 0..BODY_FACES {
        #[allow(clippy::cast_precision_loss)]
        let (a0, a1) = (i as f64 * 360.0 / BODY_FACES as f64, (i + 1) as f64 * 360.0 / BODY_FACES as f64);
        let quad = [chuck.point(xb, a0, rb, 0.0), chuck.point(xf, a0, rb, 0.0), chuck.point(xf, a1, rb, 0.0), chuck.point(xb, a1, rb, 0.0)];
        push(faces, view, &quad, ChuckFrame::radial((a0 + a1) / 2.0), body);
    }
    // The two discs are circles, and a circle is convex: one face each, with the exact outline.
    push(faces, view, &ring(chuck, xf, rb), [1.0, 0.0, 0.0], face);
    push(faces, view, &ring(chuck, xb, rb), [-1.0, 0.0, 0.0], face);
}

/// One jaw: a block that slides radially, whose outer side is the profile's staircase. Drawn at
/// `deg` (its home angle plus the index), with its grip face at `grip`.
fn draw_jaw(faces: &mut Vec<Face>, view: &CamView, chuck: &ChuckFrame, deg: f64, grip: f64, colour: Color32) {
    let xf = chuck.face_x + chuck.proud;
    let xb = xf - chuck.length;
    let half = chuck.width / 2.0;
    // A jaw is one rigid block: the whole section slides radially with the grip face, so the
    // staircase moves by exactly as much as the face does. At the closed position the drawing is
    // the measured section, unchanged.
    let slide = grip - chuck.closed;
    let at = |x: f64, r: f64, s: f64| chuck.point(x, deg, r, s);
    let u = ChuckFrame::radial(deg);
    let tang = [0.0, -u[2], u[1]];
    // The grip face: the one the work touches, running the jaw's whole axial length.
    push(faces, view, &[at(xb, grip, -half), at(xf, grip, -half), at(xf, grip, half), at(xb, grip, half)], [-u[0], -u[1], -u[2]], colour);
    // The staircase: each step's outer face on the radius the profile gives it, and the side
    // panels that close the block — one quad per step per side, which is the shape exactly and
    // leaves the painter only convex pieces.
    for &(radius, from, to) in &chuck.steps {
        let radius = radius + slide;
        let (x0, x1) = (xb + from, xb + to);
        push(faces, view, &[at(x1, radius, -half), at(x0, radius, -half), at(x0, radius, half), at(x1, radius, half)], u, colour);
        push(faces, view, &[at(x0, grip, -half), at(x1, grip, -half), at(x1, radius, -half), at(x0, radius, -half)], tang, colour);
        push(
            faces,
            view,
            &[at(x0, grip, half), at(x0, radius, half), at(x1, radius, half), at(x1, grip, half)],
            [-tang[0], -tang[1], -tang[2]],
            colour,
        );
    }
    // The shoulders: where the staircase steps out, an axial face looking back down the jaw.
    for pair in chuck.steps.windows(2) {
        let x = xb + pair[1].1;
        push(
            faces,
            view,
            &[at(x, pair[0].0 + slide, -half), at(x, pair[1].0 + slide, -half), at(x, pair[1].0 + slide, half), at(x, pair[0].0 + slide, half)],
            [-1.0, 0.0, 0.0],
            colour,
        );
    }
    // The two ends: the jaw's front (the outermost step's radius) and its back.
    let front = chuck.steps.last().map_or(grip, |s| s.0 + slide);
    let back = chuck.steps.first().map_or(grip, |s| s.0 + slide);
    push(faces, view, &[at(xf, grip, -half), at(xf, front, -half), at(xf, front, half), at(xf, grip, half)], [1.0, 0.0, 0.0], colour);
    push(faces, view, &[at(xb, back, -half), at(xb, grip, -half), at(xb, grip, half), at(xb, back, half)], [-1.0, 0.0, 0.0], colour);
}

/// The chuck, drawn with the camera the machine is drawn with, its jaws turned to `spin` degrees
/// — the jaws turn with the stock, because on a 4th axis they do.
///
/// Painted far to near by each face's own `nearness`, the way every other solid this viewport
/// draws by hand is: a body and four jaws have a few hundred faces, and no order among them can
/// be written down in advance. `view` is the *machine's* camera — the chuck's body does not turn,
/// so its projection does not either; the index goes into the jaws' own angle instead.
pub(super) fn draw_chuck(painter: &egui::Painter, view: &CamView, chuck: &ChuckFrame, spin: f64, t: &solidcraft_theme::Tokens) {
    let page = cam_page(t.viewport_top);
    let body = separate_from_page(CHUCK_BODY, page);
    let face = separate_from_page(CHUCK_FACE, page);
    let jaw = separate_from_page(CHUCK_JAW, page);
    let mut faces: Vec<Face> = Vec::new();
    draw_body(&mut faces, view, chuck, body, face);
    for &(deg, grip) in &chuck.jaws {
        draw_jaw(&mut faces, view, chuck, deg + spin, grip, jaw);
    }
    // Stable: two faces of one jaw can share a key, and an unstable sort would swap them between
    // frames.
    faces.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, pts, colour) in faces {
        painter.add(egui::Shape::convex_polygon(pts, colour, egui::Stroke::NONE));
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)]
mod tests {
    use super::*;

    /// The C1's profile **as the engine ships it**, not a copy of its numbers: a test carrying
    /// its own copy would pass while the profile the renderer reads said something else, which is
    /// exactly the failure the `rotary.chuck` block exists to prevent.
    fn machine() -> Value {
        serde_json::from_str(include_str!("../../../engine/machines/carvera_c1.json")).expect("the C1 profile parses")
    }

    /// A blank on the 4th axis, as `cam.job` describes one: its section, its length, and where the
    /// engine resolved the axis in the stock frame. Z = 0 is the highest the blank reaches, so a
    /// bar's axis sits half its height below that.
    fn job(shape: &str, size: [f64; 3]) -> Value {
        serde_json::json!({
            "rotary": {"axis": "A", "centre_x": 46.0, "axis_at": [0.0, -size[2] / 2.0]},
            "stock": {"size": size, "shape": shape},
        })
    }

    /// The chuck is the machine's, to the millimetre: every number the drawing places a face at
    /// comes out of the profile's measured block.
    #[test]
    fn the_chuck_is_the_profiles_measured_one() {
        let m = machine();
        let chuck = ChuckFrame::of(&job("rect", [27.499, 20.498, 9.525]), &m).expect("the C1 has a chuck");
        assert_eq!(chuck.body_d, 63.0);
        assert_eq!(chuck.body_depth, 33.2);
        assert_eq!(chuck.width, 9.95);
        assert_eq!(chuck.length, 25.5);
        assert_eq!(chuck.proud, 13.4);
        assert_eq!(chuck.steps.iter().map(|s| s.0).collect::<Vec<_>>(), vec![19.55, 27.25, 35.75]);
        assert!(
            m["rotary"]["chuck"]["source"].as_str().unwrap_or_default().contains("CarveraC1_4 Axis_MachineModel v15.step"),
            "the block says where it was measured: {}",
            m["rotary"]["chuck"]["source"]
        );
        assert_eq!(chuck.jaws.len(), 4, "four jaws, one per rotation");
    }

    /// The blank's own faces are where the jaws close, and no nearer the axis than a jaw can go:
    /// the modelled jaws are open for a Ø35.2 workpiece, so a bar has to be **gripped** at its own
    /// half-width rather than floating in that opening — down to the radius where one jaw's face
    /// would meet the jaw beside it (`width / 2`), which is the only hard stop the measurement
    /// gives. The STEP's own 10.25 mm is where the jaws sit closed on a Ø20.5 workpiece, not the
    /// end of their travel, and treating it as a floor drew a 9.5 mm plate's jaws 5.5 mm off it.
    #[test]
    fn the_jaws_close_onto_the_blank_and_stop_at_the_chucks_opening() {
        let m = machine();
        let chuck = ChuckFrame::of(&job("rect", [27.499, 20.498, 9.525]), &m).expect("a chuck");
        // The pinned plug: 20.498 across Y, 9.525 across Z. The wide pair closes on its own
        // half-width (10.249); the thin pair wants 4.763 and stops at the jaws' own meeting radius.
        assert_eq!(chuck.jaws[0].0, 0.0);
        assert!((chuck.jaws[0].1 - 10.249).abs() < 1e-9, "{:?}", chuck.jaws);
        assert_eq!(chuck.jaws[1].0, 90.0);
        assert_eq!(chuck.jaws[1].1, 4.975, "the 9.5 mm side stops where the jaws meet: {:?}", chuck.jaws);
        assert!((chuck.jaws[2].1 - 10.249).abs() < 1e-9, "{:?}", chuck.jaws);
        assert_eq!(chuck.jaws[3].1, 4.975);

        // A bar above that floor is gripped at its own half-width, and never tighter.
        let bar = ChuckFrame::of(&job("cylinder", [100.0, 22.0, 22.0]), &m).expect("a chuck");
        for &(deg, grip) in &bar.jaws {
            assert_eq!(grip, 11.0, "at {deg}°");
        }
        let thin = ChuckFrame::of(&job("cylinder", [100.0, 8.0, 8.0]), &m).expect("a chuck");
        for &(deg, grip) in &thin.jaws {
            assert_eq!(grip, 4.975, "at {deg}°: jaws cannot pass through each other");
        }

        // A bar at the modelled size sits exactly where the STEP's jaws are.
        let wide = ChuckFrame::of(&job("cylinder", [240.0, 35.2, 35.2]), &m).expect("a chuck");
        for &(deg, grip) in &wide.jaws {
            assert_eq!(grip, 17.6, "at {deg}° the jaw is at the modelled opening");
        }
        // And a bar at the chuck's own closed position is closed on exactly, not clamped open.
        let closed = ChuckFrame::of(&job("cylinder", [100.0, 20.5, 20.5]), &m).expect("a chuck");
        for &(deg, grip) in &closed.jaws {
            assert_eq!(grip, 10.25, "at {deg}°");
        }
    }

    /// The chuck is at the blank's chuck end, and its jaws reach `proud` millimetres into the
    /// work — the measurement Austin confirmed on his machine (13-14 mm), not the STEP's own
    /// body face, which is 1.3 mm behind the datum that measurement is taken from.
    #[test]
    fn the_chuck_sits_on_the_blanks_chuck_end_and_reaches_proud_of_its_face() {
        let m = machine();
        let chuck = ChuckFrame::of(&job("rect", [27.499, 20.498, 9.525]), &m).expect("a chuck");
        assert_eq!(chuck.face_x, -13.7495);
        let (lo, hi) = chuck.bounds();
        assert_eq!(hi[0], -13.7495 + 13.4, "the jaws' front stands 13.4 mm proud of the face");
        assert_eq!(lo[0], -13.7495 - 33.2, "and the body runs back from it");
        // Ø63 of body, but the jaws step out to 35.75: the widest thing on the chuck is a jaw, and
        // it stands as far out as that jaw has slid — the Y pair grips at 10.249, a thousandth
        // inside the measured 10.25, so its step is a thousandth inside the measured 35.75.
        let reach = 35.75 + (10.249 - 10.25);
        assert!((hi[1] - (chuck.centre[0] + reach)).abs() < 1e-9, "{:?}", hi);
        assert!((lo[1] - (chuck.centre[0] - reach)).abs() < 1e-9, "{:?}", lo);
        assert!((lo[2] - (chuck.centre[1] - reach)).abs() < 1e-9, "the outermost step is the widest thing on the chuck: {:?}", lo);
    }

    /// A jaw is one rigid block: the whole staircase slides with the grip face, so the gap between
    /// the grip face and each step is the section the STEP measured at every opening. This is what
    /// keeps a jaw that has closed on a thin plate from growing a body the real jaw does not have.
    #[test]
    fn a_jaw_slides_whole_and_keeps_its_measured_section() {
        let m = machine();
        let chuck = ChuckFrame::of(&job("rect", [27.499, 20.498, 9.525]), &m).expect("a chuck");
        let (_, grip) = chuck.jaws[1];
        assert_eq!(grip, 4.975);
        // The measured section at the closed position: 19.55 - 10.25, 27.25 - 10.25, 35.75 - 10.25.
        let heights: Vec<f64> = chuck.steps.iter().map(|s| s.0 - chuck.closed).collect();
        assert_eq!(heights, vec![19.55 - 10.25, 27.25 - 10.25, 35.75 - 10.25]);
        // Slid onto the plate, the same steps are that much nearer the axis than they were.
        let drawn: Vec<f64> = heights.iter().map(|h| grip + h).collect();
        assert_eq!(drawn, vec![grip + 9.3, grip + 17.0, grip + 25.5]);
    }

    /// Nothing to draw, and the drawing says so rather than inventing a chuck: a flat job has no
    /// 4th axis, and a profile written before the chuck was measured has no block.
    #[test]
    fn a_flat_job_and_a_profile_without_a_chuck_draw_none() {
        let m = machine();
        let flat = serde_json::json!({"stock": {"size": [100.0, 100.0, 10.0]}});
        assert!(ChuckFrame::of(&flat, &m).is_none(), "no axis, no chuck");
        let mut bare = m.clone();
        bare["rotary"].as_object_mut().expect("the rotary block").remove("chuck");
        assert!(ChuckFrame::of(&job("rect", [27.499, 20.498, 9.525]), &bare).is_none(), "an unmeasured profile draws nothing");
    }

    // ---------------------------------------------------------------- the turn

    /// A positive `A` turns the part about +X: a point on +Y comes up toward +Z, and nothing moves
    /// along the axis itself.
    #[test]
    fn a_quarter_turn_is_a_right_hand_rotation_about_plus_x() {
        let s = Spin { deg: 90.0, at: [0.0, 0.0] };
        let (x, y, z) = s.point(5.0, 10.0, 0.0);
        assert_eq!(x, 5.0, "the axis runs along X: a turn slides nothing along it");
        assert!(y.abs() < 1e-9, "{y}");
        assert!((z - 10.0).abs() < 1e-9, "{z}");
        // The line the turn is about is its own fixed set of points.
        let s = Spin { deg: 137.0, at: [2.0, -5.0] };
        let (_, y, z) = s.point(3.0, 2.0, -5.0);
        assert!((y - 2.0).abs() < 1e-9 && (z + 5.0).abs() < 1e-9, "the axis moved: {y}, {z}");
    }

    /// **The trap this card is about.** The painter has no depth buffer: its sort key *is* the
    /// occlusion, and it is computed from the point the camera is handed. A turn applied after the
    /// sort would key the A0 silhouette of every face and then draw it turned — on A180 the near
    /// wall would be painted under the far one and the part would read inside out. So the turn has
    /// to live in the projection's own two functions, and this test is the one-line proof that it
    /// does: a point drawn where its turned twin lands must also *sort* where its turned twin
    /// sorts.
    #[test]
    fn the_turn_is_applied_before_the_painters_sort_key() {
        // A yaw of a quarter turn puts the camera's depth axis exactly on Y, so the two sides of
        // the blank are the near and the far face — the pair a half-turn swaps, which is the
        // mistake this pins. (At yaw 0 the depth axis is X and a turn about X swaps nothing, which
        // is why the camera has to be aimed first: the old form of this test asserted a Y depth
        // the projection never had and passed on two equal keys.)
        let pitch = 30.0_f32.to_radians();
        let yaw = std::f32::consts::FRAC_PI_2;
        let flat = View3 { origin: Pos2::ZERO, scale: 1.0, yaw: yaw.sin_cos(), pitch: pitch.sin_cos(), spin: Spin::NONE };
        // Both points at z = 0, so the half-turn's sign flip in Z cannot mask a lost swap.
        let near = flat.nearness(0.0, -20.0, 0.0);
        let far = flat.nearness(0.0, 20.0, 0.0);
        assert!(near > far, "at A0 the -Y side is the near one: {near} vs {far}");
        let turned = View3 { spin: Spin { deg: 180.0, at: [0.0, 0.0] }, ..flat };
        // Turned by half a revolution the two points have swapped sides…
        assert!((turned.at(0.0, -20.0, 0.0) - flat.at(0.0, 20.0, 0.0)).length() < 1e-3, "the near point lands on the far one's pixels");
        // …and their keys swapped with them, which is the whole requirement.
        assert!((turned.nearness(0.0, -20.0, 0.0) - far).abs() < 1e-4, "the turned near point still sorted as the near one");
        assert!((turned.nearness(0.0, 20.0, 0.0) - near).abs() < 1e-4);
    }

    /// A turn of nothing — every flat job, and a rotary job at A0 — is the identity, and an angle
    /// that is not a number leaves the frame alone rather than poisoning every pixel with NaN.
    #[test]
    fn no_turn_leaves_every_point_where_it_was() {
        for spin in [Spin::NONE, Spin { deg: 0.0, at: [3.0, 4.0] }, Spin { deg: f64::NAN, at: [0.0, 0.0] }] {
            let (x, y, z) = spin.point(1.0, 2.0, 3.0);
            assert_eq!([x, y, z], [1.0, 2.0, 3.0], "{spin:?}");
            assert!(spin.is_none(), "{spin:?}");
        }
    }
}
