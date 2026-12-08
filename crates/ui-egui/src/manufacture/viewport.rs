//! `manufacture` — viewport.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// The 4th axis's turn, as the drawing applies it: an angle about a line parallel to the CAM
/// frame's X, through the point `at` in the frame's Y and Z.
///
/// It is applied to a point **before** it is projected, in `View3::raw` and `View3::nearness` —
/// which is the whole point of it living here rather than at each call site. The painter sorts
/// with `nearness`, so a stock turned *after* the sort would paint its far wall over its near one
/// on every index; turning the point inside the projection's own two functions makes the sort and
/// the drawing agree by construction, and makes every overlay that goes through `at` turn with
/// the part for free.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Spin {
    /// The angle in force, degrees: the index the program is at.
    pub(super) deg: f64,
    /// The axis line in the stock frame, mm: its Y and Z. (X is free — a line along it.)
    pub(super) at: [f64; 2],
}

impl Spin {
    /// Nothing turned: every flat job, and a rotary job at A0.
    pub(super) const NONE: Spin = Spin { deg: 0.0, at: [0.0, 0.0] };

    /// Whether this spin leaves every point where it is. A non-finite angle is treated as none:
    /// a NaN in a projection poisons every pixel of the frame, and a picture is worth more than
    /// the angle it was asked for.
    pub(super) fn is_none(&self) -> bool {
        !self.deg.is_finite() || self.deg == 0.0 || self.at.iter().any(|v| !v.is_finite())
    }

    /// A point turned about the axis. A positive `A` turns the part about +X, so a point on +Y
    /// goes toward +Z — the right-hand rule the machine's own `A` follows.
    pub(super) fn point(&self, x: f64, y: f64, z: f64) -> (f64, f64, f64) {
        if self.is_none() {
            return (x, y, z);
        }
        let (s, c) = self.deg.to_radians().sin_cos();
        let (dy, dz) = (y - self.at[0], z - self.at[1]);
        (x, self.at[0] + dy * c - dz * s, self.at[1] + dy * s + dz * c)
    }

    /// A direction turned about the axis — the same rotation without the translation, which is
    /// what a face's normal needs: a turn moves a surface's normal, not its position.
    pub(super) fn dir(&self, n: [f64; 3]) -> [f64; 3] {
        if self.is_none() {
            return n;
        }
        let (s, c) = self.deg.to_radians().sin_cos();
        [n[0], n[1] * c - n[2] * s, n[1] * s + n[2] * c]
    }

    /// A direction turned *back* about the axis: [`Spin::dir`] the other way. The camera looks
    /// from a fixed direction in the machine's frame while the geometry is turned, so the light
    /// the shader applies to the turned geometry has to be brought back into the geometry's own
    /// frame — otherwise the part's surfaces light as if the part had not turned.
    pub(super) fn dir_inv(&self, n: [f32; 3]) -> [f32; 3] {
        if self.is_none() {
            return n;
        }
        let (s, c) = (-self.deg).to_radians().sin_cos();
        [n[0], n[1] * c as f32 - n[2] * s as f32, n[1] * s as f32 + n[2] * c as f32]
    }
}

/// An orthographic camera onto the CAM frame: turned by yaw and pitch, fitted to the stock.
#[derive(Clone, Copy)]
pub(super) struct View3 {
    pub(super) origin: Pos2,
    pub(super) scale: f32,
    pub(super) yaw: (f32, f32),
    pub(super) pitch: (f32, f32),
    /// The 4th axis's turn this camera draws the work with. `Spin::NONE` on every flat job.
    pub(super) spin: Spin,
}

impl View3 {
    pub(super) fn raw(&self, x: f64, y: f64, z: f64) -> Pos2 {
        let (x, y, z) = self.spin.point(x, y, z);
        self.raw_spun(x, y, z)
    }

    /// [`View3::raw`] for a point the caller has already turned.
    fn raw_spun(&self, x: f64, y: f64, z: f64) -> Pos2 {
        let (px, py, pz) = (x as f32, y as f32, z as f32);
        let x1 = px * self.yaw.0 - py * self.yaw.1;
        let y1 = px * self.yaw.1 + py * self.yaw.0;

        // `-y1`, not `+y1`: the machine's +Y runs away from the operator — Makera say so plainly in
        // the probing commands, where `M463 X-15 Y-15` is described as a bottom left corner whose
        // probe travel is "left and toward the front of the machine", i.e. Y− is the front. With
        // `+y1` the orbit puts the eye on the +Y side, which is *behind* the machine: everything
        // is drawn as the operator would see it in a mirror, and the bed's left came out right.
        pos2(x1, -y1 * self.pitch.0 - pz * self.pitch.1)
    }

    /// Where a point of the CAM frame lands on the screen.
    pub(super) fn at(&self, x: f64, y: f64, z: f64) -> Pos2 {
        self.origin + self.raw(x, y, z).to_vec2() * self.scale
    }

    /// Where a screen point meets the horizontal plane at height `z`: the inverse of [`View3::at`].
    ///
    /// `raw` puts a point at `x1 = x·sinY − y·cosY` on abscissa and `−y1·sinP − z·cosP` with
    /// `y1 = x·cosY + y·sinY` down the canvas, so undoing it is one rotation and one division: the
    /// height is given, so the vertical term fixes `y1`. None in the exact top view, where the
    /// projection has no vertical answer to give (`pitch` is clamped above that, at `PITCH_MIN`).
    pub(super) fn unproject(&self, at: Pos2, z: f64) -> Option<(f64, f64)> {
        let (sy, cy) = (f64::from(self.yaw.0), f64::from(self.yaw.1));
        let (sp, cp) = (f64::from(self.pitch.0), f64::from(self.pitch.1));
        if sp.abs() < 1e-6 || !self.scale.is_finite() || self.scale <= 0.0 {
            return None;
        }
        let d = at - self.origin;
        let x1 = f64::from(d.x) / f64::from(self.scale);
        let v = f64::from(d.y) / f64::from(self.scale);
        let y1 = -(v + z * cp) / sp;
        Some((x1 * sy + y1 * cy, -x1 * cy + y1 * sy))
    }

    /// How far into the screen a point is: bigger is nearer the camera, and drawn later.
    ///
    /// It is the depth along the camera's own forward axis, so it must be derived from the same
    /// projection `raw` uses rather than guessed. `raw` puts a point at screen
    /// `y = -y1*sin(p) - z*cos(p)` with y growing *down*, so the camera sits on the `-y1` side —
    /// the operator's side, since +Y runs into the machine — looking back and down: on the stock
    /// top (z = 0) a point with `y1 = +31.75` lands at screen -15.87 (the top, the far side) and
    /// `y1 = -31.75` at +15.87 (the bottom, the near side). Nearer must therefore score *higher*
    /// for smaller `y1`, i.e. `-y1*cos(p)`; the Z term stays as it is, because looking down means a
    /// higher point (z = 0 above a floor at z = -6) is nearer, `+z*sin(p)`.
    ///
    /// Both halves have been wrong at different times. The Z term was once added where it
    /// should be subtracted, which painted every floor over the wall standing in front of it and
    /// made the part a stack of glass rings; that repair left the `y1` half inverted, so the far
    /// side won every overlap and the pocket read inside out — the near wall was overpainted by
    /// the floor and by the far wall behind it. Both terms are now checked against `raw`.
    pub(super) fn nearness(&self, x: f64, y: f64, z: f64) -> f32 {
        let (x, y, z) = self.spin.point(x, y, z);
        self.nearness_spun(x, y, z)
    }

    /// [`View3::nearness`] for a point the caller has already turned: the depth key of a face
    /// whose geometry the painter has already rotated (or of a box's corner, see `GpuCam`).
    fn nearness_spun(&self, x: f64, y: f64, z: f64) -> f32 {
        let (px, py, pz) = (x as f32, y as f32, z as f32);
        let y1 = px * self.yaw.1 + py * self.yaw.0;
        pz * self.pitch.0 - y1 * self.pitch.1
    }

    /// The view framed on the box `hub` in `area`, turning about that same box's centre.
    ///
    /// Both halves matter. The orbit has to turn about the **blank**, not the machine: with the
    /// table layer on, centring on the table makes the part sweep along an arc, so it spins *and*
    /// slides toward you on every drag. And the scale has to be independent of where the view is
    /// turned — see the bounding-sphere note below. Between them, orbiting now only turns.
    pub(super) fn fit_bounds_about(hub: ([f64; 3], [f64; 3]), area: Rect, orbit: Orbit) -> Self {
        let mut view = View3 { origin: Pos2::ZERO, scale: 1.0, yaw: orbit.yaw.sin_cos(), pitch: orbit.pitch.sin_cos(), spin: Spin::NONE };
        let margin = 40.0;
        // The fit's *scale* must not depend on where the view is turned. Driving it off the
        // projected extents of the box (as this did) rescales the picture on every drag: flatten
        // the view and the 135 mm envelope behind the plate projects taller, the scale shrinks,
        // and the part grows or shrinks while it turns — "it rotates and gets closer at the same
        // time". The bounds are a box, so size it by its bounding sphere, which is the same at
        // every yaw and pitch: orbiting then only turns.
        let diag = {
            let (a, b) = (hub.1, hub.0);
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        };
        let box_px = (area.width() - margin * 2.0).min(area.height() - margin * 2.0).max(1.0);
        let fit = (box_px / diag.max(1.0) as f32).max(0.05);
        view.scale = (fit * orbit.zoom).max(0.02);
        let mut hub_min = pos2(f32::MAX, f32::MAX);
        let mut hub_max = pos2(f32::MIN, f32::MIN);
        for x in [hub.0[0], hub.1[0]] {
            for y in [hub.0[1], hub.1[1]] {
                for z in [hub.0[2], hub.1[2]] {
                    let p = view.raw(x, y, z);
                    hub_min = hub_min.min(p);
                    hub_max = hub_max.max(p);
                }
            }
        }
        let centre = pos2((hub_min.x + hub_max.x) * 0.5, (hub_min.y + hub_max.y) * 0.5);
        view.origin = area.center() - centre.to_vec2() * view.scale + orbit.pan;
        view
    }

    pub(super) fn fit_bounds(lo: [f64; 3], hi: [f64; 3], area: Rect, orbit: Orbit) -> Self {
        Self::fit_bounds_about((lo, hi), area, orbit)
    }

    /// The direction toward the eye: the axis [`View3::nearness`] measures along, in the CAM
    /// frame's own axes — `nearness` is `z·sinP − (x·cosY + y·sinY)·cosP`, so its gradient is
    /// `(−cosY·cosP, −sinY·cosP, sinP)`. A face whose normal points along it is one the camera
    /// can see.
    ///
    /// It has to be the same axis `raw` projects along, and this is the whole point of the
    /// function: the painter culls a box's side faces with it. Written once as
    /// `(sinY·cosP, −cosY·cosP, sinP)` it was a quarter turn out in yaw — at yaw 0 that says the
    /// eye is on −Y, where `raw` puts it on −X — so the nose's cartridge boss kept the two faces
    /// the camera sees edge-on (zero width on the page, dropped by the tessellator) and culled the
    /// one facing it: a 41.6 mm box that drew as nothing but its top face, a roof floating
    /// 22.64 mm above the collar with a hole where its sides should be.
    pub(super) fn back(&self) -> [f32; 3] {
        let (sy, cy) = self.yaw;
        let (sp, cp) = self.pitch;
        [-cy * cp, -sy * cp, sp]
    }
}

/// The GPU path's camera: the painter's own projection, carried into clip space.
///
/// Every overlay this file paints is placed by `View3::at`, and the geometry the GPU draws has to
/// land on exactly that pixel: one camera, two renderers. `View3` already is a camera — its
/// `nearness` is the distance along the eye direction `N = (sin φ·cos θ, cos φ·cos θ, sin θ)` —
/// so this matrix is its screen mapping with `nearness` turned into depth: near 0, far 1, the
/// convention `Camera::view_proj` uses and the renderer adapts to a reversed float buffer itself
/// (`gpu_view_proj`).
#[derive(Clone, Copy)]
pub(super) struct GpuCam {
    pub(super) view: View3,
    pub(super) rect: Rect,
    /// `nearness` at the near plane, and how many millimetres of it the depth range spans.
    pub(super) near: f32,
    pub(super) range: f32,
    /// The stock's own size, kept so a camera can be re-made for a different turn without the
    /// caller having to hand it back: the depth planes are the box's corners, and the corners of
    /// a turned box are not the corners it was fitted on.
    pub(super) size: [f64; 3],
}

impl GpuCam {
    /// The camera onto a stock of `size` in `rect`, framed exactly as the painter frames it.
    /// Only the view tests build one directly; the workspace frames the stock together with the
    /// machine under it and calls [`GpuCam::fitted`].
    #[cfg(test)]
    pub(super) fn fit(size: [f64; 3], rect: Rect, orbit: Orbit) -> GpuCam {
        let (w, h, d) = (size[0].max(1e-3), size[1].max(1e-3), size[2].max(1e-3));
        Self::fitted(View3::fit_bounds([-w / 2.0, -h / 2.0, -d], [w / 2.0, h / 2.0, 0.0], rect, orbit), size, rect)
    }

    /// The same camera turned by the 4th axis: the same framing, a different composition. Its
    /// depth planes are made again, because they are the turned box's own corners.
    pub(super) fn turned(self, spin: Spin) -> GpuCam {
        Self::fitted(View3 { spin, ..self.view }, self.size, self.rect)
    }

    pub(super) fn fitted(view: View3, size: [f64; 3], rect: Rect) -> GpuCam {
        // The depth planes come from the stock's own box with a margin: the occlusion prepass
        // asks for depths just outside the geometry, and the block must never be clipped by its
        // own camera. `near` is the nearest corner's nearness, so depth runs toward the eye.
        let (w, h, d) = (size[0] / 2.0, size[1] / 2.0, size[2].max(1e-3));
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for x in [-w, w] {
            for y in [-h, h] {
                for z in [-d, 0.0] {
                    // The corner turned by the axis, then measured: the box the depth range has to
                    // hold is the one that is drawn, and on a turned part that is another box.
                    let (x, y, z) = view.spin.point(x, y, z);
                    let n = view.nearness_spun(x, y, z);
                    lo = lo.min(n);
                    hi = hi.max(n);
                }
            }
        }
        let margin = (hi - lo).max(1.0) * 0.25;
        GpuCam { view, rect, near: hi + margin, range: (hi - lo).max(1e-3) + 2.0 * margin, size }
    }

    /// Where a CAM-frame point lands: exactly where `View3` puts it.
    pub(super) fn at(&self, x: f64, y: f64, z: f64) -> Pos2 {
        self.view.at(x, y, z)
    }

    /// Column-major clip-space matrix: `View3`'s screen mapping plus depth from `nearness`.
    ///
    /// The 4th axis's turn is composed in here, on the left, so the geometry the renderer is
    /// handed stays in the stock frame and the camera draws it turned — the same turn the
    /// painter applies in `View3::raw`, which is what keeps the two renderers on the same pixels.
    #[allow(clippy::cast_possible_truncation)]
    pub(super) fn view_proj(&self) -> [[f32; 4]; 4] {
        let r = self.rect;
        let s = f64::from(self.view.scale);
        let (sy, cy) = (f64::from(self.view.yaw.0), f64::from(self.view.yaw.1));
        let (sp, cp) = (f64::from(self.view.pitch.0), f64::from(self.view.pitch.1));
        let (w, h) = (f64::from(r.width()).max(1.0), f64::from(r.height()).max(1.0));
        let (ox, oy) = (f64::from(self.view.origin.x), f64::from(self.view.origin.y));
        let (near, range) = (f64::from(self.near), f64::from(self.range));
        // x_ndc = 2·(screen_x − left)/w − 1, with screen_x = origin.x + scale·(x·sinφ − y·cosφ).
        // y_ndc = 1 − 2·(screen_y − top)/h, with screen_y = origin.y + scale·(y1·sinθ − z·cosθ)
        // and y1 = x·cosφ + y·sinφ: the same two lines `View3::at` evaluates, and screen y grows
        // down as egui lays a rect out.
        // z_ndc = (near − nearness)/range: 0 at the near plane, 1 at the far one.
        // `Mat4` is row-major ([input component][output component]) and `to_f32` hands the
        // renderer the column-major array the shader multiplies by.
        let proj = [
            [2.0 * s * sy / w, 2.0 * s * cy * sp / h, cy * cp / range, 0.0],
            [-2.0 * s * cy / w, 2.0 * s * sy * sp / h, sy * cp / range, 0.0],
            [0.0, 2.0 * s * cp / h, -sp / range, 0.0],
            [2.0 * (ox - f64::from(r.left())) / w - 1.0, 1.0 - 2.0 * (oy - f64::from(r.top())) / h, near / range, 1.0],
        ];
        let spin = self.view.spin;
        let whole = if spin.is_none() { proj } else { compose(proj, turn(spin)) };
        Mat4(whole).to_f32()
    }

    /// The direction toward the eye: `nearness`' own axis, which is what the shader lights by.
    ///
    /// Brought back into the geometry's own frame when the part is turned: the shader multiplies
    /// a turned normal by it, so the light has to be stated in the turned frame.
    pub(super) fn back(&self) -> [f32; 3] {
        let (sy, cy) = self.view.yaw; // (sin φ, cos φ)
        let (sp, cp) = self.view.pitch; // (sin θ, cos θ)
        self.view.spin.dir_inv([-cy * cp, -sy * cp, sp])
    }

    /// The eye, far along [`GpuCam::back`]. The projection is orthographic, so the shader reads
    /// only the direction — its own `eye.w` is 0 for that.
    pub(super) fn eye(&self) -> [f32; 3] {
        let b = self.back();
        [b[0] * 1.0e3, b[1] * 1.0e3, b[2] * 1.0e3]
    }
}

/// `a · b` for two 4×4 matrices in the row-major `[input][output]` convention `Mat4` uses:
/// out(input j, output o) = Σₖ a(k→o) · b(j→k). Written out here because it is used once — to
/// compose the 4th axis's turn into the camera — and a matrix library for one product is more
/// surface than the product is worth.
fn compose(a: [[f64; 4]; 4], b: [[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0_f64; 4]; 4];
    for (j, row) in out.iter_mut().enumerate() {
        for (o, cell) in row.iter_mut().enumerate() {
            *cell = (0..4).map(|k| a[k][o] * b[j][k]).sum();
        }
    }
    out
}

/// The 4th axis's turn as a 4×4, in the same `[input][output]` convention: a rotation of `spin`
/// about X through the axis, plus the translation that keeps that line fixed.
fn turn(spin: Spin) -> [[f64; 4]; 4] {
    let (s, c) = spin.deg.to_radians().sin_cos();
    let (y0, z0) = (spin.at[0], spin.at[1]);
    [[1.0, 0.0, 0.0, 0.0], [0.0, c, s, 0.0], [0.0, -s, c, 0.0], [0.0, y0 - c * y0 + s * z0, z0 - s * y0 - c * z0, 1.0]]
}

/// Where a point of the CAM frame lands on the screen, whichever path draws the stock. Overlays
/// and geometry both go through this, so the two can never disagree about where the part is.
#[derive(Clone, Copy)]
pub(super) enum CamView {
    Painter(View3),
    Gpu(GpuCam),
}

impl CamView {
    /// The same camera with the 4th axis turned: what the stock and its toolpaths are drawn
    /// with, while the machine under them — and the cutter standing in it — stays as it is.
    pub(super) fn turned(self, spin: Spin) -> CamView {
        match self {
            CamView::Painter(v) => CamView::Painter(View3 { spin, ..v }),
            CamView::Gpu(g) => CamView::Gpu(g.turned(spin)),
        }
    }

    /// The 4th axis's turn this view draws with, if any.
    pub(super) fn spin(&self) -> Spin {
        match self {
            CamView::Painter(v) => v.spin,
            CamView::Gpu(g) => g.view.spin,
        }
    }
    pub(super) fn at(&self, x: f64, y: f64, z: f64) -> Pos2 {
        match self {
            CamView::Painter(v) => v.at(x, y, z),
            CamView::Gpu(g) => g.at(x, y, z),
        }
    }

    /// The stock-frame point a page position is on, at height `z`: the inverse of [`CamView::at`],
    /// for a pick. The GPU camera wraps the same orthographic fit, so both answer.
    pub(super) fn unproject(&self, at: Pos2, z: f64) -> Option<(f64, f64)> {
        match self {
            CamView::Painter(v) => v.unproject(at, z),
            CamView::Gpu(g) => g.view.unproject(at, z),
        }
    }

    /// The painter's sort key: how near a point is. Only the painter sorts by hand — the GPU
    /// path's depth buffer orders its own geometry — so this is 0 for it and unread there.
    pub(super) fn nearness(&self, x: f64, y: f64, z: f64) -> f32 {
        match self {
            CamView::Painter(v) => v.nearness(x, y, z),
            CamView::Gpu(_) => 0.0,
        }
    }

    /// The direction the camera looks from: what a face has to point along to be seen.
    pub(super) fn back(&self) -> [f32; 3] {
        match self {
            CamView::Painter(v) => v.back(),
            CamView::Gpu(g) => g.back(),
        }
    }
}

/// How a cutter's tip is ground: what the bottom of the tool looks like, and with it where the
/// cut actually is — a ball's deepest point, a drill's point, or a flat's face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum TipShape {
    Flat,
    Ball,
    Drill,
    /// A V-bit: `engraving` or `chamfer`.
    Cone,
    /// A thread mill: a plain cylinder, no point at all.
    Cylinder,
}

impl TipShape {
    pub(super) fn of(kind: &str) -> Self {
        match kind.trim().to_ascii_lowercase().replace([' ', '-'], "_").as_str() {
            "ball" => TipShape::Ball,
            "drill" => TipShape::Drill,
            "engraving" | "chamfer" => TipShape::Cone,
            "thread_mill" => TipShape::Cylinder,
            _ => TipShape::Flat,
        }
    }
}

/// A length as the label states it: `3.175`, `17`, `38` — trailing zeros off, and `?` when the
/// job does not state one.
pub(super) fn mm(v: Option<f64>) -> String {
    let Some(v) = v else { return "?".to_string() };
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".to_string() } else { s.to_string() }
}

/// The cutter the job runs with, as the setup and the tool library describe it.
///
/// Every length is a number the job itself carries, copied out of the library when the job was
/// created (see `CamTool`). `None` is a field neither the setup nor the library states, and the
/// drawing says so: this shape used to invent all of them — a 3.175 mm cutter was drawn with a
/// 17 mm flute and a stock-dependent shank whether its bit had either — which made a plausible
/// cutter standing in the spindle rather than the job's.
pub(super) struct ToolShape {
    /// The ATC pocket, the number `M6 T<n>` changed to.
    pub(super) number: i64,
    pub(super) name: String,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill`, as the setup states it.
    pub(super) kind: String,
    pub(super) tip: TipShape,
    /// Cutting radius, mm.
    pub(super) radius: Option<f64>,
    /// Usable flute length, mm.
    pub(super) flute: Option<f64>,
    /// Overall length, tip to the end of the shank, mm.
    pub(super) oal: Option<f64>,
    /// The shank's radius, mm — what the collet grips.
    pub(super) shank: Option<f64>,
    pub(super) flutes: usize,
    /// Full included tip angle, degrees, when the library publishes one.
    pub(super) angle: Option<f64>,
    /// The flat left at a V-bit's point, mm.
    pub(super) tip_dia: Option<f64>,
    /// How far a flat cut's bottom edge is broken, mm.
    pub(super) corner_r: Option<f64>,
}

impl ToolShape {
    /// One tool of the job's `tools`, as `cam.job` describes it.
    pub(super) fn of(v: &Value) -> Self {
        let num = |key: &str| v.get(key).and_then(Value::as_f64).filter(|n| n.is_finite() && *n > 0.0);
        // The setup's own kind, not `cam-core`'s planning type: a V-bit is *planned* as a flat
        // cutter (conservatively) but it is drawn as the cone it is.
        let kind = v.get("shape").and_then(Value::as_str).or_else(|| v.get("type_name").and_then(Value::as_str)).unwrap_or("flat").to_string();
        Self {
            number: v.get("number").and_then(Value::as_i64).unwrap_or(1),
            name: v.get("name").and_then(Value::as_str).unwrap_or_default().to_string(),
            tip: TipShape::of(&kind),
            kind,
            radius: num("diameter").map(|d| d * 0.5),
            flute: num("flute_length"),
            oal: num("overall_length"),
            shank: num("shank").map(|d| d * 0.5),
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            flutes: (v.get("flutes").and_then(Value::as_u64).unwrap_or(1) as usize).max(1),
            angle: num("tip_angle"),
            tip_dia: num("tip_diameter"),
            corner_r: num("corner_radius"),
        }
    }

    /// The angle the tip is drawn at: a drill with none is the ISO 118° point; a V-bit with none
    /// has no cone at all, because its angle *is* its shape.
    pub(super) fn drawn_angle(&self) -> Option<f64> {
        match (self.angle, self.tip) {
            (Some(a), _) => Some(a),
            (None, TipShape::Drill) => Some(118.0),
            _ => None,
        }
    }

    /// The two lines the tool is labelled with: what it is, then the numbers the drawing is to
    /// scale with — so a frame carries the library's figures beside the geometry they made.
    pub(super) fn label(&self) -> (String, String) {
        let own = format!("T{}", self.number);
        let head = if self.name.trim().is_empty() || self.name.trim() == own { own } else { format!("T{} · {}", self.number, self.name.trim()) };
        let dia = self.radius.map_or_else(|| "?".to_string(), |r| mm(Some(r * 2.0)));
        let mut detail = format!("Ø{dia} {} · {} fl · fl {} · OAL {}", self.kind, self.flutes, mm(self.flute), mm(self.oal));
        if let Some(a) = self.drawn_angle() {
            detail.push_str(&format!(" · {a:.0}°"));
            if self.angle.is_none() && self.tip == TipShape::Drill {
                detail.push_str(" ISO");
            }
        }
        (head, detail)
    }

    /// What the layer says about a tool nothing is drawn for: which tool, and which field is
    /// missing. Never a size.
    pub(super) fn missing(&self) -> String {
        let mut fields: Vec<&str> = Vec::new();
        if self.radius.is_none() {
            fields.push("diameter");
        }
        if self.flute.is_none() {
            fields.push("flute length");
        }
        if self.oal.is_none() {
            fields.push("overall length");
        }
        format!("T{} · no {} in the library — nothing drawn to scale", self.number, fields.join(", "))
    }
}

/// The machine's measured spindle nose, as the job's profile carries it:
/// `spindle.holder.sections`, bottom to top, in millimetres above the tool's **exit** (the
/// height the tool's overall length puts it at).
///
/// It is the same list `cam.verify` sweeps (see `crate::machine::Holder`), read from the same
/// profile. That is the point of it being here: the shape an operator sees and the clearance line
/// beside it are then one machine. The renderer knows nothing about this machine in particular —
/// only how to draw a list of bodies — so a profile with a different nose draws that one.
pub(super) struct Nose {
    pub(super) sections: Vec<NoseSection>,
}

/// One body of the nose between two heights above the tool's exit: a disc about the tool axis or
/// a rectangle.
pub(super) struct NoseSection {
    /// How far above the tool's exit the body starts and ends, mm.
    pub(super) from: f64,
    pub(super) to: f64,
    /// What the picture draws: the profile's `drawn` body when it carries one (the STEP body's
    /// own block), else the shape `cam.verify` sweeps.
    pub(super) shape: NoseShape,
    /// The conservative envelope the clearance check sweeps, when it is not what is drawn. It is
    /// drawn under the view options' sweep layer — a diagnostic, never part of the default frame.
    pub(super) envelope: Option<NoseShape>,
}

/// The cross-section of one body of the nose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum NoseShape {
    /// A body of revolution about the tool axis: the collet collar, and its chamfer.
    Disc { radius: f64 },
    /// A rectangle `2·half[0] × 2·half[1]`, centred `centre` mm from the tool axis: the
    /// cartridge boss, and the head block. Both are kitted bodies, not round ones.
    Rect { half: [f64; 2], centre: [f64; 2] },
}

impl NoseShape {
    /// The four corners of a rectangle section round the tool at `at` (`[x, y]` in the machine's
    /// own frame), in order round the box; `None` for a disc, which is drawn as rings. This is
    /// where the section sits in the picture, and every millimetre of it is the profile's: the
    /// painter only projects these points, and a test can measure them.
    pub(super) fn corners(&self, at: [f64; 2]) -> Option<[[f64; 2]; 4]> {
        let &NoseShape::Rect { half, centre } = self else {
            return None;
        };
        let (x, y, hx, hy) = (at[0] + centre[0], at[1] + centre[1], half[0], half[1]);
        Some([[x - hx, y - hy], [x + hx, y - hy], [x + hx, y + hy], [x - hx, y + hy]])
    }

    /// How far this section reaches from the tool axis, mm, in X and Y: `radius` for a disc, the
    /// half-sizes of a rectangle. What the picture's width across is, and what the clearance line
    /// beside it names (`Ø16.6`, `41.6 × 41.8`).
    pub(super) fn reach(&self) -> [f64; 2] {
        match *self {
            NoseShape::Disc { radius } => [radius, radius],
            NoseShape::Rect { half, .. } => half,
        }
    }

    /// The four sides of a box, as the corner each runs from, the corner it runs to, and the side's
    /// own outward normal. Empty for a disc, which is drawn as rings rather than faces.
    ///
    /// Round the corners in order, so side `k` is the edge from corner `k` to corner `k + 1`:
    /// `0` faces −Y, `1` +X, `2` +Y, `3` −X. The painter keeps the sides whose normal points
    /// toward the eye (see [`View3::back`]) and paints them in this order; a test can do the same
    /// and measure what the page will show.
    pub(super) fn sides(&self) -> &'static [(usize, usize, [f32; 3])] {
        match self {
            NoseShape::Disc { .. } => &[],
            NoseShape::Rect { .. } => &[(0, 1, [0.0, -1.0, 0.0]), (1, 2, [1.0, 0.0, 0.0]), (2, 3, [0.0, 1.0, 0.0]), (3, 0, [-1.0, 0.0, 0.0])],
        }
    }
}

impl Nose {
    /// The profile's `spindle.holder`, when it has one that can be placed in the picture: at
    /// least one section, each with a finite span and a positive size, the first of them at the
    /// tool's exit. `None` on a profile that never measured a nose — the case that keeps the
    /// drawn nut, and says so.
    pub(super) fn of(machine: &Value) -> Option<Nose> {
        let list = machine.get("spindle")?.get("holder")?.get("sections")?.as_array()?;
        let num = |v: &Value, k: &str| v.get(k).and_then(Value::as_f64).filter(|n| n.is_finite());
        let rect = |half: &Value, centre: Option<&Value>| -> Option<NoseShape> {
            let h = half.as_array()?;
            if h.len() != 2 {
                return None;
            }
            let (a, b) = (h.first()?.as_f64()?, h.get(1)?.as_f64()?);
            if !(a.is_finite() && b.is_finite() && a > 0.0 && b > 0.0) {
                return None;
            }
            let centre = centre.and_then(Value::as_array).and_then(|c| Some([c.first()?.as_f64()?, c.get(1)?.as_f64()?])).unwrap_or([0.0, 0.0]);
            Some(NoseShape::Rect { half: [a, b], centre })
        };
        let mut sections = Vec::with_capacity(list.len());
        for s in list {
            let (from, to) = (num(s, "from")?, num(s, "to")?);
            if to <= from || from < -1e-6 {
                return None;
            }
            let swept = match (num(s, "radius").filter(|r| *r > 0.0), s.get("half")) {
                (Some(radius), _) => NoseShape::Disc { radius },
                (None, Some(half)) => rect(half, s.get("centre"))?,
                _ => return None,
            };
            // A `drawn` body is the STEP body's own size inside the padded envelope the check
            // sweeps. The picture draws it; the envelope is drawn only when the view options ask
            // for the sweep. A `drawn` block the profile cannot read is a profile error, not a
            // licence to fall back: the drawing would then be of a different machine.
            let (shape, envelope) = match s.get("drawn") {
                Some(d) => (rect(d.get("half")?, d.get("centre"))?, Some(swept)),
                None => (swept, None),
            };
            sections.push(NoseSection { from, to, shape, envelope });
        }
        // The profile's own contract (`Holder::problem`): the list starts where the tool leaves
        // the spindle. A list that does not is one the picture cannot place, and drawing it
        // anywhere else would put a nose in the wrong place rather than none.
        if sections.is_empty() || sections[0].from.abs() > 1e-6 {
            return None;
        }
        Some(Nose { sections })
    }
}

/// The tool the job plans with, as the solid it actually is: the tip at the cut, the flutes to the
/// flute length the library publishes, the shank to the overall length, and the collet it is held
/// in. Every length is the job's own number — no proportion here is invented for the picture — so
/// a 17 mm flute bottoming out in a 25 mm cut looks like one, with the collet in the material.
///
/// The box its chip's ink covers comes back with it: an operation's callout is placed clear of
/// that box, so a tool's name is never painted over by the note of the cut it is making.
///
/// `nose` is the machine's own measured spindle nose, when the job's profile has one. Without it
/// the collet is drawn as the plain nut this renderer has always drawn — a recognised shape, but
/// not the machine, which the layer then says out loud.
///
/// `envelope` draws the padded boxes `cam.verify` sweeps instead of — well, as well as — the
/// measured bodies: the clearance check's own volume, which on the C1 is 106 × 166 mm around an
/// 84.84 × 130 mm head. It is a diagnostic and the window's sweep layer decides it; the picture
/// of the machine is the measured stack either way.
///
/// `faces` is how many strips the surfaces of revolution are cut into: 40 for the cutter standing
/// in the viewport, fewer for a thumbnail in a list, where the same geometry at 8 faces is one
/// twentieth of the shapes and still the same shape. The numbers are the tool's either way — this
/// is the one cutter renderer, and a list that drew its own silhouette could disagree with what
/// the machine swings.
pub(super) fn draw_tool(
    painter: &egui::Painter,
    view: &CamView,
    at: [f64; 3],
    tool: &ToolShape,
    labels: bool,
    t: &solidcraft_theme::Tokens,
    faces: usize,
    nose: Option<&Nose>,
    envelope: bool,
) -> Option<Rect> {
    let face = faces.clamp(4, 64);
    let (cx, cy) = (at[0], at[1]);
    let tip = at[2];
    let Some(radius) = tool.radius else {
        // Neither the setup nor the library states a diameter (the pack's lasers are
        // `diameter: null`). There is no size to draw at, and a default-sized ghost is a claim
        // about a tool nobody described — so nothing is drawn and the layer says why.
        if !labels {
            return None;
        }
        return Some(painter.text(
            view.at(cx, cy, tip) + vec2(12.0, -8.0),
            egui::Align2::LEFT_BOTTOM,
            tool.missing(),
            egui::FontId::monospace(t.font_small),
            t.text_dim,
        ));
    };
    let ring = |r: f64, z: f64| -> Vec<Pos2> {
        (0..face)
            .map(|i| {
                let a = (i as f32 / face as f32) * std::f32::consts::TAU;
                view.at(cx + f64::from(a.cos()) * r, cy + f64::from(a.sin()) * r, z)
            })
            .collect()
    };
    // A cylinder is shaded by the angle each strip turns from the light; on a cutter that band
    // is what reads as "round" instead of "flat".
    let lit = |i: usize| -> f32 {
        let a = (i as f32 / face as f32) * std::f32::consts::TAU;
        0.40 + 0.62 * (0.5 + 0.5 * a.cos())
    };
    let steel = |s: f32, warm: f32| -> Color32 {
        Color32::from_rgb(
            (146.0 * s + warm * 26.0).clamp(0.0, 255.0) as u8,
            (152.0 * s + warm * 18.0).clamp(0.0, 255.0) as u8,
            (164.0 * s + warm * 8.0).clamp(0.0, 255.0) as u8,
        )
    };
    // One strip of a surface of revolution, between two rings.
    let strip = |lo: &[Pos2], hi: &[Pos2], colour: &dyn Fn(usize) -> Color32| {
        for i in 0..face {
            let j = (i + 1) % face;
            painter.add(egui::Shape::convex_polygon(vec![lo[i], lo[j], hi[j], hi[i]], colour(i), egui::Stroke::NONE));
        }
    };
    let cut = Color32::from_rgb(214, 120, 74);
    let lip = egui::Stroke::new(1.0, Color32::from_rgb(255, 196, 160));

    let angle = tool.drawn_angle();
    let tan_half = angle.map(|a| (a.to_radians() * 0.5).tan()).filter(|v| *v > 1e-6);
    let tip_r = tool.tip_dia.map(|d| d * 0.5).unwrap_or(0.0).clamp(0.0, radius * 0.98);
    let flute_top = tool.flute.map(|f| tip + f);
    // Where the full-diameter cylinder starts: below it is the tip's grind (a hemisphere, a
    // point cone, a broken edge), above it the flutes run to the end of their length.
    let corner = tool.corner_r.unwrap_or(0.0).clamp(0.0, radius * 0.98);
    let body_from = match tool.tip {
        TipShape::Ball => tip + radius,
        TipShape::Drill => tip + tan_half.map_or(0.0, |s| radius / s),
        TipShape::Cone => match (tan_half, flute_top) {
            // A V-bit's cone takes its whole cutting length; a chamfer bit's reaches full
            // diameter part way up and is a cylinder above that.
            (Some(s), Some(top)) => (tip + (radius - tip_r) / s).min(top),
            _ => tip,
        },
        TipShape::Flat => tip + corner,
        TipShape::Cylinder => tip,
    };
    // ---- the flutes: a cylinder with helical grooves cut into it --------------------------
    if let Some(top) = flute_top.filter(|top| *top > body_from + 1e-6) {
        const BANDS: usize = 26;
        let band_h = (top - body_from) / BANDS as f64;
        let turn = 2.4_f32; // radians the flutes twist over their length
        for band in 0..BANDS {
            let z0 = body_from + band as f64 * band_h;
            let z1 = z0 + band_h;
            let lo = ring(radius, z0);
            let hi = ring(radius, z1);
            strip(&lo, &hi, &|i| {
                let a = (i as f32 / face as f32) * std::f32::consts::TAU;
                // The groove where the helix passes, a bright land between them.
                let twist = a * tool.flutes as f32 + turn * (band as f32 / BANDS as f32);
                let groove = twist.sin().abs().powf(12.0);
                steel(lit(i) * (1.0 - 0.62 * groove), 0.15)
            });
        }
        // The grind at the end of the flutes: a real cutter steps to its shank there, and that
        // line is also what makes the drawn flute length readable in a frame.
        painter.add(egui::Shape::line(ring(radius, top), egui::Stroke::new(1.0, Color32::from_rgb(74, 80, 94))));
    }

    // ---- the tip: what the cutter's deepest point is, and what the first millimetres look like
    match tool.tip {
        TipShape::Ball => {
            // The hemisphere *is* the tip: its deepest point is the cut, and the flutes start a
            // full radius above it.
            const N: usize = 12;
            let mut prev = ring(radius * 0.02, tip);
            painter.add(egui::Shape::convex_polygon(prev.clone(), cut, lip));
            for k in 1..=N {
                let a = (k as f64 / N as f64) * std::f64::consts::FRAC_PI_2;
                let cur = ring(radius * a.sin(), tip + radius * (1.0 - a.cos()));
                let shade = 0.72 + 0.28 * a.sin() as f32;
                strip(&prev, &cur, &|i| steel(lit(i) * shade, 0.12));
                prev = cur;
            }
        }
        TipShape::Drill | TipShape::Cone => {
            if let Some(s) = tan_half {
                // The point's tip is the cut, so a drill's flute body starts `r / tan(a/2)`
                // above it; a V-bit is truncated at its own flat instead of running to a point.
                let full = (radius - tip_r) / s;
                let cone_top = (tip + full).min(flute_top.unwrap_or(tip + full));
                let r_top = tip_r + (cone_top - tip) * s;
                const N: usize = 10;
                let mut prev = ring(tip_r.max(radius * 0.02), tip);
                painter.add(egui::Shape::convex_polygon(prev.clone(), cut, lip));
                for k in 1..=N {
                    let f = k as f64 / N as f64;
                    let cur = ring(tip_r + (r_top - tip_r) * f, tip + (cone_top - tip) * f);
                    let shade = 0.76 + 0.24 * f as f32;
                    strip(&prev, &cur, &|i| steel(lit(i) * shade, 0.10));
                    prev = cur;
                }
            }
        }
        TipShape::Flat => {
            let flat_face = radius - corner;
            let lo = ring(flat_face.max(radius * 0.02), tip);
            painter.add(egui::Shape::convex_polygon(lo.clone(), cut, lip));
            // The two lips across the face: what makes a flat endmill read as one from above.
            painter.add(egui::Shape::line(lo[..=(1 + face / 2) % face].to_vec(), egui::Stroke::new(1.2, Color32::from_rgb(120, 62, 40))));
            if corner > 1e-6 {
                // A broken edge: a quarter round from the face out to the full diameter.
                const N: usize = 6;
                let mut prev = lo;
                for k in 1..=N {
                    let a = (k as f64 / N as f64) * std::f64::consts::FRAC_PI_2;
                    let cur = ring(flat_face + corner * a.sin(), tip + corner * (1.0 - a.cos()));
                    let shade = 0.80 + 0.20 * (k as f32 / N as f32);
                    strip(&prev, &cur, &|i| steel(lit(i) * shade, 0.12));
                    prev = cur;
                }
            }
        }
        TipShape::Cylinder => {
            painter.add(egui::Shape::convex_polygon(ring(radius, tip), cut, lip));
        }
    }

    // ---- above the flutes: the shank at its own diameter, to the overall length, then the nut
    //      and the holder. This progression is the point of drawing the real tool: it is how a
    //      17 mm flute bottoming out in a 25 mm cut shows the collet down in the material.
    if let (Some(flute), Some(oal)) = (tool.flute, tool.oal) {
        let flute_top = tip + flute;
        let top = tip + oal;
        let shank_r = tool.shank.unwrap_or(radius).max(radius * 0.5);
        if top > flute_top + 0.05 {
            // The neck: the grind steps from the cutter's diameter out to the shank's.
            let neck = ((shank_r - radius).abs() * 2.0).max(0.4).min(top - flute_top);
            let lo = ring(radius, flute_top);
            let hi = ring(shank_r, flute_top + neck);
            strip(&lo, &hi, &|i| steel(lit(i) * 0.94, 0.0));
            let lo = ring(shank_r, flute_top + neck);
            let hi = ring(shank_r, top);
            strip(&lo, &hi, &|i| steel(lit(i) * 0.98, 0.0));
            // ---- the nose: the machine's own measured collar, cartridge boss and head --------
            // Everything above is the tool; this is the machine it is standing in. The list is
            // the profile's `spindle.holder.sections` — the same one `cam.verify` sweeps — so the
            // shape an operator sees and the clearance line beside it are one machine. Heights
            // are above the tool's exit, which is exactly where the shank ends.
            let draw_nose = |nose: &Nose| {
                let cam = view.back();
                let shaft = shank_r.max(radius);
                let page = cam_page(t.viewport_top);
                // The head is the widest body in the stack — on the C1, the 84.84 × 130 mm block
                // above the cartridge. It is the one casting big enough to lie over the work it
                // stands above, and it used to be drawn as the outline of its box instead of as a
                // body: a wireframe fence round the stock that read as construction debris. It is
                // drawn solid and translucent (glass), edged, so it is the machine at its own size
                // and the work behind it still shows. Everything else in the stack is opaque.
                let head = nose
                    .sections
                    .iter()
                    .enumerate()
                    .max_by(|(_, a), (_, b)| {
                        let (a, b) = (a.shape.reach(), b.shape.reach());
                        (a[0] * a[1]).total_cmp(&(b[0] * b[1]))
                    })
                    .map(|(i, _)| i)
                    .filter(|i| *i > 0 && matches!(nose.sections[*i].shape, NoseShape::Rect { .. }));
                let edge = separate_from_page(SPINDLE_EDGE, page);
                for (i, s) in nose.sections.iter().enumerate() {
                    let (z0, z1) = (top + s.from, top + s.to);
                    match s.shape {
                        NoseShape::Disc { radius: r } => {
                            let lo = ring(r, z0);
                            let hi = ring(r, z1);
                            if i == 0 {
                                // The shoulder the collar stands on: an annulus from the shank
                                // out to the collar, so the collar does not paint over the tool
                                // it is holding.
                                let inner = ring(shaft.min(r), z0);
                                for k in 0..face {
                                    let j = (k + 1) % face;
                                    painter.add(egui::Shape::convex_polygon(
                                        vec![inner[k], inner[j], lo[j], lo[k]],
                                        super::palette::lit(SPINDLE_COLLAR, [0.0, 0.0, 1.0]),
                                        egui::Stroke::NONE,
                                    ));
                                }
                            }
                            for k in 0..face {
                                let j = (k + 1) % face;
                                let a = (k as f32 / face as f32) * std::f32::consts::TAU;
                                let n = [a.cos(), a.sin(), 0.0];
                                painter.add(egui::Shape::convex_polygon(
                                    vec![lo[k], lo[j], hi[j], hi[k]],
                                    super::palette::lit(SPINDLE_COLLAR, n),
                                    egui::Stroke::NONE,
                                ));
                            }
                            // Its lid, when nothing is drawn above it: a body at the top of the
                            // stack shows its face from above.
                            if i + 1 == nose.sections.len() && cam[2] > 0.0 {
                                painter.add(egui::Shape::convex_polygon(
                                    hi.clone(),
                                    super::palette::lit(SPINDLE_COLLAR, [0.0, 0.0, 1.0]),
                                    egui::Stroke::NONE,
                                ));
                            }
                            // The rim the collar turns on: one line, so a Ø16.6 disc beside a
                            // 41.6 box is a machined joint rather than one grey mass.
                            painter.add(egui::Shape::closed_line(hi, egui::Stroke::new(0.8, edge)));
                        }
                        NoseShape::Rect { .. } => {
                            // The box sits round the tool, not round the machine origin: `corners`
                            // takes the tool's own X/Y and adds the section's own offset.
                            let Some(box_corners) = s.shape.corners([cx, cy]) else { continue };
                            let corner = |z: f64| box_corners.map(|[x, y]| view.at(x, y, z));
                            let lo = corner(z0);
                            let hi = corner(z1);
                            let glass = Some(i) == head;
                            let body = if glass { SPINDLE_HEAD } else { SPINDLE_BOSS };
                            let alpha = if glass { SPINDLE_HEAD_ALPHA } else { 255 };
                            // The seam each body is drawn with. The head is glass — it has to let
                            // the work behind it show — and a glass body bordered like the opaque
                            // ones under it read as a glowing wire cage round a ghost, not as a
                            // casting: one assembly in two visual languages. So every box in the
                            // stack shares one hairline seam, and the glass head carries its own
                            // volume instead of an outline.
                            let (seam, seam_w) = (edge.gamma_multiply(0.55), 0.7);
                            // The body of the glass head: its far faces are painted too, at a
                            // quarter of the near ones' alpha. With only the near faces the block
                            // was four bright edges round nothing at all — the "screen door" the
                            // operator read as a cage — and the stock behind it was as clear as if
                            // the machine were not there. A far tint is what makes it a solid you
                            // are looking through. Opaque bodies need only their near faces, which
                            // `nearness` paints back to front.
                            let mut faces: Vec<(f32, usize, usize, [f32; 3])> = s
                                .shape
                                .sides()
                                .iter()
                                .map(|&(k, j, n)| (n[0] * cam[0] + n[1] * cam[1], k, j, n))
                                .filter(|(toward, _, _, _)| glass || *toward > 0.0)
                                .collect();
                            faces.sort_by(|a, b| a.0.total_cmp(&b.0));
                            for (toward, k, j, n) in faces {
                                let quad = vec![lo[k], lo[j], hi[j], hi[k]];
                                let face_alpha = if toward > 0.0 { alpha } else { SPINDLE_HEAD_ALPHA / 4 };
                                painter.add(egui::Shape::convex_polygon(
                                    quad.clone(),
                                    // Lit from the operator's side, not the scene key: under a
                                    // 0.89 z key two vertical faces of one box are the same tone
                                    // and the box reads as a flat silhouette.
                                    super::palette::lit_face_alpha(body, n, face_alpha),
                                    egui::Stroke::NONE,
                                ));
                                // Only the near seams: a far edge drawn through the glass would
                                // put the cage back, which is the picture this replaces.
                                if toward > 0.0 {
                                    painter.add(egui::Shape::closed_line(quad, egui::Stroke::new(seam_w, seam)));
                                }
                            }
                            // Its lid: the face the eye sees from above, when the camera is.
                            if cam[2] > 0.0 {
                                painter.add(egui::Shape::convex_polygon(
                                    hi.to_vec(),
                                    super::palette::lit_face_alpha(body, [0.0, 0.0, 1.0], alpha),
                                    egui::Stroke::new(seam_w, seam),
                                ));
                            }
                        }
                    }
                }
                // ---- the clearance sweep, at the view options' request ------------------------
                // The padded boxes `cam.verify` walks are a diagnostic, not a picture of the
                // machine: on the C1 the head's envelope is 106 × 166 mm round an 84.84 × 130 mm
                // block. Left out of the default frame; drawn as edges when the sweep layer is on,
                // so the volume the check refuses a move inside can be seen at all.
                if envelope {
                    let sweep = separate_from_page(SPINDLE_SWEEP, page);
                    for s in &nose.sections {
                        let Some(env) = s.envelope else { continue };
                        let (z0, z1) = (top + s.from, top + s.to);
                        match env {
                            NoseShape::Rect { .. } => {
                                let Some(box_corners) = env.corners([cx, cy]) else { continue };
                                let at = |z: f64| box_corners.map(|[x, y]| view.at(x, y, z));
                                let (lo, hi) = (at(z0), at(z1));
                                painter.add(egui::Shape::closed_line(lo.to_vec(), egui::Stroke::new(1.0, sweep)));
                                painter.add(egui::Shape::closed_line(hi.to_vec(), egui::Stroke::new(1.0, sweep)));
                                for k in 0..4 {
                                    painter.line_segment([lo[k], hi[k]], egui::Stroke::new(1.0, sweep));
                                }
                            }
                            NoseShape::Disc { radius: r } => {
                                painter.add(egui::Shape::closed_line(ring(r, z0), egui::Stroke::new(1.0, sweep)));
                                painter.add(egui::Shape::closed_line(ring(r, z1), egui::Stroke::new(1.0, sweep)));
                            }
                        }
                    }
                }
            };
            if let Some(nose) = nose {
                draw_nose(nose);
            } else {
                // The collet nut and the holder: what a person recognises the tool by when it is
                // standing in the spindle, and what shows when the cutter is buried in the work.
                // A machine whose profile was never measured keeps this shape — it is a stand-in
                // and the layer says so beside the tool's own chip (`paths` in stock.rs).
                let holder_r = shank_r.max(radius) * 1.85;
                let taper_hi = top + shank_r * 1.1;
                let lo = ring(shank_r, top);
                let hi = ring(holder_r, taper_hi);
                strip(&lo, &hi, &|i| {
                    let s = lit(i) * 1.05;
                    Color32::from_rgb((84.0 * s) as u8, (88.0 * s) as u8, (98.0 * s) as u8)
                });
                let holder_top = taper_hi + shank_r.max(radius) * 2.6;
                let lo = ring(holder_r, taper_hi);
                let hi = ring(holder_r, holder_top);
                strip(&lo, &hi, &|i| {
                    let s = lit(i) * 1.02;
                    Color32::from_rgb((72.0 * s) as u8, (76.0 * s) as u8, (86.0 * s) as u8)
                });
                painter.add(egui::Shape::convex_polygon(hi, Color32::from_rgb(96, 100, 110), egui::Stroke::new(0.8, t.border)));
            }
        }
    }

    // ---- the label: which pocket, which tool, and the numbers the drawing is to scale with.
    if !labels {
        return None;
    }
    let (head, detail) = tool.label();
    // Beside the flutes, not above the holder: a 38 mm cutter with its collet on top is as tall as
    // the viewport, so a label over its top is the one thing a frame cannot show. The offset is
    // in screen space so it clears the drawn body whatever the camera scale is.
    let at_tip = view.at(cx, cy, tip + tool.flute.unwrap_or(radius * 2.0) * 0.45);
    let base = at_tip + vec2(34.0 + 26.0 * (radius as f32).sqrt(), 0.0);
    let head_at = painter.layout_no_wrap(head, egui::FontId::monospace(t.font_small), t.text);
    let detail_at = painter.layout_no_wrap(detail, egui::FontId::monospace(t.font_small), t.text_dim);
    // The chip is a plate, not two lines of text on the work. A tool's name in grey over the
    // thousands of blue moves a job draws is a name nobody can read, and the number under it —
    // diameter, flutes, overall length — is the one a person checks against the rack. The plate is
    // the callouts' own colour and sits *under* them: an operation's note is placed clear of this
    // box, so a label is never painted over a chip.
    let ink = Rect::from_min_size(base, vec2(head_at.size().x.max(detail_at.size().x), head_at.size().y + 15.0 + detail_at.size().y));
    let plate = ink.expand2(vec2(5.0, 3.0));
    painter.rect_filled(plate.expand(1.0), 0, t.border);
    painter.rect_filled(plate, 0, egui::Color32::from_rgba_unmultiplied(14, 16, 22, 215));
    painter.galley(base, head_at, t.text);
    painter.galley(base + vec2(0.0, 15.0), detail_at, t.text_dim);
    Some(plate)
}

/// The corner at the far end of a wall step taken from `k`.
pub(super) fn wall_far(k: usize, e: usize, edges: &[(u32, u32, f32, f32)]) -> usize {
    if edges[e].0 as usize == k { edges[e].1 as usize } else { edges[e].0 as usize }
}

/// The unused wall step at corner `k` that carries the contour on: the one on the same face if
/// there is one, and of those the one that goes the same way as the step that arrived, so a
/// straight wall stays one chain.
pub(super) fn wall_next(
    k: usize,
    from: usize,
    arrived: usize,
    cols1: usize,
    edges: &[(u32, u32, f32, f32)],
    slots: &[u32],
    used: &[bool],
) -> Option<usize> {
    let step = |a: usize, b: usize| -> (i64, i64) { ((b % cols1) as i64 - (a % cols1) as i64, (b / cols1) as i64 - (a / cols1) as i64) };
    let incoming = step(from, k);
    let mut best = None;
    let mut best_score = 0_i32;
    for slot in 0..4 {
        let id = slots[k * 4 + slot];
        if id == u32::MAX {
            continue;
        }
        let id = id as usize;
        if id == arrived || used[id] {
            continue;
        }
        // A wall face carries one depth pair from end to end. A grid corner is often where a
        // full-height rim step also meets a hairline ledge in the floor beside it — 0.06 mm of
        // depth ringing the field leaves round a floor, which WALL_EPS admits — and following
        // the straight one walks the chain off the rim and onto that ledge. The strip then has
        // to interpolate its own top edge from the rim down to the floor across the gap, and the
        // wedge that leaves uncovered is a pale sliver the full height of the face (measured on
        // t_1d5189fb: 1 px wide, 87 px tall, in `LIP`-dark columns' place). Staying on the face
        // is worth more than going straight; going straight still wins a tie.
        let straight = step(k, wall_far(k, id, edges)) == incoming;
        let same_face = (edges[id].2 - edges[arrived].2).abs() <= 0.25 && (edges[id].3 - edges[arrived].3).abs() <= 0.25;
        let mut score = 1;
        if same_face {
            score += 4;
        }
        if straight {
            score += 2;
        }
        if score > best_score {
            best_score = score;
            best = Some(id);
        }
    }
    best
}

/// The stock a job was planned on, mm: its own size, or a placeholder when the reply has none
/// (a job that is not there yet is caught before this is asked).
pub(super) fn job_stock_size(job: &Value) -> [f64; 3] {
    job["stock"]["size"]
        .as_array()
        .map(|a| {
            [
                a.first().and_then(Value::as_f64).unwrap_or(1.0),
                a.get(1).and_then(Value::as_f64).unwrap_or(1.0),
                a.get(2).and_then(Value::as_f64).unwrap_or(1.0),
            ]
        })
        .unwrap_or([100.0, 100.0, 10.0])
}

// ---------------------------------------------------------------- the machine
