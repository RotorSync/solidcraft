//! **What the blank is at an index**: the cross-section a 4th-axis blank is cut from, and where
//! it sits about the rotary axis.
//!
//! A rotary blank used to be one number for both Y and Z — `[length, diameter, diameter]` — which
//! is right for round stock and, since a square is the same number twice, for a square bar too. It
//! is wrong for everything else a person actually clamps in a 4th axis: a 50 × 20 bar has to be
//! declared Ø50 (and the planner then cuts ~15 mm of air on every face) or Ø20 (and the fit check
//! refuses the 50 mm the part really is). A bar is also rarely clamped on the axis, and the section
//! it turns is then not centred on the axis either.
//!
//! So the blank is a **section**: a circle or a rectangle of a stated size, at a stated centre. The
//! things that vary with the index — how wide and how tall the blank stands, where its top is, how
//! far it reaches from the axis — all come from [`BlankSection::at`], so the planner, the fit check
//! and the stock model ask one object instead of each re-deriving a box.
//!
//! **A cylinder's section is its bounding box here.** The height-map stock model has one upward
//! direction and a flat top, and every program this build has ever posted was planned against the
//! tangent plane of the round blank (a face pass skims to the blank's top, not to its curve). That
//! is the model, stated rather than hidden: changing it now would move every rotary program that
//! already exists. A square or a rectangular bar's section **is** its box, so for those the section
//! is exact and the round approximation does not arise.

use cam_core::geom::{Bounds, P2};

use crate::Result;
use crate::params::bad;

/// What the blank's cross-section is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionKind {
    /// Round stock (`rotary.shape: cylinder`): a circle of `width` (its diameter).
    Cylinder,
    /// A bar with four corners (`square` or `rect`): a rectangle `width` × `height`.
    Rect,
}

impl SectionKind {
    /// The kind `rotary.shape` names, or the reason it names none of them.
    pub fn of_word(shape: &str) -> Option<SectionKind> {
        match shape {
            "cylinder" => Some(SectionKind::Cylinder),
            // A square is the rectangle whose sides are equal: one code path, so a square cannot
            // drift from a rect in what it means at an index.
            "square" | "rect" => Some(SectionKind::Rect),
            _ => None,
        }
    }
}

/// A 4th-axis blank's cross-section at A0, about the rotary axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlankSection {
    pub kind: SectionKind,
    /// The section's extent along Y, mm — a cylinder's diameter, a bar's width.
    pub width: f64,
    /// The section's extent along Z, mm — a cylinder's diameter, a bar's height.
    pub height: f64,
    /// The section's centre from the rotary axis, mm along Y and Z.
    pub centre: [f64; 2],
}

/// Where the material reaches at one index, in the stock frame's Y and Z, mm from the rotary axis.
///
/// Both lanes are `[least, most]`: a section hung off the axis reaches further one way than the
/// other, and every consumer that asked "how far" now asks "from where to where".
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionAt {
    pub y: [f64; 2],
    pub z: [f64; 2],
}

impl SectionAt {
    /// How far the section reaches each way from the axis, mm.
    pub fn y_span(&self) -> f64 {
        self.y[1] - self.y[0]
    }

    pub fn z_span(&self) -> f64 {
        self.z[1] - self.z[0]
    }
}

impl BlankSection {
    /// A blank hung on the axis: what every rotary job was before a centre could be stated.
    pub fn centred(kind: SectionKind, width: f64, height: f64) -> Self {
        BlankSection { kind, width, height, centre: [0.0, 0.0] }
    }

    /// The blank `rotary.shape`, `size` and `centre` describe: `size` is the stock's own
    /// `[length, width, height]`, so the section cannot disagree with the blank it is cut from.
    pub fn of_stock(shape: &str, size: [f64; 3], centre: [f64; 2]) -> Option<Self> {
        Some(BlankSection { kind: SectionKind::of_word(shape)?, width: size[1], height: size[2], centre })
    }

    /// Whether this blank turns as a bar — a section with corners, which is what makes an index
    /// change the extents. A cylinder looks the same at every index (as its bounding box).
    pub fn is_bar(&self) -> bool {
        self.kind == SectionKind::Rect
    }

    /// The section at index `a_deg`: the same material, turned about the axis.
    ///
    /// A rectangle turns on its corners: at θ it stands `|w·cosθ| + |h·sinθ|` wide and
    /// `|w·sinθ| + |h·cosθ|` tall, which at a right angle is the swap. Its centre turns with it,
    /// so a blank clamped 5 mm high at A0 is 5 mm to one side at A90 — the material does not care
    /// which way the spindle points.
    pub fn at(&self, a_deg: f64) -> SectionAt {
        let (mut s, mut c) = a_deg.to_radians().sin_cos();
        // A right angle is exactly a swap. `cos(90°)` is 6.1e-17 in f64, and a section a
        // millionth of a nanometre wider than the bar is a raster line of difference in a posted
        // program: the one index the shop names as a whole number is read as one.
        if s.abs() < 1e-12 {
            s = 0.0;
        }
        if c.abs() < 1e-12 {
            c = 0.0;
        }
        let (w, h) = (self.width, self.height);
        let [cy, cz] = self.centre;
        let (ay, az) = (cy * c - cz * s, cy * s + cz * c);
        let (half_y, half_z) = match self.kind {
            SectionKind::Cylinder => (w / 2.0, h / 2.0),
            SectionKind::Rect => ((w * c.abs() + h * s.abs()) / 2.0, (w * s.abs() + h * c.abs()) / 2.0),
        };
        SectionAt { y: [ay - half_y, ay + half_y], z: [az - half_z, az + half_z] }
    }

    /// How far above the axis the material reaches at index `a_deg`, mm: where a face pass has to
    /// start if it is to cut material and nothing but material.
    pub fn top_at(&self, a_deg: f64) -> f64 {
        self.at(a_deg).z[1]
    }

    /// The highest the material ever reaches over every index, mm above the axis: what the stock
    /// frame's Z = 0 is set from, so a cut depth is never positive wherever the machine is.
    pub fn reach(&self, indexes: impl IntoIterator<Item = f64>) -> f64 {
        let mut reach = self.top_at(0.0);
        for a in indexes {
            reach = reach.max(self.top_at(a));
        }
        reach
    }

    /// How far the farthest corner of the section is from the axis, mm: the radius the machine has
    /// to swing, which is half the diagonal of a bar and the radius of round stock.
    ///
    /// A blank clamped off the axis sweeps more than its own half-diagonal: the corner on the far
    /// side is `|centre| + half-diagonal` out. That is the number the tailstock meets.
    pub fn swept_radius(&self) -> f64 {
        let [cy, cz] = self.centre;
        match self.kind {
            SectionKind::Cylinder => cy.hypot(cz) + self.width.max(self.height) / 2.0,
            SectionKind::Rect => {
                let (hw, hh) = (self.width / 2.0, self.height / 2.0);
                [(cy - hw, cz - hh), (cy + hw, cz - hh), (cy + hw, cz + hh), (cy - hw, cz + hh)]
                    .into_iter()
                    .map(|(y, z)| y.hypot(z))
                    .fold(0.0_f64, f64::max)
            }
        }
    }

    /// Whether a point `(y, z)` about the axis is in the material — the test the fit check asks of
    /// every point of the part, and the one the stock model asks of every cell.
    pub fn contains(&self, y: f64, z: f64) -> bool {
        let (dy, dz) = (y - self.centre[0], z - self.centre[1]);
        match self.kind {
            SectionKind::Cylinder => dy.hypot(dz) <= self.width.max(self.height) / 2.0 + 1e-9,
            SectionKind::Rect => dy.abs() <= self.width / 2.0 + 1e-9 && dz.abs() <= self.height / 2.0 + 1e-9,
        }
    }

    /// Whether every point of a part's silhouette about the axis is inside the section, at every
    /// index: the part and the blank turn together, so one turn's answer is every turn's.
    ///
    /// `None` when it fits. `Some((y, z, how_far_outside))` when it does not: the point that is
    /// furthest out and by how much, so the refusal can name a number the operator can measure.
    pub fn first_point_outside(&self, points: impl IntoIterator<Item = (f64, f64)>) -> Option<(f64, f64, f64)> {
        let mut worst: Option<(f64, f64, f64)> = None;
        for (y, z) in points {
            if self.contains(y, z) {
                continue;
            }
            let out = match self.kind {
                SectionKind::Cylinder => (y - self.centre[0]).hypot(z - self.centre[1]) - self.width.max(self.height) / 2.0,
                SectionKind::Rect => {
                    let dy = (y - self.centre[0]).abs() - self.width / 2.0;
                    let dz = (z - self.centre[1]).abs() - self.height / 2.0;
                    dy.max(dz)
                }
            };
            if worst.is_none_or(|w: (f64, f64, f64)| out > w.2) {
                worst = Some((y, z, out));
            }
        }
        worst
    }

    /// The X/Y footprint the material has at index `a_deg`, mm in the stock frame: what a face
    /// pass rasters over and what the stock model's grid covers.
    ///
    /// X is the blank's length either side of its centre; Y is where the section reaches, which for
    /// a bar at A90 is its *height* — a 50 × 20 bar faced at A90 is 20 mm wide, and a raster that
    /// ran 50 mm wide there would cut 15 mm of air either side of the material.
    pub fn bounds_at(&self, length: f64, a_deg: f64) -> Bounds {
        let y = self.at(a_deg).y;
        Bounds::new(P2::new(-length / 2.0, y[0]), P2::new(length / 2.0, y[1]))
    }

    /// The blank, in the words a refusal uses.
    pub fn words(&self) -> String {
        match self.kind {
            SectionKind::Cylinder => format!("Ø{:.2} mm round", self.width.max(self.height)),
            SectionKind::Rect if (self.width - self.height).abs() <= 1e-9 => format!("{:.2} mm square", self.width),
            SectionKind::Rect => format!("{:.2} × {:.2} mm", self.width, self.height),
        }
    }
}

/// The section a `rotary` block describes, or the reason it describes none.
///
/// The words are the caller's, so a shape this build does not model is refused by name instead of
/// being read as a cylinder — the one mistake that plans and posts plausible numbers for a blank
/// that is not there.
pub fn of_words(cmd: &'static str, shape: &str, width: Option<f64>, height: Option<f64>) -> Result<BlankSection> {
    let Some(kind) = SectionKind::of_word(shape) else {
        return Err(bad(
            cmd,
            format!(
                "`rotary.shape` is `cylinder` (round stock, `diameter`), `square` (a square bar, `side`), or `rect` (a bar, `width` and `height`) — not `{shape}`: a section this build does not model would plan and post cuts for a blank that is not there"
            ),
        ));
    };
    let (w, h) = match (width, height) {
        (Some(w), Some(h)) => (w, h),
        (w, _) => {
            let missing = if w.is_none() { "`width`" } else { "`height`" };
            return Err(bad(cmd, format!("a `rect` blank is its two sides: give `width` and `height` in mm, and {missing} is missing")));
        }
    };
    if !w.is_finite() || !h.is_finite() || w <= 0.0 || h <= 0.0 {
        return Err(bad(cmd, "`rotary.width` and `rotary.height` must be positive millimetres"));
    }
    Ok(BlankSection { kind, width: w, height: h, centre: [0.0, 0.0] })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bar() -> BlankSection {
        BlankSection::centred(SectionKind::Rect, 50.0, 20.0)
    }

    #[test]
    fn a_bar_stands_on_its_wide_side_and_its_narrow_one_a_quarter_turn_later() {
        let at0 = bar().at(0.0);
        assert_eq!(at0.y, [-25.0, 25.0]);
        assert_eq!(at0.z, [-10.0, 10.0]);
        let at90 = bar().at(90.0);
        assert_eq!(at90.y, [-10.0, 10.0], "the 20 mm side is now across Y");
        assert_eq!(at90.z, [-25.0, 25.0], "and the 50 mm side stands up");
        // A right angle is exact, not 6e-17 of a millimetre off.
        assert_eq!(bar().top_at(90.0), 25.0);
        assert_eq!(bar().top_at(180.0), 10.0);
        assert_eq!(bar().top_at(270.0), 25.0);
    }

    #[test]
    fn a_square_reads_the_same_at_every_right_angle() {
        let sq = BlankSection::centred(SectionKind::Rect, 30.0, 30.0);
        for a in [0.0, 90.0, 180.0, 270.0] {
            assert_eq!(sq.at(a).y, [-15.0, 15.0], "A{a}");
            assert_eq!(sq.at(a).z, [-15.0, 15.0], "A{a}");
        }
        assert!((sq.swept_radius() - 15.0 * std::f64::consts::SQRT_2).abs() < 1e-12);
    }

    #[test]
    fn the_swept_radius_is_the_diagonal_of_a_bar_and_follows_an_off_centre_one() {
        assert!((bar().swept_radius() - (25.0_f64).hypot(10.0)).abs() < 1e-12);
        let off = BlankSection { centre: [0.0, 30.0], ..bar() };
        // The top corner is 40 above the axis and 25 across it.
        assert!((off.swept_radius() - 40.0_f64.hypot(25.0)).abs() < 1e-12);
    }

    #[test]
    fn an_off_centre_section_turns_with_its_centre() {
        let off = BlankSection { centre: [0.0, 5.0], ..bar() };
        assert_eq!(off.at(0.0).z, [-5.0, 15.0], "5 mm high at A0");
        // A quarter turn stands the 50 × 20 bar on its 20 mm side (20 wide, 50 tall), and the
        // centre that was 5 mm **above** the axis is now 5 mm to one side of it along Y.
        let at90 = off.at(90.0);
        assert!((at90.y[0] - -15.0).abs() < 1e-12 && (at90.y[1] - 5.0).abs() < 1e-12, "{at90:?}");
        assert!((at90.z[0] - -25.0).abs() < 1e-12 && (at90.z[1] - 25.0).abs() < 1e-12, "{at90:?}");
    }

    #[test]
    fn the_footprint_of_a_bar_narrows_at_a_quarter_turn() {
        let b = bar().bounds_at(60.0, 0.0);
        assert_eq!((b.min.x, b.max.x), (-30.0, 30.0));
        assert_eq!((b.min.y, b.max.y), (-25.0, 25.0));
        let b = bar().bounds_at(60.0, 90.0);
        assert_eq!((b.min.y, b.max.y), (-10.0, 10.0), "20 mm wide, not 50");
    }

    #[test]
    fn a_cylinder_is_its_own_diameter_at_every_index() {
        let cyl = BlankSection::centred(SectionKind::Cylinder, 40.0, 40.0);
        for a in [0.0, 37.0, 90.0, 180.0] {
            assert_eq!(cyl.at(a).y, [-20.0, 20.0]);
            assert_eq!(cyl.at(a).z, [-20.0, 20.0]);
        }
        assert_eq!(cyl.swept_radius(), 20.0);
    }
}
