//! Keep-out volumes: the no-go zones a program must stay out of.
//!
//! A clamp, a fixture plate, the rotary chuck, a part already bolted to the table, a feature
//! finished in an earlier setup — none of them is in the toolpath's own geometry, and all of them
//! are steel in the tool's path. A job declares them as boxes, cylinders or design bodies, each
//! with a name and the safety margin it is held to, and this module is the one answer three
//! readers share:
//!
//! * the **check** (`cam.verify`) reports a move that enters one as an `obstacle`, a failure like
//!   a gouge: it stops the post;
//! * the **planner** routes around one — an area-clearing operation has the footprint cut out of
//!   its region, a rapid that would cross one is retracted over the top of it, and an operation
//!   that has to cut through one is refused by name rather than quietly skipped;
//! * the **sheet** and the **viewport** print and draw exactly the volumes the check used, so what
//!   the operator sees is what the tool is kept out of.
//!
//! # The whole tool, not its axis
//!
//! The keep-out is met by the **holder and the shank** long before the tip reaches it: a Ø3.175
//! cutter on an 8 mm collet nut is a 4 mm radius at the top of a 38 mm tool. So a move is inside a
//! volume when the **swept solid of the whole tool** touches it, modelled as stacked vertical
//! sections — the cutter from the tip to the end of the flutes, the shank above that to the end of
//! its own length, the collet and holder above that. A section is only present at a height it
//! really occupies, so a tall clamp beside a shallow pocket is met by the cutter's own radius,
//! while the same clamp under a deep pass is met by the nut.
//!
//! The margin each keep-out states is added to **both** its width and its height: a clamp measured
//! with a rule is not modelled to a tenth, and the one number the operator stated is the one the
//! check and the planner both use.

use cam_core::geom::P2;
use cam_core::model::{Operation, Segment};
use cam_core::region::Region;
use serde_json::Value;
use solidcraft_doc::cam::CamKeepOut;

use crate::cmd::cam_assembly::ToolAssembly;
use crate::cmd::CommandSpec;
use crate::schema::cam::{CamFixtureSetParams, CamJobResult, CamKeepOutSetParams, CamKeepOutView};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result as CrateResult, Session};

/// How finely a move is walked to decide whether it enters a keep-out, mm. The envelope is a
/// stack of vertical cylinders swept along a straight line, and every one of them is convex, so
/// half a millimetre of sampling cannot miss a contact deeper than a tenth of a millimetre on a
/// cutter this machine holds.
const SAMPLE_MM: f64 = 0.5;

/// The most samples one move is walked in. A 300 mm rapid at half a millimetre is 600; the cap
/// keeps a pathological program from spending its whole check on one travel.
const MAX_SAMPLES: usize = 600;

/// The fewest samples any move is walked in, so a 0.1 mm move still tests both ends.
const MIN_SAMPLES: usize = 2;

/// One no-go volume in the job's stock frame, with the margin it is held to.
#[derive(Clone, Debug, PartialEq)]
pub struct KeepOut {
    /// What the operator called it: `rear clamp`, `fixture plate`, `chuck`, `vise jaw`.
    pub name: String,
    pub shape: Shape,
    /// Whether this volume is one the **planner routes around** or a **fixture the check sweeps**
    /// against. The algebra is the same; what the two mean is not (see [`Role`]).
    pub role: Role,
    /// The plate hole it is bolted into (`Q6`), or empty when it names none. This is what tells
    /// `cam.verify` that the hole is occupied, so its `clamp` warning about that hole — the one
    /// check that cannot see the bench — is replaced by the exact check of this volume.
    pub plate_hole: String,
    /// The safety margin around the volume, mm. Held around it in X, Y and Z.
    pub margin: f64,
}

/// What a declared volume is *for*, which decides who reads it.
///
/// * [`Role::KeepOut`] — a volume the operator asks the planner to keep the program out of: a
///   clamp, a fixture plate, the chuck, a feature finished in an earlier setup. It is routed
///   around when an operation's region is clipped, a rapid over it is retracted, and an operation
///   that has to cut through it is refused by name.
/// * [`Role::Fixture`] — the solid itself: a vise jaw, a parallel, the clamp strap. It is **not**
///   routed around, because it is not a guess to be avoided but a thing to be measured: the check
///   sweeps the whole tool stack against it and reports the block, and the operator decides
///   whether the program changes or the fixture does. The distinction is the one Fusion draws
///   between fixtures modelled as bodies and a keep-out zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    KeepOut,
    Fixture,
}

impl Role {
    /// The word a finding uses: `keep-out` or `fixture`.
    pub fn word(self) -> &'static str {
        match self {
            Role::KeepOut => "keep-out",
            Role::Fixture => "fixture",
        }
    }
}

/// The shape of a declared volume, axis-aligned to the job's frame — or a prism, which is a
/// polygon profile extruded along one axis and is what a real jaw or clamp strap is.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// A box between two corners, mm.
    Box { min: [f64; 3], max: [f64; 3] },
    /// A cylinder: a vertical axis at `centre`, `radius` wide, between `z[0]` and `z[1]`.
    Cylinder { centre: [f64; 2], radius: f64, z: [f64; 2] },
    /// A closed profile extruded along `axis` over `span`, mm: a vise jaw's L, a clamp strap's
    /// step, a parallel's thin rectangle, the three jaws of a chuck.
    ///
    /// `profile`'s pairs are the two axes that are **not** `axis`, in X, Y, Z order — `[x, z]`
    /// for an `y` prism, `[x, y]` for a `z` one, `[y, z]` for an `x` one. That is the only
    /// orientation that makes a vise jaw readable: a jaw is an L seen from the side, drawn in X
    /// and Z, and identical along its length.
    Prism { profile: Vec<[f64; 2]>, axis: Axis, span: [f64; 2] },
}

/// Which way a prism is extruded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    /// The axis a word names; `y` is the default because a vise, a parallel and a clamp strap all
    /// run front to back on this machine.
    pub fn parse(s: &str) -> Option<Axis> {
        match s.trim().to_ascii_lowercase().as_str() {
            "" | "y" => Some(Axis::Y),
            "x" => Some(Axis::X),
            "z" => Some(Axis::Z),
            _ => None,
        }
    }

    pub fn letter(self) -> &'static str {
        match self {
            Axis::X => "x",
            Axis::Y => "y",
            Axis::Z => "z",
        }
    }
}

/// Which part of the tool a section is: what a finding names when the tool meets something.
///
/// The stack is swept whole — tip, flutes, shank, collet, holder — because the part that hits a
/// vise jaw is usually not the part that cuts. Naming the section is what turns "the tool hit the
/// vise" into "the holder hit the vise jaw at Z −3.2", which is the sentence an operator can act
/// on: one of them is a toolpath to change and the other is a fixture to move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// The cutter's flutes, the tip included: from the tip to the end of the flutes.
    Flute,
    /// The shank above the flutes, up to the collet.
    Shank,
    /// The collet nut and holder above the shank, checked at the widest collet the spindle takes.
    Holder,
}

impl Part {
    /// The word a finding prints.
    pub fn name(self) -> &'static str {
        match self {
            Part::Flute => "flute",
            Part::Shank => "shank",
            Part::Holder => "collet & holder",
        }
    }
}

/// One section of the tool's envelope: a disc of `radius` at the heights `z0..z1` **above the
/// tip** — the cutter's own flutes, the shank, the collet and holder — or a rectangle whose own
/// centre may stand off the tool axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub z0: f64,
    pub z1: f64,
    /// The footprint this section sweeps through, in the tool's own frame.
    pub shape: SectionShape,
    /// Which part of the stack this is, for the finding's own words.
    pub part: Part,
    /// Which body of the machine's own holder profile this is, when it is one: the index the
    /// assembly names it by (`the Ø16.6 mm collet collar`). `None` for the tip, the flutes, the
    /// shank, and for a holder no machine profile describes.
    pub body: Option<u8>,
}

/// The footprint one section sweeps: a disc about the tool axis, or a rectangle whose centre may
/// stand off it, mm.
///
/// One radius cannot describe a real spindle nose. The Carvera's collet collar is a body of
/// revolution — 8.3 mm about the axis — and a disc is its exact form. Behind it sit a 41.56 ×
/// 41.78 mm cartridge boss and a 84.84 × 130 mm head block whose tool axis is **off** their
/// centre: rounding either to a disc about the axis would claim a Ø59 mm, then a Ø197 mm,
/// exclusion zone where the machine has flats, and a check that flags every job is a check the
/// operator learns to force past.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionShape {
    /// A disc of `radius` mm centred on the tool axis.
    Disc { radius: f64 },
    /// A rectangle `2·half[0] × 2·half[1]` mm, centred `centre` mm from the tool axis in X and Y.
    Rect { half: [f64; 2], centre: [f64; 2] },
}

impl Section {
    /// A disc about the tool axis, mm: the shape of every cutting and gripping part of a tool.
    pub fn disc(z0: f64, z1: f64, radius: f64, part: Part) -> Section {
        Section { z0, z1, shape: SectionShape::Disc { radius }, part, body: None }
    }

    /// The widest reach from the **tool axis**, mm: the radius of a disc, the distance to the far
    /// corner of a rectangle. This is the conservative number a cell scan or a keep-out's own
    /// bounds test is built on — nothing in the section stands further out.
    pub fn reach(&self) -> f64 {
        match self.shape {
            SectionShape::Disc { radius } => radius,
            SectionShape::Rect { half, centre } => (centre[0].abs() + half[0]).hypot(centre[1].abs() + half[1]),
        }
    }

    /// The signed distance from a point `offset` mm from the tool axis to this section's own
    /// footprint, mm: **negative inside** it, which is how a cell under the section reads.
    pub fn gap_at(&self, offset: [f64; 2]) -> f64 {
        self.gap_with_radius(offset, &mut None)
    }

    /// All coaxial discs at a sample share the same exact radial distance.
    #[inline]
    pub(super) fn gap_with_radius(&self, offset: [f64; 2], radial: &mut Option<f64>) -> f64 {
        match self.shape {
            // The same convention as the rectangle below — outside positive, inside negative. The
            // two callers (`ToolAssembly::enter` and `ToolAssembly::clearances`) read one number
            // as "how far clear", so a disc that returned its own radius less the offset would
            // report a shank hitting every wall it clears by a millimetre, and a collar that
            // clears one as if it were inside it.
            SectionShape::Disc { radius } => *radial.get_or_insert_with(|| offset[0].hypot(offset[1])) - radius,
            SectionShape::Rect { half, centre } => {
                let (dx, dy) = ((offset[0] - centre[0]).abs(), (offset[1] - centre[1]).abs());
                let (ox, oy) = (dx - half[0], dy - half[1]);
                if ox > 0.0 || oy > 0.0 {
                    ox.max(0.0).hypot(oy.max(0.0))
                } else {
                    // Inside: the distance to the nearest face, negated.
                    ox.max(oy)
                }
            }
        }
    }
}

/// Where a move entered a volume, and how far inside it went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    /// The distance to the nearest way out, mm: the least of how far the tool's edge is inside the
    /// volume sideways and how far the section is inside it vertically. Both axes have to be
    /// penetrated for a touch, so this is the honest "how far in".
    pub into: f64,
    /// The point on the tool's axis at the closest approach, `[x, y, z]` in the stock frame: the
    /// tip's height with the tool standing where it was.
    pub at: [f64; 3],
    /// Which part of the tool met the volume: the flute, the shank or the collet and holder. What
    /// makes a finding say "the holder" rather than "the tool".
    pub part: Part,
    /// Which body of the machine's holder profile it was, when the section is one: the index the
    /// finding names it by (`the Ø16.6 mm collet collar`).
    pub body: Option<u8>,
}

/// The tool as a stack of vertical sections, built from the numbers the setup states.
///
/// A tool whose flute or overall length was never stated has no height at which that part can be
/// said to begin, and this build does not invent one: the part is left out of the envelope and
/// the reply says so in `limits`. A cylinder of the widest radius from the tip up — the reading
/// this type used to take — turns every pass deeper than a cell into a collision on a tool whose
/// flute was never in question, which is the false alarm that gets a check forced past.
///
/// This is the `CompositeSweep` of the kept tool: the child shapes stacked by their `zOffsets`
/// above the tip, in one envelope, swept as one solid. Modelling it as separate tests would be the
/// bug the whole check exists to catch — the tip clears a jaw the holder is already inside.
///
/// The assembly itself lives in [`cam_assembly::ToolAssembly`](crate::cmd::cam_assembly::ToolAssembly);
/// this is its bare form — the four lengths and two radii, with a **flat** tip — which is what the
/// planner routes with. A tapered or round tip can only be *narrower* than the cylinder this
/// models, so a path routed with this envelope is a path the tip-aware check also clears: the
/// planner is conservative by exactly the slice the check is exact by.
pub fn sections(radius: f64, shank_radius: f64, flute: Option<f64>, overall: Option<f64>, holder_radius: f64) -> Vec<Section> {
    ToolAssembly::plain(radius, shank_radius, flute, overall, holder_radius).sections().to_vec()
}

impl KeepOut {
    /// The volume's own bounds, mm, `[x0, y0, z0, x1, y1, z1]`, without the margin.
    pub fn bounds(&self) -> [f64; 6] {
        match &self.shape {
            Shape::Box { min, max } => [min[0], min[1], min[2], max[0], max[1], max[2]],
            Shape::Cylinder { centre, radius, z } => [centre[0] - radius, centre[1] - radius, z[0], centre[0] + radius, centre[1] + radius, z[1]],
            Shape::Prism { profile, axis, span } => prism_bounds(profile, *axis, *span),
        }
    }

    /// The bottom and top of the volume, mm, margin included: what the tool's tip has to stand
    /// above to be clear of it whatever its width.
    pub fn z_clear(&self) -> f64 {
        self.bounds()[5] + self.margin + BUMP_MM
    }

    /// The **signed** distance from a section's own footprint, with the tool standing at `at`, to
    /// this volume's footprint, mm: positive outside it, **negative inside** by how far the section
    /// reaches past the nearer face.
    ///
    /// The sign is the whole point. [`KeepOut::hit`] reads a hit as `margin - meet_gap > 0`, so a
    /// gap clamped at 0 for an overlapping pair would report a section standing in the middle of a
    /// jaw as exactly touching it — and then `<= 0.0` skips it, and the fixture check sees nothing.
    /// The number that comes back inside is the depth the section is in, which is the millimetres
    /// the finding quotes.
    ///
    /// The section is a disc or a rectangle, and the volume's footprint a disc or a rectangle, so
    /// the four pairs are answered exactly rather than through the circumscribed disc a single
    /// radius would force: the cartridge boss's flat is 20.78 mm from the tool axis and its corner
    /// 29.47, and a jaw standing beside the flat is clear by the flat, not by the corner.
    fn meet_gap(&self, s: &Section, at: [f64; 3]) -> f64 {
        let b = self.bounds();
        // The volume's footprint: a circle's centre and radius, or the rectangle around it.
        let (kx0, ky0, kx1, ky1, circle) = match &self.shape {
            Shape::Cylinder { centre, radius, .. } => (centre[0], centre[1], centre[0], centre[1], Some(*radius)),
            _ => (b[0], b[1], b[3], b[4], None),
        };
        match s.shape {
            SectionShape::Disc { radius } => match circle {
                Some(k) => (at[0] - kx0).hypot(at[1] - ky0) - k - radius,
                None => {
                    let (bcx, bcy) = ((kx0 + kx1) / 2.0, (ky0 + ky1) / 2.0);
                    let bhalf = [((kx1 - kx0) / 2.0).abs(), ((ky1 - ky0) / 2.0).abs()];
                    rect_point_gap(bcx, bcy, bhalf, at[0], at[1]) - radius
                }
            },
            SectionShape::Rect { half, centre } => {
                let (cx, cy) = (at[0] + centre[0], at[1] + centre[1]);
                match circle {
                    // From the rectangle to a circle: how far the rectangle's nearest point is
                    // from the centre, less the circle's radius.
                    Some(k) => rect_point_gap(cx, cy, half, kx0, ky0) - k,
                    None => rect_rect_gap(cx, cy, half, [kx0, ky0], [kx1, ky1]),
                }
            }
        }
    }

    /// The footprint as a closed loop, grown by `grow` mm: a rectangle, or a 48-sided circle.
    ///
    /// Clipper2 (and so [`Region`]) only knows polygons, so a cylinder is its own 48-gon grown by
    /// `grow` — fine to a thousandth of a millimetre at any radius this machine holds. The polygon
    /// is **circumscribed**, its vertices on the circle it stands for rather than its flats: a
    /// planner that subtracts an inscribed 48-gon leaves up to 1 − cos(π/48) of the radius, about
    /// 0.04 mm at a 20 mm chuck, of the true volume inside the region it calls clear — and the
    /// check, which tests the true cylinder, then finds the cut 0.04 mm inside it.
    pub fn footprint(&self, grow: f64) -> Vec<P2> {
        let g = grow.max(0.0);
        match &self.shape {
            Shape::Box { min, max } => vec![
                P2::new(min[0] - g, min[1] - g),
                P2::new(max[0] + g, min[1] - g),
                P2::new(max[0] + g, max[1] + g),
                P2::new(min[0] - g, max[1] + g),
            ],
            Shape::Cylinder { centre, radius, .. } => {
                let r = (radius + g).max(1e-6);
                let sides = 48.0_f64;
                #[allow(clippy::cast_precision_loss)]
                let corner = r / (std::f64::consts::PI / sides).cos();
                (0..48)
                    .map(|i| {
                        #[allow(clippy::cast_precision_loss)]
                        let a = std::f64::consts::TAU * (i as f64) / sides;
                        P2::new(centre[0] + corner * a.cos(), centre[1] + corner * a.sin())
                    })
                    .collect()
            }
            // A prism's footprint is the box around its profile: the union of every cross-section
            // it has along its axis, which can only keep the tool further out than the profile
            // itself would. The exact test against the profile is [`KeepOut::hit`], and that is
            // the one the check makes; this is the one the planner subtracts.
            Shape::Prism { .. } => {
                let b = self.bounds();
                vec![
                    P2::new(b[0] - g, b[1] - g),
                    P2::new(b[3] + g, b[1] - g),
                    P2::new(b[3] + g, b[4] + g),
                    P2::new(b[0] - g, b[4] + g),
                ]
            }
        }
    }

    /// Whether the tool standing at `at` — its tip — with the given envelope touches this volume,
    /// and how far inside.
    pub fn hit(&self, at: [f64; 3], env: &[Section]) -> Option<Hit> {
        self.hit_padded(at, env, 0.0)
    }

    fn hit_padded(&self, at: [f64; 3], env: &[Section], extra: f64) -> Option<Hit> {
        let margin = self.margin + extra;
        let b = self.bounds();
        let (z0, z1) = (b[2] - margin, b[5] + margin);
        let mut worst: Option<Hit> = None;
        for s in env {
            let (lo, hi) = (at[2] + s.z0, at[2] + s.z1);
            if hi.min(z1) - lo.max(z0) <= 0.0 {
                continue;
            }
            // The volume's own box, first: nothing can be met outside it, and a fixture standing
            // clear of the tool is the common case in a program of ten thousand moves.
            let reach = s.reach() + margin;
            let dx = (b[0] - margin - at[0]).max(at[0] - (b[3] + margin)).max(0.0);
            let dy = (b[1] - margin - at[1]).max(at[1] - (b[4] + margin)).max(0.0);
            if dx * dx + dy * dy > reach * reach {
                continue;
            }
            let into = match &self.shape {
                // A prism is not separable into a footprint and a height: its cross-section at one
                // height has nothing to do with its cross-section at another, which is the whole
                // reason a jaw is declared as a profile. So it is judged section by section, at the
                // heights the profile itself changes shape at.
                Shape::Prism { profile, axis, span } => match prism_hit(profile, *axis, *span, at, s, margin) {
                    Some(v) => v,
                    None => continue,
                },
                _ => {
                    let sideways = margin - self.meet_gap(s, at);
                    if sideways <= 0.0 {
                        continue;
                    }
                    sideways.min(hi.min(z1) - lo.max(z0))
                }
            };
            if worst.as_ref().is_none_or(|w| into > w.into) {
                worst = Some(Hit {
                    into,
                    at: [at[0], at[1], lo.max(z0)],
                    part: s.part,
                    body: s.body,
                });
            }
        }
        worst
    }

    /// How far a section reaching `z` above the tip can be from the volume's own footprint and
    /// still meet it over an operation that cuts between `floor` and `top`, mm: `None` when the
    /// section and the volume cannot meet at any height of that cut.
    ///
    /// This is what the planner inflates the footprint by. It is the same test the check makes,
    /// read over the whole pass rather than at one move, so a region cleared with it cannot leave
    /// a move the check then refuses.
    pub fn reach_over(&self, env: &[Section], floor: f64, top: f64) -> Option<f64> {
        let b = self.bounds();
        let (z0, z1) = (b[2] - self.margin, b[5] + self.margin);
        let mut widest: Option<f64> = None;
        for s in env {
            let (lo, hi) = (floor + s.z0, top + s.z1);
            if hi.min(z1) - lo.max(z0) <= 0.0 {
                continue;
            }
            widest = Some(widest.map_or(s.reach(), |w: f64| w.max(s.reach())));
        }
        widest.map(|r| r + self.margin)
    }

    /// The volume as the job view and the viewport read it: the same numbers the check uses.
    pub fn view(&self) -> CamKeepOutView {
        let b = self.bounds();
        CamKeepOutView {
            name: self.name.clone(),
            kind: match &self.shape {
                Shape::Box { .. } => "box".to_string(),
                Shape::Cylinder { .. } => "cylinder".to_string(),
                Shape::Prism { .. } => "prism".to_string(),
            },
            min: [b[0], b[1], b[2]],
            max: [b[3], b[4], b[5]],
            centre: match &self.shape {
                Shape::Box { .. } | Shape::Prism { .. } => [b[0] + (b[3] - b[0]) / 2.0, b[1] + (b[4] - b[1]) / 2.0],
                Shape::Cylinder { centre, .. } => *centre,
            },
            diameter: match &self.shape {
                Shape::Box { .. } | Shape::Prism { .. } => (b[3] - b[0]).max(b[4] - b[1]),
                Shape::Cylinder { radius, .. } => radius * 2.0,
            },
            z: [b[2], b[5]],
            plate_hole: self.plate_hole.clone(),
            margin: self.margin,
            words: self.words(),
            axis: match &self.shape {
                Shape::Prism { axis, .. } => axis.letter().to_string(),
                _ => String::new(),
            },
            profile: match &self.shape {
                Shape::Prism { profile, .. } => profile.clone(),
                _ => Vec::new(),
            },
            span: match &self.shape {
                Shape::Prism { span, .. } => *span,
                _ => [0.0, 0.0],
            },
        }
    }

    /// The volume in the operator's words, for a finding, a limit or the sheet.
    pub fn words(&self) -> String {
        let b = self.bounds();
        match &self.shape {
            Shape::Box { .. } => format!(
                "`{}` is a box from ({:.2}, {:.2}, {:.2}) to ({:.2}, {:.2}, {:.2}) mm",
                self.name, b[0], b[1], b[2], b[3], b[4], b[5]
            ),
            Shape::Cylinder { radius, .. } => format!(
                "`{}` is a Ø{:.2} mm cylinder at ({:.2}, {:.2}) from z = {:.2} to z = {:.2} mm",
                self.name,
                radius * 2.0,
                b[0] + radius,
                b[1] + radius,
                b[2],
                b[5]
            ),
            Shape::Prism { profile, axis, span } => {
                let (u0, u1) = profile.iter().map(|p| p[0]).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), u| (lo.min(u), hi.max(u)));
                let (v0, v1) = profile.iter().map(|p| p[1]).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)));
                let across = match axis {
                    Axis::Y => format!("x = {u0:.2} to {u1:.2}, z = {v0:.2} to {v1:.2}"),
                    Axis::X => format!("y = {u0:.2} to {u1:.2}, z = {v0:.2} to {v1:.2}"),
                    Axis::Z => format!("x = {u0:.2} to {u1:.2}, y = {v0:.2} to {v1:.2}"),
                };
                format!(
                    "`{}` is a {}-sided prism extruded along {} from {:.2} to {:.2} mm, its profile reaching {across} mm",
                    self.name,
                    profile.len(),
                    axis.letter(),
                    span[0],
                    span[1]
                )
            }
        }
    }
}

/// The box around a prism, mm, `[x0, y0, z0, x1, y1, z1]`.
fn prism_bounds(profile: &[[f64; 2]], axis: Axis, span: [f64; 2]) -> [f64; 6] {
    let (mut u0, mut u1) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut v0, mut v1) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in profile {
        u0 = u0.min(p[0]);
        u1 = u1.max(p[0]);
        v0 = v0.min(p[1]);
        v1 = v1.max(p[1]);
    }
    let (s0, s1) = (span[0].min(span[1]), span[0].max(span[1]));
    match axis {
        Axis::Y => [u0, s0, v0, u1, s1, v1],
        Axis::X => [s0, u0, v0, s1, u1, v1],
        Axis::Z => [u0, v0, s0, u1, v1, s1],
    }
}

/// The profile's cross-section at the profile's own height `v`, as `u` intervals in increasing
/// order: what is solid at that height, read off the polygon by the even-odd rule.
///
/// The half-open test on `v` (`v0 <= v` on one side only) counts a vertex shared by two edges
/// once, which is what keeps the intervals paired when the section passes exactly through a
/// corner of the profile.
fn slab(profile: &[[f64; 2]], v: f64) -> Vec<(f64, f64)> {
    let n = profile.len();
    let mut hits: Vec<f64> = Vec::with_capacity(4);
    for i in 0..n {
        let (a, b) = (profile[i], profile[(i + 1) % n]);
        if (a[1] <= v) != (b[1] <= v) {
            let t = (v - a[1]) / (b[1] - a[1]);
            hits.push(a[0] + (b[0] - a[0]) * t);
        }
    }
    hits.sort_by(f64::total_cmp);
    hits.chunks_exact(2).map(|c| (c[0], c[1])).collect()
}

/// How far `u` is from the solid part of a cross-section, mm: 0 inside an interval.
fn slab_gap(profile: &[[f64; 2]], v: f64, u: f64) -> f64 {
    let mut best = f64::INFINITY;
    for (a, b) in slab(profile, v) {
        let d = if u < a { a - u } else if u > b { u - b } else { 0.0 };
        best = best.min(d);
        if best == 0.0 {
            break;
        }
    }
    best
}

/// How far `(x, y)` is from the prism's cross-section at height `z`, mm: 0 on or inside it.
fn prism_gap(profile: &[[f64; 2]], axis: Axis, span: [f64; 2], x: f64, y: f64, z: f64) -> f64 {
    match axis {
        // A vertical prism: the cross-section is the profile itself, in X and Y.
        Axis::Z => polygon_gap(profile, x, y),
        // A prism lying along Y: at this height the solid is a run of x intervals, each of them
        // spanning the prism's whole length in Y. The tool's disc meets the nearest of them.
        Axis::Y => {
            let dx = slab_gap(profile, z, x);
            let dy = (span[0] - y).max(0.0).max(y - span[1]);
            (dx * dx + dy * dy).sqrt()
        }
        // The same, turned a quarter turn.
        Axis::X => {
            let dy = slab_gap(profile, z, y);
            let dx = (span[0] - x).max(0.0).max(x - span[1]);
            (dx * dx + dy * dy).sqrt()
        }
    }
}

/// How far `(x, y)` is from the closed polygon `profile`, mm: 0 inside it.
fn polygon_gap(profile: &[[f64; 2]], x: f64, y: f64) -> f64 {
    let n = profile.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (profile[i], profile[(i + 1) % n]);
        if (a[1] > y) != (b[1] > y) {
            let t = (y - a[1]) / (b[1] - a[1]);
            if x < a[0] + (b[0] - a[0]) * t {
                inside = !inside;
            }
        }
    }
    if inside {
        return 0.0;
    }
    let mut best = f64::INFINITY;
    for i in 0..n {
        best = best.min(segment_gap(profile[i], profile[(i + 1) % n], x, y));
    }
    best
}

/// How far `(x, y)` is from the segment `a..b`, mm.
fn segment_gap(a: [f64; 2], b: [f64; 2], x: f64, y: f64) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 <= 1e-18 {
        0.0
    } else {
        (((x - a[0]) * dx + (y - a[1]) * dy) / len2).clamp(0.0, 1.0)
    };
    ((x - (a[0] + dx * t)).powi(2) + (y - (a[1] + dy * t)).powi(2)).sqrt()
}

/// How far into a prism one section of the tool reaches, if it does, mm.
///
/// The section is a vertical disc stack; the prism's cross-section changes only at the heights the
/// profile's own vertices sit at, so those heights and the ends of the overlap (plus a midpoint in
/// each span between them) are where the deepest contact can be. Judging the whole stack at the
/// ends alone would walk past a jaw's step: the step *is* the difference between two heights.
fn prism_hit(profile: &[[f64; 2]], axis: Axis, span: [f64; 2], at: [f64; 3], s: &Section, margin: f64) -> Option<f64> {
    let b = prism_bounds(profile, axis, span);
    let (zlo, zhi) = (b[2], b[5]);
    let (lo, hi) = (at[2] + s.z0, at[2] + s.z1);
    let (vlo, vhi) = (lo.max(zlo - margin), hi.min(zhi + margin));
    let vertical = vhi - vlo;
    if vertical <= 0.0 {
        return None;
    }
    // The heights to judge at: the overlap's ends, the profile's own vertex heights inside it, and
    // the middle of each span between them. Outside the prism's own height range the cross-section
    // is taken at the nearest end, which is the margin standing the solid a little taller.
    let mut hs = vec![vlo, vhi];
    if axis != Axis::Z {
        for p in profile {
            if p[1] > vlo && p[1] < vhi {
                hs.push(p[1]);
            }
        }
    }
    hs.sort_by(f64::total_cmp);
    hs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let mut heights: Vec<f64> = Vec::with_capacity(hs.len() * 2 + 2);
    for (i, h) in hs.iter().enumerate() {
        heights.push(h.clamp(zlo, zhi));
        if let Some(next) = hs.get(i + 1) {
            heights.push(((h + next) / 2.0).clamp(zlo, zhi));
        }
    }
    let mut best = 0.0_f64;
    for z in heights {
        let gap = prism_gap(profile, axis, span, at[0], at[1], z);
        let sideways = s.reach() + margin - gap;
        if sideways <= 0.0 {
            continue;
        }
        best = best.max(sideways.min(vertical));
    }
    (best > 0.0).then_some(best)
}

/// The **signed** distance from a point to a rectangle `2·half` centred `(cx, cy)`, mm: positive
/// outside it, negative inside by how far past the nearer face the point stands.
///
/// The Euclidean distance to the nearest point of the rectangle — the corner's diagonal where the
/// point is past both faces, the face itself where it is past one. A disc standing for the
/// rectangle would overstate it by its corner, which is exactly the error the boss's 29.47 mm
/// corner makes against its 20.78 mm flat.
fn rect_point_gap(cx: f64, cy: f64, half: [f64; 2], px: f64, py: f64) -> f64 {
    let dx = (px - cx).abs() - half[0];
    let dy = (py - cy).abs() - half[1];
    if dx > 0.0 || dy > 0.0 {
        dx.max(0.0).hypot(dy.max(0.0))
    } else {
        // Inside on both axes: the nearer face, as a negative distance.
        dx.max(dy)
    }
}

/// The **signed** distance between two axis-aligned rectangles, mm: positive apart, negative where
/// they overlap by how far one has to move to part them.
fn rect_rect_gap(cx: f64, cy: f64, half: [f64; 2], min: [f64; 2], max: [f64; 2]) -> f64 {
    let dx = (min[0] - (cx - half[0])).max((cx + half[0]) - max[0]);
    let dy = (min[1] - (cy - half[1])).max((cy + half[1]) - max[1]);
    if dx > 0.0 || dy > 0.0 {
        dx.max(0.0).hypot(dy.max(0.0))
    } else {
        let ox = (cx + half[0]).min(max[0]) - (cx - half[0]).max(min[0]);
        let oy = (cy + half[1]).min(max[1]) - (cy - half[1]).max(min[1]);
        -ox.min(oy)
    }
}

/// The extra room the tip stands above a keep-out's top when a move is retracted over it, mm:
/// a clearance move that grazes the margin is not a clearance move.
pub const BUMP_MM: f64 = 0.2;

/// How much further out than the check demands the planner keeps the tool, mm.
///
/// A region is a polygon and the offset that turns it into a toolpath is a polygon too: Clipper2
/// rounds to its integer grid and approximates a round corner with chords, so the path it builds
/// "exactly at" the declared margin lands a thousandth of a millimetre inside it at one corner.
/// The check tests the true volume, sees a move that is `0.00 mm` inside and refuses the
/// operation — a plan that satisfies its own arithmetic and fails its own check. So the planner
/// stands this much past the margin: far past the rounding, invisible in a pocket, and it means
/// "planned clear" and "checked clear" are the same sentence.
pub const PLAN_SLOP_MM: f64 = 0.05;

/// Resolve the setup's declared volumes into the job's frame.
///
/// `bodies` answers a body's own box in the **model**, for a volume that names a design body:
/// the operator who has modelled the clamp does not model it twice. It is a closure rather than a
/// list of bodies so this module needs nothing of the document.
///
/// `role` is what the whole list is for: the keep-outs the planner routes around, or the fixtures
/// the check sweeps against. The algebra is shared because the two ask the identical geometric
/// question of a move — does the tool touch this — and answering it twice would be two answers.
///
/// Every refusal names the volume and the field, because the operator is going to fix exactly
/// that one: a volume with no name has nothing a finding could call it, two with the same name are
/// two different crashes with one word, and a box whose corners are the wrong way round is a
/// declaration that would keep the tool out of nothing at all.
pub fn resolve(
    specs: &[CamKeepOut],
    stock: [f64; 3],
    model_to_stock: &dyn Fn([f64; 3]) -> [f64; 3],
    body_box: &dyn Fn(&str) -> Option<([f64; 3], [f64; 3])>,
    plate_holes: &[crate::cmd::cam_verify::Hole],
    role: Role,
) -> Result<Vec<KeepOut>, String> {
    let word = role.word();
    let mut out: Vec<KeepOut> = Vec::with_capacity(specs.len());
    for (i, k) in specs.iter().enumerate() {
        let name = k.name.trim().to_string();
        if name.is_empty() {
            return Err(format!(
                "keepouts[{i}] has no name: a keep-out is what a finding, the setup sheet and the viewport call it, so give it one (`rear clamp`, `fixture plate`, `chuck`)"
            ));
        }
        if out.iter().any(|o| o.name.eq_ignore_ascii_case(&name)) {
            return Err(format!(
                "two {word}s are called `{name}`: a finding names the one a move entered, so each needs its own name"
            ));
        }
        let margin = if k.margin.is_finite() { k.margin } else { 0.0 };
        if margin < 0.0 {
            return Err(format!("{word} `{name}`: margin is the clearance held around the volume in mm, so it cannot be negative"));
        }
        // A clamp stands in a tapped hole of the plate, and the plate's own table already says
        // where that hole is. So a volume that names a hole takes its axis from the plate —
        // never from a number retyped off a picture — and the same id is what tells the check the
        // hole is occupied (see [`KeepOut::plate_hole`]).
        let plate_hole = k.plate_hole.trim().to_string();
        // A clamp bolted into a hole is a cylinder; a volume that names a hole and no shape is
        // read as one rather than as the box that a shapeless volume otherwise means. A profile
        // with no `kind` is a prism for the same reason: nobody draws a polygon to mean a box.
        let kind = if !plate_hole.is_empty() && k.kind.trim().is_empty() {
            "cylinder".to_string()
        } else if k.kind.trim().is_empty() && !k.profile.is_empty() {
            "prism".to_string()
        } else {
            k.kind_of()
        };
        if !plate_hole.is_empty() && kind != "cylinder" {
            return Err(format!(
                "{word} `{name}` is bolted into the plate hole `{plate_hole}` and is declared as a `{kind}`: a clamp in a hole is a vertical cylinder standing on that hole, so give `kind: \"cylinder\"` with `diameter` and `z` — the hole supplies the centre"
            ));
        }
        let anchored = if plate_hole.is_empty() {
            None
        } else {
            let Some(hole) = plate_holes.iter().find(|h| h.id.eq_ignore_ascii_case(&plate_hole)) else {
                return Err(match plate_holes.len() {
                    0 => format!(
                        "{word} `{name}` names the plate hole `{plate_hole}`, and this machine's profile publishes no measured bed holes: give the clamp's `centre` [x, y] instead"
                    ),
                    _ => format!(
                        "{word} `{name}` names the plate hole `{plate_hole}`, which is not on this plate: its holes are {}",
                        plate_holes.iter().map(|h| h.id.as_str()).collect::<Vec<_>>().join(", ")
                    ),
                });
            };
            if !k.diameter.is_finite() || k.diameter <= 0.0 {
                return Err(format!(
                    "{word} `{name}` is bolted at `{plate_hole}` (Ø{:.2} mm) and states no `diameter`: how wide is the clamp's body — the strap, the step block, whatever stands there — so the tool is kept out of the whole of it?",
                    hole.d
                ));
            }
            if !k.z[0].is_finite() || !k.z[1].is_finite() || k.z[1] <= k.z[0] {
                return Err(format!(
                    "{word} `{name}` is bolted at `{plate_hole}` and its `z` is {:.2}..{:.2} mm: give the clamp's bottom and top, so the check knows what height of tool meets it",
                    k.z[0], k.z[1]
                ));
            }
            let stated = k.centre[0] != 0.0 || k.centre[1] != 0.0;
            if stated && ((k.centre[0] - hole.x).powi(2) + (k.centre[1] - hole.y).powi(2)).sqrt() > 0.05 {
                return Err(format!(
                    "{word} `{name}` is bolted at `{plate_hole}` ({:.2}, {:.2}) and also gives a `centre` of ({:.2}, {:.2}): the hole is where the plate says the clamp is, so drop `centre` (or name the hole you meant)",
                    hole.x, hole.y, k.centre[0], k.centre[1]
                ));
            }
            Some([hole.x, hole.y])
        };
        let shape = match kind.as_str() {
            "box" => {
                if k.min.iter().chain(k.max.iter()).any(|v| !v.is_finite()) {
                    return Err(format!("{word} `{name}`: a box's `min` and `max` must be six numbers of millimetres"));
                }
                for (axis, i) in [("X", 0), ("Y", 1), ("Z", 2)] {
                    if k.min[i] > k.max[i] {
                        return Err(format!(
                            "{word} `{name}`: `min[{i}]` is {:.2} mm on {axis} and `max[{i}]` is {:.2} mm, so the box is inside out — give the lower corner in `min` and the upper one in `max`",
                            k.min[i], k.max[i]
                        ));
                    }
                }
                // A box with any side of no length encloses nothing: a flat plate is not a volume
                // the tool can be kept out of, and a `min`/`max` pair that repeats one axis is
                // almost always a mistyped corner rather than a wall of zero thickness. Any axis,
                // not the widest one — the widest is fine on a box that is thin in one direction.
                if [0usize, 1, 2].iter().any(|&i| (k.max[i] - k.min[i]).abs() < 1e-9) {
                    return Err(format!(
                        "{word} `{name}` covers no volume at all: give the box's two corners in `min` and `max` (`[x, y, z]` mm, in the job's own frame), or name a `body` of the design that is the fixture"
                    ));
                }
                let (lo, hi) = ([k.min[0], k.min[1], k.min[2]], [k.max[0], k.max[1], k.max[2]]);
                Shape::Box { min: lo, max: hi }
            }
            "cylinder" => {
                if !k.diameter.is_finite() || k.diameter <= 0.0 {
                    return Err(format!("{word} `{name}`: `diameter` is the cylinder's outside diameter in mm, so it must be positive"));
                }
                if !k.centre[0].is_finite() || !k.centre[1].is_finite() || !k.z[0].is_finite() || !k.z[1].is_finite() {
                    return Err(format!("{word} `{name}`: a cylinder needs `centre` [x, y] and `z` [bottom, top] in millimetres"));
                }
                if k.z[0] > k.z[1] {
                    return Err(format!(
                        "{word} `{name}`: `z[0]` is {:.2} mm and `z[1]` is {:.2} mm, so the cylinder is inside out — give its bottom first",
                        k.z[0], k.z[1]
                    ));
                }
                Shape::Cylinder { centre: anchored.unwrap_or(k.centre), radius: k.diameter / 2.0, z: k.z }
            }
            "prism" => {
                let Some(axis) = Axis::parse(&k.axis) else {
                    return Err(format!(
                        "{word} `{name}`: `{}` is not an extrusion axis — a prism is drawn in the two axes it is *not* extruded along, so give `axis` as `x`, `y` or `z` (`y` is a vise jaw, which runs front to back)",
                        k.axis.trim()
                    ));
                };
                if k.profile.len() < 3 {
                    return Err(format!(
                        "{word} `{name}`: a prism's `profile` is a closed polygon of at least three `[u, v]` points — {} given. For a `y` prism the pairs are `[x, z]`, for a `z` prism `[x, y]` and for an `x` prism `[y, z]`, mm in the job's frame",
                        k.profile.len()
                    ));
                }
                if k.profile.iter().any(|p| !p[0].is_finite() || !p[1].is_finite()) {
                    return Err(format!("{word} `{name}`: every `profile` point must be two finite numbers of millimetres"));
                }
                if !k.span[0].is_finite() || !k.span[1].is_finite() || (k.span[1] - k.span[0]).abs() < 1e-9 {
                    return Err(format!(
                        "{word} `{name}`: a prism's `span` is how far it reaches along {} — give its two ends in mm (a span of no length encloses no volume)",
                        axis.letter()
                    ));
                }
                Shape::Prism { profile: k.profile.clone(), axis, span: [k.span[0].min(k.span[1]), k.span[0].max(k.span[1])] }
            }
            "body" => {
                let want = k.body.trim();
                if want.is_empty() {
                    return Err(format!(
                        "{word} `{name}`: kind `body` names a body of the design that is the fixture, so give `body`"
                    ));
                }
                let Some((min, max)) = body_box(want) else {
                    return Err(format!(
                        "{word} `{name}` names the body `{want}`, and the design has no body by that name"
                    ));
                };
                let lo = model_to_stock(min);
                let hi = model_to_stock(max);
                Shape::Box {
                    min: [lo[0].min(hi[0]), lo[1].min(hi[1]), lo[2].min(hi[2])],
                    max: [lo[0].max(hi[0]), lo[1].max(hi[1]), lo[2].max(hi[2])],
                }
            }
            other => {
                return Err(format!(
                    "{word} `{name}`: `{other}` is not a shape this build knows — use `box` (`min`/`max`), `cylinder` (`centre`/`diameter`/`z`), `prism` (a `profile` polygon extruded along `axis` over `span`, which is how a vise jaw or a clamp strap is declared) or `body` (a design body that is the fixture)"
                ));
            }
        };
        // A volume that touches the blank's own footprint and stands taller than it is a clamp
        // over the work, which is exactly what a keep-out is for; a volume that covers the whole
        // blank is a setup that cannot be cut, and saying so here is better than a plan that
        // refuses every operation for its own reason.
        let k = KeepOut { name, shape, role, plate_hole, margin };
        if let Some(hint) = off_the_blank(&k, stock) {
            return Err(hint);
        }
        out.push(k);
    }
    Ok(out)
}

/// A refusal for a keep-out that covers the whole blank, or `None` for one that leaves room.
///
/// A box around the entire blank, or a cylinder wider than it and standing over it, is not a
/// clamp — it is a fixture the part is inside, and no program can cut the part without entering
/// it. Refusing it at the point it is declared is one sentence; leaving it to every operation is
/// the same sentence a dozen times, or worse, a plan that quietly cuts nothing.
fn off_the_blank(k: &KeepOut, stock: [f64; 3]) -> Option<String> {
    let b = k.bounds();
    let m = k.margin.max(0.0);
    let covers_xy = b[0] - m <= -stock[0] / 2.0 && b[3] + m >= stock[0] / 2.0 && b[1] - m <= -stock[1] / 2.0 && b[4] + m >= stock[1] / 2.0;
    let covers_z = b[2] - m <= -stock[2] && b[5] + m >= 0.0;
    (covers_xy && covers_z).then(|| {
        format!(
            "{} `{}` covers the whole blank: nothing can be cut without the tool entering it. Declare the clamp's own corner, not the fixture the part sits in",
            k.role.word(),
            k.name
        )
    })
}

/// Walk a straight move and report the worst place it enters one of `keepouts`.
///
/// The envelope is a stack of discs swept along the move: each sample stands the tool at one point
/// of the line and asks every keep-out whether that stack touches it. Both ends are always
/// sampled, so a move shorter than one step is still judged at its own ends.
pub fn sweep_hit(keepouts: &[KeepOut], from: [f64; 3], to: [f64; 3], env: &[Section]) -> Option<(usize, Hit)> {
    sweep_chord(keepouts, from, to, env, 0.0)
}

/// An arc chord needs both its radial error and enough extra margin to
/// cover the distance from any point to its nearest sweep sample.
pub(super) fn sweep_chord(
    keepouts: &[KeepOut], from: [f64; 3], to: [f64; 3], env: &[Section], arc_pad: f64,
) -> Option<(usize, Hit)> {
    if keepouts.is_empty() {
        return None;
    }
    let len = ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2) + (to[2] - from[2]).powi(2)).sqrt();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let steps = if arc_pad > 0.0 {
        ((len / 0.04).ceil() as usize).clamp(MIN_SAMPLES, MAX_SAMPLES)
    } else {
        ((len / SAMPLE_MM).ceil() as usize).clamp(MIN_SAMPLES, MAX_SAMPLES)
    };
    #[allow(clippy::cast_precision_loss)]
    let pad = if arc_pad > 0.0 { arc_pad + len / (2.0 * steps as f64) } else { 0.0 };
    let mut worst: Option<(usize, Hit)> = None;
    for i in 0..=steps {
        #[allow(clippy::cast_precision_loss)]
        let t = i as f64 / steps as f64;
        let at = [from[0] + (to[0] - from[0]) * t, from[1] + (to[1] - from[1]) * t, from[2] + (to[2] - from[2]) * t];
        for (k, keep) in keepouts.iter().enumerate() {
            let hit = if pad == 0.0 { keep.hit(at, env) } else { keep.hit_padded(at, env, pad) };
            if let Some(hit) = hit
                && worst.as_ref().is_none_or(|(_, w)| hit.into > w.into)
            {
                worst = Some((k, hit));
            }
        }
    }
    worst
}

/// Cut every keep-out's footprint out of an area-clearing operation's `region`, so the cutter is
/// routed around it rather than through it.
///
/// `grow` is [`KeepOut::reach_over`] less the cutter's own radius: the planner keeps the cutter's
/// *disc* inside the region, so the axis has to stand that much further out for the wider parts of
/// the tool to clear the volume by the margin it was declared with.
///
/// Returns the region and the keep-outs that were actually cut out of it — empty when none of them
/// can be met at this cut's heights, which is the "a keep-out outside the stock does nothing" case.
pub fn clip(region: &Region, keepouts: &[KeepOut], env: &[Section], floor: f64, cutter_radius: f64) -> Result<(Region, Vec<String>), String> {
    let mut out = region.clone();
    let mut took: Vec<String> = Vec::new();
    for k in keepouts {
        let Some(reach) = k.reach_over(env, floor, 0.0) else { continue };
        // The check demands `reach` from the volume's footprint; the planner keeps
        // [`PLAN_SLOP_MM`] more, because the offset that turns this boundary into a toolpath
        // rounds to its own grid and lands a thousandth inside the margin at a corner.
        let grow = (reach + PLAN_SLOP_MM - cutter_radius).max(0.0);
        // A footprint that misses the region's box entirely cannot change it.
        let loop_ = k.footprint(grow);
        let Some(b) = region.bounds() else { continue };
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &loop_ {
            x0 = x0.min(p.x);
            y0 = y0.min(p.y);
            x1 = x1.max(p.x);
            y1 = y1.max(p.y);
        }
        if x1 < b.min.x || x0 > b.max.x || y1 < b.min.y || y0 > b.max.y {
            continue;
        }
        let blocked = Region::new(vec![loop_]);
        out = out
            .difference(&blocked)
            .map_err(|e| format!("the keep-out `{}` could not be cut out of the region: {e}", k.name))?;
        if std::env::var_os("SOLIDCRAFT_KEEPOUT_TRACE").is_some() {
            let ob = out.bounds();
            let nb = ob.map_or_else(|| "none".to_string(), |b| format!("x {:.4}..{:.4} y {:.4}..{:.4}", b.min.x, b.max.x, b.min.y, b.max.y));
            eprintln!(
                "TRACE clip `{}`: margin {:.3} reach {:.4} grow {:.4} footprint x {:.4}..{:.4} y {:.4}..{:.4}; region now {nb} area {:.3} loops {}",
                k.name,
                k.margin,
                reach,
                grow,
                x0,
                x1,
                y0,
                y1,
                out.area().abs(),
                out.loops().len()
            );
        }
        took.push(k.name.clone());
    }
    Ok((out, took))
}

/// Cover a helix by chords. Inflate by the actual sagitta plus half the
/// sampling interval so even a thin obstruction between samples is seen.
fn segment_hit(keepouts: &[KeepOut], from: [f64; 3], seg: &Segment, env: &[Section]) -> Option<(usize, Hit)> {
    let to = seg.to();
    let Segment::Arc { arc, .. } = seg else {
        return sweep_hit(keepouts, from, to, env);
    };
    if keepouts.is_empty() {
        return None;
    }
    let [cx, cy] = arc.center;
    let radius = (from[0] - cx).hypot(from[1] - cy);
    let start = (from[1] - cy).atan2(from[0] - cx);
    let end = (to[1] - cy).atan2(to[0] - cx);
    let sign = if arc.clockwise { -1.0 } else { 1.0 };
    let mut sweep = ((end - start) * sign).rem_euclid(std::f64::consts::TAU);
    if (from[0] - to[0]).hypot(from[1] - to[1]) < 1e-8 || sweep == 0.0 {
        sweep = std::f64::consts::TAU;
    }
    let dz = to[2] - from[2];
    let length = (sweep * radius).hypot(dz);
    if !length.is_finite() || !sweep.is_finite() || radius <= 1e-9 {
        return Some((
            0,
            Hit {
                into: PLAN_SLOP_MM,
                at: from,
                part: Part::Flute,
                body: None,
            },
        ));
    }
    let n = (length / 0.08).ceil().clamp(4.0, 16384.0) as u32;
    let step = sweep / f64::from(n);
    let sagitta = radius * (1.0 - (step / 2.0).cos());
    let error = (radius - (to[0] - cx).hypot(to[1] - cy)).abs();
    let mut padded = keepouts.to_vec();
    for k in &mut padded {
        k.margin += error + sagitta + length / (4.0 * f64::from(n)) + 0.005;
    }
    let mut prev = from;
    for i in 1..=n {
        let t = f64::from(i) / f64::from(n);
        let a = start + sign * sweep * t;
        let p = if i == n {
            to
        } else {
            [cx + radius * a.cos(), cy + radius * a.sin(), from[2] + dz * t]
        };
        if let Some(hit) = sweep_hit(&padded, prev, p, env) {
            return Some(hit);
        }
        prev = p;
    }
    None
}

/// Route one operation's moves around the keep-outs, in place.
///
/// A **rapid** that would cross a volume is retracted over it: the tool lifts to clear the top of
/// the volume, crosses at that height, and comes down on the far side. A **cut** that would enter
/// one cannot be lifted — the cut is the reason the move exists — and is returned as an error
/// naming the keep-out and the operation, because silently dropping it would post a program with a
/// hole in it and call that success.
///
/// Returns how many moves were retracted, for the operation's own words.
///
/// The **first** segment of an operation is judged at the point it ends: the toolpath records the
/// endpoint of every move and not where the tool was before it, and the move before it belongs to
/// another operation. That is the deepest point of the approach anyway (the planner retracts to
/// clearance between operations), and the check, which is given both ends of every move, is the
/// authority on the program as posted.
///
/// `air_z` is the top of the blank: a move **entirely at or above** it is not cutting anything, so
/// it is lifted over a volume exactly as a rapid is. The approach to a face is a feed in air, and
/// refusing it because it passes over a clamp would refuse every job with a clamp on the table —
/// while a feed that dips below the top is cutting, and a cut into steel is refused.
pub fn route(op: &mut Operation, keepouts: &[KeepOut], env: &[Section], z_ceiling: f64, air_z: f64) -> Result<usize, String> {
    if keepouts.is_empty() || op.segments.is_empty() {
        return Ok(0);
    }
    let mut out: Vec<Segment> = Vec::with_capacity(op.segments.len());
    let mut from = op.segments.first().map_or([0.0; 3], |s| s.to());
    let mut lifted = 0usize;
    for (index, seg) in op.segments.iter().enumerate() {
        let to = seg.to();
        let hit = segment_hit(keepouts, from, seg, env);
        let in_air = from[2].min(to[2]) >= air_z - 1e-9;
        // A rapid is never cutting, so it is always retracted; a feed is retracted only while it is in
        // the air, and refused once it dips below the top into material.
        let liftable = hit.is_some() && (matches!(seg, Segment::Rapid { .. }) || in_air);
        match (seg, hit) {
            (Segment::Rapid { .. } | Segment::Feed { .. }, Some((k, _))) if liftable => {
                let keep = &keepouts[k];
                let z = from[2].max(to[2]).max(keep.z_clear());
                if z > z_ceiling {
                    return Err(format!(
                        "`{}` would have to lift to Z = {:+.2} mm above the stock top to cross `{}`, past the {:.1} mm the spindle has above the work: move the keep-out, or cut this operation in a region that leaves it out",
                        op.id,
                        z,
                        keep.name,
                        z_ceiling
                    ));
                }
                // Straight up (if it is not already there), across and down again. The first leg
                // is what the operator would do by hand, and the last lands exactly where the
                // segment said it was going — in the segment's own kind, so an approach in air is
                // still an approach.
                if (from[2] - z).abs() > 1e-9 {
                    out.push(Segment::Rapid { to: [from[0], from[1], z] });
                }
                out.push(Segment::Rapid { to: [to[0], to[1], z] });
                out.push(match seg {
                    Segment::Feed { feed, .. } => Segment::Feed { to, feed: *feed, air_reentry: false },
                    _ => Segment::Rapid { to },
                });
                lifted += 1;
            }
            (Segment::Rapid { .. } | Segment::Feed { .. }, None) => out.push(seg.clone()),
            (_, Some((k, h))) => {
                if std::env::var_os("SOLIDCRAFT_KEEPOUT_TRACE").is_some() {
                    let b = keepouts[k].bounds();
                    eprintln!(
                        "TRACE route `{}` refused: {} segments; keep-out `{}` raw x {:.3}..{:.3} y {:.3}..{:.3} z {:.3}..{:.3} margin {:.3}",
                        op.id,
                        op.segments.len(),
                        keepouts[k].name,
                        b[0],
                        b[3],
                        b[1],
                        b[4],
                        b[2],
                        b[5],
                        keepouts[k].margin
                    );
                    let lo = index.saturating_sub(6);
                    let hi = (index + 7).min(op.segments.len());
                    for j in lo..hi {
                        if let Some(s) = op.segments.get(j) {
                            let t = s.to();
                            let p = if j > 0 { op.segments[j - 1].to() } else { t };
                            let spec = match s {
                                Segment::Rapid { .. } => "rapid",
                                Segment::Feed { .. } => "feed",
                                Segment::Arc { .. } => "arc",
                            };
                            let mark = if j == index { " <-- HIT" } else { "" };
                            eprintln!(
                                "  [{j}] {spec} ({:.4}, {:.4}, {:.4}) -> ({:.4}, {:.4}, {:.4}) len {:.4}{mark}",
                                p[0],
                                p[1],
                                p[2],
                                t[0],
                                t[1],
                                t[2],
                                ((t[0] - p[0]).powi(2) + (t[1] - p[1]).powi(2) + (t[2] - p[2]).powi(2)).sqrt()
                            );
                        }
                    }
                    eprintln!("  hit into {:.4} at ({:.4}, {:.4}, {:.4}) part {:?} body {:?}", h.into, h.at[0], h.at[1], h.at[2], h.part, h.body);
                }
                return Err(format!(
                    "the keep-out `{}` is in the way of `{}`: the cut has to pass {:.2} mm inside it at ({:.2}, {:.2}, {:.2}) mm. Cut this operation in a region that leaves the keep-out out, or move the keep-out — this operation is refused rather than cut around, so no part of it is silently skipped",
                    keepouts[k].name, op.id, h.into, h.at[0], h.at[1], h.at[2]
                ));
            }
            (_, None) => out.push(seg.clone()),
        }
        from = to;
    }
    op.segments = out;
    Ok(lifted)
}

/// The program-side test: the first move of `op` that enters a keep-out, with the volume's index.
///
/// Used after routing, so a move the planner could not clear is refused by name instead of
/// reaching the check as a surprise.
pub fn first_hit(op: &Operation, keepouts: &[KeepOut], env: &[Section]) -> Option<(usize, usize, Hit)> {
    let mut from = op.segments.first().map_or([0.0; 3], |s| s.to());
    for (i, seg) in op.segments.iter().enumerate() {
        let to = seg.to();
        if let Some((k, hit)) = segment_hit(keepouts, from, seg, env) {
            return Some((i, k, hit));
        }
        from = to;
    }
    None
}

/// The setup form of a keep-out — the document's own type — from a command's spec.
///
/// The document keeps the declaration, not the resolved volume: a keep-out that names a body has
/// to follow that body when the design changes, so the box is worked out every time the job is
/// planned ([`resolve`]).
pub fn of_spec(s: &crate::schema::cam::CamKeepOutSpec) -> CamKeepOut {
    CamKeepOut {
        name: s.name.clone(),
        kind: s.kind.clone(),
        min: s.min.unwrap_or_default(),
        max: s.max.unwrap_or_default(),
        centre: s.centre.unwrap_or([0.0; 2]),
        diameter: s.diameter.unwrap_or(0.0),
        z: s.z.unwrap_or([0.0; 2]),
        body: s.body.clone().unwrap_or_default(),
        plate_hole: s.plate_hole.clone().unwrap_or_default(),
        margin: s.margin,
        profile: s.profile.clone().unwrap_or_default(),
        axis: s.axis.clone().unwrap_or_default(),
        span: s.span.unwrap_or([0.0; 2]),
    }
}

/// `cam.keepout.set`: the job's whole keep-out list, replanned against it.
///
/// The list is set in one go, like the rack: adding, moving and removing a clamp are one edit, and
/// every operation is planned again around the volumes that now stand on the table. Setting an
/// empty list is how a clamp is taken off — and a job with no keep-outs posts the program it posted
/// before, to the byte.
fn set(s: &mut Session, p: &Value) -> CrateResult<Value> {
    const CMD: &str = "cam.keepout.set";
    let q: CamKeepOutSetParams = super::cam::parse(CMD, p)?;
    super::cam::ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other(
            "there is no CAM job to give keep-outs to: run `cam.job.create` first, with the face to machine selected".to_string(),
        ));
    };
    let mut setup = job.setup.clone();
    setup.keepouts = q.keepouts.iter().map(of_spec).collect();
    // Planned before anything is written: a keep-out the plan cannot route around — or one that
    // covers the whole blank — leaves the job exactly as it was, so a mistyped corner cannot empty
    // the panel's toolpaths on its way to an error message.
    let job = super::cam::plan_setup(s, &setup, None, CMD)?;
    s.cam = Some(job);
    super::cam::job_changed(s);
    super::cam::write_setup(s);
    super::cam::job_value(s)
}

/// `cam.fixture.set`: the solids that really stand on the table, as the setup declares them.
///
/// A different list from the keep-outs, because it answers a different question. A keep-out is a
/// volume the *planner* is told to stay out of; a fixture is what the **check** sweeps the whole
/// tool against — the vise jaws, the parallels, the clamp straps — so a program that cuts into one
/// is refused at the block that does it rather than posted because the shock of hitting it would
/// have been a surprise.
///
/// The list is set whole, like the rack and the keep-outs: adding a jaw, moving a parallel and
/// removing a clamp are one edit. An empty list clears them, and a job with no fixtures checks and
/// posts exactly the program it checked and posted before, byte for byte.
fn set_fixtures(s: &mut Session, p: &Value) -> CrateResult<Value> {
    const CMD: &str = "cam.fixture.set";
    let q: CamFixtureSetParams = super::cam::parse(CMD, p)?;
    super::cam::ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other(
            "there is no CAM job to give fixtures to: run `cam.job.create` first, with the face to machine selected".to_string(),
        ));
    };
    let mut setup = job.setup.clone();
    setup.fixtures = q.fixtures.iter().map(of_spec).collect();
    // Resolved before anything is written, so a fixture the design does not have — or one that
    // covers the whole blank — leaves the job exactly as it was.
    let job = super::cam::plan_setup(s, &setup, None, CMD)?;
    s.cam = Some(job);
    super::cam::job_changed(s);
    super::cam::write_setup(s);
    super::cam::job_value(s)
}

/// The commands of the keep-outs and the fixtures.
pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("cam.keepout.set", "Set Keep-Outs", crate::checked!("cam.keepout.set", set))
        .at("MANUFACTURE", "SETUP")
        .icon("boundary")
        .contract(&SET_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "keepouts: [{name: the operator's words (`rear clamp`, `fixture plate`, `chuck`), kind?: box (default) | cylinder | \
             prism | body, min?/max?: a box's two corners [x, y, z] mm, centre?/diameter?/z?: a cylinder's axis, width and bottom/top, \
             profile?/axis?/span?: a prism's closed `[u, v]` polygon, the axis it is extruded along (`x`, `y` or `z`) and its ends \
             along that axis — how a vise jaw's L or a clamp strap's step is declared, body?: the design body that is the fixture \
             (whose own box becomes the volume), plate_hole?: the plate hole id it is bolted into (`Q6`) — \
             the hole supplies the cylinder's centre and stops `cam.verify` asking whether that hole holds a clamp, \
             margin?: the clearance held \
             around it in mm (default 1)}, …] → replaces the job's whole keep-out list and plans every operation again around \
             it: an area-clearing operation is routed around a volume, a rapid that would cross one is retracted over its \
             top, and an operation whose cut has to enter one is refused naming it; an empty list clears them (a job with \
             none posts the program it posted before, byte for byte); refuses a keep-out with no name, two with one name, \
             a box inside out, a prism with fewer than three profile points, a body the design does not have, a hole the plate \
             does not have, and one that covers the whole blank",
        ),
    CommandSpec::new("cam.fixture.set", "Set Fixtures", crate::checked!("cam.fixture.set", set_fixtures))
        .at("MANUFACTURE", "SETUP")
        .icon("contact_sets")
        .contract(&FIXTURE_CONTRACT)
        .output(output_schema_for::<CamJobResult>)
        .params(
            "fixtures: [{name: the operator's words (`vise jaw`, `fixed jaw`, `parallel`, `rear clamp`), kind?: box (default) | \
             cylinder | prism | body, min?/max?, centre?/diameter?/z?, profile?/axis?/span?, body?, plate_hole?, margin?} , …] → \
             the solids that really stand on the table, declared whole. Unlike a keep-out — a volume the *planner* routes \
             around — a fixture is what `cam.verify` sweeps the **whole tool stack** against: the tip, the flutes, the shank \
             above them and the collet and holder above that, as one composite. A move whose holder meets a declared vise jaw \
             is refused at the block that does it, with the fixture's name, the part of the tool that hit it and the line of \
             the posted program — `line 2147, collet & holder vs. vise jaw at Z −3.2`; an empty list clears them, and a job \
             that declares none checks and posts byte for byte what it did before",
        ),
];

const SET_CONTRACT: TypedContract<CamKeepOutSetParams> = TypedContract::new();
const FIXTURE_CONTRACT: TypedContract<CamFixtureSetParams> = TypedContract::new();

#[cfg(test)]
#[path = "cam_keepout_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;