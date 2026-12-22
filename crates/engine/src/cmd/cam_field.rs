//! The simulated stock: a height field over the top of the stock, and the swept-disc cut that
//! lowers it.
//!
//! `cam.sim.*` reports this field to a caller and the Manufacture viewport draws it, so both
//! read one implementation: the checksum `cam.sim.run` returns is a checksum of the field the
//! window draws at that time, at the cell size the caller asked for (the window draws at
//! [`FIELD_CELL_MM`]).
//!
//! The frame is the CAM frame of `cam_core`: X and Y are centred on the stock, Z = 0 at its top
//! and cutting is negative. A cell holds how far its material has been cut down from the top,
//! never more than the stock is thick.

use crate::cmd::cam_mesh::CellRect;
use fearless_simd::{Level, dispatch, prelude::*};
use rustc_hash::FxHashMap;

/// Cells across the longer side of the field the viewport draws.
pub const FIELD_SIDE: usize = 220;
/// No drawn cell is bigger than this, in millimetres, so the edge of a cut is as smooth as the
/// resolution the view can afford rather than as coarse as the stock is big.
pub const FIELD_CELL_MM: f64 = 0.10;
/// The cell size `cam.sim.reset` builds when the caller names none, mm: a third of the default
/// 3.175 mm cutter, fine enough to resolve a wall and coarse enough to answer at once.
pub const DEFAULT_CELL_MM: f64 = 0.15;
/// The most cells a field may hold. A field carries two numbers per cell (the cut depth and how
/// much of the cell the cutter's rim reached), so this is 24 MB: enough for a 0.15 mm field over
/// a 180 mm square stock, and a refusal rather than an allocation when asked for more.
pub const MAX_CELLS: usize = 1_500_000;
/// The depth a cell's checksum is computed at, mm: a tenth of a micron, so a field's checksum does
/// not depend on the last bit of a `hypot` that differs between two machines.
const CHECKSUM_MM: f64 = 1e-4;

/// How long a piece of a move is cut in, mm: a quarter of the cutter's diameter and never more
/// than a quarter of a millimetre, which is Kiri:Moto's `rezstep = min(tool.maxDiameter(), 1) / 4`
/// (`src/kiri/mode/cam/work/anim-3d.js`).
///
/// A move cut whole would take its material off at once and the picture would jump a segment at a
/// time; cut in pieces this long, the material comes off where the cutter has actually been. The
/// pieces are also cheap: a piece's box is the width of the cutter and a step long, so cutting a
/// move in pieces costs less than cutting its whole bounding box in one go.
pub fn rezstep(radius: f64) -> f64 {
    let diameter = (2.0 * radius).max(1e-3);
    (diameter.min(1.0) / 4.0).max(1e-3)
}

/// One straight run of the tool, timed, as the simulator plays it.
#[derive(Clone, Copy, Debug)]
pub struct Move {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub rapid: bool,
    pub t0: f64,
    pub t1: f64,
    /// The radius of the cutter that makes this move, mm.
    ///
    /// Per move rather than per field: a job whose roughing pass is a 6 mm cutter and whose
    /// finishing pass is a 1 mm one sweeps a different disc for each, and a field built for the
    /// wide one would cut the finish pass too wide.
    pub radius: f64,
    /// The **shape of the cutter's cutting end**: a flat cylinder ([`Tip::Flat`], every cutter
    /// that is not a cone or a ball), a cone (a V-bit, a chamfer mill, an engraving bit) or a
    /// ball nose.
    ///
    /// The same outline the planner offsets by and the verifier sweeps is the one the simulator
    /// removes material with — `half_width(z) = tip_radius + z·tan(α/2)` for a cone, and
    /// `r − sqrt(r² − off²)` of rise for a ball — so a V-carve's or a deburr's mesh shows the
    /// sloped walls the plan really cuts instead of a uniform trench of the bit's waist. One
    /// shape, three consumers.
    pub tip: Tip,
}

/// The shape of a cutter's cutting end, as every consumer of a [`Move`] reads it.
///
/// Three shapes, one question: how far **above** its lowest point does the cutter's surface stand
/// `off` mm from its axis. [`Tip::rise`] is that one answer, and [`Tip::depth_at`] turns it into
/// the depth a cell is cut to; a cylinder answers 0 (a flat bottom), a cone answers the flank's
/// slope, a ball answers `r − sqrt(r² − off²)`. The simulator cuts with it and the verifier judges
/// with it, so neither can see a shape the other does not.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Tip {
    /// A flat-ended cutter: the whole disc reaches the move's Z.
    #[default]
    Flat,
    /// A cone: a V-bit, a chamfer mill, an engraving bit.
    Cone(Cone),
    /// A ball nose: a hemisphere of [`Ball::radius`].
    Ball(Ball),
    /// A bull nose (corner-radius end mill): flat bottom `flat_radius` + toroidal `corner_radius`.
    Bull(Bull),
}

impl Tip {
    /// The shape of a tool, or [`Tip::Flat`] for one whose cutting end is a cylinder.
    pub fn of(tool: &cam_core::Tool) -> Tip {
        if let Some(cone) = Cone::of(tool) {
            return Tip::Cone(cone);
        }
        if tool.kind == cam_core::ToolType::Ball
            && let Some(ball) = Ball::new(tool.radius())
        {
            return Tip::Ball(ball);
        }
        if tool.kind == cam_core::ToolType::Bull {
            let r = tool.radius();
            let cr = tool
                .corner_radius
                .filter(|c| c.is_finite() && *c > 0.0)
                .unwrap_or(0.0)
                .clamp(0.0, r.max(0.0));
            if cr > 1e-6 && cr >= r - 1e-6 {
                if let Some(ball) = Ball::new(r) {
                    return Tip::Ball(ball);
                }
            } else if let Some(bull) = Bull::new(r, cr) {
                return Tip::Bull(bull);
            }
        }
        Tip::Flat
    }

    /// How far above its lowest point the cutting end stands `off` mm from its axis, mm.
    pub fn rise(&self, off: f64) -> f64 {
        match self {
            Tip::Flat => 0.0,
            Tip::Cone(c) => c.rise(off),
            Tip::Ball(b) => b.rise(off),
            Tip::Bull(b) => b.rise(off),
        }
    }

    /// The Z the cutting end reaches `off` mm from its axis, when its lowest point is at `tip_z`.
    pub fn z_at(&self, off: f64, tip_z: f64) -> f64 {
        tip_z + self.rise(off)
    }

    /// How deep below the surface the cutting end stands `off` mm from its axis, mm, when its
    /// lowest point is `tip_z` mm below the surface (negative, as every cut is).
    pub fn depth_at(&self, off: f64, tip_z: f64) -> f64 {
        (-self.z_at(off, tip_z)).max(0.0)
    }

    /// Evaluate the same profile as `z_at` on nonnegative offsets. Keep
    /// the two rounding steps in the radicand and the final addition.
    #[inline(always)]
    pub(super) fn z_chunk<S: Simd>(self, simd: S, off: S::f64s, z: S::f64s) -> S::f64s {
        #[inline(always)]
        fn arc<S: Simd>(simd: S, r: f64, t: S::f64s) -> S::f64s {
            let t = t.min_precise(r);
            let square = S::f64s::splat(simd, r * r);
            S::f64s::splat(simd, r) - (square - t * t).max_precise(0.0).sqrt()
        }
        let zero = S::f64s::splat(simd, 0.0);
        let rise = match self {
            Tip::Flat => zero,
            Tip::Ball(b) => arc(simd, b.radius, off),
            Tip::Bull(b) => off.simd_le(b.flat_radius).select(zero, arc(simd, b.corner_radius, off - b.flat_radius)),
            Tip::Cone(c) => ((off - c.tip_radius).max_precise(0.0) * c.cot).min_precise(c.waist_rise),
        };
        z + rise
    }

    /// Whether the shape is a cylinder, whose cut does not depend on the distance from the axis.
    pub fn is_flat(&self) -> bool {
        matches!(self, Tip::Flat)
    }
}

/// A ball nose's hemisphere, as a move sweeps it: the cutting end of a ball mill.
///
/// The rise is the sphere's own: at `off` mm from the axis the surface stands
/// `r − sqrt(r² − off²)` above the ball's lowest point, which is 0 at the axis, `r(1 − √3/2)` at
/// half the radius and `r` at the waist. That curve — not the disc of the cutter's diameter — is
/// what makes a deburr pass leave a rounded bevel instead of a square-bottomed slot, and what
/// stops a shallow ball pass beside a wall being judged as though a flat of the same diameter had
/// been there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ball {
    /// The radius of the ball, mm.
    pub radius: f64,
}

impl Ball {
    /// A ball of `radius` mm, or `None` for a radius that is not one.
    pub fn new(radius: f64) -> Option<Ball> {
        (radius.is_finite() && radius > 0.0).then_some(Ball { radius })
    }

    /// How far above its lowest point the ball stands `off` mm from its axis, mm.
    ///
    /// Past the waist the sphere is gone and the cutter is its own shank; the rise stops at the
    /// radius, which is what keeps a deep pass from being drawn as a full sphere's flank.
    pub fn rise(&self, off: f64) -> f64 {
        let r = self.radius;
        let t = off.abs().min(r);
        r - (r * r - t * t).max(0.0).sqrt()
    }

    /// The radius the ball's surface stands at, `depth` mm above its lowest point: the inverse of
    /// [`Ball::rise`], mm.
    pub fn half_width_at(&self, depth: f64) -> f64 {
        let r = self.radius;
        let d = depth.max(0.0).min(r);
        (2.0 * r * d - d * d).max(0.0).sqrt()
    }

    /// The depth at which the ball's contact patch is `width` mm across, mm: `r − sqrt(r² −
    /// (width/2)²)`, the relation a deburr pass needs to turn a commanded edge break into a Z.
    ///
    /// `None` for a width the ball cannot cut — one wider than its own diameter.
    pub fn depth_for_width(&self, width: f64) -> Option<f64> {
        let half = width / 2.0;
        if !width.is_finite() || width <= 0.0 || half > self.radius + 1e-12 {
            return None;
        }
        Some(self.radius - (self.radius * self.radius - half * half).max(0.0).sqrt())
    }
}

/// A cone's cutting outline, as a move sweeps it.
///
/// The widths, not the angle: [`Cone::cot`] is `1 / tan(α/2)` — the millimetres of depth per
/// millimetre of half-width — because that is the direction every consumer works in here (from a
/// horizontal distance to the depth that reaches it), and a tangent recomputed per cell is a
/// tangent per cell too many.
/// A bull-nose (corner-radius) end mill: flat bottom of `flat_radius` plus toroidal corner of
/// `corner_radius` up to `radius = flat_radius + corner_radius` (R19-P1-02).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bull {
    pub flat_radius: f64,
    pub corner_radius: f64,
}

impl Bull {
    pub fn new(radius: f64, corner_radius: f64) -> Option<Bull> {
        if !radius.is_finite()
            || !corner_radius.is_finite()
            || radius <= 0.0
            || corner_radius <= 1e-6
            || corner_radius >= radius - 1e-6
        {
            return None;
        }
        Some(Bull { flat_radius: (radius - corner_radius).max(0.0), corner_radius })
    }

    pub fn rise(&self, off: f64) -> f64 {
        let a = off.abs();
        if a <= self.flat_radius {
            return 0.0;
        }
        let t = (a - self.flat_radius).min(self.corner_radius);
        self.corner_radius - (self.corner_radius * self.corner_radius - t * t).max(0.0).sqrt()
    }

    pub fn half_width_at(&self, depth: f64) -> f64 {
        if depth <= 0.0 {
            return self.flat_radius;
        }
        let d = depth.min(self.corner_radius);
        self.flat_radius + (2.0 * self.corner_radius * d - d * d).max(0.0).sqrt()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    /// The radius of the flat at the point, mm: 0 for a sharp V.
    pub tip_radius: f64,
    /// `1 / tan(α/2)`, α the full included angle.
    pub cot: f64,
    /// How far above the point the cone reaches the cutter's full diameter, mm: the flank stops
    /// rising there and the cutter is a cylinder above it. Without it a groove deeper than the
    /// bit's own cone would be drawn with walls that go on sloping for ever.
    pub waist_rise: f64,
}

impl Cone {
    /// The cone of a tool, or `None` for a shape that is not one.
    pub fn of(tool: &cam_core::Tool) -> Option<Cone> {
        Cone::new(tool.tip_radius(), tool.half_angle()?, tool.radius())
    }

    /// A cone from the numbers a consumer holds: the flat at its point, its **half** angle in
    /// radians, and the radius of its waist.
    ///
    /// The verifier, the simulator and the planner each carry the tool in a different shape, and
    /// this is where they agree: one outline, three readers.
    pub fn new(tip_radius: f64, half_angle: f64, radius: f64) -> Option<Cone> {
        let tan = half_angle.tan();
        if !tan.is_finite() || tan <= 1e-9 || !radius.is_finite() || radius <= 0.0 {
            return None;
        }
        Some(Cone {
            tip_radius: tip_radius.max(0.0),
            cot: 1.0 / tan,
            waist_rise: (radius - tip_radius).max(0.0) / tan,
        })
    }

    /// How far **above** its point the cone's flank stands `off` mm from its axis, mm.
    ///
    /// Zero under the flat at the point, growing at `cot` per millimetre outwards, and stopping at
    /// the waist: past that the cutter is a cylinder and the wall is vertical.
    pub fn rise(&self, off: f64) -> f64 {
        // R19-P0-04: Convert radial offset `(off - tip_radius)` to axial height (`* cot`) BEFORE
        // clamping at the axial `waist_rise` (fixing wide-angle cones > 90 deg!).
        ((off - self.tip_radius).max(0.0) * self.cot).min(self.waist_rise)
    }

    /// The Z the cone's flank reaches `off` mm from its axis, when its point is at `tip_z` mm.
    pub fn z_at(&self, off: f64, tip_z: f64) -> f64 {
        tip_z + self.rise(off)
    }

    /// How deep below the surface the cone's flank stands `off` mm from its axis, mm, when the
    /// point is `tip_z` mm below the surface (negative, as every cut is). 0 at the groove's own
    /// edge, `-tip_z` under the flat: the profile of a V.
    pub fn depth_at(&self, off: f64, tip_z: f64) -> f64 {
        (-self.z_at(off, tip_z)).max(0.0)
    }
}

/// Exact analytical swept-cutter removal segment for dual-bound stock accounting (R17-P0-01):
/// - Machining-skip queries (Question A) consume `guaranteed_cyl()` (conservative lower bound on
///   removal so untouched stock is NEVER skipped).
/// - Attachment queries (Question B) consume `slice_at_depth(zm)` (exact sloping XY sub-segment
///   and exact Flat/Ball/Cone horizontal cross-section radius at depth `zm`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SweptCut {
    pub a: [f64; 2],
    pub b: [f64; 2],
    /// True physical cutter radius (NEVER raster-padded!).
    pub radius: f64,
    /// Removed depth interval `[d_lo_a, d_hi_a]` at endpoint `a`, mm below stock top.
    pub d_lo_a: f64,
    pub d_hi_a: f64,
    /// Removed depth interval `[d_lo_b, d_hi_b]` at endpoint `b`, mm below stock top.
    pub d_lo_b: f64,
    pub d_hi_b: f64,
    /// True physical cutter tip profile (NEVER forced Flat!).
    pub tip: Tip,
    /// True when the cut originated from the opposing/flipped side so a Ball/Cone tip sits at `d_lo`.
    pub flipped: bool,
    /// Optional index into `Field::clip_regions` restricting the cut footprint (`cut_operation_in`).
    pub clip_idx: Option<usize>,
    /// R31-P0-04: Certified Hausdorff chord-to-arc error bound `δ >= 0` (`0.0` for line moves).
    /// Outer removal (`S_inner`) inflates by `+chord_err`; inner removal (`S_outer` / Step B1)
    /// shrinks by `-chord_err`, preserving the two-bound invariant across arc subdivision!
    pub chord_err: f64,
    /// R31-P0-04: Exact analytical circular arc geometry when this chord came from a constant-radius
    /// arc move, enabling exact analytical distance in `exact_contains_3d_pt`.
    pub arc: Option<ArcGeom>,
}

/// Three-way analytical 3D point classification against a swept cut (`R32-P1-01`).
/// Distinguishes certified removal (`Removed`), certified physical survival (`Survives`),
/// and points inside an arc/chord uncertainty band or numerical boundary skin (`Unknown`)
/// so Step B2 never turns a non-removal into a false `Detached` and inner seam/anchor
/// checks never trust an uncertain point as surviving.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutPtClass {
    Removed,
    Survives,
    Unknown,
}

/// Exact analytical circular arc centerline descriptor for a subdivided arc move (R31-P0-04).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcGeom {
    pub center: [f64; 2],
    pub radius: f64,
    pub a0: f64,
    pub sweep: f64,
    /// R34-P1-01: Certified radial discrepancy `|r1 - r0|` of the underlying arc move (0.0 for
    /// exact circular arcs). Propagated through `Tip::rise` in `classify_3d_pt` so radial tolerance
    /// near infinite-slope ball/bull equators can NEVER amplify into a false `Survives` or `Removed`.
    pub r_tol: f64,
}

impl ArcGeom {
    /// Exact Euclidean distance from `(px, py)` to the circular arc `(center, radius, a0, sweep)`
    /// with endpoints `a` and `b`.
    pub fn pt_dist(&self, px: f64, py: f64, a: [f64; 2], b: [f64; 2]) -> f64 {
        let vx = px - self.center[0];
        let vy = py - self.center[1];
        let rho = vx.hypot(vy);
        if rho <= 1e-12 {
            return self.radius;
        }
        let ang = vy.atan2(vx);
        let tau = std::f64::consts::TAU;
        let on_arc = if self.sweep >= 0.0 {
            if self.sweep >= tau - 1e-9 {
                true
            } else {
                let mut rel = (ang - self.a0) % tau;
                if rel < 0.0 {
                    rel += tau;
                }
                rel <= self.sweep + 1e-9
            }
        } else if -self.sweep >= tau - 1e-9 {
            true
        } else {
            let mut rel = (ang - self.a0) % tau;
            if rel > 0.0 {
                rel -= tau;
            }
            rel >= self.sweep - 1e-9
        };
        if on_arc {
            (rho - self.radius).abs()
        } else {
            (px - a[0]).hypot(py - a[1]).min((px - b[0]).hypot(py - b[1]))
        }
    }
}

impl SweptCut {
    /// Constant-depth top-down flat cut convenience constructor.
    pub fn flat_const(a: [f64; 2], b: [f64; 2], radius: f64, d_lo: f64, d_hi: f64) -> Self {
        Self {
            a,
            b,
            radius,
            d_lo_a: d_lo,
            d_hi_a: d_hi,
            d_lo_b: d_lo,
            d_hi_b: d_hi,
            tip: Tip::Flat,
            flipped: false,
            clip_idx: None,
            chord_err: 0.0,
            arc: None,
        }
    }

    /// True when this cut varies in Z along the segment (`|d_hi_a - d_hi_b| > 1e-4` or `|d_lo_a - d_lo_b| > 1e-4`).
    pub fn is_sloping(&self) -> bool {
        (self.d_hi_a - self.d_hi_b).abs() > 1e-4 || (self.d_lo_a - self.d_lo_b).abs() > 1e-4
    }

    /// R30-P1-03: Exact zero-tolerance constant-depth predicate for formal removal certificates
    /// (`exact_contains_3d_pt`, Step B1, and `OuterSurvivor` oblique bounds). Unlike `is_sloping`,
    /// this NEVER flattens small real slopes (e.g. `0.00009 mm`).
    pub fn is_exact_const(&self) -> bool {
        self.d_lo_a == self.d_lo_b && self.d_hi_a == self.d_hi_b
    }

    /// A repeated level arc from a flat cutter has the same footprint at
    /// every stepdown. The index only finds candidates. Merging also checks
    /// the complete arc, its chord error, endpoints and clip identity.
    fn indexable_sweep(&self) -> bool {
        self.is_exact_const() && ((self.chord_err <= 1e-9 && self.arc.is_none()) || (self.arc.is_some() && matches!(self.tip, Tip::Flat)))
    }

    /// Overall `[min_d_lo, max_d_hi]` depth envelope across the segment.
    pub fn depth_envelope(&self) -> (f64, f64) {
        (self.d_lo_a.min(self.d_lo_b), self.d_hi_a.max(self.d_hi_b))
    }

    /// Conservative guaranteed-cylinder removal `(cap_r, d_lo, d_hi)` shared across the ENTIRE
    /// segment (safe lower bound on removal for Question A machining-skip queries!).
    /// R32-P0-01: Contracts every returned radius by `self.chord_err` so arc chords NEVER
    /// over-claim guaranteed removal inside the sagitta gap!
    pub fn guaranteed_cyl(&self) -> Option<(f64, f64, f64)> {
        let ce = self.chord_err.max(0.0);
        let eff_r = self.radius - ce;
        if !self.radius.is_finite() || !eff_r.is_finite() || eff_r <= 1e-6 {
            return None;
        }
        let d_lo = self.d_lo_a.max(self.d_lo_b);
        let d_hi = self.d_hi_a.min(self.d_hi_b);
        if d_hi - d_lo <= 1e-4 {
            return None;
        }
        match self.tip {
            Tip::Flat => Some((eff_r, d_lo, d_hi)),
            Tip::Ball(b) => {
                let (lo, hi) = if self.flipped { (d_lo + b.radius, d_hi) } else { (d_lo, d_hi - b.radius) };
                let r = b.radius.min(self.radius) - ce;
                (r > 1e-6 && hi - lo > 1e-4).then_some((r, lo, hi))
            }
            Tip::Cone(c) => {
                let (lo, hi) = if self.flipped { (d_lo + c.waist_rise, d_hi) } else { (d_lo, d_hi - c.waist_rise) };
                if hi - lo > 1e-4 {
                    Some((eff_r, lo, hi))
                } else {
                    let r_tip = c.tip_radius.min(self.radius) - ce;
                    if r_tip > 1e-4 && d_hi - d_lo > 1e-4 {
                        Some((r_tip, d_lo, d_hi))
                    } else {
                        None
                    }
                }
            }
            Tip::Bull(b) => {
                let (lo, hi) = if self.flipped { (d_lo + b.corner_radius, d_hi) } else { (d_lo, d_hi - b.corner_radius) };
                let r_body = (b.flat_radius + b.corner_radius).min(self.radius) - ce;
                if r_body > 1e-6 && hi - lo > 1e-4 {
                    Some((r_body, lo, hi))
                } else {
                    let r_flat = b.flat_radius.min(self.radius) - ce;
                    if r_flat > 1e-4 && d_hi - d_lo > 1e-4 {
                        Some((r_flat, d_lo, d_hi))
                    } else {
                        None
                    }
                }
            }
        }
    }

    /// Exact horizontal cross-section radius at clearance height `h` above the cutter tip
    /// (for attachment Question B).
    pub fn radius_at_height(&self, h: f64) -> f64 {
        if h < -1e-9 {
            return 0.0;
        }
        let h = h.max(0.0);
        match self.tip {
            Tip::Flat => self.radius,
            Tip::Ball(b) => {
                if h <= 1e-9 {
                    0.0
                } else if h >= b.radius {
                    b.radius.min(self.radius)
                } else {
                    b.half_width_at(h).min(self.radius)
                }
            }
            Tip::Cone(c) => {
                if h >= c.waist_rise {
                    self.radius
                } else {
                    (c.tip_radius + h / c.cot).min(self.radius)
                }
            }
            Tip::Bull(b) => {
                if h >= b.corner_radius {
                    (b.flat_radius + b.corner_radius).min(self.radius)
                } else {
                    b.half_width_at(h).min(self.radius)
                }
            }
        }
    }

    /// Exact 2D active sub-segment `(p0, p1, r_at_zm)` at evaluated depth `zm` for attachment
    /// (Question B: accounts for linear Z slope and Flat/Ball/Cone cross-section!).
    pub fn slice_at_depth(&self, zm: f64) -> Option<([f64; 2], [f64; 2], f64)> {
        if !self.radius.is_finite() || self.radius <= 1e-6 {
            return None;
        }
        // Solve `d_lo(t) <= zm <= d_hi(t)` for `t in [0, 1]`.
        let mut t0 = 0.0_f64;
        let mut t1 = 1.0_f64;
        // Constraint 1: `d_lo_a + (d_lo_b - d_lo_a) * t <= zm`
        let dl = self.d_lo_b - self.d_lo_a;
        if dl.abs() <= 1e-12 {
            if self.d_lo_a > zm + 1e-6 {
                return None;
            }
        } else {
            let tc = (zm - self.d_lo_a) / dl;
            if dl > 0.0 {
                t1 = t1.min(tc);
            } else {
                t0 = t0.max(tc);
            }
        }
        // Constraint 2: `d_hi_a + (d_hi_b - d_hi_a) * t >= zm`
        let dh = self.d_hi_b - self.d_hi_a;
        if dh.abs() <= 1e-12 {
            if self.d_hi_a < zm - 1e-6 {
                return None;
            }
        } else {
            let tc = (zm - self.d_hi_a) / dh;
            if dh > 0.0 {
                t0 = t0.max(tc);
            } else {
                t1 = t1.min(tc);
            }
        }
        if t1 < t0 - 1e-9 {
            return None;
        }
        t0 = t0.clamp(0.0, 1.0);
        t1 = t1.clamp(0.0, 1.0);
        if t1 < t0 {
            t1 = t0;
        }
        let p0 = [self.a[0] + (self.b[0] - self.a[0]) * t0, self.a[1] + (self.b[1] - self.a[1]) * t0];
        let p1 = [self.a[0] + (self.b[0] - self.a[0]) * t1, self.a[1] + (self.b[1] - self.a[1]) * t1];
        let tm = 0.5 * (t0 + t1);
        let d_lo_m = self.d_lo_a + dl * tm;
        let d_hi_m = self.d_hi_a + dh * tm;
        let h = if self.flipped { zm - d_lo_m } else { d_hi_m - zm };
        let r_eff = match self.tip {
            Tip::Flat => self.radius,
            Tip::Ball(_) | Tip::Cone(_) | Tip::Bull(_) => self.radius_at_height(h.max(0.0)),
        };
        (r_eff > 1e-6).then_some((p0, p1, r_eff))
    }

    /// R18-P0-02: Exact / upper-bound 2D active sub-capsules at depth `zm` for attachment
    /// verification (Question B). For Flat or constant-Z cuts emits 1 exact capsule; for sloping
    /// Ball/Cone cuts subdivides `[t0, t1]` so each sub-piece uses `r(ta).max(r(tb))` (a provable
    /// superset of the monotonic variable-radius envelope accurate within <= 0.025 mm!).
    /// Maximum radius-space subdivision pieces per `SweptCut` (covers up to Ø819 mm ball cutters
    /// at strict 0.025 mm accuracy while preventing unchecked allocation / `usize` overflow on
    /// malformed inputs; R21-P1-02).
    pub const MAX_RADIUS_SUBDIV_PIECES: usize = 16_384;

    /// Convenience wrapper over [`Self::try_slice_at_depth_pieces`] for callers that do not
    /// propagate budget errors.
    pub fn slice_at_depth_pieces(&self, zm: f64, out: &mut Vec<([f64; 2], [f64; 2], f64)>) {
        let _ = self.try_slice_at_depth_pieces(zm, out);
    }

    /// Checked, fallible piecewise upper-bound decomposition of the cross-section at depth `zm`
    /// into `(p0, p1, r_eff)` capsules (`r_eff` constant on each sub-segment, max radial
    /// overestimate `<= 0.025 mm` everywhere). Returns `Err(())` if the subdivision count is
    /// non-finite, exceeds [`Self::MAX_RADIUS_SUBDIV_PIECES`], or fails `try_reserve` (R21-P1-02).
    pub fn try_slice_at_depth_pieces(&self, zm: f64, out: &mut Vec<([f64; 2], [f64; 2], f64)>) -> Result<(), ()> {
        if !self.radius.is_finite() || self.radius <= 1e-6 {
            return Ok(());
        }
        let mut t0 = 0.0_f64;
        let mut t1 = 1.0_f64;
        let dl = self.d_lo_b - self.d_lo_a;
        if dl.abs() <= 1e-12 {
            if self.d_lo_a > zm + 1e-6 {
                return Ok(());
            }
        } else {
            let tc = (zm - self.d_lo_a) / dl;
            if dl > 0.0 {
                t1 = t1.min(tc);
            } else {
                t0 = t0.max(tc);
            }
        }
        let dh = self.d_hi_b - self.d_hi_a;
        if dh.abs() <= 1e-12 {
            if self.d_hi_a < zm - 1e-6 {
                return Ok(());
            }
        } else {
            let tc = (zm - self.d_hi_a) / dh;
            if dh > 0.0 {
                t0 = t0.max(tc);
            } else {
                t1 = t1.min(tc);
            }
        }
        if t1 < t0 - 1e-9 {
            return Ok(());
        }
        t0 = t0.clamp(0.0, 1.0);
        t1 = t1.clamp(0.0, 1.0);
        if t1 < t0 {
            t1 = t0;
        }
        let pt_at = |t: f64| -> [f64; 2] {
            [self.a[0] + (self.b[0] - self.a[0]) * t, self.a[1] + (self.b[1] - self.a[1]) * t]
        };
        let r_at = |t: f64| -> f64 {
            let d_lo = self.d_lo_a + dl * t;
            let d_hi = self.d_hi_a + dh * t;
            let h = if self.flipped { zm - d_lo } else { d_hi - zm };
            self.radius_at_height(h.max(0.0))
        };
        let ce = self.chord_err.max(0.0);
        if matches!(self.tip, Tip::Flat) || !self.is_sloping() || (t1 - t0) <= 1e-9 {
            let r_eff = r_at(t0).max(r_at(t1));
            if r_eff > 1e-6 {
                out.push((pt_at(t0), pt_at(t1), r_eff + ce));
            }
            return Ok(());
        }
        let r0 = r_at(t0);
        let r1 = r_at(t1);
        let dr = (r1 - r0).abs();
        if !dr.is_finite() {
            return Err(());
        }
        if dr <= 0.02 {
            let r_max = r0.max(r1);
            if r_max > 1e-6 {
                out.push((pt_at(t0), pt_at(t1), r_max + ce));
            }
            return Ok(());
        }
        // R19-P2-01 & R21-P1-02: Subdivide uniformly in RADIUS space (`<= 0.025 mm` per piece) and
        // invert via `tip.rise(r)` -> exact `t_k`, validating budget + checked_add + try_reserve!
        let h_at = |t: f64| -> f64 {
            let d_lo = self.d_lo_a + dl * t;
            let d_hi = self.d_hi_a + dh * t;
            if self.flipped { zm - d_lo } else { d_hi - zm }
        };
        let h0 = h_at(t0);
        let h1 = h_at(t1);
        let dh_span = h1 - h0;
        let t_for_r = |r_target: f64| -> f64 {
            if dh_span.abs() <= 1e-12 {
                return t0;
            }
            let h_target = self.tip.rise(r_target);
            (t0 + (t1 - t0) * ((h_target - h0) / dh_span)).clamp(t0, t1)
        };
        let pieces_f = (dr / 0.025).ceil();
        if !pieces_f.is_finite() || pieces_f > Self::MAX_RADIUS_SUBDIV_PIECES as f64 {
            return Err(());
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let pieces = (pieces_f as usize).max(2);
        let cap = pieces.checked_add(2).ok_or(())?;
        let mut ts: Vec<f64> = Vec::new();
        ts.try_reserve(cap).map_err(|_| ())?;
        ts.push(t0);
        for k in 1..pieces {
            let r_k = r0 + (r1 - r0) * (k as f64) / (pieces as f64);
            ts.push(t_for_r(r_k));
        }
        // Also include waist transition breakpoint if `h(t)` crosses the ball/bull/cone waist.
        let waist_h = match self.tip {
            Tip::Flat => None,
            Tip::Ball(b) => Some(b.radius),
            Tip::Bull(b) => Some(b.corner_radius),
            Tip::Cone(c) => Some(c.waist_rise),
        };
        if let Some(wh) = waist_h
            && dh_span.abs() > 1e-12
            && wh > h0.min(h1) + 1e-6
            && wh < h0.max(h1) - 1e-6
        {
            ts.push((t0 + (t1 - t0) * ((wh - h0) / dh_span)).clamp(t0, t1));
        }
        ts.push(t1);
        ts.sort_by(|a, b| a.total_cmp(b));
        ts.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
        out.try_reserve(ts.len()).map_err(|_| ())?;
        for w in ts.windows(2) {
            let (ta, tb) = (w[0], w[1]);
            let r_max = r_at(ta).max(r_at(tb));
            if r_max > 1e-6 {
                out.push((pt_at(ta), pt_at(tb), r_max + ce));
            }
        }
        Ok(())
    }

    /// R23-P0-03: Conservative outer envelope of `⋃_{z ∈ [za, zb]} slice(self, z)` across an entire
    /// Z-slab `[za, zb]`, guaranteeing `⋃ pieces ⊇ ⋃_{z ∈ [za, zb]} cut(z)` for attachment
    /// certification (never underestimating curved or sloping cutter removal at a midpoint sample!).
    /// Returns `Err(())` if subdivision budget or reservation fails so callers fail closed.
    pub fn try_slice_slab_pieces(
        &self,
        za: f64,
        zb: f64,
        out: &mut Vec<([f64; 2], [f64; 2], f64)>,
    ) -> Result<(), ()> {
        let z_lo = za.min(zb);
        let z_hi = za.max(zb);
        if z_hi - z_lo <= 1e-12 {
            return self.try_slice_at_depth_pieces(z_lo, out);
        }
        let dl = self.d_lo_b - self.d_lo_a;
        let dh = self.d_hi_b - self.d_hi_a;
        let mut t0 = 0.0_f64;
        let mut t1 = 1.0_f64;
        let clip_leq = |c0: f64, dc: f64, rhs: f64, a: &mut f64, b: &mut f64| -> bool {
            if dc.abs() <= 1e-12 {
                return c0 <= rhs + 1e-9;
            }
            let root = (rhs - c0) / dc;
            if dc > 0.0 {
                *b = (*b).min(root);
            } else {
                *a = (*a).max(root);
            }
            *b >= *a - 1e-9
        };
        let clip_geq = |c0: f64, dc: f64, rhs: f64, a: &mut f64, b: &mut f64| -> bool {
            clip_leq(-c0, -dc, -rhs, a, b)
        };
        // Point `t` is active at SOME `z ∈ [z_lo, z_hi]` IFF `d_lo(t) <= z_hi` AND `d_hi(t) >= z_lo`!
        if !clip_leq(self.d_lo_a, dl, z_hi, &mut t0, &mut t1) {
            return Ok(());
        }
        if !clip_geq(self.d_hi_a, dh, z_lo, &mut t0, &mut t1) {
            return Ok(());
        }
        t0 = t0.clamp(0.0, 1.0);
        t1 = t1.clamp(0.0, 1.0);
        if t1 < t0 {
            return Ok(());
        }
        let pt_at = |t: f64| [self.a[0] + (self.b[0] - self.a[0]) * t, self.a[1] + (self.b[1] - self.a[1]) * t];
        let ce = self.chord_err.max(0.0);
        if matches!(self.tip, Tip::Flat) {
            if self.radius + ce > 1e-6 {
                out.push((pt_at(t0), pt_at(t1), self.radius + ce));
            }
            return Ok(());
        }
        // Maximum height above tip over `z ∈ [z_lo, z_hi] ∩ [d_lo(t), d_hi(t)]`:
        // - `!flipped`: shallowest active depth `z_min = z_lo.max(d_lo(t))` -> `h_max = d_hi(t) - z_min`
        // - `flipped`:  deepest active depth `z_max = z_hi.min(d_hi(t))` -> `h_max = z_max - d_lo(t)`
        let h_max_at = |t: f64| -> f64 {
            let d_lo = self.d_lo_a + dl * t;
            let d_hi = self.d_hi_a + dh * t;
            if self.flipped {
                (z_hi.min(d_hi) - d_lo).max(0.0)
            } else {
                (d_hi - z_lo.max(d_lo)).max(0.0)
            }
        };
        let r_at = |t: f64| -> f64 { self.radius_at_height(h_max_at(t)).min(self.radius) };

        // `h_max_at(t)` is piecewise-linear with at most one kink where `d_lo(t) == z_lo` (!flipped)
        // or `d_hi(t) == z_hi` (flipped). Split `[t0, t1]` at that kink so each sub-interval is linear!
        let mut sub_spans: [Option<(f64, f64)>; 2] = [Some((t0, t1)), None];
        let kink = if self.flipped {
            if dh.abs() > 1e-12 { Some((z_hi - self.d_hi_a) / dh) } else { None }
        } else if dl.abs() > 1e-12 {
            Some((z_lo - self.d_lo_a) / dl)
        } else {
            None
        };
        if let Some(tk) = kink
            && tk > t0 + 1e-9
            && tk < t1 - 1e-9
        {
            sub_spans[0] = Some((t0, tk));
            sub_spans[1] = Some((tk, t1));
        }

        let waist_h = match self.tip {
            Tip::Flat => None,
            Tip::Ball(b) => Some(b.radius),
            Tip::Bull(b) => Some(b.corner_radius),
            Tip::Cone(c) => Some(c.waist_rise),
        };

        for span in sub_spans.into_iter().flatten() {
            let (u0, u1) = span;
            let r0 = r_at(u0);
            let r1 = r_at(u1);
            let dr = (r1 - r0).abs();
            if dr <= 0.025 || (u1 - u0) <= 1e-9 {
                let r_max = r0.max(r1) + ce;
                if r_max > 1e-6 {
                    out.push((pt_at(u0), pt_at(u1), r_max));
                }
                continue;
            }
            let h0 = h_max_at(u0);
            let h1 = h_max_at(u1);
            let dh_span = h1 - h0;
            let t_for_r = |r_target: f64| -> f64 {
                if dh_span.abs() <= 1e-12 {
                    return u0;
                }
                let h_target = self.tip.rise(r_target);
                (u0 + (u1 - u0) * ((h_target - h0) / dh_span)).clamp(u0, u1)
            };
            let pieces_f = (dr / 0.025).ceil();
            if !pieces_f.is_finite() || pieces_f > Self::MAX_RADIUS_SUBDIV_PIECES as f64 {
                return Err(());
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let pieces = (pieces_f as usize).max(2);
            let cap = pieces.checked_add(3).ok_or(())?;
            let mut ts: Vec<f64> = Vec::new();
            ts.try_reserve(cap).map_err(|_| ())?;
            ts.push(u0);
            for k in 1..pieces {
                let r_k = r0 + (r1 - r0) * (k as f64) / (pieces as f64);
                ts.push(t_for_r(r_k));
            }
            if let Some(wh) = waist_h
                && dh_span.abs() > 1e-12
                && wh > h0.min(h1) + 1e-6
                && wh < h0.max(h1) - 1e-6
            {
                ts.push((u0 + (u1 - u0) * ((wh - h0) / dh_span)).clamp(u0, u1));
            }
            ts.push(u1);
            ts.sort_by(|a, b| a.total_cmp(b));
            ts.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
            out.try_reserve(ts.len()).map_err(|_| ())?;
            for w in ts.windows(2) {
                let (ta, tb) = (w[0], w[1]);
                let r_max = r_at(ta).max(r_at(tb)) + ce;
                if r_max > 1e-6 {
                    out.push((pt_at(ta), pt_at(tb), r_max));
                }
            }
        }
        Ok(())
    }

    /// R29-P0-02 & R29-P0-03: Certified INNER Z-slab `[za, zb]` removal pieces, guaranteeing
    /// `⋃ pieces ⊆ ⋂_{z ∈ [za, zb]} cut(z)` for raw surviving-material discovery (`S_outer`) and
    /// certified single-capsule fragment removal proofs (NEVER erasing ball-nose floor remnants!).
    pub fn try_slice_slab_inner_pieces(
        &self,
        za: f64,
        zb: f64,
        out: &mut Vec<([f64; 2], [f64; 2], f64)>,
    ) -> Result<(), ()> {
        let z_lo = za.min(zb);
        let z_hi = za.max(zb);
        let dl = self.d_lo_b - self.d_lo_a;
        let dh = self.d_hi_b - self.d_hi_a;
        let mut t0 = 0.0_f64;
        let mut t1 = 1.0_f64;
        let clip_leq = |c0: f64, dc: f64, rhs: f64, a: &mut f64, b: &mut f64| -> bool {
            if dc.abs() <= 1e-12 {
                return c0 <= rhs + 1e-9;
            }
            let root = (rhs - c0) / dc;
            if dc > 0.0 {
                *b = (*b).min(root);
            } else {
                *a = (*a).max(root);
            }
            *b >= *a - 1e-9
        };
        let clip_geq = |c0: f64, dc: f64, rhs: f64, a: &mut f64, b: &mut f64| -> bool {
            clip_leq(-c0, -dc, -rhs, a, b)
        };
        // Parameter `t` spans the ENTIRE slab `[z_lo, z_hi]` IFF `d_lo(t) <= z_lo` AND `d_hi(t) >= z_hi`!
        if !clip_leq(self.d_lo_a, dl, z_lo, &mut t0, &mut t1) {
            return Ok(());
        }
        if !clip_geq(self.d_hi_a, dh, z_hi, &mut t0, &mut t1) {
            return Ok(());
        }
        t0 = t0.clamp(0.0, 1.0);
        t1 = t1.clamp(0.0, 1.0);
        if t1 < t0 {
            return Ok(());
        }
        let pt_at = |t: f64| [self.a[0] + (self.b[0] - self.a[0]) * t, self.a[1] + (self.b[1] - self.a[1]) * t];
        let ce = self.chord_err.max(0.0);
        if matches!(self.tip, Tip::Flat) {
            let r_in = (self.radius - ce).max(0.0);
            if r_in > 1e-6 {
                out.push((pt_at(t0), pt_at(t1), r_in));
            }
            return Ok(());
        }
        // Minimum height above tip across ALL `z ∈ [z_lo, z_hi]`:
        // - `!flipped`: deepest depth `z_hi` -> `h_min(t) = (d_hi(t) - z_hi).max(0.0)`
        // - `flipped`:  shallowest depth `z_lo` -> `h_min(t) = (z_lo - d_lo(t)).max(0.0)`
        let h_min_at = |t: f64| -> f64 {
            if self.flipped {
                (z_lo - (self.d_lo_a + dl * t)).max(0.0)
            } else {
                ((self.d_hi_a + dh * t) - z_hi).max(0.0)
            }
        };
        let r_at = |t: f64| -> f64 { self.radius_at_height(h_min_at(t)).min(self.radius) };
        let r0 = r_at(t0);
        let r1 = r_at(t1);
        let dr = (r1 - r0).abs();
        if dr <= 0.025 || (t1 - t0) <= 1e-9 {
            let r_min = (r0.min(r1) - ce).max(0.0);
            if r_min > 1e-6 {
                out.push((pt_at(t0), pt_at(t1), r_min));
            }
            return Ok(());
        }
        // R30-P2-02: Radius-space subdivision using inverse-profile evaluation (`self.tip.rise`)
        // plus exact waist knot, guaranteeing BOTH `⋃ pieces ⊆ ⋂_{z ∈ [za, zb]} cut(z)` AND
        // per-piece radial underestimate `|r(tb) - r(ta)| <= 0.025 mm`!
        let h0 = h_min_at(t0);
        let h1 = h_min_at(t1);
        let dh_span = h1 - h0;
        let t_for_r = |r_target: f64| -> f64 {
            if dh_span.abs() <= 1e-12 {
                return t0;
            }
            let h_target = self.tip.rise(r_target);
            (t0 + (t1 - t0) * ((h_target - h0) / dh_span)).clamp(t0, t1)
        };
        let waist_h = match self.tip {
            Tip::Flat => None,
            Tip::Ball(b) => Some(b.radius),
            Tip::Bull(b) => Some(b.corner_radius),
            Tip::Cone(c) => Some(c.waist_rise),
        };
        let pieces_f = (dr / 0.025).ceil();
        if !pieces_f.is_finite() || pieces_f > Self::MAX_RADIUS_SUBDIV_PIECES as f64 {
            return Err(());
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let pieces = (pieces_f as usize).max(2);
        let cap = pieces.checked_add(3).ok_or(())?;
        let mut ts: Vec<f64> = Vec::new();
        ts.try_reserve(cap).map_err(|_| ())?;
        ts.push(t0);
        for k in 1..pieces {
            let r_k = r0 + (r1 - r0) * (k as f64) / (pieces as f64);
            ts.push(t_for_r(r_k));
        }
        if let Some(wh) = waist_h
            && dh_span.abs() > 1e-12
            && wh > h0.min(h1) + 1e-6
            && wh < h0.max(h1) - 1e-6
        {
            ts.push((t0 + (t1 - t0) * ((wh - h0) / dh_span)).clamp(t0, t1));
        }
        ts.push(t1);
        ts.sort_by(|a, b| a.total_cmp(b));
        ts.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);
        out.try_reserve(ts.len()).map_err(|_| ())?;
        for w in ts.windows(2) {
            let (ta, tb) = (w[0], w[1]);
            let r_min = (r_at(ta).min(r_at(tb)) - ce).max(0.0);
            if r_min > 1e-6 {
                out.push((pt_at(ta), pt_at(tb), r_min));
            }
        }
        Ok(())
    }

    /// R29-P0-02, R29-P0-03 & R32-P1-01: Three-way analytical 3D point classifier against the
    /// physical swept cutter volume at `(px, py, z)` (positive depth `z` below stock top):
    /// - `CutPtClass::Removed`: provably inside the true swept volume (contracted by `chord_err`).
    /// - `CutPtClass::Survives`: provably outside the true swept volume (expanded by `+chord_err`).
    /// - `CutPtClass::Unknown`: lies in the chord-error uncertainty band or numerical boundary skin.
    pub fn classify_3d_pt(&self, px: f64, py: f64, z: f64) -> CutPtClass {
        let dx = self.b[0] - self.a[0];
        let dy = self.b[1] - self.a[1];
        let l2 = dx * dx + dy * dy;
        let ce = self.chord_err.max(0.0);
        if self.is_exact_const() || l2 <= 1e-12 {
            // R37-P0-06: For a genuinely translating near-vertical feed (`0 < l2 <= 1e-12` and
            // `!is_exact_const()`), NEVER credit the deeper endpoint across the entire footprint:
            // use the conservative guaranteed depth `[max(d_lo), min(d_hi)]` AND contract the
            // inner radius by `len_pad = l2.sqrt()` for `Removed`, while expanding the outer
            // radius by `+len_pad` with `[min(d_lo), max(d_hi)]` for `Survives`!
            let exact_const_or_stationary = self.is_exact_const() || l2 == 0.0;
            let len_pad = if exact_const_or_stationary { 0.0 } else { l2.sqrt() };
            let d_lo_in_base = if exact_const_or_stationary {
                self.d_lo_a.min(self.d_lo_b)
            } else {
                self.d_lo_a.max(self.d_lo_b)
            };
            let d_hi_in_base = if exact_const_or_stationary {
                self.d_hi_a.max(self.d_hi_b)
            } else {
                self.d_hi_a.min(self.d_hi_b)
            };
            let d_lo_out_base = self.d_lo_a.min(self.d_lo_b);
            let d_hi_out_base = self.d_hi_a.max(self.d_hi_b);
            if let Some(ag) = self.arc {
                // R31-P0-04 & R34-P1-01: Exact analytical Euclidean distance to the true circular
                // arc with certified radial discrepancy `dr = ag.r_tol.max(0.0)` propagated through
                // `Tip::rise` for BOTH inner (`Removed`) and outer (`Survives`) bounds!
                let off = ag.pt_dist(px, py, self.a, self.b);
                let dr = ag.r_tol.max(0.0) + len_pad;
                // 1. Certified inner bound (Removed): contract radius by `dr` AND inflate tip offset by `+dr`.
                let eff_r_in = (self.radius - dr).max(0.0);
                if off <= eff_r_in - 1e-7 {
                    let rise_hi = self.tip.rise((off + dr).min(self.radius));
                    let (lo_in, hi_in) = if self.flipped {
                        (d_lo_in_base + rise_hi, d_hi_in_base)
                    } else {
                        (d_lo_in_base, d_hi_in_base - rise_hi)
                    };
                    if z >= lo_in + 1e-7 && z <= hi_in - 1e-7 {
                        return CutPtClass::Removed;
                    }
                }
                // 2. Certified outer bound (Survives): expand radius by `+dr` AND deflate tip offset by `-dr`.
                let eff_r_out = self.radius + dr;
                if off >= eff_r_out + 1e-7 {
                    return CutPtClass::Survives;
                }
                let rise_lo = self.tip.rise((off - dr).max(0.0).min(self.radius));
                let (lo_out, hi_out) = if self.flipped {
                    (d_lo_out_base + rise_lo, d_hi_out_base)
                } else {
                    (d_lo_out_base, d_hi_out_base - rise_lo)
                };
                if z <= lo_out - 1e-7 || z >= hi_out + 1e-7 {
                    return CutPtClass::Survives;
                }
                return CutPtClass::Unknown;
            }
            // R38-P1-01: Compute exact segment projection for EVERY strictly non-zero XY
            // segment (`l2 > 0.0`) so short constant-depth moves are 100% direction-invariant!
            let t_near = if l2 > 0.0 {
                (((px - self.a[0]) * dx + (py - self.a[1]) * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let off = (px - (self.a[0] + dx * t_near)).hypot(py - (self.a[1] + dy * t_near));
            let ce_pad = ce + len_pad;
            // 1. Certified inner bound (Removed): contract radius by `ce_pad` AND inflate tip offset by `+ce_pad`!
            let eff_r_in = (self.radius - ce_pad).max(0.0);
            if off <= eff_r_in - 1e-7 {
                let rise_hi = self.tip.rise((off + ce_pad).min(self.radius));
                let (lo_in, hi_in) = if self.flipped {
                    (d_lo_in_base + rise_hi, d_hi_in_base)
                } else {
                    (d_lo_in_base, d_hi_in_base - rise_hi)
                };
                if z >= lo_in + 1e-7 && z <= hi_in - 1e-7 {
                    return CutPtClass::Removed;
                }
            }
            // 2. Certified outer bound (Survives): expand radius by `+ce_pad` AND deflate tip offset by `-ce_pad`!
            let eff_r_out = self.radius + ce_pad;
            if off >= eff_r_out + 1e-7 {
                return CutPtClass::Survives;
            }
            let rise_lo = self.tip.rise((off - ce_pad).max(0.0).min(self.radius));
            let (lo_out, hi_out) = if self.flipped {
                (d_lo_out_base + rise_lo, d_hi_out_base)
            } else {
                (d_lo_out_base, d_hi_out_base - rise_lo)
            };
            if z <= lo_out - 1e-7 || z >= hi_out + 1e-7 {
                return CutPtClass::Survives;
            }
            return CutPtClass::Unknown;
        }

        // Sloping segment (including helical arcs with `chord_err > 0`):
        let rx = self.a[0] - px;
        let ry = self.a[1] - py;
        let hb = rx * dx + ry * dy;

        // 1. Certified inner bound (`Removed`): contracted radius `radius - ce`, inflated tip offset `off + ce`.
        let eff_r_in = (self.radius - ce).max(0.0);
        if eff_r_in > 1e-7 {
            let c_q = rx * rx + ry * ry - eff_r_in * eff_r_in;
            let disc = hb * hb - l2 * c_q;
            if disc >= 0.0 {
                let sd = disc.sqrt();
                let ta = ((-hb - sd) / l2).max(0.0);
                let tb = ((-hb + sd) / l2).min(1.0);
                if tb >= ta {
                    let margin_in = |t: f64| -> f64 {
                        let off = (rx + dx * t).hypot(ry + dy * t);
                        let r_slack = eff_r_in - off;
                        if r_slack <= 0.0 {
                            return -1.0;
                        }
                        let rise = self.tip.rise((off + ce).min(self.radius));
                        let dl = self.d_lo_a + (self.d_lo_b - self.d_lo_a) * t;
                        let dh = self.d_hi_a + (self.d_hi_b - self.d_hi_a) * t;
                        let (lo, hi) = if self.flipped { (dl + rise, dh) } else { (dl, dh - rise) };
                        (z - lo).min(hi - z).min(r_slack)
                    };
                    if margin_in(ta) > 1e-7 || margin_in(tb) > 1e-7 {
                        return CutPtClass::Removed;
                    }
                    let t_near = (-hb / l2).clamp(ta, tb);
                    for (mut a, mut b) in [(ta, t_near), (t_near, tb)] {
                        if b - a <= 1e-12 {
                            if margin_in(a) > 1e-7 {
                                return CutPtClass::Removed;
                            }
                            continue;
                        }
                        const INV_PHI: f64 = 0.618_033_988_749_894_9;
                        const INV_PHI2: f64 = 0.381_966_011_250_105_1;
                        let mut c = a + INV_PHI2 * (b - a);
                        let mut d = a + INV_PHI * (b - a);
                        let mut fc = margin_in(c);
                        let mut fd = margin_in(d);
                        for _ in 0..24 {
                            if fc > 1e-7 || fd > 1e-7 {
                                return CutPtClass::Removed;
                            }
                            if fc < fd {
                                a = c;
                                c = d;
                                fc = fd;
                                d = a + INV_PHI * (b - a);
                                fd = margin_in(d);
                            } else {
                                b = d;
                                d = c;
                                fd = fc;
                                c = a + INV_PHI2 * (b - a);
                                fc = margin_in(c);
                            }
                        }
                    }
                }
            }
        }

        // 2. Certified outer bound (`Survives`): expanded radius `radius + ce`, deflated tip offset `off - ce`,
        //    plus certified interval upper bound on the final golden-section bracket so survival is
        //    100% analytically proven across EVERY `t ∈ [0, 1]`!
        let eff_r_out = self.radius + ce + 1e-7;
        let c_q_out = rx * rx + ry * ry - eff_r_out * eff_r_out;
        let disc_out = hb * hb - l2 * c_q_out;
        if disc_out < 0.0 {
            return CutPtClass::Survives;
        }
        let sd_out = disc_out.sqrt();
        let ta_out = ((-hb - sd_out) / l2).max(0.0);
        let tb_out = ((-hb + sd_out) / l2).min(1.0);
        if tb_out < ta_out {
            return CutPtClass::Survives;
        }
        let margin_out = |t: f64| -> f64 {
            let off = (rx + dx * t).hypot(ry + dy * t);
            if off > eff_r_out {
                return -1.0;
            }
            let rise = self.tip.rise((off - ce).max(0.0).min(self.radius));
            let dl = self.d_lo_a + (self.d_lo_b - self.d_lo_a) * t;
            let dh = self.d_hi_a + (self.d_hi_b - self.d_hi_a) * t;
            let (lo, hi) = if self.flipped { (dl + rise, dh) } else { (dl, dh - rise) };
            (z - lo).min(hi - z)
        };
        let bracket_ub = |a: f64, b: f64| -> f64 {
            // Exact minimum distance from `(px, py)` to sub-segment `[p(a), p(b)]`:
            let t_min = (-hb / l2).clamp(a, b);
            let off_min = (rx + dx * t_min).hypot(ry + dy * t_min);
            if off_min > eff_r_out {
                return -1.0;
            }
            let rise_min = self.tip.rise((off_min - ce).max(0.0).min(self.radius));
            let dla = self.d_lo_a + (self.d_lo_b - self.d_lo_a) * a;
            let dlb = self.d_lo_a + (self.d_lo_b - self.d_lo_a) * b;
            let dha = self.d_hi_a + (self.d_hi_b - self.d_hi_a) * a;
            let dhb = self.d_hi_a + (self.d_hi_b - self.d_hi_a) * b;
            let dl_min = dla.min(dlb);
            let dh_max = dha.max(dhb);
            let (lo_lb, hi_ub) = if self.flipped { (dl_min + rise_min, dh_max) } else { (dl_min, dh_max - rise_min) };
            (z - lo_lb).min(hi_ub - z)
        };
        let t_near_out = (-hb / l2).clamp(ta_out, tb_out);
        for (mut a, mut b) in [(ta_out, t_near_out), (t_near_out, tb_out)] {
            if margin_out(a) >= -1e-7 || margin_out(b) >= -1e-7 {
                return CutPtClass::Unknown;
            }
            if b - a > 1e-12 {
                const INV_PHI: f64 = 0.618_033_988_749_894_9;
                const INV_PHI2: f64 = 0.381_966_011_250_105_1;
                let mut c = a + INV_PHI2 * (b - a);
                let mut d = a + INV_PHI * (b - a);
                let mut fc = margin_out(c);
                let mut fd = margin_out(d);
                for _ in 0..32 {
                    if fc >= -1e-7 || fd >= -1e-7 {
                        return CutPtClass::Unknown;
                    }
                    if fc < fd {
                        a = c;
                        c = d;
                        fc = fd;
                        d = a + INV_PHI * (b - a);
                        fd = margin_out(d);
                    } else {
                        b = d;
                        d = c;
                        fd = fc;
                        c = a + INV_PHI2 * (b - a);
                        fc = margin_out(c);
                    }
                }
            }
            if bracket_ub(a, b) >= -1e-7 {
                return CutPtClass::Unknown;
            }
        }
        CutPtClass::Survives
    }

    /// R29-P0-02 & R29-P0-03: Certified analytical 3D removal predicate: returns `true` IFF the
    /// true physical swept cutter volume strictly removes 3D point `(px, py, z)` (positive depth
    /// `z` below stock top), with ZERO slab over-approximation!
    pub fn exact_contains_3d_pt(&self, px: f64, py: f64, z: f64) -> bool {
        self.classify_3d_pt(px, py, z) == CutPtClass::Removed
    }

    /// Reflect across a flat flip `(mirror_x, mirror_y)` and stock thickness `thickness`.
    /// R19-P0-05: Preserves unclamped tip depths (`lo` may be `< 0` when an opposing ball/cone
    /// cutter overtravelled past the blank floor!) so cutter-profile cross-sections remain exact.
    pub fn flipped_flat(&self, mirror_x: bool, mirror_y: bool, thickness: f64) -> Option<Self> {
        let fax = if mirror_x { -self.a[0] } else { self.a[0] };
        let fay = if mirror_y { -self.a[1] } else { self.a[1] };
        let fbx = if mirror_x { -self.b[0] } else { self.b[0] };
        let fby = if mirror_y { -self.b[1] } else { self.b[1] };
        let lo_a = thickness - self.d_hi_a;
        let hi_a = thickness - self.d_lo_a;
        let lo_b = thickness - self.d_hi_b;
        let hi_b = thickness - self.d_lo_b;
        let ov_a = hi_a.min(thickness) - lo_a.max(0.0);
        let ov_b = hi_b.min(thickness) - lo_b.max(0.0);
        if ov_a.max(ov_b) <= 1e-5 {
            return None;
        }
        let arc = self.arc.map(|ag| {
            let cx = if mirror_x { -ag.center[0] } else { ag.center[0] };
            let cy = if mirror_y { -ag.center[1] } else { ag.center[1] };
            ArcGeom {
                center: [cx, cy],
                radius: ag.radius,
                a0: (fay - cy).atan2(fax - cx),
                sweep: if mirror_x ^ mirror_y { -ag.sweep } else { ag.sweep },
                r_tol: ag.r_tol,
            }
        });
        Some(Self {
            a: [fax, fay],
            b: [fbx, fby],
            radius: self.radius,
            d_lo_a: lo_a,
            d_hi_a: hi_a,
            d_lo_b: lo_b,
            d_hi_b: hi_b,
            tip: self.tip,
            flipped: !self.flipped,
            clip_idx: self.clip_idx,
            chord_err: self.chord_err,
            arc,
        })
    }

    /// Transform across an aligned rotary index (`is_180` flips Y and depth across `2*axis_depth`).
    /// R19-P0-05: Preserves unclamped tip depths so ball/cone/bull breakthrough profiles remain exact.
    pub fn transformed_rotary_aligned(&self, is_180: bool, axis_depth: f64, thickness: f64) -> Option<Self> {
        let (tay, tby, lo_a, hi_a, lo_b, hi_b, flipped) = if is_180 {
            (
                -self.a[1],
                -self.b[1],
                2.0 * axis_depth - self.d_hi_a,
                2.0 * axis_depth - self.d_lo_a,
                2.0 * axis_depth - self.d_hi_b,
                2.0 * axis_depth - self.d_lo_b,
                !self.flipped,
            )
        } else {
            (
                self.a[1],
                self.b[1],
                self.d_lo_a,
                self.d_hi_a,
                self.d_lo_b,
                self.d_hi_b,
                self.flipped,
            )
        };
        let ov_a = hi_a.min(thickness) - lo_a.max(0.0);
        let ov_b = hi_b.min(thickness) - lo_b.max(0.0);
        if ov_a.max(ov_b) <= 1e-5 {
            return None;
        }
        let arc = self.arc.map(|ag| {
            if is_180 {
                let cy = -ag.center[1];
                ArcGeom {
                    center: [ag.center[0], cy],
                    radius: ag.radius,
                    a0: (tay - cy).atan2(self.a[0] - ag.center[0]),
                    sweep: -ag.sweep,
                    r_tol: ag.r_tol,
                }
            } else {
                ag
            }
        });
        Some(Self {
            a: [self.a[0], tay],
            b: [self.b[0], tby],
            radius: self.radius,
            d_lo_a: lo_a,
            d_hi_a: hi_a,
            d_lo_b: lo_b,
            d_hi_b: hi_b,
            tip: self.tip,
            flipped,
            clip_idx: self.clip_idx,
            chord_err: self.chord_err,
            arc,
        })
    }
}

/// Analytical removal carried from an oblique rotary setup (`A0 <-> A90`, `45°`, `120°`, etc.)
/// into a target setup frame using the exact rotation parameters `(sin_d, cos_d, axis_depth)` of
/// `StockModel::carried_from_rotary`:
///   `y_src = y_t * cos_d + (d_t - axis_depth) * sin_d`
///   `d_src = axis_depth + (d_t - axis_depth) * cos_d - y_t * sin_d`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObliqueCut {
    pub sin_d: f64,
    pub cos_d: f64,
    pub axis_depth: f64,
    pub cut: SweptCut,
}

/// R18-P0-06: Analytical region prism carried from an oblique rotary setup (`A0 <-> A90`, etc.)
/// into a target setup frame with the exact rotation parameters `(sin_d, cos_d, axis_depth)`.
#[derive(Clone, Debug, PartialEq)]
pub struct ObliqueRegion {
    pub sin_d: f64,
    pub cos_d: f64,
    pub axis_depth: f64,
    pub region: cam_core::region::Region,
    pub d_lo: f64,
    pub d_hi: f64,
}

/// Centre projection shared by stock simulation and the pre-cut scan. The two
/// callers have different thresholds for treating a move as vertical.
pub(super) struct Segment {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub dx: f64,
    pub dy: f64,
    pub len2: f64,
    pub vertical: bool,
}

pub(super) struct Projection<T> {
    pub cx: T,
    pub px: T,
    pub py: T,
    pub z: T,
    pub off2: T,
}

impl<T: std::ops::Index<usize, Output = f64>> Projection<T> {
    #[inline(always)]
    pub(super) fn lane(&self, k: usize) -> Projection<f64> {
        Projection { cx: self.cx[k], px: self.px[k], py: self.py[k], z: self.z[k], off2: self.off2[k] }
    }
}

// A rounded sum of squares can move hypot by one ulp even far from
// the rim. Stock persists those bits, including on the curved flank.
// An axial offset has only one nonzero component and needs no libm call.
#[inline(always)]
fn stock_offsets<S: Simd>(simd: S, p: &Projection<S::f64s>, cy: f64, outside: S::mask64s) -> S::f64s {
    let x = (p.cx - p.px).abs();
    let y = (S::f64s::splat(simd, cy) - p.py).abs();
    let axial = x.simd_eq(0.0) | y.simd_eq(0.0);
    let mut off = x + y;
    if !(axial | outside).all_true() {
        for k in 0..S::f64s::N {
            if outside[k] == 0 && axial[k] == 0 {
                off[k] = x[k].hypot(y[k]);
            }
        }
    }
    outside.select(S::f64s::splat(simd, f64::INFINITY), off)
}

#[inline(always)]
fn lane_bits<S: Simd>(mask: S::mask64s) -> u64 {
    let mut bits = 0;
    for k in 0..S::f64s::N {
        bits |= u64::from(mask[k] != 0) << k;
    }
    bits
}

/// Static dispatch leaves no callbacks in non-verification sweeps.
pub(super) trait Removal {
    #[inline]
    fn removed(&mut self, cell: usize, lo: f64, hi: f64) {
        self.removed_bands(cell, std::iter::once((lo, hi)));
    }
    /// One callback per cell so simultaneous flute contact across gaps adds up.
    fn removed_bands(&mut self, _cell: usize, _bands: impl Iterator<Item = (f64, f64)> + Clone) {}
    fn advanced(&mut self, _from: [f64; 3], _to: [f64; 3]) {}
}
impl Removal for () {}

impl Segment {
    #[inline]
    pub(super) fn sloping(&self) -> bool {
        !self.vertical && (self.to[2] - self.from[2]).abs() > 1e-9
    }

    // The circle cut by the vertical plane of travel has horizontal
    // half-width sqrt(radius² - cross_track²). Work in segment parameters.
    #[inline]
    pub(super) fn chord(&self, x: f64, y: f64, radius: f64) -> (f64, f64) {
        let (x, y) = (x - self.from[0], y - self.from[1]);
        let mid = (x * self.dx + y * self.dy) / self.len2;
        let cross = x * self.dy - y * self.dx;
        let half = ((radius * radius - cross * cross / self.len2) / self.len2).sqrt();
        (mid, half)
    }

    #[inline]
    pub(super) fn at(&self, x: f64, y: f64, t: f64) -> Projection<f64> {
        let px = self.from[0] + self.dx * t;
        let py = self.from[1] + self.dy * t;
        let z = self.from[2] + (self.to[2] - self.from[2]) * t;
        Projection { cx: x, px, py, z, off2: (x - px).powi(2) + (y - py).powi(2) }
    }

    /// The deepest ball contact is tangent to the sloping path, or
    /// at an end cap. The nearest XY station is only correct at level Z.
    #[inline]
    pub(super) fn ball_station(&self, x: f64, y: f64, radius: f64) -> Option<Projection<f64>> {
        let (mid, half) = self.chord(x, y, radius);
        if !(mid + half >= 0. && mid - half <= 1.) {
            return None;
        }
        let dz = self.to[2] - self.from[2];
        let t = (mid - half * dz / (self.len2 + dz * dz).sqrt()).clamp(0., 1.);
        Some(self.at(x, y, t))
    }

    #[inline]
    pub(super) fn project(&self, cx: f64, cy: f64) -> Projection<f64> {
        let Self { from, to, dx, dy, len2, vertical } = *self;
        let t = if vertical { 0.0 } else { (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0) };
        let px = from[0] + dx * t;
        let py = from[1] + dy * t;
        let z = if vertical { from[2].min(to[2]) } else { from[2] + (to[2] - from[2]) * t };
        let (ox, oy) = (cx - px, cy - py);
        Projection { cx, px, py, z, off2: ox * ox + oy * oy }
    }

    // Native f64x2 on NEON/SSE4.2, f64x4 on AVX2. Match scalar evaluation
    // order, including the division, signed zero at the clamp and no FMA.
    #[inline(always)]
    #[allow(clippy::cast_precision_loss)]
    pub(super) fn project_chunk<S: Simd>(&self, simd: S, i: usize, left: f64, cw: f64, cy: f64) -> Projection<S::f64s> {
        let Self { from, to, dx, dy, len2, vertical } = *self;
        let v = |x| S::f64s::splat(simd, x);
        let cx = v(left) + (S::f64s::from_fn(simd, |k| (i + k) as f64) + 0.5) * cw;
        let t = if vertical {
            v(0.0)
        } else {
            let t = ((cx - from[0]) * dx + (cy - from[1]) * dy) / len2;
            t.simd_lt(0.0).select(v(0.0), t.simd_gt(1.0).select(v(1.0), t))
        };
        let px = v(from[0]) + v(dx) * t;
        let py = v(from[1]) + v(dy) * t;
        let z = if vertical { v(from[2].min(to[2])) } else { v(from[2]) + v(to[2] - from[2]) * t };
        let (ox, oy) = (cx - px, v(cy) - py);
        Projection { cx, px, py, z, off2: ox * ox + oy * oy }
    }
}

/// Sparse conservative overrides. Keep the membership bits with the map, including
/// across clone, replacement and take. Only values can be borrowed mutably.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NonDiscIntervals {
    entries: FxHashMap<usize, Vec<(f64, f64)>>,
    present: Vec<u64>,
}

impl NonDiscIntervals {
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn keys(&self) -> impl Iterator<Item = &usize> {
        self.entries.keys()
    }

    #[inline]
    pub fn contains_key(&self, &cell: &usize) -> bool {
        self.present.get(cell / 64).is_some_and(|&word| word & (1_u64 << (cell % 64)) != 0)
    }

    /// Low bit corresponds to base_cell, including chunks straddling two words.
    #[inline]
    fn interval_presence_mask(&self, base_cell: usize, width: usize) -> u64 {
        debug_assert!((1..=64).contains(&width));
        let (word, shift) = (base_cell / 64, base_cell % 64);
        let mut bits = self.present.get(word).copied().unwrap_or(0) >> shift;
        if shift + width > 64 {
            bits |= self.present.get(word + 1).copied().unwrap_or(0) << (64 - shift);
        }
        bits & (u64::MAX >> (64 - width))
    }

    #[inline]
    pub fn get(&self, cell: &usize) -> Option<&Vec<(f64, f64)>> {
        if !self.contains_key(cell) {
            return None;
        }
        self.entries.get(cell)
    }

    fn get_mut(&mut self, cell: &usize) -> Option<&mut Vec<(f64, f64)>> {
        if !self.contains_key(cell) {
            return None;
        }
        self.entries.get_mut(cell)
    }

    pub fn insert(&mut self, cell: usize, spans: Vec<(f64, f64)>) {
        let word = cell / 64;
        if self.present.len() <= word {
            self.present.resize(word + 1, 0);
        }
        self.entries.insert(cell, spans);
        self.present[word] |= 1_u64 << (cell % 64);
    }

    pub fn remove(&mut self, cell: &usize) {
        if self.contains_key(cell) {
            self.entries.remove(cell);
            self.present[*cell / 64] &= !(1_u64 << (*cell % 64));
        }
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.present.clear();
    }
}

impl IntoIterator for NonDiscIntervals {
    type Item = (usize, Vec<(f64, f64)>);
    type IntoIter = std::collections::hash_map::IntoIter<usize, Vec<(f64, f64)>>;

    fn into_iter(self) -> Self::IntoIter {
        self.entries.into_iter()
    }
}

impl<'a> IntoIterator for &'a NonDiscIntervals {
    type Item = (&'a usize, &'a Vec<(f64, f64)>);
    type IntoIter = std::collections::hash_map::Iter<'a, usize, Vec<(f64, f64)>>;

    fn into_iter(self) -> Self::IntoIter {
        self.entries.iter()
    }
}

/// The stock as a height field: the removed depth at each cell, mm below the top of the stock.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Field {
    pub nx: usize,
    pub ny: usize,
    pub width: f64,
    pub height: f64,
    /// How thick the stock is, so the field can say what fraction of it has come off.
    pub stock: f64,
    /// The mean depth the field started at, mm: 0 for a blank whose material starts at the top of
    /// the box it is drawn in (every flat job, every round blank), and more where a section leaves
    /// part of the box empty — a 4th-axis bar stands below the datum its index is planned in, and
    /// the cells beside it hold nothing at all.
    pub pristine: f64,
    /// Where the material's own surface stood when the field was built, mm below the datum: 0 for
    /// a blank that reaches the top of its box, and where the bar's face is at this index for one
    /// that does not. [`Field::deepest`] reports a cut from here, so a bar's face is not a cut.
    pub surface: f64,
    /// How thick the material at this index is, mm — the section's own height, where the box
    /// drawn round it is taller. [`Field::removed_fraction`] divides by this.
    pub solid: f64,
    /// 1 where there is material to cut, 0 where the section leaves the box empty. Every cell of a
    /// box blank is 1, which is what every field was before a bar had a section.
    pub material: Vec<u8>,
    pub depth: Vec<f64>,
    /// **Where each column's material ends**, mm below the top of the stock. `None` for a stock
    /// whose material reaches its own floor — every blank, every bar section, and every field this
    /// build drew before a carried stock existed — and `Some` for a **carried** stock: the block
    /// the previous setup cut, turned over, whose columns hold material from [`Field::depth`] down
    /// to here and are open below.
    ///
    /// A single depth channel cannot say this. The block turned over holds `t − d` mm of material
    /// in a column setup A cut `d` mm into; a lone height map can only draw that column either
    /// hanging from the top (depth 0, material `0 .. t − d`) or resting on the floor (depth `d`,
    /// material `d .. t`), and the two readings disagree about *where* the remnant sits. The
    /// planner read the first and the simulator the second, so a facing pass was credited with
    /// material the playback still showed standing — and a pass shallow enough to leave the
    /// remnant standing was credited with opening the mouth. Carrying the end as a second channel
    /// makes the two readings one: the material in a cell is `depth .. end`, whoever reads it.
    pub end: Option<Vec<f64>>,
    /// How much of each cell the cutter's edge reached: 1 well inside the disc, a half on the
    /// rim, 0 a cell outside it. The depth is all-or-nothing, but this says *where* the rim ran,
    /// so a wall can be drawn between two cell centres instead of snapped to the grid.
    pub cover: Vec<f64>,
    /// R12-P1-04: Sparse multi-band depth intervals `[lo, hi]` (sorted, non-overlapping, mm below
    /// stock top) for split rotary columns separated by internal voids. Empty for ordinary single-
    /// band stocks (zero overhead). When the near band is machined through, [`Field::cut`] exposes
    /// the next deeper band so simulation and checks see the surviving far web!
    pub split_bands: FxHashMap<usize, Vec<(f64, f64)>>,
    /// R12-P1-05 & R13-P0-04: Analytical disc removals `([x, y], radius, d_lo, d_hi)` (depth
    /// interval removed from the stock) for drills/bores of ANY diameter, carried through flips &
    /// rotary replay so partial-cell boundaries never over-credit disjoint neighboring holes AND
    /// attachment verification never overlooks subcell bridge severances!
    pub subcell_holes: Vec<([f64; 2], f64, f64, f64)>,
    /// R15-P0-02..04: Sparse conservative non-disc surviving depth interval sets `[(lo, hi), ...]`
    /// for any cell whose raster `depth`/`floor`/`split_intervals` was advanced or wiped by a
    /// partially-covering disc cut. Preserves disjoint surviving webs and internal voids across
    /// split rotary columns, blind drills, flat flips, oblique projections, and merges while
    /// `cam.edges` and simulation still read exact centre-hit raster geometry.
    pub non_disc_intervals: NonDiscIntervals,
    /// R16-P0-01 & R17-P0-01: Analytical swept motion cuts storing exact sloping depths, true
    /// physical cutter radius & tip profile, and optional region clip restriction.
    pub subcell_capsules: Vec<SweptCut>,
    /// R17-P0-06B: Partial region cuts `(region, d_lo, d_hi)` whose boundary fell inside cells so
    /// attachment verification accounts for exact region removal across bridges.
    pub subcell_regions: Vec<(cam_core::region::Region, f64, f64)>,
    /// R17-P1-01: Clip regions referenced by `SweptCut::clip_idx` (`cut_operation_in`).
    pub clip_regions: Vec<cam_core::region::Region>,
    /// R17-P0-02: Analytical cuts carried from oblique rotary setups (`A0 <-> A90`, etc.).
    pub oblique_cuts: Vec<ObliqueCut>,
    /// R18-P0-06: Analytical region cuts carried from oblique rotary setups (`A0 <-> A90`, etc.).
    pub oblique_regions: Vec<ObliqueRegion>,
    /// R18-P2-01: Unbounded O(1) canonical index for constant-Z `SweptCut` deduplication across
    /// arbitrarily long repeated contours (eliminating the 256-segment scan horizon!).
    swept_const_index: FxHashMap<[u64; 10], Vec<usize>>,
    /// R21-P0-02: Exact physical blank cross-section in this field's `(Y, depth)` frame so
    /// attachment verification enforces true depth-dependent physical blank boundaries instead of
    /// mistaking conservative full-cell entry extrema for solid flank stock!
    pub blank_section: Option<BlankSectionConstraint>,
}

/// Depth-dependent physical blank cross-section constraint for rotary blanks (R21-P0-02).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BlankSectionConstraint {
    Cylinder {
        axis_depth: f64,
        y_c: f64,
        z_c: f64,
        radius: f64,
    },
    Rect {
        axis_depth: f64,
        sa: f64,
        ca: f64,
        cy: f64,
        cz: f64,
        hw: f64,
        hh: f64,
    },
}

impl BlankSectionConstraint {
    /// Exact physical Y span `[y_min, y_max]` occupied by the blank at depth `zm` below stock top.
    /// Returns `None` if depth `zm` lies completely outside the blank cross-section.
    pub fn y_span_at_depth(&self, zm: f64) -> Option<(f64, f64)> {
        match *self {
            BlankSectionConstraint::Cylinder { axis_depth, y_c, z_c, radius } => {
                let z_t = axis_depth - zm;
                let dz = z_t - z_c;
                let rem2 = radius * radius - dz * dz;
                if rem2 <= 0.0 {
                    return None;
                }
                let dy = rem2.sqrt();
                Some((y_c - dy, y_c + dy))
            }
            BlankSectionConstraint::Rect { axis_depth, sa, ca, cy, cz, hw, hh } => {
                // Physical section inequalities at fixed `z_t = axis_depth - zm`:
                //   y * ca + z_t * sa in [cy - hw, cy + hw]
                //  -y * sa + z_t * ca in [cz - hh, cz + hh]
                let z_t = axis_depth - zm;
                let clip_y = |lo: f64, hi: f64, coeff: f64, offset: f64, half: f64| -> Option<(f64, f64)> {
                    if coeff.abs() <= 1e-12 {
                        if offset.abs() <= half { Some((lo, hi)) } else { None }
                    } else {
                        let t1 = (-half - offset) / coeff;
                        let t2 = (half - offset) / coeff;
                        let a = lo.max(t1.min(t2));
                        let b = hi.min(t1.max(t2));
                        (b > a + 1e-7).then_some((a, b))
                    }
                };
                clip_y(-1e9, 1e9, ca, z_t * sa - cy, hw)
                    .and_then(|(lo, hi)| clip_y(lo, hi, -sa, z_t * ca - cz, hh))
            }
        }
    }

    /// R30-P0-02: Guaranteed physical Y intersection across `[za, zb]` for `InnerCertified` / `Eroded`
    /// (`S_inner ⊆ S_true`). Both Cylinder and Rect sections are convex in `(Y, depth)`, so the
    /// intersection across `[za, zb]` is exact as `span(za) ∩ span(zb)`.
    pub fn y_span_intersection_over_slab(&self, za: f64, zb: f64) -> Option<(f64, f64)> {
        let (pa0, pa1) = self.y_span_at_depth(za)?;
        let (pb0, pb1) = self.y_span_at_depth(zb)?;
        let y0 = pa0.max(pb0);
        let y1 = pa1.min(pb1);
        (y1 > y0 + 1e-7).then_some((y0, y1))
    }

    /// R30-P0-02: Enclosing physical Y union across `[za, zb]` for `OuterSurvivor` (`S_true ⊆ S_outer`),
    /// preserving ALL surviving material anywhere in `[za, zb]` (including cylinder bottom remnants!).
    pub fn y_span_union_over_slab(&self, za: f64, zb: f64) -> Option<(f64, f64)> {
        let z_lo = za.min(zb);
        let z_hi = za.max(zb);
        match *self {
            BlankSectionConstraint::Cylinder { axis_depth, z_c, .. } => {
                // Cylinder center is at depth `axis_depth - z_c`; maximum chord width over `[z_lo, z_hi]`
                // is attained strictly at the depth closest to `axis_depth - z_c`.
                let z_best = (axis_depth - z_c).clamp(z_lo, z_hi);
                self.y_span_at_depth(z_best)
            }
            BlankSectionConstraint::Rect { axis_depth, sa, ca, cy, cz, hw, hh } => {
                // Exact Y projection of `(rotated_rect ∩ {z_lo <= depth <= z_hi})`: its extrema are
                // attained at the slab boundary intersections `z_lo`, `z_hi` and any bar corners inside `[z_lo, z_hi]`.
                let mut y_min = f64::INFINITY;
                let mut y_max = f64::NEG_INFINITY;
                for z_end in [z_lo, z_hi] {
                    if let Some((a, b)) = self.y_span_at_depth(z_end) {
                        y_min = y_min.min(a);
                        y_max = y_max.max(b);
                    }
                }
                for &du in &[-hw, hw] {
                    for &dv in &[-hh, hh] {
                        let u = cy + du;
                        let v = cz + dv;
                        let y_v = u * ca - v * sa;
                        let z_t = u * sa + v * ca;
                        let depth_v = axis_depth - z_t;
                        if depth_v >= z_lo - 1e-7 && depth_v <= z_hi + 1e-7 {
                            y_min = y_min.min(y_v);
                            y_max = y_max.max(y_v);
                        }
                    }
                }
                (y_min.is_finite() && y_max.is_finite() && y_max > y_min + 1e-7).then_some((y_min, y_max))
            }
        }
    }

    /// R30-P0-02: Exact 3D blank cross-section containment at `(py, zm)` for surviving-witness checks.
    pub fn contains_yz(&self, py: f64, zm: f64) -> bool {
        self.y_span_at_depth(zm)
            .is_some_and(|(y0, y1)| py >= y0 - 1e-7 && py <= y1 + 1e-7)
    }
}

/// The cells a field over `size` at `cell_mm` needs, `[nx, ny]`: as close to `cell_mm` as the
/// stock divides into, never fewer than two on either axis.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
pub fn cells_for(size: [f64; 3], cell_mm: f64) -> [usize; 2] {
    let (w, h) = (size[0].max(1e-3), size[1].max(1e-3));
    let nx = ((w / cell_mm).round() as usize).max(2);
    let ny = ((h / cell_mm).round() as usize).max(2);
    [nx, ny]
}

impl Field {
    /// A field for a stock of `size` millimetres at the resolution the viewport draws:
    /// [`FIELD_SIDE`] cells across its longer side, and square cells no bigger than
    /// [`FIELD_CELL_MM`].
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn for_stock(size: [f64; 3]) -> Self {
        let (w, h) = (size[0].max(1e-3), size[1].max(1e-3));
        // The longer side carries FIELD_SIDE cells and the cells are square, so both sides share
        // one step.
        let long = w.max(h);
        let step = (long / FIELD_SIDE as f64).min(FIELD_CELL_MM);
        let nx = ((w / step).round() as usize).clamp(2, FIELD_SIDE * 4);
        let ny = ((h / step).round() as usize).clamp(2, FIELD_SIDE * 4);
        Field::filled(nx, ny, w, h, size[2].max(1e-3))
    }

    /// A field for a stock of `size` millimetres with cells of `cell_mm`: the grid
    /// `cam.sim.reset` reports. The caller checks the cell count against [`MAX_CELLS`] first
    /// ([`cells_for`] says what it would be).
    pub fn at_cell(size: [f64; 3], cell_mm: f64) -> Self {
        let [nx, ny] = cells_for(size, cell_mm);
        Field::filled(nx, ny, size[0].max(1e-3), size[1].max(1e-3), size[2].max(1e-3))
    }

    fn filled(nx: usize, ny: usize, width: f64, height: f64, stock: f64) -> Self {
        Field {
            nx,
            ny,
            width,
            height,
            stock,
            pristine: 0.0,
            surface: 0.0,
            solid: stock,
            material: vec![1; nx * ny],
            depth: vec![0.0; nx * ny],
            end: None,
            cover: vec![0.0; nx * ny],
            split_bands: FxHashMap::default(),
            subcell_holes: Vec::new(),
            non_disc_intervals: NonDiscIntervals::default(),
            subcell_capsules: Vec::new(),
            subcell_regions: Vec::new(),
            clip_regions: Vec::new(),
            oblique_cuts: Vec::new(),
            oblique_regions: Vec::new(),
            swept_const_index: FxHashMap::default(),
            blank_section: None,
        }
    }

    /// **Give every cell an end**: how far below the top its material reaches, mm. A carried stock
    /// calls this with the previous setup's far face; every other stock reaches its own floor and
    /// leaves [`Field::end`] `None`, so a blank pays nothing for a channel it does not use.
    ///
    /// A vector of the wrong length is ignored rather than panicking: a field with an end the map
    /// does not cover would report material in cells it has no answer for.
    pub fn with_ends(mut self, ends: Vec<f64>) -> Self {
        if ends.len() == self.depth.len() {
            self.end = Some(ends.into_iter().map(|e| e.clamp(0.0, self.stock)).collect());
        }
        self
    }

    /// Where the material in one cell ends, mm below the top: the stock's own floor unless the
    /// field carries per-cell ends (a carried stock).
    pub fn end_at(&self, cell: usize) -> f64 {
        self.end.as_ref().map_or(self.stock, |e| e[cell])
    }

    /// True when this simulation field holds one or more multi-band split rotary columns.
    pub fn has_split_bands(&self) -> bool {
        !self.split_bands.is_empty()
    }

    /// **How much material stands in one cell**, mm: total surviving thickness across all intact
    /// bands in this column (or `end_at - depth` for ordinary single-band cells).
    pub fn material_left(&self, cell: usize) -> f64 {
        if let Some(spans) = self.split_bands.get(&cell) {
            return spans.iter().map(|&(lo, hi)| (hi - lo).max(0.0)).sum();
        }
        (self.end_at(cell) - self.depth[cell]).max(0.0)
    }

    /// R15-P1-03: Advance the top surface of any sparse conservative non-disc surviving interval
    /// set in `cell` down to at least `taken` mm below stock top (shared by EVERY swept and
    /// analytic non-disc cut!).
    /// Advances the top of conservative `non_disc_intervals[cell]` to `taken`.
    /// Returns `true` iff any interval in `cell` was modified or removed (R18-P1-03).
    pub fn advance_non_disc_top(&mut self, cell: usize, taken: f64) -> bool {
        if self.non_disc_intervals.is_empty() || !taken.is_finite() || taken <= 0.0 {
            return false;
        }
        let Some(spans) = self.non_disc_intervals.get_mut(&cell) else {
            return false;
        };
        let mut modified = false;
        spans.retain_mut(|(lo, hi)| {
            if taken > *lo + 1e-9 {
                *lo = taken;
                modified = true;
            }
            let keep = *hi - *lo > 1e-5;
            if !keep {
                modified = true;
            }
            keep
        });
        if spans.is_empty() {
            self.non_disc_intervals.remove(&cell);
            modified = true;
        }
        modified
    }

    /// A field that starts on the **section** a 4th-axis blank really is at one index, rather than
    /// on the top of the box drawn round it.
    ///
    /// `top` is where the material's own surface stands, mm below the field's datum, `solid` how
    /// thick the material at this index is, and `inside` says whether the section covers a cell. A
    /// cell the bar does not cover holds no material: it starts at the full thickness, which no
    /// cut can deepen, and it is not counted in what the program removed.
    ///
    /// A blank whose section **is** the box (every flat job, and round stock as this model reads
    /// it) is `Field::at_cell`: `top = 0`, `solid = stock`, every cell inside — the identical
    /// field, which is what keeps every program that already exists looking the same.
    pub fn on_section(size: [f64; 3], cell_mm: f64, top: f64, solid: f64, inside: impl Fn(f64, f64) -> bool) -> Self {
        let mut f = Field::at_cell(size, cell_mm);
        let stock = f.stock;
        let top = top.clamp(0.0, stock);
        for j in 0..f.ny {
            for i in 0..f.nx {
                let [x, y] = f.cell_centre(i, j);
                let cell = j * f.nx + i;
                if inside(x, y) {
                    f.depth[cell] = top;
                    f.material[cell] = 1;
                } else {
                    f.depth[cell] = stock;
                    f.material[cell] = 0;
                }
            }
        }
        let cells = f.depth.len().max(1) as f64;
        f.pristine = f.depth.iter().sum::<f64>() / cells;
        f.surface = top;
        f.solid = solid.max(1e-9);
        f
    }

    /// The size of one cell, mm.
    pub fn cell_size(&self) -> [f64; 2] {
        [self.width / self.nx as f64, self.height / self.ny as f64]
    }

    /// The X and Y of a cell's centre, mm in the stock frame.
    pub fn cell_centre(&self, i: usize, j: usize) -> [f64; 2] {
        let [cw, ch] = self.cell_size();
        #[allow(clippy::cast_precision_loss)]
        [(-self.width / 2.0 + (i as f64 + 0.5) * cw), (-self.height / 2.0 + (j as f64 + 0.5) * ch)]
    }

    /// This field drawn on a grid `factor` cells a cell: each `factor × factor` block of cells
    /// becomes one, holding the deepest depth in the block.
    ///
    /// This is the viewport's far zoom. The field's own cells are a tenth of a millimetre because
    /// that is what the cutter's swept disc needs; at the machine's framing that cell is a fifth
    /// of a pixel, and the 814 k triangles the mesh builds from it cost ~8 ms a frame to rasterise
    /// at under a pixel each. Detail finer than the screen is not drawn, so a mesh is built over
    /// this copy instead and the stock costs what can be seen.
    ///
    /// The block keeps the *deepest* cell, not the mean: a block the cutter entered is drawn cut,
    /// so coarsening rounds a cut out by at most one drawn cell and never leaves material standing
    /// where the tool demonstrably went. Coverage is carried the same way, by its deepest value:
    /// the painter reads it to light the walls it finds, and a coarse copy with the coverage
    /// blanked would light a stock the cut never touched.
    pub fn downsampled(&self, factor: usize) -> Field {
        let factor = factor.max(1);
        if factor == 1 {
            return self.clone();
        }
        let mut out = Field::filled(self.nx.div_ceil(factor).max(2), self.ny.div_ceil(factor).max(2), self.width, self.height, self.stock);
        if self.end.is_some() {
            out.end = Some(vec![self.stock; out.depth.len()]);
        }
        self.downsample_into(&mut out, factor, CellRect::whole(self.nx, self.ny));
        out
    }

    fn swept_const_key(cut: &SweptCut) -> [u64; 10] {
        let q = |v: f64| -> u64 { ((v * 1e4).round() as i64) as u64 };
        let p0 = [q(cut.a[0]), q(cut.a[1])];
        let p1 = [q(cut.b[0]), q(cut.b[1])];
        let (a, b) = if p0 <= p1 { (p0, p1) } else { (p1, p0) };
        let (t0, t1, t2) = match cut.tip {
            Tip::Flat => (0u64, 0u64, 0u64),
            Tip::Ball(ball) => (1u64, q(ball.radius), 0u64),
            Tip::Cone(cone) => (2u64, q(cone.tip_radius), q(cone.cot)),
            Tip::Bull(bull) => (3u64, q(bull.flat_radius), q(bull.corner_radius)),
        };
        [
            a[0],
            a[1],
            b[0],
            b[1],
            q(cut.radius),
            t0,
            t1,
            t2,
            u64::from(cut.flipped),
            cut.clip_idx.map_or(u64::MAX, |i| i as u64),
        ]
    }

    /// Clear `subcell_capsules` and its O(1) deduplication index together.
    pub fn clear_swept_cuts(&mut self) {
        self.subcell_capsules.clear();
        self.swept_const_index.clear();
    }

    /// Rebuild the O(1) deduplication index after bulk-replacing `subcell_capsules`.
    pub fn rebuild_swept_index(&mut self) {
        self.swept_const_index.clear();
        for (idx, cut) in self.subcell_capsules.iter().enumerate() {
            if cut.indexable_sweep() {
                self.swept_const_index.entry(Self::swept_const_key(cut)).or_default().push(idx);
            }
        }
    }

    /// Unbounded O(1) deduplicating push for analytical `SweptCut` records (R18-P2-01): repeated
    /// constant-Z passes over the same `(a, b, radius, tip, flipped, clip_idx)` merge their depth
    /// range in-place regardless of contour segment count (works for 257+ segment contours!).
    pub fn push_swept_cut(&mut self, cut: SweptCut) {
        if !cut.radius.is_finite() || cut.radius <= 1e-6 {
            return;
        }
        let (lo, hi) = cut.depth_envelope();
        if hi - lo <= 1e-5 {
            return;
        }
        if cut.indexable_sweep() {
            let key = Self::swept_const_key(&cut);
            let same_exact_geom = |a: &SweptCut, b: &SweptCut| -> bool {
                a.is_exact_const()
                    && a.chord_err == b.chord_err
                    && a.arc == b.arc
                    && (a.arc.is_none() || (a.a == b.a && a.b == b.b))
                    && a.flipped == b.flipped
                    && a.clip_idx == b.clip_idx
                    && a.radius == b.radius
                    && a.tip == b.tip
                    && ((a.a[0] == b.a[0] && a.a[1] == b.a[1] && a.b[0] == b.b[0] && a.b[1] == b.b[1])
                        || (a.a[0] == b.b[0] && a.a[1] == b.b[1] && a.b[0] == b.a[0] && a.b[1] == b.a[1]))
            };
            let intervals_mergeable = |tip: Tip, lo1: f64, hi1: f64, lo2: f64, hi2: f64| -> bool {
                if matches!(tip, Tip::Flat) {
                    lo2 <= hi1 && lo1 <= hi2
                } else {
                    // R37-P1-04: Curved tips only merge under exact interval containment!
                    (lo1 <= lo2 && hi1 >= hi2) || (lo2 <= lo1 && hi2 >= hi1)
                }
            };
            // R38-P2-02: Permutation-invariant fixpoint merge across ALL exact-geometry records in
            // the same bucket so 3+ intervals (e.g. [0,2], [1,4], [0,5] in any of 6 orders) always
            // converge to the identical canonical minimal record set and checksum!
            let mut merged_into: Option<usize> = None;
            if let Some(bucket) = self.swept_const_index.get(&key) {
                for &idx in bucket {
                    if let Some(existing) = self.subcell_capsules.get_mut(idx)
                        && same_exact_geom(existing, &cut)
                        && intervals_mergeable(cut.tip, existing.d_lo_a, existing.d_hi_a, cut.d_lo_a, cut.d_hi_a)
                    {
                        let new_lo = existing.d_lo_a.min(cut.d_lo_a);
                        let new_hi = existing.d_hi_a.max(cut.d_hi_a);
                        existing.d_lo_a = new_lo;
                        existing.d_lo_b = new_lo;
                        existing.d_hi_a = new_hi;
                        existing.d_hi_b = new_hi;
                        merged_into = Some(idx);
                        break;
                    }
                }
            }
            if let Some(mut keep_idx) = merged_into {
                loop {
                    let keep_cut = self.subcell_capsules[keep_idx];
                    let absorb_idx = self.swept_const_index.get(&key).and_then(|bucket| {
                        bucket.iter().copied().find(|&other_idx| {
                            other_idx != keep_idx
                                && self.subcell_capsules.get(other_idx).is_some_and(|other| {
                                    same_exact_geom(other, &keep_cut)
                                        && intervals_mergeable(
                                            keep_cut.tip,
                                            keep_cut.d_lo_a,
                                            keep_cut.d_hi_a,
                                            other.d_lo_a,
                                            other.d_hi_a,
                                        )
                                })
                        })
                    });
                    let Some(rm_idx) = absorb_idx else {
                        break;
                    };
                    let other = self.subcell_capsules[rm_idx];
                    let new_lo = keep_cut.d_lo_a.min(other.d_lo_a);
                    let new_hi = keep_cut.d_hi_a.max(other.d_hi_a);
                    {
                        let keeper = &mut self.subcell_capsules[keep_idx];
                        keeper.d_lo_a = new_lo;
                        keeper.d_lo_b = new_lo;
                        keeper.d_hi_a = new_hi;
                        keeper.d_hi_b = new_hi;
                    }
                    // Swap-remove `rm_idx` from `subcell_capsules` and keep `swept_const_index` exact!
                    let last_idx = self.subcell_capsules.len() - 1;
                    self.subcell_capsules.swap_remove(rm_idx);
                    if let Some(b) = self.swept_const_index.get_mut(&key) {
                        b.retain(|&i| i != rm_idx);
                    }
                    if last_idx != rm_idx {
                        let moved_cut = self.subcell_capsules[rm_idx];
                        if moved_cut.indexable_sweep() {
                            let moved_key = Self::swept_const_key(&moved_cut);
                            if let Some(mb) = self.swept_const_index.get_mut(&moved_key) {
                                for slot in mb.iter_mut() {
                                    if *slot == last_idx {
                                        *slot = rm_idx;
                                    }
                                }
                            }
                        }
                        if keep_idx == last_idx {
                            keep_idx = rm_idx;
                        }
                    }
                }
                return;
            }
            let idx = self.subcell_capsules.len();
            self.subcell_capsules.push(cut);
            self.swept_const_index.entry(key).or_default().push(idx);
            return;
        }
        self.subcell_capsules.push(cut);
    }

    /// Bring `out` — a downsampled copy of this field at `factor` cells a cell — up to date over
    /// `rect` of *this* field's cells: the region a simulation step cut.
    ///
    /// A step then costs the cells it touched rather than a pass over the stock, which is what
    /// makes a coarse copy cheap enough to stay in step with playback instead of lagging behind
    /// the cut. `rect` is widened to whole blocks, so no drawn cell is left half recomputed.
    pub fn downsample_into(&self, out: &mut Field, factor: usize, rect: CellRect) {
        let factor = factor.max(1);
        if out.nx == 0 || out.ny == 0 {
            return;
        }
        // R17-P2-02 & R18-P0-06: Keep all analytical obstacle channels synchronized on incremental
        // updates so `downsample_into` matches a fresh `downsampled()` identically!
        out.subcell_holes = self.subcell_holes.clone();
        out.subcell_capsules = self.subcell_capsules.clone();
        out.subcell_regions = self.subcell_regions.clone();
        out.clip_regions = self.clip_regions.clone();
        out.oblique_cuts = self.oblique_cuts.clone();
        out.oblique_regions = self.oblique_regions.clone();
        out.swept_const_index = self.swept_const_index.clone();
        out.blank_section = self.blank_section;
        let i0 = rect.i0 / factor;
        let i1 = rect.i1.div_ceil(factor).min(out.nx);
        let j0 = rect.j0 / factor;
        let j1 = rect.j1.div_ceil(factor).min(out.ny);
        for j in j0..j1 {
            for i in i0..i1 {
                let mut deep = 0.0_f64;
                let mut cov = 0.0_f64;
                let mut least = f64::INFINITY;
                for jj in j * factor..((j + 1) * factor).min(self.ny) {
                    for ii in i * factor..((i + 1) * factor).min(self.nx) {
                        let at = jj * self.nx + ii;
                        deep = deep.max(self.depth[at]);
                        cov = cov.max(self.cover[at]);
                        if let Some(e) = &self.end {
                            least = least.min(e[at]);
                        }
                    }
                }
                out.depth[j * out.nx + i] = deep;
                out.cover[j * out.nx + i] = cov;
                let dst_idx = j * out.nx + i;
                if self.end.is_some() {
                    // A carried stock's coarse copy keeps the **shallowest** end in the block: a
                    // drawn cell that hangs deeper than the block's own material would show
                    // material under an opening the block does not have.
                    if let Some(e) = out.end.as_mut() {
                        e[dst_idx] = least.min(self.stock);
                    }
                }
                // R13-P1-05: Preserve multi-band split-stock structure across downsampling by
                // conservatively aggregating all surviving bands in the coarse block!
                if !self.split_bands.is_empty() || out.split_bands.contains_key(&dst_idx) {
                    let mut spans: Vec<(f64, f64)> = Vec::new();
                    let mut had_split = false;
                    for jj in j * factor..((j + 1) * factor).min(self.ny) {
                        for ii in i * factor..((i + 1) * factor).min(self.nx) {
                            let at = jj * self.nx + ii;
                            if let Some(sb) = self.split_bands.get(&at) {
                                had_split = true;
                                spans.extend_from_slice(sb);
                            } else {
                                let lo = self.depth[at];
                                let hi = self.end_at(at);
                                if hi - lo > 1e-5 {
                                    spans.push((lo, hi));
                                }
                            }
                        }
                    }
                    if had_split && !spans.is_empty() {
                        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
                        let mut merged: Vec<(f64, f64)> = Vec::with_capacity(spans.len());
                        for (lo, hi) in spans {
                            if let Some(last) = merged.last_mut()
                                && lo <= last.1 + 1e-5
                            {
                                last.1 = last.1.max(hi);
                            } else {
                                merged.push((lo, hi));
                            }
                        }
                        if merged.len() >= 2 {
                            out.depth[dst_idx] = merged[0].0;
                            if let Some(e) = out.end.as_mut() {
                                e[dst_idx] = merged[0].1;
                            }
                            out.split_bands.insert(dst_idx, merged);
                        } else if let Some(&(lo, hi)) = merged.first() {
                            // R14-P1-04: Never leave the preliminary shallowest-end approximation
                            // behind when mixed split + unsplit cells merge into one interval!
                            out.depth[dst_idx] = lo;
                            if let Some(e) = out.end.as_mut() {
                                e[dst_idx] = hi;
                            }
                            out.split_bands.remove(&dst_idx);
                        } else {
                            out.split_bands.remove(&dst_idx);
                        }
                    } else {
                        out.split_bands.remove(&dst_idx);
                    }
                }
                // R16-P1-03: Conservatively aggregate `non_disc_intervals` across the coarse block!
                if !self.non_disc_intervals.is_empty() || out.non_disc_intervals.contains_key(&dst_idx) {
                    let mut nd_spans: Vec<(f64, f64)> = Vec::new();
                    let mut had_nd = false;
                    for jj in j * factor..((j + 1) * factor).min(self.ny) {
                        for ii in i * factor..((i + 1) * factor).min(self.nx) {
                            let at = jj * self.nx + ii;
                            if let Some(nd) = self.non_disc_intervals.get(&at) {
                                had_nd = true;
                                nd_spans.extend_from_slice(nd);
                            } else if let Some(sb) = self.split_bands.get(&at) {
                                nd_spans.extend_from_slice(sb);
                            } else {
                                let lo = self.depth[at];
                                let hi = self.end_at(at);
                                if hi - lo > 1e-5 {
                                    nd_spans.push((lo, hi));
                                }
                            }
                        }
                    }
                    if had_nd && !nd_spans.is_empty() {
                        nd_spans.sort_by(|a, b| a.0.total_cmp(&b.0));
                        let mut merged: Vec<(f64, f64)> = Vec::with_capacity(nd_spans.len());
                        for (lo, hi) in nd_spans {
                            if hi - lo <= 1e-5 {
                                continue;
                            }
                            if let Some(last) = merged.last_mut()
                                && lo <= last.1 + 1e-5
                            {
                                last.1 = last.1.max(hi);
                            } else {
                                merged.push((lo, hi));
                            }
                        }
                        if !merged.is_empty() {
                            out.non_disc_intervals.insert(dst_idx, merged);
                        } else {
                            out.non_disc_intervals.remove(&dst_idx);
                        }
                    } else {
                        out.non_disc_intervals.remove(&dst_idx);
                    }
                }
            }
        }
    }

    /// Lower every cell the cutter covers while it runs along one move. The disc is the tool's
    /// radius; the height is the tool's Z at the closest point of the move, so a ramp cuts a
    /// ramp and a plunge cuts where it lands.
    ///
    /// A **cone** cuts to its own outline instead of to a flat: a cell `off` mm from the axis is
    /// taken down to where the flank stands there, `(off − tip_radius) / tan(α/2)` above the point's
    /// depth — so the groove is deepest under the point and shallower towards its edge, which is
    /// what makes the walls of an engraving or a V-carve slope in the mesh.
    ///
    /// Returns the box of the cells whose depth it changed — nothing but a dry pass over air
    /// returns `None` — which is the region a mesh or a picture of the stock has to be rebuilt
    /// for. A cell that was already deeper is not in it.
    pub fn cut(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip) -> Option<CellRect> {
        self.cut_with_snapshot(from, to, radius, tip, Self::snapshot_cell)
    }

    fn snapshot_cell(&self, cell_idx: usize) -> Vec<(f64, f64)> {
        if let Some(sb) = self.split_bands.get(&cell_idx) {
            sb.clone()
        } else {
            let lo = self.depth[cell_idx].clamp(0.0, self.stock);
            let hi = self.end_at(cell_idx).clamp(0.0, self.stock);
            if hi - lo > 1e-5 { vec![(lo, hi)] } else { Vec::new() }
        }
    }

    /// Lower cells under one move while invoking `snapshot_cell` BEFORE mutating any partially
    /// covered cell so `non_disc_intervals` only ever advances by the depth guaranteed across ALL
    /// four corners of the cell (R16-P0-02).
    pub(crate) fn cut_with_snapshot(
        &mut self,
        from: [f64; 3],
        to: [f64; 3],
        radius: f64,
        tip: Tip,
        snapshot_cell: impl FnMut(&Field, usize) -> Vec<(f64, f64)>,
    ) -> Option<CellRect> {
        self.cut_with_snapshot_padded(from, to, radius, 0.0, tip, snapshot_cell)
    }

    /// Like [`Field::cut_with_snapshot`], allowing an approximate `raster_pad` (and Flat raster
    /// tip) ONLY on the raster `depth` grid for legacy pocket-fringe suppression while keeping the
    /// conservative `non_disc_intervals` 4-corner coverage proof strictly bound to the true
    /// physical `(phys_radius, tip)` (R17-P0-04).
    pub(crate) fn cut_with_snapshot_padded(
        &mut self,
        from: [f64; 3],
        to: [f64; 3],
        phys_radius: f64,
        raster_pad: f64,
        tip: Tip,
        snapshot_cell: impl FnMut(&Field, usize) -> Vec<(f64, f64)>,
    ) -> Option<CellRect> {
        self.cut_with_snapshot_padded_arc(from, to, phys_radius, raster_pad, tip, 0.0, snapshot_cell)
    }

    /// Like [`Field::cut_with_snapshot_padded`], contracting the 4-corner guaranteed conservative
    /// removal proof by `chord_err` so arc chord approximations NEVER delete surviving stock inside
    /// the sagitta band (R32-P0-01).
    pub(crate) fn cut_with_snapshot_padded_arc(
        &mut self,
        from: [f64; 3],
        to: [f64; 3],
        phys_radius: f64,
        raster_pad: f64,
        tip: Tip,
        chord_err: f64,
        snapshot_cell: impl FnMut(&Field, usize) -> Vec<(f64, f64)>,
    ) -> Option<CellRect> {
        self.cut_piece::<false, true>(Level::new(), from, to, phys_radius, raster_pad, tip, chord_err, snapshot_cell)
    }

    // Specialize the same projection and depth arithmetic for verification. Tests also
    // instantiate FAST=false to exercise the original hypot and four-corner path.
    #[allow(clippy::too_many_arguments)]
    fn cut_piece<const DEPTH_ONLY: bool, const FAST: bool>(
        &mut self,
        level: Level,
        from: [f64; 3],
        to: [f64; 3],
        phys_radius: f64,
        raster_pad: f64,
        tip: Tip,
        chord_err: f64,
        snapshot_cell: impl FnMut(&Field, usize) -> Vec<(f64, f64)>,
    ) -> Option<CellRect> {
        dispatch!(level, simd => self.cut_piece_simd::<DEPTH_ONLY, FAST, _>(
            simd, from, to, phys_radius, raster_pad, tip, chord_err, snapshot_cell, &mut ()
        ))
    }

    // Depth-only or ordinary cells proven fully covered. Select on strict increases
    // so an equal depth or coverage within tolerance retains its old bits.
    #[inline(always)]
    fn cut_chunk<const DEPTH_ONLY: bool, S: Simd>(
        &mut self, simd: S, start: usize, inside: S::mask64s, raw: S::f64s, removal: &mut impl Removal,
    ) -> S::mask64s {
        let cells = start..start + S::f64s::N;
        let taken = self.end.as_ref().map_or(raw, |ends| {
            raw.min_precise(S::f64s::from_slice(simd, &ends[cells.clone()]))
        });
        let depth = &mut self.depth[cells.clone()];
        let old = S::f64s::from_slice(simd, depth);
        let deeper = inside & taken.simd_gt(old);
        deeper.select(taken, old).store_slice(depth);
        if !deeper.all_false() {
            for k in 0..S::f64s::N {
                if deeper[k] != 0 {
                    removal.removed(start + k, old[k], taken[k]);
                }
            }
        }
        if DEPTH_ONLY {
            return deeper;
        }
        let cover = &mut self.cover[cells];
        let old = S::f64s::from_slice(simd, cover);
        let covered = inside & (old + 1e-9).simd_lt(1.0);
        covered.select(S::f64s::splat(simd, 1.0), old).store_slice(cover);
        deeper | covered
    }

    #[inline(always)]
    fn cut_piece_simd<const DEPTH_ONLY: bool, const FAST: bool, S: Simd>(
        &mut self,
        simd: S,
        from: [f64; 3],
        to: [f64; 3],
        phys_radius: f64,
        raster_pad: f64,
        tip: Tip,
        chord_err: f64,
        mut snapshot_cell: impl FnMut(&Field, usize) -> Vec<(f64, f64)>,
        removal: &mut impl Removal,
    ) -> Option<CellRect> {
        // Leave room for rounding in from.z + dz * t near the surface.
        let z_guard = 8.0 * f64::EPSILON * (1.0 + from[2].abs() + to[2].abs());
        if FAST && z_guard.is_finite() && from[2] >= -1e-9 + z_guard && to[2] >= -1e-9 + z_guard {
            return None;
        }
        let radius = phys_radius;
        let ce = chord_err.max(0.0);
        let [cw, ch] = self.cell_size();
        let r = (phys_radius + raster_pad.max(0.0)).max(cw.min(ch) * 0.5);
        let (hw, hh) = (cw * 0.5, ch * 0.5);
        let flat_level = FAST && tip.is_flat() && from[2] == to[2];
        let flat_depth = (-from[2]).min(self.stock);
        // Squared distance is only a broad rejection. At the rim (including tiny
        // radii whose squares underflow) the original hypot decides membership.
        let reject2 = r * r * (1.0 + 16.0 * f64::EPSILON) + f64::MIN_POSITIVE;
        // Distance to a segment increases by at most the cell half-diagonal.
        // Budget roundoff at the scale of the projection, and never include raster padding.
        // A level bull or truncated cone also has a flat core. The same
        // bound must place all four corners inside that core, including ce.
        let core = match tip {
            Tip::Flat => radius,
            Tip::Bull(b) => radius.min(b.flat_radius),
            Tip::Cone(c) => radius.min(c.tip_radius),
            Tip::Ball(_) => 0.0,
        };
        let inner = if FAST && from[2] == to[2] && core > 0.0 && !DEPTH_ONLY {
            let scale = self.width + self.height + radius.abs() + ce
                + from[0].abs() + from[1].abs() + to[0].abs() + to[1].abs();
            core - ce - hw.hypot(hh) - (1e-9 + 64.0 * f64::EPSILON * scale)
        } else {
            -1.0
        };
        let (x0, x1) = (from[0].min(to[0]) - r, from[0].max(to[0]) + r);
        let (y0, y1) = (from[1].min(to[1]) - r, from[1].max(to[1]) + r);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (i0, i1) =
            ((((x0 + self.width / 2.0) / cw).floor().max(0.0)) as usize, (((x1 + self.width / 2.0) / cw).ceil().min(self.nx as f64)) as usize);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let (j0, j1) =
            ((((y0 + self.height / 2.0) / ch).floor().max(0.0)) as usize, (((y1 + self.height / 2.0) / ch).ceil().min(self.ny as f64)) as usize);
        let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
        let len2 = dx * dx + dy * dy;
        let segment = Segment { from, to, dx, dy, len2, vertical: !(len2 > 0.0) };
        let sloping_ball = segment.sloping() && matches!(tip, Tip::Ball(_));
        let lanes = if FAST && !sloping_ball && !simd.level().is_fallback() { S::f64s::N } else { 1 };
        // A full sweep also needs saturated coverage and the four-corner
        // guarantee. Leave a rounding band for scalar hypot at either boundary.
        let safe_r = if DEPTH_ONLY && tip.is_flat() && from[2].is_finite() && to[2].is_finite() {
            // Depth-only can also lower ramps lane by lane. Full ramps
            // still require the independent corner height at each corner.
            r
        } else if inner > 0.0 && from[2].is_finite() && from[2] < -1e-9 && flat_depth > 1e-9 && flat_depth.is_finite() {
            inner.min(r - cw.min(ch) * 0.5)
        } else {
            0.0
        };
        let interior2 = safe_r * safe_r * (1.0 - 16.0 * f64::EPSILON) - f64::MIN_POSITIVE;
        let mut changed = None;
        for j in j0..j1.min(self.ny) {
            #[allow(clippy::cast_precision_loss)]
            let cy = -self.height / 2.0 + (j as f64 + 0.5) * ch;
            let (mut row_min_x, mut row_max_x) = (i1, 0);
            for base in (i0..i1).step_by(lanes) {
                let count = lanes.min(i1 - base);
                let start = j * self.nx + base;
                let mask = if DEPTH_ONLY || self.non_disc_intervals.is_empty() {
                    0
                } else if count == 1 {
                    u64::from(self.non_disc_intervals.contains_key(&start))
                } else {
                    self.non_disc_intervals.interval_presence_mask(start, count)
                };
                let mut pending = (1_u64 << count) - 1;
                let mut proven = 0;
                let mut profiled = None;
                if count > 1 && count == lanes {
                    if DEPTH_ONLY && flat_level && S::f64s::from_slice(simd, &self.depth[start..start + lanes]).simd_ge(flat_depth).all_true() {
                        continue;
                    }
                    let p = segment.project_chunk(simd, base, -self.width / 2.0, cw, cy);
                    let outside = p.off2.simd_gt(reject2);
                    if outside.all_true() {
                        continue;
                    }
                    let inside = p.off2.simd_lt(interior2);
                    if DEPTH_ONLY && tip.is_flat() {
                        let depth = if flat_level {
                            S::f64s::splat(simd, flat_depth)
                        } else {
                            (-p.z).min_precise(self.stock)
                        };
                        self.cut_chunk::<true, _>(simd, start, inside & p.z.simd_lt(-1e-9), depth, removal);
                        // Only the rounding band needs the original hypot decision.
                        let rim = !(inside | outside);
                        if rim.all_false() {
                            continue;
                        }
                        pending = lane_bits::<S>(rim);
                    } else if !DEPTH_ONLY && interior2 > 0.0 && !self.has_split_bands()
                        && (inside | outside).all_true()
                    {
                        let dirty = self.cut_chunk::<false, _>(simd, start, inside, S::f64s::splat(simd, flat_depth), removal);
                        // No rim or split lane can invoke a snapshot here.
                        // Advance just the overrides, including interval-only edits.
                        let mut bits = lane_bits::<S>(dirty);
                        if mask != 0 && flat_depth > 1e-6 {
                            let mut overrides = mask & lane_bits::<S>(inside);
                            while overrides != 0 {
                                let k = overrides.trailing_zeros() as usize;
                                overrides &= overrides - 1;
                                if self.advance_non_disc_top(start + k, flat_depth) {
                                    bits |= 1 << k;
                                }
                            }
                        }
                        if bits != 0 {
                            row_min_x = row_min_x.min(base + bits.trailing_zeros() as usize);
                            row_max_x = base + (64 - bits.leading_zeros()) as usize;
                        }
                        continue;
                    } else if !tip.is_flat() || !flat_level {
                        let off = stock_offsets(simd, &p, cy, outside);
                        let raw = (-tip.z_chunk(simd, off, p.z)).max_precise(0.0).min_precise(self.stock);
                        let active = !outside & !(off.simd_gt(r) | p.z.simd_ge(-1e-9));
                        if DEPTH_ONLY {
                            self.cut_chunk::<true, _>(simd, start, active & raw.simd_gt(0.0), raw, removal);
                            continue;
                        }
                        pending = lane_bits::<S>(active);
                        profiled = Some((p.cx, off, raw));
                    } else {
                        // Retain only lane bits across callbacks. A snapshot may
                        // observe earlier writes, never a later lane's new depth.
                        pending = lane_bits::<S>(!outside);
                        if !self.has_split_bands() {
                            proven = lane_bits::<S>(inside);
                        }
                    }
                }
                while pending != 0 {
                    let k = pending.trailing_zeros() as usize;
                    pending &= pending - 1;
                    let i = base + k;
                    let cell_idx = start + k;
                    if proven & (1 << k) != 0 {
                        let taken = flat_depth.min(self.end_at(cell_idx));
                        let deeper = taken > self.depth[cell_idx];
                        let covered = 1.0 > self.cover[cell_idx] + 1e-9;
                        if deeper {
                            removal.removed(cell_idx, self.depth[cell_idx], taken);
                            self.depth[cell_idx] = taken;
                        }
                        if covered {
                            self.cover[cell_idx] = 1.0;
                        }
                        let advanced = mask & (1 << k) != 0 && flat_depth > 1e-6
                            && self.advance_non_disc_top(cell_idx, flat_depth);
                        if deeper || covered || advanced {
                            row_min_x = row_min_x.min(i);
                            row_max_x = i + 1;
                        }
                        continue;
                    }
                    if DEPTH_ONLY && flat_level && self.depth[cell_idx] >= flat_depth {
                        continue;
                    }
                    #[allow(clippy::cast_precision_loss)]
                    let (cx, off, raw_taken) = if let Some((cx, off, raw)) = &profiled {
                        (cx[k], off[k], raw[k])
                    } else {
                        // Scalar reference, tail, or one exceptional lane. Do
                        // not keep five projection vectors live over a snapshot.
                        let cx = -self.width / 2.0 + (i as f64 + 0.5) * cw;
                        let p = segment.project(cx, cy);
                        if FAST && p.off2 > reject2 {
                            continue;
                        }
                        let off = (cx - p.px).hypot(cy - p.py);
                        if off > r || (!sloping_ball && p.z >= -1e-9) {
                            continue;
                        }
                        let taken = if sloping_ball && let Tip::Ball(ball) = tip
                            && let Some(q) = segment.ball_station(cx, cy, ball.radius)
                        {
                            tip.depth_at(q.off2.sqrt(), q.z)
                        } else {
                            tip.depth_at(off, p.z)
                        };
                        (cx, off, taken.min(self.stock))
                    };
                    let mut cell_dirty = false;
                    if DEPTH_ONLY {
                        let taken = raw_taken.min(self.end_at(cell_idx));
                        if raw_taken > 0.0 && taken > self.depth[cell_idx] {
                            removal.removed(cell_idx, self.depth[cell_idx], taken);
                            self.depth[cell_idx] = taken;
                        }
                        continue;
                    }
                    if raw_taken > 0.0 {
                        // R16-P0-02: Compute the minimum depth guaranteed across ALL 4 corners of cell
                        // `(cx ± cw/2, cy ± ch/2)` using the TRUE tool `radius` (never inflated `r`!).
                        let full_corner_d = if off <= inner && raw_taken > 1e-9 && raw_taken.is_finite() {
                            raw_taken
                        } else {
                            let mut min_corner_d = f64::INFINITY;
                            let mut all_corners = true;
                            for &(qx, qy) in &[
                                (cx - hw, cy - hh),
                                (cx + hw, cy - hh),
                                (cx - hw, cy + hh),
                                (cx + hw, cy + hh),
                            ] {
                                let tc = if len2 > 0.0 {
                                    (((qx - from[0]) * dx + (qy - from[1]) * dy) / len2).clamp(0.0, 1.0)
                                } else {
                                    0.0
                                };
                                let c_off = (qx - (from[0] + dx * tc)).hypot(qy - (from[1] + dy * tc));
                                let eff_off = c_off + ce;
                                if eff_off > radius + 1e-9 {
                                    all_corners = false;
                                    break;
                                }
                                let (eff_off, c_z) = if sloping_ball && let Tip::Ball(ball) = tip
                                    && let Some(q) = segment.ball_station(qx, qy, ball.radius)
                                {
                                    (q.off2.sqrt() + ce, q.z)
                                } else {
                                    (eff_off, if len2 > 0.0 { from[2] + (to[2] - from[2]) * tc } else { from[2].min(to[2]) })
                                };
                                if c_z >= -1e-9 {
                                    all_corners = false;
                                    break;
                                }
                                let cd = tip.depth_at(eff_off, c_z).min(self.stock);
                                if cd <= 1e-9 {
                                    all_corners = false;
                                    break;
                                }
                                min_corner_d = min_corner_d.min(cd);
                            }
                            if all_corners && min_corner_d.is_finite() { min_corner_d } else { 0.0 }
                        };
                        let mut has_intervals = mask & (1 << k) != 0;
                        if full_corner_d + 1e-6 < raw_taken && !has_intervals {
                            let snap = snapshot_cell(self, cell_idx);
                            if !snap.is_empty() {
                                self.non_disc_intervals.insert(cell_idx, snap);
                                has_intervals = true;
                                cell_dirty = true;
                            }
                        }
                        if !self.split_bands.is_empty() && self.split_bands.contains_key(&cell_idx) {
                            let old_d = self.depth[cell_idx];
                            let old_e = self.end_at(cell_idx);
                            let stock = self.stock;
                            let remaining: Vec<(f64, f64)> = self
                                .split_bands
                                .get(&cell_idx)
                                .map(|spans| {
                                    removal.removed_bands(cell_idx, spans.iter().filter_map(|&(lo, hi)| {
                                        (raw_taken > lo).then_some((lo, hi.min(raw_taken)))
                                    }));
                                    spans
                                        .iter()
                                        .filter_map(|&(lo, hi)| {
                                            let a = lo.max(raw_taken).clamp(0.0, stock);
                                            let b = hi.clamp(0.0, stock);
                                            if b - a > 1e-5 { Some((a, b)) } else { None }
                                        })
                                        .collect()
                                })
                                .unwrap_or_default();
                            match remaining.len() {
                                0 => {
                                    self.split_bands.remove(&cell_idx);
                                    self.depth[cell_idx] = old_e;
                                }
                                1 => {
                                    let (a, b) = remaining[0];
                                    self.split_bands.remove(&cell_idx);
                                    self.depth[cell_idx] = a;
                                    if let Some(ends) = self.end.as_mut() {
                                        ends[cell_idx] = b;
                                    }
                                }
                                _ => {
                                    let (a, b) = remaining[0];
                                    self.depth[cell_idx] = a;
                                    if let Some(ends) = self.end.as_mut() {
                                        ends[cell_idx] = b;
                                    }
                                    self.split_bands.insert(cell_idx, remaining);
                                }
                            }
                            if (self.depth[cell_idx] - old_d).abs() > 1e-9 || (self.end_at(cell_idx) - old_e).abs() > 1e-9 {
                                cell_dirty = true;
                            }
                        } else {
                            let taken = raw_taken.min(self.end_at(cell_idx));
                            let cell = &mut self.depth[cell_idx];
                            if taken > *cell {
                                removal.removed(cell_idx, *cell, taken);
                                *cell = taken;
                                cell_dirty = true;
                            }
                        }
                        // R16-P0-02 & R18-P1-03: Only advance conservative intervals by the depth proven
                        // across ALL four corners of the cell, and mark `changed` whenever conservative
                        // intervals mutate even if raster `depth` was unchanged!
                        if has_intervals && full_corner_d > 1e-6 && self.advance_non_disc_top(cell_idx, full_corner_d) {
                            cell_dirty = true;
                        }
                    }
                    // Where the rim ran through this cell, kept as a share so a drawn wall can sit on
                    // the curve the cutter traced rather than on the nearest cell edge.
                    let share = ((r - off) / cw.min(ch) + 0.5).clamp(0.0, 1.0);
                    let seen = &mut self.cover[j * self.nx + i];
                    if share > *seen + 1e-9 {
                        *seen = share;
                        cell_dirty = true;
                    }
                    if cell_dirty {
                        row_min_x = row_min_x.min(i);
                        row_max_x = i + 1;
                    }
                }
            }
            if row_min_x < row_max_x {
                merge(&mut changed, Some(CellRect::new(row_min_x, j, row_max_x, j + 1)));
            }
        }
        changed
    }

    /// Lower the stock along the part of a move between `f0` and `f1` of the way along it, 0 being
    /// its start and 1 its end. The move is cut in pieces no longer than [`rezstep`], and a piece is
    /// only begun once the clock has reached it, so material comes off where the cutter has been
    /// rather than all at once when the move ends. A step that crosses a move from `f0` to `f1`
    /// cuts the pieces it crossed and leaves the ones it crossed before alone: the cost of a step
    /// is the ground the tool covered, not the length of the move.
    ///
    /// The pieces are anchored to the move's own start, so the piece a fraction falls in does not
    /// depend on where a step began: cutting a move step by step leaves the field one call leaves.
    ///
    /// Returns the box of the cells whose depth changed, exactly as [`Field::cut`] does.
    pub fn sweep_between(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip, f0: f64, f1: f64) -> Option<CellRect> {
        self.sweep_at_level::<false>(Level::new(), from, to, radius, tip, f0, f1)
    }

    /// Same raster walk, including SIMD and split bands. Report only newly removed material.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn sweep_observed<const DEPTH_ONLY: bool>(
        &mut self,
        level: Level,
        from: [f64; 3],
        to: [f64; 3],
        radius: f64,
        tip: Tip,
        removal: &mut impl Removal,
    ) -> Option<CellRect> {
        debug_assert!(!DEPTH_ONLY || !self.has_split_bands());
        let mut changed = None;
        Self::sweep_pieces(from, to, radius, 0.0, 1.0, |a, b| {
            let rect = dispatch!(level, simd => self.cut_piece_simd::<DEPTH_ONLY, true, _>(
                simd, a, b, radius, 0.0, tip, 0.0, Self::snapshot_cell, removal
            ));
            merge(&mut changed, rect);
            removal.advanced(a, b);
        });
        changed
    }

    /// Depth-only is valid only for a verifier without tabs or split bands.
    pub(super) fn sweep_at_level<const DEPTH_ONLY: bool>(
        &mut self, level: Level, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip, f0: f64, f1: f64,
    ) -> Option<CellRect> {
        debug_assert!(!DEPTH_ONLY || !self.has_split_bands());
        let mut changed = None;
        Self::sweep_pieces(from, to, radius, f0, f1, |a, b| {
            merge(&mut changed, self.cut_piece::<DEPTH_ONLY, true>(level, a, b, radius, 0.0, tip, 0.0, Self::snapshot_cell));
        });
        changed
    }

    #[cfg(test)]
    pub(super) fn sweep_reference(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip) -> Option<CellRect> {
        let mut changed = None;
        Self::sweep_pieces(from, to, radius, 0.0, 1.0, |a, b| {
            merge(&mut changed, self.cut_piece::<false, false>(Level::fallback(), a, b, radius, 0.0, tip, 0.0, Self::snapshot_cell));
        });
        changed
    }

    fn sweep_pieces(
        from: [f64; 3],
        to: [f64; 3],
        radius: f64,
        f0: f64,
        f1: f64,
        mut cut: impl FnMut([f64; 3], [f64; 3]),
    ) {
        let step = rezstep(radius);
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let span = dx.abs().max(dy.abs()).max(dz.abs());
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let steps = if span <= step { 1 } else { (span / step).ceil() as usize };
        let (f0, f1) = (f0.clamp(0.0, 1.0), f1.clamp(0.0, 1.0));
        if f1 <= f0 + 1e-12 {
            return;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let at = |k: usize| {
            let t = k as f64 / steps as f64;
            [from[0] + dx * t, from[1] + dy * t, from[2] + dz * t]
        };
        // The pieces are anchored to the move's own start, so the piece a fraction falls in is the
        // same one however the move is cut up: a step cuts the pieces it crossed and nothing it
        // crossed before, and the field a whole move leaves is the field these steps leave.
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let piece = |f: f64| ((f * steps as f64) + 1e-9).floor().min(steps as f64) as usize;
        let (done0, done1) = (piece(f0), piece(f1));
        for k in done0..done1 {
            cut(at(k), at(k + 1));
        }
        // The piece the clock is standing in, cut as far as the clock has reached — always a
        // shorter piece of the one the next step will cut whole, so it can never cut deeper than
        // that step will.
        #[allow(clippy::cast_precision_loss)]
        let into = f1 * steps as f64 - done1 as f64;
        if into > 1e-9 && done1 < steps {
            let q = [from[0] + dx * f1, from[1] + dy * f1, from[2] + dz * f1];
            cut(at(done1), q);
        }
    }

    /// Lower the stock along the first `f` of a move, in pieces no longer than [`rezstep`].
    pub fn sweep_to(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip, f: f64) -> Option<CellRect> {
        self.sweep_between(from, to, radius, tip, 0.0, f)
    }

    /// Lower the stock along one whole move, in pieces no longer than [`rezstep`]: what
    /// [`Field::sweep_to`] does at `f = 1`.
    pub fn sweep(&mut self, from: [f64; 3], to: [f64; 3], radius: f64, tip: Tip) -> Option<CellRect> {
        self.sweep_to(from, to, radius, tip, 1.0)
    }

    /// The share of the material that has come off: the cut over the cells that hold material, in
    /// mm, over how thick that material is, 0..1.
    ///
    /// Measured from the material's **own** surface and its own thickness, so a blank whose
    /// section leaves part of its box empty starts at 0 and a cut is the only thing that moves it.
    /// On a box blank — every flat job, every round blank — this is the mean cut over the stock,
    /// which is the number it has always been.
    pub fn removed_fraction(&self) -> f64 {
        let mut cut = 0.0;
        let mut cells = 0usize;
        for (i, d) in self.depth.iter().enumerate() {
            if self.material.get(i).copied().unwrap_or(1) != 0 {
                // A carried stock's cells do not all hold the full thickness: what came off a cell
                // is measured from the stock's own top down to where its material still ends, not
                // from the cut alone — a column that was mostly void before the program began has
                // never "had 25 mm taken off it".
                match &self.end {
                    Some(_) => cut += self.stock - self.material_left(i),
                    None => cut += (*d - self.surface).max(0.0),
                }
                cells += 1;
            }
        }
        if cells == 0 {
            return 0.0;
        }
        #[allow(clippy::cast_precision_loss)]
        let mean = cut / cells as f64;
        (mean / self.solid.max(1e-9)).clamp(0.0, 1.0)
    }

    /// The deepest cut, mm below the surface the material was at, never negative: the deepest
    /// cell that holds material and has been reached.
    ///
    /// Cells beside a bar hold nothing, and reporting their full thickness as a depth of cut would
    /// say the program had gone through the whole blank at every index.
    pub fn deepest(&self) -> f64 {
        let mut deepest = 0.0_f64;
        for (i, d) in self.depth.iter().enumerate() {
            if self.material.get(i).copied().unwrap_or(1) != 0 {
                deepest = deepest.max(*d - self.surface);
            }
        }
        deepest.max(0.0)
    }

    /// How many cells have had material taken off them.
    pub fn cut_cells(&self) -> usize {
        self.depth
            .iter()
            .enumerate()
            .filter(|(i, d)| **d > self.surface + 1e-9 && self.material.get(*i).copied().unwrap_or(1) != 0)
            .count()
    }

    /// A fingerprint of the whole field: its size, its cell size, and the depth of every cell at
    /// [`CHECKSUM_MM`], so two calls that cut the same stock to the same shape agree and a call
    /// that differs anywhere does not.
    pub fn checksum(&self) -> u64 {
        let mut h = FNV_OFFSET;
        for v in [self.nx as f64, self.ny as f64, self.width, self.height, self.stock] {
            h = fnv(h, quantised(v));
        }
        for d in &self.depth {
            h = fnv(h, quantised(*d));
        }
        if let Some(ends) = &self.end {
            // A carried stock's ends are part of its shape: two fields with the same depths but a
            // block on the floor and a block hanging from the top are not the same stock.
            // The marker is a `u64` sentinel, not a quantised millimetre: `quantised(255.0)` would
            // collide with a real end 255 mm below the face, and the point of the marker is that no
            // field value can produce it.
            h = fnv(h, u64::from(u8::MAX));
            for e in ends {
                h = fnv(h, quantised(*e));
            }
        }
        if !self.split_bands.is_empty() {
            h = fnv(h, u64::from(u16::MAX));
            let mut keys: Vec<usize> = self.split_bands.keys().copied().collect();
            keys.sort_unstable();
            for k in keys {
                if let Some(spans) = self.split_bands.get(&k) {
                    h = fnv(h, k as u64);
                    h = fnv(h, spans.len() as u64);
                    for &(lo, hi) in spans {
                        h = fnv(h, quantised(lo));
                        h = fnv(h, quantised(hi));
                    }
                }
            }
        }
        // R16-P2-02: Include authoritative sparse conservative & analytical channels in checksum!
        if !self.non_disc_intervals.is_empty() {
            h = fnv(h, 0x4E44_4956_u64);
            let mut keys: Vec<usize> = self.non_disc_intervals.keys().copied().collect();
            keys.sort_unstable();
            for k in keys {
                if let Some(spans) = self.non_disc_intervals.get(&k) {
                    h = fnv(h, k as u64);
                    h = fnv(h, spans.len() as u64);
                    for &(lo, hi) in spans {
                        h = fnv(h, quantised(lo));
                        h = fnv(h, quantised(hi));
                    }
                }
            }
        }
        if !self.subcell_holes.is_empty() {
            h = fnv(h, 0x5348_4F4C_u64);
            let mut holes: Vec<[u64; 5]> = self
                .subcell_holes
                .iter()
                .map(|&([x, y], r, lo, hi)| {
                    [quantised_signed(x), quantised_signed(y), quantised(r), quantised_signed(lo), quantised_signed(hi)]
                })
                .collect();
            holes.sort_unstable();
            h = fnv(h, holes.len() as u64);
            for item in holes {
                for v in item {
                    h = fnv(h, v);
                }
            }
        }
        let hash_tip = |tip: Tip| -> [u64; 4] {
            match tip {
                Tip::Flat => [0, 0, 0, 0],
                Tip::Ball(b) => [1, quantised(b.radius), 0, 0],
                Tip::Cone(c) => [2, quantised(c.tip_radius), quantised(c.cot), quantised(c.waist_rise)],
                Tip::Bull(b) => [3, quantised(b.flat_radius), quantised(b.corner_radius), 0],
            }
        };
        let norm_angle_q = |ang: f64| -> u64 {
            let tau = std::f64::consts::TAU;
            let mut a = ang.rem_euclid(tau);
            if (tau - a).abs() < 0.5 * CHECKSUM_MM {
                a = 0.0;
            }
            quantised_signed(a)
        };
        let hash_swept = |c: &SweptCut| -> [u64; 23] {
            // R35-P2-01: Build BOTH complete forward and reversed canonical tuples and choose
            // `fwd.min(rev)` so reversal invariance is mathematically exact even when `p0 == p1`
            // on sub-quantum short arcs!
            let p0 = [
                quantised_signed(c.a[0]),
                quantised_signed(c.a[1]),
                quantised_signed(c.d_lo_a),
                quantised_signed(c.d_hi_a),
            ];
            let p1 = [
                quantised_signed(c.b[0]),
                quantised_signed(c.b[1]),
                quantised_signed(c.d_lo_b),
                quantised_signed(c.d_hi_b),
            ];
            let t = hash_tip(c.tip);
            let make_tuple = |q0: [u64; 4], q1: [u64; 4], rev: bool| -> [u64; 23] {
                let arc_h = if let Some(ag) = c.arc {
                    // R36-P2-01: Derive start angle directly from the canonical physical endpoint
                    // and circle center rather than `ag.a0 + ag.sweep`, eliminating half-quantum
                    // ULP rounding drift between forward and reversed arcs!
                    let start_pt = if rev { c.b } else { c.a };
                    let dx_c = start_pt[0] - ag.center[0];
                    let dy_c = start_pt[1] - ag.center[1];
                    let start_ang = if dx_c.hypot(dy_c) > 1e-9 {
                        dy_c.atan2(dx_c)
                    } else if rev {
                        ag.a0 + ag.sweep
                    } else {
                        ag.a0
                    };
                    let (a0_q, sw_q) = (
                        norm_angle_q(start_ang),
                        quantised_signed(if rev { -ag.sweep } else { ag.sweep }),
                    );
                    [
                        1u64,
                        quantised_signed(ag.center[0]),
                        quantised_signed(ag.center[1]),
                        quantised(ag.radius),
                        a0_q,
                        sw_q,
                        quantised(ag.r_tol.max(0.0) * 1e6),
                    ]
                } else {
                    [0u64; 7]
                };
                [
                    q0[0], q0[1], q0[2], q0[3],
                    q1[0], q1[1], q1[2], q1[3],
                    quantised(c.radius),
                    t[0], t[1], t[2], t[3],
                    u64::from(c.flipped),
                    c.clip_idx.map_or(u64::MAX, |i| i as u64),
                    quantised(c.chord_err.max(0.0)),
                    arc_h[0], arc_h[1], arc_h[2], arc_h[3], arc_h[4], arc_h[5], arc_h[6],
                ]
            };
            let fwd = make_tuple(p0, p1, false);
            let rev = make_tuple(p1, p0, true);
            fwd.min(rev)
        };
        if !self.subcell_capsules.is_empty() {
            h = fnv(h, 0x5343_4150_u64);
            let mut caps: Vec<[u64; 23]> = self.subcell_capsules.iter().map(hash_swept).collect();
            caps.sort_unstable();
            h = fnv(h, caps.len() as u64);
            for item in caps {
                for v in item {
                    h = fnv(h, v);
                }
            }
        }
        if !self.subcell_regions.is_empty() {
            h = fnv(h, 0x5352_4547_u64);
            h = fnv(h, self.subcell_regions.len() as u64);
            for (reg, lo, hi) in &self.subcell_regions {
                h = fnv(h, quantised_signed(*lo));
                h = fnv(h, quantised_signed(*hi));
                h = fnv(h, reg.loops().len() as u64);
                for lp in reg.loops() {
                    h = fnv(h, lp.len() as u64);
                    for pt in lp {
                        h = fnv(h, quantised_signed(pt.x));
                        h = fnv(h, quantised_signed(pt.y));
                    }
                }
            }
        }
        if !self.clip_regions.is_empty() {
            h = fnv(h, 0x434C_4950_u64);
            h = fnv(h, self.clip_regions.len() as u64);
            for reg in &self.clip_regions {
                h = fnv(h, reg.loops().len() as u64);
                for lp in reg.loops() {
                    h = fnv(h, lp.len() as u64);
                    for pt in lp {
                        h = fnv(h, quantised_signed(pt.x));
                        h = fnv(h, quantised_signed(pt.y));
                    }
                }
            }
        }
        if !self.oblique_cuts.is_empty() {
            h = fnv(h, 0x4F42_4C51_u64);
            let mut obs: Vec<[u64; 26]> = self
                .oblique_cuts
                .iter()
                .map(|o| {
                    let s = hash_swept(&o.cut);
                    [
                        quantised_signed(o.sin_d),
                        quantised_signed(o.cos_d),
                        quantised_signed(o.axis_depth),
                        s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7],
                        s[8], s[9], s[10], s[11], s[12], s[13], s[14],
                        s[15], s[16], s[17], s[18], s[19], s[20], s[21], s[22],
                    ]
                })
                .collect();
            obs.sort_unstable();
            h = fnv(h, obs.len() as u64);
            for item in obs {
                for v in item {
                    h = fnv(h, v);
                }
            }
        }
        if let Some(bs) = self.blank_section {
            h = fnv(h, 0x424C_4E4B_u64);
            match bs {
                BlankSectionConstraint::Cylinder { axis_depth, y_c, z_c, radius } => {
                    h = fnv(h, 1);
                    h = fnv(h, quantised_signed(axis_depth));
                    h = fnv(h, quantised_signed(y_c));
                    h = fnv(h, quantised_signed(z_c));
                    h = fnv(h, quantised(radius));
                }
                BlankSectionConstraint::Rect { axis_depth, sa, ca, cy, cz, hw, hh } => {
                    h = fnv(h, 2);
                    h = fnv(h, quantised_signed(axis_depth));
                    h = fnv(h, quantised_signed(sa));
                    h = fnv(h, quantised_signed(ca));
                    h = fnv(h, quantised_signed(cy));
                    h = fnv(h, quantised_signed(cz));
                    h = fnv(h, quantised(hw));
                    h = fnv(h, quantised(hh));
                }
            }
        }
        if !self.oblique_regions.is_empty() {
            h = fnv(h, 0x4F42_5247_u64);
            h = fnv(h, self.oblique_regions.len() as u64);
            for or in &self.oblique_regions {
                h = fnv(h, quantised_signed(or.sin_d));
                h = fnv(h, quantised_signed(or.cos_d));
                h = fnv(h, quantised_signed(or.axis_depth));
                h = fnv(h, quantised_signed(or.d_lo));
                h = fnv(h, quantised_signed(or.d_hi));
                h = fnv(h, or.region.loops().len() as u64);
                for lp in or.region.loops() {
                    h = fnv(h, lp.len() as u64);
                    for pt in lp {
                        h = fnv(h, quantised_signed(pt.x));
                        h = fnv(h, quantised_signed(pt.y));
                    }
                }
            }
        }
        h
    }

    /// A fingerprint of one row of the field, row `j`: enough to compare against another field's
    /// same row without carrying every cell.
    pub fn row_digest(&self, j: usize) -> u64 {
        let mut h = FNV_OFFSET;
        if j >= self.ny {
            return h;
        }
        for i in 0..self.nx {
            h = fnv(h, quantised(self.depth[j * self.nx + i]));
        }
        h
    }
}

/// The stock after every move up to `t`: the height field, the material taken off, and the
/// deepest cut. This is the removal itself — each move that reaches the material sweeps the
/// cutter's disc along its whole length.
pub struct Frame {
    /// The field itself, so the view can stand it up in 3D rather than paste a picture of it.
    pub grid: Field,
    pub removed: f64,
    pub min_z: f64,
    pub time: f64,
    /// Moves that reached the material, of the ones played.
    pub cut_moves: usize,
    /// Moves played up to `t`.
    pub played: usize,
}

pub fn build(moves: &[Move], base: &Field, t: f64) -> Frame {
    let mut grid = base.clone();
    let mut cut_moves = 0usize;
    let mut played = 0usize;
    for m in moves {
        if m.t0 >= t {
            break;
        }
        played += 1;
        let f = if m.t1 <= m.t0 + 1e-9 { 1.0 } else { ((t - m.t0) / (m.t1 - m.t0)).clamp(1e-9, 1.0) };
        let to = [m.from[0] + (m.to[0] - m.from[0]) * f, m.from[1] + (m.to[1] - m.from[1]) * f, m.from[2] + (m.to[2] - m.from[2]) * f];
        if to[2] < -1e-9 || m.from[2] < -1e-9 {
            grid.sweep_to(m.from, m.to, m.radius, m.tip, f);
            cut_moves += 1;
        }
    }
    let removed = grid.removed_fraction();
    let deepest = grid.deepest();
    // Nothing cut is 0, not -0: the reply is read by an agent, and "-0.0 mm" reads as a cut.
    let min_z = if deepest > 0.0 { -deepest } else { 0.0 };
    Frame { grid, removed, min_z, time: t, cut_moves, played }
}

/// Carry `grid` forward from the motion up to `from_t` to the motion up to `to_t`, in place, and
/// return the box of the cells whose depth changed.
///
/// This is what a playback step costs: `from_t` must be a time `grid` already stands at (the
/// field [`build`] gives for it), and only what the cutter swept since then is cut. Rebuilding the
/// whole job per frame — replaying every move of a nineteen-thousand-move program for a tenth of a
/// second of motion — is what a step used to cost, and it is why the material arrived in lumps.
///
/// The move the clock is part-way through has its own slice re-cut from its start. Removal only
/// ever deepens a cell, so cutting the same slice twice leaves the field where cutting it once
/// does, and the field this leaves is the one [`build`] gives for `to_t`.
///
/// A `to_t` before `from_t` cannot be carried forward (material does not go back on), so the
/// caller rebuilds instead; nothing here lowers that guard.
pub fn advance(moves: &[Move], grid: &mut Field, from_t: f64, to_t: f64) -> Option<CellRect> {
    let mut changed = None;
    if to_t <= from_t {
        return None;
    }
    for m in moves {
        if m.t0 >= to_t {
            break;
        }
        // A move that ended before the clock reached `from_t` is already in the field.
        if m.t1 <= from_t {
            continue;
        }
        let span = m.t1 - m.t0;
        // The part of this move the clock crossed: everything after the last frame is cut, and the
        // pieces it crossed before are left alone. That is what keeps a step's cost and its dirty
        // box to the ground the tool actually covered, however long the move is.
        let f0 = if span <= 1e-9 { 0.0 } else { ((from_t - m.t0) / span).clamp(0.0, 1.0) };
        let f1 = if span <= 1e-9 { 1.0 } else { ((to_t - m.t0) / span).clamp(0.0, 1.0) };
        if f1 <= f0 {
            continue;
        }
        let z0 = m.from[2] + (m.to[2] - m.from[2]) * f0;
        let z1 = m.from[2] + (m.to[2] - m.from[2]) * f1;
        if z0 < -1e-9 || z1 < -1e-9 {
            merge(&mut changed, grid.sweep_between(m.from, m.to, m.radius, m.tip, f0, f1));
        }
    }
    changed
}

/// **What a program spends its cutting moves on**: the material, or the air over it.
///
/// A move is a *cutting* move when either end is below the stock's top — the simulator counts
/// those as `cut_moves`. That number cannot tell a pass that takes material from one that travels
/// through a region an earlier pass already opened, and on a second setup that is exactly the
/// difference between rest machining and cutting air. This walks one program over the stock it
/// starts on and splits the cutting moves by whether the field under them got deeper.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Air {
    /// Cutting moves that lowered a cell: they took material off.
    pub engaged: usize,
    /// Cutting moves that lowered nothing: a pass over ground the program ahead of them cleared.
    pub air: usize,
}

/// Count one program's cutting moves by whether they removed anything, from `base`.
///
/// `base` is the stock the program starts on — the blank, or a carried setup's block. The moves
/// are swept in program order into a copy of it, so "nothing to cut" means nothing left by the
/// moves before this one, which is the same order the planner measured the rows in.
///
/// A move's box is the cutter's disc round both ends, padded by a cell: the field is only ever
/// lowered, so the depth sum over that box answers "did anything come off" without a second sweep.
pub fn air_moves(moves: &[Move], base: &Field) -> Air {
    let mut grid = base.clone();
    let [cw, ch] = grid.cell_size();
    let mut out = Air::default();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let cell = |v: f64, span: f64, c: f64| -> usize {
        let n = ((v + span / 2.0) / c).floor();
        if n < 0.0 { 0 } else { n as usize }
    };
    for m in moves {
        if m.from[2] >= -1e-9 && m.to[2] >= -1e-9 {
            continue;
        }
        let pad = m.radius + cw.max(ch);
        let i0 = cell(m.from[0].min(m.to[0]) - pad, grid.width, cw);
        let i1 = (cell(m.from[0].max(m.to[0]) + pad, grid.width, cw) + 1).min(grid.nx);
        let j0 = cell(m.from[1].min(m.to[1]) - pad, grid.height, ch);
        let j1 = (cell(m.from[1].max(m.to[1]) + pad, grid.height, ch) + 1).min(grid.ny);
        let before = depth_sum(&grid, i0, i1, j0, j1);
        grid.sweep_between(m.from, m.to, m.radius, m.tip, 0.0, 1.0);
        if depth_sum(&grid, i0, i1, j0, j1) > before + 1e-9 {
            out.engaged += 1;
        } else {
            out.air += 1;
        }
    }
    out
}

/// The material taken off over one box of cells, in cell-millimetres: the field is only ever
/// lowered, so a larger number after a sweep is a sweep that cut.
fn depth_sum(field: &Field, i0: usize, i1: usize, j0: usize, j1: usize) -> f64 {
    let mut sum = 0.0;
    for j in j0..j1.min(field.ny) {
        let row = j * field.nx;
        for i in i0..i1.min(field.nx) {
            sum += field.depth[row + i];
        }
    }
    sum
}

/// Add `r` to the running box `into`, which stays `None` while nothing was cut.
fn merge(into: &mut Option<CellRect>, r: Option<CellRect>) {
    let Some(r) = r else { return };
    *into = Some(match *into {
        Some(c) => c.union(r),
        None => r,
    });
}

/// The offset basis of FNV-1a, 64 bit.
const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;

/// FNV-1a over the bytes of one number, so a fingerprint is stable across builds and machines.
fn fnv(mut h: u64, v: u64) -> u64 {
    for shift in [0, 8, 16, 24, 32, 40, 48, 56] {
        h ^= (v >> shift) & 0xff;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// A depth as the whole number of [`CHECKSUM_MM`] steps it is, so a fingerprint does not depend on
/// the last bit of the arithmetic that produced it.
fn quantised(v: f64) -> u64 {
    let q = (v / CHECKSUM_MM).round();
    if q.is_finite() && q >= 0.0 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let n = q as u64;
        n
    } else {
        0
    }
}

/// R34-P2-01: Order-preserving signed quantization via offset-binary encoding, so negative
/// coordinates, signed sweeps, and trig terms preserve exact distinctness and `<` ordering!
fn quantised_signed(v: f64) -> u64 {
    let q = (v / CHECKSUM_MM).round();
    if q.is_finite() {
        #[allow(clippy::cast_possible_truncation)]
        let qi = q.clamp(-((1_i64 << 60) as f64), (1_i64 << 60) as f64) as i64;
        (qi as u64) ^ (1_u64 << 63)
    } else {
        0
    }
}

#[cfg(test)]
#[path = "cam_field_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
