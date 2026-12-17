//! The tool as an **assembly**: the tip, the flutes, the shank, the collet and the holder, in one
//! model, built from the numbers the tool library publishes.
//!
//! A toolpath check that knows only a cutting *diameter* is a check of the tip. Every crash this
//! machine can make that a tip does not is made by something above it: the shank enters a stepped
//! wall the flutes were clearing, or the collet nut — 8 mm across on a Carvera — reaches the jaw a
//! 3.175 mm cutter passes by 12 mm below it. So the tool is modelled as what it is, a stack of
//! sections above the tip, and three readers share that one stack:
//!
//! * the **planner** inflates a keep-out's footprint by the widest section that can meet it over
//!   the pass ([`cam_keepout::KeepOut::reach_over`](crate::cmd::cam_keepout::KeepOut::reach_over)),
//!   so a region it clears is a region the check also clears;
//! * the **check** sweeps the same sections against the keep-outs and the fixtures the job
//!   declares, and against the material standing beside the path;
//! * the **simulation** still draws the tool at its cutting diameter — the field it sweeps knows
//!   only the tip — which is exactly why this check cannot be left to the simulation: what the
//!   playback shows clean, the assembly can be inside.
//!
//! # Why the sections are cylinders
//!
//! A ball nose is a sphere at its tip and a V-bit is a cone; the real profile of both is a surface
//! of revolution whose radius *changes* with height. The collision algebra every reader above uses
//! is the one that is right for a vertical cylinder swept along a straight line, and it is exact
//! for it. So a tapered or round tip is **sliced** into a few short cylinders, each at the radius
//! of its own top — the wider end — which is the conservative reading of the slice: the tool is
//! never claimed narrower than it is, and the slices close on the real cone from the outside.
//!
//! That matters most where the naive model is at its worst. A 20° engraving bit is Ø6 mm at its
//! shank and 0.3 mm at its point: a model that treated its "neck" — the diameter it is sold
//! by — as a cylinder from the tip would report a collision in every groove narrower than 6 mm,
//! where the real cone is 1 mm across the whole of the first 5 mm of depth. Slicing the cone is
//! what makes a V-carve checkable at all.
//!
//! # The parts, and what each one is called
//!
//! [`Part::Flute`] cuts, so a section of it meeting material is the cutter doing its job — the
//! gouge check owns that, not this one. Everything above the flutes is a **collision**: the shank
//! ([`Part::Shank`], from the end of the flutes to the end of the tool) and the collet and holder
//! ([`Part::Holder`], above the tool's overall length). The two are checked separately because they
//! start at different heights and are different diameters: a stepped wall meets the shank long
//! before it meets the nut, and the sentence an operator acts on says which one it was.
//!
//! Each part carries its own **clearance**: millimetres the part is held out of the work before a
//! contact is a finding. Zero for both is the honest default — a shank touching a wall is a crash
//! whether or not it broke anything yet — and it is what this build uses; the field exists because
//! the two numbers are different questions (a shank 0.05 mm inside a wall is a finish problem, a
//! nut 0.05 mm inside one is a broken nut) and a job that states a clearance must not have it
//! applied to the wrong part.

use crate::cmd::cam_keepout::{Part, Section};
use crate::machine::Holder;

/// How many cylinders a **ball's** tip is sliced into. A hemisphere is not linear in height, so an
/// equal slice is the honest one near its widest part, and eight keep the assembly inside a fifth
/// of a millimetre of the sphere on any tip this machine holds. A **cone** does not use this: its
/// slices get taller up the flank (see `TIP_SLICES_MAX`), because near the point an equal slice is
/// the whole width of the tip.
const TIP_SLICES: usize = 8;

/// The most slices a cone's flank is described by. The slices start 0.05 mm tall at the point and
/// each is half again as tall as the one below, so a 16 mm flank is about thirteen of them and a
/// 50 mm one about fifteen — far from this cap, which is here so a pathological angle cannot turn
/// one tool into thousands of sections.
const TIP_SLICES_MAX: usize = 32;

/// The shape of the tool's cutting end, as the setup states it: `flat`, `ball`, `drill`,
/// `engraving`, `chamfer` or `thread_mill`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tip {
    /// A square end: the full diameter from the tip up.
    Flat,
    /// A hemisphere at the tip, the full diameter reached one radius above it.
    Ball,
    /// A point at the tip opening to the full diameter at the angle the library publishes: a
    /// V-bit, an engraving bit, a chamfer mill.
    Cone,
    /// A twist drill's point: a cone at the ISO 118° included angle unless the library states one.
    Drill,
    /// A shape this build does not model. The full diameter is taken from the tip up, which is the
    /// conservative reading — see the module docs.
    Other,
}

impl Tip {
    /// The shape a setup's `kind` names. Empty is a flat cutter, which is what a setup that names
    /// nothing cuts with.
    pub fn parse(kind: &str) -> Tip {
        match kind.trim().to_ascii_lowercase().as_str() {
            "" | "flat" => Tip::Flat,
            "ball" => Tip::Ball,
            "drill" => Tip::Drill,
            "engraving" | "chamfer" => Tip::Cone,
            _ => Tip::Other,
        }
    }

    /// The word a finding uses for the tip it checked.
    pub fn word(self) -> &'static str {
        match self {
            Tip::Flat => "flat",
            Tip::Ball => "ball",
            Tip::Cone => "pointed",
            Tip::Drill => "drill",
            Tip::Other => "unspecified",
        }
    }
}

/// The numbers one tool's assembly is built from: the library's own, resolved by the job.
///
/// Every field is a measurement in millimetres, except the angle and the number. A `None` length is
/// a setup that never stated it, and then the assembly has no place to put the part above it — the
/// conservative reading, said out loud in the check's `limits` rather than filled with a default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geometry {
    /// The ATC pocket, for the words a finding uses.
    pub number: i64,
    /// Cutting radius: the widest the flutes reach, mm.
    pub cutter: f64,
    /// The shank's radius, mm: what the collet grips.
    pub shank: f64,
    /// The collet nut and holder's radius, mm — a lower bound, see [`ToolAssembly::holder`].
    pub holder: f64,
    /// Usable flute length, mm: from the tip to where the shank begins.
    pub flute: Option<f64>,
    /// Overall length, mm: the tip to the end of the shank, where the collet begins.
    pub overall: Option<f64>,
    /// The shape of the tip.
    pub tip: Tip,
    /// Full included tip angle, degrees, for a pointed tip.
    pub tip_angle: Option<f64>,
    /// The flat left at a point's tip, mm — a V-bit is truncated to this, not to a point.
    pub tip_diameter: Option<f64>,
}

impl Default for Geometry {
    fn default() -> Self {
        Geometry {
            number: 1,
            cutter: 0.0,
            shank: 0.0,
            holder: 0.0,
            flute: None,
            overall: None,
            tip: Tip::Flat,
            tip_angle: None,
            tip_diameter: None,
        }
    }
}

/// The tool as the stack of sections a check sweeps: built once per tool, read by every move.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolAssembly {
    geometry: Geometry,
    sections: Vec<Section>,
    // Indexed by Section::body, in first occurrence order of distinct names.
    body_slots: Vec<usize>,
    /// The machine's measured nose and holder, when the job's profile has one: what gives the
    /// holder sections above their own names and shapes.
    holder: Option<Holder>,
    shank_clearance: f64,
    holder_clearance: f64,
}

/// A part of the assembly meeting material: how far the material's top stands above the part's
/// own bottom, where, and which part it was.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Enter {
    /// How far the material's top is above the bottom of the part, mm: the depth of the wall above
    /// the height the part begins at, which is how much shorter the pass (or how much longer the
    /// tool) has to be.
    pub into: f64,
    /// The part that met it: `Shank` or `Holder`.
    pub part: Part,
    /// Which body of the machine's holder profile it was, when it was one: the index a finding
    /// names (`the Ø16.6 mm collet collar`). `None` for a holder no profile describes.
    pub body: Option<u8>,
    /// The part's own bottom above the tip, mm: the flute length for the shank, the overall length
    /// for the collet. The number a longer tool would have to reach.
    pub above: f64,
    /// The height of the part's own bottom, in the check's frame, mm.
    pub bottom: f64,
    /// The height the material stands at, mm — the surface the depth is measured from.
    pub surface: f64,
    /// How far the part's edge is inside the material's face, mm, sideways: 0 at a touch.
    pub lateral: f64,
}

/// The least gap each part of one tool keeps from the material over a program, and where.
///
/// This is the other half of a collision check and the half a clean job never sees: a check that
/// says nothing when it finds nothing leaves the operator unable to tell "the holder was checked
/// and clears by 6 mm" from "the holder was never looked at". One line per tool, with the number.
#[derive(Clone, Debug, PartialEq)]
pub struct Clearance {
    /// The least gap the shank keeps, mm, and where it was measured.
    pub shank: Option<Gap>,
    /// The least gap the collet and holder keep, mm — the closest of every body of it.
    pub holder: Option<Gap>,
    /// Each body of the machine's measured holder, bottom to top, with the least gap it kept.
    ///
    /// A holder is not one number: the Carvera's collar is Ø16.6 and its cartridge boss
    /// 41.6 × 41.8, and a line that named only the closer of the two would hide the boss that a
    /// 4th-axis part is one turn away from. Empty for a machine no profile describes, where the
    /// single holder section is all there is to report.
    pub bodies: Vec<BodyGap>,
}

/// One body of the machine's holder, and the least gap it kept from the material, mm.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyGap {
    /// What the body is called: `the Ø16.6 mm collet collar`.
    pub word: String,
    /// Its least gap, mm, and where it was measured.
    pub gap: Gap,
}

/// One measured gap: millimetres, the height the material stands at, and the tip's position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gap {
    pub mm: f64,
    /// The material's surface at the cell the gap was measured over, mm.
    pub surface: f64,
    /// The tip's position when it was measured: `[x, y, z]`, mm.
    pub at: [f64; 3],
}

impl ToolAssembly {
    /// Build one tool's assembly from the numbers the job resolved for it, held by a machine no
    /// profile describes: the holder is one cylinder of the widest collet it takes.
    pub fn of(geometry: Geometry) -> ToolAssembly {
        ToolAssembly::of_held(geometry, None)
    }

    /// The assembly of a tool held by a machine whose nose **has** been measured: the holder is
    /// the profile's own sections — a collar, a square cartridge boss, the head block — rather
    /// than one cylinder of the widest collet.
    ///
    /// This is the difference between a check of the tool and a check of the machine: the peg is
    /// 8 mm across on a C1 and the part on a 4th-axis job is met by the 16.6 mm collar and the
    /// 41.6 mm boss behind it. See [`Holder`](crate::machine::Holder).
    pub fn of_held(geometry: Geometry, holder: Option<&Holder>) -> ToolAssembly {
        let sections = sections_of(&geometry, holder);
        let body_slots = holder.map_or_else(Vec::new, |h| Self::index_bodies(h, &[]));
        ToolAssembly {
            geometry,
            sections,
            body_slots,
            holder: holder.filter(|h| !h.sections.is_empty()).cloned(),
            shank_clearance: 0.0,
            holder_clearance: 0.0,
        }
    }

    /// The assembly a bare set of numbers makes, with a **flat** tip: the form the planner routes
    /// with, where all it knows is the cutter's diameter, the shank's, the two lengths and the
    /// collet's. A tip that is narrower than its own diameter (a ball, a V-bit) is a subset of this
    /// stack, so this is the conservative envelope — see
    /// [`cam_keepout::sections`](crate::cmd::cam_keepout::sections).
    pub fn plain(cutter: f64, shank: f64, flute: Option<f64>, overall: Option<f64>, holder: f64) -> ToolAssembly {
        ToolAssembly::of(Geometry {
            number: 1,
            cutter,
            shank,
            holder,
            flute,
            overall,
            tip: Tip::Flat,
            tip_angle: None,
            tip_diameter: None,
        })
    }

    /// Hold the shank and the collet/holder each to their own clearance, mm.
    pub fn with_clearances(mut self, shank: f64, holder: f64) -> ToolAssembly {
        self.shank_clearance = shank.max(0.0);
        self.holder_clearance = holder.max(0.0);
        self
    }

    /// The stack, bottom to top: the flutes (sliced at a pointed or round tip), the shank, the
    /// collet and holder. The last section is open-ended above the tool.
    pub fn sections(&self) -> &[Section] {
        &self.sections
    }

    pub fn geometry(&self) -> &Geometry {
        &self.geometry
    }

    /// What the machine's profile calls one body of its holder, or `None` for a holder no profile
    /// describes.
    pub fn body_word(&self, body: u8) -> Option<&str> {
        self.holder.as_ref()?.sections.get(usize::from(body)).map(|s| s.word.as_str())
    }

    /// The clearance a part is held to, mm.
    pub fn clearance_of(&self, part: Part) -> f64 {
        match part {
            Part::Holder => self.holder_clearance,
            _ => self.shank_clearance,
        }
    }

    /// The widest radius anything on the tool reaches, mm: how far from the axis a cell has to be
    /// before this assembly cannot touch it whatever the height.
    pub fn reach(&self) -> f64 {
        self.sections.iter().fold(0.0_f64, |w, s| w.max(s.reach())) + self.shank_clearance.max(self.holder_clearance)
    }

    /// The widest reach of the sections that can stand **at or below** `ceiling` mm with the tip at
    /// `tip_z`, mm.
    ///
    /// This is the reach a cell scan may use. A spindle head 47 mm above the tool's exit can only
    /// meet material standing at least that far above the tip, so a scan bounded by the whole
    /// assembly's 98.48 mm reach would visit a million cells a move to find that the top of the
    /// blank is nowhere near it. The sections that cannot reach the material's own ceiling are
    /// left out, and the number that comes back is the same one the exact test would need.
    pub fn reach_to(&self, tip_z: f64, ceiling: f64) -> f64 {
        let mut widest = 0.0_f64;
        for s in &self.sections {
            if tip_z + s.z0 >= ceiling {
                continue;
            }
            widest = widest.max(s.reach());
        }
        widest + self.shank_clearance.max(self.holder_clearance)
    }

    /// Where the flutes end above the tip, mm — the height the shank begins at.
    pub fn flute_top(&self) -> Option<f64> {
        self.geometry.flute
    }

    /// Where the tool ends above the tip, mm — the height the collet begins at.
    pub fn tool_top(&self) -> Option<f64> {
        self.geometry.overall
    }

    /// The part of the tool meeting material standing at `offset` mm from the tool axis with its
    /// top at `surface` mm, with the tip at `tip_z`.
    ///
    /// The **lowest** part that meets it is the answer, because the assembly is solid: material
    /// that reaches the holder has already gone past the shank. `tol` is the height within which a
    /// touch is not a touch (the field's own resolution, as the gouge check uses it).
    pub fn enter(&self, offset: [f64; 2], surface: f64, tip_z: f64, tol: f64) -> Option<Enter> {
        for s in &self.sections {
            if s.part == Part::Flute {
                // The cutter's own section doing its job: the gouge check judges the cut.
                continue;
            }
            let clearance = self.clearance_of(s.part);
            let bottom = tip_z + s.z0;
            if surface <= bottom + tol {
                continue;
            }
            // How far inside the section's own footprint the material stands: a rectangle's flat
            // is nearer than its corner, and the boss that a 4th-axis part meets is a rectangle.
            let gap = s.gap_at(offset) + clearance;
            if gap >= 0.0 {
                continue;
            }
            return Some(Enter {
                into: surface - bottom,
                part: s.part,
                body: s.body,
                above: s.z0,
                bottom,
                surface,
                lateral: -gap,
            });
        }
        None
    }

    /// The least gap each part of this assembly keeps from material standing at `offset` mm from
    /// the tool axis with its top at `surface` mm, with the tip at `tip_z` and standing at `at`.
    ///
    /// A part above the material is measured vertically — how far its own bottom stands over the
    /// material's top — and one beside it is measured sideways, because that is the shortest way
    /// out of it. The least of the two over a program is the number a clean job is told, and the
    /// holder's is kept per body, so the line names the collar and the boss by their own gaps.
    pub fn clearances(&self, offset: [f64; 2], surface: f64, tip_z: f64, at: [f64; 3]) -> Clearance {
        let mut out = Clearance { shank: None, holder: None, bodies: Vec::new() };
        self.enter_and_update(offset, surface, tip_z, at, f64::INFINITY, &mut out);
        out
    }

    fn index_bodies(holder: &Holder, existing: &[BodyGap]) -> Vec<usize> {
        let mut names = rustc_hash::FxHashMap::<&str, usize>::default();
        for (i, b) in existing.iter().enumerate() {
            names.entry(&b.word).or_insert(i);
        }
        let mut next = existing.len();
        holder.sections.iter().map(|s| {
            *names.entry(&s.word).or_insert_with(|| {
                let slot = next;
                next += 1;
                slot
            })
        }).collect()
    }

    /// Merge into an existing report, which may contain bodies from another assembly.
    pub fn update_clearances(&self, offset: [f64; 2], surface: f64, tip_z: f64, at: [f64; 3], seen: &mut Clearance) {
        // The public API can also merge two different tools' reports. Only
        // that case needs a remap. The verifier never compares body names.
        if let Some(holder) = &self.holder
            && self.body_slots.iter().enumerate().any(|(body, &slot)| {
                seen.bodies.get(slot).is_some_and(|b| holder.sections[body].word != b.word)
            })
        {
            let slots = Self::index_bodies(holder, &seen.bodies);
            self.measure(offset, surface, tip_z, at, f64::INFINITY, seen, &slots);
        } else {
            self.enter_and_update(offset, surface, tip_z, at, f64::INFINITY, seen);
        }
    }

    /// A vertical gap that cannot improve any recorded minimum requires
    /// no scalar work. Use the original subtraction order, including for
    /// each named body. Material above a bottom still needs its lateral gap.
    #[inline(always)]
    pub(super) fn clearance_lanes<S: fearless_simd::Simd>(
        &self, simd: S, surface: S::f64s, z: S::f64s, seen: Option<&Clearance>,
    ) -> S::mask64s {
        use fearless_simd::{SimdBase, SimdFloat};
        let Some(seen) = seen else { return S::mask64s::splat(simd, -1) };
        let mut needed = S::mask64s::splat(simd, 0);
        for s in &self.sections {
            if s.part == Part::Flute {
                continue;
            }
            let part = if s.part == Part::Holder { seen.holder } else { seen.shank };
            let mut limit = part.map_or(f64::INFINITY, |g| g.mm);
            if let Some(body) = s.body {
                let slot = self.body_slots[usize::from(body)];
                limit = limit.max(seen.bodies[slot].gap.mm);
            }
            let bottom = z + s.z0;
            needed |= !surface.simd_le(bottom) | (bottom - surface).simd_lt(limit);
        }
        needed
    }

    /// The verifier owns one accumulator per tool. Record the first contact in
    /// section order, but keep walking for the other bodies' clearance minima.
    #[inline(always)]
    pub(super) fn enter_and_update(
        &self, offset: [f64; 2], surface: f64, tip_z: f64, at: [f64; 3], tol: f64, seen: &mut Clearance,
    ) -> Option<Enter> {
        self.measure(offset, surface, tip_z, at, tol, seen, &self.body_slots)
    }

    #[inline(always)]
    fn measure(
        &self, offset: [f64; 2], surface: f64, tip_z: f64, at: [f64; 3], tol: f64, seen: &mut Clearance, slots: &[usize],
    ) -> Option<Enter> {
        let mut radial = None;
        let mut first = None;
        for s in &self.sections {
            if s.part == Part::Flute {
                continue;
            }
            let bottom = tip_z + s.z0;
            let mm = if surface <= bottom {
                bottom - surface
            } else {
                let lateral = s.gap_with_radius(offset, &mut radial) + self.clearance_of(s.part);
                if first.is_none() && !(surface <= bottom + tol) && !(lateral >= 0.0) {
                    first = Some(Enter {
                        into: surface - bottom, part: s.part, body: s.body,
                        above: s.z0, bottom, surface, lateral: -lateral,
                    });
                }
                lateral
            };
            let gap = Gap { mm, surface, at };
            let slot = if s.part == Part::Holder { &mut seen.holder } else { &mut seen.shank };
            if slot.is_none_or(|g| mm < g.mm) {
                *slot = Some(gap);
            }
            if let Some(body) = s.body {
                let i = slots[usize::from(body)];
                if i == seen.bodies.len() {
                    let word = self.body_word(body).unwrap_or("section of the holder").to_owned();
                    seen.bodies.push(BodyGap { word, gap });
                } else if mm < seen.bodies[i].gap.mm {
                    seen.bodies[i].gap = gap;
                }
            }
        }
        first
    }
}

/// The stack one tool's numbers make, bottom to top.
fn sections_of(g: &Geometry, holder: Option<&Holder>) -> Vec<Section> {
    let cutter = g.cutter.max(1e-6);
    // A stated shank is believed, narrower or wider than the cut. Router bits are sold the other
    // way round from end mills — a 12.7 mm head on a 6.35 mm shaft, with the neck between them —
    // and clamping the shank up to the cutter modelled that neck as a head-diameter peg standing
    // on its own flutes, so the sweep called the wall of every slot the bit fits a shank collision.
    // Zero means the setup never stated one, and only then does the cutter's own width speak.
    let shank = if g.shank.is_finite() && g.shank > 0.0 { g.shank } else { cutter };
    let holder_radius = g.holder.max(shank);
    // A length the library never stated is a height the assembly cannot place a part at, and the
    // honest answer is to leave that part out — not to fill the missing height with a cylinder that
    // reaches down to the tip. The old fallback did exactly that, and it turned every pass deeper
    // than the cell size into a "shank in the wall" on a tool whose 17 mm of flute was never in
    // question. What is missing is said in the check's `limits`; what is known is checked.
    match (g.flute, g.overall) {
        (Some(l), Some(o)) if l > 0.0 && o >= l => {
            let mut out = tip_sections(g, cutter, l);
            // A flat tip slices to nothing, so the flute body has to be stated here or the section
            // list would jump from the tip straight to the shank: a plain 3 mm cutter would be
            // 3 mm across only *above* its flutes, which is the one place it never is.
            let start = out.last().map_or(0.0, |s: &Section| s.z1);
            if start < l {
                out.push(Section::disc(start, l, cutter, Part::Flute));
            }
            out.push(Section::disc(l, o, shank, Part::Shank));
            out.extend(holder_sections(o, holder_radius, holder));
            out
        }
        // The flutes are known and the tool's end is not: everything above the flutes is the shank,
        // open-ended. No holder, because where the collet begins is exactly what was not stated.
        (Some(l), None) if l > 0.0 => {
            let mut out = tip_sections(g, cutter, l);
            let start = out.last().map_or(0.0, |s: &Section| s.z1);
            if start < l {
                out.push(Section::disc(start, l, cutter, Part::Flute));
            }
            out.push(Section::disc(l, f64::INFINITY, shank, Part::Shank));
            out
        }
        // The tool's end is known and the flutes are not: the collet starts at the stated height
        // and is checked from there. The shank has no stated bottom, so it is not claimed.
        (_, Some(o)) if o > 0.0 => holder_sections(o, holder_radius, holder),
        // Neither: nothing above the tip can be placed, and the check says so in `limits`. The
        // cutter itself is still a known body at a known height — its own diameter, at the tip —
        // and leaving it out is worse than incomplete: the planner routes keep-outs with this same
        // stack, so an empty envelope meant a declared clamp standing in the pass was not cut out
        // of the region at all and the cutter drove through it. The section is a **flute**, which
        // is what that part of the tool is: it is allowed to be in material, so the gouge check
        // still owns whatever it meets, and no shank or holder is claimed at a height nobody
        // stated.
        _ => vec![Section::disc(0.0, f64::INFINITY, cutter, Part::Flute)],
    }
}

/// The collet and holder, bottom to top, from the machine's own measured nose when it has one.
///
/// `at` is where the tool's own end is above the tip, mm — the height the first body stands at.
/// A machine with no profile gets the single cylinder the check has always used: the widest collet
/// it takes, open-ended above the tool. A machine with one gets its own bodies, each with the
/// shape the model measured — a collar about the axis, a cartridge boss and a head block that are
/// rectangles — and the last of them open-ended, because the head runs off the top of the model.
fn holder_sections(at: f64, holder_radius: f64, holder: Option<&Holder>) -> Vec<Section> {
    let Some(holder) = holder.filter(|h| !h.sections.is_empty()) else {
        return vec![Section::disc(at, f64::INFINITY, holder_radius, Part::Holder)];
    };
    let last = holder.sections.len() - 1;
    holder
        .sections
        .iter()
        .enumerate()
        .map(|(i, s)| Section {
            z0: at + s.from,
            // The head runs off the end of every model of it; open-ended above the last body is
            // the conservative reading, and it is what the single-cylinder envelope did too.
            z1: if i == last { f64::INFINITY } else { at + s.to },
            shape: s.shape(),
            part: Part::Holder,
            body: Some(u8::try_from(i).unwrap_or(u8::MAX)),
        })
        .collect()
}

/// The cutting end, sliced: a ball's hemisphere or a point's cone, each slice at its own top's
/// radius.
fn tip_sections(g: &Geometry, cutter: f64, flute: f64) -> Vec<Section> {
    let mut out = Vec::new();
    match g.tip {
        Tip::Flat | Tip::Other => {}
        Tip::Ball => {
            let r = cutter;
            let height = r.min(flute);
            for k in 1..=TIP_SLICES {
                #[allow(clippy::cast_precision_loss)]
                let z1 = height * (k as f64) / (TIP_SLICES as f64);
                // The sphere: radius² = R² − (R − z)², at the slice's own top.
                let radius = (r * r - (r - z1).max(0.0).powi(2)).max(0.0).sqrt().max(1e-6);
                #[allow(clippy::cast_precision_loss)]
                let z0 = height * ((k - 1) as f64) / (TIP_SLICES as f64);
                out.push(Section::disc(z0, z1, radius.min(cutter), Part::Flute));
            }
        }
        Tip::Cone | Tip::Drill => {
            let angle = g
                .tip_angle
                .or(if g.tip == Tip::Drill { Some(SELF_DRILL_ANGLE) } else { None });
            let Some(angle) = angle else {
                // A V-bit with no angle is a V-bit with no shape: nothing to slice.
                return out;
            };
            let flat = g.tip_diameter.unwrap_or(0.0).max(0.0) * 0.5;
            let tan = (angle * 0.5).to_radians().tan();
            if !(tan.is_finite() && tan > 0.0) || flat >= cutter {
                return out;
            }
            let height = ((cutter - flat) / tan).min(flute);
            // **Slices that get finer towards the point.** A cone's radius grows linearly from the
            // flat at its point, so an equal-height slice fits it — badly — where it is *narrow*:
            // eight slices over a 16 mm cone are 2 mm tall, and that reports a 0.51 mm radius 1 mm
            // from a tip that is 0.33 mm wide there, which is how a groove the bit fits in gets
            // called a collision. Each slice is reported at the radius of its own top (the
            // conservative side, so nothing inside it is missed); halving the error by making the
            // slices steadily taller up the cone costs a handful of sections and keeps the error at
            // the point to a hundredth of a millimetre. See `TIP_SLICES` for the ball, whose
            // hemisphere is not linear and whose slices stay equal.
            let mut z0 = 0.0_f64;
            let mut step = 0.05_f64;
            for _ in 0..TIP_SLICES_MAX {
                if z0 >= height - 1e-9 {
                    break;
                }
                let z1 = (z0 + step).min(height);
                let radius = (flat + z1 * tan).min(cutter).max(1e-6);
                out.push(Section::disc(z0, z1, radius, Part::Flute));
                z0 = z1;
                step *= 1.5;
            }
        }
    }
    out
}

/// The included angle a twist drill has when the library publishes none: ISO 118°.
const SELF_DRILL_ANGLE: f64 = 118.0;

#[test]
fn wave8_preindexed_bodies_keep_first_contact_and_equal_minima() {
    use crate::machine::HolderSection;
    let section = |word: &str, from: f64, radius: Option<f64>| HolderSection {
        word: word.to_owned(), from, to: from + 1.0, radius, half: radius.is_none().then_some([3.0, 4.0]),
        centre: None, drawn: None,
    };
    let holder = Holder {
        sections: vec![section("collar", 0.0, Some(2.0)), section("boss", 1.0, None), section("collar", 2.0, Some(3.0))],
        ..Holder::default()
    };
    let tool = ToolAssembly::of_held(
        Geometry { cutter: 1.0, shank: 1.0, flute: Some(1.0), overall: Some(2.0), ..Geometry::default() },
        Some(&holder),
    ).with_clearances(0.125, 0.25);
    let mut seen = Clearance { shank: None, holder: None, bodies: Vec::new() };
    let mut expected = seen.clone();
    for (step, (x, surface)) in [(0.0, -5.0), (1.5, 0.0), (-1.5, 0.0), (0.0, 0.0), (-0.0, 0.0)].into_iter().enumerate() {
        let offset = [x, 0.0];
        let at = [x, step as f64, -6.0];
        let hit = tool.enter_and_update(offset, surface, -6.0, at, 0.02, &mut seen);
        assert_eq!(hit, tool.enter(offset, surface, -6.0, 0.02));
        // Independent section walk with the original name-based reduction.
        for s in tool.sections().iter().filter(|s| s.part != Part::Flute) {
            let bottom = at[2] + s.z0;
            let mm = if surface <= bottom { bottom - surface } else { s.gap_at(offset) + tool.clearance_of(s.part) };
            let gap = Gap { mm, surface, at };
            let slot = if s.part == Part::Holder { &mut expected.holder } else { &mut expected.shank };
            if slot.is_none_or(|old| mm < old.mm) {
                *slot = Some(gap);
            }
            if let Some(body) = s.body {
                let word = tool.body_word(body).unwrap_or("section of the holder");
                match expected.bodies.iter_mut().find(|b| b.word == word) {
                    Some(b) if mm < b.gap.mm => b.gap = gap,
                    Some(_) => {}
                    None => expected.bodies.push(BodyGap { word: word.to_owned(), gap }),
                }
            }
        }
        assert_eq!(seen, expected);
    }
    assert_eq!(seen.bodies.len(), 2);
    assert_eq!(seen.bodies[0].word, "collar");
    assert_eq!(seen.bodies[0].gap.mm, -2.75);
    assert_eq!(seen.bodies[0].gap.at[1], 3.0);
    let mut reordered = tool.clearances([8.0, 0.0], 0.0, -6.0, [0.0; 3]);
    reordered.bodies.reverse();
    tool.update_clearances([0.0, 0.0], 0.0, -6.0, [0.0, 3.0, -6.0], &mut reordered);
    reordered.bodies.reverse();
    assert_eq!(reordered, seen);
}
