//! `cam.verify`: the program checked against the part, the stock and its own timings, before it is
//! posted.
//!
//! What is checked, and against what:
//!
//! * **Gouge.** The cutter's own swept column is compared with the part's surface. The part is
//!   read out of the design's own triangulation as a height map over the same grid the simulation
//!   uses: at each cell, the **top** of the part (its highest up-facing surface) and the **bottom**
//!   (its lowest down-facing one). A move whose tool is below the top *and at or above the
//!   bottom* is inside the part's own body: a gouge, at the move and the coordinates, with how far
//!   below the surface it went. A move that reaches below the bottom is *clearance* — the tool is
//!   under the part, which is exactly what a through contour does to free it, and is counted, not
//!   reported. A move that starts above the top is the blank coming off. The height map is the
//!   right model for a 2.5D job: the cutter comes down from above, so the material it must not
//!   pass through over a cell is the part between those two heights, and a cell with no part over
//!   it is stock that was always meant to come off.
//!
//!   A cut that reaches below the bottom where the design **has a floor to leave** — a cell whose
//!   neighbours are the same floor, so it is not the part's silhouette — is its own finding
//!   (`through`): the pocket that went clean through the plate. That is not a gouge (the tool is
//!   under the part, not in it) and not clearance either (the floor was meant to stay).
//!
//!   Except for CAD-backed partial bevels (checked also for unauthorized flank contact),
//!   a gouge is claimed only where the cutter's **own axis** is over part material, a cell clear of
//!   the part's silhouette. Where the part's wall stands the map places it to a cell at best, and a
//!   contour passes within a cell of it on purpose: a tool clearing a part's outside would otherwise
//!   be reported as 1.5 mm inside its wall at every move, which is a false alarm on the most common
//!   shape a job has. A cut that shaves a wall while the axis is off the part is therefore not
//!   claimed, and the reply says so in `limits`.
//!
//!   **What an operation's own plan takes off is not a gouge of it.** The part the map holds is the
//!   design solid, and a groove cut *into* it is material the design does not show — so an
//!   `engrave`, a `vcarve` and a `deburr`, whose whole job is to take material off a surface the
//!   drawing leaves flat, read as gouges on every correct move. A lettering job on a plate was 194
//!   of them. The planner knows the floor its own cut reaches (a cone's groove is
//!   `(width/2 − tip_radius) / tan(α/2)` deep; a V-carve's is the region's own width, cell by cell;
//!   a deburr's is the break it was asked for), so it **declares** it on the target ([`Intent`],
//!   [`Target::intend_along`], [`Target::intend_region`]) and the check compares the moves of that
//!   operation — and only that operation — with the surface it declared. Down to it is the drawing;
//!   below it is a gouge like any other; outside its footprint the part's own surface stands
//!   unchanged.
//!
//! * **Collision.** The tool is more than its cutter: the flutes end at `tip + flute_length`, the
//!   shank runs to the measured projection (otherwise the overall length), and the collet and holder sit above that, wider than
//!   either. A cell whose material stands above the top of the flutes, within the shank's own
//!   radius of the path, is the shank inside the work — the deep pocket on the short bit, and the
//!   1 mm cutter on a 3.175 mm shank crowding a wall. The same test with the holder's radius and
//!   its height above the tip catches the cut that is deeper than the whole tool, where every
//!   flute is cutting free and the nut is in the wall. A holding tab that a later move cuts is the
//!   same kind: the tab was the only thing holding the part. And the plate's tapped holes are
//!   where clamps bolt, so a tool below the blank's own top *off the blank's footprint* is in the
//!   space a clamp occupies — the one thing on a Carvera that is not in the design.
//!
//! * **Rapid.** The one check that needs the field as it stands: a rapid whose tip is below the
//!   material at a cell it crosses passes through stock that exists at that moment in the
//!   program. The field is the simulation's own ([`Field`]), swept in program order, so "material
//!   at that point in the program" means exactly what the playback shows.
//!
//! * **Below the table.** The blank stands on the work table, so its own underside is the table's
//!   surface and the bottom of the machine's Z travel. A move that reaches past it has nothing to
//!   cut and a plate to drive into: the cheapest check here, and the one that catches a depth
//!   typed with the wrong sign.
//!
//! * **Flute.** An operation whose pass is deeper than the cutter's flute rubs its shank through
//!   the wall for the rest of the pass. The planner refuses it; this check is what a hand-written
//!   operation meets.
//!
//! * **Load.** Per operation, the cut is compared with the tool's material preset: a pass deeper
//!   or wider than the numbers that were chosen for this cutter in this material, or a full-width
//!   slot, is reported with both numbers. A **warning**: a recommendation, not a refusal.
//!
//! * **Spindle.** The program's own spindle words — `M3`/`M4`/`M5`, the `S` word, and the `G4`
//!   dwell after it — are walked with the moves: `cam_post`'s plan for the document is the check's
//!   model of it, so what is judged is the spindle the file will have. A move that removes material
//!   while the spindle is stopped, or before its `M3` at the operation's own speed, is a failure at
//!   that move; so is a spindle word written with the cutter still in the work — an `M5` or an `S`
//!   change in the middle of a cut. A move removes material when its tip is below the surface
//!   standing at a cell it covers, so **an air cut needs no spindle at all**: a program whose every
//!   Z is lifted above the stock cuts nothing and is clean without a single `M3`.
//!
//!   The speed is judged too: the spindle turning at 3 000 rpm where the operation declares 15 000,
//!   or above the machine's own `spindle.max_rpm`, is a failure with the commanded speed, the actual
//!   one, and where. The dwell is carried with each word and reported with it, but not judged: the
//!   C1's spindle is closed-loop and no source publishes how long it takes to reach speed.
//!
//! * **Feed ceiling.** Two limits that do not depend on the blank's material, next to the chip-load
//!   band which does: the machine profile's own `feeds.max_feed_xy` / `max_feed_z` clamp (3 000
//!   mm/min on a C1, Makera's own post clamp), and `rpm × flutes × the tool's own max chipload` —
//!   the heaviest chip any of that cutter's library presets publishes. The band asks whether a chip
//!   suits the plastic and answers with advice; these ask whether the machine and the cutter will
//!   take it, and answer as failures. They are separate finding kinds on purpose: the operator needs
//!   to know which one fired.
//!
//! * **Chip load.** `feed / (rpm × flutes)` is what one tooth takes per turn. Outside the band for
//!   the blank's material — aluminum, or one of the plastics, each named on the finding — the cut
//!   either rubs or overloads the cutter. Also a **warning**, and it changes no posted byte: the
//!   bands come from the tool library's own presets for those materials, widened, and a number
//!   this build advises about is not a number it refuses.
//!
//! * **Under-fed.** The band's floor is the lightest chip any cutter the library publishes takes, so
//!   on a 1/8 in single flute it sits at 0.015 mm/tooth while a resin stops cutting at three times
//!   that. The other half of the question is therefore asked against **the material's own number for
//!   this cutter** ([`thin_feed`]): 0.032 mm of chip per mm of diameter for PVC, so 0.10 mm/tooth on
//!   a Ø3.175 mm cutter, and a cut below four fifths of it is reported with the arithmetic, the
//!   hazard ("under about 0.03 a thermoplastic rubs, heats and strings") and the feed that fixes it.
//!   A **plunge** is judged separately and to a third of the same number ([`thin_plunge`]), because
//!   a straight descent cuts at the one place on the cutter with no surface speed: a few hundredths
//!   of a millimetre per tooth straight down polishes the floor. A metal is not judged on either
//!   side — aluminium loses its edge to a chip that is too heavy, and its own numbers are the
//!   build's defaults.
//!
//! What it cannot tell, it says ([`Report`]'s caller builds `unknown`): the fixture is not in the
//! design, a tool whose flute length was never stated has no shank to check, and a gouge thinner
//! than one cell never reaches a cell centre. Those are the limits this build has, named rather
//! than rounded to a pass.
//!
//! * **Uncut.** The complement of a gouge, and the only check here about a move that was never
//!   made: the stock that the design says must come off and the simulation says is still standing
//!   when the program ends. The target is `(stock − part)` — at each cell of the simulation's own
//!   grid, how far below the stock top the part's surface stands, and the whole blank where the
//!   design has no material at all (a hole through it). The diff is material still standing above
//!   where the part wants it: a forgotten region, an island offset that stopped short, a stepover
//!   too coarse to clean the floor between passes. One finding per **place**, with the location,
//!   the depth still standing and the fraction of the region that is untouched — a place, not a
//!   category, because "material somewhere" is what an operator can do nothing with.
//!
//!   It is claimed only over the part's own footprint: above the part's surface there is material
//!   the drawing says must come out, while the blank's margin around the part is offcut a job may
//!   leave on purpose. Material below the part's own underside, and beside a vertical wall where
//!   the map can place the wall to a cell at best, are not claimed either — `limits` says so.
//!
//! # Why a cell's disc is shrunk
//!
//! A cell is decided whole: the simulation marks a cell cut when the tool's disc touches its
//! centre ([`Field::cut`]), so a cell whose centre sits a hundredth of a millimetre inside a
//! correctly machined wall is marked cut to the full depth of the pass. Judged naively that is a
//! gouge a cell wide along every wall of every correct program. So a cell is only judged when the
//! disc covers it *clear of its rim*: a cell within `radius - half a cell` of the path. A gouge
//! that thin is below what the field can resolve at all, which is why the resolution is reported
//! in [`Report`] and in the reply's `limits`.

use std::collections::HashMap;
use std::time::Instant;

use fearless_simd::{Level, dispatch, prelude::*};

use cam_post::spindle::SpindleWord;
use cam_core::geom::P2;
use cam_core::region::Region;

use crate::cmd::cam_assembly::{Clearance, Enter, Gap, Geometry, Tip, ToolAssembly};
use crate::cmd::cam_field::{Ball, Cone, Field, Projection, Segment, Tip as FieldTip};
use crate::cmd::cam_keepout::{self, Part, Section};
use crate::cmd::cam_mesh::CellRect;
use crate::machine::Holder;

mod flex;
pub(crate) use flex::FlexSetup;

/// Attribute each verification chord through its source segment. Keep-out
/// routing may insert rapids, so contour provenance counts only cutting moves.
fn contour_sides(op: &cam_core::model::Operation, sources: &[u32], out: &mut Vec<Option<bool>>) {
    use cam_core::direction::{DirectionPolicy, MaterialSide};
    let Some(report) = op.direction.as_ref().filter(|_| op.kind.as_str() == "contour") else {
        out.resize(out.len() + sources.len(), None);
        return;
    };
    let left = DirectionPolicy::new(report.spindle, report.requested).material_side() == MaterialSide::Left;
    let mut cut = 0;
    let sides: Vec<_> = op.segments.iter().map(|s| {
        if !s.is_cut() { return None; }
        let wall = report.non_wall_cuts.binary_search(&cut).is_err();
        cut += 1;
        wall.then_some(left)
    }).collect();
    out.extend(sources.iter().map(|&idx| sides.get(idx as usize).copied().flatten()));
}

/// How far, mm, below the part's own surface a cut has to go before it is a gouge. Two hundredths
/// of a millimetre is a tenth of the coarsest cell the check runs at, and well under the 0.05 mm
/// a machine repeats to: a cut within it is on the surface, not in it.
pub const GOUGE_TOL_MM: f64 = 0.02;

/// How far, mm, a sampling of the map may stray from one plane and still count as a planar face.
///
/// Not a machining tolerance: `raster` evaluates each triangle's plane at the cell centre, so a
/// planar face reproduces itself to rounding (well under a picometre) and any real bend in the
/// surface is orders of magnitude larger. This is the line between "the map placed the surface
/// here" and "the surface moves through the cell", and it exists so a cell of flat ground can
/// never be excused as unresolved.
pub const PLANE_TOL_MM: f64 = 1e-6;

/// How far, mm, a move may reach below the work table and still be cutting on it.
///
/// A through cut is planned [`super::cam_plan`]'s 0.2 mm past the material so it breaks out rather
/// than leaving a skin, so the blank's own underside is not the last millimetre a correct program
/// reaches: 0.25 mm is that breakthrough with room for the triangulation's tolerance, and a move
/// further past it has nothing left to cut.
pub const TABLE_TOL_MM: f64 = 0.25;

/// One chip-load band: the millimetres one tooth may take, per turn, for a class of material.
///
/// The numbers are the tool library's own: its 35 aluminum presets imply 0.0011–0.0417 mm/tooth
/// at `feed / (rpm × flutes)`, its 73 plastic ones 0.0033–0.10, its 103 PVC presets 0.023–0.192,
/// its CPVC ones 0.020–0.163 and its ABS ones 0.029–0.24. A band is that range with a margin
/// either side, because a job may use a cutter the library does not hold and because a chip load
/// is a recommendation rounded to the numbers a person can dial in. It is a **warning**: a cut
/// outside it is a cut to look at, not one this build refuses to post.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    /// The material class, as a finding names it.
    pub name: &'static str,
    /// The lightest chip that still cuts rather than rubs, mm per tooth.
    pub lo: f64,
    /// The heaviest chip the cutter and the machine will take, mm per tooth.
    pub hi: f64,
}

/// The band for aluminum: the library's aluminum presets (0.0011–0.0417 mm/tooth) with a margin
/// either side. Below it the tooth rubs and work-hardens; above it the cutter is overloaded.
pub const ALUMINUM_BAND: Band = Band { name: "aluminum", lo: 0.002, hi: 0.06 };

/// The band for plastic: the library's plastic presets (0.0033–0.10 mm/tooth) with a margin either
/// side. Plastic chips carry heat, so a too-light cut melts the swarf back into the slot.
pub const PLASTIC_BAND: Band = Band { name: "plastic", lo: 0.003, hi: 0.15 };

/// The band for rigid PVC: the library's PVC presets, which are 0.032 mm of chip per millimetre of
/// cutter diameter, imply 0.023–0.192 mm/tooth across the 0.73–6 mm cutters it publishes them for.
///
/// The width is the diameter range, not slop: a chip load is a share of the cutter, so a 0.7 mm
/// thread mill and a 6 mm O-flute cannot share one number and still have a band worth checking
/// against. Below it the tooth rubs and the swarf welds into the slot; above it the cutter is
/// overloaded and the wall burns.
pub const PVC_BAND: Band = Band { name: "pvc", lo: 0.015, hi: 0.22 };

/// The band for CPVC: 18% below PVC's, which is the resin's own derate (its presets are 0.0272 mm
/// of chip per millimetre of diameter, so 0.020–0.163 across the library's cutters).
///
/// CPVC is harder, more brittle and more heat-sensitive than PVC: the same chip load that cuts
/// PVC clean burns CPVC and stress-cracks the wall, which is why it has a band of its own rather
/// than PVC's, and why a finding names it.
pub const CPVC_BAND: Band = Band { name: "cpvc", lo: 0.013, hi: 0.19 };

/// The band for ABS: 25% above PVC's, and its presets are 0.040 mm of chip per millimetre of
/// diameter (0.029–0.24 across the library's cutters).
///
/// ABS is the gummy one: a light feed smears it, re-welds the chip into the kerf and leaves the
/// poor finish that looks like a dull cutter. The band is wider at the top because a bigger chip
/// is the remedy, not the fault.
pub const ABS_BAND: Band = Band { name: "abs", lo: 0.020, hi: 0.28 };

/// The chip-load band a material is judged against, by the name the job calls it.
///
/// `None` for a material this build has no band for (wood, brass, PCB, carbon): the check says so
/// in the reply's `limits` instead of applying an aluminum band to pine.
///
/// The resins are matched before the general plastic band, because their names contain its
/// letters: `cpvc` before `pvc` (CPVC is not a PVC job and must not be judged as one), and neither
/// is left in the plastic list, or the generic band would answer for them and a CPVC finding
/// would name `plastic`.
pub fn band_for(material: &str) -> Option<Band> {
    let m = material.trim().to_ascii_lowercase();
    if m.contains("alumin") || m.contains("6061") || m.contains("7075") {
        Some(ALUMINUM_BAND)
    } else {
        use cam_core::ops::thermal::{resin, Resin};
        Some(match resin(material)? {
            Resin::Cpvc => CPVC_BAND,
            Resin::Pvc => PVC_BAND,
            Resin::Abs => ABS_BAND,
            _ => PLASTIC_BAND,
        })
    }
}

/// **What kind of number `kc` is** — which is what the finding's sentence hangs on.
///
/// A check that multiplies a cut by a constant owes the operator the difference between "this was
/// measured" and "this build decided", and a wrong sentence here is worse than no check at all: an
/// operator who is told 90 N/mm² is published for oak will believe it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Basis {
    /// The cited source's own figure for this material class, at the chip thickness stated.
    Published,
    /// The cited figure scaled to this class by a factor **this build** chose — a density ratio, a
    /// neighbouring material. The base is measured and cited; the scaling is not.
    Derived,
    /// No source this build holds carries a figure for the material. The number is this build's
    /// own, and every finding that uses it says so and prints it.
    Assumed,
}

impl Basis {
    /// `true` when the finding must say "assumption" in as many words.
    #[must_use]
    pub fn is_assumed(self) -> bool {
        matches!(self, Basis::Assumed)
    }
}

/// The **specific cutting force** of one material class: what the power model multiplies a cut's
/// removal rate by, in N/mm².
///
/// One N/mm² is one millijoule per cubic millimetre (1 N·mm⁻² = 1 mJ·mm⁻³), so this is a specific
/// cutting **energy** as much as a force: the joules the edge spends on each cubic millimetre it
/// lifts. Multiplied by the removal rate it is a watt, which is why the arithmetic in
/// [`cut_power`] is `ap × ae × vf × kc / 60 000`.
///
/// **The chip thickness the number was read at matters, and it is stated.** A `kc` quoted at a
/// 1 mm chip (Kienzle's `kc1.1`) under-states the force of the 0.01–0.1 mm chip a router actually
/// takes: the thinner the chip, the more energy goes into rubbing and ploughing rather than
/// shearing, so the force per cubic millimetre rises. The values here are read at, derived to, or
/// assumed at the chip this shop's own prescriptions cut at, and [`PowerConstant::basis`] plus
/// [`PowerConstant::cite`] say which, in that order of confidence.
///
/// [`Basis::Assumed`] is not decoration. Where it is set no published figure for the material was
/// found, the number is this build's own, and every finding that uses it says so in as many words
/// rather than dressing an assumption up as a measurement. A material with no constant at all
/// ([`power_for`] answering `None`) is not judged at all, and `cam.verify` says that in `limits`
/// instead of applying a neighbour's number to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PowerConstant {
    /// The material class, as a finding names it.
    pub name: &'static str,
    /// Specific cutting force at the chip thickness a router takes, N/mm² (= mJ/mm³).
    pub kc: f64,
    /// How `kc` is known: measured, derived from a measurement, or assumed.
    pub basis: Basis,
    /// Where the number comes from, in one clause a finding can carry.
    pub cite: &'static str,
}

/// Hardwood — oak first, because that is the material the only source this build holds measured.
///
/// **Measured, then modelled.** Đurković & Danon (*Wood Research* 62(2) 2017, Tab. 3) back-compute
/// the specific cutting resistance of oak from the **cutting power they measured** in peripheral
/// milling (their Fig. 2), using Kršljak's coefficient model with `Ke1 = 14 N/mm²` and a
/// chip-thickness correction read off their own runs. Across the 0.022–0.130 mm chips those runs
/// took, the computed resistance spans **58.0–140.6 N/mm²**; 90 is the middle of that range, which
/// is the honest choice for a class that also holds beech, maple and ash — denser than oak, and
/// cutting harder than it at the same chip.
pub const HARDWOOD_POWER: PowerConstant = PowerConstant {
    name: "hardwood",
    kc: 90.0,
    basis: Basis::Published,
    cite: "Đurković & Danon, *Wood Research* 62(2) 2017 Tab. 3 — the specific resistance of oak back-computed from measured peripheral-milling cutting power is 58.0–140.6 N/mm² across the 0.022–0.130 mm chips those runs took; 90 N/mm² is the middle of that range",
};

/// Softwood — pine, because that is the blank this shop cuts.
///
/// **Derived, and the factor is this build's own.** Half the hardwood figure: conifer wood is the
/// lighter class (the pines are 0.35–0.55 g/cm³ dry against red oak's ~0.70) and cutting resistance
/// tracks density. That is a scaling argument, not a measurement of pine — the source measured oak
/// — so it is labelled [`Basis::Derived`] and the finding says "derived" rather than "published".
///
/// Half of oak errs on the **lenient** side for a dense pine, which is deliberate: a kc that is too
/// high would stop programs this shop already runs, and the difference between 45 and 60 N/mm² is
/// the difference between a warning and a failure on a 4 mm pass, not between a good part and a
/// ruined one. The bound it enforces is the one that matters — a full-width, full-depth slot.
pub const SOFTWOOD_POWER: PowerConstant = PowerConstant {
    name: "softwood",
    kc: 45.0,
    basis: Basis::Derived,
    cite: "half the oak figure above (45 N/mm²): conifer wood is the lighter class — the pines are 0.35–0.55 g/cm³ dry against red oak's ~0.70 — and cutting resistance tracks density, so the factor comes from the woods' densities, not from a measurement of pine",
};

/// Aluminum alloys. **An assumption**: this build holds no published `kc` for a wrought alloy at
/// the 0.01–0.1 mm chip a router takes, and Kienzle's `kc1.1` (read at a 1 mm chip, corrected by an
/// exponent the alloy's temper changes) is a derivation this build cannot cite a source for. The
/// number is set an order above the woods and well under steel, and every aluminium finding says
/// it is an assumption.
pub const ALUMINUM_POWER: PowerConstant = PowerConstant {
    name: "aluminum",
    kc: 900.0,
    basis: Basis::Assumed,
    cite: "900 N/mm² is this build's assumption: it holds no published specific cutting force for a wrought aluminium alloy at the chip a router takes",
};

/// Rigid PVC. **An assumption**, and the finding says so: no source this build holds publishes a
/// specific cutting force for a thermoplastic, and a router's chip is far from the metal-cutting
/// charts in any case.
pub const PVC_POWER: PowerConstant = PowerConstant {
    name: "pvc",
    kc: 110.0,
    basis: Basis::Assumed,
    cite: "110 N/mm² is this build's assumption: it holds no published specific cutting force for rigid PVC",
};

/// CPVC: PVC's assumed number raised by the same ~18 % the chip-load band is derated by (Ready
/// Plastics' note that CPVC is "approximately 10–15 % harder than Type 1 PVC"). Assumed, as PVC's
/// is, and said so.
pub const CPVC_POWER: PowerConstant = PowerConstant {
    name: "cpvc",
    kc: 130.0,
    basis: Basis::Assumed,
    cite: "130 N/mm² is this build's assumption — PVC's assumed 110 raised by the ~18 % Ready Plastics reports CPVC harder by — and no published figure is held for either",
};

/// ABS: below PVC, the gummier resin. Assumed, as PVC's is.
pub const ABS_POWER: PowerConstant = PowerConstant {
    name: "abs",
    kc: 80.0,
    basis: Basis::Assumed,
    cite: "80 N/mm² is this build's assumption, below PVC's because ABS is the softer, gummier resin; no published figure is held",
};

/// The generic plastics band's material: acrylic, polycarbonate, acetal and the rest. Assumed.
pub const PLASTIC_POWER: PowerConstant = PowerConstant {
    name: "plastic",
    kc: 100.0,
    basis: Basis::Assumed,
    cite: "100 N/mm² is this build's assumption for the unfilled rigid thermoplastics; no published figure is held",
};


/// The specific cutting force [`power_for`] judges a material by, or `None` for one this build
/// holds no number for (`brass`, `PCB`, `carbon`, and an unnamed blank).
///
/// Matched in the same order as [`band_for`] and for the same reason — the resins before the
/// general plastic band, because their names contain its letters — with the woods after the
/// plastics. A blank that says only "wood" is judged as the **harder** class: at this bench an
/// unnamed blank is as often oak as pine, and a limit that guesses low is a limit that burns the
/// denser blank.
pub fn power_for(material: &str) -> Option<PowerConstant> {
    let m = material.trim().to_ascii_lowercase();
    if m.contains("alumin") || m.contains("6061") || m.contains("7075") {
        Some(ALUMINUM_POWER)
    } else if let Some(family) = cam_core::ops::thermal::resin(material) {
        use cam_core::ops::thermal::Resin;
        Some(match family {
            Resin::Cpvc => CPVC_POWER,
            Resin::Pvc => PVC_POWER,
            Resin::Abs => ABS_POWER,
            _ => PLASTIC_POWER,
        })
    } else if ["softwood", "pine", "fir", "spruce", "cedar", "redwood", "balsa", "hemlock", "larch", "plywood", "mdf"].iter().any(|k| m.contains(k)) {
        Some(SOFTWOOD_POWER)
    } else if ["hardwood", "oak", "maple", "ash", "birch", "beech", "walnut", "cherry", "mahogany", "teak", "meranti", "iroko", "sapele", "elm", "poplar"]
        .iter()
        .any(|k| m.contains(k))
    {
        Some(HARDWOOD_POWER)
    } else if m.contains("wood") || m.contains("timber") {
        // A blank called "wood" and nothing more: the denser class, for the reason above.
        Some(HARDWOOD_POWER)
    } else {
        None
    }
}

/// How much of the spindle's **nameplate** reaches the cutter.
///
/// `spindle.power_w` is the motor's *input* rating — `machine.rs`'s own field doc says so, and says
/// the profile carries no torque curve at all — so a watt at the nameplate is not a watt of cutting:
/// the drive and the motor lose their share between the wall and the flutes. 0.8 is this build's
/// assumption, stated wherever it matters rather than buried here: **160 W** of the Carvera C1's
/// 200 W is the continuous power the check allows the cut.
///
/// It is deliberately a plain ratio and not a speed-dependent efficiency, because the profile
/// publishes no efficiency curve to make one from: a number this build invented in two dimensions
/// would be no more measured than this one, and much harder to argue with.
pub const POWER_SHAFT_SHARE: f64 = 0.8;

/// The share of the usable power at which a cut is reported as a **warning**, before it is a
/// failure: 80 %, so a pass with a fifth of the spindle still in reserve is already a pass to look
/// at on a machine whose whole rating is 160 W of cutting.
pub const POWER_WARN_SHARE: f64 = 0.8;

/// The watts a cut draws at the cutter: `ap × ae × vf × kc / 60 000`.
///
/// `ap` the depth of cut (mm), `ae` the radial width of cut (mm), `vf` the cutting feed (mm/min),
/// `kc` the specific cutting force (N/mm²). The divisor converts millimetres a minute to
/// millimetres a second over the joule — `1 mm³/min × 1 N/mm² = 1/60 000 W` — and is the one
/// constant in the arithmetic. `0` for a cut with a non-positive dimension, which draws nothing.
#[must_use]
pub fn cut_power(ap: f64, ae: f64, feed: f64, kc: f64) -> f64 {
    if ![ap, ae, feed, kc].iter().all(|v| v.is_finite() && *v > 0.0) {
        return 0.0;
    }
    ap * ae * feed * kc / 60_000.0
}

/// The radial width of cut an operation engages, mm — the `ae` of the power model.
///
/// The kinds that **slot** run their cutter along a line with nothing cleared beside it, so the
/// whole diameter is in the work however narrow the stepover on the row: `contour` (which releases
/// a part), `trace`, `engrave`, `vcarve` and `deburr`. Everything that clears — `face`, `pocket`,
/// `adaptive`, `rest`, `rough3d`, `waterline`, `parallel`, `pencil` — engages its stepover, and a
/// row that states none (`0`) is read as a full-diameter slot rather than as a cut that draws no
/// power.
///
/// **A `drill` or a `bore` is not this model's cut** — the mill's side-milling formula has no term
/// for a drill's thrust and no honest `ae` for a hole — so [`power_of`] declines them and the check
/// says in `limits` that the spindle's watts were not judged there.
#[must_use]
pub fn engagement_of(kind: &str, diameter: f64, stepover: f64) -> f64 {
    let k = kind.trim().to_ascii_lowercase();
    let diameter = diameter.max(0.0);
    if ["contour", "trace", "engrave", "vcarve", "deburr"].iter().any(|s| k == *s) {
        return diameter;
    }
    if stepover.is_finite() && stepover > 0.0 { stepover.min(diameter) } else { diameter }
}

/// Whether an operation of this kind is one the power model describes at all.
#[must_use]
pub fn power_judges(kind: &str) -> bool {
    let k = kind.trim().to_ascii_lowercase();
    !(k == "drill" || k == "bore")
}

/// One cut, priced against the spindle that makes it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PowerCut {
    /// The material's constant, with its provenance.
    pub constant: PowerConstant,
    /// The depth of cut the model was given, mm.
    pub ap: f64,
    /// The radial width of cut the model read from the operation, mm.
    pub ae: f64,
    pub feed: f64,
    /// The watts the cut draws at the cutter.
    pub watts: f64,
    /// The spindle's nameplate, W, and the share of it the cutter may use.
    pub nameplate: f64,
    pub ceiling: f64,
    /// `watts` as a share of `ceiling`: 0.55 is a comfortable pass, 1.4 is over the motor.
    pub share: f64,
}

impl PowerCut {
    /// The deepest pass that keeps this cut inside the spindle's ceiling, mm.
    #[must_use]
    pub fn deepest_pass(&self) -> f64 {
        if self.ae <= 0.0 || self.feed <= 0.0 || self.constant.kc <= 0.0 {
            return 0.0;
        }
        self.ceiling * 60_000.0 / (self.ae * self.feed * self.constant.kc)
    }

    /// The fastest feed that keeps this cut inside the spindle's ceiling, mm/min.
    #[must_use]
    pub fn fastest_feed(&self) -> f64 {
        if self.ap <= 0.0 || self.ae <= 0.0 || self.constant.kc <= 0.0 {
            return 0.0;
        }
        self.ceiling * 60_000.0 / (self.ap * self.ae * self.constant.kc)
    }

    /// `true` when the cut asks the spindle for more than its continuous rating.
    #[must_use]
    pub fn fails(&self) -> bool {
        self.share >= 1.0
    }

    /// `true` when the cut is inside the rating but past the warning share of it.
    #[must_use]
    pub fn warns(&self) -> bool {
        self.share >= POWER_WARN_SHARE
    }
}

/// Price an operation's cut against the spindle: the material's specific cutting force, the
/// geometry the operation commands, and the machine's own `spindle.power_w`.
///
/// `None` when there is nothing to price and the check must stay silent rather than guess: a
/// material with no constant ([`power_for`]), a machine whose profile states no power, an
/// operation whose kind the model does not describe ([`power_judges`]), or a cut with no depth or
/// no feed. `nameplate_w` is the profile's own number — *input* watts, derated here by
/// [`POWER_SHAFT_SHARE`].
#[must_use]
pub fn power_of(
    material: &str,
    kind: &str,
    diameter: f64,
    stepdown: f64,
    stepover: f64,
    feed: f64,
    nameplate_w: Option<f64>,
) -> Option<PowerCut> {
    let nameplate = nameplate_w.filter(|p| p.is_finite() && *p > 0.0)?;
    if !power_judges(kind) || !diameter.is_finite() || diameter <= 0.0 {
        return None;
    }
    let constant = power_for(material)?;
    let ae = engagement_of(kind, diameter, stepover);
    let watts = cut_power(stepdown, ae, feed, constant.kc);
    if watts <= 0.0 {
        return None;
    }
    let ceiling = nameplate * POWER_SHAFT_SHARE;
    Some(PowerCut { constant, ap: stepdown, ae, feed, watts, nameplate, ceiling, share: watts / ceiling })
}

/// How far, mm, a tab's top may be cut and still be holding the part.
pub const TAB_TOL_MM: f64 = 0.02;

/// How much over the material preset's own numbers an operation may cut before it is reported, as
/// a share of the preset's number. A preset is a recommendation rounded to two decimals, not a
/// promise of a tenth of a percent.
const LOAD_SHARE: f64 = 0.005;

/// How far **under** the material's own chip an operation may cut before it is reported, as a share
/// of the chip the material asks for: a cut a fifth thin is a cut to look at.
///
/// The prudence is asymmetric on purpose. Over the prescription the damage is a broken edge, which
/// the operator sees on the first part. Under it the damage is heat: the edge slides instead of
/// shearing, and a thermoplastic's swarf goes pasty and strings out of the kerf while the wall
/// warms. A few percent under is a rounded number and nothing else, so the warning starts where the
/// arithmetic is unambiguous.
const CHIP_UNDER_SHARE: f64 = 0.2;

/// The chip load, as a share of what the material's own presets cut at, beneath which a
/// thermoplastic **rubs** rather than shears: a third.
///
/// For rigid PVC that is 0.034 mm/tooth on a Ø3.175 mm cutter, and 0.061 on a Ø6 mm one — "under
/// about 0.03" is how it reads to a machinist on the 1/8 in tool this program used. This is the
/// number the finding names as the hazard; the finding itself fires earlier
/// ([`CHIP_UNDER_SHARE`]), because a cut two thirds of the way to rubbing is already heating the
/// wall and is the moment to change the number rather than after the part strings.
pub const CHIP_RUB_SHARE: f64 = 0.3;

/// A plunge is held to this share of the chip the material's side cut takes: the library's own
/// plunge rule is "a third of the feed", because at the centre of a plunging cutter the surface
/// speed is zero and only the flank's outer edge is really cutting.
pub const PLUNGE_SHARE: f64 = 1.0 / 3.0;

/// A cut whose chip is thinner than the material's own prescriptions call for, for a material that
/// is damaged by cutting too light rather than too heavy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThinChip {
    /// What one tooth actually takes, mm.
    pub per_tooth: f64,
    /// What the material's own presets cut at for this cutter, mm per tooth.
    pub expected: f64,
    /// Under this the material rubs, heats and strings instead of shearing, mm per tooth.
    pub hazard: f64,
    /// The material's own chip per millimetre of cutter diameter, mm/mm.
    pub ratio: f64,
}

/// Whether this material is one that loses its cut on the **low** side: a thermoplastic smears,
/// heats and strings when the chip is too thin, where a metal merely polishes.
///
/// True for the resin bands ([`PVC_BAND`], [`CPVC_BAND`], [`ABS_BAND`], [`PLASTIC_BAND`]) and false
/// for aluminium and for every material with no band at all. Aluminium is not an oversight: it
/// work-hardens under a rubbing edge, but the remedy a machinist reaches for there is a lighter
/// radial engagement at the same chip, not a heavier feed — and the build's own aluminium numbers
/// are the numbers every program posted before a material had a preset cut at, so they are left
/// exactly as they are.
#[must_use]
pub fn rubs_when_thin(material: &str) -> bool {
    band_for(material).is_some_and(|b| b.name != ALUMINUM_BAND.name)
}

/// The chip load the material's own presets cut at for a cutter of this diameter, mm per tooth.
///
/// [`crate::tool_library::chip_ratio`] supplies the ratio (`0.032` mm of chip per mm of diameter for
/// PVC), and the cutter's own diameter scales it — a chip load is a share of the cutter, which is
/// why a Ø1 mm and a Ø6 mm cutter cannot share one number.
#[must_use]
pub fn material_chipload(material: &str, diameter: f64) -> Option<(f64, f64)> {
    if !diameter.is_finite() || diameter <= 0.0 {
        return None;
    }
    let ratio = crate::tool_library::chip_ratio(material)?;
    Some((ratio * diameter, ratio))
}

/// The one judgement both `cam.verify` and the setup sheet make about a thin cut: `rate` (mm/min,
/// the feed or the plunge) at `rpm` on `flutes` teeth of a `diameter` mm cutter in `material`,
/// measured against `share` of the chip the material's own presets take.
///
/// `None` when there is nothing to judge: a material with no ratio in the library, a material that
/// cuts well when it is thin (a metal), no flute count, a non-positive speed, or a cut at or above
/// the share. One function for both readers of this fact, so the sheet cannot print a warning the
/// check does not raise, or excuse a number the check flags.
#[must_use]
pub fn thin_chip(material: &str, diameter: f64, rpm: f64, rate: f64, flutes: u32, share: f64) -> Option<ThinChip> {
    if !rubs_when_thin(material) || !rpm.is_finite() || rpm <= 0.0 || !rate.is_finite() || rate <= 0.0 {
        return None;
    }
    if flutes == 0 {
        return None;
    }
    let (own, ratio) = material_chipload(material, diameter)?;
    let expected = own * share;
    let per_tooth = rate / (rpm * f64::from(flutes));
    (per_tooth < expected * (1.0 - CHIP_UNDER_SHARE)).then_some(ThinChip {
        per_tooth,
        expected,
        hazard: own * CHIP_RUB_SHARE * share,
        ratio,
    })
}

/// Warn below 80% of the preset. The separate rubbing threshold is 30%.
#[must_use]
pub fn thin_feed(material: &str, diameter: f64, rpm: f64, feed: f64, flutes: u32) -> Option<ThinChip> {
    thin_chip(material, diameter, rpm, feed, flutes, 1.0)
}

/// A **plunge** thinner than a third of what the material's side cut takes: the cutter's centre has
/// no surface speed, so a straight plunge at a few hundredths of a millimetre per tooth polishes the
/// floor stone cold, and the plastic re-welds behind the tip.
#[must_use]
pub fn thin_plunge(material: &str, diameter: f64, rpm: f64, plunge: f64, flutes: u32) -> Option<ThinChip> {
    thin_chip(material, diameter, rpm, plunge, flutes, PLUNGE_SHARE)
}


/// The most cell tests the part's height map may make. A million cells over a part of a few
/// hundred triangles is a couple of million; a mesh of curved faces tessellated fine over a big
/// blank can be billions, and the raster coarsens rather than spends them.
const MAX_TARGET_TESTS: f64 = 4.0e7;

/// The most findings a reply lists when the caller names no limit.
pub const DEFAULT_LIMIT: usize = 24;
/// The most findings a reply may be asked to list.
pub const MAX_LIMIT: usize = 200;

/// **No cap at all.** The uncut check classifies every place whether or not the list carries it, so
/// a caller whose decisions are about individual places — `cam.verify.accept`, whose whole job is to
/// record a decision about the one the operator names — asks for this and judges the full list. A
/// place the gate cannot name is a decision it cannot record.
pub const NO_LIMIT: usize = usize::MAX;

/// One tool as the check needs it: what it cuts with, what it is held by, and what the material
/// preset says it may cut.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolDims {
    /// The ATC slot, for the words a finding uses.
    pub number: i64,
    /// The cutting radius, mm.
    pub radius: f64,
    /// The shank's radius, mm: the collet holds this, and above the flutes it is what collides.
    pub shank_radius: f64,
    /// Usable flute length, mm: from the tip to where the shank begins.
    ///
    /// A tool built from a job always carries one: the setup's or library entry's stated length,
    /// or the planner's own default when the setup states none, because the plan cut with that
    /// height and the check has to sweep the same stack. `None` only on a `ToolDims` built by hand
    /// for a check that was never told how long the flutes are — and then `limits` says the shank
    /// was not measured, never guessed at.
    pub flute_length: Option<f64>,
    /// The cutter's overall length, mm: the tip to the end of the shank, where the collet nut
    /// starts. `None` is a setup that never stated it, and then there is no holder to check.
    pub overall_length: Option<f64>,
    pub stickout_mm: Option<f64>,
    /// The radius the collet nut and holder are checked at, mm.
    ///
    /// The widest collet the spindle takes is the only statement anyone makes about it: a nut is
    /// wider than the bore it grips, and no source publishes the nut's outside diameter, so this
    /// is a **lower bound** on the holder. It is what a machine whose nose nobody has measured is
    /// checked against; [`ToolDims::holder`] replaces it with the machine's own profile when there
    /// is one, and this stays the number `limits` quotes for the fallback.
    pub holder_radius: f64,
    /// The machine's measured nose and holder, when the job's profile carries one, mm above the
    /// tool's exit.
    ///
    /// This is what lets the check sweep the Ø16.6 mm collet collar and the 41.6 × 41.8 mm
    /// cartridge boss instead of one Ø8 mm peg of the widest collet — the geometry a 4th-axis
    /// part actually meets. `None` on a machine no profile describes.
    pub holder: Option<Holder>,
    /// Flutes, for the chip load a move implies. `None` is a setup that never stated one — the
    /// job's single-cutter form defaults it to 1, which is the engine's placeholder and not a fact
    /// about the cutter, so the chip load is not judged rather than judged wrongly (said in
    /// `limits`). A cutter chosen from the library carries the pack's own count.
    pub flutes: Option<u32>,
    /// The material preset's axial depth per pass, mm, when the tool came from the library.
    pub preset_stepdown: Option<f64>,
    /// The material preset's radial engagement, mm, when the tool came from the library.
    pub preset_stepover: Option<f64>,
    /// The heaviest chip, mm per tooth, any of this tool's own library presets ever takes:
    /// `feed / (rpm × flutes)` of each preset, the largest of them.
    ///
    /// This is the **tool's** ceiling, not a material's. It exists because the two questions are
    /// different: the material's band asks "is this chip right for this plastic", and answers with
    /// a recommendation that is deliberately wide enough to cover every cutter the shop holds; the
    /// tool's own number asks "will this cutter survive it", and is the largest chip its maker
    /// published numbers for. A 20 000 rpm cutter run at 3 000 rpm takes eight times the chip the
    /// same feed implies at its own speed, and no permissive band should excuse that.
    /// `None` for a tool that is not from the library, or one whose presets give no feed (a drill).
    pub max_chipload: Option<f64>,
    /// The shape of the cutting end. A ball nose and a V-bit are not cylinders: the model of the
    /// tool has to know, or the check either invents a shank at the tip or misses the one above it.
    pub tip: Tip,
    /// Full included tip angle, degrees, for a pointed tip.
    pub tip_angle: Option<f64>,
    /// The flat left at a pointed tip, mm.
    pub tip_diameter: Option<f64>,
}

impl ToolDims {
    /// Non-library one-flute tools share the legacy "unknown" representation.
    /// One tooth gives the largest possible chip even if the count was omitted.
    /// A chip below the floor at that bound rubs for any positive flute count.
    /// Keep the historical opt-out for the other chip-load checks.
    fn thermal_flutes(&self) -> u32 {
        self.flutes.unwrap_or(1)
    }

    /// This tool as the assembly the check sweeps: the tip's own profile, the flutes, the shank,
    /// the collet and holder, each beginning at the height the job's numbers put it.
    ///
    /// Both clearances are zero: a shank or a nut inside the work is a crash whether or not it has
    /// broken anything yet, and a clearance the job did not ask for would be a number this build
    /// invented. [`ToolAssembly::with_clearances`] is the seam a job's own clearances go through.
    pub fn assembly(&self) -> ToolAssembly {
        ToolAssembly::of_held(
            Geometry {
                number: self.number,
                cutter: self.radius,
                shank: self.shank_radius,
                holder: self.holder_radius,
                flute: self.flute_length,
                overall: self.stickout_mm.or(self.overall_length),
                tip: self.tip,
                tip_angle: self.tip_angle,
                tip_diameter: self.tip_diameter,
            },
            self.holder.as_ref(),
        )
    }
}

/// Viewer chords subtend at most a quarter turn. Measure the sagitta
/// before any rotary frame transform, including when chord count is capped.
pub(super) fn arc_padding(from: [f64; 3], to: [f64; 3], centre: [f64; 2]) -> f64 {
    let radial = |x: f64, y: f64| (x - centre[0]).hypot(y - centre[1]);
    let r = radial(from[0], from[1]).max(radial(to[0], to[1]));
    let mid = radial((from[0] + to[0]) * 0.5, (from[1] + to[1]) * 0.5);
    (r - mid).max(0.0) + 0.005
}

/// One move of the program, as the check walks it: the simulator's own chords and the cutter that
/// makes them, plus the operation it belongs to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VerifyMove {
    /// Arc sagitta and coordinate rounding allowance. Zero for linear moves.
    pub arc_pad: f64,
    /// Segment rate in mm/min, absent for rapids and legacy synthetic programs.
    pub feed: Option<f64>,
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub rapid: bool,
    /// The radius of the cutter that makes this move, mm.
    pub radius: f64,
    /// The index into [`Program::tools`] of that cutter.
    pub slot: usize,
    /// The index into [`Program::ops`] of the operation.
    pub op: usize,
    /// Its index in the whole program, 0 first: what a finding names.
    pub index: usize,
    /// The **line of the posted program** this move is written on, 1-based, or `0` when the check
    /// was run on a program that is not the file ([`crate::cmd::cam_verify::program_of`] called
    /// without a line map). A check that names a move by its index is a check the operator has to
    /// translate; naming the line is naming the thing they will open.
    pub line: u32,
}

/// One operation of the program: what it cuts with, and the numbers it was given.
#[derive(Clone, Debug, PartialEq)]
pub struct OpMeta {
    pub id: String,
    /// What it is (`pocket`, `contour`, `face`, `drill`, …), as `cam.toolpath.add` names the kind.
    ///
    /// The power model needs it because the kind decides the **radial width of cut**: a contour
    /// slots its cutter's whole diameter through the wall it releases whatever stepover the row
    /// carries, while a pocket engages the stepover it was planned at. Empty for an operation a
    /// description does not name, which [`engagement_of`] reads as a clearing pass.
    pub kind: String,
    /// The tool, as an index into [`Program::tools`].
    pub tool: usize,
    pub stepdown: f64,
    pub stepover: f64,
    /// The cutting feed the operation runs at, mm/min.
    pub feed: f64,
    /// The plunge feed the operation runs at, mm/min: the rate its Z-only moves descend at, which
    /// the machine clamps separately from X and Y.
    pub plunge: f64,
    /// The spindle speed it runs at, rpm.
    pub rpm: f64,
    /// Material this operation was planned to **leave standing on the wall**, mm: a roughing pass's
    /// allowance, and `0` for the pass that takes it off. A place the simulation finds uncut whose
    /// nearest pass is a rough leaving stock is the sequence's second half missing, not a region
    /// nobody covered — and the finding says which of the two it is.
    pub stock_to_leave: f64,
    /// The face's loop ordinals this operation cuts, counting from 1: empty for the whole face and
    /// for a drill that takes every hole of its size. What makes two operations "the same wall" when
    /// the check asks whether a roughing pass's allowance was ever taken off.
    pub regions: Vec<u64>,
    /// The height of the holding tabs it leaves, mm above its floor, when it leaves any.
    pub tab_height: Option<f64>,
    /// Exact physical holding-tab bridges left by this contour (`contour::tab_keepouts_for`).
    /// When non-empty, `plant_tabs` restricts tab protection strictly to these bridge footprints
    /// instead of matching unrelated carried-stock ramp cells inside the contour's bounding box.
    pub tab_bridges: Vec<cam_core::ops::deburr::TabKeepout>,
}

/// One tapped hole in the work table's plate, in the stock frame, mm: where a clamp, a bolt or a
/// dowel goes.
#[derive(Clone, Debug, PartialEq)]
pub struct Hole {
    /// The hole's label on the plate (`B4`), which is what the operator looks for.
    pub id: String,
    pub x: f64,
    pub y: f64,
    /// Bore diameter, mm: what stands in the hole is at least this wide.
    pub d: f64,
}

/// The bench under the work: the table, the plate it is, the holes a clamp bolts into, and the
/// blank's material.
///
/// Everything here is a fact the machine profile or the setup states — the table's height is the
/// blank's own underside, the plate is the profile's `bed`, the holes are its tapped holes in the
/// stock frame. `Default` is a bench nobody described: the table and the holes are then not
/// checked at all, which the reply says in `limits` rather than assuming a machine.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Bench {
    /// The table's surface in the stock frame, mm. `None` is a bench this build was not told
    /// about, and then nothing below it is claimed.
    pub table_z: Option<f64>,
    /// The plate's extent in the stock frame, mm, `[x0, y0, x1, y1]`: the surface that is really
    /// there. `None` is a machine whose plate nobody measured.
    pub plate: Option<[f64; 4]>,
    /// The plate's tapped holes, in the stock frame.
    pub holes: Vec<Hole>,
    /// How far above the table the head can travel, mm: the firmware's Z travel, which ends at
    /// the table. `None` is a profile that does not say.
    pub travel_z: Option<f64>,
    /// The blank's material, as the job names it (`aluminum_6061`, `Plastic`). Empty is a job that
    /// names none, and then no chip-load band is applied.
    pub material: String,
    /// The machine the program runs on, by id (`carvera_c1`): the profile a feed-ceiling finding
    /// cites, so an operator can read the limit in the same file the plan was made for. Empty is a
    /// bench that never named one, and then a finding names the field but no profile.
    pub machine: String,
    /// The machine's cutting feed clamp for X and Y, mm/min (`feeds.max_feed_xy`). Makera's own
    /// post clamps `highFeedrate` to 3 000, so a feed past it is not the feed the job was planned
    /// at: the controller clips it and the chipload changes under the cut. `None` is a bench that
    /// never described a machine, and then no feed is held to one.
    pub max_feed_xy: Option<f64>,
    /// The machine's Z feed clamp, mm/min (`feeds.max_feed_z`). `None` on a profile that publishes
    /// none — the C1 does not — and a plunge is then held to [`Bench::max_feed_xy`], which is the
    /// same fallback `machine.rs` checks a job against.
    pub max_feed_z: Option<f64>,
    /// The spindle's own top speed, rpm (`spindle.max_rpm`). Above it the firmware clamps the speed
    /// silently, for the same reason the feed clamp matters: the cut is not the one planned.
    pub max_rpm: Option<f64>,
    /// The low clamp also changes chip load.
    pub min_rpm: Option<f64>,
    /// The spindle's rating, W (`spindle.power_w`) — its **motor input**, as the machine profile's
    /// own field doc says, and a continuous rating, because no torque curve is published for this
    /// spindle at all (`machine.unknowns.spindle.torque_curve`).
    ///
    /// [`POWER_SHAFT_SHARE`] of it is what the check credits to the cut; this field is the
    /// nameplate and nothing else, so the finding can print both numbers and the ratio it used.
    /// `None` is a bench that never described a machine, and then no cut is priced against a
    /// spindle.
    pub power_w: Option<f64>,
    /// The volumes the program must not enter: a clamp, a fixture, the chuck — the no-go zones the
    /// job declared ([`crate::cmd::cam_keepout`]). Empty is a bench with nothing on it but the
    /// blank, which is every job that never declared one.
    pub keepouts: Vec<crate::cmd::cam_keepout::KeepOut>,
    /// The **fixtures** the setup declares — the vise jaws, the parallels, the clamp straps — as
    /// real solids the whole tool stack is swept against. Empty is a bench whose only solid in the
    /// envelope is the blank, and then no `fixture` finding can exist: a job that declares none
    /// checks exactly what it checked before.
    pub fixtures: Vec<crate::cmd::cam_keepout::KeepOut>,
}

/// A program to check: its moves, in run order, and the tools and operations they name.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Program {
    pub moves: Vec<VerifyMove>,
    pub ops: Vec<OpMeta>,
    pub tools: Vec<ToolDims>,
    /// The spindle words the program writes, in program order — `M3`/`M4`, the `S` word, and the
    /// dwell after it — each at the move it takes effect before.
    ///
    /// `Some` is a program that says what its spindle does, and then every move that removes
    /// material is held to it. `None` is a **description that does not model the spindle at all** —
    /// a program built to test the geometry, or one an importer could not recover the words of —
    /// and then no spindle claim is made and the reply says so in `limits`. An empty `Some(&[])` is
    /// the very different statement that the program writes no spindle word at all, which is a cut
    /// with a stopped cutter and a failure.
    pub spindle: Option<Vec<SpindleAt>>,
}

/// A level `cam.plan` itself declined, as it told the job: how far below the top of the blank the
/// level sits, and the plan's own words for why no cutter in the rack can clear it.
///
/// The uncut check reads this so that material still standing exactly where the planner refused to
/// send a cutter is reported as **the plan's decision** — advice the operator is told about and can
/// accept — and quotes the plan's own sentence for it. It is not the *authority* on whether material
/// is uncuttable: the passage's own measurement against the narrowest mounted cutter decides that,
/// and this list supplies the wording when a place's depth lines up with a skip's.
///
/// **A skip written for a level the plan only partly cleared does not vouch for its passage.** Since
/// a level that keeps material standing inside one of its own passages is recorded too (one entry
/// per level, at the level's floor), the list can hold a row for exactly the level whose passage a
/// place stands on — and the two depths need not agree: the E13g lid's passage floor stands 0.44 mm
/// above the level's, well outside this join's 0.30 mm, so the entry simply does not match and the
/// check reads the passage's width as it always does. Neither outcome is special-cased: the join is
/// a coincidence of depth, not a claim that the plan accounted for the material.
/// **A place is the rack's limit when the plan named it *and* the width agrees.** A place whose
/// ground depth matches a `level` skip within [`DECLINED_TOL_MM`] and whose passage no mounted mill
/// fits is the trade the job was planned around — the skip is what makes it a named trade rather
/// than a fresh discovery, and the width is what makes it true. Neither alone is enough: a skip is
/// written at a level's floor and a place can stand above it, and a narrow place beside a wall is
/// exactly what a slope looks like to a height map.
#[derive(Clone, Debug, PartialEq)]
pub struct DeclinedLevel {
    pub depth_mm: f64,
    pub why: String,
    /// The kind of refusal the skip is — `level` for a level `cam.plan` enumerated and could not
    /// clear (or cleared while a passage no cutter enters stayed standing), `face` for a face the
    /// reader could not interpret, `feature` for everything else. Only `level` speaks about a
    /// passage: a `feature` skip (a hole with no bit, an outline) says nothing about the ground a
    /// place stands on and must not excuse material. For a place **no row of the program crosses
    /// at all** any kind speaks, and the skip is the authority rather than an excuse — the cover
    /// lid's six tapered mouths are refused as `feature` skips (`loop 712 (34 mm²)`) and quoted by
    /// name in the finding's operation field (see [`UncutPlace::op_label`]).
    pub kind: String,
    /// **What the plan called the thing it refused** — the skip's own `feature` label, e.g.
    /// `loop 1734 (34 mm²)` or `the Ø6.600 hole at (51.96, -30.00)`. A place no row of the program
    /// covers is the plan's own refusal rather than a neighbouring row's fault, and this is the
    /// name that refusal gave itself: the finding's operation field reads it verbatim, so the
    /// operator can find the entry in `setup.skipped` (and on the setup sheet) without a search.
    pub label: String,
    /// **Where a loop refusal's own feature lies in plan view**, mm in the stock frame, when the
    /// planner recorded it (t_c271aceb).
    ///
    /// A skip's depth alone cannot tell two identical refusals apart: the cover lid's six
    /// countersink mouths are six skips at one depth whose `feature` sentences are the same words,
    /// so a place at any mouth used to quote whichever row came first. This is the loop's centre
    /// and half-extents; the join prefers the skip whose footprint holds the place.
    pub footprint: Option<solidcraft_doc::cam::CamSkipFootprint>,
    /// **True when this row is not a skip's own words but a refusal to pick one.** Several skips
    /// shared the place's depth and none of their footprints held it, so naming the first would be
    /// the bug this card fixes: the row's `label` says "one of the `setup.skipped` refusals at this
    /// depth" and the finding quotes that instead of a loop number.
    pub ambiguous: bool,
    /// **The widest material this refusal leaves standing admits**, mm — the plan's own measurement
    /// of the ground behind `why`, when it wrote one down (`CamSkip::width_mm`).
    ///
    /// The check's own test of fit is [`disc_runs_the_place`], and it is made on the height-field
    /// grid, where a cell is the coarsest ruler in play: a place one cell across credits the
    /// narrowest mill half a cell of clearance and so admits a mill into ground the design keeps
    /// narrower than it (t_67ec2a83). Where the plan measured the same ground — morphology on the
    /// region, not on a grid — this is the finer number, and a place it declares narrower than the
    /// narrowest mill mounted is the plan's decision, not a row's omission.
    pub width_mm: Option<f64>,
}

/// The refusal a place's depth joins: a skip, or the honest refusal to choose between several.
///
/// `cam.verify` and a plan's `skipped` list meet at a depth. When one skip is written at that depth
/// the depth is the identity and there is nothing to choose. Several can be written there — a part
/// that repeats one countersink writes six — and then the depth alone is not an answer: the pick is
/// the skip whose plan-view footprint holds the place, and when none does the finding must say it
/// does not know rather than name the first row that happened to match (t_c271aceb).
enum DeclinedPick<'a> {
    Row(&'a DeclinedLevel),
    Ambiguous(DeclinedLevel),
}

impl DeclinedPick<'_> {
    fn row(&self) -> &DeclinedLevel {
        match self {
            DeclinedPick::Row(d) => d,
            DeclinedPick::Ambiguous(d) => d,
        }
    }
}

/// **Which refusal at this place's depth the finding quotes** (t_c271aceb).
///
/// The rows are every depth one skip stands for, so one refusal can contribute two rows at two
/// depths and a part that repeats a feature contributes several at one. The pick is:
///
/// * no row at this depth — the plan said nothing here;
/// * one row — that row, and the depth is the identity (the behaviour every skip predating
///   footprints relies on);
/// * several rows — the one whose footprint holds the place; if exactly one does, that one; if
///   several do (overlapping boxes), the nearest centre; if none has a footprint or none of the
///   footprints holds the place, [`DeclinedPick::Ambiguous`] and the finding names none of them.
///
/// The slack is half a place cell: a place is a box of the map's grid, not its centre point, so a
/// mouth's rim straddling the last cell still holds it.
fn declined_at<'a>(declined: &'a [DeclinedLevel], depth: f64, x: f64, y: f64, cell_mm: f64) -> Option<DeclinedPick<'a>> {
    let here: Vec<&'a DeclinedLevel> = declined.iter().filter(|d| !d.ambiguous && (d.depth_mm - depth).abs() <= DECLINED_TOL_MM).collect();
    let _slack = 0.5 * cell_mm;
    // **The nearest refusal wins before the footprints are asked** (t_67ec2a83). The join is a
    // tolerance, and its window is wide enough to hold a level's floor *and* a feature that stops a
    // fifth of a millimetre above it — on the cover lid, a place at 1.80 mm sat inside the window of
    // five countersink mouths refused at 1.60 mm. Deciding between those and a level skip a whole
    // 0.20 mm away is not a question about footprints: the level's own floor is the place's depth to
    // the micron, and the mouths are 0.20 mm away from it. So the closest rows are the candidates,
    // and the footprint rule below chooses only between rows at one depth (which is the case it was
    // built for: a pattern of identical features).
    let tightest = here
        .iter()
        .map(|d| (d.depth_mm - depth).abs())
        .fold(f64::INFINITY, f64::min);
    let near: Vec<&'a DeclinedLevel> = if tightest.is_finite() {
        here.iter()
            .copied()
            .filter(|d| ((d.depth_mm - depth).abs() - tightest).abs() <= 1e-6)
            .collect()
    } else {
        Vec::new()
    };
    let here = if near.is_empty() { here } else { near };
    match here.len() {
        0 => None,
        1 => Some(DeclinedPick::Row(here[0])),
        n => {
            let slack = 0.5 * cell_mm;
            let held: Vec<&&'a DeclinedLevel> = here.iter().filter(|d| d.footprint.is_some_and(|f| f.holds(x, y, slack))).collect();
            let pick = held
                .iter()
                .min_by(|a, b| {
                    let dist = |d: &&&DeclinedLevel| d.footprint.map_or(f64::INFINITY, |f| (x - f.centre[0]).hypot(y - f.centre[1]));
                    dist(a).total_cmp(&dist(b))
                })
                .copied();
            match pick {
                Some(d) => Some(DeclinedPick::Row(*d)),
                // **A floor can hold more than one level and still name one kind of refusal.** The
                // cover lid writes a dozen level skips between 5.10 and 6.49 mm, each saying the
                // same thing about a passage no mounted mill enters; telling them apart buys the
                // operator nothing, and saying "cannot say which" would hide that the material is
                // exactly what a level refusal describes (t_44c24d0d).
                None if here.iter().all(|d| d.kind == "level") => Some(DeclinedPick::Row(here[0])),
                None => Some(DeclinedPick::Ambiguous(DeclinedLevel {
                    depth_mm: depth,
                    why: format!(
                        "the plan refused {n} regions at this depth and none of them records a footprint that holds this place, so the check cannot say which of them this material is"
                    ),
                    kind: String::new(),
                    label: "one of the `setup.skipped` refusals at this depth".to_string(),
                    footprint: None,
                    ambiguous: true,
                    width_mm: None,
                })),
            }
        }
    }
}

/// How a finding words the refusal it quotes: a skip's own label in backticks, or the ambiguous
/// row's sentence as it is written (it already names `setup.skipped`).
fn quoted_label(d: &DeclinedLevel) -> String {
    if d.ambiguous { d.label.clone() } else { format!("`{}`", d.label) }
}

/// One spindle word of a program, at the move it takes effect before.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpindleAt {
    /// The move index the word sits in front of: everything from this move on runs at the state the
    /// word sets. A word at `moves.len()` is the one written after the last move.
    pub at_move: usize,
    pub word: SpindleWord,
}

/// The part as a height map: at each cell, the highest part material over it and the lowest
/// underside under it, in the stock frame.
///
/// `NEG_INFINITY` in `top` is a cell with no part over it at all — stock, or air, that a job may
/// cut with no reference to the part. A cell the cutter reaches below a finite top is a gouge
/// while it is still above the bottom, and clearance once it is below it.
///
/// `bottom` is the cell's **lowest** down-facing surface, and `NEG_INFINITY` when the part has no
/// underside there: a cell with a top and no bottom is judged against the top alone, which is the
/// conservative reading (a shell with no underside has nothing that proves a cut clear of it).
#[derive(Clone, Debug, PartialEq)]
pub struct Target {
    nx: usize,
    ny: usize,
    width: f64,
    height: f64,
    cw: f64,
    ch: f64,
    top: Vec<f64>,
    // Original facets for sub-cell ball contact on the planner's own target.
    facets: std::sync::Arc<[[[f64; 3]; 3]]>,
    edges: Vec<u64>,
    bottom: Vec<f64>,
    /// The triangles that face up, which are the surface this map is made of.
    pub up_faces: usize,
    /// The triangles that face down, which are the undersides of it.
    pub down_faces: usize,
    /// One cell of the map, mm.
    pub cell_mm: f64,
    /// **The cell the program was planned against**, mm: the finest surface map any pass in the
    /// program read the part at ([`CamJob::finest_surface_cell`]), or `None` for a program with no
    /// surface pass (every 2.5D job, which is judged exactly as it was).
    ///
    /// A pass cannot place the surface more accurately than the map it was planned on, however
    /// finely a later check reads it. `granular_here` measures its one-cell excuse against that
    /// map ([`Target::plan_cell_mm`]), not against the checker's own resolution.
    ///
    /// It is the **finest** plan cell, so a program mixing a coarse and a fine surface pass gets
    /// the stricter of the two as its ceiling; that errs towards calling a cut a gouge, never
    /// towards excusing one.
    pub plan_cell_mm: Option<f64>,
    /// The cells the part's own body stands over, row-major like `top`: what its surfaces cover,
    /// plus every cell those surfaces enclose.
    ///
    /// This is the map's **footprint**, and it is what scopes the uncut-material check: material
    /// above the part's own surface is material the design says has to come off, but only over the
    /// part. Outside this mask is the blank's margin around the part — the offcut a job may leave
    /// standing on purpose — and nothing there is claimed as missed.
    present: Vec<bool>,
    /// **What each operation's own plan takes off**, by its index in the program: the surface a
    /// groove, a carve or a break leaves, cell by cell ([`Intent`]). Empty is a target nobody
    /// taught, and then every cut is judged against the part's own surface exactly as before.
    intent: Vec<Intent>,
    /// A CAD-backed bevel has a known wall even when its axis runs in air.
    cad_bevels: Vec<usize>,
}

impl Target {
    pub(crate) fn height_map(&self) -> cam_core::surface::HeightMap {
        let bounds = cam_core::geom::Bounds::new(P2::new(-self.width / 2., -self.height / 2.), P2::new(self.width / 2., self.height / 2.));
        cam_core::surface::HeightMap::from_rows(bounds, self.nx, self.ny, self.top.clone())
    }

    pub(crate) fn finishing_map(&self, radius: f64) -> cam_core::surface::HeightMap {
        self.height_map().with_facets(&self.facets, radius)
    }

    /// Rasterise `tris` — the part's triangles in the stock frame, `[[x, y, z]; 3]` each — onto a
    /// grid over a stock `size` millimetres, centred like the CAM frame.
    ///
    /// The cell is `cell_mm`, coarsened (and said so, in the `Some` reason) when the part's
    /// triangulation would cost more than [`MAX_TARGET_TESTS`] cell tests at that size. `Err` is a
    /// part this build cannot judge at all: no surface that faces up, or a triangulation so heavy
    /// that even eight times the cell would be over the budget.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn build(tris: &[[[f64; 3]; 3]], size: [f64; 3], cell_mm: f64) -> Result<(Target, Option<String>), String> {
        let (w, h) = (size[0].max(1e-3), size[1].max(1e-3));
        let wanted = if cell_mm.is_finite() && cell_mm > 0.0 { cell_mm } else { 0.15 };
        // The up-facing triangles are the ones a vertical ray from above enters the part through;
        // the down-facing ones are where it leaves. A wall (normal sideways) is neither: a wall is
        // not a surface a cutter comes down onto, and it is not the underside of anything.
        let mut up: Vec<[[f64; 3]; 3]> = Vec::with_capacity(tris.len() / 2);
        let mut down: Vec<[[f64; 3]; 3]> = Vec::with_capacity(tris.len() / 2);
        for t in tris {
            let n = normal(t);
            // Degenerate in XY (a vertical triangle) has no footprint to rasterise.
            let area2 = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]);
            if area2.abs() <= 1e-12 {
                continue;
            }
            if n[2] > 1e-9 {
                up.push(*t);
            } else if n[2] < -1e-9 {
                down.push(*t);
            }
        }
        if up.is_empty() {
            return Err("the part has no surface that faces up, so there is nothing to compare a cut with".to_string());
        }
        // Pick the cell: the finest of the requested and its doublings that fits the budget.
        let mut cell = wanted;
        let mut note = None;
        for _ in 0..3 {
            if estimate(&up, cell) + estimate(&down, cell) <= MAX_TARGET_TESTS {
                break;
            }
            cell *= 2.0;
            note = Some(format!(
                "the part's {} up-facing and {} down-facing triangles are too many to rasterise at {wanted:.2} mm: the part's own map was built at {cell:.2} mm",
                up.len(),
                down.len()
            ));
        }
        let tests = estimate(&up, cell) + estimate(&down, cell);
        if tests > MAX_TARGET_TESTS {
            return Err(format!(
                "the part's {} up-facing and {} down-facing triangles need {tests:.0} cell tests even at {cell:.2} mm, more than this check will spend: cut the part with a coarser cell, or simplify it",
                up.len(),
                down.len()
            ));
        }
        let nx = ((w / cell).round() as usize).max(2);
        let ny = ((h / cell).round() as usize).max(2);
        let (cw, ch) = (w / nx as f64, h / ny as f64);
        // `top` keeps the highest surface and `bottom` the lowest: the two ends of the material a
        // cutter has to stay out of. A cell with no underside keeps `NEG_INFINITY`, which makes any
        // cut below its top a gouge — the conservative reading of a shell that has no underside.
        let mut top = vec![f64::NEG_INFINITY; nx * ny];
        let mut bottom = vec![f64::INFINITY; nx * ny];
        raster(&up, w, h, nx, ny, cw, ch, &mut top, |a, z, _, _| z > a);
        raster(&down, w, h, nx, ny, cw, ch, &mut bottom, |a, z, _, _| z < a);
        // No underside at a cell reads as "no bottom known", the same `NEG_INFINITY` as no top.
        for b in &mut bottom {
            if *b == f64::INFINITY {
                *b = f64::NEG_INFINITY;
            }
        }
        // The footprint: every cell a surface of the part's own covers, and every cell those
        // surfaces enclose (a hole through the part has no surface over it at all, and the stock
        // there still has to come out). The blank's margin around the part is outside it.
        let mut present = vec![false; nx * ny];
        mark(&up, w, h, nx, ny, cw, ch, &mut present);
        mark(&down, w, h, nx, ny, cw, ch, &mut present);
        enclose(&mut present, nx, ny);
        let cell = cw.max(ch);
        let mut edges = vec![0_u64; top.len().div_ceil(64)];
        for at in 0..top.len() {
            if Self::edge_cell(&top, nx, ny, at) {
                edges[at / 64] |= 1 << (at % 64);
            }
        }
        Ok((Target { facets: tris.into(), nx, ny, width: w, height: h, cw, ch, top, edges, bottom, up_faces: up.len(), down_faces: down.len(), cell_mm: cell, plan_cell_mm: None, present, intent: Vec::new(), cad_bevels: Vec::new() }, note))
    }

    /// State the cell the program being judged was **planned** against, mm: see
    /// [`Target::plan_cell_mm`].
    ///
    /// Clamped at the checker's own cell: a plan coarser than the check widens nothing below what
    /// the check can resolve, and a plan finer than the check cannot tighten the excuse past the
    /// accuracy of the map the checker is actually reading.
    pub fn planned_at(mut self, plan_cell_mm: f64) -> Self {
        if plan_cell_mm.is_finite() && plan_cell_mm > 0.0 {
            self.plan_cell_mm = Some(plan_cell_mm.max(self.cell_mm));
        }
        self
    }

    /// The part's surface at `(x, y)` in the stock frame, mm, or `NEG_INFINITY` where it has none.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn at(&self, x: f64, y: f64) -> f64 {
        self.top[self.cell_of(x, y)]
    }

    /// The part's underside at `(x, y)` in the stock frame, mm, or `NEG_INFINITY` where the part
    /// has none: a cut below this is clear of the part, not in it.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn floor_at(&self, x: f64, y: f64) -> f64 {
        self.bottom[self.cell_of(x, y)]
    }

    /// Whether the part leaves a floor at `(x, y)`: material over the cell *and* the same surface
    /// on all four sides, so the cell is a floor rather than the part's silhouette.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn floors_here(&self, x: f64, y: f64) -> bool {
        let at = self.cell_of(x, y);
        let (i, j) = (at % self.nx, at / self.nx);
        if i == 0 || j == 0 || i + 1 >= self.nx || j + 1 >= self.ny {
            return false;
        }
        let z = self.top[at];
        if !z.is_finite() {
            return false;
        }
        [at - 1, at + 1, at - self.nx, at + self.nx].iter().all(|k| (self.top[*k] - z).abs() <= 0.01)
    }

    /// **Whether the design's surface at `(x, y)` is a one-cell-wide depression**: a finite level
    /// with an axis neighbour standing higher (by more than [`MISSED_TOL_MM`]) and no axis
    /// neighbour standing lower.
    ///
    /// A slot or a groove narrower than the check's cell reads as exactly this — a low cell with
    /// higher walls either side — and material standing in it is not evidence about the program:
    /// the map cannot place a feature thinner than one of its cells, so no cutter could be said to
    /// have been asked to reach it. A slope is not this (its neighbours go both ways), nor is a
    /// hole (which has no level here at all), and a ridge is the opposite, so material left on
    /// curved ground and over a hole is still claimed. See `uncut_places_declining`.
    pub fn pit_here(&self, x: f64, y: f64) -> bool {
        let at = self.cell_of(x, y);
        let z = self.top[at];
        if !z.is_finite() {
            return false;
        }
        let (i, j) = (at % self.nx, at / self.nx);
        if i == 0 || j == 0 || i + 1 >= self.nx || j + 1 >= self.ny {
            return false;
        }
        let (mut higher, mut lower) = (false, false);
        for n in [at - 1, at + 1, at - self.nx, at + self.nx] {
            let t = self.top[n];
            if !t.is_finite() {
                continue;
            }
            higher |= t > z + MISSED_TOL_MM;
            lower |= t < z - MISSED_TOL_MM;
        }
        higher && !lower
    }

    /// Whether the part's surface at `(x, y)` is the part's own silhouette: no material over a cell
    /// next to it, so the part's wall stands there as a vertical face the map cannot place to
    /// better than a cell.
    ///
    /// The whole 3×3 neighbourhood counts, not the four neighbours of the point's own cell: a
    /// contour is planned to pass *outside* the wall by the cutter's radius, but a point a
    /// hundredth of a millimetre outside the outline still lands in the cell inside it, and that
    /// cell has material on every side. Judged by its own cell alone, a correct through-contour
    /// that hugs the wall reads as a gouge the whole depth of the part — the false positive that
    /// teaches an operator to click past this check. Eroding the silhouette by one cell is the
    /// map's own resolution, and `limits` says the map is only that precise.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn edge_here(&self, x: f64, y: f64) -> bool {
        let at = self.cell_of(x, y);
        self.edges[at / 64] & (1 << (at % 64)) != 0
    }

    fn edge_cell(top: &[f64], nx: usize, ny: usize, at: usize) -> bool {
        let (i, j) = (at % nx, at / nx);
        if !top[at].is_finite() {
            return true;
        }
        if i == 0 || j == 0 || i + 1 >= nx || j + 1 >= ny {
            return true;
        }
        let n = nx;
        [at - n - 1, at - n, at - n + 1, at - 1, at + 1, at + n - 1, at + n, at + n + 1]
            .iter()
            .any(|k| !top[*k].is_finite())
    }

    /// Whether a cut `into` mm deep at `(x, y)` is within what this map can resolve: not deeper
    /// than one cell of the surface.
    ///
    /// A height field says where the surface is to within a cell: between one sample and the next
    /// the surface may climb a cell's worth of height, and no reading of the map — a chord, a
    /// plane fit — can say *where inside that cell* the material stands. That is the same limit
    /// `edge_here` applies to a vertical wall, and the limit a surface pass planned on this map
    /// inherits: a planner that rode `tip_z` on a 0.09 mm map cannot place the foot of an R8 dome
    /// better than 0.09 mm, and a flank grazing that foot by less is inside the resolution the plan
    /// was made at, not a gouge of the part.
    /// One cell is what the map is: its samples are a cell apart, and the surface between them —
    /// a sphere's skirt meet a plate, two facets of a tessellation, the lip a coarse triangle
    /// leaves — may stand anywhere inside the reading. A cut that stays inside that cell is
    /// indistinguishable from the surface itself at this resolution, which is why it is counted
    /// (`Report::granular_cells`) and said in `limits` rather than reported as a gouge of the part.
    ///
    /// This is the same rule `edge_here` applies to a wall, and it is bounded twice: by depth, so
    /// a metre-deep plunge is never forgiven however coarse the check, and by **whether the cell's
    /// reading is the surface at all**. `raster` stores each triangle's plane at the cell's own
    /// centre, so on a planar face the map is exact wherever it is read — a cell of a perfectly
    /// flat plate has nothing hidden in it, and a cut into flat ground is a gouge however shallow.
    /// Only where the surface *bends inside a cell* — a sphere's skirt meeting a plate, the lip a
    /// coarse triangle leaves — can material stand between two samples above what either says, and
    /// only there is a cut shallower than a cell the map's reading rather than the program's.
    /// `places_exactly` is that test, one second difference wide.
    /// **The cell the program was planned against** bounds this, not the checker's own
    /// resolution: a pass cannot place the surface more finely than the map it was planned on,
    /// however finely it is later measured (see [`Target::plan_cell_mm`]). A post gate reads at
    /// the finest map in the job to catch a real plunge; that finer reading must not turn a cut
    /// inside the *plan's* cell into a gouge.
    ///
    /// **And it is the flank that inherits it, not a flat face.** `flank` says the cutter whose
    /// move is being judged rose beside its own point (a ball or a cone; `FieldTip::Ball`,
    /// `FieldTip::Cone`), so the cell this cut reaches is not under the tip: its height is the
    /// flank's own, `z + rise(d)`, with `d` a distance the plan measured on this map. The plan's
    /// placement of that flank is only as accurate as the map it read — at the map's cell — and
    /// whether the cell's four samples happen to be coplanar decides nothing about that: on a
    /// 0.09 mm map of a 0.09 mm-tessellated dome every cell is a flat facet, and a 0.04 mm flank
    /// graze measured against it is still the map's error, not the program's. So on ground that is
    /// not dead level the flanked cutter is excused a cut inside the plan's cell whether the cell
    /// reads exactly or not.
    ///
    /// Dead level ground stays strict for everyone: there the surface is exactly where the map
    /// says, a ball's own `tip_z` is the ground itself, and a cut into it is a gouge however
    /// shallow. A flat cutter never gets the flank excuse: its cutting face is at the point, which
    /// the map does place, and every existing pin on 2.5D and flat-cutter checks is unchanged.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn granular_here(&self, x: f64, y: f64, into: f64, flank: bool) -> bool {
        match self.plan_cell_mm {
            Some(plan) if flank => into <= plan && (!self.places_exactly(x, y) || !self.level_here(x, y)),
            _ => into <= self.cell_mm && !self.places_exactly(x, y),
        }
    }

    /// Whether the ground around `(x, y)` is level to within `PLANE_TOL_MM`: every axis neighbour
    /// of the cell stands at its own height (the plate, a pocket floor, the top of a boss).
    ///
    /// The flank excuse is not for this ground: a level cell has no height hidden inside it, so a
    /// ball's flank is exactly where the ball's point says and a cut into the cell is the
    /// program's. The border counts as level for the same reason `places_exactly` counts it exact.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn level_here(&self, x: f64, y: f64) -> bool {
        let at = self.cell_of(x, y);
        let z = self.top[at];
        if !z.is_finite() {
            return true;
        }
        let (i, j) = (at % self.nx, at / self.nx);
        if i == 0 || j == 0 || i + 1 >= self.nx || j + 1 >= self.ny {
            return true;
        }
        [at - 1, at + 1, at - self.nx, at + self.nx]
            .iter()
            .all(|&n| !self.top[n].is_finite() || (self.top[n] - z).abs() <= PLANE_TOL_MM)
    }

    /// Whether the map's reading at `(x, y)` is the part's surface exactly, rather than the highest
    /// plane of a face that climbs through the cell.
    ///
    /// True when the four neighbours across this cell lie on one plane through it: the second
    /// difference along each axis is numerical noise (`PLANE_TOL_MM`), as it is for any triangle
    /// `raster` sampled exactly. A curved face — and the seam between two facets of a tessellated
    /// one — fails this and is what `granular_here` excuses. The border counts as exact: `edge_here`
    /// has already kept a gouge off the map's own edge, so all this can do there is refuse an
    /// excuse that would not have been asked for.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn places_exactly(&self, x: f64, y: f64) -> bool {
        let at = self.cell_of(x, y);
        let z = self.top[at];
        if !z.is_finite() {
            return false;
        }
        let (i, j) = (at % self.nx, at / self.nx);
        if i == 0 || j == 0 || i + 1 >= self.nx || j + 1 >= self.ny {
            return true;
        }
        [(at - 1, at + 1), (at - self.nx, at + self.nx)].iter().all(|&(a, c)| {
            // Half the second difference is the sag of the chord between two samples under the
            // face: how far the surface may stand out of the plane the map placed it on.
            !(self.top[a].is_finite() && self.top[c].is_finite()) || (self.top[a] + self.top[c] - 2.0 * z).abs() * 0.5 <= PLANE_TOL_MM
        })
    }

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn cell_of(&self, x: f64, y: f64) -> usize {
        let i = (((x + self.width / 2.0) / self.cw).floor() as isize).clamp(0, self.nx as isize - 1) as usize;
        let j = (((y + self.height / 2.0) / self.ch).floor() as isize).clamp(0, self.ny as isize - 1) as usize;
        j * self.nx + i
    }

    /// How many cells have part material over them.
    pub fn cells_with_part(&self) -> usize {
        self.top.iter().filter(|z| z.is_finite()).count()
    }

    /// **The part's own surface this map holds over a point of the stock frame**, `None` where no
    /// surface covers that cell (the blank's margin, or a place the part is open through).
    ///
    /// It exists so a caller can ask the *same* map `cam.verify` judges a program on, rather than
    /// re-deriving a height from triangles and disagreeing with the checker about a shelf: two
    /// readings of one design are two answers to one question, and only the map's answer is the one
    /// the operator's verdict is made of.
    pub fn surface_at(&self, x: f64, y: f64) -> Option<f64> {
        let z = self.top[self.cell_of(x, y)];
        z.is_finite().then_some(z)
    }

    /// Whether the part's own body stands over `(x, y)`: a surface of it covers the cell, or the
    /// part's surfaces enclose it. `false` is the blank's margin around the part, or outside it.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn present_at(&self, x: f64, y: f64) -> bool {
        self.present[self.cell_of(x, y)]
    }

    /// How many cells the part's own body stands over: the footprint the uncut-material check
    /// judges.
    pub fn footprint_cells(&self) -> usize {
        self.present.iter().filter(|p| **p).count()
    }

    /// **Declare what an operation's own plan takes off along a line**, so its own cut down to that
    /// surface is the drawing rather than a gouge of the part.
    ///
    /// `paths` are the cutter's centre lines in the stock frame — an engrave's loops inset by the
    /// flat at the bit's point (the planner's own inset), a deburr's rims — and `depth` is how far
    /// below the surface its plan drives the point. Every cell the cutter's flank reaches is given
    /// the surface that pass leaves, `-Profile::removed(u, depth)` for its distance `u` from the
    /// line, which is the cone's own wall rather than a flat floor.
    ///
    /// A cell no path reaches is left as it was, so the rest of the part is judged exactly as before.
    /// Declaring more than once for one operation keeps the *deeper* of the two surfaces: an
    /// operation that takes several passes may leave the part at the deepest of them.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn intend_along(&mut self, op: usize, paths: &[Vec<P2>], profile: Profile, depth: f64) {
        let reach = profile.reach(depth);
        if !(depth.is_finite() && depth > 0.0) || !(reach.is_finite() && reach > 0.0) {
            return;
        }
        let mut floor = vec![f64::INFINITY; self.nx * self.ny];
        let mut any = false;
        for path in paths {
            if path.len() < 2 {
                continue;
            }
            // A loop handed in as its own corners is still a loop: close it.
            let last = path.last().copied().unwrap_or(path[0]);
            let closed = path.len() > 2 && path[0].dist(last) > 1e-9;
            let edges = if closed { path.len() } else { path.len() - 1 };
            for k in 0..edges {
                let a = path[k];
                let b = path[(k + 1) % path.len()];
                let (min_x, max_x) = (a.x.min(b.x) - reach, a.x.max(b.x) + reach);
                let (min_y, max_y) = (a.y.min(b.y) - reach, a.y.max(b.y) + reach);
                let i0 = (((min_x + self.width / 2.0) / self.cw).floor().max(0.0) as usize).min(self.nx);
                let i1 = (((max_x + self.width / 2.0) / self.cw).ceil().max(0.0) as usize).min(self.nx);
                let j0 = (((min_y + self.height / 2.0) / self.ch).floor().max(0.0) as usize).min(self.ny);
                let j1 = (((max_y + self.height / 2.0) / self.ch).ceil().max(0.0) as usize).min(self.ny);
                for j in j0..j1 {
                    let cy = -self.height / 2.0 + (j as f64 + 0.5) * self.ch;
                    for i in i0..i1 {
                        let cx = -self.width / 2.0 + (i as f64 + 0.5) * self.cw;
                        let u = cam_core::geom::point_segment_distance(P2::new(cx, cy), a, b);
                        if u > reach {
                            continue;
                        }
                        let removed = profile.removed(u, depth);
                        if removed <= 0.0 {
                            continue;
                        }
                        let z = -removed;
                        let at = j * self.nx + i;
                        if z < floor[at] {
                            floor[at] = z;
                            any = true;
                        }
                    }
                }
            }
        }
        if any {
            self.merge_intent(op, floor);
        }
    }

    /// **Independent bevel declaration for a deburr pass**, computed strictly from the CAD/as-cut
    /// `rim`, `material_inside`, upper face `above`, `top_leg`, and `wall_leg` — NEVER by calling
    /// the deburr planner's `offset_rim_for`.
    ///
    /// On the material side of the rim, only cells within `u <= top_leg + 0.02` mm are excused to
    /// the bevel surface `above - wall_leg * (1 - u / top_leg)` (or ball sagitta for a ball nose).
    /// Beyond `top_leg + 0.02` mm into solid material, NO intent is declared, so an outward-offset
    /// hole deburr or inward-offset outer deburr is immediately caught as a `gouge`.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn intend_bevel(
        &mut self,
        op: usize,
        coverage: Option<&super::cam_edges::DeburrCoverage>,
        rim: &[P2],
        material_inside: bool,
        above: f64,
        top_leg: f64,
        wall_leg: f64,
        profile: Profile,
    ) {
        if coverage.is_some_and(|c| c.cad_parent.is_some()) && !self.cad_bevels.contains(&op) {
            self.cad_bevels.push(op);
        }
        // The measured identity may be a pocket on the inside of an outer C.
        let (rim, material_inside) = coverage.and_then(|c| c.cad_parent.as_ref())
            .map_or((rim, material_inside), |(parent, inside)| (parent.as_slice(), *inside));
        if rim.len() < 3 || !(top_leg.is_finite() && top_leg > 0.0) || !(wall_leg.is_finite() && wall_leg > 0.0) || !above.is_finite() {
            return;
        }
        let cell = self.cw.max(self.ch);
        let mat_reach = top_leg + 0.02;
        let air_reach = cell + 0.02;
        let reach = mat_reach.max(air_reach);
        let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in rim {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        let i0 = (((min_x - reach + self.width / 2.0) / self.cw).floor().max(0.0) as usize).min(self.nx);
        let i1 = (((max_x + reach + self.width / 2.0) / self.cw).ceil().max(0.0) as usize).min(self.nx);
        let j0 = (((min_y - reach + self.height / 2.0) / self.ch).floor().max(0.0) as usize).min(self.ny);
        let j1 = (((max_y + reach + self.height / 2.0) / self.ch).ceil().max(0.0) as usize).min(self.ny);
        let mut floor = vec![f64::INFINITY; self.nx * self.ny];
        let mut any = false;
        // The contact line ends at the certified endpoint, but the cone
        // touches a round cap around its axis, offset into the air. Intersect
        // that footprint with the independent closed-rim bevel below. No
        // move can enlarge the declaration, including an incorrect connector.
        let caps = coverage.map(|open| {
            let offset = (profile.reach(open.depth) - top_leg).max(0.0);
            let mut axes = Vec::new();
            for w in open.spans.iter().flat_map(|path| path.windows(2)) {
                let (a, b) = (w[0], w[1]);
                let len = a.dist(b);
                if len <= 1e-9 { continue; }
                // Open paths wind with material left and air right.
                let dx = (b.y - a.y) * offset / len;
                let dy = (a.x - b.x) * offset / len;
                axes.push((P2::new(a.x + dx, a.y + dy), P2::new(b.x + dx, b.y + dy)));
            }
            (axes, open.depth)
        });
        let n = rim.len();
        for j in j0..j1 {
            let cy = -self.height / 2.0 + (j as f64 + 0.5) * self.ch;
            for i in i0..i1 {
                let cx = -self.width / 2.0 + (i as f64 + 0.5) * self.cw;
                let q = P2::new(cx, cy);
                let mut u = f64::INFINITY;
                for k in 0..n {
                    u = u.min(cam_core::geom::point_segment_distance(q, rim[k], rim[(k + 1) % n]));
                }
                if u > reach {
                    continue;
                }
                let in_poly = point_in_closed_polygon(q, rim);
                let on_material_side = in_poly == material_inside;
                let z = if on_material_side {
                    if u > mat_reach {
                        continue;
                    }
                    let removed = match profile {
                        Profile::Cone { .. } => wall_leg * (1.0 - (u / top_leg).min(1.0)),
                        Profile::Ball { .. } => profile.removed(u, wall_leg),
                    };
                    if removed <= 0.0 {
                        continue;
                    }
                    above - removed
                } else {
                    // Air side: excuse only wall-straddling grid cells within one cell of the rim,
                    // following the cone's flank slope into open air so coarse grids do not false-flag
                    // a valid air-side flank offset while keeping the entire material side strict.
                    if u > air_reach {
                        continue;
                    }
                    let extra = match profile {
                        Profile::Cone { cot, .. } if cot.is_finite() && cot > 0.0 => u * cot,
                        _ => 0.0,
                    };
                    above - wall_leg - extra
                };
                let z = if let Some((axes, depth)) = &caps {
                    let radial = axes.iter().map(|&(a, b)| cam_core::geom::point_segment_distance(q, a, b)).fold(f64::INFINITY, f64::min);
                    let cut = profile.removed(radial, *depth);
                    if cut <= 0.0 { continue; }
                    z.max(above - cut)
                } else {
                    z
                };
                let at = j * self.nx + i;
                if z < floor[at] {
                    floor[at] = z;
                    any = true;
                }
            }
        }
        if any {
            self.merge_intent(op, floor);
        }
    }

    /// **Declare what an operation's own plan takes off over an area**: the cone of a V-carve
    /// widening into a letter's own loops.
    ///
    /// A V-carve's depth is the region's, not a number: at every point the cone stands as deep as
    /// the region is wide there — `(R − tip_radius) / tan(α/2)`, `R` the distance to the nearest loop
    /// — capped by the deepest pass the plan made (`depth`). That is the surface the operation
    /// leaves, and it is written cell by cell, so the deep middle of a letter is allowed to be deep
    /// and the flank beside its wall is not.
    ///
    /// Answers how many cells were declared and how many cells apart the samples were. A region and
    /// a drawing too big to measure at the map's own cell are sampled every `step` cells and the
    /// block filled from the sample, which is coarser than the map and said so by the caller; the
    /// alternative is an unbounded wait inside a check that has to answer.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    pub fn intend_region(&mut self, op: usize, region: &Region, profile: Profile, depth: f64) -> (usize, usize) {
        if !(depth.is_finite() && depth > 0.0) || region.is_empty() {
            return (0, 1);
        }
        let Some(bounds) = region.bounds() else { return (0, 1) };
        let segments: usize = region.loops().iter().map(Vec::len).sum();
        if segments == 0 {
            return (0, 1);
        }
        let bw = (bounds.max.x - bounds.min.x).max(self.cw);
        let bh = (bounds.max.y - bounds.min.y).max(self.ch);
        let cells = (bw / self.cw + 2.0) * (bh / self.ch + 2.0);
        let tests = cells * segments as f64;
        let step = if tests > MAX_INTEND_TESTS {
            #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
            let s = (tests / MAX_INTEND_TESTS).sqrt().ceil() as usize;
            s.max(1)
        } else {
            1
        };
        let mut floor = vec![f64::INFINITY; self.nx * self.ny];
        let (i0, i1) = (
            (((bounds.min.x + self.width / 2.0) / self.cw).floor().max(0.0) as usize).min(self.nx),
            (((bounds.max.x + self.width / 2.0) / self.cw).ceil().max(0.0) as usize).min(self.nx),
        );
        let (j0, j1) = (
            (((bounds.min.y + self.height / 2.0) / self.ch).floor().max(0.0) as usize).min(self.ny),
            (((bounds.max.y + self.height / 2.0) / self.ch).ceil().max(0.0) as usize).min(self.ny),
        );
        // **The clearance field first, then the cone over it.** A V-carve's floor at a point is not
        // its own clearance: the cone whose apex stands nearby reaches that point at full depth
        // across the flat at its point, so a cell within `tip_radius` of a deeper passage is cut as
        // deep as that passage. Measuring one clearance per cell and stopping there understates
        // the surface by up to `tip_radius · cot` — 0.37 mm on a 30° bit — and the gouge check then
        // reports the plan's own pass. So every cell takes the **widest** clearance within the
        // flat's reach, and the map's own half-cell is added for the distance the raster cannot
        // place: `clearance(p)` is sampled at cell centres, while the cone's apex sits anywhere.
        let amb = (self.cw * self.cw + self.ch * self.ch).sqrt() * 0.5;
        let cols = (i1.saturating_sub(i0) + step - 1) / step;
        let rows = (j1.saturating_sub(j0) + step - 1) / step;
        let mut clear = vec![f64::NEG_INFINITY; cols * rows];
        let mut j = j0;
        let mut jr = 0;
        while j < j1 {
            let cy = -self.height / 2.0 + (j as f64 + 0.5 * step as f64) * self.ch;
            let mut i = i0;
            let mut ir = 0;
            while i < i1 {
                let cx = -self.width / 2.0 + (i as f64 + 0.5 * step as f64) * self.cw;
                let p = P2::new(cx, cy);
                if region.contains(p) {
                    clear[jr * cols + ir] = region.clearance(p);
                }
                i += step;
                ir += 1;
            }
            j += step;
            jr += 1;
        }
        // How many sampled cells the flat's own radius spans, and what one sample step is worth in
        // millimetres: the filter is over samples, so its reach is rounded up, never down.
        let sample = step as f64 * self.cw.max(self.ch);
        #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let ring = ((profile.tip_radius() / sample.max(1e-9)).ceil() as usize).max(1);
        let mut any = false;
        for jr in 0..rows {
            for ir in 0..cols {
                let here = clear[jr * cols + ir];
                if !here.is_finite() {
                    continue;
                }
                let mut widest = here;
                for jj in jr.saturating_sub(ring)..(jr + ring + 1).min(rows) {
                    for ii in ir.saturating_sub(ring)..(ir + ring + 1).min(cols) {
                        let theirs = clear[jj * cols + ii];
                        if theirs.is_finite() && theirs > widest {
                            // Only a sample the flat really reaches counts, in millimetres rather
                            // than in lattice steps.
                            #[allow(clippy::cast_precision_loss)]
                            let (dx, dy) = ((ii as f64 - ir as f64) * sample, (jj as f64 - jr as f64) * sample);
                            if (dx * dx + dy * dy).sqrt() <= profile.tip_radius() + 0.5 * sample {
                                widest = theirs;
                            }
                        }
                    }
                }
                let removed = profile.removed_under_clearance(widest + amb, depth);
                if removed > 0.0 {
                    let z = -removed;
                    let (i, j) = (i0 + ir * step, j0 + jr * step);
                    for jj in j..(j + step).min(j1) {
                        for ii in i..(i + step).min(i1) {
                            let at = jj * self.nx + ii;
                            if z < floor[at] {
                                floor[at] = z;
                            }
                        }
                    }
                    any = true;
                }
            }
        }
        if any {
            self.merge_intent(op, floor);
            return (cols * rows, step);
        }
        (0, step)
    }

    /// Keep the deeper of two declarations for one operation: the surface an operation leaves is the
    /// deepest its own passes reach there.
    fn merge_intent(&mut self, op: usize, floor: Vec<f64>) {
        if let Some(had) = self.intent.iter_mut().find(|i| i.op == op) {
            for (mine, theirs) in had.floor.iter_mut().zip(floor) {
                // `+INFINITY` is a cell this declaration does not cover; a finite one is a surface,
                // and the deepest of two declarations is the one the operation really reaches.
                if theirs.is_finite() && (!mine.is_finite() || theirs < *mine) {
                    *mine = theirs;
                }
            }
            return;
        }
        // A cell nobody declared keeps the part's own surface, which the `NEG_INFINITY` sentinel
        // [`Target::intended_at`] reads as "no declaration here".
        let floor = floor.into_iter().map(|z| if z.is_finite() { z } else { f64::NEG_INFINITY }).collect();
        self.intent.push(Intent { op, floor });
    }

    /// What the operation at `op` is meant to leave at `(x, y)`: the `Z` its own cut may reach, or
    /// `NEG_INFINITY` where it declared nothing and the part's own surface is the surface.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    pub fn intended_at(&self, op: usize, x: f64, y: f64) -> f64 {
        if self.intent.is_empty() {
            return f64::NEG_INFINITY;
        }
        let at = self.cell_of(x, y);
        // The deepest *declared* surface wins, so the search starts at the top of the range and a
        // cell every entry leaves undeclared answers `NEG_INFINITY` — the part's own surface.
        let mut floor = f64::INFINITY;
        for i in self.intent.iter().filter(|i| i.op == op) {
            let z = i.floor[at];
            if z.is_finite() && z < floor {
                floor = z;
            }
        }
        if floor.is_finite() { floor } else { f64::NEG_INFINITY }
    }

    /// How many operations a target has been told about, for the caller's own words.
    pub fn declared_operations(&self) -> usize {
        self.intent.len()
    }

    /// The worst place one straight cutting move goes below the part, if it goes below it at all.
    ///
    /// This is the gouge rule of [`verify_on_with`] applied to **one move and nothing else**: the
    /// same cells judged only where the cutter's disc covers them clear of its rim, the same
    /// exclusion of a path that hugs a wall ([`Target::edge_here`], which the map can only place to
    /// a cell), the same [`GOUGE_TOL_MM`], and the same reading of a cut below the part's underside
    /// — clearance as a rule, a `through` cut where the part leaves a floor under it.
    ///
    /// It exists so a **planner** can hold a cut to the surface it is about to enter before the move
    /// is ever planned into a job: a contour takes one depth for the whole loop, and a loop that
    /// crosses a step in the part's surface cannot be cut to a depth that is right on both sides of
    /// it. The answer carries the surface the cut broke, because that is the depth the refusal has
    /// to name.
    pub fn cut_into(&self, from: [f64; 3], to: [f64; 3], radius: f64) -> Option<Under> {
        let half = 0.5 * self.cell_mm.max(1e-6);
        let r = radius.max(1e-6);
        // A cell is judged only where the disc covers it clear of its rim; see the module docs.
        let cover = (r - half).max(0.0);
        if cover <= 0.0 {
            return None;
        }
        let cover2 = cover * cover;
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let len2 = dx * dx + dy * dy;
        let vertical = len2 <= 1e-12;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let (i0, i1) = (
            (((from[0].min(to[0]) - cover + self.width / 2.0) / self.cw).floor().max(0.0) as usize).min(self.nx),
            (((from[0].max(to[0]) + cover + self.width / 2.0) / self.cw).ceil().max(0.0) as usize).min(self.nx),
        );
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let (j0, j1) = (
            (((from[1].min(to[1]) - cover + self.height / 2.0) / self.ch).floor().max(0.0) as usize).min(self.ny),
            (((from[1].max(to[1]) + cover + self.height / 2.0) / self.ch).ceil().max(0.0) as usize).min(self.ny),
        );
        let mut worst: Option<Under> = None;
        let mut keep = |under: Under| {
            if worst.is_none_or(|w: Under| under.into > w.into) {
                worst = Some(under);
            }
        };
        for j in j0..j1 {
            #[allow(clippy::cast_precision_loss)]
            let cy = -self.height / 2.0 + (j as f64 + 0.5) * self.ch;
            for i in i0..i1 {
                #[allow(clippy::cast_precision_loss)]
                let cx = -self.width / 2.0 + (i as f64 + 0.5) * self.cw;
                let t = if vertical { 0.0 } else { (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0) };
                let px = from[0] + dx * t;
                let py = from[1] + dy * t;
                if (cx - px) * (cx - px) + (cy - py) * (cy - py) > cover2 {
                    continue;
                }
                let z = if vertical { from[2].min(to[2]) } else { from[2] + dz * t };
                let top = self.at(cx, cy);
                if !top.is_finite() {
                    // No part over this cell: stock, or air, that any cut may pass through.
                    continue;
                }
                let bottom = self.floor_at(cx, cy);
                if z < bottom - GOUGE_TOL_MM {
                    // Below the part's own underside: clear of it, which is what a through cut does
                    // — unless the design leaves a floor here, and then cutting under it is the
                    // mistake and the floor is the surface that is allowed.
                    if self.floors_here(cx, cy) {
                        keep(Under { at: [px, py, z], surface: bottom, into: bottom - z, underside: bottom, through: true });
                    }
                    continue;
                }
                // The cutter's own axis has to be over the part for a cut to be into it: beside a
                // wall the map cannot tell a tool clearing the outside from one that shaved the
                // wall (see [`Target::edge_here`]).
                if self.at(px, py).is_finite() && !self.edge_here(px, py) {
                    let into = top - z;
                    if into > GOUGE_TOL_MM {
                        keep(Under { at: [px, py, z], surface: top, into, underside: bottom, through: false });
                    }
                }
            }
        }
        worst
    }
}

/// How much deeper than the surface its own plan leaves a declared operation may cut before the cut
/// is a gouge again, mm.
///
/// The planners stand a pass a hundredth of a millimetre inside an offset so that the offset exists
/// at all, and a cone's flank turns that into three or four hundredths of depth; a V-carve's depth
/// is derived from a region that has been eroded and simplified, which is worth a few microns more.
/// Five hundredths covers both, and it is still a fifth of the finest cell this check runs at: a
/// cut that reaches past it is a cut the declaration does not explain.
pub const INTEND_SLACK_MM: f64 = 0.05;

/// Over how many point-to-line tests one declared footprint may be measured.
///
/// A V-carve's depth is a function of the region's own width at each cell — the distance from that
/// cell to the nearest loop — so measuring it is a distance per cell per segment. This is the same
/// budget [`MAX_TARGET_TESTS`] puts on the part's own rasterisation, and a region that would cost
/// more is sampled coarser (and says so), rather than spent.
const MAX_INTEND_TESTS: f64 = 4.0e7;

/// The cutter shape whose flank bounds what a pass is meant to take off.
///
/// It is the two shapes a lettering or deburring pass is planned with, and only the outline matters
/// here: a cone reaches `u` millimetres from its axis at `(u − tip_radius) · tan(α/2)` millimetres
/// above its point, and a ball reaches it where its own sphere does. [`Profile::removed`] is the one
/// relation the declaration is made from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Profile {
    /// A cone with a flat `tip_r` across its point, its flank rising `cot = 1/tan(α/2)` per mm out
    /// until it reaches the cutter's own `radius`, past which the cutter is a cylinder.
    Cone { tip_r: f64, cot: f64, radius: f64 },
    /// A ball nose of radius `r`.
    Ball { r: f64 },
}

impl Profile {
    /// How far, mm, from its own axis the cutter takes *any* material when its point is `depth` mm
    /// below the surface: the outer edge of the groove a pass at that depth leaves.
    pub fn reach(self, depth: f64) -> f64 {
        match self {
            Profile::Cone { tip_r, cot, radius } => {
                if !(cot.is_finite() && cot > 1e-9) {
                    tip_r.min(radius)
                } else {
                    (tip_r + depth / cot).min(radius)
                }
            }
            Profile::Ball { r } => {
                let r = r.max(0.0);
                if depth >= r { r } else { (r * r - (r - depth) * (r - depth)).max(0.0).sqrt() }
            }
        }
    }

    /// How far below the surface, mm (positive), the cutter takes material `u` mm from its axis when
    /// its point is `depth` mm down. `0` past the groove's own edge, `depth` under the point.
    ///
    /// This is the curve that bounds an engrave's or a deburr's removed material: the cone's flank,
    /// not a flat floor, because the wall of a groove a cone cuts *is* its flank. Past the cutter's
    /// waist the flank has become a wall, so a groove deeper than the cone reaches is `depth` wide
    /// as well as deep — which is the flat bottom the planner says it will leave.
    pub fn removed(self, u: f64, depth: f64) -> f64 {
        if !(depth.is_finite() && depth > 0.0) || !u.is_finite() || u < 0.0 {
            return 0.0;
        }
        let height = match self {
            Profile::Cone { tip_r, cot, radius } => {
                if u >= self.reach(depth) {
                    return 0.0;
                }
                (u - tip_r).clamp(0.0, (radius - tip_r).max(0.0)) * cot.max(0.0)
            }
            Profile::Ball { r } => {
                let r = r.max(1e-9);
                if u >= r {
                    return 0.0;
                }
                r - (r * r - u * u).max(0.0).sqrt()
            }
        };
        (depth - height).max(0.0)
    }

    /// How deep, mm, a cone's point may stand at a point of a region whose own widest circle there is
    /// `clearance`: the `(R − tip_radius) / tan(α/2)` a V-carve derives every pass from, capped by
    /// the deepest pass the plan made.
    ///
    /// `0` for a ball: a ball nose does not fill a region to a depth that follows its width, which is
    /// why a V-carve refuses one.
    pub fn removed_under_clearance(self, clearance: f64, depth: f64) -> f64 {
        match self {
            Profile::Cone { tip_r, cot, .. } => ((clearance - tip_r).max(0.0) * cot.max(0.0)).min(depth),
            Profile::Ball { .. } => 0.0,
        }
    }

    /// The flat across the cutter's point, mm: `0` for a ball, which has no flat.
    pub fn tip_radius(self) -> f64 {
        match self {
            Profile::Cone { tip_r, .. } => tip_r,
            Profile::Ball { .. } => 0.0,
        }
    }
}

/// **What one operation's own plan takes off**, by cell of the part's map: the surface the cut it
/// was planned to make leaves behind.
///
/// `NEG_INFINITY` is a cell the operation does not touch, and there the part's own surface stands.
/// A finite value is the `Z` its own cut may reach at the deepest: a move of *this* operation at or
/// above it is the drawing, and a move below it is a gouge of the part like any other.
///
/// It is keyed by the operation's index in the program so that the declaration excuses the moves of
/// the operation that made it and no others: a pocket that runs through an engraving still meets the
/// part's own surface, and so does the roughing pass before it.
#[derive(Clone, Debug, PartialEq)]
pub struct Intent {
    /// The operation's index in the program (`Program::ops`, `VerifyMove::op`).
    pub op: usize,
    /// The surface it leaves, row-major like [`Target`]'s own maps.
    floor: Vec<f64>,
}

/// One place a straight cut goes below the part's own surface, mm.
///
/// [`Target::cut_into`] answers with the worst cell of one move, in the job's stock frame. `surface`
/// is the highest `Z` a cut may reach at `at` — the floor the part keeps there — so a refusal can
/// name the depth that is allowed instead of only the depth that is not.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Under {
    /// The point judged, on the cutter's axis, in the stock frame.
    pub at: [f64; 3],
    /// The part's own surface there: the highest `Z` a cut may reach, mm.
    pub surface: f64,
    /// How far below `surface` the cut goes, mm (always `> GOUGE_TOL_MM`).
    pub into: f64,
    /// The part's underside there, `NEG_INFINITY` where it has none.
    pub underside: f64,
    /// The cut is below the underside of a floor the part keeps, not merely into its surface.
    pub through: bool,
}

/// Mark every cell whose centre a triangle's XY projection contains: the part's **footprint**, with
/// no height attached. The same walk as [`raster`] without the plane evaluation, because a cell
/// only has to know whether the part is over it, not where its surface is.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::too_many_arguments)]
fn mark(tris: &[[[f64; 3]; 3]], w: f64, h: f64, nx: usize, ny: usize, cw: f64, ch: f64, out: &mut [bool]) {
    for t in tris {
        let (min_x, max_x) = (t[0][0].min(t[1][0]).min(t[2][0]), t[0][0].max(t[1][0]).max(t[2][0]));
        let (min_y, max_y) = (t[0][1].min(t[1][1]).min(t[2][1]), t[0][1].max(t[1][1]).max(t[2][1]));
        let i0 = (((min_x + w / 2.0) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let i1 = (((max_x + w / 2.0) / cw).ceil() as isize).clamp(0, nx as isize) as usize;
        let j0 = (((min_y + h / 2.0) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let j1 = (((max_y + h / 2.0) / ch).ceil() as isize).clamp(0, ny as isize) as usize;
        for j in j0..j1 {
            let cy = -h / 2.0 + (j as f64 + 0.5) * ch;
            for i in i0..i1 {
                let cx = -w / 2.0 + (i as f64 + 0.5) * cw;
                if inside(t, cx, cy) {
                    out[j * nx + i] = true;
                }
            }
        }
    }
}

/// Fill the cells a part's own surfaces **enclose**: every cell not covered and not reachable from
/// the grid's border is inside the part's outline, and is a hole through the part rather than the
/// blank's margin around it.
///
/// A hole through a plate has no up-facing and no down-facing surface over it — its wall is
/// vertical, and a vertical triangle has no footprint to cover a cell with — so without this the
/// one place the design says must be open would be the one place the uncut check could not see.
fn enclose(present: &mut [bool], nx: usize, ny: usize) {
    if nx < 3 || ny < 3 || present.len() < nx * ny {
        return;
    }
    let mut outside = vec![false; nx * ny];
    let mut stack: Vec<usize> = Vec::with_capacity(nx * 2 + ny * 2);
    let push = |at: usize, outside: &mut [bool], stack: &mut Vec<usize>| {
        if !present[at] && !outside[at] {
            outside[at] = true;
            stack.push(at);
        }
    };
    for i in 0..nx {
        push(i, &mut outside, &mut stack);
        push((ny - 1) * nx + i, &mut outside, &mut stack);
    }
    for j in 0..ny {
        push(j * nx, &mut outside, &mut stack);
        push(j * nx + nx - 1, &mut outside, &mut stack);
    }
    while let Some(at) = stack.pop() {
        let (i, j) = (at % nx, at / nx);
        if i > 0 {
            push(at - 1, &mut outside, &mut stack);
        }
        if i + 1 < nx {
            push(at + 1, &mut outside, &mut stack);
        }
        if j > 0 {
            push(at - nx, &mut outside, &mut stack);
        }
        if j + 1 < ny {
            push(at + nx, &mut outside, &mut stack);
        }
    }
    for at in 0..nx * ny {
        if !outside[at] {
            present[at] = true;
        }
    }
}

/// Same occlusion and cell centres as the target. A face's centroid can be
/// inside an island or a hole, so keep the winning triangle's CAD face instead.
pub(crate) fn visible_faces(tris: &[[[f64;3];3]], ids: &[usize], field: &Field) -> (Vec<usize>, Vec<f64>) {
    let mut faces = vec![usize::MAX; field.nx * field.ny];
    let mut top = vec![f64::NEG_INFINITY; faces.len()];
    let [cw, ch] = field.cell_size();
    raster(tris, field.width, field.height, field.nx, field.ny, cw, ch, &mut top, |old, z, index, at| {
        if z <= old { return false; }
        faces[at] = ids[index];
        true
    });
    (faces, top)
}

/// Rasterise `tris` onto the grid, keeping a cell's `z` when `keep` says so: `>` for the highest
/// surface, `<` for the lowest underside.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::too_many_arguments)]
fn raster<F: FnMut(f64, f64, usize, usize) -> bool>(tris: &[[[f64; 3]; 3]], w: f64, h: f64, nx: usize, ny: usize, cw: f64, ch: f64, out: &mut [f64], mut keep: F) {
    for (index, t) in tris.iter().enumerate() {
        let n = normal(t);
        let (min_x, max_x) = (t[0][0].min(t[1][0]).min(t[2][0]), t[0][0].max(t[1][0]).max(t[2][0]));
        let (min_y, max_y) = (t[0][1].min(t[1][1]).min(t[2][1]), t[0][1].max(t[1][1]).max(t[2][1]));
        let i0 = (((min_x + w / 2.0) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let i1 = (((max_x + w / 2.0) / cw).ceil() as isize).clamp(0, nx as isize) as usize;
        let j0 = (((min_y + h / 2.0) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let j1 = (((max_y + h / 2.0) / ch).ceil() as isize).clamp(0, ny as isize) as usize;
        for j in j0..j1 {
            let cy = -h / 2.0 + (j as f64 + 0.5) * ch;
            for i in i0..i1 {
                let cx = -w / 2.0 + (i as f64 + 0.5) * cw;
                if !inside(t, cx, cy) {
                    continue;
                }
                // The triangle's plane at this cell's centre: exact, because the triangle is not
                // vertical and its normal's Z is not zero.
                let z = t[0][2] - (n[0] * (cx - t[0][0]) + n[1] * (cy - t[0][1])) / n[2];
                let at = j * nx + i;
                if keep(out[at], z, index, at) {
                    out[at] = z;
                }
            }
        }
    }
}

fn normal(t: &[[f64; 3]; 3]) -> [f64; 3] {
    let (a, b) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Whether `(px, py)` is inside the triangle projected onto XY, edges included (so two triangles
/// sharing an edge both claim the cells on it and the map has no seam).
fn inside(t: &[[f64; 3]; 3], px: f64, py: f64) -> bool {
    let d1 = (px - t[0][0]) * (t[1][1] - t[0][1]) - (t[1][0] - t[0][0]) * (py - t[0][1]);
    let d2 = (px - t[1][0]) * (t[2][1] - t[1][1]) - (t[2][0] - t[1][0]) * (py - t[1][1]);
    let d3 = (px - t[2][0]) * (t[0][1] - t[2][1]) - (t[0][0] - t[2][0]) * (py - t[2][1]);
    (d1 >= 0.0 && d2 >= 0.0 && d3 >= 0.0) || (d1 <= 0.0 && d2 <= 0.0 && d3 <= 0.0)
}

/// The cell tests a raster at `cell` would make: each triangle's XY box over the cell's area.
#[allow(clippy::cast_precision_loss)]
fn estimate(tris: &[[[f64; 3]; 3]], cell: f64) -> f64 {
    let cell = cell.max(1e-6);
    tris.iter()
        .map(|t| {
            let w = t[0][0].max(t[1][0]).max(t[2][0]) - t[0][0].min(t[1][0]).min(t[2][0]);
            let h = t[0][1].max(t[1][1]).max(t[2][1]) - t[0][1].min(t[1][1]).min(t[2][1]);
            (w / cell + 1.0) * (h / cell + 1.0)
        })
        .sum()
}

/// The job as the check walks it: the simulator's own chords, each with the cutter that makes it
/// and the operation it belongs to.
///
/// The moves are the ones `cam.path` and the simulator play — [`super::cam::push_moves`] at
/// [`super::cam::PATH_CHORD`] — so a finding's move index is the index in that same list and the
/// geometry judged is the geometry played back.
pub(crate) fn program_of(job: &super::cam::CamJob) -> Program {
    program_for(job, None, None, 0.0, None)
}

/// One setup's program, as the machine runs it at that index: the moves stay in the frame the
/// setup is planned in, and the part is turned to meet them (see `cam::run_verify`). Verifying a
/// rotary job as one A0 field would read a face cut at A90 as a cut straight down through the
/// part, because a height map cannot hold a wall.
pub(crate) fn program_of_setup(job: &super::cam::CamJob, setup: u8) -> Program {
    program_for(job, Some(setup), None, 0.0, None)
}

/// One setup's program with every move `lift` mm higher: the program an **air cut** writes.
///
/// An air cut is the same moves with one number added to every `Z`, and the check that stands in
/// front of a post has to judge the file that will exist rather than the one it was derived from.
/// Lifting the moves here — rather than passing a flag into the check — is what makes that true:
/// every finding the walk makes is a statement about these `Z` values, so a gouge, a collision,
/// a rapid into material, a cut below the table and a through cut all disappear exactly as they
/// do from the file, while the findings that are about the bench (a clamp the tool still runs
/// into, a feed the machine cannot run) survive because the lift does not move the bench.
pub(crate) fn program_of_setup_at_lift(job: &super::cam::CamJob, setup: u8, lift: f64) -> (Program, Vec<Option<bool>>) {
    let mut walls = Vec::new();
    let program = program_for(job, Some(setup), None, lift, Some(&mut walls));
    (program, walls)
}

/// The program of one setup, with every move attributed to the **line of the posted file** it is
/// written on, and judged at the height the file commands.
///
/// `lines` is keyed by the operation's id and the index of the segment within that operation, and
/// comes from rendering the document and reading the text back
/// ([`crate::cmd::cam_verify::Lines`], built by `cam::move_lines`). A move with no entry keeps
/// line 0, which every formatter reads as "the line is not known" rather than as line 0 of a file.
///
/// `lift` is the **air cut** the caller is about to write, mm: every move is `Z + lift`, which is
/// the program that file commands. `0.0` is the program that cuts.
pub(crate) fn program_of_setup_lines(job: &super::cam::CamJob, setup: Option<u8>, lines: Option<&Lines>, lift: f64) -> Program {
    program_for(job, setup.filter(|_| !job.is_rotary()), lines, lift, None)
}

/// The operation ids of the program [`program_of_setup_lines`] builds for `setup`, in that program's
/// own order — the list a finding's `op` indexes and the list a cone operation's declaration is
/// keyed by. The filter is the program builder's own (`only`, dropped on a rotary job), so the two
/// cannot disagree about which rows the program holds.
///
/// It exists because a call site that only needs the *order* (`judgement`, which declares each
/// engraving's groove on the target) must not rebuild a program to get it, and one that has the
/// program already should pass `program.ops` instead of this.
pub(crate) fn checked_op_ids(job: &super::cam::CamJob, setup: Option<u8>) -> Vec<String> {
    let only = setup.filter(|_| !job.is_rotary());
    job.operations
        .iter()
        .filter(|op| only.is_none_or(|s| job.setup_of(&op.id) == s))
        .map(|op| op.id.clone())
        .collect()
}

/// The line each planned segment of the job is written on, keyed by operation id and the segment's
/// index within that operation.
pub(crate) type Lines = HashMap<(String, u32), u32>;

/// The heaviest chip the tool's own library presets take, mm per tooth: the ceiling no material's
/// band can stand in for. `None` for a tool that is not from the library, and for one whose presets
/// publish no feed (a drill, whose chip load is the job's own).
pub(super) fn max_chipload_of(t: &super::cam::JobTool) -> Option<f64> {
    let id = t.library.as_deref()?;
    let library = crate::tool_library::library().ok()?;
    library.tool(id)?.max_chipload()
}

fn program_for(job: &super::cam::CamJob, only: Option<u8>, lines: Option<&Lines>, lift: f64, mut walls: Option<&mut Vec<Option<bool>>>) -> Program {
    // The holder is checked at the machine's own measured nose when its profile carries one, and
    // at the widest collet the spindle takes when it does not: a nut is wider than the bore it
    // grips and nothing publishes its outside diameter, so that fallback is a lower bound drawn
    // from the machine profile, not a number invented to make the check look complete.
    let holder_radius = (job.machine.spindle.max_shank_dia / 2.0).max(0.0);
    let holder = job.machine.spindle.holder.clone();
    let mut tools = Vec::with_capacity(job.tools.len());
    for t in &job.tools {
        let (preset_stepdown, preset_stepover) = preset_numbers(t);
        tools.push(ToolDims {
            number: t.number,
            radius: t.tool.diameter / 2.0,
            // The shank is the shank. A router bit's head is commonly wider than the shaft the
            // collet grips — that is what a neck is for — so widening it up to the cutter here
            // modelled the business end of a panel raiser as a head-diameter peg sitting on top
            // of its own flutes, and the sweep then reported the wall beside that peg as a shank
            // collision in every slot the head is meant to enter.
            shank_radius: t.shank / 2.0,
            // **The flute the plan was made with, stated or defaulted.** `JobTool::flute_length` is
            // what the setup (or the library entry it names) states; `None` there means it states
            // nothing, and the planner then cuts with `cam_core::Tool::new`'s documented 12 mm
            // default — which is the tool in `t.tool`. The check must model that same height, not a
            // cutter with no shank at all: passing `None` here dropped the whole neck from the
            // assembly, so a deep pass against a wall was reported clear by a stack that never
            // contained the part which would have hit it. `checks.rs` says in `limits` when a
            // tool's flute is the default rather than a number off its packet.
            flute_length: Some(t.tool.flute_length).filter(|l| l.is_finite() && *l > 0.0),
            overall_length: t.overall_length.filter(|l| l.is_finite() && *l > 0.0),
            stickout_mm: t.calibration.stickout_mm,
            holder_radius: holder_radius.max(t.shank / 2.0),
            holder: holder.clone(),
            flutes: if t.tool.flutes > 1 || t.library.is_some() { Some(t.tool.flutes) } else { None },
            preset_stepdown,
            preset_stepover,
            max_chipload: max_chipload_of(t),
            // The cutting end's own shape, from the job's copy of the library tool: a V-bit's cone
            // and a ball nose's hemisphere are the outline the assembly is built from.
            tip: Tip::parse(&t.shape),
            tip_angle: t.tip_angle.filter(|a| a.is_finite() && *a > 0.0 && *a < 180.0),
            tip_diameter: t.tip_diameter.filter(|d| d.is_finite() && *d > 0.0),
        });
    }
    let mut ops = Vec::with_capacity(job.operations.len());
    for op in &job.operations {
        if only.is_some_and(|s| job.setup_of(&op.id) != s) {
            continue;
        }
        let slot = job.placement.get(op.id.as_str()).map_or(job.tool_number, |p| p.tool);
        ops.push(OpMeta {
            id: op.id.clone(),
            kind: op.kind.as_str().to_string(),
            tool: tools.iter().position(|t| t.number == slot).unwrap_or(0),
            stepdown: op.settings.stepdown,
            stepover: op.settings.stepover,
            feed: op.settings.feed,
            plunge: op.settings.plunge,
            // The spindle speed this operation runs at: its own setting, else the slot's, else
            // the cutter's own — which is where every job that never named an rpm keeps it. A
            // chain that stopped at the slot's setting would read 0 for the single-cutter form
            // and quietly skip the chip-load check on the commonest job there is.
            rpm: op.settings
                .rpm
                .or_else(|| job.tool_for(Some(slot)).and_then(|t| t.settings.rpm))
                .or_else(|| job.tool_for(Some(slot)).map(|t| t.tool.rpm))
                .unwrap_or(0.0),
            stock_to_leave: job.placement.get(op.id.as_str()).map_or(0.0, |p| p.stock_to_leave),
            regions: job.placement.get(op.id.as_str()).map_or_else(Vec::new, |p| p.region.loops.clone()),
            tab_height: job.placement.get(op.id.as_str()).and_then(|p| p.tabs).map(|t| t.height),
            tab_bridges: job.placement.get(op.id.as_str()).map_or_else(Vec::new, |p| p.tab_keepouts.clone()),
        });
    }
    let mut views: Vec<crate::schema::cam::CamMoveView> = Vec::new();
    // Which segment of its operation each view came from. Parallel to `views`, and the key the
    // line map is read by: a move is written on the line of the block that carries its segment.
    let mut view_segs: Vec<u32> = Vec::new();
    let mut arc_pads = Vec::new();
    let mut cur = None;
    let mut cur_index: Option<f64> = None;
    // The previous operation's last cut, which the boundary lift rises from. Reset between setups:
    // a new setup is a new program, and the post does not lift across it.
    let mut last: Option<super::cam::LastCut> = None;
    for op in &job.operations {
        if only.is_some_and(|s| job.setup_of(&op.id) != s) {
            continue;
        }
        let slot = job.placement.get(op.id.as_str()).map_or(job.tool_number, |p| p.tool);
        let radius = job.radius_of_slot(slot);
        let a = job.a_of_op(&op.id);
        if cur_index.is_some_and(|i| (i - a).abs() > 1e-9) {
            // A new setup starts where its own program does, not where the last one ended.
            cur = None;
            last = None;
        }
        cur_index = Some(a);
        let mut mine: Vec<crate::schema::cam::CamMoveView> = Vec::new();
        // The segments of this operation, kept beside its moves until the boundary lift (if any)
        // has gone in front of both. `view_segs` is parallel to `views` and keys the line map.
        let mut mine_segs: Vec<u32> = Vec::new();
        super::cam::push_moves(op, slot, radius, &mut cur, super::cam::PATH_CHORD, &mut mine, &mut mine_segs);
        // Judge actual posted G1 feeds in the setup frame, before rotary transforms.
        for (v, &seg) in mine.iter_mut().zip(&mine_segs) {
            if let Some(cam_core::model::Segment::Feed { air_reentry: false, .. }) = op.segments.get(seg as usize)
                && let Some(from) = v.start
                && let Some(limit) = super::cam_readback::descent_limit(from, v.end, op.settings.plunge)
            {
                v.feed = v.feed.min(limit);
            }
        }
        // **The post lifts before it travels.** Every operation ends with a bare Z move to
        // `retract_z` (`post/src/program.rs:457`), so the first rapid of the next operation begins
        // at the retract plane, not where the last cut stopped. Joining the two ends directly puts
        // a diagonal through the part the program never contains: with a waterline ahead of a
        // parting cut this read `(0.275, -34.734, -8.025) -> (0, 0, 10)` — out of 8 mm of solid —
        // and refused a cut order that is safe on the machine.
        super::cam::lift_before(&mut mine, Some(&mut mine_segs), last.as_ref());
        if let (Some(seg), Some(end)) = (mine_segs.last().copied(), cur) {
            last = Some(super::cam::LastCut {
                end,
                op: op.id.clone(),
                slot,
                radius,
                seg,
                retract: super::cam::retract_of(op),
            });
        }
        arc_pads.extend(mine.iter().zip(&mine_segs).map(|(v, &seg)| {
            if v.kind == "arc"
                && let Some(cam_core::model::Segment::Arc { arc, .. }) = op.segments.get(seg as usize)
                && let Some(start) = v.start
            {
                arc_padding(start, v.end, arc.center)
            } else {
                0.0
            }
        }));
        // Merged for the A0 field, a setup's moves come back from its index; a per-setup program
        // keeps them where the setup was planned, because verify turns the part instead.
        if only.is_none() && a.abs() > 1e-9 {
            let axis_z = job.rotary_axis_z();
            for m in &mut mine {
                if let Some(p) = m.start {
                    m.start = Some(super::cam::rotate_about_x(p, 0.0, axis_z, -a));
                }
                m.end = super::cam::rotate_about_x(m.end, 0.0, axis_z, -a);
            }
        }
        if let Some(out) = walls.as_deref_mut() {
            contour_sides(op, &mine_segs, out);
        }
        view_segs.extend(mine_segs);
        views.extend(mine);
    }
    let mut moves = Vec::with_capacity(views.len());
    // The air cut's lift, applied to the two ends of every move: the file the check is judging
    // writes these same `X`/`Y`/feed at these `Z` values, so a finding about a `Z` is about the
    // file. Zero for the cutting program — one multiplication by nothing, no branch per move.
    let lifted = |p: [f64; 3]| [p[0], p[1], p[2] + lift];
    for (index, v) in views.iter().enumerate() {
        // The first move of a job has no start (the toolpath does not record where the tool was
        // before it), so it is judged from its own end, as the simulator plays it.
        let from = lifted(v.start.unwrap_or(v.end));
        moves.push(VerifyMove {
            arc_pad: arc_pads.get(index).copied().unwrap_or(0.0),
            from,
            to: lifted(v.end),
            rapid: v.kind == "rapid",
            feed: (v.kind != "rapid").then_some(v.feed),
            radius: v.radius,
            slot: tools.iter().position(|t| t.number == v.slot).unwrap_or(0),
            // The operation's index in the program being checked, which is the list findings name
            // and the list a setup-filtered program is built from — not the job's own operation
            // list, which a filtered program leaves entries out of.
            op: ops.iter().position(|o| o.id == v.op).unwrap_or(0),
            index,
            // The line the block carrying this move is written on, when the caller knows it: 0
            // for a program that is not the file (a hand-built one in a test, or a job whose post
            // refuses it).
            line: lines
                .and_then(|l| l.get(&(v.op.clone(), view_segs.get(index).copied().unwrap_or(0))))
                .copied()
                .unwrap_or(0),
        });
    }
    // The spindle, as the post writes it: one plan for the whole program, from the operations and
    // tools this job holds, placed at the move each word sits in front of. A job the planner could
    // not describe is `None` — the reply says the spindle was not judged rather than claiming one.
    let spindle = spindle_of(job, only, &ops, &moves);
    Program { moves, ops, tools, spindle }
}

/// The spindle program `job` posts, placed at the moves it takes effect before.
///
/// The words are `cam_post`'s own ([`cam_post::spindle::spindle_plan`]), computed from the same two
/// facts the post writes them from — each operation's tool and its own speed, each tool's speed — so
/// the check judges the spindle the file will have, not a second opinion about it. A word that names
/// operation `k` sits before the first move of `ops[k]`; the end-of-program word sits after the last
/// move.
///
/// `None` when there is no word to model at all: a job with no operations. An empty plan is never
/// returned for a job that cuts, because the post always writes at least the closing `M5`.
fn spindle_of(job: &super::cam::CamJob, only: Option<u8>, ops: &[OpMeta], moves: &[VerifyMove]) -> Option<Vec<SpindleAt>> {
    if ops.is_empty() {
        return None;
    }
    let plan = cam_post::spindle::planned_words(
        job
            .operations
            .iter()
            .filter(|o| only.is_none_or(|s| job.setup_of(&o.id) == s))
            .map(|o| {
                let invalidate = job.setup.operations.iter().find(|s| s.id == o.id).is_some_and(|s| {
                    s.blocks.iter().filter(|b| b.when == "end").flat_map(|b| &b.lines)
                        .any(|line| cam_post::spindle::invalidates_speed(line))
                });
                (o.tool.as_str(), o.settings.rpm, invalidate)
            }),
        job.tools.iter().map(|t| (t.tool.id.as_str(), t.tool.rpm)),
        cam_post::carvera::DWELL_S,
        job.rotation == cam_core::direction::SpindleRotation::Clockwise,
    );
    // Where each operation's first move is: a word belongs to the operation it names, and lands
    // in front of the move that operation starts at.
    let first_move: Vec<Option<usize>> = ops
        .iter()
        .enumerate()
        .map(|(k, _)| moves.iter().find(|m| m.op == k).map(|m| m.index))
        .collect();
    let mut words: Vec<SpindleAt> = plan
        .into_iter()
        .map(|word| {
            let at = word.op.and_then(|k| first_move.get(k).copied().flatten()).unwrap_or(moves.len());
            SpindleAt { at_move: at, word }
        })
        .collect();
    // Program order, so the check can walk both lists once. Stable, because two words at one move
    // (a change's `M5` and its `M3`) must keep the order the file writes them in.
    words.sort_by_key(|w| w.at_move);
    Some(words)
}

/// The numbers the tool's own material preset publishes, when it came from the library: what the
/// load check compares an operation's cut with. `(None, None)` for a tool set up by hand, which is
/// said in the reply's `limits` rather than guessed at.
fn preset_numbers(t: &super::cam::JobTool) -> (Option<f64>, Option<f64>) {
    let Some(material) = t.material.as_deref() else {
        return (None, None);
    };
    let Ok(library) = crate::tool_library::library() else { return (None, None) };
    let Some(id) = t.library.as_deref() else {
        // A cutter the operator typed in by hand names no library entry, but its numbers can still
        // be one of the library's: `cam.job.create` borrows the material's own preset for the
        // nearest cutter of this shape and size. So the comparison this limit speaks about did
        // happen — against that preset.
        return crate::tool_library::material_numbers(material, &t.shape, t.tool.diameter)
            .map_or((None, None), |(p, _)| (p.stepdown, p.stepover));
    };
    let Some(tool) = library.tool(id) else { return (None, None) };
    // The library falls back to a tool's first preset for a material it does not publish; a
    // comparison with another material's numbers would be worse than none.
    let Some(preset) = tool.presets.iter().find(|p| p.material.eq_ignore_ascii_case(material.trim())) else {
        return (None, None);
    };
    (preset.stepdown, preset.stepover)
}

/// One finding: the kind, where, how far, why in words, and what the operator does about it.
#[derive(Clone, Debug, PartialEq)]
pub struct Finding {
    /// `obstacle`, `fixture`, `gouge`, `missed_material`, `collision`, `rapid_into_material`,
    /// `below_table`, `through`, `exceeds_flute`, `spindle`, `spindle_speed`, `feed_ceiling`,
    /// `power`, `clamp`, `load`, `chipload`, `undercut` or `edge_left`.
    pub kind: &'static str,
    /// `failure` — the program must not be posted as it stands — or `warning`, a cut to look at.
    pub severity: &'static str,
    /// The operation, as an index into [`Program::ops`].
    pub op: usize,
    /// **The operation's name, when the finding must not be charged to the nearest row.** `None`
    /// for every finding about an operation — the index above names it. `Some(label)` for a
    /// `missed_material` place no row of the program crosses: the label is the plan's own refusal
    /// of that region (or the empty string when the plan never named it), and naming a
    /// neighbouring row that merely passes nearby would send the operator to extend a pass that
    /// was never meant to cover the place. The move and line below still point at the nearest
    /// cutting move, as the place's whereabouts in the file — not as the row to change.
    pub op_name: Option<String>,
    /// The move's index in the program, 0 first.
    pub mover: usize,
    pub at: [f64; 3],
    pub into: f64,
    /// The keep-out the move entered, by the operator's own name, for an `obstacle` finding.
    /// `None` for every other kind.
    pub obstacle: Option<String>,
    /// The fixture the move hit, by the operator's own name, for a `fixture` finding. `None` for
    /// every other kind.
    pub fixture: Option<String>,
    /// Which part of the tool met the volume — the flutes, the shank above them, or the collet and
    /// holder above that — for a `fixture` or `obstacle` finding. `None` for every other kind.
    ///
    /// The card's whole point in one field: a Ø3 mm cutter clears a jaw at Z −3.2 and the 8 mm
    /// collet nut above it does not, and a finding that does not say which is a finding that sends
    /// the operator to shorten the cut until it stops complaining — which is the same crash,
    /// deeper.
    pub part: Option<cam_keepout::Part>,
    /// The line of the posted program the move is written on, 0 when it is not known.
    pub line: u32,
    pub why: String,
    /// What to change, in one sentence, in the operator's words.
    pub fix: String,
}

impl Finding {
    fn rank(&self) -> u8 {
        match self.kind {
            // A fixture, a keep-out and a gouge are the three that break something at once — the
            // machine, the fixture and the part — and they share the top of the list, ordered by
            // how deep they went.
            "fixture" | "obstacle" | "gouge" => 0,
            // Cutting with the cutter not turning is the same class of final: the tool breaks on
            // the first move it makes in material.
            "spindle" => 1,
            "collision" => 2,
            "rapid_into_material" => 3,
            "below_table" => 4,
            "through" => 5,
            // A wafer left between the two sides is material the design says is void and no pass
            // can reach: the part is scrap as it stands, so it ranks with a cut through the part.
            "wafer" => 5,
            "exceeds_flute" => 6,
            // Failures, but the ones that shorten a cutter's life rather than ending the cut.
            "spindle_speed" => 7,
            "feed_ceiling" => 8,
            // A cut past the spindle's watts is the same class of stop as a feed past the machine's
            // clamp, and it sorts with it. As a **warning** it is advice — the cut runs and the
            // motor labours — so it belongs with the other warnings, not above them.
            "power" => if self.severity == "failure" { 8 } else { 10 },
            // Material the design says must come off and the program never took: the part is not
            // broken, it is unfinished, so it reads after every way of breaking it. The operator
            // fixes it by running another pass, not by scrapping the blank. A place that is
            // **advice** rather than unfinished work — the fillet a round tool's own radius leaves,
            // a passage nothing on the rack fits, a plug that needs a longer flute — is a warning,
            // and a warning reads with the warnings, below every failure of any kind.
            "missed_material" => if self.severity == "failure" { 9 } else { 10 },
            // A rough whose allowance nothing took off is the same class: the part is unfinished,
            // not broken, and the operator fixes it with one more pass.
            "unfinished_allowance" => 9,
            // An edge still square after a pass that was meant to break it is the same class once
            // more: the part is whole, it is just not finished.
            "edge_left" => 9,
            // Warnings sort after every failure: an operator reads what stops the post first.
            "load" => 10,
            // **Material the height field cannot hold.** An undercut is not something this program
            // does wrong — it is something no 2.5-D program can do at all — so it reads with the
            // warnings, after every way of breaking the part or the machine. Silence was the fault
            // the card this kind was added for named; the finding is the answer.
            "undercut" => 10,
            // A cut too light to shear is the same class of advice: the program runs and the part
            // is not broken, but the number wants changing before the next one.
            "chip_packing" | "thermoplastic_melt_risk" | "thermal_rubbing" | "chipload_under" | "plunge_under" => 10,
            _ => 11,
        }
    }
}

/// What the check walked and what it found.
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub flex: Vec<crate::schema::cam::CamFlexPeak>,
    /// Worst first: failures by kind then depth, then the warnings.
    pub findings: Vec<Finding>,
    /// Findings beyond the limit the caller asked for.
    pub more: usize,
    /// How many findings are warnings: everything found that is not a failure.
    pub warnings: usize,
    /// **How many findings are failures, over everything found — listed or not.** The post's gate
    /// reads this number rather than deriving one from `findings.len()`/`more`/`warnings`: those
    /// three describe the list and its overflow, and a check that splices a finding in afterwards
    /// (an undercut, a deburr's edge, a wafer between two sides) can shift the list without moving
    /// the tallies. Inferring the failures from them made a refusal tell the operator about 8
    /// failing findings when `cam.verify` listed 4 (`t_eab3fe5a`).
    pub failures: usize,
    /// What each tool's **assembly** cleared, one line per tool, in millimetres: the least gap its
    /// shank and its collet and holder kept from the material over the whole program, and where.
    /// A clean pass is told what it cleared — silence cannot be told from a check that never ran.
    pub clearance: Vec<String>,
    pub moves: usize,
    pub rapid_moves: usize,
    pub cells: usize,
    /// One cell of the field, mm, as the stock divides into at the size asked for.
    pub cell_mm: f64,
    pub gouge_moves: usize,
    pub gouge_cells: usize,
    /// Cells a cutter's **shaped flank** stood inside ground this map can place only to a cell, by
    /// no more than that cell: the resolution the plan was made at, counted apart from
    /// `gouge_cells` and never reported as a gouge (see `Target::granular_here`).
    pub granular_cells: usize,
    /// Moves that went below the part's own underside: clear of it, the way a through cut frees
    /// the part, and so not findings.
    pub clearance_moves: usize,
    pub clearance_cells: usize,
    /// Moves that reached below the work table, mm, the deepest first: the nonsense the table
    /// check catches, counted even when the limit means it is not listed.
    pub below_table_moves: usize,
    /// Moves that entered a keep-out volume: the clamps and fixtures the job declared, counted
    /// even when the limit means they are not all listed.
    pub obstacle_moves: usize,
    /// Moves that entered a **declared fixture**: a vise jaw, a parallel, a clamp strap. Counted
    /// separately from the keep-outs because the two are different edits — a keep-out is the
    /// planner's, a fixture is the operator's own bench — and counted even when the limit means
    /// they are not all listed.
    pub fixture_moves: usize,
    /// Cells the finished stock still stands above the part's own surface over: the material the
    /// design says must come off and the simulation says is still there, counted over the whole
    /// footprint even when the places they fall in are more than the reply lists.
    pub missed_cells: usize,
    /// How many separate places those cells fall in, over the whole part — one finding each, of
    /// which the reply lists at most its own `limit`. The count is every place found, not the
    /// places the list could carry.
    pub missed_places: usize,
    /// **What the swept-envelope allowance forgave**, in the operator's own words: material standing
    /// inside the ground a pass's own disc entered once the cell it is read at is taken at its own
    /// size, which is the floor of what a height map can accuse a path of (`uncut_scan`,
    /// `t_e18f9e45`). `None` when it forgave nothing. Carried into the posted program's header and
    /// the setup sheet so a file says what was left, rather than a check that quietly stopped
    /// seeing a rim.
    pub swept: Option<String>,
    pub ms: f64,
}

impl Report {
    /// **The only door a finding comes in by once the list has been sorted and cut.**
    ///
    /// Several checks are made after the field walk — the unfinished allowances, a deburr's edge,
    /// the wafer between two sides, the hidden undercuts — and each brings findings the sorted list
    /// never saw. A finding pushed straight into `findings` leaves the tallies describing a
    /// population it is not part of, and the post's gate reads those tallies to know whether a
    /// failure sits past the list: on the cover lid's side B that mismatch told the operator about
    /// 8 failing findings where `cam.verify` listed 4 (`t_eab3fe5a`).
    pub fn splice(&mut self, incoming: Vec<Finding>) {
        for f in &incoming {
            if f.severity == "failure" {
                self.failures = self.failures.saturating_add(1);
            } else {
                self.warnings = self.warnings.saturating_add(1);
            }
        }
        self.findings.splice(0..0, incoming);
    }

    /// Severity depends on both setups and the mounted tools. Keep the
    /// thickness order within each class and count every omitted place.
    pub(super) fn splice_wafers(&mut self, mut wafers: Vec<Finding>, limit: usize) {
        wafers.sort_by_key(|f| f.severity != "failure");
        for hidden in wafers.iter().skip(limit) {
            self.conceal(hidden.severity, 1);
        }
        wafers.truncate(limit);
        self.splice(wafers);
    }

    /// Findings that were found and are **not in the list at all** — a scan that lists the largest
    /// few of what it found: they ride in `more`, and their severity counts in the totals, because
    /// a warning counted only in `more` reads as a failure nobody listed.
    pub fn conceal(&mut self, severity: &str, n: usize) {
        if n == 0 {
            return;
        }
        self.more = self.more.saturating_add(n);
        if severity == "failure" {
            self.failures = self.failures.saturating_add(n);
        } else {
            self.warnings = self.warnings.saturating_add(n);
        }
    }

    /// **Everything found is the list plus what the list did not carry.** Asserted rather than
    /// assumed wherever a report leaves this module, because the gate's count is read off these
    /// numbers: a finding counted in one tally and not the other is a count nobody can trust.
    #[must_use]
    pub fn accounted(&self) -> bool {
        self.findings.len().saturating_add(self.more) == self.failures.saturating_add(self.warnings)
    }
}

/// The worst cell a single move found of one kind: how far, where, and the number the words need.
struct Worst {
    into: f64,
    at: [f64; 3],
    other: f64,
}

#[derive(Clone, Copy, Debug)]
struct RateSample {
    rpm: f64,
    rate: f64,
    mover: usize,
    line: u32,
    at: [f64; 3],
}

/// What one operation's cutting moves found of the spindle, as the moves are walked.
///
/// One per operation, and each field the **first** move that showed the problem: a program that
/// cuts a hundred moves with the spindle stopped is one finding, at the move where it starts, not a
/// hundred.
#[derive(Clone, Debug, Default)]
struct SpindleWalk {
    // Extrema over lateral moves actually removing material.
    rates: Option<(f64, f64)>,
    chips: Option<(RateSample, RateSample)>,
    hot_seconds: f64,
    packing: Packing,
    hottest: Option<(f64, RateSample, f64)>,
    has_move_rates: bool,
    // One warning per entry geometry. A new lobe may plunge after a healthy ramp.
    slowest_ramp: Option<RateSample>,
    slowest_plunge: Option<RateSample>,
    // Greatest flute overrun beside a standing wall, with its actual file location.
    wall: Option<(f64, usize, u32, [f64; 3])>,
    /// The first cutting move the spindle was stopped at, where it was, and the last word applied
    /// before it (`None` for a program that writes no spindle word at all).
    stopped: Option<(usize, [f64; 3], Option<usize>)>,
    /// The first cutting move at a speed other than the one the operation declares: where, and rpm.
    slow: Option<(usize, [f64; 3], f64)>,
    /// The first cutting move above the machine's own top speed: where, and rpm.
    over: Option<(usize, [f64; 3], f64)>,
    under: Option<(usize, [f64; 3], f64)>,
    /// The spindle words that land inside one of this operation's cuts, by index into the program's
    /// spindle words.
    interrupts: Vec<usize>,
    /// The rpm this operation's first cutting move ran at, when the spindle was turning: the speed
    /// the tool's own chip-load ceiling is computed at.
    cut_rpm: Option<f64>,
}

/// Uninterrupted exposure below the lateral prescription. Short air links
/// do not empty a slot. A return above both walls does.
#[derive(Clone, Debug, Default)]
struct Packing {
    crest: Option<f64>,
    seconds: f64,
    descent: f64,
    wall_seconds: f64,
    peak: Option<(RateSample, f64, f64, bool)>,
}

impl Packing {
    fn lift(&mut self, z: f64) {
        if z >= 0. {
            self.wall_seconds = 0.;
        }
        if self.crest.is_some_and(|crest| z >= crest) {
            self.crest = None;
            self.seconds = 0.;
            self.descent = 0.;
        }
    }

    fn observe(&mut self, field: &Field, target: Option<&Target>, m: &VerifyMove, tip: FieldTip, sample: RateSample, limit: f64, kind: &str) {
        let wall = matches!(kind, "trace" | "contour");
        let [x, y, z] = m.from;
        let [dx, dy, dz] = [m.to[0] - x, m.to[1] - y, m.to[2] - z];
        let d = m.radius * 2.;
        let length = dx.hypot(dy).hypot(dz);
        if d <= 0. || length == 0. || (!wall && (d > 2.5 || z.min(m.to[2]) > -d)) {
            return;
        }
        let steps = (length / d * 2.).ceil().clamp(1., 256.) as usize;
        let [cw, ch] = field.cell_size();
        let cell = |u: f64, v: f64| {
            let i = (u + field.width * 0.5) / cw;
            let j = (v + field.height * 0.5) / ch;
            ((0.0..field.nx as f64).contains(&i) && (0.0..field.ny as f64).contains(&j)).then(|| j as usize * field.nx + i as usize)
        };
        for i in 0..steps {
            let t = (i as f64 + 0.5) / steps as f64;
            let (u, v, h) = (x + dx * t, y + dy * t, z + dz * t);
            // The whole move may only touch stock at one end. Test the
            // actual swept disc here, including off-axis wall engagement.
            let span = |centre: f64, step: f64, count: usize| {
                ((centre - m.radius) / step) as usize..(((centre + m.radius) / step).ceil() as usize).min(count)
            };
            let xs = span(u + field.width * 0.5, cw, field.nx);
            let mut ys = span(v + field.height * 0.5, ch, field.ny);
            if !ys.any(|j| xs.clone().any(|i| {
                let at = j * field.nx + i;
                let [a, b] = field.cell_centre(i, j);
                let r2 = (a - u).powi(2) + (b - v).powi(2);
                r2 <= m.radius * m.radius && field.depth[at] < field.end_at(at) && -field.depth[at] > tip.z_at(r2.sqrt(), h) + 1e-6
            })) {
                continue;
            }
            // A stepped trace can alternate between a slot and an exposed
            // wall. Never charge exposed cutting time to the slot budget.
            let confined = || {
                let at = cell(u, v)?;
                if kind == "contour" || d > 2.5 || h > -d || -h >= field.end_at(at) || target.is_some_and(|part| !part.present_at(u, v)) {
                    return None;
                }
                let floor = target.and_then(|p| p.surface_at(u,v)).map_or(h, |f| f.min(h));
                cam_core::ops::thermal::channel(u, v, floor, d, |a, b| {
                    let j = cell(a, b)?;
                    let top = -*field.depth.get(j)?;
                    if -top >= field.end_at(j) {
                        return None;
                    }
                    Some(target.map_or(top, |part| top.min(part.at(a, b))))
                }).filter(|c| c.crest - h >= d)
            };
            let dt = length * 60. / (steps as f64 * sample.rate);
            let (seconds, exposed) = if let Some(c) = confined() {
                self.crest = Some(self.crest.map_or(c.crest, |old| old.max(c.crest)));
                self.seconds += dt;
                self.descent += (-dz).max(0.) / steps as f64;
                if self.descent < c.band && self.seconds < cam_core::ops::thermal::SHED_SECONDS - 1e-6 {
                    continue;
                }
                (self.seconds, false)
            } else if wall {
                self.wall_seconds += dt;
                (self.wall_seconds, true)
            } else {
                continue;
            };
            // Prefer a confirmed packing hazard over a generic wall advisory.
            if seconds >= 1. - 1e-6 && self.peak.is_none_or(|(_, s, _, old)| if old == exposed { seconds > s } else { old }) {
                self.peak = Some((RateSample { at: [u, v, h], ..sample }, seconds, limit, exposed));
            }
        }
    }
}

/// Screen the live pre-cut stock for opposing walls at least one diameter
/// high, within two diameters across. Charge only time in confined samples.
fn confined_seconds(field: &Field, m: &VerifyMove, rate: f64) -> f64 {
    let [x, y, z] = m.from;
    let (dx, dy, dz) = (m.to[0] - x, m.to[1] - y, m.to[2] - z);
    let xy = dx.hypot(dy);
    let length = xy.hypot(dz);
    let d = 2.0 * m.radius;
    if d <= 0. || length <= 0. || z.min(m.to[2]) > -d {
        return 0.;
    }
    let [cw, ch] = field.cell_size();
    let normal = if xy > 1e-6 { (-dy / xy, dx / xy) } else { (1., 0.) };
    let steps = (length / d * 2.).ceil().clamp(1., 256.) as usize;
    let mut seconds = 0.;
    for i in 0..steps {
        let t = (i as f64 + 0.5) / steps as f64;
        let wall = |a: f64, b: f64| {
            let u = (x + t * dx + a * d + field.width * 0.5) / cw;
            let v = (y + t * dy + b * d + field.height * 0.5) / ch;
            if !(0.0..field.nx as f64).contains(&u) || !(0.0..field.ny as f64).contains(&v) {
                return false;
            }
            let at = v as usize * field.nx + u as usize;
            field.depth.get(at).is_some_and(|&h| h < field.end_at(at) && -h >= z + t * dz + d)
        };
        if (wall(normal.0, normal.1) && wall(-normal.0, -normal.1)) || (xy <= 1e-6 && wall(0., 1.) && wall(0., -1.)) {
            seconds += length * 60. / (steps as f64 * rate);
        }
    }
    seconds
}

fn keep(worst: &mut Option<Worst>, into: f64, at: [f64; 3], other: f64) {
    if worst.as_ref().is_none_or(|w| into > w.into) {
        *worst = Some(Worst { into, at, other });
    }
}

/// One part of the tool meeting the material at one cell: what met, and where the tip stood.
#[derive(Clone, Copy, Debug)]
struct Meeting {
    hit: Enter,
    at: [f64; 3],
}

/// What a collision needs to clear, for the advisory beside it: the number the setup would have to
/// change to, and which number it is.
#[derive(Clone, Copy, Debug)]
enum Reach {
    /// The flutes are shorter than the wall: this many millimetres of flute would clear the pass.
    Flute { need: f64 },
    /// The holder is in the wall: this much more gauge length — tool out of the collet — would lift
    /// the collet over it, with nothing else about the program changed.
    Gauge { now: f64, extra: f64 },
}

/// The **advice** beside a collision: what would reach this pass, as its own warning.
///
/// A warning, never a failure, and never a silent change: this build does not re-tool a job by
/// itself, because the cutter in the spindle is the operator's bench and a program that changed
/// tools without saying so is a program nobody can trust. So the finding above stops the post and
/// this one says what would make it clean — the millimetre count, and the cutter in the job's own
/// rack that already has it where there is one. It cannot turn a refused program into a posted
/// one; it is what the operator reads before choosing between the force path and the change.
fn advice(program: &Program, slot: usize, need: Reach, at: [f64; 3], op: usize, mover: usize, line: u32) -> Option<Finding> {
    let (now, kind, word) = match need {
        Reach::Flute { need: _ } => (program.tools.get(slot).and_then(|t| t.flute_length).unwrap_or(0.0), "tool_reach", "flute"),
        Reach::Gauge { now, .. } => (now, "tool_gauge", "gauge length"),
    };
    let (why, fix) = match need {
        Reach::Flute { need } => {
            // A cutter in this job's own rack that already reaches it: named, with its number.
            let better = program
                .tools
                .iter()
                .filter(|t| t.number != program.tools.get(slot).map_or(i64::MIN, |s| s.number))
                .filter_map(|t| t.flute_length.map(|l| (l, t.number)))
                .filter(|(l, _)| *l >= need - 1e-9)
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let found = better.map_or_else(
                || format!("no cutter in this job's rack has {need:.2} mm of flute"),
                |(l, number)| format!("T{number} in this job's rack has {l:.2} mm of flute"),
            );
            (
                format!(
                    "a longer tool would reach this pass: it needs {need:.2} mm of flute and T{} offers {now:.2} mm, and {found}",
                    program.tools.get(slot).map_or(slot as i64, |t| t.number)
                ),
                format!(
                    "advice, not the refusal: the collision above is what stops the post. Mount a cutter with {need:.2} mm of flute and re-plan this pass, cut it in steps shallow enough that the shank stays over the surface, or post over the finding (`force`) knowing the shank will rub"
                ),
            )
        }
        Reach::Gauge { now, extra } => (
            format!(
                "holding the tool further out would clear this pass: the collet and holder rise {extra:.2} mm if the gauge length goes from {now:.2} mm to {:.2} mm, and nothing else about the program changes",
                now + extra
            ),
            format!(
                "advice, not the refusal: the collision above is what stops the post. Extend the tool in the job's setup to a {:.2} mm gauge length — check the machine's Z travel has the {extra:.2} mm — or cut this pass shallower",
                now + extra
            ),
        ),
    };
    Some(Finding {
        op_name: None,
        kind,
        severity: "warning",
        op,
        mover,
        at,
        into: match need {
            Reach::Flute { need } => need - now,
            Reach::Gauge { extra, .. } => extra,
        },
        obstacle: None,
        fixture: None,
        part: None,
        line,
        why,
        fix: format!("{fix} ({word} is the number that has to change)"),
    })
}

/// How far, mm, material may stand above the part's own surface and still count as the part.
///
/// A cell's part surface is the exact plane of the triangle over it, evaluated at the cell centre,
/// and the simulation lowers a cell to the exact Z of the pass that reached it, so a job that
/// finishes a floor leaves the two numbers equal. What is left is the map's own resolution: a cell
/// whose centre is a fraction of a millimetre off a wall, and the tessellation the part was
/// measured from (`part_triangles` triangulates to half a cell). A twentieth of a millimetre is
/// under the finest cell this build will run (0.131 mm on the 160 mm blank) and an eighth of the
/// default one, so it cannot hide a ridge the field could resolve, and it is loose enough that the
/// map's own edges do not read as a ridge along every wall.
pub(crate) const MISSED_TOL_MM: f64 = 0.05;

/// **How closely two cells must stand to be the same depth, when a place picks the cell it is
/// named by**, mm.
///
/// A place is named by one coordinate, and an operator copies that coordinate into
/// `cam.verify.accept`, so the coordinate has to be a function of the place — its cells and their
/// depths — and of nothing else. Taking the first cell of a strict maximum made it a function of
/// the last few microns the simulation happened to leave: on the cover-lid job (`t_dae01654`) one
/// place read `(-12.23, -47.50)` in the check that followed the plan and `(-13.28, -47.20)` after
/// the job was saved and reopened, and the earlier coordinate then named nothing at all. Ten
/// microns is below the hundredth the page prints, a tenth of the radius a record is matched back
/// at, and above the noise a swept field carries — so two cells within it of the place's deepest
/// stand at one depth, and the lowest-indexed of them names the place however the arithmetic
/// happened to visit them.
const PLACE_REP_MM: f64 = 0.010;

/// How far apart two readings of one level's depth may be and still be the same level: the planner
/// reads it from the design's own surfaces, this pass from the height map it built, and both
/// tessellate, so they part company by a fraction of a cell.
pub(crate) const DECLINED_TOL_MM: f64 = 0.30;

/// The fewest cells a place must cover to be a finding: one cell of raster noise is not a ridge,
/// and a check that refuses a program over a single cell is a check an operator forces past.
const MIN_MISSED_CELLS: usize = 3;

// **How many uncut places a caller sees is the caller's `limit`, never this pass's.** Every place
// is classified here and every one is counted in `missed_places`; the list is cut last, failures
// first. A cap on the list must not be a cap on what the check knows: a place a reply drops is a
// place `cam.verify.accept` cannot name and a failure the verdict never saw.

/// How far past the cutter's edge a corner of a region can be and still be the fillet that cutter
/// leaves there: the diagonal of its radius less the radius itself, `r(√2 − 1)`. A place whose
/// nearest pass stopped within this of it, and which is no larger than `FILLET_AREA · r²`, is the
/// corner fillet — real material that no path with this cutter could have taken — and is reported
/// as advice rather than as a refusal.
const FILLET_SHADOW: f64 = std::f64::consts::SQRT_2 - 1.0;

/// How large, in units of the cutter's radius squared, a place can be and still be that fillet: a
/// square corner's is `r²(1 − π/4) ≈ 0.21 r²`, and an obtuse one is larger, so twice the radius
/// squared covers the shape while staying far below a ridge or a region. A ridge left between two
/// passes along a 1 mm step at Ø3.175 is 0.5 × 30 mm = 15 mm², and a forgotten island is larger
/// still; both are failures.
const FILLET_AREA: f64 = 2.0;

/// One place material the design says must come off is still standing: the worst cell in it, and
/// the region of the part it belongs to.
struct Missed {
    /// The deepest the stock stands above the part's own surface in this place, mm.
    worst: f64,
    /// The cell that is that deep, as an index into the field.
    at: usize,
    /// The cells in this place, and in the region of the part it sits in: the second is what the
    /// fraction untouched is a share of.
    cells: usize,
    region: usize,
    /// The place's footprint on the grid, as cell indices: `[i0, j0, i1, j1]`, inclusive. Kept as
    /// it is accumulated because a viewport draws the place, and a worst cell alone is a dot.
    corners: [usize; 4],
    /// Half the width of the place at its widest cell, mm: the distance from that cell to the
    /// nearest cell that is not part of the place. It is a lower bound on the true width (a cell
    /// is either in or out), and it is what decides whether a cutter could have fitted in here.
    half: f64,
}

/// **The sequence's own check: an allowance the program never took off.**
///
/// `stock_to_leave` is material an operation deliberately leaves standing on a wall for a finishing
/// pass. A program that ends with that material still there posts a part that is over size — and it
/// is the one failure a height field cannot see: a wall is vertical, so the map places it to a cell
/// and reads the cut as clean. So it is checked on the operations themselves. Every pass that leaves
/// stock must be followed by a pass on the same region that leaves none.
///
/// A pass that leaves stock with nothing after it is a **failure**: the fix is the finishing pass, or
/// `stock_to_leave: 0` on the rough and a wall cut in one pass.
///
/// "Comes back to take it off" is a claim about the **same region**: a later pass with no allowance
/// of its own only finishes this one if it cuts a region this one also cut. A drill has no region
/// and takes nothing off a wall, so it is not a finishing pass — reading a region-less later row as
/// one hid the rough in the E13g plate's program (its drill is the last row), and the operator was
/// told the allowance was gone when it was standing on the wall. Only when the rough itself declares
/// no region is any later zero-allowance pass taken as covering it.
pub fn unfinished_allowances(program: &Program) -> Vec<Finding> {
    let mut out = Vec::new();
    for (i, op) in program.ops.iter().enumerate() {
        if op.stock_to_leave <= MISSED_TOL_MM {
            continue;
        }
        let taken_off = program.ops.iter().enumerate().skip(i + 1).any(|(j, later)| {
            // A later pass earns the credit two ways: it says it takes the same face's loops
            // (`regions`), or it **physically courses along the wall the rough left** — which is
            // the only thing a pass the checker never predicted (one the operator added by hand)
            // can offer. The second test reads the program's own cutting moves, so a finishing
            // pass that is not in the plan's vocabulary is credited by what it does rather than by
            // what the plan thought it would do.
            later.stock_to_leave <= 1e-9
                && (op.regions.is_empty()
                    || later.regions.iter().any(|l| op.regions.contains(l))
                    || courses_over_wall(program, i, op.stock_to_leave, j))
        });
        if taken_off {
            continue;
        }
        let mover = program.moves.iter().find(|m| m.op == i);
        out.push(Finding {
            kind: "unfinished_allowance",
            severity: "failure",
            op: i,
            op_name: None,
            mover: mover.map_or(0, |m| m.index),
            at: mover.map_or([0.0; 3], |m| m.to),
            into: op.stock_to_leave,
            obstacle: None,
            fixture: None,
            part: None,
            // The line the operation starts on: the pass that left the allowance, which is the one
            // to finish or to replace.
            line: mover.map_or(0, |m| m.line),
            why: format!(
                "`{}` was planned to leave {:.2} mm standing on the wall for a finishing pass, and no operation after it comes back to take that off: the program ends with the part over size by that allowance",
                op.id, op.stock_to_leave
            ),
            fix: format!(
                "finish the wall `{}` roughed: add the finishing pass on another cutter, or set `stock_to_leave: 0` on `{}` and cut it to size in one pass",
                op.id, op.id
            ),
        });
    }
    out
}

/// **Does this later pass physically course along the wall the rough left?** — the credit a
/// finishing pass earns when the checker never predicted it.
///
/// `regions` is a claim about the plan's own vocabulary: the ordinal of the face loop a row was
/// planned against. A pass the operator adds by hand carries no such claim — an operation added
/// over the whole face has no loops at all — so a check that graded it on `regions` alone told the
/// operator the allowance was still standing after they had just watched the pass take it off.
///
/// What a finishing pass *does* is run the wall: its cutter's path lies along the edge of the
/// footprint the rough swept, within the allowance the rough left, at a depth at least as deep.
/// That is measured here, off the program's own cutting moves, on a raster of
/// [`CREDIT_CELL_MM`] — a pass that cuts somewhere else, or only the top of the wall, does not earn
/// it, and a program that names no finishing pass at all is unchanged.
fn courses_over_wall(program: &Program, rough: usize, allowance: f64, later: usize) -> bool {
    // The box both operations cut in, so the two footprints share a grid.
    let mut bounds: Option<[f64; 4]> = None;
    for m in program.moves.iter().filter(|m| (m.op == rough || m.op == later) && !m.rapid) {
        let r = m.radius;
        let grow = |b: Option<[f64; 4]>, x: f64, y: f64| {
            let pad = r + CREDIT_CELL_MM;
            Some(match b {
                None => [x - pad, y - pad, x + pad, y + pad],
                Some([x0, y0, x1, y1]) => [x0.min(x - pad), y0.min(y - pad), x1.max(x + pad), y1.max(y + pad)],
            })
        };
        bounds = grow(bounds, m.from[0], m.from[1]);
        bounds = grow(bounds, m.to[0], m.to[1]);
    }
    let Some([x0, y0, x1, y1]) = bounds else { return false };
    let cell = CREDIT_CELL_MM;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let nx = (((x1 - x0) / cell).ceil() as usize).max(1);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let ny = (((y1 - y0) / cell).ceil() as usize).max(1);
    // A footprint over half a million cells is a program this raster cannot speak about; the
    // check then keeps its old answer rather than guessing.
    if nx.saturating_mul(ny) > 500_000 {
        return false;
    }
    let wall = footprint(program, rough, x0, y0, nx, ny, cell);
    let finish = footprint(program, later, x0, y0, nx, ny, cell);
    if !wall.iter().any(|c| *c) || !finish.iter().any(|c| *c) {
        return false;
    }
    // **The whole wall, not its top.** A finishing pass that stops above the depth the rough
    // reached leaves the foot of the wall standing, which is the very material the allowance was
    // on: read the deepest cutting Z of each.
    let floor_of = |op: usize| {
        program
            .moves
            .iter()
            .filter(|m| m.op == op && !m.rapid && (m.from[2] < -1e-9 || m.to[2] < -1e-9))
            .map(|m| m.from[2].min(m.to[2]))
            .fold(f64::INFINITY, f64::min)
    };
    let (rough_floor, later_floor) = (floor_of(rough), floor_of(later));
    if !rough_floor.is_finite() || !later_floor.is_finite() || later_floor > rough_floor + allowance + 0.05 {
        return false;
    }
    // The rough's wall is its footprint's own edge — the cells with a neighbour the rough never
    // cut. A pass that covers that edge (one cell of slack, for the allowance the finish takes and
    // the field's own rounding) came back for the allowance; a pass that only runs rings inside
    // the rough's own clearance does not.
    let mut edge = 0usize;
    let mut covered = 0usize;
    for j in 1..ny.saturating_sub(1) {
        for i in 1..nx.saturating_sub(1) {
            let k = j * nx + i;
            if !wall[k] {
                continue;
            }
            let mut border = false;
            for dj in -1i32..=1 {
                for di in -1i32..=1 {
                    #[allow(clippy::cast_sign_loss)]
                    let kk = ((j as i32 + dj) as usize) * nx + ((i as i32 + di) as usize);
                    if !wall[kk] {
                        border = true;
                    }
                }
            }
            if !border {
                continue;
            }
            edge += 1;
            let mut hit = false;
            for dj in -1i32..=1 {
                for di in -1i32..=1 {
                    #[allow(clippy::cast_sign_loss)]
                    let ix = i as i32 + di;
                    #[allow(clippy::cast_sign_loss)]
                    let jx = j as i32 + dj;
                    // The grid border is padding: a hit just outside it is the same cut.
                    let (ix, jx) = (ix.clamp(0, nx as i32 - 1) as usize, jx.clamp(0, ny as i32 - 1) as usize);
                    if finish[jx * nx + ix] {
                        hit = true;
                    }
                }
            }
            if hit {
                covered += 1;
            }
        }
    }
    edge > 0 && covered as f64 >= CREDIT_COVERAGE * edge as f64
}

/// What share of a rough's wall edge later cutting must cover to count as finishing it.
const CREDIT_COVERAGE: f64 = 0.6;

/// The raster two passes are compared on, mm: one cell. Small enough that the allowance a rough
/// leaves (0.2–0.5 mm) is inside the slack a covered edge cell allows, and coarse enough that a
/// real job's hundred thousand moves rasterise without dominating the check.
const CREDIT_CELL_MM: f64 = 0.5;

/// Where one operation's cutting moves left material, as a bitmap on the shared grid: every cell
/// the cutter's disc swept over its feed and arc segments.
fn footprint(program: &Program, op: usize, x0: f64, y0: f64, nx: usize, ny: usize, cell: f64) -> Vec<bool> {
    let mut on = vec![false; nx * ny];
    for m in program.moves.iter().filter(|m| m.op == op && !m.rapid) {
        let r = m.radius.max(cell * 0.5);
        let (ax, ay) = (m.from[0], m.from[1]);
        let (bx, by) = (m.to[0], m.to[1]);
        let len = ((bx - ax).powi(2) + (by - ay).powi(2)).sqrt();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let steps = ((len / (cell * 0.5)).ceil() as usize).max(1);
        for k in 0..=steps {
            #[allow(clippy::cast_precision_loss)]
            let f = k as f64 / steps as f64;
            let (x, y) = (ax + (bx - ax) * f, ay + (by - ay) * f);
            let reach = r + cell;
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
            let i0 = (((x - reach - x0) / cell).floor().max(0.0) as usize).min(nx - 1);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
            let i1 = (((x + reach - x0) / cell).floor().max(0.0) as usize).min(nx - 1);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
            let j0 = (((y - reach - y0) / cell).floor().max(0.0) as usize).min(ny - 1);
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
            let j1 = (((y + reach - y0) / cell).floor().max(0.0) as usize).min(ny - 1);
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let (cx, cy) = (x0 + (i as f64 + 0.5) * cell, y0 + (j as f64 + 0.5) * cell);
                    if (cx - x).hypot(cy - y) <= reach {
                        on[j * nx + i] = true;
                    }
                }
            }
        }
    }
    on
}

/// Closest approach to the swept lower hemisphere. Above its equator
/// the flute continues as a cylinder. Split where the equator crosses q.
fn ball_reaches(a: [f64; 3], b: [f64; 3], radius: f64, q: [f64; 3]) -> bool {
    let (x, y, z) = (a[0] - q[0], a[1] - q[1], a[2] + radius - q[2]);
    let (dx, dy, dz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    let l2 = dx * dx + dy * dy;
    let dot = x * dx + y * dy;
    let hit = |t: f64| {
        let t = t.clamp(0., 1.);
        (x + dx * t).powi(2) + (y + dy * t).powi(2) + (z + dz * t).max(0.).powi(2) <= radius * radius
    };
    // Squared distance is convex and differentiable at the split.
    hit(-dot / l2.max(1e-30)) || hit(-(dot + z * dz) / (l2 + dz * dz).max(1e-30))
}

/// **The complement of a gouge: material the design says must come off and the simulation says is
/// still there.**
///
/// The target is `(stock − part)`: at each cell of the simulation's own grid, how far below the
/// stock top the part's own surface stands, and the whole stock thickness where the part has no
/// surface at all — a hole through it. The simulated field is the same grid's cut depth, swept in
/// program order, so the difference is material still standing above where the part wants it. It is
/// the same derivation FreeCAD makes from its removal solid (`Path/Op/Pocket.py` `areaOpShapes`),
/// and it is the half of the comparison that has never been made: every check this module had asks
/// whether the tool went somewhere it should not, and none asks whether it went everywhere it must.
///
/// # What is claimed, and what is not
///
/// Only over the part's own footprint ([`Target::present_at`]): material above the part's surface
/// there is material the drawing says has to come out. The blank's margin around the part is
/// offcut a job may leave standing on purpose, and claiming it would refuse every job that does
/// not profile the blank's whole outline.
///
/// One finding per **place** — a connected run of uncut cells — not per cell: the operator needs a
/// location and a depth, and a thousand identical lines is a category again. The finding names a
/// deepest cell (the lowest-indexed of them, so the coordinate is a function of the place rather
/// than of the walk order), how far the stock stands above the design there, what fraction of the
/// region it belongs to is untouched, and the operation whose own path comes nearest.
///
/// A place the cutter's own radius could not have reached — no larger than `FILLET_AREA · r²`,
/// with its nearest pass inside the corner shadow — is the fillet a round tool leaves in an
/// internal corner, and is reported as a **warning**: the fix is a smaller cutter or a relieved
/// corner, not another pass, so it must not refuse a correct program.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
fn missed_reading(
    level: Level,
    target: &Target,
    field: &Field,
    stock: f64,
    program: &Program,
    declined: &[DeclinedLevel],
) -> (Vec<Finding>, usize, usize, Option<String>) {
    let (places, cells, found, swept) = uncut_scan(level, target, field, stock, program, usize::MAX, declined);
    (places.into_iter().map(UncutPlace::finding).collect(), cells, found, swept)
}

/// One place the program never reached: material the design says must come off, standing where
/// the played-out field left it.
///
/// The same place [`missed_material`] reports as a `missed_material` finding, with the two things
/// a finding cannot carry and a viewport needs: how many cells it is, and the **box** of the grid
/// it covers, in the stock frame. The Simulate panel draws that box in the warning colour the
/// keep-outs use, because the field on screen is the answer to "is this the part" and a list in a
/// panel cannot be compared with a picture.
#[derive(Clone, Debug)]
pub struct UncutPlace {
    /// The cell the place is **named by**, `[x, y, z]` mm in the stock frame: a deepest cell of the
    /// place — the lowest-indexed one that stands within [`PLACE_REP_MM`] of the deepest, so the
    /// coordinate is a function of the place rather than of the order it was walked in — with `z`
    /// the surface the simulation left standing, the top of the material that should not be there.
    pub at: [f64; 3],
    /// How far the stock stands above the part's own surface at the place's deepest cell, mm.
    pub into_mm: f64,
    /// The cells of the field in this place.
    pub cells: usize,
    /// One cell of the field, mm: what `cells` is a count of.
    pub cell_mm: f64,
    /// The place's footprint on the grid, `[min x, min y, max x, max y]` mm in the stock frame.
    pub bounds: [f64; 4],
    /// **The ground itself**, not only its box: the place's own cells merged along each row of the
    /// grid, as `[x0, y0, x1, y1]` rectangles in the stock frame. A rectangle drawn round a
    /// crescent would cut its own hollow and the walls beside it; these are the cells the design
    /// wants void and the program left standing, so a pass planned over them cuts the place and
    /// nothing else (t_65daf9ab).
    pub parts: Vec<[f64; 4]>,
    /// The floor the design asks for under the place's named cell, mm below the top of the blank:
    /// what a pass laid over this ground cuts to.
    pub floor_mm: f64,
    /// `failure` — material that a program meant to cut — or `warning`, the fillet a round
    /// cutter's own radius leaves in an internal corner.
    pub severity: &'static str,
    /// The operation whose own path comes nearest, as an index into [`Program::ops`].
    pub op: usize,
    /// That operation's id, so a reader that has no program can still name it.
    pub op_id: String,
    /// **What the finding's operation field reads, when the nearest row is not the row to
    /// charge.** `None` for a place an operation covers (the nearest pass is the one to extend or
    /// finish). `Some(label)` for a place **no row of the program crosses at the design's depth**:
    /// then the material is nobody's omission in this program — it is the plan's own refusal,
    /// written down in `setup.skipped`, and the label is that skip's own name for it (`loop 734
    /// (34 mm²)`). `Some("")` is the same reading with no skip to quote: the finding names no
    /// operation at all rather than a neighbouring row that merely passes nearby.
    pub op_label: Option<String>,
    /// The move that comes nearest, its index in the program and the line it is written on.
    pub mover: usize,
    pub line: u32,
    /// What stands there and where from, and what to change — the finding's own sentences.
    pub why: String,
    pub fix: String,
}

impl UncutPlace {
    /// The place as the failure/warning the check reports.
    pub(crate) fn finding(self) -> Finding {
        Finding {
            kind: "missed_material",
            severity: self.severity,
            op: self.op,
            op_name: self.op_label,
            mover: self.mover,
            at: self.at,
            into: self.into_mm,
            obstacle: None,
            fixture: None,
            part: None,
            line: self.line,
            why: self.why,
            fix: self.fix,
        }
    }
}

/// **May a disc of this radius run through a place at all?**
///
/// The plan declines a level when no mill in the rack can enter its passage, and the check is the
/// one reader that must not take that on faith: a programme that left cuttable material standing is
/// a program that shipped short. But "a disc fits somewhere in the place" is not the same question —
/// the cover lid's −1.36 mm channel is 0.6–0.85 mm across for two hundred millimetres with
/// occasional 1.8 mm bulges, and a Ø1.0 mm disc fits the bulges and reaches none of the material
/// between them (t_44c24d0d). A cutter clears a passage by travelling it, so the reading here is
/// whether the cells the narrowest mill **could stand in** form a connected run through the place,
/// not a scatter of bulges.
///
/// `half` is the chamfer half-width of each missed cell in cells — the distance from a standing cell
/// to the nearest cell that is not standing — so a cell admits a disc of `radius` when its
/// half-width plus the grid's own half cell reaches that radius (the same half-cell rounding
/// [`narrow`]'s arithmetic uses). The run must hold `TRAVERSE_SHARE` of the place's own cells:
/// three quarters of a long channel is a corridor a disc walks, less is a bulge it visits.
#[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
fn disc_runs_the_place(half: &[f32], place_of: &[u32], place: u32, nx: usize, ny: usize, cell_mm: f64, radius: f64) -> bool {
    if cell_mm <= 0.0 || radius <= 0.0 || nx < 2 || ny < 2 || half.len() < nx * ny {
        return false;
    }
    let admits = radius / cell_mm;
    let mut stand = vec![false; half.len()];
    let mut total = 0usize;
    for at in 0..half.len() {
        if place_of.get(at).copied() != Some(place) {
            continue;
        }
        total += 1;
        stand[at] = f64::from(half[at]) + 0.5 >= admits;
    }
    if total == 0 {
        return false;
    }
    let (_of, _runs, sizes) = components(&stand, nx, ny);
    let widest = sizes.iter().skip(1).copied().max().unwrap_or(0);
    widest as f64 >= TRAVERSE_SHARE * total as f64
}

/// **Did the plan measure this place's ground as narrower than every mill mounted?**
///
/// The companion of [`disc_runs_the_place`], and the finer of the two readings. That test asks
/// whether a disc of the narrowest mill's radius could travel the place, and it answers on the
/// height-field grid — where a cell is the coarsest ruler the check owns: a place one cell across
/// credits the disc half a cell of clearance on each flank and so admits a mill into ground the
/// design keeps narrower than the mill (t_67ec2a83: the cover lid's 0.670 mm land, six places
/// charged as failures against Ø1, which no cutter of that diameter can enter).
///
/// `cam.plan` measures the same ground by morphology on the region itself, and where it wrote that
/// number down (`CamSkip::width_mm`) it is finer than anything the grid can say. So the declaration
/// decides — but only inside its own claim: it must be positive and strictly narrower than the
/// narrowest mill mounted. A declaration that admits a mill excuses nothing here, and the grid's
/// own test stands as it always did.
fn declared_narrow(refused: Option<&DeclinedLevel>, narrowest: Option<(f64, i64)>) -> bool {
    let Some(width) = refused.and_then(|d| d.width_mm) else {
        return false;
    };
    let Some((mill_radius, _)) = narrowest else {
        return false;
    };
    width > 0.0 && mill_radius > 0.0 && width < 2.0 * mill_radius - 1e-9
}

/// What share of a place the narrowest mill's wandering corridor must hold before the check calls
/// it traversable. Three quarters: a mill clears a passage by cutting most of it, so a place where
/// only half its cells admit the disc is a bulge-and-sliver shape a Ø1 mm cutter wanders into and
/// leaves the rest (t_44c24d0d's 185 mm channel admitted the disc over 36 % of its length). Below
/// this share the plan's refusal stands as advice (see [`disc_runs_the_place`]).
const TRAVERSE_SHARE: f64 = 1.0 - 1.0 / 4.0;

/// **The uncut check itself**: every place the design wants void and the field never took. See
/// [`missed_material`] for what is claimed and what is not.
///
/// Returns the places, the cells they cover, and **how many places there are** — the third number
/// is the whole count, not the length of the list, which is cut to `limit` with the failures kept
/// first (see [`NO_LIMIT`] for a caller that must see all of them).
///
/// This is the one implementation. `cam.verify` turns the places into findings, and
/// `cam.sim.check` — the Simulate panel's verdict — reports the same places with their footprint,
/// so the list the panel prints and the check that refuses a post cannot disagree about a part.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
pub fn uncut_places(target: &Target, field: &Field, stock: f64, program: &Program, limit: usize) -> (Vec<UncutPlace>, usize, usize) {
    uncut_places_declining(target, field, stock, program, limit, &[])
}

/// [`uncut_places`], told which levels the plan declined — see [`DeclinedLevel`].
pub fn uncut_places_declining(
    target: &Target,
    field: &Field,
    stock: f64,
    program: &Program,
    limit: usize,
    declined: &[DeclinedLevel],
) -> (Vec<UncutPlace>, usize, usize) {
    let (places, cells, found, _) = uncut_scan(Level::new(), target, field, stock, program, limit, declined);
    (places, cells, found)
}

/// Seed the distance transform while classifying the design footprint and
/// remaining material. A carried column must still have material between
/// its near depth and its own far face, even when the design needs a hole.
#[inline(always)]
fn uncut_masks<S: Simd>(simd: S, need: &[f64], field: &Field) -> (Vec<bool>, Vec<bool>, Vec<f32>) {
    let mut wanted = Vec::with_capacity(need.len());
    let mut short = Vec::with_capacity(need.len());
    let mut half = Vec::with_capacity(need.len());
    let n = S::f64s::N;
    let mut at = 0;
    if !simd.level().is_fallback() {
        while at + n <= need.len() {
            let load = |a: &[f64]| S::f64s::from_slice(simd, &a[at..at + n]);
            let required = load(need);
            let depth = load(&field.depth);
            let end = field.end.as_deref().map_or_else(|| S::f64s::splat(simd, field.stock), load);
            let want = required.simd_gt(MISSED_TOL_MM);
            let left = want & (required - depth).simd_gt(MISSED_TOL_MM) & (end - depth).simd_gt(MISSED_TOL_MM);
            for k in 0..n {
                wanted.push(want[k] != 0);
                short.push(left[k] != 0);
                half.push(if left[k] != 0 { f32::INFINITY } else { 0.0 });
            }
            at += n;
        }
    }
    for (i, &required) in need.iter().enumerate().skip(at) {
        let want = required > MISSED_TOL_MM;
        let left = want && required - field.depth[i] > MISSED_TOL_MM && field.end_at(i) - field.depth[i] > MISSED_TOL_MM;
        wanted.push(want);
        short.push(left);
        half.push(if left { f32::INFINITY } else { 0.0 });
    }
    (wanted, short, half)
}

/// **The reading behind [`uncut_places_declining`], with the sentence that says what it forgave.**
///
/// The sentence is `None` for the ordinary case, when every cell the design asks for is either cut
/// or charged. It is `Some` exactly when the swept-envelope allowance below removed cells that the
/// check would otherwise have charged — material standing inside the ground a pass's own disc
/// entered once the cell it is read at is taken at its size, which is the honest floor of what a
/// height map can accuse a path of. Said out loud rather than swallowed, because a check that
/// forgives a band of material without a word reads as a check that never saw it, and the post's
/// header and the setup sheet carry the operator's copy.
fn uncut_scan(level: Level, target: &Target, field: &Field, stock: f64, program: &Program, limit: usize,
    declined: &[DeclinedLevel]) -> (Vec<UncutPlace>, usize, usize, Option<String>) {
    uncut_scan_with(level, target, field, stock, program, limit, declined, None)
}

/// Apply physical rotary exemptions before component labelling. The
/// predicate receives the demanded depth for the cell in this view.
pub(crate) fn rotary_uncut(target: &Target, field: &Field, program: &Program, covered: &dyn Fn(usize, f64) -> bool) -> Vec<UncutPlace> {
    uncut_scan_with(Level::new(), target, field, field.stock, program, usize::MAX, &[], Some(covered)).0
}

#[allow(clippy::too_many_arguments)]
fn uncut_scan_with(
    level: Level,
    target: &Target,
    field: &Field,
    stock: f64,
    program: &Program,
    limit: usize,
    declined: &[DeclinedLevel],
    covered: Option<&dyn Fn(usize, f64) -> bool>,
) -> (Vec<UncutPlace>, usize, usize, Option<String>) {
    let [cw, ch] = field.cell_size();
    let (nx, ny) = (field.nx, field.ny);
    if nx < 2 || ny < 2 || cw <= 0.0 || ch <= 0.0 {
        return (Vec::new(), 0, 0, None);
    }
    let cells = nx * ny;
    // Target::build may coarsen its raster independently of stock. Keep
    // stock indices for the sweep callback and map only CAD lookups.
    let aligned = (nx, ny, field.width, field.height) == (target.nx, target.ny, target.width, target.height);
    let target_index = |at: usize| {
        if aligned { return at; }
        let [x, y] = field.cell_centre(at % nx, at / nx);
        target.cell_of(x, y)
    };
    // How deep the design says the stock must be cut at each cell, mm below its top: the part's
    // own surface where it has one, and the hole's own depth where it has none.
    //
    // **A height map cannot say how deep a hole is**, and reading every one of them as the whole
    // blank claimed material that is not the part's business. On the E13g face 26 rehearsal the
    // part is 24.6 mm thick and stands 0.9 mm off the blank's bottom, so the eight Ø3.4 mm holes
    // through its 9 mm flange were claimed to z = −26.00 mm — a bore that had opened them to
    // 9.70 mm read as 16.30 mm of standing stock — and the Ø26.6 mm bore that had cut 25.30 mm
    // through the part's own underside read 0.70 mm short. Neither was a cutting error, and both
    // refused the post.
    //
    // So a hole is claimed to the part's own underside at its rim: the measurement the planner
    // makes when it decides a hole is `through`, and the same reading this check already takes of
    // the blank's margin around the part ("offcut a job may leave standing on purpose"). The
    // blank under the part is that offcut. The planner answers it by cutting each opening to the
    // level its mouth opens on (`left + CLEANUP_MM`, never shallower than the opening's floor), so
    // the two readings meet at one depth and the row can be checked against the post.
    let mut need = vec![0.0_f64; cells];
    let mut hole = vec![false; cells];
    for j in 0..ny {
        for i in 0..nx {
            let at = j * nx + i;
            let [x, y] = field.cell_centre(i, j);
            if !target.present_at(x, y) {
                continue;
            }
            let top = target.at(x, y);
            if top.is_finite() {
                let depth = (-top).clamp(0.0, stock);
                if depth > MISSED_TOL_MM {
                    need[at] = depth;
                }
            } else {
                // No surface over it: a hole. The depth is filled in below, from its rim.
                hole[at] = true;
                need[at] = stock;
            }
        }
    }
    if hole.iter().any(|h| *h) {
        let (hole_of, holes, _) = components(&hole, nx, ny);
        // The deepest underside in the ring around each hole: the material a cutter has to come out of.
        // The *deepest* rather than the shallowest, because a hole whose floor steps must be opened
        // through the lowest of it, and because a cut that stops above the part's underside may have
        // left part material standing in the hole's column — a height field cannot see inside the
        // column, so the only safe reading is the one that asks the tool to come out of the part.
        let mut depth_of = vec![f64::NEG_INFINITY; holes + 1];
        for at in 0..cells {
            if !hole[at] {
                continue;
            }
            let c = hole_of[at] as usize;
            let (i, j) = (at % nx, at / nx);
            for dj in -1i64..=1 {
                for di in -1i64..=1 {
                    let (ni, nj) = (i as i64 + di, j as i64 + dj);
                    if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                        continue;
                    }
                    let n = nj as usize * nx + ni as usize;
                    // Only the part's own material can bound a hole: a cell outside the footprint
                    // is the blank's margin, whose surface is the blank's own.
                    if hole[n] || !target.present[target_index(n)] {
                        continue;
                    }
                    let b = target.bottom[target_index(n)];
                    if b.is_finite() && -b > depth_of[c] {
                        depth_of[c] = -b;
                    }
                }
            }
        }
        for at in 0..cells {
            if !hole[at] {
                continue;
            }
            let d = depth_of[hole_of[at] as usize];
            // A hole with no part material anywhere on its rim (a window through the blank's
            // whole thickness) keeps the blank: there is nothing to measure it against.
            if d.is_finite() {
                need[at] = d.clamp(0.0, stock);
            }
        }
    }
    let (wanted, mut short, mut half) = dispatch!(level, simd => uncut_masks(simd, &need, field));
    // A 4/8-neighbour chamfer transform over the standing cells, in cells.
    let (side, diag) = (1.0_f32, std::f32::consts::SQRT_2);
    for j in 0..ny {
        for i in 0..nx {
            let at = j * nx + i;
            if half[at] == 0.0 {
                continue;
            }
            let mut best = half[at];
            for (di, dj, w) in [(-1i64, 0i64, side), (0, -1, side), (-1, -1, diag), (1, -1, diag)] {
                let (ni, nj) = (i as i64 + di, j as i64 + dj);
                if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                    continue;
                }
                best = best.min(half[nj as usize * nx + ni as usize] + w);
            }
            half[at] = best;
        }
    }
    for j in (0..ny).rev() {
        for i in (0..nx).rev() {
            let at = j * nx + i;
            if half[at] == 0.0 {
                continue;
            }
            let mut best = half[at];
            for (di, dj, w) in [(1i64, 0i64, side), (0, 1, side), (1, 1, diag), (-1, 1, diag)] {
                let (ni, nj) = (i as i64 + di, j as i64 + dj);
                if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                    continue;
                }
                best = best.min(half[nj as usize * nx + ni as usize] + w);
            }
            half[at] = best;
        }
    }
    let cell_mm = cw.max(ch);
    // **Cells the two maps cannot be compared on.** The check has two rasters of the same part: the
    // design's surface, read off the tessellation, and the simulation's, read off the cutter's
    // sweep. Each places an edge to within the cell it samples, and at an edge that is enough for
    // the two to disagree by the whole height of the wall — so the cells along a wall are not
    // evidence about the program, they are evidence about where the cell grid fell:
    //
    // * **A hole's rim.** The design's hole edge is a tessellated polygon and the cut hole's edge is
    //   the tool's own sweep. On the E13g bore a rim cell alone carried 25.50 mm of "standing stock"
    //   for a 0.02 mm disagreement about where a Ø26.6 mm wall is.
    // * **A wall between two levels.** The same part read at one cell centre gives the level above
    //   and at its neighbour the level below; the pocket that cut the lower level stopped at the
    //   wall, so the cell the design calls floor the simulation calls wall — 10.70 mm apart on the
    //   E13g 8.80/11.20 step.
    // * **The part's silhouette.** One cell in from the outline is where the profile passes, and a
    //   cell half in it is air to one map and material to the other; the contour leaves a 0.2 mm
    //   skin there on purpose. (The gouge check already erodes this band with [`Target::edge_here`]
    //   for exactly the same reason.)
    //
    // All three are below the resolution of the map, so a place is measured on its **interior**: a
    // cell with a neighbour one cell-height away in the design, or a neighbour the part does not
    // cover, is not charged. What is left is material standing over a surface the design holds flat
    // across a whole cell — a region nobody cut, a ridge between passes, a level short of its floor
    // — which is what this check is for.
    //
    // **Whether the design itself leaves a one-cell-wide depression here.** A slot narrower than
    // the map's cell — the cap's Ø26.16 mm boss carries moulded lettering 0.295 mm wide and 0.254 mm
    // deep — is a *lower* level whose axis neighbours stand higher: a pit one cell across. The
    // step test below excuses a band around a design wall only when the wall is larger than the
    // cell (`(t - mine).abs() > step`), so such a pit reads as flat ground and every cell inside a
    // stroke was claimed as material standing 0.25 mm proud — although no cutter the map can place
    // could be said to have missed it, and the same program on the same stock read clean at 0.15
    // and 0.20 mm. [`Target::pit_here`] is that reading: a finite level with a higher axis
    // neighbour and no lower one. It is a *depression*, not a slope (a slope has both) and not a
    // hole (which has no level at all), so the material standing on curved ground and in a hole's
    // column are claimed exactly as they were.
    let step = cw.max(ch);
    // **A wall is a jump, not a lean.** The band above excuses a cell whose design neighbour
    // stands a level away, because along a real step the two rasters cannot agree which side of
    // it a cell centre fell on. Comparing one neighbour against the cell alone cannot tell that
    // step from a *ramp*: on a 45° countersink wall the neighbour one cell in stands a whole cell
    // deeper and the one two cells in stands two, so every cell of the funnel's own wall was read
    // as a wall the maps could not compare — and material standing on that wall, the ring a bit
    // too narrow to reach leaves behind, went unchallenged at 0.15 mm cells and at 0.05 on a Ø4.0
    // mouth (t_bc4e91a7). A funnel's wall is a surface, not a discontinuity: the design holds it
    // across as many cells as it is wide, and what stands on it is material the drawing says must
    // come off.
    //
    // So the jump is measured against the **opposite** neighbour as well, where a straight lean
    // cancels: `|t(+n) + t(−n) − 2·mine| / 2` is zero on any uniform grade and half the step on a
    // real one. At the step's own height that reading is the same number the level test used —
    // a step of `h` still must exceed one cell — so nothing this band excused for being too fine
    // stops being excused; only a cell the design leans straight through is charged now. Where the
    // opposite neighbour is off the grid, out of the part, or air, there is no pair to cancel with
    // and the old single-neighbour reading stands.
    for at in 0..cells {
        if !short[at] {
            continue;
        }
        let (i, j) = (at % nx, at / nx);
        let mine = target.top[target_index(at)];
        let [cx, cy] = field.cell_centre(i, j);
        let mut unfair = target.pit_here(cx, cy);
        for dj in -2i64..=2 {
            for di in -2i64..=2 {
                if di == 0 && dj == 0 {
                    continue;
                }
                let (ni, nj) = (i as i64 + di, j as i64 + dj);
                if ni < 0 || nj < 0 || ni >= nx as i64 || nj >= ny as i64 {
                    continue;
                }
                let n = nj as usize * nx + ni as usize;
                let near = di.abs() <= 1 && dj.abs() <= 1;
                if !target.present[target_index(n)] {
                    // The part's silhouette, or the blank's margin round it: one cell in from it
                    // is where the profile passes, and half a cell either way is air to one map
                    // and material to the other.
                    unfair |= near;
                } else if mine.is_finite() {
                    let t = target.top[target_index(n)];
                    if t.is_finite() && (t - mine).abs() > step {
                        // A wall: the two maps cannot agree which level this cell is on. Two
                        // cells is the reach: each map places an edge to within the cell it
                        // samples, so along an internal step the disagreement is a band, and a
                        // band is not a rib the program left.
                        //
                        // Unless the design leans straight through this cell towards that
                        // neighbour and away from its opposite by the same amount: then the
                        // surface is a grade, and the standing material is this check's business.
                        let (oi, oj) = (i as i64 - di, j as i64 - dj);
                        let mirrored = if oi >= 0 && oj >= 0 && oi < nx as i64 && oj < ny as i64 {
                            let o = oj as usize * nx + oi as usize;
                            target.present[target_index(o)].then(|| target.top[target_index(o)])
                        } else {
                            None
                        };
                        let jump = match mirrored {
                            Some(s) if s.is_finite() => (t + s - 2.0 * mine).abs() * 0.5,
                            _ => (t - mine).abs(),
                        };
                        if jump > step {
                            unfair = true;
                        }
                    }
                } else if near && target.top[target_index(n)].is_finite() {
                    // A hole's rim: this cell is air to the design, its neighbour is material.
                    unfair = true;
                }
            }
        }
        if unfair {
            short[at] = false;
        }
    }
    // **The map around one point, on demand.** `SC_CAM_VERIFY_MAP="x,y,depth"` prints, on a small
    // grid round that point, how the design's own surface stands against `depth` (mm below the top
    // of the blank) as `level_room` reads it: `>` higher (need smaller), `=` on the level, `,`
    // lower. Asked of the check's own map and at its own cell, so an argument made from a
    // hand-written STL reader — which can be out by a whole level — is settled by the same numbers
    // the finding was made from. Diagnostics only; off unless asked.
    if let Some(spec) = std::env::var_os("SC_CAM_VERIFY_MAP") {
        let spec = spec.to_string_lossy().to_string();
        // Several points may be asked for in one run, `;`-separated (each `x,y,depth`): a set of
        // places that share a mechanism is one run, not one run each.
        for one in spec.split(';').filter(|s| !s.trim().is_empty()) {
        let nums: Vec<f64> = one.split(',').filter_map(|t| t.trim().parse().ok()).collect();
        if let (Some(px), Some(py), Some(depth)) = (nums.first().copied(), nums.get(1).copied(), nums.get(2).copied()) {
            let r = 16i64;
            let tol = f64::max(0.4 * cell_mm, 0.05);
            let ci = ((px + field.width / 2.0) / cw).round() as i64;
            let cj = ((py + field.height / 2.0) / ch).round() as i64;
            eprintln!("MAP around ({px:.2}, {py:.2}) cell ({ci}, {cj}) {cw:.4} x {ch:.4} mm, depth {depth:.3}, tol {tol:.3}");
            for j in (cj - r)..=(cj + r) {
                let mut row = String::new();
                for i in (ci - r)..=(ci + r) {
                    if i < 0 || j < 0 || (i as usize) >= nx || (j as usize) >= ny {
                        row.push('?');
                        continue;
                    }
                    let at = j as usize * nx + i as usize;
                    row.push(if !target.present[target_index(at)] {
                        ' '
                    } else if !need[at].is_finite() {
                        '*'
                    } else if need[at] < depth - tol {
                        '>'
                    } else if (need[at] - depth).abs() <= tol {
                        '='
                    } else {
                        ','
                    });
                }
                let _mark = if j == cj { "  <- here" } else { "" };
                eprintln!("MAP j {j:5}: {row}{_mark}");
            }
            eprintln!("MAP x from {:.3} to {:.3} mm", px - r as f64 * cw, px + r as f64 * cw);
            eprintln!("MAP y from {:.3} to {:.3} mm", py - r as f64 * ch, py + r as f64 * ch);
        }
        }
    }
    // **What a pass's own disc is credited with.** A cell is read at its centre and a pass at its
    // path, and the two samplings do not meet exactly: the ground a pass really entered is the
    // disc *plus* the corner of a cell whose centre fell just outside it — a corner stands up to
    // half the cell's diagonal further from the path than the centre does, so a pass can clip a
    // cell and leave its centre just beyond the cutter's edge. Reading that as untouched ground
    // charges a row for material its own sweep reached, and it is exactly how the E13g lid's side A
    // refused: a band along `plan-14-pocket`'s own region edge stood a hair past the cutter's edge
    // — no wider than the cell the check reads at — and the band is the cell quantisation, not a
    // pass that stopped short (t_e18f9e45).
    //
    // **And the linearisation's own error on top of it**, because the passes the check walks are
    // chords: a chord `c` long over a curve of radius `r` lies up to `c²/8r` inside the arc the
    // machine cuts, so the real sweep reaches that far past the modelled one. Only a move short
    // enough to be an arc's chord takes this credit — the plan breaks every arc into chords no
    // longer than [`super::cam::PATH_CHORD`], and a longer feed is a straight lead whose path has no
    // chord error at all. A straight move credited with an arc's sag would forgive a whole radius.
    //
    // Both numbers describe how the path is written and how the map is read. Neither is a threshold
    // chosen to pass a fixture: a place a stepover wide keeps its middle cells more than a cell
    // outside either allowance, and stays charged. Applied **cell by cell** and never per place, so
    // one marginal cell on a rim cannot excuse a place that is otherwise missed.
    let half_diagonal = ((cw * cw) + (ch * ch)).sqrt() / 2.0;
    // **What the excuse takes away, measured against what the check was about to say.** A place is a
    // connected run of [`MIN_MISSED_CELLS`] or more short cells (see the filter on `places_out`
    // below); the allowance is only worth a sentence when it breaks one of those runs, because that
    // is the only way it changes the answer an operator gets. So the pre-excuse mask is labelled
    // too, and the sentence sums the ground in runs that met the threshold before and do not meet it
    // after — the places this check would have named and does not.
    let before = short.clone();
    // Only the native 3-D cutter witness can excuse rotary stock.
    // A ramp's deepest endpoint does not sweep the entire XY chord.
    let excused = if covered.is_some() {
        vec![false; cells]
    } else {
        let mut excused = vec![false; cells];
        // The ground the standing cells live in: a move whose own reach cannot touch it owes
        // nothing here, and on a program with a million moves most of them are somewhere else.
        let (mut sx0, mut sy0, mut sx1, mut sy1) =
            (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for at in 0..cells {
            if !short[at] {
                continue;
            }
            let [x, y] = field.cell_centre(at % nx, at / nx);
            sx0 = sx0.min(x);
            sy0 = sy0.min(y);
            sx1 = sx1.max(x);
            sy1 = sy1.max(y);
        }
        for m in &program.moves {
            if m.rapid {
                continue;
            }
            let (dx, dy) = (m.to[0] - m.from[0], m.to[1] - m.from[1]);
            let chord = dx.hypot(dy);
            #[allow(clippy::cast_precision_loss)]
            let sag = if m.radius > 1e-9 && chord <= 1.25 * super::cam::PATH_CHORD {
                (chord * chord / (8.0 * m.radius)).min(m.radius)
            } else {
                0.0
            };
            let reach = m.radius + half_diagonal + sag;
            let (mx0, mx1) = (m.from[0].min(m.to[0]) - reach, m.from[0].max(m.to[0]) + reach);
            let (my0, my1) = (m.from[1].min(m.to[1]) - reach, m.from[1].max(m.to[1]) + reach);
            if mx1 < sx0 || mx0 > sx1 || my1 < sy0 || my0 > sy1 {
                continue;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let (i0, i1) = (
                (((mx0 + field.width / 2.0) / cw).floor()).max(0.0) as usize,
                (((mx1 + field.width / 2.0) / cw).ceil()).max(0.0) as usize,
            );
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let (j0, j1) = (
                (((my0 + field.height / 2.0) / ch).floor()).max(0.0) as usize,
                (((my1 + field.height / 2.0) / ch).ceil()).max(0.0) as usize,
            );
            let len2 = dx * dx + dy * dy;
            for j in j0..j1.min(ny) {
                #[allow(clippy::cast_precision_loss)]
                let y = -field.height / 2.0 + (j as f64 + 0.5) * ch;
                for i in i0..i1.min(nx) {
                    let at = j * nx + i;
                    if !short[at] || excused[at] {
                        continue;
                    }
                    if m.to[2].min(m.from[2]) > -need[at] + MISSED_TOL_MM {
                        continue;
                    }
                    #[allow(clippy::cast_precision_loss)]
                    let x = -field.width / 2.0 + (i as f64 + 0.5) * cw;
                    let t = if len2 > 1e-12 {
                        (((x - m.from[0]) * dx + (y - m.from[1]) * dy) / len2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    // The rim allowance accounts for a rasterised planar boundary.
                    // A spherical flank must actually reach the requested cell height.
                    if program.tools.get(m.slot).is_some_and(|tool| tool.tip == Tip::Ball) {
                        excused[at] = ball_reaches(m.from, m.to, m.radius, [x, y, -need[at] + MISSED_TOL_MM]);
                        continue;
                    }
                    let gap = (x - (m.from[0] + dx * t)).hypot(y - (m.from[1] + dy * t)) - m.radius;
                    if gap <= half_diagonal + sag {
                        excused[at] = true;
                    }
                }
            }
        }
        for at in 0..cells {
            if excused[at] {
                short[at] = false;
            }
        }
        excused
    };
    // **The operator's copy of what the allowance forgave**, in the same voice as the declines, and
    // only when it took an answer away: the ground in runs the unexcused read would have named as
    // missed material, how much of it, how high it stood, and why the check calls it swept. A rim
    // that never added up to a place says nothing — every program has one.
    let swept_note = {
        let (lost_of, lost, _) = components(&before, nx, ny);
        let mut named = vec![0usize; lost + 1];
        let mut kept = vec![0usize; lost + 1];
        let mut forgiven = vec![0usize; lost + 1];
        let mut highest = vec![0.0_f64; lost + 1];
        for at in 0..cells {
            if !before[at] {
                continue;
            }
            let p = lost_of[at] as usize;
            if p == 0 {
                continue;
            }
            named[p] += 1;
            if short[at] {
                kept[p] += 1;
            } else if excused[at] {
                forgiven[p] += 1;
                let stand = (field.end_at(at).min(need[at]) - field.depth[at]).max(0.0);
                if stand > highest[p] {
                    highest[p] = stand;
                }
            }
        }
        let broken: Vec<usize> = (1..=lost)
            .filter(|&p| named[p] >= MIN_MISSED_CELLS && kept[p] < MIN_MISSED_CELLS && forgiven[p] > 0)
            .collect();
        (!broken.is_empty()).then(|| {
            let cells_lost: usize = broken.iter().map(|&p| forgiven[p]).sum();
            #[allow(clippy::cast_precision_loss)]
            let area = cells_lost as f64 * cw * ch;
            let tallest = broken.iter().map(|&p| highest[p]).fold(0.0_f64, f64::max);
            let places = broken.len();
            let place = if places == 1 { "place" } else { "places" };
            format!(
                "{places} {place} this check would have named as missed material are credited to the rim of \
                 their own passes instead: {cells_lost} cells ({area:.2} mm²), standing at most {tallest:.2} mm \
                 high, lie within a cell's own half-diagonal ({half_diagonal:.3} mm) of a pass that swept them — \
                 nearer than a height map reading at {cw:.3} mm can tell from the cutter's edge"
            )
        })
    };
    let (region_of, _regions, region_cells) = components(&wanted, nx, ny);
    if let Some(covered) = covered {
        for (i, left) in short.iter_mut().enumerate() {
            if *left && covered(i, need[i]) { *left = false; }
        }
    }
    let (place_of, places, _) = components(&short, nx, ny);
    let missed_cells = short.iter().filter(|s| **s).count();
    if places == 0 {
        return (Vec::new(), 0, 0, swept_note);
    }
    // The worst cell of each place, and how many cells of its region are untouched.
    let mut floor_depths = vec![f64::NEG_INFINITY; places + 1];
    let mut found: Vec<Option<Missed>> = (0..=places).map(|_| None).collect();
    let mut region_short = vec![0usize; region_cells.len()];
    // How far the stock still stands above the design at one cell, mm — the quantity a place is
    // ranked by and named at. One expression for both uses, so the ranking and the naming cannot
    // come to disagree about what a cell holds.
    let standing_at = |at: usize| (field.end_at(at).min(need[at]) - field.depth[at]).max(0.0);
    for at in 0..cells {
        if !short[at] {
            continue;
        }
        let p = place_of[at] as usize;
        if let Some(z) = target.top.get(target_index(at)).filter(|z| z.is_finite()) {
            floor_depths[p] = floor_depths[p].max(-z);
        }
        let region = region_of[at] as usize;
        if region < region_short.len() {
            region_short[region] += 1;
        }
        let left = standing_at(at);
        // The width at the cell the finding will be reported at, taken over its own 3 × 3
        // neighbourhood: the single cell a place is worst at is often one cell in from its edge,
        // where the transform reads one cell even for a hole ten cells across, and a cutter that
        // fits the hole would then be judged against the hole's rim instead of the hole.
        let (wi, wj) = (at % nx, at / nx);
        let mut widest = half[at];
        for dj in -1i64..=1 {
            for di in -1i64..=1 {
                let (ni, nj) = (wi as i64 + di, wj as i64 + dj);
                if ni >= 0 && nj >= 0 && (ni as usize) < nx && (nj as usize) < ny {
                    widest = widest.max(half[nj as usize * nx + ni as usize]);
                }
            }
        }
        let wide = f64::from(widest) * cell_mm;
        let (ci, cj) = (at % nx, at / nx);
        let entry = &mut found[p];
        match entry {
            Some(m) => {
                m.cells += 1;
                m.corners = [m.corners[0].min(ci), m.corners[1].min(cj), m.corners[2].max(ci), m.corners[3].max(cj)];
                // The width is the widest passage anywhere in the place, not the cell it is
                // reported at: the question the cutter rule asks is whether *any* passage in this
                // material was wide enough for something in the rack, and the cell a place is
                // worst at is typically one in from its edge.
                m.half = m.half.max(wide);
                if left > m.worst {
                    m.worst = left;
                    m.at = at;
                }
            }
            None => {
                *entry = Some(Missed { worst: left, at, cells: 1, region, corners: [ci, cj, ci, cj], half: wide });
            }
        }
    }
    // **The cell a place is named by is chosen from the place's own cells, not from the order the
    // walk found them in.** The pass above keeps the deepest cell as it goes (the first of two
    // exactly equal, because it ascends); this one moves each place's coordinate to the
    // lowest-indexed cell that stands within [`PLACE_REP_MM`] of that depth. On a ridge — the shape
    // the cover lid's side B leaves in one channel — the cells beside the deepest stand a few
    // microns lower, and which of them is deepest is the simulation's own rounding; the operator
    // copies one coordinate out of the reply and into the next command, so it has to be the same
    // coordinate in the next check (`t_dae01654`). `worst` is left as it stands: what a finding
    // says is standing there is the place's deepest material, not the named cell's.
    let mut rep = vec![usize::MAX; places + 1];
    for at in 0..cells {
        if !short[at] {
            continue;
        }
        let p = place_of[at] as usize;
        if let Some(m) = found[p].as_ref() {
            if m.worst - standing_at(at) <= PLACE_REP_MM && at < rep[p] {
                rep[p] = at;
            }
        }
    }
    for (p, m) in found.iter_mut().enumerate() {
        if let Some(m) = m.as_mut() {
            if rep[p] != usize::MAX {
                m.at = rep[p];
            }
        }
    }
    let mut places_out: Vec<Missed> = found.into_iter().flatten().filter(|m| m.cells >= MIN_MISSED_CELLS).collect();
    let places_found = places_out.len();
    // **Worst first, then the largest: the deepest ridge is the one that scraps the part — and the
    // order is decided before the list is cut.** Cutting first kept whichever places the grid
    // happened to walk first: on a real job the reply held the shallow specks near the top of the
    // blank while the deep places an operator would fix were never named, and the doc sentence
    // above the sort was simply untrue of the list.
    places_out.sort_by(|a, b| b.worst.total_cmp(&a.worst).then(b.cells.cmp(&a.cells)));
    // **The whole list, for the operator who is asking why one place of two hundred was charged.**
    // With `SC_CAM_VERIFY_DEBUG` set nothing is cut and every place's reading is written to stderr.
    // Off by default, and it changes no number.
    let debug = std::env::var_os("SC_CAM_VERIFY_DEBUG").is_some();
    let keep = if debug { usize::MAX } else { limit };
    let cell_area = cw * ch;
    // The widest cutter in the program: the one a place has to be smaller than to be its own fillet.
    let max_radius = program.moves.iter().map(|m| m.radius).fold(0.0_f64, f64::max);
    let mut out = Vec::with_capacity(places_out.len());
    for m in places_out {
        let (i, j) = (m.at % nx, m.at / nx);
        let [x, y] = field.cell_centre(i, j);
        // The material standing here: its top is the surface the simulation left, and the design's
        // own surface is that much lower.
        let standing = -field.depth[m.at];
        let top = target.at(x, y);
        let region = m.region;
        let region_n = region_cells.get(region).copied().unwrap_or(m.cells).max(m.cells);
        let untouched = region_short.get(region).copied().unwrap_or(m.cells);
        #[allow(clippy::cast_precision_loss)]
        let share = 100.0 * untouched as f64 / region_n as f64;
        let (op, mover, reach, radius) = match nearest_pass(program, [x, y], need[m.at]) {
            Some((op, mover, reach, radius)) => (op, mover, Some(reach), radius),
            None => (0, 0, None, max_radius),
        };
        let op_id = program.ops.get(op).map_or_else(|| "?".to_string(), |o| o.id.clone());
        // **Does any row of this program cross this place at all?** `reach` is how far the
        // nearest qualifying move's cutter edge stopped short of the place's worst cell — the
        // move being the one whose own path comes nearest *and* goes as deep as the design asks.
        // A cutter edge past the cell's own width did not sweep this cell, and a program with no
        // move down there at all certainly did not: either way **no operation covers this place**,
        // and naming the row that happens to pass nearest is naming a row that never crosses it.
        //
        // That distinction is the whole of this card on the cover lid's side-A program: the six
        // Ø6.6 countersink mouths on face 6795 are refused by `cam.plan` as tapered walls (the
        // refusals are in `setup.skipped`), the release cut `plan-8-contour` passes 2.96 mm away
        // from each of them, and the check charged the release cut for material no row of the
        // program was ever meant to touch. Blame and blameworthiness are the same sentence here.
        let uncovered = reach.is_none_or(|r| r > cell_mm);
        // A place no larger than twice the cutter's radius squared, whose nearest pass stopped less than
        // the corner shadow short of it, is the fillet a round cutter leaves in an internal corner.
        // It is real material, but no path with this cutter could have taken it: advice, not a refusal.
        let fillet = reach.is_some_and(|r| r <= FILLET_SHADOW * radius)
            && m.cells as f64 * cell_area <= FILLET_AREA * radius * radius;
        // **Material no cutter in this job could have taken, and material thinner than the map
        // can resolve.** Two things a place can be that this check must not hold the post for:
        //
        // * **Deeper than the flute that fits.** A hole can only be cut by a cutter that fits down
        //   it, and a cutter that fits is only as long as its flutes. The E13g rack's Ø2.5 mm drill
        //   has 12 mm of flute and the part's corner holes are 14.50 mm deep, so `cam.plan` refuses
        //   that drill rather than leave the floor high. Re-pathing cannot fix it — a longer cutter
        //   can — so it is a warning that names the depth to beat.
        // * **Thinner than the grid.** A place one or two cells wide is the cell grid, not the
        //   part: the design's tessellation and the cutter's sweep each place an edge to within the
        //   cell they are sampled on, so along an internal step the two can disagree by a band two
        //   cells wide. That band is not evidence about the program and is not reported at all;
        //   the ring a wider stepover leaves is eight cells across on the same grid and stays a
        //   failure, which is the difference between the map's edge and a rib the program left.
        let mut fit_flute = f64::NEG_INFINITY;
        let mut fit_unknown = false;
        for t in &program.tools {
            if t.radius <= m.half + cell_mm {
                match t.flute_length {
                    Some(f) => fit_flute = fit_flute.max(f),
                    None => fit_unknown = true,
                }
            }
        }
        let deep = fit_flute.is_finite() && !fit_unknown && need[m.at] > fit_flute + MISSED_TOL_MM;
        // **Could the narrowest cutter in this job have entered it at all?** This is the same
        // question `cam.plan` asks when it skips a level ("nothing in the rack can clear it: T1 is
        // wider than the level's 1.25 mm half-width"), asked of the material the simulation left
        // instead of the face: the place's own widest bulge against the narrowest disc on the rack.
        // The E13g carve-up's 2 mm levels are the case that matters — with Ø3.17 mounted and
        // nothing narrower, no stepover, finishing pass or extra operation along the same slot can
        // take it, so a red post is a light no re-path can clear. The two answers agree because
        // they are the same measurement; the operator gets the width, the cutter and the fix.
        // The plan's own record of this level, when the planner declined it: the material standing
        // here is then the trade the job was planned around, not a fresh discovery at post time.
        //
        // Several skips can share this depth — a part that repeats one countersink writes six
        // identical refusals — so the depth alone does not name one: the pick falls to the skip
        // whose own loop footprint holds the place, and says so when none does (t_c271aceb).
        // **The floor this material stands on**, mm below the blank's top: the deepest design surface
        // under the place. A level refusal is written at the level's own floor (`depth_mm`), and the
        // material over that floor can stand millimetres above it wherever a step or a shelf holds
        // it — the cover lid's lip beside the shelf at 1.870 mm — so a join on the standing
        // material's top can miss the refusal that describes it. Trying the floor when the material
        // join names nothing is the same measurement the plan made, read at the depth the plan wrote
        // down (t_44c24d0d).
        let floor_depth = floor_depths[place_of[m.at] as usize];
        let by_material = declined_at(declined, need[m.at], x, y, cell_mm);
        let declined_pick = match by_material {
            Some(DeclinedPick::Row(_)) => by_material,
            _ => match declined_at(declined, floor_depth, x, y, cell_mm) {
                Some(DeclinedPick::Row(d)) => Some(DeclinedPick::Row(d)),
                _ => by_material,
            },
        };
        let declined_here = declined_pick.as_ref().map(DeclinedPick::row);
        let narrowest = program
            .tools
            .iter()
            // **A drill is not a cutter that can clear a floor.** It removes material under its
            // point and nothing beside it, so a passage narrower than every *mill* on the rack is
            // material no pass of this program could take however narrow the drill mounted in T3
            // is; counting the drill as the narrowest cutter said the opposite and charged the
            // place as a region nobody covered. What the operator is offered instead is the width
            // of the passage and the narrowest mill that would enter it, which is the number a
            // cutter change is bought against.
            .filter(|t| t.tip != Tip::Drill)
            .map(|t| (t.radius, t.number))
            .fold(None::<(f64, i64)>, |acc, (r, n)| match acc {
                Some((best, _)) if best <= r => acc,
                _ => Some((r, n)),
            });
        // How wide the flat this material stands on is, what bounds it, and whether the narrowest
        // cutter mounted can stand in it. Half a cell is the ray measure's own rounding, nothing
        // more: a disc fits a passage exactly when half the passage is its radius.
        let room = level_room(&need, nx, ny, cw, ch, m.at, need[m.at], cell_mm);
        // The width the operator is told: the flat's own width across its narrow direction. The
        // half-cell below is the ray measure's own rounding, and is not shown.
        let passage = 2.0 * room.half;
        let (mut narrow, mut narrow_dia, mut narrow_number) = (false, 0.0_f64, 0_i64);
        if let Some((nr, nnum)) = narrowest {
            // A hole through the part is not a narrow level: the material filling it is a plug a
            // longer cutter takes (`deep`'s business), and calling it a passage would hide that.
            // A **passage**: narrower than it is deep, and walled in on both sides by ground the
            // design keeps. A shallow strip can be shaved from above by any cutter — the pass goes
            // over it and the disc only has to fit where it can stand, which is anywhere above
            // stock it is already clearing — so a 0.5 mm skin left on a pocket floor stays a
            // region nothing covered, a failure. A slot deeper than it is wide can only be entered
            // lengthwise, and a disc wider than the slot never gets in: its own body would cut the
            // walls that make the passage a passage.
            //
            // **Two things bound this, and the plan is not one of them.** The material standing on
            // a level the plan declined outright is quoted as that decision — the operator's known
            // trade, with the plan's words for it. Since `cam.plan` also records a level it only
            // partly cleared, the list may hold a row for that very level; whether a place here
            // joins it is a matter of depth (the skip is written at the level's floor, and a
            // passage's material can stand above it by more than the join's 0.30 mm), so the wording
            // changes and nothing else does. Either way the authority is the same physical fact: no
            // disc this rack holds fits the passage. What this reads is the design's own room and
            // the narrowest cutter mounted, both of which are facts about the part and the rack
            // rather than about the paperwork, and it names them in the finding. Ground the design
            // does *not* wall in — a slope, the foot of a wall, a ridge between two passes — fails
            // `room.walled`, because a cutter reaches that material from the open side and a
            // re-path can take it.
            if !deep && top.is_finite() && nr > 0.0 && room.walled {
                narrow = room.half + 0.5 * cell_mm < nr;
                narrow_dia = 2.0 * nr;
                narrow_number = nnum;
            }
        }
        // **A passage the plan declined by name.** The `narrow` reading above asks the height map
        // whether the material is *walled* on both sides, because unwalled ground can be shaved
        // from above and a re-path can take it. That test is right about slopes and wrong about a
        // passage the planner already measured: `cam.plan`'s own `level` skip says the rack cannot
        // clear it, and the same width is measured again here. Two independent readings — the
        // plan's, at the level's floor, and the check's, at the material's own ground — so the
        // place is the operator's accepted trade and a warning, with both sentences quoted.
        //
        // The join is deliberately narrow: only a `level` skip (a `feature` skip about a hole or an
        // outline says nothing about this ground), and only when the narrowest mill's disc cannot be
        // placed in the passage (`room.half + 0.5 cell < r`, the same arithmetic `narrow` uses). A
        // skip whose depth happens to line up with material a narrower mill *could* take stays a
        // failure, because then the plan's words are not the whole story.
        let (mut declined_passage, mut declined_words) = (false, String::new());
        // The narrowest **mill** on the program, without the place-width gate the `narrow` reading
        // uses: `narrowest` above only considers cutters narrower than the place's own widest bulge,
        // which is the right filter for judging a re-path of this one place. For a passage the plan
        // already measured, the rack question is simply "what is the narrowest mill mounted?", and
        // the job's own words supply the rest.
        let narrowest_mill = program
            .tools
            .iter()
            .filter(|t| t.tip != Tip::Drill)
            .map(|t| (t.radius, t.number))
            .fold(None::<(f64, i64)>, |acc, (r, n)| match acc {
                Some((best, _)) if best <= r => acc,
                _ => Some((r, n)),
            });
        if !narrow
            && !deep
            && top.is_finite()
            && let Some(d) = declined_here.filter(|d| d.kind == "level")
            && let Some((nr, nnum)) = narrowest_mill
            && nr > 0.0
            && room.half + 0.5 * cell_mm < nr
        {
            declined_passage = true;
            narrow_dia = 2.0 * nr;
            narrow_number = nnum;
            declined_words = d.why.clone();
        }
        // **A hole through the part whose column no cutter in the job fits.**
        //
        // A hole is not a narrow *level*: the material filling it is a plug, and a cutter long
        // enough takes it (`deep`'s business). That is only true of a cutter that fits the hole.
        // The E13g lid's remaining place is a Ø2.2 mm opening with 2.70 mm of stock still standing
        // in it, and the narrowest cutter the job mounts is the Ø2.5 mm drill in T3: nothing on the
        // rack enters that column, so no re-path and no longer flute can take it, and charging it as
        // a region nobody covered sends the operator looking for a pass that cannot exist. The
        // width, the cutter that would do it and the hole in the design are the whole answer.
        let (mut tight, mut tight_dia, mut tight_number) = (false, 0.0_f64, 0_i64);
        if !top.is_finite() && !deep && passage.is_finite() && passage > 0.0 {
            let any_narrowest = program
                .tools
                .iter()
                .map(|t| (t.radius, t.number))
                .fold(None::<(f64, i64)>, |acc, (r, n)| match acc {
                    Some((best, _)) if best <= r => acc,
                    _ => Some((r, n)),
                });
            if let Some((nr, nnum)) = any_narrowest
                && nr > 0.0
                && passage + MISSED_TOL_MM < 2.0 * nr
            {
                tight = true;
                tight_dia = 2.0 * nr;
                tight_number = nnum;
            }
        }
        // **The place no row reaches is reported as the plan's own refusal.** Every classification
        // above answers a question about a row — its cutter, its flute, its allowance — so they
        // keep precedence: a hole no drill fits, a fillet a radius leaves, a passage the plan
        // named are all still read as they were, warning and all. What is left is a place the
        // program simply never crosses, and for that place the plan's skip list is the only
        // truthful authority there is: `cam.plan` refused the region (a tapered mouth, a face it
        // could not read) and `setup.skipped` carries its words. Quoting them is the difference
        // between advice the operator already followed and a fresh accusation.
        //
        // Severity is left to the classification below: a place the plan refused as a **level** is
        // the operator's accepted trade and reads as a warning, while a refusal about a hole, a
        // mouth or an outline keeps the severity it earns (see `plan_refused_level`).
        let uncovered_here = uncovered && !deep && !fillet && !narrow && !declined_passage && !tight;
        let refused_here = if uncovered_here { declined_here } else { None };
        // **A place the plan refused by name as a level is the operator's own trade, not a row's
        // omission.** `cam.plan` writes a `level` skip when no cutter in the rack can enter the
        // material, quoting the width and the narrowest mill (t_44c24d0d); the row that passes
        // nearest is a bystander, and blaming it asks for another pass that cannot exist. So the
        // place still stands, is still listed (and `SC_CAM_VERIFY_DEBUG` prints every one), and is
        // reported as a **warning** with the plan's own words — the pass an operator must buy a
        // cutter for, not a program that shipped short. Only a `level` skip carries this reading: a
        // `feature` skip is about a hole or an outline, and material beside one is a different
        // question (it keeps the severity it earns).
        let plan_refused_level = refused_here.is_some_and(|d| d.kind == "level")
            && (declared_narrow(refused_here, narrowest_mill)
                || !narrowest_mill.is_some_and(|(nr, _)| nr > 0.0 && disc_runs_the_place(&half, &place_of, place_of[m.at], nx, ny, cell_mm, nr)));
        // The sentence has to say which of the two mistakes this is — a region nobody cut, or a
        // stepover that left a ridge between passes — because the fix is different.
        let where_from = if uncovered_here {
            match reach {
                None => "No cutting move in this program goes as deep as the design asks here: nothing in this program was ever going to take it off".to_string(),
                Some(reach) => format!(
                    "The nearest cutting pass of this program stops {reach:.2} mm short of its edge: no operation covers this place"
                ),
            }
        } else {
            match reach {
                None => format!(
                    "No cutting move in `{op_id}` or any other operation reaches that depth: nothing in this program was ever going to take it off"
                ),
                Some(reach) if reach <= cw.max(ch) => format!(
                    "The nearest pass of `{op_id}` runs {reach:.2} mm from its edge: this is material left between passes"
                ),
                Some(reach) => format!(
                    "The nearest pass of `{op_id}` stops {reach:.2} mm short of it: no operation covers this part of the region"
                ),
            }
        };
        let what = if top.is_finite() {
            format!(
                "the stock stands up to {:.2} mm above the part's own surface here — at its deepest the part is at z = {top:.2} mm and the material is at z = {standing:.2} mm — and {share:.0}% of the {:.1} mm² region it belongs to is untouched",
                m.worst,
                region_n as f64 * cell_area
            )
        } else {
            format!(
                "the design has no material here at all — a hole through the part down to z = {:.2} mm, its own underside at the hole's rim — but {:.2} mm of stock is still standing over it, and {share:.0}% of the {:.1} mm² region it belongs to is untouched",
                -need[m.at],
                m.worst,
                region_n as f64 * cell_area
            )
        };
        // **Was this place roughed and never finished?** If the nearest pass is a roughing pass
        // that was planned to leave stock standing, this material is not a region nobody covered:
        // it is the allowance the sequence never took off, and the fix is the finishing pass.
        let allowance = program.ops.get(op).map_or(0.0, |o| o.stock_to_leave);
        // A row's allowance only explains a place that row actually crosses: the nearest pass of an
        // uncovered place is a bystander, and its stock-to-leave is not this material's story.
        let unfinished = !fillet && !narrow && !uncovered_here && allowance > MISSED_TOL_MM;
        // What the plan's list says about this place, when it says anything: a level `cam.plan`
        // declined is quoted as the operator's own decision, and a passage the plan never named is
        // this check's reading of the design against the rack.
        let plan_said = declined_here.map_or_else(
            || {
                "`cam.plan` never named this place — a level it cleared left this passage standing — but it is the rack's own limit: a cutter wide enough to hold this floor is wide enough to cut the walls that make it a passage".to_string()
            },
            |d| format!("`cam.plan` said the same when the job was planned: {}", d.why),
        );
        let fix = if let Some(d) = refused_here {
            // The operator already planned this region and the plan refused it — the advice has to
            // start from that, not from "add an operation" a second time.
            let label = if d.label.is_empty() { "the plan's own refusal".to_string() } else { quoted_label(d) };
            format!(
                "leave it: the region this place sits in was refused when the job was planned — {label} — so no pass of this program was ever meant to cross it. Cut it with the cutter the refusal describes, or accept this place at post time"
            )
        } else if uncovered_here {
            format!(
                "give this region an operation that clears it: no pass of this program crosses this place at the depth the design asks — add the operation that was meant to take this area down to the part's own surface, or extend a row over the region"
            )
        } else if deep {
            format!(
                "mount a cutter with more than {:.2} mm of flute that still fits this hole, or take this depth off from the other side in a second setup",
                need[m.at]
            )
        } else if fillet {
            format!(
                "leave it: a Ø{:.2} mm cutter cannot square an internal corner, so this material is what its radius leaves — cut this place with a smaller cutter, or give the design a corner radius this one can reach",
                radius * 2.0
            )
        } else if narrow {
            format!(
                "mount a cutter narrower than Ø{:.2} mm to take it (it stands {:.2} mm deep, so the cutter that enters it needs that much flute), or open the passage in the design to at least Ø{:.2} mm; no re-path of this program can take it — {plan_said}",
                passage,
                need[m.at],
                narrow_dia
            )
        } else if declined_passage {
            format!(
                "leave it: this passage was declined when the job was planned, and no mill in the rack fits it — mount a mill narrower than Ø{passage:.2} mm to take what stands (it is {:.2} mm deep, so the cutter needs that much flute), or open the passage in the design to at least Ø{narrow_dia:.2} mm",
                need[m.at]
            )
        } else if tight {
            format!(
                "mount a cutter under Ø{passage:.2} mm — a drill this column's size — to clear it, or open the hole in the design to Ø{tight_dia:.2} mm; no re-path of this program can enter the column at all, because nothing on the rack fits it"
            )
        } else if unfinished {
            format!(
                "finish the wall `{op_id}` roughed: it was planned to leave {allowance:.2} mm standing on it for a finishing pass, and no operation after it comes back to take that off — add the finishing pass (a smaller or ball-nose cutter), or cut `{op_id}` to size with `stock_to_leave: 0`"
            )
        } else {
            match reach {
                Some(reach) if reach <= cw.max(ch) => format!(
                    "close the step between passes over this region: a stepover wider than the cutter leaves a ridge between passes — cut `{op_id}` at a stepover no wider than the cutter's own diameter, or add a finishing pass over the floor"
                ),
                _ => format!(
                    "give this region an operation that clears it: extend the region `{op_id}` was given, or add the operation that was meant to take this area down to the part's own surface"
                ),
            }
        };
        let why = if let Some(d) = refused_here {
            let label = if d.label.is_empty() { "an unnamed entry".to_string() } else { quoted_label(d) };
            format!(
                "{what}. {where_from}. `cam.plan` refused the region this place sits in when the job was planned, and `setup.skipped` carries that refusal as {label}: {}",
                d.why
            )
        } else if deep {
            format!(
                "{what}. {where_from}. The material is {:.2} mm below the top of the blank and the longest cutter in this job that fits this hole has {:.2} mm of flute, so nothing in this program can bottom it",
                need[m.at],
                fit_flute
            )
        } else if fillet {
            format!(
                "{what}. {where_from}. This is the fillet a Ø{:.2} mm cutter leaves in a corner of the region: its own radius cannot reach it, so no path with this cutter could have taken it",
                radius * 2.0
            )
        } else if narrow {
            format!(
                "{what}. {where_from}. No cutter in this job is narrow enough to enter it: the passage is {:.2} mm across where this material stands, and its disc must fit inside the material that has to come off — T{narrow_number} (Ø{narrow_dia:.2} mm) is the narrowest mill mounted, and a drill removes only under its point, so it cannot clear a passage's floor. No path with this rack could have taken this material. {plan_said}",
                passage
            )
        } else if declined_passage {
            format!(
                "{what}. {where_from}. `cam.plan` named this passage when the job was planned, in these words: {declined_words}. The passage is {passage:.2} mm across where this material stands and the narrowest mill mounted is T{narrow_number} (Ø{narrow_dia:.2} mm), whose disc cannot be placed in it: no re-path of this program can take this material, so it is the trade the plan declared"
            )
        } else if tight {
            format!(
                "{what}. {where_from}. The column is {passage:.2} mm across and the narrowest cutter this job mounts is T{tight_number} (Ø{tight_dia:.2} mm), so no drill and no mill fits it: the material standing there is a plug the rack cannot take, however the passes are ordered"
            )
        } else if unfinished {
            format!(
                "{what}. {where_from}. The nearest pass, `{op_id}`, was planned to leave {allowance:.2} mm standing on the wall for a finishing pass, and this material is that allowance still there: the sequence stopped after the rough"
            )
        } else {
            format!("{what}. {where_from}")
        };
        let [i0, j0, i1, j1] = m.corners;
        if debug {
            // **What the design's own surface does over this place.** A place cut short on a
            // *flat* has one depth under it and a re-path can take the rest; a place on a
            // descending relief has a range of depths, and no constant-Z pass can match a slope.
            // The two look alike in the finding, so the reading is printed beside it: the span of
            // `need` over the place's own cells, and the share of them on its own level.
            let home = place_of[m.at];
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let mut cells_here = 0usize;
            let mut level_here = 0usize;
            let tol = f64::max(0.4 * cell_mm, 0.05);
            for jj in j0..=j1 {
                for ii in i0..=i1 {
                    let at = jj * nx + ii;
                    let d = need[at];
                    if !d.is_finite() || place_of[at] != home {
                        continue;
                    }
                    cells_here += 1;
                    lo = lo.min(d);
                    hi = hi.max(d);
                    if (d - need[m.at]).abs() <= tol {
                        level_here += 1;
                    }
                }
            }
            let span = if cells_here == 0 { f64::NAN } else { hi - lo };
            #[allow(clippy::cast_precision_loss)]
            let flat_share = if cells_here == 0 { f64::NAN } else { level_here as f64 / cells_here as f64 };
            #[allow(clippy::cast_precision_loss)]
            let narrowest_r = narrowest.map_or(f64::NAN, |(r, _)| r);
            eprintln!(
                "SC_CAM_VERIFY place at ({x:.3}, {y:.3}) z={standing:.3} need={:.3} cells={} widest_half={:.3} room_half={:.3} room_walled={} passage={:.3} narrowest_r={narrowest_r:.3} narrow={} declined_passage={declined_passage} tight={tight} deep={deep} fillet={fillet} unfinished={unfinished} design=[{lo:.3},{hi:.3}] span={span:.3} flat={flat_share:.2} sev={sev} op={op_id} reach={reach:?}",
                need[m.at],
                m.cells,
                m.half,
                room.half,
                room.walled,
                passage,
                narrow,
                sev = if fillet || deep || narrow || declined_passage || tight { "warning" } else { "failure" },
            );
        }
        // The box's outer edge, not its centre line: a place one cell across is that cell, and a
        // viewport that drew cell centres would leave a gap at every rim.
        let [x0, y0] = field.cell_centre(i0, j0);
        let [x1, y1] = field.cell_centre(i1, j1);
        // **The place's own ground, run by run.** The box above is what a viewport draws; this is
        // what a pass must cut. A crescent's box holds its hollow and the walls beside it, so a row
        // planned from the box would cut ground the design keeps.
        let home = place_of[m.at];
        let mut parts: Vec<[f64; 4]> = Vec::new();
        for jj in j0..=j1 {
            let mut run: Option<usize> = None;
            for ii in i0..=i1 {
                let inside = place_of[jj * nx + ii] == home;
                match (inside, run) {
                    (true, None) => run = Some(ii),
                    (false, Some(from)) => {
                        let [xa, ya] = field.cell_centre(from, jj);
                        let [xb, yb] = field.cell_centre(ii - 1, jj);
                        parts.push([xa - cw / 2.0, ya - ch / 2.0, xb + cw / 2.0, yb + ch / 2.0]);
                        run = None;
                    }
                    _ => {}
                }
            }
            if let Some(from) = run {
                let [xa, ya] = field.cell_centre(from, jj);
                let [xb, yb] = field.cell_centre(i1, jj);
                parts.push([xa - cw / 2.0, ya - ch / 2.0, xb + cw / 2.0, yb + ch / 2.0]);
            }
        }
        out.push(UncutPlace {
            at: [x, y, standing],
            into_mm: m.worst,
            cells: m.cells,
            cell_mm: cw.max(ch),
            bounds: [x0 - cw / 2.0, y0 - ch / 2.0, x1 + cw / 2.0, y1 + ch / 2.0],
            parts,
            floor_mm: need[m.at],
            severity: if fillet || deep || narrow || declined_passage || tight || plan_refused_level { "warning" } else { "failure" },
            op,
            op_id,
            // **Who the finding blames.** Normal places name the nearest row; a place no row
            // crosses names the plan's own refusal of the region (or nothing at all when the plan
            // never named it), because there is no operation here to point at.
            op_label: uncovered_here.then(|| refused_here.map_or_else(String::new, |d| d.label.clone())),
            mover,
            // The place is named by the pass that should have taken it, so the line is that
            // move's: the operator jumps to the pass that stopped short, which is the one to
            // extend.
            line: program.moves.get(mover).map_or(0, |v| v.line),
            why,
            fix,
        });
    }
    // **Severity is only known once a place has been read, so it is the last thing the list is cut
    // on.** Every place above was classified; this is where the cut happens, and a failure is never
    // dropped for a warning — a warning can stand deeper than a failure (a plug no cutter fits, a
    // fillet in a deep corner), so depth alone would spend the list on advice and hide the work.
    // `sort_by_key` is stable, so the worst-first order survives inside each group.
    out.sort_by_key(|place| place.severity != "failure");
    out.truncate(keep);
    (out, missed_cells, places_found, swept_note)
}

/// **How wide the level the material stands on is, in the place where it stands, and whether the
/// ground that bounds it is the part.**
///
/// A pocket's passes travel the flat a level presents: the cells whose design surface is the same
/// height as the one the leftover's own floor is at. The cutter's disc has to fit inside that
/// flat to reach the material beside it — which is the same question `cam.plan` asks of a face
/// ("T1 is wider than the level's 1.01 mm half-width") before it declines it. Measuring the level
/// rather than the leftover is what tells a **slot nothing can enter** from a **ridge between two
/// passes**: a ridge is thin too, but the flat it sits on is as wide as the pocket.
///
/// The width alone does not settle it. Material left standing on a **slope** — a dome's flank, a
/// drafted wall, a ruled transition between two levels — also sits on a "level" one cell wide,
/// because a height map can only hold a few tenths of a millimetre of rise inside one cell; but a
/// cutter reaches that material from the open side, which is why a stepper of a smaller tool can
/// take it. A **passage walled in on both sides by ground the design keeps** cannot be entered at
/// all: the cutter's own body would cut the walls. So the room is read off the level *and*
/// its two ends are looked at, and `walled` is true only when the narrow direction of the flat is
/// bounded by cells that stand **higher** than the level on both sides. One side higher and the
/// other lower is a slope or the foot of a wall, and material there is the program's.
///
/// Returned as half the width of the flat, mm — measured **across** it, so it does not matter
/// which cell of the flat the place's own worst cell landed on (a place on a flat has several
/// cells at the same height and the one it names can be either rim) — and the wall reading of the
/// place's narrow direction.
#[derive(Debug, Clone, Copy)]
struct LevelRoom {
    /// Half the width of the level under the place, mm.
    half: f64,
    /// Whether the two cells that end the level's narrow direction both stand higher than it —
    /// the part's own ground on both sides, so no disc wide enough to hold this floor fits.
    walled: bool,
}

#[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn level_room(need: &[f64], nx: usize, ny: usize, cw: f64, ch: f64, at: usize, depth: f64, cell_mm: f64) -> LevelRoom {
    let (i0, j0) = ((at % nx) as i64, (at / nx) as i64);
    let inside = |i: i64, j: i64| i >= 0 && j >= 0 && (i as usize) < nx && (j as usize) < ny;
    // The same flat, allowing for the tessellation settling a hair either side of it: a level's own
    // cells differ by less than a cell's worth of surface, a step differs by millimetres.
    let tol = f64::max(0.4 * cell_mm, 0.05);
    let level = |i: i64, j: i64| (need[j as usize * nx + i as usize] - depth).abs() <= tol;
    // Far enough to tell a slot from a pocket: past a few millimetres the flat is the region, and
    // the exact number stops mattering.
    let steps = i64::max(2, (6.0 / cell_mm.min(1.0)).ceil() as i64);
    // One ray: how many cells of this level it crossed before it stopped, and — when it stopped
    // inside the map — how the cell that ended it stands against this level. `need` is depth below
    // the top of the blank, so a cell that stands *higher* than this level holds a *smaller*
    // number.
    let ray = |ux: i64, uy: i64| -> (i64, Option<bool>) {
        let mut k = 1i64;
        while k <= steps {
            let (ni, nj) = (i0 + ux * k, j0 + uy * k);
            if !inside(ni, nj) || !level(ni, nj) {
                break;
            }
            k += 1;
        }
        let ends_higher = if inside(i0 + ux * k, j0 + uy * k) {
            let t = need[(j0 + uy * k) as usize * nx + (i0 + ux * k) as usize];
            Some(t < depth - tol)
        } else {
            None
        };
        (k, ends_higher)
    };
    // **The width across the flat, from wherever the cell sits in it.** Both directions along an
    // axis are walked and added, so a place whose worst cell landed on the rim of its own flat
    // measures the same width as one in the middle — measuring from the cell alone under-counted a
    // 1.2 mm channel by a cell and called a 3 mm passage a 2 mm one. Each ray stops at the first
    // cell that is not on this level, so `k − 1` cells of the level lie between here and it, and
    // the count along the axis is both sides plus this cell.
    let mut half = f64::INFINITY;
    let mut walled = false;
    // The width is read along the axes: a ray aimed diagonally leaves a straight-either-way
    // channel sooner than the channel is wide, which would understate the passage the operator is
    // told about. The diagonals are still worth asking about the *walls*: a groove at 45° is
    // bounded by the part across one of them.
    for (ux, uy) in [(1i64, 0i64), (0, 1), (1, 1), (1, -1)] {
        let (out, up_out) = ray(ux, uy);
        let (back, up_back) = ray(-ux, -uy);
        let step = (ux as f64 * cw).hypot(uy as f64 * ch);
        if ux == 0 || uy == 0 {
            half = half.min((out + back - 1) as f64 * step / 2.0);
        }
        // **Is the flat's narrow direction a passage between the part's own ground?** A groove
        // running north–south is walled east and west, and one at 45° is walled across one of the
        // diagonals. Both ends have to stand higher: a slope has one end up and the other down, and
        // a pass along the foot of a wall has open ground on one side.
        walled |= up_out == Some(true) && up_back == Some(true);
    }
    LevelRoom { half, walled }
}

/// The operation whose own path comes nearest to `(x, y)` **and reaches `need` mm below the stock
/// top**, with that move's index and how far its cutter's edge stopped short, mm.
///
/// The depth filter is what keeps the facing pass from being blamed for a pocket floor 6 mm below
/// it: a pass that never went as deep as the design wants at a cell is not the pass that should
/// have finished it. `None` is a cell no move in the program was ever going to clear.
#[allow(clippy::cast_precision_loss)]
fn nearest_pass(program: &Program, [x, y]: [f64; 2], need: f64) -> Option<(usize, usize, f64, f64)> {
    let mut best: Option<(usize, usize, f64, f64)> = None;
    for m in &program.moves {
        if m.rapid || m.to[2].min(m.from[2]) > -need + MISSED_TOL_MM {
            continue;
        }
        let (dx, dy) = (m.to[0] - m.from[0], m.to[1] - m.from[1]);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 1e-12 { (((x - m.from[0]) * dx + (y - m.from[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
        let px = m.from[0] + dx * t;
        let py = m.from[1] + dy * t;
        let reach = (x - px).hypot(y - py) - m.radius;
        if best.is_none_or(|(_, _, b, _)| reach < b) {
            best = Some((m.op, m.index, reach, m.radius));
        }
    }
    best
}

/// Label the 4-connected runs of `mask`, row-major: 0 is not in a run, and the regions are 1..=N.
///
/// Returns the label of every cell, how many regions there are, and the cells in each (index 0 is
/// unused). Iterative, because a 1.5 million-cell region would overflow a recursive walk's stack.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn components(mask: &[bool], nx: usize, ny: usize) -> (Vec<u32>, usize, Vec<usize>) {
    let cells = nx * ny;
    let mut label = vec![0u32; cells];
    let mut counts: Vec<usize> = vec![0];
    let mut stack: Vec<usize> = Vec::new();
    let mut next = 0u32;
    for start in 0..cells.min(mask.len()) {
        if !mask[start] || label[start] != 0 {
            continue;
        }
        next += 1;
        let mut n = 0usize;
        label[start] = next;
        stack.push(start);
        while let Some(at) = stack.pop() {
            n += 1;
            let (i, j) = (at % nx, at / nx);
            let visit = |k: usize, label: &mut Vec<u32>, stack: &mut Vec<usize>| {
                if mask[k] && label[k] == 0 {
                    label[k] = next;
                    stack.push(k);
                }
            };
            if i > 0 {
                visit(at - 1, &mut label, &mut stack);
            }
            if i + 1 < nx {
                visit(at + 1, &mut label, &mut stack);
            }
            if j > 0 {
                visit(at - nx, &mut label, &mut stack);
            }
            if j + 1 < ny {
                visit(at + nx, &mut label, &mut stack);
            }
        }
        counts.push(n);
    }
    (label, next as usize, counts)
}

/// One place a through-feature the design opens is **not** open: the wafer of material the two
/// setups' cuts failed to meet across.
///
/// A height field can only show one side at a time, so neither setup's own check can see this: side
/// A reads the module as "material ends where my cut stopped, all good below me", side B reads the
/// same column the same way from the other end, and both verdicts are `OK` on a part that is two
/// blind pockets 0.2 mm apart. The wafer lives between the two fields, so it is read off the **carried
/// stock** — the second setup's field starts on the block side A left, so a column's material runs
/// from `depth` (what B has cut) to `end` (where A stopped), and anything left in between is the
/// part that should not be there.
#[derive(Clone, Debug)]
pub struct Wafer {
    /// The wafer's worst (thickest) cell, `[x, y]` mm in setup B's own stock frame.
    pub at: [f64; 2],
    /// How far below setup B's top that cell's material **ends**, mm — the wafer's far face, which
    /// is the upper of the two faces when the index is turned back into the stock frame.
    pub far_mm: f64,
    /// How thick the material the two sides left between them is, mm at the worst cell.
    pub thickness_mm: f64,
    /// The cells of the field in this place.
    pub cells: usize,
    /// The place's footprint on the grid, `[min x, min y, max x, max y]` mm in setup B's frame.
    pub bounds: [f64; 4],
}

/// **Do the two sides meet?** Every cell the design leaves open through the part, measured on the
/// second setup's carried stock: the material between the first setup's cut and the second's is a
/// wafer, and a part with one in it is scrap.
///
/// `field` is setup B's simulation **on its carried stock** (`StockModel::field_on`'s field, swept by
/// B's program), so `field.end` is where side A's cut left the material and `field.depth` is what
/// side B took off since. `target` is the part as setup B sees it (turned over), which is what says
/// a cell is meant to be open all the way through: no surface over it and none under it.
///
/// Only cells one step in from the mouth's own wall are judged, and only by more than `tolerance_mm`
/// — the map places a wall to a cell, and a wafer thinner than the resolution the two passes were
/// planned at is not a claim this check can make. Return every place in thickness order.
/// Only the caller knows which openings the tooling or the planner declined.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
pub fn through_wafers(field: &Field, target: &Target, tolerance_mm: f64) -> (Vec<Wafer>, usize) {
    let Some(ends) = field.end.as_ref() else { return (Vec::new(), 0) };
    let (nx, ny) = (field.nx, field.ny);
    if nx < 3 || ny < 3 {
        return (Vec::new(), 0);
    }
    let [cw, ch] = field.cell_size();
    let at = |i: usize, j: usize| field.cell_centre(i, j);
    // Where the design leaves the part open **through itself**: over the part's own footprint, with
    // no surface over the cell and none under it. The blank's margin outside the part is the same
    // two absences as a hole, and it is offcut — a job may leave it standing by design — so it is
    // not claimed.
    let open = |i: usize, j: usize| {
        let [x, y] = at(i, j);
        target.present_at(x, y) && !target.at(x, y).is_finite() && !target.floor_at(x, y).is_finite()
    };
    let mut through = vec![false; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            through[j * nx + i] = open(i, j);
        }
    }
    // The wafer: material left between the cell's own start and its end.
    let mut wafer = vec![0.0_f64; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            let depth = field.depth[k].max(0.0);
            wafer[k] = (ends[k] - depth).max(0.0);
        }
    }
    // Judged one step in from the mouth's wall: a column at the boundary of the opening is where a
    // map's cell placement is least to be trusted, and a wall is not a wafer.
    let interior = |i: usize, j: usize| {
        i > 0 && j > 0 && i + 1 < nx && j + 1 < ny
            && through[j * nx + i]
            && through[j * nx + i - 1]
            && through[j * nx + i + 1]
            && through[(j - 1) * nx + i]
            && through[(j + 1) * nx + i]
    };
    let mut seen = vec![false; nx * ny];
    let mut places: Vec<Wafer> = Vec::new();
    let mut cells_total = 0usize;
    let mut queue: Vec<usize> = Vec::new();
    for start in 0..nx * ny {
        if seen[start] || !interior(start % nx, start / nx) || wafer[start] <= tolerance_mm {
            continue;
        }
        seen[start] = true;
        queue.clear();
        queue.push(start);
        let (mut worst, mut worst_at) = (0.0_f64, start);
        let mut cells = 0usize;
        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        while let Some(k) = queue.pop() {
            let (i, j) = (k % nx, k / nx);
            cells += 1;
            let [x, y] = at(i, j);
            x0 = x0.min(x - cw / 2.0);
            y0 = y0.min(y - ch / 2.0);
            x1 = x1.max(x + cw / 2.0);
            y1 = y1.max(y + ch / 2.0);
            if wafer[k] > worst {
                worst = wafer[k];
                worst_at = k;
            }
            let push = |ii: usize, jj: usize, queue: &mut Vec<usize>, seen: &mut Vec<bool>| {
                let kk = jj * nx + ii;
                if !seen[kk] && interior(ii, jj) && wafer[kk] > tolerance_mm {
                    seen[kk] = true;
                    queue.push(kk);
                }
            };
            if i > 0 {
                push(i - 1, j, &mut queue, &mut seen);
            }
            if i + 1 < nx {
                push(i + 1, j, &mut queue, &mut seen);
            }
            if j > 0 {
                push(i, j - 1, &mut queue, &mut seen);
            }
            if j + 1 < ny {
                push(i, j + 1, &mut queue, &mut seen);
            }
        }
        cells_total += cells;
        let [wx, wy] = at(worst_at % nx, worst_at / nx);
        places.push(Wafer {
            at: [wx, wy],
            far_mm: ends[worst_at].max(field.depth[worst_at]),
            thickness_mm: worst,
            cells,
            bounds: [x0, y0, x1, y1],
        });
    }
    places.sort_by(|a, b| b.thickness_mm.total_cmp(&a.thickness_mm));
    (places, cells_total)
}

/// Check a whole program against a bench nobody described: no table, no plate, no holes, no
/// material. The gouge, shank, tab and rapid checks all run; the table, the clamp holes and the
/// chip load do not, and the caller says so in `limits`.
pub fn verify(program: &Program, stock: [f64; 3], cell_mm: f64, target: Option<&Target>, limit: usize) -> Report {
    verify_on(program, stock, cell_mm, target, limit, &Bench::default())
}

/// Check a whole program on a described bench.
///
/// `target` is the part's surface ([`Target`]); `None` is a part this build could not read, and
/// then the gouge check is skipped and the caller must say so. `limit` caps the findings returned
/// and the worst are the ones kept. `bench` is the machine and the material under the tool: the
/// table, the plate, the holes a clamp bolts into, and the blank's material.
///
/// The field is the simulator's own ([`Field`]) at `cell_mm`, swept in program order, so a rapid
/// is judged against the material the playback would show at that moment.
pub fn verify_on(program: &Program, stock: [f64; 3], cell_mm: f64, target: Option<&Target>, limit: usize, bench: &Bench) -> Report {
    verify_on_with(program, stock, cell_mm, target, limit, bench, true)
}

/// Check a whole program on a described bench, saying whether the **uncut** check is one of them.
///
/// `uncut: false` is a program that is only part of a job: an indexed setup of a rotary part, where
/// the material an earlier index removed is not in this field and the material a later one will
/// remove is not either. Judging the finished stock against one index of a part turned to meet it
/// would refuse every rotary job for the stock the other indexes are there to cut, which is a
/// false alarm on the one shape this build models per index. The caller says so in `limits`.
pub fn verify_on_with(program: &Program, stock: [f64; 3], cell_mm: f64, target: Option<&Target>, limit: usize, bench: &Bench, uncut: bool) -> Report {
    verify_on_from(program, stock, cell_mm, target, limit, bench, uncut, None)
}

/// Check a whole program **on the stock it actually starts from**.
///
/// `start` is that stock, as a field: `None` is the blank a program cut from the top of the block
/// starts on, and `Some` is a later setup of a two-sided job — the block the previous setup left,
/// turned over, with its cuts already out of it. A field built from the blank instead would report
/// every opening the other side took as material still standing, which is a false alarm about a hole
/// that is open through the plate in the operator's hand.
pub fn verify_on_from(
    program: &Program,
    stock: [f64; 3],
    cell_mm: f64,
    target: Option<&Target>,
    limit: usize,
    bench: &Bench,
    uncut: bool,
    start: Option<&Field>,
) -> Report {
    verify_on_from_declining(program, stock, cell_mm, target, limit, bench, uncut, start, &[])
}

/// Check a program that a **plan** stands behind, told which levels that plan declined.
///
/// Same check as [`verify_on_from`]; the difference is only in what the uncut pass says about the
/// material a declined level leaves standing. See [`DeclinedLevel`].
#[allow(clippy::too_many_arguments)]
pub fn verify_on_from_declining(
    program: &Program,
    stock: [f64; 3],
    cell_mm: f64,
    target: Option<&Target>,
    limit: usize,
    bench: &Bench,
    uncut: bool,
    start: Option<&Field>,
    declined: &[DeclinedLevel],
) -> Report {
    let sweep = verification_sweep(program, start);
    verify_with_sweep(Level::new(), program, stock, cell_mm, target, limit, bench, uncut, start, declined, sweep)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum VerificationSweep {
    DepthOnly,
    Full,
    #[cfg(test)]
    Reference,
}

// Decide once for the whole program. A fresh blank has no splits, and a cut
// can expose a deeper band only if the starting field already had splits.
fn verification_sweep(program: &Program, start: Option<&Field>) -> VerificationSweep {
    if start.is_some_and(|f| f.has_split_bands() || !f.non_disc_intervals.is_empty())
        || program.ops.iter().any(|op| op.tab_height.is_some() || !op.tab_bridges.is_empty())
    {
        VerificationSweep::Full
    } else {
        VerificationSweep::DepthOnly
    }
}

#[derive(Default)]
struct Engagement {
    cuts: bool,
    engaged: bool,
    entering: bool,
}

/// Per-move inputs to the SIMD rejection tests. The scalar report writer
/// still decides edge allowances, intent, attribution and tie order.
struct ScanChecks<'a> {
    target: Option<&'a Target>,
    intended: Option<&'a [f64]>,
    aligned: bool,
    tabs: &'a HashMap<usize, f64>,
    climbs: bool,
    retracting: bool,
    cover2: f64,
    wall_flute: Option<f64>,
    assembly: Option<(&'a ToolAssembly, &'a mut Option<Clearance>)>,
}

impl ScanChecks<'_> {
    #[inline(always)]
    fn candidates<S: Simd>(
        &self, simd: S, start: usize, cy: f64, p: &Projection<S::f64s>, reach_z: S::f64s,
        depth: S::f64s, end: S::f64s, r: f64, half: f64, rapid: bool,
    ) -> S::mask64s {
        let covered = p.off2.simd_le(self.cover2);
        let mut needed = S::mask64s::splat(simd, 0);
        if rapid {
            if !self.retracting {
                needed = covered & (-depth).simd_gt(reach_z + GOUGE_TOL_MM);
            }
            return needed;
        }
        if let Some(l) = self.wall_flute {
            needed |= p.off2.simd_gt(r * r) & p.off2.simd_le((r + 2.0 * half).powi(2))
                & depth.simd_lt(end) & (-depth - p.z - l).simd_gt(1e-6);
        }
        if covered.all_false() {
            return needed;
        }
        if let Some(target) = self.target {
            // Coarsened targets and carried fields need the actual map lookup.
            let load = |map: &[f64]| {
                if self.aligned {
                    S::f64s::from_slice(simd, &map[start..start + S::f64s::N])
                } else {
                    S::f64s::from_fn(simd, |k| map[target.cell_of(p.cx[k], cy)])
                }
            };
            let top = load(&target.top);
            let bottom = load(&target.bottom);
            // Keep the exact two comparisons from the report writer. The
            // underside test also counts through-cuts that produce no finding.
            let mut gouge = (top - reach_z).simd_gt(GOUGE_TOL_MM);
            if let Some(map) = self.intended {
                let meant = load(map);
                let declared = meant.abs().simd_lt(f64::INFINITY);
                gouge = (declared & (meant - reach_z).simd_gt(GOUGE_TOL_MM + INTEND_SLACK_MM)) | (!declared & gouge);
            }
            needed |= covered & top.abs().simd_lt(f64::INFINITY) & (gouge | reach_z.simd_lt(bottom - GOUGE_TOL_MM));
        }
        if !self.climbs && !self.tabs.is_empty() {
            let tops = S::f64s::from_fn(simd, |k| self.tabs.get(&(start + k)).copied().unwrap_or(f64::NEG_INFINITY));
            needed |= covered & reach_z.simd_lt(tops - TAB_TOL_MM);
        }
        needed
    }

    /// Clip each non-cutting section independently. The deepest station
    /// under a shoulder generally differs from both the cutter contact
    /// and the nearest XY station. A wider leading shoulder meets virgin
    /// stock until the flute actually reaches this column.
    fn swept_assembly(
        &mut self,
        segment: &Segment,
        depth: f64,
        cut_radius: Option<f64>,
        cy: f64,
        p: &Projection<f64>,
        reach_z: f64,
    ) -> Option<(Enter, Projection<f64>)> {
        use cam_keepout::SectionShape;
        let (asm, least) = self.assembly.as_mut()?;
        let seen = least.get_or_insert(Clearance { shank: None, holder: None, bodies: Vec::new() });
        let min_z = segment.from[2].min(segment.to[2]);
        let dz = segment.to[2] - segment.from[2];
        let mut worst = None;
        for s in asm.sections() {
            if s.part == Part::Flute || min_z + s.z0 >= -depth {
                continue;
            }
            let clearance = asm.clearance_of(s.part);
            let (mut lo, mut hi) = (0_f64, 1_f64);
            match s.shape {
                // Nearest XY already covers coaxial discs at constant Z.
                SectionShape::Disc { .. } if !segment.sloping() => continue,
                SectionShape::Disc { radius } => {
                    let radius = radius - clearance;
                    if radius <= 0. || p.off2 >= radius * radius {
                        continue;
                    }
                    let (mid, half) = segment.chord(p.cx, cy, radius);
                    lo = lo.max(mid - half);
                    hi = hi.min(mid + half);
                }
                SectionShape::Rect { half, centre } => {
                    for (i, delta) in [segment.dx, segment.dy].into_iter().enumerate() {
                        let a = [p.cx, cy][i] - centre[i] - segment.from[i];
                        let h = half[i] - clearance;
                        if h <= 0. || (delta == 0. && a.abs() >= h) {
                            hi = -1.;
                            break;
                        }
                        if delta != 0. {
                            let (u, v) = ((a - h) / delta, (a + h) / delta);
                            lo = lo.max(u.min(v));
                            hi = hi.min(u.max(v));
                        }
                    }
                }
            }
            // Before the flute arrives the shoulder sees uncut stock.
            // On departure it sees the bottom the cutter actually left.
            // An aggressive descent can catch even that lower column.
            let (arrival, departure) = if let Some(r) = cut_radius.filter(|r| p.off2 <= r * r) {
                let (mid, half) = segment.chord(p.cx, cy, r);
                (mid - half, mid + half)
            } else {
                (1., 1.)
            };
            for (a, b, surface) in [(lo, hi.min(arrival), -depth), (lo.max(departure), hi, reach_z.min(-depth))] {
                if a >= b {
                    continue;
                }
                // A level move has no unique deepest station. Use an interior
                // witness instead of a slab boundary (mere tangency).
                let t = if dz == 0. { (a + b) * 0.5 } else if dz < 0. { b } else { a };
                let q = segment.at(p.cx, cy, t);
                let bottom = q.z + s.z0;
                // At the boundary the section only touches laterally.
                // Measure a witness inside the overlap and report the
                // limiting axial depth, independent of travel direction.
                if surface <= bottom + GOUGE_TOL_MM {
                    continue;
                }
                let width = if dz == 0. { 0. } else { (b - a).min((surface - bottom - GOUGE_TOL_MM) / dz.abs()) };
                let inside = segment.at(p.cx, cy, t + dz.signum() * width * 0.5);
                let offset = [p.cx - inside.px, cy - inside.py];
                asm.enter_and_update(offset, surface, inside.z, [inside.px, inside.py, inside.z], GOUGE_TOL_MM, seen);
                let hit = Enter {
                    into: surface - bottom,
                    part: s.part,
                    body: s.body,
                    above: s.z0,
                    bottom,
                    surface,
                    lateral: -s.gap_at(offset) - clearance,
                };
                if worst.as_ref().is_none_or(|(old, _): &(Enter, _)| hit.into > old.into) {
                    worst = Some((hit, q));
                }
            }
        }
        worst
    }

    // The shank follows the cutter into its own hole. Outside that disc
    // it can meet the full pre-move column. Keep positive zero in reports.
    #[inline(always)]
    fn assembly_at(&mut self, depth: f64, cut_radius: Option<f64>, cy: f64, p: &Projection<f64>) -> Option<Enter> {
        let (asm, least) = self.assembly.as_mut()?;
        let surface = if depth == 0.0 { 0.0 } else { -depth };
        let surface = if cut_radius.is_some_and(|r| p.off2 <= r * r) { surface.min(p.z) } else { surface };
        let seen = least.get_or_insert(Clearance { shank: None, holder: None, bodies: Vec::new() });
        asm.enter_and_update([p.cx - p.px, cy - p.py], surface, p.z, [p.px, p.py, p.z], GOUGE_TOL_MM, seen)
    }
}

/// Reduce engagement separately. Visit potential findings in row and
/// lane order, including equal-depth ties. Tests can request every sample.
#[inline(always)]
#[allow(clippy::cast_precision_loss)]
fn pre_cut_scan<S: Simd>(
    simd: S, field: &Field, segment: &Segment, xs: std::ops::Range<usize>, ys: std::ops::Range<usize>,
    reach: f64, r: f64, half: f64, tip: FieldTip, rapid: bool, check_spindle: bool,
    mut checks: Option<ScanChecks<'_>>,
    mut visit: impl FnMut(usize, f64, Projection<f64>, f64, Option<Meeting>),
) -> Engagement {
    let [cw, ch] = field.cell_size();
    let left = -field.width / 2.0;
    let vertical = segment.vertical;
    let descending = segment.to[2] - segment.from[2] < -1e-6;
    let mut flags = Engagement::default();
    let rim2 = (r + half).powi(2);
    let reach2 = reach * reach;
    // A rapid clears no part of a column, even inside the cutter radius.
    let cut_radius = (!rapid).then_some(r);
    let assembly = checks.as_ref().and_then(|c| c.assembly.as_ref());
    let rapid_assembly = rapid && assembly.is_some();
    // A diagonal can cross a box away from its closest point to the axis.
    let sweep_sections = segment.sloping() || (!vertical && assembly.is_some_and(|(asm, _)| {
        asm.sections().iter().any(|s| matches!(s.shape, cam_keepout::SectionShape::Rect { .. })
            && segment.from[2].min(segment.to[2]) + s.z0 < 0.)
    }));
    let meeting = |hit: Enter, p: &Projection<f64>| Meeting { hit, at: [p.px, p.py, hit.bottom] };
    let n = S::f64s::N;
    for j in ys {
        let cy = -field.height / 2.0 + (j as f64 + 0.5) * ch;
        let mut i = xs.start;
        if !sweep_sections && !rapid_assembly && !simd.level().is_fallback() {
            while i + n <= xs.end {
                let start = j * field.nx + i;
                let p = segment.project_chunk(simd, i, left, cw, cy);
                i += n;
                let outside = p.off2.simd_gt(reach2);
                if outside.all_true() {
                    continue;
                }
                let load = |a: &[f64]| S::f64s::from_slice(simd, &a[start..start + n]);
                let depth = load(&field.depth);
                let end = field.end.as_deref().map_or_else(|| S::f64s::splat(simd, field.stock), load);
                // This scan has always used sqrt(off2), unlike the stock raster.
                let off = if tip.is_flat() { S::f64s::splat(simd, 0.0) } else { p.off2.sqrt() };
                let reach_z = tip.z_chunk(simd, off, p.z);
                if !rapid {
                    let standing = !outside & p.off2.simd_le(rim2) & depth.simd_lt(end);
                    let rim_z = tip.z_chunk(simd, (off - half).max_precise(0.0), p.z);
                    let contact = standing & (-depth).simd_gt(rim_z + 1e-6);
                    flags.engaged |= !vertical && contact.any_true();
                    if descending {
                        let entry = if vertical { contact & p.off2.simd_le(r * r) } else { contact };
                        flags.entering |= entry.any_true();
                    }
                    flags.cuts |= check_spindle && (standing & (-depth).simd_gt(rim_z + GOUGE_TOL_MM)).any_true();
                }
                let mut report = !outside;
                let mut measure = S::mask64s::splat(simd, 0);
                if let Some(check) = &checks {
                    report &= check.candidates(simd, start, cy, &p, reach_z, depth, end, r, half, rapid);
                    if !rapid && let Some((asm, seen)) = &check.assembly {
                        let surface = p.off2.simd_le(r * r).select((-depth).min_precise(p.z), -depth);
                        measure = !outside & asm.clearance_lanes(simd, surface, p.z, seen.as_ref());
                    }
                }
                if (report | measure).all_false() {
                    continue;
                }
                for k in 0..n {
                    if report[k] == 0 && measure[k] == 0 {
                        continue;
                    }
                    let sample = p.lane(k);
                    let hit = if measure[k] != 0 {
                        checks.as_mut().and_then(|c| c.assembly_at(depth[k], cut_radius, cy, &sample))
                    } else {
                        None
                    };
                    if report[k] != 0 || hit.is_some() {
                        let hit = hit.map(|e| meeting(e, &sample));
                        visit(start + k, cy, sample, reach_z[k], hit);
                    }
                }
            }
        }
        for i in i..xs.end {
            let at = j * field.nx + i;
            let p = segment.project(left + (i as f64 + 0.5) * cw, cy);
            if p.off2 > reach2 {
                continue;
            }
            let station = if segment.sloping() && let FieldTip::Ball(ball) = tip {
                segment.ball_station(p.cx, cy, ball.radius)
            } else {
                None
            };
            let contact = station.as_ref().unwrap_or(&p);
            let reach_z = tip.z_at(contact.off2.sqrt(), contact.z);
            let standing = field.depth[at] < field.end_at(at);
            if !rapid && p.off2 <= rim2 && standing {
                // Keep the cell rim allowance, but never discard a deeper
                // swept contact just because it occurs away from nearest XY.
                let rim_z = tip.z_at((p.off2.sqrt() - half).max(0.0), p.z).min(reach_z);
                if -field.depth[at] > rim_z + 1e-6 {
                    flags.engaged |= !vertical;
                    flags.entering |= descending && (!vertical || p.off2 <= r * r);
                }
                flags.cuts |= check_spindle && -field.depth[at] > rim_z + GOUGE_TOL_MM;
            }
            let hit = checks.as_mut().and_then(|check| {
                // Carried stock can have an empty raster centre and surviving
                // material at its edge. A rapid must clear the highest band.
                let depth = if rapid {
                    field.non_disc_intervals.get(&at).into_iter().chain(field.split_bands.get(&at))
                        .flatten().filter_map(|&(lo, hi)| (lo < hi).then_some(lo))
                        .chain(standing.then_some(field.depth[at])).reduce(f64::min)?
                } else {
                    field.depth[at]
                };
                let base = check.assembly_at(depth, cut_radius, cy, &p).map(|e| meeting(e, &p));
                if sweep_sections && let Some((e, q)) = check.swept_assembly(segment, depth, cut_radius, cy, &p, reach_z)
                    && base.is_none_or(|m| e.into > m.hit.into)
                {
                    return Some(meeting(e, &q));
                }
                base
            });
            if segment.sloping() {
                let mut sample = Projection { ..p };
                if let Some(q) = station {
                    sample = q;
                } else if let Some(l) = checks.as_ref().and_then(|c| c.wall_flute)
                    && p.off2 > r * r && p.off2 <= (r + 2. * half).powi(2) && -field.depth[at] > segment.from[2].min(segment.to[2]) + l
                {
                    let (mid, width) = segment.chord(p.cx, cy, r + 2. * half);
                    sample = segment.at(p.cx, cy, (mid - width.copysign(segment.to[2] - segment.from[2])).clamp(0., 1.));
                }
                // Keep nearest-XY membership for the established cell rim.
                sample.off2 = p.off2;
                visit(at, cy, sample, reach_z, hit);
                continue;
            }
            visit(at, cy, p, reach_z, hit);
        }
    }
    flags
}

#[allow(clippy::too_many_arguments)]
fn verify_with_sweep(
    level: Level,
    program: &Program,
    stock: [f64; 3],
    cell_mm: f64,
    target: Option<&Target>,
    limit: usize,
    bench: &Bench,
    uncut: bool,
    start: Option<&Field>,
    declined: &[DeclinedLevel],
    sweep: VerificationSweep,
) -> Report {
    verify_inner(level, program, stock, cell_mm, target, limit, bench, uncut, start, declined, sweep, None, None)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn verify_flex(
    program: &Program,
    stock: [f64; 3],
    cell_mm: f64,
    target: Option<&Target>,
    limit: usize,
    bench: &Bench,
    uncut: bool,
    start: Option<&Field>,
    declined: &[DeclinedLevel],
    config: FlexSetup<'_>,
) -> Report {
    verify_observed(program, stock, cell_mm, target, limit, bench, uncut, start, declined, config, None)
}

pub(crate) fn sweep_tip(tool: Option<&ToolDims>) -> FieldTip {
    tool.map_or(FieldTip::Flat, |t| match t.tip {
        Tip::Cone => {
            let angle = t.tip_angle.unwrap_or(0.0);
            Cone::new(t.tip_diameter.unwrap_or(0.0) / 2.0, angle.to_radians() / 2.0, t.radius).map_or(FieldTip::Flat, FieldTip::Cone)
        }
        Tip::Ball => Ball::new(t.radius).map_or(FieldTip::Flat, FieldTip::Ball),
        _ => FieldTip::Flat,
    })
}

pub(crate) trait SweepObserver {
    fn before_move(&mut self, index: usize, field: &Field);
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn verify_observed(
    program: &Program,
    stock: [f64; 3],
    cell_mm: f64,
    target: Option<&Target>,
    limit: usize,
    bench: &Bench,
    uncut: bool,
    start: Option<&Field>,
    declined: &[DeclinedLevel],
    config: FlexSetup<'_>,
    observer: Option<&mut dyn SweepObserver>,
) -> Report {
    verify_inner(
        Level::new(),
        program,
        stock,
        cell_mm,
        target,
        limit,
        bench,
        uncut,
        start,
        declined,
        verification_sweep(program, start),
        Some(config),
        observer,
    )
}

#[allow(clippy::too_many_arguments)]
fn verify_inner(
    level: Level,
    program: &Program,
    stock: [f64; 3],
    cell_mm: f64,
    target: Option<&Target>,
    limit: usize,
    bench: &Bench,
    uncut: bool,
    start: Option<&Field>,
    declined: &[DeclinedLevel],
    sweep: VerificationSweep,
    config: Option<FlexSetup<'_>>,
    mut observer: Option<&mut dyn SweepObserver>,
) -> Report {
    let t0 = Instant::now();
    let mut field = match start {
        Some(s) => s.clone(),
        None => Field::at_cell(stock, cell_mm),
    };
    let [cw, ch] = field.cell_size();
    let (nx, ny, width, height) = (field.nx, field.ny, field.width, field.height);
    let cell_mm = cw.max(ch);
    let half = 0.5 * cell_mm;
    let mut findings: Vec<Finding> = Vec::new();
    let (mut gouge_moves, mut gouge_cells, mut granular_cells, mut rapid_moves) = (0usize, 0usize, 0usize, 0usize);
    let (mut clearance_moves, mut clearance_cells) = (0usize, 0usize);
    let mut below_table_moves = 0usize;
    let mut obstacle_moves = 0usize;
    let mut fixture_moves = 0usize;
    // Operation indices are unique within this verification program (including setups).
    #[derive(Default)]
    struct ClampHits {
        count: usize,
        first: usize,
        last: usize,
        gap: f64,
        worst: Option<Finding>,
    }
    let mut clamps = std::collections::BTreeMap::new();
    // **The tool's assembly**, one per ATC slot: the tip's own profile, the flutes, the shank above
    // them and the collet and holder above that, as one stack of sections. Built once, because
    // every move of an operation carries the same tool — and built as an *assembly* rather than a
    // diameter because the part of a tool that crashes is usually not the part that cuts.
    let assemblies: Vec<ToolAssembly> = program.tools.iter().map(ToolDims::assembly).collect();
    let envelopes: Vec<&[Section]> = assemblies.iter().map(ToolAssembly::sections).collect();
    // The least gap each tool's shank and holder kept from the work over the whole program, and
    // where: the number a clean pass is told instead of silence. `None` for a part the tool does
    // not have (a cutter with no flute length has no shank to measure).
    let mut least: Vec<Option<Clearance>> = vec![None; program.tools.len()];
    // The blank's own footprint, in the stock frame: everything the job is allowed to cut is
    // inside it, so a tool below the blank's top *outside* it is over the plate where a clamp
    // stands, not over work.
    let (blank_x, blank_y) = (stock[0] / 2.0, stock[1] / 2.0);
    // Where each holding tab's top sits, by cell, once the contour that leaves it has finished.
    let mut tabs: HashMap<usize, f64> = HashMap::new();
    let (mut op_cut, mut op_floor, mut open_op): (Option<CellRect>, f64, Option<usize>) = (None, 0.0, None);
    // **The spindle.** The program's own words, walked with the moves: the state the cutter is in at
    // each move, and, for each operation, the first cutting move that found that state wrong. The
    // dwell after a word is carried with it ([`SpindleWord::dwell_s`]) because it is the time the
    // file gives the spindle to reach speed before the next move.
    let spindle_words = program.spindle.as_deref();
    let resin = cam_core::ops::thermal::resin(&bench.material);
    let floors: Vec<_> = program.tools.iter().map(|tool| {
        if !rubs_when_thin(&bench.material) { return None; }
        let (own, _) = material_chipload(&bench.material, tool.radius * 2.0)?;
        let teeth = f64::from(tool.thermal_flutes());
        Some((own * CHIP_RUB_SHARE * teeth, resin?.target(own) * teeth))
    }).collect();
    let mut spindle_cursor = 0usize;
    let mut spindle_on = false;
    let mut spindle_rpm = 0.0_f64;
    let mut spindle_word: Option<usize> = None;
    let mut walk: Vec<SpindleWalk> = vec![SpindleWalk::default(); program.ops.len()];
    // Whether the move just walked removed material, and which operation it was: a spindle word
    // that lands with the cutter still in the work is the other half of check 1.
    let mut prev_cut = false;
    let mut prev_cut_op = 0usize;
    let mut monitor = config.and_then(|cfg| flex::Monitor::new(program, bench, &field, cfg));

    for (index, m) in program.moves.iter().enumerate() {
        if let Some(view) = observer.as_deref_mut() {
            view.before_move(index, &field);
        }
        if sweep != VerificationSweep::DepthOnly {
            if open_op != Some(m.op) {
                if let Some(k) = open_op {
                    plant_tabs(&mut tabs, program, k, op_cut, op_floor, &field);
                }
                open_op = Some(m.op);
                op_cut = None;
                op_floor = 0.0;
            }
            op_floor = op_floor.min(m.from[2]).min(m.to[2]);
        }
        if let Some(row) = walk.get_mut(m.op) {
            row.has_move_rates |= m.feed.is_some() && !m.rapid;
        }
        // Entry status is local to a descending move. A level wall
        // can legitimately be scheduled at exactly the plunge rate.
        let plunge_entry = !m.rapid && m.to[2] < m.from[2] - 1e-9
            && m.feed.zip(program.ops.get(m.op)).is_some_and(|(f, op)| {
                (f - op.plunge).abs() <= 0.05 && (op.feed - op.plunge).abs() > 0.05
            });
        if m.rapid {
            rapid_moves += 1;
        }
        let tool = program.tools.get(m.slot);
        let r = m.radius.max(1e-6);
        // **The same shape the plan was made with.** A V-bit is not a disc of its waist, and a
        // ball nose is not a flat: the outline is what the plan offsets by, what the simulation
        // sweeps, and what the check has to judge a move by — otherwise a V-carve's shallow pass
        // beside a wall is reported as a gouge the cutter never makes, a ball's rounded cut is
        // over-counted as a flat disc's, and its removed material is wrong. One shape, three
        // readers.
        let tip = sweep_tip(tool);
        // A cell is judged only where the disc covers it clear of its rim; see the module docs.
        let cover = (r - half).max(0.0);
        let cover2 = cover * cover;
        let cad_bevel = target.is_some_and(|t| t.cad_bevels.contains(&m.op));
        let shank_r = tool.map_or(r, |t| t.shank_radius.max(r));
        let flute = tool.and_then(|t| t.flute_length);
        let (from, to) = (m.from, m.to);
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let len2 = dx * dx + dy * dy;
        let vertical = len2 <= 1e-12;
        // **A climb is not a cut through a tab.** The cutter has to get up onto a tab and back
        // down again; that climb necessarily shaves the tab's own two ends, and so does the climb
        // of a *second* pass over the same tab — the finishing pass that takes the rough's
        // allowance off the wall is entitled to shave the same ends the rough did. What destroys
        // a holding tab is a **level** cut that steps down through the bridge, so only a cut that
        // holds one height (a flat pass, or a plunge) is judged against the tab's top.
        let climbs = !vertical && dz.abs() > 1e-12;
        // The post's own boundary lift: up only, no X/Y. See the rapid branch below.
        let retracting = vertical && dz > 1e-12;
        // The widest body the move carries decides how far from the axis a cell is worth judging:
        // the assembly's own widest section that can reach the material's ceiling, so a tapered tip
        // is not judged over a radius it never reaches, a wide nut is judged over the radius it
        // does, and a spindle head 166 mm across is only scanned where it can actually stand at
        // material. `0.0` is the blank's top: nothing in the field stands above it.
        let reach = assemblies.get(m.slot).map_or(shank_r, |a| a.reach_to(from[2].min(to[2]), 0.0)).max(r) + half;
        // **Below the table.** The table is a plane the whole job stands on, and the machine has
        // nothing under it: a Z past it is a commanded crash however the cut got there.
        if let Some(table_z) = bench.table_z
            && from[2].min(to[2]) < table_z - TABLE_TOL_MM
        {
            below_table_moves += 1;
            let (at, into) = if from[2] <= to[2] { (from, table_z - from[2]) } else { (to, table_z - to[2]) };
            let travel = bench
                .travel_z
                .map_or_else(String::new, |z| format!(" The table is the bottom of this machine's {z:.0} mm Z travel."));
            findings.push(Finding {
                op_name: None,
                kind: "below_table",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at,
                into,
                why: format!(
                    "the tool is {into:.2} mm below the work table here: z = {:.2} mm against a table at z = {table_z:.2} mm.{travel}",
                    at[2]
                ),
                fix: "raise this move above the table: the depth reaches past the blank's own underside, so either cut less deep or stand the part higher off the table".to_string(),
                obstacle: None,
                fixture: None,
                part: None,
                line: m.line,
            });
        }
        // **The clamps.** A tapped hole in the plate is where a clamp bolts, and a clamp can only
        // hold a blank it stands beside. Below the blank's own top, off its footprint, the tool is
        // in the space that clamp occupies — the one place on the plate where a holder is wider
        // than the cut and meets something that does not show up in the part.
        if bench.table_z.is_some() {
            for hole in &bench.holes {
                if hole.x.abs() <= blank_x && hole.y.abs() <= blank_y {
                    // Under the blank: it holds nothing up, and the job cuts there on purpose.
                    continue;
                }
                // A hole the job has bolted a declared clamp into is answered: the warning below
                // exists only because this check cannot see the bench, and the operator has now
                // said what stands there. The clamp's own volume is checked exactly, as a failure
                // (`obstacle`) that stops the post, so guessing at it as well would be a second,
                // weaker answer to a question that has a real one. No other hole is changed.
                if bench.keepouts.iter().any(|k| !k.plate_hole.is_empty() && k.plate_hole.eq_ignore_ascii_case(&hole.id)) {
                    continue;
                }
                let t_close = if vertical { 0.0 } else { (((hole.x - from[0]) * dx + (hole.y - from[1]) * dy) / len2).clamp(0.0, 1.0) };
                let (px, py) = (from[0] + dx * t_close, from[1] + dy * t_close);
                let reach_r = assemblies.get(m.slot).map_or(shank_r, |a| a.reach_to(from[2] + dz * t_close, 0.0)).max(r);
                let gap = ((hole.x - px).powi(2) + (hole.y - py).powi(2)).sqrt();
                if gap > hole.d / 2.0 + reach_r + half {
                    continue;
                }
                let z = from[2] + dz * t_close;
                if z >= -TABLE_TOL_MM {
                    continue;
                }
                let hits = clamps.entry((m.op, &hole.id)).or_insert_with(ClampHits::default);
                let clearance = gap - hole.d / 2.0 - reach_r;
                if hits.count == 0 {
                    hits.first = m.index;
                }
                hits.count += 1;
                hits.last = m.index;
                if hits.worst.as_ref().is_some_and(|w| hits.gap < clearance || (hits.gap == clearance && w.into >= -z)) {
                    continue;
                }
                hits.gap = clearance;
                hits.worst = Some(Finding {
                    op_name: None,
                    // An **advisory**, not a failure. The check knows where the plate's tapped
                    // holes are; it cannot know which of them the operator bolted a clamp into,
                    // and a blank clamped on a bed of holes always has empty ones within the
                    // cutter's reach of its edge. As a failure this refused every facing pass on
                    // every blank — including the pinned E13g job and a plain 100 × 60 box — which
                    // is the way a check becomes furniture. As a warning it names the hole and the
                    // reach, and the operator, who can see the bench, decides.
                    kind: "clamp",
                    severity: "warning",
                    op: m.op,
                    mover: m.index,
                    at: [px, py, z],
                    into: -z,
                    obstacle: None,
                fixture: None,
                part: None,
                line: m.line,
                    why: format!(
                        "the tool is {:.2} mm below the blank's top and within its own reach of the plate's hole {id} (Ø{:.1} mm at x = {:.2}, y = {:.2} mm beside the blank), which is a hole a clamp can bolt into: if a clamp is bolted there, this move hits it. An empty hole is nothing to hit, and this check cannot see which holes hold clamps",
                        -z,
                        hole.d,
                        hole.x,
                        hole.y,
                        id = hole.id
                    ),
                    fix: "if a clamp is bolted at that hole, declare it — `cam.keepout.set` with `plate_hole` naming the hole, and the clamp's own diameter and height: the hole supplies the position, this warning about it goes away, and the tool's clearance to the clamp is checked exactly instead. Otherwise keep every move below the blank's top inside the blank: lift this one, or move the clamp to a hole the program does not pass".to_string(),
                });
            }
        }
        let mut gouge: Option<Worst> = None;
        // Whether the worst gouge so far was measured against a surface its own operation's plan
        // declared, rather than against the part's: the finding then has to name the groove's floor
        // instead of the face, because the face is not what the pass was cutting.
        let mut gouge_meant = false;
        // **The solids on the table.** Two lists, one question each move: does the whole tool —
        // the cutter, the shank above the flutes and the collet nut above that, swept as one
        // composite — touch something that is not the part?
        //
        // * the **fixtures** the setup declares (`vise jaw`, `parallel`) are the real solids, and a
        //   move into one is a `fixture` finding that names the solid *and the part of the tool*:
        //   `line 2147, collet & holder vs. vise jaw at Z −3.2`. This is the one the card is
        //   about. A Ø3 mm cutter in a deep pocket clears the jaw it is 40 mm above and the holder
        //   does not, so a check that swept only the tip would pass the crash.
        // * the **keep-outs** are the volumes the operator asked to be kept out of, with the margin
        //   they stated, and a move into one stays an `obstacle` — the same failure it always was,
        //   now with the part of the tool and the line in it.
        //
        // Both are failures, not warnings: a nut meeting a steel jaw at 1800 mm/min breaks the
        // fixture, the tool and possibly the spindle.
        if let Some(env) = envelopes.get(m.slot) {
            // What the operator calls the part of the tool that hit: the machine's own name for the
            // body when the section is one of its holder's (`the Ø16.6 mm collet collar`), and the
            // stack's own word otherwise.
            let who = |hit: &cam_keepout::Hit| {
                hit.body
                    .and_then(|b| assemblies.get(m.slot).and_then(|a| a.body_word(b)))
                    .unwrap_or_else(|| hit.part.name())
            };
            if let Some((k, hit)) = cam_keepout::sweep_chord(&bench.fixtures, from, to, env, m.arc_pad) {
                let fix = &bench.fixtures[k];
                fixture_moves += 1;
                findings.push(Finding {
                    op_name: None,
                    kind: "fixture",
                    severity: "failure",
                    op: m.op,
                    mover: m.index,
                    at: hit.at,
                    into: hit.into,
                    obstacle: None,
                    fixture: Some(fix.name.clone()),
                    part: Some(hit.part),
                    line: m.line,
                    why: format!(
                        "{} meets the fixture `{}` here: {}, and the tool is {:.2} mm inside it at Z {:.2} mm on the move that starts at line {}. The whole stack is swept — the flutes, the shank above them and the collet and holder above that — because the holder meets a vise jaw long before the tip does",
                        who(&hit),
                        fix.name,
                        fix.words(),
                        hit.into,
                        hit.at[2],
                        m.line
                    ),
                    fix: format!(
                        "keep that part of the tool out of `{}`: raise this move, cut this region with the fixture's own corner left out, clamp the part somewhere the tool can reach, or move the fixture. The finding names the line, so open the program there and look at the Z it commands",
                        fix.name
                    ),
                });
            }
            if let Some((k, hit)) = cam_keepout::sweep_chord(&bench.keepouts, from, to, env, m.arc_pad) {
                let keep = &bench.keepouts[k];
                obstacle_moves += 1;
                findings.push(Finding {
                    op_name: None,
                    kind: "obstacle",
                    severity: "failure",
                    op: m.op,
                    mover: m.index,
                    at: hit.at,
                    into: hit.into,
                    obstacle: Some(keep.name.clone()),
                    fixture: None,
                    part: Some(hit.part),
                    line: m.line,
                    why: format!(
                        "{} enters the keep-out `{}`: {}, and this move is {:.2} mm inside it at ({:.2}, {:.2}, {:.2}) mm on line {}. The whole tool is checked — the holder and the shank above the flutes count, not only the tip",
                        who(&hit),
                        keep.name,
                        keep.words(),
                        hit.into,
                        hit.at[0],
                        hit.at[1],
                        hit.at[2],
                        m.line
                    ),
                    fix: format!(
                        "keep the tool out of `{}`: route this move around it, cut the operation in a region that leaves it out, or move the clamp",
                        keep.name
                    ),
                });
            }
        }
        let mut deep: Option<Worst> = None;
        let mut crash: Option<Meeting> = None;
        let cleared_before = clearance_cells;
        let mut fast: Option<Worst> = None;
        let mut tab: Option<Worst> = None;
        let mut held: Option<Meeting> = None;
        // A lateral cut beside a surviving column carries the unfluted
        // section past its crest even when every individual step is shallow.
        let wall_cut = program.ops.get(m.op).is_some_and(|op| match op.kind.as_str() {
            "parallel" | "pencil" | "rough3d" | "waterline" => true,
            "pocket" | "adaptive" | "contour" | "rest" | "bore" => dz <= 1e-6,
            _ => false,
        });
        let wall_flute = flute.filter(|&l| {
            wall_cut
                && !m.rapid
                && !vertical
                && from[2].min(to[2]) < -l
                && tool.is_some_and(|t| r - t.shank_radius + 1e-9 < cam_core::ops::SHANK_CLEARANCE_MM)
        });
        let reach = if wall_flute.is_some() { reach.max(r + cell_mm) } else { reach };
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let (i0, i1) = (
            (((from[0].min(to[0]) - reach + width / 2.0) / cw).floor().max(0.0) as usize).min(nx),
            (((from[0].max(to[0]) + reach + width / 2.0) / cw).ceil().max(0.0) as usize).min(nx),
        );
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let (j0, j1) = (
            (((from[1].min(to[1]) - reach + height / 2.0) / ch).floor().max(0.0) as usize).min(ny),
            (((from[1].max(to[1]) + reach + height / 2.0) / ch).ceil().max(0.0) as usize).min(ny),
        );
        let segment = Segment { from, to, dx, dy, len2, vertical };
        let checks = ScanChecks {
            target,
            // merge_intent keeps one floor map per operation.
            intended: target.and_then(|t| t.intent.iter().find(|i| i.op == m.op).map(|i| i.floor.as_slice())),
            aligned: target.is_some_and(|t| {
                t.nx == nx && t.ny == ny && t.width == width && t.height == height && t.cw == cw && t.ch == ch
            }),
            tabs: &tabs,
            climbs,
            retracting,
            cover2,
            wall_flute,
            // Most rapids carry every non-cutting section above the blank.
            // Only a lower move needs the full stock-column scan.
            assembly: assemblies.get(m.slot).filter(|asm| {
                !m.rapid || asm.sections().iter().any(|s| s.part != Part::Flute && from[2].min(to[2]) + s.z0 < 0.)
            }).zip(least.get_mut(m.slot)),
        };
        let Engagement { cuts, engaged, entering } = dispatch!(level, simd => pre_cut_scan(
            simd, &field, &segment, i0..i1, j0..j1, reach, r, half, tip, m.rapid, spindle_words.is_some(), Some(checks),
            #[inline(always)]
            |at, cy, p, reach_z, hit| {
                let Projection { cx, px, py, z, off2 } = p;
                if let Some(contact) = hit {
                    let worst = if contact.hit.part == Part::Holder { &mut held } else { &mut crash };
                    if worst.as_ref().is_none_or(|w: &Meeting| contact.hit.into > w.hit.into) {
                        *worst = Some(contact);
                    }
                }
                if m.rapid {
                    // **A lift straight up is not a rapid into material.** The post writes exactly
                    // this move at every operation boundary (`program.rs:457`); a move that only
                    // rises cannot arrive at stock the cutter was not already standing beside, so
                    // the wall it just cut beside is not a crash it drives into. A descent or a
                    // lateral travel is still judged against the material it crosses.
                    if off2 <= cover2 && !retracting {
                        let surface = -field.depth[at];
                        if surface > reach_z + GOUGE_TOL_MM {
                            keep(&mut fast, surface - reach_z, [px, py, z], surface);
                        }
                    }
                    return;
                }
                // Include the first unswept row even when the tool rim
                // lies just outside a row of cell centres.
                if let Some(l) = wall_flute
                    && off2 > r * r && off2 <= (r + cell_mm).powi(2)
                    && field.depth[at] < field.end_at(at)
                    && let Some(row) = walk.get_mut(m.op)
                {
                    let over = -field.depth[at] - z - l;
                    if over > 1e-6 && row.wall.is_none_or(|w| over > w.0) {
                        row.wall = Some((over, m.index, m.line, [px, py, z]));
                    }
                }
                if off2 <= cover2 {
                    if let Some(target) = target {
                        let tz = target.at(cx, cy);
                        if tz.is_finite() {
                            let bz = target.floor_at(cx, cy);
                            // The cutter's own axis has to be over the part for a cut to be a
                            // gouge of it. Beside the part's wall the map cannot tell a tool that
                            // is clearing the outside from one that has shaved the wall: the wall
                            // is vertical, its position is known to a cell, and a contour passes
                            // within a cell of it by design. That case is said in the reply's
                            // limits, not claimed as a gouge.
                            // A partial CAD bevel intentionally puts the axis in the opening.
                            // A skipped notch has no declared bevel, even in the first
                            // material cell beside air. Keep the silhouette allowance
                            // only inside the independently authorized footprint.
                            let over = (target.at(px, py).is_finite() && !target.edge_here(px, py))
                                || (cad_bevel && (!target.edge_here(cx, cy) || !target.intended_at(m.op, cx, cy).is_finite()));
                            if reach_z < bz - GOUGE_TOL_MM {
                                // Below the part's own underside: the cutter is clear of it, which
                                // is what a through cut does to free the part. Counted, not found —
                                // unless the design leaves a floor here, because then cutting
                                // through it is the mistake and the floor is missing.
                                clearance_cells += 1;
                                if target.floors_here(cx, cy) {
                                    keep(&mut deep, bz - reach_z, [px, py, z], bz);
                                }
                            } else if over {
                                // **What this operation is meant to take off here**, when its own
                                // planner declared it: a groove, a carve or a break removes material
                                // the design does not draw, so down to the surface that plan leaves
                                // is the drawing and only below it is a gouge. Every other
                                // operation, and every cell the declaration does not cover, is
                                // judged against the part's own surface exactly as before.
                                let meant = target.intended_at(m.op, cx, cy);
                                let (surface, tol) = if meant.is_finite() {
                                    (meant, GOUGE_TOL_MM + INTEND_SLACK_MM)
                                } else {
                                    (tz, GOUGE_TOL_MM)
                                };
                                let into = surface - reach_z;
                                if into > tol {
                                    // **Whether this cutter's own face rose beside its point.** A
                                    // ball or a cone reaches this cell with its flank, and the plan
                                    // only knew where that flank was as well as its map did; a flat
                                    // face reaches it with the point itself. See
                                    // `Target::granular_here`.
                                    let flank = !matches!(tip, FieldTip::Flat);
                                    // A cut inside the surface's own resolution is not this check's
                                    // to call: see `Target::granular_here`. Counted so the reply can
                                    // say how much of the part was read only to a cell.
                                    if target.granular_here(cx, cy, into, flank) {
                                        granular_cells += 1;
                                    } else {
                                        gouge_cells += 1;
                                        let before = gouge.as_ref().map_or(f64::NEG_INFINITY, |w| w.into);
                                        keep(&mut gouge, into, [px, py, z], surface);
                                        if into > before {
                                            gouge_meant = meant.is_finite();
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if !tabs.is_empty()
                        && let Some(&top) = tabs.get(&at)
                        && reach_z < top - TAB_TOL_MM
                        && !climbs
                    {
                        keep(&mut tab, top - reach_z, [px, py, z], top);
                    }
                }
            },
        ));
        if clearance_cells > cleared_before {
            clearance_moves += 1;
        }
        // **The spindle state this move runs in.** Every word written at or before this move has
        // taken effect, in the order the file writes them, and a word that lands with the cutter
        // still in the work is a stop or a speed change *during* a cut.
        if let Some(words) = spindle_words {
            while spindle_cursor < words.len() && words[spindle_cursor].at_move <= m.index {
                let w = &words[spindle_cursor];
                if w.at_move > 0 && w.at_move < program.moves.len() && prev_cut
                    && let Some(op_walk) = walk.get_mut(prev_cut_op)
                {
                    op_walk.interrupts.push(spindle_cursor);
                }
                spindle_on = w.word.turning();
                spindle_rpm = if spindle_on { w.word.rpm } else { 0.0 };
                if spindle_on && bench.min_rpm.is_some_and(|min| spindle_rpm < min)
                    && let Some(row) = walk.get_mut(m.op)
                {
                    row.under.get_or_insert((m.index, m.from, spindle_rpm));
                }
                spindle_word = Some(spindle_cursor);
                spindle_cursor += 1;
            }
        }
        let rpm = if spindle_words.is_some() { spindle_rpm } else { program.ops.get(m.op).map_or(0., |o| o.rpm) };
        let rate = m.feed.or_else(|| program.ops.get(m.op).map(|o| if entering { o.plunge } else { o.feed }));
        if let Some(row) = walk.get_mut(m.op) {
            row.packing.lift(m.from[2].max(to[2]));
            let mut hot = None;
            if let Some(rate) = rate.filter(|f| f.is_finite() && *f > 0.) {
                let sample = RateSample { rate, rpm, mover: m.index, line: m.line, at: to };
                let per_rev = rate / rpm;
                if entering && rpm > 0. {
                    let entry = if vertical { &mut row.slowest_plunge } else { &mut row.slowest_ramp };
                    if entry.is_none_or(|prev| per_rev < prev.rate / prev.rpm) { *entry = Some(sample); }
                }
                if engaged && !plunge_entry && m.feed.is_some() {
                    let (lo, hi) = row.rates.get_or_insert((rate, rate));
                    *lo = lo.min(rate);
                    *hi = hi.max(rate);
                    if rpm > 0. {
                        let (low, high) = row.chips.get_or_insert((sample, sample));
                        if per_rev < low.rate / low.rpm { *low = sample; }
                        if per_rev > high.rate / high.rpm { *high = sample; }
                    }
                }
                if (engaged || entering) && rpm > 0. && !m.rapid
                    && let Some(&(base, target_rate)) = floors.get(m.slot).and_then(Option::as_ref)
                {
                    if !vertical && rate < target_rate * rpm + 0.001
                        && let Some(op) = program.ops.get(m.op)
                        && matches!(op.kind.as_str(), "contour" | "trace" | "pocket" | "adaptive" | "rest" | "bore")
                        && let Ok(posted) = cam_post::emit::feed(rate).parse::<f64>()
                        && posted > 0. && posted < target_rate * rpm - 1e-7
                    {
                        row.packing.observe(&field, target, m, tip, RateSample { rate: posted, ..sample }, target_rate, &op.kind);
                    }
                    let floor = base * if vertical || plunge_entry { PLUNGE_SHARE } else { 1.0 };
                    // Quantize both comparisons using the actual post spelling.
                    // Only rates close to or below the floor need formatting.
                    if rate < floor * rpm + 0.001
                        && let Ok(posted) = cam_post::emit::feed(rate).parse::<f64>()
                        && posted > 0. && posted / rpm < floor
                    {
                        let seconds = confined_seconds(&field, m, posted);
                        if seconds > 0. {
                            hot = Some((seconds, RateSample { rate: posted, ..sample }, floor));
                        }
                    }
                }
            }
            if let Some((seconds, sample, floor)) = hot {
                row.hot_seconds += seconds;
                if row.hottest.is_none_or(|prev| row.hot_seconds > prev.0) {
                    row.hottest = Some((row.hot_seconds, sample, floor));
                }
            } else {
                row.hot_seconds = 0.;
            }
        }
        if cuts && let Some(op_walk) = walk.get_mut(m.op) {
            if op_walk.cut_rpm.is_none() && spindle_on {
                op_walk.cut_rpm = Some(spindle_rpm);
            }
            if !spindle_on {
                if op_walk.stopped.is_none() {
                    op_walk.stopped = Some((m.index, m.from, spindle_word));
                }
            } else {
                let commanded = program.ops.get(m.op).map_or(0.0, |o| o.rpm);
                // The spindle turns, but not at the speed the operation declares. Half an rpm of
                // tolerance is the word's own rounding (`M3 S15000` is an integer).
                if commanded > 0.0 && (spindle_rpm - commanded).abs() > 0.5 && op_walk.slow.is_none() {
                    op_walk.slow = Some((m.index, m.from, spindle_rpm));
                }
                // The command may have been issued by a preceding operation on this tool.
                if bench.min_rpm.is_some_and(|min| spindle_rpm < min) {
                    op_walk.under.get_or_insert((m.index, m.from, spindle_rpm));
                }
                if bench.max_rpm.is_some_and(|max| spindle_rpm > max + 0.5) && op_walk.over.is_none() {
                    op_walk.over = Some((m.index, m.from, spindle_rpm));
                }
            }
        }
        prev_cut = cuts;
        prev_cut_op = m.op;
        if let Some(w) = deep {
            findings.push(Finding {
                op_name: None,
                kind: "through",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at: w.at,
                into: w.into,
                obstacle: None,
                fixture: None,
                part: None,
                line: m.line,
                why: format!(
                    "this cut goes through material the design leaves as a floor: that floor's underside is z = {:.2} mm and the tool is {:.2} mm below it",
                    w.other, w.into
                ),
                fix: "stop this operation at the floor the design leaves, or cut it in a region that has no floor under it".to_string(),
            });
        }
        if let Some(w) = gouge {
            gouge_moves += 1;
            // A gouge on a pass that was **meant to leave an allowance** is the other half of the
            // sequence: the wall was roughed to leave stock for a finish, and this move took the
            // wall under size instead of stopping at the allowance.
            let allowance = program.ops.get(m.op).map_or(0.0, |o| o.stock_to_leave);
            let fixed = if allowance > MISSED_TOL_MM {
                let id = program.ops.get(m.op).map_or("?", |o| o.id.as_str());
                format!(
                    "cut to the allowance, not through it: `{id}` runs on a wall that was roughed to leave {allowance:.2} mm standing, and this pass takes the wall past the part's own surface — set this operation to `stock_to_leave: {allowance:.2}` (it is the roughing half), or leave the wall to the finishing pass"
                )
            } else {
                "raise this pass to the part's own surface: the depth is past the face the operation was planned to leave".to_string()
            };
            findings.push(Finding {
                op_name: None,
                kind: "gouge",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at: w.at,
                into: w.into,
                obstacle: None,
                fixture: None,
                part: None,
                line: m.line,
                why: if gouge_meant {
                    let id = program.ops.get(m.op).map_or("?", |o| o.id.as_str());
                    format!(
                        "the cutter is {:.2} mm below the surface `{id}`'s own plan leaves here: the operation cuts to z = {:.2} mm and the tool is at z = {:.2} mm — past its own drawing, not merely past the face it is engraved in",
                        w.into, w.other, w.at[2]
                    )
                } else {
                    format!(
                        "the cutter is {:.2} mm below the part's own surface here: the part is at z = {:.2} mm and the tool is at z = {:.2} mm",
                        w.into, w.other, w.at[2]
                    )
                },
                fix: if gouge_meant {
                    "raise this pass to the groove its own operation plans: a groove cut deeper than its width allows is a cut the drawing does not ask for — check the operation's `width`, its `flat_depth` and the bit's tip angle, and cut only to the depth those give".to_string()
                } else {
                    fixed
                },
            });
        }
        // **The shank**, and beside it the length that would reach it. The finding is the failure: it
        // stops the post unless the operator forces it, and `cam.post` records the override in the
        // file's own header. The advisory is a *separate* finding — a warning that names the
        // number the plan would have to change to, or the cutter in the rack that already has it —
        // because advising that a longer tool would reach is not the same as refusing the pass,
        // and a warning never stops a post.
        if let Some(w) = crash {
            let slot = tool.map_or(0, |t| t.number);
            let flute_len = flute.unwrap_or(0.0);
            findings.push(Finding {
                op_name: None,
                kind: "collision",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at: w.at,
                into: w.hit.into,
                obstacle: None,
                fixture: None,
                part: Some(w.hit.part),
                line: m.line,
                why: format!(
                    "the shank above T{slot}'s flutes would enter the wall {:.2} mm at z = {:.2} mm, measured from the material standing there at z = {:.2} mm: the flutes end {flute_len:.2} mm above the tip and the pass beside them is deeper than that, with the shank's edge {:.2} mm inside the wall's face. The whole tool is swept, not only the tip",
                    w.hit.into, w.hit.bottom, w.hit.surface, w.hit.lateral
                ),
                fix: format!(
                    "keep the shank above the surface it passes: cut this part of the pass in shallower steps, or hold a cutter with more than {flute_len:.2} mm of flute — this move needs {:.2} mm",
                    flute_len + w.hit.into
                ),
            });
            if let Some(a) = advice(program, m.slot, Reach::Flute { need: flute_len + w.hit.into }, w.at, m.op, m.index, m.line) {
                findings.push(a);
            }
        }
        if let Some(w) = held {
            let slot = tool.map_or(0, |t| t.number);
            // Which body of the machine's own nose met the wall: a finding that says "the collet
            // and holder" when the 41.6 mm cartridge boss is what hit cannot be acted on — the
            // collar is cleared by more of the same tool, the boss is not.
            let who = w
                .hit
                .body
                .and_then(|b| assemblies.get(m.slot).and_then(|a| a.body_word(b)))
                .unwrap_or("the collet and holder");
            findings.push(Finding {
                op_name: None,
                kind: "collision",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at: w.at,
                into: w.hit.into,
                obstacle: None,
                fixture: None,
                part: Some(w.hit.part),
                line: m.line,
                why: format!(
                    "{who} above T{slot}'s shank would enter the wall {:.2} mm at z = {:.2} mm, measured from the material standing there at z = {:.2} mm: that part of the holder starts {:.2} mm above the tip, so the material beside this pass stands higher than the tool reaches, and its edge is {:.2} mm inside the wall's face",
                    w.hit.into,
                    w.hit.bottom,
                    w.hit.surface,
                    w.hit.above,
                    w.hit.lateral
                ),
                fix: format!(
                    "shorten the cut or hold a longer tool: this move needs {:.2} mm from the tip to that part of the holder and T{slot} offers {:.2} mm",
                    w.hit.above + w.hit.into,
                    w.hit.above
                ),
            });
            if let Some(a) = advice(
                program,
                m.slot,
                Reach::Gauge { now: w.hit.above, extra: w.hit.into },
                w.at,
                m.op,
                m.index,
                m.line,
            ) {
                findings.push(a);
            }
        }
        if let Some(w) = fast {
            findings.push(Finding {
                op_name: None,
                kind: "rapid_into_material",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at: w.at,
                into: w.into,
                obstacle: None,
                fixture: None,
                part: None,
                line: m.line,
                why: format!(
                    "a rapid is {:.2} mm below material that is still standing at this point in the program: its surface is z = {:.2} mm and the tool is at z = {:.2} mm",
                    w.into, w.other, w.at[2]
                ),
                fix: "lift this rapid above the stock — the clearance height, not the cut's own Z — before it moves in X/Y".to_string(),
            });
        }
        if let Some(w) = tab {
            findings.push(Finding {
                op_name: None,
                kind: "collision",
                severity: "failure",
                op: m.op,
                mover: m.index,
                at: w.at,
                into: w.into,
                obstacle: None,
                fixture: None,
                part: None,
                line: m.line,
                why: format!(
                    "a holding tab is cut {:.2} mm below its top: the tab's top is z = {:.2} mm and the tool is at z = {:.2} mm",
                    w.into, w.other, w.at[2]
                ),
                fix: "run this operation before the one that leaves the tabs, or keep its depth above the tab's top".to_string(),
            });
        }
        let changed = if let Some(observer) = monitor.as_mut()
            && observer.begin(m, rpm, rate.unwrap_or_default(), engaged)
        {
            if sweep == VerificationSweep::DepthOnly {
                field.sweep_observed::<true>(level, from, to, r, tip, observer)
            } else {
                field.sweep_observed::<false>(level, from, to, r, tip, observer)
            }
        } else {
            match sweep {
                VerificationSweep::DepthOnly => field.sweep_at_level::<true>(level, from, to, r, tip, 0.0, 1.0),
                VerificationSweep::Full => field.sweep_at_level::<false>(level, from, to, r, tip, 0.0, 1.0),
                #[cfg(test)]
                VerificationSweep::Reference => field.sweep_reference(from, to, r, tip),
            }
        };
        if let Some(rect) = changed {
            op_cut = Some(op_cut.map_or(rect, |c| c.union(rect)));
        }
    }
    if let Some(view) = observer {
        view.before_move(program.moves.len(), &field);
    }
    if let Some(k) = open_op {
        plant_tabs(&mut tabs, program, k, op_cut, op_floor, &field);
    }

    // **The other half of the part's comparison: what is still standing.** Every check above asks
    // whether the tool went somewhere it should not; this one asks the complement — whether the
    // stock still stands anywhere the design says it must not, once the whole program has run. It
    // is the last question because it is a question about the finished stock, not about a move.
    let (missed, missed_cells, missed_places, swept) = match target {
        Some(target) if uncut => missed_reading(level, target, &field, stock[2], program, declined),
        _ => (Vec::new(), 0, 0, None),
    };
    for hits in clamps.into_values() {
        if let Some(mut warning) = hits.worst {
            warning.why.push_str(&format!(
                ". {} affected moves, first {}, last {}. Minimum radial clearance to the hole edge: {:.3} mm",
                hits.count, hits.first, hits.last, hits.gap
            ));
            findings.push(warning);
        }
    }
    findings.extend(missed);

    // The cut each operation was given, against the material's own numbers for its cutter.
    let band = band_for(&bench.material);
    for (k, op) in program.ops.iter().enumerate() {
        let Some(tool) = program.tools.get(op.tool) else { continue };
        let first = program.moves.iter().find(|m| m.op == k);
        let at = first.map_or([0.0; 3], |m| m.from);
        let mover = first.map_or(0, |m| m.index);
        // The line this operation starts on: the line a finding about the operation's numbers
        // sends the operator to.
        let first_line = first.map_or(0, |m| m.line);
        let mut said: Vec<String> = Vec::new();
        if let Some(preset) = tool.preset_stepdown
            && op.stepdown > preset * (1.0 + LOAD_SHARE)
        {
            said.push(format!(
                "it takes {:.2} mm per pass where the {:.2} mm tool's material preset says {:.2} mm",
                op.stepdown,
                tool.radius * 2.0,
                preset
            ));
        }
        if let Some(preset) = tool.preset_stepover
            && op.stepover > preset * (1.0 + LOAD_SHARE)
        {
            said.push(format!("it steps over {:.2} mm where that preset says {:.2} mm", op.stepover, preset));
        }
        if op.stepover >= tool.radius * 2.0 * 0.95 && op.stepover > 0.0 {
            said.push(format!("it steps over {:.2} mm on a {:.2} mm cutter, a full-width slot", op.stepover, tool.radius * 2.0));
        }
        if !said.is_empty() {
            findings.push(Finding {
                op_name: None,
                kind: "load",
                severity: "warning",
                op: k,
                mover,
                at,
                into: 0.0,
                obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                why: format!("`{}` cuts harder than the cutter is set up for: {}", op.id, said.join("; ")),
                fix: "cut it at the numbers its material preset publishes, or pick the cutter the numbers belong to".to_string(),
            });
        }
        // **A pass deeper than the flutes.** The planner refuses this, and a program that reached
        // here by another road — a hand-written operation, an imported depth — is judged here too.
        if let Some(l) = tool.flute_length
            && op.stepdown > l + 1e-9
        {
            findings.push(Finding {
                op_name: None,
                kind: "exceeds_flute",
                severity: "failure",
                op: k,
                mover,
                at,
                into: op.stepdown - l,
                obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                why: format!(
                    "`{}` takes {:.2} mm per pass on a cutter with {:.2} mm of flute: the shank below the holder is in the wall for the last {:.2} mm of every pass",
                    op.id,
                    op.stepdown,
                    l,
                    op.stepdown - l
                ),
                fix: format!("set the stepdown to {:.2} mm or less, or hold a cutter with longer flutes", l),
            });
        } else if let Some((over, mover, line, at)) = walk.get(k).and_then(|w| w.wall)
            && let Some(l) = tool.flute_length
        {
            findings.push(Finding {
                op_name: None, kind: "exceeds_flute", severity: "failure", op: k,
                mover, line, at, into: over, obstacle: None, fixture: None, part: None,
                why: format!("{} cuts {:.2} mm below a standing wall crest with {l:.2} mm of flute. The shank lacks radial relief over the last {over:.2} mm", op.id, l + over),
                fix: format!("use at least {:.2} mm of flute, a cutter with 0.5 mm radial relief, or another setup", l + over),
            });
        }
        // **The spindle.** Three questions the geometry cannot answer, each its own kind so the
        // operator can see which one fired: whether the spindle is turning when the cutter meets
        // the work (`spindle`), at the speed the operation declares (`spindle_speed`), and whether
        // the feed is inside what the cutter and the machine will take (`feed_ceiling`).
        //
        // A **failure**, all three. A stopped cutter is dragged through the work rather than cutting
        // it; a speed the operation did not ask for puts the chip load and the surface speed off by
        // that ratio; and a feed past the machine's clamp is not the feed the job was planned at,
        // because the controller clips it silently. These are not style advice about a cut — they
        // are the cutter breaking.
        let words = program.spindle.as_deref().unwrap_or(&[]);
        if let Some(walk_op) = walk.get(k) {
            // A word written with the cutter still in the work. The moves after it are what find
            // the state it leaves, so this is said once, at the word.
            if let Some(&wi) = walk_op.interrupts.first() {
                let w = &words[wi];
                let cut_move = w.at_move.saturating_sub(1);
                let cut_at = program.moves.get(cut_move).map_or(at, |m| m.to);
                let (what, state) = if w.word.turning() {
                    ("changed", format!("to {:.0} rpm", w.word.rpm))
                } else {
                    ("stopped", "dead".to_string())
                };
                findings.push(Finding {
                    op_name: None,
                    kind: "spindle",
                    severity: "failure",
                    op: k,
                    mover: w.at_move,
                    at: cut_at,
                    into: 0.0,
                    obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                    why: format!(
                        "`{}` writes `{}` at move {}, with the cutter still in the work: move {cut_move} removes material and this operation cuts again after the word, so the spindle is {what} mid-cut ({state})",
                        op.id,
                        w.word.line(),
                        w.at_move
                    ),
                    fix: format!(
                        "move `{}` after this operation's retract — a spindle word belongs between operations, not inside one — or end `{}` at move {cut_move} and start the next operation with its own `M3`",
                        w.word.line(),
                        op.id
                    ),
                });
            } else if let Some((mover, at_stop, last)) = walk_op.stopped {
                let reason = match last.and_then(|i| words.get(i)) {
                    None => "the program writes no spindle word at all, so nothing in it turns the cutter on".to_string(),
                    Some(w) => format!("the last spindle word before it is `{}` at move {}", w.word.line(), w.at_move),
                };
                let start = if op.rpm > 0.0 {
                    format!(
                        "start it before this move — `M3 S{:.0}` and the post's own `G4` dwell in front of the operation, which is the {:.0} rpm `{}` declares",
                        op.rpm, op.rpm, op.id
                    )
                } else {
                    "start it before this move — `M3 S<rpm>` and the post's `G4` dwell in front of the operation, at a speed the cutter's material preset publishes (`rpm` on the operation says nothing today)".to_string()
                };
                findings.push(Finding {
                    op_name: None,
                    kind: "spindle",
                    severity: "failure",
                    op: k,
                    mover,
                    at: at_stop,
                    into: 0.0,
                    obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                    why: format!(
                        "`{}` removes material at move {mover} with the spindle stopped: {reason}. A cutter that is not turning is dragged through the work at {:.0} mm/min instead of cutting it — it chatters, then it snaps, and the wall it leaves is not a wall",
                        op.id, op.feed
                    ),
                    fix: format!("{start}, and re-post: the cutter has to be turning at speed before it touches the work"),
                });
            }
            // The spindle turns, but not at the speed the operation declares.
            if let Some((mover, at_speed, rpm)) = walk_op.slow {
                let (which, ratio) = if rpm < op.rpm { ("slower", op.rpm / rpm) } else { ("faster", rpm / op.rpm) };
                findings.push(Finding {
                    op_name: None,
                    kind: "spindle_speed",
                    severity: "failure",
                    op: k,
                    mover,
                    at: at_speed,
                    into: 0.0,
                    obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                    why: format!(
                        "`{}` declares {:.0} rpm and the program turns the spindle at {:.0} rpm at move {mover} — {ratio:.2}× {which} than the operation says. The chip load and the surface speed are both off by that ratio, so the numbers this operation was planned with are not the numbers it cuts at",
                        op.id, op.rpm, rpm
                    ),
                    fix: format!(
                        "command the operation's own speed — `M3 S{:.0}` in front of this move — or set `{}`'s `rpm` to {:.0} if {:.0} rpm is what the cut should run at",
                        op.rpm, op.id, rpm, rpm
                    ),
                });
            }
            // Outside the profile's speed range the firmware may clamp silently.
            if let Some((mover, at_speed, rpm)) = walk_op.under
                && let Some(min) = bench.min_rpm
            {
                findings.push(Finding {
                    op_name: None, kind: "spindle_speed", severity: "failure", op: k, mover, at: at_speed,
                    into: 0.0, obstacle: None, fixture: None, part: None, line: first_line,
                    why: format!("{rpm} rpm is below spindle.min_rpm ({min} rpm). The firmware clamp changes chip load."),
                    fix: format!("command at least {min} rpm and recheck cutting and entry feeds"),
                });
            }
            if let Some((mover, at_speed, rpm)) = walk_op.over
                && let Some(max) = bench.max_rpm
            {
                let profile = if bench.machine.is_empty() {
                    String::new()
                } else {
                    format!(" of the `{}` profile", bench.machine)
                };
                findings.push(Finding {
                    op_name: None,
                    kind: "spindle_speed",
                    severity: "failure",
                    op: k,
                    mover,
                    at: at_speed,
                    into: 0.0,
                    obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                    why: format!(
                        "the spindle runs at {rpm:.0} rpm at move {mover}, above the {max:.0} rpm this machine's spindle turns (`spindle.max_rpm`{profile}): the firmware clamps it silently, so the cut runs at {max:.0} rpm whatever the file says",
                    ),
                    fix: format!("command {max:.0} rpm or less — the profile's own `spindle.max_rpm`"),
                });
            }
        }
        // Only synthetic or legacy descriptions lacking per-move rates
        // need a nominal fallback. An air-only pass has no chip load.
        let nominal = if walk.get(k).is_some_and(|w| w.has_move_rates) { 0.0 } else { op.feed };
        let (min_feed, max_feed) = walk.get(k).and_then(|w| w.rates).unwrap_or((nominal, nominal));
        // **The feed ceiling.** Independent of the material band, which is advice: these are the two
        // numbers a feed cannot pass. The machine's own clamp — Makera's post clamps X and Y to
        // 3 000 mm/min — and the heaviest chip the cutter's maker published, which is a *tool*
        // number and applies whatever the blank is made of.
        let profile = if bench.machine.is_empty() {
            String::new()
        } else {
            format!(" of the `{}` profile", bench.machine)
        };
        if let Some(max) = bench.max_feed_xy.filter(|m| m.is_finite() && *m > 0.0)
            && max_feed > max + 1e-6
        {
            findings.push(Finding {
                op_name: None,
                kind: "feed_ceiling",
                severity: "failure",
                op: k,
                mover,
                at,
                into: 0.0,
                obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                why: format!(
                    "`{}` feeds {:.0} mm/min, above the {max:.0} mm/min the machine's own profile clamps X and Y to (`feeds.max_feed_xy`{profile}): the controller clips the feed silently, so the chipload this operation was planned at is not the one that cuts",
                    op.id, max_feed
                ),
                fix: format!("set `{}`'s feed to {max:.0} mm/min or less", op.id),
            });
        }
        // A plunge is held to the profile's own Z rate; a profile that publishes none — the C1 does
        // not — falls back to the XY clamp, which is the same fallback `machine.rs` checks a job
        // against.
        let z_max = bench.max_feed_z.or(bench.max_feed_xy).filter(|m| m.is_finite() && *m > 0.0);
        if let Some(max) = z_max
            && op.plunge > max + 1e-6
        {
            let field = if bench.max_feed_z.is_some() {
                "feeds.max_feed_z"
            } else {
                "feeds.max_feed_xy, which is what a profile with no Z rate falls back to"
            };
            findings.push(Finding {
                op_name: None,
                kind: "feed_ceiling",
                severity: "failure",
                op: k,
                mover,
                at,
                into: 0.0,
                obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                why: format!(
                    "`{}` plunges at {:.0} mm/min, above the {max:.0} mm/min the machine's own profile allows in Z (`{field}`{profile})",
                    op.id, op.plunge
                ),
                fix: format!("plunge `{}` at {max:.0} mm/min or less", op.id),
            });
        }
        // **The spindle's watts.** Every question above is kinematic — a chip per tooth, a feed, a
        // speed, a depth against a flute — and not one of them asks what the cut *costs*. A Ø12.7
        // cutter full-depth in pine at 3 000 mm/min is inside every band this build holds and still
        // asks a 200 W spindle for more than twice what it has; the cut stalls the motor or burns
        // the work, and nothing above would have said a word. This is the first check that reads
        // `spindle.power_w`.
        //
        // **What the number is.** `power_w` is the motor's *input* rating — `machine.rs`'s own field
        // doc says so, and the profile records that Makera publishes no torque curve at all
        // (`unknowns.spindle.torque_curve`) — so the cutter is credited with
        // [`POWER_SHAFT_SHARE`] of it: 160 W of the C1's 200 W. Treating the nameplate as cutting
        // watts would be exactly the silent assumption this check exists to stop, so the finding
        // prints both numbers and the share it took.
        //
        // Two severities, because the post gate needs the second one: a **warning** from
        // [`POWER_WARN_SHARE`] of the usable power — the cut still runs and the operator is being
        // told what it is costing — and a **failure** at the rating itself, which is the same gate
        // every other failure goes through (`cam.post` and `cam.gcode.export` refuse it unless the
        // operator forces the file, and a forced file is stamped `POSTED OVER A FAILED CHECK`).
        if let Some(p) = power_of(
            &bench.material,
            &op.kind,
            tool.radius * 2.0,
            op.stepdown,
            op.stepover,
            max_feed,
            bench.power_w,
        ) && p.warns()
        {
            let PowerCut { constant, ap, ae, feed, watts, nameplate, ceiling, share, .. } = p;
            let kc = constant.kc;
            let portion = share * 100.0;
            let (severity, into, fault) = if p.fails() {
                (
                    "failure",
                    watts - ceiling,
                    " — over the rating: a spindle asked for more than it has stalls the motor, and the cut that survives burns the work",
                )
            } else {
                (
                    "warning",
                    watts - ceiling * POWER_WARN_SHARE,
                    " — inside it, but past the four fifths this check calls a warning, so there is less than a fifth of the spindle in reserve",
                )
            };
            let deepest = p.deepest_pass();
            let slowest = p.fastest_feed();
            let mat = material_word(&bench.material);
            // **Which limit bound.** Two conflicts are the operator's real decision, and the
            // finding names whichever applies rather than leaving them to be found afterwards.
            //
            // The first: a feed already at the machine's own clamp cannot be slowed to buy power,
            // because the controller clips what the file asks for anyway.
            let clamped = bench
                .max_feed_xy
                .filter(|m| m.is_finite() && *m > 0.0)
                .filter(|m| feed >= *m - 1e-6)
                .map(|m| {
                    format!(
                        " The feed is already at this machine's {m:.0} mm/min clamp (`feeds.max_feed_xy`{profile}), so a slower feed is not a lever here: the depth, or a narrower cut, is the lever."
                    )
                })
                .unwrap_or_default();
            // The second: slowing the feed to hold the watts can drop the chip under the material's
            // band, which for a thermoplastic is the side that ruins the part. Solving for power
            // and solving for the band are two different answers, and this is where the two are
            // read against each other.
            let conflict = match (band, tool.flutes) {
                (Some(b), Some(flutes)) => {
                    match (chip_load(feed, op.rpm, flutes), chip_load(slowest, op.rpm, flutes)) {
                        (Some(now), Some(then)) if now >= b.lo && then < b.lo => format!(
                            " Slowing it to {slowest:.0} mm/min would hold the watts, but each tooth would take {then:.4} mm instead of {now:.4} — under the {lo:.3} mm floor of the {} band, where the edge rubs and a thermoplastic heats the wall instead of cutting it. Take less depth, or raise the rpm, which buys the same chip at a lower feed.",
                            b.name,
                            lo = b.lo
                        ),
                        _ => String::new(),
                    }
                }
                // No band for this material: a feed reduction cannot be judged against a tooth-load
                // floor, and the finding says so instead of advising one as if it had.
                (None, _) => format!(
                    " This build holds no chip-load band for {mat}, so a feed reduction here is not bounded by a tooth-load floor."
                ),
                _ => String::new(),
            };
            // **What kind of number this is.** Three sentences, because there are three kinds of
            // number in [`PowerConstant`] and only one of them may be called published. A derived
            // value names its measurement *and* the factor this build applied; an assumed one says
            // so and prints the figure, so the operator can judge the limit himself.
            let provenance = match constant.basis {
                crate::cmd::cam_verify::Basis::Published => {
                    format!("The specific cutting force is the published {kc:.1} N/mm²: {}", constant.cite)
                }
                crate::cmd::cam_verify::Basis::Derived => format!(
                    "The {kc:.1} N/mm² is **derived**, not measured for {mat}: {}",
                    constant.cite
                ),
                crate::cmd::cam_verify::Basis::Assumed => format!(
                    "The {kc:.1} N/mm² is an **assumption** — this build holds no published figure for {mat} — and it is the number the check used: {}",
                    constant.cite
                ),
            };
            findings.push(Finding {
                op_name: None,
                kind: "power",
                severity,
                op: k,
                mover,
                at,
                into,
                obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                why: format!(
                    "`{}` draws {watts:.0} W at the cutter: {ap:.2} mm deep × {ae:.2} mm wide at {feed:.0} mm/min × {kc:.0} N/mm² of {mat} (the specific cutting force, one mJ/mm³) ÷ 60 000. The `{}` spindle is rated {nameplate:.0} W at the motor — `spindle.power_w` is its *input* rating — and {ceiling:.0} W of that is credited to the cut ({share_pct:.0} % reaches the flutes), so this pass is {portion:.0} % of the cutting power the spindle has{fault}. This is a **continuous** limit, not a torque curve: Makera publishes none, so the profile's watts bound the power a pass averages and say nothing about a second of peak. {provenance}.{clamped}{conflict}",
                    op.id,
                    bench.machine,
                    share_pct = POWER_SHAFT_SHARE * 100.0,
                ),
                fix: if p.fails() {
                    format!(
                        "give `{}` a {deepest:.2} mm stepdown or less, or slow it to {slowest:.0} mm/min or less, or take a narrower bite: this cut costs {watts:.0} W and the spindle has {ceiling:.0} W at the cutter",
                        op.id
                    )
                } else {
                    format!(
                        "this pass runs, but leaves the spindle little in reserve: a {deepest:.2} mm stepdown, a {slowest:.0} mm/min feed, or a narrower cut keeps more of it available for the cut"
                    )
                },
            });
        }
        // The cutter's own ceiling: `feed > rpm × flutes × max chipload`. The speed is the one the
        // program actually runs at — a cutter rated at 20 000 rpm run at 3 000 takes nearly seven
        // times the chip the same feed implies at its rated speed, and that is what no material
        // band can see.
        // Keep aggregate findings anchored to the operation. Rounding F for the post can
        // change which of several nearly equal chips wins without changing the finding.
        let chips = walk.get(k).and_then(|w| w.chips);
        let speed = chips.map(|(_, hi)| hi.rpm).or_else(|| walk.get(k).and_then(|w| w.cut_rpm)).or_else(|| {
            // No spindle model in this description: the operation's own declaration is the only
            // speed there is, and the reply says the spindle was not judged.
            if program.spindle.is_none() {
                Some(op.rpm).filter(|r| *r > 0.0)
            } else {
                None
            }
        });
        if let (Some(heaviest), Some(flutes), Some(rpm)) = (tool.max_chipload, tool.flutes, speed)
            && rpm > 0.0
        {
            let max_feed = chips.map_or(max_feed, |(_, hi)| hi.rate);
            let ceiling = rpm * f64::from(flutes) * heaviest;
            if max_feed > ceiling + 1e-6 {
                let per_tooth = max_feed / (rpm * f64::from(flutes));
                let needed = max_feed / (heaviest * f64::from(flutes));
                findings.push(Finding {
                    op_name: None,
                    kind: "feed_ceiling",
                    severity: "failure",
                    op: k,
                    mover,
                    at,
                    into: 0.0,
                    obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                    why: format!(
                        "`{}` feeds {:.0} mm/min at {rpm:.0} rpm on {flutes} flute(s): {per_tooth:.4} mm per tooth, above the {heaviest:.4} mm per tooth that the Ø{:.2} mm cutter's own presets ever take. No material's band excuses a chip that big — at {rpm:.0} rpm this cutter tops out at {ceiling:.0} mm/min",
                        op.id, max_feed, tool.radius * 2.0
                    ),
                    fix: format!(
                        "slow `{}` to {ceiling:.0} mm/min or less at {rpm:.0} rpm, or raise the spindle to {needed:.0} rpm so the same feed takes {heaviest:.4} mm a tooth",
                        op.id
                    ),
                });
            }
        }
        // **The chip load.** Feed over `rpm × flutes` is what one tooth takes per turn; outside
        // the band for this material the cut either rubs or overloads the cutter. A warning:
        // the numbers are a recommendation, not a limit, and no byte of the posted program moves.
        let low = chips.map_or((min_feed, op.rpm), |(lo, _)| (lo.rate, lo.rpm));
        let high = chips.map_or((max_feed, op.rpm), |(_, hi)| (hi.rate, hi.rpm));
        for (feed, rpm) in [Some(low), (high != low).then_some(high)].into_iter().flatten() {
            let Some(band) = band else { break };
            // No flute count is no judgement: a chip load divided by a placeholder is a number
            // about the engine, not about the cutter, and a warning drawn from it would teach an
            // operator to click past this check.
            let Some(flutes) = tool.flutes else { continue };
            let Some(per_tooth) = chip_load(feed, rpm, flutes) else { continue };
            if per_tooth < band.lo || per_tooth > band.hi {
                let (into, what) = if per_tooth > band.hi {
                    (per_tooth - band.hi, "heavier than")
                } else {
                    (band.lo - per_tooth, "lighter than")
                };
                findings.push(Finding {
                    op_name: None,
                    kind: "chipload",
                    severity: "warning",
                    op: k,
                    mover,
                    at,
                    into,
                    why: format!(
                        "`{}` feeds {:.0} mm/min at {:.0} rpm on {} flute(s) on a Ø{:.2} mm cutter: that is {:.4} mm per tooth, {what} the {:.3}–{:.3} mm band this build uses for {}",
                        op.id, feed, rpm, flutes, tool.radius * 2.0, per_tooth, band.lo, band.hi, band.name
                    ),
                    fix: if per_tooth > band.hi {
                        format!("slow the feed to {:.0} mm/min or less, or raise the rpm, so each tooth takes {:.3}–{:.3} mm", band.hi * rpm * f64::from(flutes), band.lo, band.hi)
                    } else {
                        format!("raise the feed to {:.0} mm/min or more, or lower the rpm: a tooth taking less than {:.3} mm rubs instead of cutting", band.lo * rpm * f64::from(flutes), band.lo)
                    },
                    obstacle: None,
                fixture: None,
                part: None,
                line: first_line,
                });
            }
        }
        // **The other side of the chip-load question, and for a thermoplastic the side that costs
        // the part.** The band above is one wide range covering every cutter the library publishes,
        // so its floor (0.015 mm/tooth for PVC) sits far below where a resin stops cutting: at that
        // chip the edge has been sliding for a decade of heat before the band says a word. This
        // compares the cut with **the material's own number for this cutter** instead — 0.032 mm of
        // chip per mm of diameter, so 0.10 mm/tooth on a Ø3.175 mm single flute — and says what
        // happens underneath it. A **warning**: a feed is the operator's to dial, and the program is
        // still one that runs.
        //
        // A metal is not judged here at all: aluminum loses its edge on the high side, and its own
        // numbers are the build's defaults (see [`rubs_when_thin`]).
        let flutes = tool.thermal_flutes();
        if let Some((sample,seconds,limit,contour)) = walk.get(k).and_then(|w| w.packing.peak) {
            let teeth = f64::from(flutes);
            findings.push(Finding {
                op_name: None, kind: if contour { "thermoplastic_melt_risk" } else { "chip_packing" },
                severity:"warning", op:k, mover:sample.mover, at:sample.at, line:sample.line, into:0.,
                obstacle:None, fixture:None, part:None,
                why:format!("{} T{} — {:.1} s of {} below the anti-melt target. F{:.1}/S{:.0} gives {:.5} mm/tooth, target {:.5}.",
                    op.id,tool.number,seconds,if contour { "wall cutting" } else { "confined cutting without a clearing lift" },
                    sample.rate,sample.rpm,sample.rate/sample.rpm/teeth,limit/teeth),
                fix: if contour { "Reduce RPM within the cutter limits and check the finish feed." }
                    else { "Open with a larger cutter, check RPM and lift above the cavity between depth bands." }.into(),
            });
        }
        if let Some((seconds, sample, floor)) = walk.get(k).and_then(|w| w.hottest)
            && seconds >= 1.0 - 1e-6 && flutes > 0
        {
            findings.push(Finding {
                op_name: None, kind: "thermal_rubbing", severity: "warning", op: k,
                mover: sample.mover, at: sample.at, line: sample.line, into: 0.0,
                obstacle: None, fixture: None, part: None,
                why: format!("{}: {:.1} s of confined cutting below the rubbing floor. F{:.1} at {:.0} rpm gives {:.5} mm/tooth (floor {:.5}). Plastic can melt and weld to the cutter.",
                    op.id, seconds, sample.rate, sample.rpm, sample.rate / sample.rpm / f64::from(flutes), floor / f64::from(flutes)),
                fix: format!("Check chip evacuation. At this RPM stay above F{:.1}, or reduce RPM and recheck cutter and power limits.", floor * sample.rpm),
            });
        }
        if let Some(flutes) = tool.flutes {
            let diameter = tool.radius * 2.0;
            let (min_feed, rpm) = low;
            if let Some(thin) = thin_feed(&bench.material, diameter, rpm, min_feed, flutes) {
                let teeth_per_min = rpm * f64::from(flutes);
                let round_up = thin.expected * teeth_per_min;
                let nominal_chip = op.feed / teeth_per_min;
                let risk = if thin.per_tooth < thin.hazard {
                    "In the rubbing/melting hazard band."
                } else {
                    "At or above the hazard threshold."
                };
                findings.push(Finding {
                    op_name: None,
                    kind: "chipload_under",
                    severity: "warning",
                    op: k,
                    mover,
                    at,
                    into: thin.expected - thin.per_tooth,
                    why: format!(
                        "`{}` in {} at {:.0} rpm. Minimum engaged chip {:.4} mm/tooth (F{min_feed:.0}), nominal {nominal_chip:.4} mm/tooth (F{:.0}). \
                         Below preferred preset (80% threshold, preset {:.4} mm/tooth). {risk} Below {:.4} mm/tooth (30% of preset), \
                         rubbing can melt the plastic and leave strings of swarf. Preset feed F{round_up:.0}.",
                        op.id, material_word(&bench.material), rpm, thin.per_tooth, op.feed, thin.expected, thin.hazard
                    ),
                    fix: format!("check engagement and machine limits before increasing feed toward F{round_up:.0} or reducing rpm"),
                    obstacle: None,
                    fixture: None,
                    part: None,
                    line: first_line,
                });
            }
            // **The plunge, judged on its own.** A Z-only descent cuts at the one place on the
            // cutter with no surface speed, so the material's own plunge rule is a third of its
            // feed. A program that plunges a few hundredths of a millimetre per tooth at every
            // section seam is polishing rather than entering, and the repair is a heavier plunge
            // **or an entry that is not a plunge at all** — so the finding says which of the two
            // this operation does today.
            let Some(row) = walk.get(k) else { continue };
            for (entry, sample) in [(Entry::Ramp, row.slowest_ramp), (Entry::Straight, row.slowest_plunge)] {
                let Some(RateSample { rate, rpm, mover, line, at }) = sample else { continue };
                let Some(thin) = thin_plunge(&bench.material, diameter, rpm, rate, flutes) else { continue };
                let enough = thin.expected * rpm * f64::from(flutes);
                let verb = match entry {
                    Entry::Straight => "plunges straight down",
                    Entry::Ramp => "ramps in",
                };
                let fix = match entry {
                    Entry::Straight => format!(
                        "plunge at about F{enough:.0} mm/min at {:.0} rpm ({:.4} mm per tooth), or ramp in instead — \
                         the entry is a Z-only descent today",
                        rpm, thin.expected
                    ),
                    Entry::Ramp => format!(
                        "the entry ramps, but the ramp feed is still {:.0} mm/min: check for {:.4} mm per \
                         tooth, or drop the descent at about F{enough:.0} mm/min",
                        rate, thin.expected
                    ),
                };
                findings.push(Finding {
                    op_name: None,
                    kind: "plunge_under",
                    severity: "warning",
                    op: k,
                    mover,
                    at,
                    into: thin.expected - thin.per_tooth,
                    why: format!(
                        "`{}` {verb} at {:.0} mm/min on {:.0} rpm and {} flute(s): {:.4} mm per tooth, where a plunge \
                         is held to a third of the material's own chip for the cutter — {:.4} mm per tooth in {} (a \
                         third of the {:.4} a Ø{:.3} mm cutter takes side-on) — the hazard threshold is {:.4} mm per tooth. A thermoplastic \
                         can heat below that threshold. At the centre of a plunging cutter, rubbing \
                         can polish the floor and re-weld the swarf behind the tip",
                        op.id,
                        rate,
                        rpm,
                        flutes,
                        thin.per_tooth,
                        thin.expected,
                        material_word(&bench.material),
                        thin.expected / PLUNGE_SHARE,
                        diameter,
                        thin.hazard
                    ),
                    fix,
                    obstacle: None,
                    fixture: None,
                    part: None,
                    line,
                });
            }
        }
    }

    let flex = monitor.map_or_else(Vec::new, |observer| observer.finish(&mut findings));
    // **Failures first, then the worst of each kind.** The list is cut to `limit` right after this
    // sort and the verdict is read off what the cut left, so the order decides what the check can
    // say: a warning that outranked a failure would take the failure's place in the list and the
    // program would be judged on advice. Severity leads; the kind's own rank and its depth follow.
    findings.sort_by(|a, b| {
        (a.severity != "failure")
            .cmp(&(b.severity != "failure"))
            .then(a.rank().cmp(&b.rank()))
            .then(b.into.total_cmp(&a.into))
            .then(a.mover.cmp(&b.mover))
    });
    let warnings = findings.iter().filter(|f| f.severity == "warning").count();
    // **Counted over everything found, before the cut.** This is the number the post's gate quotes
    // back to the operator, so it is taken from the findings themselves rather than inferred from
    // how many the reply printed and how many it left out.
    let failures = findings.iter().filter(|f| f.severity == "failure").count();
    // **What the assembly cleared, in one line per tool.** The other half of the collision check,
    // and the half a clean job never used to see: a program the check passed said nothing about the
    // holder at all, so "the holder clears the wall by 4.31 mm" and "the holder was never looked
    // at" were the same reply. It is built from the least gap each part kept over every cell the
    // tool could reach, so it is the true closest approach, not a sample.
    let clearance: Vec<String> = program
        .tools
        .iter()
        .enumerate()
        .filter_map(|(k, t)| least.get(k).and_then(|c| c.as_ref()).and_then(|c| clearance_line(t, c)))
        .collect();
    let more = findings.len().saturating_sub(limit);
    findings.truncate(limit);
    #[allow(clippy::cast_precision_loss)]
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    Report {
        flex,
        findings,
        more,
        warnings,
        failures,
        clearance,
        moves: program.moves.len(),
        rapid_moves,
        cells: nx * ny,
        cell_mm,
        gouge_moves,
        gouge_cells,
        clearance_moves,
        clearance_cells,
        below_table_moves,
        obstacle_moves,
        fixture_moves,
        missed_cells,
        missed_places,
        swept,
        granular_cells,
        ms,
    }
}

/// The one line a tool's assembly is cleared by: how far its shank and its collet and holder kept
/// out of the work, at the closest either came over the whole program, in millimetres.
///
/// Written per part because the two are different questions — the shank starts where the flutes
/// end and the nut where the tool ends, and an operator reads a collision against the height it
/// happened at. A part the tool does not state is named as unmeasured rather than left out: "the
/// collet and holder were not measured" is a limit, and silence reads as a pass.
///
/// `None` when a part is **in** the material: that is a finding, and a line saying it clears by
/// −2.30 mm would be the same fact in the wrong channel.
fn clearance_line(t: &ToolDims, c: &Clearance) -> Option<String> {
    let gap = |g: Gap| {
        format!(
            "{:.2} mm (tip at x = {:.2}, y = {:.2}, z = {:.2} mm, material standing at z = {:.2} mm)",
            g.mm, g.at[0], g.at[1], g.at[2], g.surface
        )
    };
    let mut said: Vec<String> = Vec::new();
    match c.shank {
        Some(g) if g.mm < -GOUGE_TOL_MM => return None,
        Some(g) => said.push(format!("the shank above its flutes clears by {}", gap(g))),
        None => said.push("the shank was not measured (no flute length)".to_string()),
    }
    match c.holder {
        Some(g) if g.mm < -GOUGE_TOL_MM => return None,
        Some(_) => {}
        None => said.push("the collet and holder were not measured (no overall length)".to_string()),
    }
    // **The holder by its bodies.** A machine whose nose has been measured is not one cylinder,
    // and the operator needs the number for the part that would hit them: a 4th-axis part is
    // cleared by the Ø16.6 mm collar by one figure and by the 41.6 × 41.8 mm cartridge boss by
    // another. Naming each is what makes "the holder clears" a measurement rather than a mood;
    // a machine no profile describes keeps the single line it had.
    if c.holder.is_some() && !c.bodies.is_empty() {
        for b in &c.bodies {
            said.push(format!("{} clears by {}", b.word, gap(b.gap)));
        }
    } else if let Some(g) = c.holder {
        said.push(format!("the collet and holder clear by {}", gap(g)));
    }
    Some(format!(
        "T{} (Ø{:.2} mm {}): {} — the closest each came over the whole program",
        t.number,
        t.radius * 2.0,
        t.tip.word(),
        said.join(", ")
    ))
}

/// The millimetres of material one tooth takes per turn: `feed / (rpm × flutes)`.
///
/// `None` when the numbers cannot make one — a feed of zero, a spindle that never turns, a tool
/// with no flute count — rather than dividing by zero and reporting nonsense.
fn chip_load(feed: f64, rpm: f64, flutes: u32) -> Option<f64> {
    if flutes == 0 || feed <= 0.0 || rpm <= 0.0 {
        return None;
    }
    let per_tooth = feed / (rpm * f64::from(flutes));
    per_tooth.is_finite().then_some(per_tooth)
}

/// The blank's material as a finding says it: the job's own spelling, trimmed, and set in capitals
/// when it is one of the resins whose abbreviation is their name (`pvc` → `PVC`, `abs` → `ABS`). A
/// material the library has no band for keeps whatever the job called it, because a finding about
/// pine that says `PINEWOOD` would be inventing a word the job did not write.
fn material_word(material: &str) -> String {
    let word = material.trim();
    match band_for(word).map(|b| b.name) {
        Some("pvc" | "cpvc" | "abs") => word.to_uppercase(),
        _ => word.to_string(),
    }
}

/// How a cutter gets into the work, read off the program rather than assumed.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Entry {
    /// A move that drops Z without moving X or Y: the cutter's centre goes down the wall, where its
    /// surface speed is zero.
    Straight,
    /// A descent that travels while it drops (a ramp, or a helix round a bore): the flank is doing
    /// the cutting the whole way down, so the same Z rate takes a real chip.
    Ramp,
}

/// Read the holding tabs a finished operation left: the cells it cut to its floor less the tab's
/// own height are the tab's top, and their surface is what later moves must not cut below.
fn plant_tabs(tabs: &mut HashMap<usize, f64>, program: &Program, op: usize, rect: Option<CellRect>, floor: f64, field: &Field) {
    let Some(op_meta) = program.ops.get(op) else { return };
    let Some(height) = op_meta.tab_height else { return };
    let Some(rect) = rect else { return };
    if !(height.is_finite() && height > 0.0 && floor.is_finite()) {
        return;
    }
    let want = -floor - height;
    let [cw, ch] = field.cell_size();
    let cell = cw.max(ch).max(1e-9);
    let has_bridges = !op_meta.tab_bridges.is_empty();
    let bridge_tol = cell * 0.75;
    let mut found: Vec<(usize, usize, f64)> = Vec::new();
    for j in rect.j0..rect.j1.min(field.ny) {
        #[allow(clippy::cast_precision_loss)]
        let cy = -field.height / 2.0 + (j as f64 + 0.5) * ch;
        for i in rect.i0..rect.i1.min(field.nx) {
            let at = j * field.nx + i;
            let d = field.depth[at];
            if (d - want).abs() <= TAB_TOL_MM {
                if has_bridges {
                    #[allow(clippy::cast_precision_loss)]
                    let cx = -field.width / 2.0 + (i as f64 + 0.5) * cw;
                    let p = P2::new(cx, cy);
                    if !op_meta.tab_bridges.iter().any(|b| cam_core::ops::deburr::dist_to_tab_keepout(p, b) <= bridge_tol) {
                        continue;
                    }
                }
                found.push((i, j, -d));
            }
        }
    }
    // **The tab's core, not the roughing pass's shoulder.** A pass that leaves `stock_to_leave` on
    // the wall leaves its bridges that much wider than the finished wall, and the metal between
    // the finished wall and the rough pass's own path stands at the tab's top too. The finishing
    // pass that takes the allowance off is *supposed* to cut that strip away — it is the wall's
    // allowance, not the tab — so a cell only counts as the tab when the whole band around it
    // stands at the tab's top as well. The band is the largest allowance any operation in the
    // program declares (plus a cell for the grid), so a job of one allowance-free pass erodes by
    // a single cell and still names a bridge cut straight through.
    let allowance = program.ops.iter().map(|o| o.stock_to_leave).fold(0.0_f64, f64::max);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
    let rim = ((allowance.max(0.0) / cell).ceil() as isize) + 1;
    let standing: std::collections::HashSet<usize> = found.iter().map(|(i, j, _)| j * field.nx + i).collect();
    for (i, j, z) in found {
        let core = (-rim..=rim).all(|dj| {
            (-rim..=rim).all(|di| {
                let (xi, yj) = (i as isize + di, j as isize + dj);
                xi >= 0
                    && yj >= 0
                    && xi < field.nx as isize
                    && yj < field.ny as isize
                    && standing.contains(&(yj as usize * field.nx + xi as usize))
            })
        });
        if core {
            tabs.insert(j * field.nx + i, z);
        }
    }
}

/// Even-odd ray-cast containment test for a closed 2D polygon (independent of winding).
fn point_in_closed_polygon(p: P2, poly: &[P2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let a = poly[i];
        let b = poly[j];
        if ((a.y > p.y) != (b.y > p.y)) && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

#[cfg(test)]
#[path = "cam_verify_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests;
