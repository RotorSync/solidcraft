//! The Makera tool library, as data.
//!
//! `crates/engine/tools/makera_tools.json` is generated from the verified catalogue
//! `~/solidcraft-refs/carvera/TOOL_CATALOG.csv` by
//! `crates/engine/tools/gen_makera_tools.py` — the generator sits next to its output, so the
//! library can be regenerated and diffed rather than hand-edited. This module reads it and
//! answers the two questions a CAM job has about a tool: *what is it* (type, diameter, shank,
//! the collet its shank needs) and *what does it run at in this material* (rpm, feed, plunge,
//! stepdown, stepover).
//!
//! Three facts about the source shape everything here:
//!
//! 1. **A tool's `library_number` is a family label, not an ATC slot.** 85 of the 126 tools say
//!    a while the Carvera's rack has six pockets — see [`LibraryTool::library_number`]. A job
//!    renumbers; nothing in this module ever treats the label as a slot.
//! 2. **A drill has no cutting feed in the pack.** Every drill preset has
//!    `use-feed-per-revolution` off and no `v_f` at all: rpm and a plunge rate are all Makera
//!    shipped. [`ToolPreset::feed`] is therefore `None` there, and the engine derives the feed
//!    where a drill operation needs one ([`feed_mm_min`]), instead of a number appearing from
//!    nowhere in the data.
//! 3. **`stepover` in the pack is the expression `tool_diameter/7`.** The catalogue holds the
//!    resolved millimetres and so does this file; the rule is recorded in
//!    [`ToolLibrary::source`] so the provenance survives the rounding.
//!
//! The library is *input*: it says what a tool can run at, never what a job does. Every number
//! a job cuts with is copied into the document's own setup when the job is created, so a design
//! reopened next year plans with the numbers it was set up with even if the library moves.

use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock, RwLock};

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// What a tool in the library cuts like, in the engine's own vocabulary.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ToolKind {
    Flat,
    Ball,
    Drill,
    /// A V-bit for engraving: a pointed tool with a full included [`tip_angle`](LibraryTool::tip_angle).
    Engraving,
    /// A chamfer millbed: a V-bit whose job is a bevel rather than a groove.
    Chamfer,
    /// A thread mill: a multi-flute cutter that cuts a helix.
    ThreadMill,
    /// Not a cutter at all (the two lasers in the pack, which no milling job can use).
    Laser,
}

impl ToolKind {
    /// Every kind this build can plan with, in the order a form offers them.
    pub const ALL: [ToolKind; 7] = [
        ToolKind::Flat,
        ToolKind::Ball,
        ToolKind::Drill,
        ToolKind::Engraving,
        ToolKind::Chamfer,
        ToolKind::ThreadMill,
        ToolKind::Laser,
    ];

    /// A kind as a person or a file spells it: `flat`, `ball`, `drill`, `engraving`, `chamfer`,
    /// `thread_mill`, `laser` — case, spaces and dashes forgiven (`thread mill`, `ThreadMill`).
    pub fn parse(s: &str) -> Option<ToolKind> {
        let key = s.trim().to_ascii_lowercase().replace([' ', '-'], "_");
        Self::ALL.into_iter().find(|k| k.as_str() == key)
    }

    pub fn as_str(self) -> &'static str {
        match self {
            ToolKind::Flat => "flat",
            ToolKind::Ball => "ball",
            ToolKind::Drill => "drill",
            ToolKind::Engraving => "engraving",
            ToolKind::Chamfer => "chamfer",
            ToolKind::ThreadMill => "thread_mill",
            ToolKind::Laser => "laser",
        }
    }

    /// The cutter shape a 2.5D plan can use, or `None` for a tool that cannot cut one.
    ///
    /// `cam-core` knows four shapes, and the one this build cares about here is the **cone**: a
    /// V-bit, a chamfer mill and an engraving bit are one shape whose groove width is a function
    /// of its depth, which is what makes `engrave` and `vcarve` possible at all. A V-bit used to
    /// be planned as a flat cutter of its own waist, which is why nothing could machine lettering.
    /// A thread mill stays flat — what it cuts is a helix, and this build has no operation for
    /// one — and a laser cannot cut anything at all.
    pub fn cam_core(self) -> Option<cam_core::ToolType> {
        match self {
            ToolKind::Flat | ToolKind::ThreadMill => Some(cam_core::ToolType::Flat),
            ToolKind::Engraving | ToolKind::Chamfer => Some(cam_core::ToolType::Cone),
            ToolKind::Ball => Some(cam_core::ToolType::Ball),
            ToolKind::Drill => Some(cam_core::ToolType::Drill),
            ToolKind::Laser => None,
        }
    }
}

/// Where the library's numbers came from, so a reply can say it without a file open.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LibrarySource {
    pub file: String,
    pub sha256: String,
    pub tools: u64,
    /// Every preset the library holds: the catalogue's own plus the thermoplastics of
    /// [`ToolLibrary::provenance`].
    pub presets: u64,
    /// The presets the catalogue file itself publishes, without the thermoplastics this build
    /// adds. `presets - catalogue_presets` is how many numbers came from a curated rule.
    #[serde(default)]
    pub catalogue_presets: u64,
    pub generator: String,
    pub note: String,
}

/// Where a material's numbers came from, when the catalogue does not publish them.
///
/// The tool library carries the catalogue's own presets, which have no provenance here because
/// they have one: the CSV and its sha256 in [`LibrarySource`]. A resin this build adds does not
/// come from that file, so it carries the rule it was computed by and the sources that rule
/// rests on — a CPVC number that cannot say where it came from is a number somebody made up.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MaterialSource {
    /// The material, as a preset's `material` spells it (`PVC`, `CPVC`, `ABS`).
    pub material: String,
    /// The rule every preset of this material was computed by, in one sentence.
    pub rule: String,
    /// The published figures and tables the rule rests on, one entry per source.
    pub cites: Vec<String>,
    /// Which source won where two disagree, and what the material is like to cut.
    pub note: String,
}

/// One material's numbers for one tool.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolPreset {
    /// The material this preset is for, as Makera's library names it (`Aluminum`, `Hardwood`, …).
    pub material: String,
    /// Spindle speed, rpm.
    pub rpm: Option<f64>,
    /// Cutting feed, mm/min. `None` for a drill, which the pack gives no `v_f` for.
    pub feed: Option<f64>,
    /// Feed per revolution, mm/rev. `None` in every preset this pack ships: it records the flag
    /// but never a value. The field exists so a library that does publish one is usable without
    /// a schema change, and so [`feed_mm_min`] has one place to apply the formula.
    pub feed_per_rev: Option<f64>,
    /// Plunge feed, mm/min.
    pub plunge: Option<f64>,
    /// Axial depth of cut per pass, mm.
    pub stepdown: Option<f64>,
    /// Radial engagement between passes, mm (the pack's `tool_diameter/7`).
    pub stepover: Option<f64>,
    /// Material this preset recommends leaving standing on a wall for a finishing pass, mm.
    ///
    /// The catalogue publishes none for any material, so this is `None` on every preset it
    /// carries and a number only on the thermoplastics this build adds. It is a
    /// **recommendation**, never applied by itself: a pocket that leaves stock and then has no
    /// finishing pass posts a part that is that much over size, so the operator asks for the
    /// allowance (`cam.toolpath.add {stock_to_leave}`) rather than having it assumed.
    pub stock_to_leave: Option<f64>,
}

/// What a library row states about a cutter's **engagement** — the two facts a ramped or helical
/// entry rests on — or which of them it leaves unstated.
///
/// This exists because the alternative is a default: cam-core fills an unstated flute length with
/// 12 mm and an unstated flute count with 2, so a planner that consults nothing will happily wind a
/// bit it knows nothing about down a helix. An [`Engagement::Unknown`] row is planned with a
/// straight plunge instead, and the plan prints [`Engagement::Unknown::why`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum Engagement {
    /// Both numbers are stated: the flutes reach this far, and this many teeth take the chip.
    Stated {
        /// Cutting length, mm.
        flute_length: f64,
        /// Teeth.
        flutes: u64,
    },
    /// At least one of them is not known, so no ramp or helix is assumed.
    Unknown {
        /// The fields the row leaves unstated, by name (`flute_length`, `flutes`).
        missing: Vec<String>,
        /// The sentence a plan prints when a descent had to be a plunge because of it.
        why: String,
    },
}

/// One tool of the library.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LibraryTool {
    /// Stable id, `family/tool-name` in the catalogue's own words (`ball-endmills/makera-metal-1-3mm`).
    pub id: String,
    pub family: String,
    pub name: String,
    /// Who made the tool, when the row knows: the catalogue's own tools are Makera's, and a tool
    /// the operator added names their supplier. Absent on a row that does not say.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manufacturer: Option<String>,
    /// The maker's part number, as the operator reads it off the packet. Distinct from
    /// [`name`](Self::name), which is the label the picker lists: a part number is what is
    /// re-ordered, a name is what a person recognises.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_number: Option<String>,
    pub kind: ToolKind,
    /// The Fusion library's own type string, kept because it is what Makera's UI shows.
    pub source_type: String,
    /// Cutting diameter, mm. `None` only for the lasers, which have no geometry.
    pub diameter: Option<f64>,
    /// Corner radius, mm. The pack has no bull-nose tool at all, so this is `None` throughout.
    pub corner_radius: Option<f64>,
    /// Full included tip angle of a V-bit, degrees.
    pub tip_angle: Option<f64>,
    /// The flat at the point of a V-bit, mm.
    pub tip_diameter: Option<f64>,
    pub flutes: Option<u64>,
    /// Cutting length, mm. **Required for a row that can be planned**: it is the height at which
    /// the flutes end and the shank begins, so it decides how deep the cutter can go and what
    /// sweeps the work above the cut. [`validate`] refuses a cutter that does not state one rather
    /// than have a planner fill in a length of its own.
    pub flute_length: Option<f64>,
    /// The shank the collet grips, mm. Absent means the cutter is held by its own diameter; a
    /// stated one is judged (a width greater than zero, one a collet holds), never replaced.
    pub shaft: Option<f64>,
    /// The quick-change collet index (`S2` → 2) the catalogue derived for the shank from the
    /// post's own table.
    pub collet: Option<u64>,
    /// `post-process.number` from the tool library: Makera's default tool number, **not** an ATC
    /// slot. 85 tools carry `1`; a job assigns its own slots.
    pub library_number: Option<i64>,
    pub overall_length: Option<f64>,
    /// The catalogue's own "shoulder length", mm: recorded so a row round-trips and can be read
    /// back against the maker's sheet, **not** a number any geometry consumer models.
    ///
    /// Nothing plans, sweeps or verifies the cutter with it — the assembly's heights are the
    /// flute and overall lengths ([`crate::cmd::cam_assembly::Geometry`]) — so it is presented as
    /// catalogue metadata rather than as a measurement of the head. On the 126-tool pack it is the
    /// flute length on 115 of the 124 rows that state both and differs on nine (the two lasers
    /// state neither); modelling it would mean choosing what the difference means for every one
    /// of those tools, which no source here settles.
    pub shoulder_length: Option<f64>,
    pub thread_pitch: Option<String>,
    pub product_link: Option<String>,
    /// **Where this row's numbers came from**, in words, when they did not come from the catalogue
    /// file [`LibrarySource`] describes: `"the operator's own stock, measured 2026-11-18 (calipers,
    /// no maker's sheet)"`, `"the maker's datasheet, p. 4"`. Absent on a catalogue row, whose
    /// provenance is that file and its digest.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance: Option<String>,
    /// **The fields this row leaves unknown**, by the row's own field names (`flutes`,
    /// `overall_length`), plus the two the catalogue never publishes for any cutter (`helix`,
    /// `coating`). Writing a number nobody measured is how a 12 mm default becomes a cutter nobody
    /// has; naming the gap is what lets the planner refuse to fill it in — the entry planner will
    /// not ramp a cutter whose flutes and flute length are not both stated
    /// ([`LibraryTool::engagement`]), and [`validate`] refuses a row that contradicts its own list.
    ///
    /// Empty on a catalogue row that states everything it is asked for.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unknown: Vec<String>,
    pub presets: Vec<ToolPreset>,
}

impl LibraryTool {
    /// The preset for one material, or the tool's first preset when the material is not one this
    /// tool is published for.
    pub fn preset(&self, material: &str) -> Option<&ToolPreset> {
        self.presets.iter().find(|p| p.material.eq_ignore_ascii_case(material.trim())).or_else(|| self.presets.first())
    }

    /// Whether `field` is one this row explicitly leaves unknown.
    pub fn leaves_unknown(&self, field: &str) -> bool {
        self.unknown.iter().any(|u| u.trim().eq_ignore_ascii_case(field))
    }

    /// **What the entry planner may assume about this cutter**, and the sentence to print when it
    /// may assume nothing.
    ///
    /// A helical or ramped entry rests on two stated facts: how far the flutes reach (the descent
    /// has to stay inside them) and how many teeth take the chip each turn. Neither can be read
    /// off a model number, and cam-core's own default — 12 mm of flute, two teeth — is a planning
    /// number, not a description of anybody's stock. So a row that leaves either of them unstated
    /// (or names it in [`unknown`](Self::unknown)) is reported as [`Engagement::Unknown`]: no
    /// ramp or helix is assumed for it, the descent is a plain plunge, and the plan prints the
    /// missing field as the reason.
    pub fn engagement(&self) -> Engagement {
        let mut missing: Vec<String> = Vec::new();
        if self.leaves_unknown("flute_length") {
            missing.push("flute_length".to_string());
        } else if self.flute_length.is_none_or(|v| !v.is_finite() || v <= 0.0) {
            missing.push("flute_length".to_string());
        }
        if self.leaves_unknown("flutes") {
            missing.push("flutes".to_string());
        } else if self.flutes.is_none_or(|f| f == 0) {
            missing.push("flutes".to_string());
        }
        if missing.is_empty() {
            // Both numbers the geometry rests on are stated. The grind and the coating are not
            // modelled by any planner here, so naming them unknown reports a gap without
            // pretending to act on it.
            return Engagement::Stated {
                flute_length: self.flute_length.unwrap_or(0.0),
                flutes: self.flutes.unwrap_or(0),
            };
        }
        let unrecorded: Vec<&str> = ["helix", "coating"].into_iter().filter(|f| self.leaves_unknown(f)).collect();
        let mut why = format!(
            "`{}` does not state {}, so a helical or ramped entry is not assumed for it: the descent has to stay inside the flutes and be taken by a stated number of teeth",
            self.id,
            missing.join(" or ")
        );
        if !unrecorded.is_empty() {
            why.push_str(&format!(" (and its {} {} not recorded)", unrecorded.join(" and "), if unrecorded.len() == 1 { "is" } else { "are" }));
        }
        Engagement::Unknown { missing, why }
    }

    /// Whether a milling job can use this tool at all.
    pub fn usable(&self) -> bool {
        self.kind.cam_core().is_some() && self.diameter.is_some_and(|d| d > 0.0)
    }

    /// The materials this tool has numbers for.
    pub fn materials(&self) -> Vec<&str> {
        self.presets.iter().map(|p| p.material.as_str()).collect()
    }

    /// The heaviest chip, mm per tooth, any of this tool's own presets ever takes: `feed / (rpm ×
    /// flutes)` of each preset it publishes, the largest of them.
    ///
    /// This is a **tool** number and not a material's. The material's band asks whether a chip is
    /// right for that plastic; this asks what the cutter's maker published numbers up to, which is
    /// the ceiling no permissive preset can excuse a cut past. A cutter sold for a 20 000 rpm
    /// spindle run at 3 000 rpm takes nearly seven times the chip the same feed implies at its
    /// rated speed, and that is the arithmetic a material band cannot see.
    ///
    /// `None` when the tool states no flute count, or every preset gives no feed — the drills in
    /// this pack are the second case, and a drill's chip load comes from the job's own chipload
    /// rather than from a feed in the library.
    #[allow(clippy::cast_precision_loss)]
    #[must_use]
    pub fn max_chipload(&self) -> Option<f64> {
        let flutes = self.flutes.filter(|f| *f > 0)?;
        let mut heaviest: Option<f64> = None;
        for preset in &self.presets {
            let Some(rpm) = preset.rpm.filter(|r| r.is_finite() && *r > 0.0) else { continue };
            let Some(feed) = feed_mm_min(preset, rpm) else { continue };
            let per_tooth = feed / (rpm * flutes as f64);
            if !per_tooth.is_finite() {
                continue;
            }
            heaviest = Some(heaviest.map_or(per_tooth, |h: f64| h.max(per_tooth)));
        }
        heaviest
    }
}

/// The whole library.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolLibrary {
    pub schema: String,
    pub source: LibrarySource,
    /// The citation for every preset the catalogue does not publish, one entry per material.
    /// Empty for a library that adds none.
    #[serde(default)]
    pub provenance: Vec<MaterialSource>,
    pub tools: Vec<LibraryTool>,
}

impl ToolLibrary {
    /// One tool by its id.
    pub fn tool(&self, id: &str) -> Option<&LibraryTool> {
        let wanted = id.trim();
        self.tools.iter().find(|t| t.id.eq_ignore_ascii_case(wanted))
    }

    /// The families the library holds, in catalogue order, with how many tools each has.
    pub fn families(&self) -> Vec<(String, usize)> {
        let mut out: Vec<(String, usize)> = Vec::new();
        for t in &self.tools {
            match out.iter_mut().find(|(f, _)| *f == t.family) {
                Some((_, n)) => *n += 1,
                None => out.push((t.family.clone(), 1)),
            }
        }
        out
    }

    /// Every material any tool in the library has numbers for.
    pub fn materials(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for t in &self.tools {
            for p in &t.presets {
                if !out.iter().any(|m| m.eq_ignore_ascii_case(&p.material)) {
                    out.push(p.material.clone());
                }
            }
        }
        out
    }
}

/// The catalogue as this build ships it: the generated file, parsed once.
static BUILTIN: OnceLock<std::result::Result<ToolLibrary, String>> = OnceLock::new();

const LIBRARY_JSON: &str = include_str!("../tools/makera_tools.json");

/// The built-in catalogue on its own, or why it does not read.
fn builtin() -> std::result::Result<&'static ToolLibrary, String> {
    BUILTIN
        .get_or_init(|| {
            let lib: ToolLibrary = serde_json::from_str(LIBRARY_JSON).map_err(|e| format!("the built-in tool library does not read: {e}"))?;
            if lib.tools.is_empty() {
                return Err("the built-in tool library has no tools".to_string());
            }
            Ok(lib)
        })
        .as_ref()
        .map_err(|e| e.clone())
}

/// Add or replace a row in the operator's file: `true` when it replaced one that was there.
///
/// Retiring a row and then adding it back is the same action, so an id listed as retired is
/// struck off here — otherwise a tool the operator restored would stay invisible.
pub fn upsert(user: &mut UserLibrary, tool: LibraryTool) -> bool {
    let replaced = match user.tools.iter().position(|t| t.id.eq_ignore_ascii_case(&tool.id)) {
        Some(at) => {
            user.tools[at] = tool.clone();
            true
        }
        None => {
            user.tools.push(tool.clone());
            false
        }
    };
    user.retired.retain(|retired| !retired.eq_ignore_ascii_case(&tool.id));
    user.schema = USER_SCHEMA.to_string();
    replaced
}

/// Take a row out of the operator's file: a tool they added leaves it outright, and a catalogue
/// row is retired by id so the catalogue on disk keeps it. `true` when the id was a catalogue row.
pub fn retire(user: &mut UserLibrary, id: &str) -> bool {
    user.tools.retain(|t| !t.id.eq_ignore_ascii_case(id));
    let builtin = is_builtin(id);
    if builtin && !user.retired.iter().any(|r| r.eq_ignore_ascii_case(id)) {
        user.retired.push(id.to_string());
    }
    user.schema = USER_SCHEMA.to_string();
    builtin
}

/// Whether `id` names a tool of the shipped catalogue — as opposed to one the operator added.
/// A catalogue row retired in the operator's file is still a catalogue row: this reads the
/// built-in file alone.
pub fn is_builtin(id: &str) -> bool {
    builtin().is_ok_and(|b| b.tool(id).is_some())
}

/// What the operator's own file contributes, as a reply can state it. The catalogue's
/// [`LibrarySource`] keeps describing the catalogue (its file, digest and row count are still
/// true of it); this says how many rows came from somewhere else.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UserStatus {
    /// The file the operator's tools are kept in, as the engine resolved it.
    pub file: String,
    /// How many rows that file holds.
    pub tools: u64,
    /// How many of them are not in the catalogue: tools the operator added.
    pub added: u64,
    /// How many replace a catalogue row under the same id: tools the operator corrected.
    pub edited: u64,
    /// How many catalogue rows the file retires.
    pub retired: u64,
    /// Why the file could not be read, when it could not. A damaged file never hides the
    /// catalogue: the built-in tools stay usable and the reply says what is wrong.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// A cached read of the catalogue merged with the operator's own tools.
struct Merged {
    library: Arc<ToolLibrary>,
    status: UserStatus,
}

static MERGED: OnceLock<RwLock<Option<Arc<Merged>>>> = OnceLock::new();

fn merged_cache() -> &'static RwLock<Option<Arc<Merged>>> {
    MERGED.get_or_init(|| RwLock::new(None))
}

/// Drop the cached merge, after a tool was added, edited or retired.
///
/// The next [`library`] call re-reads the operator's file, so the rack, the picker, the planner
/// and the tooling page all read one library — the merged one — and a tool added on the page is
/// in the picker's next frame rather than after a restart.
pub(crate) fn forget() {
    if let Ok(mut cache) = merged_cache().write() {
        *cache = None;
    }
}

/// The library this build has: the shipped catalogue, plus the tools the operator added, minus
/// the ones they retired.
pub(crate) fn library() -> std::result::Result<Arc<ToolLibrary>, String> {
    Ok(Arc::clone(&merged()?.library))
}

/// What the operator's file contributes to the library in force.
pub(crate) fn user_status() -> UserStatus {
    merged().map(|m| m.status.clone()).unwrap_or_default()
}

fn merged() -> std::result::Result<Arc<Merged>, String> {
    if let Ok(cache) = merged_cache().read()
        && let Some(m) = cache.as_ref()
    {
        return Ok(Arc::clone(m));
    }
    let built = builtin()?;
    let path = user_library_path();
    let mut status = UserStatus { file: path.as_ref().map(|p| p.display().to_string()).unwrap_or_default(), ..UserStatus::default() };
    let (user, error) = match path.as_ref() {
        Some(p) => match read_user(p) {
            Ok(u) => (u, None),
            Err(e) => {
                // A damaged file is reported and skipped, never fatal: the catalogue is not the
                // operator's file's hostage.
                (UserLibrary::default(), Some(e))
            }
        },
        None => (UserLibrary::default(), None),
    };
    status.error = error;
    status.tools = user.tools.len() as u64;
    status.retired = user.retired.iter().filter(|id| built.tool(id).is_some()).count() as u64;
    status.edited = user.tools.iter().filter(|t| built.tool(&t.id).is_some()).count() as u64;
    status.added = status.tools - status.edited;

    let mut library = built.clone();
    library.tools = merge(built, &user);
    let merged = Arc::new(Merged { library: Arc::new(library), status });
    if let Ok(mut cache) = merged_cache().write() {
        *cache = Some(Arc::clone(&merged));
    }
    Ok(merged)
}

/// The file the operator's own tools live in: `SOLIDCRAFT_TOOLS_FILE` when it is set, else
/// `~/.local/share/solidcraft/tools.user.json` (see [`crate::recovery::data_dir`]).
///
/// Tests never read the user's real file — the same rule the recovery folder keeps — unless a
/// test names one, which is how persistence is tested without touching anything the operator
/// owns.
pub fn user_library_path() -> Option<PathBuf> {
    let named = std::env::var_os("SOLIDCRAFT_TOOLS_FILE").filter(|p| !p.is_empty()).map(PathBuf::from);
    if cfg!(test) {
        return named;
    }
    named.or_else(|| {
        if cfg!(target_arch = "wasm32") {
            return None;
        }
        crate::recovery::data_dir().map(|d| d.join("tools.user.json"))
    })
}

/// The operator's own tools: the ones they added, the catalogue rows they corrected, and the
/// ones they retired. One file, versioned like the catalogue beside it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UserLibrary {
    /// `solidcraft/tools-user/1`. A file with no schema is read as this version.
    #[serde(default)]
    pub schema: String,
    /// The tools themselves, in the library's own shape — a row whose id is a catalogue tool's
    /// replaces it, and a row whose id is new is an addition.
    #[serde(default)]
    pub tools: Vec<LibraryTool>,
    /// Catalogue ids the operator retired. A row is gone from the merged library while it is
    /// listed here, and adding a tool with that id again removes the entry.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub retired: Vec<String>,
}

pub const USER_SCHEMA: &str = "solidcraft/tools-user/1";

/// A user file is a few hundred rows at most; a hostile or damaged one must not exhaust memory.
const MAX_USER_BYTES: u64 = 4 << 20;

/// Read the operator's file. A file that is not there is an empty library, not an error.
pub fn read_user(path: &Path) -> std::result::Result<UserLibrary, String> {
    use std::io::Read;
    let file = match std::fs::File::open(path) {
        Ok(f) => f,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(UserLibrary::default()),
        Err(e) => return Err(format!("your tool file {} could not be opened: {e}", path.display())),
    };
    let mut bytes = Vec::new();
    file.take(MAX_USER_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| format!("your tool file {} could not be read: {e}", path.display()))?;
    if bytes.len() as u64 > MAX_USER_BYTES {
        return Err(format!("your tool file {} is larger than {MAX_USER_BYTES} bytes and was not read", path.display()));
    }
    let text = String::from_utf8(bytes).map_err(|_| format!("your tool file {} is not text", path.display()))?;
    if text.trim().is_empty() {
        return Ok(UserLibrary::default());
    }
    serde_json::from_str(&text).map_err(|e| format!("your tool file {} does not read as a tool library: {e}", path.display()))
}

/// Write the operator's file, through a temporary beside it so a half-written file never
/// replaces a good one.
pub fn write_user(path: &Path, user: &UserLibrary) -> std::result::Result<(), String> {
    if let Some(dir) = path.parent()
        && !dir.as_os_str().is_empty()
    {
        std::fs::create_dir_all(dir).map_err(|e| format!("the folder for your tools ({}) could not be made: {e}", dir.display()))?;
    }
    let text = serde_json::to_string_pretty(user).map_err(|e| format!("your tool file could not be written: {e}"))?;
    let tmp = path.with_file_name(format!("{}.writing", path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| "tools.user.json".into())));
    std::fs::write(&tmp, text.as_bytes()).map_err(|e| format!("your tool file {} could not be written: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("your tool file {} could not be replaced: {e}", path.display()))
}

/// The catalogue's tools with the operator's file applied: retired rows dropped, corrected rows
/// replaced where they sit (so the catalogue's order survives an edit), added rows appended.
pub fn merge(builtin: &ToolLibrary, user: &UserLibrary) -> Vec<LibraryTool> {
    let mut tools: Vec<LibraryTool> = builtin
        .tools
        .iter()
        .filter(|t| !user.retired.iter().any(|id| id.eq_ignore_ascii_case(&t.id)))
        .cloned()
        .collect();
    for row in &user.tools {
        match tools.iter().position(|t| t.id.eq_ignore_ascii_case(&row.id)) {
            Some(at) => tools[at] = row.clone(),
            None => tools.push(row.clone()),
        }
    }
    tools
}

/// One number as a sentence says it: `17`, `3.175`, `0.5`.
pub fn number(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".to_string() } else { s.to_string() }
}

/// Why a tool cannot be used, one sentence per fault, each naming the numbers that disagree.
///
/// An empty list means the row is usable. The checks are the ones a machinist would make looking
/// at the packet: a flute cannot be longer than the tool, a corner radius cannot exceed the cutting
/// radius, and a shank has to be one a collet actually grips.
///
/// **A cutter wider than its shank is an ordinary router bit, not a mistake** (owner, 2026-11-09,
/// after adding a 1/2 in straight bit on a 1/4 in shank). Panel raisers, surfacing bits, dovetails
/// and most straight bits in a woodworking shop have a head wider than the collet will grip; the
/// collet grips the shank, and the head simply hangs below it. Rejecting that shape by arithmetic
/// rejects the tools the operator is most likely to own. What would actually be wrong is a head
/// that cannot reach the cut — and that is a question about the flute length against the depth of
/// the cut, which the cutter-versus-depth check answers where the depth is known. A head several
/// times the shank's width is still worth saying out loud, and [`advisories`] says it.
///
/// **Every stated number is judged, not filtered.** A field the row carries must be a finite
/// number of the right sign; a value that cannot be a cutter's measurement — zero, a negative, a
/// NaN — is a fault that names the field, never a value quietly dropped so the checks below skip
/// it. A zero shank used to fell through the collet checks and validate clean; a negative flute
/// length used to pass `flute > oal` and then be replaced downstream by the planner's own default,
/// so the row the operator saved and the cutter the machine planned were two different tools.
///
/// A stated `shaft` must be a real width; an *absent* one is not a fault — the job holds such a
/// cutter by its own diameter. An absent `flute_length` is a fault: how much flute a cutter has is
/// what decides how deep it can cut, and the planner has no honest default for it.
pub fn validate(tool: &LibraryTool, collets: &[(u64, f64, String)]) -> Vec<String> {
    let mut faults = Vec::new();
    let dia = tool.diameter.unwrap_or(0.0);
    if !dia.is_finite() || dia <= 0.0 {
        faults.push(format!("the cutting diameter is {} mm: a cutter needs a diameter greater than zero", number(dia)));
    }
    // **A row that names a field unknown cannot also state it**, and a row may only name fields
    // this library actually has. Both are the same promise: what the row does not know is written
    // down, so no reader has to guess whether a `null` is a gap or a measurement of nothing.
    const NAMEABLE: &[&str] = &[
        "manufacturer",
        "part_number",
        "diameter",
        "corner_radius",
        "tip_angle",
        "tip_diameter",
        "flutes",
        "flute_length",
        "shaft",
        "collet",
        "overall_length",
        "shoulder_length",
        "thread_pitch",
        "product_link",
        "presets",
        "helix",
        "coating",
    ];
    for name in &tool.unknown {
        let key = name.trim().to_ascii_lowercase();
        if !NAMEABLE.contains(&key.as_str()) {
            faults.push(format!(
                "`{name}` is listed as unknown, and this library has no such field: {} name a field of a tool, or `helix` or `coating` for the two the catalogue never publishes",
                NAMEABLE.join(", ")
            ));
            continue;
        }
        let stated = |key: &str| -> bool {
            match key {
                "manufacturer" => tool.manufacturer.is_some(),
                "part_number" => tool.part_number.is_some(),
                "diameter" => tool.diameter.is_some(),
                "corner_radius" => tool.corner_radius.is_some(),
                "tip_angle" => tool.tip_angle.is_some(),
                "tip_diameter" => tool.tip_diameter.is_some(),
                "flutes" => tool.flutes.is_some(),
                "flute_length" => tool.flute_length.is_some(),
                "shaft" => tool.shaft.is_some(),
                "collet" => tool.collet.is_some(),
                "overall_length" => tool.overall_length.is_some(),
                "shoulder_length" => tool.shoulder_length.is_some(),
                "thread_pitch" => tool.thread_pitch.is_some(),
                "product_link" => tool.product_link.is_some(),
                "presets" => !tool.presets.is_empty(),
                // A grind and a coating are not fields of this record at all, so naming them is
                // always a statement about what nobody wrote down.
                _ => false,
            }
        };
        if stated(&key) {
            faults.push(format!(
                "`{name}` is listed as unknown and the row also states it: a reader cannot tell which is the measurement, so drop one"
            ));
        }
    }

    match tool.flute_length {
        None => faults.push(
            "the row states no flute length: how long the flutes are is what decides how deep the cutter can go, and the job will not fill the number in"
                .to_string(),
        ),
        Some(v) if !v.is_finite() || v <= 0.0 => faults.push(format!(
            "the flute length is {} mm: a flute length has to be a finite number greater than zero",
            number(v)
        )),
        Some(_) => {}
    }
    let flute = tool.flute_length.unwrap_or(0.0);
    let oal = tool.overall_length.unwrap_or(0.0);
    // The overall length is a drawing number — the simulation draws the cutter with it — but
    // nothing plans on it, so a row may **declare** it unknown instead of stating a length nobody
    // measured. Silence is not a declaration: a rope with neither is still refused.
    if tool.leaves_unknown("overall_length") {
        // Declared, and nothing else reads it.
    } else if !oal.is_finite() || oal <= 0.0 {
        faults.push(format!(
            "the overall length is {} mm: a tool needs an overall length greater than zero (declare it in `unknown` if nobody measured it)",
            number(oal)
        ));
    }
    if !tool.leaves_unknown("overall_length") && flute.is_finite() && oal.is_finite() && flute > oal + 1e-6 {
        faults.push(format!(
            "the flute is {} mm long but the whole tool is only {} mm: a flute cannot be longer than the tool it is ground into",
            number(flute),
            number(oal)
        ));
    }
    if tool.flutes.is_some_and(|f| f == 0) {
        faults.push("the flute count is 0: a cutter needs at least one flute".to_string());
    }
    match tool.shaft {
        // No shank stated: the job holds the cutter by its own diameter, which is not a fault.
        None => {}
        Some(shank) if !shank.is_finite() || shank <= 0.0 => faults.push(format!(
            "the shank is {} mm: a stated shank has to be a finite width greater than zero — leave it out to hold the cutter by its own diameter",
            number(shank)
        )),
        Some(shank) => {
            // A head wider than the shank is the normal shape of a router bit (see above); only the
            // shank has to suit a collet.
            if !collets.is_empty() && !collets.iter().any(|(_, d, _)| (d - shank).abs() <= 1e-6) {
                let held: Vec<String> = collets.iter().map(|(_, d, label)| format!("{} ({})", number(*d), label)).collect();
                faults.push(format!("the {} mm shank is not one this machine's collets hold: {}", number(shank), held.join(", ")));
            }
            if let Some(index) = tool.collet
                && let Some((_, bore, _)) = collets.iter().find(|(i, _, _)| *i == index)
                && (bore - shank).abs() > 1e-6
            {
                faults.push(format!(
                    "collet S{index} holds {} mm but the shank is {} mm: the collet a tool is filed under has to be the one that grips it",
                    number(*bore),
                    number(shank)
                ));
            }
        }
    }
    match tool.corner_radius {
        Some(corner) if !corner.is_finite() || corner < 0.0 => {
            faults.push(format!("the corner radius is {} mm: it has to be a finite width of zero or more", number(corner)));
        }
        Some(corner) if dia > 0.0 && corner > dia * 0.5 + 1e-6 => {
            faults.push(format!("the corner radius {} mm is larger than the {} mm cutting radius", number(corner), number(dia * 0.5)));
        }
        _ => {}
    }
    match tool.tip_diameter {
        Some(tip) if !tip.is_finite() || tip < 0.0 => {
            faults.push(format!("the tip flat is {} mm: it has to be a finite width of zero or more", number(tip)));
        }
        Some(tip) if dia > 0.0 && tip > dia + 1e-6 => {
            faults.push(format!("the tip flat {} mm is wider than the {} mm cutting diameter", number(tip), number(dia)));
        }
        _ => {}
    }
    match tool.tip_angle {
        Some(angle) if !angle.is_finite() || !(1.0..180.0).contains(&angle) => {
            faults.push(format!("the tip angle is {}°: an included angle is between 1° and 180°", number(angle)));
        }
        _ => {}
    }
    if let Some(shoulder) = tool.shoulder_length
        && (!shoulder.is_finite() || shoulder < 0.0)
    {
        faults.push(format!("the shoulder length is {} mm: it has to be a finite length of zero or more", number(shoulder)));
    }
    for p in &tool.presets {
        if p.material.trim().is_empty() {
            faults.push("a preset has no material: every preset says what it is for".to_string());
        }
        for (name, v) in [
            ("rpm", p.rpm),
            ("feed", p.feed),
            ("plunge", p.plunge),
            ("feed per revolution", p.feed_per_rev),
            ("stepdown", p.stepdown),
            ("stepover", p.stepover),
        ] {
            if let Some(v) = v
                && (!v.is_finite() || v <= 0.0)
            {
                faults.push(format!("the {} preset for {} is {}: a cutting number has to be greater than zero", name, p.material.trim(), number(v)));
            }
        }
        if let Some(v) = p.stock_to_leave
            && (!v.is_finite() || v < 0.0)
        {
            faults.push(format!(
                "the stock-to-leave preset for {} is {} mm: an allowance has to be a finite length of zero or more",
                p.material.trim(),
                number(v)
            ));
        }
    }
    faults
}

/// A head this many times its shank's width earns a note: a surfacing or panel-raising bit, and
/// otherwise a diameter that may have been typed into the wrong field.
const HEAD_WIDER_THAN_SHANK: f64 = 3.0;

/// A shank this many times its cutter's width earns the same, the other way round: a long-reach or
/// detail bit, and otherwise two diameters swapped.
const SHANK_WIDER_THAN_HEAD: f64 = 6.0;

/// Numbers that pass [`validate`] but a machinist would still want to look at twice, one sentence
/// each, naming both widths and the ratio between them.
///
/// These are **not** faults: a Ø12.7 mm router bit on a Ø6.35 mm shank is a real, ordinary tool,
/// and a Ø1 mm cutter on a Ø3.175 mm shank is how a detail bit is sold, so neither may be refused.
/// A Ø63.5 mm head on a Ø6.35 mm shank, though, is ten times its shaft — the sort of typo that
/// plans, verifies and wastes a part — so the row is filed and the ratio is said out loud.
pub fn advisories(tool: &LibraryTool) -> Vec<String> {
    let mut notes = Vec::new();
    let (Some(dia), Some(shank)) =
        (tool.diameter.filter(|d| d.is_finite() && *d > 0.0), tool.shaft.filter(|s| s.is_finite() && *s > 0.0))
    else {
        return notes;
    };
    let wider = dia / shank;
    if wider > HEAD_WIDER_THAN_SHANK {
        notes.push(format!(
            "Ø{} mm head on a Ø{} mm shank: the head is {:.1} times its shaft, which is a surfacing or panel-raising bit and unusual for anything else — check the diameter is the head you measured",
            number(dia),
            number(shank),
            wider
        ));
    }
    let narrower = shank / dia;
    if narrower > SHANK_WIDER_THAN_HEAD {
        notes.push(format!(
            "Ø{} mm cutter on a Ø{} mm shank: the shaft is {:.1} times the cut, a long-reach or detail bit — check both diameters are the ones you measured",
            number(dia),
            number(shank),
            narrower
        ));
    }
    notes
}

/// The presets a tool has for a material, with the cutting feed resolved to mm/min.
///
/// ## The feed-per-revolution formula
///
/// A preset may give a chipload instead of a rate: `feed_per_rev` is millimetres of material the
/// cutter takes per turn of the spindle. The controller wants millimetres per **minute**, and the
/// spindle turns `rpm` times a minute, so
///
/// ```text
///     feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]
/// ```
///
/// which is the whole conversion — no magic constant, no pre-converted number baked into the
/// library. A preset that carries a millimetre-per-minute feed uses it as it stands; one that
/// carries neither returns `None` (this is the drills' case, and the drill planner says so in
/// its own words rather than inventing a rate).
pub fn feed_mm_min(preset: &ToolPreset, rpm: f64) -> Option<f64> {
    if let Some(per_rev) = preset.feed_per_rev
        && let Some(rate) = feed_from_per_rev(rpm, per_rev)
    {
        return Some(rate);
    }
    preset.feed.filter(|f| f.is_finite() && *f > 0.0)
}

/// The feed-per-revolution conversion, on its own: `feed [mm/min] = rpm [rev/min] ×
/// feed_per_rev [mm/rev]`.
///
/// This is the only place the conversion is written, so a library preset and a chipload typed
/// into a job derive the same number from the same formula. `None` when either input is not a
/// positive, finite rate — a zero or negative chipload is not a feed of zero, it is a setup
/// mistake, and the caller refuses it by name rather than feeding at nothing.
pub fn feed_from_per_rev(rpm: f64, feed_per_rev: f64) -> Option<f64> {
    if !rpm.is_finite() || rpm <= 0.0 || !feed_per_rev.is_finite() || feed_per_rev <= 0.0 {
        return None;
    }
    Some(rpm * feed_per_rev)
}

/// The family a material name belongs to, as the library's presets are grouped.
///
/// Two names are the same family when they share a chip-load band (`cam_verify::band_for`), and a
/// material with no band is its own family under its own spelling — the library publishes wood,
/// brass, copper, PCB and carbon-fibre presets, and none of those has a band this build judges a
/// chip against, so the band alone would leave them without numbers.
pub(crate) fn material_family(material: &str) -> String {
    // Preserve distinct names for resins without a published family recipe.
    if let Some(cam_core::ops::thermal::Resin::Other) = cam_core::ops::thermal::resin(material) {
        return material.trim().to_ascii_lowercase();
    }
    match crate::cmd::cam_verify::band_for(material) {
        Some(band) => band.name.to_string(),
        None => material.trim().to_ascii_lowercase(),
    }
}

/// The numbers the library publishes for one **material** on a cutter of a given shape and size,
/// for a cutter the operator typed in by hand.
///
/// A hand-typed cutter names no library entry, so there is no preset of its own to read — and that
/// used to mean the job's material reached nothing but the program's header: a `pvc` job and an
/// `aluminum_6061` job on the same typed-in Ø3.175 flat ran at the same 800/200 mm/min, which is
/// the one answer that is certainly wrong for one of them. The library does have the numbers: it
/// publishes 103 presets per resin and 65 per metal, across the flat, ball and drill cutters it
/// holds. So a typed cutter borrows the preset of the **nearest cutter of its own shape** that the
/// library publishes for that material — same material family (the same keyword families
/// `cam_verify::band_for` reads its chip-load bands by), same kind, nearest diameter, the smaller
/// one on a tie.
///
/// Nothing is invented: every number returned is a number some tool in the catalogue publishes for
/// that material, and the entry's id comes back with it so a reply can say which.
///
/// `None` when the library publishes no such cutter — a material it has no presets for (brass on a
/// ball nose, a laser), or a shape it has no preset of for that material. The caller keeps its own
/// numbers then, which is what it did before this existed.
pub fn material_numbers(material: &str, kind: &str, diameter: f64) -> Option<(ToolPreset, String)> {
    let material = material.trim();
    if material.is_empty() || !diameter.is_finite() || diameter <= 0.0 {
        return None;
    }
    // The material family: `aluminum_6061`, `ALUMINIUM` and `7075` are one family, and so are
    // `plastic`, `acrylic` and `polycarbonate` — while `pvc` and `cpvc` are families of their own,
    // which is the whole reason the check asks that way.
    let family = material_family(material);
    let kind = ToolKind::parse(kind)?;
    if kind.cam_core().is_none() {
        return None;
    }
    let library = library().ok()?;
    let mut best: Option<(f64, bool, f64, &LibraryTool, &ToolPreset)> = None;
    for tool in &library.tools {
        if tool.kind != kind {
            continue;
        }
        let Some(d) = tool.diameter.filter(|d| d.is_finite() && *d > 0.0) else { continue };
        for preset in &tool.presets {
            // Only a preset of this material's own family: a PVC job borrowing an aluminum
            // preset's feed would put the header's word on the wrong numbers, which is worse than
            // the typed numbers it replaced.
            if material_family(&preset.material) != family {
                continue;
            }
            // The preset has to be able to state a feed at all: the drills publish no `v_f`, and a
            // rate of nothing would be a worse answer than the job's own.
            let Some(rpm) = preset.rpm.filter(|r| r.is_finite() && *r > 0.0) else { continue };
            if feed_mm_min(preset, rpm).is_none() {
                continue;
            }
            let exact = preset.material.trim().eq_ignore_ascii_case(material);
            let gap = (d - diameter).abs();
            let better = match best {
                None => true,
                Some((gap0, exact0, d0, _, _)) => {
                    // Nearest diameter first; an exact spelling of the material before a
                    // family match at the same distance; the smaller cutter before the larger one,
                    // because a smaller cutter's numbers are the conservative ones for a bigger
                    // diameter and not the other way round.
                    gap < gap0 - 1e-9
                        || ((gap - gap0).abs() <= 1e-9 && ((exact && !exact0) || (exact == exact0 && d < d0)))
                }
            };
            if better {
                best = Some((gap, exact, d, tool, preset));
            }
        }
    }
    // The preset the caller gets names **the material it is for** (the catalogue's own spelling:
    // `PVC`, `Aluminum`), so a reply that prints `tool.material` prints the source of the numbers.
    let (_, _, _, tool, preset) = best?;
    Some((preset.clone(), tool.id.clone()))
}

/// **Millimetres of chip one tooth takes per millimetre of cutter diameter**, as the library's own
/// presets for this material cut it: the middle value of `feed / (rpm × flutes × diameter)` over
/// every preset the library publishes for the material's own family.
///
/// This is the number a material's prescriptions are *written in*, and it is the one the PVC rows
/// were computed from: 0.032 mm/mm for rigid PVC, so a Ø3.175 mm single-flute runs 0.1016 mm per
/// tooth — 1520 mm/min at 15 000 rpm, which is exactly what the O-flute's PVC preset says. Reading
/// it back off the presets rather than keeping a second table means the ratio can never disagree
/// with the rows it is quoted beside.
///
/// The **middle** value and not the mean: a preset's implied ratio is a share of the cutter, so a
/// row whose diameter is the shaft or whose flute count the catalogue left off cannot drag the
/// material's number with it, which a mean would let it do.
///
/// `None` for a material the library publishes no cutting feed for — the drills ship no feed, and a
/// material no tool has a preset for (a laser's stock) has no rows at all.
#[allow(clippy::cast_precision_loss)]
#[must_use]
pub fn chip_ratio(material: &str) -> Option<f64> {
    let material = material.trim();
    if material.is_empty() {
        return None;
    }
    let family = material_family(material);
    let library = library().ok()?;
    let mut ratios: Vec<f64> = Vec::new();
    for tool in &library.tools {
        let Some(flutes) = tool.flutes.filter(|f| *f > 0) else { continue };
        let Some(diameter) = tool.diameter.filter(|d| d.is_finite() && *d > 0.0) else { continue };
        for preset in &tool.presets {
            if material_family(&preset.material) != family {
                continue;
            }
            let Some(rpm) = preset.rpm.filter(|r| r.is_finite() && *r > 0.0) else { continue };
            let Some(feed) = feed_mm_min(preset, rpm) else { continue };
            let ratio = feed / (rpm * flutes as f64 * diameter);
            if ratio.is_finite() && ratio > 0.0 {
                ratios.push(ratio);
            }
        }
    }
    if ratios.is_empty() {
        return None;
    }
    ratios.sort_by(f64::total_cmp);
    Some(ratios[ratios.len() / 2])
}

/// The cutting feed, mm/min, that holds a material's own [`chip_ratio`] at a given spindle speed:
///
/// ```text
///     feed [mm/min] = ratio [mm/mm] × diameter [mm] × flutes × rpm [rev/min]
/// ```
///
/// A preset stores a **rate at the speed it was published for** (`1520` mm/min at `15 000` rpm), and
/// a job that runs the same cutter at 12 000 rpm at that rate takes a fifth less chip per tooth. For
/// aluminium that is a mild inefficiency; for a thermoplastic it is the difference between shearing
/// and rubbing. Deriving the rate from the ratio at the speed the job actually runs is what keeps
/// the chip the material asks for.
///
/// `None` when the material has no ratio, or any input is not a positive finite number.
pub fn chip_feed(material: &str, diameter: f64, flutes: u64, rpm: f64) -> Option<f64> {
    let ratio = chip_ratio(material)?;
    if !diameter.is_finite() || diameter <= 0.0 || !rpm.is_finite() || rpm <= 0.0 || flutes == 0 {
        return None;
    }
    #[allow(clippy::cast_precision_loss)]
    let feed = ratio * diameter * flutes as f64 * rpm;
    (feed.is_finite() && feed > 0.0).then_some(feed)
}

/// The feed, mm/min, one preset prescribes **at a spindle speed other than the one it publishes**.
///
/// A preset's feed is a rate *at its own rpm*: the Ø3.175 O-flute's PVC row says 1 520 mm/min at
/// 15 000 rpm, which is 0.1013 mm of chip per tooth. Run the same cutter at 12 000 rpm at that rate
/// and each tooth takes 0.1267 mm — the cut got heavier without anyone asking. Held at the chip the
/// row was written for, the rate at 12 000 rpm is 1 216 mm/min, and that is what this returns:
///
/// ```text
///     feed [mm/min] = published feed [mm/min] × rpm [rev/min] / published rpm [rev/min]
/// ```
///
/// A preset that states a chipload instead (`feed_per_rev`) is converted by [`feed_from_per_rev`],
/// which already takes the speed as its argument.
///
/// `None` when the preset publishes no feed (the drills) or no speed to scale it from, and the
/// caller falls back to the material's own ratio ([`chip_feed`]).
pub fn feed_at(preset: &ToolPreset, rpm: f64) -> Option<f64> {
    if !rpm.is_finite() || rpm <= 0.0 {
        return None;
    }
    if let Some(per_rev) = preset.feed_per_rev {
        return feed_from_per_rev(rpm, per_rev);
    }
    let published = preset.rpm.filter(|r| r.is_finite() && *r > 0.0)?;
    let rate = preset.feed.filter(|f| f.is_finite() && *f > 0.0)?;
    let out = rate * rpm / published;
    (out.is_finite() && out > 0.0).then_some(out)
}

#[cfg(test)]
#[path = "tool_library_tests.rs"]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::float_cmp)]
mod tests;