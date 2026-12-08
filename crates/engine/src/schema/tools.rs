//! The tool library's contracts: what `tool.library` takes and returns.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::tool_library::{LibrarySource, LibraryTool, MaterialSource, ToolPreset, UserStatus};

/// The parameters of `tool.library`: which tools to report.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolLibraryParams {
    /// One tool, by its id (`ball-endmills/makera-metal-1-3mm`). The reply carries that tool alone,
    /// with every material preset it has.
    #[serde(default)]
    pub id: Option<String>,
    /// Only tools of one family, as the catalogue names it (`Ball Endmills`, `Drill Bits`, …).
    #[serde(default)]
    pub family: Option<String>,
    /// Only tools that have numbers for this material (`Aluminum`, `Hardwood`, `PVC`, `CPVC`,
    /// `ABS`, …).
    #[serde(default)]
    pub material: Option<String>,
    /// Only tools of one shape: `flat`, `ball`, `drill`, `engraving`, `chamfer`, `thread_mill`.
    #[serde(default)]
    pub kind: Option<String>,
    /// Only tools whose id, name or family contains this text.
    #[serde(default)]
    pub search: Option<String>,
    /// How many tools to return (default 25, at most 200). `more` says how many matched beyond them.
    #[serde(default)]
    pub limit: Option<u64>,
}

/// One family of the library, with how many tools each holds.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ToolFamily {
    pub name: String,
    pub tools: u64,
}

/// What `tool.library` returns: the library, filtered.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ToolLibraryResult {
    /// Where the numbers came from: the catalogue file, its digest, and how many tools and presets
    /// it holds. A reply that says this cannot be mistaken for a hand-written table.
    pub source: LibrarySource,
    /// What the operator's own file adds to it: how many tools they added or corrected, and where
    /// that file is. The catalogue's `source` is still about the catalogue alone.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub user: Option<UserStatus>,
    /// Every family the library has, with its count — the whole shape of it, whatever the filter.
    pub families: Vec<ToolFamily>,
    /// Every material some tool has a preset for.
    pub materials: Vec<String>,
    /// Where the numbers for the materials the catalogue does not publish came from: the rule and
    /// the sources it rests on, one entry per material. Empty for a library that adds none.
    #[serde(default)]
    pub provenance: Vec<MaterialSource>,
    /// How many tools matched the filter.
    pub matched: u64,
    /// How many of them this reply carries.
    pub returned: u64,
    /// How many matched beyond the ones carried (`matched - returned`).
    pub more: u64,
    /// The tools themselves: geometry, the collet their shank needs, their library number (a family
    /// label, not an ATC slot) and every material preset.
    pub tools: Vec<LibraryTool>,
    /// Notes about individual rows of this reply that are legal but a machinist would look at
    /// twice — currently a head or a shank several times the other's width. Only rows with a note
    /// are listed, so an ordinary library answers an empty list.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub advisories: Vec<ToolRowNotes>,
}

/// Numbers one library row passes on that are worth a second look, and the row they belong to.
///
/// A note here is **not** a refusal: the row is in the library and can be planned with. It exists
/// so a ratio that reads like a typo — a Ø63.5 mm head on a Ø6.35 mm shank — is visible on the page
/// that shows the row, and not only in the reply to the write that filed it.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ToolRowNotes {
    /// The row's id, as [`LibraryTool::id`].
    pub id: String,
    /// What is worth a look, one sentence each.
    pub advisories: Vec<String>,
}

/// A tool as the operator describes it: what the add form collects, and what `tool.edit` sends
/// back. Every field but `kind`, `diameter` and a name is optional, and the ones that are missing
/// stay missing — the library records what is known, and the drawing says "?" for what is not.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolInput {
    /// The name a person recognises, as the picker lists it. Missing: the part number, else the
    /// maker's name for it.
    #[serde(default)]
    pub name: Option<String>,
    /// Who made it (`Makera`, `Amana`, …). Absent is a row that does not say.
    #[serde(default)]
    pub manufacturer: Option<String>,
    /// The maker's part number, as it is re-ordered.
    #[serde(default)]
    pub part_number: Option<String>,
    /// The family it is listed under. Missing: `My Tools`.
    #[serde(default)]
    pub family: Option<String>,
    /// `flat`, `ball`, `drill`, `engraving`, `chamfer`, `thread_mill` or `laser`.
    #[serde(default)]
    pub kind: Option<String>,
    /// Cutting diameter, mm.
    #[serde(default)]
    pub diameter: Option<f64>,
    /// The shank the collet grips, mm. Missing: the cutting diameter. Stated, it is judged — a
    /// zero, a negative or a NaN is refused by name, never replaced with the cut.
    #[serde(default)]
    pub shaft: Option<f64>,
    /// Cutting length, mm. **Required**: the flute is where the shank begins, so a row without one
    /// cannot be planned or checked and is refused rather than defaulted.
    #[serde(default)]
    pub flute_length: Option<f64>,
    /// Overall length, tip to the end of the shank, mm.
    #[serde(default)]
    pub overall_length: Option<f64>,
    #[serde(default)]
    pub shoulder_length: Option<f64>,
    #[serde(default)]
    pub flutes: Option<u64>,
    /// The quick-change collet index. Missing: the one the shank's diameter fits.
    #[serde(default)]
    pub collet: Option<u64>,
    /// Corner radius, mm (a bull-nose's broken edge).
    #[serde(default)]
    pub corner_radius: Option<f64>,
    /// Full included tip angle of a V-bit or a drill, degrees.
    #[serde(default)]
    pub tip_angle: Option<f64>,
    /// The flat at the point of a V-bit, mm.
    #[serde(default)]
    pub tip_diameter: Option<f64>,
    /// A thread mill's pitch, as the maker writes it (`0.5 mm`, `M6x1`).
    #[serde(default)]
    pub thread_pitch: Option<String>,
    /// The manufacturer's page for the tool, opened in the browser by the tooling page.
    #[serde(default)]
    pub product_link: Option<String>,
    /// Where the row's numbers came from, in the operator's own words — `"my own stock, measured
    /// with calipers"`, `"maker's datasheet p.4"`. Kept on the row so a number nobody can source
    /// is recognisable later.
    #[serde(default)]
    pub provenance: Option<String>,
    /// The fields this row **leaves unknown**, by name (`flutes`, `overall_length`, `helix`,
    /// `coating`, …). Naming a gap is not the same as being silent: a row that declares a number
    /// unknown cannot also state it, and the entry planner will not ramp or helix a cutter whose
    /// flute length and flute count are not both stated.
    #[serde(default)]
    pub unknown: Vec<String>,
    /// What it runs at in each material; empty is a tool with no published numbers, which the
    /// planner then treats as a cutter with none.
    #[serde(default)]
    pub presets: Vec<ToolPreset>,
}

/// The parameters of `tool.add`: one tool the operator typed in.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolAddParams {
    /// The id to file it under (`user/my-cutter`). Missing: one made from the part number, then
    /// the name, with a suffix if that id is taken.
    #[serde(default)]
    pub id: Option<String>,
    pub tool: ToolInput,
}

/// The parameters of `tool.edit`: which row, and every number it should have afterwards.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolEditParams {
    /// The tool to replace, as `tool.library` names it. A catalogue tool edited here is kept in
    /// the operator's own file under the same id, so the catalogue on disk is untouched.
    pub id: String,
    pub tool: ToolInput,
}

/// The parameters of `tool.retire`: one row to take out of the library.
#[derive(Clone, Debug, PartialEq, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ToolRetireParams {
    /// The tool to retire, as `tool.library` names it. A catalogue tool is retired by id (the
    /// catalogue stays as it is, and the id can be added back); a tool the operator added is
    /// dropped from their file outright.
    pub id: String,
}

/// What `tool.add`, `tool.edit` and `tool.retire` answer: the row as the library now holds it,
/// whether it replaced a catalogue row, and what the operator's file holds afterwards.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ToolWriteResult {
    /// The tool as the merged library now holds it — null after a retire.
    pub tool: Option<LibraryTool>,
    /// Whether this id was already in the library: an edit of a row rather than a new one.
    pub replaced: bool,
    /// The operator's file, after the write: its path, how many rows it holds, and how many of
    /// them are additions, corrections or retirements.
    pub user: UserStatus,
    /// Numbers the row passes on but a machinist would look at twice — currently a head or a
    /// shank several times the other's width. Empty for an ordinary cutter. These are **notes and
    /// not refusals**: a Ø12.7 mm router bit on a Ø6.35 mm shank is a real tool, so the row is
    /// filed and the ratio is said, rather than the row being rejected.
    #[serde(default)]
    pub advisories: Vec<String>,
}