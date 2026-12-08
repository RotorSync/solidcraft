//! The tool-library commands: what tools this build knows, what each runs at, and the ones the
//! operator adds.
//!
//! The library itself is data ([`crate::tool_library`]), generated from the verified Makera
//! catalogue; this module filters and reports it, and writes the operator's own tools to their
//! own file beside it. It never assigns a slot: the library's `library_number` is a family label
//! (85 tools say `1`), and a job gives each tool its own ATC pocket when it is set up.
//!
//! ## Two files, one library
//!
//! `makera_tools.json` is the catalogue: committed, generated, checkable against its CSV. It is
//! never written. `tools.user.json` (see
//! [`user_library_path`](crate::tool_library::user_library_path)) holds what the operator typed
//! in — new tools, corrected rows, retirements — and
//! [`library`](crate::tool_library::library) merges the two. Every reader (the picker, the rack,
//! the planner, the tooling page) goes through that one function, so a tool added here is a tool
//! the planner can use without a restart.

use serde_json::Value;

use crate::cmd::CommandSpec;
use crate::params::bad;
use crate::schema::tools::{
    ToolAddParams, ToolEditParams, ToolFamily, ToolInput, ToolLibraryParams, ToolLibraryResult, ToolRetireParams, ToolRowNotes, ToolWriteResult,
};
use crate::schema::{output_schema_for, TypedContract};
use crate::tool_library::{self, LibraryTool, ToolKind, UserLibrary};
use crate::{EngineError, Result, Session};

const LIBRARY_CONTRACT: TypedContract<ToolLibraryParams> = TypedContract::new();
const ADD_CONTRACT: TypedContract<ToolAddParams> = TypedContract::new();
const EDIT_CONTRACT: TypedContract<ToolEditParams> = TypedContract::new();
const RETIRE_CONTRACT: TypedContract<ToolRetireParams> = TypedContract::new();

/// The family a tool the operator added is listed under, unless they named one.
pub const MY_TOOLS: &str = "My Tools";

/// The commands of the tool library.
pub const COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("tool.library", "Tool Library", crate::checked!("tool.library", library))
        .at("MANUFACTURE", "MACHINE & TOOLING")
        .icon("library")
        .noundo()
        .contract(&LIBRARY_CONTRACT)
        .output(output_schema_for::<ToolLibraryResult>)
        .params(
            "id?: one tool by its id; family?: Ball Endmills | Corn Bits | Drill Bits | Engraving Bits | O Flute Bits | Other \
             Tools | Thread Mills | Lasers | My Tools; material?: Aluminum | Brass | Carbon Fiber | Copper | Hardwood | PCB | \
             PVC | CPVC | ABS | Plastic | Softwood; kind?: flat | ball | drill | engraving | chamfer | thread_mill | laser; \
             search?: text in the id, name, part number, manufacturer or family; limit?: how many tools to return (default \
             25, at most 200) → the library: every tool's type, diameter, shank, the collet its shank needs, its library \
             number (a family label, not a slot) and one preset per material (rpm, feed, plunge, stepdown, stepover, and \
             the `stock_to_leave` a finishing pass should leave); `source` says which catalogue file it was generated \
             from, its sha256 and how many of its presets the catalogue published, `user` says what the operator's own \
             file adds (its path, how many tools they added or corrected, and why the file could not be read), and \
             `provenance` gives the rule and the sources behind the three thermoplastics the catalogue does not carry \
             (PVC, CPVC, ABS). Feed is null for a drill: the pack publishes no cutting feed for one",
        ),
    CommandSpec::new("tool.add", "Add Tool", crate::checked!("tool.add", add))
        .at("MANUFACTURE", "MACHINE & TOOLING")
        .icon("new")
        .noundo()
        .contract(&ADD_CONTRACT)
        .output(output_schema_for::<ToolWriteResult>)
        .params(
            "tool: { name?, manufacturer?, part_number?, family?, kind: flat|ball|drill|engraving|chamfer|thread_mill|laser, \
             diameter, shaft?, flute_length?, overall_length?, shoulder_length?, flutes?, collet?, corner_radius?, tip_angle?, \
             tip_diameter?, thread_pitch?, product_link?, presets?: [{material, rpm?, feed?, feed_per_rev?, plunge?, \
             stepdown?, stepover?, stock_to_leave?}] }, id?: the id to file it under → the tool as the merged library now \
             holds it, and the operator's file after the write. Refused, naming both numbers, for a flute longer than the \
             tool, a cut wider than its shank, a shank no collet on this machine holds, a collet whose bore is not that \
             shank, or a cutting number that is not greater than zero; an id that is already in the library is numbered \
             rather than overwritten (use tool.edit to change a row)",
        ),
    CommandSpec::new("tool.edit", "Edit Tool", crate::checked!("tool.edit", edit))
        .at("MANUFACTURE", "MACHINE & TOOLING")
        .icon("settings")
        .noundo()
        .contract(&EDIT_CONTRACT)
        .output(output_schema_for::<ToolWriteResult>)
        .params(
            "id: the tool to replace, as tool.library names it; tool: the whole row as it should be afterwards (the same \
             fields tool.add takes) → the tool as the merged library now holds it. A catalogue tool edited here is kept in \
             the operator's own file under the same id, so the catalogue on disk is not touched; the same validations as \
             tool.add apply, and an id that is not in the library is refused",
        ),
    CommandSpec::new("tool.retire", "Retire Tool", crate::checked!("tool.retire", retire))
        .at("MANUFACTURE", "MACHINE & TOOLING")
        .icon("delete")
        .noundo()
        .contract(&RETIRE_CONTRACT)
        .output(output_schema_for::<ToolWriteResult>)
        .params(
            "id: the tool to take out of the library → the operator's file after the write. A tool the operator added is \
             dropped from their file; a catalogue tool is retired by id, so the catalogue on disk stays as it is and \
             adding the same id back restores it. An id that is not in the library is refused",
        ),
];

fn parse<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value) -> Result<T> {
    serde_json::from_value(p.clone()).map_err(|e| EngineError::BadParams { cmd: cmd.to_string(), msg: e.to_string() })
}

fn library(_s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "tool.library";
    let q: ToolLibraryParams = parse(CMD, p)?;
    let lib = tool_library::library().map_err(|e| bad(CMD, e))?;

    let families: Vec<ToolFamily> = lib.families().into_iter().map(|(name, tools)| ToolFamily { name, tools: tools as u64 }).collect();

    // One tool by id: the whole record, presets and all.
    if let Some(id) = q.id.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        let tool = lib.tool(id).ok_or_else(|| {
            let families = families.iter().map(|f| f.name.as_str()).collect::<Vec<_>>().join(", ");
            bad(CMD, format!("there is no tool `{id}` in the library: it has {families}"))
        })?;
        return to_value(ToolLibraryResult {
            source: lib.source.clone(),
            user: Some(tool_library::user_status()),
            families,
            materials: lib.materials(),
            provenance: lib.provenance.clone(),
            matched: 1,
            returned: 1,
            more: 0,
            advisories: row_notes(std::slice::from_ref(tool)),
            tools: vec![tool.clone()],
        });
    }

    let family = q.family.as_deref().map(|f| f.trim().to_ascii_lowercase()).filter(|f| !f.is_empty());
    let kind = q.kind.as_deref().map(|k| k.trim().to_ascii_lowercase()).filter(|k| !k.is_empty());
    let material = q.material.as_deref().map(|m| m.trim().to_ascii_lowercase()).filter(|m| !m.is_empty());
    let search = q.search.as_deref().map(|s| s.trim().to_ascii_lowercase()).filter(|s| !s.is_empty());

    if let Some(f) = &family
        && !lib.families().iter().any(|(name, _)| name.to_ascii_lowercase() == *f)
    {
        let have = lib.families().into_iter().map(|(n, _)| n).collect::<Vec<_>>().join(", ");
        return Err(bad(CMD, format!("`{f}` is not a family of the library: {have}")));
    }

    let matched: Vec<_> = lib
        .tools
        .iter()
        .filter(|t| family.as_ref().is_none_or(|f| t.family.to_ascii_lowercase() == *f))
        .filter(|t| kind.as_ref().is_none_or(|k| t.kind.as_str() == k))
        .filter(|t| material.as_ref().is_none_or(|m| t.presets.iter().any(|p| p.material.to_ascii_lowercase() == *m)))
        .filter(|t| {
            search.as_ref().is_none_or(|s| {
                t.id.to_ascii_lowercase().contains(s)
                    || t.name.to_ascii_lowercase().contains(s)
                    || t.family.to_ascii_lowercase().contains(s)
                    || t.part_number.as_deref().is_some_and(|p| p.to_ascii_lowercase().contains(s))
                    || t.manufacturer.as_deref().is_some_and(|m| m.to_ascii_lowercase().contains(s))
            })
        })
        .collect();

    let limit = q.limit.unwrap_or(25).clamp(1, 200) as usize;
    let returned = matched.len().min(limit);
    let more = matched.len() - returned;
    let tools: Vec<LibraryTool> = matched.iter().take(returned).map(|t| (*t).clone()).collect();
    let advisories = row_notes(&tools);

    to_value(ToolLibraryResult {
        source: lib.source.clone(),
        user: Some(tool_library::user_status()),
        families,
        materials: lib.materials(),
        provenance: lib.provenance.clone(),
        matched: matched.len() as u64,
        returned: returned as u64,
        more: more as u64,
        advisories,
        tools,
    })
}

/// The rows of one reply that carry a note, as [`ToolRowNotes`] — see
/// [`tool_library::advisories`](crate::tool_library::advisories).
fn row_notes(tools: &[LibraryTool]) -> Vec<ToolRowNotes> {
    tools
        .iter()
        .filter_map(|t| {
            let advisories = tool_library::advisories(t);
            if advisories.is_empty() { None } else { Some(ToolRowNotes { id: t.id.clone(), advisories }) }
        })
        .collect()
}

/// The collets the machine this session plans for holds, as `(index, bore mm, label)`.
///
/// A shank has to be one a collet grips, and that is a property of the machine rather than of the
/// library: the same 6 mm cutter is right on a C1 and wrong on a machine with no 6 mm collet.
/// Read from the active profile, never assumed.
fn collets(s: &Session) -> Vec<(u64, f64, String)> {
    crate::cmd::machine::active(s)
        .map(|m| m.spindle.collets.iter().map(|c| (u64::from(c.index), c.dia, c.label.clone())).collect())
        .unwrap_or_default()
}

/// The row a [`ToolInput`] describes, with the machine's collets deciding the collet index when
/// the operator did not name one.
fn row(cmd: &str, id: String, input: &ToolInput, held: &[(u64, f64, String)]) -> Result<LibraryTool> {
    let Some(kind_text) = input.kind.as_deref().map(str::trim).filter(|k| !k.is_empty()) else {
        return Err(bad(cmd, "`kind` is required: flat, ball, drill, engraving, chamfer, thread_mill or laser".to_string()));
    };
    let Some(kind) = ToolKind::parse(kind_text) else {
        let all: Vec<&str> = ToolKind::ALL.iter().map(|k| k.as_str()).collect();
        return Err(bad(cmd, format!("`{kind_text}` is not a kind this build cuts with: {}", all.join(", "))));
    };
    let Some(diameter) = input.diameter else {
        return Err(bad(cmd, "`diameter` is required: the cutting diameter, mm".to_string()));
    };
    let text = |v: &Option<String>| v.as_deref().map(str::trim).filter(|s| !s.is_empty()).map(str::to_string);
    // A stated shank is passed through exactly as stated — a zero, a negative or a NaN included —
    // so `validate` refuses it by name. Coalescing it to the cutting diameter here (as this did)
    // meant the row that reached the file was a different tool from the one that was typed:
    // `shaft: 0` became the cutter's own width and validated clean. Only an *unstated* shank is
    // held by the cutter's diameter.
    let shaft = input.shaft.unwrap_or(diameter);
    let collet = input.collet.or_else(|| held.iter().find(|(_, dia, _)| (dia - shaft).abs() <= 1e-6).map(|(i, _, _)| *i));
    let name = text(&input.name)
        .or_else(|| text(&input.part_number))
        .unwrap_or_else(|| id.rsplit('/').next().unwrap_or(&id).to_string());
    Ok(LibraryTool {
        id,
        family: text(&input.family).unwrap_or_else(|| MY_TOOLS.to_string()),
        name,
        manufacturer: text(&input.manufacturer),
        part_number: text(&input.part_number),
        kind,
        source_type: "operator".to_string(),
        diameter: Some(diameter),
        corner_radius: input.corner_radius,
        tip_angle: input.tip_angle,
        tip_diameter: input.tip_diameter,
        flutes: input.flutes,
        flute_length: input.flute_length,
        shaft: Some(shaft),
        collet,
        // The catalogue's `library_number` is a family label, never a slot: a tool the operator
        // typed in gets none rather than a number that means nothing.
        library_number: None,
        overall_length: input.overall_length,
        shoulder_length: input.shoulder_length,
        thread_pitch: text(&input.thread_pitch),
        product_link: text(&input.product_link),
        provenance: text(&input.provenance),
        unknown: input.unknown.iter().map(|u| u.trim().to_string()).filter(|u| !u.is_empty()).collect(),
        presets: input.presets.clone(),
    })
}

/// `user/` + the part number or name, lower case, with runs of anything else as one dash.
fn slug(text: &str) -> String {
    let mut out = String::new();
    let mut dash = false;
    for c in text.trim().to_lowercase().chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c);
            dash = false;
        } else if !dash && !out.is_empty() {
            out.push('-');
            dash = true;
        }
    }
    out.trim_end_matches('-').chars().take(48).collect()
}

/// The id a new tool is filed under: the one asked for, else `user/<slug>`, with a counter when
/// that is taken — a name collision numbers the new row rather than replacing the old one.
fn free_id(asked: Option<&str>, input: &ToolInput, lib: &tool_library::ToolLibrary) -> String {
    let base = match asked.map(str::trim).filter(|s| !s.is_empty()) {
        Some(id) => id.to_string(),
        None => {
            let seed = input.part_number.as_deref().filter(|p| !p.trim().is_empty()).or(input.name.as_deref()).unwrap_or("tool");
            let slug = slug(seed);
            if slug.is_empty() { "user/tool".to_string() } else { format!("user/{slug}") }
        }
    };
    if lib.tool(&base).is_none() {
        return base;
    }
    for n in 2..1000 {
        let candidate = format!("{base}-{n}");
        if lib.tool(&candidate).is_none() {
            return candidate;
        }
    }
    format!("{base}-{}", std::process::id())
}

/// Read the operator's file, or say why it could not be read — a write never replaces a file it
/// could not understand.
fn user_file(cmd: &str) -> Result<(std::path::PathBuf, UserLibrary)> {
    let path = tool_library::user_library_path().ok_or_else(|| {
        bad(cmd, "there is no per-user data folder to keep your tools in (set SOLIDCRAFT_TOOLS_FILE to name the file)".to_string())
    })?;
    let user = tool_library::read_user(&path).map_err(|e| bad(cmd, e))?;
    Ok((path, user))
}

fn write(cmd: &str, path: &std::path::Path, user: &UserLibrary) -> Result<()> {
    tool_library::write_user(path, user).map_err(|e| bad(cmd, e))?;
    tool_library::forget();
    Ok(())
}

fn add(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "tool.add";
    let q: ToolAddParams = parse(CMD, p)?;
    let lib = tool_library::library().map_err(|e| bad(CMD, e))?;
    let held = collets(s);
    let id = free_id(q.id.as_deref(), &q.tool, &lib);
    let tool = row(CMD, id, &q.tool, &held)?;
    let faults = tool_library::validate(&tool, &held);
    if !faults.is_empty() {
        return Err(bad(CMD, faults.join("; ")));
    }
    let advisories = tool_library::advisories(&tool);
    let (path, mut user) = user_file(CMD)?;
    let replaced = lib.tool(&tool.id).is_some();
    tool_library::upsert(&mut user, tool.clone());
    write(CMD, &path, &user)?;
    to_value(ToolWriteResult { tool: Some(tool), replaced, user: tool_library::user_status(), advisories })
}

fn edit(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "tool.edit";
    let q: ToolEditParams = parse(CMD, p)?;
    let lib = tool_library::library().map_err(|e| bad(CMD, e))?;
    let id = q.id.trim().to_string();
    if lib.tool(&id).is_none() {
        return Err(bad(CMD, format!("there is no tool `{id}` in the library to edit")));
    }
    let held = collets(s);
    let tool = row(CMD, id, &q.tool, &held)?;
    let faults = tool_library::validate(&tool, &held);
    if !faults.is_empty() {
        return Err(bad(CMD, faults.join("; ")));
    }
    let advisories = tool_library::advisories(&tool);
    let (path, mut user) = user_file(CMD)?;
    tool_library::upsert(&mut user, tool.clone());
    write(CMD, &path, &user)?;
    to_value(ToolWriteResult { tool: Some(tool), replaced: true, user: tool_library::user_status(), advisories })
}

fn retire(_s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "tool.retire";
    let q: ToolRetireParams = parse(CMD, p)?;
    let lib = tool_library::library().map_err(|e| bad(CMD, e))?;
    let id = q.id.trim().to_string();
    if lib.tool(&id).is_none() {
        return Err(bad(CMD, format!("there is no tool `{id}` in the library to retire")));
    }
    let (path, mut user) = user_file(CMD)?;
    // A tool the operator added leaves the file; a catalogue row is retired by id, so the
    // catalogue on disk still holds it and adding the id back restores it.
    tool_library::retire(&mut user, &id);
    write(CMD, &path, &user)?;
    to_value(ToolWriteResult { tool: None, replaced: false, user: tool_library::user_status(), advisories: Vec::new() })
}

fn to_value<T: serde::Serialize>(v: T) -> Result<Value> {
    serde_json::to_value(v).map_err(|e| EngineError::Other(format!("could not describe the tool library: {e}")))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// A name or part number becomes a lower-case id with runs of anything else as one dash:
    /// `Amana 51404` is `amana-51404`, and a part number with a slash or a space in it cannot
    /// become a path or a second id.
    #[test]
    fn an_id_is_made_from_the_part_number() {
        assert_eq!(slug("Amana 51404"), "amana-51404");
        assert_eq!(slug("  51404 / 1/8 in.  "), "51404-1-8-in");
        assert_eq!(slug("---"), "");
    }

    /// A new tool is filed under `user/<part number>`, and an id that is already in the library is
    /// **numbered** rather than replacing the row that holds it: `tool.add` never overwrites, and
    /// `tool.edit` is the command that changes a row.
    #[test]
    fn a_taken_id_is_numbered_rather_than_replacing_the_row_that_holds_it() {
        let lib = tool_library::library().expect("the catalogue reads");
        let input = ToolInput {
            part_number: Some("51404".to_string()),
            kind: Some("flat".to_string()),
            diameter: Some(6.0),
            ..ToolInput::default()
        };
        assert_eq!(free_id(None, &input, &lib), "user/51404");
        // A catalogue id is taken: the new row goes beside it, numbered.
        let taken = "drill-bits/0-2-3-5mm-drill";
        assert!(lib.tool(taken).is_some(), "the catalogue holds {taken}");
        assert_eq!(free_id(Some(taken), &input, &lib), format!("{taken}-2"));
        // No part number and no name: a tool still gets an id rather than an empty one.
        let bare = ToolInput { kind: Some("flat".to_string()), ..ToolInput::default() };
        assert_eq!(free_id(None, &bare, &lib), "user/tool");
    }

    /// The row a typed tool becomes keeps what was typed, derives the collet from the shank when
    /// none is named, and defaults the shank to the cut when the operator leaves it out.
    #[test]
    fn the_row_keeps_what_was_typed_and_derives_the_collet_from_the_shank() {
        let held = [(1, 3.0, "3 mm".to_string()), (4, 6.0, "6 mm".to_string()), (5, 6.35, "1/4 in".to_string())];
        let input = ToolInput {
            name: None,
            part_number: Some("51404".to_string()),
            manufacturer: Some("Amana Tool".to_string()),
            kind: Some("flat".to_string()),
            diameter: Some(6.0),
            flute_length: Some(18.0),
            overall_length: Some(50.0),
            flutes: Some(2),
            ..ToolInput::default()
        };
        let t = row("tool.add", "user/51404".to_string(), &input, &held).expect("a flat 6 mm cutter");
        assert_eq!(t.id, "user/51404");
        assert_eq!(t.name, "51404", "no name: the part number is the name");
        assert_eq!(t.family, MY_TOOLS);
        assert_eq!(t.shaft, Some(6.0), "no shank named: the shank is the cut");
        assert_eq!(t.collet, Some(4), "S4 is the collet that grips 6 mm");
        assert!(t.usable(), "a flat cutter with a diameter can be planned with");
        assert!(tool_library::validate(&t, &held).is_empty());

        // A cut wider than its shank is an ordinary router bit, so the row is kept — and the ratio
        // is said out loud. This used to be refused by name, which refused the operator's own bit.
        let wider = ToolInput { diameter: Some(12.7), shaft: Some(6.35), ..input.clone() };
        let t = row("tool.add", "user/wide".to_string(), &wider, &held).expect("a row");
        assert!(
            tool_library::validate(&t, &held).is_empty(),
            "a Ø12.7 head on a Ø6.35 shank is a router bit, not a mistake: {:?}",
            tool_library::validate(&t, &held)
        );
        assert!(tool_library::advisories(&t).is_empty(), "twice its shaft is not a note: {:?}", tool_library::advisories(&t));

        // A head ten times its shaft is still legal, and the write says why it is worth a look.
        let typo = ToolInput { diameter: Some(63.5), shaft: Some(6.35), corner_radius: None, ..input.clone() };
        let t = row("tool.add", "user/typo".to_string(), &typo, &held).expect("a row");
        assert!(tool_library::validate(&t, &held).is_empty(), "the shape is legal: {:?}", tool_library::validate(&t, &held));
        let notes = tool_library::advisories(&t);
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("63.5"), "the note names the head: {}", notes[0]);
    }

    /// A shank the operator typed as zero, negative or NaN is refused by name, not quietly replaced
    /// with the cutting diameter: the row that reaches the file has to be the row that was typed.
    #[test]
    fn an_impossible_typed_shank_is_refused_rather_than_coalesced_to_the_cut() {
        let held = [(1, 3.0, "3 mm".to_string()), (4, 6.0, "6 mm".to_string())];
        for shaft in [0.0, -6.35, f64::NAN] {
            let input = ToolInput {
                kind: Some("flat".to_string()),
                diameter: Some(6.0),
                shaft: Some(shaft),
                flute_length: Some(18.0),
                overall_length: Some(50.0),
                flutes: Some(2),
                ..ToolInput::default()
            };
            let t = row("tool.add", "user/bad-shank".to_string(), &input, &held).expect("a row is built so it can be judged");
            let kept = t.shaft.expect("the row carries the stated shank");
            assert!(
                if shaft.is_nan() { kept.is_nan() } else { kept == shaft },
                "the stated shank is the row's shank, not the cut: {kept} vs {shaft}"
            );
            let faults = tool_library::validate(&t, &held);
            assert!(faults.iter().any(|f| f.contains("the shank is")), "a shank of {shaft} is refused by name: {faults:?}");
        }

        // Leaving it out is still the cutter's own width, which is what an operator who types no
        // shank means.
        let input = ToolInput {
            kind: Some("flat".to_string()),
            diameter: Some(6.0),
            flute_length: Some(18.0),
            overall_length: Some(50.0),
            flutes: Some(2),
            ..ToolInput::default()
        };
        let t = row("tool.add", "user/no-shank".to_string(), &input, &held).expect("a row");
        assert_eq!(t.shaft, Some(6.0));
        assert!(tool_library::validate(&t, &held).is_empty());
    }
}