//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

pub(crate) fn parse<T: DeserializeOwned>(cmd: &str, p: &Value) -> Result<T> {
    serdejson_to(p).map_err(|msg| EngineError::BadParams { cmd: cmd.to_string(), msg })
}

/// The longest operation id the job keeps: a label, not a paragraph. It is printed on the setup
/// sheet and in the comment the program writes for the operation, so a thousand characters of it
/// is a printing fault nobody reads.
pub(crate) const MAX_ID_CHARS: usize = 64;

/// An operation id, checked where it enters the job.
///
/// The id is a label: it is printed on the setup sheet and written into the program's comments,
/// so a byte the program cannot carry is refused here, by name, rather than stored and repaired
/// on the way out. The post does sanitise a comment (`post::emit::sanitise_comment`) and that is
/// the belt; this is the braces — an id that would need sanitising never joins the job at all.
pub(crate) fn operation_id(cmd: &'static str, id: &str) -> Result<String> {
    if id.is_empty() {
        return Err(bad(
            cmd,
            "id is the empty string: an operation id is a label you can read in `cam.job` and on the setup \
             sheet, so give one — or leave `id` out and the job names it `<op>-<n>`",
        ));
    }
    // The characters are judged first, not the length: a too-long id that carries a line break has
    // to be refused as the line break, because the length refusal quotes the head of the id and
    // quoting it raw would put the line break into the refusal itself.
    for (byte, c) in id.char_indices() {
        if c.is_control() || matches!(c, '\u{2028}' | '\u{2029}') {
            let what = match c {
                '\n' => "a newline (U+000A)".to_string(),
                '\r' => "a carriage return (U+000D)".to_string(),
                '\t' => "a tab (U+0009)".to_string(),
                c if c.is_control() => format!("the control character U+{:04X}", c as u32),
                c => format!("the line separator U+{:04X}", c as u32),
            };
            return Err(bad(
                cmd,
                format!(
                    "id carries {what} at byte {byte}: an operation id is a label, and the program writes it \
                     into a comment — a line break would end that comment and the rest of the id would be \
                     read as G-code by the machine. Use printable text with no control characters and no \
                     line breaks"
                ),
            ));
        }
    }
    let chars = id.chars().count();
    if chars > MAX_ID_CHARS {
        // Escaped even though every character above is printable: the quoted head is the caller's
        // text, and a refusal is read by a person and by a log, not only by the caller.
        let head: String = id.chars().take(24).flat_map(char::escape_debug).collect();
        return Err(bad(
            cmd,
            format!(
                "id is {chars} characters: an operation id is a label of at most {MAX_ID_CHARS} characters \
                 (it is printed on the setup sheet and in every comment the program writes for the \
                 operation), so shorten `{head}…`"
            ),
        ));
    }
    if id.trim() != id {
        let shown = id.replace(' ', "␠");
        return Err(bad(
            cmd,
            format!(
                "id `{shown}` starts or ends with a space: an operation id is a label and the spaces around \
                 it are not part of it — trim it, or leave `id` out and the job names it `<op>-<n>`"
            ),
        ));
    }
    Ok(id.to_string())
}

/// The coolant word an operation asked for, checked against the five this machine documents.
///
/// The empty string is `off`: a document that never mentions coolant stays a document with no
/// `coolant` key and posts the bytes it always posted. Anything else is stored as the one word
/// the post and the setup sheet read, so `auto_vac` and `AUTO_VACUUM` are the same operation
/// setting and a typo is refused here rather than silently posting a dry program.
pub(crate) fn coolant_word(cmd: &'static str, word: Option<&str>) -> Result<String> {
    let Some(word) = word else {
        return Ok(String::new());
    };
    match cam_post::model::Coolant::of_word(word) {
        Some(cam_post::model::Coolant::Off) => Ok(String::new()),
        Some(c) => Ok(c.word().to_string()),
        None => Err(bad(
            cmd,
            format!(
                "`{}` is not a coolant this machine has: use `air` (`M7` … `M9`), `vacuum` (`M801 S100` … `M802`), \
                 `auto_vacuum` (`M331` … `M332`), `external` (`M851 S100` … `M852`) or `off`",
                word.trim()
            ),
        )),
    }
}

pub(super) fn serdejson_to<T: DeserializeOwned>(p: &Value) -> std::result::Result<T, String> {
    serde_json::from_value(p.clone()).map_err(|e| e.to_string())
}

/// The cell a field over this stock may be built at, judged at both ends.
///
/// The cell is the resolution of everything a simulated or verified run can say, so it has to be
/// a cell at both ends of the range: finer than one the field can hold is refused with the
/// finest that fits, and coarser than a handful of cells across the stock is refused with the
/// coarsest that fits. `cam.sim.reset` and `cam.verify` build a field over the same stock, so
/// both judge the cell here — a number one of them takes and the other refuses would be two
/// answers to one question, and a 1e12 mm cell is a 2 x 2 field whose `removed_pct` means
/// nothing (the card this comes from: 36.5 % of a 160 mm blank "removed" in four cells).
pub(crate) fn check_field_cell(cmd: &'static str, cell: f64, stock: [f64; 3]) -> Result<()> {
    if !cell.is_finite() || cell <= 0.0 {
        return Err(bad(cmd, format!("cell_mm must be a positive number of millimetres, not {cell}")));
    }
    let [nx, ny] = cam_field::cells_for(stock, cell);
    let cells = nx.saturating_mul(ny);
    let (w, h) = (stock[0].max(1e-3), stock[1].max(1e-3));
    if nx < MIN_CELLS_PER_SIDE || ny < MIN_CELLS_PER_SIDE {
        let coarsest = (w.min(h) / MIN_CELLS_PER_SIDE as f64).max(1e-3);
        return Err(bad(
            cmd,
            format!(
                "cell_mm {cell} over a {w:.1} x {h:.1} mm stock is a {nx} x {ny} field, coarser than the \
                 {MIN_CELLS_PER_SIDE} cells a side a field needs to show where the cutter went: ask for \
                 {coarsest:.3} mm or finer (the default is {DEFAULT_CELL_MM} mm)"
            ),
        ));
    }
    if cells > MAX_CELLS {
        // The finest cell that fits: square cells, so the area over the cap, square rooted.
        let finest = ((w * h) / MAX_CELLS as f64).sqrt();
        return Err(bad(
            cmd,
            format!(
                "cell_mm {cell} over a {w:.1} x {h:.1} mm stock would need {nx} x {ny} = {cells} cells, more than the \
                 {MAX_CELLS} a field may hold (24 MB per-field budget): use {finest:.3} mm or coarser"
            ),
        ));
    }
    Ok(())
}

/// The finest cell (mm) that fits `stock` inside [`MAX_CELLS`] (24 MB field budget).
///
/// Returns `(wanted, false)` when `wanted` already fits; otherwise returns `(coarsened, true)`
/// rounded up to 0.001 mm so `cells_for(stock, coarsened)` is guaranteed `<= MAX_CELLS`. Used
/// when the caller did not name an explicit `cell_mm` (`cam.verify`, `cam.gcode.export`,
/// `cam.verify.accept`) so large blanks like the 222 x 178 mm E13g lid still verify by default
/// rather than refusing on `DEFAULT_CELL_MM`.
pub(crate) fn fit_field_cell(wanted: f64, stock: [f64; 3]) -> (f64, bool) {
    let [nx, ny] = cam_field::cells_for(stock, wanted);
    if nx.saturating_mul(ny) <= MAX_CELLS {
        return (wanted, false);
    }
    let (w, h) = (stock[0].max(1e-3), stock[1].max(1e-3));
    let mut cell = (((w * h) / MAX_CELLS as f64).sqrt() * 1000.0).ceil() / 1000.0;
    loop {
        let [cx, cy] = cam_field::cells_for(stock, cell);
        if cx.saturating_mul(cy) <= MAX_CELLS {
            return (cell, true);
        }
        cell += 0.001;
    }
}

/// The setup an operation names has to be one the job has.
///
/// A job has one setup (side A), two when `cam.job.create` was given a flipped placement, or one
/// per index on a rotary job. A setup past the end is not "the outer side of a job that has no
/// outer side": an operation filed in one is in the job — `cam.job` lists it, with a letter for a
/// side that does not exist — and in no program, because the post of that setup refuses. The
/// caller is told the operation was added and never learns it will not be cut, so the index is
/// judged where it is named: by `cam.toolpath.add`, and again by `plan_setup` when a document
/// arrives carrying one.
pub(crate) fn setup_index(job: &CamJob, setup: u8, cmd: &'static str) -> Result<()> {
    let setups = job.setup.setup_count();
    let index = usize::from(setup);
    if index < setups {
        return Ok(());
    }
    if setups == 1 {
        return Err(bad(
            cmd,
            format!(
                "setup {} does not exist: this job has {}. `setup` is `a` (or `0`) — the side the part is \
                 modelled on — and an operation filed past it would sit in the job and in no program. Give the \
                 job a second side first with `cam.job.create {{placements: [{{}}, {{\"flip\": true}}]}}`, then add \
                 this operation with `setup: \"b\"`",
                crate::cmd::cam::setup_label(setup),
                crate::cmd::cam::setup_choices(setups)
            ),
        ));
    }
    Err(bad(
        cmd,
        format!(
            "setup {} does not exist: this job has {}. \
             An operation filed past the last one would sit in the job and in no program",
            crate::cmd::cam::setup_label(setup),
            crate::cmd::cam::setup_choices(setups)
        ),
    ))
}

pub(super) fn to_value<T: Serialize>(v: T) -> Result<Value> {
    serde_json::to_value(v).map_err(|e| EngineError::Other(format!("could not describe the CAM job: {e}")))
}

pub(crate) fn job_value(s: &Session) -> Result<Value> {
    // The profile is reported on every reply, not only when there is a job: it is what the next
    // `cam.job.create` is planned for.
    let machine = crate::cmd::machine::active(s)?;
    to_value(CamJobResult { job: s.cam.as_ref().map(CamJobView::of), machine, restore_error: s.cam_restore_error.clone() })
}

pub(super) fn job_state(s: &mut Session, p: &Value) -> Result<Value> {
    let _: CamNoParams = parse("cam.job", p)?;
    // The document's setup is what a job is: if this session has none planned, or has one of an
    // earlier setup (a design opened, an undo), plan it now. A setup that cannot be planned
    // against the design as it stands is reported in `restore_error`, not raised as an error, so
    // a panel that polls this every frame says why once instead of filling the message list.
    let _ = ensure_cam(s);
    job_value(s)
}

/// How the cutter gets down into the material, as the operation asked.
///
/// The empty string is `auto` — the planner's own policy, which is what every operation written
/// before the choice existed means and what none of them are told.
pub(crate) fn entry_word(cmd: &'static str, word: Option<&str>) -> Result<cam_core::entry::EntryMode> {
    use cam_core::entry::EntryMode;
    let Some(word) = word.map(str::trim).filter(|w| !w.is_empty()) else {
        return Ok(EntryMode::Auto);
    };
    match word.to_ascii_lowercase().as_str() {
        "auto" => Ok(EntryMode::Auto),
        "helix" => Ok(EntryMode::Helix),
        "ramp" => Ok(EntryMode::Ramp),
        "plunge" => Ok(EntryMode::Plunge),
        other => Err(bad(
            cmd,
            format!(
                "`{other}` is not an entry: how the cutter gets down is `auto` (the planner's choice), `helix`, \
                 `ramp` or `plunge`"
            ),
        )),
    }
}

/// A lead-in or lead-out, checked where it is typed: a lead is geometry, so a size that is not a
/// positive number is not a small lead, it is no lead at all.
pub(crate) fn lead_of(cmd: &'static str, at: &str, lead: Option<&solidcraft_doc::cam::CamLead>) -> Result<Option<cam_core::ops::Lead>> {
    use cam_core::ops::{Lead, LeadKind, LeadSide};
    let Some(lead) = lead else { return Ok(None) };
    if !lead.size.is_finite() || lead.size <= 0.0 {
        return Err(bad(
            cmd,
            format!(
                "{at}.size is the {} in mm, so it must be a positive number — got {}",
                if lead.kind.trim().eq_ignore_ascii_case("line") { "lead line's length" } else { "lead arc's radius" },
                lead.size
            ),
        ));
    }
    let kind = match lead.kind.trim().to_ascii_lowercase().as_str() {
        "" | "arc" => LeadKind::Arc,
        "line" | "linear" => LeadKind::Line,
        other => {
            return Err(bad(
                cmd,
                format!("{at}.kind is `arc` (a quarter circle tangent to the path) or `line` (a straight run along it), not `{other}`"),
            ));
        }
    };
    let side = match lead.side.trim().to_ascii_lowercase().as_str() {
        // Empty is the engine's own choice, which for a lead is the left of travel (the trace
        // planner's own `unwrap_or`); a word the caller gave is kept as itself.
        "" => None,
        "left" => Some(LeadSide::Left),
        "right" => Some(LeadSide::Right),
        other => return Err(bad(cmd, format!("{at}.side is `left` or `right` of the direction of travel, not `{other}`"))),
    };
    Ok(Some(Lead { kind, size: lead.size, side }))
}

/// The literal blocks an operation splices into the program, held to the rule that keeps the escape
/// hatch from becoming a hole in the verification.
///
/// A block may **comment**, **dwell** and **switch an accessory** (`M7`/`M8`/`M9`, `M491`, the
/// vacuum and probe words this machine documents) — nothing that moves an axis, changes a feed,
/// selects a tool or commands a canned cycle. Those are the lines the readback cannot follow: a
/// `G1 X10` inside a block would move the cutter to a place `cam.verify` has never judged, and the
/// file would still pass every check it makes because the check reads the plan, not the block. So
/// the word is refused where it is typed, with its line number, and the operation never joins the
/// job.
///
/// The refusal names the line as the file would number it inside the block (`lines[2]`), because a
/// block is a list the caller can count, not a file it has not written yet.
pub(crate) fn blocks_of(cmd: &'static str, id: &str, blocks: &[solidcraft_doc::cam::CamBlock]) -> Result<Vec<(bool, String)>> {
    let mut out: Vec<(bool, String)> = Vec::new();
    for (b, block) in blocks.iter().enumerate() {
        let at_start = match block.when.trim().to_ascii_lowercase().as_str() {
            "" | "start" => true,
            "end" => false,
            other => {
                return Err(bad(
                    cmd,
                    format!(
                        "{id}: blocks[{b}].when is `start` (after the spindle is running, before the first move) or \
                         `end` (after the last move, before the coolant goes off), not `{other}`"
                    ),
                ));
            }
        };
        if block.lines.is_empty() {
            return Err(bad(cmd, format!("{id}: blocks[{b}] has no `lines`: an empty block is not a block")));
        }
        for (i, raw) in block.lines.iter().enumerate() {
            let line = raw.trim();
            let where_ = format!("blocks[{b}].lines[{i}]");
            check_block_line(cmd, id, &where_, line, at_start)?;
            out.push((at_start, line.to_string()));
        }
    }
    Ok(out)
}

/// The words a literal block may carry, one line at a time.
///
/// `M7`/`M8` are allowed only at a block's `start`: an air blast turned on at the end of an
/// operation would run into the next one, which is exactly what an operation's own coolant bracket
/// exists to prevent. `M9` is allowed at either end, because turning it off is always safe.
fn check_block_line(cmd: &'static str, id: &str, where_: &str, line: &str, at_start: bool) -> Result<()> {
    if line.is_empty() {
        return Err(bad(cmd, format!("{id}: {where_} is empty: a blank line in a block is a line written for nothing")));
    }
    // A comment is the block's own words, and the post writes it as it stands.
    if line.starts_with('(') {
        if !line.ends_with(')') {
            return Err(bad(cmd, format!("{id}: {where_} opens a comment and never closes it: `{line}`")));
        }
        return Ok(());
    }
    if line.contains(['(', ')']) {
        return Err(bad(
            cmd,
            format!(
                "{id}: {where_} mixes a comment with code (`{line}`): write the comment as its own line, or as a trailing `(…)` without words after it"
            ),
        ));
    }
    let words = lex_block(line).map_err(|why| bad(cmd, format!("{id}: {where_} could not be read: {why}")))?;
    if words.is_empty() {
        return Err(bad(cmd, format!("{id}: {where_} carries no word: `{line}`")));
    }
    for (letter, value, spelling) in words {
        match letter {
            'G' => {
                // `G4` is a dwell: no axis, no modal change to the motion the plan describes.
                if (value - 4.0).abs() < 1e-9 {
                    continue;
                }
                let why = if value >= 0.0 && value <= 3.0 && value.fract() == 0.0 {
                    "is a motion code".to_string()
                } else if value >= 73.0 && value <= 89.0 && value.fract() == 0.0 {
                    "is a canned cycle, and this machine ignores one silently: the hole would look drilled in the program and not be".to_string()
                } else if (value - 43.0).abs() < 1e-9 || (value - 41.0).abs() < 1e-9 || (value - 42.0).abs() < 1e-9 {
                    "is length or cutter compensation, which is firmware-side here".to_string()
                } else {
                    "is not a code a manual block may carry".to_string()
                };
                return Err(bad(
                    cmd,
                    format!(
                        "{id}: {where_} line {spelling} {why}. A manual block may comment, dwell (`G4`) and switch an accessory; it may not move the machine, because nothing in it is checked"
                    ),
                ));
            }
            'M' => {
                let ok = if (value - 6.0).abs() < 1e-9 {
                    // A tool change would put a cutter in the spindle the plan did not ask for.
                    return Err(bad(
                        cmd,
                        format!(
                            "{id}: {where_} line {spelling} is a tool change, and the program's own `M6` is what the check follows: a second one in a block would load a tool the moves after it were not planned for"
                        ),
                    ));
                } else if (value - 3.0).abs() < 1e-9 || (value - 4.0).abs() < 1e-9 || (value - 5.0).abs() < 1e-9 {
                    false
                } else if (value - 2.0).abs() < 1e-9 || (value - 30.0).abs() < 1e-9 {
                    false
                } else if (value - 7.0).abs() < 1e-9 || (value - 8.0).abs() < 1e-9 {
                    at_start
                } else {
                    // The machine's documented non-motion words, and the ones a probe routine is
                    // written in: a stop the operator asked for, air off, the vacuum and the
                    // external port, the cutter/probe checks. Nothing here moves an axis.
                    [0.0, 1.0, 9.0, 331.0, 332.0, 491.0, 493.0, 493.2, 495.0, 801.0, 802.0, 851.0, 852.0].iter().any(|m| (value - m).abs() < 1e-9)
                };
                if !ok {
                    let extra = if (value - 7.0).abs() < 1e-9 || (value - 8.0).abs() < 1e-9 {
                        " at the start of an operation (coolant is bracketed by the operation that asked for it)"
                    } else {
                        ""
                    };
                    return Err(bad(
                        cmd,
                        format!(
                            "{id}: {where_} line {spelling} is not a code a manual block may carry{extra}: a block comments, dwells and switches an accessory, and never touches the spindle or the program's end"
                        ),
                    ));
                }
            }
            'T' => {
                return Err(bad(
                    cmd,
                    format!(
                        "{id}: {where_} line {spelling} selects a tool: a tool is the operation's `tool`, so the plan, the check and the program all name the same one"
                    ),
                ));
            }
            'X' | 'Y' | 'Z' | 'A' | 'B' | 'C' | 'I' | 'J' | 'R' | 'K' | 'F' => {
                return Err(bad(
                    cmd,
                    format!(
                        "{id}: {where_} line {spelling} carries an axis, arc or feed word: a manual block may not move, so it may not name a destination"
                    ),
                ));
            }
            'S' | 'P' | 'L' | 'Q' => {}
            _ => {
                return Err(bad(cmd, format!("{id}: {where_} line {spelling} is a word a manual block may not carry")));
            }
        }
    }
    Ok(())
}

/// Split a G-code line into `(letter, number, spelling)` without accepting anything else.
///
/// Deliberately stricter than the reader in `cam_readback`: this is what decides whether a line is
/// allowed into the program at all, so a character it does not know is a refusal and not a shrug.
fn lex_block(line: &str) -> std::result::Result<Vec<(char, f64, String)>, String> {
    let mut out = Vec::new();
    let bytes = line.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let c = line[i..].chars().next().ok_or("a byte that is not a character")?;
        if c.is_whitespace() {
            i += c.len_utf8();
            continue;
        }
        let letter = c.to_ascii_uppercase();
        if !letter.is_ascii_alphabetic() {
            return Err(format!("`{c}` is not a word letter at byte {i}"));
        }
        i += c.len_utf8();
        let start = i;
        while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.' || bytes[i] == b'-' || bytes[i] == b'+') {
            i += 1;
        }
        let number: &str = &line[start..i];
        if number.is_empty() {
            return Err(format!("`{letter}` carries no number"));
        }
        let value: f64 = number.parse().map_err(|_| format!("`{number}` is not a number"))?;
        if !value.is_finite() {
            return Err(format!("`{number}` is not a finite number"));
        }
        out.push((letter, value, format!("{letter}{number}")));
    }
    Ok(out)
}

/// The entry word as the document keeps it: empty for `auto`, else the one word the planner reads
/// back. Refused where it is typed, so a document can never hold an entry nothing understands.
pub(crate) fn entry_word_of(cmd: &'static str, word: Option<&str>) -> Result<String> {
    use cam_core::entry::EntryMode;
    let mode = entry_word(cmd, word)?;
    Ok(match mode {
        EntryMode::Auto => String::new(),
        other => other.as_str().to_string(),
    })
}

/// The path pieces as the document keeps them, with the numbers checked once, here.
///
/// A piece is either stated geometry (`line`, `arc`) or a sketch to read it from (`sketch`). The
/// sketch form is resolved **here**, when the operation is added or re-aimed, into the same two
/// literal pieces: what the document stores is the geometry, never a pointer at a drawing, so a
/// trace keeps cutting the line the operator chose even if the sketch is edited afterwards.
pub(crate) fn path_pieces(
    cmd: &'static str,
    pieces: &[crate::schema::cam::CamPathParam],
    s: &Session,
    frame: &StockFrame,
) -> Result<Vec<solidcraft_doc::cam::CamPathPiece>> {
    use solidcraft_doc::cam::CamPathPiece;
    let mut out = Vec::with_capacity(pieces.len());
    for (i, p) in pieces.iter().enumerate() {
        let kind = p.kind.trim().to_ascii_lowercase();
        match kind.as_str() {
            "line" => {
                if p.centre.is_some() || p.radius.is_some() || p.start_deg.is_some() || p.sweep_deg.is_some() {
                    return Err(bad(
                        cmd,
                        format!(
                            "path[{i}] is a `line` and carries arc fields: a line is `from` and `to`, an arc is `centre`, `radius`, `start_deg` and `sweep_deg`"
                        ),
                    ));
                }
                if p.sketch.is_some() || !p.curves.is_empty() {
                    return Err(bad(
                        cmd,
                        format!(
                            "path[{i}] is a `line` and carries `sketch`/`curves`: a line states `from` and `to`, and a `sketch` piece names a drawing to read its curves from"
                        ),
                    ));
                }
                let (Some(from), Some(to)) = (p.from, p.to) else {
                    return Err(bad(cmd, format!("path[{i}] is a `line` and needs both `from` and `to`, as [x, y] in the stock frame")));
                };
                out.push(CamPathPiece::Line { from, to });
            }
            "arc" => {
                if p.from.is_some() || p.to.is_some() {
                    return Err(bad(
                        cmd,
                        format!("path[{i}] is an `arc` and carries `from`/`to`: an arc is `centre`, `radius`, `start_deg` and `sweep_deg`"),
                    ));
                }
                if p.sketch.is_some() || !p.curves.is_empty() {
                    return Err(bad(
                        cmd,
                        format!(
                            "path[{i}] is an `arc` and carries `sketch`/`curves`: an arc states its own centre and sweep, and a `sketch` piece names a drawing to read its curves from"
                        ),
                    ));
                }
                let (Some(centre), Some(radius), Some(start_deg), Some(sweep_deg)) = (p.centre, p.radius, p.start_deg, p.sweep_deg) else {
                    return Err(bad(cmd, format!("path[{i}] is an `arc` and needs `centre`, `radius`, `start_deg` and `sweep_deg`")));
                };
                out.push(CamPathPiece::Arc { centre, radius, start_deg, sweep_deg });
            }
            "sketch" | "curve" | "curves" => {
                if p.from.is_some() || p.to.is_some() || p.centre.is_some() || p.radius.is_some() || p.start_deg.is_some() || p.sweep_deg.is_some() {
                    return Err(bad(
                        cmd,
                        format!(
                            "path[{i}] is a `sketch` and carries geometry of its own: a sketch piece names `sketch` (and optionally `curves`), and its curves are the geometry"
                        ),
                    ));
                }
                let Some(sketch) = p.sketch else {
                    return Err(bad(
                        cmd,
                        format!(
                            "path[{i}] is a `sketch` and names no `sketch`: give the feature id of the drawing to follow — every sketch command answers with the id of the sketch it made"
                        ),
                    ));
                };
                out.extend(sketch_pieces(cmd, s, frame, &format!("path[{i}]"), sketch, &p.curves)?);
            }
            other => return Err(bad(cmd, format!("path[{i}].kind is `line`, `arc` or `sketch`, not `{other}`"))),
        }
    }
    Ok(out)
}

/// One sketch's curves as path pieces, in the job's stock frame, in the order they are cut.
///
/// The curves are read from the model as it stands when the path is given: a line becomes a line,
/// an arc stays an arc (so the post writes `G2`/`G3`), and a circle is one turn. A free-form curve
/// (ellipse, spline, conic) is cut as the chords this build cuts every free-form curve as.
///
/// `curves` picks and orders them — an ordinal counting from 1, or the id the sketch commands
/// answer with (`l1`, `a2`) — and empty means every curve, in the sketch's own order. A curve is
/// turned round when that is what makes it meet the piece before it, so a sketch drawn
/// head-to-tail, or tail-to-head, cuts as one path either way.
pub(crate) fn sketch_pieces(
    cmd: &'static str,
    s: &Session,
    frame: &StockFrame,
    at: &str,
    sketch: u64,
    want: &[String],
) -> Result<Vec<solidcraft_doc::cam::CamPathPiece>> {
    use solidcraft_doc::cam::CamPathPiece;
    use solidcraft_sketch::CurveKind;

    let state = s.world_state()?;
    let found = state.sketches.iter().find(|sk| sk.feature == sketch).ok_or_else(|| {
        bad(
            cmd,
            format!(
                "{at} follows sketch {sketch}, and this design has no sketch with that feature id — every sketch \
                 command answers with the id of the sketch it made"
            ),
        )
    })?;
    let normal = found.plane.normal();
    if normal.z.abs() < 1.0 - 1e-9 {
        return Err(bad(
            cmd,
            format!(
                "{at}: sketch {sketch} lies in a plane that is not parallel to the face (its normal is {:.3}, {:.3}, {:.3}): \
                 a 2.5D path cuts in one plane, so draw the line on a plane parallel to the face the job machines",
                normal.x, normal.y, normal.z
            ),
        ));
    }
    // Sketch coordinates are the plane's own. A counter-clockwise arc there runs the same way in the
    // stock frame only while the plane looks up; a plane whose normal points down turns it round.
    let hand = if normal.z >= 0.0 { 1.0 } else { -1.0 };
    let to_stock = |p: Vec2| {
        let w = found.plane.to_world(p);
        [w.x - frame.centre.x, w.y - frame.centre.y]
    };
    let n = found.sketch.curves.len();
    if n == 0 {
        return Err(bad(cmd, format!("{at}: sketch {sketch} has no curves to follow — draw the line, the arc or the slot centreline in it first")));
    }
    let chosen: Vec<usize> = if want.is_empty() {
        (0..n).collect()
    } else {
        let mut out: Vec<usize> = Vec::with_capacity(want.len());
        for w in want {
            let w = w.trim();
            let idx = match w.parse::<usize>() {
                Ok(k) => {
                    if k == 0 || k > n {
                        return Err(bad(
                            cmd,
                            format!("{at}.curves names `{w}`, and sketch {sketch} has {n} curve(s), numbered 1 to {n}", sketch = sketch),
                        ));
                    }
                    k - 1
                }
                Err(_) => found.sketch.curves.iter().position(|c| c.id.eq_ignore_ascii_case(w)).ok_or_else(|| {
                    bad(
                        cmd,
                        format!(
                            "{at}.curves names `{w}`, and sketch {sketch} has no curve with that id — its curves are {}",
                            found.sketch.curves.iter().map(|c| format!("`{}`", c.id)).collect::<Vec<_>>().join(", ")
                        ),
                    )
                })?,
            };
            if out.contains(&idx) {
                return Err(bad(cmd, format!("{at}.curves names `{}` twice: a path cuts each curve once", found.sketch.curves[idx].id)));
            }
            out.push(idx);
        }
        out
    };

    let mut out: Vec<CamPathPiece> = Vec::new();
    let mut end: Option<[f64; 2]> = None;
    for ci in chosen {
        let curve = &found.sketch.curves[ci];
        if curve.construction {
            return Err(bad(
                cmd,
                format!(
                    "{at}.curves names `{}`, which is construction geometry: it is drawn to build the sketch, not to be \
                     cut — name the entities the cutter follows",
                    curve.id
                ),
            ));
        }
        let stored: Vec<CamPathPiece> = match &curve.kind {
            CurveKind::Line { a, b } => {
                let (Some(a), Some(b)) = (found.sketch.point(*a), found.sketch.point(*b)) else {
                    return Err(bad(cmd, format!("{at}: `{}` has a point the solver did not place: this is a bug in the sketch", curve.id)));
                };
                vec![CamPathPiece::Line { from: to_stock(a), to: to_stock(b) }]
            }
            CurveKind::Circle { c, r } => {
                let Some(c) = found.sketch.point(*c) else {
                    return Err(bad(cmd, format!("{at}: `{}` has a centre the solver did not place: this is a bug in the sketch", curve.id)));
                };
                vec![CamPathPiece::Arc { centre: to_stock(c), radius: *r, start_deg: 0.0, sweep_deg: 360.0 * hand }]
            }
            CurveKind::Arc { c, a, b } => {
                let (Some(c), Some(a), Some(b)) = (found.sketch.point(*c), found.sketch.point(*a), found.sketch.point(*b)) else {
                    return Err(bad(cmd, format!("{at}: `{}` has a point the solver did not place: this is a bug in the sketch", curve.id)));
                };
                if c.dist(a) < 1e-9 {
                    return Err(bad(cmd, format!("{at}: `{}` is an arc of radius {:.6} mm: there is nothing to cut along it", curve.id, c.dist(a))));
                }
                let centre = to_stock(c);
                let start = to_stock(a);
                let mut sweep = ((b - c).angle() - (a - c).angle()).rem_euclid(std::f64::consts::TAU);
                if sweep < 1e-12 {
                    sweep = std::f64::consts::TAU;
                }
                vec![CamPathPiece::Arc {
                    centre,
                    radius: c.dist(a),
                    start_deg: ((start[1] - centre[1]).atan2(start[0] - centre[0])).to_degrees(),
                    sweep_deg: sweep.to_degrees() * hand,
                }]
            }
            _ => {
                // A free-form curve has no exact circular form: it is cut as the chords the rest of
                // this build cuts it as, at the sketch's own tolerance.
                let pts: Vec<[f64; 2]> = found.sketch.polyline(ci).into_iter().map(to_stock).collect();
                pts.windows(2).filter(|pair| pair[0] != pair[1]).map(|pair| CamPathPiece::Line { from: pair[0], to: pair[1] }).collect()
            }
        };
        if stored.is_empty() {
            return Err(bad(cmd, format!("{at}: `{}` is shorter than a micron, so there is nothing to cut along it", curve.id)));
        }
        // The curve as it was drawn, and the same curve turned round. The first cut follows the
        // drawing; every later one takes whichever end meets the path, because that is the only
        // choice that makes one path of two pieces.
        let backwards = reverse_pieces(&stored);
        let cut = match end {
            None if curve.reversed => backwards,
            None => stored,
            Some(prev) => {
                let forward = stored.first().map_or(f64::INFINITY, |p| dist2(p.start(), prev));
                let back = backwards.first().map_or(f64::INFINITY, |p| dist2(p.start(), prev));
                if forward.min(back) > 1e-3 {
                    return Err(bad(
                        cmd,
                        format!(
                            "{at}: sketch {sketch}'s curves do not form one path — `{}` starts {:.3} mm from where the path \
                             stands, so the pieces have to meet end to start: name them in the order they are cut, or draw \
                             them touching",
                            curve.id,
                            forward.min(back)
                        ),
                    ));
                }
                if back < forward { backwards } else { stored }
            }
        };
        end = cut.last().map(|p| p.end());
        out.extend(cut);
    }
    Ok(out)
}

/// The same pieces, run the other way: each one reversed and the list turned round.
fn reverse_pieces(pieces: &[solidcraft_doc::cam::CamPathPiece]) -> Vec<solidcraft_doc::cam::CamPathPiece> {
    use solidcraft_doc::cam::CamPathPiece;
    pieces
        .iter()
        .rev()
        .map(|p| match p {
            CamPathPiece::Line { from, to } => CamPathPiece::Line { from: *to, to: *from },
            CamPathPiece::Arc { centre, radius, start_deg, sweep_deg } => {
                CamPathPiece::Arc { centre: *centre, radius: *radius, start_deg: (start_deg + sweep_deg).rem_euclid(360.0), sweep_deg: -sweep_deg }
            }
        })
        .collect()
}

/// Distance between two pieces' ends, in mm.
fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

/// A lead as the document keeps it, or `None`. The size and kind are checked here; the side is
/// stored as the one word the planner reads back.
pub(crate) fn lead_doc(cmd: &'static str, at: &str, lead: Option<&crate::schema::cam::CamLeadParam>) -> Result<Option<solidcraft_doc::cam::CamLead>> {
    let Some(lead) = lead else { return Ok(None) };
    let doc = solidcraft_doc::cam::CamLead {
        kind: match lead.kind.trim().to_ascii_lowercase().as_str() {
            "" | "arc" => "arc".to_string(),
            "line" | "linear" => "line".to_string(),
            other => {
                return Err(bad(
                    cmd,
                    format!("{at}.kind is `arc` (a quarter circle tangent to the path) or `line` (a straight run along it), not `{other}`"),
                ));
            }
        },
        size: lead.size,
        side: match lead.side.as_deref().map(str::trim).unwrap_or("").to_ascii_lowercase().as_str() {
            "" => String::new(),
            "left" => "left".to_string(),
            "right" => "right".to_string(),
            other => return Err(bad(cmd, format!("{at}.side is `left` or `right` of the direction of travel, not `{other}`"))),
        },
    };
    if !doc.size.is_finite() || doc.size <= 0.0 {
        return Err(bad(
            cmd,
            format!(
                "{at}.size is the lead's {} in mm, so it must be a positive number — got {}",
                if doc.kind == "line" { "length" } else { "radius" },
                doc.size
            ),
        ));
    }
    Ok(Some(doc))
}

/// The literal blocks as the document keeps them — `when` normalised to `start`/`end`, and every
/// line held to the rule that a block may carry no motion.
pub(crate) fn blocks_doc(cmd: &'static str, id: &str, blocks: &[crate::schema::cam::CamBlockParam]) -> Result<Vec<solidcraft_doc::cam::CamBlock>> {
    let mut out = Vec::with_capacity(blocks.len());
    for (b, block) in blocks.iter().enumerate() {
        let when = match block.when.as_deref().map(str::trim).unwrap_or("").to_ascii_lowercase().as_str() {
            "" | "start" => "start".to_string(),
            "end" => "end".to_string(),
            other => {
                return Err(bad(
                    cmd,
                    format!(
                        "{id}: blocks[{b}].when is `start` (after the spindle is running, before the first move) or `end` \
                         (after the last move, before the coolant goes off), not `{other}`"
                    ),
                ));
            }
        };
        out.push(solidcraft_doc::cam::CamBlock { when, lines: block.lines.iter().map(|l| l.trim().to_string()).collect() });
    }
    // The whole list at once, so the refusal can name the line the caller would count to.
    blocks_of(cmd, id, &out)?;
    Ok(out)
}
