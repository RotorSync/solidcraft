//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

pub(super) fn gcode_export(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.gcode.export";
    let q: CamExportParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(EngineError::Other("there is no CAM job to post: run `cam.job.create` first".to_string()));
    };
    // **A preview names what is wrong instead of leaving a button bare.** The POST card asks for
    // the program before the operator presses Export, and a destination that cannot be written to
    // is one of the reasons a post has none. The two checks the write itself makes — the session's
    // allowed folders, and that the folder it names exists — are made here, before any of the
    // work, so the card can say the reason rather than drawing a plan for a file that could never
    // exist. Nothing is created, written or probed: a preview leaves the disk exactly as it found
    // it.
    let preview = q.preview.unwrap_or(false);
    // **A dry run is written beside the program, never over it.** The caller names the cutting
    // program's path; the twin is that path with `_dryrun` before its extension. The original is
    // never opened — an operator who presses *Write dry run* after posting must still find the
    // cutting file exactly as the post left it.
    let dry_run = q.dry_run.unwrap_or(false);
    let path = if dry_run { dry_run_path(&q.path) } else { q.path.clone() };
    if preview {
        if let Err(e) = solidcraft_io::vfs::check(&path) {
            return Err(EngineError::Other(format!("the program could not be written to `{}`: {e}", path)));
        }
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(dir) = std::path::Path::new(&path).parent().filter(|d| !d.as_os_str().is_empty())
            && !dir.is_dir()
        {
            return Err(EngineError::Other(format!("the program could not be written to `{}`: the folder `{}` does not exist", path, dir.display())));
        }
    }
    if job.operations.is_empty() {
        return Err(EngineError::Other("the CAM job has no operation yet: add one with `cam.toolpath.add` before posting".to_string()));
    }
    // **The rack and the program must agree.** Every operation names an ATC slot, and every one of
    // those slots has to be a pocket this job holds. A plan may name a cutter the machine does not
    // hold yet — that is what `needs_loading` is for — but a program may not: a stale software rack
    // would post an `M6 T<n>` the changer cannot answer, or answer with a different cutter.
    // `cam.plan.accept` mounts what it takes, so an accepted plan passes this; a tool table edited
    // out from under its operations does not.
    rack_matches(job).map_err(|v| bad(CMD, v))?;
    // Which program: side A (the default) or side B, the turned-over blank. A job that names no
    // second setup has one program, and asking for `b` on it is a mistake worth saying out loud.
    // On a rotary job the default is every index in order — one program that turns A between the
    // setups — and `setup` names one index when only that one is wanted.
    let rotary_job = job.is_rotary();
    // A two-sided flat job is **two programs**, and one `cam.post` writes one file. Posting it
    // without naming a side would write side A and leave side B's program unposted — a file that
    // reads like the whole job and is half of it. So the side is asked for by name, and each file
    // says which one it is (the setup line in its header).
    let two_sided = !rotary_job && job.setup.setup_count() > 1;
    let setup: Option<u8> = match q.setup.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        None => {
            if rotary_job {
                None
            } else if two_sided {
                return Err(bad(
                    CMD,
                    "this job is two programs: setup A on the blank as it is clamped, then setup B after it has been turned \
                     over. Post one at a time — `cam.gcode.export {setup: \"a\", path: …}` and `cam.gcode.export {setup: \"b\", path: …}` — \
                     so each file says which setup it cuts and neither is mistaken for the whole job",
                ));
            } else {
                Some(0)
            }
        }
        Some(raw) if raw.eq_ignore_ascii_case("all") => {
            if rotary_job {
                None
            } else if two_sided {
                return Err(bad(
                    CMD,
                    "`all` is every index of a rotary job, and this job's two setups are two files rather than one program: \
                     post each one with `cam.gcode.export {setup: \"a\"}` and `cam.gcode.export {setup: \"b\"}`",
                ));
            } else {
                return Err(bad(CMD, "`all` is every index of a rotary job, and this job has one setup: post it without `setup`"));
            }
        }
        Some(raw) => setup_choice(Some(raw), job.setup.setup_count(), CMD)?,
    };
    // Naming the sole rotary placement still exports the entire job.
    let setup = if rotary_job && job.setup.setup_count() == 1 { None } else { setup };
    let setups: Vec<u8> = match setup {
        Some(s) => vec![s],
        None => (0..job.setup.setup_count()).map(|i| u8::try_from(i).unwrap_or(u8::MAX)).collect(),
    };
    for &s in &setups {
        if job.operations_of(s).next().is_none() {
            return Err(bad(
                CMD,
                format!(
                    "setup {} has no operation yet: add one with `cam.toolpath.add {{setup: {s}}}` before posting it",
                    setup_name(job, usize::from(s))
                ),
            ));
        }
    }
    // A selected plate hole has to land on the blank. Checked here, at the last gate before bytes
    // are written, and named by the id on the table: a hole outside the blank would plunge the bit
    // into the plate (or the air beside the blank), which is worse than a refused post.
    if let Some((op, hole)) = bed_hole_off_stock(job) {
        let [x, y] = hole.at;
        let [sx, sy] = [job.stock.size[0], job.stock.size[1]];
        return Err(bad(
            CMD,
            format!(
                "the program was not posted: hole {} of the {} plate, drilled by `{op}`, is at ({x:.2}, {y:.2}) mm in the blank's frame, \
                 which is outside the {sx:.2} × {sy:.2} mm blank (X ±{:.2}, Y ±{:.2}). Clamp the blank over that hole \
                 (`cam.job.create {{blank_xy: […]}}`) or pick a hole inside the blank's footprint",
                hole.id,
                job.machine.id,
                sx / 2.0,
                sy / 2.0
            ),
        ));
    }
    // The machine the job was planned for decides the dialect, unless the caller names one, and
    // the job is held to it one last time before a program is written: a file that runs is a
    // file that was checked when it left.
    check_job(&job.machine, job).map_err(|v| bad(CMD, format!("the job cannot run on `{}`: {v}", job.machine.id)))?;
    // The program is turned into a document once, here, because the lift is a number *about that
    // document*: an air cut, and a dry run most of all, is measured from the file's own lowest Z
    // word rather than from the plan's summary of it. Building it is pure and cheap beside the
    // check that follows.
    let post = q.post.as_deref().map(|p| p.trim().to_ascii_lowercase()).unwrap_or_else(|| job.machine.post.trim().to_ascii_lowercase());
    let document = document_of(job, setup)?;
    // An air cut is decided before anything is written, and refused here when the lift would
    // still put the cutter into the stock: a file that looks like an air cut and cuts is worse
    // than no file at all. A dry run with no number asks for the least lift that clears, worked
    // out from the cutting program's own lowest word.
    let air = air_cut_lift(job, &q, &document, &post, CMD)?;
    // **The check stands in front of every post.** A program that gouges the part, runs the shank
    // or the holder through the stock, rapids through material still standing, cuts a floor out
    // or reaches past the table is not written at all: the caller gets the findings, not a file.
    // Warnings (`load`, `chipload`) never stop a post — a heavy cut is the operator's judgement,
    // and a gate that refuses the programs the shop already runs teaches everyone to force it,
    // which is how a check becomes furniture.
    //
    // There is no off switch. `verify: false` is a caller written before this gate who meant "do
    // not check"; it gets a refusal that names the way past a failure (`force`) instead of a
    // silent bypass, because a silently skippable check is a check nobody runs.
    if q.verify == Some(false) {
        return Err(bad(
            CMD,
            "the program cannot be posted unchecked: `cam.verify` runs in front of every post, and the check \
             is not optional. To post a program it refuses — because you have looked and the finding is one \
             you accept — say so with `force: true`; the failure count and the findings are then written into \
             the program's header comment and onto the setup sheet, so the file itself carries the fact"
                .to_string(),
        ));
    }
    // **The check reads the part at the accuracy the program was planned at.** A surface pass's
    // map is at its own cell, and a coarser target is a different surface to judge its moves
    // against ([`CamJob::finest_surface_cell`]); a 2.5D job has none and keeps the default.
    let wanted_cell = job.finest_surface_cell().map_or(DEFAULT_CELL_MM, |finest| finest.min(DEFAULT_CELL_MM));
    let (check_cell, _) = fit_field_cell(wanted_cell, job.stock_envelope());
    // **A job that has accepted leftovers is judged on the whole list.** The ordinary check caps
    // what it lists at [`DEFAULT_LIMIT`]; a post that only ever saw the first twenty-four findings
    // could not tell "everything left is accepted" from "there are more places nobody has looked
    // at", and refusing on a list it never read would be as dishonest as posting over one. A job
    // with no acceptances posts at the same limit it always did, exactly as before.
    let accepted_records = job.setup.accepted.clone();
    let judged_setup = setup.unwrap_or(0);
    let check_limit = if accepted_records.iter().any(|a| a.setup == judged_setup) { MAX_LIMIT } else { DEFAULT_LIMIT };
    let mut check = run_verify(s, check_cell, None, check_limit, setup, air.unwrap_or(0.0))?;
    let forced = q.force.unwrap_or(false);

    // **Acknowledged versus unacknowledged.** A failure the job's own record names, at that place
    // and that depth, is a decision already made: it does not stop the post, and it does not make
    // the post forced. Everything else still stops it — and an acceptance never covers its
    // neighbour, because the record has to match kind, operation, place and depth (see
    // [`solidcraft_doc::cam::CamAccepted::accepts`]).
    let (unaccepted, accepted_here) = super::accept::split_failures(&check.findings, &accepted_records, judged_setup);
    // Which program is being judged, said in the refusal. An air cut is a different file from
    // the program it was planned from — the same moves at different heights — and a reader must
    // never be left thinking the cutting program was judged when the air cut was.
    let judged = match air {
        Some(lift) => format!("the air cut (every Z word {lift} mm higher)"),
        None => "the program".to_string(),
    };
    // Findings the finite list could not carry. **They stop a post whatever limit the gate asked
    // for**, because the count is arithmetic on what the check found rather than on what it printed:
    // a failure past the list is one nobody could have accepted, and posting over it would be
    // posting over work nobody read. (`more` counts every finding past the limit, warnings
    // included, and a warning never stops a post — 186 `clamp` lines on a real job pushed a hundred
    // and fifty clean findings off the list, so the gate counts the failures the list could not
    // carry, not the list's overflow.)
    // Findings the finite list could not carry. **They stop a post whatever limit the gate asked
    // for**, because the count is taken from the report's own failure total: a failure past the list
    // is one nobody could have accepted, and posting over it would be posting over work nobody read.
    // (`more` counts every finding past the limit, warnings included, and a warning never stops a
    // post — 186 `clamp` lines on a real job pushed a hundred and fifty clean findings off the list,
    // so the gate counts the failures the list could not carry, not the list's overflow.)
    let account = super::accept::failure_account(&check.findings, check.failures);
    let unheard_failures = account.unlisted;
    let unheard = unheard_failures > 0;
    if (!unaccepted.is_empty() || unheard) && !forced {
        const SHOWN: usize = 6;
        // **The count the operator reads is the report's own**, less the records that name a
        // failure: one number derived from the failure total `cam.verify` reports, not the sum of two
        // lists that happen to be disjoint today. It is `unaccepted.len() + unlisted` exactly because
        // every listed failure is either accepted or in `unaccepted` — the assertion below keeps
        // that identity honest rather than assuming it.
        let total_u64 = account.unaccepted(accepted_here.len());
        let total = usize::try_from(total_u64).unwrap_or(usize::MAX);
        debug_assert_eq!(
            total_u64,
            u64::try_from(unaccepted.len()).unwrap_or(u64::MAX).saturating_add(unheard_failures),
            "the refusal says {total_u64} but its own two lists hold {} listed and {unheard_failures} unheard",
            unaccepted.len()
        );
        // The account's own books: what it says the reply listed is what was printed, and every listed
        // failure is one of the two lists above. A refusal quoting a total the list below cannot add up
        // to is the fault this card exists to remove.
        debug_assert_eq!(
            account.listed,
            u64::try_from(unaccepted.len().saturating_add(accepted_here.len())).unwrap_or(u64::MAX),
            "the account says the reply listed {} failures; split_failures found {}",
            account.listed,
            unaccepted.len().saturating_add(accepted_here.len())
        );
        let listed: Vec<String> = unaccepted.iter().take(SHOWN).map(CamFinding::line).collect();
        let mut said = format!(
            "{judged} was not posted: `cam.verify` says {} — {} failing finding{} nobody has accepted, and nothing was written. \
             Each one is the operation, the move, how deep it goes and which way, and what to change:\n  {}",
            check.verdict,
            total,
            if total == 1 { "" } else { "s" },
            listed.join("\n  ")
        );
        if unaccepted.is_empty() {
            said = format!(
                "{judged} was not posted: `cam.verify` says {} and reports {unheard_failures} failing finding(s) beyond the list this check \
                 carries, so whether every leftover has been accepted cannot be known. Nothing was written",
                check.verdict
            );
        }
        if !accepted_here.is_empty() {
            said.push_str(&format!(
                "\n{} finding{} on this program {} accepted and are not counted: {}",
                accepted_here.len(),
                if accepted_here.len() == 1 { "" } else { "s" },
                if accepted_here.len() == 1 { "is" } else { "are" },
                accepted_here.iter().map(|(f, _)| f.place()).collect::<Vec<_>>().join(", ")
            ));
        }
        if air.is_some() {
            said.push_str(
                "\nThe check was made of the file itself, at the heights it commands: a finding that survives the lift is \
                 one the lift does not answer — something standing on the bench at those heights, or a machine limit — \
                 so this air cut would still crash the machine.",
            );
        }
        // Counted against the rows actually printed: the cap can be spent on warning-severity
        // findings that sort after the failures, so `SHOWN` is not always how many were listed.
        if total > listed.len() && !unaccepted.is_empty() {
            said.push_str(&format!("\n  … and {} more; `cam.verify` lists them all", total - listed.len()));
        }
        said.push_str(
            "\nFix what is named and post again. A **leftover** finding (`missed_material`, `unfinished_allowance`) you have looked \
             at and accept is recorded with `cam.verify.accept {at: [x, y], reason: \"…\"}` — then the post carries it, with the \
             reason, instead of refusing. To post the program as it stands — the operator is the authority on their own machine \
             — post it with `force: true`: the finding count and the findings are then written into the program's header comment \
             and onto the setup sheet.",
        );
        return Err(bad(CMD, said));
    }
    if rotary_job && setup.is_none() && air.is_none() && !forced && !check.access.part_complete {
        return Err(bad(CMD, format!("Rotary part coverage is incomplete: {} outstanding places. {}",
            check.checked.missed_material_places, check.unknown.join(", "))));
    }
    // The one record of what the check said, for the reply, the header comment and the sheet. A
    // program that passed carries it too: an advisory the operator may want to read is not
    // ceremony, and it costs no interaction.
    //
    // **A post that heads its file shifts every motion block down by those lines**: the acceptance
    // block (a sentence and two lines per place) and, for a forced post, the override (a sentence
    // and one line per failure). The findings those lines print name the file that will exist, so
    // their line numbers are shifted by exactly that count before anything is rendered.
    let headed = !accepted_here.is_empty() || (forced && !unaccepted.is_empty()) || check.swept.is_some();
    let shift = if headed {
        let ack = if accepted_here.is_empty() { 0 } else { 1 + accepted_here.len() };
        let force = if forced && !unaccepted.is_empty() { 1 + unaccepted.len() } else { 0 };
        // The swept-envelope sentence is one line, and it stands in front of the program like the
        // two blocks above: a finding's line number is a line of the file that will exist.
        let swept = if check.swept.is_some() { 1 } else { 0 };
        u64::try_from(ack + force + swept).unwrap_or(0)
    } else {
        0
    };
    if shift > 0 {
        for f in &mut check.findings {
            if let Some(line) = f.line {
                f.line = Some(line + shift);
            }
        }
    }
    // Rendered from the shifted text, so the file's own header names the lines of the file it is
    // being written into.
    let (unaccepted, accepted_here) = super::accept::split_failures(&check.findings, &accepted_records, judged_setup);
    let gate = CamPostCheckView {
        verdict: check.verdict.clone(),
        // **The height the check judged at.** 0 is the program that cuts; an air cut's lift is the
        // fact that makes its verdict a statement about the file on the card rather than about the
        // program it was planned from.
        lift_mm: air.unwrap_or(0.0),
        forced: forced && !unaccepted.is_empty(),
        accepted: accepted_here.iter().map(|(f, reason)| super::accept::view(f, reason)).collect(),
        // **What the check forgave, said in the file.** Carried through the gate so the posted
        // header and the setup sheet print the same sentence, and so reopening the job still knows
        // what its last program left.
        swept: check.swept.clone(),
        failures: unaccepted.iter().map(CamFinding::line).collect(),
        warnings: check.findings.iter().filter(|f| f.severity != "failure").map(CamFinding::line).collect(),
        more: check.more,
        unlisted_failures: account.unlisted,
    };
    // **An approval and an override are both never silent.** The program itself carries the fact:
    // the leftovers this job has accepted with their reasons, and — for a forced post — one
    // sentence saying it was posted over a failed check plus each failure. A file read at the
    // machine, a day later, by someone who was not at the screen, says what was decided and why.
    let mut notes = header_notes(&gate);
    notes.extend(setup_notes(job, judged_setup));
    // A dry run is not only lifted, it says **which file it is a twin of**: the header carries the
    // cutting program's path and the lift, so the card read at the machine cannot be mistaken for
    // the program it rehearses. A cutting program and an air cut written over their own path say
    // nothing extra, so every file posted before this field existed is byte-identical.
    if dry_run {
        notes.insert(
            0,
            format!(
                "DRY RUN — the air-cut twin of {} — nothing is cut, every Z word shifted +{} mm; the cutting program is unchanged",
                q.path,
                air.map_or_else(|| "0".to_string(), trim_lift)
            ),
        );
    }
    // **What this file is, and who wrote it.** The role is decided where the caller's intent is
    // known — a preview writes nothing, an air cut is a dry run at its lift, everything else is the
    // cut — and the same block is rendered into the program the reply describes, so the card and
    // the file cannot name different files.
    let role = match (preview, air) {
        (true, _) => cam_post::Role::Preview,
        (false, Some(lift)) => cam_post::Role::DryRun { lift_mm: lift },
        (false, None) => cam_post::Role::Cut,
    };
    let identity = provenance_of(s, job, role);
    let text = render_document(job, &document, &post, air, &notes, Some(&identity))?;
    // **The numbers the card prints about the program are the program's, not the preview's.** `lines`
    // and `bytes` say what the file will be — the thing an operator checks with `wc` and `ls` after
    // the press — so they are read off the text that would be *written*: the one whose role line
    // says `cut` (or `dry run`), not the preview's own `preview — … no file yet`. Counting the
    // preview's line in made the block heavy by exactly its difference (fifty-six bytes on a 2.5D
    // job), so a preflight said one size and the file on disk another. Nothing else differs between
    // the two texts: same header, same moves, same clock, and the role line is the only field that
    // moves.
    let (bytes, lines) = if preview {
        let mut as_written = identity.clone();
        as_written.role = match air {
            Some(lift_mm) => cam_post::Role::DryRun { lift_mm },
            None => cam_post::Role::Cut,
        };
        let written = render_document(job, &document, &post, air, &notes, Some(&as_written))?;
        (written.len() as u64, written.lines().count() as u64)
    } else {
        (text.len() as u64, text.lines().count() as u64)
    };
    // **The lift is judged on the file, once the file exists as text.** The request was resolved
    // above; this is the rule that makes it a dry run rather than a cut, read off the Z words the
    // machine will actually see: the rendered program's own lowest point has to stand clear of the
    // stock top by the longest flute in the rack. Too small a lift is refused here with the number
    // that would work, before anything is written — and a refused twin leaves the cutting program
    // exactly as it was, because the twin is the only path this post ever writes.
    //
    // The numbers it reports are the file's, not the plan's: the post rounds every word to the
    // micron and adds approaches the plan does not have, and the reply's `air_cut.min_z_after` is
    // the one an operator can check against the file with their own eyes.
    let air_numbers = match air {
        Some(lift) => air_clearance(job, &text, lift, CMD)?,
        None => None,
    };
    // **Nothing is written that was not read back.** Every check above this line inspects the
    // *plan*; this one inspects the bytes. The file is re-parsed into the same kind of motion, held
    // to the document it was posted from (every move, its rate, its tool, its arcs), and then the
    // same verify pass is run on the **re-parsed** program. A post that drops a move, subtracts an
    // offset twice, chords an arc, loads the wrong tool or writes a `G43` is refused here with the
    // line and the move named, instead of being found at the machine.
    //
    // What this cannot see is said in `readback.notes` rather than passed over: a rotary program's
    // per-index field, and the blocks of the file that move the machine in its own coordinates.
    let readback = crate::cmd::cam_readback::read_for_post(&text, &post);
    let frame = cam_post::emit::Frame::for_stock(&document.stock)
        .map_err(|e| EngineError::Other(format!("the posted program's work zero cannot be mapped: {e}")))?;
    let arcs = if post == "grbl" || job.machine.dialect.arc_mode.eq_ignore_ascii_case("ij_arcs") {
        cam_post::ArcMode::G2G3
    } else {
        cam_post::ArcMode::Chord
    };
    let posted = crate::cmd::cam_readback::Posted {
        doc: &document,
        frame,
        arcs,
        z_change: job.settings.safe_z.max(cam_post::carvera::Z_CHANGE),
        lift: air.unwrap_or(0.0),
    };
    let trip = crate::cmd::cam_readback::round_trip(&posted, &readback);
    let mut readback_faults: Vec<String> = readback.faults().iter().map(crate::cmd::cam_readback::Said::line_text).collect();
    readback_faults.extend(trip.faults.iter().cloned());
    let mut readback_notes: Vec<String> = Vec::new();
    if readback.machine_blocks > 0 {
        readback_notes.push(format!(
            "{} block(s) of the file move the machine in its own coordinates — the zeroing routine, the probe, \
             the park before a rotary index — and the move-by-move comparison does not follow the work frame \
             through them: the plan has no move in them either",
            readback.machine_blocks
        ));
    }
    let planned_arcs = document.operations.iter().flat_map(|o| o.segments.iter()).filter(|s| s.kind == "arc").count();
    // The check on the file, with the same part, the same bench and the same cell the plan was
    // judged with — two benches would be two answers, and the difference would be the bench's.
    let plan_program = match (setup, job.is_rotary()) {
        (Some(s), false) => cam_verify::program_of_setup(job, s),
        _ => cam_verify::program_of(job),
    };
    let from_file = crate::cmd::cam_readback::program_of(&plan_program, &readback, &trip, &posted, PATH_CHORD);
    let mut judged_unknown: Vec<String> = Vec::new();
    let mut judged_limits: Vec<String> = Vec::new();
    let plan_order: Vec<String> = plan_program.ops.iter().map(|o| o.id.clone()).collect();
    let judged = judgement(s, job, job.stock_envelope(), check_cell, setup, &plan_order, &mut judged_unknown, &mut judged_limits);
    let mut same = true;
    if job.is_rotary() {
        // A rotary program's field is rebuilt per index, with the part turned to meet it
        // (`rotary_report`), because a height map cannot hold a wall. The readback still holds the
        // file to the document move for move, word for word; the per-index field comparison is the
        // plan's, and the reply says so rather than implying it was made.
        readback_notes.push(
            "this is a 4th-axis program: the file was held to the plan move for move, but the per-index field \
             check was run on the plan, not on the re-parsed text — a rotary program's part is turned to meet \
             each index, and the field is rebuilt per setup"
                .to_string(),
        );
    } else {
        let start = if judged_setup == 0 {
            None
        } else {
            Some(super::checks::verification_carry(s, job, judged_setup, job.stock.size, check_cell, CMD)?.field_on(check_cell))
        };
        if start.is_some() {
            readback_notes.push(format!("Side B readback and plan both start on carried Side A stock at {check_cell:.4} mm per cell"));
        }
        let verify = |program: &cam_verify::Program| {
            cam_verify::verify_on_from(program, job.stock.size, check_cell, judged.target.as_ref(), check_limit, &judged.bench, air.is_none(), start.as_ref())
        };
        let on_file = verify(&from_file);
        let on_plan = verify(&plan_program);
        let differs = findings_differ(&on_plan, &on_file, &plan_program.ops);
        if !differs.is_empty() {
            same = false;
            readback_faults.push(
                "the re-parsed program does not verify the same as the plan: the plan is right and the file is \
                 wrong, so the difference is a fault in the post — every finding the plan carried had to fire on \
                 the text, at the same place and the same depth"
                    .to_string(),
            );
            readback_faults.extend(differs);
        }
    }
    let clean = readback_faults.is_empty();
    if !clean && !forced {
        const SHOWN: usize = 8;
        let listed: Vec<String> = readback_faults.iter().take(SHOWN).cloned().collect();
        let mut said = format!(
            "the program was not written: reading the posted text back says it is not the program the plan \
             describes — {} fault{}, each naming its line and the move:\n  {}",
            readback_faults.len(),
            if readback_faults.len() == 1 { "" } else { "s" },
            listed.join("\n  ")
        );
        if readback_faults.len() > SHOWN {
            said.push_str(&format!("\n  … and {} more", readback_faults.len() - SHOWN));
        }
        said.push_str(
            "\nThis is a fault in the post, not in the plan: nothing was written, because a file the check \
             cannot recognise is a file nobody can promise the machine. To write it anyway — the operator is \
             the authority on their own machine — post it with `force: true`; the faults are then written into \
             the program's header comment.",
        );
        return Err(bad(CMD, said));
    }
    // What was written, in the numbers a caller can assert: the lift asked for, where the
    // program reached before it, and where the file's lowest move reaches now. `min_z_after` is
    // read out of the file itself, so a caller comparing it with the text scans the same words the
    // controller will.
    let air_cut = match (air, air_numbers) {
        (Some(lift), Some(numbers)) => CamAirCutView {
            enabled: true,
            lift_mm: lift,
            min_z_before: numbers.low_before,
            min_z_after: numbers.low,
            max_z_after: Some(numbers.high),
            minimum_lift_mm: numbers.minimum_lift,
        },
        _ => CamAirCutView {
            enabled: false,
            lift_mm: 0.0,
            min_z_before: job.deepest(),
            min_z_after: job.deepest(),
            max_z_after: None,
            minimum_lift_mm: ceil_lift((longest_flute(job) - job.deepest()).max(0.0)),
        },
    };
    // **A preview stops here.** Everything above this line is the post — the check, the text, the
    // read-back held to the plan, the counts — and none of it wrote a byte. What the session says
    // about the last program posted *from this job* is left alone: the air cut and the override
    // are facts about a file that exists, and a preview made no file. **Nor does a dry run change
    // them**: its twin is a rehearsal beside the program, and the card must go on describing the
    // cutting file the operator actually posted.
    if !preview {
        solidcraft_io::vfs::write(&path, text.as_bytes())
            .map_err(|e| EngineError::Other(format!("the program could not be written to `{}`: {e}", path)))?;
        if !dry_run {
            // The sheet travels with the card: a program posted as an air cut must be described as
            // one until something else is posted from this job.
            s.cam_air = air.is_some().then(|| air_cut.clone());
            // And a program that heads its file travels as one: the sheet prints the override, or
            // the leftovers this job has accepted with their reasons, until the next post clears
            // it — the sheet and the file are carried to the machine together.
            s.cam_post_override = gate.heads_the_file().then(|| gate.clone());
            if let Some(markers) = s.cam_post_resume.get_mut(usize::from(judged_setup)) {
                *markers = Some(super::checks::rendered_resume_points(&document, &text));
            }
        }
    }
    let preview_lines: Vec<String> = text.lines().take(8).map(str::to_string).collect();
    // What reading the file back found, in the numbers a caller can assert rather than in a verdict
    // alone: how many lines and moves the text has, how many the plan states, whether every one of
    // them is in the file at its place and rate under its tool, whether the check fired on the
    // text exactly as it fired on the plan, and — when it did not — every fault with its line.
    let readback_view = CamReadbackView {
        lines: readback.lines as u64,
        moves: readback.moves.len() as u64,
        planned: trip.segments as u64,
        arcs: readback.arcs as u64,
        planned_arcs: planned_arcs as u64,
        round_trip: trip.ok(),
        same_findings: same,
        faults: readback_faults,
        notes: readback_notes,
        machine_blocks: readback.machine_blocks as u64,
        slots: readback.slots.clone(),
    };
    to_value(CamExportResult {
        path: path.clone(),
        dry_run,
        source: dry_run.then(|| q.path.clone()),
        written: !preview,
        bytes,
        lines,
        post,
        preview: preview_lines,
        // The zero's distance from each anchor the machine publishes — the numbers the operator
        // types into the controller before the first cut, and the same rows the setup sheet prints
        // (one subtraction, in `cam.setup.sheet`'s own function).
        anchors: crate::cmd::cam_sheet::anchor_views(job, setup.unwrap_or(0)),
        // The program's own clock, its Z range, its tabs and its tool changes: the numbers the
        // POST card puts in front of the button, from the plan the file is written from.
        program: super::view::program_view(job, setup),
        identity: CamIdentityView {
            version: identity.version.clone(),
            build: identity.build.clone(),
            job: identity.job.clone(),
            document: identity.document.clone(),
            revision: identity.revision,
            updated: identity.updated.clone(),
            exported: identity.exported.clone(),
            role: identity.role.words(),
            summary: identity.summary(),
            header: identity.lines(),
        },
        air_cut,
        check: gate,
        readback: readback_view,
    })
}

/// The findings the plan carries and the findings the **re-parsed file** carries, held to each other.
///
/// This is the card's own sentence made checkable: *"the plan is right and the file is wrong"*. A
/// finding is the same finding when it is the same kind, in the same operation, at the same place
/// and the same depth — not when it has the same index, because the file has blocks the plan does
/// not (the lift, the traverse at the safe plane, the retract before the next tool) and every index
/// after the first of them is shifted. Comparing indices would report a difference on every
/// program that has ever posted; comparing the finding itself reports one exactly when the text
/// does something else.
///
/// Positions are compared to 0.1 mm and depths to 0.05 mm — one chord of the coarsest linearisation
/// either side of the post. The plan is walked in chords of [`PATH_CHORD`] and the Carvera post
/// linearises at its own finer tolerance, so the closest point of a move can differ by a chord's
/// sag between the two; anything a post could get wrong — missing the cut, cutting deeper, cutting
/// somewhere else — is orders of magnitude larger than that.
///
/// An empty result is "the same findings". Each entry is a sentence naming the finding, the
/// operation and the depth, so a refusal says which check disagreed rather than that one did.
pub(super) fn findings_differ(plan: &cam_verify::Report, file: &cam_verify::Report, ops: &[cam_verify::OpMeta]) -> Vec<String> {
    type Key = (String, &'static str, String, i64, i64, i64, i64, Option<String>);
    // A **sampled** finding: the check that reports it searches a raster of cells and names one of
    // them, so its `at` is where the sample happened to fall, not a fact the post is responsible
    // for. `missed_material` reports "the worst cell of a place" — the first cell of the region in
    // raster order, which sits on its boundary and moves when the swept boundary moves by a micron.
    // The file's coordinates are the plan's rounded to three decimals, so the sample can land a cell
    // away from the plan's without the program having changed at all. A gouge is *not* in this
    // class: it names the deepest sample of one move, and a move's geometry is pinned to 1.6 µm by
    // `round_trip`, so its place is compared like every other finding's.
    let sampled = |kind: &str| matches!(kind, "missed_material");
    let key = |f: &cam_verify::Finding| -> Key {
        let op = ops.get(f.op).map_or_else(|| format!("operation {}", f.op), |o| o.id.clone());
        // A finding about an operation's numbers rather than a place in the program: `load` and
        // `exceeds_flute` name the operation and the depth, and the file's first move of that
        // operation starts where the post's retract left the tool, not where the plan's did. Their
        // position is the operation's own, so it is not compared.
        let at = if matches!(f.kind, "load" | "exceeds_flute") || sampled(f.kind) { [0.0; 3] } else { f.at };
        // A sampled finding's `at` and depth are both read off that raster, at whichever cell the
        // sweep named: the same part scores 25.50 mm at one cell and 25.75 mm two cells over, and
        // the file's coordinates are the plan's rounded to three decimals, so the sample can move a
        // cell without the program having changed at all. It is compared by what it is about — the
        // kind, the operation, the obstacle — and by how many places it found; a program that stops
        // clearing a region changes that count for its operation.
        let into = if sampled(f.kind) { 0 } else { (f.into * 20.0).round() as i64 };
        (
            f.kind.to_string(),
            f.severity,
            op,
            (at[0] * 10.0).round() as i64,
            (at[1] * 10.0).round() as i64,
            (at[2] * 10.0).round() as i64,
            into,
            f.obstacle.clone(),
        )
    };
    let said = |k: &Key| -> String {
        let (kind, severity, op, x, y, z, into, obstacle) = k;
        let place = format!("X{:.1} Y{:.1} Z{:.1}", *x as f64 / 10.0, *y as f64 / 10.0, *z as f64 / 10.0);
        let Some(name) = obstacle else {
            return if sampled(kind) {
                format!("a `{kind}` {severity} in `{op}`")
            } else {
                format!("a `{kind}` {severity} in `{op}` at {place}, {:.2} mm", *into as f64 / 20.0)
            };
        };
        format!("a `{kind}` {severity} in `{op}` at {place} into `{name}`")
    };
    let mut plan_keys: Vec<Key> = plan.findings.iter().map(key).collect();
    let mut file_keys: Vec<Key> = file.findings.iter().map(key).collect();
    plan_keys.sort();
    file_keys.sort();
    let mut out: Vec<String> = Vec::new();
    for k in &plan_keys {
        if let Some(i) = file_keys.iter().position(|f| f == k) {
            file_keys.remove(i);
        } else {
            out.push(format!("the plan carries {}; the file does not — the post moved, dropped or changed the cut that made it", said(k)));
        }
    }
    for k in &file_keys {
        out.push(format!("the file carries {}; the plan does not — the text does something the plan never asked for", said(k)));
    }
    if plan.more != file.more {
        // Both lists were cut at the same limit, so the number beyond it has to agree too.
        out.push(format!(
            "the plan has {} finding(s) beyond the limit and the file has {}: the text does not carry the same program",
            plan.more, file.more
        ));
    }
    out.truncate(6);
    out
}

/// How far the file is lifted, mm, or `None` for the program that cuts.
///
/// Four answers, and each is refused by name rather than guessed:
///
/// * `air_cut_mm: N` lifts by exactly `N` — the operator's own number, rounded to the micron the
///   program is written at so every Z word is the cutting one plus exactly N and the diff reads
///   as a shift rather than a drift;
/// * `air_cut: true` lifts by the job's own clearance height — the height it parks at, which is
///   its safe plane raised to the post's proven tool-change clearance. That is the lift the
///   program already flies at between cuts, so an air cut at it walks the path at the heights
///   the cutting program itself uses;
/// * `dry_run: true` **without a number** lifts by the least that clears the stock (see below);
///   it is a dry run by definition, and a twin that cannot be run would be no rehearsal at all;
/// * both `air_cut` and `air_cut_mm` at once is refused: two numbers for one lift is how a file
///   gets lifted twice.
///
/// **The lift is refused when it still leaves flute in the stock.** The cutting program is
/// rendered once, here, and its own lowest `Z` word is read out of the text: the lifted file's
/// lowest point is that number plus the lift, and it must stand at or above the longest flute in
/// the rack above the stock top (Z0). A request that fails is refused with the smallest lift that
/// would clear — a number, not a guess — and nothing is written. Judging the rendered words
/// rather than the plan is what makes the rule about the file the machine runs: the post rounds
/// to the micron and adds approaches the plan does not have.
pub(super) fn air_cut_lift(
    job: &CamJob,
    q: &CamExportParams,
    document: &cam_post::model::Toolpath,
    post: &str,
    cmd: &'static str,
) -> Result<Option<f64>> {
    if q.air_cut.is_some() && q.air_cut_mm.is_some() {
        return Err(bad(
            cmd,
            "give `air_cut` or `air_cut_mm`, not both: one number decides how far every Z is lifted, so a \
             file cannot be lifted twice. `air_cut: true` lifts by the job's own clearance height; `air_cut_mm` \
             lifts by the millimetres it names"
                .to_string(),
        ));
    }
    let dry_run = q.dry_run.unwrap_or(false);
    // Two opposites named at once: a dry run is an air cut, so `dry_run: true` with `air_cut: false`
    // is a contradiction rather than a request either field can honour.
    if dry_run && q.air_cut == Some(false) && q.air_cut_mm.is_none() {
        return Err(bad(
            cmd,
            "a dry run is an air cut — every Z word lifted clear of the stock — so `dry_run: true` with \
             `air_cut: false` asks for the two opposites at once. Drop `air_cut: false`, or give the lift \
             with `air_cut_mm`"
                .to_string(),
        ));
    }
    let asked = dry_run || q.air_cut == Some(true) || q.air_cut_mm.is_some();
    if !asked {
        return Ok(None);
    }
    let park = job.settings.safe_z.max(cam_post::carvera::Z_CHANGE);
    // The cutting program's own lowest word, rendered once: the number every Z word of the file
    // will carry the lift above, and the number the clearance rule is stated in.
    let cut_text = render_document(job, document, post, None, &[], None)?;
    let cut_low = program_z_range(&cut_text).map(|(low, _)| low);
    let margin = longest_flute(job);
    // The least lift that puts the file's lowest point at or above `margin`: a dry run with no
    // number uses it, and a refusal names it. Floored at a micron, because a lift of zero is not a
    // lift.
    let minimum = cut_low.map_or(0.001, |low| ceil_lift((margin - low).max(0.0))).max(0.001);
    let lift = match (q.air_cut, q.air_cut_mm) {
        (None, None) => minimum,
        (Some(false), None) => return Ok(None),
        (Some(true), None) => park,
        (_, Some(mm)) => {
            if !mm.is_finite() || mm <= 0.0 {
                return Err(bad(cmd, format!("`air_cut_mm` is the lift in millimetres, so it must be a positive number, not {mm}")));
            }
            mm
        }
    };
    // Written at the micron the program is written at, so `air = cut + lift` exactly.
    let lift = (lift * 1000.0).round() / 1000.0;
    if lift <= 0.0 {
        return Err(bad(cmd, "an air cut has to lift the program: that lift rounds to 0 mm".to_string()));
    }
    // **The rule this whole mode exists for.** A lift that leaves flute in the material is not a
    // dry run — the operator would be watching a cut — so it is refused before the check runs and
    // before a byte is written, with the number that would work.
    if let Some(low) = cut_low
        && low + lift + 1e-9 < margin
    {
        let before = low;
        let after = low + lift;
        let needed = ceil_lift((margin - before).max(0.0)).max(0.001);
        return Err(bad(
            cmd,
            format!(
                "an air cut lifted by {} mm would still reach the stock: the file's lowest Z word is Z{before:.3} before the lift \
                 and Z{after:.3} after it, which does not clear the stock top (Z0.000) by the {margin:.3} mm of flute this \
                 job's longest cutter has — so the tool would still be in the material. The lift has to put that point at \
                 or above Z{margin:.3}, which needs {} mm. Give `air_cut_mm` of at least {} or `air_cut: true` for the \
                 job's own clearance",
                trim_lift(lift),
                trim_lift(needed),
                trim_lift(needed),
            ),
        ));
    }
    // An air cut and an in-file probing routine cannot both be honoured: the block's Z words are
    // the routine's own and are not lifted, so the file would not be the same program with every Z
    // shifted. Refused here, in front of the check, because it is the *request* that cannot be
    // honoured — whether the cutting program would leave material has nothing to do with a file
    // that cuts nothing.
    if crate::cmd::cam_probe::block(job).is_some() {
        return Err(bad(
            cmd,
            "an air cut was asked of a program with an in-file probe block: the probe's own Z words are not the \
             program's and are not lifted, so this would not be the same program with every Z shifted. Post the air \
             cut with the profile's probe style `off`, or probe as its own step"
                .to_string(),
        ));
    }
    // The gantry is the machine's own ceiling on any height it is asked to fly at.
    job.machine
        .check_clearance(park + lift)
        .map_err(|v| bad(cmd, format!("an air cut lifted by {:.3} mm parks at {:.3} mm above the stock top, and {v}", lift, park + lift)))?;
    Ok(Some(lift))
}

/// Where the dry-run twin of a program lives: the same folder and the same name with `_dryrun`
/// before the extension — `part.nc` → `part_dryrun.nc`. A name that already ends that way is left
/// alone, so pressing twice cannot produce `part_dryrun_dryrun.nc`. A path with no extension gets
/// the suffix on the end.
pub fn dry_run_path(path: &str) -> String {
    let p = std::path::Path::new(path);
    let stem = p.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
    if stem.ends_with("_dryrun") {
        return path.to_string();
    }
    let name = match p.extension().map(|e| e.to_string_lossy().to_string()) {
        Some(ext) if !ext.is_empty() => format!("{stem}_dryrun.{ext}"),
        _ => format!("{stem}_dryrun"),
    };
    match p.parent().filter(|d| !d.as_os_str().is_empty()) {
        Some(dir) => dir.join(name).to_string_lossy().to_string(),
        None => name,
    }
}

/// The lowest and highest `Z` word a posted program commands, read out of the text itself — the
/// numbers the machine will actually reach, after the post has rounded them and after every lift
/// has been added.
///
/// Comment lines are skipped (the banner names the lift in words, not in a move), and so are
/// parenthesised comments at the end of a block. `None` when the program commands no Z at all.
fn program_z_range(text: &str) -> Option<(f64, f64)> {
    let mut range: Option<(f64, f64)> = None;
    for line in text.lines() {
        let code = line.split('(').next().unwrap_or_default();
        let code = code.trim_start();
        if code.is_empty() || code.starts_with(';') || code.starts_with('%') {
            continue;
        }
        for word in code.split_whitespace() {
            if let Some(n) = word.strip_prefix('Z')
                && let Ok(z) = n.parse::<f64>()
                && z.is_finite()
            {
                range = Some(range.map_or((z, z), |(low, high)| (low.min(z), high.max(z))));
            }
        }
    }
    range
}

/// A lift rounded **up** to the micron the program is written at: the least lift that is at least
/// `v`, so a minimum worked out from a file's own thousandths can never land a micron short.
fn ceil_lift(v: f64) -> f64 {
    let micros = ((v * 1000.0) * 1e6).round() / 1e6;
    micros.ceil() / 1000.0
}

/// The longest flute in the job's rack, mm: the length of cutter that has to stand clear of the
/// stock for the program to be a dry run rather than a cut. The planner's own 12 mm default speaks
/// for a rack that states no length at all.
fn longest_flute(job: &CamJob) -> f64 {
    let stated = job
        .tools
        .iter()
        .filter_map(|t| t.flute_length)
        .chain(std::iter::once(job.tool.flute_length))
        .filter(|f| f.is_finite() && *f > 0.0)
        .fold(0.0_f64, f64::max);
    if stated > 0.0 { stated } else { 12.0 }
}

/// What a lifted file's own Z words say: where it reached before the lift, where it reaches after
/// it, where it retreats to, and the least lift that would have cleared the stock.
struct AirNumbers {
    low_before: f64,
    low: f64,
    high: f64,
    minimum_lift: f64,
}

/// **Hold the rendered file to the one rule that makes it a dry run.** The lowest Z the program
/// commands has to stand at or above the stock top by the longest flute in the rack: anything less
/// leaves cutter in the material and the operator would be watching a cut, not a rehearsal.
///
/// The lift itself was already held to the same rule when it was resolved ([`air_cut_lift`]);
/// this pass is the second half of the guarantee, made on the bytes that will be written rather
/// than on the cutting program they were computed from. It returns the numbers the reply reports,
/// read out of the file, so a caller can check them against the text itself.
fn air_clearance(job: &CamJob, text: &str, lift: f64, cmd: &'static str) -> Result<Option<AirNumbers>> {
    let Some((low, high)) = program_z_range(text) else {
        return Ok(None);
    };
    let margin = longest_flute(job);
    let low_before = low - lift;
    let minimum_lift = ceil_lift((margin - low_before).max(0.0)).max(0.001);
    if low + 1e-9 < margin {
        return Err(bad(
            cmd,
            format!(
                "the rendered air cut still reaches the stock: its lowest Z word is Z{low_before:.3} before the lift and \
                 Z{low:.3} after it, and the {margin:.3} mm of flute this job's longest cutter has needs that point at or \
                 above Z{margin:.3} — a lift of at least {} mm. Nothing was written",
                trim_lift(minimum_lift),
            ),
        ));
    }
    Ok(Some(AirNumbers { low_before, low, high, minimum_lift }))
}

/// A millimetre number as the program writes it: up to three decimals, no trailing zeros.
pub(super) fn trim_lift(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".to_string() } else { s.to_string() }
}

/// The Carvera post configured from a machine profile: the arc spelling the profile posts, the
/// probing block it asks for, and the collet table its firmware can change.
///
/// The post takes the profile through its own public configuration — nothing here writes G-code
/// itself, and nothing here is a second post. What the Carvera machine decides is (1) the arc
/// spelling (`dialect.arc_mode`: chords are the proven path, `ij_arcs` what the firmware can
/// draw), (2) the probe block (`probe.style`, grid, clearance, offset) and (3) the collets
/// (`spindle.collets` and `atc.collet_change_max_index`), which decide whether an `M6` carries
/// `S<k>`: the firmware goes to the manual-change position and swaps the collet, and it drops an
/// index above its ceiling, so the post is told the ceiling too and never writes one it would
/// ignore.
pub(crate) fn post_for(machine: &MachineProfile) -> cam_post::CarveraPost {
    let mut post = cam_post::CarveraPost::new();
    if machine.firmware == crate::machine::Firmware::Community {
        post = post.with_register_zeroing();
    }
    if machine.dialect.arc_mode.eq_ignore_ascii_case("ij_arcs") {
        post = post.with_arcs();
    }
    post.probe = cam_post::ProbeConfig {
        style: probe_style(machine),
        grid: machine.probe.grid,
        clearance: machine.probe.clearance,
        offset: machine.probe.offset,
        ..cam_post::ProbeConfig::default()
    };
    post = if machine.atc.operands.s {
        post.with_machine(cam_post::MachineStyle {
            collets: machine.spindle.collets.iter().map(|c| (c.index, c.dia)).collect(),
            collet_change_max: machine.atc.collet_change_max_index,
        })
    } else {
        post
    };
    post
}

/// The lines a program's header carries for the **leftovers this job has accepted**: one sentence
/// naming the verdict and the count, then each finding with the operator's reason under it.
///
/// The reason is the point. A header that said only "three findings accepted" would be the
/// checkbox this mechanism replaces, printed; two lines per place put the decision and its grounds
/// on the card that goes to the machine, where the next person can disagree with it.
pub(crate) fn accepted_lines(gate: &CamPostCheckView) -> Vec<String> {
    if gate.accepted.is_empty() {
        return Vec::new();
    }
    let n = gate.accepted.len();
    let mut lines = vec![format!(
        "ACCEPTED LEFTOVER MATERIAL — `cam.verify` still says {}, and this job has accepted {n} finding{} as deliberate, each with \
         the operator's reason:",
        gate.verdict,
        if n == 1 { "" } else { "s" }
    )];
    for a in &gate.accepted {
        lines.extend(a.header_lines());
    }
    lines
}

/// **Where the part sits in its blank**, as the program's header states it: the footprint, the
/// stock, the margin the part has to each of the four edges, and the corner the file is zeroed on.
///
/// Written only for a job that names an alignment. A job that never named one carries the centred
/// placement it always had, and every program posted before the picker existed stays byte-identical
/// — the fact this line states is a decision, and a decision is worth printing.
pub(crate) fn placement_note(job: &CamJob, setup: u8) -> Option<String> {
    let align = job.setup.stock.align.trim();
    if align.is_empty() {
        return None;
    }
    let [sx, sy, _] = job.stock.size;
    let [px, py, _] = job.part_size;
    let [ox, oy, _] = part_offset_of(job, setup);
    // [-X (left), -Y (front), +X (right), +Y (back)]
    let m = [
        sx / 2.0 + ox - px / 2.0,
        sy / 2.0 + oy - py / 2.0,
        sx / 2.0 - ox - px / 2.0,
        sy / 2.0 - oy - py / 2.0,
    ];
    let zero = job.setup_zero(setup);
    let datum = zero.corner.map_or_else(|| job.setup_zero_sentence(setup), |c| format!("the blank's {} corner", c.words()));
    let placement = job.setup.placement(usize::from(setup));
    let flipped = placement.flip && !job.is_rotary();
    let corner = solidcraft_doc::cam::CamCorner::of_signs(!flipped || placement.mirrors_y(), !flipped || !placement.mirrors_y());
    let align = if flipped { corner.words() } else { align };
    let named = job.setup.stock.margin;
    Some(format!(
        "placement {align}{}: part {px:.3} x {py:.3} mm footprint on a {sx:.3} x {sy:.3} mm blank \
         -- margin to each edge: left(-X) {:.3}, front(-Y) {:.3}, right(+X) {:.3}, back(+Y) {:.3} mm; \
         the part sits at the blank's {} corner and the program is zeroed at {datum}",
        named.map_or_else(String::new, |m| format!(" at {m:.3} mm")),
        m[0],
        m[1],
        m[2],
        m[3],
        corner.words()
    ))
}

/// Physical setup notes are identical in the posted file, motion map and resume table.
pub(crate) fn setup_notes(job: &CamJob, setup: u8) -> Vec<String> {
    let mut notes: Vec<_> = placement_note(job, setup).into_iter().collect();
    if setup == 1 && !job.is_rotary() && job.setup.placement(1).flip {
        notes.push(crate::cmd::cam_access::instructions(job));
    }
    notes
}

/// **Every header line that stands in front of the program**, in the order the post writes them:
/// the accepted-leftover block first, then a forced post's override.
///
/// One function for the post and the setup sheet, because the sheet's resume table counts lines in
/// the file those lines are part of — two builders would eventually count two files.
pub(crate) fn header_notes(gate: &CamPostCheckView) -> Vec<String> {
    let mut lines = accepted_lines(gate);
    if gate.forced {
        lines.extend(override_lines(gate));
    }
    // **The other thing a posted file owes the person reading it at the machine**: what the check
    // credited to the sweep rather than charging. It stands after the acceptances so the lines a
    // reviewer already knew keep their order, and the resume table's count (`shift` above) includes
    // it — one more line in front of the motion blocks.
    if let Some(swept) = &gate.swept {
        lines.push(swept.clone());
    }
    lines
}

/// How many header lines a forced post writes, so the setup sheet can reproduce them: one sentence
/// naming the verdict and the count, then each finding. One function for the two callers, because
/// the sheet's resume table counts lines in a file those lines are part of.
pub(crate) fn override_lines(gate: &CamPostCheckView) -> Vec<String> {
    let mut lines = vec![format!(
        "POSTED OVER A FAILED CHECK — `cam.verify` says {}, {} failure{} the operator posted over (force){}",
        gate.verdict,
        gate.failure_count(),
        if gate.failure_count() == 1 { "" } else { "s" },
        // An air cut was judged at its own heights: the failures below are the ones the lift did
        // not answer, and the file's header has to say which program they are about.
        if gate.lift_mm > 0.0 { format!(", on the air cut (every Z word {} mm higher)", gate.lift_mm) } else { String::new() }
    )];
    lines.extend(gate.failures.iter().cloned());
    lines
}

/// The document the post reads: the job's own toolpath, with the rotary block and the zeroing
/// routine spliced in where the job has them.
///
/// Shared by `cam.post` and by the setup sheet's resume table, so a line number the sheet prints is
/// a line number in the document the file is written from — there is no second assembly of the
/// same program to drift from the first.
pub(crate) fn document_of(job: &CamJob, setup: Option<u8>) -> Result<cam_post::model::Toolpath> {
    let json = match setup {
        Some(s) => job.toolpath_of(s).to_json(),
        None => job.toolpath_program().to_json(),
    }
    .map_err(|e| EngineError::Other(format!("the CAM job is not a valid toolpath: {e}")))?;
    // The rotary block and each operation's index ride into the document the post reads. A job
    // with no rotary adds neither key nor a per-operation `a`, which is what keeps every program
    // posted before a 4th axis existed byte-identical.
    let json = if let Some(r) = &job.setup.rotary {
        let mut doc: Value = serde_json::from_str(&json).map_err(|e| EngineError::Other(format!("the CAM job's toolpath does not parse: {e}")))?;
        doc["rotary"] = serde_json::json!({
            "axis": r.axis,
            "safe_y": r.safe_y,
            "clearance": job.settings.safe_z,
        });
        // The module's two macros, when the machine's profile names them: the program does not run
        // either, so its header says them instead — the file goes to the machine without the sheet.
        if let Some(m) = &job.machine.rotary {
            doc["rotary"]["check"] = serde_json::json!(m.check);
            doc["rotary"]["enable"] = serde_json::json!(m.enable);
            // The park height is the machine's, not the post's: it is the firmware's
            // `coordinate.z_clearance`, so a profile that says a different number moves the park
            // and the file follows. Absent from a profile written before the field existed, in
            // which case the post's own default (the same −3) applies.
            doc["rotary"]["park_z"] = serde_json::json!(m.park_z);
        }
        if let Some(ops) = doc["operations"].as_array_mut() {
            for op in ops {
                let id = op["id"].as_str().unwrap_or_default().to_string();
                op["a"] = serde_json::json!(job.a_of_op(&id));
            }
        }
        doc.to_string()
    } else {
        json
    };
    // Air, vacuum or the external port, operation by operation: the choice lives in the setup, so
    // it rides into the document here rather than in the plan, which carries only motion. An
    // operation that asked for nothing adds no key at all, and every program posted before this
    // field existed is byte-identical — including a job whose operations are all `off`.
    let coolant: BTreeMap<&str, &str> =
        job.setup.operations.iter().filter(|s| !s.coolant.is_empty()).map(|s| (s.id.as_str(), s.coolant.as_str())).collect();
    let json = if coolant.is_empty() {
        json
    } else {
        let mut doc: Value = serde_json::from_str(&json).map_err(|e| EngineError::Other(format!("the CAM job's toolpath does not parse: {e}")))?;
        if let Some(ops) = doc["operations"].as_array_mut() {
            for op in ops {
                let id = op["id"].as_str().unwrap_or_default();
                if let Some(word) = coolant.get(id) {
                    op["coolant"] = serde_json::json!(word);
                }
            }
        }
        doc.to_string()
    };
    // **The operator's manual blocks**, operation by operation, for the same reason: the block is
    // the setup's, the motion is the plan's. A job with no block adds no key at all, which is what
    // keeps every program posted before this field existed byte-identical.
    let blocks: BTreeMap<&str, (Vec<String>, Vec<String>)> = job
        .setup
        .operations
        .iter()
        .filter(|s| !s.blocks.is_empty())
        .map(|s| {
            let start = s.blocks.iter().filter(|b| b.when != "end").flat_map(|b| b.lines.clone()).collect();
            let end = s.blocks.iter().filter(|b| b.when == "end").flat_map(|b| b.lines.clone()).collect();
            (s.id.as_str(), (start, end))
        })
        .collect();
    let json = if blocks.is_empty() {
        json
    } else {
        let mut doc: Value = serde_json::from_str(&json).map_err(|e| EngineError::Other(format!("the CAM job's toolpath does not parse: {e}")))?;
        if let Some(ops) = doc["operations"].as_array_mut() {
            for op in ops {
                let id = op["id"].as_str().unwrap_or_default();
                if let Some((before, after)) = blocks.get(id) {
                    op["before"] = serde_json::json!(before);
                    op["after"] = serde_json::json!(after);
                }
            }
        }
        doc.to_string()
    };
    // **Which program this is**, when the job is two of them. A two-sided job posts two files, and
    // a file on the bench says which side it cuts — including the one thing the software cannot do
    // for the operator, the re-zero after the flip — before its first move. A one-setup job and a
    // rotary job (one file with `A` words) add no key at all, and every program posted before a
    // job could hold two is byte-identical.
    let json = if !job.is_rotary() && job.setup.setup_count() > 1 {
        let mut doc: Value = serde_json::from_str(&json).map_err(|e| EngineError::Other(format!("the CAM job's toolpath does not parse: {e}")))?;
        doc["setup"] = serde_json::json!(crate::cmd::cam::setup_note(job, setup.unwrap_or(0)));
        doc.to_string()
    } else {
        json
    };
    // The zeroing routine rides into the document the post reads, so the post renders it in the one
    // place a program is written. A job with no routine adds no key at all, which is what keeps
    // every program posted before this existed byte-identical.
    let json = match crate::cmd::cam_probe::checked_block(job).map_err(EngineError::Other)? {
        None => json,
        Some(block) => {
            let mut doc: Value =
                serde_json::from_str(&json).map_err(|e| EngineError::Other(format!("the CAM job's toolpath does not parse: {e}")))?;
            let zeroing = serde_json::to_value(&block).map_err(|e| EngineError::Other(format!("the probing routine does not describe: {e}")))?;
            doc["zeroing"] = zeroing;
            doc.to_string()
        }
    };
    let mut doc: cam_post::model::Toolpath =
        serde_json::from_str(&json).map_err(|e| EngineError::Other(format!("the CAM job could not be read back for posting: {e}")))?;
    // **The rack's own words, tool by tool.** The contract's `tools[]` carries what the planner
    // cuts with; the name a person reads off the rack and the reach the *setup* states are the
    // job's, not the planner's. The program's banner is what an operator loads a cutter by, so it
    // is quoted from the rack: a name an entry does not carry stays absent (nothing is invented
    // from the slot number), and a flute length nobody stated stays absent rather than being the
    // planner's own 12 mm default wearing a cutter's clothes.
    for t in &mut doc.tools {
        if let Some(jt) = job.tools.iter().find(|j| j.tool.id == t.id) {
            t.name.clone_from(&jt.rack_name);
            t.flute_length = jt.flute_length;
            // **The shape word is the setup's, never the planner's.** `cam-core` plans a V-bit as
            // a cone and a thread mill as a flat cutter, and an entry that says nothing is planned
            // as flat because that is what the plan cuts — none of which is a description of the
            // cutter in the spindle. The banner quotes what the rack wrote (`engraving`, `ball`,
            // …), and a rack that wrote nothing gets no shape word rather than a `flat` it never
            // claimed.
            t.kind = jt.stated_shape.clone().unwrap_or_default();
            // **The cutter the program must not fetch.** A hand-loaded row is in the operator's
            // hand, not in a pocket, and the post writes its change block with the `M6` removed.
            t.hand_loaded = jt.hand_loaded;
            // **The cutter outside the rack.** Its number is one the firmware takes as a manual
            // change, so the program keeps its `M6` (that is what stops the machine) and the post
            // says beside it that the operator fits this cutter by hand. Asked of the job's own
            // machine — the one the job was verified against — rather than assumed from the number.
            t.manual_change = matches!(job.machine.slot_of(jt.number), Ok(machine::ToolSlot::Manual(_))) && !jt.hand_loaded;
        }
    }
    Ok(doc)
}

/// The identity block a program carries: who wrote it, which job, when, and what it is for.
///
/// This is assembled from what the session already holds — the version it was compiled from, the
/// build identity `crates/io/build.rs` baked in, the open document's id and revision, the design
/// file's saved modification time — and the clock, once, at the moment the caller renders. Nothing
/// here is invented: a design that was never saved says `never saved`, and a binary built without
/// a commit says `unrecorded` rather than leaving the field out.
///
/// The same function feeds the preview, the verification's line-numbering render and the setup
/// sheet's resume table, so every render of one job has the same header *shape*: a finding's line
/// number and a resume point's are numbers in the file, not in a shorter document.
pub(crate) fn provenance_of(s: &Session, job: &CamJob, role: cam_post::Role) -> cam_post::Provenance {
    let build = match solidcraft_io::build_id() {
        "unrecorded" => "unrecorded — this binary embeds no commit".to_string(),
        id => id.to_string(),
    };
    // The job's id is the design's own name; a CAM job that was given a name says both, so a
    // folder of programs from one design can still tell its jobs apart.
    let job_name = job.name.trim();
    let job = if job_name.is_empty() || job_name == s.doc.name { s.doc.name.clone() } else { format!("{} / {job_name}", s.doc.name) };
    // When the design file was last written, from the stamp the session already keeps — never the
    // export time dressed as a save: a file posted from unsaved changes must not claim the design
    // on disk is newer than it is.
    let updated = match s.disk.and_then(|d| d.modified_ns) {
        Some(ns) => cam_core::util::iso8601_from_unix(u64::try_from(ns / 1_000_000_000).unwrap_or(0)),
        None if s.path.is_none() => "never saved".to_string(),
        None => "unknown".to_string(),
    };
    let now = web_time::SystemTime::now().duration_since(web_time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    cam_post::Provenance {
        version: env!("CARGO_PKG_VERSION").to_string(),
        build,
        job,
        document: s.document_id.clone(),
        revision: s.revision,
        updated,
        exported: cam_core::util::iso8601_from_unix(now),
        role,
    }
}

/// Render a document with the job's post (or the one named), at the job's clearance.
pub(crate) fn render_document(
    job: &CamJob,
    document: &cam_post::model::Toolpath,
    post: &str,
    air: Option<f64>,
    notes: &[String],
    provenance: Option<&cam_post::Provenance>,
) -> Result<String> {
    // The clearance height is the job's: a program that has to clear a clamp cannot park at the
    // post's own 25 mm, and a job that asks for less than that keeps it.
    let text = match post {
        "carvera" => {
            let mut post = post_for(&job.machine).with_clearance_z(job.settings.safe_z);
            if let Some(lift) = air {
                post = post.with_air_cut(lift);
            }
            if !notes.is_empty() {
                post = post.with_notes(notes);
            }
            if let Some(provenance) = provenance {
                post = post.with_provenance(provenance.clone());
            }
            post.render(document)
        }
        "grbl" => {
            let mut post = cam_post::GrblPost::default().with_clearance_z(job.settings.safe_z);
            if let Some(lift) = air {
                post = post.with_air_cut(lift);
            }
            if !notes.is_empty() {
                post = post.with_notes(notes);
            }
            if let Some(provenance) = provenance {
                post = post.with_provenance(provenance.clone());
            }
            post.render(document)
        }
        other => return Err(bad("cam.gcode.export", format!("`{other}` is not a dialect this build posts: carvera or grbl"))),
    };
    text.map_err(|e| EngineError::Other(format!("the {post} post refused the job: {e}")))
}

/// The line of the file each planned segment lands on, when the job is posted as it stands.
///
/// The post writes one block per segment (a chain of chords for an arc), and the readback already
/// works out which block carries which planned segment ([`crate::cmd::cam_readback::Trip::carried`]).
/// This walks that map into the keys the check's own programs are built with — operation id and
/// the segment's index within it — so a finding can name the line instead of the move.
///
/// It renders the document to find out. That is the honest way: a line number computed from the
/// plan would be a line number of a file nobody has. `None` when the job cannot be rendered at all
/// (a document the post refuses outright), and then a finding names its move and no line.
pub(crate) fn move_lines(job: &CamJob, setup: Option<u8>, air: Option<f64>, provenance: Option<&cam_post::Provenance>) -> Option<cam_verify::Lines> {
    let document = document_of(job, setup).ok()?;
    let post = job.machine.post.trim().to_ascii_lowercase();
    let notes = setup_notes(job, setup.unwrap_or(0));
    let text = render_document(job, &document, &post, air, &notes, provenance).ok()?;
    let readback = crate::cmd::cam_readback::read_for_post(&text, &post);
    let frame = cam_post::emit::Frame::for_stock(&document.stock).ok()?;
    let arcs = if post == "grbl" || job.machine.dialect.arc_mode.eq_ignore_ascii_case("ij_arcs") {
        cam_post::ArcMode::G2G3
    } else {
        cam_post::ArcMode::Chord
    };
    let posted = crate::cmd::cam_readback::Posted {
        doc: &document,
        frame,
        arcs,
        z_change: job.settings.safe_z.max(cam_post::carvera::Z_CHANGE),
        lift: air.unwrap_or(0.0),
    };
    let trip = crate::cmd::cam_readback::round_trip(&posted, &readback);
    let mut out = cam_verify::Lines::new();
    let mut segment = 0usize;
    for op in &document.operations {
        for (k, _) in op.segments.iter().enumerate() {
            if let Some(Some(block)) = trip.carried.get(segment)
                && let Some(line) = readback.moves.get(*block).map(|m| m.line)
            {
                out.insert((op.id.clone(), u32::try_from(k).unwrap_or(u32::MAX)), u32::try_from(line).unwrap_or(0));
            }
            segment += 1;
        }
    }
    Some(out)
}
