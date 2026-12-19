//! **Leftover material an operator has accepted, per place, with the reason.**
//!
//! Splitting the CAM check into kinds matters here. A gouge, a collision, a cut through the part,
//! a machine limit — those are faults, and nothing in this module may excuse one. `missed_material`
//! and `unfinished_allowance` are the two that describe **unfinished work**: a passage too narrow
//! for the rack, a depth handed to a second setup, a level deliberately left as a shoulder. A
//! shop that has made one of those decisions should post the program, and its record should say
//! which place it is about and why.
//!
//! The card's own complaint is the reason the distinction is per place rather than per category: a
//! check that has to be forced on every post teaches operators to press the button without
//! reading, and that is how the refusal that mattered gets clicked through. So the gate refuses on
//! findings **nobody has accepted**, and the acceptance travels in the job (a
//! [`solidcraft_doc::cam::CamAccepted`] on the setup), in the posted file's header and on the setup
//! sheet.

use super::*;
use solidcraft_doc::cam::{CamAccepted, is_leftover_kind};

/// How far from the place the operator names a finding may be, mm: the sheet prints two decimals,
/// so a tenth would be pedantry and a whole millimetre would reach a neighbour. Half a millimetre
/// is what a typed-from-the-page request needs.
const NAMED_TOL_MM: f64 = 0.50;

/// How far from the place a request may land **when it narrows the box**, mm — the floor of
/// `atTolMm`: with the pass named and the page's numbers kept, the radius a record is matched back
/// at is the narrowest that can still separate two cells while staying inside what a two-decimal
/// page can mean. The cover lid's side B writes two cells of one channel less than half a
/// millimetre apart (`t_5c6b1ea7`), and a request that
/// kept the half-millimetre box would name both whichever one it typed.
const NARROW_TOL_MM: f64 = crate::schema::cam::ACCEPT_AT_MIN_MM;

/// The shortest reason an acceptance may carry. A bare `ok`, `yes` or `accept` is exactly the
/// checkbox this mechanism replaces, so the reason has to be a sentence someone can weigh: twelve
/// characters and two words.
const REASON_MIN_CHARS: usize = 12;
const REASON_MIN_WORDS: usize = 2;

/// The acceptance of one setup's program, if the job records one for that finding.
///
/// One function for the post's gate, the accept command and the tests, so "accepted" is one rule.
pub(crate) fn acceptance<'a>(accepted: &'a [CamAccepted], setup: u8, f: &CamFinding) -> Option<&'a CamAccepted> {
    // A saved record may have bypassed the command that validates new acceptances.
    if !is_leftover_kind(&f.kind) {
        return None;
    }
    accepted.iter().find(|a| a.setup == setup && a.accepts(f.kind.as_str(), f.op.as_str(), f.at, f.into_mm))
}

/// Split the check's failures into **the ones nothing has accepted** and the ones a record names.
///
/// Only failures are partitioned; warnings never stop a post and are not the subject of an
/// acceptance. The order of both lists is the check's own (worst first), so a refusal that lists
/// the first few lists the worst, exactly as it did before.
pub(crate) fn split_failures(findings: &[CamFinding], accepted: &[CamAccepted], setup: u8) -> (Vec<CamFinding>, Vec<(CamFinding, String)>) {
    let mut blocking: Vec<CamFinding> = Vec::new();
    let mut accepted_here: Vec<(CamFinding, String)> = Vec::new();
    for f in findings.iter().filter(|f| f.severity == "failure") {
        match acceptance(accepted, setup, f) {
            Some(record) => accepted_here.push((f.clone(), record.reason.clone())),
            None => blocking.push(f.clone()),
        }
    }
    (blocking, accepted_here)
}

/// A finding and the reason it is accepted, as the reply, the file header and the page print it.
pub(crate) fn view(f: &CamFinding, reason: &str) -> CamAcceptedView {
    CamAcceptedView { kind: f.kind.clone(), op: f.op.clone(), at: f.at, into_mm: f.into_mm, reason: reason.to_string(), line: f.line() }
}

/// **One function for the two numbers a check's failures are ever counted to: the reply's own, and
/// the gate's refusal.**
///
/// A check reports `findings` (the sorted list, at most its own `limit`), `more` (every finding past
/// that limit — failures *and* warnings) and now `failures` (every failure found, listed or not).
/// The old count subtracted `warnings` from the list-plus-overflow to guess how many failures the
/// list could not carry; that inference was only ever right when three tallies described one
/// population, and every check that spliced a finding in after the sort broke it. On the cover lid's
/// side B it turned 4 failures into 10 and the refusal told the operator about 8 unaccepted findings
/// where the report listed 4 (`t_eab3fe5a`).
///
/// So the count is read off the report's own failure total, and both callers take it from this one
/// function: `cam.verify`'s reply, `cam.verify.accept`'s reply and `cam.gcode.export`'s refusal can
/// no longer disagree about how many failures there are, because there is only one place the number
/// comes from.
pub(crate) struct FailureAccount {
    /// Every failure the check found, listed or not.
    pub found: u64,
    /// Of those, the ones the reply lists.
    pub listed: u64,
    /// Failures the reply could not carry: **nobody could have accepted what nobody has read.**
    pub unlisted: u64,
}

impl FailureAccount {
    /// Failures the job has not accepted: every failure the check found, less the records naming
    /// one. Derived from the report's own total rather than re-added up from two lists, so it cannot
    /// drift from what the report says.
    #[must_use]
    pub fn unaccepted(&self, accepted: usize) -> u64 {
        self.found.saturating_sub(u64::try_from(accepted).unwrap_or(u64::MAX))
    }
}

/// The account of a check's failures, from the report's own failure total and the list it printed.
pub(crate) fn failure_account(findings: &[CamFinding], found_failures: u64) -> FailureAccount {
    let listed = u64::try_from(findings.iter().filter(|f| f.severity == "failure").count()).unwrap_or(u64::MAX);
    // A reply that lists more failures than it counted is inconsistent bookkeeping. Take the larger
    // of the two, so a slip can only make the gate stricter — never quieter than the list it printed.
    let found = found_failures.max(listed);
    FailureAccount { found, listed, unlisted: found.saturating_sub(listed) }
}


/// Resolve the `setup` parameter of `cam.verify.accept`.
///
/// Two programs on one job are two blocks and two decisions, so a two-sided job has to name the
/// side — the same rule `cam.gcode.export` follows, for the same reason: a record that named
/// neither would look like a decision about the whole job. A rotary job is refused: its indices are
/// one file cut in one frame, and an acceptance of a place there is not a statement this build can
/// keep.
fn named_setup(job: &CamJob, q: &CamAcceptParams, cmd: &'static str) -> Result<u8> {
    if job.is_rotary() {
        return Err(bad(
            cmd,
            "this is a 4th-axis job: its indices are one program cut in one frame, and this build records \
             acceptances per setup. A leftover on a rotary job is fixed or forced, not accepted",
        ));
    }
    let count = job.setup.setup_count();
    if q.setup.as_deref().is_some_and(|s| s.trim().eq_ignore_ascii_case("all")) {
        return Err(bad(
            cmd,
            "`all` is not a setup: an acceptance is about one place in one setup's program and one block. Name `a` or `b`",
        ));
    }
    if let Some(setup) = setup_choice(q.setup.as_deref(), count, cmd)? {
        return Ok(setup);
    }
    if count > 1 {
        Err(bad(
            cmd,
            format!(
                "this job is two programs ({}): name the side whose leftover you are accepting — `cam.verify.accept {{setup: \"a\", …}}` \
                 or `setup: \"b\"`. A record that named neither would read as a decision about the whole job",
                setup_choices(count)
            ),
        ))
    } else {
        Ok(0)
    }
}

/// The reason has to say something. The refusal is deliberately blunt: this mechanism replaces a
/// checkbox, and a one-word reason is how a checkbox would be reintroduced.
fn checked_reason(raw: &str, cmd: &'static str) -> Result<String> {
    let reason = raw.split_whitespace().collect::<Vec<_>>().join(" ");
    if reason.chars().count() < REASON_MIN_CHARS || reason.split(' ').count() < REASON_MIN_WORDS {
        return Err(bad(
            cmd,
            "an acceptance needs the reason it is accepted, in your own words — `3.00 mm of flute is the rack's longest that \
             fits; take the rest from the second setup`, `this level is a shoulder by design`. A bare `ok` is the checkbox \
             this command exists to replace",
        ));
    }
    Ok(reason)
}

/// One place named in the request, before it is matched to a finding.
struct Asked {
    at: [f64; 2],
    kind: Option<String>,
    op: Option<String>,
    /// How far from `at` a finding may sit, mm ([`NARROW_TOL_MM`]..[`NAMED_TOL_MM`]); the default is
    /// the page's half millimetre, and a closer pair asks for a finer box.
    at_tol: f64,
    reason: String,
}

/// The places the caller named: the single `at`/`reason` pair, or the `accept` list.
///
/// One call carries one check, so a panel that lists eight leftovers to accept makes one request
/// rather than eight: the check is the expensive half of this command, and the decision is the
/// operator's, not the checker's.
fn asked(q: &CamAcceptParams, cmd: &'static str) -> Result<Vec<Asked>> {
    let mut out: Vec<Asked> = Vec::new();
    if let Some(at) = q.at {
        out.push(Asked {
            at,
            kind: q.kind.clone(),
            op: q.op.clone(),
            at_tol: checked_tol(q.at_tol_mm, cmd)?,
            reason: q.reason.clone().unwrap_or_default(),
        });
    }
    for entry in &q.accept {
        out.push(Asked {
            at: entry.at,
            kind: entry.kind.clone(),
            op: entry.op.clone(),
            at_tol: checked_tol(entry.at_tol_mm, cmd)?,
            reason: entry.reason.clone(),
        });
    }
    if out.is_empty() {
        return Err(bad(
            cmd,
            "nothing to accept: name the place with `at: [x, y]` and `reason`, or a list of places under `accept: [{at: [x, y], \
             reason: \"…\"}, …]`",
        ));
    }
    for (i, a) in out.iter().enumerate() {
        if !a.at[0].is_finite() || !a.at[1].is_finite() {
            return Err(bad(
                cmd,
                format!("place {}: `at` is the place the finding named, `[x, y]` mm in the stock frame — two finite numbers", i + 1),
            ));
        }
    }
    Ok(out)
}

/// The position box a request asks for, mm: the page's half millimetre unless the caller says
/// otherwise, and never wider than the page's own nor finer than a tenth of a cell.
fn checked_tol(raw: Option<f64>, cmd: &'static str) -> Result<f64> {
    let Some(tol) = raw else { return Ok(NAMED_TOL_MM) };
    if !tol.is_finite() || !(NARROW_TOL_MM..=NAMED_TOL_MM).contains(&tol) {
        return Err(bad(
            cmd,
            format!(
                "`atTolMm` is the box around `at`, {NARROW_TOL_MM} to {NAMED_TOL_MM} mm: a wider box reaches the neighbour \
                 it exists to keep out, and a finer one is below what a two-decimal page can mean"
            ),
        ));
    }
    Ok(tol)
}

/// Does this request name this finding? `tol` is the position box: half a millimetre for the two
/// decimals typed off the sheet, less when the caller narrows it for a close pair.
fn names_finding(asked: &Asked, f: &CamFinding, tol: f64) -> bool {
    (f.at[0] - asked.at[0]).abs() <= tol
        && (f.at[1] - asked.at[1]).abs() <= tol
        && asked.kind.as_ref().is_none_or(|k| k.eq_ignore_ascii_case(&f.kind))
        && asked.op.as_ref().is_none_or(|o| o.eq_ignore_ascii_case(&f.op))
}

/// **Which finding a request names**, in the check's own words — or the refusal that says why it
/// cannot name one: nothing is there, several places are, or the place is a fault no acceptance
/// carries.
///
/// Pure over the check's list, so a decision can be tried without walking a program: whether two
/// cells of one narrow channel are separable is a fact about the findings, not about a session.
fn named_finding<'a>(asked: &Asked, findings: &'a [CamFinding], setup: u8, cmd: &'static str) -> Result<&'a CamFinding> {
    let tol = asked.at_tol;
    let near: Vec<&CamFinding> =
        findings.iter().filter(|f| f.severity == "failure").filter(|f| names_finding(asked, f, tol)).collect();
    let finding = match near.as_slice() {
        [] => {
            // What is nearby, in the check's own words, so a mistyped coordinate is answered with
            // what the program actually does — not with silence.
            let mut closest: Vec<&CamFinding> =
                findings.iter().filter(|f| f.severity == "failure" && is_leftover_kind(&f.kind)).collect();
            closest.sort_by(|a, b| {
                let da = (a.at[0] - asked.at[0]).hypot(a.at[1] - asked.at[1]);
                let db = (b.at[0] - asked.at[0]).hypot(b.at[1] - asked.at[1]);
                da.total_cmp(&db)
            });
            let shown: Vec<String> = closest.iter().take(3).map(|f| format!("  {}", f.line())).collect();
            let message = if shown.is_empty() {
                format!(
                    "`cam.verify` reports no leftover material on setup {}, so there is nothing at ({:.2}, {:.2}) mm to \
                     accept — the program either clears what it is given or fails for a fault, which no acceptance carries",
                    setup_label_for(setup),
                    asked.at[0],
                    asked.at[1]
                )
            } else {
                format!(
                    "`cam.verify` reports nothing at ({:.2}, {:.2}) mm on setup {} — the nearest leftover places are:\n{}",
                    asked.at[0],
                    asked.at[1],
                    setup_label_for(setup),
                    shown.join("\n")
                )
            };
            return Err(bad(cmd, message));
        }
        [one] => *one,
        several => {
            let listed: Vec<String> = several.iter().map(|f| format!("  {}", f.line())).collect();
            return Err(bad(
                cmd,
                format!(
                    "({:.2}, {:.2}) mm names {} findings, and an acceptance is about one place. Narrow it with `kind`, \
                     `op` and `atTolMm` (the box around `at`, which goes down to the radius a record is matched back at), \
                     or give the exact coordinates `cam.verify` printed together with that box:\n{}",
                    asked.at[0],
                    asked.at[1],
                    several.len(),
                    listed.join("\n")
                ),
            ));
        }
    };
    if !is_leftover_kind(&finding.kind) {
        return Err(bad(
            cmd,
            format!(
                "`{}` is not leftover material: it is a fault, and no acceptance can carry it — `cam.verify` names it, the \
                 post refuses it, and the fix is what the finding's own sentence says: {}. Only `missed_material` and \
                 `unfinished_allowance` are unfinished work rather than damage",
                finding.kind, finding.fix
            ),
        ));
    }
    Ok(finding)
}

/// **The record for one place** — refused when that record would carry more than one finding.
///
/// A record matches a finding back at [`crate::schema::cam::ACCEPT_AT_MIN_MM`], the same radius the
/// narrowest naming box uses, so a pair a narrower box can name is also a pair a record keeps
/// apart. What remains is a pair standing *inside* that radius: no box can separate it, and
/// recording either cell would quietly accept both with one sentence — the accidental widening the
/// whole mechanism exists to prevent. So it is refused here, in words that name the cure (the plan),
/// not offered a wider acceptance that would stop a post over material nobody looked at.
fn record_for(
    asked: &Asked,
    finding: &CamFinding,
    findings: &[CamFinding],
    setup: u8,
    cmd: &'static str,
) -> Result<CamAccepted> {
    let record = CamAccepted {
        setup,
        kind: finding.kind.clone(),
        op: finding.op.clone(),
        at: finding.at,
        into_mm: finding.into_mm,
        reason: checked_reason(&asked.reason, cmd)?,
    };
    let covered: Vec<&CamFinding> =
        findings.iter().filter(|f| f.severity == "failure" && record.accepts(f.kind.as_str(), f.op.as_str(), f.at, f.into_mm)).collect();
    if covered.len() > 1 {
        let listed: Vec<String> = covered.iter().map(|f| format!("  {}", f.line())).collect();
        return Err(bad(
            cmd,
            format!(
                "({:.2}, {:.2}) mm names a place whose acceptance would record {} findings at once: a record is matched \
                 back to its finding within {:.2} mm, and these places stand closer together than that, so no coordinate \
                 and no `atTolMm` box can separate them. Two places must never go in on one reason — the cure is the \
                 plan (a mill that fits the channel, or a pass that clears it), not a wider acceptance:\n{}",
                finding.at[0],
                finding.at[1],
                covered.len(),
                crate::schema::cam::ACCEPT_AT_MIN_MM,
                listed.join("\n")
            ),
        ));
    }
    Ok(record)
}

/// `cam.verify.accept`: record — or withdraw — the acceptance of leftover places, then answer with
/// what still stops a post.
///
/// The check is run here, in the same words and at the same cell a post runs it, because an
/// acceptance has to be about a finding that really exists: naming a place the check does not
/// report is refused with where the nearest failures are, so a stale sheet cannot manufacture a
/// decision about nothing.
pub(super) fn accept(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.verify.accept";
    let q: CamAcceptParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(CMD, "there is no CAM job: create one with `cam.job.create` first"));
    };
    if job.operations.is_empty() {
        return Err(bad(CMD, "the CAM job has no toolpath yet: add an operation with `cam.toolpath.add` first"));
    }
    let setup = named_setup(job, &q, CMD)?;
    let withdraw = q.withdraw.unwrap_or(false);
    let wanted_cell = job.finest_surface_cell().map_or(DEFAULT_CELL_MM, |finest| finest.min(DEFAULT_CELL_MM));
    let (check_cell, _) = fit_field_cell(wanted_cell, job.stock_envelope());
    // The acceptance is judged against the program that will be posted, so the check is narrowed to
    // this setup exactly as `cam.gcode.export` narrows it — and at **no cap at all**: an acceptance
    // is a decision about one place, so the place has to be nameable however many other places the
    // program leaves. Judging the reply's first two hundred would refuse the very place the
    // operator is pointing at, which is how a real leftover went unnamed on a posted file.
    let check = run_verify(s, check_cell, None, cam_verify::NO_LIMIT, Some(setup), 0.0)?;
    let places = asked(&q, CMD)?;
    let Some(job) = s.cam.as_ref() else { unreachable!("the job was read above and the check does not drop it") };
    let mut setup_doc = job.setup.clone();
    let mut fresh: Vec<CamAccepted> = Vec::new();

    if withdraw {
        for asked in &places {
            // **Which records the withdrawal names.** The same box that named a finding decides
            // which record is taken back, so withdrawing one cell of a close pair leaves the other
            // standing: a withdrawal that quietly took both would be the widening `atTolMm` exists
            // to forbid, done backwards.
            let doomed: Vec<usize> = setup_doc
                .accepted
                .iter()
                .enumerate()
                .filter(|(_, a)| {
                    a.setup == setup
                        && (a.at[0] - asked.at[0]).abs() <= asked.at_tol
                        && (a.at[1] - asked.at[1]).abs() <= asked.at_tol
                        && asked.kind.as_ref().is_none_or(|k| k.eq_ignore_ascii_case(&a.kind))
                        && asked.op.as_ref().is_none_or(|o| o.eq_ignore_ascii_case(&a.op))
                })
                .map(|(i, _)| i)
                .collect();
            match doomed.as_slice() {
                [] => {
                    return Err(bad(
                        CMD,
                        format!(
                            "nothing at ({:.2}, {:.2}) mm is accepted on setup {}: there is no record to withdraw — this job's \
                             accepted places are the ones `cam.setup.sheet` prints",
                            asked.at[0],
                            asked.at[1],
                            setup_label_for(setup)
                        ),
                    ));
                }
                [one] => {
                    setup_doc.accepted.remove(*one);
                }
                several => {
                    let listed: Vec<String> = several.iter().map(|i| format!("  {}", setup_doc.accepted[*i].words())).collect();
                    return Err(bad(
                        CMD,
                        format!(
                            "({:.2}, {:.2}) mm is within the box of {} accepted places on setup {}, and a withdrawal is one \
                             place. Narrow the box with `atTolMm`:\n{}",
                            asked.at[0],
                            asked.at[1],
                            several.len(),
                            setup_label_for(setup),
                            listed.join("\n")
                        ),
                    ));
                }
            }
        }
    } else {
        for asked in &places {
            // **Which finding the place names, and whether accepting it can mean one place.** Both
            // questions are answered over the check's own list, so a refusal here is the same
            // reading a post makes (`CamAccepted::accepts`) rather than a second opinion.
            let finding = named_finding(asked, &check.findings, setup, CMD)?;
            let record = record_for(asked, finding, &check.findings, setup, CMD)?;
            // **One decision, one record.** Accepting the same place twice would leave two sentences
            // on the page for one place; the later sentence wins, which is what a corrected reason
            // means.
            setup_doc.accepted.retain(|a| !(a.setup == setup && record.accepts(a.kind.as_str(), a.op.as_str(), a.at, a.into_mm)));
            fresh.push(record.clone());
            setup_doc.accepted.push(record);
        }
    }
    if let Some(job) = s.cam.as_mut() {
        job.setup = setup_doc;
    }
    job_changed(s);
    write_setup(s);
    // **What is left is measured, not guessed.** The reply runs the same split the post's gate
    // runs, against the record as it now stands, so `blocking` is exactly the list a post would
    // refuse with right now. The check that produced it is uncapped, so the count is the whole
    // truth; the reply prints the worst [`MAX_LIMIT`] of them and says how many it did not print,
    // which is the same bargain the post's own refusal makes.
    let Some(job) = s.cam.as_ref() else { unreachable!("the job was set above") };
    let (blocking, accepted_now) = split_failures(&check.findings, &job.setup.accepted, setup);
    // The same account the post's refusal quotes, so "what is left" and "what stops the export" are
    // one number: failures the check found, less the records that name one.
    let account = failure_account(&check.findings, check.failures).unaccepted(accepted_now.len());
    let acceptances: Vec<CamAcceptedView> = accepted_now.iter().map(|(f, reason)| view(f, reason)).collect();
    let fresh_views: Vec<CamAcceptedView> = fresh
        .iter()
        .filter_map(|record| {
            accepted_now.iter().find(|(f, _)| record.accepts(f.kind.as_str(), f.op.as_str(), f.at, f.into_mm)).map(|(f, reason)| view(f, reason))
        })
        .collect();
    let mut blocking_lines: Vec<String> = blocking.iter().take(MAX_LIMIT).map(CamFinding::line).collect();
    if blocking.len() > MAX_LIMIT {
        blocking_lines.push(format!(
            "… and {} more failing finding(s); the count above is the whole number",
            blocking.len() - MAX_LIMIT
        ));
    }
    to_value(CamAcceptResult {
        accepted: fresh_views,
        withdrawn: withdraw,
        acceptances,
        blocking_count: account,
        blocking: blocking_lines,
        verdict: check.verdict.clone(),
    })
}

/// The setup's label in words, for a refusal: `A`, `B`, or the number on a job with more than two
/// (a rotary's indices never reach here).
fn setup_label_for(setup: u8) -> String {
    match setup {
        0 => "A".to_string(),
        1 => "B".to_string(),
        n => n.to_string(),
    }
}

#[cfg(test)]
#[path = "accept_gate_tests.rs"]
mod accept_gate_tests;
