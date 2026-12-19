//! **What a post's refusal may say about a truncated check list.** `cam.verify` lists at most its
//! own `limit` findings, says how many it did not list in `more` — which counts *warnings* too, and
//! a warning never stops a post — and reports how many of the findings it found are failures. The
//! count a refusal quotes is read off that failure total, never guessed from the list's size.
//!
//! It used to be guessed: `findings.len() + more − warnings − listed_failures`. That is right only
//! when all three tallies describe one population, and every check that splices a finding in after
//! the sort broke it. Measured on the cover-lid job's side B, `cam.gcode.export` refused with "8
//! failing findings nobody has accepted" while `cam.verify` listed 4 (`t_eab3fe5a`).

use super::{failure_account, CamFinding};

fn finding(kind: &str, severity: &str, n: usize) -> CamFinding {
    let at = [n as f64, 0.0, 1.0];
    CamFinding {
        kind: kind.to_string(),
        severity: severity.to_string(),
        op: "plan-1-face".to_string(),
        r#move: 0,
        at,
        into_mm: 1.0,
        obstacle: None,
        fixture: None,
        part: None,
        line: None,
        why: String::new(),
        fix: String::new(),
    }
}

/// A reply's list, with `listed_failures` failures then `listed_warnings` warnings.
fn listed(listed_failures: usize, listed_warnings: usize) -> Vec<CamFinding> {
    let mut findings: Vec<CamFinding> = (0..listed_failures).map(|n| finding("missed_material", "failure", n)).collect();
    findings.extend((0..listed_warnings).map(|n| finding("clamp", "warning", n)));
    findings
}

/// **The fault, as arithmetic.** The count a refusal quotes is the reply's own failure total, not a
/// guess made from how long its list is. Every figure below is symbolic on purpose: the relation is
/// what this pins, and the measured run's own numbers are printed against the job by
/// `repro_count.py` rather than frozen here.
#[test]
fn the_count_is_the_replys_own_failure_total_not_an_inference_from_the_list() {
    const LISTED_FAILURES: usize = 4;
    const LISTED_WARNINGS: usize = 967;
    const UNLISTED_FAILURES: u64 = 638;
    const FAILURES_FOUND: u64 = LISTED_FAILURES as u64 + UNLISTED_FAILURES;

    // The list carries four failures behind hundreds of warnings, and the check says it found more
    // failures than it could print. Both numbers come from the reply: nothing is inferred.
    let findings = listed(LISTED_FAILURES, LISTED_WARNINGS);
    let account = failure_account(&findings, FAILURES_FOUND);
    assert_eq!(account.found, FAILURES_FOUND, "the reply's own failure total is the count");
    assert_eq!(account.listed, LISTED_FAILURES as u64, "four of them are on the list");
    assert_eq!(
        account.listed.saturating_add(account.unlisted),
        account.found,
        "and what is listed plus what is past the list is the whole number"
    );

    // **A reply whose list holds only warnings can still have found failures.** The old inference
    // returned nothing at all for this shape, which would have posted over a failure past the list.
    let warnings_only = listed(usize::MIN, LISTED_WARNINGS);
    let account = failure_account(&warnings_only, UNLISTED_FAILURES);
    assert_eq!(account.found, UNLISTED_FAILURES);
    assert_eq!(account.unlisted, UNLISTED_FAILURES, "every one of them is past the list");
}

/// Every failure the check found is on the list and the overflow is all warnings: nothing is
/// unread, so nothing stops the post. This is the cover lid's own shape — the case that used to
/// refuse the post.
#[test]
fn warnings_past_the_limit_are_not_unheard_failures() {
    const LISTED_WARNINGS: usize = 863;
    let findings = listed(usize::MIN, LISTED_WARNINGS);
    // The reply says it found exactly the warnings it listed: no failure exists anywhere.
    let account = failure_account(&findings, u64::MIN);
    assert_eq!(account.found, u64::MIN, "the check found no failure at all");
    assert_eq!(account.unlisted, u64::MIN);
}

/// **Failures the list could not carry are heard about** — they are the ones nobody could accept.
#[test]
fn only_failures_past_the_limit_are_unheard() {
    const LISTED_FAILURES: usize = 592;
    const UNLISTED_FAILURES: u64 = 739;
    let findings = listed(LISTED_FAILURES, 419);
    let account = failure_account(&findings, LISTED_FAILURES as u64 + UNLISTED_FAILURES);
    assert_eq!(account.unlisted, UNLISTED_FAILURES, "the ones past the list, and only those");
    assert_eq!(account.found, LISTED_FAILURES as u64 + UNLISTED_FAILURES);
}

/// A reply that lists everything it found has nothing past the list at all.
#[test]
fn a_list_that_carries_everything_has_nothing_unheard() {
    const LISTED_FAILURES: usize = 781;
    let findings = listed(LISTED_FAILURES, 633);
    let account = failure_account(&findings, LISTED_FAILURES as u64);
    assert_eq!(account.unlisted, u64::MIN);
    assert_eq!(account.listed, LISTED_FAILURES as u64);
}

/// **Each cell of a close pair is a decision of its own — and one record never carries both.**
///
/// The check on the operator's lid job (setup B) reports two `missed_material` cells of one
/// channel on face 167, at `-15.683518950721776, -46.45056747409244` and `-16.13376351390039, -46.30048486512929` — the pair the refusal named
/// (`t_879a7b3f`). Both sit nearest move `45342`, so a move index could never have told them
/// apart; what does is the box around the place. This pins both halves the card asks for: a broad
/// position stays refused, a narrowed one names exactly one cell, and the record each writes is
/// matched back to exactly one cell.
#[test]
fn each_cell_of_a_close_pair_is_recorded_alone_and_a_broad_position_still_refuses() {
    use super::{Asked, NAMED_TOL_MM, NARROW_TOL_MM, named_finding, record_for};
    use crate::schema::cam::ACCEPT_AT_MIN_MM;

    let op = "face 167, a level of the part above the blank's face";
    let a = place_finding(op, 45342, -15.683518950721776, -46.45056747409244);
    let b = place_finding(op, 45342, -16.13376351390039, -46.30048486512929);
    let findings = [a.clone(), b.clone()];
    let ask = |at: [f64; 2], at_tol: f64| Asked {
        at,
        kind: None,
        op: None,
        at_tol,
        reason: "the channel is bench work: no mounted mill in the rack enters it".to_string(),
    };
    let place = |f: &CamFinding| [f.at[0], f.at[1]];
    let count = |record: &solidcraft_doc::cam::CamAccepted| {
        findings.iter().filter(|f| record.accepts(f.kind.as_str(), f.op.as_str(), f.at, f.into_mm)).count()
    };

    // **The fault as reported.** The position the page prints, matched in the page's own box,
    // names both cells: the refusal says so instead of accepting the pair on one reason.
    let refused = named_finding(&ask([-15.68, -46.45], NAMED_TOL_MM), &findings, 1, "cam.verify.accept")
        .expect_err("two places at one position");
    let words = refused.to_string();
    assert!(words.contains("names 2 findings"), "the refusal names the ambiguity: {words}");
    assert!(words.contains("atTolMm"), "and names the box that resolves it: {words}");

    // **Each cell on its own**, at the check's own coordinates and the narrowest box the command
    // takes — which is the radius a record is matched back at, so naming and recording cannot
    // disagree about how close is too close.
    assert_eq!(NARROW_TOL_MM, ACCEPT_AT_MIN_MM, "the naming floor is the record's own radius");
    let first = named_finding(&ask(place(&a), NARROW_TOL_MM), &findings, 1, "cam.verify.accept")
        .expect("the first cell is a place of its own");
    assert_eq!(first.at, a.at, "it is the first cell, not its neighbour");
    let second = named_finding(&ask(place(&b), NARROW_TOL_MM), &findings, 1, "cam.verify.accept")
        .expect("and the second cell is a place of its own");
    assert_eq!(second.at, b.at, "it is the second cell, not its neighbour");

    // A midpoint between them is neither place: the narrowed box refuses instead of picking the
    // nearer of two.
    let mid = [a.at[0] + (b.at[0] - a.at[0]) * ACCEPT_AT_MIN_MM / (ACCEPT_AT_MIN_MM + ACCEPT_AT_MIN_MM), a.at[1]];
    assert!(named_finding(&ask(mid, NARROW_TOL_MM), &findings, 1, "cam.verify.accept").is_err(), "a midpoint names nothing");

    // **One decision, one record each.** `record_for` writes what the command stores and
    // `CamAccepted::accepts` is what the post matches back with, so the proof that the pair is
    // now two decisions is that each record covers exactly one cell of it.
    let rec_a = record_for(&ask(place(&a), NARROW_TOL_MM), &a, &findings, 1, "cam.verify.accept").expect("one record");
    assert_eq!(count(&rec_a), 1, "the first record is about one place: {}", rec_a.words());
    assert_eq!(rec_a.at, a.at);
    let rec_b = record_for(&ask(place(&b), NARROW_TOL_MM), &b, &findings, 1, "cam.verify.accept").expect("one record");
    assert_eq!(count(&rec_b), 1, "the second record is about one place: {}", rec_b.words());
    assert_eq!(rec_b.at, b.at);

    // **A place standing inside the record radius cannot be recorded at all**, and is refused in
    // words that say why: one record would carry both cells sideways, which is the accidental
    // widening the whole mechanism exists to prevent. No coordinate or box separates it — the cure
    // is the plan.
    let twin = place_finding(op, 45342, a.at[0] + ACCEPT_AT_MIN_MM * ACCEPT_AT_MIN_MM, a.at[1]);
    let crowd = [a.clone(), twin];
    let refused = record_for(&ask(place(&a), NARROW_TOL_MM), &a, &crowd, 1, "cam.verify.accept")
        .expect_err("one record would carry both");
    let words = refused.to_string();
    assert!(words.contains("at once"), "it says the record would carry both: {words}");
    assert!(words.contains("plan"), "and names the real cure: {words}");
}

/// A leftover place as `cam.verify` writes it: one kind in one operation at one move.
fn place_finding(op: &str, mov: u64, x: f64, y: f64) -> CamFinding {
    CamFinding {
        kind: "missed_material".to_string(),
        severity: "failure".to_string(),
        op: op.to_string(),
        r#move: mov,
        at: [x, y, 0.0],
        into_mm: 1.8,
        obstacle: None,
        fixture: None,
        part: None,
        line: None,
        why: String::new(),
        fix: String::new(),
    }
}

/// **Two cells of one pass, closer than the page's box.** The cover lid's side B leaves material
/// standing in a 0.86 mm channel and the check samples two cells of it 0.45 mm apart (`t_5c6b1ea7`):
/// with half a millimetre around the typed position both are named, and no acceptance could say
/// which one it meant — the pair was unpostable without `force`. A narrower `atTolMm` separates
/// them while leaving the two decimals the page prints usable. A move index cannot do this: the
/// accept-time check walks its own program, so `findings[].move` differs between checks.
#[test]
fn two_places_closer_than_the_page_box_are_told_apart_by_a_narrower_tolerance() {
    use super::{names_finding, Asked, NAMED_TOL_MM, NARROW_TOL_MM};
    let a = place_finding("face 167 level", 41004, -15.6835, -46.4506);
    let b = place_finding("face 167 level", 45342, -16.1338, -46.3005);
    let ask = |at: [f64; 2], at_tol: f64| Asked {
        at,
        kind: None,
        op: None,
        at_tol,
        reason: "the 0.86 mm channel is bench work, no mounted mill enters it".to_string(),
    };

    // The pair, as the operator would first try it: one typed position names both.
    let typed = ask([-15.68, -46.45], NAMED_TOL_MM);
    assert!(names_finding(&typed, &a, typed.at_tol), "the page's own numbers reach the first cell");
    assert!(names_finding(&typed, &b, typed.at_tol), "and the second — which is the ambiguity");

    // Narrowing the box to the two-decimal page's own precision picks each one alone.
    let first = ask([-15.68, -46.45], NARROW_TOL_MM);
    assert!(names_finding(&first, &a, first.at_tol), "the first cell is named");
    assert!(!names_finding(&first, &b, first.at_tol), "and the neighbour 0.45 mm away is not");
    let second = ask([-16.13, -46.30], NARROW_TOL_MM);
    assert!(names_finding(&second, &b, second.at_tol), "the second cell is named");
    assert!(!names_finding(&second, &a, second.at_tol), "and the first is not");

    // Coordinates that miss by more than the narrowed box name nothing, so a typo is a refusal
    // rather than a decision about the wrong place.
    let off = ask([a.at[0] + 0.23, a.at[1]], NARROW_TOL_MM);
    assert!(!names_finding(&off, &a, off.at_tol), "the named cell is 0.23 mm away, past the 0.10 box");
    assert!(!names_finding(&off, &b, off.at_tol));
}

/// **The box the reply tells the operator to type is a field the command accepts.**
///
/// The refusal on a close pair ends "Narrow it with `kind`, `op` and `atTolMm`", and the command's
/// own contract says `at_tol_mm`. Both were read by a `deny_unknown_fields` struct that knew one
/// spelling, so an operator who followed the refusal got `unknown field atTolMm` — the advice that
/// exists to fix this card's first defect was unusable in the words it was given in. Both
/// spellings are read here, so the sentence and the schema cannot disagree again.
#[test]
fn the_narrowing_box_is_read_from_both_spellings_the_reply_prints() {
    use crate::schema::cam::{CamAcceptEntry, CamAcceptParams};
    let printed: serde_json::Value = serde_json::from_str(
        r#"{"at": [-15.68, -46.45], "atTolMm": 0.0835, "reason": "the channel is bench work, no mounted mill enters it"}"#,
    )
    .expect("a request");
    let canonical: serde_json::Value = serde_json::from_str(
        r#"{"at": [-15.68, -46.45], "at_tol_mm": 0.0915, "reason": "the channel is bench work, no mounted mill enters it"}"#,
    )
    .expect("a request");
    let as_printed: CamAcceptParams = serde_json::from_value(printed).expect("the refusal's own spelling is read");
    let as_canonical: CamAcceptParams = serde_json::from_value(canonical).expect("and the schema's own");
    assert!(as_printed.at_tol_mm.is_some(), "the box survives the printed spelling");
    assert!(as_canonical.at_tol_mm.is_some(), "and the canonical one");
    assert_ne!(
        as_printed.at_tol_mm, as_canonical.at_tol_mm,
        "two different boxes in the two spellings are still two different boxes"
    );
    let entry: CamAcceptEntry = serde_json::from_value(
        serde_json::from_str(r#"{"at": [-16.13, -46.30], "atTolMm": 0.0743, "reason": "the second cell of the same channel"}"#)
            .expect("an entry"),
    )
    .expect("a place in a list reads the printed spelling too");
    assert!(entry.at_tol_mm.is_some());
}

#[test]
fn wave15_persisted_records_only_waive_leftovers() {
    for kind in ["flex", "collision", "gouge", "power", "missed_material", "unfinished_allowance"] {
        let f = finding(kind, "failure", 1);
        let saved: solidcraft_doc::cam::CamAccepted = serde_json::from_value(serde_json::json!({
            "setup": 0, "kind": kind, "op": f.op, "at": f.at, "into_mm": f.into_mm, "reason": "saved decision"
        })).unwrap();
        let (blocking, accepted) = super::split_failures(&[f], &[saved], 0);
        let expected = if matches!(kind, "missed_material" | "unfinished_allowance") { (0, 1) } else { (1, 0) };
        assert_eq!((blocking.len(), accepted.len()), expected, "{kind}");
    }
}
