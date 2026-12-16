//! `cam.order`: **the run order of a job's operations**, grouped by cutter.
//!
//! This is the command behind the Toolpaths panel's "one block per cutter" button and the
//! operator's own way to ask for the same pass `cam.plan` runs on a proposal. It reorders rows; it
//! never re-plans one — an operation keeps its cutter, its depth, its region and its numbers, and
//! the pass refuses rather than move a row onto material it was not planned to meet.
//!
//! Two things it will not do:
//!
//! * **It will not rearrange an order the operator set.** `cam.toolpath.move` pins the run order,
//!   because a move is a decision, and a planner that quietly undid it would be deciding instead.
//!   `force: true` is the operator asking for the grouped order in so many words.
//! * **It will not report a "better" order to somebody who did not ask.** A pinned job answers
//!   with its own order and says nothing about what grouping would have cost unless `advice: true`.
//!
//! `apply: false` (the default) is a reading: the reply says what the pass would do and the job is
//! untouched. `apply: true` writes the permutation into the job — the operations, the setup's own
//! operation list and each operation's place in the program all move together, so the panel, the
//! setup sheet and the post read one order.

use super::*;

use crate::cmd::cam::sequence::{self, Row};
use crate::cmd::cam_stock::StockModel;

pub(super) fn order(s: &mut Session, p: &Value) -> Result<Value> {
    const CMD: &str = "cam.order";
    let q: CamOrderParams = parse(CMD, p)?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(CMD, "there is no CAM job to order: run `cam.plan` to propose one, or `cam.toolpath.add` to build one by hand"));
    };
    let setup = q.setup.unwrap_or(0);
    if usize::from(setup) >= job.setup.setup_count() {
        return Err(bad(
            CMD,
            format!(
                "this job has {} setup(s), so `setup: {setup}` is not one of them — its programs are 0 to {}",
                job.setup.setup_count(),
                job.setup.setup_count().saturating_sub(1)
            ),
        ));
    }
    // R8-P0-01: Look up saved specifications strictly by operation ID (never by positional index
    // into `job.setup.operations`, which may differ from `job.operations` due to declined rows or
    // interleaved multi-setup document order).
    let spec_by_id: std::collections::HashMap<&str, &solidcraft_doc::cam::CamOperation> = job
        .setup
        .operations
        .iter()
        .map(|spec| (spec.id.as_str(), spec))
        .collect();
    let slots: Vec<usize> = job
        .operations
        .iter()
        .enumerate()
        .filter(|(_, op)| spec_by_id.get(op.id.as_str()).is_some_and(|spec| spec.setup == setup))
        .map(|(i, _)| i)
        .collect();
    if slots.len() < 2 {
        return Err(bad(
            CMD,
            format!(
                "setup {} of this job holds {} operation(s): grouping needs two rows before it can save a change, and one row is already one block",
                setup_name(job, usize::from(setup)),
                slots.len()
            ),
        ));
    }
    let blank_z = job.stock_envelope()[2];
    let rows: Vec<Row> = slots
        .iter()
        .map(|pos| {
            let op = &job.operations[*pos];
            let spec = spec_by_id.get(op.id.as_str()).copied();
            let tool = job
                .placement
                .get(op.id.as_str())
                .map(|p| p.tool)
                .or_else(|| spec.and_then(|s| s.tool))
                .unwrap_or(job.tool_number);
            let motion_depth = op
                .segments
                .iter()
                .filter_map(|seg| match seg {
                    cam_core::model::Segment::Feed { to, .. } | cam_core::model::Segment::Arc { to, .. } => Some(-to[2]),
                    cam_core::model::Segment::Rapid { .. } => None,
                })
                .fold(0.0_f64, f64::max);
            let eff_depth = spec.and_then(|s| s.depth).or((motion_depth > 1e-6).then_some(motion_depth));
            Row {
                id: op.id.clone(),
                tool,
                member_faces: spec.map_or_else(Vec::new, |s| s.member_faces.clone()),
                after: spec
                    .and_then(|spec| spec.after.as_ref())
                    .and_then(|anchor| slots.iter().position(|other| &job.operations[*other].id == anchor)),
                release: spec.is_some_and(|spec| {
                    let resolved_side = if spec.op.trim().eq_ignore_ascii_case("contour") {
                        match job
                            .placement
                            .get(spec.id.as_str())
                            .and_then(|p| p.contour_side)
                            .or_else(|| super::plan::effective_contour_side(job, spec))
                        {
                            Some(cam_core::ops::contour::Side::Outside) => Some("outside"),
                            Some(cam_core::ops::contour::Side::Inside) => Some("inside"),
                            None => spec.side.as_deref(),
                        }
                    } else {
                        spec.side.as_deref()
                    };
                    sequence::release_cut(&spec.op, resolved_side, eff_depth, spec.tabs.is_some(), blank_z)
                }),
                deburr: spec.is_some_and(|spec| spec.op.trim().eq_ignore_ascii_case("deburr")),
            }
        })
        .collect();
    let pinned = job.setup.order_pinned;
    let orig_rotary = job.is_rotary();
    let radii: Vec<f64> = rows.iter().map(|r| job.tools.iter().find(|t| t.number == r.tool).map_or(0.0, |t| t.tool.diameter / 2.0)).collect();
    let tips: Vec<crate::cmd::cam_field::Tip> = rows
        .iter()
        .map(|r| job.tools.iter().find(|t| t.number == r.tool).map_or(crate::cmd::cam_field::Tip::Flat, |t| crate::cmd::cam_field::Tip::of(&t.tool)))
        .collect();
    let segments: Vec<&[cam_core::model::Segment]> = slots.iter().map(|pos| job.operations[*pos].segments.as_slice()).collect();
    let advance = |stock: &mut StockModel, i: usize| stock.cut_operation(segments[i], radii[i], tips[i]);
    let pass = if job.is_rotary() {
        let start = super::job::start_stock(s, job, setup, CMD)?;
        let roles = rows.iter().map(|row| {
            let spec = spec_by_id[row.id.as_str()];
            let outside = super::job::is_outside_contour_in_job(job, spec, job.placement.get(row.id.as_str()));
            sequence::rotary_role(&spec.op, outside)
        }).collect();
        sequence::sequence_from(&rows, &start, advance, &vec![true; rows.len()], roles)
    } else {
        sequence::sequence(&rows, job.stock_envelope(), advance)
    };
    let apply = q.apply.unwrap_or(false);
    let force = q.force.unwrap_or(false);
    let advice = q.advice.unwrap_or(false);
    let may = !pinned || force;
    let mut applied = false;
    if apply && may && pass.moved {
        let orig = job.clone();
        let mut next_setup = orig.setup.clone();
        if !apply_order_to_setup(&mut next_setup, &pass) {
            return Err(bad(CMD, "could not map reordered operation IDs back to saved specifications"));
        }
        // The planner's order is the job's now, so the pin is spent.
        next_setup.order_pinned = false;
        let machine = orig.machine.clone();
        let mut rebuilt = super::job::plan_setup_over(s, &next_setup, Some(&orig), 0, Some(machine), CMD)?;
        rebuilt.next_id = orig.next_id;
        super::job::invalidate_from_setup(&mut rebuilt, setup);
        s.cam = Some(rebuilt);
        if let Err(e) = super::job::settle_rebuilt(s) {
            s.cam = Some(orig);
            super::job::job_changed(s);
            return Err(e);
        }
        super::job::job_changed(s);
        applied = true;
        write_setup(s);
    }
    let mut view = view_of(&pass, pinned && !force, advice, orig_rotary);
    if applied {
        view.words = format!("{} — applied: the program runs in this order now", view.words);
    } else if apply && pinned && !force {
        view.words = format!("{} — nothing was moved; `force: true` takes the grouped order instead", view.words);
    }
    let reply = CamOrderResult {
        job: s.cam.as_ref().map(CamJobView::of),
        machine: crate::cmd::machine::active(s)?,
        restore_error: s.cam_restore_error.clone(),
        order: view,
    };
    to_value(reply)
}

/// Permute the saved specifications referenced by `pass.after` strictly by operation ID within the
/// exact document slots those IDs already occupy, preserving declined specs and other setups.
fn apply_order_to_setup(setup: &mut solidcraft_doc::cam::CamSetup, pass: &sequence::Order) -> bool {
    let target_ids: std::collections::HashSet<&str> = pass.after.iter().map(String::as_str).collect();
    let doc_slots: Vec<usize> = setup
        .operations
        .iter()
        .enumerate()
        .filter(|(_, spec)| target_ids.contains(spec.id.as_str()))
        .map(|(i, _)| i)
        .collect();
    if doc_slots.len() != pass.after.len() {
        return false;
    }
    let by_id: std::collections::HashMap<String, solidcraft_doc::cam::CamOperation> = doc_slots
        .iter()
        .map(|&idx| (setup.operations[idx].id.clone(), setup.operations[idx].clone()))
        .collect();
    let mut ordered: Vec<solidcraft_doc::cam::CamOperation> = Vec::with_capacity(pass.after.len());
    for id in &pass.after {
        let Some(spec) = by_id.get(id) else {
            return false;
        };
        ordered.push(spec.clone());
    }
    for (slot, spec) in doc_slots.into_iter().zip(ordered.into_iter()) {
        setup.operations[slot] = spec;
    }
    true
}

/// The pass as a reply: the counts either way, and the sentence the panel and the setup sheet print.
pub(crate) fn view_of(pass: &sequence::Order, pinned: bool, advice: bool, rotary: bool) -> CamPlanOrderView {
    let words = match (&pass.refused, pinned) {
        (Some(r), _) => format!("the run order was left as it is — grouping would have changed what a row cuts, so it was refused: {}", r.words),
        (None, true) if !advice => "the run order was set by hand and was left alone".to_string(),
        (None, _) if rotary => format!(
            "Rotary order with bulk cuts before profiling where stock permits, {} tool change(s) (previously {}): {}",
            pass.changes_after, pass.changes_before, pass.after.join(" → ")
        ),
        (None, true) => format!(
            "the run order was set by hand and was left alone; one block per cutter, the same {} operations would need {} tool change(s) instead of {}",
            pass.after.len(),
            pass.changes_after,
            pass.changes_before
        ),
        (None, false) if pass.moved => format!(
            "{} operations, {} tool change(s) in feature order; one block per cutter they need {}, so the program runs {}",
            pass.after.len(),
            pass.changes_before,
            pass.changes_after,
            pass.after.join(" → ")
        ),
        (None, false) => {
            format!("{} operations, {} tool change(s) — already one block per cutter, so nothing was moved", pass.after.len(), pass.changes_before)
        }
    };
    CamPlanOrderView {
        before: pass.before.clone(),
        after: pass.after.clone(),
        changes_before: pass.changes_before,
        changes_after: pass.changes_after,
        moved: pass.moved,
        refused: pass.refused.as_ref().map(|r| CamPlanRefusalView {
            operation: r.operation.clone(),
            at: r.at,
            met: r.met,
            planned: r.planned,
            opener: r.opener.clone(),
            words: r.words.clone(),
        }),
        pinned,
        words,
    }
}
