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
    // The positions this setup's rows already hold, in the order the program runs them. Grouping
    // permutes **within those slots**: the other setup's program is not this call's to move.
    let slots: Vec<usize> = job
        .operations
        .iter()
        .enumerate()
        .filter(|(i, _)| job.setup.operations.get(*i).is_some_and(|spec| spec.setup == setup))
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
    let rows: Vec<Row> = slots
        .iter()
        .map(|pos| {
            let spec = job.setup.operations.get(*pos);
            Row {
                id: job.operations[*pos].id.clone(),
                tool: spec.and_then(|spec| spec.tool).unwrap_or_default(),
                // A finishing pass names the rough it was planned from; on a job that was accepted from
                // a plan the link is on the row, so the pair is judged and moved together here too.
                after: spec
                    .and_then(|spec| spec.after.as_ref())
                    .and_then(|anchor| slots.iter().position(|other| &job.operations[*other].id == anchor)),
                // **The parting cut is last**, whatever its cutter's block would say: the same rule
                // `cam.plan` applies, read here from the operation the program holds.
                release: spec
                    .is_some_and(|spec| sequence::release_cut(&spec.op, spec.side.as_deref(), spec.depth, spec.tabs.is_some(), job.stock.size[2])),
                deburr: spec.is_some_and(|spec| spec.op.trim().eq_ignore_ascii_case("deburr")),
            }
        })
        .collect();
    let pinned = job.setup.order_pinned;
    // The reading. `advance` is the motion each row really makes — the same sweep the simulator
    // and `cam.verify` run — so the pass judges the program rather than a second description of it.
    let radii: Vec<f64> = rows.iter().map(|r| job.tools.iter().find(|t| t.number == r.tool).map_or(0.0, |t| t.tool.diameter / 2.0)).collect();
    // The shape each row cuts with: a V-bit removes its cone, not a disc of its waist, and the
    // order is judged against what the program really takes off.
    let tips: Vec<crate::cmd::cam_field::Tip> = rows
        .iter()
        .map(|r| job.tools.iter().find(|t| t.number == r.tool).map_or(crate::cmd::cam_field::Tip::Flat, |t| crate::cmd::cam_field::Tip::of(&t.tool)))
        .collect();
    let segments: Vec<&[cam_core::model::Segment]> = slots.iter().map(|pos| job.operations[*pos].segments.as_slice()).collect();
    let pass = sequence::sequence(&rows, job.stock.size, |stock: &mut StockModel, i| {
        stock.cut_operation(segments[i], radii[i], tips[i]);
    });
    let apply = q.apply.unwrap_or(false);
    let force = q.force.unwrap_or(false);
    let advice = q.advice.unwrap_or(false);
    // **A hand-made order is not quietly rearranged**, and a pinned job hears nothing about a
    // cheaper order unless it asks: `may` is false, `view_of` is told the order is the operator's.
    let may = !pinned || force;
    let mut applied = false;
    if apply && may && pass.moved {
        let Some(job) = s.cam.as_mut() else {
            return Err(bad(CMD, "the job went away while it was being reordered"));
        };
        apply_order(job, &slots, &pass);
        // The planner's order is the job's now, so the pin is spent: what had to be respected was
        // the operator's hand, and he has just asked for this.
        job.setup.order_pinned = false;
        applied = true;
        write_setup(s);
    }
    let mut view = view_of(&pass, pinned && !force, advice);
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

/// Write the permutation into the job: the operations, the setup's own list and each operation's
/// place in the program move together, so no reader can see one order and post another.
fn apply_order(job: &mut CamJob, slots: &[usize], pass: &sequence::Order) {
    let mut order: Vec<usize> = Vec::with_capacity(slots.len());
    for id in &pass.after {
        match slots.iter().position(|pos| job.operations.get(*pos).is_some_and(|o| &o.id == id)) {
            Some(i) => order.push(i),
            // Unreachable for the id list the pass was handed; leaving the job alone is the safe
            // answer rather than writing half a permutation.
            None => return,
        }
    }
    let operations: Vec<Operation> = slots.iter().map(|p| job.operations[*p].clone()).collect();
    let specs: Vec<solidcraft_doc::cam::CamOperation> = slots.iter().map(|p| job.setup.operations[*p].clone()).collect();
    for (slot, src) in slots.iter().zip(order.iter()) {
        job.operations[*slot] = operations[*src].clone();
        job.setup.operations[*slot] = specs[*src].clone();
    }
}

/// The pass as a reply: the counts either way, and the sentence the panel and the setup sheet print.
pub(crate) fn view_of(pass: &sequence::Order, pinned: bool, advice: bool) -> CamPlanOrderView {
    let words = match (&pass.refused, pinned) {
        (Some(r), _) => format!("the run order was left as it is — grouping would have changed what a row cuts, so it was refused: {}", r.words),
        (None, true) if !advice => "the run order was set by hand and was left alone".to_string(),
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
