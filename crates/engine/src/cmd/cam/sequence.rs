//! **The run order, chosen to save tool changes** — reliability before cycle time.
//!
//! Austin's rule, and it is a rule about the machine rather than the clock:
//!
//! > "Right but no point changing tools if you don't need to. More chance of a programing or
//! > hardware hiccup."
//!
//! Every ATC call is a chance to seat the wrong tool, to run a stale length offset, to drop a
//! pull-stud, to trip the carousel. Ten seconds saved by a clever order is worth nothing against
//! one bad change, so this pass never trades a change for time: it moves rows into tool order and
//! **proves the move against the stock first**, and when it cannot prove it, it does nothing and
//! says why.
//!
//! ## What it may and may not change
//!
//! An operation is a cutter, a depth, a region and a set of numbers. Grouping rows by cutter
//! changes **none** of them — it changes what material the row *meets*, because the rows ahead of
//! it are different rows. That is the whole risk, and it is decided here, cell by cell, with the
//! same [`StockModel`] the planner measures against:
//!
//! * a row that would now meet **more** material than it was planned against is one whose opener
//!   was moved behind it — it is buried, its cuts get deeper than the numbers on its row;
//! * a row that would now meet **less** material is one whose material another row opens first —
//!   it cuts air where it was planned to cut solid, and the numbers it was planned with describe
//!   a cut that no longer happens.
//!
//! Either is a refusal: the pass leaves the order exactly as it found it and names the row, the
//! place and the surface. It never re-plans a row — re-planning would change the operation, which
//! is the one thing this card says may not happen. `cam.plan.accept` plans the accepted rows in
//! the order it is handed, so the order a proposal reports is the order the program runs.
//!
//! ## What it never does
//!
//! It does not touch an order the operator set: `cam.toolpath.move` pins the run order
//! (`CamSetup::order_pinned`) and the callers do not hand a pinned job to this pass at all. It
//! does not drop a row: the permutation it returns is a permutation — same count, same rows.
//! And it does not minimise travel, retime the program or reorder inside one cutter's group: two
//! rows on the same tool keep the order they were proposed in.

use crate::cmd::cam_stock::StockModel;

/// A cell whose depth moves by less than this did not move, mm.
///
/// The field stores depths, so this is a comparison of numbers that were written by the same
/// sweep arithmetic in both walks; a micrometre is far below any cut and far above the noise.
const TOL: f64 = 1e-6;

/// One row the pass may move, as the caller knows it: what it is called, and what it runs on.
#[derive(Clone, Debug)]
pub struct Row {
    /// The operation's id — what the refusal and the report name.
    pub id: String,
    /// The ATC slot it runs on. Two rows with the same slot need no change between them.
    pub tool: i64,
    /// The row this one must run immediately after, if any — a finishing pass and the rough it was
    /// planned from. The pair travels as one unit (see [`grouped`]).
    pub after: Option<usize>,
    /// Rows sharing a stepped floor must retain their relative order, even
    /// when an estimated pass has no motion for the stock proof to compare.
    pub member_faces: Vec<u64>,
    /// The cut that **lets the part out of the blank**: the outside contour that parts it from the
    /// stock on its holding tabs (see [`release_cut`]). Such a row runs **last** in its setup.
    ///
    /// This is a property of the part, not of the list the rows arrive in: the ring has to stay
    /// attached while the bore, the recess and the lettering are cut, so the cutter that severs it
    /// may not be carried into tool order with the rest of its cutter's work — see [`grouped`].
    pub release: bool,
    /// True for a `deburr` row: an edge-break pass planned after a release cut (e.g. Setup B's
    /// `b-deburr-outer` after `b-plan-11-contour`) must stay *after* the release cut rather than
    /// being hoisted ahead of it into an earlier chamfer/deburr tool group.
    pub deburr: bool,
}

/// Is this operation the cut that **lets the part out of the blank**?
///
/// The rule an operator states as *"the parting cut is last"*: an `outside` contour that either
/// reaches the blank's underside or leaves holding tabs. `blank` is the stock's thickness, mm.
///
/// Both callers that hand rows to [`sequence`] mark the release row with this, so a job ordered by
/// `cam.order` and the same job proposed by `cam.plan` cannot disagree about which row it is: the
/// planner's own `Target::Outline` answers on the proposal side, and this reads the operation the
/// job holds on the program side.
pub fn release_cut(op: &str, side: Option<&str>, depth: Option<f64>, tabs: bool, blank: f64) -> bool {
    if !op.trim().eq_ignore_ascii_case("contour") {
        return false;
    }
    let outside = side.is_none_or(|s| s.trim().eq_ignore_ascii_case("outside"));
    // A contour that reaches the stock's underside severs the part; one that stops short of it
    // and leaves tabs is the same cut with a skin of material holding the part instead of the
    // tabs' cores. `depth` is positive downward, as every operation holds it.
    let through = depth.is_some_and(|d| d.abs() >= blank.abs() - 0.005);
    outside && (through || tabs)
}

/// What the pass decided: the order it was given, the order it proposes, and what that costs.
#[derive(Clone, Debug, Default)]
pub struct Order {
    /// The run order the caller handed in, by id.
    pub before: Vec<String>,
    /// The order the program should run, by id. Equal to `before` when nothing moved — including
    /// when the pass refused, which is the point: a refusal is not a partial reorder.
    pub after: Vec<String>,
    /// Tool changes in `before`: how many times the cutter has to be swapped.
    pub changes_before: u32,
    /// Tool changes in `after`.
    pub changes_after: u32,
    /// Why the pass left the order alone, when it did because grouping was unsafe.
    pub refused: Option<Refusal>,
    /// Whether `after` differs from `before`.
    pub moved: bool,
}

/// A grouping the pass would not take, in the operator's terms: which row, where, and what it
/// would have met.
#[derive(Clone, Debug, Default)]
pub struct Refusal {
    /// The operation that would meet different material — the row the pass stopped on.
    pub operation: String,
    /// Where on the blank, mm in the stock frame.
    pub at: [f64; 2],
    /// The Z the stock would stand at there under the new order, mm below the blank's top.
    pub met: f64,
    /// The Z it was planned against, mm.
    pub planned: f64,
    /// The row whose move is why: the one that opens that cell too early, or the one that no
    /// longer opens it in time. Empty when the pass cannot name a single row.
    pub opener: String,
    /// One sentence an operator can read, naming the surface and the operation.
    pub words: String,
}

impl Refusal {
    /// The same sentence the reply carries, built once so the report, the panel and a test cannot
    /// word it three ways.
    fn build(rows: &[Row], row: usize, at: [f64; 2], met: f64, planned: f64, opener: Option<usize>) -> Self {
        let op = rows.get(row).map_or_else(String::new, |r| r.id.clone());
        let opener_id = opener.and_then(|o| rows.get(o)).map_or_else(String::new, |r| r.id.clone());
        let words = if met > planned {
            // More material standing than the row was planned against: what opens it now runs
            // behind it, so the row would cut deeper than its own numbers say.
            format!(
                "`{op}` would meet material standing at z = {met:.2} mm at ({:.2}, {:.2}) — it was planned to start from z = {planned:.2} mm, which is what `{}` leaves there, and that row would now run after it; the row would cut {:.2} mm deeper than its own numbers say",
                at[0],
                at[1],
                if opener_id.is_empty() { "the row ahead of it" } else { opener_id.as_str() },
                met - planned
            )
        } else {
            // Less material: something opens the cell before this row, so the row cuts air where
            // it was planned to cut solid.
            format!(
                "`{op}` would find the stock already at z = {met:.2} mm at ({:.2}, {:.2}) where it was planned to cut from z = {planned:.2} mm — `{}` would open it first, and that row was planned to cut after this one",
                at[0],
                at[1],
                if opener_id.is_empty() { "a row grouped ahead of it" } else { opener_id.as_str() }
            )
        };
        Refusal { operation: op, at, met, planned, opener: opener_id, words }
    }
}

/// How many tool changes an order costs: one for every time the cutter is not the one the row
/// before it ran.
pub fn tool_changes(tools: impl IntoIterator<Item = i64>) -> u32 {
    let mut changes = 0;
    let mut last: Option<i64> = None;
    for t in tools {
        if last.is_some_and(|l| l != t) {
            changes += 1;
        }
        last = Some(t);
    }
    changes
}

/// One row's cut, as the stock saw it: every cell it lowered, and the depth the cell stood at
/// before and after.
#[derive(Clone, Debug, Default)]
struct Cut {
    cells: Vec<(usize, f64, f64)>,
}

impl Cut {
    fn of(before: &[f64], after: &[f64]) -> Self {
        let mut cells = Vec::new();
        for (c, (b, a)) in before.iter().zip(after).enumerate() {
            if (a - b).abs() > TOL {
                cells.push((c, *b, *a));
            }
        }
        Cut { cells }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum RotaryRole {
    Bulk,
    Profile,
    CheckNeck,
}

pub(crate) fn rotary_role(op: &str, outside: bool) -> RotaryRole {
    if outside {
        RotaryRole::Profile
    } else if matches!(
        op.trim().to_ascii_lowercase().as_str(),
        "pocket" | "rest" | "adaptive" | "slot" | "trace" | "surface" | "rough3d" | "waterline" | "parallel" | "pencil"
    ) {
        RotaryRole::CheckNeck
    } else {
        RotaryRole::Bulk
    }
}

/// Walk the reference order once, identifying neck cuts on the material they actually meet.
///
/// Returns what each row met, **indexed by the caller's row index** — not by position — so two
/// different orders can be compared row by row.
fn walk(rows: usize, order: &[usize], start: &StockModel, advance: &mut dyn FnMut(&mut StockModel, usize), roles: &mut [RotaryRole]) -> Vec<Cut> {
    use crate::cmd::cam_hold::Sections;
    let mut stock = start.clone();
    let mut cuts = vec![Cut::default(); rows];
    for &row in order {
        let before = stock.field().depth.clone();
        let sections = (roles.get(row) == Some(&RotaryRole::CheckNeck)).then(|| Sections::read(&stock));
        advance(&mut stock, row);
        if let Some(before) = sections
            && before.neck_after(&Sections::read(&stock)).is_some()
        {
            roles[row] = RotaryRole::Profile;
        }
        cuts[row] = Cut::of(&before, &stock.field().depth);
    }
    cuts
}

/// The stable grouping: every row that runs on one cutter, together, groups in the order their
/// first row appeared.
///
/// Stable on both axes on purpose — a group keeps its cutter and its rows keep their relative
/// order, so the only thing this pass ever changes is *where a cutter's block of work sits*.
///
/// `movable` is which rows the caller lets this pass touch. A row that is not movable — one the job
/// already holds, whose place is the program's — keeps its position, and the movable rows are
/// grouped into the places they themselves occupy. A proposal on a job that already has operations
/// is exactly that case: the planner's new rows may be reordered among themselves and never jump a
/// row that is already in the program.
fn grouped(rows: &[Row], order: &[usize], movable: &[bool]) -> Vec<usize> {
    let may = |r: usize| movable.get(r).copied().unwrap_or(true);
    // **The pairs.** A row with an `after` runs in the same unit as the row it names: the two
    // occupy one place in the group, in that order, and nothing can be slotted between them. This
    // is the one thing the proof below cannot decide for itself — the allowance a rough leaves is
    // 0.15 mm and the field it is measured on is coarser than that — so the pair is carried whole.
    let mut partner: Vec<Option<usize>> = vec![None; order.len()];
    for (at, &row) in order.iter().enumerate() {
        if let Some(anchor) = rows[row].after
            && let Some(anchor_at) = order.iter().position(|&r| r == anchor)
            && anchor_at < at
            && may(row)
            && may(anchor)
        {
            partner[at] = Some(anchor_at);
        }
    }
    let mut groups: Vec<(i64, Vec<usize>)> = Vec::new();
    for (at, &row) in order.iter().enumerate() {
        if !may(row) || partner[at].is_some() {
            continue;
        }
        let mut unit = vec![row];
        unit.extend(order.iter().enumerate().filter(|(q, _)| partner[*q] == Some(at)).map(|(_, r)| *r));
        let tool = rows[row].tool;
        match groups.iter_mut().find(|(t, _)| *t == tool) {
            Some((_, list)) => list.extend(unit),
            None => groups.push((tool, unit)),
        }
    }
    // **The release cut is last.** Grouping carries a cutter's rows together, and the row that
    // parts the part from the blank runs on the same cutter as the pockets and the wall pass — so
    // tool order alone would hoist it to wherever that cutter's block begins, ahead of every later
    // cutter's work. The part would then be severed before the bore, the recess or the lettering
    // were cut: a loose disc under the remaining passes, held by nothing but the tabs.
    //
    // So the release row is lifted out of the grouping stream and put back at its end, in the order
    // the rows came in. Any `deburr` row that originally ran *after* a release row (e.g. outer
    // edge deburr after the outer contour) stays in `post_release` strictly after `releasing` so
    // tool grouping can never hoist it ahead of the cut that creates its edge.
    let first_release_pos = order.iter().position(|&r| rows[r].release);
    let last_non_deburr_pos = order.iter().rposition(|&r| !rows[r].deburr);
    let is_post_release_deburr = |row: usize| -> bool {
        rows[row].deburr
            && (first_release_pos.is_some_and(|rp| {
                order.iter().position(|&r| r == row).is_some_and(|p| p > rp)
            }) || last_non_deburr_pos.is_some_and(|lp| {
                order.iter().position(|&r| r == row).is_some_and(|p| p > lp)
            }))
    };
    let mut stream: Vec<usize> = Vec::with_capacity(order.len());
    let mut releasing: Vec<usize> = Vec::new();
    let mut post_release: Vec<usize> = Vec::new();
    for (_, list) in groups {
        for row in list {
            if rows[row].release {
                releasing.push(row);
            } else if is_post_release_deburr(row) {
                post_release.push(row);
            } else {
                stream.push(row);
            }
        }
    }
    stream.extend(releasing);
    stream.extend(post_release);
    let mut grouped = stream.into_iter();
    order.iter().map(|&row| if may(row) { grouped.next().unwrap_or(row) } else { row }).collect()
}
fn permute_indices(k: usize, out: &mut Vec<Vec<usize>>) {
    let mut cur: Vec<usize> = (0..k).collect();
    fn heap(n: usize, a: &mut [usize], out: &mut Vec<Vec<usize>>) {
        if n == 1 {
            out.push(a.to_vec());
            return;
        }
        for i in 0..n {
            heap(n - 1, a, out);
            if n % 2 == 0 {
                a.swap(i, n - 1);
            } else {
                a.swap(0, n - 1);
            }
        }
    }
    heap(k, &mut cur, out);
}

/// Candidate grouped orders: first the stable first-seen tool-group order (matching [`grouped`]),
/// followed by alternative tool-group permutations (when there are at most 5 distinct tool groups)
/// so a shallow small-tool feature ahead of a larger rougher never prevents a valid widest-first
/// grouping from being found.
fn grouped_candidates(rows: &[Row], order: &[usize], movable: &[bool]) -> Vec<Vec<usize>> {
    let primary = grouped(rows, order, movable);
    let may = |r: usize| movable.get(r).copied().unwrap_or(true);
    let mut partner: Vec<Option<usize>> = vec![None; order.len()];
    for (at, &row) in order.iter().enumerate() {
        if let Some(anchor) = rows[row].after
            && let Some(anchor_at) = order.iter().position(|&r| r == anchor)
            && anchor_at < at
            && may(row)
            && may(anchor)
        {
            partner[at] = Some(anchor_at);
        }
    }
    let mut groups: Vec<(i64, Vec<usize>)> = Vec::new();
    for (at, &row) in order.iter().enumerate() {
        if !may(row) || partner[at].is_some() {
            continue;
        }
        let mut unit = vec![row];
        unit.extend(order.iter().enumerate().filter(|(q, _)| partner[*q] == Some(at)).map(|(_, r)| *r));
        let tool = rows[row].tool;
        match groups.iter_mut().find(|(t, _)| *t == tool) {
            Some((_, list)) => list.extend(unit),
            None => groups.push((tool, unit)),
        }
    }
    let mut out = vec![primary];
    if groups.len() <= 1 || groups.len() > 5 {
        return out;
    }
    let first_release_pos = order.iter().position(|&r| rows[r].release);
    let last_non_deburr_pos = order.iter().rposition(|&r| !rows[r].deburr);
    let is_post_release_deburr = |row: usize| -> bool {
        rows[row].deburr
            && (first_release_pos.is_some_and(|rp| {
                order.iter().position(|&r| r == row).is_some_and(|p| p > rp)
            }) || last_non_deburr_pos.is_some_and(|lp| {
                order.iter().position(|&r| r == row).is_some_and(|p| p > lp)
            }))
    };
    let mut perms = Vec::new();
    permute_indices(groups.len(), &mut perms);
    for perm in perms {
        let mut stream: Vec<usize> = Vec::with_capacity(order.len());
        let mut releasing: Vec<usize> = Vec::new();
        let mut post_release: Vec<usize> = Vec::new();
        for &gi in &perm {
            for &row in &groups[gi].1 {
                if rows[row].release {
                    releasing.push(row);
                } else if is_post_release_deburr(row) {
                    post_release.push(row);
                } else {
                    stream.push(row);
                }
            }
        }
        stream.extend(releasing);
        stream.extend(post_release);
        let mut it = stream.into_iter();
        let cand: Vec<usize> = order.iter().map(|&row| if may(row) { it.next().unwrap_or(row) } else { row }).collect();
        if !out.contains(&cand) {
            out.push(cand);
        }
    }
    out
}


/// **The pass.** Hand it the rows in the order they were planned, the blank, and a way to apply
/// one row's cut; it answers with the order the program should run and what that costs.
///
/// `advance` must be deterministic and must cut only what that row really removes — the plan's
/// target, or the planned motion — because both walks below call it and every claim in [`Order`]
/// is a claim about the two of them agreeing.
pub fn sequence(rows: &[Row], blank: [f64; 3], advance: impl FnMut(&mut StockModel, usize)) -> Order {
    let movable = vec![true; rows.len()];
    sequence_with(rows, blank, advance, &movable)
}

/// **The pass, on a program that already holds rows.** `movable` says which rows may move; the
/// rest keep their positions (see [`grouped`]). Everything else is [`sequence`].
pub fn sequence_with(rows: &[Row], blank: [f64; 3], advance: impl FnMut(&mut StockModel, usize), movable: &[bool]) -> Order {
    sequence_from(rows, &StockModel::blank(blank), advance, movable, Vec::new())
}

/// Sort entire rough/finish units, never individual members, even if only the
/// finish carries tabs. Preserve the cutter preference within each phase.
fn phased(rows: &[Row], roles: &[RotaryRole], candidate: &[usize], movable: &[bool]) -> Vec<usize> {
    let first_release = rows.iter().position(|r| r.release);
    let last_cut = rows.iter().rposition(|r| !r.deburr);
    let phase = |i: usize| {
        if rows[i].deburr && (first_release.is_some_and(|r| i > r) || last_cut.is_some_and(|r| i > r)) {
            3
        } else if rows[i].release {
            2
        } else {
            u8::from(roles[i] == RotaryRole::Profile)
        }
    };
    let mut units = Vec::new();
    for &i in candidate {
        if !movable[i] || rows[i].after.is_some() {
            continue;
        }
        let mut unit = vec![i];
        unit.extend((0..rows.len()).filter(|&j| movable[j] && rows[j].after == Some(i)));
        units.push(unit);
    }
    units.sort_by_key(|unit| unit.iter().map(|&i| phase(i)).max().unwrap_or(0));
    if units.iter().map(Vec::len).sum::<usize>() != movable.iter().filter(|&&m| m).count() {
        return (0..rows.len()).collect();
    }
    let mut stream = units.into_iter().flatten();
    (0..rows.len()).map(|i| if movable[i] { stream.next().unwrap_or(i) } else { i }).collect()
}

pub(crate) fn sequence_from(
    rows: &[Row],
    start: &StockModel,
    mut advance: impl FnMut(&mut StockModel, usize),
    movable: &[bool],
    mut roles: Vec<RotaryRole>,
) -> Order {
    let rotary = !roles.is_empty();
    let n = rows.len();
    let mut movable = movable.to_vec();
    // A row whose partner cannot move cannot move either: splitting a pair is the one reorder this
    // pass will not consider, so the pair stays where the program already has it.
    for row in 0..n {
        if let Some(anchor) = rows[row].after
            && !movable.get(anchor).copied().unwrap_or(true)
        {
            movable[row] = false;
        }
    }
    if rotary {
        for (i, row) in rows.iter().enumerate() {
            if let Some(anchor) = row.after {
                if anchor >= i || rows[anchor].after.is_some() || !movable[i] || !movable[anchor] {
                    movable[i] = false;
                    if let Some(m) = movable.get_mut(anchor) {
                        *m = false;
                    }
                }
            }
        }
    }
    let movable = &movable[..];
    let before: Vec<usize> = (0..n).collect();
    let mut order = Order {
        before: rows.iter().map(|r| r.id.clone()).collect(),
        after: rows.iter().map(|r| r.id.clone()).collect(),
        changes_before: tool_changes(rows.iter().map(|r| r.tool)),
        changes_after: tool_changes(rows.iter().map(|r| r.tool)),
        refused: None,
        moved: false,
    };
    if (!rotary && n < 3) || movable.iter().filter(|m| **m).count() < 2 {
        return order;
    }
    let mut candidates = grouped_candidates(rows, &before, movable);
    let mut reference = None;
    if rotary {
        reference = Some(walk(n, &before, start, &mut advance, &mut roles));
        candidates.push(before.clone()); // phase-only fallback if tool grouping conflicts with stock
        for c in &mut candidates {
            *c = phased(rows, &roles, c, movable);
        }
        candidates.sort_by_key(|c| tool_changes(c.iter().map(|&i| rows[i].tool)));
        candidates.dedup();
    }
    let Some(first_candidate) = candidates.first() else {
        return order;
    };
    if *first_candidate == before {
        // Already one block per cutter (and release cut last): nothing to move.
        return order;
    }
    // What each row meets as it was planned. This is the reading every candidate order is held
    // to; it is the same model `cam.plan` measured the rows against and the same one
    // `cam.plan.accept` advances when it plans them again.
    let planned = reference.unwrap_or_else(|| walk(n, &before, start, &mut advance, &mut roles));
    let mut first_refusal: Option<Refusal> = None;
    for (ci, candidate) in candidates.into_iter().enumerate() {
        if candidate == before {
            continue;
        }
        // A floor may disappear from the next depth, but all rows still
        // cutting it must run shallow to deep, with their rest passes in place.
        let mut previous = std::collections::BTreeMap::new();
        if candidate.iter().any(|&i| rows[i].member_faces.iter().any(|&face| previous.insert(face, i).is_some_and(|prior| prior > i))) {
            continue;
        }
        let changes = tool_changes(candidate.iter().map(|&i| rows[i].tool));
        // Primary (`ci == 0`) is always tried (e.g. moving a release cut to the end); fallback
        // tool-group permutations are only taken when they strictly reduce tool changes.
        if !rotary && ci > 0 && changes >= order.changes_before {
            continue;
        }
        // The candidate, compared as it runs: the first cell whose material moved is the refusal.
        let mut stock = start.clone();
        let mut last: Vec<Option<usize>> = vec![None; stock.field().depth.len()];
        let mut failed: Option<Refusal> = None;
        for &row in &candidate {
            let before_cells = stock.field().depth.clone();
            advance(&mut stock, row);
            let cut = Cut::of(&before_cells, &stock.field().depth);
            if let Some(refusal) = differs(rows, &planned[row], &cut, row, &stock, &last, &planned) {
                failed = Some(refusal);
                break;
            }
            for (cell, _, _) in &cut.cells {
                last[*cell] = Some(row);
            }
        }
        if let Some(refusal) = failed {
            if first_refusal.is_none() {
                first_refusal = Some(refusal);
            }
        } else {
            order.after = candidate.iter().map(|&i| rows[i].id.clone()).collect();
            order.changes_after = changes;
            order.moved = order.after != order.before;
            return order;
        }
    }
    order.refused = first_refusal;
    // A refusal is not a partial reorder: the caller keeps its own order.
    order.changes_after = order.changes_before;
    order
}

/// The first difference between what a row was planned to meet and what this order gives it, in
/// the operator's words — or `None` when the cut is the same cell for cell.
///
/// Three ways a row's cut can change, all of them the same question asked of one cell: what was
/// standing there when it ran?
///
/// * it was planned to cut the cell and still does, but from a different height — the cell that
///   caught the move;
/// * it was planned to cut the cell and no longer does — something ahead of it took the material;
/// * it was planned to cut nothing there and now does — something behind it should have.
fn differs(rows: &[Row], planned: &Cut, met: &Cut, row: usize, stock: &StockModel, last: &[Option<usize>], before_it: &[Cut]) -> Option<Refusal> {
    use std::collections::BTreeMap;
    let mut planned: BTreeMap<usize, (f64, f64)> = planned.cells.iter().map(|(c, b, a)| (*c, (*b, *a))).collect();
    for (cell, met_before, floor) in &met.cells {
        match planned.remove(cell) {
            Some((planned_before, _)) => {
                if (met_before - planned_before).abs() > TOL {
                    // More material standing than the row was planned against: the row that was
                    // meant to open it now runs behind it. Name that row — the last one *ahead of
                    // it in the planned order* that cut here — rather than the one ahead of it now.
                    let opener =
                        if *met_before < planned_before { opener_in_reference(before_it, row, *cell) } else { opener_in_candidate(last, *cell, row) };
                    return Some(place(rows, row, stock, *cell, *met_before, planned_before, opener));
                }
            }
            // It cuts material it was planned to leave alone. The height it planned to start
            // from is its own floor there: there was nothing over that to take.
            None => {
                return Some(place(rows, row, stock, *cell, *met_before, *floor, opener_in_candidate(last, *cell, row)));
            }
        }
    }
    // A cell the row was planned to cut and does not: whatever is standing there now is what it
    // would meet, and it is not the height its numbers were written against.
    for (cell, (planned_before, _)) in planned {
        let now = stock.field().depth.get(cell).copied().unwrap_or(0.0);
        if (now - planned_before).abs() > TOL {
            let opener = if now < planned_before { opener_in_reference(before_it, row, cell) } else { opener_in_candidate(last, cell, row) };
            return Some(place(rows, row, stock, cell, now, planned_before, opener));
        }
    }
    None
}

/// Which row, **in the order the plan was made in**, last cut the cell before this one: the row
/// whose material this row was measured against, and which the grouping has moved behind it.
fn opener_in_reference(planned: &[Cut], row: usize, cell: usize) -> Option<usize> {
    planned.iter().take(row).enumerate().rev().find(|(_, cut)| cut.cells.iter().any(|(c, _, _)| *c == cell)).map(|(i, _)| i)
}

/// Which row, grouped ahead of this one, opened the cell: the last row before it that cut there.
fn opener_in_candidate(last: &[Option<usize>], cell: usize, row: usize) -> Option<usize> {
    last.get(cell).copied().flatten().filter(|o| *o != row)
}

/// The refusal for one cell, with the coordinates of the cell's centre and the two depths.
fn place(rows: &[Row], row: usize, stock: &StockModel, cell: usize, met_before: f64, planned_before: f64, opener: Option<usize>) -> Refusal {
    let f = stock.field();
    let nx = f.nx.max(1);
    let (i, j) = (cell % nx, cell / nx);
    let at = f.cell_centre(i, j);
    Refusal::build(rows, row, at, -met_before, -planned_before, opener)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_core::geom::P2;
    use cam_core::region::Region;

    /// Two rows per cutter, alternating — the five-change shape the card names, in miniature.
    fn rows(tools: &[i64]) -> Vec<Row> {
        tools
            .iter()
            .enumerate()
            .map(|(i, t)| Row { id: format!("op-{i}"), tool: *t, after: None, member_faces: Vec::new(), release: false, deburr: false })
            .collect()
    }

    /// The same square, moved to `(x, y)`.
    fn square_at(x: f64, y: f64, size: f64) -> Region {
        let h = size / 2.0;
        Region::new(vec![vec![P2::new(x - h, y - h), P2::new(x + h, y - h), P2::new(x + h, y + h), P2::new(x - h, y + h)]])
    }

    /// A square region centred on the blank, `size` mm across.
    fn square(size: f64) -> Region {
        let h = size / 2.0;
        Region::new(vec![vec![P2::new(-h, -h), P2::new(h, -h), P2::new(h, h), P2::new(-h, h)]])
    }

    #[test]
    fn rotary_two_rows_and_whole_profile_pair() {
        let start = StockModel::blank([60., 12., 10.]);
        let profile = rotary_role("contour", true);
        assert!(!release_cut("contour", Some("outside"), Some(4.), false, 10.));
        for bulk in ["pocket", "bore"] {
            let order = sequence_from(
                &rows(&[1, 1]),
                &start,
                |stock, i| {
                    stock.cut_region(&square_at(if i == 0 { -10. } else { 10. }, 0., 3.), 4.);
                },
                &[true; 2],
                vec![profile, rotary_role(bulk, false)],
            );
            assert_eq!(order.after, ["op-1", "op-0"]);
        }
        let mut pair = rows(&[1, 1, 2, 2]);
        pair[2].after = Some(1);
        let order = sequence_from(&pair, &start, |_, _| {}, &[true; 4], vec![RotaryRole::Bulk, RotaryRole::Bulk, profile, RotaryRole::Bulk]);
        assert_eq!(&order.after[2..], ["op-1", "op-2"]);
        assert!(order.changes_after > order.changes_before);
    }

    #[test]
    fn rotary_neck_pocket_preserves_its_stock_dependencies() {
        let start = StockModel::blank([60., 12., 10.]);
        for separate in [true, false] {
            let pass = sequence_from(
                &rows(&[1, 1]),
                &start,
                |stock, i| {
                    if i == 0 {
                        stock.cut_region(&square_at(-10., 0., 13.), 6.);
                    } else {
                        stock.cut_region(&square_at(if separate { 10. } else { -10. }, 0., 4.), 7.);
                    }
                },
                &[true; 2],
                vec![RotaryRole::CheckNeck, RotaryRole::Bulk],
            );
            assert_eq!(pass.moved, separate);
            assert_eq!(pass.refused.is_some(), !separate);
        }
    }

    #[test]
    fn grouping_a_five_change_program_costs_two() {
        let rows = rows(&[3, 2, 1, 3, 1, 3]);
        let depth = [2.0, 4.0, 6.0, 8.0, 10.0, 12.0];
        // Six pockets, each its own square, so no row meets another's material at all — and it has
        // to be, because six rows into one hole would bury five of them and the pass would (rightly)
        // refuse to group anything.
        let regions: Vec<Region> = (0..6).map(|i| square_at(-30.0 + 12.0 * i as f64, 0.0, 8.0)).collect();
        let order = sequence(&rows, [100.0, 100.0, 20.0], |stock, i| {
            stock.cut_region(&regions[i], depth[i]);
        });
        assert_eq!(order.changes_before, 5, "the feature order changes tools five times");
        assert_eq!(order.changes_after, 2, "grouped by cutter it changes twice: {:?}", order.after);
        assert_eq!(order.after, ["op-0", "op-3", "op-5", "op-1", "op-2", "op-4"]);
        assert!(order.refused.is_none(), "nothing was in anything's way");
        assert_eq_count(&rows, &order);
    }

    fn assert_eq_count(rows: &[Row], order: &Order) {
        assert_eq!(order.after.len(), rows.len(), "the pass is a permutation, never a filter");
        let mut a = order.after.clone();
        let mut b = order.before.clone();
        a.sort();
        b.sort();
        assert_eq!(a, b, "the same rows, in some order");
    }

    #[test]
    fn a_row_whose_opener_moved_behind_it_is_refused_not_reordered() {
        // `op-1` on T3 opens the square to 8 mm; `op-0` and `op-2` on T1 are elsewhere and then 1 mm
        // deeper in the same square — `op-2` was planned to meet the floor at 8 mm. Grouping puts both
        // T1 rows together and ahead of T3, so `op-2` would run before `op-1` and cut 9 mm from the
        // blank's top instead of 1 mm from the floor. That is the burial the card says must be
        // refused — not reordered anyway.
        let rows = rows(&[1, 3, 1, 3]);
        let deep = square(10.0);
        let elsewhere = square_at(30.0, 0.0, 6.0);
        let order = sequence(&rows, [100.0, 100.0, 20.0], |stock, i| match i {
            0 => stock.cut_region(&elsewhere, 4.0),
            1 => stock.cut_region(&deep, 8.0),
            2 => stock.cut_region(&deep, 9.0),
            _ => stock.cut_region(&elsewhere, 5.0),
        });
        assert_eq!(order.changes_before, 3);
        assert!(order.refused.is_some(), "the grouping is unsafe and must be refused: {order:?}");
        let refusal = order.refused.as_ref().expect("a refusal");
        assert_eq!(refusal.operation, "op-2", "the row that would meet different material is named");
        assert!(refusal.met.abs() < 1e-6, "it would meet the blank's top: {}", refusal.met);
        assert!((refusal.planned + 8.0).abs() < 1e-6, "it was planned against the 8 mm floor: {}", refusal.planned);
        assert_eq!(refusal.opener, "op-1", "and the row whose move is the reason: {}", refusal.opener);
        assert_eq!(order.after, order.before, "a refusal leaves the order exactly as it was");
        assert_eq!(order.changes_after, order.changes_before);
        assert_eq_count(&rows, &order);
    }

    #[test]
    fn an_order_that_is_already_one_block_per_cutter_is_left_alone() {
        let rows = rows(&[1, 1, 3, 3]);
        let order = sequence(&rows, [50.0, 50.0, 10.0], |stock, i| {
            stock.cut_region(&square(4.0), 1.0 + i as f64);
        });
        assert!(!order.moved, "already grouped, nothing to prove");
        assert_eq!(order.changes_before, 1);
        assert_eq!(order.changes_after, 1);
    }

    #[test]
    fn a_finish_travels_with_the_rough_it_was_planned_from() {
        // T3 roughs a pocket, T1 takes its allowance off, T3 then runs a second pocket elsewhere.
        // Grouping by cutter alone would give T3, T3, T1 — the finish separated from its rough by a
        // row that cuts in another neighbourhood. Grouping by cutters *and* pairs gives T3, T1, T3.
        // The proof would allow either (nothing touches the first pocket between them); the pair is
        // kept anyway, because the 0.15 mm the rough leaves standing is below the resolution the
        // field the proof reads on.
        let mut rows = rows(&[3, 1, 3]);
        rows[1].after = Some(0);
        let near = square(6.0);
        let far = square_at(30.0, 0.0, 6.0);
        let order = sequence(&rows, [100.0, 100.0, 20.0], |stock, i| match i {
            0 => stock.cut_region(&near, 8.0),
            1 => stock.cut_region(&near, 8.0),
            _ => stock.cut_region(&far, 4.0),
        });
        assert_eq!(order.after, ["op-0", "op-1", "op-2"], "the finish stays behind its rough: {order:?}");
        assert!(order.refused.is_none(), "and nothing was in anything's way");
        assert_eq!(order.changes_after, 2, "the pair is worth a change, and it is taken");
    }

    #[test]
    fn a_pair_whose_rough_cannot_move_does_not_move_either() {
        // On a job that already holds the rough, the finish is not free to be grouped on its own:
        // the pair's place is the program's.
        let mut rows = rows(&[3, 1, 3, 1]);
        rows[1].after = Some(0);
        let movable = [false, true, true, true];
        let near = square(6.0);
        let far = square_at(30.0, 0.0, 6.0);
        let order = sequence_with(
            &rows,
            [100.0, 100.0, 20.0],
            |stock, i| {
                if i == 0 {
                    stock.cut_region(&near, 8.0)
                } else if i == 1 {
                    stock.cut_region(&near, 8.0)
                } else {
                    stock.cut_region(&far, 4.0)
                }
            },
            &movable,
        );
        assert_eq!(order.after[..2], ["op-0", "op-1"], "the pair stays where the program has it: {order:?}");
    }

    #[test]
    fn the_count_is_a_change_for_every_row_that_is_not_the_row_befores_cutter() {
        assert_eq!(tool_changes([3, 2, 1, 3, 1, 3]), 5);
        assert_eq!(tool_changes([1, 1, 2, 3, 3, 3]), 2);
        assert_eq!(tool_changes([7]), 0);
        assert_eq!(tool_changes([]), 0);
    }

    /// The cap job's shape in miniature: the release cut runs on the same cutter as the pockets and
    /// the wall pass, and it was planned **before** the lettering — so grouping by cutter alone
    /// carries it into that cutter's block and the part is parted before the letters are cut. The
    /// release rule lifts it out of the stream and puts it last (at the cost of one tool change
    /// back, which is the trade an operator makes when he says "the parting cut is last").
    #[test]
    fn the_release_cut_runs_last_even_when_grouping_would_hoist_it() {
        // op-0 pocket (T1), op-1 wall (T1), op-2 OUTLINE (T1), op-3/4 letters (T5).
        let mut rows = rows(&[1, 1, 1, 5, 5]);
        rows[2].release = true;
        let order = sequence(&rows, [100.0, 100.0, 20.0], |stock, i| {
            stock.cut_region(&square_at(-30.0 + 15.0 * i as f64, 0.0, 8.0), 1.0 + i as f64);
        });
        assert!(order.refused.is_none(), "nothing was in anything's way: {order:?}");
        assert_eq!(order.after, ["op-0", "op-1", "op-3", "op-4", "op-2"], "the release cut runs after the lettering, not before it: {order:?}");
        assert_eq!(order.changes_before, 1, "as planned: T1 then T5");
        assert_eq!(order.changes_after, 2, "and the release cut costs one change back — deliberately");
        assert_eq_count(&rows, &order);
    }

    /// The order the operator kept: every cutter in one block **and** the release cut last. Grouping
    /// has nothing to offer, so the pass must leave it alone — this is the trace that says a re-plan
    /// cannot lose the order the hand edit bought.
    #[test]
    fn an_order_that_already_ends_with_the_release_cut_is_left_alone() {
        let mut rows = rows(&[1, 1, 5, 5, 1]);
        rows[4].release = true;
        let order = sequence(&rows, [100.0, 100.0, 20.0], |stock, i| {
            stock.cut_region(&square_at(-30.0 + 15.0 * i as f64, 0.0, 8.0), 1.0 + i as f64);
        });
        assert!(!order.moved, "nothing to move: {:?}", order.after);
        assert_eq!(order.after, ["op-0", "op-1", "op-2", "op-3", "op-4"]);
        assert_eq!(order.changes_before, 2);
        assert_eq!(order.changes_after, 2);
    }

    /// What the operation the program holds has to say for itself to be the release cut: an outside
    /// contour that reaches the blank's underside, or one that leaves holding tabs.
    #[test]
    fn release_cut_reads_the_operation_the_program_holds() {
        // The cap's outline: outside, tabbed, and to the blank's underside.
        assert!(release_cut("contour", Some("outside"), Some(9.525), true, 9.525));
        // Through, with no tabs named: still the cut that severs the part.
        assert!(release_cut("contour", Some("outside"), Some(9.525), false, 9.525));
        // A skin left under the loop, held on its tabs: still the release.
        assert!(release_cut("contour", None, Some(9.0), true, 9.525));
        // A shallow outside contour that leaves no tabs is a trim, not a release.
        assert!(!release_cut("contour", Some("outside"), Some(3.0), false, 9.525));
        // An inside contour cannot release anything.
        assert!(!release_cut("contour", Some("inside"), Some(9.525), true, 9.525));
        // No other operation is the parting cut, however deep it goes.
        assert!(!release_cut("pocket", Some("outside"), Some(9.525), false, 9.525));
    }
}
