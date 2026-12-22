//! **Rest machining**: the region an operation derives from what the tool before it left.
//!
//! Every other operation in this workspace is planned from the blank or from the part. A rest pass
//! is planned from the **stock** — from the material still standing where the previous cutter could
//! not reach — which is a different question and the only one that answers "what did the Ø6 leave
//! for the Ø3 to finish".
//!
//! ## What the region is
//!
//! The arithmetic is a morphological difference over the stock model, not a second kernel:
//!
//! 1. `source` — where the reference pass was meant to clear (its own region, less any wall
//!    allowance it was asked to leave standing).
//! 2. `reach` — `erode(source, R_ref).inflate(R_ref)` with `R_ref` the reference cutter's radius.
//!    A disc of radius `R_ref` can be placed anywhere inside that set, so every cell of it is
//!    material the reference **could** have taken: its centre could stand there and its flank sweep
//!    the cell. This is the morphological opening, and it is why a square pocket's corners fall
//!    outside it — no Ø6 disc fits into a corner of a Ø6-radius bound.
//! 3. `rest` — the cells of `source` with material standing above the reference's floor, minus
//!    `reach`. That is the material no path with the reference cutter could have cut.
//!
//! The stock it reads is the **in-process** one: [`StockModel`] swept by each earlier operation's
//! real toolpath ([`StockModel::cut_operation`]), not the idealised region a plan advances its
//! model with. A pocket row claims its whole region cleared, which is exactly the claim a rest pass
//! exists to check; the swept reading shows the corner the disc never entered.
//!
//! ## `Ignore stock less than`
//!
//! A rest pass that chases every feather generates thousands of moves over slivers thinner than the
//! cutter can cut cleanly — the detail that separates a usable rest op from a demo. Two measures
//! are applied, both reported separately so the number does visible work:
//!
//! * **thickness** — material standing less than `ignore_below` mm above the floor is left alone;
//! * **width** — the leftover is *opened* by a disc of `ignore_below / 2`, so a rest region narrower
//!   than `ignore_below` disappears entirely. In a 2.5-D pocket the leftover's thickness is the
//!   level's own depth, so the width is what separates a corner worth chasing from a feather worth
//!   leaving.
//!
//! Both are ignored **on purpose** and counted, because the operator's question is "why is this
//! corner not in the program", and "it is 0.4 mm wide and you asked me to ignore under 0.5" is an
//! answer.
//!
//! ## The shape it cuts
//!
//! A rest region is not one shape, and planning it as one is the defect this module's second shape
//! exists to remove. The leftover falls into separate pieces, and each is finished at **its own
//! scale** — one level, the leftover's own height — in whichever of two shapes its width allows:
//!
//! * **rings**, for a piece wider than the cutter: a site grown until `site ⊖ r` is non-empty (a
//!   square corner needs about `√2 r` of growth once the part past the pocket wall is clipped away)
//!   and cleared the way any pocket is;
//! * **a pencil stroke**, for a piece *narrower* than the cutter: the stretch of the pocket's own
//!   wall offset — `erode(source, r)` — that stands within `r` of the piece. That locus is where the
//!   cutter's flank touches the corner, so walking it cuts the corner along its length, which is
//!   what an operator does by hand. The alternative is what the pocket planner can offer for a
//!   1.24 mm lens: a ring a fraction of a millimetre round the corner, five levels of it, entered
//!   by descending into the column — a burned tip, and on a harder material a snapped Ø3.175.
//!
//! [`Rest::plan`] says which shape the row was planned in, [`Engagement::descents`] counts the
//! descents the program makes, and [`Engagement::descent_mm3`] reports the material they take on
//! the way down — so "4 descents, none of them cutting" and "20 descents, 7.5 mm³ between them" are
//! both facts the operator reads before pressing start rather than after.

use cam_core::geom::{Bounds, P2};
use cam_core::region::Region;
use cam_core::surface::HeightMap;

use crate::cmd::cam_field::Tip;
use crate::cmd::cam_stock::{StockModel, GONE_MM};

/// Where a rest pass reads its leftover from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RestSource {
    /// The operation immediately before this one in the run order: the cutter whose work this
    /// pass finishes, and the region it was asked to clear.
    Previous,
    /// **Everything the rows ahead of this one were asked to clear**, unioned: every cutter's
    /// leftover at once, judged against one named reference tool's reach.
    ///
    /// Not the whole face. The face includes the part's own top surface, which stands millimetres
    /// above a pocket's floor and is the part rather than rest; a pass that searched all of it would
    /// report the job's own unmachined top as material to remove.
    Stock,
}

impl RestSource {
    /// The word the row prints and the document stores.
    pub fn word(self) -> &'static str {
        match self {
            RestSource::Previous => "previous",
            RestSource::Stock => "stock",
        }
    }

    /// Read the word a caller gave, or refuse it by name.
    pub fn of_word(word: &str) -> Option<Self> {
        match word.trim().to_ascii_lowercase().as_str() {
            "" | "previous" | "previous_operation" | "previous-operation" => Some(RestSource::Previous),
            "stock" | "in_process_stock" | "in-process-stock" | "setup" => Some(RestSource::Stock),
            _ => None,
        }
    }
}

/// **How a rest pass takes what is left**: the two shapes a leftover can be finished in.
///
/// A leftover wider than the cutter holds a ring, and the pass clears it the way any pocket does.
/// A leftover *narrower* than the cutter does not: no disc fits inside it, so every ring the
/// planner can put there is a loop of a fraction of a millimetre around the corner, entered by
/// descending into the corner itself — which burns the cutter's tip and, on a harder material, is
/// the move that snaps it. That case is a stroke along the corner's own wall offset instead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RestPlan {
    /// Every leftover is wide enough to hold a ring: the pass is rings over a grown site.
    Rings,
    /// Every leftover is thinner than the cutter: the pass is one stroke per corner.
    Pencil,
    /// Both — rings where they fit, strokes where they do not.
    Both,
}

impl RestPlan {
    /// The word the row prints for it.
    pub fn word(self) -> &'static str {
        match self {
            RestPlan::Rings => "rings",
            RestPlan::Pencil => "pencil",
            RestPlan::Both => "pencil-and-rings",
        }
    }
}

/// **One pencil stroke**: the polyline a rest pass feeds along to finish a leftover too thin for
/// its cutter to stand in.
///
/// It is the polyline of the source's own wall offset — `inflate(erode(source, r), r)`'s boundary —
/// cut to the part of it within `r` of the leftover. That is the locus from which the cutter's
/// flank reaches the corner while its centre stays on floor the reference opened: the move an
/// operator makes with a hand on the pendant, instead of a plunge.
#[derive(Clone, Debug)]
pub struct Stroke {
    /// Cutter-centre positions in the stock frame, open. `pts[0]` is the end the pass **descends
    /// on** — the end standing clear of the leftover — and the last point is where it lifts.
    pub pts: Vec<P2>,
    /// Its length, mm.
    pub length_mm: f64,
    /// Which leftover it finishes, as an index into the pass's own places.
    pub place: usize,
}

/// What one rest pass decided, and the numbers behind the decision.
#[derive(Clone, Debug)]
pub struct Rest {
    /// The area the pass will cut, in the stock frame: the leftover itself.
    pub region: Region,
    /// **The region the pass must stay inside**: the area the reference cutter was asked to clear.
    ///
    /// The site the planner is given is grown past the leftover so its rings exist at all, but the
    /// passed *pocket* is that source region — the pass may stand anywhere on floor the reference
    /// opened, and nowhere else. This is the region `cam.toolpath.add` holds the planned path to,
    /// and reading it from here is what keeps a corner's growth from being read as a licence to
    /// wander: every point of the path is still inside the pocket the operator drew.
    pub limit: Region,
    /// **The area the pass is given**: the leftover grown by the pass's own cutter radius, clipped
    /// back to the source region.
    ///
    /// A cutter clears nothing without standing beside it: the centre of a Ø3.175 cutter must be
    /// 1.5875 mm from the corner it is squaring, which is already open floor. Handing the planner
    /// the lens itself would ask it to fit a 3.175 mm disc inside a 1.24 mm gap — a refusal, not a
    /// path. Growing it by the radius and clipping to the pocket's own region gives the planner the
    /// smallest area whose sweep covers the lens, and keeps every move inside the pocket.
    pub cut_region: Region,
    /// The floor it cuts to, mm below the top of the stock.
    pub floor: f64,
    /// **The surface the leftover stands at**, mm in the stock frame: the highest material inside
    /// the rest region as the swept stock reads it. A corner the first rough missed stands at the
    /// blank's top ($0$); a corner a level's pocket missed stands at that level's own surface. The
    /// planner starts its cut here, so the first level it takes is the material that is really there.
    pub surface: f64,
    /// Where the leftover was read from.
    pub source: RestSource,
    /// The reference cutter, in the row's own words: `T3 (Ø6.00 mm)`.
    pub reference: String,
    /// The area of the source region, mm².
    pub source_area: f64,
    /// Material standing above the floor inside the source region, mm² ("area to remove").
    pub remove_area: f32,
    /// Of that, what the reference cutter's own disc could reach, mm²: material it left standing
    /// where it *could* have cut. That is its stepover or its depth, not rest, and the row says so
    /// rather than quietly cutting it again.
    pub reach_area: f32,
    /// What this pass will cut, mm².
    pub cut_area: f32,
    /// Left alone because it stands less than the threshold above the floor, mm².
    pub thin_area: f32,
    /// Left alone because the leftover there is narrower than the threshold, mm².
    pub narrow_area: f32,
    /// **The area of the leftover this pass's own cutter can stand over**, mm²: what a round
    /// cutter of this size can actually square. The rest of the leftover is the cutter's own
    /// corner, not a miss.
    pub square_area: f32,
    /// **The area that lies in corners narrower than this pass's own cutter can reach**, mm².
    ///
    /// No path with this cutter can take it — a round tool cannot square a corner — so it is the
    /// material `cam.verify` will still show standing after the pass, and saying so up front is the
    /// difference between a program that is finished and one that looks unfinished.
    pub corner_area: f32,
    /// What the planned path really does against this stock: how much of its feeding cuts the
    /// leftover and how much runs over floor an earlier pass already opened. Filled in by the
    /// planner once the path exists; zero before then.
    pub engagement: Engagement,
    /// The stock these numbers were read from: the in-process one, swept by every operation ahead.
    ///
    /// The planner measures the path it plans against **this** model and not the idealised one the
    /// sequence advances its own stock with. A pocket row claims its whole region cleared, which
    /// reads every corner as open floor — and would have a rest pass report that it cuts nothing at
    /// all, which is the opposite of what it does.
    pub model: StockModel,
    /// The diameter of the cutter this pass runs with, mm: the number the row quotes when it says
    /// which corners it cannot square.
    pub cutter_diameter: f64,
    /// The threshold the two above were judged against, mm.
    pub threshold: f64,
    /// **How wide the leftover is at its widest**, mm: twice the largest disc that fits inside one
    /// of its pieces. A passage narrower than the cutter that has to cut it is the one case where
    /// the honest answer is a refusal rather than a path, and this is the caliper reading that says
    /// so — the number the operator can check against the part in his hand.
    pub widest_mm: f32,
    /// The cutter this row runs with, in its own words: `T1 (Ø6.00 mm)`. Filled in by
    /// [`derive`] from the job's rack, and quoted by a refusal that has to name a tool.
    pub cutter_word: String,
    /// **The narrowest cutter the job mounts**, slot and diameter, when one is mounted. The number
    /// that decides whether a passage too tight for this row can be cut at all by anything in the
    /// rack.
    pub narrowest_mounted: Option<(i64, f64)>,
    /// The places the region falls into: how many separate leftovers the pass chases.
    pub blobs: usize,
    /// **Where the pass descends**, when open floor beside the leftover was found to descend on: a
    /// point of the site standing on material an earlier cut already removed. The plan plunges
    /// there and takes the corner from the open side, which is how a corner is finished by hand.
    pub entry: Option<P2>,
    /// **The strokes this pass feeds along**, one per leftover thinner than the cutter: a pencil
    /// pass along each corner's own wall offset. Empty when every leftover is wide enough for a
    /// ring — and that is the case a pocket site cannot plan at all, because the ring it would
    /// need is a fraction of a millimetre around the corner.
    pub strokes: Vec<Stroke>,
    /// **The site the ring branch is planned over**: the leftovers that can hold a ring, grown
    /// until one fits and clipped back to the source. `None` when no leftover is wide enough.
    pub rings_site: Option<Region>,
    /// Where the ring branch descends: open floor beside `rings_site`.
    pub rings_entry: Option<P2>,
    /// Which of the two — or both — this pass is.
    pub plan: RestPlan,
    /// The sentence the row, the note and the setup sheet print: what was measured, what is being
    /// cut, and what was ignored and why.
    pub words: String,
}

impl Rest {
    /// Whether there is nothing left worth cutting — the case a rest pass must report plainly
    /// instead of emitting an empty program.
    pub fn empty(&self) -> bool {
        self.cut_area < 1e-6 || self.region.is_empty()
    }

    /// **The refusal a leftover no mounted cutter can enter deserves**, in the operator's terms —
    /// what the material measures, the cutter this row runs, and the smallest one the job mounts.
    ///
    /// `None` when the leftover is wide enough for this row's own cutter: then a planning failure is
    /// about something else (the entry, the reach) and this sentence would be a guess.
    pub fn narrow_passage(&self) -> Option<String> {
        let across = f64::from(self.widest_mm);
        if across <= 1e-6 || self.cutter_diameter <= 1e-9 || across + 1e-6 >= self.cutter_diameter {
            return None;
        }
        let narrowest = match self.narrowest_mounted {
            Some((slot, d)) => format!("the narrowest cutter this job mounts is T{slot} (Ø{d:.2} mm)"),
            None => "this job mounts no cutter at all".to_string(),
        };
        Some(format!(
            "the material this pass would chase is {across:.2} mm across at its widest, and the row runs {} — {narrowest} — so no disc of it fits in \
             the passage. It is a rib, not a corner: mount a cutter of Ø{across:.2} mm or smaller for this row, or cut the passage out with a `trace`. \
             Leaving it standing is the spike this pass exists to take down",
            self.cutter_word
        ))
    }

    /// **The sentence a rest pass with nothing to do gives**, naming what it looked at and why the
    /// program is empty. Never an empty program: an operation that cuts nothing is a row the
    /// operator cannot tell from a mistake.
    pub fn nothing_left(&self) -> String {
        if self.remove_area < 1e-6 {
            return format!(
                "there is nothing left to cut: the {} left no material standing above z = {:.2} mm anywhere in the region this pass was pointed at \
                 ({} mm² searched), so a rest operation there would be an empty program",
                self.reference,
                -self.floor,
                self.source_area
            );
        }
        if let Some(narrow) = self.narrow_passage() {
            return format!(
                "there is nothing left this pass can cut: {:.2} mm² of material does stand above z = {:.2} mm, and {narrow}",
                self.remove_area, -self.floor
            );
        }
        format!(
            "there is nothing left worth cutting: {:.2} mm² of material does stand above z = {:.2} mm, but none of it survives the {:.2} mm threshold — \
             {:.2} mm² stands thinner than that above the floor and {:.2} mm² is a feather narrower than it — so the pass would chase slivers thinner than \
             the cutter can cut cleanly. Lower `ignore_below`, or cut this corner with the {} itself",
            self.remove_area, -self.floor, self.threshold, self.thin_area, self.narrow_area, self.reference
        )
    }
}

pub(crate) fn rest_stock<'a>(
    job: &crate::cmd::cam::CamJob,
    setup: u8,
    live: Option<&'a StockModel>,
) -> std::result::Result<std::borrow::Cow<'a, StockModel>, String> {
    use std::borrow::Cow;
    if job.is_rotary() {
        return live.map(Cow::Borrowed).ok_or_else(|| "rotary rest machining needs carried in-process stock".to_string());
    }
    Ok(Cow::Owned(in_process_stock(job, setup, &starting_stock(job, setup)?)))
}

/// **The stock a setup starts from, swept the way a rest pass has to read it.**
///
/// Setup a starts on the blank. A later setup starts on the block the setup before it left,
/// turned over by the flip — the same block the setup sheet calls "setup a's cut stock", read from
/// the face this setup cuts. [`crate::cmd::cam::start_stock`] builds that picture from each row's
/// *target*; this one sweeps the planned *moves*, because a rest pass asks what the cutter really
/// left, and the corner a disc could not enter is inside the target and outside the sweep.
///
/// A rotary setup must use the projected in-process stock from the job rebuild.
///
/// `Err` when the block cannot be carried at all (a third setup, or a placement that is not a
/// flip). Falling back to the blank would cut air where the far side took the material and ram it
/// where the far side left more than the blank, and both look like a working program.
pub(crate) fn starting_stock(job: &crate::cmd::cam::CamJob, setup: u8) -> std::result::Result<StockModel, String> {
    if job.is_rotary() {
        return Err("rotary rest machining needs carried in-process stock".into());
    }
    if setup == 0 {
        return Ok(StockModel::blank_of(job, job.setup.index_of(usize::from(setup))));
    }
    let mut stock = StockModel::blank_of(job, job.setup.index_of(0));
    for index in 0..usize::from(setup) {
        let mut swept = stock.clone();
        for operation in &job.operations {
            let spec = job.setup.operations.iter().find(|s| s.id == operation.id);
            if spec.is_none_or(|s| usize::from(s.setup) != index) {
                continue;
            }
            let Some(place) = job.placement.get(&operation.id) else { continue };
            let Some(tool) = job.tool_for(Some(place.tool)) else { continue };
            if spec.is_some_and(|s| !s.member_faces.is_empty()) {
                crate::cmd::cam_plan::take_swept(&mut swept, &operation.segments, tool.tool.diameter, Tip::of(&tool.tool), Some(&place.planned));
            } else {
                swept.cut_operation(&operation.segments, tool.tool.diameter / 2.0, Tip::of(&tool.tool));
            }
        }
        let next = u8::try_from(index + 1).unwrap_or(u8::MAX);
        let name = char::from(b'a' + next.min(25));
        let before = char::from(b'a' + (index.min(25) as u8));
        stock = StockModel::carried_from(&swept, &job.frame, job.stock.size[2], job.setup.placement(usize::from(next)).mirrors_y(), next)
            .ok_or_else(|| {
                format!(
                    "a rest pass here is planned against the stock setup {before} leaves, turned over for setup {name}, and that block cannot be \
                     read: a height map holds one face of one block, so a second flip (a third setup) has no stock model to plan against. Cut the \
                     rest on setup {before}, or start setup {name} from its own blank"
                )
            })?;
    }
    Ok(stock)
}

/// **What the sequence leaves**: the stock swept by every operation ahead of this one, in program
/// order, with each operation's own cutter.
///
/// This is [`StockModel`] used honestly. A plan advances its model by each row's *target* — a
/// pocket clears its region — which is the right reading for "what surface does the next cut start
/// from" and the wrong one for "what did this cutter actually leave": the corner a Ø6 disc could not
/// enter is inside the region and outside the sweep. Sweeping the planned moves is what the
/// simulator and `cam.verify` do, so a rest pass derived here and checked there are one reading.
pub fn in_process_stock(job: &crate::cmd::cam::CamJob, setup: u8, blank: &StockModel) -> StockModel {
    swept_prefix(job, setup, blank, &job.setup.operations)
}

pub(crate) fn swept_prefix(job: &crate::cmd::cam::CamJob, setup: u8, blank: &StockModel, specs: &[solidcraft_doc::cam::CamOperation]) -> StockModel {
    let mut stock = blank.clone();
    for operation in &job.operations {
        let built = specs.iter().find(|s| s.id == operation.id);
        if built.is_none_or(|s| s.setup != setup) {
            continue;
        }
        let Some(place) = job.placement.get(&operation.id) else { continue };
        let Some(tool) = job.tool_for(Some(place.tool)) else { continue };
        let radius = tool.tool.diameter / 2.0;
        let tip = Tip::of(&tool.tool);
        if built.is_some_and(|s| !s.member_faces.is_empty()) {
            crate::cmd::cam_plan::take_swept(&mut stock, &operation.segments, tool.tool.diameter, tip, Some(&place.planned));
        } else {
            stock.cut_operation(&operation.segments, radius, tip);
        }
    }
    stock
}

/// **The rest region**, and everything the decision was made from.
///
/// `source` is where the reference pass was meant to clear, in the stock frame; `ref_radius` the
/// reference cutter's radius, mm; `floor` the depth it cut to, mm below the top; `threshold` the
/// `ignore_below` number, mm.
pub fn rest_of(
    stock: &StockModel,
    source: &Region,
    ref_radius: f64,
    floor: f64,
    threshold: f64,
    reference: &str,
    source_kind: RestSource,
    tool_radius: f64,
) -> Rest {
    rest_of_in(stock, source, source, source, ref_radius, floor, threshold, reference, source_kind, tool_radius)
}

/// Like [`rest_of`], but distinguishes the material to finish (`target`, e.g. a level's own kept
/// face) from the safe room the reference cutter swept (`ref_room`, which may include open-edge
/// overhangs into deeper pockets) and the safe room this cutter may stand in (`tool_room`).
#[allow(clippy::too_many_arguments)]
pub fn rest_of_in(
    stock: &StockModel,
    target: &Region,
    ref_room: &Region,
    tool_room: &Region,
    ref_radius: f64,
    floor: f64,
    threshold: f64,
    reference: &str,
    source_kind: RestSource,
    tool_radius: f64,
) -> Rest {
    let source = target;
    let f = stock.field();
    let [cw, ch] = f.cell_size();
    let cell_area = cw * ch;
    let source_area = source.area().abs();
    // **What a disc of the reference cutter's radius could reach**: the opening of `ref_room`.
    // Placing the disc anywhere inside `erode(ref_room, R)` and sweeping it covers exactly
    // `inflate(erode(ref_room, R), R)` — every cell some path with this cutter could have taken.
    let reach = if ref_radius > 1e-9 && !ref_room.is_empty() {
        ref_room.erode(ref_radius).inflate(ref_radius)
    } else {
        ref_room.clone()
    };
    let mut mask = vec![false; f.nx * f.ny];
    let (mut remove, mut reached, mut thin) = (0.0_f64, 0.0_f64, 0.0_f64);
    for j in 0..f.ny {
        for i in 0..f.nx {
            let [x, y] = f.cell_centre(i, j);
            let at = P2::new(x, y);
            if !source.contains(at) {
                continue;
            }
            // **What really stands there.** A carried stock's column can end above the floor — a
            // hole the far side took through holds nothing — and reading the depth alone would send
            // this pass chasing the hole.
            let standing = stock.standing_above(j * f.nx + i, floor);
            if standing <= GONE_MM {
                continue;
            }
            remove += cell_area;
            if reach.contains(at) {
                reached += cell_area;
                continue;
            }
            if standing < threshold {
                thin += cell_area;
                continue;
            }
            mask[j * f.nx + i] = true;
        }
    }
    // **The width threshold**: opening the leftover by a disc of half the threshold drops every
    // feather narrower than it, and keeps every blob that is wider.
    let (mask, narrow) = if threshold > 1e-9 {
        thin_out(&mask, f, threshold / 2.0, cell_area)
    } else {
        (mask, 0.0)
    };
    let rings = outline(&mask, f);
    let region = if rings.is_empty() { Region::empty() } else { Region::new(rings) };
    let cut_area = region.area().abs();
    let blobs = region.loops().len();
    // **What this pass's own cutter can stand over.** The opening of the source by the cutter's
    // radius: every cell a disc of this size can reach from open floor. A square pocket's corner is
    // outside it for any round cutter, so what remains of the leftover there is the cutter's own
    // corner — the material `cam.verify` will still show standing, said before the pass is posted.
    let tool_reach = if tool_radius > 1e-9 && !tool_room.is_empty() {
        tool_room.erode(tool_radius).inflate(tool_radius)
    } else {
        tool_room.clone()
    };
    // **The corner this cutter cannot square**, by region arithmetic rather than by counting grid
    // cells: the leftover less the opening of the source at this cutter's radius. Counting cells
    // would read the lens off a 0.5 mm grid, and a 1.2 mm-wide corner is two cells — which reported
    // 1.00 mm² where the geometry says 2.16 mm², and made the row's promise about what the
    // simulation would still show three percent of the truth instead of ninety.
    let (square_area, corner_area) = match region.difference(&tool_reach) {
        Ok(corner) => {
            let corner_area = corner.area().abs();
            (cut_area - corner_area, corner_area)
        }
        Err(_) => (cut_area, 0.0),
    };
    // **One decision per place, at the leftover's own scale.**
    //
    // The leftover falls into separate pieces, and each is finished by whichever of the two shapes
    // its own width allows — not by the whole pass committing to one. A piece wider than the cutter
    // holds a ring and is cleared the way any pocket is; a piece *narrower* than the cutter holds
    // no disc at all, so the site the ring planner needs has to be grown until a ring exists, and
    // the ring it then finds is a fraction of a millimetre around the corner, entered by plunging
    // into the column itself. That piece is finished by a stroke along its own wall offset instead.
    let places = leftover_places(&mask, f);
    let mut strokes: Vec<Stroke> = Vec::new();
    let mut strands: Vec<Region> = Vec::new();
    let mut ringed: Vec<Vec<bool>> = Vec::new();
    // The locus this pass's cutter can stand on at all: the source's own wall offset. Every stroke
    // is a piece of its boundary, which is why the cutter never rubs the wall and never leaves the
    // pocket the operator drew.
    let centres = if tool_radius > 1e-9 && !tool_room.is_empty() { tool_room.erode(tool_radius) } else { tool_room.clone() };
    for (place, (cells, piece)) in places.iter().enumerate() {
        let thin = tool_radius > 1e-9 && piece.erode(tool_radius).is_empty();
        if thin {
            let beside = pencil_strokes(&centres, piece, tool_radius, stock, floor, f, place);
            if !beside.is_empty() {
                // The site the row reports for a stroke is the stretch of wall offset it was cut
                // from, grown by the cutter — the area whose sweep covers the corner. It is a few
                // square millimetres, not the `4 r` halo a ring needs to exist at all.
                strands.push(clip(&centres, &piece.inflate(tool_radius + STROKE_SLACK_MM)));
                strokes.extend(beside);
                continue;
            }
            // No stroke could be drawn — the wall offset does not pass within the cutter's radius
            // of this piece. It is handed to the ring branch rather than dropped, and the row
            // counts it there.
        }
        ringed.push(cells.clone());
    }
    // **The site the ring branch is planned over**: the pieces that can hold a ring, grown until
    // the planner can put one in, and clipped back to the region the reference was clearing.
    //
    // The growth is not a constant. The planner cuts rings inside `site ⊖ r`, so the site has to
    // hold a disc of the cutter's radius — and the part of the growth that lies past the pocket
    // wall is clipped away, which at a square corner leaves a quarter disc whose inscribed radius
    // is `0.707 × growth`. A corner lens therefore needs about `√2 r` of growth before a ring
    // exists, and a sharper corner needs more. Growing until the erosion is non-empty finds that
    // number from the geometry instead of guessing, and it keeps the site as small as the planner
    // allows: every extra millimetre of site is floor this pass would cut for no reason.
    //
    // It is asked only of the pieces that need it. A pass whose leftover is nothing but corners
    // grows nothing at all, which is the whole of the defect this shape exists to remove.
    let rings_site = if ringed.is_empty() {
        None
    } else {
        let mut thick = vec![false; f.nx * f.ny];
        for cells in &ringed {
            for (i, on) in cells.iter().enumerate() {
                thick[i] = thick[i] || *on;
            }
        }
        let traced = outline(&thick, f);
        if traced.is_empty() {
            None
        } else {
            Some(grown_site(&Region::new(traced), tool_room, tool_radius))
        }
    };
    // **The area the pass is given**: the strokes' own stretches of wall offset, and the ring
    // site where there is one. This is what the row's site box draws and what `cam.toolpath.add`
    // holds the path to.
    let mut cut_region = Region::empty();
    for s in &strands {
        if let Ok(u) = cut_region.union(s) {
            cut_region = u;
        }
    }
    if let Some(site) = &rings_site {
        if let Ok(u) = cut_region.union(site) {
            cut_region = u;
        }
    }
    if cut_region.is_empty() {
        cut_region = region.clone();
    }
    let plan = match (strokes.is_empty(), rings_site.is_none()) {
        (true, _) => RestPlan::Rings,
        (false, true) => RestPlan::Pencil,
        (false, false) => RestPlan::Both,
    };
    let mut rest = Rest {
        region,
        limit: tool_room.clone(),
        cut_region,
        floor,
        surface: 0.0,
        source: source_kind,
        reference: reference.to_string(),
        source_area,
        remove_area: remove as f32,
        reach_area: reached as f32,
        cut_area: cut_area as f32,
        thin_area: thin as f32,
        narrow_area: narrow as f32,
        square_area: square_area as f32,
        corner_area: corner_area as f32,
        widest_mm: widest_leftover(&mask, f) as f32,
        cutter_word: String::new(),
        narrowest_mounted: None,
        engagement: Engagement::default(),
        model: stock.clone(),
        cutter_diameter: tool_radius * 2.0,
        threshold,
        blobs,
        entry: None,
        strokes,
        rings_site,
        rings_entry: None,
        plan,
        words: String::new(),
    };
    // **The surface the leftover stands at**, read from the same swept stock the region came from —
    // not from the plan's idealised model, which says the pocket's floor is everywhere.
    rest.surface = stock.highest_surface_in(&rest.region);
    // **Find the ground the ring branch descends on.**
    //
    // A ring needs a disc of the cutter's radius inside the site, but the *entry* is not a ring: the
    // plunge is checked against the region the reference was clearing, so open floor beside the
    // leftover is enough — and on a corner that is the only thing there is. Without this the
    // planner enters at the site's widest point, which is the leftover itself, and refuses with "no
    // viable entry" for a corner it can perfectly well cut.
    if tool_radius > 1e-9 {
        if let Some(site) = &rest.rings_site {
            rest.rings_entry = open_floor_beside(&rest, tool_room, site, tool_radius);
        }
    }
    // A stroke's own entry is its first point, so it needs no separate search; the pass's `entry`
    // is kept for the row and for a caller that asks where the cutter goes down.
    rest.entry = rest.rings_entry.or_else(|| rest.strokes.first().map(|s| s.pts[0]));
    rest.words = rest.decided_words();
    rest
}

/// The largest sliver kept as a stroke, mm: a run of the wall offset shorter than this is a
/// rounding artefact of the offset, not a corner.
const MIN_STROKE_MM: f64 = 0.5;

/// How far past the cutter's radius a stroke is allowed to stand from the leftover, mm: the wall
/// offset meets the leftover's own neighbourhood at exactly `r`, so a stroke clipped at exactly `r`
/// would be a measure-zero tangency on a discretised polygon. A twentieth of a millimetre is
/// enough to get a continuous run out of it and small enough to stay inside the corner.
const STROKE_SLACK_MM: f64 = 0.05;

/// **The strokes that finish one leftover**, one per run of the source's wall offset that passes
/// within the cutter's radius of it.
///
/// The wall offset is `erode(source, r)`: the set of centres whose disc stays inside the pocket.
/// Its boundary beside a corner is the L the cutter walks — down one wall, through the corner, out
/// along the other — and the piece of it that stands within `r` of the leftover is exactly the
/// piece from which the cutter's flank reaches the corner. Every stroke in this pass is that piece,
/// which is why the descent at its far end is on floor the reference opened.
fn pencil_strokes(
    centres: &Region,
    leftover: &Region,
    radius: f64,
    stock: &StockModel,
    floor: f64,
    f: &crate::cmd::cam_field::Field,
    place: usize,
) -> Vec<Stroke> {
    if centres.is_empty() || radius <= 1e-9 {
        return Vec::new();
    }
    let near = leftover.inflate(radius + STROKE_SLACK_MM);
    // The offset's loops arrive as the corners of a polygon, so a corner lens would find no run at
    // all: the only vertex beside it is the pocket corner. Densify to the length over which the
    // question "is this within r of the leftover" has an answer.
    let [cw, ch] = f.cell_size();
    let step = (cw.min(ch) * 0.5).clamp(0.05, 0.25);
    let mut out = Vec::new();
    for loop_points in centres.loops() {
        let dense = densify(loop_points, step);
        for mut run in runs_inside(&dense, &near) {
            if run.len() < 2 {
                continue;
            }
            // Drop the rounding duplicates a clipped run carries, and re-measure after it: the
            // length is what the row reports as the cut it lays along the corner.
            run.dedup_by(|a, b| a.dist(*b) <= 1e-6);
            let length: f64 = run.windows(2).map(|w| w[0].dist(w[1])).sum();
            if length < MIN_STROKE_MM {
                continue;
            }
            // **Descend at the end that is clearest of the leftover.** Both ends of the L are
            // tangent to the corner it is about to cut, but one of them can still stand in a
            // feather; the end with the least material under the disc is the one to go down on.
            let first = disc_material(stock, run[0], radius, floor);
            let last = disc_material(stock, *run.last().unwrap_or(&run[0]), radius, floor);
            if last < first {
                run.reverse();
            }
            out.push(Stroke { pts: run, length_mm: length, place });
        }
    }
    out
}

/// The open runs of a **point sequence** that lie inside a region — a polyline clipped by a region
/// along its own vertices, not a region intersected with a region.
///
/// This is the difference the pass needs: `centres ∩ near` as areas is the whole patch around the
/// corner, whose boundary is half cutting arc and half tangency; the *run of the wall offset* is
/// the line the cutter actually walks, and it is the line that finishes the corner.
fn runs_inside(pts: &[P2], inside: &Region) -> Vec<Vec<P2>> {
    let n = pts.len();
    if n == 0 {
        return Vec::new();
    }
    let within = |p: &P2| inside.contains(*p) || inside.clearance(*p) <= 1e-9;
    let mut runs: Vec<Vec<P2>> = Vec::new();
    // Start the walk just after a point that is outside, so no run wraps the loop's own seam.
    let start = (0..n).find(|&i| !within(&pts[i])).unwrap_or(0);
    let mut run: Vec<P2> = Vec::new();
    for k in 0..n {
        let p = pts[(start + k) % n];
        if within(&p) {
            run.push(p);
        } else if !run.is_empty() {
            runs.push(std::mem::take(&mut run));
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    runs
}

/// A closed loop resampled so no edge is longer than `step`, mm.
fn densify(loop_points: &[P2], step: f64) -> Vec<P2> {
    let n = loop_points.len();
    if n < 2 || step <= 1e-9 {
        return loop_points.to_vec();
    }
    let mut out = Vec::with_capacity(n * 4);
    for k in 0..n {
        let a = loop_points[k];
        let b = loop_points[(k + 1) % n];
        let d = a.dist(b);
        let pieces = ((d / step).ceil() as usize).max(1);
        for s in 0..pieces {
            #[allow(clippy::cast_precision_loss)]
            let t = s as f64 / pieces as f64;
            out.push(P2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t));
        }
    }
    out
}

/// **How wide a leftover is at its widest**, mm: twice the largest disc that fits inside one of
/// its pieces, found by opening its cell mask at a growing radius ([`thin_out`]).
///
/// Bisection rather than a distance transform because the answer is only wanted to a cell: the
/// mask is a picture of the leftover, and a reading inside half a cell of the caliper's is as good
/// as that picture can be. Zero when nothing is left to chase.
fn widest_leftover(mask: &[bool], f: &crate::cmd::cam_field::Field) -> f64 {
    if !mask.iter().any(|m| *m) {
        return 0.0;
    }
    let (mut lo, mut hi) = (0.0_f64, (f.width.max(f.height) / 2.0).max(0.5));
    for _ in 0..12 {
        let mid = 0.5 * (lo + hi);
        let (opened, _) = thin_out(mask, f, mid.max(1e-6), 1.0);
        if opened.iter().any(|m| *m) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    2.0 * lo
}

/// `a ∩ b`, as a region: `a` less what of it lies outside `b`.
fn clip(a: &Region, b: &Region) -> Region {
    match a.difference(b) {
        Ok(outside) => match a.difference(&outside) {
            Ok(inside) => inside,
            Err(_) => a.clone(),
        },
        Err(_) => a.clone(),
    }
}

/// **The leftover's separate pieces**, each as its own cell mask and the region traced from it.
///
/// A rest pass decides per piece, not per pass: a corner lens thinner than the cutter wants a
/// stroke, a wide leftover wants rings, and both can stand in one row. The pieces are the
/// connected cells of the leftover mask.
fn leftover_places(mask: &[bool], f: &crate::cmd::cam_field::Field) -> Vec<(Vec<bool>, Region)> {
    let (nx, ny) = (f.nx, f.ny);
    let mut seen = vec![false; mask.len()];
    let mut out = Vec::new();
    let mut stack: Vec<(usize, usize)> = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            if !mask[j * nx + i] || seen[j * nx + i] {
                continue;
            }
            let mut cells = vec![false; mask.len()];
            let mut any = false;
            stack.push((i, j));
            while let Some((x, y)) = stack.pop() {
                let k = y * nx + x;
                if seen[k] || !mask[k] {
                    continue;
                }
                seen[k] = true;
                cells[k] = true;
                any = true;
                if x > 0 {
                    stack.push((x - 1, y));
                }
                if x + 1 < nx {
                    stack.push((x + 1, y));
                }
                if y > 0 {
                    stack.push((x, y - 1));
                }
                if y + 1 < ny {
                    stack.push((x, y + 1));
                }
            }
            let traced = outline(&cells, f);
            if any && !traced.is_empty() {
                out.push((cells, Region::new(traced)));
            }
        }
    }
    out
}

/// **A leftover grown until the ring planner can put a ring in it**, clipped back to the region the
/// reference was clearing.
///
/// The growth is not a constant. The planner cuts rings inside `site ⊖ r`, so the site has to hold
/// a disc of the cutter's radius — and the part of the growth that lies past the pocket wall is
/// clipped away, which at a square corner leaves a quarter disc whose inscribed radius is
/// `0.707 × growth`. A corner lens therefore needs about `√2 r` of growth before a ring exists, and
/// a sharper corner needs more. Growing until the erosion is non-empty finds that number from the
/// geometry instead of guessing, and it keeps the site as small as the planner allows.
fn grown_site(region: &Region, source: &Region, tool_radius: f64) -> Region {
    let clipped = |grown: Region| match grown.difference(source).and_then(|outside| grown.difference(&outside)) {
        Ok(c) if !c.is_empty() => c,
        _ => grown,
    };
    if tool_radius <= 1e-9 || region.is_empty() {
        return region.clone();
    }
    let mut growth = tool_radius;
    let mut site = clipped(region.inflate(growth));
    while site.inflate(-tool_radius).is_empty() && growth < 4.0 * tool_radius {
        growth += 0.125;
        site = clipped(region.inflate(growth));
    }
    site
}

/// **The material a descent removes**, mm³: the area standing under the cutter's disc integrated
/// down the move, sampled every tenth of a millimetre of depth.
///
/// `from_z` is above `to_z` (both in the stock frame, so `to_z` is the deeper). A descent onto
/// floor an earlier pass opened integrates to nothing; a descent into a column integrates to the
/// column.
fn descent_volume(stock: &StockModel, at: P2, radius: f64, from_z: f64, to_z: f64) -> f64 {
    let drop = from_z - to_z;
    if drop <= 1e-9 {
        return 0.0;
    }
    const STEP_MM: f64 = 0.1;
    let n = ((drop / STEP_MM).ceil() as usize).max(1);
    let dz = drop / n as f64;
    let mut out = 0.0;
    for k in 0..n {
        let z = from_z - (k as f64 + 0.5) * dz;
        // The depth the cutter's tip stands at, in the field's own convention (positive below the
        // top): the material under the disc above that depth is what this slice takes.
        out += disc_material(stock, at, radius, -z) * dz;
    }
    out
}

/// **The program a pencil stroke is**: a rapid to its start over floor the reference opened, a
/// descent there, one feed along the corner at the pass's floor, and a lift back to safe Z.
///
/// One level, not a ladder: the leftover is a lens one pass deep, so its own height is the depth
/// range this cuts. The descent is at the stroke's first point, which [`pencil_strokes`] chose as
/// the end standing clear of the material — the plunge removes nothing and the flank does the work
/// along the corner, which is the move an operator makes with a hand on the pendant.
#[cfg(test)]
pub fn stroke_segments(
    settings: &cam_core::tool::Settings,
    surface: f64,
    floor: f64,
    strokes: &[Stroke],
) -> Result<Vec<cam_core::model::Segment>, cam_core::error::Error> {
    chain_strokes(settings, surface, floor, strokes, None, None)
}

pub(crate) fn chain_strokes(
    settings: &cam_core::tool::Settings,
    surface: f64,
    floor: f64,
    strokes: &[Stroke],
    corridor: Option<(&StockModel, f64, &Region)>,
    incoming: Option<P2>,
) -> Result<Vec<cam_core::model::Segment>, cam_core::error::Error> {
    let levels = cam_core::ops::z_levels_from(surface, -floor, settings.stepdown)?;
    // Isolated short strokes can finish all their levels in one visit.
    // Retrace the exact cleared polyline, then cut in the same direction
    // at the next depth. Do not fit arcs across those return vertices.
    let compact = levels.len() > 1 && corridor.is_some_and(|(_, r, _)| {
        strokes.iter().all(|s| s.pts.len() <= 6 && s.length_mm <= 6. * r)
    });
    let mut path = cam_core::emit::PathBuilder::new(*settings, -floor).with_arc_fitting(!compact);
    let inside = corridor.and_then(|(_, radius, limit)| limit.try_inflate(-radius - 0.005).ok());
    let strokes: Vec<_> = strokes.iter().filter(|s| !s.pts.is_empty()).collect();
    let starts: Vec<_> = strokes.iter().filter_map(|s| s.pts.first().copied()).collect();
    for passes in levels.chunks(if compact { levels.len().max(1) } else { 1 }) {
        let Some(&z) = passes.first() else { continue };
        for i in cam_core::order::nearest_neighbour_order(path.xy().or(incoming), &starts) {
            let Some(stroke) = strokes.get(i) else { continue };
            let Some(&first) = stroke.pts.first() else { continue };
            // The disc about the midpoint, expanded by half the link length,
            // encloses the entire swept capsule including both endpoints.
            let link = corridor.zip(path.position()).and_then(|((stock, radius, _), at)| {
                let length = at.xy().dist(first);
                if length > 6.0 * radius || (at.z - z).abs() > 1e-6 {
                    return None;
                }
                let mid = at.xy().lerp(first, 0.5);
                let top = stock.highest_surface_along(&[mid], radius + length / 2.0 + 0.01);
                // Below zero the whole cutter must also stay inside the
                // reference selection, even when the stock is already gone.
                let within = inside.as_ref().is_some_and(|room| room.segment_inside(at.xy(), first, 0.01));
                let h = (top + 0.5).max(if within { z } else { 0.5 });
                (h < settings.safe_z && h - z < 0.7 * (settings.safe_z - z)).then_some((at.xy(), h))
            });
            if let Some((at, h)) = link {
                path.feed(cam_core::geom::P3::at(at, h))?;
                path.feed(cam_core::geom::P3::at(first, h))?;
            } else {
                path.hop_to(first)?;
            }
            if compact {
                let mut rail: Vec<P2> = Vec::new();
                for &pt in &stroke.pts {
                    // Coalesce only collinear forward moves.
                    if let [.., a, b] = rail.as_slice()
                        && a.dist(*b) + b.dist(pt) - a.dist(pt) <= 1e-12
                    {
                        rail.pop();
                    }
                    rail.push(pt);
                }
                for (k, &depth) in passes.iter().enumerate() {
                    path.plunge_to(depth)?;
                    path.feed_polyline(&rail, depth)?;
                    if k + 1 < passes.len() {
                        for &pt in rail.iter().rev().skip(1) {
                            path.feed(cam_core::geom::P3::at(pt, depth))?;
                        }
                    }
                }
            } else {
                path.plunge_to(z)?;
                path.feed_polyline(&stroke.pts, z)?;
            }
        }
        path.lift_to_safe()?;
    }
    path.validate()?;
    Ok(path.into_segments())
}

/// The area of material standing above the pass's floor under a disc of `radius` at `at`, mm² —
/// how much a descent there would have to cut.
fn disc_material(stock: &StockModel, at: P2, radius: f64, floor: f64) -> f64 {
    let f = stock.field();
    let [cw, ch] = f.cell_size();
    if f.nx == 0 || f.ny == 0 {
        return 0.0;
    }
    let mut out = 0.0;
    for (di, dj) in disc_offsets(radius, cw, ch) {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let i = ((at.x + f.width / 2.0) / cw + di as f64).floor();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)]
        let j = ((at.y + f.height / 2.0) / ch + dj as f64).floor();
        if i < 0.0 || j < 0.0 {
            continue;
        }
        let (i, j) = (i as usize, j as usize);
        if i >= f.nx || j >= f.ny {
            continue;
        }
        if stock.standing_above(j * f.nx + i, floor) > GONE_MM {
            out += cw * ch;
        }
    }
    out
}

impl Rest {
    /// Re-say the row once its engagement has been measured: the note quotes how far the descents
    /// travel, and at the moment the pass is planned they have not been counted yet — only the
    /// program that was just built can say it.
    pub fn refresh_words(&mut self) {
        self.words = self.decided_words();
    }

    /// The decision in the operator's words: what stands, what was reachable, what is being cut,
    /// and what was deliberately ignored.
    fn decided_words(&self) -> String {
        let from = match self.source {
            RestSource::Previous => "the previous operation",
            RestSource::Stock => "the in-process stock, over the regions the rows ahead were asked to clear",
        };
        let mut said = format!(
            "rest after {}, read from {from}: {:.2} mm² of material stands above z = {:.2} mm inside its region, of which {:.2} mm² was inside the \
             cutter's own reach there (so that is its stepover or its depth, not rest, and this pass leaves it)",
            self.reference, self.remove_area, -self.floor, self.reach_area
        );
        if self.thin_area > 1e-6 || self.narrow_area > 1e-6 {
            said.push_str(&format!(
                "; ignored under `ignore_below` = {:.2} mm: {:.2} mm² standing thinner than that above the floor, {:.2} mm² in a feather narrower than it",
                self.threshold, self.thin_area, self.narrow_area
            ));
        }
        if self.empty() {
            said.push_str("; nothing is laid on the stock inside that reach, so the pass would be an empty program");
            return said;
        }
        said.push_str(&format!(
            "; the pass cuts {:.2} mm² to z = {:.2} mm in {} {}",
            self.cut_area,
            -self.floor,
            self.blobs,
            if self.blobs == 1 { "place" } else { "places" }
        ));
        // **The shape it cuts them in** — the fact an operator needs before pressing start. A
        // corner thinner than the cutter cannot hold a ring, and a row that called that "four
        // places" without saying a stroke each would be hiding five descents into the column.
        let stroke_mm: f64 = self.strokes.iter().map(|s| s.length_mm).sum();
        let site_mm2 = self.rings_site.as_ref().map_or(0.0, |s| s.area().abs());
        let entry = if self.engagement.descent_mm3 <= 5e-3 {
            "none of it cutting".to_string()
        } else {
            format!("{:.2} mm³ under it", self.engagement.descent_mm3)
        };
        match self.plan {
            RestPlan::Pencil => said.push_str(&format!(
                "; it is cut as {} pencil stroke{} along each corner's own wall offset — {:.1} mm of cutting, {} descent{} \
                 onto floor the {} already opened ({:.1} mm of entry, {entry}), and no ring inside a corner",
                self.strokes.len(),
                if self.strokes.len() == 1 { "" } else { "s" },
                stroke_mm,
                self.engagement.descents,
                if self.engagement.descents == 1 { "" } else { "s" },
                self.reference,
                self.engagement.descent_mm,
            )),
            RestPlan::Both => said.push_str(&format!(
                "; {} of them are cut as pencil strokes along their own wall offset ({:.1} mm of cutting, {} descent{} onto \
                 opened floor, {:.1} mm of entry) and the rest with rings over a {:.2} mm² site",
                self.strokes.len(),
                stroke_mm,
                self.engagement.descents,
                if self.engagement.descents == 1 { "" } else { "s" },
                self.engagement.descent_mm,
                site_mm2
            )),
            RestPlan::Rings => said.push_str(&format!("; it clears them with rings over a {site_mm2:.2} mm² site")),
        }
        // **What this cutter can and cannot square.** A round tool cannot cut a corner, and the
        // area that is left is a number the operator can act on: it says how much the simulation
        // will still show standing, and whether that is the tool or the program.
        if self.corner_area > 0.05 {
            said.push_str(&format!(
                "; of that, {:.2} mm² lies where a Ø{:.3} mm cutter can stand and {:.2} mm² is in corners narrower than it — a round tool cannot square those, \
                 so they will still read as missed material after this pass (a smaller cutter or a relieved corner is the fix, not a second pass with this one)",
                self.square_area, self.cutter_diameter, self.corner_area
            ));
        }
        said
    }
}

/// **The leftover's outline**: the mask traced into closed rings by marching squares over its own
/// cells, so a cell-shaped set becomes a boundary a cutter can be offset from.
pub(crate) fn outline(mask: &[bool], f: &crate::cmd::cam_field::Field) -> Vec<Vec<P2>> {
    if !mask.iter().any(|m| *m) {
        return Vec::new();
    }
    let [cw, ch] = f.cell_size();
    let (w, h) = (f.width, f.height);
    let bounds = Bounds::new(P2::new(-w / 2.0, -h / 2.0), P2::new(w / 2.0, h / 2.0));
    let (nx, ny) = (f.nx, f.ny);
    // A mask sample of ±1 puts the traced boundary halfway between a kept cell's centre and a
    // dropped one's — the honest reading of a cell mask, which knows only centres.
    let map = HeightMap::from_square_mask(bounds, cw.max(ch), |x, y| {
        let i = (((x + w / 2.0) / cw).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let j = (((y + h / 2.0) / ch).floor() as isize).clamp(0, ny as isize - 1) as usize;
        if mask.get(j * nx + i).copied().unwrap_or(false) { 1.0 } else { -1.0 }
    });
    map.section(0.0)
}

/// **Open a cell mask by a disc**: erode it by `radius` and dilate it back, which keeps every blob
/// at least `2 × radius` across and drops every feather narrower than that. Returns the opened mask
/// and how much area it dropped, mm².
fn thin_out(mask: &[bool], f: &crate::cmd::cam_field::Field, radius: f64, cell_area: f64) -> (Vec<bool>, f64) {
    if radius <= 1e-9 {
        return (mask.to_vec(), 0.0);
    }
    let [cw, ch] = f.cell_size();
    let offsets = disc_offsets(radius, cw, ch);
    if offsets.is_empty() {
        return (mask.to_vec(), 0.0);
    }
    let (nx, ny) = (f.nx, f.ny);
    let at = |i: usize, j: usize| mask[j * nx + i];
    // Erosion: a cell survives when every cell of the disc around it is in the mask.
    let mut eroded = vec![false; mask.len()];
    for j in 0..ny {
        for i in 0..nx {
            if !at(i, j) {
                continue;
            }
            eroded[j * nx + i] = offsets.iter().all(|(di, dj)| {
                let (x, y) = (i as isize + di, j as isize + dj);
                x >= 0 && y >= 0 && (x as usize) < nx && (y as usize) < ny && at(x as usize, y as usize)
            });
        }
    }
    // Dilation: a cell is set when any cell of the disc around it survived the erosion.
    let mut opened = vec![false; mask.len()];
    for j in 0..ny {
        for i in 0..nx {
            if !eroded[j * nx + i] {
                continue;
            }
            for (di, dj) in &offsets {
                let (x, y) = (i as isize + di, j as isize + dj);
                if x >= 0 && y >= 0 && (x as usize) < nx && (y as usize) < ny {
                    opened[y as usize * nx + x as usize] = true;
                }
            }
        }
    }
    let before = mask.iter().filter(|m| **m).count();
    let after = opened.iter().filter(|m| **m).count();
    let dropped = before.saturating_sub(after) as f64 * cell_area;
    (opened, dropped)
}

/// What one planned pass really does, measured against the stock it was planned from.
#[derive(Clone, Copy, Debug, Default)]
pub struct Engagement {
    /// Feeding travel in XY, mm.
    pub feed_mm: f64,
    /// Of it, the part where **the cutter is in material**: some point of its disc at that position
    /// stands above the floor, so the move removes something.
    ///
    /// Measured by the disc and not by the point under the cutter's centre, because a rest pass is
    /// by construction the case where those two disagree: a Ø3.175 squaring a corner a Ø6 could not
    /// enter must stand 1.59 mm out from the wall, over floor the Ø6 already opened, while its
    /// flank cuts the lens beside it. Judging that move by the floor under its centre calls the
    /// whole pass air — which is what an earlier reading of this did, and it said a pass that takes
    /// four corners cut nothing at all.
    pub cut_mm: f64,
    /// And the part where it removes nothing: the cutter's disc is clear of the material for the
    /// whole of the move. This is the travel the card is about — a rest pass that re-mills a
    /// region an earlier tool already cleared is nearly all of this.
    pub air_mm: f64,
    /// Rapid travel whose ends are both below the stock's top, mm: a link through the stock's own
    /// air. A rest pass should have none — links between sites lift to safe Z.
    pub rapid_at_depth_mm: f64,
    /// **The descents**: feed moves that travel in Z only and end below the stock's top. This is
    /// the count an operator reads before pressing start — a corner finished by a stroke has one
    /// per corner, and a corner finished by a ring had five levels of them.
    pub descents: usize,
    /// **How far the descents travel between them**, mm: the distance the machine feeds with the
    /// disc landing on floor the reference opened. It takes nothing, and it is the part of an
    /// operation's own `cutting` total that is not cutting.
    pub descent_mm: f64,
    /// **What the descents remove between them**, mm³: the material standing under the cutter's
    /// disc, integrated down each descent. A plunge onto floor the reference opened measures 0; a
    /// plunge into the column a ring cannot hold measures the column it takes. That is the
    /// difference between finishing a corner and stabbing it.
    pub descent_mm3: f64,
}

/// **Measure a planned pass against the stock it was planned from**: how much of its cutting really
/// engages the material and how much runs with the cutter clear of it.
///
/// `radius` is the cutter this pass runs with — the disc whose flank does the cutting.
pub fn engagement(stock: &StockModel, segments: &[cam_core::model::Segment], floor: f64, radius: f64) -> Engagement {
    const STEP_MM: f64 = 0.25;
    let mut out = Engagement::default();
    let mut prev: Option<[f64; 3]> = None;
    for segment in segments {
        let to = segment.to();
        let Some(from) = prev else {
            prev = Some(to);
            continue;
        };
        match segment {
            cam_core::model::Segment::Rapid { .. } => {
                if from[2] < -GONE_MM && to[2] < -GONE_MM {
                    out.rapid_at_depth_mm += (from[0] - to[0]).hypot(from[1] - to[1]);
                }
            }
            cam_core::model::Segment::Feed { .. } => {
                let len = (from[0] - to[0]).hypot(from[1] - to[1]);
                // **A move with no XY travel is a descent or a lift, not a cut along anything.**
                // It is counted where it is one — a descent below the top — and its material is
                // measured by the volume the disc stands over on the way down.
                if len <= 1e-9 {
                    if from[2] - to[2] > 1e-9 && to[2] < -GONE_MM {
                        out.descents += 1;
                        out.descent_mm += from[2] - to[2];
                        out.descent_mm3 += descent_volume(stock, P2::new(to[0], to[1]), radius, from[2], to[2]);
                    }
                    prev = Some(to);
                    continue;
                }
                let (cut, air) = sample_line(stock, from, to, len, floor, radius, STEP_MM);
                out.cut_mm += cut;
                out.air_mm += air;
            }
            cam_core::model::Segment::Arc { arc, .. } => {
                for (a, b) in arc_pieces(from, to, arc, STEP_MM) {
                    let len = a.dist(b);
                    // An arc is posted at one Z in every plan this build writes; the piece carries
                    // that Z from its start, which is the move's own.
                    let (cut, air) = sample_line(stock, [a.x, a.y, from[2]], [b.x, b.y, to[2]], len, floor, radius, STEP_MM);
                    out.cut_mm += cut;
                    out.air_mm += air;
                }
            }
        }
        prev = Some(to);
    }
    out.feed_mm = out.cut_mm + out.air_mm;
    out
}

/// Split a straight XY move into the length where the cutter is in material and the length where it
/// is clear of it.
fn sample_line(stock: &StockModel, from: [f64; 3], to: [f64; 3], len: f64, floor: f64, radius: f64, step: f64) -> (f64, f64) {
    if len <= 1e-9 {
        return (0.0, 0.0);
    }
    let n = ((len / step).ceil() as usize).max(1);
    let (mut cut, mut air) = (0.0, 0.0);
    for k in 0..n {
        let t = (k as f64 + 0.5) / n as f64;
        let p = P2::new(from[0] + (to[0] - from[0]) * t, from[1] + (to[1] - from[1]) * t);
        let z = from[2] + (to[2] - from[2]) * t;
        // **Two ways to be in air**: the feed is written above the stock's top (a link across the
        // block), or the cutter at this position is clear of every point of material. Anything else
        // is cutting.
        if z >= -GONE_MM || !disc_touches(stock, p, radius, floor) {
            air += len / n as f64;
        } else {
            cut += len / n as f64;
        }
    }
    (cut, air)
}

/// Whether **any point of a disc of `radius` at `at`** stands above `floor` in this stock: whether
/// the cutter at that position is removing material somewhere along its flank.
fn disc_touches(stock: &StockModel, at: P2, radius: f64, floor: f64) -> bool {
    let f = stock.field();
    let [cw, ch] = f.cell_size();
    if f.nx == 0 || f.ny == 0 || !radius.is_finite() {
        return false;
    }
    // The same convention `Field::cut` uses: a cutter narrower than a cell still touches the cell
    // it stands in, so a Ø0.8 tool is not reported as cutting nothing everywhere.
    let r = radius.max(cw.min(ch) * 0.5);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i0 = ((((at.x - r + f.width / 2.0) / cw).floor().max(0.0)) as usize).min(f.nx);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i1 = ((((at.x + r + f.width / 2.0) / cw).ceil().min(f.nx as f64)) as usize).min(f.nx);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j0 = ((((at.y - r + f.height / 2.0) / ch).floor().max(0.0)) as usize).min(f.ny);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j1 = ((((at.y + r + f.height / 2.0) / ch).ceil().min(f.ny as f64)) as usize).min(f.ny);
    for j in j0..j1 {
        #[allow(clippy::cast_precision_loss)]
        let cy = -f.height / 2.0 + (j as f64 + 0.5) * ch;
        for i in i0..i1 {
            #[allow(clippy::cast_precision_loss)]
            let cx = -f.width / 2.0 + (i as f64 + 0.5) * cw;
            if (cx - at.x).hypot(cy - at.y) > r {
                continue;
            }
            if stock.standing_above(j * f.nx + i, floor) > GONE_MM {
                return true;
            }
        }
    }
    false
}

/// The straight XY pieces an arc move is sampled as, following the arc's own direction.
fn arc_pieces(from: [f64; 3], to: [f64; 3], arc: &cam_core::model::ArcSpec, step: f64) -> Vec<(P2, P2)> {
    let (cx, cy) = (arc.center[0], arc.center[1]);
    let r = (from[0] - cx).hypot(from[1] - cy);
    if !r.is_finite() || r <= 1e-9 {
        return vec![(P2::new(from[0], from[1]), P2::new(to[0], to[1]))];
    }
    let a0 = (from[1] - cy).atan2(from[0] - cx);
    let a1 = (to[1] - cy).atan2(to[0] - cx);
    let mut sweep = a1 - a0;
    // **A closed arc is a whole turn, not no turn at all.** A ring is posted as an arc whose end is
    // its start, so its two angles are equal and the difference is zero — reading that as "no
    // sweep" would count a full circle of cutting as zero length, which is exactly how a rest pass
    // over four corner rings came to report that it cut nothing.
    if sweep.abs() < 1e-9 || ((from[0] - to[0]).abs() < 1e-6 && (from[1] - to[1]).abs() < 1e-6) {
        sweep = if arc.clockwise { -std::f64::consts::TAU } else { std::f64::consts::TAU };
    }
    if arc.clockwise && sweep > 0.0 {
        sweep -= std::f64::consts::TAU;
    } else if !arc.clockwise && sweep < 0.0 {
        sweep += std::f64::consts::TAU;
    }
    let n = ((r * sweep.abs() / step).ceil() as usize).max(1);
    let mut out = Vec::with_capacity(n);
    let np = |a: f64| P2::new(cx + r * a.cos(), cy + r * a.sin());
    let mut last = np(a0);
    for k in 1..=n {
        let p = np(a0 + sweep * k as f64 / n as f64);
        out.push((last, p));
        last = p;
    }
    out
}

/// The cells a disc of `radius` covers, in whole cells of `cw × ch`.
#[allow(clippy::cast_possible_truncation)]
fn disc_offsets(radius: f64, cw: f64, ch: f64) -> Vec<(isize, isize)> {
    let rx = (radius / cw.max(1e-9)).ceil().max(1.0) as isize;
    let ry = (radius / ch.max(1e-9)).ceil().max(1.0) as isize;
    let mut out = Vec::new();
    for dj in -ry..=ry {
        for di in -rx..=rx {
            let (dx, dy) = (di as f64 * cw, dj as f64 * ch);
            if (dx * dx + dy * dy).sqrt() <= radius + 1e-9 {
                out.push((di, dj));
            }
        }
    }
    out
}

/// **Open floor beside the leftover**: a point inside the region the reference was clearing, far
/// enough from its own wall for the cutter's whole disc to stand there, on material an earlier cut
/// already removed, as close to the leftover as that allows.
///
/// A pocket into virgin material enters at its region's widest point. A rest pass cannot: its
/// region is the leftover, so its widest point is over the very material the cutter must not plunge
/// into. What it has instead is the floor the reference cutter opened beside the leftover — the
/// middle of a corner's open side — and that is open ground at the pass's own depth. Descending
/// there removes nothing, and the first ring takes the corner from the open side.
///
/// `None` when the region holds no such point: a rest pass whose area no earlier cut opened has to
/// enter like any other cut, and `entry::plan` refuses it by name if a helix or a ramp cannot fit.
pub fn open_floor_beside(rest: &Rest, source: &Region, site: &Region, tool_radius: f64) -> Option<P2> {
    let f = rest.model.field();
    let Some(bounds) = site.bounds() else { return None };
    // One cutter's width around the site: the descent is beside the leftover, not across the
    // pocket. Beyond that the pass would travel to its own cut and the site would grow to match.
    let near = Bounds::new(
        P2::new(bounds.min.x - tool_radius, bounds.min.y - tool_radius),
        P2::new(bounds.max.x + tool_radius, bounds.max.y + tool_radius),
    );
    let [cw, ch] = f.cell_size();
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i0 = (((near.min.x + f.width / 2.0) / cw).floor().max(0.0) as usize).min(f.nx);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i1 = (((near.max.x + f.width / 2.0) / cw).ceil().max(0.0) as usize).min(f.nx);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j0 = (((near.min.y + f.height / 2.0) / ch).floor().max(0.0) as usize).min(f.ny);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let j1 = (((near.max.y + f.height / 2.0) / ch).ceil().max(0.0) as usize).min(f.ny);
    let mut best: Option<(P2, f64)> = None;
    for j in j0..j1 {
        for i in i0..i1 {
            let [x, y] = f.cell_centre(i, j);
            // Material standing above the pass's floor is what it must not descend into.
            if rest.model.depth_at(x, y) + GONE_MM < rest.floor {
                continue;
            }
            let p = P2::new(x, y);
            // **Inside the region being finished, with the cutter clear of its wall.**
            // `Region::clearance` measures the distance to the nearest boundary whether the point is
            // inside or outside, so containment has to be asked for separately — a point a ruler
            // away from a small site reads as the roomiest there is.
            if !source.contains(p) || source.clearance(p) < tool_radius {
                continue;
            }
            // As close to the leftover as that allows, so the plunge is beside the corner rather
            // than across the pocket.
            let away = site.clearance(p);
            if best.is_none_or(|(_, at)| away < at) {
                best = Some((p, away));
            }
        }
    }
    best.map(|(p, _)| p)
}

/// Match the actual predecessor on this level, even if a declined operation
/// or a setup change put the saved specs and built paths in different orders.
pub(crate) fn is_level_reference(spec: &solidcraft_doc::cam::CamOperation, other: &solidcraft_doc::cam::CamOperation) -> bool {
    spec.id != other.id
        && other.setup == spec.setup
        && other.face == spec.face
        && other.member_faces == spec.member_faces
        && spec.reference_tool.is_some()
        && spec.reference_tool == other.tool
        && matches!(other.op.as_str(), "pocket" | "adaptive" | "rest")
        && spec.depth.zip(other.depth).is_some_and(|(a, b)| (a - b).abs() <= crate::cmd::cam::plan::FLOOR_EPS)
}

pub(crate) fn check_level_reference(job: &crate::cmd::cam::CamJob, spec: &solidcraft_doc::cam::CamOperation) -> std::result::Result<(), String> {
    if spec.member_faces.is_empty() || !spec.op.eq_ignore_ascii_case("rest") {
        return Ok(());
    }
    let found = job.operations.iter().take_while(|op| op.id != spec.id).any(|op| {
        job.setup.operations.iter().find(|s| s.id == op.id).is_some_and(|s| is_level_reference(spec, s))
            && job.placement.get(&op.id).is_some_and(|place| Some(place.tool) == spec.reference_tool && !place.planned.is_empty())
    });
    if found { Ok(()) } else { Err(format!("stepped rest `{}` needs an earlier cut of this floor with its reference tool", spec.id)) }
}

/// **The rest region for one operation**, read off the job as it stands.
///
/// This is the one place the question "what did the previous tool leave for this one" is answered,
/// so the operation, the plan row and the setup sheet all read the same numbers.
///
/// Refusals are sentences the operator can act on: no operation ahead to finish; a setup whose
/// stock this build cannot re-read; a floor that cannot be read; nothing left to cut.
pub fn derive(
    job: &crate::cmd::cam::CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    source_kind: RestSource,
    ref_slot: Option<i64>,
    threshold: f64,
    floor_wanted: Option<f64>,
    live: Option<&StockModel>,
) -> std::result::Result<Rest, String> {
    let setup = spec.setup;
    // **The reference cutter**: the tool of the operation this pass finishes. A slot narrows it to a
    // named cutter; without one it is whatever ran last, which is the row the operator just added
    // this pass after.
    let specs = &job.setup.operations;
    // Rebuild can omit declined rows and visits setups in execution order.
    // Only already built rows before this operation can be references.
    let prior = job.operations.iter().take_while(|op| op.id != spec.id);
    let by_id = |id: &str| specs.iter().find(|s| s.id == id);
    let mut reference: Option<(usize, &crate::cmd::cam::OpPlacement)> = None;
    let want_face = spec.face.and_then(|f| usize::try_from(f).ok());
    for (index, operation) in prior.clone().enumerate() {
        let Some(place) = job.placement.get(&operation.id) else { continue };
        if by_id(&operation.id).is_some_and(|s| s.setup != setup) {
            continue;
        }
        if !spec.member_faces.is_empty() && by_id(&operation.id).is_none_or(|s| s.member_faces != spec.member_faces) {
            continue;
        }
        if want_face.is_some_and(|f| place.face != f) {
            continue;
        }
        if ref_slot.is_some_and(|slot| place.tool != slot) {
            continue;
        }
        reference = Some((index, place));
    }
    // Fallback when no op matched both face and ref_slot: match by ref_slot alone.
    if reference.is_none() && want_face.is_some() && spec.member_faces.is_empty() {
        for (index, operation) in prior.clone().enumerate() {
            let Some(place) = job.placement.get(&operation.id) else { continue };
            if by_id(&operation.id).is_some_and(|s| s.setup != setup) {
                continue;
            }
            if ref_slot.is_some_and(|slot| place.tool != slot) {
                continue;
            }
            reference = Some((index, place));
        }
    }
    let Some((index, place)) = reference else {
        return Err(match ref_slot {
            Some(slot) => format!(
                "no operation ahead of this one runs on T{slot}, so there is no cutter whose leftover this pass could finish: add the pass that \
                 cuts the region first (`cam.toolpath.add`), or name the slot of the cutter that did (`reference_tool`)"
            ),
            None => "a `rest` pass finishes the work of the operation before it, and no operation is planned ahead of this one: add the pass that \
                     cuts this region first, or give this one an explicit `region`"
                .to_string(),
        });
    };
    let operation = &job.operations[index];
    let Some(tool) = job.tool_for(Some(place.tool)) else {
        return Err(format!(
            "the operation ahead of this one runs on T{} and this job holds no such slot, so the radius this pass opens the leftover by cannot be \
             read",
            place.tool
        ));
    };
    let ref_radius = tool.tool.diameter / 2.0;
    let reference_words = format!("T{} ({:.2} mm)", tool.number, tool.tool.diameter);
    // **Where the reference was meant to clear.** Its own region, less the wall allowance it was
    // asked to leave standing: that shell is the finishing pass's business, not rest.
    let source = match source_kind {
        RestSource::Previous => {
            if place.area.is_empty() {
                return Err(format!(
                    "the operation ahead of this one (`{}`) clears no area of its own — a drill, a bore or a trace cuts where its holes and its line \
                     are — so there is no region whose leftover this pass could finish: point it at the stock instead (`rest_source: \"stock\"`), or \
                     give it the region to search",
                    operation.id
                ));
            }
            if place.stock_to_leave > 1e-9 { place.area.erode(place.stock_to_leave) } else { place.area.clone() }
        }
        RestSource::Stock => {
            // **Every row ahead of this one, unioned.** The source is the in-process stock *where
            // the rows ahead were cutting*: a rest pass asks "what did those rows leave", not
            // "what does the whole face hold". The whole face would include the part's own top
            // surface, which stands millimetres above a pocket's floor and is the part — proposing
            // to cut it would be a rest pass that mills the job flat.
            let mut union = Region::empty();
            for operation in prior.clone() {
                if by_id(&operation.id).is_some_and(|s| s.setup != setup) {
                    continue;
                }
                let Some(place) = job.placement.get(&operation.id) else { continue };
                if place.area.is_empty() {
                    continue;
                }
                let area = if place.stock_to_leave > 1e-9 { place.area.erode(place.stock_to_leave) } else { place.area.clone() };
                union = union.union(&area).unwrap_or(union);
            }
            if union.is_empty() {
                return Err(
                    "there is no in-process stock to read: this pass reads the material the rows ahead of it leave, and no operation ahead of it clears an \
                     area — a drill or a trace cuts where its holes and its line are, and its own leftover is not a region. Add the pass that clears this \
                     region first (`cam.toolpath.add`), or give this one an explicit `region`"
                        .to_string(),
                );
            }
            union
        }
    };
    // **The floor**: the one the reference cut to, unless the caller names one. A rest pass finishes
    // a level, so its floor is that level's — reading it off the moves is what keeps the two
    // together when the reference is re-depthed.
    let ref_floor = -operation.min_z();
    let floor = match floor_wanted {
        Some(d) if d.is_finite() && d > 0.0 => d,
        _ if ref_floor.is_finite() && ref_floor > 0.0 => ref_floor,
        _ => {
            return Err(format!(
                "the operation ahead of this one (`{}`) cuts nothing below the top of the stock, so there is no floor for the rest to reach: give \
                 this pass `depth`",
                operation.id
            ));
        }
    };
    // **The block this setup starts from.** Setup a's is the blank; a turned-over setup's is the
    // block the far side left, read from this face — the same reading the setup sheet prints and
    // the plan's own stock model advances, so the rest region and the cut it is planned against
    // describe one block.
    // Rotary rebuilding already projected the earlier indexes and swept the
    // rows on this index. Replaying those cuts against a blank loses the far side.
    let stock = rest_stock(job, setup, live)?;
    // The cutter this pass runs with is what its leftover has to be grown by, so the planner is
    // given an area a disc of its own size can stand in.
    let tool_radius = job.tool_for(spec.tool).map_or(0.0, |t| t.tool.diameter / 2.0);
    // When this rest pass follows an earlier rest pass on the same face (e.g., T3 after T2),
    // the level's full kept face and safe room come from the level's initial pocket on that face.
    let (target_region, ref_room) = if source_kind == RestSource::Previous && want_face.is_some() {
        let first_on_face = want_face.and_then(|f| {
            prior.clone().find_map(|op| {
                let pl = job.placement.get(&op.id)?;
                if by_id(&op.id).is_some_and(|s| s.setup != setup) || pl.face != f || pl.area.is_empty() {
                    return None;
                }
                if !spec.member_faces.is_empty() && by_id(&op.id).is_none_or(|s| s.member_faces != spec.member_faces) {
                    return None;
                }
                if by_id(&op.id).is_some_and(|s| s.op.eq_ignore_ascii_case("rest")) {
                    return None;
                }
                Some(pl)
            })
        });
        let base_target = first_on_face.map_or_else(|| source.clone(), |pl| pl.area.clone());
        let base_room = first_on_face
            .filter(|pl| !pl.planned.is_empty())
            .map(|pl| pl.planned.clone())
            .or_else(|| (!place.planned.is_empty()).then(|| place.planned.clone()))
            .unwrap_or_else(|| base_target.clone());
        (base_target, base_room)
    } else {
        (source.clone(), source.clone())
    };
    let tool_room = if want_face.is_some() {
        ref_room.union(&target_region).unwrap_or_else(|_| ref_room.clone())
    } else {
        target_region.clone()
    };
    let mut rest = rest_of_in(&stock, &target_region, &ref_room, &tool_room, ref_radius, floor, threshold, &reference_words, source_kind, tool_radius);
    // **Which cutter this row runs, and which is the smallest the job mounts.** A leftover too
    // narrow for every one of them is declined by name, width and tool — never left as an invisible
    // spike the program walks past.
    rest.cutter_word = match job.tool_for(spec.tool) {
        Some(t) => format!("T{} (Ø{:.2} mm)", t.number, t.tool.diameter),
        None => "no cutter".to_string(),
    };
    rest.narrowest_mounted = job
        .tools
        .iter()
        .filter(|t| t.tool.diameter.is_finite() && t.tool.diameter > 0.0)
        .fold(None, |a: Option<(i64, f64)>, t| match a {
            Some((_, d)) if d <= t.tool.diameter => a,
            _ => Some((t.number, t.tool.diameter)),
        });
    Ok(rest)
}


/// Derive a level rest pass during `cam.plan` (before proposed rows are installed in `job.operations`),
/// reading directly from the planner's in-process `stock` and the level's kept face & safe rooms.
#[allow(clippy::too_many_arguments)]
pub fn derive_proposed_level(
    job: &crate::cmd::cam::CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    stock: &StockModel,
    target: &Region,
    ref_room: &Region,
    tool_room: &Region,
    floor: f64,
    threshold: f64,
) -> std::result::Result<Rest, String> {
    let ref_tool = spec.reference_tool.and_then(|s| job.tool_for(Some(s))).ok_or_else(|| {
        "a proposed level rest pass needs `reference_tool` naming the wider cutter whose leftover it finishes".to_string()
    })?;
    let ref_radius = ref_tool.tool.diameter / 2.0;
    let reference_words = format!("T{} ({:.2} mm)", ref_tool.number, ref_tool.tool.diameter);
    let tool_radius = job.tool_for(spec.tool).map_or(0.0, |t| t.tool.diameter / 2.0);
    // A stepped row has live stock replayed with the resolved sweep clip.
    // Even inside the reference tool's theoretical opening a missed strip
    // remains material. Do not discount it a second time as reachable.
    let empty = Region::empty();
    let ref_room = if spec.member_faces.is_empty() { ref_room } else { &empty };
    let mut rest = rest_of_in(
        stock,
        target,
        ref_room,
        tool_room,
        ref_radius,
        floor,
        threshold,
        &reference_words,
        RestSource::Previous,
        tool_radius,
    );
    if !spec.member_faces.is_empty() {
        rest.surface = stock.highest_surface_in(&rest.limit);
    }
    rest.cutter_word = match job.tool_for(spec.tool) {
        Some(t) => format!("T{} (Ø{:.2} mm)", t.number, t.tool.diameter),
        None => "no cutter".to_string(),
    };
    rest.narrowest_mounted = job
        .tools
        .iter()
        .filter(|t| t.tool.diameter.is_finite() && t.tool.diameter > 0.0)
        .fold(None, |a: Option<(i64, f64)>, t| match a {
            Some((_, d)) if d <= t.tool.diameter => a,
            _ => Some((t.number, t.tool.diameter)),
        });
    Ok(rest)
}

/// **The rest decision as a row reports it** — the numbers, without the stock model they were read
/// from. A job keeps one of these per rest row so `cam.job` can answer "what did this pass decide"
/// without re-sweeping the whole sequence for every view.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RestNumbers {
    /// Across the whole source region: what stands above the floor, what the reference could
    /// reach, what this pass cuts, what it squares, and what no position of it can reach, mm².
    pub remove_area: f64,
    pub reach_area: f64,
    pub cut_area: f64,
    pub square_area: f64,
    pub corner_area: f64,
    /// Ignored under `ignore_below`: thinner than it, and narrower than it, mm².
    pub thin_area: f64,
    pub narrow_area: f64,
    /// The `ignore_below` threshold, mm.
    pub threshold: f64,
    /// Where the leftover was read from: `previous` or `stock`.
    pub source: String,
    /// The cutter this pass finishes, in the row's words: `T3 (6.00 mm)`.
    pub reference: String,
    /// The floor it cuts to, mm below the stock's top.
    pub floor: f64,
    /// How many separate leftovers it chases.
    pub blobs: usize,
    /// What the planned path really does: mm of feeding with the cutter in material, feeding with
    /// it clear of every point of material, and rapid below the stock's top.
    pub feed_mm: f64,
    pub cut_mm: f64,
    pub air_mm: f64,
    pub rapid_at_depth_mm: f64,
    /// **Which shape the pass was planned in** — `rings`, `pencil`, or `pencil-and-rings` — and, for
    /// the strokes, how many and how long.
    pub plan: String,
    pub strokes: usize,
    pub stroke_mm: f64,
    /// The descents the program makes, and the material they remove between them, mm³. A pass that
    /// finishes its corners by cutting along them has one descent per corner in air; a pass that
    /// finishes them by plunging reports the column as volume.
    pub descents: u64,
    /// How far those descents travel, mm — the entry the operation's own `cutting` total counts.
    pub descent_mm: f64,
    pub descent_mm3: f64,
}

impl RestNumbers {
    pub fn of(rest: &Rest) -> Self {
        RestNumbers {
            remove_area: f64::from(rest.remove_area),
            reach_area: f64::from(rest.reach_area),
            cut_area: f64::from(rest.cut_area),
            square_area: f64::from(rest.square_area),
            corner_area: f64::from(rest.corner_area),
            thin_area: f64::from(rest.thin_area),
            narrow_area: f64::from(rest.narrow_area),
            threshold: rest.threshold,
            source: rest.source.word().to_string(),
            reference: rest.reference.clone(),
            floor: rest.floor,
            blobs: rest.blobs,
            feed_mm: rest.engagement.feed_mm,
            cut_mm: rest.engagement.cut_mm,
            air_mm: rest.engagement.air_mm,
            rapid_at_depth_mm: rest.engagement.rapid_at_depth_mm,
            plan: rest.plan.word().to_string(),
            strokes: rest.strokes.len(),
            stroke_mm: rest.strokes.iter().map(|s| s.length_mm).sum(),
            descents: rest.engagement.descents as u64,
            descent_mm: rest.engagement.descent_mm,
            descent_mm3: rest.engagement.descent_mm3,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(half: f64) -> Region {
        Region::new(vec![vec![
            P2::new(-half, -half),
            P2::new(half, -half),
            P2::new(half, half),
            P2::new(-half, half),
        ]])
    }

    /// **A square pocket swept by a round cutter leaves its corners**, and that is what the rest
    /// region is: the corner lenses, and nothing else. This is the card's own case in miniature.
    #[test]
    fn a_square_pocket_swept_by_a_round_cutter_leaves_its_corners() {
        let mut stock = StockModel::blank([40.0, 40.0, 20.0]);
        let pocket = square(8.0);
        // A Ø6 raster: a disc of radius 3 along the four walls, inset by the radius, then a
        // centre pass. That is what the pocket planner's offset rings sweep.
        for step in 0..=16 {
            let t = -5.0 + step as f64 * 5.0 / 8.0;
            stock.cut_disc(P2::new(-5.0, t), 3.0, 5.0);
            stock.cut_disc(P2::new(5.0, t), 3.0, 5.0);
            stock.cut_disc(P2::new(t, -5.0), 3.0, 5.0);
            stock.cut_disc(P2::new(t, 5.0), 3.0, 5.0);
        }
        let rest = rest_of(&stock, &pocket, 3.0, 5.0, 0.0, "T3 (Ø6.00 mm)", RestSource::Previous, 1.5875);
        assert!(rest.remove_area > 0.0, "a Ø6 disc leaves material in a square pocket: {}", rest.words);
        assert!(rest.cut_area > 0.0, "and the rest region is not empty: {}", rest.words);
        // The four corners, and only them: the region lies near the pocket's corners.
        for loop_points in rest.region.loops() {
            for p in loop_points {
                assert!(p.x.abs() + p.y.abs() > 5.0, "a rest loop reaches the pocket's middle at {p:?}");
            }
        }
        assert!((rest.source_area - 256.0).abs() < 1.0, "the source region is the pocket's 16 × 16 mm²");
    }

    /// **A corner thinner than the cutter is planned as a stroke along it.** The card's own shape:
    /// a Ø6 sweep leaves a 1.24 mm lens in each corner, and a Ø3.175 pass finishes each with one
    /// pencil stroke down the wall offset — not a site grown until a ring fits, and not a descent
    /// into the lens.
    #[test]
    fn a_corner_thinner_than_the_cutter_is_a_pencil_stroke() {
        let mut stock = StockModel::blank([40.0, 40.0, 20.0]);
        let pocket = square(8.0);
        for step in 0..=16 {
            let t = -5.0 + step as f64 * 5.0 / 8.0;
            for c in [P2::new(-5.0, t), P2::new(5.0, t), P2::new(t, -5.0), P2::new(t, 5.0)] {
                stock.cut_disc(c, 3.0, 5.0);
            }
        }
        let rest = rest_of(&stock, &pocket, 3.0, 5.0, 0.0, "T3 (Ø6.00 mm)", RestSource::Previous, 1.5875);
        assert_eq!(rest.plan, RestPlan::Pencil, "{}", rest.words);
        assert_eq!(rest.strokes.len(), 4, "one stroke per corner: {}", rest.words);
        // Each stroke is a stretch of the cutter's own wall offset beside its corner — a quarter
        // turn of the radius at most, and long enough to be a cut.
        let quarter = std::f64::consts::FRAC_PI_2 * 1.5875;
        for s in &rest.strokes {
            assert!(
                s.length_mm > quarter * 0.25 && s.length_mm < quarter * 1.5,
                "a stroke runs along the corner: {:.2} mm against a quarter turn of {:.2} mm",
                s.length_mm,
                quarter
            );
            // Both ends stand on floor the reference cutter already opened: that is where the
            // descent goes, and why the plunge removes nothing.
            for end in [s.pts.first().copied(), s.pts.last().copied()].into_iter().flatten() {
                assert!(
                    stock.depth_at(end.x, end.y) > 4.0,
                    "a stroke's end stands on the pocket floor, not in the lens: {end:?} at {:.2} mm deep",
                    stock.depth_at(end.x, end.y)
                );
            }
        }
        assert!(rest.rings_site.is_none(), "no ring is planned inside a corner: {}", rest.words);
        assert!(rest.words.contains("pencil stroke"), "and the row says so: {}", rest.words);
        assert!(rest.words.contains("no ring inside a corner"), "{}", rest.words);
    }

    /// **The threshold is doing work, not decoration**: a corner lens is about `R(√2 − 1)` mm wide
    /// (1.24 mm on a Ø6), so a 0.3 mm threshold keeps it and a 2 mm one drops it entirely — and the
    /// row says how much it dropped and why.
    #[test]
    fn raising_the_threshold_drops_the_corner_and_says_so() {
        let mut stock = StockModel::blank([40.0, 40.0, 20.0]);
        let pocket = square(8.0);
        for step in 0..=16 {
            let t = -5.0 + step as f64 * 5.0 / 8.0;
            for c in [P2::new(-5.0, t), P2::new(5.0, t), P2::new(t, -5.0), P2::new(t, 5.0)] {
                stock.cut_disc(c, 3.0, 5.0);
            }
        }
        let fine = rest_of(&stock, &pocket, 3.0, 5.0, 0.3, "T3 (Ø6.00 mm)", RestSource::Previous, 1.5875);
        let coarse = rest_of(&stock, &pocket, 3.0, 5.0, 2.0, "T3 (Ø6.00 mm)", RestSource::Previous, 1.5875);
        assert!(fine.cut_area > coarse.cut_area, "2 mm must drop more than 0.3 mm: {} vs {}", fine.cut_area, coarse.cut_area);
        assert!(coarse.empty(), "a 2 mm threshold drops a 1.24 mm corner entirely: {}", coarse.words);
        assert!(coarse.words.contains("narrower"), "and says what it dropped: {}", coarse.words);
        assert!(coarse.nothing_left().contains("nothing left worth cutting"), "{}", coarse.nothing_left());
    }

    /// **A region the cutter swept clean has no rest at all** — and says so instead of emitting a
    /// program. Every cell inside a circle the disc covered is within its reach.
    #[test]
    fn a_region_the_cutter_cleared_has_nothing_left() {
        let mut stock = StockModel::blank([40.0, 40.0, 20.0]);
        let disc = Region::new(vec![{
            let mut ring = Vec::new();
            for k in 0..64 {
                let a = k as f64 * std::f64::consts::TAU / 64.0;
                ring.push(P2::new(3.0 * a.cos(), 3.0 * a.sin()));
            }
            ring
        }]);
        stock.cut_disc(P2::new(0.0, 0.0), 3.2, 4.0);
        let rest = rest_of(&stock, &disc, 3.0, 4.0, 0.1, "T1 (Ø6.00 mm)", RestSource::Previous, 1.5875);
        assert!(rest.empty(), "the disc covered its own region: {}", rest.words);
        assert!(rest.nothing_left().contains("nothing left to cut"), "{}", rest.nothing_left());
    }
}