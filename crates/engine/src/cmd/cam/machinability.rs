//! **Measured machinability**: what this part needs that the rack cannot give it.
//!
//! Everything else in this workspace answers *how* to cut a part, and answers it late: a job is
//! planned, posted and rehearsed before anything said that the pocket wants a Ø2.00 mm cutter with
//! 15.10 mm of flute and the rack holds nothing that small. `cam.machinability` answers the
//! question *before* the first toolpath exists — **can this machine, with the cutters it owns, cut
//! this drawing at all?** — and every answer carries the measurement it made, the rule it was held
//! to, and the cutter (or the change to the drawing) that would satisfy it.
//!
//! # Where the measurements come from
//!
//! Nothing here re-derives geometry. The tessellation is
//! [`part_triangles`](super::part_triangles)' — the same triangles `cam.verify` judges a program
//! against, in the same stock frame. The area a pocket clears is
//! [`machinable_faces`](super::machinable_faces)/[`operation_face`](super::operation_face)'s, which
//! is the boundary the planner would offset, and a face's corner radii are the drawing's own arcs
//! (`Body::planar_edges` hands back exact circles, not a chorded polygon). So a finding cannot
//! disagree with a plan about what the part is.
//!
//! # What each check is, and what it costs
//!
//! | check | measurement | rule |
//! |---|---|---|
//! | `corner` | the radius of every arc on a *cleared* boundary whose material side rises, and a sharp junction's 0 | a cutter of radius ≤ the corner leaves it; a pointed cutter is read at the footprint its cone has at the corner's own depth |
//! | `narrow` | the widest circle that fits a pocket floor (`Region::max_inscribed_point`) | a cutter wider than that, **at the floor's own depth**, cannot enter it: a V-bit is a cone, not the cylinder its waist suggests |
//! | `reach` | the floor's depth below the stock top (`Reach::cut_below`'s own arithmetic) | a flute shorter than the cut rubs its shank on the wall |
//! | `wall` | the thinnest band of a column, and the width of a ridge standing proud of its surroundings | a wall under `wall_mm` deflects |
//! | `stock` | the part's own box against the blank's | a blank has to contain the part |
//! | `degenerate` | faces of zero area, and triangles whose area vanishes while their edges do not | a zero-area face poisons every measurement downstream |
//! | `undercut` | columns of the solid that hold **two** bands of material | the height map every surface pass reads has one top per column, so an undercut is invisible to it |
//!
//! The pass is one tessellation, one triangle rasterisation at the caller's cell (0.20 mm by
//! default) and one walk of each machinable face's boundary: a few hundred milliseconds on a body
//! of this class, which is what lets the panel ask on open.
//!
//! # What it says when it cannot look
//!
//! A check that does not run says so — [`CamMachCheck::skipped`] — with the reason. A mesh body has
//! no exact faces to read a corner from; a job with no stock has nothing to compare a box with.
//! "Nothing found" and "could not look" are different answers and this reply keeps them apart.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use cam_core::geom::P2;
use cam_core::region::Region;
use solidcore_record::{Seg2, Vec2};

use super::*;
use crate::schema::cam::{CamMachCheck, CamMachFinding, CamMachRack, CamMachinabilityParams, CamMachinabilityResult};

/// The command this module answers.
const CMD: &str = "cam.machinability";

/// The cell the part is sampled at for the checks that scan its surface, mm. A fifth of a
/// millimetre resolves a 2 mm slot to ten cells and a 0.8 mm wall to four.
pub const DEFAULT_CELL_MM: f64 = 0.20;
/// Cells this far across: a guard so a hostile box cannot ask for a gigabyte of columns. A body
/// that needs a finer grid than this is coarsened, and the reply says so in the checks it ran.
const MAX_CELLS: usize = 900_000;
/// The finest and coarsest cell a caller may ask for, mm.
const MIN_CELL_MM: f64 = 0.02;
const MAX_CELL_MM: f64 = 2.0;

/// Walls thinner than this are reported, mm. At and under a millimetre a hardwood wall bends under
/// a 1/8 in cutter's pressure and rings; the number is printed in the reply, so it can be argued.
pub const DEFAULT_WALL_MM: f64 = 0.80;
/// The shallowest excavation worth a depth rule, mm: a face a quarter of a millimetre down is a
/// skim, not a pocket.
pub const DEFAULT_MIN_DEPTH_MM: f64 = 0.50;

/// How many findings of one kind are listed: enough to show a pattern, few enough to read. The
/// count of the rest is said in the check's own line.
const MAX_FINDINGS: usize = 8;
/// The fewest columns a band of an undercut (or a thin wall) must span to be called a region
/// rather than a crack in the tessellation.
const MIN_REGION_CELLS: usize = 3;
/// The fewest columns an **undercut** must cover, at the default cell: half a square millimetre.
/// A tessellation seam can leave a column or two with a spurious pair of bands; material nobody
/// can reach is a region, not a hairline.
const UNDERCUT_CELLS: usize = 12;
/// Below this a fitted corner radius is a square corner, mm.
const SHARP_MM: f64 = 0.02;
/// Below this a floor stands at its own rim, mm: the drop is finer than the grid resolves, and a
/// cone read there is the point itself. Quoting that number would tell an operator the rack can
/// enter a slit no cutter could ever make, so a relief this shallow is not a depth at all.
const RIM_MM: f64 = 0.02;
/// How far outside a boundary the material is sampled to decide which side of a corner the metal
/// is on, mm: well over a cell, well under a wall.
const PROBE_MM: f64 = 1.5;
/// How much higher the material outside a boundary must stand before the corner is an *internal*
/// one, mm. A pocket wall rises; the far side of a boss falls away.
const RISE_MM: f64 = 0.15;
/// The tightest turn a chained boundary vertex may make and still be called a corner, radians:
/// chords of an arc turn by a few degrees each, a drawing's corner turns by much more.
const CORNER_TURN_RAD: f64 = 0.35;
/// A crossing pair closer than this is one surface, mm.
const MERGE_MM: f64 = 1e-6;

/// One cutter of the rack, as the rules read it.
#[derive(Clone, Debug)]
struct Cutter {
    number: i64,
    name: String,
    radius: f64,
    /// The rack's stated flute length, mm. `None` when nobody stated one — and then the rule
    /// quotes the planner's own default instead of inventing a catalogue number.
    stated_flute: Option<f64>,
    /// The number the planner's flute check uses, mm ([`cam_core::Tool::flute_length`]).
    flute: f64,
    overall: Option<f64>,
    /// The radius at the cutter's corner: 0 square, the radius for a ball nose.
    corner: f64,
    /// The narrowest internal corner this cutter can leave: its own radius, raised to its corner
    /// radius when it has one (a ball nose leaves its own radius, a bull nose its corner's).
    /// Only a cylindrical cutter answers the same at every depth; [`Cutter::corner_at`] is the
    /// rule, and this is what it reads.
    corner_reach: f64,
    /// The **full included angle** of a pointed cutter, degrees. `None` is a cutter whose end is
    /// flat, ball-shaped or otherwise parallel-sided at the depths this pass measures.
    ///
    /// It is what makes a V-bit a cone rather than the Ø3.175 cylinder its waist is: at `depth`
    /// mm below its point its flanks stand `depth · tan(included/2)` from the axis, so the same
    /// bit that cannot enter a 0.30 mm letter floor at its waist reaches it easily at 0.25 mm
    /// down. `cam_verify` has always swept the cone; the rules here read the same shape.
    tip_angle: Option<f64>,
    /// The shank the collet grips, mm: the widest the cone can become, because above that the
    /// cutter is a cylinder the collet already decides.
    shank_radius: f64,
}

impl Cutter {
    fn diameter(&self) -> f64 {
        self.radius * 2.0
    }

    /// Whether the cutter comes to a point, so its width depends on how deep it is.
    fn is_pointed(&self) -> bool {
        self.tip_angle.is_some()
    }

    /// The cutting diameter this cutter presents `depth` mm below the point of its tip, mm.
    ///
    /// A cylindrical cutter is the same width at every depth — the behaviour every finding before
    /// a tip angle existed was held to, and flat cutters keep it bit for bit. A pointed one
    /// follows its two flanks: `2 · depth · tan(included/2)`, and never wider than the shank it
    /// is ground from. At zero depth that is zero, which is the truth about a point.
    fn diameter_at(&self, depth: f64) -> f64 {
        let Some(angle) = self.tip_angle else { return self.diameter() };
        let tan = (angle * 0.5).to_radians().tan();
        if !tan.is_finite() || tan <= 0.0 {
            return self.diameter();
        }
        let cone = 2.0 * depth.max(0.0) * tan;
        cone.min(self.shank_radius * 2.0).max(0.0)
    }

    /// The radius of the corner this cutter leaves `depth` mm below its point, mm.
    ///
    /// A cylinder leaves its own radius wherever it cuts. A cone leaves the footprint its flanks
    /// have reached at that depth — which is why a pointed bit cannot leave a square internal
    /// corner however fast it spins: the corner it can cut is the cone's own circle, drafted.
    fn corner_at(&self, depth: f64) -> f64 {
        if self.is_pointed() { self.diameter_at(depth) * 0.5 } else { self.corner_reach }
    }
}

/// The rack, and the rules read off it.
struct Rack {
    cutters: Vec<Cutter>,
}

impl Rack {
    fn of(job: &CamJob) -> Rack {
        let mut cutters: Vec<Cutter> = job
            .tools
            .iter()
            .map(|t| {
                let radius = t.tool.radius().max(0.0);
                let corner = t.corner_radius.unwrap_or_else(|| t.tool.corner());
                // The shank is a fact the job resolved (a setup that states none holds the
                // cutter by its own diameter); a cone can never grow past it.
                let shank_radius = (t.shank.max(0.0) * 0.5).max(radius);
                Cutter {
                    number: t.number,
                    name: t.name.clone(),
                    radius,
                    stated_flute: t.flute_length,
                    flute: t.tool.flute_length,
                    overall: t.overall_length,
                    corner,
                    corner_reach: radius.max(corner),
                    tip_angle: t.tip_angle.filter(|a| a.is_finite() && *a > 0.0 && *a < 180.0),
                    shank_radius,
                }
            })
            .collect();
        cutters.sort_by(|a, b| a.number.cmp(&b.number));
        Rack { cutters }
    }

    fn smallest_radius(&self) -> Option<f64> {
        self.cutters.iter().map(|c| c.radius).reduce(f64::min)
    }

    /// The narrowest internal corner any cutter of the rack can leave, mm.
    fn corner_reach(&self) -> Option<f64> {
        self.cutters.iter().map(|c| c.corner_reach).reduce(f64::min)
    }

    /// The cutter that leaves the tightest corner `depth` mm down — its radius and the cutter
    /// itself. A pointed cutter's answer moves with the depth; a cylinder's does not.
    fn corner_at(&self, depth: f64) -> Option<(f64, &Cutter)> {
        self.cutters.iter().map(|c| (c.corner_at(depth), c)).reduce(|a, b| if a.0 <= b.0 { a } else { b })
    }

    /// The narrowest cutting diameter the rack can put on a floor `depth` mm below the surface,
    /// and the cutter that achieves it. This is the number `narrow` compares a floor's widest
    /// inscribed circle against: the bit that really is thinnest down there, cone and all.
    fn narrowest_diameter_at(&self, depth: f64) -> Option<(f64, &Cutter)> {
        self.cutters.iter().map(|c| (c.diameter_at(depth), c)).reduce(|a, b| if a.0 <= b.0 { a } else { b })
    }

    /// The longest flute the rack states for a cutter that fits a `radius` circle, mm — the number
    /// the reach rule compares the cut with.
    fn longest_flute_fitting(&self, radius: f64) -> Option<(&Cutter, f64)> {
        self.cutters
            .iter()
            .filter(|c| c.radius <= radius + 1e-9)
            .map(|c| (c, c.stated_flute.unwrap_or(c.flute)))
            .reduce(|a, b| if a.1 >= b.1 { a } else { b })
            .filter(|(_, f)| f.is_finite())
    }

    /// The whole rack in the order the ATC holds it.
    fn view(&self) -> Vec<CamMachRack> {
        self.cutters
            .iter()
            .map(|c| CamMachRack {
                number: c.number,
                name: c.name.clone(),
                diameter: c.diameter(),
                flute_mm: c.stated_flute,
                overall_mm: c.overall,
                corner_mm: c.corner,
                corner_reach_mm: c.corner_reach,
            })
            .collect()
    }
}

/// What the caller asked for, validated and filled with the build's defaults.
struct Asked {
    cell: f64,
    wall: f64,
    min_depth: f64,
}

impl Asked {
    fn of(q: &CamMachinabilityParams) -> std::result::Result<Asked, String> {
        let cell = q.cell_mm.unwrap_or(DEFAULT_CELL_MM);
        if !cell.is_finite() || !(MIN_CELL_MM..=MAX_CELL_MM).contains(&cell) {
            return Err(format!(
                "cell_mm must be a finite number between {MIN_CELL_MM} and {MAX_CELL_MM} mm: `{cell}` is not a cell size a surface can be read at"
            ));
        }
        let wall = q.wall_mm.unwrap_or(DEFAULT_WALL_MM);
        if !wall.is_finite() || wall <= 0.0 || wall > 20.0 {
            return Err(format!("wall_mm must be a finite thickness between 0 and 20 mm: `{wall}` is not a wall"));
        }
        let min_depth = q.min_depth_mm.unwrap_or(DEFAULT_MIN_DEPTH_MM);
        if !min_depth.is_finite() || min_depth < 0.0 || min_depth > 100.0 {
            return Err(format!("min_depth_mm must be a finite depth between 0 and 100 mm: `{min_depth}` is not a depth"));
        }
        Ok(Asked { cell, wall, min_depth })
    }
}

/// Everything one run accumulates: the findings, and one line per check with what it looked at.
struct Report {
    findings: Vec<CamMachFinding>,
    checks: Vec<CamMachCheck>,
    /// Where a point in the stock frame sits in the part's own coordinates.
    frame: StockFrame,
}

impl Report {
    fn new(frame: StockFrame) -> Report {
        Report { findings: Vec::new(), checks: Vec::new(), frame }
    }

    /// A point in the stock frame, in the part's own (model) coordinates, mm — the frame the
    /// operator reads off the drawing he will have to change.
    fn at(&self, p: [f64; 3]) -> Vec<f64> {
        vec![p[0] + self.frame.centre.x, p[1] + self.frame.centre.y, p[2] + self.frame.top]
    }

    /// A point on the drawing (model X and Y) at a given height in the stock frame.
    fn at_model(&self, p: P2, z: f64) -> Vec<f64> {
        self.at([p.x, p.y, z])
    }

    /// Close one check's line, with what it found.
    fn check(&mut self, name: &str, before: usize, looked_at: String, skipped: Option<String>) {
        let findings = self.findings.len().saturating_sub(before);
        self.checks.push(CamMachCheck { check: name.to_string(), findings, looked_at, skipped });
    }

    fn skipped(&mut self, name: &str, why: String) {
        self.checks.push(CamMachCheck { check: name.to_string(), findings: 0, looked_at: String::new(), skipped: Some(why) });
    }
}

/// Distance across a circle, in the words a finding uses: `Ø2.00`.
fn dia(diameter: f64) -> String {
    let s = format!("{diameter:.3}");
    format!("Ø{}", s.trim_end_matches('0').trim_end_matches('.'))
}

/// The answer to `cam.machinability`.
pub(super) fn machinability_state(s: &mut Session, p: &Value) -> Result<Value> {
    let started = Instant::now();
    let q: CamMachinabilityParams = parse(CMD, p)?;
    let asked = Asked::of(&q).map_err(|e| bad(CMD, e))?;
    ensure_cam(s)?;
    let Some(job) = s.cam.as_ref() else {
        return Err(bad(
            CMD,
            "there is no CAM job to measure: create one with `cam.job.create` first, because the rack and the blank the part has to be cut from are the job's",
        ));
    };
    let body = body_for_setup(s, job, 0, CMD)?;
    let rack = Rack::of(job);
    if rack.cutters.is_empty() {
        return Err(bad(CMD, "the job's rack is empty: a machinability check needs the cutters the machine owns"));
    }
    let offset = part_offset_of(job, 0);
    let mut report = Report::new(job.frame);

    // One tessellation for every check: the CAM path's own, so a finding and a proven program are
    // statements about one surface.
    let triangles =
        part_triangles(&body, job, asked.cell, offset).map_err(|e| bad(CMD, format!("the part's own surfaces could not be triangulated: {e}")))?;
    if triangles.is_empty() {
        return Err(bad(
            CMD,
            "the part has no triangles to measure: something is wrong with the body, and a verdict about nothing is worse than none",
        ));
    }

    // 1. The stock the job would cut from against the part's own box.
    stock_check(&mut report, job.stock.size, &triangles);

    // 2. Faces that carry no area (the held-STEP lens class) and triangles that are slivers.
    degenerate_check(&mut report, &body, asked.cell);

    // 3. The surface grid: minuscule compared with the stock, built over the part's own box.
    let grid_started = Instant::now();
    let grid = Grid::build(&triangles, asked.cell);
    let grid_built = grid_started.elapsed();
    match &grid {
        Some(g) => {
            undercut_check(&mut report, g);
            wall_check(&mut report, g, asked.wall);
        }
        None => {
            report.skipped("undercut", "the part's box is smaller than one cell, so there are no columns to read".to_string());
            report.skipped("wall", "the part's box is smaller than one cell, so there are no sections to read".to_string());
        }
    }
    let grid_checks = grid_started.elapsed();

    // 4. Pockets, slots and holes: the depth they need, the room they give a cutter, and the
    //    corners their walls meet in.
    let faces_started = Instant::now();
    face_checks(&mut report, &body, job, &rack, &asked, grid.as_ref());
    if std::env::var_os("SC_MACH_DEBUG").is_some() {
        eprintln!("timing: grid build {:?}, +checks {:?}, faces {:?}", grid_built, grid_checks, faces_started.elapsed());
    }

    let failures = report.findings.iter().filter(|f| f.severity == "failure").count();
    let warnings = report.findings.len().saturating_sub(failures);
    let status = if failures > 0 {
        "cannot_cut"
    } else if warnings > 0 {
        "attention"
    } else {
        "ready"
    }
    .to_string();
    let ran = report.checks.iter().filter(|c| c.skipped.is_none()).count();
    let verdict = if report.findings.is_empty() {
        format!("Ready — nothing in this part needs a cutter the rack does not hold ({ran} checks ran).")
    } else {
        format!(
            "{} — {failures} requirement{}, {warnings} warning{}",
            if failures > 0 { "The rack cannot cut this part as drawn" } else { "The rack can cut this part, with care" },
            plural(failures),
            plural(warnings)
        )
    };
    let out = CamMachinabilityResult {
        verdict,
        status,
        findings: report.findings,
        checks: report.checks,
        rack: rack.view(),
        cell_mm: grid.as_ref().map_or(asked.cell, |g| g.cell),
        wall_mm: asked.wall,
        min_depth_mm: asked.min_depth,
        elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
    };
    Ok(serde_json::to_value(out).map_err(|e| bad(CMD, format!("the findings could not be written out: {e}")))?)
}

fn plural(n: usize) -> &'static str {
    if n == 1 { "" } else { "s" }
}

// ── The stock ────────────────────────────────────────────────────────────────────────────────

/// The part's own box against the blank's: a harness that is smaller than the part cannot hold
/// it, and a part that stands outside its blank is not cut from it whatever the numbers say.
fn stock_check(report: &mut Report, stock: [f64; 3], triangles: &[[[f64; 3]; 3]]) {
    let before = report.findings.len();
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for t in triangles {
        for p in t {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
    }
    let size = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    let looked_at = format!(
        "the part {} × {} × {} mm against a {} × {} × {} mm blank",
        fmt2(size[0]),
        fmt2(size[1]),
        fmt2(size[2]),
        fmt2(stock[0]),
        fmt2(stock[1]),
        fmt2(stock[2])
    );
    let mut short = [false; 3];
    for (i, short_axis) in short.iter_mut().enumerate() {
        if !(size[i] > 0.0) || !(size[i] > stock[i] + 1e-6) {
            continue;
        }
        *short_axis = true;
        let axis = ["X", "Y", "Z"][i];
        let low = [lo[0] + report.frame.centre.x, lo[1] + report.frame.centre.y, lo[2] + report.frame.top];
        report.findings.push(CamMachFinding {
            kind: "stock".to_string(),
            severity: "failure".to_string(),
            at: vec![low[0], low[1], low[2]],
            measured: format!("the part is {} mm across in {axis}; the blank is only {} mm", fmt2(size[i]), fmt2(stock[i])),
            rule: format!(
                "a blank has to contain the part's own bounds on every axis; this blank is {} × {} × {} mm",
                fmt2(stock[0]),
                fmt2(stock[1]),
                fmt2(stock[2])
            ),
            cutter_that_would_do_it: None,
            suggestion: format!("make the blank at least {} mm in {axis} (or shrink the part), then plan the job again", fmt2(size[i] + 1.0)),
        });
    }
    // Containment in the plane the cut is planned over: the frame puts Z = 0 at the blank's top,
    // so the blank reaches from -stock.z to 0 and sideways to half each width.
    let half = [stock[0] / 2.0, stock[1] / 2.0];
    for i in 0..2 {
        if short[i] {
            // The blank is already shorter than the part on this axis: "it also stands outside
            // it" is the same complaint twice.
            continue;
        }
        let axis = ["X", "Y"][i];
        let over_lo = -half[i] - lo[i];
        let over_hi = hi[i] - half[i];
        if over_lo <= 1e-6 && over_hi <= 1e-6 {
            continue;
        }
        let side = if over_lo > over_hi { -1.0 } else { 1.0 };
        let worst = over_lo.max(over_hi);
        let at = if i == 0 { [if side < 0.0 { lo[0] } else { hi[0] }, lo[1], hi[2]] } else { [lo[0], if side < 0.0 { lo[1] } else { hi[1] }, hi[2]] };
        report.findings.push(CamMachFinding {
            kind: "stock".to_string(),
            severity: "failure".to_string(),
            at: report.at(at),
            measured: format!("the part stands {} mm past the {axis} edge of the blank", fmt2(worst)),
            rule: format!(
                "the blank's {} {axis} reaches {side:+.2} mm from the frame's centre and the part reaches {:.2} mm",
                fmt2(half[i]),
                if side < 0.0 { lo[i] } else { hi[i] }
            ),
            cutter_that_would_do_it: None,
            suggestion: format!(
                "grow the blank in {axis} or move the part inside it with `stock.part_offset`; the job refuses a cut that starts outside the material"
            ),
        });
    }
    let above = hi[2] - 1e-6;
    if above > 0.0 {
        report.findings.push(CamMachFinding {
            kind: "stock".to_string(),
            severity: "failure".to_string(),
            at: report.at([hi[0], hi[1], hi[2]]),
            measured: format!("the part's top stands {} mm above the top of the blank", fmt2(above)),
            rule: "the frame puts Z = 0 at the blank's top, so no part may reach above it: the cut of the top face would start in air and the rest would be cut from the wrong stock".to_string(),
            cutter_that_would_do_it: None,
            suggestion: format!(
                "give the job at least {} mm of material above the part (its `allowance`) or raise the blank by the same amount",
                fmt2(above + 0.5)
            ),
        });
    }
    let below = -stock[2] - lo[2];
    if below > 1e-6 {
        report.findings.push(CamMachFinding {
            kind: "stock".to_string(),
            severity: "failure".to_string(),
            at: report.at([lo[0], lo[1], lo[2]]),
            measured: format!("the part's floor stands {} mm below the bottom of the blank", fmt2(below)),
            rule: format!("the blank is {} mm deep and the frame stands it on the part's own floor", fmt2(stock[2])),
            cutter_that_would_do_it: None,
            suggestion: "make the blank thicker, or set `part_offset.z` so the part sits on the blank's floor".to_string(),
        });
    }
    report.check("stock", before, looked_at, None);
}

fn fmt2(v: f64) -> String {
    format!("{v:.2}")
}

// ── Degenerate geometry ──────────────────────────────────────────────────────────────────────

/// **What a body's own tessellation carries that no measurement survives**: zero-area faces, and
/// triangles whose area vanishes while their edges do not — the class the held-STEP tessellation
/// bug produced (768 lens faces per file, `t_f85074b1`), which poisoned the area, the corners and
/// the height map downstream.
///
/// Read here for the `degenerate` finding, and by
/// [`refuse_degenerate_body`](super::refuse_degenerate_body) before `cam.job.create` and
/// `cam.plan` trust the body at all: one surface and one set of numbers, so the refusal a worker
/// is given before planning quotes the finding it would have read afterwards.
#[derive(Clone, Debug, Default)]
pub(crate) struct Degenerate {
    /// Every face whose own triangulation encloses no area, by the index `model.faces` prints.
    zero_faces: Vec<usize>,
    /// Where the first of them sits, in the body's own coordinates, mm.
    first_zero_face_at: Option<[f64; 3]>,
    /// Triangles with no area whose longest edge does not vanish.
    slivers: usize,
    /// Triangles the scan read.
    triangles: usize,
    /// Faces the body has, as the face list counts them.
    faces: usize,
    /// The longest edge of any triangle the body has, mm.
    longest_edge_mm: f64,
    /// The first sliver: its ordinal in the tessellation, the face it lies on, and its centroid.
    first_sliver: Option<(usize, usize, [f64; 3])>,
}

impl Degenerate {
    /// Whether anything at all was found.
    pub(crate) fn found(&self) -> bool {
        !self.zero_faces.is_empty() || self.slivers > 0
    }

    /// The index of the face the first sliver lies on — the number `model.faces` prints, so a
    /// worker told it can name the face in anything it sends back to the modelling side.
    pub(crate) fn first_sliver_face(&self) -> Option<usize> {
        self.first_sliver.map(|(_, face, _)| face).filter(|f| *f != usize::MAX)
    }

    /// Zero-area faces, in the words the finding and the refusal both use.
    fn zero_face_measured(&self) -> Option<String> {
        let first = self.zero_faces.first()?;
        Some(format!("{} of {} faces carry zero area, the first being face {first}", self.zero_faces.len(), self.faces))
    }

    /// Vanishing triangles, in the same words, naming the face that carries the first one.
    fn sliver_measured(&self) -> Option<String> {
        if self.slivers == 0 {
            return None;
        }
        let where_ = match self.first_sliver {
            Some((triangle, usize::MAX, _)) => format!(", the first being triangle {triangle} (the importer kept no face map)"),
            Some((triangle, face, _)) => format!(", the first being triangle {triangle} on face {face}"),
            None => String::new(),
        };
        Some(format!(
            "{} of {} triangles have no area and edges up to {:.2} mm long{where_}",
            self.slivers, self.triangles, self.longest_edge_mm
        ))
    }

    /// Every measurement, zero-area faces first.
    fn measured(&self) -> Vec<String> {
        self.zero_face_measured().into_iter().chain(self.sliver_measured()).collect()
    }

    /// **What `cam.job.create` and `cam.plan` say instead of planning on this body**: the
    /// measurement, the face that carries the sliver, what to do about it, and the one deliberate
    /// way past the refusal when the caller has decided to plan on the surface anyway.
    pub(crate) fn refusal(&self, body: &str, override_flag: &str) -> String {
        // Which face to name back to the modelling side: whichever defect the scan actually found
        // (a zero-area face and a sliver triangle are different repairs, and on some bodies only
        // one of the two is present).
        let naming = match (self.zero_faces.first(), self.first_sliver_face()) {
            (Some(face), Some(sliver)) => format!(
                "Face {face} of that body carries no area and face {sliver} carries the sliver, both in the body's own face order \
                 (the numbers `model.faces` prints)."
            ),
            (Some(face), None) => {
                format!("Face {face} is the one that carries no area, in the body's own face order (the number `model.faces` prints).")
            }
            (None, Some(sliver)) => format!(
                "Face {sliver} is the one carrying the sliver, in the body's own face order (the number `model.faces` prints)."
            ),
            (None, None) => String::new(),
        };
        format!(
            "the tessellation of `{body}` is degenerate, and every measurement a plan takes of it would be taken from that surface: {}. \
             A triangle with no area is a crack in the surface, and the height map's parity reads a pair of them as a wall and a hole at once, \
             so a plan built on this body can disagree with `cam.verify` about what the part is — and `inspect.interference` cannot intersect it. \
             `cam.machinability` reports this as its `degenerate` finding with the same numbers. \
             {naming} Re-export the part from the modelling side — the tessellation that makes lens faces is upstream of CAM — then re-import it \
             and plan again. To plan on this tessellation anyway, knowing any plan made from it can be wrong, pass `{override_flag}: true`.",
            self.measured().join("; ")
        )
    }
}

/// **Read a body's own tessellation for the defects above**, in the body's coordinates and at the
/// chord tolerance `cell_mm` asks for — the tolerance
/// [`part_triangles`](super::part_triangles) meshes at, so this is the surface a plan and a
/// `cam.verify` target are built on rather than a second opinion about it.
pub(crate) fn body_degenerate(body: &ModelBody, cell_mm: f64) -> std::result::Result<Degenerate, String> {
    // The face list's own tolerance: a face that encloses no area does so whatever chord the
    // surface is read at, and this is the number `model.faces` and every CAM face reader use.
    let size = body.body.size();
    let tol = (size * 2e-3).max(1e-9);
    let faces = body.body.faces(tol).map_err(|e| format!("the body's faces could not be measured: {e}"))?;
    let mesh = body
        .body
        .mesh(&solidcraft_kernel::MeshTolerance::chord(super::part_tessellation_tol(cell_mm)))
        .map_err(|e| format!("the body's surfaces could not be triangulated: {e}"))?;
    let mut triangles: Vec<[[f64; 3]; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut face_of: Vec<usize> = Vec::with_capacity(mesh.triangles.len());
    for (k, t) in mesh.triangles.iter().enumerate() {
        let (Some(a), Some(b), Some(c)) = (mesh.positions.get(t[0] as usize), mesh.positions.get(t[1] as usize), mesh.positions.get(t[2] as usize))
        else {
            continue;
        };
        triangles.push([[a.x, a.y, a.z], [b.x, b.y, b.z], [c.x, c.y, c.z]]);
        face_of.push(mesh.tri_face.get(k).copied().map_or(usize::MAX, |f| f as usize));
    }
    Ok(degenerate_of(&faces, &triangles, &face_of, body.body.face_count()))
}

/// The scan itself, over a face list and a triangulation already read.
fn degenerate_of(faces: &[solidcraft_kernel::FaceInfo], triangles: &[[[f64; 3]; 3]], face_of: &[usize], face_count: usize) -> Degenerate {
    let mut out = Degenerate { triangles: triangles.len(), faces: face_count, ..Degenerate::default() };
    for f in faces {
        if !(f.area > 1e-9) && f.area.is_finite() {
            out.zero_faces.push(f.index);
            if out.first_zero_face_at.is_none() {
                out.first_zero_face_at = Some([f.centroid.x, f.centroid.y, f.centroid.z]);
            }
        }
    }
    // Vanishing triangles: three points that are not three points. The lens faces arrive as
    // triangles with a long edge and almost no area, and they poison a rasteriser's parity.
    for (k, t) in triangles.iter().enumerate() {
        let (a, b, c) = (t[0], t[1], t[2]);
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cross = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]];
        let area = 0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        let longest = ab[0].hypot(ab[1]).hypot(ab[2]).max(ac[0].hypot(ac[1]).hypot(ac[2]));
        out.longest_edge_mm = out.longest_edge_mm.max(longest).max((c[0] - b[0]).hypot(c[1] - b[1]).hypot(c[2] - b[2]));
        if area <= 1e-9 && longest > 1e-3 {
            out.slivers += 1;
            if out.first_sliver.is_none() {
                let centroid = [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0];
                out.first_sliver = Some((k, face_of.get(k).copied().unwrap_or(usize::MAX), centroid));
            }
        }
    }
    out
}

/// **Refuse a body whose own tessellation is broken**, in the words of the finding: the gate
/// `cam.job.create` and `cam.plan` pass before either trusts a measurement of it.
///
/// A body that cannot be measured at all is refused too, and for the same reason: a plan made
/// without looking at the surface would be a plan with no statement behind it.
pub(crate) fn refuse_degenerate_body(body: &ModelBody, cmd: &'static str) -> Result<()> {
    let defect = body_degenerate(body, DEFAULT_CELL_MM)
        .map_err(|e| bad(cmd, format!("the body `{}` could not be measured before planning: {e}", body.name)))?;
    if defect.found() {
        return Err(bad(cmd, defect.refusal(&body.name, "allow_degenerate")));
    }
    Ok(())
}

/// The `degenerate` check: the same scan `cam.job.create` and `cam.plan` refuse on, reported as
/// findings with the numbers it measured.
fn degenerate_check(report: &mut Report, body: &ModelBody, cell_mm: f64) {
    let before = report.findings.len();
    let defect = match body_degenerate(body, cell_mm) {
        Ok(d) => d,
        Err(e) => {
            report.skipped("degenerate", e);
            return;
        }
    };
    let mut looked_at = format!("{} faces and {} triangles", defect.faces, defect.triangles);
    // The scan reads the body in its **own** coordinates, which is the frame a finding reports:
    // `Report::at` would shift a point already in it a second time.
    if let Some(measured) = defect.zero_face_measured() {
        let at = defect.first_zero_face_at.map_or_else(|| vec![0.0; 3], |p| p.to_vec());
        report.findings.push(CamMachFinding {
            kind: "degenerate".to_string(),
            severity: "failure".to_string(),
            at,
            measured,
            rule: "every face of a solid encloses an area; a zero-area face is a seam the importer could not split, and every measurement that walks the faces reads it as a wall with no material behind it"
                .to_string(),
            cutter_that_would_do_it: None,
            suggestion: "export the part again from the modelling side (the tessellation bug that produces lens faces is upstream of CAM), then re-import and check".to_string(),
        });
        looked_at = format!("{looked_at}; the first zero-area face is at the place reported");
    }
    if let Some(measured) = defect.sliver_measured() {
        let at = defect.first_sliver.map(|(_, _, p)| p.to_vec()).unwrap_or_else(|| vec![0.0; 3]);
        report.findings.push(CamMachFinding {
            kind: "degenerate".to_string(),
            severity: "failure".to_string(),
            at,
            measured,
            rule: "a triangle with no area is a crack in the surface; the height map's parity reads a pair of them as a wall and a hole at once"
                .to_string(),
            cutter_that_would_do_it: None,
            suggestion: "re-export the part before planning on it: a sliver triangle is not a feature anybody can machine".to_string(),
        });
        looked_at = format!("{looked_at}; {} slivers", defect.slivers);
    }
    report.check("degenerate", before, looked_at, None);
}

// ── The surface grid ────────────────────────────────────────────────────────────────────────

/// One column of the part, top down: what a height map can and cannot say about it.
#[derive(Clone, Copy, Debug, Default)]
struct Column {
    /// The highest material in the column, mm in the stock frame; `NEG_INFINITY` is void.
    top: f64,
    /// The bottom of the highest band (the underside of the visible surface).
    top_lo: f64,
    /// Bands of material in the column: 2+ is more than one roof over a void.
    bands: u16,
    /// The thinnest band of material in the column, mm.
    thin: f64,
    /// The **second** band's range, when the column holds material under a void: the undercut.
    second: Option<(f64, f64)>,
}

impl Column {
    /// Whether the material of this column reaches `z` (either band).
    fn covers(&self, z: f64) -> bool {
        (self.bands > 0 && z <= self.top && z >= self.top_lo) || self.second.is_some_and(|(lo, hi)| z >= lo && z <= hi)
    }
}

/// The part sampled on a square grid: one top surface per column, the bands beneath it, and where
/// the material of the part is at all. This is the one rasterisation every surface check reads.
struct Grid {
    cell: f64,
    /// Stock-frame X and Y of cell (0, 0)'s lower-left corner, mm.
    ox: f64,
    oy: f64,
    nx: usize,
    ny: usize,
    col: Vec<Column>,
    /// The part's own Z range, mm in the stock frame.
    z_lo: f64,
    z_hi: f64,
}

impl Grid {
    /// Rasterise the part's triangles into columns at `cell` (coarsened if the part's box would
    /// need more than [`MAX_CELLS`] of them — the reply prints the cell it really used).
    fn build(triangles: &[[[f64; 3]; 3]], cell: f64) -> Option<Grid> {
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        let (mut z_lo, mut z_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for t in triangles {
            for p in t {
                lo[0] = lo[0].min(p[0]);
                lo[1] = lo[1].min(p[1]);
                hi[0] = hi[0].max(p[0]);
                hi[1] = hi[1].max(p[1]);
                z_lo = z_lo.min(p[2]);
                z_hi = z_hi.max(p[2]);
            }
        }
        if !(lo[0].is_finite() && hi[0] > lo[0] && hi[1] > lo[1]) {
            return None;
        }
        let width = hi[0] - lo[0];
        let height = hi[1] - lo[1];
        let wanted = (width / cell + 2.0) * (height / cell + 2.0);
        let mut cell = if wanted > MAX_CELLS as f64 { (width * height / MAX_CELLS as f64).sqrt().max(cell) } else { cell };
        if !(cell.is_finite() && cell > 0.0) {
            return None;
        }
        // **The real column count, not the ideal one.** `nx` and `ny` each gain a column for the
        // cell they straddle, so a box whose cells fill `MAX_CELLS` squares still lands over the
        // cap — and refusing to read the part at all is a worse answer than reading it a shade
        // coarser. Coarsen until the count the loop will really allocate fits.
        let (nx, ny) = loop {
            let nx = (width / cell).ceil().max(1.0) as usize + 1;
            let ny = (height / cell).ceil().max(1.0) as usize + 1;
            if nx.saturating_mul(ny) <= MAX_CELLS {
                break (nx, ny);
            }
            let grow = ((nx as f64 * ny as f64) / MAX_CELLS as f64).sqrt() * 1.005;
            if !(grow.is_finite() && grow > 1.0) {
                return None;
            }
            cell *= grow;
        };
        let (ox, oy) = (lo[0] - cell * 0.5, lo[1] - cell * 0.5);

        // Two passes: how many crossings each column collects, then the crossings themselves in
        // one arena. A column holds two for a plain solid, four under an overhang, and nothing
        // where the part does not reach.
        let n = nx.saturating_mul(ny);
        let mut counts = vec![0u32; n];
        let mut covered: Vec<bool> = vec![false; triangles.len()];
        for (ti, t) in triangles.iter().enumerate() {
            let Some(range) = cells_of(t, cell, ox, oy, nx, ny) else { continue };
            for j in range[1]..=range[3] {
                let y = oy + (j as f64 + 0.5) * cell;
                // Only the cells this row actually crosses: a long sliver's bounding box is the
                // whole part, its footprint at one row is a few cells.
                let Some((x0, x1)) = span_at(t, y) else { continue };
                let (i0, i1) = columns_in(x0, x1, ox, cell, nx);
                for i in i0.max(range[0])..=i1.min(range[2]) {
                    let x = ox + (i as f64 + 0.5) * cell;
                    if point_in_triangle(t, x, y).is_some() {
                        if let Some(c) = counts.get_mut(j * nx + i) {
                            *c = c.saturating_add(1);
                            if let Some(slot) = covered.get_mut(ti) {
                                *slot = true;
                            }
                        }
                    }
                }
            }
        }
        let mut offs = vec![0usize; n + 1];
        for i in 0..n {
            offs[i + 1] = offs[i] + counts.get(i).copied().unwrap_or(0) as usize;
        }
        let total = *offs.last().unwrap_or(&0);
        let mut zs = vec![0.0f64; total];
        let mut cursor = offs.clone();
        for (ti, t) in triangles.iter().enumerate() {
            if covered.get(ti).is_none_or(|c| !*c) {
                continue;
            }
            let Some(range) = cells_of(t, cell, ox, oy, nx, ny) else { continue };
            for j in range[1]..=range[3] {
                let y = oy + (j as f64 + 0.5) * cell;
                let Some((x0, x1)) = span_at(t, y) else { continue };
                let (i0, i1) = columns_in(x0, x1, ox, cell, nx);
                for i in i0.max(range[0])..=i1.min(range[2]) {
                    let x = ox + (i as f64 + 0.5) * cell;
                    let Some(z) = point_in_triangle(t, x, y) else { continue };
                    let idx = j * nx + i;
                    if let Some(at) = cursor.get_mut(idx).filter(|a| **a < offs.get(idx + 1).copied().unwrap_or(0)) {
                        if let Some(slot) = zs.get_mut(*at) {
                            *slot = z;
                        }
                        *at += 1;
                    }
                }
            }
        }

        let mut col = vec![Column { top: f64::NEG_INFINITY, top_lo: f64::NEG_INFINITY, bands: 0, thin: f64::INFINITY, second: None }; n];
        let mut scratch: Vec<f64> = Vec::with_capacity(16);
        for idx in 0..n {
            let (a, b) = (offs.get(idx).copied().unwrap_or(0), offs.get(idx + 1).copied().unwrap_or(0));
            if b <= a || b > zs.len() {
                continue;
            }
            scratch.clear();
            scratch.extend_from_slice(zs.get(a..b).unwrap_or(&[]));
            scratch.sort_by(f64::total_cmp);
            // One surface where two triangles meet along their shared edge.
            let mut merged: Vec<f64> = Vec::with_capacity(scratch.len());
            for z in &scratch {
                if merged.last().is_none_or(|last| (*z - *last).abs() > MERGE_MM) {
                    merged.push(*z);
                }
            }
            let pairs = merged.len() / 2;
            let mut ranges: Vec<(f64, f64)> = Vec::new();
            for k in 0..pairs {
                let (Some(&z0), Some(&z1)) = (merged.get(2 * k), merged.get(2 * k + 1)) else { continue };
                if z1 - z0 <= 1e-5 {
                    continue;
                }
                ranges.push((z0, z1));
            }
            if ranges.is_empty() {
                continue;
            }
            let bands = u16::try_from(ranges.len()).unwrap_or(u16::MAX);
            let thin = ranges.iter().map(|(a, b)| b - a).fold(f64::INFINITY, f64::min);
            let (top, top_lo) = ranges.last().map_or((f64::NEG_INFINITY, f64::NEG_INFINITY), |(lo, hi)| (*hi, *lo));
            let second = if ranges.len() >= 2 { ranges.get(ranges.len() - 2).copied() } else { None };
            if let Some(slot) = col.get_mut(idx) {
                *slot = Column { top, top_lo, bands, thin, second };
            }
        }
        Some(Grid { cell, ox, oy, nx, ny, col, z_lo, z_hi })
    }

    fn idx(&self, i: usize, j: usize) -> Option<usize> {
        (i < self.nx && j < self.ny).then(|| j * self.nx + i)
    }

    fn column(&self, i: usize, j: usize) -> Option<&Column> {
        self.idx(i, j).and_then(|k| self.col.get(k))
    }

    fn cell_of(&self, p: P2) -> Option<(usize, usize)> {
        let fx = (p.x - self.ox) / self.cell - 0.5;
        let fy = (p.y - self.oy) / self.cell - 0.5;
        if !fx.is_finite() || !fy.is_finite() || fx < 0.0 || fy < 0.0 {
            return None;
        }
        let (i, j) = (fx.round() as usize, fy.round() as usize);
        (i < self.nx && j < self.ny).then_some((i, j))
    }

    /// The highest material under a point, also searching the eight neighbours: a boundary probe
    /// landing one cell outside the part is still reading the part's own wall.
    fn top_near(&self, p: P2, reach: usize) -> f64 {
        let Some((i, j)) = self.cell_of(p) else { return f64::NEG_INFINITY };
        let mut best = f64::NEG_INFINITY;
        for dj in -i64::try_from(reach).unwrap_or(0)..=i64::try_from(reach).unwrap_or(0) {
            for di in -i64::try_from(reach).unwrap_or(0)..=i64::try_from(reach).unwrap_or(0) {
                let (Ok(ii), Ok(jj)) = (usize::try_from(i as i64 + di), usize::try_from(j as i64 + dj)) else { continue };
                if let Some(c) = self.column(ii, jj) {
                    best = best.max(c.top);
                }
            }
        }
        best
    }

    fn cells(&self) -> usize {
        self.nx.saturating_mul(self.ny)
    }
}

/// The x range a triangle covers at height `y`, mm: where a horizontal line crosses its edges.
/// `None` when the line misses the triangle altogether.
fn span_at(t: &[[f64; 3]; 3], y: f64) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for k in 0..3 {
        let (Some(a), Some(b)) = (t.get(k), t.get((k + 1) % 3)) else { continue };
        if (a[1] - y) * (b[1] - y) <= 0.0 && (a[1] - b[1]).abs() > 1e-12 {
            let s = (y - a[1]) / (b[1] - a[1]);
            let x = a[0] + (b[0] - a[0]) * s;
            lo = lo.min(x);
            hi = hi.max(x);
        }
    }
    (hi >= lo).then_some((lo, hi))
}

/// The column indices whose centres lie in `[x0, x1]`, clamped to the grid.
fn columns_in(x0: f64, x1: f64, ox: f64, cell: f64, nx: usize) -> (usize, usize) {
    let i0 = (((x0 - ox) / cell) - 0.5).ceil().max(0.0) as usize;
    let i1 = (((x1 - ox) / cell) - 0.5).floor().max(0.0) as usize;
    (i0.min(nx.saturating_sub(1)), i1.min(nx.saturating_sub(1)))
}

/// The cell range a triangle's XY box touches, as `[i0, j0, i1, j1]`.
fn cells_of(t: &[[f64; 3]; 3], cell: f64, ox: f64, oy: f64, nx: usize, ny: usize) -> Option<[usize; 4]> {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in t {
        lo[0] = lo[0].min(p[0]);
        lo[1] = lo[1].min(p[1]);
        hi[0] = hi[0].max(p[0]);
        hi[1] = hi[1].max(p[1]);
    }
    if !(lo[0].is_finite() && hi[0].is_finite()) {
        return None;
    }
    let i0 = (((lo[0] - ox) / cell) - 0.5).floor().max(0.0) as usize;
    let j0 = (((lo[1] - oy) / cell) - 0.5).floor().max(0.0) as usize;
    let i1 = (((hi[0] - ox) / cell) - 0.5).ceil().max(0.0) as usize;
    let j1 = (((hi[1] - oy) / cell) - 0.5).ceil().max(0.0) as usize;
    (i0 < nx && j0 < ny).then_some([i0.min(nx - 1), j0.min(ny - 1), i1.min(nx - 1), j1.min(ny - 1)])
}

/// The z at which a vertical line through `(x, y)` meets a triangle, if it does. A horizontal
/// triangle is the only kind a height map cares about; a vertical one projects to a line and
/// answers nothing.
fn point_in_triangle(t: &[[f64; 3]; 3], x: f64, y: f64) -> Option<f64> {
    let (a, b, c) = (t[0], t[1], t[2]);
    let e0 = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
    let e1 = (c[0] - b[0]) * (y - b[1]) - (c[1] - b[1]) * (x - b[0]);
    let e2 = (a[0] - c[0]) * (y - c[1]) - (a[1] - c[1]) * (x - c[0]);
    let eps = -1e-12;
    if !((e0 >= eps && e1 >= eps && e2 >= eps) || (e0 <= -eps && e1 <= -eps && e2 <= -eps)) {
        return None;
    }
    let cross = [
        (b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]),
        (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]),
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]),
    ];
    if cross[2].abs() <= 1e-12 {
        return None;
    }
    Some(a[2] - (cross[0] * (x - a[0]) + cross[1] * (y - a[1])) / cross[2])
}

/// The eight neighbours of a cell, as `(dx, dy)`: the flood of a band and the peak test both use it.
const NEIGHBOURS8: [(i64, i64); 8] = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)];

/// **Exact Euclidean distance**, in cells, from every cell of `mask` to the nearest cell that is
/// not in it: the thickness of the material at that place, halved.
///
/// Felzenszwalb and Huttenlocher's separable squared-distance transform: one pass along the rows,
/// one along the columns, each an O(n) lower envelope of parabolas. Exact, not a chamfer
/// approximation — a 0.8 mm wall measured on a 0.2 mm grid is 0.8 mm and not 0.73.
fn distance_to_void(mask: &[bool], nx: usize, ny: usize) -> Vec<f64> {
    let n = nx.saturating_mul(ny);
    let big = (n as f64) * 4.0 + 1.0;
    let mut f: Vec<f64> = (0..n).map(|k| if mask.get(k).copied().unwrap_or(false) { big } else { 0.0 }).collect();
    let mut buf: Vec<f64> = Vec::with_capacity(nx.max(ny));
    for j in 0..ny {
        buf.clear();
        buf.extend((0..nx).filter_map(|i| f.get(j * nx + i).copied()));
        dt1d(&mut buf);
        for (i, v) in buf.iter().enumerate() {
            if let Some(slot) = f.get_mut(j * nx + i) {
                *slot = *v;
            }
        }
    }
    for i in 0..nx {
        buf.clear();
        buf.extend((0..ny).filter_map(|j| f.get(j * nx + i).copied()));
        dt1d(&mut buf);
        for (j, v) in buf.iter().enumerate() {
            if let Some(slot) = f.get_mut(j * nx + i) {
                *slot = *v;
            }
        }
    }
    f.into_iter().map(|v| if v.is_finite() { v.sqrt() } else { f64::INFINITY }).collect()
}

/// One dimension of [`distance_to_void`]: the lower envelope of `f[q] + (x - q)²`, in place.
fn dt1d(f: &mut [f64]) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let big = (n as f64) * 4.0 + 1.0;
    for v in f.iter_mut() {
        if !v.is_finite() {
            *v = big;
        }
    }
    // Parabola vertex indices and the x where each becomes the lowest.
    let mut v: Vec<usize> = Vec::with_capacity(n);
    let mut start: Vec<f64> = Vec::with_capacity(n);
    v.push(0);
    start.push(f64::NEG_INFINITY);
    for q in 1..n {
        let fq = f.get(q).copied().unwrap_or(big);
        loop {
            let Some(&vk) = v.last() else { break };
            let denom = 2.0 * (q as f64 - vk as f64);
            if denom.abs() <= 1e-12 {
                v.pop();
                start.pop();
                continue;
            }
            let fv = f.get(vk).copied().unwrap_or(big);
            let s = (fq + (q * q) as f64 - fv - (vk * vk) as f64) / denom;
            if s <= *start.last().unwrap_or(&f64::NEG_INFINITY) {
                v.pop();
                start.pop();
            } else {
                v.push(q);
                start.push(s);
                break;
            }
        }
        if v.is_empty() {
            v.push(q);
            start.push(f64::NEG_INFINITY);
        }
    }
    let mut k = 0usize;
    for q in 0..n {
        while start.get(k + 1).is_some_and(|s| *s <= q as f64) {
            k += 1;
        }
        let vk = v.get(k).copied().unwrap_or(0);
        let fv = f.get(vk).copied().unwrap_or(big);
        let d = fv + (q as f64 - vk as f64) * (q as f64 - vk as f64);
        if let Some(slot) = f.get_mut(q) {
            *slot = slot.min(d);
        }
    }
}

// ── Undercuts ───────────────────────────────────────────────────────────────────────────────

/// Columns that hold material under a void: the height map can only remember the top one, so a
/// surface pass (waterline, raster, pencil, `rough3d`) silently leaves the rest where it is.
/// The band a column hides under a void, when it hides one: `(floor, ceiling)` in the stock frame.
/// A band no thicker than the merge tolerance is two faces of one surface, not a cavity.
fn hidden_band(c: &Column) -> Option<(f64, f64)> {
    c.second.filter(|(lo, hi)| hi - lo > MERGE_MM)
}

/// **One place of the part a height field cannot hold**: a connected run of columns that carry
/// material under a void. `x, y` is the centroid of the run, in the stock frame; `ceiling` is the
/// underside of the material above it and `floor` the top of the material below it, in the same
/// frame (z = 0 at the top of the blank, so both are negative).
///
/// This is the measurement `cam.machinability`'s `undercut` check and `cam.verify`'s own finding
/// both read, so the two can never disagree about what an undercut is or how big it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct HiddenRegion {
    /// Columns in the run. `area_mm2` is this many cells at the scan's own cell.
    pub cells: usize,
    pub area_mm2: f64,
    pub x: f64,
    pub y: f64,
    pub ceiling: f64,
    pub floor: f64,
}

impl HiddenRegion {
    /// How far under the stock top the material the map forgets begins, mm.
    pub fn roof_depth(&self) -> f64 {
        -self.ceiling
    }

    /// The band's own vertical thickness, mm: how much material the map forgets.
    pub fn thickness(&self) -> f64 {
        (self.ceiling - self.floor).max(0.0)
    }
}

/// **One face of the part that hangs over air**: a surface whose outward direction is down, with
/// the part's own material above it and nothing under it, at a height above the part's own
/// underside.
///
/// This is the class the band scan cannot see, and it is a fact about the *silhouette*, not about a
/// column's bands: a shelf, a ledge, a dovetail in profile, an undercut whose mouth faces sideways
/// under no roof at all. The column through such a face holds exactly one band — the shelf itself —
/// so `hidden_band` says nothing about it. What makes it an undercut is that a cutter descending
/// from above the stock meets the shelf's own top before it can reach the face underneath.
///
/// `x, y, z` is the centroid of the run, in the stock frame (z = 0 at the top of the blank, so a
/// face below the top is at a negative z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct OverhangRegion {
    /// Cells in the run. `area_mm2` is this many cells at the scan's own cell.
    pub cells: usize,
    pub area_mm2: f64,
    pub x: f64,
    pub y: f64,
    /// Mean height of the face, in the stock frame.
    pub z: f64,
}

impl OverhangRegion {
    /// How far under the stock top the overhanging face sits, mm.
    pub fn depth(&self) -> f64 {
        -self.z
    }
}

/// What one scan of a part's triangles found, and what looking cost.
#[derive(Clone, Debug)]
pub(crate) struct HiddenScan {
    /// Largest run first: columns holding material under a void.
    pub regions: Vec<HiddenRegion>,
    /// Largest run first: faces hanging over air. The silhouette class — one band per column, so
    /// the runs above cannot see them.
    pub overhangs: Vec<OverhangRegion>,
    /// The cell the part was really scanned at, mm — coarsened from the one asked for when the
    /// part's own box would need more than [`MAX_CELLS`] columns.
    pub cell_mm: f64,
    /// Columns walked.
    pub columns: usize,
    /// Wall-clock cost of the scan, ms. Reported beside the finding (and in `cam.verify`'s
    /// `limits`) because the card that added the check owes the operator the price of it.
    pub ms: f64,
}

/// **The part read for the one thing a height field cannot hold.**
///
/// The product's stock model is a height field: one Z per column. A column that holds material
/// under a void is invisible to it by construction — every surface pass reads the highest band and
/// leaves the rest — so the only honest thing a 2.5-D check can do about an undercut is detect it,
/// measure it and say so. This is that measurement: the part's own tessellation (the CAM path's
/// own triangles, in the stock frame), rasterised into columns, each column's material intervals
/// read off its ray crossings, and the columns holding more than one interval flooded into
/// connected runs.
///
/// It is deliberately a **separate** rasterisation from [`cam_verify::Target::build`], which keeps
/// one top and one bottom per column on purpose: the target is what the cut is judged against, and
/// widening it to hold bands would change every judgement downstream. Nothing here feeds a cut —
/// it feeds a finding.
pub(crate) fn hidden_regions(triangles: &[[[f64; 3]; 3]], cell: f64) -> Option<HiddenScan> {
    let started = Instant::now();
    let grid = Grid::build(triangles, cell)?;
    let regions = hidden_regions_of(&grid);
    let overhangs = overhangs_of(&grid, triangles);
    Some(HiddenScan { regions, overhangs, cell_mm: grid.cell, columns: grid.cells(), ms: started.elapsed().as_secs_f64() * 1000.0 })
}

/// How horizontal a face must be before the air under it is a question: the cosine of 60°, so a face
/// within 60° of level is read and a wall (or a face near-vertical) is not. A wall is neither a roof
/// nor a floor, and no cutter comes down onto it. The sign is deliberately *not* consulted — this
/// build's triangle soups are wound both ways, and the column already says which side the material
/// is on, so "level" is the question and the column answers "hanging".
const OVERHANG_FLAT: f64 = 0.5;

/// **The part's silhouette, read for what a column's bands cannot say.**
///
/// The band scan above finds material *under a void*: a column with two bands. A re-entrant wall —
/// a shelf, a ledge, a dovetail in profile, an undercut whose mouth faces sideways under no roof —
/// has **one** band per column and is invisible to it. Geometrically the two differ in one way:
/// the shelf's own underside faces down into air, and the stock above it is solid part, so a cutter
/// dropping from above the stock hits the shelf's top before it can reach the face underneath.
///
/// So the test is made on the faces, not on the columns: for every triangle more horizontal than
/// vertical, the column under its own cells says whether the part's material is directly **above**
/// that face and nothing directly **below** it. Winding is not trusted — this build's fixtures are
/// wound both ways and a kernel's tessellation is not guaranteed to agree with them — so up-against-
/// down comes from the column, and the triangle contributes only its slope and its footprint.
///
/// A face within one cell of the part's own underside is the part's bottom, not an overhang, and a
/// column that already holds a hidden band is left to [`hidden_regions_of`] so a T-slot's roof is
/// named once and not twice.
fn overhangs_of(grid: &Grid, triangles: &[[[f64; 3]; 3]]) -> Vec<OverhangRegion> {
    let n = grid.cells();
    let mut sum_z = vec![0.0f64; n];
    let mut hits = vec![0u32; n];
    // Half a cell of slack, floored so a coarse scan still separates a shelf from the roof over it.
    let eps = (grid.cell * 0.5).max(MERGE_MM * 4.0);
    for t in triangles {
        let Some(slope) = face_down_slope(t) else { continue };
        if slope.abs() < OVERHANG_FLAT {
            continue;
        }
        let Some(range) = cells_of(t, grid.cell, grid.ox, grid.oy, grid.nx, grid.ny) else { continue };
        for j in range[1]..=range[3] {
            let y = grid.oy + (j as f64 + 0.5) * grid.cell;
            let Some((x0, x1)) = span_at(t, y) else { continue };
            let (i0, i1) = columns_in(x0, x1, grid.ox, grid.cell, grid.nx);
            for i in i0.max(range[0])..=i1.min(range[2]) {
                let x = grid.ox + (i as f64 + 0.5) * grid.cell;
                let Some(z) = point_in_triangle(t, x, y) else { continue };
                let Some(k) = grid.idx(i, j) else { continue };
                let Some(c) = grid.col.get(k) else { continue };
                if c.bands == 0 || c.second.is_some() {
                    continue;
                }
                if z <= grid.z_lo + grid.cell {
                    continue;
                }
                if c.covers(z + eps) && !c.covers(z - eps) {
                    if let (Some(s), Some(h)) = (sum_z.get_mut(k), hits.get_mut(k)) {
                        *s += z;
                        *h = h.saturating_add(1);
                    }
                }
            }
        }
    }

    let mut seen = vec![false; n];
    let mut regions: Vec<OverhangRegion> = Vec::new();
    for j in 0..grid.ny {
        for i in 0..grid.nx {
            let Some(k) = grid.idx(i, j) else { continue };
            if seen.get(k).copied().unwrap_or(true) || hits.get(k).copied().unwrap_or(0) == 0 {
                continue;
            }
            let mut queue = VecDeque::new();
            queue.push_back((i, j));
            if let Some(slot) = seen.get_mut(k) {
                *slot = true;
            }
            let (mut count, mut sx, mut sy, mut sz) = (0usize, 0.0, 0.0, 0.0);
            while let Some((ci, cj)) = queue.pop_front() {
                let Some(ck) = grid.idx(ci, cj) else { continue };
                let Some(h) = hits.get(ck) else { continue };
                if *h == 0 {
                    continue;
                }
                count += 1;
                sx += grid.ox + (ci as f64 + 0.5) * grid.cell;
                sy += grid.oy + (cj as f64 + 0.5) * grid.cell;
                sz += sum_z.get(ck).copied().unwrap_or(0.0) / f64::from(*h);
                for (di, dj) in NEIGHBOURS8 {
                    let (Ok(ni), Ok(nj)) = (usize::try_from(ci as i64 + di), usize::try_from(cj as i64 + dj)) else { continue };
                    let Some(nk) = grid.idx(ni, nj) else { continue };
                    if seen.get(nk).copied().unwrap_or(true) {
                        continue;
                    }
                    if hits.get(nk).copied().unwrap_or(0) > 0 {
                        if let Some(slot) = seen.get_mut(nk) {
                            *slot = true;
                        }
                        queue.push_back((ni, nj));
                    }
                }
            }
            if count >= UNDERCUT_CELLS {
                let cnt = count as f64;
                regions.push(OverhangRegion { cells: count, area_mm2: cnt * grid.cell * grid.cell, x: sx / cnt, y: sy / cnt, z: sz / cnt });
            }
        }
    }
    regions.sort_by_key(|r| std::cmp::Reverse(r.cells));
    regions
}

/// A triangle's normal's Z, unit-scaled — its slope against the horizontal, sign and all. `None`
/// for a triangle with no area (no direction to read).
fn face_down_slope(t: &[[f64; 3]; 3]) -> Option<f64> {
    let ab = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
    let ac = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
    let n = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    (len > 1e-12).then(|| n[2] / len)
}

/// The runs of columns hiding material under a void, largest first: the flood both the
/// `undercut` check and `cam.verify` read. A run of fewer than [`UNDERCUT_CELLS`] columns is a
/// seam in the tessellation or hairline material, not a region anything could be cut into.
fn hidden_regions_of(grid: &Grid) -> Vec<HiddenRegion> {
    let mut seen = vec![false; grid.cells()];
    let mut regions: Vec<HiddenRegion> = Vec::new();
    for j in 0..grid.ny {
        for i in 0..grid.nx {
            let Some(k) = grid.idx(i, j) else { continue };
            if seen.get(k).copied().unwrap_or(true) {
                continue;
            }
            let Some(c) = grid.col.get(k) else { continue };
            if hidden_band(c).is_none() {
                continue;
            }
            // Flood one cavity: every neighbouring column that hides material under a void.
            let mut queue = VecDeque::new();
            queue.push_back((i, j));
            if let Some(slot) = seen.get_mut(k) {
                *slot = true;
            }
            let (mut count, mut sx, mut sy) = (0usize, 0.0, 0.0);
            // Mean height of the region's roof and its underside, in the stock frame (z = 0 at the top).
            let (mut ceiling_z, mut floor_z) = (0.0f64, 0.0f64);
            while let Some((ci, cj)) = queue.pop_front() {
                let Some(ck) = grid.idx(ci, cj) else { continue };
                let Some(cc) = grid.col.get(ck) else { continue };
                let Some((floor, ceiling)) = hidden_band(cc) else { continue };
                count += 1;
                sx += grid.ox + (ci as f64 + 0.5) * grid.cell;
                sy += grid.oy + (cj as f64 + 0.5) * grid.cell;
                ceiling_z += ceiling;
                floor_z += floor;
                if std::env::var_os("SC_MACH_DEBUG").is_some() && count == 1 {
                    eprintln!("undercut column top={:.3} top_lo={:.3} second={:?} bands={}", cc.top, cc.top_lo, cc.second, cc.bands);
                }
                for (di, dj) in NEIGHBOURS8 {
                    let (Ok(ni), Ok(nj)) = (usize::try_from(ci as i64 + di), usize::try_from(cj as i64 + dj)) else { continue };
                    let Some(nk) = grid.idx(ni, nj) else { continue };
                    if seen.get(nk).copied().unwrap_or(true) {
                        continue;
                    }
                    if grid.col.get(nk).and_then(hidden_band).is_some() {
                        if let Some(slot) = seen.get_mut(nk) {
                            *slot = true;
                        }
                        queue.push_back((ni, nj));
                    }
                }
            }
            if count >= UNDERCUT_CELLS {
                regions.push(HiddenRegion {
                    cells: count,
                    area_mm2: count as f64 * grid.cell * grid.cell,
                    x: sx / count as f64,
                    y: sy / count as f64,
                    ceiling: ceiling_z / count as f64,
                    floor: floor_z / count as f64,
                });
            }
        }
    }
    regions.sort_by_key(|r| std::cmp::Reverse(r.cells));
    regions
}

/// Material the height map cannot represent: a band of the part sitting under a void, which every
/// surface pass (waterline, raster, pencil and `rough3d`) is blind to because a column remembers
/// only its highest band.
fn undercut_check(report: &mut Report, grid: &Grid) {
    let before = report.findings.len();
    let regions = hidden_regions_of(grid);
    let looked_at = format!("{} columns at {} mm", grid.cells(), fmt2(grid.cell));
    let listed = regions.len().min(MAX_FINDINGS);
    for r in regions.iter().take(listed) {
        let area = r.area_mm2;
        let thickness = r.thickness();
        report.findings.push(CamMachFinding {
            kind: "undercut".to_string(),
            severity: "failure".to_string(),
            at: report.at([r.x, r.y, r.ceiling]),
            measured: format!(
                "{} mm² of material sits under a void, its roof about {} mm below the stock top and its underside about {} mm down: {} mm that nothing above can reach",
                fmt2(area),
                fmt2(r.roof_depth()),
                fmt2(-r.floor),
                fmt2(thickness)
            ),
            rule: "a height map holds one top per column: waterline, raster, pencil and `rough3d` all read the highest band, so material under a void is never planned to come off".to_string(),
            cutter_that_would_do_it: Some(
                "no cutter helps while this side is up: the opening is on the far side of the part".to_string(),
            ),
            suggestion: format!(
                "turn the part over or index it on the fourth axis so this opening faces the spindle, then plan a setup on the face it exposes; {} mm² of material is unreachable as clamped",
                fmt2(area)
            ),
        });
    }
    let mut looked = looked_at;
    if regions.len() > listed {
        looked.push_str(&format!("; {} regions, the {} largest listed", regions.len(), listed));
    }
    report.check("undercut", before, looked, None);
}

// ── Walls ──────────────────────────────────────────────────────────────────────────────────

/// Walls thinner than the caller's threshold: a column whose material is a thin band (a floor or
/// a web), and a ridge standing proud whose top is narrower than the threshold (a fin or a wall).
fn wall_check(report: &mut Report, grid: &Grid, wall: f64) {
    let before = report.findings.len();
    let mut seen = vec![false; grid.cells()];
    let mut thinnest = f64::INFINITY;
    let mut count = 0usize;

    // Vertical: the thinnest band of a column.
    let mut regions: Vec<(usize, f64, f64, f64, f64)> = Vec::new();
    for j in 0..grid.ny {
        for i in 0..grid.nx {
            let Some(k) = grid.idx(i, j) else { continue };
            if seen.get(k).copied().unwrap_or(true) {
                continue;
            }
            let Some(c) = grid.col.get(k) else { continue };
            if !(c.thin <= wall + 1e-9) || c.bands == 0 {
                continue;
            }
            let mut queue = VecDeque::new();
            queue.push_back((i, j));
            if let Some(slot) = seen.get_mut(k) {
                *slot = true;
            }
            let (mut n, mut sx, mut sy, mut thin, mut z) = (0usize, 0.0, 0.0, c.thin, c.top_lo);
            while let Some((ci, cj)) = queue.pop_front() {
                let Some(ck) = grid.idx(ci, cj) else { continue };
                let Some(cc) = grid.col.get(ck) else { continue };
                if !(cc.thin <= wall + 1e-9) || cc.bands == 0 {
                    continue;
                }
                n += 1;
                sx += grid.ox + (ci as f64 + 0.5) * grid.cell;
                sy += grid.oy + (cj as f64 + 0.5) * grid.cell;
                thin = thin.min(cc.thin);
                z = z.max(cc.top_lo);
                for (di, dj) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)] {
                    let (Ok(ni), Ok(nj)) = (usize::try_from(ci as i64 + di), usize::try_from(cj as i64 + dj)) else { continue };
                    let Some(nk) = grid.idx(ni, nj) else { continue };
                    if seen.get(nk).copied().unwrap_or(true) {
                        continue;
                    }
                    if grid.col.get(nk).is_some_and(|nn| nn.thin < wall && nn.bands > 0) {
                        if let Some(slot) = seen.get_mut(nk) {
                            *slot = true;
                        }
                        queue.push_back((ni, nj));
                    }
                }
            }
            if n >= MIN_REGION_CELLS {
                regions.push((n, sx / n as f64, sy / n as f64, thin, z));
            }
        }
    }
    regions.sort_by(|a, b| a.3.total_cmp(&b.3));
    for (rank, r) in regions.iter().enumerate() {
        thinnest = thinnest.min(r.3);
        count += r.0;
        if rank >= MAX_FINDINGS {
            continue;
        }
        let (n, x, y, thin, z) = *r;
        let area = n as f64 * grid.cell * grid.cell;
        report.findings.push(CamMachFinding {
            kind: "wall".to_string(),
            severity: "warning".to_string(),
            at: report.at([x, y, z]),
            measured: format!("a floor or web {} mm thick over {} mm² (threshold {} mm)", fmt2(thin), fmt2(area), fmt2(wall)),
            rule: format!("walls thinner than {:.2} mm bend and ring under a cutter this machine drives; the thinnest band under any column is the measure", wall),
            cutter_that_would_do_it: None,
            suggestion: format!(
                "leave at least {} mm of material here, or plan a light finishing pass with a small stepdown and a sharp cutter and say in the setup sheet that the wall is delicate",
                fmt2(wall)
            ),
        });
    }

    // Horizontal: a wall seen in cross-section. A slice is the mask of where the material is at
    // one height, and the exact distance from every material cell to the nearest void says how
    // thick the material is there. A fin or a standing wall is a place where that distance peaks
    // below half the threshold; a bulk plate's peak is half its own width, so it never reads as a
    // wall. Several slices of one tall wall are folded into one finding by its footprint.
    //
    // `as usize` (rather than `usize::try_from`, which `f64` does not implement) is the conversion
    // here: a NaN or negative ratio saturates to 0 and the clamp lifts it to one slice, which is the
    // degenerate grid's honest reading. **[foreign edit]** this line was corrected only to make the
    // shared tree compile while another card's uncommitted machinability work sat in it.
    let steps = (((grid.z_hi - grid.z_lo) / (2.0 * grid.cell).max(1e-6)).ceil() as usize).clamp(1, 8);
    let span = (grid.z_hi - grid.z_lo).max(0.0);
    let z_slack = (span / steps as f64).max(2.0 * grid.cell) * 1.5;
    let mut slices: Vec<(f64, f64, f64, f64, f64)> = Vec::new(); // width, length, x, y, z
    let mut slice_levels = 0usize;
    for s in 0..steps {
        let z = grid.z_lo + span * (s as f64 + 0.5) / steps as f64;
        let mask: Vec<bool> = grid.col.iter().map(|c| c.covers(z)).collect();
        if !mask.iter().any(|m| *m) {
            if std::env::var_os("SC_MACH_DEBUG").is_some() {
                let c = grid.col.iter().find(|c| c.bands > 0);
                eprintln!(
                    "slice z={z} empty; steps={steps} span={span}; first column: top={:?} lo={:?} bands={:?}",
                    c.map(|c| c.top),
                    c.map(|c| c.top_lo),
                    c.map(|c| c.bands)
                );
            }
            continue;
        }
        slice_levels += 1;
        let dist = distance_to_void(&mask, grid.nx, grid.ny);
        let mut marked = vec![false; grid.cells()];
        for j in 0..grid.ny {
            for i in 0..grid.nx {
                let Some(k) = grid.idx(i, j) else { continue };
                if !mask.get(k).copied().unwrap_or(false) {
                    continue;
                }
                let Some(&d) = dist.get(k) else { continue };
                let width = 2.0 * d * grid.cell;
                if !(width <= wall + 1e-9) || !(d > 0.0) {
                    continue;
                }
                // A peak of the distance field is a place the material is thinnest: the medial
                // axis of a wall, not its skin.
                let mut peak = true;
                for (di, dj) in NEIGHBOURS8 {
                    let (Ok(ni), Ok(nj)) = (usize::try_from(i as i64 + di), usize::try_from(j as i64 + dj)) else { continue };
                    if dist.get(nj * grid.nx + ni).is_some_and(|n| *n > d + 1e-9) {
                        peak = false;
                        break;
                    }
                }
                if peak {
                    if let Some(slot) = marked.get_mut(k) {
                        *slot = true;
                    }
                }
            }
        }
        // One finding per connected wall in this slice.
        let mut seen = vec![false; grid.cells()];
        for j in 0..grid.ny {
            for i in 0..grid.nx {
                let Some(k) = grid.idx(i, j) else { continue };
                if !marked.get(k).copied().unwrap_or(false) || seen.get(k).copied().unwrap_or(true) {
                    continue;
                }
                let mut queue = VecDeque::new();
                queue.push_back((i, j));
                if let Some(slot) = seen.get_mut(k) {
                    *slot = true;
                }
                let (mut n, mut sx, mut sy, mut thin) = (0usize, 0.0, 0.0, f64::INFINITY);
                while let Some((ci, cj)) = queue.pop_front() {
                    let Some(ck) = grid.idx(ci, cj) else { continue };
                    if !marked.get(ck).copied().unwrap_or(false) {
                        continue;
                    }
                    n += 1;
                    sx += grid.ox + (ci as f64 + 0.5) * grid.cell;
                    sy += grid.oy + (cj as f64 + 0.5) * grid.cell;
                    thin = thin.min(2.0 * dist.get(ck).copied().unwrap_or(0.0) * grid.cell);
                    for (di, dj) in NEIGHBOURS8 {
                        let (Ok(ni), Ok(nj)) = (usize::try_from(ci as i64 + di), usize::try_from(cj as i64 + dj)) else { continue };
                        let Some(nk) = grid.idx(ni, nj) else { continue };
                        if seen.get(nk).copied().unwrap_or(true) {
                            continue;
                        }
                        if marked.get(nk).copied().unwrap_or(false) {
                            if let Some(slot) = seen.get_mut(nk) {
                                *slot = true;
                            }
                            queue.push_back((ni, nj));
                        }
                    }
                }
                if n < MIN_REGION_CELLS {
                    continue;
                }
                let x = sx / n as f64;
                let y = sy / n as f64;
                let length = n as f64 * grid.cell;
                // Fold this slice's wall into an earlier one whose footprint it shares: one wall
                // is one finding however many heights it is seen at.
                let near = slices
                    .iter()
                    .position(|(w, _, wx, wy, wz)| (wx - x).hypot(wy - y) <= (w + thin) / 2.0 + 2.0 * grid.cell && (wz - z).abs() <= z_slack);
                if let Some(at) = near {
                    if let Some(slot) = slices.get_mut(at) {
                        if thin < slot.0 {
                            slot.0 = thin;
                        }
                        slot.1 = slot.1.max(length);
                        slot.4 = slot.4.max(z);
                    }
                } else {
                    slices.push((thin, length, x, y, z));
                }
            }
        }
    }
    slices.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (rank, r) in slices.iter().enumerate() {
        thinnest = thinnest.min(r.0);
        count += 1;
        if rank >= MAX_FINDINGS {
            continue;
        }
        let (thin, length, x, y, z) = *r;
        report.findings.push(CamMachFinding {
            kind: "wall".to_string(),
            severity: "warning".to_string(),
            at: report.at([x, y, z]),
            measured: format!(
                "a standing wall {:.2} mm thick and about {} mm long (threshold {} mm, measured to a {} mm cell)",
                thin,
                fmt2(length.max(thin)),
                fmt2(wall),
                fmt2(grid.cell)
            ),
            rule: format!(
                "a wall narrower than {:.2} mm is a spring: it deflects away from the cutter instead of being cut, and the pass that finally reaches it takes it off in one piece",
                wall
            ),
            cutter_that_would_do_it: None,
            suggestion: format!("thicken the wall to {} mm or cut both faces of it in one light pass with a finishing allowance", fmt2(wall)),
        });
    }
    let looked_at = format!(
        "{} columns at {} mm, threshold {} mm, {} slice{} between z {} and {}, {} columns holding material",
        grid.cells(),
        fmt2(grid.cell),
        fmt2(wall),
        slice_levels,
        plural(slice_levels),
        fmt2(grid.z_lo),
        fmt2(grid.z_hi),
        grid.col.iter().filter(|c| c.bands > 0).count()
    );
    if count == 0 {
        report.check("wall", before, looked_at, None);
    } else {
        report.check("wall", before, format!("{looked_at}; the thinnest is {} mm", fmt2(thinnest)), None);
    }
}

// ── Faces: corners, narrowness, depth ──────────────────────────────────────────────────────

/// What one machinable face needs from a cutter: the smallest radius its corners allow, the
/// widest cutter that fits its middle, and how deep it is.
struct FaceNeeds {
    index: usize,
    z: f64,
    /// How far the floor sits below the material's own surface at its rim, mm — the depth a
    /// cutter actually descends **from the surface it met there**. For the top face of a plate
    /// that is 0; for a floor 0.25 mm below the recess it is engraved in it is 0.25, not the
    /// 3.30 mm of stock that also stand above it. A pointed cutter's width depends on this
    /// number and not on the stock's thickness, which is why it is measured separately from
    /// `z`.
    relief: f64,
    /// The widest circle that fits the cleared area, mm radius.
    room: f64,
    /// The floor's own width, mm: 2·room, or the ribbon's 2·area/perimeter when that is wider —
    /// an annular land is chords, not a straight edge, so its inscribed circle cannot see across it.
    width: f64,
    /// The area of the face, mm².
    area: f64,
    at: P2,
    /// Internal corners: (radius, where), the tightest first.
    corners: Vec<(f64, P2)>,
}

/// The corner radii and the room of each machinable face, then the rules applied to them.
fn face_checks(report: &mut Report, body: &ModelBody, job: &CamJob, rack: &Rack, asked: &Asked, grid: Option<&Grid>) {
    let before_corner = report.findings.len();
    let faces = machinable_faces(body, &job.frame);
    if faces.is_empty() {
        report.skipped(
            "corner",
            "the part has no upward-facing flat face this workspace can machine, so there is no boundary to read a corner from".to_string(),
        );
        report.skipped("narrow", "there is no machinable face to measure the room of".to_string());
        report.skipped("reach", "there is no machinable face to measure the depth of".to_string());
        return;
    }
    let Some(smallest) = rack.smallest_radius() else {
        report.skipped("corner", "the rack is empty".to_string());
        report.skipped("narrow", "the rack is empty".to_string());
        report.skipped("reach", "the rack is empty".to_string());
        return;
    };
    let Some(corner_reach) = rack.corner_reach() else {
        report.skipped("corner", "the rack is empty".to_string());
        return;
    };

    let mut needs: Vec<FaceNeeds> = Vec::new();
    let mut arcs_examined = 0usize;
    let mut faces_read = 0usize;
    // One tessellation for every face: the check walks all of them, and a tessellation per face
    // is what would make the answer cost seconds instead of the few hundred milliseconds a panel
    // that asks on open can afford.
    let bod = &body.body;
    let mesh = bod.mesh(&solidcraft_kernel::MeshTolerance::chord((bod.size() * 2e-3).max(1e-9)));
    let mesh = match mesh {
        Ok(m) => Some(m),
        Err(_) => None,
    };
    let mut prof = [Duration::ZERO; 4];
    for (index, z) in faces {
        let t0 = Instant::now();
        let Ok(geometry) = face_geometry_with(body, index, CMD, mesh.as_ref()) else { continue };
        let t1 = Instant::now();
        prof[0] += t1 - t0;
        let Ok(face) = area_in(&geometry, &job.frame, &body.name, CMD) else { continue };
        let t2 = Instant::now();
        prof[1] += t2 - t1;
        // The inscribed circle of a face that may be a foot wide: the erosion that finds it is
        // quadratic in the outline's vertex count, so it runs on the outline simplified to the
        // grid's own cell — the answer is quotable to that cell and no finer.
        let coarse = face.region.simplified(asked.cell);
        let shaped = if coarse.is_empty() { face.region.clone() } else { coarse };
        if let Some((at, room)) = shaped.max_inscribed_point() {
            let t3 = Instant::now();
            prof[2] += t3 - t2;
            faces_read += 1;
            let corners = match corners_of(body, index, &face.region, z, grid, asked, &job.frame, mesh.as_ref()) {
                Ok(c) => {
                    arcs_examined += c.1;
                    c.0
                }
                Err(_) => Vec::new(),
            };
            prof[3] += t3.elapsed();
            let area = face.region.area().abs();
            let mut perimeter = 0.0;
            for l in face.region.loops() {
                for k in 0..l.len() {
                    let (Some(a), Some(b)) = (l.get(k), l.get((k + 1) % l.len())) else { continue };
                    perimeter += (b.x - a.x).hypot(b.y - a.y);
                }
            }
            let width = if perimeter > 1e-9 { (2.0 * area / perimeter).max(room * 2.0) } else { room * 2.0 };
            // How far the floor sits below the material standing at its rim. Measured from the
            // surface just outside the face's own boundary, because a V-bit's width is decided by
            // the depth it descended from the surface it met — not by how much stock stood above
            // that surface.
            let relief = grid.map_or(-z, |g| rim_top(&face.region, g, asked.cell) - z).max(0.0);
            needs.push(FaceNeeds { index, z, relief, room, width, at, corners, area });
        }
    }
    if std::env::var_os("SC_MACH_DEBUG").is_some() {
        eprintln!("faces: geometry {:?}, area_in {:?}, inscribed {:?}, corners {:?}", prof[0], prof[1], prof[2], prof[3]);
        for n in &needs {
            eprintln!(
                "need: face {:>3} z {:>9.4} relief {:>9.5} width {:>8.4} room {:>8.4} area {:>9.3} corners {}",
                n.index,
                n.z,
                n.relief,
                n.width,
                n.room,
                n.area,
                n.corners.len()
            );
        }
    }

    // ── corners ─────────────────────────────────────────────────────────────────────────────
    // The corner a cutter leaves is read at the depth that corner stands above its own floor:
    // a cone's footprint grows with that depth and a cylinder's does not. A single float could
    // not answer for a rack with a V-bit in it, so every corner is measured against the rack at
    // its own relief.
    struct Tight {
        r: f64,
        at: P2,
        z: f64,
        face: usize,
        relief: f64,
        reach: f64,
        tool: i64,
        angle: Option<f64>,
    }
    let mut tightest: Option<Tight> = None;
    let mut tight_count = 0usize;
    let mut rake = corner_reach;
    for n in &needs {
        // A face and its rim both shallower than a skim is not a corner worth a cutter.
        if n.z > -asked.min_depth && n.relief < asked.min_depth {
            continue;
        }
        for (r, at) in &n.corners {
            let Some((reach, cutter)) = rack.corner_at(n.relief) else { continue };
            // A floor standing at its own rim is cut from the surface it is, where a cone is the
            // point and its footprint is nothing. The finding gate below already admits it only
            // when it cannot be cut; the line the check prints quotes a real drop only.
            if n.relief > RIM_MM {
                rake = rake.min(reach);
            }
            if *r < reach - 1e-9 {
                tight_count += 1;
                if tightest.as_ref().is_none_or(|t| *r < t.r) {
                    tightest =
                        Some(Tight { r: *r, at: *at, z: n.z, face: n.index, relief: n.relief, reach, tool: cutter.number, angle: cutter.tip_angle });
                }
            }
        }
    }
    if let Some(t) = tightest {
        let depth = (-t.z).max(asked.min_depth);
        let tight_dia = dia(t.reach * 2.0);
        // A point can never leave a square internal corner at any depth — its footprint is the
        // circle its flanks have reached, not the drawing's edge. That is an admission the
        // operator makes when he chooses a V-carve for the feature, and it is spoken as a warning;
        // a square corner that a *round* cutter would leave standing is a failure, because the
        // material really is there afterwards.
        let severity = if t.angle.is_some() { "warning" } else { "failure" };
        let measured = if t.angle.is_some() {
            format!(
                "an internal corner of radius {} on face {}, {} mm below the stock top and {} mm below its rim",
                fmt2(t.r),
                t.face,
                fmt2(depth),
                fmt2(t.relief)
            )
        } else {
            format!("an internal corner of radius {} on face {}, {} mm below the stock top", fmt2(t.r), t.face, fmt2(depth))
        };
        let (rule, cutter_that_would_do_it, suggestion) = if let Some(angle) = t.angle {
            let half = angle * 0.5;
            (
                format!(
                    "T{} is a {angle:.0}° point: at the {} mm it stands below the rim, its flanks are {} apart (2·depth·tan({half:.1}°)), so the corner it cuts is drafted and no point can leave the square internal corner the drawing asks for",
                    t.tool,
                    fmt2(t.relief),
                    tight_dia
                ),
                Some(if t.r <= SHARP_MM {
                    format!(
                        "shallow enough to fit, or a smaller-angle bit: a square corner is never reachable with a point, and a {angle:.0}° one already stands {tight_dia} across at {} mm down",
                        fmt2(t.relief)
                    )
                } else {
                    format!(
                        "shallow enough to fit, or a smaller-angle bit: this corner allows radius {}, and the {angle:.0}° point's footprint at {} mm down is radius {}",
                        fmt2(t.r),
                        fmt2(t.relief),
                        fmt2(t.reach)
                    )
                }),
                if t.r <= SHARP_MM {
                    format!(
                        "shallow enough to fit, or a smaller-angle bit — a {angle:.0}° point stands {tight_dia} across at the {} mm this corner sits below its rim and a square corner cannot be cut by any point; {tight_count} corner{} on the machinable faces {} this rule",
                        fmt2(t.relief),
                        plural(tight_count),
                        if tight_count == 1 { "breaks" } else { "break" }
                    )
                } else {
                    format!(
                        "cut this corner shallow enough to fit, or use a smaller-angle bit (a {angle:.0}° point's footprint at the {} mm it stands below its rim is radius {}); {tight_count} corner{} on the machinable faces {} this rule",
                        fmt2(t.relief),
                        fmt2(t.reach),
                        plural(tight_count),
                        if tight_count == 1 { "breaks" } else { "break" }
                    )
                },
            )
        } else {
            (
                format!(
                    "the rack's narrowest corner is radius {} (T{} at {}): any cutter of radius R leaves a corner of radius R, so a corner tighter than that keeps material the drawing does not want",
                    fmt2(t.reach),
                    t.tool,
                    tight_dia
                ),
                Some(if t.r <= SHARP_MM {
                    format!("nothing round — no cutter leaves a square corner; the rack's narrowest is {tight_dia} (radius {})", fmt2(t.reach))
                } else {
                    format!("a {} cutter with at least {} mm of flute", dia(t.r * 2.0), fmt2(depth))
                }),
                if t.r <= SHARP_MM {
                    format!(
                        "open the corner to radius {} (what T{} at {tight_dia} leaves), because a square corner cannot be cut at all; {tight_count} corner{} on the machinable faces {} this rule",
                        fmt2(t.reach),
                        t.tool,
                        plural(tight_count),
                        if tight_count == 1 { "breaks" } else { "break" }
                    )
                } else {
                    format!(
                        "either open the corner to radius {} (what the rack's T{} leaves) or buy a {} cutter with {} mm of flute; {tight_count} corner{} on the machinable faces {} this rule",
                        fmt2(t.reach),
                        t.tool,
                        dia(t.r * 2.0),
                        fmt2(depth),
                        plural(tight_count),
                        if tight_count == 1 { "breaks" } else { "break" }
                    )
                },
            )
        };
        report.findings.push(CamMachFinding {
            kind: "corner".to_string(),
            severity: severity.to_string(),
            at: report.at_model(t.at, t.z),
            measured,
            rule,
            cutter_that_would_do_it,
            suggestion,
        });
    }
    report.check(
        "corner",
        before_corner,
        format!(
            "{faces_read} machinable face{}, {arcs_examined} boundary arcs, the tightest corner any bit leaves at the depths judged is radius {} mm",
            plural(faces_read),
            fmt2(rake)
        ),
        None,
    );

    // ── narrow ─────────────────────────────────────────────────────────────────────────────
    // One finding per level, not per glyph: eight near-identical sentences about the lettering
    // bury the pocket that really cannot be cut. Each group keeps the count, the worst floor,
    // and the depth — the numbers an operator acts on.
    let before = report.findings.len();
    struct Floor {
        width: f64,
        at: P2,
        z: f64,
        index: usize,
        area: f64,
        relief: f64,
        eff: f64,
        tool: i64,
        angle: Option<f64>,
    }
    let mut floors: Vec<Floor> = Vec::new();
    let mut narrowest_down: Option<f64> = None;
    for n in &needs {
        let Some((eff, cutter)) = rack.narrowest_diameter_at(n.relief) else { continue };
        // A face standing at its rim has no relief to descend: quoting its 0 mm point would
        // suggest the rack can enter a slit no cutter could ever make.
        if n.relief > RIM_MM {
            narrowest_down = Some(narrowest_down.map_or(eff, |m: f64| m.min(eff)));
        }
        if n.width < eff - 1e-9 {
            floors.push(Floor {
                width: n.width,
                at: n.at,
                z: n.z,
                index: n.index,
                area: n.area,
                relief: n.relief,
                eff,
                tool: cutter.number,
                angle: cutter.tip_angle,
            });
        }
    }
    floors.sort_by(|a, b| a.width.total_cmp(&b.width));
    // Regions at the same level: two floors 0.02 mm apart in a relief are the same face of the
    // same drawing, however many glyphs the tessellation split them into.
    let mut groups: Vec<Vec<Floor>> = Vec::new();
    for f in floors {
        if let Some(g) = groups.iter_mut().find(|g| g.first().is_some_and(|w| (w.z - f.z).abs() < 0.02)) {
            g.push(f);
        } else {
            groups.push(vec![f]);
        }
    }
    for (rank, g) in groups.iter().enumerate() {
        if rank >= MAX_FINDINGS {
            break;
        }
        let worst = &g[0];
        let count = g.len();
        let area: f64 = g.iter().map(|f| f.area).sum();
        let depth = (-worst.z).max(asked.min_depth);
        let mut faces: Vec<usize> = g.iter().map(|f| f.index).collect();
        faces.sort_unstable();
        faces.dedup();
        let measured = if count == 1 {
            format!(
                "a floor {} mm wide ({}) over {} mm² on face {}, {} mm below the stock top",
                fmt2(worst.width),
                dia(worst.width),
                fmt2(worst.area),
                worst.index,
                fmt2(-worst.z)
            )
        } else {
            format!(
                "{count} floors at this level, the narrowest {} mm wide ({}) over {} mm² in total on {} faces, {} mm below the stock top",
                fmt2(worst.width),
                dia(worst.width),
                fmt2(area),
                faces.len(),
                fmt2(-worst.z)
            )
        };
        let rule = if let Some(angle) = worst.angle {
            format!(
                "T{} is a {angle:.0}° point: at the {} mm this floor stands below its rim its flanks are {} apart (2·depth·tan(½·angle)), and a bit wider than the floor's own circle cannot enter it",
                worst.tool,
                fmt2(worst.relief),
                dia(worst.eff)
            )
        } else {
            format!(
                "the narrowest cutter the rack holds is {} (T{}); a cutter wider than the floor's widest circle cannot enter it",
                dia(worst.eff),
                worst.tool
            )
        };
        let suggestion = if let Some(angle) = worst.angle {
            format!(
                "no bit in the rack presents {} or less at {} mm down — a {angle:.0}° point already stands {} there: widen this floor to {} so the point fits, cut it shallower so a narrower part of the cone reaches it, or buy a {} cutter with {} mm of reach and add the operation for it by hand",
                dia(worst.width),
                fmt2(worst.relief),
                dia(worst.eff),
                dia(worst.eff),
                dia(worst.width),
                fmt2(depth)
            )
        } else {
            format!(
                "widen this feature to at least {} mm, or buy a {} cutter with {} mm of reach and add the operation for it by hand",
                fmt2(worst.eff),
                dia(worst.width),
                fmt2(depth)
            )
        };
        report.findings.push(CamMachFinding {
            kind: "narrow".to_string(),
            severity: "failure".to_string(),
            at: report.at_model(worst.at, worst.z),
            measured,
            rule,
            cutter_that_would_do_it: Some(format!("a {} cutter with at least {} mm of flute", dia(worst.width), fmt2(depth))),
            suggestion,
        });
    }
    let looked_at = format!(
        "{faces_read} machinable face{}, the narrowest bit at the floors' own depths is {} mm",
        plural(faces_read),
        fmt2(narrowest_down.unwrap_or(smallest * 2.0))
    );
    report.check("narrow", before, looked_at, None);

    // ── reach ──────────────────────────────────────────────────────────────────────────────
    let before = report.findings.len();
    let mut deep: Vec<(f64, f64, f64, P2, usize, Option<f64>, Option<f64>)> = Vec::new();
    for n in &needs {
        if n.z > -asked.min_depth {
            continue;
        }
        let depth = -n.z;
        let Some((cutter, flute)) = rack.longest_flute_fitting(n.room) else {
            // No cutter fits the floor at all; `narrow` has already said so.
            continue;
        };
        if depth > flute + 1e-9 {
            deep.push((depth, flute, n.room, n.at, n.index, cutter.stated_flute, cutter.overall));
        }
    }
    deep.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut flute_cited: Vec<String> = Vec::new();
    for (rank, (depth, flute, room, at, index, stated, overall)) in deep.iter().enumerate() {
        if let Some(s) = stated {
            flute_cited.push(format!("{s:.2}"));
        }
        if rank >= MAX_FINDINGS {
            continue;
        }
        report.findings.push(CamMachFinding {
            kind: "reach".to_string(),
            severity: "failure".to_string(),
            at: report.at_model(*at, -depth),
            measured: format!("face {index} is {} mm below the stock top; the longest flute that fits its Ø{:.2} room is {} mm", fmt2(*depth), fmt2(room * 2.0), fmt2(*flute)),
            rule: match (stated, overall) {
                (Some(f), Some(o)) => format!(
                    "a cutter cutting deeper than its flute rubs its shank on the wall: the rack's longest flute that fits here is {} mm (stated), on a {} mm overall length",
                    fmt2(*f),
                    fmt2(*o)
                ),
                (Some(f), None) => format!("a cutter cutting deeper than its flute rubs its shank: the rack states {} mm of flute for the longest that fits", fmt2(*f)),
                _ => format!("a cutter cutting deeper than its flute rubs its shank: the planner's own flute length for the longest that fits is {} mm", fmt2(*flute)),
            },
            cutter_that_would_do_it: Some(format!("a cutter of Ø{:.2} or less with at least {} mm of flute", fmt2(room * 2.0), fmt2(*depth))),
            suggestion: format!(
                "buy a {} mm flute cutter that fits here (Ø{:.2} or less), or take the floor up to {} mm so the rack's {} mm flute reaches it",
                fmt2(*depth),
                fmt2(room * 2.0),
                fmt2(*flute),
                fmt2(*flute)
            ),
        });
    }
    let looked = if deep.is_empty() {
        format!("{faces_read} machinable faces against the rack's flute lengths")
    } else {
        format!(
            "{faces_read} machinable faces; the rack's longest flutes that fit are {}{}",
            if flute_cited.is_empty() { "unstated (planner defaults)".to_string() } else { flute_cited.join(" / ") },
            deep.first().map_or(String::new(), |d| format!(" mm, against {} mm of depth", fmt2(d.0)))
        )
    };
    report.check("reach", before, looked, None);
}

/// The internal corners of one machinable face: the radius of every boundary arc whose material
/// side rises, and a 0 for every sharp vertex whose material side rises. Returns the corners and
/// how many arcs were examined.
fn corners_of(
    body: &ModelBody,
    index: usize,
    region: &Region,
    z: f64,
    grid: Option<&Grid>,
    asked: &Asked,
    frame: &StockFrame,
    mesh: Option<&solidcraft_geom::Mesh>,
) -> std::result::Result<(Vec<(f64, P2)>, usize), String> {
    let Some(grid) = grid else { return Ok((Vec::new(), 0)) };
    let bod = &body.body;
    if bod.is_mesh() {
        return Ok((Vec::new(), 0));
    }
    let plane = bod.face_plane(index).or_else(|| bod.planar_face(index)).ok_or_else(|| "not flat".to_string())?;
    let size = bod.size();
    let owned = match mesh {
        Some(_) => None,
        None => Some(bod.mesh(&solidcraft_kernel::MeshTolerance::chord((size * 2e-3).max(1e-9))).map_err(|e| e.to_string())?),
    };
    let mesh = match mesh.or(owned.as_ref()) {
        Some(m) => m,
        None => return Ok((Vec::new(), 0)),
    };
    let Ok(face_index) = u32::try_from(index) else { return Ok((Vec::new(), 0)) };
    let edges = mesh.face_edges(face_index);
    if edges.is_empty() {
        return Ok((Vec::new(), 0));
    }
    let projected = bod.planar_edges(&plane, &edges);
    let probe = asked.cell * (PROBE_MM / DEFAULT_CELL_MM).max(1.0);
    let mut corners: Vec<(f64, P2)> = Vec::new();
    let mut arcs = 0usize;
    for segs in projected.iter().flatten() {
        for seg in segs {
            let solidcraft_kernel::PlanarPiece::Seg(Seg2::Arc { center, radius, start, sweep }) = seg else { continue };
            if !radius.is_finite() || *radius <= SHARP_MM {
                continue;
            }
            arcs += 1;
            let mid = start + sweep / 2.0;
            let m = Vec2::new(center.x + radius * mid.cos(), center.y + radius * mid.sin());
            // Which side is metal: the radial direction away from the arc's centre. A pocket's
            // fillet has the wall behind it; a boss's rounded corner has air.
            let out = Vec2::new(m.x - center.x, m.y - center.y);
            let len = out.x.hypot(out.y);
            if len <= 1e-9 {
                continue;
            }
            let step = probe.min(radius.max(0.05));
            let probe_at = P2::new(m.x - frame.centre.x + out.x / len * step, m.y - frame.centre.y + out.y / len * step);
            if wall_rises(grid, probe_at, z) {
                corners.push((*radius, P2::new(m.x, m.y)));
            }
        }
    }
    // Sharp vertices: the region's own loops, at the turns chords cannot make.
    for l in region.loops() {
        // Holes are walked the other way round; either way the region tells us which side is
        // outside, so the loop's direction does not matter here.
        let n = l.len();
        if n < 3 {
            continue;
        }
        for k in 0..n {
            let Some(&p) = l.get(k) else { continue };
            let Some(&a) = l.get(if k == 0 { n - 1 } else { k - 1 }) else { continue };
            let Some(&b) = l.get((k + 1) % n) else { continue };
            let (d1, d2) = (Vec2::new(p.x - a.x, p.y - a.y), Vec2::new(b.x - p.x, b.y - p.y));
            let (l1, l2) = (d1.x.hypot(d1.y), d2.x.hypot(d2.y));
            if l1 <= 1e-9 || l2 <= 1e-9 {
                continue;
            }
            let dot = ((d1.x * d2.x + d1.y * d2.y) / (l1 * l2)).clamp(-1.0, 1.0);
            let turn = dot.acos();
            if turn < CORNER_TURN_RAD {
                continue;
            }
            if wall_rises(grid, P2::new(p.x, p.y), z) {
                corners.push((0.0, P2::new(p.x, p.y)));
            }
        }
    }
    // One corner per place: a fillet's chained arc can produce dozens of segments.
    corners.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, P2)> = Vec::new();
    for (r, at) in corners {
        let dup = out.iter().any(|(rr, aa)| (aa.x - at.x).hypot(aa.y - at.y) < asked.cell * 1.5 && (*rr - r).abs() < 1e-6);
        if !dup {
            out.push((r, at));
        }
    }
    Ok((out, arcs))
}

/// Whether the metal rises away from a boundary at `p`: a pocket wall stands above the floor,
/// while the far side of an island falls to nothing.
fn wall_rises(grid: &Grid, p: P2, z: f64) -> bool {
    grid.top_near(p, 3) > z + RISE_MM
}

/// The height of the material standing at a face's rim, mm in the stock frame: the highest
/// column sampled just outside the face's own boundary.
///
/// Both sides of every boundary are probed because a region's loops are not all wound the same
/// way — a pocket's outer boundary has metal outside it, a hole's has air — and the rim is
/// whichever side carries the material. This is the surface a pointed cutter descends from when
/// it cuts the face, and the reason a V-bit's width is read at the floor's own relief and not at
/// its distance below the stock.
fn rim_top(region: &Region, grid: &Grid, cell: f64) -> f64 {
    let step = (cell * 0.75).max(0.05);
    let mut best = f64::NEG_INFINITY;
    // A hostile outline must not turn the check quadratic: a few thousand probes find a rim, and
    // a rim further than that is not a pocket this pass is measuring.
    let mut budget = 4096usize;
    for l in region.loops() {
        let n = l.len();
        if n < 2 {
            continue;
        }
        for k in 0..n {
            let (Some(a), Some(b)) = (l.get(k), l.get((k + 1) % n)) else { continue };
            let (dx, dy) = (b.x - a.x, b.y - a.y);
            let len = dx.hypot(dy);
            if len <= 1e-9 {
                continue;
            }
            let (nx, ny) = (-dy / len, dx / len);
            let samples = ((len / (cell.max(0.05) * 2.0)).ceil() as usize).clamp(1, 16);
            for s in 0..=samples {
                if budget == 0 {
                    break;
                }
                let t = s as f64 / samples as f64;
                let (px, py) = (a.x + dx * t, a.y + dy * t);
                for sign in [-1.0f64, 1.0] {
                    let top = grid.top_near(P2::new(px + nx * step * sign, py + ny * step * sign), 1);
                    if top.is_finite() {
                        best = best.max(top);
                    }
                    budget = budget.saturating_sub(1);
                }
            }
        }
    }
    best
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod taper_tests {
    //! The cutter the rules read: a cylinder whose width never changes, and a point whose width
    //! is the depth it had to descend. The flat case is the contract — the existing findings were
    //! measured with it — and the cone is the relation the operands of a V-carve actually have.

    use super::{Cutter, Rack};

    fn card(radius: f64, shank: f64, tip: Option<f64>) -> Cutter {
        Cutter {
            number: 1,
            name: "test".to_string(),
            radius,
            stated_flute: Some(20.0),
            flute: 20.0,
            overall: Some(40.0),
            corner: 0.0,
            corner_reach: radius,
            tip_angle: tip,
            shank_radius: shank.max(radius),
        }
    }

    #[test]
    fn a_flat_cutter_is_the_same_width_at_every_depth() {
        let c = card(1.5875, 1.5875, None);
        for depth in [0.0, 0.05, 0.254, 3.3, 25.0] {
            assert!((c.diameter_at(depth) - 3.175).abs() < 1e-12, "a cylinder does not taper: {} at {depth}", c.diameter_at(depth));
            assert!((c.corner_at(depth) - 1.5875).abs() < 1e-12, "nor does its corner: {} at {depth}", c.corner_at(depth));
        }
    }

    #[test]
    fn a_sixty_degree_point_is_its_kerf_at_the_relief_and_its_shank_further_down() {
        let c = card(1.5875, 1.5875, Some(60.0));
        let want = 2.0 * 0.254 * 30.0f64.to_radians().tan();
        assert!((c.diameter_at(0.254) - want).abs() < 1e-9, "2·depth·tan(30°): {} vs {want}", c.diameter_at(0.254));
        assert!((want - 0.29328).abs() < 1e-4, "a 0.254 mm relief on a 60° point is a 0.293 mm kerf: {want}");
        assert!((c.diameter_at(3.3) - 3.175).abs() < 1e-12, "past the waist it is the shank and no wider: {}", c.diameter_at(3.3));
        assert_eq!(c.diameter_at(0.0), 0.0, "a point has no width at its point");
        assert!((c.corner_at(0.254) - want * 0.5).abs() < 1e-12, "the corner it leaves is that footprint's radius");
    }

    #[test]
    fn a_wide_point_spans_a_floor_a_shallow_bit_cannot() {
        // 165°: 2·0.25·tan(82.5°) ≈ 3.80 mm at a quarter millimetre, against 0.29 at a 60° point.
        let wide = card(3.175, 6.0, Some(165.0));
        let narrow = card(1.5875, 3.175, Some(60.0));
        assert!((wide.diameter_at(0.25) - 3.7979).abs() < 1e-3, "{}", wide.diameter_at(0.25));
        assert!(wide.diameter_at(0.25) > narrow.diameter_at(0.25) * 10.0, "a shallower point is the narrower bit at the same depth");
    }

    #[test]
    fn the_rack_offers_the_width_of_its_narrowest_bit_at_the_depth_judged() {
        let rack = Rack { cutters: vec![card(1.5875, 1.5875, None), card(1.5875, 1.5875, Some(60.0))] };
        let (d, c) = rack.narrowest_diameter_at(0.254).expect("a rack");
        assert!((d - 0.29328).abs() < 1e-4, "the point beats the flat at a shallow relief: {d}");
        assert!(c.is_pointed(), "and it is the point that wins");
        let (d, _) = rack.narrowest_diameter_at(3.3).expect("a rack");
        assert!((d - 3.175).abs() < 1e-12, "both are the shank once the cone has opened: {d}");
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod stock_tests {
    //! The stock check against a crafted job. `cam.job.create` refuses to make a blank smaller
    //! than the part, so the only way this check ever speaks is a design that grew (or a job
    //! carried into a document) after the job was planned — which is exactly when it matters, and
    //! exactly why it cannot be exercised through the command surface.

    use super::{Report, StockFrame, stock_check};

    /// Twelve triangles of a box `len × wid × hgt` standing on the plane z = -hgt, its centre at
    /// (`dx`, 0) in X.
    fn box_tris(len: f64, wid: f64, hgt: f64, dx: f64) -> Vec<[[f64; 3]; 3]> {
        let (x, y) = (len / 2.0, wid / 2.0);
        let corner = [
            [dx - x, -y, -hgt],
            [dx + x, -y, -hgt],
            [dx + x, y, -hgt],
            [dx - x, y, -hgt],
            [dx - x, -y, 0.0],
            [dx + x, -y, 0.0],
            [dx + x, y, 0.0],
            [dx - x, y, 0.0],
        ];
        let quads = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let mut out: Vec<[[f64; 3]; 3]> = Vec::with_capacity(12);
        for q in quads {
            out.push([corner[q[0]], corner[q[1]], corner[q[2]]]);
            out.push([corner[q[0]], corner[q[2]], corner[q[3]]]);
        }
        out
    }

    fn frame() -> StockFrame {
        StockFrame { centre: solidcore_record::Vec2::new(0.0, 0.0), top: 0.0 }
    }

    fn shown(report: &Report) -> String {
        report.findings.iter().map(|f| format!("{}: {}", f.kind, f.measured)).collect::<Vec<_>>().join(" | ")
    }

    #[test]
    fn a_blank_narrower_than_the_part_is_named_with_the_millimetre_it_lacks() {
        let mut report = Report::new(frame());
        stock_check(&mut report, [59.0, 40.0, 10.0], &box_tris(60.0, 40.0, 10.0, 0.0));
        assert_eq!(report.findings.len(), 1, "one axis short, one finding: {}", shown(&report));
        let f = &report.findings[0];
        assert_eq!(f.kind, "stock");
        assert!(f.measured.contains("60.00 mm across in X"), "the shortfall in millimetres: {}", f.measured);
        assert!(f.measured.contains("only 59.00 mm"), "against the blank it has: {}", f.measured);
    }

    #[test]
    fn a_blank_the_part_hangs_out_of_is_named_with_the_overhang() {
        // Right size on every axis, but the part sits 2 mm proud of the blank's +X edge.
        let mut report = Report::new(frame());
        stock_check(&mut report, [60.0, 40.0, 10.0], &box_tris(60.0, 40.0, 10.0, 2.0));
        assert_eq!(report.findings.len(), 1, "the size fits; the place does not: {}", shown(&report));
        let f = &report.findings[0];
        assert!(f.measured.contains("2.00 mm past the X edge"), "the overhang in millimetres: {}", f.measured);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod undercut_tests {
    //! **The measurement `cam.verify` reads for an undercut.** A height field cannot hold the
    //! groove, so the only statements this build can make about one are the two the card asks for:
    //! that it was found, and where and how big it is. These pin the finder against shapes whose
    //! answer is known by hand — including the two that must stay silent, because a finder that
    //! calls every plate an undercut is one nobody reads.

    use super::{HiddenRegion, hidden_regions};

    /// Twelve triangles of a watertight axis-aligned box. Winding does not matter to the scan (it
    /// counts where a column's ray crosses a surface, not which way the face points), but the solid
    /// has to be closed: an open shell has no inside to hide anything in.
    fn box_tris(x0: f64, y0: f64, z0: f64, x1: f64, y1: f64, z1: f64) -> Vec<[[f64; 3]; 3]> {
        let c = [
            [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
            [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
        ];
        let quads = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let mut out: Vec<[[f64; 3]; 3]> = Vec::with_capacity(12);
        for q in quads {
            out.push([c[q[0]], c[q[1]], c[q[2]]]);
            out.push([c[q[0]], c[q[2]], c[q[3]]]);
        }
        out
    }

    /// **The shape the card is about**: a 60 × 40 × 10 plate with a 30 × 40 slot let into it
    /// through its +X face, from 6 mm to 3 mm under the top. Seen from above there is no evidence
    /// of it at all; seen from the side it is a groove. Three boxes that share faces build it — the
    /// scan merges coincident crossings, so the seams between them do not become bands.
    ///
    /// The stock frame is the one every surface check reads: z = 0 at the top of the blank, so the
    /// plate stands from z = −10 to z = 0.
    fn slotted_plate() -> Vec<[[f64; 3]; 3]> {
        let mut t = box_tris(0.0, 0.0, -10.0, 30.0, 40.0, 0.0);
        t.extend(box_tris(30.0, 0.0, -10.0, 60.0, 40.0, -6.0));
        t.extend(box_tris(30.0, 0.0, -3.0, 60.0, 40.0, 0.0));
        t
    }

    #[test]
    fn a_sideways_groove_is_found_measured_and_placed() {
        let scan = hidden_regions(&slotted_plate(), 0.5).expect("the plate reads");
        assert_eq!(scan.regions.len(), 1, "one groove, one place: {:?}", scan.regions);
        let r: &HiddenRegion = &scan.regions[0];
        // 30 mm of X against the plate's full 40 mm of Y, at a 0.5 mm cell: 1 200 mm². A cell is
        // decided whole, so the run grows by up to half a cell around its 100 mm of boundary —
        // 824-828 cells for 822 nominal. 5 % is the rasteriser's own resolution and nothing more.
        assert!((r.area_mm2 - 1200.0).abs() < 60.0, "the grooved area is 30 x 40 mm: {}", r.area_mm2);
        // The band the map forgets begins where the groove's floor is, 6 mm under the top, and runs
        // to the plate's own underside at 10 mm: 4 mm thick.
        assert!((r.roof_depth() - 6.0).abs() < 0.02, "the groove's floor is 6 mm down: {}", r.roof_depth());
        assert!((r.thickness() - 4.0).abs() < 0.05, "and 4 mm of plate stands under it: {}", r.thickness());
        // Placed at the groove's centre: x halfway along it, y in the middle of the plate.
        assert!((r.x - 45.0).abs() < 1.0, "the groove's centre in X: {}", r.x);
        assert!((r.y - 20.0).abs() < 1.0, "and in Y: {}", r.y);
        assert!(scan.ms >= 0.0 && scan.columns > 0, "the scan says what it cost and walked: {scan:?}");
    }

    #[test]
    fn a_plain_plate_and_a_pocket_opened_from_the_top_are_not_undercuts() {
        // The plate every job is: one band per column, nothing hidden.
        let plate = box_tris(0.0, 0.0, -10.0, 60.0, 40.0, 0.0);
        let scan = hidden_regions(&plate, 0.5).expect("the plate reads");
        assert!(scan.regions.is_empty(), "a solid plate has no material under a void: {:?}", scan.regions);
        // Nor does anything hang over air: the only downward face is the plate's own underside.
        assert!(scan.overhangs.is_empty(), "a plate's bottom is not an overhang: {:?}", scan.overhangs);

        // A tray: the same plate with a recess milled 2 mm into its top, open on +Z. Every column
        // still holds exactly one band — the cutter's reach is the question, not the map's — so it
        // must not be reported as an undercut.
        let mut tray = box_tris(0.0, 0.0, -10.0, 60.0, 40.0, -2.0);
        tray.extend(box_tris(0.0, 0.0, -2.0, 10.0, 40.0, 0.0));
        tray.extend(box_tris(50.0, 0.0, -2.0, 60.0, 40.0, 0.0));
        tray.extend(box_tris(10.0, 0.0, -2.0, 50.0, 5.0, 0.0));
        tray.extend(box_tris(10.0, 35.0, -2.0, 50.0, 40.0, 0.0));
        let scan = hidden_regions(&tray, 0.5).expect("the tray reads");
        assert!(scan.regions.is_empty(), "a pocket open from above is not an undercut: {:?}", scan.regions);
        // A recess milled into the top leaves its floor open to the sky: no face hangs over air.
        assert!(scan.overhangs.is_empty(), "a floor with nothing above it is not an overhang: {:?}", scan.overhangs);
    }

    /// **The shape the band scan cannot see.** A wall standing on the stock's own floor, with a
    /// shelf cantilevered off its top and four millimetres of air between the shelf's underside and
    /// everything below it. Every column through the shelf holds exactly one band — the shelf — so
    /// the run finder has nothing to flood; the shelf's underside is over open air, with the shelf
    /// itself above it, so the silhouette reader has to name it.
    fn cantilever_shelf() -> Vec<[[f64; 3]; 3]> {
        let mut t = box_tris(0.0, 0.0, -10.0, 8.0, 40.0, 0.0); // the wall, from the floor to the top
        t.extend(box_tris(8.0, 0.0, -3.0, 40.0, 40.0, -1.0)); // the shelf, hanging off it
        t
    }

    #[test]
    fn a_reentrant_shelf_is_found_by_its_silhouette() {
        let scan = hidden_regions(&cantilever_shelf(), 0.5).expect("the part reads");
        // Every column of the shelf holds one band... bar the tessellation seam where the two boxes
        // butt together: a hand-made triangle soup keeps the wall's face and the shelf's, and the
        // columns they share read as a nested pair of bands. That sliver is a seam, not a groove —
        // 20 mm² against the shelf's 1 271 — and it is the documented limit of a column scan. The
        // shelf is what the silhouette reader has to find, and it is not what the band finder found.
        let sliver: f64 = scan.regions.iter().map(|r| r.area_mm2).sum();
        assert!(sliver < 60.0, "the band finder sees the union's seam area, not the shelf: {:?}", scan.regions);
        assert_eq!(scan.overhangs.len(), 1, "one face hangs over air: {:?}", scan.overhangs);
        let r = &scan.overhangs[0];
        // 32 mm of X against the part's full 40 mm of Y: 1 270 mm² after the rasteriser's own edge,
        // and a cell is decided whole, so ±5 % is its resolution and nothing more.
        assert!((r.area_mm2 - 1280.0).abs() < 64.0, "the shelved area is 32 x 40 mm: {}", r.area_mm2);
        // The underside sits 3 mm under the stock top: the number a person checks with a rule
        // against the part's top face.
        assert!((r.depth() - 3.0).abs() < 0.02, "the shelf's underside is 3 mm down: {}", r.depth());
        // Placed on the shelf itself, which runs from x = 8 to x = 40.
        assert!((r.x - 24.0).abs() < 1.0, "the shelf's centre in X: {}", r.x);
        assert!((r.y - 20.0).abs() < 1.0, "and in Y: {}", r.y);
    }

    #[test]
    fn a_groove_under_a_roof_is_named_once_by_the_band_finder() {
        // The T-slot case: its roof's underside also faces down over air, so the silhouette reader
        // must leave it to the band finder rather than reporting the same place twice.
        let scan = hidden_regions(&slotted_plate(), 0.5).expect("the plate reads");
        assert_eq!(scan.regions.len(), 1, "the band finder still names the groove: {:?}", scan.regions);
        assert!(scan.overhangs.is_empty(), "and the silhouette reader does not name it again: {:?}", scan.overhangs);
    }

    #[test]
    fn a_box_that_fills_the_column_cap_is_coarsened_rather_than_refused() {
        // 460 x 440 mm at a 0.045 mm cell is 447 080 square millimetres' worth of columns: (nx + 1)
        // x (ny + 1) lands over MAX_CELLS and the scan has to read the part a shade coarser, not
        // fail. Before this it returned None, and a verify on a large part said nothing at all.
        let big = box_tris(0.0, 0.0, -10.0, 466.886, 445.244, 0.0);
        let scan = hidden_regions(&big, 0.0601).expect("a large part still reads");
        assert!(scan.cell_mm > 0.061, "the cell was grown to fit the cap: {}", scan.cell_mm);
        assert!(scan.columns <= 901_000, "and the column count is the cap, not a gigabyte: {}", scan.columns);
        assert!(scan.regions.is_empty(), "a plain block is still plain: {:?}", scan.regions);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod cost_tests {
    //! **What a volumetric stock model would cost, measured on the pinned job.**
    //!
    //! The card this belongs to is a decision, so it is decided on numbers taken on the job the
    //! product pins: E13g's own document, its own 41 172 planned moves and its own 0.15 mm cell.
    //! Three stock models are swept over **the same moves and the same geometry**:
    //!
    //! * the **height field**, exactly as `cam.verify` sweeps it (`Field::cut` per move);
    //! * a **dexel** model — two material spans per column at the grid's own cell, each move
    //!   clipping the spans it covers at the tool's Z;
    //! * a **voxel** model — one `u64` bitmask per column at the cell's XY and two cells in Z,
    //!   each move clearing the bits above the tool's Z.
    //!
    //! The span model is not a second rasteriser: it is built from [`Grid`], the shipped reader's
    //! own bands, so the figure is about the representation and not about a prototype's arithmetic.
    //!
    //! Run it by hand:
    //!
    //! ```text
    //! cargo test -p solidcraft-engine --lib measure_what_a_volumetric \
    //!     -- --ignored --nocapture
    //! ```
    //!
    //! The numbers are quoted in `docs/cam-undercuts.md`. Timings on a shared machine are evidence,
    //! not a gate, which is why this is `#[ignore]`d and not part of the suite.

    use std::time::Instant;

    use super::*;

    fn run(s: &mut crate::Session, id: &str, p: serde_json::Value) -> serde_json::Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    /// Two spans per column at most, which is all a column can hide: the band above the void and
    /// the band below it. `edits` counts the span rewrites a move makes — the work a real model
    /// would do, not the number of cells it looked at.
    struct Bands {
        nx: usize,
        ny: usize,
        ox: f64,
        oy: f64,
        cell: f64,
        cols: Vec<Vec<(f32, f32)>>,
        edits: usize,
        visited: usize,
        seen_spans: usize,
    }

    impl Bands {
        fn of(grid: &Grid) -> Bands {
            let mut cols: Vec<Vec<(f32, f32)>> = Vec::with_capacity(grid.cells());
            for c in &grid.col {
                let mut spans: Vec<(f32, f32)> = Vec::new();
                if let Some((lo, hi)) = c.second {
                    spans.push((lo as f32, hi as f32));
                }
                if c.bands > 0 {
                    spans.push((c.top_lo as f32, c.top as f32));
                }
                cols.push(spans);
            }
            Bands { nx: grid.nx, ny: grid.ny, ox: grid.ox, oy: grid.oy, cell: grid.cell, cols, edits: 0, visited: 0, seen_spans: 0 }
        }

        fn volume(&self) -> f64 {
            self.cols.iter().flat_map(|c| c.iter()).map(|(a, b)| f64::from(b - a) * self.cell * self.cell).sum()
        }

        fn bytes(&self) -> usize {
            self.cols.iter().map(|c| std::mem::size_of::<Vec<(f32, f32)>>() + c.capacity() * 8).sum()
        }

        /// Take every span the cutter covers down to the tool's Z, splitting nothing — a span that
        /// straddles the tool is truncated from above, which is what a flat cutter leaves.
        fn carve(&mut self, from: [f64; 3], to: [f64; 3], radius: f64) {
            let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
            let len2 = dx * dx + dy * dy;
            let (x0, x1) = (from[0].min(to[0]) - radius, from[0].max(to[0]) + radius);
            let (y0, y1) = (from[1].min(to[1]) - radius, from[1].max(to[1]) + radius);
            let i0 = (((x0 - self.ox) / self.cell) - 0.5).ceil().max(0.0) as usize;
            let j0 = (((y0 - self.oy) / self.cell) - 0.5).ceil().max(0.0) as usize;
            let i1 = ((((x1 - self.ox) / self.cell) - 0.5).floor()).max(0.0) as usize;
            let j1 = ((((y1 - self.oy) / self.cell) - 0.5).floor()).max(0.0) as usize;
            for j in j0..=j1.min(self.ny.saturating_sub(1)) {
                let cy = self.oy + (j as f64 + 0.5) * self.cell;
                for i in i0..=i1.min(self.nx.saturating_sub(1)) {
                    let cx = self.ox + (i as f64 + 0.5) * self.cell;
                    let t = if len2 > 0.0 { (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                    if (cx - (from[0] + dx * t)).hypot(cy - (from[1] + dy * t)) > radius {
                        continue;
                    }
                    let z = (from[2] + (to[2] - from[2]) * t) as f32;
                    self.visited += 1;
                    for s in &mut self.cols[j * self.nx + i] {
                        self.seen_spans += 1;
                        if s.0 < z && s.1 > z {
                            s.1 = z;
                            self.edits += 1;
                        }
                    }
                }
            }
        }
    }

    /// One bitmask per column, `dz` millimetres per layer: the model that a voxel engine would
    /// actually carve.
    struct Voxels {
        nx: usize,
        ny: usize,
        ox: f64,
        oy: f64,
        cell: f64,
        dz: f64,
        top: f64,
        words: usize,
        mask: Vec<u64>,
        edits: usize,
    }

    impl Voxels {
        fn of(bands: &Bands, top: f64, dz: f64) -> Voxels {
            let layers = ((top.abs() / dz).ceil() as usize).max(1);
            let words = layers.div_ceil(64);
            let mut mask = vec![0u64; bands.cols.len() * words];
            for (k, col) in bands.cols.iter().enumerate() {
                for (lo, hi) in col {
                    let a = ((-f64::from(*hi)) / dz).floor().max(0.0) as usize;
                    let b = ((-f64::from(*lo)) / dz).ceil().max(0.0) as usize;
                    for layer in a..b.min(layers) {
                        mask[k * words + layer / 64] |= 1u64 << (layer % 64);
                    }
                }
            }
            Voxels { nx: bands.nx, ny: bands.ny, ox: bands.ox, oy: bands.oy, cell: bands.cell, dz, top, words, mask, edits: 0 }
        }

        fn filled(&self) -> usize {
            self.mask.iter().map(|w| w.count_ones() as usize).sum()
        }

        fn carve(&mut self, from: [f64; 3], to: [f64; 3], radius: f64) {
            let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
            let len2 = dx * dx + dy * dy;
            let (x0, x1) = (from[0].min(to[0]) - radius, from[0].max(to[0]) + radius);
            let (y0, y1) = (from[1].min(to[1]) - radius, from[1].max(to[1]) + radius);
            let i0 = (((x0 - self.ox) / self.cell) - 0.5).ceil().max(0.0) as usize;
            let j0 = (((y0 - self.oy) / self.cell) - 0.5).ceil().max(0.0) as usize;
            let i1 = ((((x1 - self.ox) / self.cell) - 0.5).floor()).max(0.0) as usize;
            let j1 = ((((y1 - self.oy) / self.cell) - 0.5).floor()).max(0.0) as usize;
            for j in j0..=j1.min(self.ny.saturating_sub(1)) {
                let cy = self.oy + (j as f64 + 0.5) * self.cell;
                for i in i0..=i1.min(self.nx.saturating_sub(1)) {
                    let cx = self.ox + (i as f64 + 0.5) * self.cell;
                    let t = if len2 > 0.0 { (((cx - from[0]) * dx + (cy - from[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                    if (cx - (from[0] + dx * t)).hypot(cy - (from[1] + dy * t)) > radius {
                        continue;
                    }
                    let z = from[2] + (to[2] - from[2]) * t;
                    let clear_from = ((self.top - z) / self.dz).max(0.0) as usize;
                    let k = j * self.nx + i;
                    for w in 0..self.words {
                        let low = w * 64;
                        let clear = if clear_from <= low {
                            u64::MAX
                        } else if clear_from >= low + 64 {
                            0
                        } else {
                            u64::MAX << (clear_from - low)
                        };
                        let before = self.mask[k * self.words + w];
                        let after = before & !clear;
                        if after != before {
                            self.edits += 1;
                            self.mask[k * self.words + w] = after;
                        }
                    }
                }
            }
        }
    }

    #[test]
    #[ignore = "measurement: the undercut-representation study; run by hand with --ignored --nocapture"]
    fn measure_what_a_volumetric_stock_would_cost_on_the_pinned_job() {
        let mut s = crate::Session::default();
        let dir = std::env::temp_dir().join(format!("solidcraft-undercut-study-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a scratch dir");
        let design = dir.join("e13g-setupA.solidcraft");
        std::fs::write(&design, include_bytes!("../../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
        run(&mut s, "doc.open", serde_json::json!({ "path": design }));
        let _ = run(&mut s, "cam.job", serde_json::json!({}));

        let reply = run(&mut s, "cam.verify", serde_json::json!({}));
        let cell = reply["checked"]["cell_mm"].as_f64().expect("the cell it judged at");
        let verify_ms = reply["checked"]["ms"].as_f64().expect("its own time");
        let move_count = reply["checked"]["moves"].as_u64().expect("the moves it walked");

        let job = s.cam.clone().expect("a job");
        let body = body_for_setup(&s, &job, 0, "bench").expect("the body");
        let tris = part_triangles(&body, &job, cell, part_offset_of(&job, 0)).expect("the part's triangles");
        let program = crate::cmd::cam_verify::program_of_setup(&job, 0);
        let envelope = job.stock_envelope();
        println!("PINNED JOB  cell {cell:.4} mm · {move_count} moves · {} chords", program.moves.len());

        let scan = hidden_regions(&tris, cell).expect("the part reads");
        let hidden: f64 = scan.regions.iter().map(|r| r.area_mm2 * r.thickness()).sum();
        println!(
            "  SHIPPED  cam.verify {verify_ms:.0} ms end to end; the undercut scan {:.0} ms over {} columns ({:.1} % of the check)",
            scan.ms,
            scan.columns,
            scan.ms / verify_ms * 100.0
        );
        println!(
            "  SHIPPED  {} undercut place(s) {:?} → {hidden:.0} mm³ of material the field cannot hold or remove",
            scan.regions.len(),
            scan.regions.iter().map(|r| (fmt2(r.area_mm2), fmt2(r.roof_depth()), fmt2(r.thickness()))).collect::<Vec<_>>()
        );

        // The height field's own sweep, on the same moves and cell: what a representation must beat.
        let t = Instant::now();
        let mut field = crate::cmd::cam_field::Field::at_cell(envelope, cell);
        for m in &program.moves {
            field.cut(m.from, m.to, m.radius, crate::cmd::cam_field::Tip::Flat);
        }
        let field_ms = t.elapsed().as_secs_f64() * 1000.0;
        println!(
            "  FIELD    {:>5.0} ms sweep · {:>4.1} MB · {} cells, one height each",
            field_ms,
            (field.nx * field.ny * 4) as f64 / 1e6,
            field.nx * field.ny
        );

        let build_started = Instant::now();
        let grid = Grid::build(&tris, cell).expect("the part reads");
        let build_ms = build_started.elapsed().as_secs_f64() * 1000.0;
        let span_started = Instant::now();
        let mut bands = Bands::of(&grid);
        let spans_ms = span_started.elapsed().as_secs_f64() * 1000.0;
        let t = Instant::now();
        for m in &program.moves {
            bands.carve(m.from, m.to, m.radius);
        }
        let bands_ms = t.elapsed().as_secs_f64() * 1000.0;
        println!(
            "  GRID     {} x {} columns at {:.4} mm over the part's own box; {} of them hold material; z from {:.2} to {:.2}",
            grid.nx,
            grid.ny,
            grid.cell,
            grid.col.iter().filter(|c| c.bands > 0).count(),
            grid.z_lo,
            grid.z_hi
        );
        let feed_z = program.moves.iter().filter(|m| !m.rapid).map(|m| m.from[2].min(m.to[2])).fold(f64::INFINITY, f64::min);
        println!("  MOVES    deepest feed Z {feed_z:.2} mm; {} of {} moves are cutting", program.moves.iter().filter(|m| !m.rapid).count(), program.moves.len());
        println!(
            "  DEXEL    {:>5.0} ms sweep · {:>4.1} MB · {} columns, {} span edits · part volume {:.0} mm³ (grid read {build_ms:.0} ms, spans {spans_ms:.0} ms; visited {} cells, {} spans seen)",
            bands_ms,
            bands.bytes() as f64 / 1e6,
            bands.cols.len(),
            bands.edits,
            bands.volume(),
            bands.visited,
            bands.seen_spans,
        );

        let dz = cell * 2.0;
        let t = Instant::now();
        let mut voxels = Voxels::of(&bands, envelope[2], dz);
        let voxel_build = t.elapsed().as_secs_f64() * 1000.0;
        let filled = voxels.filled();
        let t = Instant::now();
        for m in &program.moves {
            voxels.carve(m.from, m.to, m.radius);
        }
        let voxel_ms = t.elapsed().as_secs_f64() * 1000.0;
        println!(
            "  VOXEL    {:>5.0} ms sweep · {:>4.1} MB · {} filled voxels of {} ({:.2} mm voxels) · {} word edits · built in {voxel_build:.0} ms",
            voxel_ms,
            (voxels.mask.len() * 8) as f64 / 1e6,
            filled,
            voxels.mask.len() * 64,
            dz,
            voxels.edits
        );

        // **The same program, lowered so that every pass bites.** The pinned job's own moves skim
        // air over most of the part (it is a face, a boss and a bore on a block that is largely
        // left standing), so the span writes above are rare. Lowering every Z by 6 mm makes the
        // *same paths* remove material continuously: that is the cost of a program that really
        // cuts, which is the case a stock model has to survive.
        let bite: Vec<crate::cmd::cam_verify::VerifyMove> = program
            .moves
            .iter()
            .map(|m| {
                let mut lower = *m;
                lower.from[2] -= 6.0;
                lower.to[2] -= 6.0;
                lower
            })
            .collect();
        let t = Instant::now();
        let mut field = crate::cmd::cam_field::Field::at_cell(envelope, cell);
        for m in &bite {
            field.cut(m.from, m.to, m.radius, crate::cmd::cam_field::Tip::Flat);
        }
        let bite_field_ms = t.elapsed().as_secs_f64() * 1000.0;
        let mut bands = Bands::of(&grid);
        let t = Instant::now();
        for m in &bite {
            bands.carve(m.from, m.to, m.radius);
        }
        let bite_bands_ms = t.elapsed().as_secs_f64() * 1000.0;
        let mut voxels = Voxels::of(&bands, envelope[2], dz);
        let t = Instant::now();
        for m in &bite {
            voxels.carve(m.from, m.to, m.radius);
        }
        let bite_voxel_ms = t.elapsed().as_secs_f64() * 1000.0;
        println!(
            "  BITING   the same 41 172 paths, 6 mm lower: FIELD {bite_field_ms:>5.0} ms · DEXEL {bite_bands_ms:>5.0} ms ({} span edits) · VOXEL {bite_voxel_ms:>5.0} ms",
            bands.edits
        );
    }

    /// **What a B-rep stock would cost, measured on the same job.** `docs/cam-undercuts.md` §4.4
    /// excluded an exact-model stock on structure alone and said plainly that no number had been
    /// measured. This is the number: the kernel's own boolean, once per planned move — the stock
    /// solid cut by the cutter swept along that move — on the pinned job's own geometry.
    ///
    /// The pinned job's 41 172 booleans cannot be run one by one inside a test anyone would wait
    /// for, so the first `SAMPLE` cutting moves are run in the program's own order and *each* is
    /// timed; the body grows as they go, which is the effect the multiplication has to survive. The
    /// figure that is quoted is the mean over the last ten of them — the steady state, and a
    /// conservative one, because the growth is monotone.
    ///
    /// Reproduce:
    ///
    /// ```text
    /// cargo test -p solidcraft-engine --lib measure_what_a_brep_stock \
    ///     -- --ignored --nocapture
    /// ```
    #[test]
    #[ignore = "measurement: the B-rep candidate; run by hand with --ignored --nocapture"]
    fn measure_what_a_brep_stock_would_cost_on_the_pinned_job() {
        use solidcore_record::Vec3;
        use solidcraft_kernel::{BoolOp, boolean, box_solid, cylinder};

        let mut s = crate::Session::default();
        let dir = std::env::temp_dir().join(format!("solidcraft-brep-study-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a scratch dir");
        let design = dir.join("e13g-setupA.solidcraft");
        std::fs::write(&design, include_bytes!("../../../tests/cam/e13g-setupA.solidcraft")).expect("the fixture writes");
        run(&mut s, "doc.open", serde_json::json!({ "path": design }));
        let _ = run(&mut s, "cam.job", serde_json::json!({}));

        let reply = run(&mut s, "cam.verify", serde_json::json!({}));
        let cell = reply["checked"]["cell_mm"].as_f64().expect("the cell it judged at");
        let move_count = reply["checked"]["moves"].as_u64().expect("the moves it walked");
        let job = s.cam.clone().expect("a job");
        let body = body_for_setup(&s, &job, 0, "bench").expect("the body");
        let tris = part_triangles(&body, &job, cell, part_offset_of(&job, 0)).expect("the part's triangles");
        let program = crate::cmd::cam_verify::program_of_setup(&job, 0);

        // The stock a B-rep model would start from: the part's own box, a millimetre proud all
        // round, exactly as the field's envelope is the part's box. Built once, then cut move by
        // move — the exact analogue of `Field::cut`, with the kernel doing the arithmetic.
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for t in &tris {
            for p in t {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        let pad = 1.0;
        let (a, b) = (Vec3::new(lo[0] - pad, lo[1] - pad, lo[2] - pad), Vec3::new(hi[0] + pad, hi[1] + pad, hi[2] + pad));
        let stock = box_solid(a, b).expect("the blank as a solid");

        // One cutter per move: the tool's own disc, swept up and out of the blank. A real campaign
        // would sweep a capsule; a cylinder per move is the *cheapest* honest per-move Boolean, so
        // the number below is a floor and not a scare.
        let cutter = |m: &crate::cmd::cam_verify::VerifyMove| {
            let z0 = lo[2] - pad - 1.0;
            let height = (hi[2] + pad + 2.0) - z0;
            cylinder(Vec3::new(m.from[0], m.from[1], z0), Vec3::Z, m.radius, height).ok()
        };

        const SAMPLE: usize = 480;
        let cutting: Vec<crate::cmd::cam_verify::VerifyMove> = program.moves.iter().copied().filter(|m| !m.rapid).take(SAMPLE).collect();
        println!("PINNED JOB  cell {cell:.4} mm · {move_count} moves · B-rep sample {}", cutting.len());

        // **Cold**: each Boolean against a fresh blank, which is the shape a per-move engine has.
        let mut cold_ms: Vec<f64> = Vec::new();
        for m in cutting.iter().take(20) {
            let Some(tool) = cutter(m) else { continue };
            let t = Instant::now();
            let _ = boolean(&stock, &tool, BoolOp::Cut);
            cold_ms.push(t.elapsed().as_secs_f64() * 1000.0);
        }

        // **Sequential**: the stock cut by every move in the program's order, as one growing body.
        let mut seq_ms: Vec<f64> = Vec::new();
        let mut current = Some(stock);
        let mut failures = 0usize;
        for m in &cutting {
            let Some(tool) = cutter(m) else { continue };
            let Some(stock_now) = current.as_ref() else { break };
            let t = Instant::now();
            match boolean(stock_now, &tool, BoolOp::Cut) {
                Ok(next) => {
                    seq_ms.push(t.elapsed().as_secs_f64() * 1000.0);
                    current = next;
                }
                Err(_) => {
                    failures += 1;
                    seq_ms.push(t.elapsed().as_secs_f64() * 1000.0);
                }
            }
        }
        let mean = |v: &[f64]| if v.is_empty() { f64::NAN } else { v.iter().sum::<f64>() / v.len() as f64 };
        let last10 = seq_ms.len().saturating_sub(10);
        let steady = mean(seq_ms.get(last10..).unwrap_or(&[]));
        let cold = mean(&cold_ms);
        let opening = mean(seq_ms.get(..10).unwrap_or(&[]));
        println!(
            "  BREP     cold {:>6.1} ms · sequential: first 10 {:>6.1} ms, last 10 {:>6.1} ms · {failures} failed of {}",
            cold,
            opening,
            steady,
            seq_ms.len()
        );
        let per = if steady.is_finite() && steady > 0.0 { steady } else { cold };
        let total_s = per * move_count as f64 / 1000.0;
        println!(
            "  MULTIPLY one Boolean per planned move, {per:.1} ms × {move_count} moves = {:.0} s ({:.1} h) on one core; {:.0} s ({:.2} h) across 8",
            total_s,
            total_s / 3600.0,
            total_s / 8.0,
            total_s / 28800.0
        );
        // The comparison the decision needs, on the same receipt sheets.
        println!("  AGAINST  FIELD 379 ms · DEXEL 286 ms · VOXEL 343 ms for the same 41 172 moves (docs/cam-undercuts.md §3)");
    }
}
