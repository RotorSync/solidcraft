//! The job: a DXF in, a complete `toolpath.json` document out.
//!
//! The drawing is read with [`crate::dxf`], interpreted by nesting depth, and turned into
//! operations in the order a machinist would run them:
//!
//! 1. **face** the top (optional),
//! 2. **drill** the holes that a drill tool matches,
//! 3. **bore** the circles too big for the cutter, when asked (circle milling),
//! 4. **pocket** the holes that need clearing (and any circle without a matching drill),
//!    with adaptive clearing instead when the job asks for it,
//! 5. **profile** the outside last, with tabs, so the part stays held until everything
//!    else is finished.
//!
//! Nesting depth decides what a loop *is*: depth 0 is a part outline, depth 1 a hole in
//! that part, depth 2 an island inside that hole. That is the same even-odd rule the DXF
//! viewer draws with, so what you see on screen is what gets cut.

use serde::{Deserialize, Serialize};

use crate::dxf::{self, DxfImport};
use crate::entry::EntryMode;
use crate::error::{Error, Result};
use crate::geom::{Bounds, P2, CHORD_TOL};
use crate::model::{Stock, Toolpath};
use crate::ops::adaptive::AdaptiveRequest;
use crate::ops::bore::{BoreRequest, Hole};
use crate::ops::contour::{ContourRequest, Side, Tabs};
use crate::ops::drill::{DrillRequest, PeckMode};
use crate::ops::face::FaceRequest;
use crate::ops::pocket::PocketRequest;
use crate::region::{point_in_polygon, InOut, Region};
use crate::tool::{Settings, Tool};

/// Everything the CLI and an advisor can drive without touching the core.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct JobConfig {
    /// Explicit stock. When absent it is derived from the part's bounding box plus
    /// `margin` on every side.
    pub stock: Option<Stock>,
    /// Stock thickness when the stock is derived, mm.
    pub thickness: f64,
    /// Extra material around the part on every side when the stock is derived, mm.
    pub margin: f64,
    pub material: String,
    /// The tool table. `tools[0]` does everything unless a specific id is named.
    pub tools: Vec<Tool>,
    pub settings: Settings,
    /// Skim the top face before cutting.
    pub face: bool,
    /// Depth of the facing skim, mm (positive; cut downwards).
    pub face_depth: f64,
    /// Cut profiles and pockets through the full stock thickness.
    pub through: bool,
    /// Explicit cut depth, negative, in the stock frame. Overrides `through`.
    pub depth: Option<f64>,
    /// Depth of pockets when not cutting through, negative.
    pub pocket_depth: Option<f64>,
    pub entry: EntryMode,
    /// Tabs on the profile. `None` cuts the part free.
    pub tabs: Option<Tabs>,
    /// Tool id used for drilling circles; `None` pockets them instead.
    pub drill_tool: Option<String>,
    /// Circle-mill the holes larger than the milling tool instead of pocketing them.
    /// Drilling still wins for a hole that matches a drill.
    pub bore_holes: bool,
    /// Clear pockets with an adaptive constant-engagement spiral instead of concentric
    /// rings: a smaller radial step, a deeper axial pass, one pass per level. Off by
    /// default, because it trades path length for engagement and that is a machining
    /// decision, not a formatting one.
    pub adaptive_pockets: bool,
    /// How far past the start point to keep cutting on a profile, mm.
    pub overlap: f64,
    /// Material left on the wall, mm.
    pub radial_stock: f64,
}

impl Default for JobConfig {
    fn default() -> Self {
        JobConfig {
            stock: None,
            thickness: 12.0,
            margin: 0.0,
            material: "aluminum_6061".to_string(),
            tools: vec![Tool::default_flat()],
            settings: Settings::default(),
            face: false,
            face_depth: 0.5,
            through: true,
            depth: None,
            pocket_depth: None,
            entry: EntryMode::default(),
            tabs: None,
            drill_tool: None,
            bore_holes: false,
            adaptive_pockets: false,
            overlap: 0.5,
            radial_stock: 0.0,
        }
    }
}

impl JobConfig {
    pub fn validate(&self) -> Result<()> {
        self.settings.validate()?;
        if self.tools.is_empty() {
            return Err(Error::config("no tools are defined".to_string()));
        }
        for t in &self.tools {
            t.validate()?;
        }
        if !self.thickness.is_finite() || self.thickness <= 0.0 {
            return Err(Error::config(format!(
                "thickness must be positive, got {}",
                self.thickness
            )));
        }
        if self.margin < 0.0 {
            return Err(Error::config("margin must not be negative".to_string()));
        }
        Ok(())
    }

    /// The tool that does the milling: the first one that is not the drill.
    pub fn milling_tool(&self) -> Result<&Tool> {
        let drill = self.drill_tool.as_deref();
        if let Some(t) = self.tools.iter().find(|t| Some(t.id.as_str()) != drill) {
            return Ok(t);
        }
        self.tools
            .first()
            .ok_or_else(|| Error::config("the tool table is empty".to_string()))
    }
}

/// Read a DXF and plan the whole job.
pub fn plan_file(path: impl AsRef<std::path::Path>, cfg: &JobConfig) -> Result<Toolpath> {
    let import = dxf::load(path)?;
    plan(&import, cfg)
}

/// Plan a job from an already-parsed drawing.
pub fn plan(import: &DxfImport, cfg: &JobConfig) -> Result<Toolpath> {
    cfg.validate()?;
    let mut warnings = import.warnings.clone();

    // --- geometry -----------------------------------------------------------
    let mut geometry = import.clone();
    let part = geometry
        .bounds()
        .ok_or_else(|| Error::dxf("the drawing has no geometry".to_string()))?;
    // The stock frame is X/Y centred on the stock and Z=0 at its top, so the part is moved
    // to the middle of the stock.
    geometry.translate(part.center())?;

    let stock = match &cfg.stock {
        Some(s) => s.clone(),
        None => {
            let w = part.width() + 2.0 * cfg.margin;
            let h = part.height() + 2.0 * cfg.margin;
            Stock::new([w, h, cfg.thickness], cfg.material.clone())
        }
    };
    let stock_thickness = stock.size[2];

    let material = Region::from_contours(&geometry.contours, CHORD_TOL);
    if material.is_empty() {
        return Err(Error::dxf(
            "the contours do not enclose an area: nothing to machine".to_string(),
        ));
    }
    let depths = material.depths().to_vec();
    let mut job = Toolpath::new(stock.clone(), cfg.tools.clone());
    let milling = cfg.milling_tool()?.clone();
    let cut_depth = cfg.depth.unwrap_or(if cfg.through {
        -stock_thickness
    } else {
        -(stock_thickness * 2.0 / 3.0)
    });

    // --- face ---------------------------------------------------------------
    if cfg.face {
        let req = FaceRequest::new(
            "op-face",
            &milling,
            cfg.settings,
            stock.xy_bounds(),
            -cfg.face_depth.abs(),
        );
        job.operations.push(crate::ops::face::plan(&req)?);
    }

    // --- drill --------------------------------------------------------------
    // Remember every hole the drill removes, so the pocket planner can leave it alone.
    let mut drilled: Vec<P2> = Vec::new();
    let mut drill_diameter = 0.0_f64;
    if let Some(drill_id) = &cfg.drill_tool {
        let drill = cfg
            .tools
            .iter()
            .find(|t| &t.id == drill_id)
            .ok_or_else(|| Error::config(format!("drill tool {drill_id} is not in the tool table")))?;
        // `geometry` has been moved into the stock frame; `import` has not. Drilling from
        // the untranslated centres puts the holes wherever the drawing happened to sit.
        let centres: Vec<P2> = geometry
            .holes
            .iter()
            .filter(|h| (h.diameter - drill.diameter).abs() <= 0.05)
            .map(|h| h.center)
            .collect();
        if !centres.is_empty() {
            drilled.clone_from(&centres);
            drill_diameter = drill.diameter;
            let depth = cfg.pocket_depth.map_or(cut_depth, |d| d.min(cut_depth));
            let mut req = DrillRequest::new("op-drill", drill, cfg.settings, &centres, depth);
            req.peck = Some(cfg.settings.stepdown.max(0.5));
            req.peck_mode = PeckMode::FullRetract;
            job.operations.push(crate::ops::drill::plan(&req)?);
        }
    }

    // --- bore ---------------------------------------------------------------
    // A hole bigger than the cutter used to be cleared ring by ring as a pocket. Circle
    // milling it is the same work a machinist would do: helix the core out once, then
    // step out to the wall, so the hole comes out round and the wall is on size.
    let mut bored: Vec<P2> = Vec::new();
    if cfg.bore_holes {
        let holes: Vec<Hole> = geometry
            .holes
            .iter()
            .filter(|h| !drilled.iter().any(|c| c.dist(h.center) <= 1e-3))
            .filter(|h| h.diameter > milling.diameter + 1e-6)
            .map(|h| Hole::new(h.center, h.diameter))
            .collect();
        if !holes.is_empty() {
            let depth = cfg.pocket_depth.map_or(cut_depth, |d| d.min(cut_depth));
            let mut req = BoreRequest::new("op-bore", &milling, cfg.settings, &holes, depth);
            req.radial_stock = cfg.radial_stock;
            req.entry = cfg.entry;
            req.material = cfg.material.clone();
            job.operations.push(crate::ops::bore::plan(&req)?);
            bored.extend(holes.iter().map(|h| h.centre));
        }
    }

    // --- pockets ------------------------------------------------------------
    let pocket_depth = cfg.pocket_depth.unwrap_or(cut_depth).max(cut_depth - 100.0);
    let mut pocket_no = 0;
    for (i, _loop) in material.loops().iter().enumerate() {
        if depths.get(i).copied().unwrap_or(0) % 2 == 0 {
            continue;
        }
        if is_drilled(material.loops().get(i).map_or(&[][..], Vec::as_slice), &drilled, drill_diameter) {
            continue;
        }
        // A circle the bore op already put a wall in has nothing left to pocket.
        if let Some(b) = Bounds::from_points(material.loops()[i].as_slice()) {
            if bored.iter().any(|c| c.dist(b.center()) <= 0.5) {
                continue;
            }
        }
        let Some(region) = hole_region(&material, i)? else {
            continue;
        };
        if region.is_empty() {
            continue;
        }
        pocket_no += 1;
        if cfg.adaptive_pockets {
            let mut req = AdaptiveRequest::new(
                format!("op-adaptive-{pocket_no}"),
                &milling,
                cfg.settings,
                &region,
                pocket_depth,
            );
            req.entry = cfg.entry;
            req.material = cfg.material.clone();
            req.radial_stock = cfg.radial_stock;
            job.operations.push(crate::ops::adaptive::plan(&req)?);
        } else {
            let mut req = PocketRequest::new(
                format!("op-pocket-{pocket_no}"),
                &milling,
                cfg.settings,
                &region,
                pocket_depth,
            );
            req.entry = cfg.entry;
            req.material = cfg.material.clone();
            req.radial_stock = cfg.radial_stock;
            job.operations.push(crate::ops::pocket::plan(&req)?);
        }
    }

    // --- profile ------------------------------------------------------------
    let mut contour_no = 0;
    for (i, loop_pts) in material.loops().iter().enumerate() {
        if depths.get(i).copied().unwrap_or(0) != 0 {
            continue;
        }
        contour_no += 1;
        let boundary = Region::new(vec![loop_pts.clone()]);
        let mut req = ContourRequest::new(
            format!("op-contour-{contour_no}"),
            &milling,
            cfg.settings,
            &boundary,
            Side::Outside,
            cut_depth,
        );
        req.tabs = cfg.tabs;
        req.material = cfg.material.clone();
        req.radial_stock = cfg.radial_stock;
        req.overlap = cfg.overlap;
        job.operations.push(crate::ops::contour::plan(&req)?);
    }

    if !milling.is_flat() {
        warnings.push(format!(
            "tool {} is a {}, so pocket floors will be scalloped by its nose radius",
            milling.id,
            milling.kind.as_str()
        ));
    }
    if job.operations.is_empty() {
        return Err(Error::dxf(
            "the drawing produced no operations: check that it has closed outlines".to_string(),
        ));
    }
    for w in warnings {
        job.warn(w);
    }
    Ok(job)
}

/// The region to clear for hole loop `index`: the hole polygon minus any island inside it.
fn hole_region(material: &Region, index: usize) -> Result<Option<Region>> {
    let Some(hole) = material.loops().get(index) else {
        return Ok(None);
    };
    let hole_depth = material.depths().get(index).copied().unwrap_or(0);
    let mut out = Region::new(vec![hole.clone()]);
    for j in 0..material.loops().len() {
        if j == index || material.depths().get(j).copied().unwrap_or(0) <= hole_depth {
            continue;
        }
        let Some(probe) = material.probe(j) else { continue };
        if point_in_polygon(probe, hole) == InOut::Inside {
            if let Some(other) = material.loops().get(j) {
                out = out.difference(&Region::new(vec![other.clone()]))?;
            }
        }
    }
    Ok(Some(out))
}

/// Is this loop a hole the drill already removed?
///
/// A 5 mm hole in a drawing means "drill it", not "clear it with the end mill": the mill is
/// usually bigger than the hole, and even when it is not, a helical pocket in a hole five
/// millimetres across is strictly worse than one plunge. A loop counts as drilled when it is
/// no bigger than the drill (plus a little slack for the coordinates in the drawing) and a
/// drilled centre sits at its middle.
fn is_drilled(loop_pts: &[P2], centres: &[P2], drill_diameter: f64) -> bool {
    if drill_diameter <= 0.0 || loop_pts.len() < 3 {
        return false;
    }
    let Some(b) = Bounds::from_points(loop_pts) else {
        return false;
    };
    if b.width() > drill_diameter + 0.5 || b.height() > drill_diameter + 0.5 {
        return false;
    }
    let centre = b.center();
    centres.iter().any(|p| p.dist(centre) <= drill_diameter)
}

/// Nesting depth of every loop: how many other loops contain it.
///
/// Prefer [`Region::depths`], which uses a probe taken just inside each loop's own edge;
/// a loop's first vertex sits *on* its own boundary and can sit on a neighbour's too.
pub fn loop_depths(loops: &[Vec<P2>]) -> Vec<usize> {
    let mut out = Vec::with_capacity(loops.len());
    for (i, l) in loops.iter().enumerate() {
        let Some(probe) = l.first() else {
            out.push(0);
            continue;
        };
        let mut depth = 0;
        for (j, other) in loops.iter().enumerate() {
            if i == j {
                continue;
            }
            if point_in_polygon(*probe, other) == InOut::Inside {
                depth += 1;
            }
        }
        out.push(depth);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Bounds;
    use crate::tool::ToolType;

    /// A 40 x 40 plate with a 10 mm hole in the middle and one 5 mm circle.
    fn plate() -> DxfImport {
        let outer = Bounds::new(P2::new(-20.0, -20.0), P2::new(20.0, 20.0));
        let hole = Bounds::new(P2::new(-5.0, -5.0), P2::new(5.0, 5.0));
        let contours = vec![
            crate::geom::Contour::from_points(&outer.rect_points()),
            crate::geom::Contour::from_points(&hole.rect_points()),
        ];
        DxfImport {
            contours,
            holes: vec![crate::dxf::Hole {
                center: P2::new(12.0, 12.0),
                diameter: 5.0,
            }],
            unit_scale: 1.0,
            unit_name: "mm".to_string(),
            warnings: Vec::new(),
        }
    }

    #[test]
    fn nesting_depth_finds_outline_and_hole() {
        let import = plate();
        let region = Region::from_contours(&import.contours, CHORD_TOL);
        let mut sorted = region.depths().to_vec();
        sorted.sort_unstable();
        assert_eq!(sorted, vec![0, 1]);
    }

    #[test]
    fn a_plate_and_a_hole_become_a_pocket_and_a_profile() {
        let import = plate();
        let cfg = JobConfig::default();
        let job = plan(&import, &cfg).expect("plan");
        assert_eq!(job.stock.origin, "top_center");
        // Stock derived from the 40 x 40 part, 12 mm thick.
        assert!((job.stock.size[0] - 40.0).abs() < 1e-9);
        assert!((job.stock.size[2] - 12.0).abs() < 1e-9);
        let kinds: Vec<&str> = job.operations.iter().map(|o| o.kind.as_str()).collect();
        assert!(kinds.contains(&"pocket"), "{kinds:?}");
        assert!(kinds.contains(&"contour"), "{kinds:?}");
        // The profile is last, so the part is only cut free at the end.
        assert_eq!(kinds.last().copied(), Some("contour"));
    }

    #[test]
    fn a_job_serialises_and_reloads() {
        let import = plate();
        let job = plan(&import, &JobConfig::default()).expect("plan");
        let json = job.to_json().expect("json");
        let back = Toolpath::from_json(&json).expect("parse");
        assert_eq!(back.operations.len(), job.operations.len());
        assert_eq!(back.stock.size, job.stock.size);
    }

    #[test]
    fn a_bad_config_is_reported_before_any_geometry_runs() {
        let mut cfg = JobConfig::default();
        cfg.thickness = 0.0;
        assert!(cfg.validate().is_err());
        cfg.thickness = 12.0;
        cfg.tools.clear();
        assert!(cfg.validate().is_err());
    }

    #[test]
    fn a_hole_bigger_than_the_cutter_is_bored_when_asked() {
        let import = plate();
        let mut cfg = JobConfig::default();
        // A 3.175 mm cutter, so the drawing's 5 mm circle is bigger than the tool.
        cfg.tools = vec![Tool::new("T1", ToolType::Flat, 3.175)];
        cfg.bore_holes = true;
        let job = plan(&import, &cfg).expect("plan");
        let kinds: Vec<&str> = job.operations.iter().map(|o| o.kind.as_str()).collect();
        // The 5 mm circle is bigger than the default end mill, so it is circle-milled.
        assert!(kinds.contains(&"bore"), "{kinds:?}");
        // The square-ish 10 mm contour still has to be pocketed: you cannot bore a corner.
        assert!(kinds.contains(&"pocket"), "{kinds:?}");
        // Boring comes before pocketing, and the profile still comes last.
        let bore_at = kinds.iter().position(|k| *k == "bore").unwrap_or(usize::MAX);
        let pocket_at = kinds.iter().position(|k| *k == "pocket").unwrap_or(0);
        assert!(bore_at < pocket_at, "{kinds:?}");
        assert_eq!(kinds.last().copied(), Some("contour"));
    }

    #[test]
    fn without_the_bore_flag_a_round_hole_stays_a_pocket() {
        let import = plate();
        let cfg = JobConfig::default();
        let job = plan(&import, &cfg).expect("plan");
        let kinds: Vec<&str> = job.operations.iter().map(|o| o.kind.as_str()).collect();
        assert!(!kinds.contains(&"bore"), "{kinds:?}");
        assert!(kinds.contains(&"pocket"), "{kinds:?}");
    }

    #[test]
    fn a_bored_hole_is_not_also_pocketed() {
        let import = plate();
        let mut cfg = JobConfig::default();
        cfg.tools = vec![Tool::new("T1", ToolType::Flat, 3.175)];
        cfg.bore_holes = true;
        let job = plan(&import, &cfg).expect("plan");
        // Exactly one pocket: the 10 mm square contour. The 5 mm circle moved to the bore.
        let pockets = job
            .operations
            .iter()
            .filter(|o| o.kind.as_str() == "pocket")
            .count();
        let bores = job
            .operations
            .iter()
            .filter(|o| o.kind.as_str() == "bore")
            .count();
        assert_eq!(bores, 1, "one bore operation");
        assert_eq!(pockets, 1, "the square hole is pocketed once, not twice");
    }

    #[test]
    fn adaptive_pockets_replace_the_concentric_pocket_pass() {
        let import = plate();
        let mut cfg = JobConfig::default();
        cfg.adaptive_pockets = true;
        let job = plan(&import, &cfg).expect("plan");
        let kinds: Vec<&str> = job.operations.iter().map(|o| o.kind.as_str()).collect();
        assert!(kinds.contains(&"adaptive"), "{kinds:?}");
        assert!(!kinds.contains(&"pocket"), "{kinds:?}");
        // The profile still comes last: the part is only cut free at the end.
        assert_eq!(kinds.last().copied(), Some("contour"), "{kinds:?}");
        // The adaptive op reports the deeper axial pass it actually took, so the cycle
        // time is measured against the real cut and not the requested stepdown.
        let adaptive = job
            .operations
            .iter()
            .find(|o| o.kind.as_str() == "adaptive")
            .expect("an adaptive operation");
        assert!(
            adaptive.settings.stepdown > cfg.settings.stepdown,
            "stepdown {} did not deepen",
            adaptive.settings.stepdown
        );
        assert!((adaptive.min_z() - (-cfg.thickness)).abs() < 1e-9);
    }

    #[test]
    fn adaptive_clearing_is_off_by_default() {
        let import = plate();
        let cfg = JobConfig::default();
        assert!(!cfg.adaptive_pockets, "the strategy is opt-in");
        let job = plan(&import, &cfg).expect("plan");
        let kinds: Vec<&str> = job.operations.iter().map(|o| o.kind.as_str()).collect();
        assert!(!kinds.contains(&"adaptive"), "{kinds:?}");
        assert!(kinds.contains(&"pocket"), "{kinds:?}");
    }

    #[test]
    fn adaptive_and_bore_together_still_leave_the_round_hole_to_the_bore() {
        let import = plate();
        let mut cfg = JobConfig::default();
        cfg.tools = vec![Tool::new("T1", ToolType::Flat, 3.175)];
        cfg.bore_holes = true;
        cfg.adaptive_pockets = true;
        let job = plan(&import, &cfg).expect("plan");
        let kinds: Vec<&str> = job.operations.iter().map(|o| o.kind.as_str()).collect();
        assert_eq!(kinds.iter().filter(|k| **k == "bore").count(), 1, "{kinds:?}");
        assert_eq!(
            kinds.iter().filter(|k| **k == "adaptive").count(),
            1,
            "{kinds:?}"
        );
    }
}
