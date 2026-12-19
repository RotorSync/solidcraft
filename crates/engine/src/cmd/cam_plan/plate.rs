//! Operations for parallel-sided sheet with modelled bevels on both faces.
//! Work from the actual floor regions (including inner wires), never a projected
//! mouth filled as a disk. A through cylinder belongs to just the first setup.
use super::super::cam_access::discovery;
use super::*;

pub(super) fn rows(
    s: &Session,
    job: &CamJob,
    site: u8,
    body: &ModelBody,
    stock: &mut StockModel,
    q: &CamPlanParams,
    cmd: &'static str,
) -> Result<Option<Vec<PlanOp>>> {
    if job.is_rotary() || job.face_z.abs() > 1e-5 || site > 1 {
        return Ok(None);
    }
    let current = discovery(s, job, site, cmd)?;
    let features = &current.features;
    let Some(bevel) = features.iter().find(|f| f.kind == "perimeter_bevel") else { return Ok(None) };
    let opposite = discovery(s, job, 1 - site, cmd)?;
    let other = &opposite.features;
    // This trace strategy uses identical axial and radial offsets. Leave
    // other angles to the angle-matched planner, never cut them at 45°.
    if !other.iter().any(|f| f.kind == "perimeter_bevel")
        || features.iter().chain(other).any(|f| f.side == "Unreachable" || f.slope_deg.is_some_and(|a| (a - 45.).abs() > 0.01))
    {
        return Ok(None);
    }
    let tools = flat_mills_widest_first(job);
    let cone = job
        .tools
        .iter()
        .find(|t| t.tool.kind == cam_core::ToolType::Cone && t.tool.half_angle().is_some_and(|angle| (angle.to_degrees() - 45.).abs() < 0.01))
        .ok_or_else(|| bad(cmd, "modelled bevels need a 90 degree chamfer cutter"))?;
    let mut out = Vec::new();
    let mut add = |mut spec: CamOperation, tool: &JobTool, target: Target, description: String| -> Result<()> {
        spec.setup = site;
        spec.tool = Some(tool.number);
        let m = measure_on(s, job, &spec, Some(stock), site, cmd).map_err(|e| bad(cmd, format!("{}: {e}", spec.id)))?;
        let row = PlanOp {
            state: state_of(job, &spec),
            spec,
            target,
            surface: job.face_z,
            tool_source: "plan",
            tool_name: tool.name.clone(),
            tool_diameter: tool.tool.diameter,
            rpm: m.settings.rpm.unwrap_or(0.),
            feed: m.settings.feed,
            plunge: m.settings.plunge,
            stepdown: m.settings.stepdown,
            stepover: m.settings.stepover,
            est_seconds: m.seconds,
            passes: m.levels,
            holes: m.holes,
            area: m.area,
            alternatives: Vec::new(),
            advisory: Some(description),
            estimated: false,
            stage: "single",
            leave: 0.,
            finishes: None,
            coverage: m.coverage,
            winner: m.winner,
            motion: m.motion,
        };
        push_op(&mut out, stock, job, Some(body), row);
        Ok(())
    };
    for f in features.iter().filter(|f| f.kind == "through_hole") {
        let (Some(at), Some(diameter)) = (f.centre, f.diameter_mm) else { continue };
        let mill = tools
            .iter()
            .find(|m| m.tool.diameter < diameter - 1e-5)
            .ok_or_else(|| bad(cmd, format!("no flat mill fits the {diameter:.3} mm bore")))?;
        let depth = f.depth_mm;
        let spec = CamOperation {
            id: format!("plan-wall-{}-bore", f.face),
            holes: vec![solidcraft_doc::cam::CamHolePoint { at, diameter }],
            depth: Some(depth),
            ..planned_op("bore")
        };
        let target = Target::Bore { loops: vec![], holes: vec![Hole { centre: P2::new(at[0], at[1]), diameter }], depth, through: true, helix: true };
        add(spec, mill, target, format!("Through bore on cylindrical face {}", f.face))?;
    }
    for f in features.iter().filter(|f| matches!(f.kind.as_str(), "floor" | "shallow_recess")) {
        let area = operation_face(body, f.face, &job.frame)?;
        let depth = f.depth_mm;
        let (at, half) = area.region.max_inscribed_point().ok_or_else(|| bad(cmd, "empty trimmed recess"))?;
        let mill = tools
            .iter()
            .find(|m| m.tool.diameter < 2. * half - 1e-5 && !area.region.inflate(-m.tool.radius()).is_empty())
            .ok_or_else(|| bad(cmd, format!("face {} needs a flat cutter below {:.4} mm at ({:.2},{:.2})", f.face, 2. * half, at.x, at.y)))?;
        let spec =
            CamOperation { id: format!("plan-floor-{}-pocket", f.face), face: Some(f.face as u64), depth: Some(depth), ..planned_op("pocket") };
        let target =
            Target::Level { face: f.face as u64, area: area.region.area().abs(), depth, loops: vec![], planned: area.region, estimate: None };
        add(spec, mill, target, format!("Trimmed CAD floor at {depth:.3} mm, {} islands", f.islands))?;
    }
    let polygon = |region: &Region| -> Result<CamRegion> {
        let [ring] = region.loops() else { return Err(bad(cmd, "expected a single closed profile")) };
        Ok(CamRegion { polygon: ring.iter().map(|p| [p.x, p.y]).collect(), ..Default::default() })
    };
    for f in features.iter().filter(|f| matches!(f.kind.as_str(), "countersink" | "perimeter_bevel")) {
        let depth = f.depth_mm;
        let tip = cone.tool.tip_radius();
        // The cutter axis is one tip radius inside the neck or outside
        // the vertical wall. Use a trace so a mouth is never filled as a disk.
        use solidcraft_doc::cam::CamPathPiece;
        let (path, tag) = if let (Some(centre), Some(d)) = (f.centre, f.diameter_mm) {
            let radius = d * 0.5 - depth - tip;
            if radius <= 0. {
                return Err(bad(cmd, "chamfer point will not fit the neck"));
            }
            (vec![CamPathPiece::Arc { centre, radius, start_deg: 0., sweep_deg: 360. }], "chamfer")
        } else {
            let profile = polygon(&job.outer.inflate(depth + tip))?.polygon;
            (
                profile
                    .iter()
                    .zip(profile.iter().cycle().skip(1))
                    .filter(|(a, b)| a != b)
                    .map(|(&from, &to)| CamPathPiece::Line { from, to })
                    .collect(),
                "perimeter",
            )
        };
        let spec = CamOperation { id: format!("plan-bevel-{}-{tag}", f.face), path, depth: Some(depth), ..planned_op("trace") };
        let target = Target::Engrave { loops: vec![], area: 0., width: 2. * (tip + depth), depth };
        add(spec, cone, target, format!("Modelled {tag} on face {}, {depth:.3} mm at 45 degrees", f.face))?;
    }
    if site == 1 && release_policy(job, site) == ReleasePolicy::Final {
        let outline = q.outline.as_ref();
        let skin = outline.and_then(|o| o.skin_mm).unwrap_or(0.);
        let depth = job.stock.size[2] - skin;
        if !skin.is_finite() || skin < 0. || depth < MIN_CUT_MM {
            return Err(bad(cmd, "outline skin must leave a positive cut depth"));
        }
        let profile = job.outer.inflate(bevel.depth_mm);
        let mill = tools.first().ok_or_else(|| bad(cmd, "a flat mill is required for the profile"))?;
        let tabs = match outline.and_then(|o| o.tabs.as_ref()) {
            Some(t) if t.count == 0 => None,
            Some(t) => Some(solidcraft_doc::cam::CamTabs { count: t.count, width: t.width, height: t.height, start_deg: t.start_deg.unwrap_or(0.) }),
            None => Some(solidcraft_doc::cam::CamTabs { count: 4, width: 3., height: 1.6_f64.min(depth * 0.8), start_deg: 0. }),
        };
        let spec = CamOperation {
            id: "plan-release-contour".into(),
            region: Some(polygon(&profile)?),
            side: Some("outside".into()),
            tabs: tabs.clone(),
            depth: Some(depth),
            ..planned_op("contour")
        };
        let target = Target::Outline {
            loop_ordinal: 0,
            depth,
            area: profile.area().abs(),
            skin,
            tabs,
            step: None,
            silhouette: profile.loops().first().cloned(),
            truth: None,
        };
        add(spec, mill, target, "Final outside profile".into())?;
    }
    Ok(Some(out))
}

/// Exclude only the rim swept by a prior bevel, preserving unrelated sharp
/// edges and all the support checks for the remaining candidates.
pub(super) fn already_bevelled(job: &CamJob, site: u8, edge: &crate::cmd::cam_edges::CutEdge) -> bool {
    use solidcraft_doc::cam::CamPathPiece;
    job.setup.operations.iter().filter(|o| o.setup == site && o.op == "trace").any(|o| {
        let Some(tool) = job.tool_for(o.tool).filter(|t| t.tool.kind == cam_core::ToolType::Cone) else { return false };
        let Some(depth) = o.depth else { return false };
        if edge.above < -depth - 0.01 || edge.rim.is_empty() {
            return false;
        }
        let reach = tool.tool.half_width_at(depth).unwrap_or(0.) + 0.025;
        edge.rim.iter().all(|p| {
            o.path.iter().any(|piece| match piece {
                CamPathPiece::Arc { centre, radius, sweep_deg, .. } => {
                    sweep_deg.abs() >= 359.999 && (p.dist(P2::new(centre[0], centre[1])) - radius).abs() <= reach
                }
                CamPathPiece::Line { from, to } => {
                    cam_core::geom::point_segment_distance(*p, P2::new(from[0], from[1]), P2::new(to[0], to[1])) <= reach
                }
            })
        })
    })
}
