//! Flat machining access, derived from the trimmed B-rep before any stock cuts.
use super::cam::{CamJob, body_for_setup, operation_face};
use crate::Session;
use crate::schema::cam_plan::{AccessFeature as Feature, AccessReport};
use solidcraft_doc::{ModelBody, cam::CamOperation};
use solidcraft_kernel::FaceSurface;

const EPS: f64 = 1e-5;

pub(crate) fn instructions(job: &CamJob) -> String {
    let placement = job.setup.placement(1);
    let axis = if placement.mirrors_y() { "X" } else { "Y" };
    let datum = super::cam_flip::fold_words_of(job, 1)
        .filter(|_| placement.pins.is_some())
        .map(|f| f.through_words())
        .unwrap_or_else(|| "the blank midline. Register the retained frame against the stops".into());
    let [x, y] = job.zero_on_plate(1);
    format!(
        "Side B: flip 180 degrees about {axis} through {datum}. Re-clamp. Re-zero XY at plate X{x:.3} Y{y:.3}, Z0 on the upward stock surface. Check registration before starting."
    )
}

/// Classify one physical orientation. The transformed body preserves the face
/// references used by operation_face on that setup, including lettering islands.
pub(crate) fn discover(body: &ModelBody, job: &CamJob, site: u8) -> Vec<Feature> {
    let side = if site == 0 { "SideA" } else { "SideB" };
    let unknown = Feature {
        side: "Unreachable".into(),
        kind: "unresolved".into(),
        face: 0,
        depth_mm: 0.,
        centre: None,
        diameter_mm: None,
        islands: 0,
        slope_deg: None,
    };
    let Ok(faces) = body.body.faces((body.body.size() * 2e-3).max(1e-9)) else { return vec![unknown] };
    let top = faces.iter().filter(|f| f.plane_normal.is_some_and(|n| n.z > 1. - EPS)).map(|f| f.centroid.z).fold(f64::NEG_INFINITY, f64::max);
    let bottom = faces.iter().filter(|f| f.plane_normal.is_some_and(|n| n.z < -1. + EPS)).map(|f| f.centroid.z).fold(f64::INFINITY, f64::min);
    if !top.is_finite() || bottom >= top {
        return vec![unknown];
    }
    let mut features: Vec<Feature> = Vec::new();
    let mut bounds = vec![(f64::INFINITY, f64::NEG_INFINITY); body.body.face_count()];
    let mut neighbours = vec![Vec::new(); bounds.len()];
    let edges = body.body.edge_faces_and_points();
    for (ids, points) in &edges {
        for &id in ids {
            let Some((lo, hi)) = bounds.get_mut(id as usize) else { continue };
            for p in points {
                *lo = lo.min(p.z);
                *hi = hi.max(p.z);
            }
            neighbours[id as usize].extend(ids.iter().filter(|&&other| other != id).map(|&i| i as usize));
        }
    }
    let surfaces: Vec<_> = (0..bounds.len()).map(|i| solidcraft_kernel::face_surface(&body.body, i)).collect();
    // A complete perimeter trace is warranted only when every edge of the
    // outer trim meets a bevel of the same section. Inner wires can be lead-ins.
    let largest = faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z > 1. - EPS) && (f.centroid.z - top).abs() < EPS)
        .max_by(|a, b| a.area.total_cmp(&b.area));
    let mut outside = std::collections::BTreeSet::new();
    if let Some(land) = largest
        && let Ok(wires) = solidcraft_kernel::face_boundaries(&body.body, land.index)
    {
        let span = |wire: &[solidcraft_kernel::BoundaryEdge]| {
            let mut lo = [f64::INFINITY; 2];
            let mut hi = [f64::NEG_INFINITY; 2];
            for p in wire.iter().filter_map(|e| edges.get(e.edge)).flat_map(|(_, points)| points) {
                lo = [lo[0].min(p.x), lo[1].min(p.y)];
                hi = [hi[0].max(p.x), hi[1].max(p.y)];
            }
            (hi[0] - lo[0]) + (hi[1] - lo[1])
        };
        if let Some(wire) = wires.iter().max_by(|a, b| span(a).total_cmp(&span(b))) {
            outside.extend(wire.iter().filter_map(|e| e.neighbor));
            let mut bevels = outside.iter().filter_map(|&j| {
                let &(lo, hi) = bounds.get(j)?;
                if (hi - top).abs() > EPS || hi - lo <= EPS {
                    return None;
                }
                let slope = match &surfaces[j] {
                    Some(FaceSurface::Cone { axis, half_angle, .. }) if axis.vec().z.abs() > 1. - EPS => 90. - half_angle.to_degrees(),
                    _ => faces.iter().find(|f| f.index == j)?.plane_normal?.z.clamp(-1., 1.).acos().to_degrees(),
                };
                (slope > EPS && slope < 90. - EPS).then_some((j, hi - lo, slope))
            });
            if let Some((face, depth_mm, slope)) = bevels.next() {
                let full = wire.iter().all(|e| e.neighbor.is_some())
                    && bevels.filter(|(_, depth, angle)| (depth - depth_mm).abs() < EPS && (angle - slope).abs() < EPS).count() + 1 == outside.len();
                features.push(Feature {
                    side: side.into(),
                    kind: if full { "perimeter_bevel" } else { "partial_bevel" }.into(),
                    face,
                    depth_mm,
                    slope_deg: Some(slope),
                    ..unknown.clone()
                });
            }
        }
    }
    for f in &faces {
        let i = f.index;
        let Some(&(lo, hi)) = bounds.get(i) else { continue };
        let mut feature = Feature { side: side.into(), face: i, ..unknown.clone() };
        if let Some(n) = f.plane_normal {
            if n.z > 1. - EPS && f.centroid.z < top - EPS {
                feature.depth_mm = top - f.centroid.z;
                feature.kind = if feature.depth_mm <= 0.15 + EPS { "shallow_recess" } else { "floor" }.into();
                if let Ok(wires) = solidcraft_kernel::face_boundaries(&body.body, i) {
                    feature.islands = wires.len().saturating_sub(1);
                    // The centroid can be in an island. Only classify an
                    // obstruction when the ray actually visits this face.
                    if let Ok(hits) = body.body.face_hits_by_ray([f.centroid.x, f.centroid.y, top + 1.], [0., 0., -1.])
                        && hits.iter().any(|h| h.face as usize == i)
                        && hits.iter().any(|h| h.point[2] > f.centroid.z + EPS)
                    {
                        feature.side = "Unreachable".into();
                    }
                } else {
                    feature.side = "Unreachable".into();
                }
                features.push(feature);
            }
            continue;
        }
        if outside.contains(&i) {
            continue;
        }
        let at = |x: f64, y: f64| Some([x - job.frame.centre.x, y - job.frame.centre.y]);
        match &surfaces[i] {
            Some(FaceSurface::Cone { apex, axis, half_angle }) if axis.vec().z.abs() > 0.99999 && (hi - top).abs() < EPS && apex.z < lo + EPS => {
                let radius = (hi - apex.z) * half_angle.tan();
                let neck = (lo - apex.z) * half_angle.tan();
                // Match the *incident* neck, never another coaxial bore in an island.
                if !neighbours[i].iter().any(|&j| {
                    matches!(surfaces.get(j),Some(Some(FaceSurface::Cylinder{origin,radius:r,..})) if
                    (r-neck).abs()<EPS && (origin.x-apex.x).hypot(origin.y-apex.y)<EPS)
                }) {
                    continue;
                }
                feature.centre = at(apex.x, apex.y);
                feature.diameter_mm = Some(2. * radius);
                feature.depth_mm = hi - lo;
                feature.kind = "countersink".into();
                // STEP can split one conical wall at a seam.
                if features.iter().any(|other| {
                    other.kind == "countersink"
                        && other.centre.is_some_and(|[x, y]| (x + job.frame.centre.x - apex.x).hypot(y + job.frame.centre.y - apex.y) < EPS)
                        && other.diameter_mm.is_some_and(|d| (d - 2. * radius).abs() < EPS)
                }) {
                    continue;
                }
                feature.slope_deg = Some(90. - half_angle.to_degrees());
                features.push(feature);
            }
            Some(FaceSurface::Cylinder { origin, axis, radius }) if site == 0 && axis.vec().z.abs() > 0.99999 => {
                let mut low = lo;
                let mut high = hi;
                for &j in &neighbours[i] {
                    if let Some(Some(FaceSurface::Cone { apex, .. })) = surfaces.get(j)
                        && (origin.x - apex.x).hypot(origin.y - apex.y) < EPS
                    {
                        low = low.min(bounds[j].0);
                        high = high.max(bounds[j].1);
                    }
                }
                if (high - top).abs() > EPS
                    || (low - bottom).abs() > EPS
                    || features.iter().any(|other| {
                        other.kind == "through_hole"
                            && other.centre.is_some_and(|[x, y]| (x + job.frame.centre.x - origin.x).hypot(y + job.frame.centre.y - origin.y) < EPS)
                    })
                {
                    continue;
                }
                // Require a full internal wall. Rounded outside corners are also cylinders.
                let mid = solidcore_record::Vec3::new(origin.x + radius, origin.y, (lo + hi) * 0.5);
                if !body.body.face_normal_at(i, mid).ok().flatten().is_some_and(|n| n.x < -0.9999) {
                    continue;
                }
                feature.kind = "through_hole".into();
                feature.side = "Either".into();
                feature.depth_mm = top - bottom;
                feature.centre = at(origin.x, origin.y);
                feature.diameter_mm = Some(2. * radius);
                features.push(feature);
            }
            _ => {}
        }
    }
    features
}

// Check the actual flat-end sweep against the entire trimmed floor including
// inner wires. A row's presence or a hit at a single point proves no coverage.
fn floor_covered(s: &Session, job: &CamJob, o: &CamOperation, f: &Feature) -> bool {
    let Some(op) = job.operations.iter().find(|op| op.id == o.id) else { return false };
    let Some(tool) = job.tool_for(o.tool) else { return false };
    let Ok(body) = body_for_setup(s, job, o.setup, "cam.verify") else { return false };
    let Ok(area) = operation_face(&body, f.face, &job.frame) else { return false };
    // Check the area the flat can reach, including the narrow strokes on
    // both sides of each island. Only segments at cutting depth contribute.
    if tool.tool.kind != cam_core::ToolType::Flat {
        return false;
    }
    let radius = tool.tool.radius();
    let tolerance = super::cam_coverage::RESIDUAL_TOL_MM;
    let floor = area.region.inflate(-radius).inflate(radius);
    let Some(bounds) = floor.bounds() else { return false };
    // Keep micro-tool detail on lettering. Scale the bounding grid on
    // broad floors, including narrow pockets with a large bounding box.
    let width = bounds.max.x - bounds.min.x;
    let height = bounds.max.y - bounds.min.y;
    let mut pitch = (radius * 0.25).min(tolerance * 0.5);
    if (width / pitch).ceil() * (height / pitch).ceil() > 500_000. {
        pitch = (width * height / 500_000.).sqrt().max(0.025).max(width.max(height) / 499_999.);
    }
    let nx = ((bounds.max.x - bounds.min.x) / pitch).ceil() as usize;
    let ny = ((bounds.max.y - bounds.min.y) / pitch).ceil() as usize;
    if nx.saturating_mul(ny) > 1_000_000 {
        return false;
    }
    let cuts: Vec<_> = op.segments.windows(2).filter(|pair| pair[1].to()[2] <= area.z + EPS && pair[0].to()[2] <= area.z + EPS).collect();
    let mut samples = 0;
    for j in 0..ny {
        for i in 0..nx {
            let p = cam_core::geom::P2::new(bounds.min.x + (i as f64 + 0.5) * pitch, bounds.min.y + (j as f64 + 0.5) * pitch);
            if !floor.contains(p) || !area.region.contains(p) {
                continue;
            }
            samples += 1;
            if !cuts.iter().any(|pair| {
                super::cam::plan::point_to_cut_seg_dist_and_z(p, pair[0].to(), &pair[1])
                    .is_some_and(|(d, z)| z <= area.z + EPS && d <= radius + tolerance)
            }) {
                return false;
            }
        }
    }
    samples > 0
}

// A pocket selected by a mouth loop carries the opening on its parent
// face, so it has no explicit floor reference. Resolve it by area and Z.
fn pocket_floor(s: &Session, job: &CamJob, o: &CamOperation, f: &Feature) -> bool {
    let Some(place) = job.placement.get(&o.id) else { return false };
    let Some(op) = job.operations.iter().find(|op| op.id == o.id) else { return false };
    if (op.min_z() - job.face_z + f.depth_mm).abs() > EPS {
        return false;
    }
    let Ok(body) = body_for_setup(s, job, o.setup, "cam.verify") else { return false };
    let Ok(floor) = operation_face(&body, f.face, &job.frame) else { return false };
    if (op.min_z() - floor.z).abs() > EPS {
        return false;
    }
    floor.region.difference(&place.area.inflate(EPS)).is_ok_and(|r| r.area().abs() <= EPS)
}

fn countersink_cut(job: &CamJob, o: &CamOperation, f: &Feature, face_z: f64, loops: &cam_core::select::Loops) -> bool {
    let (Some(at), Some(dia), Some(slope), Some(tool), Some(depth)) = (f.centre, f.diameter_mm, f.slope_deg, job.tool_for(o.tool), o.depth) else {
        return false;
    };
    let Some(half) = tool.tool.half_angle() else { return false };
    if !tool.tool.is_cone() || (half.to_degrees() + slope - 90.).abs() > 0.01 {
        return false;
    }
    let centred = |c: [f64; 2]| (c[0] - at[0]).hypot(c[1] - at[1]) < 0.001;
    let tip = tool.tool.tip_radius();
    let tan = half.tan();
    let neck = dia * 0.5 - f.depth_mm * tan;
    if neck < tip - EPS {
        return false;
    }
    if o.op == "trace" {
        return (depth + face_z - f.depth_mm).abs() < EPS
            && o.path.iter().any(|piece| {
                matches!(piece, solidcraft_doc::cam::CamPathPiece::Arc { centre, radius, sweep_deg, .. }
                if centred(*centre) && (sweep_deg.abs() - 360.).abs() < EPS && (radius + tip - neck).abs() < EPS)
            });
    }
    if o.op != "drill" {
        return false;
    }
    // A plunge reaches the virtual apex (less the tip flat). A narrow
    // cutter follows the same ladder the countersink planner measured.
    let expected = if dia <= tool.tool.diameter + EPS {
        (dia * 0.5 - tip) / tan
    } else {
        let Ok(laps) = cam_core::ops::orbit::laps(&tool.tool, dia, Some(neck), tool.settings.stepover) else { return false };
        laps.deepest
    };
    if (depth + face_z - expected).abs() > 0.001 {
        return false;
    }
    let fits = |c, d: f64| centred(c) && (d - dia).abs() < 0.001;
    if let Some(place) = job.placement.get(&o.id) {
        return place.holes.iter().any(|h| fits([h.centre.x, h.centre.y], h.diameter));
    }
    o.holes.iter().any(|h| fits(h.at, h.diameter))
        || o.region
            .iter()
            .flat_map(|r| &r.loops)
            .filter_map(|n| loops.loop_at(usize::try_from(n.checked_sub(1)?).ok()?))
            .filter_map(super::cam::plan::circle_of)
            .any(|h| fits([h.centre.x, h.centre.y], h.diameter))
}

// The complete offset boundary must be traced at the required depth.
// Compare every CAD edge, independent of seam, winding or operation name.
fn perimeter_cut(job: &CamJob, o: &CamOperation, f: &Feature, face_z: f64, outer: &cam_core::region::Region) -> bool {
    use solidcraft_doc::cam::CamPathPiece;
    let (Some(tool), Some(slope), Some(depth)) = (job.tool_for(o.tool), f.slope_deg, o.depth) else { return false };
    let Some(half) = tool.tool.half_angle() else { return false };
    if o.op != "trace" || !tool.tool.is_cone() || (half.to_degrees() + slope - 90.).abs() > 0.01 || (depth + face_z - f.depth_mm).abs() > EPS {
        return false;
    }
    let profile = outer.inflate(f.depth_mm * half.tan() + tool.tool.tip_radius());
    let [ring] = profile.loops() else { return false };
    let near = |p: &cam_core::geom::P2, q: &[f64; 2]| (p.x - q[0]).hypot(p.y - q[1]) < EPS;
    ring.len() >= 3
        && ring.iter().zip(ring.iter().cycle().skip(1)).all(|(a, b)| {
            a == b
                || o.path.iter().any(|piece| {
                    matches!(piece, CamPathPiece::Line { from, to }
            if (near(a,from) && near(b,to)) || (near(a,to) && near(b,from)))
                })
        })
}

pub(crate) fn report(s: &Session, job: &CamJob, ops: &[CamOperation], verified: bool) -> AccessReport {
    let planned_setups = ops.iter().map(|o| o.setup).collect::<std::collections::BTreeSet<_>>().len();
    if job.is_rotary() {
        return AccessReport { planned_setups, required_setups: job.setup.setup_count(), ..Default::default() };
    }
    let mut required_features = Vec::new();
    let mut reverse = None;
    for site in 0..=1 {
        let Ok(body) = body_for_setup(s, job, site, "cam.plan") else { return AccessReport { planned_setups, ..Default::default() } };
        required_features.extend(discover(&body, job, site));
        if site == 1 && ops.iter().any(|o| o.setup == 1 && matches!(o.op.as_str(), "trace" | "drill")) {
            reverse = super::cam::plan::operation_area_on(&body, job, None, "cam.plan").ok();
        }
    }
    let flip_required = required_features.iter().any(|f| f.side == "SideB");
    let required_setups = if flip_required { 2 } else { 1 };
    let unmachined_features: Vec<_> = required_features
        .iter()
        .filter(|f| {
            !ops.iter().any(|o| {
                if f.side == "Unreachable" || (f.side != "Either" && o.setup != u8::from(f.side == "SideB")) {
                    return false;
                }
                match f.kind.as_str() {
                    "floor" | "shallow_recess" => {
                        matches!(o.op.as_str(), "pocket" | "adaptive" | "rest")
                            && o.depth.unwrap_or_default() + EPS >= f.depth_mm
                            && (o.face == Some(f.face as u64)
                                || o.member_faces.contains(&(f.face as u64))
                                || o.face.is_none() && pocket_floor(s, job, o, f))
                            && (!verified || f.kind != "shallow_recess" || floor_covered(s, job, o, f))
                    }
                    "countersink" | "perimeter_bevel" => {
                        let (z, outer, loops) = if o.setup == 0 {
                            (job.face_z, &job.outer, &job.loops)
                        } else if let Some(area) = &reverse {
                            (area.z, &area.outer, &area.loops)
                        } else {
                            return false;
                        };
                        if f.kind == "countersink" { countersink_cut(job, o, f, z, loops) } else { perimeter_cut(job, o, f, z, outer) }
                    }
                    "through_hole" => {
                        matches!(o.op.as_str(), "bore" | "drill") && o.depth.is_some_and(|d| d + EPS >= f.depth_mm) && {
                            let matches = |mut at: [f64; 2], diameter: f64| {
                                if o.setup == 1 {
                                    let (mx, my) = super::cam_flip::stock_axes(&job.frame, job.stock.size[2], job.setup.placement(1).mirrors_y());
                                    if mx {
                                        at[0] = -at[0]
                                    }
                                    if my {
                                        at[1] = -at[1]
                                    }
                                }
                                f.centre.is_some_and(|c| (c[0] - at[0]).hypot(c[1] - at[1]) < 0.01)
                                    && f.diameter_mm.is_some_and(|d| (d - diameter).abs() < 0.01)
                            };
                            o.holes.iter().any(|h| matches(h.at, h.diameter))
                                || job
                                    .placement
                                    .get(&o.id)
                                    .is_some_and(|place| place.holes.iter().any(|h| matches([h.centre.x, h.centre.y], h.diameter)))
                        }
                    }
                    _ => false,
                }
            })
        })
        .cloned()
        .collect();
    // A rectangular blank already at the finished outline needs no release.
    // Otherwise require an outside cut, allowing the standard finishing skin.
    let stock_area = job.stock.size[0] * job.stock.size[1];
    let release = (stock_area - job.outer.area().abs()).abs() <= EPS
        || ops.iter().any(|o| {
            o.op == "contour"
                && o.side.as_deref() == Some("outside")
                && o.depth.is_some_and(|d| d + EPS >= job.stock.size[2] - 0.2)
                && job.operations.iter().any(|cut| cut.id == o.id && -cut.min_z() + EPS >= job.stock.size[2] - 0.2)
        });
    let part_complete = verified && release && planned_setups >= required_setups && unmachined_features.is_empty();
    AccessReport {
        flip_required,
        required_setups,
        planned_setups,
        required_features,
        unmachined_features,
        part_complete,
        flip_instructions: flip_required.then(|| instructions(job)),
    }
}
