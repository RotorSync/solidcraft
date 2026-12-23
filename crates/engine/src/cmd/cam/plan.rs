//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

/// Write the job's setup into the document. Called by every command that changes the job: the
/// document is what a save keeps, so the job and the document never disagree about the setup.
pub(crate) fn write_setup(s: &mut Session) {
    let setup = s.cam.as_mut().map(|job| {
        job.setup.declined = job.declined_ids.iter().cloned().collect();
        job.setup.rebuild_declines = job.rebuild_declines.clone();
        job.setup.clone()
    });
    s.doc_mut().cam = setup;
}

/// The area an operation is planned on when it names a face of its own, in the job's frame.
/// `None` means the job's own face, which needs no lookup.
///
/// `pub(crate)` because the planner resolves the same face when it proposes an operation on a
/// level of the part other than the machined one, and again when that row is accepted: a level
/// pocket has to be planned against *its* face, never the job's.
pub(crate) fn operation_area(s: &Session, job: &CamJob, face: Option<u64>, cmd: &'static str) -> Result<Option<FaceArea>> {
    let Some(index) = face else { return Ok(None) };
    let index = usize::try_from(index).map_err(|_| bad(cmd, "the face index is too large"))?;
    let state = s.world_state()?;
    let body = state.bodies.iter().find(|b| b.name == job.body).ok_or_else(|| bad(cmd, format!("there is no body named `{}`", job.body)))?;
    Ok(Some(operation_face(body, index, &job.frame)?))
}

/// The area a **side-A** operation is planned on when it names a face: `None` when the number is
/// the job's own face, because that face needs no lookup.
///
/// **A number that is the job's own face is the job's own face, not a second reading of it.**
/// [`operation_area`] resolves a number into that face's *own* boundary; the job's own region is
/// that boundary with the mouths of the levels cut into it subtracted (they are already open). The
/// two are the same surface and different areas, so an operation that spelled the number would cut
/// slightly differently from the same operation that left it out — and it is the view that makes
/// the number unavoidable, because `cam.job` prints `face` on every operation whose plan it
/// reports. Copying a whole-face pocket out of its own view therefore produced a copy that swept
/// the pocket's mouth the original had never entered. A flat job has one area per surface, so the
/// number and the silence are one answer; the planner's own `None` path is the one every operation
/// took before a face could be named at all, and it is the one this returns.
///
/// A later setup keeps its number: side B names the face of the *turned-over* part, and the same
/// index there is a different surface (rotary indices likewise), which is why only side A of a
/// flat job collapses here.
pub(super) fn named_face_area(s: &Session, job: &CamJob, face: Option<u64>, cmd: &'static str) -> Result<Option<FaceArea>> {
    if !job.is_rotary() && face.and_then(|f| usize::try_from(f).ok()) == Some(job.face) {
        return Ok(None);
    }
    operation_area(s, job, face, cmd)
}

/// The area a **side-B** operation is planned on: the same face, read off the part as the flip
/// leaves it.
///
/// The body passed in is the model turned over in the job's own frame (so the face that pointed
/// down points up), and the frame is the job's, unchanged: the flip is in the frame, which is why
/// the loops and the height that come back are already the second program's coordinates. An
/// operation that names no face gets the top of the turned-over part, which is the face that was
/// on the plate.
pub(crate) fn operation_area_on(body: &ModelBody, job: &CamJob, face: Option<u64>, cmd: &'static str) -> Result<FaceArea> {
    let index = match face {
        Some(index) => usize::try_from(index).map_err(|_| bad(cmd, "the face index is too large"))?,
        // **The face a setup chooses is the plane it lies in.** A later setup names no face: the
        // planner takes the one left on top of the turned body, and that part's flat side can be
        // split into several coplanar faces (the E13g lid's back, cut in two by its o-ring groove),
        // so the single face would plan against half the side. See [`crate::cmd::cam::face::plane_area`].
        None => return crate::cmd::cam::face::plane_area(body, top_face(body, cmd)?, &job.frame, cmd),
    };
    operation_face(body, index, &job.frame)
}

/// R30-P0-05: Highest physical point of `body` in `job`'s stock frame (`<= 0.0`), shared between
/// `cam.plan`, `cam.toolpath.add`, `cam.plan.accept`, and `rebuild_job` so whole-blank rotary
/// facing NEVER cuts through a taller boss or curved feature above a recessed face.
pub(crate) fn rotary_part_top_z(body: &ModelBody, job: &CamJob) -> Option<f64> {
    // R31-P0-05: Use exact B-rep bounds (`exact_bounds`) instead of mesh sampling so curved
    // bosses/cylinders are bounded analytically with zero chord discretization error!
    let bounds = body.body.exact_bounds().ok()?;
    let max_z = bounds.max.z;
    max_z.is_finite().then_some((max_z - job.frame.top).min(0.0))
}

/// R30-P0-05 & R30-P2-01: Single authoritative resolver for facing `(from, skim, floor)` shared
/// across planning, direct operation addition, rebuilds, and fallback accounting.
pub(crate) fn resolve_facing_skim_and_floor(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    face_index: usize,
    face_z: f64,
    rotary_top_z: Option<f64>,
    cmd: &'static str,
) -> Result<(f64, f64, f64)> {
    let id = spec.id.trim();
    let index = usize::from(spec.setup);
    let a = job.setup.index_of(index);
    let from = if job.is_rotary() { job.blank_top_at(a) } else { 0.0 };
    let skim = match spec.skim {
        Some(s) => {
            if !s.is_finite() || s < MIN_CUT_MM {
                return Err(bad(
                    cmd,
                    format!(
                        "`{id}`'s facing skim ({s} mm) must be a finite positive depth of at least {MIN_CUT_MM} mm"
                    ),
                ));
            }
            s
        }
        None if job.is_rotary() => {
            // R31-P0-05: FAIL CLOSED when highest part surface cannot be established — never
            // silently substitute `face_z` and risk machining through a taller boss!
            let Some(tz) = rotary_top_z else {
                return Err(bad(
                    cmd,
                    format!(
                        "cannot establish the highest part surface for rotary facing `{id}` at A{}: aborting rather than risking a gouge into higher geometry",
                        trimmed(a)
                    ),
                ));
            };
            let highest_part_z = face_z.max(tz);
            if spec.face.is_some() && face_z < highest_part_z - 1e-4 {
                return Err(bad(
                    cmd,
                    format!(
                        "facing down to recessed face {face_index} (Z = {face_z:.3} mm) at A{} would cut through higher part geometry at Z = {highest_part_z:.3} mm: use pocket or adaptive to clear a step around a boss, or face to the top surface",
                        trimmed(a)
                    ),
                ));
            }
            let standing = from - highest_part_z;
            if !standing.is_finite() || standing < MIN_CUT_MM {
                return Err(bad(
                    cmd,
                    format!(
                        "there is nothing above face {face_index} at A{}: the {} blank stands to within {:.3} mm of the highest part surface, so a facing pass would cut air and then the part. Give the job a bigger blank, or drop the `face` operation",
                        trimmed(a),
                        job.blank_section().map_or_else(|| "4th-axis".to_string(), |s| s.words()),
                        standing
                    ),
                ));
            }
            standing
        }
        None => {
            let seat = super::checks::part_offset_of(job, spec.setup).get(2).copied().unwrap_or(0.0);
            let avail = job.stock.size[2] - job.part_size[2] - seat;
            if !avail.is_finite() || avail < MIN_CUT_MM {
                return Err(bad(
                    cmd,
                    format!(
                        "there is no stock above the part on setup {} to face ({:.3} mm available): give the job a thicker blank or specify a valid setup",
                        spec.setup, avail
                    ),
                ));
            }
            avail
        }
    };
    let floor = from - skim;
    Ok((from, skim, floor))
}

/// The body a setup's operations are planned against: the part turned the way the machine turns
/// it for that setup.
///
/// A rotary setup turns about the X axis through the blank's centre; a two-sided job's side B is
/// the blank turned over on the plate. Both are the same idea — read the named face off the part
/// as the setup leaves it — so an index reuses the whole face/region/operation path rather than a
/// second planner.
pub(crate) fn body_for_setup(s: &Session, job: &CamJob, setup: u8, cmd: &'static str) -> Result<ModelBody> {
    let index = usize::from(setup);
    if !job.is_rotary() {
        if index == 0 {
            let state = s.world_state()?;
            return state
                .bodies
                .iter()
                .find(|b| b.name == job.body)
                .cloned()
                .ok_or_else(|| bad(cmd, format!("there is no body named `{}`", job.body)));
        }
        return crate::cmd::cam_flip::flipped_body(s, job, cmd);
    }
    rotary_body_at(s, job, job.setup.index_of(index), cmd)
}

pub(crate) fn rotary_body_at(s: &Session, job: &CamJob, angle: f64, cmd: &'static str) -> Result<ModelBody> {
    let state = s.world_state()?;
    let body = state
        .bodies
        .iter()
        .find(|b| b.name == job.body)
        .ok_or_else(|| bad(cmd, format!("there is no body named `{}` any more: this setup cannot be planned against it", job.body)))?;
    let axis_y = job.frame.centre.y;
    let axis_z = job.frame.top + job.rotary_axis_z();
    rotated_body_about(body, axis_y, axis_z, angle, cmd)
}

/// **Which cells of `field` lie inside `region`**, read a row at a time instead of a point at a time.
///
/// Every raster in this file that asks "is this cell on the level?" uses
/// [`Region::contains`](cam_core::region::Region::contains), which walks **every vertex of every
/// loop** per point. On the operator's lid a level's region carries thousands of vertices over a
/// loop set assembled from a tessellated relief, so a pass over the level's bounding box costs
/// `cells × vertices` — around 10⁹ edge tests for one 4000 mm² level, which is the minutes-per-level
/// the plan spends in [`standing_above`], [`level_apron`] and the already-open ground reading. The
/// answer does not depend on the order the question is asked in, so it is read here the way a
/// rasteriser reads a polygon: per row, the loop edges that cross that row's `y` give a sorted list
/// of crossings, and the cells whose centre lies between crossing 1 and 2, 3 and 4, … are inside
/// (even-odd, the same rule `contains` applies). That is `vertices + cells` per row: the cost falls
/// with the number of rows instead of rising with the number of cells in every row.
///
/// The grid is the field's own; `i0..i1` and `j0..j1` are the window the caller means to ask about,
/// and the returned mask is indexed `j * field.nx + i`.
pub(crate) fn region_cell_mask(
    region: &Region,
    field: &crate::cmd::cam_field::Field,
    i0: usize,
    i1: usize,
    j0: usize,
    j1: usize,
) -> Vec<bool> {
    let nx = field.nx;
    let mut mask = vec![false; nx * field.ny];
    if region.is_empty() {
        return mask;
    }
    let [cw, ch] = field.cell_size();
    let (w, h) = (field.width, field.height);
    if !(cw.is_finite() && ch.is_finite() && cw > 0.0 && ch > 0.0) {
        return mask;
    }
    let mut xs: Vec<f64> = Vec::new();
    // **An A/B switch for the reading itself.** `SC_CAM_LEVEL_BRUTE=1` asks the region about every
    // cell, one `contains` at a time, exactly as the three rasters did before the scanline above —
    // so a plan that moved can be attributed to this reading or ruled out of it, at the price the
    // old reading cost. Off by default and it changes nothing.
    if std::env::var_os("SC_CAM_LEVEL_BRUTE").is_some() {
        let mut mask = vec![false; nx * field.ny];
        for j in j0..j1 {
            #[allow(clippy::cast_precision_loss)]
            let y = -h / 2.0 + (j as f64 + 0.5) * ch;
            for i in i0..i1 {
                #[allow(clippy::cast_precision_loss)]
                let x = -w / 2.0 + (i as f64 + 0.5) * cw;
                if region.contains(P2::new(x, y)) {
                    mask[j * nx + i] = true;
                }
            }
        }
        return mask;
    }
    for j in j0..j1 {
        #[allow(clippy::cast_precision_loss)]
        let y = -h / 2.0 + (j as f64 + 0.5) * ch;
        xs.clear();
        for l in region.loops() {
            let n = l.len();
            if n < 3 {
                continue;
            }
            for k in 0..n {
                let a = l[k];
                let b = l[(k + 1) % n];
                // The same half-open crossing rule a ray cast uses: an edge counts when it straddles
                // the row, and a vertex shared by two edges counts once.
                if (a.y > y) != (b.y > y) {
                    let t = (y - a.y) / (b.y - a.y);
                    xs.push(a.x + t * (b.x - a.x));
                }
            }
        }
        if xs.len() < 2 {
            continue;
        }
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks_exact(2) {
            let (lo, hi) = (pair[0], pair[1]);
            if !(hi > lo) {
                continue;
            }
            // Cell centres: `x_i = -w/2 + (i + ½)·cw`. Inside means `lo <= x_i < hi`, so the cell
            // indices form one contiguous run on every even-odd span.
            let from = (((lo + w / 2.0) / cw) - 0.5).ceil();
            let upto = (((hi + w / 2.0) / cw) - 0.5).ceil();
            if !(from.is_finite() && upto.is_finite()) {
                continue;
            }
            #[allow(clippy::cast_possible_truncation)]
            let from = from.max(i0 as f64).max(0.0) as usize;
            #[allow(clippy::cast_possible_truncation)]
            let upto = upto.clamp(0.0, i1 as f64).max(0.0) as usize;
            for i in from..upto.min(nx) {
                mask[j * nx + i] = true;
            }
        }
    }
    mask
}

/// Stock Z is negative below the blank. Only forgive plane arithmetic noise here:
/// the air-cut tolerance would merge separate finishing depths.
pub(crate) const FLOOR_EPS: f64 = 1e-3;

/// Require a nonzero common edge in the original coordinates. Offsetting first,
/// or testing only the rounded Boolean result, can erase a thin intervening wall.
pub(crate) fn adjoining_floors(a: &Region, b: &Region) -> bool {
    let (Some(x), Some(y)) = (a.bounds(), b.bounds()) else { return false };
    if x.max.x < y.min.x || y.max.x < x.min.x || x.max.y < y.min.y || y.max.y < x.min.y {
        return false;
    }
    fn edges(r: &Region) -> impl Iterator<Item = (P2, P2)> + '_ {
        r.loops().iter().flat_map(|l| l.iter().copied().zip(l.iter().copied().cycle().skip(1)))
    }
    edges(a).any(|(p, q)| {
        let len = p.dist(q);
        if len < 1e-9 {
            return false;
        }
        let (dx, dy) = ((q.x - p.x) / len, (q.y - p.y) / len);
        let along = |v: P2| (v.x - p.x) * dx + (v.y - p.y) * dy;
        let on_line = |v: P2| ((v.x - p.x) * dy - (v.y - p.y) * dx).abs() < 1e-9;
        // Normalized rings put material on the left. A shared edge runs in opposite directions.
        edges(b).any(|(u, v)| on_line(u) && on_line(v) && along(u).min(len) - along(v).max(0.0) > 1e-9)
    })
}

/// Check the actual plane and the first B-rep hit from above. The existing
/// part surface supplies an additional whole-patch veto for partial roofs.
pub(crate) fn accessible_floor(body: &ModelBody, frame: &StockFrame, face: &FaceArea, surface: &crate::cmd::cam_plan::PartSurface) -> bool {
    let solid = &body.body;
    let Some(plane) = solid.face_plane(face.index).or_else(|| solid.planar_face(face.index)) else { return false };
    let n = plane.normal();
    if face.open_chains != 0 || !face.z.is_finite() || n.z < 0.999 || n.x.hypot(n.y) > 1e-3 {
        return false;
    }
    let Some((at, _)) = face.region.max_inscribed_point() else { return false };
    let origin = [at.x + frame.centre.x, at.y + frame.centre.y, frame.top + solid.size() + 1.0];
    let first = solid.face_hits_by_ray(origin, [0.0, 0.0, -1.0]).ok().and_then(|hits| hits.first().map(|h| frame.z_of(h.point[2])));
    let roof = surface.over_floor(face);
    if std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some() {
        eprintln!("STEP-ACCESS face {} floor {:.6} first {first:?} roof {roof}", face.index, face.z);
    }
    first.is_some_and(|z| (z - face.z).abs() <= FLOOR_EPS) && !roof
}

/// A seam is identified in the solid before comparing the two planar
/// approximations. In particular, two sides of a thin rib have different
/// wall face IDs, even when the gap disappears on the Boolean grid.
#[derive(Default)]
pub(crate) struct StepLinks {
    seams: std::collections::BTreeMap<(usize, usize), Vec<Seam>>,
}

#[derive(Clone, Copy, Debug)]
enum Seam {
    Edge(P2, P2),
    Circle(P2, f64),
}

impl StepLinks {
    pub(crate) fn new(body: &ModelBody, frame: &StockFrame) -> Self {
        let mut links = Self::default();
        let mut rims = std::collections::BTreeMap::<usize, Vec<(usize, f64, P2, P2)>>::new();
        let mut tops = std::collections::BTreeMap::<usize, f64>::new();
        let solid = &body.body;
        for (incident, points) in solid.edge_faces_and_points() {
            let [a, b] = incident.as_slice() else { continue };
            let (a, b) = (*a as usize, *b as usize);
            let (Some(p), Some(q)) = (points.first(), points.last()) else { continue };
            let top = points.iter().map(|v| v.z).fold(f64::NEG_INFINITY, f64::max);
            for wall in [a, b] {
                tops.entry(wall).and_modify(|z| *z = z.max(top)).or_insert(top);
            }
            if points.iter().any(|v| top - v.z > FLOOR_EPS) {
                continue;
            }
            let start = P2::new(p.x - frame.centre.x, p.y - frame.centre.y);
            let end = P2::new(q.x - frame.centre.x, q.y - frame.centre.y);
            // Direct common edge of two coplanar patches.
            links.seams.entry((a.min(b), a.max(b))).or_default().push(Seam::Edge(start, end));
            for (wall, floor) in [(a, b), (b, a)] {
                rims.entry(wall).or_default().push((floor, top, start, end));
            }
        }
        for (wall, edges) in rims {
            if edges.len() < 2 {
                continue;
            }
            let mut vertical = None;
            let mut cylinder = None;
            for (i, &(a, z, p, q)) in edges.iter().enumerate() {
                for &(b, w, r, s) in &edges[..i] {
                    if a == b || (z - w).abs() <= 1e-9 || tops.get(&wall).is_none_or(|h| *h > z.max(w) + FLOOR_EPS) {
                        continue;
                    }
                    if let Some((centre, radius)) = *cylinder.get_or_insert_with(|| match solidcraft_kernel::face_surface(solid, wall) {
                        Some(solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius }) if axis.vec().x.hypot(axis.vec().y) < 1e-8 => {
                            Some((P2::new(origin.x - frame.centre.x, origin.y - frame.centre.y), radius))
                        }
                        _ => None,
                    }) {
                        links.seams.entry((a.min(b), a.max(b))).or_default().push(Seam::Circle(centre, radius));
                        vertical = Some(true);
                    }
                    if !(p.dist(r).max(q.dist(s)) <= FLOOR_EPS || p.dist(s).max(q.dist(r)) <= FLOOR_EPS) {
                        continue;
                    }
                    // Only an upright side surface can authorize replacement
                    // of unmatched chords. An inclined rib is not a step.
                    if !*vertical.get_or_insert_with(|| {
                        if let Some(plane) = solid.face_plane(wall).or_else(|| solid.planar_face(wall)) {
                            return plane.normal().z.abs() <= 1e-6;
                        }
                        solid
                            .face_normal_angle_interval(wall, solidcore_record::Vec3::new(0.0, 0.0, 1.0))
                            .is_ok_and(|range| range.is_some_and(|limits| limits.iter().all(|a| (a - std::f64::consts::FRAC_PI_2).abs() <= 1e-6)))
                    }) {
                        continue;
                    }
                    links.seams.entry((a.min(b), a.max(b))).or_default().push(Seam::Edge(p, q));
                }
            }
        }
        links
    }

    fn between(&self, a: usize, b: usize) -> &[Seam] {
        self.seams.get(&(a.min(b), a.max(b))).map_or(&[], Vec::as_slice)
    }

    pub(crate) fn adjacent(&self, a: &FaceArea, b: &FaceArea) -> bool {
        let seams = self.between(a.index, b.index);
        if seams.is_empty() {
            return false;
        }
        // A solid boss surrounded by the lower plate is a raised island.
        // Its top keeps the ordinary open-edge overhang pass. A pocket
        // shelf instead borders a lower floor on the inside or alongside it.
        let (high, low) = if a.z > b.z { (a, b) } else { (b, a) };
        if high.z - low.z > FLOOR_EPS
            && high.region.loops().len() == 1
            && low.region.loops().iter().enumerate().any(|(i, ring)| {
                if !low.region.is_hole(i) {
                    return false;
                }
                let hole = Region::new(vec![ring.clone()]);
                (hole.area() - high.region.area()).abs() <= 1e-6 && super::job::poly_covered_by_region_f64(&high.region, &hole)
            })
        {
            return false;
        }
        adjoining_floors(&a.region, &b.region) || seams.iter().any(|&seam| reconcile_seam(&a.region, &b.region, seam).is_some())
    }
}

/// Replace only the boundary run between the two ends of a certified
/// common edge. Check both chord chains, including midpoints. No global
/// buffer or closing operation is applied to a pocket or its islands.
fn reconcile_seam(a: &Region, b: &Region, seam: Seam) -> Option<Region> {
    fn runs(region: &Region, p: P2, q: P2) -> impl Iterator<Item = (usize, usize, Vec<P2>)> + '_ {
        region.loops().iter().enumerate().filter_map(move |(i, ring)| {
            let start = ring.iter().position(|v| v.dist(p) <= FLOOR_EPS)?;
            let mut run = vec![ring[start]];
            for point in ring.iter().cycle().skip(start + 1).take(ring.len()) {
                run.push(*point);
                if point.dist(q) <= FLOOR_EPS {
                    return Some((i, start, run));
                }
            }
            None
        })
    }
    fn follows(x: &[P2], y: &[P2]) -> bool {
        let near = |p| y.windows(2).any(|w| cam_core::geom::point_segment_distance(p, w[0], w[1]) < 0.02);
        x.windows(2).all(|w| near(w[0]) && near(P2::new((w[0].x + w[1].x) * 0.5, (w[0].y + w[1].y) * 0.5)))
    }
    let winding = |path: &[P2]| path.windows(2).map(|w| w[0].x * w[1].y - w[0].y * w[1].x).sum::<f64>();
    let (p, q) = match seam {
        Seam::Edge(p, q) => (p, q),
        // A periodic trim has no distinguished first vertex. Find a unique
        // complete rim on each side of this upright cylindrical wall.
        Seam::Circle(centre, radius) => {
            let rim = |region: &Region| {
                let mut candidates = region.loops().iter().enumerate().filter(|(_, ring)| {
                    ring.iter().all(|v| (v.dist(centre) - radius).abs() < 0.02) && Region::new(vec![ring.to_vec()]).contains(centre)
                });
                let (i, ring) = candidates.next()?;
                if candidates.next().is_some() {
                    return None;
                }
                Some((i, ring.iter().chain(ring.first()).copied().collect::<Vec<_>>()))
            };
            let (_, run) = rim(a)?;
            let (i, other) = rim(b)?;
            if winding(&run) * winding(&other) >= 0.0 || !follows(&run, &other) || !follows(&other, &run) {
                return None;
            }
            let mut loops = b.loops().to_vec();
            *loops.get_mut(i)? = run.into_iter().skip(1).rev().collect();
            return Some(Region::new(loops));
        }
    };
    for (u, v) in [(p, q), (q, p)] {
        for (_, _, run) in runs(a, u, v) {
            for (ring, start, other) in runs(b, v, u) {
                if !follows(&run, &other) || !follows(&other, &run) {
                    continue;
                }
                // Closed seams must also run in opposite directions.
                if u.dist(v) <= FLOOR_EPS && winding(&run) * winding(&other) >= 0.0 {
                    continue;
                }
                let mut loops = b.loops().to_vec();
                let l = loops.get_mut(ring)?;
                l.rotate_left(start);
                let n = other.len().min(l.len());
                l.splice(..n, run.iter().rev().copied().take(run.len() - usize::from(other.len() > l.len())));
                return Some(Region::new(loops));
            }
        }
    }
    None
}

/// One setup walk owns these readings. They cannot survive a model edit, a
/// different index angle, or a reload. Only geometry is reused, never stock.
pub(crate) struct FloorCache {
    body: ModelBody,
    mesh: solidcraft_geom::Mesh,
    surface: crate::cmd::cam_plan::PartSurface,
    links: StepLinks,
    faces: std::collections::BTreeMap<usize, FaceArea>,
}

pub(crate) fn resolve_stepped(
    cache: &mut Option<FloorCache>,
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    cmd: &'static str,
) -> Result<(FaceArea, Cleared)> {
    crate::cmd::cam_rest::check_level_reference(job, spec).map_err(|why| bad(cmd, why))?;
    resolve_floor_members(cache, s, job, spec, cmd)
}

pub(crate) fn resolve_floor_members(
    cache: &mut Option<FloorCache>,
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    cmd: &'static str,
) -> Result<(FaceArea, Cleared)> {
    let invalid = |why: &str| bad(cmd, format!("stepped level `{}`: {why}", spec.id));
    if cache.is_none() {
        let body = body_for_setup(s, job, spec.setup, cmd)?;
        let tol = (body.body.size() * 2e-3).max(1e-9);
        let mesh = body.body.mesh(&solidcraft_kernel::MeshTolerance::chord(tol))?;
        let surface = if (0.01..=0.25).contains(&tol) {
            crate::cmd::cam_plan::PartSurface::from_mesh(&mesh, job, tol)
        } else {
            crate::cmd::cam_plan::PartSurface::of_body(&body, job)
        }
        .map_err(|why| invalid(&why))?;
        let links = StepLinks::new(&body, &job.frame);
        *cache = Some(FloorCache { body, mesh, surface, links, faces: Default::default() });
    }
    let data = cache.as_mut().ok_or_else(|| invalid("missing setup geometry"))?;
    let members = &spec.member_faces;
    let anchor = spec.face.and_then(|f| usize::try_from(f).ok()).ok_or_else(|| invalid("missing floor face"))?;
    if !matches!(spec.op.trim().to_ascii_lowercase().as_str(), "pocket" | "adaptive" | "rest")
        || spec.region.is_some()
        || members.len() > data.body.body.face_count()
        || members.windows(2).any(|p| p[0] >= p[1])
        || !members.contains(&(anchor as u64))
    {
        return Err(invalid("invalid face list, re-plan the level"));
    }
    let mut regions = Vec::with_capacity(members.len());
    for &id in members {
        let index = usize::try_from(id).map_err(|_| invalid("face index is too large"))?;
        if let std::collections::btree_map::Entry::Vacant(entry) = data.faces.entry(index) {
            let face = operation_face_with(&data.body, index, &job.frame, Some(&data.mesh))?;
            if !accessible_floor(&data.body, &job.frame, &face, &data.surface) {
                return Err(invalid(&format!("face {id} is inaccessible from this setup")));
            }
            entry.insert(face);
        }
        let face = data.faces.get(&index).ok_or_else(|| invalid("missing member face"))?;
        if !spec.depth.is_some_and(|d| d > 0.0 && face.z + d <= FLOOR_EPS && (index != anchor || (face.z + d).abs() <= FLOOR_EPS)) {
            return Err(invalid("face is above the floor or the anchor depth changed"));
        }
        regions.push((index, face.region.clone()));
    }
    let face = data.faces.get(&anchor).ok_or_else(|| invalid("missing anchor"))?;
    let region = union_floors(regions, &data.links).map_err(|why| invalid(&why))?;
    Ok((face.clone(), Cleared { region, from_leftover: false }))
}

/// Clipper can remove a vertex that became collinear on the micron grid.
/// When every internal edge has an exact opposite, restore the exterior
/// directly from the source edges, including all holes and shallow kinks.
/// Any ambiguity (fork, open chain, overlapping interior) fails closed.
fn original_boundary(floors: &[Region]) -> Option<Region> {
    let key = |p: P2| (p.x.to_bits(), p.y.to_bits());
    let mut boundary = std::collections::BTreeMap::new();
    for ring in floors.iter().flat_map(|r| r.loops()) {
        for (&a, &b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            if boundary.remove(&(key(b), key(a))).is_none() && boundary.insert((key(a), key(b)), (a, b)).is_some() {
                return None;
            }
        }
    }
    let mut next = std::collections::BTreeMap::new();
    for (a, b) in boundary.into_values() {
        if next.insert(key(a), (a, b)).is_some() {
            return None;
        }
    }
    let mut rings = Vec::new();
    while let Some((start, (first, mut at))) = next.pop_first() {
        let mut ring = vec![first];
        while key(at) != start {
            ring.push(at);
            at = next.remove(&key(at))?.1;
        }
        if ring.len() < 3 {
            return None;
        }
        rings.push(ring);
    }
    let candidate = Region::new(rings);
    let total = floors.iter().map(|r| r.area().abs()).sum::<f64>();
    ((candidate.area().abs() - total).abs() <= 1e-10 * total.max(1.0)).then_some(candidate)
}

/// Use the same deterministic seam resolution in discovery and in every
/// rebuild. Reconcile all shared runs before the micron-grid union.
pub(crate) fn union_floors(mut floors: Vec<(usize, Region)>, links: &StepLinks) -> std::result::Result<Region, String> {
    floors.sort_by_key(|(id, _)| *id);
    for i in 0..floors.len() {
        let (left, right) = floors.split_at_mut(i);
        let Some((b, piece)) = right.first_mut() else { continue };
        for (a, other) in left {
            for &seam in links.between(*a, *b) {
                if let Some(same) = reconcile_seam(other, piece, seam) {
                    *piece = same;
                }
            }
        }
    }
    let mut joined = Vec::with_capacity(floors.len());
    let mut ids = Vec::with_capacity(floors.len());
    let mut region = Region::empty();
    while !floors.is_empty() {
        let next = floors
            .iter()
            .position(|(id, r)| {
                joined.is_empty() || ids.iter().zip(&joined).any(|(a, other)| !links.between(*a, *id).is_empty() && adjoining_floors(r, other))
            })
            .ok_or_else(|| "the floor faces are no longer connected".to_string())?;
        let (id, piece) = floors.remove(next);
        region = region.union_unsimplified(&piece).map_err(|e| e.to_string())?;
        ids.push(id);
        joined.push(piece);
    }
    // The Boolean grid is one micron. Restore the input vertices of the
    // surviving boundaries before checking that no wall became cutting area.
    if joined.len() > 1 {
        let key = |p: P2| ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64);
        let vertices: std::collections::BTreeMap<_, _> = joined.iter().flat_map(|r| r.loops().iter().flatten()).map(|&p| (key(p), p)).collect();
        let mut loops = region.into_loops();
        for p in loops.iter_mut().flatten() {
            if let Some(&raw) = vertices.get(&key(*p)) {
                *p = raw;
            }
        }
        region = Region::new(loops);
        if !super::job::poly_covered_by_union_f64(&region, &joined) {
            region = original_boundary(&joined)
                .filter(|exact| super::job::poly_covered_by_union_f64(exact, &joined))
                .ok_or_else(|| "the floor union crosses material outside the member faces".to_string())?;
        }
    }
    // Keep the entire member list on the row. Clipper can return multiple
    // exteriors even for a connected seam graph. Validate each separately,
    // without drawing a connecting edge or filling a hole.
    let pieces = floor_components(&region)?;
    if pieces.iter().any(|piece| !super::job::poly_covered_by_union_f64(piece, &joined)) {
        return Err("a floor component extends outside its member faces".into());
    }
    Ok(region)
}

pub(crate) fn floor_components(region: &Region) -> std::result::Result<Vec<Region>, String> {
    let pieces = super::job::try_split_region_components(region).map_err(|_| "orphaned hole in floor")?;
    if pieces.is_empty()
        || pieces.iter().any(|p| !p.area().is_finite() || p.area() <= 0.)
        || pieces.iter().map(|p| p.loops().len()).sum::<usize>() != region.loops().len()
        || (pieces.iter().map(Region::area).sum::<f64>() - region.area()).abs() > 1e-9 * region.area().abs().max(1.)
    {
        return Err("invalid floor component topology".into());
    }
    Ok(pieces)
}

fn shelf_clearance(region: &Region, raised: &Region, cell: f64, cutter: f64, shank: f64) -> std::result::Result<Region, String> {
    // The pocket offsets its own boundary by the cutter radius. Reserve
    // only the additional shank envelope and raster uncertainty here.
    let pad = (shank - cutter).max(0.) + cam_core::ops::SHANK_CLEARANCE_MM + cell;
    let protected = raised.try_inflate(pad).map_err(|e| e.to_string())?;
    if protected.is_empty() {
        return Err("could not establish the protected shelf".into());
    }
    let kept = region.difference_unsimplified(&protected).map_err(|e| e.to_string())?;
    floor_components(&kept)?;
    Ok(kept)
}

#[cfg(test)]
mod floor_tests {
    use super::*;
    fn rect(x: f64, y: f64, w: f64, h: f64) -> Region {
        Region::rect(cam_core::geom::Bounds::new(P2::new(x, y), P2::new(x + w, y + h)))
    }

    #[test]
    fn wave17_disconnected_floor_preserves_holes_and_rejects_unlinked_members() {
        let a = rect(0., 0., 10., 10.).difference(&rect(4., 4., 2., 2.)).unwrap();
        let b = rect(12., 0., 10., 10.);
        let both = a.union(&b).unwrap();
        let links = StepLinks::default();
        let floor = union_floors(vec![(375, both)], &links).unwrap();
        let parts = floor_components(&floor).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(parts.iter().map(Region::area).sum::<f64>(), 196.);
        assert!(parts.iter().all(|p| !p.contains(P2::new(5., 5.)) && !p.contains(P2::new(11., 5.))));
        assert!(union_floors(vec![(1, a), (2, b)], &links).is_err());
        assert!(floor_components(&Region::empty()).is_err());
    }

    #[test]
    fn wave17_shelf_splits_accessible_cutter_centres() {
        let shelf = rect(9., -1., 2., 12.);
        let room = shelf_clearance(&rect(0., 0., 20., 10.), &shelf, 0.15, 1., 1.6).unwrap();
        let centres = room.erode(1.);
        assert_eq!(floor_components(&centres).unwrap().len(), 2);
        assert!(centres.contains(P2::new(5., 5.)) && centres.contains(P2::new(15., 5.)));
        assert!(centres.inflate(1.6).intersection(&shelf).unwrap().is_empty());
    }
}

/// **What a level row really clears, and which reading produced it.**
///
/// [`cleared_elsewhere`] answers with this rather than a bare region because two readers need the
/// region and one of them needs to know whether the region is the level's own footprint or the
/// *leftover* the rows ahead left of it: `plan_operation` trims a loop-named level row to that
/// leftover, and it may only do so when this is the leftover — intersecting a loop with the
/// unclipped level would be a second, different region for a row whose program must not move.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Cleared {
    /// The face with the hole mouths that go through it filled in and only the features that stand
    /// on it left out, less the ground the rows ahead already opened where the stock says they did.
    pub region: Region,
    /// **True when `region` is the level minus the ground already open below this row's floor.**
    pub from_leftover: bool,
}

/// The region an area-clearing row on **another face** really takes: the face's region with the
/// mouths of the holes that go through it filled in, and only the features that stand on it left
/// out ([`crate::cmd::cam_plan::level_region`]).
///
/// This is `None` — and then every caller plans the row from the face's own subtracted region,
/// exactly as it always did — where the operation clears no area (`drill`, `bore`, `contour`,
/// `trace`, a `rest` pass that derives its own region), where it cuts the job's own face (that path
/// predates regions and must not move), and where the part cannot be read for this setup.
///
/// Three callers decide a level row's region and all three must ask here, or the plan, the program
/// and the model disagree: [`plan_proposed_on_face`] (what `cam.plan` measures and
/// `cam.plan.accept` installs), `cam::job::plan_job` (what a job rebuilt from a document plans) and
/// `cam::ops` (what `cam.toolpath.add` plans).
pub(crate) fn cleared_elsewhere(
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    elsewhere: Option<&FaceArea>,
    stock: Option<&StockModel>,
    cmd: &'static str,
) -> Result<Option<Cleared>> {
    if !spec.member_faces.is_empty() {
        // The full floor is also the safe limit for a rest pass. Per-pass stock
        // clipping happens after this, identically for proposed and stored rows.
        return resolve_stepped(&mut None, s, job, spec, cmd).map(|(_, c)| Some(c));
    }
    Ok(single_face_clear(s, job, spec, elsewhere, stock, cmd))
}

fn single_face_clear(
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    elsewhere: Option<&FaceArea>,
    stock: Option<&StockModel>,
    cmd: &'static str,
) -> Option<Cleared> {
    let face = elsewhere?;
    let op_lc = spec.op.trim().to_ascii_lowercase();
    if !matches!(op_lc.as_str(), "pocket" | "adaptive" | "rest") {
        return None;
    }
    let body = body_for_setup(s, job, spec.setup, cmd).ok()?;
    let t_surface = std::time::Instant::now();
    let surface = crate::cmd::cam_plan::PartSurface::of_body(&body, job).ok()?;
    let surface_ms = t_surface.elapsed().as_secs_f64() * 1000.0;
    let t_region = std::time::Instant::now();
    let r = crate::cmd::cam_plan::level_region(face, Some(&surface), Some((&body, job)));
    let region_ms = t_region.elapsed().as_secs_f64() * 1000.0;
    if std::env::var_os("SC_RIM_DEBUG").is_some() {
        eprintln!("cleared_elsewhere `{}` face z={:.3}: {} loops", spec.id, face.z, r.loops().len());
        for (i, l) in r.loops().iter().enumerate() {
            let xs = l.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
            let xe = l.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
            let ys = l.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
            let ye = l.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
            eprintln!("  region loop {} n={} hole={} bbox {:.2}x{:.2}", i + 1, l.len(), r.is_hole(i), xe - xs, ye - ys);
        }
    }
    // **The ground the rows ahead already opened is not cut again.** The region above is the
    // face's own geometry; the stock the row will be planned on may already stand at, or below,
    // the floor this row cuts to — the facing pass, a hand-added operation, or a neighbouring
    // clear took it off. A pass over that ground removes nothing, so it is taken out of the
    // region the row is planned over. `None` (no stock in hand, a row with no floor of its own)
    // keeps the old reading exactly.
    // **Only a row the document's own setup does not hold** is cut against the leftover. A row of
    // the program's own is planned exactly as it was — the clip is a planner choice about a
    // feature still being proposed, and shrinking a stored row's region can make it unplannable (a
    // 2 mm cutter that fitted the feature before no longer fits the remainder), which would fail
    // the whole job's restore rather than improve a proposal.
    let stored = s
        .doc
        .cam
        .as_ref()
        .is_some_and(|setup| setup.operations.iter().any(|o| o.id == spec.id && o.setup == spec.setup));
    if op_lc == "rest"
        || (op_lc == "pocket"
            && spec.after.is_some()
            && spec.cut.stock_to_leave.unwrap_or(0.0) <= 1e-4)
    {
        return Some(Cleared { region: r, from_leftover: false });
    }
    let (r, from_leftover) = match (stock, spec.depth, stored) {
        (Some(stock), Some(depth), false) => {
            let t_open = std::time::Instant::now();
            let opened = crate::cmd::cam_plan::stock_open_below(job.stock.size, &r, stock, depth);
            let open_ms = t_open.elapsed().as_secs_f64() * 1000.0;
            if std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some() {
                eprintln!(
                    "  cleared_elsewhere `{}`: surface {surface_ms:.0} ms, level_region {region_ms:.0} ms, stock_open_below {open_ms:.0} ms",
                    spec.id
                );
            }
            match opened {
                Some(open) => (r.difference(&open).unwrap_or_else(|_| r.clone()), true),
                None => (r, false),
            }
        }
        _ => (r, false),
    };
    Some(Cleared { region: r, from_leftover })
}

/// The loops a **sketch** hands the cutter, as a selection the planner can offset.
///
/// The job resolved the sketch's closed profiles into the stock frame when it was planned
/// (`plan_job`), so this is a lookup and a nesting analysis: every loop of the drawing becomes a
/// loop of the region, and the ones inside another are the holes the cutter keeps clear of. It is
/// the same `Selection` a face region produces, which is why nothing downstream — offsets, the
/// sheet, the viewport, the check — has to know the area came from a drawing rather than a face.
fn sketch_selection(job: &CamJob, id: u64, cmd: &'static str) -> Result<cam_core::select::Selection> {
    let region = job
        .sketch_regions
        .get(&id)
        .ok_or_else(|| bad(cmd, format!("there are no loops resolved for sketch {id}: this is a bug in the CAM engine")))?;
    let loops = cam_core::select::Loops::new(region.loops().to_vec());
    let all: Vec<usize> = (0..loops.len()).collect();
    Ok(cam_core::select::Selection { area: loops.region(), outer: loops.outer(), loops: all.clone(), holes: loops.holes(), chosen: all })
}

/// **The rims a `deburr` breaks**, and the words for the cutter that breaks them.
///
/// Two sources, joined — and the join is the point of the operation rather than a convenience:
///
/// * **the cut edges of the stock the rows ahead leave** ([`crate::cmd::cam_edges::edges`] over
///   the planner's own stock model) say *which* rims exist, how tall each wall is, the dihedral
///   angle at the arris, which side the material is on and whether a cutter can reach it. That is
///   the question only the in-process stock can answer, because the edge did not exist before the
///   cut that made it;
/// * **the drawing's own loops** say exactly *where* each rim runs. The height field places a wall
///   to its own cell — half a millimetre here — and a 0.5 mm break positioned half a millimetre
///   into the material is a pass that leaves the arris standing, so a rim that matches a loop of
///   the face is snapped onto that loop and the cut follows the line the part was drawn with.
///
/// A rim with no loop behind it (a groove an engraving cut, a wall a V-bit left slopey) keeps the
/// field's own reading and says so in [`CutEdge::exact`], so the plan can tell the operator which
/// lines are the drawing's and which are the stock's.
pub(crate) fn auto_deburr_edges(
    job: &CamJob,
    setup: u8,
    elsewhere: Option<&FaceArea>,
    field: &crate::cmd::cam_field::Field,
    clear: f64,
) -> Vec<crate::cmd::cam_edges::CutEdge> {
    use crate::cmd::cam_edges::{self, Material};

    let mut found = cam_edges::edges(field, clear);

    let loops = elsewhere.map_or(&job.loops, |a| &a.loops);
    let mut sources: Vec<(Vec<P2>, bool)> = Vec::new();
    for i in 0..loops.len() {
        if let Some(rim) = loops.loop_at(i) {
            sources.push((rim.to_vec(), loops.is_hole(i)));
        }
    }

    let circle = |centre: P2, radius: f64| -> Option<Vec<P2>> {
        if !radius.is_finite() || radius <= 0.0 {
            return None;
        }
        let arc = Arc::circle(centre, radius);
        if !(8..=4096).contains(&arc.segments_for(CHORD_TOL)) {
            return None;
        }
        let mut rim = arc.sample(CHORD_TOL);
        rim.pop();
        Some(rim)
    };

    for op in job.operations_of(setup) {
        let Some(spec) = job.setup.operations.iter().find(|s| s.id == op.id) else {
            continue;
        };
        let Some(place) = job.placement.get(&op.id) else {
            continue;
        };
        let Some(tool) = job.tool_for(Some(place.tool)) else {
            continue;
        };
        if tool.tool.kind != cam_core::ToolType::Flat {
            continue;
        }
        let allowance = spec.cut.stock_to_leave.unwrap_or(0.0);
        if spec.op.eq_ignore_ascii_case("contour")
            && allowance.abs() <= 1e-6
            && let Some(side) = place.contour_side
        {
            let hole = side == cam_core::ops::contour::Side::Inside;
            for rim in place.area.loops() {
                sources.push((rim.clone(), hole));
            }
        }
        if spec.op.eq_ignore_ascii_case("bore") && allowance.abs() <= 1e-6 {
            for hole in &place.holes {
                if let Some(rim) = circle(hole.centre, hole.diameter * 0.5) {
                    sources.push((rim, true));
                }
            }
        }
        if spec.op.eq_ignore_ascii_case("trace")
            && allowance.abs() <= 1e-6
            && spec
                .side
                .as_deref()
                .is_none_or(|side| side.trim().is_empty() || side.trim().eq_ignore_ascii_case("on"))
            && let [solidcraft_doc::cam::CamPathPiece::Arc {
                centre,
                radius,
                sweep_deg,
                ..
            }] = spec.path.as_slice()
            && (sweep_deg.abs() - 360.0).abs() <= 1e-6
        {
            let centre = P2::new(centre[0], centre[1]);
            let cutter = tool.tool.radius();
            for (r, hole) in [(*radius + cutter, true), (*radius - cutter, false)] {
                if let Some(rim) = circle(centre, r) {
                    sources.push((rim, hole));
                }
            }
        }
    }

    let [cw, ch] = field.cell_size();
    let tol = (cw.max(ch) * 0.75).max(0.20);

    for mut edge in cam_edges::sharp_cycles(field, clear) {
        let hole = edge.material == Material::Outside;
        let mut matched: Option<&[P2]> = None;
        let mut ambiguous = false;
        for (rim, source_hole) in &sources {
            if *source_hole != hole || rim.len() < 3 || symmetric_rim_distance(&edge.rim, rim) > tol {
                continue;
            }
            if let Some(previous) = matched {
                if symmetric_rim_distance(previous, rim) > 0.01 {
                    ambiguous = true;
                    break;
                }
            } else {
                matched = Some(rim);
            }
        }
        let Some(rim) = matched else {
            continue;
        };
        if ambiguous {
            continue;
        }
        let mut duplicates = found
            .iter()
            .enumerate()
            .filter(|(_, old)| {
                old.closed
                    && old.material == edge.material
                    && (old.above - edge.above).abs() <= 0.05
                    && symmetric_rim_distance(&old.rim, rim) <= tol
            })
            .map(|(i, _)| i);
        if let Some(i) = duplicates.next() {
            if duplicates.next().is_some() {
                continue;
            }
            let old = &mut found[i];
            if !old.exact
                && old.reachable
                && edge.reachable
                && (old.dihedral_deg - edge.dihedral_deg).abs() <= 10.0
            {
                old.rim = rim.to_vec();
                old.length = rim_length(rim);
                old.exact = true;
                old.min_wall_mm = old.min_wall_mm.min(edge.min_wall_mm);
                old.max_floor_z = old.max_floor_z.max(edge.max_floor_z);
            }
            continue;
        }
        edge.rim = rim.to_vec();
        edge.length = rim_length(rim);
        edge.exact = true;
        found.push(edge);
    }

    found
}

type SupportIndex = std::rc::Rc<Vec<(Tool, Option<f64>, RimCutIndex)>>;

#[derive(Default)]
struct RimCache {
    support: std::cell::RefCell<BTreeMap<[u64; 3], SupportIndex>>,
    radius: std::cell::RefCell<BTreeMap<(usize, u64), std::rc::Rc<RimCutIndex>>>,
}

// Scoped to one frozen proposal. Reuse geometric inputs only. Selection,
// snapping, tab trimming and continuous support proofs run for every trial.
pub(crate) struct DeburrContext<'a> {
    job: &'a CamJob,
    stock: &'a StockModel,
    setup: u8,
    area: Option<&'a FaceArea>,
    clear: f64,
    field: crate::cmd::cam_field::Field,
    pub(crate) found: Vec<crate::cmd::cam_edges::CutEdge>,
    cad: Vec<(f64, &'a [P2], bool)>,
    cache: RimCache,
    #[cfg(test)]
    pub(crate) uses: std::cell::Cell<usize>,
}

fn cad_sources<'a>(job: &'a CamJob, setup: u8, area: Option<&'a FaceArea>) -> Vec<(f64, &'a [P2], bool)> {
    area.into_iter()
        .map(|a| (&a.loops, a.z))
        .chain((setup == 0).then_some((&job.loops, job.face_z)))
        .flat_map(|(loops, z)| (0..loops.len()).filter_map(move |i| Some((z, loops.loop_at(i)?, loops.is_hole(i)))))
        .collect()
}

impl<'a> DeburrContext<'a> {
    pub(crate) fn new(job: &'a CamJob, stock: &'a StockModel, setup: u8, area: Option<&'a FaceArea>, tool: &Tool) -> Self {
        let field = stock.near_surface_field();
        let clear = tool.radius().max(field.cell_size()[0].max(1e-6));
        let found = auto_deburr_edges(job, setup, area, &field, clear);
        Self {
            job,
            stock,
            setup,
            area,
            clear,
            field,
            found,
            cad: cad_sources(job, setup, area),
            cache: RimCache::default(),
            #[cfg(test)]
            uses: std::cell::Cell::new(0),
        }
    }

    pub(crate) fn cell(&self) -> f64 {
        self.field.cell_size()[0].max(1e-6)
    }
}

fn deburr_rims(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    elsewhere: Option<&FaceArea>,
    stock: &StockModel,
    tool: &cam_core::Tool,
    trimmed: &mut Vec<(usize, TrimmedRim)>,
    shared: Option<&DeburrContext<'_>>,
    cmd: &'static str,
) -> Result<(Vec<Vec<P2>>, Vec<crate::cmd::cam_edges::CutEdge>)> {
    let shared = shared.filter(|ctx| !spec.edge_targets.is_empty()
        && std::ptr::eq(job, ctx.job) && std::ptr::eq(stock, ctx.stock)
        && spec.setup == ctx.setup && elsewhere == ctx.area
        && tool.radius().max(ctx.cell()).to_bits() == ctx.clear.to_bits());
    #[cfg(test)]
    if let Some(ctx) = shared {
        ctx.uses.set(ctx.uses.get() + 1);
    }
    let cache = shared.map(|ctx| &ctx.cache);
    let local_field;
    let field = if let Some(ctx) = shared {
        &ctx.field
    } else {
        local_field = stock.near_surface_field();
        &local_field
    };
    let cell = field.cell_size()[0].max(1e-6);
    let clear = tool.radius().max(cell);
    let local_edges;
    let found = if let Some(ctx) = shared {
        &ctx.found
    } else {
        local_edges = if spec.edge_targets.is_empty() {
            crate::cmd::cam_edges::edges(field, clear)
        } else {
            auto_deburr_edges(job, spec.setup, elsewhere, field, clear)
        };
        &local_edges
    };
    if found.is_empty() {
        return Err(bad(
            cmd,
            format!(
                "a `deburr` breaks the edges a cut leaves, and the stock this operation is planned on has none: \
                 none of the operations ahead of `{}` leaves a floor meeting a wall. Cut the pockets, holes or \
                 outline first, or put the deburr after the operation that makes the rim",
                spec.id
            ),
        ));
    }
    // **Which rims.** No `edges` is the default the operator means: every rim a cutter can reach
    // whose upper face is the highest one there is — the top of each pocket, each hole and the
    // outline. A rim under material is one the pass cannot get to, and a rim on a lower level is a
    // step inside a pocket, not an edge the part is handled by.
    let chosen: Vec<crate::cmd::cam_edges::CutEdge> = if !spec.edge_targets.is_empty() {
        let width_mm = spec.width.unwrap_or(0.3).max(0.01);
        match_edge_targets(found, &spec.edge_targets, tool, width_mm, cell, &spec.id, cmd)?
    } else if spec.edges.is_empty() {
        let reachable: Vec<&crate::cmd::cam_edges::CutEdge> = found.iter().filter(|e| e.closed && e.reachable).collect();
        if reachable.is_empty() {
            return Err(bad(
                cmd,
                format!(
                    "every one of the {} cut edges this stock has stands under material a cutter cannot pass \
                     over, so a deburr has nothing it can reach: cut the level over them first",
                    found.len()
                ),
            ));
        }
        let top_of_reachable = reachable.iter().map(|e| e.above).fold(f64::NEG_INFINITY, f64::max);
        reachable.into_iter().filter(|e| (e.above - top_of_reachable).abs() <= cell * 2.0 + 1e-9).cloned().collect()
    } else {
        let mut picked = Vec::with_capacity(spec.edges.len());
        for id in &spec.edges {
            let want = id.trim();
            match found.iter().find(|e| e.id == want) {
                Some(e) => {
                    if !e.closed {
                        return Err(bad(
                            cmd,
                            format!("`{want}` is an open edge chain and cannot be deburred as a closed rim without bridging across uncut stock"),
                        ));
                    }
                    if !e.reachable {
                        return Err(bad(
                            cmd,
                            format!("`{want}` is obstructed from above within tool {}'s radius and cannot be deburred safely", tool.id),
                        ));
                    }
                    picked.push(e.clone());
                }
                None => {
                    let ids = found.iter().map(|e| e.id.as_str()).collect::<Vec<_>>().join(", ");
                    return Err(bad(
                        cmd,
                        format!(
                            "`{want}` is not a cut edge of the stock this operation is planned on: it has {ids} \
                             (run `cam.edges` for where each one is). An edge a cut does not create is not an \
                             edge a deburr can break"
                        ),
                    ));
                }
            }
        }
        picked
    };
    if chosen.is_empty() {
        return Err(bad(cmd, format!("no cut edge of this stock is at the top face, so a deburr on `{}` would break nothing", spec.id)));
    }
    // **Where exactly.** Each rim that matches a loop of the face is replaced by that loop.
    let loops = elsewhere.map_or(&job.loops, |a| &a.loops);
    // R6-P0-04: Tighten snap tolerance to `(cell * 0.55).min(0.28).max(0.15)` AND verify every
    // candidate CAD snap against (1) live height-field wall/air clearance, (2) exact swept cutter
    // contact from prior same-setup operations (rejecting even 0.15..0.35 mm standing roughing
    // allowances sub-cell!), and (3) overhead reachability and narrow-neck geometry.
    // Must exceed the 0.5*sqrt(2)*cell (~0.707*cell) marching-squares staircase half-diagonal so
    // smooth circular drilled holes find their CAD loop; every candidate is then strictly gated
    // by 0.08 mm continuous 1-Lipschitz swept-cutter certification.
    let snap_tol = (cell * 0.75).max(0.20);
    let width_mm = spec.width.unwrap_or(0.3).max(0.01);
    let base_depth = tool.edge_break_depth(width_mm).unwrap_or(0.0);
    let top_leg = tool.edge_break_legs(width_mm).map_or(width_mm * 0.5, |(top, _)| top);
    let min_clear_r = top_leg * 0.5 + 0.05;
    let mut rims: Vec<Vec<P2>> = Vec::with_capacity(chosen.len());
    let mut refined: Vec<crate::cmd::cam_edges::CutEdge> = Vec::with_capacity(chosen.len());
    let mut used_snap_loops: Vec<usize> = Vec::new();
    let mut rejected_fallback_notes: Vec<String> = Vec::new();
    for (edge_idx, mut e) in chosen.into_iter().enumerate() {
        let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
        let min_clear = spec
            .edge_targets
            .get(edge_idx)
            .and_then(|t| t.min_wall_clearance_mm)
            .unwrap_or(0.0);
        let mut snap_collapsed = false;
        let mut snap_req_d = base_depth;
        let mut rejected_cad_twin = false;
        let recovered = e.exact;
        e.exact = false;
        let snap = if recovered {
            Some((None, e.rim.clone()))
        } else {
            snap_rim_unique(&e.rim, loops, snap_tol, &used_snap_loops).map(|(idx, rim)| (Some(idx), rim))
        };
        if let Some((loop_idx, exact)) = snap {
            let prior_r_res = prior_radius_cached(
                cache,
                job,
                spec.setup,
                elsewhere.map_or(job.face, |a| a.index),
                e.above,
                &exact,
                None,
                is_hole,
            );
            if let Ok(prior_r) = prior_r_res {
            let offset_paths = cam_core::ops::deburr::offset_rims_for(tool, width_mm, None, prior_r, &exact, is_hole);
            let req_d = offset_paths.iter().map(|(_, d, _)| *d).fold(base_depth, f64::max);
            snap_req_d = req_d;
            let fillet_collapsed = prior_r.is_some()
                && cam_core::ops::deburr::filleted_rims_checked(&exact, is_hole, prior_r).1;
            snap_collapsed = fillet_collapsed;
            let eff_fillet_r = if fillet_collapsed { 0.0 } else { prior_r.unwrap_or(0.0) };
            let live_ok = validate_snapped_rim_on_field_with_fillet(
                field,
                &exact,
                is_hole,
                e.above,
                req_d,
                min_clear,
                cell,
                eff_fillet_r,
            );
            let min_drop_eval = (req_d + min_clear).max(0.1);
            let swept_ok = snapped_rim_swept_by_prior_ops_tol(
                cache,
                job,
                spec.setup,
                &exact,
                is_hole,
                e.above,
                min_drop_eval,
                cell,
                !fillet_collapsed,
                0.08,
            ) && (fillet_collapsed
                || filleted_swept_cached(
                    cache,
                    job,
                    spec.setup,
                    &exact,
                    is_hole,
                    prior_r,
                    e.above,
                    min_drop_eval,
                    cell,
                ));
            let reach_ok = snapped_rim_reachable_on_field(field, &exact, e.above, clear);
            let neck_ok = if spec.edge_targets.get(edge_idx).is_some() && is_hole {
                let reg = Region::new(vec![exact.clone()]);
                let area = reg.area().abs();
                let eroded = reg.erode(min_clear_r);
                eroded.loops().len() == 1 && {
                    let re_exp = eroded.inflate(min_clear_r + cell * 0.5);
                    let missed = reg.difference(&re_exp).map_or(area, |r| r.area().abs());
                    missed <= (min_clear_r * min_clear_r * 2.5).max(cell * cell * 4.0)
                }
            } else {
                true
            };
            let snap_valid = live_ok && swept_ok && reach_ok && neck_ok && (!recovered || !fillet_collapsed);
            if snap_valid {
                if let Some(idx) = loop_idx {
                    used_snap_loops.push(idx);
                }
                e.rim = exact;
                e.exact = true;
                e.length = rim_length(&e.rim);
                e.prior_cutter_radius = prior_r;
            } else if !swept_ok && symmetric_rim_distance(&e.rim, &exact) <= 0.15 {
                // R11-P0-03: Measured rim is the coarse raster twin of the rejected CAD rim (e.g.
                // diagonal corner shortcut whose 0.5 mm raster matches the nominal rectangle!).
                rejected_cad_twin = true;
            }
            } else {
                rejected_cad_twin = true;
            }
        }
        if recovered && !e.exact {
            rejected_fallback_notes.push(format!(
                "edge `{}` rejected (recovered rim failed exact validation)",
                e.id
            ));
            continue;
        }
        // Preview and execution certify the same executable boundary; missing cutter history
        // cannot authorize a measured rim.
        if !e.exact {
            let strict_fallback = snap_collapsed || rejected_cad_twin;
            let mut can_trim = !strict_fallback && !spec.edge_targets.is_empty();
            let min_drop_eval = (snap_req_d + min_clear).max(0.1);
            let fallback_ok = {
                let phys_tol = 0.08;
                // First try reconstructing as-cut corner fillets from the prior wall cutter when
                // valid: if EVERY resulting executable filleted loop satisfies continuous swept
                // support with ZERO corner clipping, attach `e.prior_cutter_radius` so
                // `cam_core::ops::deburr` actually machines the certified filleted boundary!
                let mut ok = false;
                if !strict_fallback {
                    let m_prior = prior_radius_cached(
                        cache,
                        job,
                        spec.setup,
                        elsewhere.map_or(job.face, |a| a.index),
                        e.above,
                        &e.rim,
                        None,
                        is_hole,
                    );
                    can_trim &= m_prior.is_ok();
                    if let Ok(Some(pr)) = m_prior {
                        let (filleted_loops, m_collapsed) =
                            cam_core::ops::deburr::filleted_rims_checked(&e.rim, is_hole, Some(pr));
                        can_trim &= !m_collapsed && filleted_loops.len() == 1;
                        if !m_collapsed
                            && !filleted_loops.is_empty()
                            && filleted_loops.iter().all(|fl| {
                                snapped_rim_swept_by_prior_ops_tol(
                                    cache,
                                    job,
                                    spec.setup,
                                    fl,
                                    is_hole,
                                    e.above,
                                    min_drop_eval,
                                    cell,
                                    false,
                                    phys_tol,
                                )
                            })
                        {
                            e.prior_cutter_radius = Some(pr);
                            ok = true;
                        }
                    }
                }
                if !ok {
                    // Otherwise verify the raw executable `&e.rim` continuously with ZERO blind
                    // corner-shadow exclusions!
                    ok = snapped_rim_swept_by_prior_ops_tol(
                        cache,
                        job,
                        spec.setup,
                        &e.rim,
                        is_hole,
                        e.above,
                        min_drop_eval,
                        cell,
                        false,
                        phys_tol,
                    );
                }
                ok
            };
            let partial = if !fallback_ok && can_trim && e.closed && e.reachable {
                let measured = material_left(&e.rim, is_hole);
                let local;
                let cad = if let Some(ctx) = shared {
                    &ctx.cad
                } else {
                    local = cad_sources(job, spec.setup, elsewhere);
                    &local
                };
                let sources = cad.iter().filter(|(z, _, _)| (*z - e.above).abs() <= 0.05)
                    .map(|&(_, rim, hole)| (rim, hole));
                match matching_cad_run(&measured, sources, snap_tol) {
                    Err(()) => None, // ambiguous parent or exhausted matching budget
                    Ok(cad) => cad.and_then(|run| trim_cad_backed_rim(
                        cache, job, spec, &e, tool, stock, width_mm, min_clear, &measured, run, snap_tol,
                    )).or_else(|| trim_measured_rim(cache, job, spec, &e, tool, stock, width_mm, min_clear, is_hole)),
                }
            } else { None };
            if let Some(partial) = partial {
                trimmed.push((refined.len(), partial));
            } else if !fallback_ok {
                let why = if snap_collapsed {
                    "collapsed corner fillets and unsupported sharp raster corners"
                } else if rejected_cad_twin {
                    "measured fallback reproduces an unsupported CAD corner/wall beyond 0.08 mm"
                } else {
                    "measured rim lacks continuous prior swept cutter support within physical bound"
                };
                rejected_fallback_notes.push(format!("edge `{}` rejected ({why})", e.id));
                continue;
            }
        }
        rims.push(e.rim.clone());
        refined.push(e);
    }
    let explicit_selection = !spec.edges.is_empty() || !spec.edge_targets.is_empty();
    if (explicit_selection || rims.is_empty()) && !rejected_fallback_notes.is_empty() {
        return Err(bad(
            cmd,
            format!(
                "`{}`: refused to machine unsupported rim(s): {}",
                spec.id,
                rejected_fallback_notes.join("; ")
            ),
        ));
    }
    Ok((rims, refined))
}

/// Find the smallest radius of a prior cylindrical milling cutter (in the same setup) that cut
/// along `rim`, so an exact CAD deburr rim can follow the as-cut concave corner fillets instead of
/// grooving into uncut stock at sharp CAD corners.
/// R13-P0-03: Exact coordinate transform mapping cutting segments from `prev_setup` into
/// `target_setup` (same setup, flat flip Setup 0 -> Setup 1, or aligned 0°/180° rotary indexes).
/// Returns `None` for later setups (`prev_setup > target_setup`), unflipped non-rotary setups,
/// or oblique rotary angles whose sweeps cannot certify a 2.5D top-face rim directly.
#[derive(Clone, Copy)]
pub(crate) enum SweepXform {
    Same,
    Opposing {
        mirror_x: bool,
        mirror_y: bool,
        /// Depth from opposing setup's top to `target_setup`'s top (blank thickness for flat flip;
        /// `2 * axis_depth` for 180° rotary). A cut reaching depth `d` in `prev_setup` opens the
        /// far-side material down from `span - d` to `span` in `target_setup`.
        opposing_span: f64,
    },
}

fn sweep_transform_into_setup(job: &CamJob, prev_setup: u8, target_setup: u8) -> Option<SweepXform> {
    if prev_setup > target_setup {
        return None;
    }
    if prev_setup == target_setup {
        return Some(SweepXform::Same);
    }
    let thickness = job.stock_envelope()[2].max(1e-3);
    if job.is_rotary() {
        let pa = job.setup.index_of(usize::from(prev_setup));
        let ta = job.setup.index_of(usize::from(target_setup));
        let da = (pa - ta).rem_euclid(360.0);
        if da <= 1e-3 || (360.0 - da).abs() <= 1e-3 {
            Some(SweepXform::Same)
        } else if (da - 180.0).abs() <= 1e-3 {
            let axis_depth = (-job.rotary_axis_z()).clamp(0.0, thickness);
            Some(SweepXform::Opposing {
                mirror_x: false,
                mirror_y: true,
                opposing_span: 2.0 * axis_depth,
            })
        } else {
            None
        }
    } else if prev_setup == 0 && target_setup == 1 {
        let placement = job.setup.placement(1);
        if !placement.flip {
            return None;
        }
        let (mx, my) = crate::cmd::cam_flip::stock_axes(&job.frame, thickness, placement.mirrors_y());
        if mx == my {
            return None;
        }
        Some(SweepXform::Opposing {
            mirror_x: mx,
            mirror_y: my,
            opposing_span: thickness,
        })
    } else {
        None
    }
}

/// Clip a linear `Feed` or helical `Arc` segment to the exact sub-span `[t_lo, t_hi]` where
/// `z(t) <= z_thresh`, optionally subdividing sloping non-flat segments into `<= 0.10 mm` Z bands
/// so evaluating each piece at its shallowest Z is strictly conservative and 1-Lipschitz (R14-P0-01).
fn push_clipped_cut_seg(
    out: &mut Vec<([f64; 3], cam_core::model::Segment)>,
    from: [f64; 3],
    seg: &cam_core::model::Segment,
    z_thresh: f64,
    mirror_x: bool,
    mirror_y: bool,
    subdivide_sloping: bool,
) -> std::result::Result<(), String> {
    let to = seg.to();
    let z0 = from[2];
    let z1 = to[2];
    if z0 > z_thresh && z1 > z_thresh {
        return Ok(());
    }
    let (t_lo, t_hi) = if z0 <= z_thresh && z1 <= z_thresh {
        (0.0_f64, 1.0_f64)
    } else if z0 > z_thresh {
        (((z_thresh - z0) / (z1 - z0)).clamp(0.0, 1.0), 1.0_f64)
    } else {
        (0.0_f64, ((z_thresh - z0) / (z1 - z0)).clamp(0.0, 1.0))
    };
    let map_pt = |p: [f64; 3]| -> [f64; 3] {
        [
            if mirror_x { -p[0] } else { p[0] },
            if mirror_y { -p[1] } else { p[1] },
            p[2],
        ]
    };
    let flip_cw = mirror_x ^ mirror_y;
    match seg {
        cam_core::model::Segment::Rapid { .. } => {}
        cam_core::model::Segment::Feed { feed, air_reentry, .. } => {
            let horiz = (to[0] - from[0]).hypot(to[1] - from[1]);
            if horiz <= 1e-6 {
                // Vertical plunge (e.g. drill): single XY point reaching `min(z0, z1)`.
                let pf = map_pt([from[0], from[1], z0.min(z_thresh)]);
                let pt = map_pt([to[0], to[1], z1.min(z_thresh)]);
                out.push((
                    pf,
                    cam_core::model::Segment::Feed { to: pt, feed: *feed, air_reentry: *air_reentry },
                ));
                return Ok(());
            }
            let z_lo_p = z0 + (z1 - z0) * t_lo;
            let z_hi_p = z0 + (z1 - z0) * t_hi;
            let dz_span = (z_hi_p - z_lo_p).abs();
            let pieces = if subdivide_sloping && dz_span > 0.10 {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let need = (dz_span / 0.10).ceil() as usize;
                if need > 1024 {
                    // R17-P2-01: Explicit budget-exceeded error so caller fails closed deterministically.
                    return Err(format!(
                        "sloping feed Z span {dz_span:.3} mm requires {need} subdivisions (max 1024)"
                    ));
                }
                need.max(1)
            } else {
                1
            };
            for k in 0..pieces {
                let ta = t_lo + (t_hi - t_lo) * (k as f64) / (pieces as f64);
                let tb = t_lo + (t_hi - t_lo) * ((k + 1) as f64) / (pieces as f64);
                let pa = map_pt([
                    from[0] + (to[0] - from[0]) * ta,
                    from[1] + (to[1] - from[1]) * ta,
                    z0 + (z1 - z0) * ta,
                ]);
                let pb = map_pt([
                    from[0] + (to[0] - from[0]) * tb,
                    from[1] + (to[1] - from[1]) * tb,
                    z0 + (z1 - z0) * tb,
                ]);
                out.push((
                    pa,
                    cam_core::model::Segment::Feed { to: pb, feed: *feed, air_reentry: *air_reentry },
                ));
            }
        }
        cam_core::model::Segment::Arc { arc, feed, .. } => {
            let center = arc.center;
            let r = (from[0] - center[0]).hypot(from[1] - center[1]);
            if !r.is_finite() || r <= 1e-6 {
                return Ok(());
            }
            let m_center = [
                if mirror_x { -center[0] } else { center[0] },
                if mirror_y { -center[1] } else { center[1] },
            ];
            let m_cw = if flip_cw { !arc.clockwise } else { arc.clockwise };
            let z_lo_p = z0 + (z1 - z0) * t_lo;
            let z_hi_p = z0 + (z1 - z0) * t_hi;
            let dz_span = (z_hi_p - z_lo_p).abs();
            if t_lo <= 1e-12 && t_hi >= 1.0 - 1e-12 && !(subdivide_sloping && dz_span > 0.10) {
                let mut m_arc = arc.clone();
                m_arc.center = m_center;
                m_arc.clockwise = m_cw;
                out.push((
                    map_pt(from),
                    cam_core::model::Segment::Arc { to: map_pt(to), arc: m_arc, feed: *feed },
                ));
                return Ok(());
            }
            let tau = std::f64::consts::TAU;
            let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
            let a1 = (to[1] - center[1]).atan2(to[0] - center[0]);
            let chord = (to[0] - from[0]).hypot(to[1] - from[1]);
            let da = if chord <= 1e-5 {
                if arc.clockwise { -tau } else { tau }
            } else if arc.clockwise {
                let mut d = (a1 - a0).rem_euclid(tau) - tau;
                if d.abs() <= 1e-9 {
                    d = -tau;
                }
                d
            } else {
                let mut d = (a1 - a0).rem_euclid(tau);
                if d.abs() <= 1e-9 {
                    d = tau;
                }
                d
            };
            let rem_sweep = (da * (t_hi - t_lo)).abs();
            let min_pieces = if rem_sweep > 1.5 * std::f64::consts::PI { 2 } else { 1 };
            let z_pieces = if subdivide_sloping && dz_span > 0.10 {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let need = (dz_span / 0.10).ceil() as usize;
                if need > 1024 {
                    return Err(format!(
                        "sloping arc Z span {dz_span:.3} mm requires {need} subdivisions (max 1024)"
                    ));
                }
                need.max(1)
            } else {
                1
            };
            let pieces = min_pieces.max(z_pieces);
            for k in 0..pieces {
                let ta = t_lo + (t_hi - t_lo) * (k as f64) / (pieces as f64);
                let tb = t_lo + (t_hi - t_lo) * ((k + 1) as f64) / (pieces as f64);
                let ang_a = a0 + da * ta;
                let ang_b = a0 + da * tb;
                let pa = map_pt([
                    center[0] + r * ang_a.cos(),
                    center[1] + r * ang_a.sin(),
                    z0 + (z1 - z0) * ta,
                ]);
                let pb = map_pt([
                    center[0] + r * ang_b.cos(),
                    center[1] + r * ang_b.sin(),
                    z0 + (z1 - z0) * tb,
                ]);
                let sub_chord = (pb[0] - pa[0]).hypot(pb[1] - pa[1]);
                let sub_sweep = (da * (tb - ta)).abs();
                if sub_chord <= 1e-4 && sub_sweep < std::f64::consts::PI {
                    // Never emit a tiny degenerate arc whose `chord <= 1e-5` would wrap to 360°!
                    out.push((
                        pa,
                        cam_core::model::Segment::Feed { to: pb, feed: feed.unwrap_or(0.0), air_reentry: false },
                    ));
                } else {
                    let mut m_arc = arc.clone();
                    m_arc.center = m_center;
                    m_arc.clockwise = m_cw;
                    out.push((
                        pa,
                        cam_core::model::Segment::Arc { to: pb, arc: m_arc, feed: *feed },
                    ));
                }
            }
        }
    }
    Ok(())
}

pub(crate) fn collect_transformed_cut_segs(
    segments: &[cam_core::model::Segment],
    xform: SweepXform,
    expected_above: f64,
    cut_z_limit: f64,
    subdivide_sloping: bool,
) -> std::result::Result<Vec<([f64; 3], cam_core::model::Segment)>, String> {
    let mut segs: Vec<([f64; 3], cam_core::model::Segment)> = Vec::new();
    let mut prev_pos: Option<[f64; 3]> = None;
    let (z_thresh, mirror_x, mirror_y) = match xform {
        SweepXform::Same => (cut_z_limit, false, false),
        SweepXform::Opposing { mirror_x, mirror_y, opposing_span, .. } => {
            // R15-P0-05: Require actual physical breakthrough (`breakthrough >= -1e-4`), NEVER
            // granting 0.05 mm slack that would credit a flat cutter leaving a 0.04 mm membrane!
            (-((opposing_span + expected_above) - 1e-4), mirror_x, mirror_y)
        }
    };
    for seg in segments {
        let to = seg.to();
        if let Some(from) = prev_pos
            && seg.is_cut()
        {
            push_clipped_cut_seg(&mut segs, from, seg, z_thresh, mirror_x, mirror_y, subdivide_sloping)?;
        }
        prev_pos = Some(to);
    }
    Ok(segs)
}

type RimCut = ([f64; 3], cam_core::model::Segment);

struct RimCutIndex {
    cuts: Vec<RimCut>,
    bounds: Vec<[f64; 4]>,
    bins: std::collections::HashMap<(i32, i32), Vec<usize>>,
    all: Vec<usize>,
}

impl RimCutIndex {
    const BIN: f64 = 4.0;

    fn key(v: f64) -> i32 {
        (v / Self::BIN).floor() as i32
    }

    #[cfg(test)]
    fn new(cuts: Vec<RimCut>, reach: f64) -> Self {
        Self::new_bounded(cuts, reach, None)
    }

    fn new_bounded(cuts: Vec<RimCut>, reach: f64, query_bounds: Option<cam_core::geom::Bounds>) -> Self {
        let mut bins = std::collections::HashMap::<(i32, i32), Vec<usize>>::new();
        let mut kept_cuts = Vec::new();
        let mut bounds = Vec::new();
        let mut indexed = true;
        let mut entries = 0usize;

        for (from, seg) in cuts {
            let to = seg.to();
            let mut xmin = from[0].min(to[0]);
            let mut xmax = from[0].max(to[0]);
            let mut ymin = from[1].min(to[1]);
            let mut ymax = from[1].max(to[1]);

            if let cam_core::model::Segment::Arc { ref arc, .. } = seg {
                let [cx, cy] = arc.center;
                let r = (from[0] - cx).hypot(from[1] - cy);
                xmin = xmin.min(cx - r);
                xmax = xmax.max(cx + r);
                ymin = ymin.min(cy - r);
                ymax = ymax.max(cy + r);
            }

            let pad = reach + 1e-8;
            let bb = [xmin - pad, xmax + pad, ymin - pad, ymax + pad];
            if bb.iter().any(|v| !v.is_finite()) {
                let i = kept_cuts.len();
                kept_cuts.push((from, seg));
                indexed = false;
                bounds.push([f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY]);
                let _ = i;
                continue;
            }
            // Fast rim-bounds rejection: any segment whose padded AABB is disjoint from the
            // queried rim's AABB can NEVER match any sample point on that rim!
            if let Some(qb) = query_bounds
                && (bb[1] < qb.min.x || bb[0] > qb.max.x || bb[3] < qb.min.y || bb[2] > qb.max.y)
            {
                continue;
            }
            let i = kept_cuts.len();
            kept_cuts.push((from, seg));
            bounds.push(bb);
            if !indexed {
                continue;
            }
            let x0 = Self::key(bb[0]);
            let x1 = Self::key(bb[1]);
            let y0 = Self::key(bb[2]);
            let y1 = Self::key(bb[3]);
            let nx = (i64::from(x1) - i64::from(x0) + 1) as usize;
            let ny = (i64::from(y1) - i64::from(y0) + 1) as usize;
            let count = nx.saturating_mul(ny);
            if count > 4096 || entries.saturating_add(count) > 2_000_000 {
                indexed = false;
                continue;
            }
            entries += count;
            for y in y0..=y1 {
                for x in x0..=x1 {
                    bins.entry((x, y)).or_default().push(i);
                }
            }
        }

        let all = if indexed {
            Vec::new()
        } else {
            bins.clear();
            (0..kept_cuts.len()).collect()
        };
        Self { cuts: kept_cuts, bounds, bins, all }
    }

    #[cfg(test)]
    fn near(&self, p: P2) -> impl Iterator<Item = &RimCut> + '_ {
        self.near_in(p, None)
    }

    fn near_in(&self, p: P2, query: Option<cam_core::geom::Bounds>) -> impl Iterator<Item = &RimCut> + '_ {
        let ids: &[usize] = if self.all.is_empty() {
            self.bins
                .get(&(Self::key(p.x), Self::key(p.y)))
                .map_or(&[], Vec::as_slice)
        } else {
            &self.all
        };
        ids.iter().filter_map(move |&i| {
            let [xmin, xmax, ymin, ymax] = self.bounds[i];
            if query.is_some_and(|q| xmax < q.min.x || xmin > q.max.x || ymax < q.min.y || ymin > q.max.y)
                || p.x < xmin || p.x > xmax || p.y < ymin || p.y > ymax
            {
                None
            } else {
                Some(&self.cuts[i])
            }
        })
    }
}

#[cfg(test)]
mod rim_cut_index_tests {
    use super::*;
    use cam_core::model::{ArcSpec, Segment};

    #[test]
    fn deburr_tests_empty_and_short_runs_are_refused_and_a_seam_is_joined() {
        let p = |x| (P2::new(x, 0.0), P2::new(x, 0.65));
        assert!(trim_runs(Vec::new(), 0.95).0.is_empty());
        assert!(trim_runs(vec![vec![p(0.0), p(3.89)]], 0.95).0.is_empty());
        let (paths, _) = trim_runs(vec![vec![p(0.0), p(2.0)], vec![p(-2.0), p(0.0)]], 0.95);
        assert_eq!(paths.len(), 1);
        assert_eq!(paths[0].len(), 3);
        for (actual, expected) in paths[0].iter().zip([-1.05, 0.0, 1.05]) {
            assert!(actual.dist(p(expected).0) < 1e-12);
        }
    }

    #[test]
    fn deburr_tests_full_chord_avoids_high_walls_and_physical_tabs_at_each_depth() {
        use cam_core::ops::deburr::TabKeepout;
        let tool = cam_core::Tool::cone("T6", 3.175, 90.0, 0.2);
        let tabs = [TabKeepout::capsule(P2::new(0.0, -1.0), P2::new(0.0, 1.0), 0.1, 0.0)];
        let mut field = crate::cmd::cam_field::Field::at_cell([20.0, 20.0, 6.0], 0.25);
        field.depth.fill(5.0);
        field.depth[(field.ny / 2) * field.nx + field.nx / 2 + 16] = 0.0;
        let stock = StockModel::from_field(field);
        for z in [-1.2, -1.4, -1.675] {
            let mut clear = span_clearance(&stock, &tool, &tabs, -1.0, z, 0.15, None);
            let mut check = |x| clear(P2::new(x, 0.0), 0.025, P2::new(x, 0.65), P2::new(0.0, -1.0));
            assert!(!check(0.0));
            assert!(!check(4.0));
            assert!(check(-4.0));
        }
    }

    #[test]
    fn deburr_tests_air_side_rejects_subcell_trace_web() {
        let mut stock = StockModel::blank([10.0, 10.0, 5.0]);
        let tool = cam_core::Tool::cone("T6", 3.175, 90.0, 0.2);
        let pass = |y| [P2::new(-4.0, y), P2::new(4.0, y)];
        // Both rows of cell centres are cut, but a 0.10 mm web stands at Y=0.
        for y in [-1.5, -1.0, -0.5, 0.5, 1.0] {
            stock.cut_along(&pass(y), 0.45, 2.0);
        }
        let clear = |stock: &StockModel| {
            span_clearance(stock, &tool, &[], 0.0, -0.675, 0.15, None)(
                P2::new(0.0, 0.35), 0.025, P2::new(0.0, 1.0), P2::new(0.0, -1.0),
            )
        };
        assert_eq!(stock.field().cell_size(), [0.5, 0.5]);
        assert_eq!(stock.field().depth[10 * 20 + 10], 2.0);
        assert!(!clear(&stock));
        stock.cut_along(&pass(0.0), 0.25, 2.0);
        assert!(clear(&stock));
    }

    #[test]
    fn cad_span_dense_circle_has_contiguous_offset_and_no_false_returns() {
        let rim: Vec<_> = (0..1024).map(|i| P2::polar(5.5, -std::f64::consts::TAU * i as f64 / 1024.)).collect();
        for i in 0..rim.len() {
            let (a, b) = cad_chord(&rim, i, 0.65);
            let (next, _) = cad_chord(&rim, (i + 1) % rim.len(), 0.65);
            assert!(b.dist(next) < 1e-9);
            assert!((a.norm() - 4.85).abs() < 0.0001);
            assert!(cad_wall_clear(&rim, i, a.lerp(b, 0.5), 0.95));
        }
    }

    #[test]
    fn cad_span_rejects_competing_walls() {
        let wall = [(-8., 1.), (8., 1.), (8., -1.), (-8., -1.)].map(P2::from);
        let other = wall.map(|p| p + P2::new(0., 0.15));
        let candidates = [(wall.as_slice(), true), (other.as_slice(), true)];
        assert!(matching_cad_run(&wall, candidates.into_iter(), 0.375).is_err());
    }

    #[test]
    fn cad_span_crest_cell_requires_swept_air_and_preserves_web() {
        let mut stock = StockModel::blank([10., 10., 5.]);
        let wall = Region::rect(cam_core::geom::Bounds::new(P2::new(-4., -2.), P2::new(4., 0.85)));
        let pass = |y| [P2::new(-4., y), P2::new(4., y)];
        let clear = |s: &StockModel, j: usize| s.cad_air_clear(j * 20 + 10, &wall, true, 0., 0.825);
        assert!(!clear(&stock, 11));
        stock.cut_along(&pass(0.4), 0.45, 2.);
        assert!(clear(&stock, 11));
        // A second trace leaves 0.10 mm of uncut stock below the first.
        stock.cut_along(&pass(-0.6), 0.45, 2.);
        assert!(!clear(&stock, 9));
        stock.cut_along(&pass(-0.1), 0.25, 2.);
        assert!(clear(&stock, 9));
    }

    #[test]
    fn full_circle_is_indexed_beyond_its_coincident_endpoints() {
        let cuts = vec![(
            [10.0, 0.0, -2.0],
            Segment::Arc {
                to: [10.0, 0.0, -2.0],
                arc: ArcSpec::new([0.0, 0.0], false),
                feed: None,
            },
        )];
        let index = RimCutIndex::new(cuts, 1.0 + 0.35);
        for p in [P2::new(-10.0, 0.0), P2::new(0.0, 10.0), P2::new(0.0, -10.0)] {
            assert_eq!(index.near(p).count(), 1);
        }
        assert_eq!(index.near(P2::new(20.0, 0.0)).count(), 0);
    }

    #[test]
    fn nearby_segments_keep_original_order() {
        let make = |x: f64| {
            (
                [x, -1.0, -2.0],
                Segment::Feed {
                    to: [x, 1.0, -2.0],
                    feed: 100.0,
                    air_reentry: false,
                },
            )
        };
        let cuts = vec![make(0.2), make(100.0), make(-0.2)];
        let index = RimCutIndex::new(cuts, 1.35);
        let xs: Vec<f64> = index.near(P2::new(0.0, 0.0)).map(|(from, _)| from[0]).collect();
        assert_eq!(xs, vec![0.2, -0.2]);
    }
}

pub(crate) fn prior_cutter_radius_for_rim(
    job: &CamJob,
    setup: u8,
    face_index: usize,
    face_z: f64,
    rim: &[P2],
    loop_ordinal: Option<u64>,
    is_hole: bool,
) -> std::result::Result<Option<f64>, String> {
    prior_radius_cached(None, job, setup, face_index, face_z, rim, loop_ordinal, is_hole)
}

fn prior_radius_cached(
    cache: Option<&RimCache>,
    job: &CamJob,
    setup: u8,
    face_index: usize,
    face_z: f64,
    rim: &[P2],
    loop_ordinal: Option<u64>,
    is_hole: bool,
) -> std::result::Result<Option<f64>, String> {
    if rim.len() < 3 {
        return Ok(None);
    }
    // Sample up to 64 evenly-spaced edge midpoints along the rim (not vertices alone, because
    // sharp 90° corners of a 4-vertex rectangular pocket lie r*sqrt(2) away from the cutter center!).
    let n = rim.len();
    let step = (n / 64).max(1);
    let mut samples: Vec<P2> = Vec::with_capacity(n.min(64));
    for i in (0..n).step_by(step) {
        let a = rim[i];
        let b = rim[(i + 1) % n];
        if a.dist(b) > 1e-6 {
            samples.push(P2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5));
        }
    }
    if samples.is_empty() {
        samples.extend(rim.iter().step_by(step).copied());
    }
    if samples.is_empty() {
        return Ok(None);
    }
    let mut best: Option<f64> = None;
    for (position, prev_op) in job.operations.iter().enumerate() {
        if matches!(
            prev_op.kind,
            cam_core::model::OpType::Deburr
                | cam_core::model::OpType::Face
                | cam_core::model::OpType::Drill
        ) {
            continue;
        }
        let prev_spec = job.setup.operations.iter().find(|s| s.id == prev_op.id);
        let prev_setup = prev_spec.map_or(0, |s| s.setup);
        let Some(xform) = sweep_transform_into_setup(job, prev_setup, setup) else {
            continue;
        };
        let tool_slot = job
            .placement
            .get(&prev_op.id)
            .map(|p| p.tool)
            .or_else(|| prev_spec.and_then(|s| s.tool));
        let Some(jt) = job.tool_for(tool_slot) else {
            continue;
        };
        if !matches!(
            jt.tool.kind,
            cam_core::ToolType::Flat | cam_core::ToolType::Ball | cam_core::ToolType::Bull
        ) {
            continue;
        }
        let r = jt.tool.radius();
        if !r.is_finite() || r <= 1e-4 {
            continue;
        }
        // Check 1: explicit loop / outer-contour match in the same setup.
        let explicit_match = if prev_setup == setup {
            match (loop_ordinal, prev_spec) {
                (Some(ord), Some(ps)) => {
                    let in_loops = ps.region.as_ref().is_some_and(|reg| reg.loops.contains(&ord));
                    let outer_contour = ord == 1
                        && !is_hole
                        && ps.op.eq_ignore_ascii_case("contour")
                        && ps.face.unwrap_or(job.face as u64) == face_index as u64
                        && ps.region.as_ref().is_none_or(|reg| reg.silhouette || reg.loops.is_empty() || reg.loops.contains(&1));
                    in_loops || outer_contour
                }
                _ => false,
            }
        } else {
            false
        };
        // Check 2: geometric proximity — at least 2 sampled rim points within `eff_r + 0.35 mm` of
        // transformed cutting segments, returning the ACTUAL effective contact radius `eff_r`
        // (R15-P1-02: never returning nominal radius `r` for ball/bull breakthrough cuts!).
        let matched_r: Option<f64> = if explicit_match && matches!(jt.tool.kind, cam_core::ToolType::Flat) {
            Some(r)
        } else {
            let is_non_flat = !matches!(jt.tool.kind, cam_core::ToolType::Flat);
            let key = (position, face_z.to_bits());
            let hit = cache.and_then(|c| c.radius.borrow().get(&key).cloned());
            let bounds = cam_core::geom::Bounds::from_points(&samples);
            let cut_segs = if let Some(index) = hit {
                index
            } else {
                let index = std::rc::Rc::new(RimCutIndex::new_bounded(
                    collect_transformed_cut_segs(&prev_op.segments, xform, face_z, face_z - 0.05, is_non_flat)?,
                    r + 0.35, if cache.is_some() { None } else { bounds },
                ));
                if let Some(c) = cache {
                    let mut entries = c.radius.borrow_mut();
                    if entries.len() >= 32 {
                        entries.clear();
                    }
                    entries.insert(key, index.clone());
                }
                index
            };
            let mut hits = 0usize;
            let mut hit_min_r: Option<f64> = None;
            let need = 2usize.min(samples.len());
            for &pt in &samples {
                let mut sample_best_r: Option<f64> = None;
                let mut sample_best_gap = f64::INFINITY;
                for (from, seg) in cut_segs.near_in(pt, bounds) {
                    if let Some((d_xy, z_at)) = point_to_cut_seg_dist_and_z(pt, *from, seg) {
                        let to = seg.to();
                        let z_eval = if is_non_flat
                            && (from[2] - to[2]).abs() > 1e-4
                            && (to[0] - from[0]).hypot(to[1] - from[1]) > 1e-6
                        {
                            from[2].max(to[2])
                        } else {
                            z_at
                        };
                        let (z_ok, eff_r) = match xform {
                            SweepXform::Same => (
                                z_eval <= face_z - 0.05 + 1e-6,
                                tool_radius_at_height(&jt.tool, ((face_z - 0.05) - z_eval).max(0.0)),
                            ),
                            SweepXform::Opposing { opposing_span, .. } => {
                                let breakthrough = -z_eval - (opposing_span + face_z);
                                (breakthrough >= -1e-4, tool_radius_at_height(&jt.tool, breakthrough.max(0.0)))
                            }
                        };
                        if z_ok && eff_r > 1e-5 && d_xy <= eff_r + 0.35 {
                            let gap = (d_xy - eff_r).abs();
                            if gap < sample_best_gap {
                                sample_best_gap = gap;
                                sample_best_r = Some(eff_r);
                            }
                        }
                    }
                }
                if let Some(sr) = sample_best_r {
                    hits += 1;
                    hit_min_r = Some(hit_min_r.map_or(sr, |cur| cur.min(sr)));
                }
            }
            if hits >= need { hit_min_r } else { None }
        };
        if let Some(eff_r) = matched_r {
            best = Some(match best {
                Some(cur) => cur.min(eff_r),
                None => eff_r,
            });
        }
    }
    Ok(best)
}

/// Collect exact physical holding-tab bridges left by earlier contour operations on the same setup
/// (computed directly from the contour geometry via `contour::tab_keepouts_for`, never by scanning
/// emitted Z-levels or double-padding by the prior cutter radius).
fn prior_tab_keepouts(job: &CamJob, spec: &solidcraft_doc::cam::CamOperation) -> Vec<cam_core::ops::deburr::TabKeepout> {
    let mut out = Vec::new();
    for prior_op in &job.operations {
        if prior_op.kind != cam_core::model::OpType::Contour {
            continue;
        }
        let Some(prior_spec) = job.setup.operations.iter().find(|s| s.id == prior_op.id) else {
            continue;
        };
        if prior_spec.setup != spec.setup {
            continue;
        }
        if let Some(place) = job.placement.get(prior_op.id.as_str()) {
            out.extend_from_slice(&place.tab_keepouts);
        }
    }
    out
}

/// **The drawing's own version of a rim**, when one of the face's loops is it.
///
/// A rim read off a height field is the cut as the field sees it: a staircase one cell at a time
/// round a hole, a stair along a wall. The loop the cut was made on is the same line at the
/// drawing's own precision, and a break of a few tenths cannot afford the difference — so a rim
/// whose centre and area agree with a loop's is replaced by that loop. A loop that does not is not
/// the rim (a level cut inside a bigger region, a groove a cone left) and the field's reading stands.
#[cfg(test)]
pub(crate) fn validate_snapped_rim_on_field(
    field: &crate::cmd::cam_field::Field,
    rim: &[P2],
    is_hole: bool,
    expected_above: f64,
    req_d: f64,
    min_clear: f64,
    cell: f64,
) -> bool {
    validate_snapped_rim_on_field_with_fillet(field, rim, is_hole, expected_above, req_d, min_clear, cell, 0.0)
}

/// Distance from point `p` to the finite segment `[a, b]`, mm.
fn point_to_seg_dist_2d(p: P2, a: P2, b: P2) -> f64 {
    let vx = b.x - a.x;
    let vy = b.y - a.y;
    let len2 = vx * vx + vy * vy;
    if len2 <= 1e-12 {
        return p.dist(a);
    }
    let t = (((p.x - a.x) * vx + (p.y - a.y) * vy) / len2).clamp(0.0, 1.0);
    let q = P2::new(a.x + vx * t, a.y + vy * t);
    p.dist(q)
}

/// R12-P1-06: Merge truly collinear subdivided straight edges while guaranteeing EVERY dropped
/// intermediate vertex lies within `1e-3 mm` perpendicular distance of the retained chord — so a
/// gently curved wall (e.g. `y = 1 + 0.2 sin(pi*x/20)`) can NEVER be collapsed into a straight chord!
fn logical_walls(rim: &[P2]) -> Vec<(P2, P2)> {
    const MAX_CHORD_DEV_MM: f64 = 1e-3;
    let mut clean: Vec<P2> = Vec::with_capacity(rim.len());
    for &pt in rim {
        if clean.last().is_none_or(|prev| prev.dist(pt) > 1e-5) {
            clean.push(pt);
        }
    }
    if clean.len() > 1 && clean.first().unwrap().dist(*clean.last().unwrap()) <= 1e-5 {
        clean.pop();
    }
    let m = clean.len();
    if m < 2 {
        return Vec::new();
    }
    // Find a true corner to anchor the closed walk (or index 0 for smooth closed curves).
    let start_idx = (0..m)
        .find(|&i| {
            let prev = clean[(i + m - 1) % m];
            let cur = clean[i];
            let next = clean[(i + 1) % m];
            let l1 = prev.dist(cur);
            let l2 = cur.dist(next);
            if l1 <= 1e-6 || l2 <= 1e-6 {
                return false;
            }
            let dot = ((cur.x - prev.x) * (next.x - cur.x) + (cur.y - prev.y) * (next.y - cur.y)) / (l1 * l2);
            dot <= 0.999
        })
        .unwrap_or(0);

    // Greedy deviation-bounded merge around the closed ring starting from `start_idx`.
    let mut walls: Vec<(P2, P2)> = Vec::new();
    let mut i = 0usize;
    while i < m {
        let a = clean[(start_idx + i) % m];
        let mut end = i + 1;
        while end < m {
            let cand = clean[(start_idx + end + 1) % m];
            // Never collapse the entire closed loop back onto `a`.
            if end + 1 == m && walls.is_empty() {
                break;
            }
            // Check exact max perpendicular distance of EVERY skipped vertex in `(i+1..=end)` to `[a, cand]`.
            let ok = ((i + 1)..=end).all(|mid| {
                point_to_seg_dist_2d(clean[(start_idx + mid) % m], a, cand) <= MAX_CHORD_DEV_MM
            });
            if !ok {
                break;
            }
            end += 1;
            if end >= m {
                break;
            }
        }
        let b = clean[(start_idx + end) % m];
        if a.dist(b) > 1e-5 {
            walls.push((a, b));
        }
        i = end;
    }
    walls
}

/// Helper computing genuinely concave corner vertices of `rim` (after removing duplicate/collinear points).
fn rim_concave_corners(rim: &[P2], is_hole: bool) -> Vec<P2> {
    let ccw = rim_area(rim) > 0.0;
    let mut clean: Vec<P2> = Vec::with_capacity(rim.len());
    for &pt in rim {
        if clean.last().is_none_or(|prev| prev.dist(pt) > 1e-5) {
            clean.push(pt);
        }
    }
    if clean.len() > 1 && clean.first().unwrap().dist(*clean.last().unwrap()) <= 1e-5 {
        clean.pop();
    }
    let cn = clean.len();
    let mut out = Vec::new();
    for i in 0..cn {
        let p_prev = clean[(i + cn - 1) % cn];
        let p_cur = clean[i];
        let p_next = clean[(i + 1) % cn];
        let v1x = p_cur.x - p_prev.x;
        let v1y = p_cur.y - p_prev.y;
        let v2x = p_next.x - p_cur.x;
        let v2y = p_next.y - p_cur.y;
        let l1 = v1x.hypot(v1y);
        let l2 = v2x.hypot(v2y);
        if l1 <= 1e-6 || l2 <= 1e-6 {
            continue;
        }
        let cross = (v1x * v2y - v1y * v2x) / (l1 * l2);
        let dot = (v1x * v2x + v1y * v2y) / (l1 * l2);
        if dot < 0.966 {
            let same_as_winding = if ccw { cross > 0.0 } else { cross < 0.0 };
            if if is_hole { same_as_winding } else { !same_as_winding } {
                out.push(p_cur);
            }
        }
    }
    out
}

pub(crate) fn validate_snapped_rim_on_field_with_fillet(
    field: &crate::cmd::cam_field::Field,
    rim: &[P2],
    is_hole: bool,
    expected_above: f64,
    req_d: f64,
    min_clear: f64,
    cell: f64,
    concave_fillet_r: f64,
) -> bool {
    let n = rim.len();
    if n < 3 {
        return false;
    }
    let ccw = rim_area(rim) > 0.0;
    let mat_sign = match (ccw, is_hole) {
        (true, true) | (false, false) => 1.0_f64,
        (true, false) | (false, true) => -1.0_f64,
    };
    let corner_pad = if concave_fillet_r.is_finite() && concave_fillet_r > 1e-4 {
        concave_fillet_r + cell * 0.55
    } else {
        0.0
    };
    let concave_corners = if corner_pad > 0.0 { rim_concave_corners(rim, is_hole) } else { Vec::new() };
    let probe_off = (cell * 0.75).max(0.15);
    let [cw, ch] = field.cell_size();
    let sample_z = |p: P2| -> Option<f64> {
        let fx = (p.x + field.width * 0.5) / cw;
        let fy = (p.y + field.height * 0.5) / ch;
        if fx < 0.0 || fy < 0.0 {
            return None;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let ci = fx.floor() as usize;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let cj = fy.floor() as usize;
        if ci >= field.nx || cj >= field.ny {
            return None;
        }
        let idx = cj * field.nx + ci;
        if field.material[idx] == 0 {
            Some(-field.stock)
        } else {
            Some(-field.depth[idx])
        }
    };

    let walls = logical_walls(rim);
    if walls.is_empty() {
        return false;
    }
    let mut checked = 0usize;
    let mut step_hits = 0usize;
    let min_drop = (req_d + min_clear).max(0.1);
    for (a, b) in walls {
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        let len = dx.hypot(dy);
        if len <= 1e-6 {
            continue;
        }
        let nx = (dy / len) * mat_sign;
        let ny = (-dx / len) * mat_sign;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let steps = ((len / cell.max(0.25)).ceil() as usize).clamp(1, 512);
        let mut wall_checked = 0usize;
        for k in 0..steps {
            let t = (k as f64 + 0.5) / steps as f64;
            let mid = P2::new(a.x + dx * t, a.y + dy * t);
            if corner_pad > 0.0 && concave_corners.iter().any(|&v| mid.dist(v) <= corner_pad) {
                continue;
            }
            let p_mat = P2::new(mid.x + nx * probe_off, mid.y + ny * probe_off);
            let p_air = P2::new(mid.x - nx * probe_off, mid.y - ny * probe_off);
            let (Some(z_mat), Some(z_air)) = (sample_z(p_mat), sample_z(p_air)) else {
                continue;
            };
            wall_checked += 1;
            checked += 1;
            if z_air > expected_above - min_drop + 0.02 {
                return false;
            }
            if (z_mat - expected_above).abs() <= 0.15 {
                step_hits += 1;
            }
        }
        // R9-P0-05: Never let overlapping corner shadows drop ALL samples on a short logical wall;
        // verify the wall midpoint against standing uncut air-side material!
        if wall_checked == 0 {
            let mid = P2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
            let p_mat = P2::new(mid.x + nx * probe_off, mid.y + ny * probe_off);
            let p_air = P2::new(mid.x - nx * probe_off, mid.y - ny * probe_off);
            let (Some(z_mat), Some(z_air)) = (sample_z(p_mat), sample_z(p_air)) else {
                return false;
            };
            checked += 1;
            if z_air > expected_above - min_drop + 0.02 {
                return false;
            }
            if (z_mat - expected_above).abs() <= 0.15 {
                step_hits += 1;
            }
        }
    }
    checked > 0 && step_hits * 10 >= checked * 8
}

/// Verify that no standing material rises above `expected_above` within `clear_mm` of any edge
/// span of the snapped CAD rim on `field` (sampling along every edge, not just vertices, so
/// mid-span obstructions on long straight walls are always detected).
pub(crate) fn snapped_rim_reachable_on_field(
    field: &crate::cmd::cam_field::Field,
    rim: &[P2],
    expected_above: f64,
    clear_mm: f64,
) -> bool {
    let n = rim.len();
    if n < 2 || !clear_mm.is_finite() || clear_mm <= 0.0 || field.nx == 0 || field.ny == 0 {
        return true;
    }
    let [cw, ch] = field.cell_size();
    let step = cw.min(ch).max(0.25);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let rx = (clear_mm / cw).ceil() as isize;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let ry = (clear_mm / ch).ceil() as isize;
    let r2 = clear_mm * clear_mm;
    let check_point = |p: P2| -> bool {
        #[allow(clippy::cast_possible_truncation)]
        let ci0 = ((p.x + field.width * 0.5) / cw).floor() as isize;
        #[allow(clippy::cast_possible_truncation)]
        let cj0 = ((p.y + field.height * 0.5) / ch).floor() as isize;
        for dj in -ry..=ry {
            let cj = cj0 + dj;
            if cj < 0 || cj >= field.ny as isize {
                continue;
            }
            for di in -rx..=rx {
                let ci = ci0 + di;
                if ci < 0 || ci >= field.nx as isize {
                    continue;
                }
                let [cx, cy] = field.cell_centre(ci as usize, cj as usize);
                if (cx - p.x).powi(2) + (cy - p.y).powi(2) > r2 {
                    continue;
                }
                let idx = (cj as usize) * field.nx + (ci as usize);
                if field.material[idx] != 0 && -field.depth[idx] > expected_above + 0.05 {
                    return false;
                }
            }
        }
        true
    };
    for i in 0..n {
        let a = rim[i];
        let b = rim[(i + 1) % n];
        let len = a.dist(b);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let steps = ((len / step).ceil() as usize).clamp(1, 512);
        for k in 0..steps {
            let t = (k as f64 + 0.5) / (steps as f64);
            if !check_point(P2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)) {
                return false;
            }
        }
    }
    true
}

/// Effective cutting radius of `tool` at height `dz >= 0` above its tip, mm.
fn tool_radius_at_height(tool: &cam_core::Tool, dz: f64) -> f64 {
    let r = tool.radius();
    if !r.is_finite() || r <= 0.0 || dz < 0.0 {
        return 0.0;
    }
    match tool.kind {
        cam_core::ToolType::Ball | cam_core::ToolType::Lollipop => {
            if dz >= r {
                r
            } else {
                let y = r - dz;
                (r * r - y * y).max(0.0).sqrt()
            }
        }
        cam_core::ToolType::Bull => {
            let cr = tool.corner_radius.unwrap_or(0.0).clamp(0.0, r);
            if cr <= 1e-6 || dz >= cr {
                r
            } else {
                let y = cr - dz;
                (r - cr) + (cr * cr - y * y).max(0.0).sqrt()
            }
        }
        cam_core::ToolType::Cone => {
            let tip_r = tool.tip_diameter.max(0.0) * 0.5;
            let half_rad = tool.tip_angle.unwrap_or(90.0).clamp(1.0, 179.0).to_radians() * 0.5;
            (tip_r + dz * half_rad.tan()).min(r)
        }
        _ => r,
    }
}

/// Closest XY distance and interpolated Z from `pt` to a cutting segment (exact for both linear
/// `Feed` and circular `Arc`, including vertical drill plunges).
pub(crate) fn point_to_cut_seg_dist_and_z(pt: P2, from: [f64; 3], seg: &cam_core::model::Segment) -> Option<(f64, f64)> {
    match seg {
        cam_core::model::Segment::Rapid { .. } => None,
        cam_core::model::Segment::Feed { to, .. } => {
            let vx = to[0] - from[0];
            let vy = to[1] - from[1];
            let len2 = vx * vx + vy * vy;
            if len2 <= 1e-12 {
                // Vertical plunge (e.g. drill): point is at `(from[0], from[1])`, depth reaches `min(z)`.
                let d = pt.dist(P2::new(from[0], from[1]));
                Some((d, from[2].min(to[2])))
            } else {
                let t = (((pt.x - from[0]) * vx + (pt.y - from[1]) * vy) / len2).clamp(0.0, 1.0);
                let cx = from[0] + vx * t;
                let cy = from[1] + vy * t;
                let cz = from[2] + (to[2] - from[2]) * t;
                Some((pt.dist(P2::new(cx, cy)), cz))
            }
        }
        cam_core::model::Segment::Arc { to, arc, .. } => {
            let center = arc.center;
            let cw = arc.clockwise;
            let r = (from[0] - center[0]).hypot(from[1] - center[1]);
            if !r.is_finite() || r <= 1e-6 {
                return None;
            }
            let tau = std::f64::consts::TAU;
            let a0 = (from[1] - center[1]).atan2(from[0] - center[0]);
            let a1 = (to[1] - center[1]).atan2(to[0] - center[0]);
            let chord = (to[0] - from[0]).hypot(to[1] - from[1]);
            let da = if chord <= 1e-5 {
                if cw { -tau } else { tau }
            } else if cw {
                let mut d = (a1 - a0).rem_euclid(tau) - tau;
                if d.abs() <= 1e-9 {
                    d = -tau;
                }
                d
            } else {
                let mut d = (a1 - a0).rem_euclid(tau);
                if d.abs() <= 1e-9 {
                    d = tau;
                }
                d
            };
            let ap = (pt.y - center[1]).atan2(pt.x - center[0]);
            let rel = if cw {
                let mut r_ang = (a0 - ap).rem_euclid(tau);
                if r_ang > tau - 1e-9 {
                    r_ang = 0.0;
                }
                r_ang
            } else {
                let mut r_ang = (ap - a0).rem_euclid(tau);
                if r_ang > tau - 1e-9 {
                    r_ang = 0.0;
                }
                r_ang
            };
            let sweep_abs = da.abs();
            if rel <= sweep_abs + 1e-6 {
                let t = (rel / sweep_abs.max(1e-9)).clamp(0.0, 1.0);
                let dp = ((pt.x - center[0]).hypot(pt.y - center[1]) - r).abs();
                let cz = from[2] + (to[2] - from[2]) * t;
                Some((dp, cz))
            } else {
                let d0 = pt.dist(P2::new(from[0], from[1]));
                let d1 = pt.dist(P2::new(to[0], to[1]));
                if d0 <= d1 { Some((d0, from[2])) } else { Some((d1, to[2])) }
            }
        }
    }
}

/// R7-P0-06: Continuous, arc-aware, Z-aware, tool-profile-aware swept-cutter verification for CAD
/// rim snapping. Rejects ANY individual unsupported wall or sub-span (including a single 0.20 mm
/// standing allowance wall on an otherwise finished 4-sided pocket!).
#[cfg(test)]
pub(crate) fn snapped_rim_swept_by_prior_ops(
    job: &CamJob,
    setup: u8,
    rim: &[P2],
    is_hole: bool,
    expected_above: f64,
    min_drop: f64,
    cell: f64,
) -> bool {
    snapped_rim_swept_by_prior_ops_checked(job, setup, rim, is_hole, expected_above, min_drop, cell, true)
}

pub(crate) fn snapped_rim_swept_by_prior_ops_checked(
    job: &CamJob,
    setup: u8,
    rim: &[P2],
    is_hole: bool,
    expected_above: f64,
    min_drop: f64,
    cell: f64,
    allow_corner_fillet: bool,
) -> bool {
    snapped_rim_swept_by_prior_ops_tol(None, job, setup, rim, is_hole, expected_above, min_drop, cell, allow_corner_fillet, 0.08)
}

fn support_index(
    job: &CamJob,
    setup: u8,
    expected_above: f64,
    cut_z_limit: f64,
    max_gap: f64,
    bounds: Option<cam_core::geom::Bounds>,
) -> Option<SupportIndex> {
    let mut prior_sweeps: Vec<(&cam_core::Tool, Option<f64>, Vec<([f64; 3], cam_core::model::Segment)>)> = Vec::new();
    for prev_op in &job.operations {
        if matches!(prev_op.kind, cam_core::model::OpType::Deburr) {
            continue;
        }
        let prev_spec = job.setup.operations.iter().find(|s| s.id == prev_op.id);
        let prev_setup = prev_spec.map_or(0, |s| s.setup);
        let Some(xform) = sweep_transform_into_setup(job, prev_setup, setup) else {
            continue;
        };
        let tool_slot = job
            .placement
            .get(&prev_op.id)
            .map(|p| p.tool)
            .or_else(|| prev_spec.and_then(|s| s.tool));
        let Some(jt) = job.tool_for(tool_slot) else { continue };
        let r = jt.tool.radius();
        if !r.is_finite() || r <= 1e-4 {
            continue;
        }
        let is_non_flat = !matches!(jt.tool.kind, cam_core::ToolType::Flat);
        let Ok(segs) = collect_transformed_cut_segs(&prev_op.segments, xform, expected_above, cut_z_limit, is_non_flat) else {
            return None;
        };
        if !segs.is_empty() {
            let opposing_span = match xform {
                SweepXform::Same => None,
                SweepXform::Opposing { opposing_span, .. } => Some(opposing_span),
            };
            prior_sweeps.push((&jt.tool, opposing_span, segs));
        }
    }
    // R8-P0-05: Never bypass swept-cutter verification unconditionally on `setup > 0`; if no
    // same-setup operation cut this rim, retain the independently validated measured live rim.
    if prior_sweeps.is_empty() {
        return None;
    }
    let segment_count: usize = prior_sweeps.iter().map(|(_, _, segs)| segs.len()).sum();
    let tie_guard = 2e-6 * (segment_count as f64 + 1.0);
    let search_gap = max_gap.max(0.35) + tie_guard;
    Some(std::rc::Rc::new(
        prior_sweeps
            .into_iter()
            .map(|(tool, span, segs)| {
                (
                    tool.clone(),
                    span,
                    RimCutIndex::new_bounded(segs, tool.radius() + search_gap, bounds),
                )
            })
            .collect(),
    ))
}

fn rim_support(
    cache: Option<&RimCache>,
    job: &CamJob,
    setup: u8,
    rim: &[P2],
    expected_above: f64,
    min_drop: f64,
    max_gap: f64,
) -> Option<(impl Fn(P2) -> (f64, Option<f64>) + use<>, f64)> {
    let eval_z = expected_above - min_drop.max(0.08);
    let cut_z_limit = eval_z + 0.05;
    let rim_qb = cam_core::geom::Bounds::from_points(rim);
    let key = [expected_above, cut_z_limit, max_gap].map(f64::to_bits);
    let hit = cache.and_then(|c| c.support.borrow().get(&key).cloned());
    let prior_sweeps = if let Some(hit) = hit {
        hit
    } else {
        let indices = support_index(
            job,
            setup,
            expected_above,
            cut_z_limit,
            max_gap,
            if cache.is_some() { None } else { rim_qb },
        )?;
        if let Some(c) = cache {
            let mut entries = c.support.borrow_mut();
            if entries.len() >= 4 {
                entries.clear();
            }
            entries.insert(key, indices.clone());
        }
        indices
    };
    let has_profile_taper = prior_sweeps.iter().any(|(t, _, _)| !matches!(t.kind, cam_core::ToolType::Flat));
    let lip_scale = if has_profile_taper { 2.0 } else { 1.0 };
    let sample_best_gap_and_r = move |pt: P2| -> (f64, Option<f64>) {
        let mut best_gap = f64::INFINITY;
        let mut best_r: Option<f64> = None;
        for (tool, opposing_span, segs) in prior_sweeps.iter() {
            let is_non_flat = !matches!(tool.kind, cam_core::ToolType::Flat);
            for (from, seg) in segs.near_in(pt, rim_qb) {
                let Some((d_xy, z_at)) = point_to_cut_seg_dist_and_z(pt, *from, seg) else {
                    continue;
                };
                let to = seg.to();
                // For sloping non-flat segments (already Z-subdivided to <= 0.10 mm bands), use
                // the segment's shallowest Z so `eff_r` is constant on the piece, strictly
                // conservative, and strictly 1-Lipschitz (R14-P0-01)!
                let z_eval = if is_non_flat && (from[2] - to[2]).abs() > 1e-4 && (to[0] - from[0]).hypot(to[1] - from[1]) > 1e-6 {
                    from[2].max(to[2])
                } else {
                    z_at
                };
                let eff_r = match *opposing_span {
                    None => {
                        if z_eval > cut_z_limit + 1e-6 {
                            continue;
                        }
                        tool_radius_at_height(tool, (eval_z - z_eval).max(0.0))
                    }
                    Some(span) => {
                        // R15-P0-05: Reject any opposing sweep that never physically broke through
                        // the target face (`breakthrough = -z_eval - (span + expected_above)`).
                        let breakthrough = -z_eval - (span + expected_above);
                        if breakthrough < -1e-4 {
                            continue;
                        }
                        let dz = breakthrough.max(0.0);
                        tool_radius_at_height(tool, dz)
                    }
                };
                if eff_r <= 1e-5 {
                    continue;
                }
                let gap = (d_xy - eff_r).max(0.0);
                if gap < best_gap - 1e-6 || ((gap - best_gap).abs() <= 1e-6 && best_r.is_none_or(|br| eff_r < br)) {
                    best_gap = gap;
                    best_r = Some(eff_r);
                }
            }
        }
        (best_gap, best_r)
    };

    Some((sample_best_gap_and_r, lip_scale))
}

// Certify continuous sub-segment `[p0, p1]` has `gap(x) <= eff_max_gap` for ALL `x in [p0, p1]`.
fn certified_span(
    sample_best_gap_and_r: &impl Fn(P2) -> (f64, Option<f64>),
    lip_scale: f64,
    eff_max_gap: f64,
    p0: P2,
    p1: P2,
    eval_count: &mut usize,
) -> bool {
    let (g0, _) = sample_best_gap_and_r(p0);
    *eval_count += 1;
    if g0 > eff_max_gap {
        return false;
    }
    let (g1, _) = sample_best_gap_and_r(p1);
    *eval_count += 1;
    if g1 > eff_max_gap {
        return false;
    }
    let mut stack: Vec<(P2, P2, u8)> = Vec::with_capacity(64);
    stack.push((p0, p1, 0));
    let mut iters = 0usize;
    while let Some((u, v, depth)) = stack.pop() {
        iters += 1;
        if iters > 8192 {
            return false;
        }
        let h = 0.5 * u.dist(v);
        let mid = P2::new((u.x + v.x) * 0.5, (u.y + v.y) * 0.5);
        let (gm, _) = sample_best_gap_and_r(mid);
        *eval_count += 1;
        if gm > eff_max_gap {
            return false;
        }
        if gm + h * lip_scale <= eff_max_gap {
            continue;
        }
        if depth >= 16 || h <= 1e-4 {
            // Fail closed if continuous certification could not prove `gap <= max_gap`.
            return false;
        }
        stack.push((mid, v, depth + 1));
        stack.push((u, mid, depth + 1));
    }
    true
}

// Traverse both boundaries with the material on the left. The inside of a C-shaped
// face can correspond to a pocket even though the parent itself is an outer loop.
fn material_left(rim: &[P2], hole: bool) -> Vec<P2> {
    let mut pts = rim.to_vec();
    if (rim_area(rim) > 0.0) == hole {
        pts.reverse();
    }
    pts
}

fn rim_pairs(rim: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    rim.iter().copied().zip(rim.iter().copied().cycle().skip(1))
}

// Staircase edges may be 45 degrees off the wall. This is only an identity
// test. Physical contact is always proved separately on the CAD coordinates.
fn corresponds(p: P2, dir: P2, other: &[P2], tol: f64) -> bool {
    rim_pairs(other).any(|(a, b)| point_to_seg_dist_2d(p, a, b) <= tol && dir.dot((b - a).unit()) >= 0.5)
}

// Length weighted in both directions. Exclude the long unmatched return round
// the back of a C, but count short missing notches as skipped boundary.
fn matched_lengths(src: &[P2], dst: &[P2], tol: f64, budget: &mut usize) -> Option<(f64, f64)> {
    let (mut total, mut matched, mut gap, mut longest, mut first) = (0., 0., 0_f64, 0_f64, None);
    for (a, b) in rim_pairs(src) {
        let len = a.dist(b);
        let n = (len / 0.1).ceil() as usize;
        *budget = budget.checked_sub(n.checked_mul(dst.len())?)?;
        for k in 0..n {
            let ds = len / n as f64;
            total += ds;
            if corresponds(a.lerp(b, (k as f64 + 0.5) / n as f64), (b - a).unit(), dst, tol) {
                matched += ds;
                first.get_or_insert(gap);
                longest = longest.max(gap);
                gap = 0.;
            } else {
                gap += ds;
            }
        }
    }
    longest = longest.max(gap + first.unwrap_or(0.));
    Some((matched, if longest > 2.0 { total - longest } else { total }))
}

struct CadRun {
    rim: Vec<P2>,
    hole: bool,
    length: f64,
}

fn matching_cad_run<'a>(measured: &[P2], sources: impl Iterator<Item = (&'a [P2], bool)>, tol: f64) -> std::result::Result<Option<CadRun>, ()> {
    let mut budget = 20_000_000;
    let mut found: Option<CadRun> = None;
    for (src, hole) in sources {
        if src.len() < 3 {
            continue;
        }
        if src.len() > budget {
            return Err(());
        }
        let rim = material_left(src, hole);
        let (back, _) = matched_lengths(measured, &rim, tol, &mut budget).ok_or(())?;
        if back < rim_length(measured) * 0.60 {
            continue;
        }
        let (forward, length) = matched_lengths(&rim, measured, tol, &mut budget).ok_or(())?;
        if forward < length * 0.75 || forward < 2.0 {
            continue;
        }
        if let Some(old) = &found {
            // Only identical cyclic walks (including the named job face
            // returned again by the setup resolver) describe one source.
            if old.hole != hole
                || old.rim.len() != rim.len()
                || !old
                    .rim
                    .iter()
                    .position(|p| p.dist(rim[0]) < 1e-6)
                    .is_some_and(|start| old.rim.iter().cycle().skip(start).zip(&rim).all(|(a, b)| a.dist(*b) < 1e-6))
            {
                return Err(());
            }
        } else {
            found = Some(CadRun { rim, hole, length });
        }
    }
    Ok(found)
}

// Smooth offset joins intersect the two parallel supporting lines. Pair every
// vertex with its original contact, so an arc never jumps to another branch.
// A sharp vertex ends the local wall and never gets a connecting corner fan.
fn cad_chord(rim: &[P2], i: usize, offset: f64) -> (P2, P2) {
    let n = rim.len();
    let a = rim[i];
    let b = rim[(i + 1) % n];
    let normal = -(b - a).unit().perp();
    let join = |other: P2| {
        let dot = normal.dot(other);
        if dot >= 0.995 { (normal + other) * (offset / (1. + dot)) } else { normal * offset }
    };
    (a + join(-(a - rim[(i + n - 1) % n]).unit().perp()), b + join(-(rim[(i + 2) % n] - b).unit().perp()))
}

// Ignore only adjacent, smoothly continuing facets of this same wall.
// The first sharp return or reversal and all nonlocal segments stay obstacles.
fn cad_wall_clear(rim: &[P2], i: usize, p: P2, reach: f64) -> bool {
    let n = rim.len();
    let dir = |j: usize| (rim[(j + 1) % n] - rim[j]).unit();
    let local = |step: usize| {
        let mut j = i;
        for count in 1..n {
            let k = (j + step) % n;
            if dir(j).dot(dir(k)) < 0.995 || dir(i).dot(dir(k)) < 0.90 {
                return count - 1;
            }
            j = k;
        }
        n - 1
    };
    let before = local(n - 1);
    let after = local(1);
    (after + 1..n - before).all(|d| {
        let j = (i + d) % n;
        point_to_seg_dist_2d(p, rim[j], rim[(j + 1) % n]) >= reach
    })
}

#[allow(clippy::too_many_arguments)]
fn trim_cad_backed_rim(
    cache: Option<&RimCache>,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    e: &crate::cmd::cam_edges::CutEdge,
    tool: &cam_core::Tool,
    stock: &StockModel,
    width: f64,
    clearance: f64,
    measured: &[P2],
    cad: CadRun,
    tol: f64,
) -> Option<TrimmedRim> {
    const SUPPORT_MM: f64 = 0.08;
    let rim = &cad.rim;
    let prepared = cam_core::ops::deburr::offset_rims_for(tool, width, None, None, rim, cad.hole);
    let [(_, depth, air_drop)] = prepared.as_slice() else { return None };
    let margin = tool.half_width_at(*depth)? + clearance;
    let offset = if tool.is_cone() { (margin - clearance - width * 0.5).max(0.) } else { 0. };
    let z = e.above - depth;
    if e.min_wall_mm < depth + clearance || z - clearance < e.max_floor_z {
        return None;
    }
    let (gap, scale) = rim_support(cache, job, spec.setup, rim, e.above, (depth + clearance).max(0.1), SUPPORT_MM)?;
    let tabs = prior_tab_keepouts(job, spec);
    let parent = Region::new(vec![rim.clone()]);
    let mut clear = span_clearance(stock, tool, &tabs, e.above, z, clearance, Some((&parent, cad.hole)));
    let mut runs = Vec::new();
    let mut run = Vec::<(P2, P2)>::new();
    let mut budget = 20_000_000usize / (rim.len() + measured.len());
    let mut evaluated = 0;
    for (i, (l, r)) in rim_pairs(rim).enumerate() {
        let (a, b) = cad_chord(rim, i, offset);
        // A reversed offset indicates a local cusp. Never shortcut it.
        if (b - a).dot(r - l) <= 0.0 {
            if !run.is_empty() {
                runs.push(std::mem::take(&mut run));
            }
            continue;
        }
        let n = (a.dist(b).max(l.dist(r)) / 0.05).ceil() as usize;
        budget = budget.checked_sub(n)?;
        let dir = (r - l).unit();
        for k in 0..n {
            let pair = |j: usize| (a.lerp(b, j as f64 / n as f64), l.lerp(r, j as f64 / n as f64));
            let (u, s) = pair(k);
            let (v, t) = pair(k + 1);
            let mid = u.lerp(v, 0.5);
            let q = s.lerp(t, 0.5);
            let h = u.dist(v) * 0.5;
            let backing = q + dir.perp() * SUPPORT_MM;
            let ok = (v - u).dot(dir) > 1e-9
                && corresponds(q, dir, measured, tol)
                && cad_wall_clear(rim, i, mid, margin + h)
                && certified_span(&gap, scale, SUPPORT_MM, s, t, &mut evaluated)
                // A sweep deep inside a void also has zero gap.
                && stock.cad_backing_at(backing, -e.above)
                && clear(mid, h, q, -dir.perp());
            if evaluated > 2_000_000 {
                return None;
            }
            if run.last().is_some_and(|(prev, contact)| !ok || prev.dist(u) > 1e-7 || contact.dist(s) > 1e-7) {
                runs.push(std::mem::take(&mut run));
            }
            if ok {
                if run.is_empty() {
                    run.push((u, s));
                }
                run.push((v, t));
            }
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    let (paths, coverage) = trim_runs(runs, margin);
    if paths.is_empty() {
        return None;
    }
    Some(TrimmedRim { coverage, cad: Some(cad), motion: cam_core::ops::deburr::OpenSpans { depth: *depth, air_drop: *air_drop, paths } })
}

/// A closed edge retains its identity. Only these open portions of the arris
/// are intended to receive a bevel. Centre paths are consumed by cam-core.
struct TrimmedRim {
    cad: Option<CadRun>,
    coverage: Vec<Vec<P2>>,
    motion: cam_core::ops::deburr::OpenSpans,
}

#[allow(clippy::too_many_arguments)]
fn trim_measured_rim(
    cache: Option<&RimCache>,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    e: &crate::cmd::cam_edges::CutEdge,
    tool: &cam_core::Tool,
    stock: &StockModel,
    width: f64,
    clearance: f64,
    hole: bool,
) -> Option<TrimmedRim> {
    use cam_core::ops::deburr::{OpenSpans, offset_rims_for};
    let prepared = offset_rims_for(tool, width, None, None, &e.rim, hole);
    // A topology change cannot be resolved by dropping a whole offset lobe.
    let [(path, depth, air_drop)] = prepared.as_slice() else { return None };
    let radius = tool.half_width_at(*depth).unwrap_or(tool.radius());
    let offset = if tool.is_cone() { (radius - width * 0.5).max(0.0) } else { 0.0 };
    let margin = radius + clearance;
    let z = e.above - depth;
    let (gap, scale) = rim_support(cache, job, spec.setup, &e.rim, e.above, (depth + clearance).max(0.1), 0.08)?;
    let tabs = prior_tab_keepouts(job, spec);
    let mut clear = span_clearance(stock, tool, &tabs, e.above, z, clearance, None);
    // Walk the actual offset polygon. Project short chords back onto their
    // source wall, rejecting corner fans or shortcuts with no unique contact.
    let rim = &e.rim;
    let mut runs = Vec::<Vec<(P2, P2)>>::new();
    let mut run = Vec::<(P2, P2)>::new();
    // Fail closed on excessive subdivision or projection work.
    let mut budget = 200_000usize.min(20_000_000 / rim.len().max(1));
    let mut evaluated = 0;
    for (&a, &b) in path.iter().zip(path.iter().cycle().skip(1)) {
        let steps = (a.dist(b) / 0.05).ceil() as usize;
        budget = budget.checked_sub(steps)?;
        for k in 0..steps {
            let u = a.lerp(b, k as f64 / steps as f64);
            let v = a.lerp(b, (k + 1) as f64 / steps as f64);
            let mid = u.lerp(v, 0.5);
            let h = u.dist(v) * 0.5;
            let mut project = || {
                let (&w, &t) = rim
                    .iter()
                    .zip(rim.iter().cycle().skip(1))
                    .min_by(|(a, b), (c, d)| point_to_seg_dist_2d(mid, **a, **b).total_cmp(&point_to_seg_dist_2d(mid, **c, **d)))?;
                let len = w.dist(t);
                if len <= 1e-6 {
                    return None;
                }
                let foot = |p: P2| {
                    let f = ((p.x - w.x) * (t.x - w.x) + (p.y - w.y) * (t.y - w.y)) / (len * len);
                    let q = w.lerp(t, f.clamp(0.0, 1.0));
                    ((p.dist(q) - offset).abs() <= 0.002 && (0.0..=1.0).contains(&f)).then_some(q)
                };
                let l = foot(u)?;
                let r = foot(v)?;
                let contact = l.lerp(r, 0.5);
                // Core winds the path with material left and air right.
                let air = P2::new(v.y - u.y, u.x - v.x);
                if !certified_span(&gap, scale, 0.08, l, r, &mut evaluated) || !clear(mid, h, contact, air) {
                    return None;
                }
                // A nearby return wall may stand at the same Z as the
                // intended crest. Keep the whole tool away from it.
                for (&c, &d) in rim.iter().zip(rim.iter().cycle().skip(1)) {
                    if point_to_seg_dist_2d(contact, c, d) > 0.01 && point_to_seg_dist_2d(mid, c, d) < margin + h {
                        return None;
                    }
                }
                Some((l, r))
            };
            let projected = project();
            if evaluated > 2_000_000 {
                return None;
            }
            if !run.is_empty() && !projected.is_some_and(|(l, _)| run.last().is_some_and(|(p, q)| p.dist(u) < 1e-6 && q.dist(l) < 1e-6)) {
                runs.push(std::mem::take(&mut run));
            }
            if let Some((l, r)) = projected {
                if run.is_empty() {
                    run.push((u, l));
                }
                // Coalesce only exactly collinear certified moves. Preserve
                // every turn in both the centre path and the verification rim.
                if let [.., (a, b), (c, d)] = run.as_slice()
                    && point_to_seg_dist_2d(*c, *a, v) < 1e-10
                    && point_to_seg_dist_2d(*d, *b, r) < 1e-10
                {
                    run.pop();
                }
                run.push((v, r));
            }
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    let (paths, coverage) = trim_runs(runs, margin);
    if paths.is_empty() {
        return None;
    }
    Some(TrimmedRim { cad: None, coverage, motion: OpenSpans { depth: *depth, air_drop: *air_drop, paths } })
}

fn span_clearance<'a>(
    stock: &'a StockModel,
    tool: &'a cam_core::Tool,
    tabs: &'a [cam_core::ops::deburr::TabKeepout],
    above: f64,
    z: f64,
    clearance: f64,
    cad: Option<(&'a Region, bool)>,
) -> impl FnMut(P2, f64, P2, P2) -> bool + 'a {
    use cam_core::ops::deburr::point_blocked_by_tab;
    let field = stock.field();
    // All chords on this rim share the same tip depth. Prove a partial cell
    // empty from the analytical cuts at most once per rim.
    let mut occupied = std::collections::HashMap::new();
    let [cw, ch] = field.cell_size();
    let half_cell = cw.hypot(ch) * 0.5;
    move |p: P2, h: f64, contact: P2, air: P2| {
        // Enclose the entire chord in the midpoint test. Higher obstacles
        // meet a wider part of the tool than the bevel itself.
        if point_blocked_by_tab(p, z, tool, tabs, clearance.max(0.15) + h) {
            return false;
        }
        let r = tool.radius() + clearance + half_cell + h;
        let x = p.x + field.width * 0.5;
        let y = p.y + field.height * 0.5;
        for j in ((y - r) / ch).max(0.0) as usize..(((y + r) / ch).ceil() as usize).min(field.ny) {
            for i in ((x - r) / cw).max(0.0) as usize..(((x + r) / cw).ceil() as usize).min(field.nx) {
                let idx = j * field.nx + i;
                let top = -stock.conservative_depth_at_cell(idx);
                if top + clearance < z {
                    continue;
                }
                let q = P2::new((i as f64 + 0.5) * cw - field.width * 0.5, (j as f64 + 0.5) * ch - field.height * 0.5);
                let reach = tool.half_width_at((top - z).max(0.0)).unwrap_or(tool.radius());
                if q.dist(p) > reach + clearance + h + half_cell {
                    continue;
                }
                // Allow the intended crest on the material side only. The
                // parent wall and the prior sweep bound the sub-cell cut.
                let behind = (q.x - contact.x) * air.x + (q.y - contact.y) * air.y;
                if let Some((parent, hole)) = cad {
                    if *occupied.entry(idx).or_insert_with(|| !stock.cad_air_clear(idx, parent, hole, -above, clearance-z)) {
                        return false;
                    }
                } else if top > above + 1e-5 || behind > 1e-6 {
                    if field.non_disc_intervals.contains_key(&idx) {
                        // Centre hits alone can hide a standing web between two traces.
                        // Credit only swept regions proven to cover the whole cell.
                        if *occupied.entry(idx).or_insert_with(|| {
                            let cell = Region::rect(cam_core::geom::Bounds::new(
                                P2::new(q.x - cw * 0.5, q.y - ch * 0.5),
                                P2::new(q.x + cw * 0.5, q.y + ch * 0.5),
                            ));
                            stock.has_material_in_depth_range(&cell, 0.0, clearance - z)
                        }) {
                            return false;
                        }
                    } else if stock.remaining_at_cell(idx) > 1e-6 {
                        return false;
                    }
                }
            }
        }
        true
    }
}

fn trim_runs(mut runs: Vec<Vec<(P2, P2)>>, margin: f64) -> (Vec<Vec<P2>>, Vec<Vec<P2>>) {
    if runs.len() > 1
        && let (Some((a, b)), Some((c, d))) = (runs.first().and_then(|s| s.first()), runs.last().and_then(|s| s.last()))
        && a.dist(*c) < 1e-6
        && b.dist(*d) < 1e-6
        && let Some(mut tail) = runs.pop()
    {
        tail.pop();
        tail.append(&mut runs[0]);
        runs[0] = tail;
    }
    let mut paths = Vec::new();
    let mut coverage = Vec::new();
    for run in runs {
        let len: f64 = run.windows(2).map(|p| p[0].0.dist(p[1].0)).sum();
        if len < 2.0 + 2.0 * margin {
            continue;
        }
        let mut at = 0.0;
        let mut path = Vec::new();
        let mut rim = Vec::new();
        for pair in run.windows(2) {
            let [(a, b), (c, d)] = pair else { continue };
            let ds = a.dist(*c);
            let lo = (margin - at).max(0.0);
            let hi = (len - margin - at).min(ds);
            if hi > lo {
                if path.is_empty() {
                    path.push(a.lerp(*c, lo / ds));
                    rim.push(b.lerp(*d, lo / ds));
                }
                path.push(a.lerp(*c, hi / ds));
                rim.push(b.lerp(*d, hi / ds));
            }
            at += ds;
        }
        if rim.windows(2).map(|p| p[0].dist(p[1])).sum::<f64>() >= 2.0 {
            paths.push(path);
            coverage.push(rim);
        }
    }
    (paths, coverage)
}

fn snapped_rim_swept_by_prior_ops_tol(
    cache: Option<&RimCache>,
    job: &CamJob,
    setup: u8,
    rim: &[P2],
    is_hole: bool,
    expected_above: f64,
    min_drop: f64,
    cell: f64,
    allow_corner_fillet: bool,
    max_gap: f64,
) -> bool {
    let n = rim.len();
    if n < 3 {
        return false;
    }
    let Some((sample_best_gap_and_r, lip_scale)) = rim_support(cache, job, setup, rim, expected_above, min_drop, max_gap) else {
        return false;
    };
    // Identify genuinely concave corners (after skipping duplicate/collinear B-Rep vertices)
    // where a cylindrical cutter physically leaves a corner fillet of radius `local_r`.
    let ccw = rim_area(rim) > 0.0;
    let mut clean: Vec<P2> = Vec::with_capacity(n);
    for &pt in rim {
        if clean.last().is_none_or(|prev| prev.dist(pt) > 1e-5) {
            clean.push(pt);
        }
    }
    if clean.len() > 1 && clean.first().unwrap().dist(*clean.last().unwrap()) <= 1e-5 {
        clean.pop();
    }
    let cn = clean.len();
    let mut concave_corners: Vec<P2> = Vec::new();
    for i in 0..cn {
        let p_prev = clean[(i + cn - 1) % cn];
        let p_cur = clean[i];
        let p_next = clean[(i + 1) % cn];
        let v1x = p_cur.x - p_prev.x;
        let v1y = p_cur.y - p_prev.y;
        let v2x = p_next.x - p_cur.x;
        let v2y = p_next.y - p_cur.y;
        let l1 = v1x.hypot(v1y);
        let l2 = v2x.hypot(v2y);
        if l1 <= 1e-6 || l2 <= 1e-6 {
            continue;
        }
        let cross = (v1x * v2y - v1y * v2x) / (l1 * l2);
        let dot = (v1x * v2x + v1y * v2y) / (l1 * l2);
        if dot < 0.966 {
            let same_as_winding = if ccw { cross > 0.0 } else { cross < 0.0 };
            if if is_hole { same_as_winding } else { !same_as_winding } {
                concave_corners.push(p_cur);
            }
        }
    }

    // R8-P0-05: Compute local wall-producing cutter radius per edge (smallest tool that actually
    // cuts near the rim), NEVER using a global max radius from an unrelated distant cutter!
    // Determine the local finishing cutter radius for this rim from edge midpoints that actually
    // contact a prior cut (preferring the smallest local wall-producing cutter).
    let mut local_rim_r: Option<f64> = None;
    for i in 0..n {
        let a = rim[i];
        let b = rim[(i + 1) % n];
        if a.dist(b) <= 1e-5 {
            continue;
        }
        let mid = P2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
        let (gap, r_opt) = sample_best_gap_and_r(mid);
        if gap <= 0.35
            && let Some(r) = r_opt
        {
            local_rim_r = Some(local_rim_r.map_or(r, |cur| cur.min(r)));
        }
    }
    let Some(local_r) = local_rim_r else {
        return false;
    };

    let _ = cell;
    // R11-P0-04: Certified adaptive continuous subdivision using the 1-Lipschitz property of
    // Euclidean distance to swept cutter segments (`gap(x) <= gap(mid) + half_len` for constant-
    // radius cutters; conservative `2.0 * half_len` bound if any tapered/ball cutter is present).
    // Checks segment endpoints explicitly and fails closed if the subdivision budget is exhausted!
    // R12-P1-06: When `!allow_corner_fillet`, certify EVERY original cleaned segment verbatim with
    // ZERO geometric simplification! When `allow_corner_fillet`, use deviation-bounded `logical_walls`
    // (`<= 1e-3 mm`) and deduct the 1e-3 mm chord bound from `eff_max_gap`.
    let (walls, eff_max_gap): (Vec<(P2, P2)>, f64) = if allow_corner_fillet {
        (logical_walls(rim), (max_gap - 1e-3).max(0.0))
    } else {
        let segs: Vec<(P2, P2)> = (0..cn)
            .map(|i| (clean[i], clean[(i + 1) % cn]))
            .filter(|&(a, b)| a.dist(b) > 1e-5)
            .collect();
        (segs, max_gap)
    };
    if walls.is_empty() {
        return false;
    }
    let corner_pad = if allow_corner_fillet { local_r * 1.05 } else { 0.0 };
    let mut evaluated = 0usize;

    for (a, b) in walls {
        let len = a.dist(b);
        if len <= 1e-5 {
            continue;
        }
        // Clip out concave corner fillet shadows (only when `allow_corner_fillet` is true).
        let (s0, s1) = if corner_pad > 0.0 {
            let start_clip = if concave_corners.iter().any(|&v| a.dist(v) <= 1e-3) { corner_pad } else { 0.0 };
            let end_clip = if concave_corners.iter().any(|&v| b.dist(v) <= 1e-3) { len - corner_pad } else { len };
            (start_clip, end_clip)
        } else {
            (0.0, len)
        };
        if s1 <= s0 + 1e-4 {
            // Overlapping concave corners: verify wall midpoint explicitly (R9-P0-05).
            let mid = P2::new((a.x + b.x) * 0.5, (a.y + b.y) * 0.5);
            let (gm, _) = sample_best_gap_and_r(mid);
            evaluated += 1;
            if gm > max_gap {
                return false;
            }
            continue;
        }
        let t0 = s0 / len;
        let t1 = s1 / len;
        let p0 = P2::new(a.x + (b.x - a.x) * t0, a.y + (b.y - a.y) * t0);
        let p1 = P2::new(a.x + (b.x - a.x) * t1, a.y + (b.y - a.y) * t1);
        if !certified_span(&sample_best_gap_and_r, lip_scale, eff_max_gap, p0, p1, &mut evaluated) {
            return false;
        }
    }
    evaluated > 0
}

/// R10-P0-03: Validate the ACTUAL reconstructed filleted loop(s) that will enter `cam_core::ops::deburr`
/// against prior swept cutter geometry with ZERO blind corner-shadow exclusions (`corner_pad = 0.0`).
/// Catches diagonally shortcut / under-swept corner fillets even when the coarse planning raster
/// matches the nominal rectangle identically!
pub(crate) fn filleted_rim_swept_by_prior_ops(
    job: &CamJob,
    setup: u8,
    rim: &[P2],
    is_hole: bool,
    prior_r: Option<f64>,
    expected_above: f64,
    min_drop: f64,
    cell: f64,
) -> bool {
    filleted_swept_cached(None, job, setup, rim, is_hole, prior_r, expected_above, min_drop, cell)
}

fn filleted_swept_cached(
    cache: Option<&RimCache>,
    job: &CamJob,
    setup: u8,
    rim: &[P2],
    is_hole: bool,
    prior_r: Option<f64>,
    expected_above: f64,
    min_drop: f64,
    cell: f64,
) -> bool {
    let (filleted_loops, collapsed) = cam_core::ops::deburr::filleted_rims_checked(rim, is_hole, prior_r);
    if collapsed || filleted_loops.is_empty() {
        return false;
    }
    filleted_loops.iter().all(|lp| {
        snapped_rim_swept_by_prior_ops_tol(cache, job, setup, lp, is_hole, expected_above, min_drop, cell, false, 0.08)
    })
}

/// Distance from point `p` to closed line segment `a..b`.
fn point_to_segment_dist(p: P2, a: P2, b: P2) -> f64 {
    let vx = b.x - a.x;
    let vy = b.y - a.y;
    let len2 = vx * vx + vy * vy;
    if len2 <= 1e-12 {
        return p.dist(a);
    }
    let t = (((p.x - a.x) * vx + (p.y - a.y) * vy) / len2).clamp(0.0, 1.0);
    P2::new(a.x + vx * t, a.y + vy * t).dist(p)
}

/// P1-06: Continuous symmetric Hausdorff distance between two closed polylines (mm), measuring
/// sampled boundary points (including every vertex + segment midpoints) against continuous segments
/// so differing vertex spacing along straight CAD edges never produces false mismatches.
pub(crate) fn symmetric_rim_distance(a: &[P2], b: &[P2]) -> f64 {
    if a.len() < 2 || b.len() < 2 {
        return f64::INFINITY;
    }
    let point_to_poly = |p: P2, poly: &[P2]| -> f64 {
        let n = poly.len();
        let mut best = f64::INFINITY;
        for i in 0..n {
            let d = point_to_segment_dist(p, poly[i], poly[(i + 1) % n]);
            if d < best {
                best = d;
            }
        }
        best
    };
    let directed = |src: &[P2], dst: &[P2]| -> f64 {
        let n = src.len();
        let stride = (n / 64).max(1);
        let mut worst = 0.0_f64;
        for i in (0..n).step_by(stride) {
            let p0 = src[i];
            let p1 = src[(i + 1) % n];
            worst = worst.max(point_to_poly(p0, dst));
            worst = worst.max(point_to_poly(P2::new((p0.x + p1.x) * 0.5, (p0.y + p1.y) * 0.5), dst));
        }
        worst
    };
    directed(a, b).max(directed(b, a))
}

pub(crate) fn match_edge_targets(
    live_edges: &[crate::cmd::cam_edges::CutEdge],
    targets: &[solidcraft_doc::cam::CamEdgeTarget],
    tool: &cam_core::tool::Tool,
    width: f64,
    cell: f64,
    op_id: &str,
    cmd: &'static str,
) -> Result<Vec<crate::cmd::cam_edges::CutEdge>> {
    let base_depth = tool.edge_break_depth(width).unwrap_or(0.0);
    let top_leg = tool.edge_break_legs(width).map_or(width * 0.5, |(top, _)| top);
    let min_clear_r = top_leg * 0.5 + 0.05;
    let centroid_tol = (cell * 1.5).max(0.5);
    let boundary_tol = (cell * 2.5).max(0.75);

    let mut used_ids: Vec<String> = Vec::with_capacity(targets.len());
    let mut picked: Vec<crate::cmd::cam_edges::CutEdge> = Vec::with_capacity(targets.len());

    for t in targets {
        let mut matches: Vec<(&crate::cmd::cam_edges::CutEdge, f64)> = live_edges
            .iter()
            .filter_map(|e| {
                if used_ids.iter().any(|u| u == &e.id) {
                    return None;
                }
                if !e.closed || !e.reachable {
                    return None;
                }
                let is_hole = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
                if is_hole != t.is_hole {
                    return None;
                }
                if (e.above - t.above).abs() > 0.15 {
                    return None;
                }
                if (e.dihedral_deg - t.dihedral_deg).abs() > 10.0 {
                    return None;
                }
                if let Some(min_a) = t.min_angle_deg
                    && e.dihedral_deg < min_a - 1e-6
                {
                    return None;
                }
                if let Some(max_a) = t.max_angle_deg
                    && e.dihedral_deg > max_a + 1e-6
                {
                    return None;
                }
                let reg = Region::new(vec![e.rim.clone()]);
                let area = reg.area().abs();
                if (area - t.area_mm2).abs() > t.area_mm2.max(1.0) * 0.15 {
                    return None;
                }
                if (e.length - t.perimeter_mm).abs() > t.perimeter_mm.max(1.0) * 0.15 {
                    return None;
                }
                if t.min_wall_mm > 0.0 && e.min_wall_mm + 0.25 < t.min_wall_mm * 0.5 {
                    return None;
                }
                if let Some(min_clear) = t.min_wall_clearance_mm {
                    let req_d = cam_core::ops::deburr::offset_rims_for(tool, width, None, None, &e.rim, is_hole)
                        .iter()
                        .map(|(_, d, _)| *d)
                        .fold(base_depth, f64::max);
                    let tip_z = e.above - req_d;
                    if e.min_wall_mm + 1e-6 < req_d + min_clear || tip_z - min_clear < e.max_floor_z - 1e-6 {
                        return None;
                    }
                    if is_hole {
                        let eroded = reg.erode(min_clear_r);
                        let neck_bad = eroded.loops().len() != 1 || {
                            let re_exp = eroded.inflate(min_clear_r + cell * 0.5);
                            let missed = reg.difference(&re_exp).map_or(area, |r| r.area().abs());
                            missed > (min_clear_r * min_clear_r * 2.5).max(cell * cell * 4.0)
                        };
                        if neck_bad {
                            return None;
                        }
                    }
                }
                let c = centroid(&e.rim);
                let dist = (c.x - t.centroid[0]).hypot(c.y - t.centroid[1]);
                if dist > centroid_tol {
                    return None;
                }
                let bdist = if !t.rim.is_empty() {
                    let want_pts: Vec<P2> = t.rim.iter().map(|p| P2::new(p[0], p[1])).collect();
                    let d = symmetric_rim_distance(&want_pts, &e.rim);
                    if d > boundary_tol {
                        return None;
                    }
                    d
                } else {
                    0.0
                };
                let score = dist + bdist * 0.5 + (area - t.area_mm2).abs() / t.area_mm2.max(1.0);
                Some((e, score))
            })
            .collect();
        matches.sort_by(|a, b| a.1.total_cmp(&b.1));
        if matches.len() >= 2 && (matches[1].1 - matches[0].1) <= 0.25 {
            return Err(bad(
                cmd,
                format!(
                    "`{op_id}`: planned edge `{}` (z = {:.2} mm, centre ({:.2}, {:.2})) is ambiguous between live edges `{}` and `{}` — re-run `cam.plan` or specify exact face loops",
                    t.id, t.above, t.centroid[0], t.centroid[1], matches[0].0.id, matches[1].0.id
                ),
            ));
        }
        let Some((found, _)) = matches.first() else {
            return Err(bad(
                cmd,
                format!(
                    "`{op_id}`: planned edge `{}` (z = {:.2} mm, area = {:.1} mm², centre ({:.2}, {:.2})) is no longer uniquely present or eligible in the current stock — accept/keep the operation that creates it or re-run `cam.plan`",
                    t.id, t.above, t.area_mm2, t.centroid[0], t.centroid[1]
                ),
            ));
        };
        if t.top_level_only {
            let min_clear = t.min_wall_clearance_mm.unwrap_or(0.0);
            let top_eligible = live_edges
                .iter()
                .filter(|e| {
                    if !e.closed || !e.reachable {
                        return false;
                    }
                    if t.min_angle_deg.is_some_and(|a| e.dihedral_deg < a - 1e-6)
                        || t.max_angle_deg.is_some_and(|a| e.dihedral_deg > a + 1e-6)
                    {
                        return false;
                    }
                    let is_h = matches!(e.material, crate::cmd::cam_edges::Material::Outside);
                    let rd = cam_core::ops::deburr::offset_rims_for(tool, width, None, None, &e.rim, is_h)
                        .iter()
                        .map(|(_, d, _)| *d)
                        .fold(base_depth, f64::max);
                    if e.min_wall_mm + 1e-6 < rd + min_clear || (e.above - rd) - min_clear < e.max_floor_z - 1e-6 {
                        return false;
                    }
                    if is_h && t.min_wall_clearance_mm.is_some() {
                        let reg = Region::new(vec![e.rim.clone()]);
                        let area = reg.area().abs();
                        let eroded = reg.erode(min_clear_r);
                        let neck_bad = eroded.loops().len() != 1 || {
                            let re_exp = eroded.inflate(min_clear_r + cell * 0.5);
                            let missed = reg.difference(&re_exp).map_or(area, |r| r.area().abs());
                            missed > (min_clear_r * min_clear_r * 2.5).max(cell * cell * 4.0)
                        };
                        if neck_bad {
                            return false;
                        }
                    }
                    true
                })
                .map(|e| e.above)
                .fold(f64::NEG_INFINITY, f64::max);
            if top_eligible.is_finite() && (found.above - top_eligible).abs() > 0.05 {
                return Err(bad(
                    cmd,
                    format!(
                        "`{op_id}` requested `levels: \"top\"` only, but matched edge `{}` is now at z = {:.2} mm below the highest eligible edge z = {:.2} mm",
                        found.id, found.above, top_eligible
                    ),
                ));
            }
        }
        used_ids.push(found.id.clone());
        picked.push((*found).clone());
    }
    Ok(picked)
}

pub(super) fn snap_rim_unique(
    rim: &[P2],
    loops: &cam_core::select::Loops,
    tol: f64,
    used: &[usize],
) -> Option<(usize, Vec<P2>)> {
    if rim.len() < 3 || loops.is_empty() {
        return None;
    }
    let rc = centroid(rim);
    let ra = rim_area(rim).abs();
    if ra <= 1e-9 {
        return None;
    }
    let mut candidates: Vec<(f64, usize, Vec<P2>)> = Vec::new();
    for i in 0..loops.len() {
        if used.contains(&i) {
            continue;
        }
        let Some(lc) = loops.centroid(i) else { continue };
        let la = loops.area(i).abs();
        if la <= 1e-9 {
            continue;
        }
        if (la - ra).abs() > la.max(ra) * 0.15 {
            continue;
        }
        let d = lc.dist(rc);
        if d > tol {
            continue;
        }
        let Some(cand) = loops.loop_at(i) else { continue };
        let bdist = symmetric_rim_distance(rim, cand);
        if bdist > tol {
            continue;
        }
        let score = d + bdist * 0.5;
        candidates.push((score, i, cand.to_vec()));
    }
    candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Reject ambiguous snaps when two CAD loops score closely to the same measured rim.
    if candidates.len() >= 2 && (candidates[1].0 - candidates[0].0) <= 0.25 {
        return None;
    }
    candidates.into_iter().next().map(|(_, i, pts)| (i, pts))
}

/// The signed area of a closed polyline, mm²: positive when it runs anticlockwise.
fn rim_area(rim: &[P2]) -> f64 {
    let n = rim.len();
    if n < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..n {
        let p = rim[i];
        let q = rim[(i + 1) % n];
        a += p.x * q.y - q.x * p.y;
    }
    a / 2.0
}

/// The length of a closed rim, mm.
fn rim_length(rim: &[P2]) -> f64 {
    let n = rim.len();
    if n < 2 {
        return 0.0;
    }
    (0..n).map(|i| rim[i].dist(rim[(i + 1) % n])).sum()
}

/// What a cutter is, in the words the plan's note prints.
fn shape_words(tool: &cam_core::Tool) -> String {
    match tool.kind {
        cam_core::ToolType::Cone => format!(
            "a {} point{}",
            tool.tip_angle.map_or_else(|| "cone".to_string(), |a| format!("{a:.0}° cone")),
            if tool.tip_diameter > 0.0 { format!(" with a {:.2} mm flat", tool.tip_diameter) } else { "".to_string() }
        ),
        cam_core::ToolType::Ball => format!("a Ø{:.3} mm ball nose", tool.diameter),
        other => format!("a {}", other.as_str()),
    }
}

/// The part of its face an operation names, resolved against the face's own loops.
///
/// One of the two forms is used, never both and never neither. `loops` are the ordinals `cam.job`
/// reports, counting from 1, and `polygon` is a boundary in the job's stock frame. The geometry and
/// its refusals live in `cam-core` (`cam_core::select`), so a region that cannot be cut says why in
/// the same words whether it was refused here, checked against the plan, or reported by the
/// viewport.
pub(super) fn select_region(
    loops: &cam_core::select::Loops,
    want: &solidcraft_doc::cam::CamRegion,
    cmd: &'static str,
) -> Result<cam_core::select::Selection> {
    let has_loops = !want.loops.is_empty();
    let has_polygon = !want.polygon.is_empty();
    if want.given() > 1 {
        return Err(bad(
            cmd,
            "`region` is one answer to what this operation cuts: the face's loops (`{\"loops\": [2]}`), a boundary you \
             draw (`{\"polygon\": [[x, y], …]}`) or a sketch (`{\"sketch\": <id>}`). It names more than one",
        ));
    }
    if !has_loops && !has_polygon && want.sketch.is_none() {
        return Err(bad(
            cmd,
            "`region` names nothing: give the face's `loops` (`cam.job` lists them by ordinal), a `polygon`, or the id of \
             a `sketch` to follow — or leave `region` out to cut the whole face",
        ));
    }
    if let Some(id) = want.sketch {
        // A sketch's loops are resolved against the model when the job is planned (`plan_job`),
        // and this function has no job: the caller that does resolves it (see `sketch_selection`).
        return Err(bad(cmd, format!("the sketch {id} region is resolved by the planner, not here: this is a bug in the CAM engine")));
    }
    if has_loops {
        let mut ordinals: Vec<usize> = Vec::with_capacity(want.loops.len());
        for n in &want.loops {
            if *n == 0 {
                return Err(bad(
                    cmd,
                    format!(
                        "loops are numbered from 1 (loop 1 is the face's outline), so there is no loop 0: `cam.job` lists \
                         the {} loop(s) this face has",
                        loops.len()
                    ),
                ));
            }
            ordinals.push(usize::try_from(*n - 1).unwrap_or(usize::MAX));
        }
        return loops.select(&ordinals).map_err(|e| bad(cmd, e.to_string()));
    }
    let points: Vec<P2> = want.polygon.iter().map(|p| P2::new(p[0], p[1])).collect();
    // **A column of stock in a hole is a boundary, not a patch of the face.** Nothing of the face's
    // material is under a mouth whose plate this setup does not machine, so the on-face test would
    // refuse the one row that clears it; the planner has already proved the mouth holds no material
    // at all (`cam_plan::ThroughOpen`). Every other polygon — anything an operator draws — is still
    // held to the face.
    if want.column {
        return loops.ring(&points).map_err(|e| bad(cmd, e.to_string()));
    }
    loops.polygon(&points).map_err(|e| bad(cmd, e.to_string()))
}

/// One operation's numbers: its own where it set any, its tool's otherwise.
///
/// A tool carries the numbers it was set up with (its library preset, or the job's own for a tool
/// that has none), so an operation on a second tool does not inherit the first tool's feed.
pub(super) fn op_settings(tool: &JobTool, spec: &solidcraft_doc::cam::CamOperation, cmd: &'static str) -> Result<Settings> {
    let c = &spec.cut;
    let mut settings = tool.settings;
    if let Some(v) = c.feed {
        settings.feed = v;
        // Preserve explicit and legacy pins. Only the wall planners can opt a
        // recorded power limit into downward modulation.
        settings.pin_feed = true;
    }
    if let Some(v) = c.plunge {
        settings.plunge = v;
    }
    if let Some(v) = c.stepdown {
        settings.stepdown = v;
    }
    if let Some(v) = c.stepover {
        settings.stepover = v;
    }
    settings.rpm = c.rpm.or(tool.settings.rpm);
    // Derived rates always yield to a typed cut, even in an externally edited file.
    if let Some([rpm, feed, plunge]) = spec.thermal_cut
        && tool.allows_thermal_rates(spec)
    {
        if !matches!(spec.op.as_str(), "pocket" | "adaptive" | "contour" | "rest" | "bore")
            || rpm > tool.tool.rpm
            || feed > settings.feed
            || plunge > settings.plunge
            || ![rpm, feed, plunge].iter().all(|v| v.is_finite() && *v > 0.)
        {
            return Err(bad(cmd, "invalid thermal settings. Refresh the cut after changing the tool"));
        }
        settings.rpm = Some(rpm);
        settings.feed = feed;
        settings.plunge = plunge;
    }
    // **The cutter's own published chip load is a planning number, not a postmortem.** The rack
    // row states the feed the job was created with, and `cam.verify` holds every operation to the
    // heaviest chip per tooth the cutter's own library presets ever take (`feed_ceiling`), judged
    // at the speed the program runs: a Ø3.175 mm one-flute O-flute tops out at 0.1267 mm a tooth,
    // so 2 670 mm/min at 15 000 rpm is 0.1780 mm and the post refuses the whole program — the 61
    // failing findings of the pinned two-setup E13g job were every T2 row, one number. A row
    // planned at a feed the gate it is posted through will not take is the same defect as a depth
    // the part does not allow, so the number is held here, where the speed it is judged at is
    // known; `cutter_feed_hold` also hands the row the sentence that says what it was given and
    // what it cuts at.
    if let Some((held, _)) = cutter_feed_hold(tool, spec, settings.rpm.or(Some(tool.tool.rpm))) {
        settings.feed = settings.feed.min(held);
    }
    // **A stepover the plan filled in is chosen against this cutter, not inherited.** `Settings`'
    // own default is 2.0 mm, which is the right step for a Ø6 cutter and a full-width slot for a
    // Ø2 one — the number travelled from the rack row of a cutter the job no longer holds, which is
    // exactly how "it steps over 2.00 mm on a 2.00 mm cutter, a full-width slot" got posted on this
    // job's small mills. And it is not only load: the *shape of the tip* is what turns a step into a
    // ridge, so a ball-nose or a V-bit's step is set from the residual height the plan promises
    // (`cam_coverage::RESIDUAL_TOL_MM`) and a flat cutter's is left at its own number, because a flat
    // sweeps its whole band and "40 % of the diameter" would buy path length and no accuracy. A
    // stepover the caller *stated* (`spec.cut.stepover`) is the operator's own number and is judged
    // where it is typed (`check_stepover`), never silently rewritten here.
    if spec.cut.stepover.is_none() {
        let tip = crate::cmd::cam_field::Tip::of(&tool.tool);
        let fitted = crate::cmd::cam_coverage::stepover_for_tolerance(
            &tip,
            tool.tool.radius(),
            crate::cmd::cam_coverage::RESIDUAL_TOL_MM,
        );
        if settings.stepover > fitted + 1e-9 {
            settings.stepover = fitted;
        }
    }
    settings.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(settings)
}

#[cfg(test)]
#[test]
fn wave14_stepped_contour_throttles_the_replacement_traces() {
    use cam_core::model::{OpType, Segment};
    let mut s = crate::Session::default();
    s.execute("solid.box", &serde_json::json!({"length":40,"width":20,"height":8,"body_name":"Block"})).unwrap();
    s.selection = vec![crate::Sel::Body { name: "Block".into() }];
    s.execute("cam.job.create", &serde_json::json!({"material":"CPVC","stock":[50.,30.,8.5],"face_allowance":0.5,
        "tools":[{"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"}]})).unwrap();
    let job = s.cam.as_ref().unwrap();
    // Only the left half of the loop crosses a floor. Both trace pieces
    // enter and leave a previously cleared strip across the stock.
    let q = [[-25.,-15.,-2.], [0.,-15.,-2.], [0.,15.,-2.], [-25.,15.,-2.]];
    let (part, _) = cam_verify::Target::build(&[[q[0],q[1],q[2]], [q[0],q[2],q[3]]], [50.,30.,8.5], 0.2).unwrap();
    let mut stock = StockModel::blank([50.,30.,8.5]);
    stock.cut_along(&[P2::new(-25.,0.), P2::new(25.,0.)], 5., 7.);
    let plan = |transition_feed| {
        let spec = solidcraft_doc::cam::CamOperation {
            id: "step".into(), op: "contour".into(), side: Some("outside".into()), depth: Some(6.),
            transition_feed, ..Default::default()
        };
        plan_operation(job, &spec, None, None, Some(&part), Some(&stock), None, "cam.plan").unwrap().0
    };
    let plain = plan(false);
    let slowed = plan(true);
    assert_eq!(slowed.kind, OpType::Trace);
    assert_eq!(plain.min_z(), slowed.min_z());
    let capped = |op: &Operation| op.segments.iter().filter(|s| matches!(s,
        Segment::Feed { feed, .. } if (*feed - 0.8 * op.settings.feed).abs() < 1e-6)).count();
    assert!(capped(&slowed) > capped(&plain));
}

#[cfg(test)]
#[test]
fn wave9_persisted_thermal_rates_yield_to_rack_and_operation_pins() {
    let mut s = crate::Session::default();
    s.execute("solid.box", &serde_json::json!({"length":40,"width":20,"height":8,"body_name":"Block"})).unwrap();
    s.selection = vec![crate::Sel::Body { name: "Block".into() }];
    s.execute("cam.job.create", &serde_json::json!({"material":"CPVC","stock":[50.,30.,8.5],"face_allowance":0.5,
        "tools":[{"number":1,"library":"o-flute-bits/spiral-o-3-175-17mm"}]})).unwrap();
    let mut tool = s.cam.as_ref().unwrap().tools[0].clone();
    let mut op = solidcraft_doc::cam::CamOperation {
        op: "pocket".into(), corner_feed: true, thermal_cut: Some([9500., 815.4, 245.1]), ..Default::default()
    };
    let resolve = |t: &JobTool, o: &solidcraft_doc::cam::CamOperation| op_settings(t, o, "cam.plan").unwrap();
    assert_eq!(resolve(&tool, &op).rpm, Some(9500.));
    tool.auto_rates = false;
    assert_eq!(resolve(&tool, &op).rpm, None);
    tool.auto_rates = true;
    tool.settings.pin_feed = true;
    assert_eq!(resolve(&tool, &op).feed, tool.settings.feed);
    tool.settings.pin_feed = false;
    op.cut.feed = Some(600.);
    assert_eq!(resolve(&tool, &op).feed, 600.);
    assert_eq!(resolve(&tool, &op).rpm, None);
    op.cut.feed = None;
    op.cut.rpm = Some(11000.);
    assert_eq!(resolve(&tool, &op).rpm, Some(11000.));
    op.cut.rpm = None;
    op.cut.plunge = Some(180.);
    assert_eq!(resolve(&tool, &op).plunge, 180.);
    assert_eq!(resolve(&tool, &op).rpm, None);
}

/// **A feed held to the cutter's own published chip load**, mm/min, and the sentence the row
/// carries about it.
///
/// [`crate::tool_library::LibraryTool::max_chipload`] is the library's own reading of the heaviest
/// chip any of the cutter's presets takes; multiplied by the speed the row will run at and by its
/// flute count, that is the feed at which the maker's own numbers stop. `cam.verify`'s
/// `feed_ceiling` branch computes exactly this product, so a row planned past it is a row the post
/// gate refuses the whole program for — the pinned two-setup E13g job lost 61 rows that way, every
/// one of them the same number the rack stated.
///
/// `Some` only when the feed is the **rack's** (a `cut.feed` the operation states itself is the
/// operator's own number and is judged by name, never silently rewritten), when that feed is above
/// the ceiling, and when the cutter publishes a ceiling at all. `None` for a tool that is not from
/// the library, and for one whose presets publish no feed (a drill, whose chip load is the job's
/// own) — those rows are left exactly as they were.
fn cutter_feed_hold(
    tool: &JobTool,
    spec: &solidcraft_doc::cam::CamOperation,
    rpm: Option<f64>,
) -> Option<(f64, String)> {
    if spec.cut.feed.is_some() {
        return None;
    }
    let rpm = rpm.filter(|r| r.is_finite() && *r > 0.0)?;
    let flutes = tool.tool.flutes;
    if flutes == 0 {
        return None;
    }
    let heaviest = crate::tool_library::library().ok()?.tool(tool.library.as_deref()?)?.max_chipload()?;
    if !heaviest.is_finite() || heaviest <= 0.0 {
        return None;
    }
    let ceiling = rpm * f64::from(flutes) * heaviest;
    if !ceiling.is_finite() || tool.settings.feed <= ceiling + 1e-6 {
        return None;
    }
    // Rounded down a thousandth: a held feed still sitting an epsilon above the ceiling would be
    // refused by the very gate it was lowered for.
    let held = (ceiling * 1000.0).floor() / 1000.0;
    if held < MIN_CUT_MM {
        return None;
    }
    let stated = tool.settings.feed;
    Some((
        held,
        format!(
            "this row feeds {held:.0} mm/min, not the {stated:.0} mm/min its rack row states: at {rpm:.0} rpm on {flutes} \
             flute(s) that stated feed is {per_tooth:.4} mm per tooth, above the {heaviest:.4} mm per tooth the {} (Ø{dia:.2} mm) \
             ever takes in its own presets, so `cam.verify` would refuse the program this row posts into — this cutter tops out here \
             at {ceiling:.0} mm/min",
            tool.name,
            dia = tool.tool.diameter,
            per_tooth = stated / (rpm * f64::from(flutes)),
        ),
    ))
}

/// A stepover held to the cutter that would make it, at both ends of the range.
///
/// `Settings::validate` says only that a stepover is a positive number, which a stepover of 1000 mm
/// on a 3.175 mm cutter satisfies: the planner then quietly takes 95 % of the cutter
/// ([`Settings::effective_stepover`]) and the job's row still says 1000 — the caller asked for one
/// cut and got another, with `ok` in the reply. So a stepover the caller typed is judged where it
/// is typed, and refused by name with the pass it should be:
///
/// - wider than the cutter's own diameter is not a step over: the widest pass that still removes
///   the ridge between passes is the cutter's diameter;
/// - under [`MIN_CUT_MM`] is under the resolution of the machine that would cut it.
///
/// A stepover the build *filled in* (the 2 mm default of a rack with no material preset) is not
/// judged here: the planner's clamp is what a small cutter has always used, and refusing the
/// default would make a Ø1 mm job that names no numbers impossible to create or reopen.
pub(super) fn check_stepover(cmd: &'static str, at: &str, stepover: f64, diameter: f64) -> Result<()> {
    let prefix = if at.is_empty() { String::new() } else { format!("{at}: ") };
    if stepover > diameter {
        return Err(bad(
            cmd,
            format!(
                "{prefix}stepover {stepover} is wider than the Ø{diameter:.3} mm cutter that would make it: a stepover is the \
                 radial engagement between passes, so it is at most the cutter's own diameter — at {stepover} the planner \
                 would cut at {:.3} mm a pass and the operation would still say {stepover}",
                diameter * 0.95
            ),
        ));
    }
    if stepover < MIN_CUT_MM {
        return Err(bad(
            cmd,
            format!(
                "{prefix}stepover {stepover} is under the {MIN_CUT_MM} mm this build plans: a pass that steps over less than a \
                 thousandth of a millimetre cuts no wider, it only makes the program longer — give a stepover of \
                 {MIN_CUT_MM} mm or more (a cutter of Ø{diameter:.3} mm is usually stepped over by {:.3} mm)",
                diameter * 0.4
            ),
        ));
    }
    Ok(())
}

/// A stepdown held to the blank it is cut in, at both ends of the range.
///
/// A stepdown deeper than the stock is not a pass — one plunge cannot go through a blank thicker
/// than the blank, and the Z levels silently become one full-depth cut — and a stepdown under
/// [`MIN_CUT_MM`] meets no material at all. As with [`check_stepover`], only a number the caller
/// typed is judged; a default one stays the planner's to use.
pub(super) fn check_stepdown(cmd: &'static str, at: &str, stepdown: f64, stock_z: f64) -> Result<()> {
    let prefix = if at.is_empty() { String::new() } else { format!("{at}: ") };
    if stepdown > stock_z {
        return Err(bad(
            cmd,
            format!(
                "{prefix}stepdown {stepdown} is deeper than the {stock_z:.3} mm stock: a stepdown is one pass down, and no pass \
                 into this blank can be deeper than the blank is thick — give a stepdown of {stock_z:.3} mm or less"
            ),
        ));
    }
    if stepdown < MIN_CUT_MM {
        return Err(bad(
            cmd,
            format!(
                "{prefix}stepdown {stepdown} is under the {MIN_CUT_MM} mm this build plans: a pass that goes down less than a \
                 thousandth of a millimetre meets no material — give a stepdown of {MIN_CUT_MM} mm or more"
            ),
        ));
    }
    Ok(())
}

/// The part's own surface in the job's stock frame, as a setup sees it, for the planner to hold a
/// contour against.
///
/// `None` is a part this build cannot read — no body, no surface that faces up, a triangulation too
/// heavy to rasterise — which is exactly the case `cam.verify` reports as `UNKNOWN`: a cut the
/// build cannot see is not a cut it may refuse.
///
/// `cell_mm` is the resolution the map is read at: the surface pass's own [`CamOperation::cell`]
/// when it states one, and the check's default ([`DEFAULT_CELL_MM`]) otherwise — so a plan and the
/// check of it are one reading of one surface, at the tolerance the operation was bought at.
///
/// [`CamOperation::cell`]: solidcraft_doc::cam::CamOperation::cell
pub(crate) fn part_under(s: &Session, job: &CamJob, setup: u8, cell_mm: Option<f64>, cmd: &'static str) -> Option<cam_verify::Target> {
    // **The cell is the operation's, not the build's.** A surface pass states the accuracy it was
    // planned at (`CamOperation::cell`), and the target it follows is read at that cell; an
    // operation that states none gets the check's own default, which is every pass planned before
    // the control existed.
    // A default cell can straddle both walls of a narrow glyph. Use the
    // same micro-tool resolution here and in verification so a boundary
    // sample cannot turn into a phantom island across the stroke.
    let cell = cell_mm.filter(|c| c.is_finite() && *c > 0.0).unwrap_or_else(|| job.micro_cell().unwrap_or(DEFAULT_CELL_MM));
    // **One reading of the part per design state, setup and cell.** It is the same part for every
    // row of a plan, and it used to be tessellated again for each of them — the whole of a plan's
    // minutes on the operator's job. See [`super::PartTargets`].
    let key = part_key(s, job, setup, cell);
    // **A switch that reads the part afresh every time**, for the one experiment that isolates this
    // cache: `SC_NO_PART_CACHE=1` plans exactly as the planner did before it existed, so a plan that
    // proposes different rows with it on and off names the cache as the cause.
    let cached = std::env::var_os("SC_NO_PART_CACHE").is_none();
    if cached
        && let Some(target) = s.cam_parts.lock().ok().and_then(|mut cache| cache.get(&key))
    {
        return Some((*target).clone());
    }
    let target = if job.is_rotary() {
        // Validate the unturned design in its original frame, then turn
        // the validated triangles just as rotary verification does.
        let state = s.world_state().ok()?;
        let body = state.bodies.iter().find(|b| b.name == job.body)?;
        let mut tris = part_triangles(body, job, cell, job.setup.stock.part_offset).ok()?;
        let angle = job.setup.index_of(usize::from(setup));
        for p in tris.iter_mut().flatten() {
            *p = rotate_about_x(*p, 0., job.rotary_axis_z(), angle);
        }
        let (map, _) = cam_verify::Target::build(&tris, job.stock_envelope(), cell).ok()?;
        Some(map.planned_at(job.finest_surface_cell().unwrap_or(cell)))
    } else {
        let body = body_for_setup(s, job, setup, cmd).ok()?;
        let mut notes: Vec<String> = Vec::new();
        part_target(&body, job, cell, part_offset_of(job, setup), &mut notes).ok().map(|(target, _)| target)
    };
    if let Some(target) = &target
        && let Ok(mut cache) = s.cam_parts.lock()
    {
        cache.put(key, std::sync::Arc::new(target.clone()));
    }
    target
}

/// **What makes a reading of the part its own reading.** Everything `part_target` reads out of the
/// job — the body, the setup's place for the part, the blank's envelope, the cell and the plan cell
/// a later check is held to — plus the design state it is read from, by its revision and by the
/// model state's own allocation: an edit, an undo or a reload that changes a body is another state
/// even when the revision counter wraps.
fn part_key(s: &Session, job: &CamJob, setup: u8, cell: f64) -> String {
    let state = s.world_state().ok();
    let ptr = state.as_ref().map_or(std::ptr::null(), std::sync::Arc::as_ptr);
    format!(
        "{}|{:p}|{}|{}|{}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{}",
        s.revision,
        ptr,
        job.body,
        setup,
        cell,
        job.frame.centre,
        job.frame.top,
        part_offset_of(job, setup),
        job.stock.size,
        job.part_size,
        job.finest_surface_cell(),
        serde_json::to_string(&job.setup).unwrap_or_default(),
    )
}

/// The operation kinds that are **planned on the part's own surface** rather than in a plane: a
/// contour is judged against it, the three surface passes walk it, and level-set roughing steps
/// Z levels down through it. Reading it costs a tessellation, so every other kind is planned
/// without one.
///
/// One list, read by `cam.toolpath.add`, a replanned setup and this module: a kind that is added
/// here starts being planned against the part in all three at once, instead of in whichever of them
/// was remembered.
pub(crate) fn follows_the_surface(op: &str) -> bool {
    ["contour", "waterline", "parallel", "pencil", "rough3d"].iter().any(|kind| op.trim().eq_ignore_ascii_case(kind))
}

/// Whether this row is **read against the part's own surface** when it is planned.
///
/// The surface passes themselves are planned on it, and so is a **level clear** — a `pocket` on a
/// face the operation names, which takes that level of the part down to its own floor. Its loop
/// does not stop at the level it clears: on a relief it passes over ground whose own surface stands
/// above that floor, and the row that clears the level would cut through it. The planner only sees
/// that against the same map the check uses, so the map is read before the row is planned (see
/// [`standing_above`], which is what the reading is for).
///
/// A `pocket` sunk below the face it names by a `depth` the caller gave is a blind pocket in a plane
/// and keeps the old path: the depth clause is read where the floor is known, inside the planner.
pub(crate) fn reads_the_part(op: &str, spec: &solidcraft_doc::cam::CamOperation) -> bool {
    // **A row that names a loop of the face is a level clear too.** An operation with a `face` and
    // an operation with a `region: {loops: […]}` both cut everything a boundary loop encloses down
    // to one floor, and that ground can have part material standing in it — the cover lid's bowl
    // mouth is one loop of the rim's own face and the shelf inside it stands 6.10 mm above the floor
    // the loop pocket was laid to (t_537aa27c). Without this reading `part` is `None` for the row,
    // so neither `standing_above` nor `level_room` can protect the shelf: the plan measured 767
    // gouge moves and `cam.verify` charged 2.99 M gouge cells. A polygon or a sketch draws its own
    // area and pays for no tessellation here.
    let names_a_loop = spec.region.as_ref().is_some_and(|r| !r.loops.is_empty());
    follows_the_surface(op)
        || (matches!(op.trim().to_ascii_lowercase().as_str(), "pocket" | "adaptive" | "rest") && (spec.face.is_some() || names_a_loop))
}

/// The worst place a planned contour's **cutting** moves go below the part's own surface, **when
/// the loop cannot be cut at one depth at all**: one span of it is in air and another is in the
/// part.
///
/// The moves are the ones the check walks — `push_moves` at [`PATH_CHORD`], so an arc is judged
/// along the arc and not across its chord — and every one of them is held by
/// [`cam_verify::Target::cut_into`], which is `cam.verify`'s own gouge rule applied to a single
/// move. A contour with holding tabs lifts over its tabs, so the lift is judged as the air it is;
/// a rapid is not a cut and is skipped.
///
/// **Only a loop that spans two surfaces is refused, and that is deliberate.** A pass that is in
/// the part over its *whole* length is a groove the operator asked to cut — an inside profile on a
/// top face is exactly that today, `cam.verify` reports it as the gouge it is, and the post refuses
/// to write it; the planner has never second-guessed that shape and does not start here. What the
/// planner cannot do is cut one depth for a loop that is right in air and wrong in the part: no
/// shorter depth, wider tolerance or cleverer offset makes one number correct on both sides of a
/// step, and that is the pinned E13g job (its outline runs outside the part over most of its 75 mm
/// and across a 3.65 mm slot floor for the rest).
pub(crate) fn contour_crosses_a_step(operation: &Operation, job_tool: &JobTool, part: &cam_verify::Target, at: f64) -> Option<cam_verify::Under> {
    let mut cur: Option<[f64; 3]> = None;
    let mut views: Vec<CamMoveView> = Vec::new();
    let mut segs: Vec<u32> = Vec::new();
    push_moves(operation, job_tool.number, at, &mut cur, PATH_CHORD, &mut views, &mut segs);
    // The cut's own floor, so a move that never reaches it — the retract into position, the lift
    // between passes — is not counted as a span of the loop that runs in air.
    let floor = operation.min_z();
    let mut worst: Option<cam_verify::Under> = None;
    let mut into = 0_usize;
    let mut clear = 0_usize;
    for m in &views {
        if m.kind == "rapid" {
            continue;
        }
        // The first move of an operation records no start, so it is judged from its own end — the
        // same reading the check and the simulator make.
        let from = m.start.unwrap_or(m.end);
        if from[2] > floor + 1e-6 && m.end[2] > floor + 1e-6 {
            continue;
        }
        // **Judged at the radius the caller reads it at.** `at` is the cutter's radius for the
        // reading this function exists to make, and `push_moves` is handed the same number so an
        // arc is judged along the arc. Zero is the axis-only reading the release ring is held to
        // (`cam.verify`'s own `edge_here` distinction), and `cut_into` answers `None` for it.
        match part.cut_into(from, m.end, at) {
            Some(under) => {
                into += 1;
                if worst.is_none_or(|w: cam_verify::Under| under.into > w.into) {
                    worst = Some(under);
                }
            }
            None => clear += 1,
        }
    }
    // Air on one span, part on another: no single depth is right on both, so the loop is refused.
    // Clear over its whole length, or in material over its whole length: the plan stands.
    //
    // **A loop that is in material everywhere is a groove, and judging it is `cam.verify`'s job.**
    // The surface under such a loop is one surface (the part's own face) for its whole length, so
    // there is no step for a single depth to be wrong about — one depth is right, or wrong, on the
    // whole loop together. Refusing it here instead made the planner take the check's place and
    // refused the ordinary profile cut (`a_contour_under_one_flat_surface_still_plans_as_it_
    // always_did`): a contour one cutter radius inside the outline is in material on every span by
    // construction. This briefly answered the worst reading for that case (t_c0d77203), on the
    // reading that the E13g lid's side-B release ring lay 18 mm inside the part; that reading came
    // from a part raster registered off the toolpath frame (t_a99ade04), not from a buried loop,
    // and it cost the gate 23 tests before the tree noticed.
    if into > 0 && clear > 0 { worst } else { None }
}

/// **Does the contour's axis ever stand over part material that is not the wall it cuts beside?**
///
/// This is the release ring's own question, asked the way `cam.verify` asks it: a wall is a vertical
/// plane placed to a cell, so a cutter clearing the outside of the part is judged by where its
/// *axis* is rather than by its disc, which necessarily overhangs the wall it runs beside. The disc
/// reading ([`contour_crosses_a_step`] at the cutter's radius) is correct for a loop that has to
/// stop on a step, and wrong for every parting pass there is: on the E13g lid's side B it refuses a
/// ring that runs 0.4 mm outside the part's silhouette because the Ø3.175 cutter's disc reaches one
/// cell back over the wall (t_c0d77203).
///
/// `None` — the ring is outside the part, so there is no material under the cut at any depth and no
/// step for a single depth to be wrong about. `Some(at)` — the axis stands over material at `at`,
/// the row is a gouge whatever depth it is planned at, and the caller refuses it in its own words.
fn contour_axis_in_material(
    operation: &Operation,
    job_tool: &JobTool,
    part: &cam_verify::Target,
) -> Option<[f64; 3]> {
    let mut cur: Option<[f64; 3]> = None;
    let mut views: Vec<CamMoveView> = Vec::new();
    let mut segs: Vec<u32> = Vec::new();
    // Zero radius: the moves are wanted as they are posted, not opened out into the cutter's disc.
    push_moves(operation, job_tool.number, 0.0, &mut cur, PATH_CHORD, &mut views, &mut segs);
    let floor = operation.min_z();
    let step = (0.5 * part.cell_mm.max(1e-3)).max(0.05);
    for m in &views {
        if m.kind == "rapid" {
            continue;
        }
        let from = m.start.unwrap_or(m.end);
        if from[2] > floor + 1e-6 && m.end[2] > floor + 1e-6 {
            continue;
        }
        let (dx, dy, dz) = (m.end[0] - from[0], m.end[1] - from[1], m.end[2] - from[2]);
        let n = (((dx * dx + dy * dy).sqrt() / step).ceil() as usize).max(1);
        for k in 0..=n {
            #[allow(clippy::cast_precision_loss)]
            let t = k as f64 / n as f64;
            let (px, py, pz) = (from[0] + dx * t, from[1] + dy * t, from[2] + dz * t);
            // A cell at the part's own edge is the wall the cutter is clearing (the raster places a
            // wall a cell wide); material anywhere else is the part under the cut.
            if part.at(px, py).is_finite() && !part.edge_here(px, py) {
                return Some([px, py, pz]);
            }
        }
    }
    None
}

/// The step that caps a release contour's one depth, as the acceptance path measures it.
///
/// `cam.plan` chooses a release contour's depth from the part's own surface, and it used to do so
/// with a sampling heuristic (`cam_plan::outline_floor`: 96 points of the loop, five outward
/// offsets). Sampling misses a narrow step — on the pinned E13g face 26 it read 24.90 mm where the
/// part's floor stands at z = -4.15 mm — so the proposal asked for a depth
/// [`contour_depth_refusal`] then refused: the row could not be accepted at all, which is the one
/// thing a proposal may never be (t_08070cd5). This asks the refusal's own reader first, so the row
/// that is offered is the row the acceptance path takes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct StepCeiling {
    /// The depth the part's own floor allows, mm below the top of the stock — the number a
    /// `cam.toolpath.add` takes, and exactly what the refusal names as "the depth this floor
    /// allows".
    pub allowed: f64,
    /// The part's own surface under the loop at the binding point, z in the job's stock frame.
    pub surface: f64,
    /// Where the binding step is on the loop, mm in the stock frame.
    pub at: [f64; 2],
}

/// The deepest depth a contour may take for this loop, or `None` when the loop crosses no step.
///
/// This is [`contour_crosses_a_step`] — the same reader, the same raster, the same gouge tolerance
/// as `cam.plan.accept` and `cam.toolpath.add` — asked *before* the refusal instead of after it.
/// The loop's XY is the same at any depth a contour cuts at (the boundary and the cutter's offset
/// do not move with Z), so the geometry is measured at the depth the row asks for, which is the
/// deepest one under consideration: a span that is in the part there is in it lower down too, so
/// the binding floor is found either way.
///
/// `None` also covers the cases where there is nothing to say: a part this build cannot read (the
/// check is `UNKNOWN` for the same reason), a cutter the job does not hold, and a row that does not
/// plan at all — the caller reports that refusal itself, in its own words.
pub(crate) fn contour_step_ceiling(s: &Session, job: &CamJob, spec: &solidcraft_doc::cam::CamOperation, cmd: &'static str) -> Option<StepCeiling> {
    let job_tool = job.tool_for(spec.tool)?;
    let part = part_under(s, job, spec.setup, None, cmd)?;
    // No part in hand: this is the loop's geometry, not the check. The refusal is what the caller
    // is trying to avoid, so it must not fire here.
    let (operation, _) = plan_operation(job, spec, None, None, None, None, None, cmd).ok()?;
    let under = contour_crosses_a_step(&operation, job_tool, &part, job_tool.tool.diameter / 2.0)?;
    Some(StepCeiling { allowed: -under.surface, surface: under.surface, at: [under.at[0], under.at[1]] })
}

/// **How far a level row's floor may sit above the level it clears**, mm: the tolerance on the
/// reading "this pocket cuts to the level of the face it was picked on". A level clear takes the
/// stock down to the level's own face, so its floor and the face are the same z; a blind pocket
/// sunk into that face is below it by the depth it was asked for, and no part of this reading
/// applies to it.
#[allow(dead_code)]
const LEVEL_SAME_MM: f64 = 0.05;

/// The ground inside `region` that stands above `floor_z`: the ground a level clear must not cut,
/// traced into a region the row's own area is cut against.
#[derive(Clone)]
pub(crate) struct StandingAbove {
    /// The ground, as rings a boolean can subtract: every cell inside `region` whose part surface
    /// is higher than the floor, grown by one cell so the cutter keeps clear of the step it leaves.
    #[allow(dead_code)]
    stands: Region,
    /// The same ground **without** that growth: the cells the part genuinely keeps. Subtracting this
    /// rather than `stands` is what a row planned on an apron needs — the clearance from the step is
    /// the planner's own radius erosion there, and growing the mask as well ate every level narrower
    /// than one cell beside a wall (the tapering rim of the E13g lid's levels, whose last half
    /// millimetre by a step was cut out of the row's region and left standing).
    pub(crate) bare: Region,
    /// How much of the loop runs over it, mm².
    area: f64,
    /// The highest surface it finds, z in the stock frame (negative), and where.
    z: f64,
    at: [f64; 2],
}

/// **What a level clear has to leave standing, read from the check's own map.**
///
/// A level clear is one `pocket` at one depth over one loop of a level of the part. On a relief the
/// loop does not stop at the level it clears: it passes over ground — a step beside a shelf, the top
/// of a boss the loop wraps — whose own surface stands above that floor, and the row that clears the
/// level would cut straight through it. `cam.verify` finds exactly that as a gouge, once per move of
/// the pass, each as deep as the step: 946 of them on the E13g lid, every one the 2.30 mm step beside
/// a shelf, and the program refused at post time.
///
/// The remedy is the one `cam_core::ops::contour` already makes where its loop crosses a step — it
/// stops short of what it cannot cut and says so — moved one level up: the pass is not cut deeper or
/// shallower, the ground the part keeps is cut *out of the region*, and the level that ground belongs
/// to clears it with its own row.
///
/// The surface read is [`cam_verify::Target`], the same map the check judges the program against and
/// at the same cell, so a plan and the check of it cannot disagree about where the step is. `None`
/// is a loop with nothing standing above its floor — every level clear of a part whose levels really
/// are flat, which is the case this must leave byte for byte as it was.
pub(crate) fn standing_above(job_stock: [f64; 3], region: &Region, part: &cam_verify::Target, floor_z: f64) -> Option<StandingAbove> {
    let b = region.bounds()?;
    let cell = part.cell_mm.max(1e-3);
    let field = crate::cmd::cam_field::Field::at_cell(job_stock, cell);
    let [cw, ch] = field.cell_size();
    let (nx, ny) = (field.nx, field.ny);
    let (w, h) = (field.width, field.height);
    // The cells the loop can touch, and one more each way: the step's own cells sit on the loop's
    // edge and a mask clipped to the loop's box would cut the ground it is meant to leave.
    let i0 = (((b.min.x + w / 2.0) / cw).floor() as isize - 1).max(0) as usize;
    let mut i1 = (((b.max.x + w / 2.0) / cw).ceil() as isize + 1).clamp(0, nx as isize) as usize;
    let j0 = (((b.min.y + h / 2.0) / ch).floor() as isize - 1).max(0) as usize;
    let mut j1 = (((b.max.y + h / 2.0) / ch).ceil() as isize + 1).clamp(0, ny as isize) as usize;
    if i1 <= i0 {
        i1 = (i0 + 1).min(nx);
    }
    if j1 <= j0 {
        j1 = (j0 + 1).min(ny);
    }
    let ceil = floor_z + cam_verify::GOUGE_TOL_MM;
    let mut mask = vec![false; nx * ny];
    let (mut area, mut z, mut at) = (0.0_f64, f64::NEG_INFINITY, [f64::NAN, f64::NAN]);
    let dbg = std::env::var_os("SC_CAM_POCKET_DEBUG").is_some();
    let mut tally: std::collections::HashMap<i64, usize> = std::collections::HashMap::new();
    let t_start = std::time::Instant::now();
    let inside = region_cell_mask(region, &field, i0, i1, j0, j1);
    for j in j0..j1 {
        let y = -h / 2.0 + (j as f64 + 0.5) * ch;
        for i in i0..i1 {
            let x = -w / 2.0 + (i as f64 + 0.5) * cw;
            if !inside[j * nx + i] {
                continue;
            }
            let surface = part.at(x, y);
            if dbg && surface.is_finite() {
                *tally.entry((surface * 100.0).round() as i64).or_insert(0) += 1;
            }
            // No surface here is air over the blank: the stock above the level has to come off, so
            // the cell stays in the cut. Only the part's own ground above the floor is left.
            if !surface.is_finite() || surface <= ceil {
                continue;
            }
            mask[j * nx + i] = true;
            area += cw * ch;
            if surface > z {
                z = surface;
                at = [x, y];
            }
        }
    }
    if dbg {
        let mut rows: Vec<(i64, usize)> = tally.into_iter().collect();
        rows.sort_by(|a, b| b.1.cmp(&a.1));
        eprintln!(
            "  standing-above at floor z {floor_z:.3}: {} cells in region; levels {:?}",
            rows.iter().map(|r| r.1).sum::<usize>(),
            rows.iter().take(6).map(|(l, n)| format!("{:.2}mm:{n}", *l as f64 / 100.0)).collect::<Vec<_>>()
        );
    }
    let t_mask = std::time::Instant::now();
    if area <= 0.0 {
        return None;
    }
    // Grown by a cell, so the ring the cutter is offset from stands a cell clear of the step: a mask
    // boundary that snapped to the near cell would put the tool's flank back on the step's face.
    let grow_cells: isize = std::env::var("SC_CAM_LEVEL_GROW").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
    let mut grows = mask.clone();
    if grow_cells > 0 {
        let mut cur = mask.clone();
        for _ in 0..grow_cells {
            let mut next = cur.clone();
            for j in j0..j1 {
                for i in i0..i1 {
                    if next[j * nx + i] {
                        continue;
                    }
                    let hit = [(-1_isize, 0_isize), (1, 0), (0, -1), (0, 1)].iter().any(|(di, dj)| {
                        let (x, y) = (i as isize + di, j as isize + dj);
                        x >= 0 && y >= 0 && (x as usize) < nx && (y as usize) < ny && cur[y as usize * nx + x as usize]
                    });
                    if hit {
                        next[j * nx + i] = true;
                    }
                }
            }
            cur = next;
        }
        grows = cur;
    }
    let t_outline = std::time::Instant::now();
    let stands = Region::new(crate::cmd::cam_rest::outline(&grows, &field));
    let bare = Region::new(crate::cmd::cam_rest::outline(&mask, &field));
    let outline_ms = t_outline.elapsed().as_secs_f64() * 1000.0;
    if std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some() {
        eprintln!(
            "  standing-above: {} px mask built in {:.0} ms, outlines+normalize in {outline_ms:.0} ms ({} / {} rings)",
            (i1 - i0) * (j1 - j0),
            t_mask.duration_since(t_start).as_secs_f64() * 1000.0,
            stands.loops().len(),
            bare.loops().len()
        );
    }
    Some(StandingAbove { stands, bare, area, z, at })
}

/// Which reading of a level a clear row is planned on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum LevelWhere {
    /// The level's own loop, with the ground standing above its floor cut out: the ordinary case,
    /// planned byte for byte as it always was.
    Own,
    /// The ground beside the level, which stands at or below the same floor and so may be cut at
    /// it: the level had nowhere for this cutter to stand (see [`level_apron`]).
    Apron,
    /// Neither: the ground standing above the level covers all of it, so a row planned as it
    /// stands would cross the step.
    AsItStands,
}

/// **The room a level clear may actually put its cutter in**, and how it was read.
///
/// One reading, because two callers have to agree about it: the planner that plans the row
/// ([`plan_operation`]) and the planner that decides *whether* a level gets a row at all, in
/// `cam_plan::blank_levels`. That second caller used to measure only the level's own polygon and so
/// refused, as unreachable, levels a millimetre wide that the cutter reaches perfectly well from
/// the air beside them — the fins this part carries at −9.15 and −11.35 mm are exactly that, and
/// `cam.verify` charged every one of them as missed material.
pub(crate) struct LevelRoom {
    /// The ground inside the level's own loop that stands above its floor.
    #[allow(dead_code)]
    pub(crate) stand: StandingAbove,
    /// The level's own area with that ground cut out.
    pub(crate) kept: Region,
    /// The area a row is planned on: `kept`, or the apron around it when `kept` holds no disc of
    /// this cutter.
    pub(crate) room: Region,
    /// Which of the two `room` is.
    #[allow(dead_code)]
    pub(crate) kind: LevelWhere,
}

impl StandingAbove {
    /// **Nothing stands above the floor**: the level is flat, and its own loop is all there is to
    /// keep. The reading a level with no step on it gets, so that the room decision below is made
    /// the same way whether or not the part puts a step in it — a flat rib a millimetre wide has
    /// exactly the same problem a stepped shelf has, and used to be refused for it.
    pub(crate) fn empty() -> Self {
        Self { stands: Region::new(Vec::new()), bare: Region::new(Vec::new()), area: 0.0, z: f64::NEG_INFINITY, at: [f64::NAN; 2] }
    }

    /// **What stands over the level, in figures**: the area of its ground that is under part
    /// material (mm²), the highest surface over it (z in the stock frame) and where that is.
    ///
    /// Read by `cam_plan::blank_levels` to decide whether a level is visible from the machined face
    /// at all: ground under most of a level's loop means the part itself covers it, which no cutter
    /// coming down can reach (see the note there on `b-plan-15-pocket`).
    #[allow(dead_code)]
    pub(crate) fn over(&self) -> (f64, f64, [f64; 2]) {
        (self.area, self.z, self.at)
    }
}

impl LevelRoom {
    /// The widest place a disc of `reach` radius can stand in, mm, and the area it is given. `None`
    /// when there is none: the cutter cannot enter this level at all.
    pub(crate) fn cutter_room(&self, reach: f64) -> Option<(f64, f64)> {
        if self.kept.area().abs() <= 1e-6 || self.room.inflate(-reach).is_empty() {
            return None;
        }
        self.room.max_inscribed_point().map(|(_, half)| (half, self.room.area().abs()))
    }
}

/// Read a level clear's room for a cutter of `reach` radius.
///
/// **A flat level is read by the same rule as a stepped one.** Until this returned `Some` for a
/// level with nothing standing above its floor, a level's own polygon was the whole answer for
/// it, and a polygon narrower than the cutter was refused outright — however much room the ground
/// *beside* it left. The E13g lid's fins at −9.15 and −11.35 mm are bands one to one-and-a-half
/// millimetres wide with lower ground on both sides: every mill in the rack is wider than the
/// band, so every mill was refused, and `cam.verify` charged the whole band as material the
/// program never planned to remove. The cutter does not need the level under its axis; over ground
/// at or below the same floor it is cutting air, so the room is the apron there too.
#[cfg(test)]
pub(crate) fn level_room(job_stock: [f64; 3], region: &Region, part: &cam_verify::Target, floor_z: f64, reach: f64) -> Option<LevelRoom> {
    let stand = standing_above(job_stock, region, part, floor_z).unwrap_or_else(StandingAbove::empty);
    level_room_on(job_stock, region, part, floor_z, reach, stand)
}

/// [`level_room`] with the ground above the floor **already read for this level**.
///
/// [`standing_above`] reads the part row by row over the level's whole bounding box, and its answer
/// depends on the level's floor and nothing else — not on the cutter. A level is asked about once
/// per mounted mill and once more for its finish pass, so reading that raster inside
/// [`level_room`] paid it again for every candidate cutter: on the operator's lid 72 s for a 4000 mm²
/// level, per call. A caller that holds one level reads the ground once and asks here for each reach.
pub(crate) fn level_room_on(job_stock: [f64; 3], region: &Region, part: &cam_verify::Target, floor_z: f64, reach: f64, stand: StandingAbove) -> Option<LevelRoom> {
    let dbg = std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some();
    let t_all = std::time::Instant::now();
    let t = std::time::Instant::now();
    // Flat: nothing inside the loop stands above the floor (an empty `bare`), so `difference`
    // hands the loop back entire and the apron is still consulted below if it cannot hold this
    // cutter — exactly the reading the old `None` arm made.
    let kept = region.difference(&stand.bare).ok()?;
    let t_stand = t.elapsed().as_secs_f64() * 1000.0;
    if dbg {
        eprintln!(
            "    level_room reach {reach:.3}: kept in {t_stand:.0} ms ({} rings, kept {:.2} mm2)",
            region.loops().len(),
            kept.area().abs()
        );
    }
    if kept.area().abs() <= 1e-6 {
        if dbg {
            eprintln!("    level_room reach {reach:.3}: nothing kept, {} ms", t_all.elapsed().as_secs_f64() * 1000.0);
        }
        return Some(LevelRoom { stand, kept: kept.clone(), room: kept, kind: LevelWhere::AsItStands });
    }
    if !kept.inflate(-reach).is_empty() {
        // **The row may hang outward over ground the level below already owns.** Being able to
        // hold the disc *inside* the level is not the end of the question, because the pass does
        // not stay inside: the ground standing above the floor has been cut out of `kept` (a wall's
        // footprint, an island's, the cell-ring `standing_above` keeps), and those cuts leave a
        // notch the offset loop of a pocket cannot enter — the path stays its reach clear of the
        // notch, and the level's own floor at the foot of the wall is never swept. On the operator's
        // cover lid side B this was four failing `missed_material` places at the foot of the bowl's
        // wall and the shelf's step: between 0.88 and 3.45 mm short of the nearest pass, over a
        // level the row's own region contained.
        //
        // The disc does not need the level under its axis: over ground that stands at or below this
        // floor it is cutting air, and the only ground it must keep off — what stands **above** the
        // floor — `standing_above` has already taken out. So the room is the level plus the ground
        // beside it it may cut, out to its own reach ([`level_apron`]), and the pass swings out over
        // the step to take the level's edge off instead of stopping at the notch. The apron is
        // clipped to the floor cell by cell, so hanging outward can never climb the wall.
        let t_apron = std::time::Instant::now();
        // **A level with nothing standing over its floor has no notch to reach into**, and the
        // apron is only for reaching into one: its own loop is already the whole of its ground, so
        // planning it on a wider region would cut ground the level does not own (and spend a
        // raster read finding out). `bare` empty is exactly that level, flat under the machined
        // face — the row keeps its own loop, byte for byte.
        let apron = if stand.bare.area().abs() > 1e-9 {
            level_apron(job_stock, region, part, floor_z, reach)
        } else {
            None
        };
        let apron_ms = t_apron.elapsed().as_secs_f64() * 1000.0;
        let t_bool = std::time::Instant::now();
        let hang = apron
            .and_then(|a| a.difference(&stand.bare).ok())
            .and_then(|a| kept.union(&a).ok());
        let bool_ms = t_bool.elapsed().as_secs_f64() * 1000.0;
        if dbg {
            eprintln!(
                "    level_room reach {reach:.3}: courtyard fits; apron {apron_ms:.0} ms, differences/union {bool_ms:.0} ms, total {:.0} ms",
                t_all.elapsed().as_secs_f64() * 1000.0
            );
        }
        let mut room = match hang {
            Some(room) if room.area().abs() > kept.area().abs() + 1e-6 => room,
            _ => kept.clone(),
        };
        if let Some(over) = level_open_overhang(job_stock, &kept, part, floor_z, reach) {
            if let Ok(u) = room.union(&over) {
                room = u;
            }
        }
        if let Some((with_fingers, _)) = level_fingers(job_stock, &room, part, floor_z, reach) {
            room = with_fingers;
        }
        return Some(LevelRoom { stand, kept: kept.clone(), room, kind: LevelWhere::Own });
    }
    // **Nowhere inside the level for the cutter to stand**, so the ground beside it is the room:
    // grow by full cutter diameter (`2 * reach + cell`) into strictly safe lower ground so even a
    // narrow 0.5 mm terrace beside a deeper pocket can hold a full disc of this cutter.
    let t_apron = std::time::Instant::now();
    let cell = part.cell_mm.max(1e-3);
    let apron = level_apron_dist(job_stock, region, part, floor_z, 2.0 * reach + cell)
        .and_then(|a| a.difference(&stand.bare).ok());
    let apron_ms = t_apron.elapsed().as_secs_f64() * 1000.0;
    if dbg {
        eprintln!(
            "    level_room reach {reach:.3}: apron-only path {apron_ms:.0} ms, total {:.0} ms",
            t_all.elapsed().as_secs_f64() * 1000.0
        );
    }
    match apron {
        Some(a) if !a.inflate(-reach).is_empty() => Some(LevelRoom { stand, kept, room: a, kind: LevelWhere::Apron }),
        _ => Some(LevelRoom { stand, kept: kept.clone(), room: kept, kind: LevelWhere::AsItStands }),
    }
}

/// **Where a level clear may put its cutter**: the level's own area plus the ground beside it that
/// already stands at or below this floor.
///
/// A level's polygon is a height-field reading — "the cells whose surface *is* this level" — and
/// that is not a machining statement. On a relief the same level is frequently a band one to two
/// millimetres wide with **lower** ground on both sides, or a wedge running out beside a step, and a
/// row planned on the polygon alone has its region eroded by the cutter's radius before any path
/// exists: `plan-17-pocket` on the E13g lid was planned on 28.14 mm² and had **0.75 mm²** left after
/// the erosion, so it could not cut the level it was named for and `cam.verify` charged every
/// millimetre of it — 257 places on side A of the pinned job.
///
/// The cutter does not need the level under its axis. Over ground that stands at or below this
/// floor it is cutting air (or roughing material its own level's row will finish), and the only
/// thing it must keep off is ground that stands **above** this floor — which
/// [`standing_above`] already cuts out. So the row gets the level **grown by the cutter's reach**,
/// clipped to ground at or below the floor: enough room for the disc to stand beside the band and
/// take its edge off, and no more. `None` when the level itself is empty here.
pub(super) fn level_apron(job_stock: [f64; 3], region: &Region, part: &cam_verify::Target, floor_z: f64, reach: f64) -> Option<Region> {
    level_apron_dist(job_stock, region, part, floor_z, reach)
}

/// Like [`level_apron`], growing outward by `grow_dist` mm into strictly safe lower/flush ground.
/// Outside `region`, cells adjacent (8-connected) to any outside raised wall (`surface > ceil`)
/// are held back by one cell so 0.5 mm heightmap quantization can never encroach on a raised wall.
pub(super) fn level_apron_dist(job_stock: [f64; 3], region: &Region, part: &cam_verify::Target, floor_z: f64, grow_dist: f64) -> Option<Region> {
    level_apron_inner(job_stock, region, part, floor_z, grow_dist, false)
}

/// **Safe overhang across open step edges between pockets-within-pockets.**
///
/// Whenever a shallower level pocket borders a deeper pocket (surface strictly below
/// `floor_z - GOUGE_TOL_MM`, or open air), extending the shallower pocket outward into the deeper
/// pocket by `reach + 0.35 mm` lets the wider roughing cutter walk cleanly past the shared step
/// edge. That eliminates the 0.1–0.3 mm razor-thin foil walls and external corner-radius spikes
/// that otherwise stand between adjacent/nested pockets and force a smaller tool to slowly clear
/// material the larger tool could easily have removed.
///
/// Only grows into strictly deeper/open ground (`!surface.is_finite() || surface <= floor_z - 0.05`)
/// and holds 1 cell clear of every raised wall outside `kept`, so blind pockets surrounded by
/// higher walls are completely untouched (`None`).
pub(super) fn level_open_overhang(job_stock: [f64; 3], kept: &Region, part: &cam_verify::Target, floor_z: f64, reach: f64) -> Option<Region> {
    if kept.is_empty() || reach <= 1e-9 || std::env::var_os("SC_CAM_NO_OPEN_OVERHANG").is_some() {
        return None;
    }
    level_apron_inner(job_stock, kept, part, floor_z, reach + 0.35, true)
}

fn level_apron_inner(
    job_stock: [f64; 3],
    region: &Region,
    part: &cam_verify::Target,
    floor_z: f64,
    grow_dist: f64,
    strictly_lower_only: bool,
) -> Option<Region> {
    let b = region.bounds()?;
    let cell = part.cell_mm.max(1e-3);
    let field = crate::cmd::cam_field::Field::at_cell(job_stock, cell);
    let [cw, ch] = field.cell_size();
    let (nx, ny) = (field.nx, field.ny);
    let (w, h) = (field.width, field.height);
    let k = ((grow_dist / cell).ceil() as isize).max(1);
    let i0 = (((b.min.x + w / 2.0) / cw).floor() as isize - k - 2).max(0) as usize;
    let mut i1 = (((b.max.x + w / 2.0) / cw).ceil() as isize + k + 3).clamp(0, nx as isize) as usize;
    let j0 = (((b.min.y + h / 2.0) / ch).floor() as isize - k - 2).max(0) as usize;
    let mut j1 = (((b.max.y + h / 2.0) / ch).ceil() as isize + k + 3).clamp(0, ny as isize) as usize;
    if i1 <= i0 {
        i1 = (i0 + 1).min(nx);
    }
    if j1 <= j0 {
        j1 = (j0 + 1).min(ny);
    }
    let ceil = floor_z + cam_verify::GOUGE_TOL_MM;
    let lower_ceil = floor_z - cam_verify::GOUGE_TOL_MM;
    let t_start = std::time::Instant::now();
    let inside = region_cell_mask(region, &field, i0, i1, j0, j1);
    // Precompute raised-wall mask over the local window so the 8-neighbor wall guard is O(1)/cell.
    let mut raised = vec![false; nx * ny];
    let mut mask = vec![false; nx * ny];
    let mut any = false;
    let mut any_raised = false;
    for j in j0..j1 {
        let y = -h / 2.0 + (j as f64 + 0.5) * ch;
        for i in i0..i1 {
            let x = -w / 2.0 + (i as f64 + 0.5) * cw;
            let surface = part.at(x, y);
            let is_raised = surface.is_finite() && surface > ceil;
            raised[j * nx + i] = is_raised;
            if is_raised {
                any_raised = true;
            }
            if inside[j * nx + i] && !is_raised {
                mask[j * nx + i] = true;
                any = true;
            }
        }
    }
    let t_mask = std::time::Instant::now();
    // For open-edge overhang (`strictly_lower_only`), only extend a recessed level that actually
    // has raised walls nearby (a pocket-within-a-pocket); an isolated flat mesa with no raised
    // walls anywhere around it keeps its own loop untouched.
    if !any || (strictly_lower_only && !any_raised) {
        return None;
    }
    let mut cur = mask.clone();
    let mut grew_any = false;
    for _ in 0..k {
        let mut next = cur.clone();
        for j in j0..j1 {
            for i in i0..i1 {
                if next[j * nx + i] {
                    continue;
                }
                let hit = [(-1_isize, 0_isize), (1, 0), (0, -1), (0, 1)].iter().any(|(di, dj)| {
                    let (x, y) = (i as isize + di, j as isize + dj);
                    x >= 0 && y >= 0 && (x as usize) < nx && (y as usize) < ny && cur[y as usize * nx + x as usize]
                });
                if !hit {
                    continue;
                }
                if raised[j * nx + i] {
                    continue;
                }
                if strictly_lower_only {
                    let x = -w / 2.0 + (i as f64 + 0.5) * cw;
                    let y = -h / 2.0 + (j as f64 + 0.5) * ch;
                    let surface = part.at(x, y);
                    // Only overhang into a strictly deeper PART surface (another pocket floor),
                    // never into open air outside the part's silhouette (`!surface.is_finite()`),
                    // which belongs to the outer contour and holding skin/tabs.
                    if !surface.is_finite() || surface > lower_ceil {
                        continue;
                    }
                }
                // Wall-safety guard (both apron and open-overhang): never grow into a cell touching
                // any raised wall (8-connected), so heightfield quantization never encroaches on a
                // standing cylinder, boss, or pocket wall.
                let touches_raised = (-1_isize..=1).any(|dj| {
                    (-1_isize..=1).any(|di| {
                        if di == 0 && dj == 0 {
                            return false;
                        }
                        let (nx_i, ny_j) = (i as isize + di, j as isize + dj);
                        nx_i >= 0
                            && ny_j >= 0
                            && (nx_i as usize) < nx
                            && (ny_j as usize) < ny
                            && raised[ny_j as usize * nx + nx_i as usize]
                    })
                });
                if touches_raised {
                    continue;
                }
                next[j * nx + i] = true;
                grew_any = true;
            }
        }
        cur = next;
    }
    if !grew_any {
        return if strictly_lower_only { None } else { Some(region.clone()) };
    }
    // Preserve exact B-Rep walls of `region`: trace only the grown apron cells (strictly clear of
    // every raised wall), bridge the pixel seam by +0.02 mm, and union with the exact `region`
    // when building a full apron (`!strictly_lower_only`). For `strictly_lower_only`, the caller
    // already unions the returned overhang with `kept`, so include only safe (non-wall-adjacent)
    // overlap cells into `mask`.
    let mut ov = vec![false; nx * ny];
    for j in j0..j1 {
        for i in i0..i1 {
            let idx = j * nx + i;
            if cur[idx] && !mask[idx] {
                ov[idx] = true;
                for (di, dj) in [(-1_isize, 0_isize), (1, 0), (0, -1), (0, 1)] {
                    let (nx_i, ny_j) = (i as isize + di, j as isize + dj);
                    if nx_i >= 0 && ny_j >= 0 && (nx_i as usize) < nx && (ny_j as usize) < ny {
                        let nidx = ny_j as usize * nx + nx_i as usize;
                        if mask[nidx] {
                            let n_touches_raised = (-1_isize..=1).any(|rdj| {
                                (-1_isize..=1).any(|rdi| {
                                    let (rx, ry) = (nx_i + rdi, ny_j + rdj);
                                    rx >= 0
                                        && ry >= 0
                                        && (rx as usize) < nx
                                        && (ry as usize) < ny
                                        && raised[ry as usize * nx + rx as usize]
                                })
                            });
                            if !n_touches_raised {
                                ov[nidx] = true;
                            }
                        }
                    }
                }
            }
        }
    }
    let t_outline = std::time::Instant::now();
    let grown_reg = Region::new(crate::cmd::cam_rest::outline(&ov, &field));
    let out = if strictly_lower_only {
        if grown_reg.is_empty() { return None; }
        grown_reg
    } else if grown_reg.is_empty() {
        region.clone()
    } else {
        // Tiny 0.02 mm seam overlap (still >= 0.13 mm clear of every raised wall) ensures a
        // watertight Clipper union with `region` even on narrow shelves.
        let bridged = grown_reg.inflate(0.02);
        let merged = region.union(&bridged).unwrap_or_else(|_| region.clone());
        if merged.is_empty() { return None; }
        merged
    };
    if std::env::var_os("SC_CAM_LEVEL_DEBUG").is_some() {
        eprintln!(
            "  level-apron dist {grow_dist:.3} lower_only={strictly_lower_only}: {} px mask in {:.0} ms, grow in {:.0} ms, outline+normalize in {:.0} ms ({} rings), area {:.0} mm2",
            (i1 - i0) * (j1 - j0),
            t_mask.duration_since(t_start).as_secs_f64() * 1000.0,
            t_outline.duration_since(t_mask).as_secs_f64() * 1000.0,
            t_outline.elapsed().as_secs_f64() * 1000.0,
            out.loops().len(),
            out.area().abs()
        );
    }
    Some(out)
}

/// **The fingers of a level that no disc of this cutter can stand inside, and the ground beside them
/// it can stand on instead.**
///
/// A level row is planned on the level's own ground, and on a relief that ground is not all of one
/// width: the E13g lid leaves bands one to two millimetres wide below its −7.75 mm and −14.55 mm
/// shelves, and the widest mill that fits the level's *widest* place is several times that wide.
/// The ring planner cuts inside the region's own wall offset, so a finger narrower than the cutter
/// is never entered: the passes stop at its mouth and the material over the whole finger stays
/// standing, while a pass standing **beside** it — on ground that already stands at or below the
/// same floor, where the disc is cutting air — would sweep its top off.
///
/// That is room, not a rack limit: the cutter is wide for the finger, not too wide for the ground
/// beside it, and the same reading an orphan level gets ([`level_apron`]) finds it. Applied here to
/// the part of the level the cutter's own opening cannot reach:
///
/// * the level less the cutter's opening (`erode(r)` then `inflate(r)`) is what no disc of this
///   cutter can stand inside;
/// * the corner shadow the check excuses (`r(√2 − 1)` round the reachable part) is dropped, so a
///   square corner — which every pocket has — is not a finger;
/// * each remaining piece is grown by [`level_apron`] into ground at or below the floor, and kept
///   only when that ground holds a disc **outside** the level: at a level's straight edge the
///   ground beside it is either ground above the floor (clipped away) or another level's air, and
///   the second is what a terrace rim needs.
///
/// Returns the level's own area unioned with the aprons it earned, and the finger area that made it
/// worth doing. `None` when no piece qualifies, which is every ordinary level.
pub(super) fn level_fingers(job_stock: [f64; 3], kept: &Region, part: &cam_verify::Target, floor_z: f64, reach: f64) -> Option<(Region, f64)> {
    if kept.is_empty() || reach <= 1e-9 {
        return None;
    }
    // **An A/B switch.** `SC_CAM_NO_LEVEL_FINGERS` turns the finger laps off without editing the
    // tree, so a program that moved can be attributed to them or ruled out — the same purpose
    // `SC_CAM_LEVEL_KEEP` serves for the level list. Off by default and it changes nothing.
    if std::env::var_os("SC_CAM_NO_LEVEL_FINGERS").is_some() {
        return None;
    }
    let opening = kept.erode(reach).inflate(reach);
    let stranded = kept.difference(&opening).ok()?;
    if stranded.area().abs() <= 1e-9 {
        return None;
    }
    // The corner shadow of what the cutter **can** reach is its own radius's business, not a
    // finger: the check says the same thing (`FILLET_SHADOW`), and without this every pocket corner
    // in the job would qualify.
    let shadow = opening.inflate(LEVEL_FINGER_SHADOW * reach);
    let fingers = stranded.difference(&shadow).ok()?;
    if fingers.area().abs() <= LEVEL_FINGER_MM2 {
        return None;
    }
    let mut room = kept.clone();
    let mut earned = 0.0_f64;
    for (index, ring) in fingers.loops().iter().enumerate() {
        if fingers.is_hole(index) || ring.len() < 3 {
            continue;
        }
        let piece = Region::new(vec![ring.clone()]);
        let area = piece.area().abs();
        if area <= LEVEL_FINGER_MM2 {
            continue;
        }
        let cell = part.cell_mm.max(1e-3);
        let Some(apron) = level_apron_dist(job_stock, &piece, part, floor_z, 2.0 * reach + cell) else { continue };
        // **Ground beside it, and enough of it to be room.** A level standing against a step gets
        // nothing here — the apron is clipped at the step — while one standing over lower ground
        // gets a strip a cutter's reach wide on each side, which is exactly the room the disc needs
        // to bring its flank over the band. Measure the strip itself: asking the *strip* to hold a
        // whole disc is asking for two reach-widths, which the apron (grown by one) never gives.
        let Ok(beyond) = apron.difference(kept) else { continue };
        if beyond.area().abs() <= LEVEL_FINGER_MM2 {
            continue;
        }
        match room.union(&apron) {
            Ok(unioned) => {
                room = unioned;
                earned += area;
            }
            Err(_) => return None,
        }
    }
    if earned <= LEVEL_FINGER_MM2 {
        return None;
    }
    Some((room, earned))
}

/// The smallest finger of a level worth planning a lap beside, mm²: below this it is a rounding
/// artefact of the offsets, not a band the part left standing.
const LEVEL_FINGER_MM2: f64 = 0.20;

/// The check's own corner-shadow share, `√2 − 1` of the cutter's radius (`cam_verify`'s
/// `FILLET_SHADOW`): material within it of a place the cutter reached is the fillet a round tool
/// leaves in a corner, and no row can take it either.
const LEVEL_FINGER_SHADOW: f64 = std::f64::consts::SQRT_2 - 1.0;

/// What a level clear says when it earned a lap beside its own fingers: which tool, how much of the
/// level could not be entered, and the ground it was given instead.
fn level_fingers_note(floor_z: f64, tool: &str, fingers_mm2: f64, room: &Region, level: &Region) -> String {
    format!(
        "this level at z = {floor_z:.2} mm leaves {fingers_mm2:.2} mm² of its own ground in fingers narrower than the {tool}: no disc of it can stand inside them, \
         so the row is planned on {room:.2} mm² — the level's {level:.2} mm² plus the ground beside those fingers that already stands at or below this floor, \
         where the same pass is cutting air — and their tops come off from the side",
        room = room.area().abs(),
        level = level.area().abs(),
    )
}

/// What a level clear says when it was planned on **the ground beside its own level**, because the
/// level itself had nowhere for the cutter to stand: the tool that cannot get in, and the room it was
/// given instead.
fn level_apron_note(floor_z: f64, tool: &str, stand: &StandingAbove, level: &Region, room: &Region) -> String {
    // **Why the level has nowhere to stand, said in the reading that found it.** A stepped level
    // loses its room to the ground standing above its floor; a flat one loses it to its own width,
    // and the two sentences must not be swapped — "0.00 mm² of ground stands above it" would read
    // as a mistake rather than a measurement.
    let lost = if stand.area > 0.0 {
        format!(
            "with the {stand:.2} mm² of ground that stands above its floor at z = {floor_z:.2} mm taken out of it",
            stand = stand.area
        )
    } else {
        format!(
            "and on its floor at z = {floor_z:.2} mm nothing stands above it at all, the loop being simply narrower than the cutter"
        )
    };
    format!(
        "this level's own loop is {level:.2} mm², and {lost} there is nowhere in it for the {tool} to stand: the row is therefore planned on the {room:.2} mm² of ground beside it that this floor may cut — \
         lower ground, where the same pass is cutting air — so the level's own edge still comes off",
        level = level.area().abs(),
        room = room.area().abs(),
    )
}

/// The refusal for a level clear whose whole loop stands above its floor: there is nothing on this
/// side of the step left to cut, and cutting it at all would go through the part.
fn level_all_standing_refusal(id: &str, face_index: usize, floor_z: f64, stand: &StandingAbove) -> String {
    format!(
        "`{id}` clears face {face_index}'s level at z = {floor_z:.2} mm, and the part's own surface stands above that floor over the whole \
         loop: at ({x:.2}, {y:.2}) mm it is at z = {z:.2} mm, {above:.2} mm higher. A pocket cuts one depth over one loop, so there is nothing \
         here it could cut without going through the part: give it a floor at z = {z:.2} mm (depth {depth:.2} mm), or leave this level to the \
         row that clears it",
        x = stand.at[0],
        y = stand.at[1],
        z = stand.z,
        above = stand.z - floor_z,
        depth = -stand.z,
    )
}

/// What a level clear says when it leaves ground standing: the loop, the step, and the two depths.
fn level_standing_note(floor_z: f64, tool: &str, stand: &StandingAbove) -> String {
    format!(
        "the loop crosses a step: at ({x:.2}, {y:.2}) mm the part's own surface stands at z = {z:.2} mm, {above:.2} mm above this level's \
         floor at z = {floor_z:.2} mm, so the {area:.2} mm² of the loop that runs over it is left standing and the {tool} stops at the step \
         — that ground is cleared by the row that clears its own level",
        x = stand.at[0],
        y = stand.at[1],
        z = stand.z,
        above = stand.z - floor_z,
        area = stand.area,
    )
}

/// At the perimeter the cutter centre is only one cutting radius from the
/// wall. A wide opening gives no extra clearance at that point.
pub(crate) fn wall_relief(tool: &JobTool) -> f64 {
    if tool.shank.is_finite() && tool.shank > 0.0 {
        ((tool.tool.diameter - tool.shank) * 0.5).max(0.0)
    } else {
        0.0
    }
}

/// Compare accumulated depth below live surrounding stock with the resolved
/// flute length. A short stepdown does not shorten the wall.
pub(super) fn flute_depth_refusal(id: &str, op: &str, tool: &JobTool, floor: f64, wall_top: f64) -> Option<String> {
    // Drills are the exception the trade already knows: a peck cycle clears the chips, and a
    // drill's shank is turned down below its flutes exactly so the hole may be deeper than they
    // are (see `material_floor`). Only a side cut needs its flutes over the whole depth.
    if !matches!(op, "pocket" | "adaptive" | "contour" | "trace" | "face" | "engrave" | "vcarve" | "deburr" | "rest") {
        return None;
    }
    let flute = tool.tool.flute_length;
    // `wall_top` (<= 0.0) is the highest standing stock surface within shank clearance of this
    // cut: if earlier operations already cleared the entire surrounding surface down to e.g.
    // z = -16.50 mm, cutting a 1.36 mm deep groove to -17.86 mm only engages 1.36 mm of flute,
    // not 17.86 mm! If an uncut wall at z = 0 stands within shank clearance, `wall_top` is 0.0
    // and the full depth from the blank top is judged against the flutes.
    let engaged = (floor + wall_top.min(0.0)).max(0.0);
    if engaged <= flute + 1e-6 {
        return None;
    }
    if wall_relief(tool) + 1e-9 >= cam_core::ops::SHANK_CLEARANCE_MM {
        return None;
    }
    Some(format!(
        "`{id}` cuts to {floor:.2} mm below the top of the blank ({engaged:.2} mm below the surrounding surface at z = {wall_top:.2} mm) and T{n}'s flutes are {flute:.2} mm long, so the cutter body above          them is {over:.2} mm into the wall at the floor of the cut: the flutes cannot clear their own chips over that depth, and a          pass that steps down inside the flute still accumulates past it. Give this operation a cutter with at least {engaged:.2} mm of          flute, or cut to {flute:.2} mm here and take the rest from another setup",
        n = tool.number,
        over = engaged - flute,
    ))
}

/// The refusal for a contour whose one depth cuts through the surface the part keeps under it.
///
/// The allowed depth is named twice on purpose: as a `depth` — millimetres below the top of the
/// stock, which is the number `cam.toolpath.add` takes — and as the `z` it lands on, which is the
/// number the program and `cam.verify` speak in. On the pinned E13g job the loop runs at
/// z = -9.50 mm, the slot floor under it is z = -4.15 mm, and the cutter is 5.35 mm inside the part
/// over ~75 mm of cut; the allowed depth there is 4.15 mm (3.65 mm below the face, which stands at
/// z = -0.50 mm).
fn contour_depth_refusal(id: &str, depth: f64, face_z: f64, under: &cam_verify::Under) -> String {
    let allowed = -under.surface;
    let below_face = face_z - under.surface;
    let what = if under.through {
        format!("the part keeps a floor there whose underside is z = {:.2} mm, and the cut passes {:.2} mm below it", under.surface, under.into)
    } else {
        format!("the part's own surface there is z = {:.2} mm, so the cutter is {:.2} mm below it", under.surface, under.into)
    };
    if allowed < MIN_CUT_MM {
        return format!(
            "`{id}` would cut {into:.2} mm into the part: at ({x:.2}, {y:.2}) mm its loop runs at z = {z:.2} mm, and {what}. \
             A contour takes one depth for the whole loop, and there is no depth at all that is correct everywhere on this \
             one: the surface it crosses stands at the top of the stock itself, so the blank this job was given has no \
             material over it to cut. Give the job a thicker `stock`, or finish this part from another setup",
            into = under.into,
            x = under.at[0],
            y = under.at[1],
            z = under.at[2],
        );
    }
    format!(
        "`{id}` would cut {into:.2} mm into the part: at ({x:.2}, {y:.2}) mm its loop runs at z = {z:.2} mm, and {what}. \
         A contour takes one depth for the whole loop, and this loop crosses a step in the part's surface, so one depth \
         cannot be right on both sides of it: the depth this floor allows is {allowed:.2} mm (z = {surface:.2} mm, \
         {below_face:.2} mm below the face at z = {face_z:.2} mm), and this operation asks for {depth:.2} mm. Give it \
         {allowed:.2} mm, or finish the rest of that profile on a second setup — a contour cuts the whole loop it is given \
         at one depth, and this build has no way to split one loop between two depths",
        into = under.into,
        x = under.at[0],
        y = under.at[1],
        z = under.at[2],
        surface = under.surface,
        below_face = below_face,
        face_z = face_z,
        depth = depth,
    )
}

/// **Cut a loop that crosses a step in the pieces it has to be cut in — before refusing it.**
///
/// A contour takes one depth for the whole loop it is given, and where the loop crosses a step in
/// the part's own surface no one depth is right: the pass is either a gouge on the shallow side or
/// a cut that never reaches the floor on the deep one. This build used to refuse that outright and
/// send the operator to a second setup; his answer was to pull the path out of a temporary contour
/// and hand it back as several traces (t_e0c65216). The split is what he was doing by hand:
/// [`cam_step`](crate::cmd::cam_step) reads the surface under the loop, cuts the loop at
/// the points where it crosses, and hands each piece the depth that is right for it — the part's own
/// surface where it is over the part, the floor that was asked for where it is over nothing.
///
/// Each piece is planned with the **trace** planner at `side`, so the cutter's centre runs exactly
/// where the contour's would have, one radius off the wall; the pieces are then joined into the one
/// operation the job already had, so the post, the setup sheet and `cam.verify` see one row. `Ok(None)`
/// is a loop that reads as one level after all (nothing to split, and the caller's own refusal or
/// plan stands); `Err(why)` is a split that was attempted and failed, naming the intersections.
#[allow(clippy::too_many_arguments)]
fn split_crossing_contour(
    job: &CamJob,
    job_tool: &JobTool,
    settings: Settings,
    floor: f64,
    outer: &Region,
    part: &cam_verify::Target,
    outside: bool,
    entry: cam_core::entry::EntryMode,
    ramp_angle: f64,
    stock: Option<&StockModel>,
    id: &str,
) -> std::result::Result<Option<(Operation, String)>, String> {
    // Refuse automatic splitting when the region has multiple disconnected exterior loops so
    // extra exterior loops are never silently dropped.
    let loops = outer.loops();
    let exteriors: Vec<&Vec<P2>> = loops
        .iter()
        .enumerate()
        .filter(|(i, ring)| !outer.is_hole(*i) && ring.len() >= 3)
        .map(|(_, ring)| ring)
        .collect();
    if exteriors.len() != 1 {
        return Ok(None);
    }
    let ring = exteriors[0];
    let reading = crate::cmd::cam_step::split(ring, part, -floor, part.cell_mm);
    let split = match reading {
        crate::cmd::cam_step::Reading::OneLevel => return Ok(None),
        crate::cmd::cam_step::Reading::Defeated(why) => return Err(why),
        crate::cmd::cam_step::Reading::Split(split) => split,
    };
    // Which side of the direction of travel is **outside** the part: left of a counter-clockwise
    // loop, right of a clockwise one. The pieces are walked the way the loop was, so the offset that
    // puts the cutter beside the wall is the same one on every piece.
    let mut doubled = 0.0;
    for i in 0..ring.len() {
        let p = ring[i];
        let q = ring[(i + 1) % ring.len()];
        doubled += p.x * q.y - q.x * p.y;
    }
    let ccw = doubled > 0.0;
    let side = match (outside, ccw) {
        (true, true) => cam_core::ops::trace::TraceSide::Right,
        (true, false) => cam_core::ops::trace::TraceSide::Left,
        (false, true) => cam_core::ops::trace::TraceSide::Left,
        (false, false) => cam_core::ops::trace::TraceSide::Right,
    };
    // For an outside split contour, probe the exterior cutter swath (`outer.inflate(diameter)`),
    // not just the interior region (which may already be cleared deeper than the exterior stock).
    let probe_region = if outside { outer.inflate(job_tool.tool.diameter) } else { outer.clone() };
    let start_surface = highest_surface(stock, &probe_region);
    let mut merged: Option<Operation> = None;
    for (k, piece) in split.pieces.iter().enumerate() {
        let one = format!("{id}-{}", k + 1);
        let path: Vec<Prim> = piece.pts.windows(2).map(|w| Prim::line(w[0], w[1])).collect();
        if path.is_empty() {
            continue;
        }
        let mut req = TraceRequest::new(one, &job_tool.tool, settings, &path, piece.floor_z);
        req.side = side;
        req.material = job.material.clone();
        req.arcs = false;
        req.entry = entry;
        req.ramp_angle_deg = ramp_angle;
        // A profile leaves the other side of its loop in air, so there is no gorge for a shank to
        // bear on — the same reading the contour's own reach makes.
        req.reach = Reach { surface: start_surface, clearance: f64::INFINITY, ..Reach::default() };
        let op = cam_core::ops::trace::plan(&req).map_err(|e| {
            format!(
                "segment {} of the split — {:.1} mm of loop at {:.2} mm deep — could not be planned: {e}",
                k + 1,
                piece.length_mm(),
                piece.depth_mm()
            )
        })?;
        match merged.as_mut() {
            None => merged = Some(op),
            Some(m) => m.segments.extend(op.segments),
        }
    }
    // The row keeps the id the operation was added under: its placement, its comments in the
    // program and `cam.path` all look it up by that, and a merged operation called `flange-1`
    // would be one the job does not hold.
    Ok(merged.map(|mut m| {
        m.id = id.to_string();
        (m, split.words())
    }))
}

/// The surface a cut into `region` starts from, mm in the stock frame: the highest surface standing
/// anywhere over it, which is the material the cut has to come down through. `None` — a caller with
/// no sequence in hand — is the blank's top.
fn highest_surface(stock: Option<&StockModel>, region: &Region) -> f64 {
    stock.map_or(0.0, |s| s.highest_surface_in(region))
}

/// The same, under a set of hole centres: the highest surface any of them opens on, which is the
/// one the operation's flute reach has to cover. `None` is the blank's top.
fn highest_surface_under(stock: Option<&StockModel>, centres: impl Iterator<Item = P2>) -> f64 {
    match stock {
        // `NEG_INFINITY` to start, not `0.0`: surfaces are at or below the blank's top, so a fold
        // seeded at zero silently discards every cut surface and measures every hole from the
        // pristine blank — the very error this model exists to end. The model's own method holds
        // that rule once, so the row's quoted surface and the check's surface cannot disagree.
        Some(s) => s.highest_surface_under(centres),
        None => 0.0,
    }
}

/// **The underside of the material a hole cuts through**, mm in the stock frame.
///
/// A through hole is commanded past the part's own underside — it has to break out — and on the
/// E13g blank the part stands 0.9 mm off the table, so the row's depth reaches the blank's floor
/// while the cut through material ends at the part's. The flutes cover the material, not the air
/// under it. The reading is the **lowest** underside the part has in the mouth (the worst case for
/// reach) and `-stock` when the map knows of none: that is a hole through the whole blank, and
/// then there is nothing but material to the table.
fn material_floor(part: Option<&cam_verify::Target>, holes: &[Hole], stock: f64) -> f64 {
    let mut bottom = -stock;
    if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
        eprintln!("material_floor: part={} holes={} stock={stock}", part.is_some(), holes.len());
    }
    let Some(part) = part else { return bottom };
    // The centre of a hole is the hole itself — no part surface — so the reading has to come from
    // the wall: a ring just **outside** the mouth, the material the cutter is actually in. Inside
    // the mouth (`r * 0.9`) every sample lies in the void, `floor_at` answers `NEG_INFINITY` for
    // all of them, and the clamp below never fires — which measured every hole from the blank's
    // underside again, the very error this reader exists to end.
    const AROUND: [(f64, f64); 8] = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7)];
    for hole in holes {
        let r = (hole.diameter / 2.0).max(0.05);
        for (dx, dy) in std::iter::once((0.0, 0.0)).chain(AROUND) {
            let at = part.floor_at(hole.centre.x + dx * r * 1.1, hole.centre.y + dy * r * 1.1);
            if std::env::var_os("CAM_DEBUG_STOCK").is_some() {
                eprintln!(
                    "  hole {} r={r:.2} at ({:.2},{:.2}) floor_at={at}",
                    hole.diameter,
                    hole.centre.x + dx * r * 1.1,
                    hole.centre.y + dy * r * 1.1
                );
            }
            if at.is_finite() {
                bottom = bottom.min(at);
            }
        }
    }
    bottom
}

/// The depth a **cone** operation really cuts, mm below the surface, worked out before it is
/// planned — so that "deeper than the blank" or "past the Z travel" is a refusal with a number in
/// it rather than a program the planner had already built.
///
/// * an `engrave` states a groove `width` (and the depth follows, `(width/2 − tip_radius) /
///   tan(α/2)`) or a `depth` (and the width follows);
/// * a `vcarve`'s depth is the region's own: the largest circle that fits in it, `R`, gives
///   `(R − tip_radius) / tan(α/2)`, capped by a caller's `flat_depth` and by the bit's flute.
///
/// `None` when the caller has not said enough yet for the number to exist — an engrave with
/// neither a width nor a depth — which is the planner's refusal to make in its own words.
fn derived_depth(t: &JobTool, spec: &solidcraft_doc::cam::CamOperation, region: &Region) -> Option<f64> {
    let tool = &t.tool;
    match spec.op.trim().to_ascii_lowercase().as_str() {
        "engrave" => match (spec.width, spec.depth) {
            (Some(w), None) => tool.depth_for_width(w),
            (_, Some(d)) => Some(d),
            // Neither stated: the planner has no depth to check because it has none to cut. The
            // engrave planner refuses the request in its own words, naming the two numbers.
            (None, None) => None,
        },
        "vcarve" => {
            let wanted = tool.depth_for_half_width(cam_core::ops::offset_at_which_empty(region))?;
            let cap = spec.flat_depth.filter(|d| d.is_finite() && *d > 0.0).unwrap_or(f64::INFINITY).min(tool.flute_length);
            Some(wanted.min(cap))
        }
        _ => None,
    }
}

/// Whether this operation walks a boundary that is **not part of the face**: a `contour` cutting
/// `outside` a polygon it draws.
///
/// Named once, here, because two readers depend on the same answer: the region resolution
/// (`plan_operation`, above) and the ring a release cut walks. A contour's polygon is the release
/// cut's ring — the part's silhouette on a part whose machined face is narrower than the body —
/// and `side: outside` is what says the cutter rides beside it, so the cut clears the part instead
/// of running through it. Anything else that names a polygon means "this much of the face", and
/// keeps the on-face test.
fn names_a_release_ring(spec: &solidcraft_doc::cam::CamOperation) -> bool {
    let Some(region) = &spec.region else { return false };
    // The part's own ring, stated by name instead of drawn: the planner refuses any other operation
    // from taking it, and a ring cut from the inside would pass through the part, so a silhouette
    // region is a release ring however the row was spelled.
    if region.silhouette {
        return true;
    }
    if !region.loops.is_empty() || region.polygon.is_empty() {
        return false;
    }
    spec.side.as_deref().is_some_and(|s| s.trim().eq_ignore_ascii_case("outside"))
}

/// The region an area-clearing operation of a setup clears, in the stock frame. `None` is a face
/// this caller has no loops for, and then nothing is claimed about it.
///
/// **The placement's own `area` comes first**, because it is the region the operation was actually
/// planned from. On a level that is the face with its hole mouths filled in
/// ([`crate::cmd::cam_plan::level_region`]) — the region the pocket really sweeps — so the stock
/// this model advances agrees with the program about whether the mouths were taken, and the holes
/// planned after that pocket are measured from the floor it leaves and not from the blank's top.
/// The loop ordinals are only a fallback for a placement that carries no area: a
/// polygon (`region: {polygon: …}`) and a sketch name no ordinals at all, so re-deriving from them
/// fell back to the *whole face* and claimed the face was cleared when one 12 × 16 mm rectangle had
/// been (t_4102ca24). `take_material` reads every row of the program through here, so that one
/// wrong claim made `cam.edges` report the plate's 140 mm perimeter as the pocket's rim, put a
/// bore's mouth 3 mm low, and planned every deburr of that rim 3 mm above the edge.
pub(super) fn cleared_region(job: &CamJob, place: &OpPlacement, area: Option<&FaceArea>) -> Option<Region> {
    let dbg = std::env::var_os("SC_RIM_DEBUG").is_some();
    let out = cleared_region_inner(job, place, area, dbg);
    out
}

fn cleared_region_inner(job: &CamJob, place: &OpPlacement, area: Option<&FaceArea>, dbg: bool) -> Option<Region> {
    if !place.area.is_empty() {
        if dbg {
            eprintln!("cleared_region: place.area {} loops", place.area.loops().len());
            for (i, l) in place.area.loops().iter().enumerate() {
                let xs = l.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
                let xe = l.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
                let ys = l.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
                let ye = l.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
                eprintln!("  area loop {} n={} hole={} bbox {:.2}x{:.2}", i + 1, l.len(), place.area.is_hole(i), xe - xs, ye - ys);
            }
        }
        return Some(place.area.clone());
    }
    if place.region.loops.is_empty() {
        return Some(match area {
            Some(a) => a.region.clone(),
            None => job.region.clone(),
        });
    }
    let loops = match area {
        Some(a) => &a.loops,
        None => &job.loops,
    };
    let rings: Vec<Vec<P2>> = place
        .region
        .loops
        .iter()
        .filter_map(|o| usize::try_from(*o).ok().and_then(|i| i.checked_sub(1)).and_then(|i| loops.loop_at(i)).map(<[P2]>::to_vec))
        .collect();
    if dbg {
        eprintln!("cleared_region: ordinals {:?} -> {} rings of {}", place.region.loops, rings.len(), loops.len());
        for i in 0..loops.len() {
            let Some(l) = loops.loop_at(i) else { continue };
            let xs = l.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
            let xe = l.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
            let ys = l.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
            let ye = l.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
            eprintln!("  face loop {} n={} hole={} bbox {:.2}x{:.2} at ({:.2},{:.2})", i + 1, l.len(), loops.is_hole(i), xe - xs, ye - ys, (xs + xe) / 2.0, (ys + ye) / 2.0);
        }
    }
    (!rings.is_empty()).then(|| Region::new(rings))
}

/// **The floor a stored row reaches**, mm below the top of the blank.
///
/// The document states it for almost every row — an operator typed it or the plan that accepted the
/// row wrote it — and then the document's own number is the one read, exactly as it always was.
///
/// Two kinds of row legitimately state none:
///
/// * a **`rest` pass**, whose floor is the floor of the row it finishes;
/// * a **level clear** (`pocket`, `adaptive`) on a level of another face, which `cam.plan` writes
///   with `depth: null` because the floor belongs to the level rather than to the row.
///
/// For those the floor the row's own plan resolved (`OpPlacement::depth`) is the answer, and
/// reading only the document left them taking **no material off the stock model at all** while
/// [`take_target`] takes it in process — the disagreement that put a second, full-depth copy of a
/// cleared level into the side-B plan (`b-plan-49-pocket`, planned over `hand-b-recess`' own
/// ground). A kind with no derived floor never invents one: zero means "this row states nothing
/// this model can act on", which is the recognised no-op.
pub(crate) fn resolve_contour_side(
    raw: Option<&str>,
    release_ring: bool,
    needs_depth: bool,
    op_id: &str,
    cmd: &'static str,
) -> Result<cam_core::ops::contour::Side> {
    match raw.map(str::trim).filter(|s| !s.is_empty()).map(str::to_ascii_lowercase).as_deref() {
        Some("inside") if release_ring => Err(bad(
            cmd,
            format!(
                "`{op_id}` cuts `region: {{\"kind\": \"silhouette\"}}` — the part's own release ring — and \
                 `side: \"inside\"` would run the cutter through the part it is releasing: the ring is the \
                 part's shadow, so the cutter rides outside it. Say `side: \"outside\"`, or leave `side` out"
            ),
        )),
        Some("outside") => Ok(cam_core::ops::contour::Side::Outside),
        Some("inside") => Ok(cam_core::ops::contour::Side::Inside),
        Some(other) => Err(bad(
            cmd,
            format!("`{op_id}`: unrecognized contour `side` `{other}` — use `\"outside\"` or `\"inside\"`"),
        )),
        None if release_ring || needs_depth => Ok(cam_core::ops::contour::Side::Outside),
        None => Ok(cam_core::ops::contour::Side::Inside),
    }
}

/// R15-P0-06: Authoritative resolved compensation side for a `contour` spec, matching
/// [`resolve_contour_side`] identically across planning, coverage checking, and analytic replay.
/// Returns `None` if an unrecognized side is given OR if `side` is omitted on a non-silhouette
/// contour targeting a different face whose `needs_depth` is not yet stored in `job.placement`.
pub(crate) fn effective_contour_side(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
) -> Option<cam_core::ops::contour::Side> {
    let release_ring = spec.region.as_ref().is_some_and(|r| r.silhouette);
    if let Some(raw) = spec.side.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
        return resolve_contour_side(Some(raw), release_ring, true, &spec.id, "plan").ok();
    }
    if release_ring {
        return Some(cam_core::ops::contour::Side::Outside);
    }
    if let Some(place) = job.placement.get(spec.id.as_str())
        && let Some(side) = place.contour_side
    {
        return Some(side);
    }
    if spec.face.is_none() || spec.face == Some(job.face as u64) {
        resolve_contour_side(None, false, job.needs_depth(), &spec.id, "plan").ok()
    } else {
        None
    }
}

pub(crate) fn stored_row_floor(stated: Option<f64>, op: &str, resolved: f64) -> f64 {
    match stated {
        Some(d) if d.is_finite() && d > 0.0 => d,
        _ if matches!(op, "rest" | "pocket" | "adaptive" | "contour" | "bore" | "drill") => resolved,
        _ => 0.0,
    }
}

/// **Take one operation's material off the stock model.** Called once per accepted operation, in
/// program order, so the row after it is planned against the material it leaves — the surface a
/// hole in it opens on, and the room a shank has beside its wall.
///
/// What is taken is the material the operation is planned to remove: a facing pass's skim over the
/// whole blank, a pocket's or level's region down to its floor, a drill's or bore's hole, and the
/// band a release cut walks round the part's outline.
///
/// **Every arm here has to agree with [`take_target`]**, which is the same subtraction made while a
/// plan is being built rather than after it has been saved. The two paths exist because one has the
/// plan's own `Target` in hand and the other only the document; if they disagree, a plan measures
/// its own rows against one block and a rebuilt one against another, and the carry into the second
/// setup inherits whichever answered last.
pub(crate) fn take_material(
    stock: &mut StockModel,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    place: &OpPlacement,
    area: Option<&FaceArea>,
    swept: &[cam_core::model::Segment],
) {
    let op = spec.op.trim().to_ascii_lowercase();
    // **The facing pass is read before the depth guard, because it has no depth.** A `face` row
    // carries a `skim` — the document writes `depth: None` for it, exactly as `cam.toolpath.add`
    // does — so a guard on `depth` returned before this arm was ever reached and the skim was
    // never taken off the model. On a two-setup job that is a carried stock 0.5 mm thicker than
    // the plate all over: every depth of setup B then measured from a block the facing pass
    // removed, and B's release cut written 0.5 mm too deep for the block it is standing on.
    if op == "face" {
        // R23-P1-03: Replay actual swept cutter paths whenever the facing cutter is non-flat
        // (Bull/Ball/Cone, which leave corner-radius scallops!) OR when clipped around keep-outs
        // or restricted to a rotary bar face.
        let tool_opt = job.tool_for(Some(place.tool));
        let non_flat = tool_opt
            .is_some_and(|t| !matches!(crate::cmd::cam_field::Tip::of(&t.tool), crate::cmd::cam_field::Tip::Flat));
        if !swept.is_empty() && (non_flat || job.is_rotary() || !job.setup.keepouts.is_empty()) {
            if let Some(tool) = tool_opt {
                let radius = tool.tool.radius();
                if radius.is_finite() && radius > 0.0 {
                    stock.cut_operation(swept, radius, crate::cmd::cam_field::Tip::of(&tool.tool));
                    return;
                }
            }
        }
        let swept_depth = swept
            .iter()
            .filter_map(|s| match s {
                cam_core::model::Segment::Feed { to, .. } => Some(-to[2]),
                cam_core::model::Segment::Arc { to, .. } => Some(-to[2]),
                cam_core::model::Segment::Rapid { .. } => None,
            })
            .fold(0.0_f64, f64::max);
        // R30-P2-01: Prefer authoritative swept motion; when motion is absent, derive fallback
        // depth via the exact same facing resolver (NEVER `job.allowance`!).
        let depth = if swept_depth.is_finite() && swept_depth > 0.0 {
            swept_depth
        } else if let Some(s) = spec.skim.filter(|s| s.is_finite() && *s >= MIN_CUT_MM) {
            let a = job.setup.index_of(usize::from(spec.setup));
            let from = if job.is_rotary() { job.blank_top_at(a) } else { 0.0 };
            (-from + s).abs()
        } else if !job.is_rotary() {
            let seat = super::checks::part_offset_of(job, spec.setup).get(2).copied().unwrap_or(0.0);
            let avail = job.stock.size[2] - job.part_size[2] - seat;
            if avail.is_finite() && avail >= MIN_CUT_MM { avail } else { 0.0 }
        } else {
            // Rotary implicit facing without authoritative swept motion refuses to credit guesswork.
            0.0
        };
        if depth.is_finite() && depth > 0.0 {
            // The whole blank's footprint, not the machined face's boundary: the pass goes over
            // the face's holes and past the face's edge, exactly as [`take_target`] takes it.
            stock.cut_region(&Region::rect(job.stock.xy_bounds()), depth);
        }
        return;
    }
    // Width-driven and motion-swept operations (deburr, engrave, vcarve, trace, 3D surface passes)
    // may carry `depth: None` (e.g. deburr specifies chamfer width) so replay their actual swept
    // cutter segments BEFORE the `depth <= 0` guard.
    if matches!(
        op.as_str(),
        "trace" | "engrave" | "vcarve" | "deburr" | "rough3d" | "waterline" | "parallel" | "pencil"
    ) {
        let segs = if !swept.is_empty() {
            swept
        } else if let Some(operation) = job.operations.iter().find(|o| o.id == spec.id) {
            operation.segments.as_slice()
        } else {
            return;
        };
        if let Some(tool) = job.tool_for(Some(place.tool)) {
            let radius = tool.tool.radius();
            if radius.is_finite() && radius > 0.0 {
                stock.cut_operation(segs, radius, crate::cmd::cam_field::Tip::of(&tool.tool));
            }
        }
        return;
    }
    // **A row whose floor its own plan resolved takes it from there.** A `rest` pass states no
    // depth — its floor is the floor of the row it finishes. Neither does a **level clear**:
    // `cam.plan` writes `depth: null` for the pocket or adaptive pass it lays on a level of another
    // face, because that floor is the level's, not the document's. Both live on the placement
    // (`OpPlacement::depth`, the floor the row's own plan resolved to) — see [`stored_row_floor`].
    //
    // Reading only the document returned here, so a restored level clear took **no material off the
    // model at all**, while [`take_target`] takes the very same row's level (`Target::Level`: the
    // level's face at its own depth) whenever the plan builds it in process. That is exactly the
    // one disagreement this function's contract forbids — "if they disagree, a plan measures its own
    // rows against one block and a rebuilt one against another" — and on the trimmed side-B job it
    // is what left `hand-b-recess`' recess standing in the block `cam.plan` measures from: the level
    // over it was planned a second time at full depth (`b-plan-49-pocket`, an identical program, so
    // the audit that walks the program's motion priced one of them at 100 % waste).
    let depth = stored_row_floor(spec.depth, op.as_str(), place.depth);
    if !depth.is_finite() || depth <= 0.0 {
        return;
    }
    match op.as_str() {
        "drill" => {
            if let Some(tool) = job.tool_for(Some(place.tool))
                && tool.tool.is_cone()
            {
                let segs = if !swept.is_empty() {
                    swept
                } else if let Some(operation) = job.operations.iter().find(|o| o.id == spec.id) {
                    operation.segments.as_slice()
                } else {
                    return;
                };
                let radius = tool.tool.radius();
                if radius.is_finite() && radius > 0.0 {
                    stock.cut_operation(segs, radius, crate::cmd::cam_field::Tip::of(&tool.tool));
                }
            } else {
                for hole in &place.holes {
                    stock.cut_disc(hole.centre, hole.diameter / 2.0, depth);
                }
            }
        }
        "bore" => {
            let segs: &[cam_core::model::Segment] = if !swept.is_empty() {
                swept
            } else if let Some(operation) = job.operations.iter().find(|o| o.id == spec.id) {
                operation.segments.as_slice()
            } else {
                &[]
            };
            if !segs.is_empty()
                && let Some(tool) = job.tool_for(Some(place.tool))
                && tool.tool.radius().is_finite()
                && tool.tool.radius() > 0.0
            {
                let tip = crate::cmd::cam_field::Tip::of(&tool.tool);
                let allowance = spec.cut.stock_to_leave.unwrap_or(0.0).max(0.0);
                let swept_depth = segs
                    .iter()
                    .filter_map(|s| match s {
                        cam_core::model::Segment::Feed { to, .. } => Some(-to[2]),
                        cam_core::model::Segment::Arc { to, .. } => Some(-to[2]),
                        cam_core::model::Segment::Rapid { .. } => None,
                    })
                    .fold(0.0_f64, f64::max);
                if matches!(tip, crate::cmd::cam_field::Tip::Flat)
                    && !place.holes.is_empty()
                    && swept_depth.is_finite()
                    && swept_depth > 1e-6
                    && place.holes.iter().all(|h| {
                        let d_eff = (h.diameter - 2.0 * allowance).max(0.0);
                        d_eff > 1e-6 && d_eff <= 2.0 * tool.tool.diameter + 1e-4
                    })
                {
                    for hole in &place.holes {
                        let eff_r = (hole.diameter / 2.0 - allowance).max(0.0);
                        if eff_r > 1e-6 {
                            stock.cut_disc(hole.centre, eff_r, swept_depth);
                        }
                    }
                    return;
                }
                stock.cut_operation(segs, tool.tool.radius(), tip);
                return;
            }
            let allowance = spec.cut.stock_to_leave.unwrap_or(0.0).max(0.0);
            for hole in &place.holes {
                let eff_r = (hole.diameter / 2.0 - allowance).max(0.0);
                if eff_r > 1e-6 {
                    stock.cut_disc(hole.centre, eff_r, depth);
                }
            }
        }
        "pocket" | "adaptive" => {
            // **A level cleared on a face this caller has no loops for.** Its material is not claimed,
            // because a rectangle round it would claim more than the cut takes — unless the plan
            // recorded the region it really cut (`place.area`), which is the answer whenever there is
            // one. An operation that names the face the job was made on is planned on the job's own
            // region (see [`named_face_area`]) and still carries its area, so only a row with no loop
            // list *and* no recorded area is left unclaimed.
            if spec.face.is_some() && area.is_none() && place.area.is_empty() {
                return;
            }
            // **The row is credited with the material its own path sweeps, not the region it was
            // drawn in.** A level's region holds bands narrower than every mill in the rack, and a
            // pocket's region is a rectangle round work the raster stops short of; claiming the
            // whole region banks that ground as cleared, so no derived row above ever descends into
            // it — the ground is invisible and the post refuses the program for material no row
            // claims (the E13g lid's side A, t_88d6adb5). The region is an intention and the path is
            // what the machine does; [`crate::cmd::cam_plan::take_swept`] is where the two writers of
            // this model agree on that, and [`take_target`]'s `Pocket`/`Level` arms take it too. A
            // row the job does not hold a path for (pending a rebuild) keeps the region claim.
            let region = cleared_region(job, place, area);
            let sweep_clip = if !place.planned.is_empty() { Some(&place.planned) } else { region.as_ref() };
            let hit = job.tool_for(Some(place.tool)).is_some_and(|tool| crate::cmd::cam_plan::take_swept(stock, swept, tool.tool.diameter, crate::cmd::cam_field::Tip::of(&tool.tool), sweep_clip));
            if std::env::var_os("SC_CAM_TAKE_DEBUG").is_some() {
                eprintln!("take_material: {} op={op} depth={depth:.3} swept={} claim={}", spec.id, swept.len(), if hit { "sweep" } else { "region" });
            }
            if hit || !spec.member_faces.is_empty() {
                return;
            }
            if let Some(region) = region {
                // The allowance a roughing pass leaves is material still standing: the surface it
                // leaves is its floor less that allowance.
                let left = spec.cut.stock_to_leave.unwrap_or(0.0).max(0.0);
                stock.cut_region(&region, (depth - left).max(0.0));
            }
        }
        // A rest pass's region is **derived**, so it is not recoverable from the face's loop
        // ordinals: the placement carries the area it cleared.
        "rest" => {
            let sweep_clip = if !place.planned.is_empty() { Some(&place.planned) } else { Some(&place.area) };
            let hit = job.tool_for(Some(place.tool)).is_some_and(|tool| crate::cmd::cam_plan::take_swept(stock, swept, tool.tool.diameter, crate::cmd::cam_field::Tip::of(&tool.tool), sweep_clip));
            if !hit && spec.member_faces.is_empty() {
                let left = spec.cut.stock_to_leave.unwrap_or(0.0).max(0.0);
                stock.cut_region(&place.area, (depth - left).max(0.0));
            }
        }
        // **A contour removes the band its cutter walks beside the line, not the loop's interior.** This
        // is the arm that matters most to the carry: the release cut round the part's outline leaves
        // a full-depth groove on the far side of the block, and a model that does not hold it hands
        // the second setup a plate with the parting cut filled in — B then plans its own release
        // through material that is not there. [`take_target`]'s `Outline` arm cuts the same band.
        "contour" => {
            let Some(tool) = job.tool_for(Some(place.tool)) else { return };
            let radius = tool.tool.diameter / 2.0;
            if !radius.is_finite() || radius <= 0.0 {
                return;
            }
            // **A release cut that leaves holding tabs is carried off the program's own motion.**
            // The band below cuts the whole kerf to one depth, which is right for a trim and wrong
            // for the row that lets the part go: the planner's release cut bridges four tabs (and
            // [`take_target`] credits them), so a carry that cuts straight across them hands the
            // next setup a block whose part hangs by the skin alone. That was the cover lid's side
            // B: planned after side A's release cut it read a 0.20 mm bridge from its very first
            // row against a 1.20 mm rule, and every row of the flip was refused as cutting a part
            // nothing held (t_826d6498) — the tabs were credited to A and erased by the carry.
            //
            // The row's own posted moves say where the cutter lifts, so they are what the model is
            // advanced with, the same rule the trace/engrave arm below follows. A contour with no
            // tabs has no lift to honour and keeps the geometric band cut, so no other program's
            // numbers move.
            // Whenever actual swept segments are available for a contour (tabbed, split-depth,
            // or standard), credit the exact cutter motion so tabs, variable-Z split segments, and
            // actual offset side match the posted program identically.
            let segs: &[cam_core::model::Segment] = if !swept.is_empty() {
                swept
            } else if let Some(operation) = job.operations.iter().find(|o| o.id == spec.id) {
                operation.segments.as_slice()
            } else {
                &[]
            };
            if !segs.is_empty() {
                stock.cut_operation(segs, radius, crate::cmd::cam_field::Tip::of(&tool.tool));
                return;
            }
            // **Which side of the line the cutter stands on.** `outside` keeps the part inside the
            // loop and puts the cutter out of it; `inside` is the other way. The kerf is therefore
            // the band from the line to `2r` past it — *not* a band centred on the line, which
            // would take a whole cutter radius off the part this row is releasing. On a two-setup
            // job that half-band is the difference between B being told the part's edge is open
            // and B being told the truth.
            let release_ring = spec.region.as_ref().is_some_and(|r| r.silhouette) || place.region.kind == "silhouette";
            let needs_depth = area.map_or_else(|| job.needs_depth(), |a| a.needs_depth());
            let side = place
                .contour_side
                .or_else(|| resolve_contour_side(spec.side.as_deref(), release_ring, needs_depth, &spec.id, "stock").ok())
                .unwrap_or(cam_core::ops::contour::Side::Outside);
            let outside = side == cam_core::ops::contour::Side::Outside;
            // The loops the row names; a contour given none cuts the face's own boundary, which is
            // the region `cleared_region` resolves.
            let rings: Vec<Vec<P2>> = if place.region.loops.is_empty() {
                cleared_region(job, place, area).map(|r| r.loops().to_vec()).unwrap_or_default()
            } else {
                place
                    .region
                    .loops
                    .iter()
                    .filter_map(|o| usize::try_from(*o).ok().and_then(|i| i.checked_sub(1)).and_then(|i| job.loops.loop_at(i)).map(<[P2]>::to_vec))
                    .collect()
            };
            for ring in &rings {
                let beside = Region::new(vec![ring.clone()]).inflate(if outside { radius } else { -radius });
                for band in beside.loops() {
                    stock.cut_along(band, radius, depth);
                }
            }
        }
        // **A row whose material is its own motion.** A trace, an engraving, a V-carve, a deburr
        // and the surface passes clear no rectangle: their cut is the groove the cutter sweeps
        // along the line it walks. Claiming nothing for them is how a hand-added operation became
        // invisible to the planner — `hand-b-rib-tops` took the ribs off in 12 544 moves and the
        // next planned pocket re-cut the same ground for twenty minutes. The motion is already on
        // the job (a planned row's `spec` is what produced it), so the sweep the simulator and the
        // checker run is what advances this model: one reading, three consumers.
        "trace" | "engrave" | "vcarve" | "deburr" | "rough3d" | "waterline" | "parallel" | "pencil" => {
            let segs = if !swept.is_empty() {
                swept
            } else if let Some(operation) = job.operations.iter().find(|o| o.id == spec.id) {
                operation.segments.as_slice()
            } else {
                return;
            };
            let Some(tool) = job.tool_for(Some(place.tool)) else { return };
            let radius = tool.tool.radius();
            if radius.is_finite() && radius > 0.0 {
                stock.cut_operation(segs, radius, crate::cmd::cam_field::Tip::of(&tool.tool));
            }
        }
        _ => {}
    }
}

/// Owned inputs of the core planner, after all stock clipping, reach,
/// entry and feed decisions. No digest or approximate geometry comparison.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PocketKey {
    id: String,
    tool: Tool,
    settings: Settings,
    region: Region,
    depth: u64,
    radial_stock: u64,
    order: cam_core::ops::pocket::RingOrder,
    entry: cam_core::entry::EntryMode,
    ramp: u64,
    material: String,
    arcs: bool,
    corner: Option<u64>,
    cap: bool,
    policy: cam_core::direction::DirectionPolicy,
    reach: [u64; 3],
    entry_at: Option<[u64; 2]>,
    open_edges: Vec<([u64; 2], [u64; 2])>,
    levels: Vec<(u64, Region)>,
    cleared: Option<Region>,
    raster: bool,
}

impl PocketKey {
    fn matches(&self, req: &PocketRequest<'_>) -> bool {
        // PartialEq checks all fields. Also distinguish signed zeros in
        // nested coordinates and tool settings, as we do for scalar keys.
        if *self != Self::of(req) {
            return false;
        }
        let bits = |t: &Tool, s: &Settings| {
            let obligatory = [
                t.diameter,
                t.flute_length,
                t.rpm,
                t.tip_diameter,
                s.stepover,
                s.stepdown,
                s.feed,
                s.plunge,
                s.safe_z,
                s.retract_z,
            ]
            .map(f64::to_bits);
            let optional = [
                t.shank,
                t.tip_angle,
                t.corner_radius,
                t.neck_diameter,
                t.neck_length,
                t.cut_thickness,
                t.arbor_diameter,
                t.undercut_angle_deg,
                t.thread_angle_deg,
                t.thread_pitch_min,
                t.thread_pitch_max,
                s.rpm,
            ]
            .map(|v| v.map(f64::to_bits));
            (obligatory, optional)
        };
        bits(&self.tool, &self.settings) == bits(req.tool, &req.settings)
            && self.region.same_bits(req.region)
            && self.levels.iter().zip(&req.level_regions).all(|((_, a), (_, b))| a.same_bits(b))
            && self
                .cleared
                .as_ref()
                .zip(req.cleared_floor.as_ref())
                .is_none_or(|(a, b)| a.same_bits(b))
    }

    fn of(req: &PocketRequest<'_>) -> Self {
        let PocketRequest {
            id,
            tool,
            settings,
            region,
            depth,
            radial_stock,
            order,
            entry,
            ramp_angle_deg,
            material,
            arcs,
            corner_min_feed,
            cap_ring_feed,
            policy,
            reach,
            entry_at,
            open_edges,
            level_regions,
            cleared_floor,
            raster,
        } = req;
        let point = |p: P2| [p.x.to_bits(), p.y.to_bits()];
        Self {
            id: id.clone(),
            tool: (**tool).clone(),
            settings: *settings,
            region: (**region).clone(),
            depth: depth.to_bits(),
            radial_stock: radial_stock.to_bits(),
            order: *order,
            entry: *entry,
            ramp: ramp_angle_deg.to_bits(),
            material: material.clone(),
            arcs: *arcs,
            corner: corner_min_feed.map(f64::to_bits),
            cap: *cap_ring_feed,
            policy: *policy,
            reach: [reach.surface, reach.clearance, reach.bottom].map(f64::to_bits),
            entry_at: entry_at.map(point),
            open_edges: open_edges.iter().map(|&(a, b)| (point(a), point(b))).collect(),
            levels: level_regions.iter().map(|(z, r)| (z.to_bits(), r.clone())).collect(),
            cleared: cleared_floor.clone(),
            raster: *raster,
        }
    }
}

#[derive(Debug)]
pub(crate) struct PocketPlan {
    key: PocketKey,
    core: Operation,
    placement: OpPlacement,
}

#[derive(Default)]
pub(crate) struct PlanContext<'a> {
    pub(crate) winner: Option<&'a PocketPlan>,
    pub(crate) capture: bool,
    pub(crate) measured: Option<(PocketKey, Operation)>,
    pub(crate) staged: Option<&'a mut StagedInputs>,
    pub(crate) rims: Option<&'a DeburrContext<'a>>,
}

impl PlanContext<'_> {
    pub(crate) fn measured(self, placement: &OpPlacement) -> Option<std::sync::Arc<PocketPlan>> {
        self.measured.map(|(key, core)| {
            std::sync::Arc::new(PocketPlan {
                key,
                core,
                placement: placement.clone(),
            })
        })
    }
}

#[derive(Clone, Debug)]
pub(crate) struct StagedInputs {
    pub(crate) world: std::sync::Weak<solidcraft_doc::ModelState>,
    pub(crate) initial: std::sync::Arc<StockModel>,
    pub(crate) rows: Vec<StagedInput>,
}

#[derive(Clone, Debug)]
pub(crate) struct StagedInput {
    pub(crate) spec: solidcraft_doc::cam::CamOperation,
    pub(crate) area: Option<FaceArea>,
    pub(crate) cleared: Option<Cleared>,
    pub(crate) target: Option<std::sync::Arc<cam_verify::Target>>,
    pub(crate) fallback: bool,
}

#[cfg(test)]
std::thread_local! {
    pub(crate) static POCKET_HITS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Plan one operation of a setup onto a job: the depth, the numbers, the stock left standing and
/// the machine's limits, all checked here so `cam.toolpath.add` and a rebuilt job cannot differ.
///
/// `part` is the part's own surface in the job's frame, and `None` where the caller could not read
/// one: a contour's one depth for the whole loop is held to it (see the `contour` arm), and a part
/// this build cannot read is not a reason to refuse a cut — `cam.verify` says `UNKNOWN` for that
/// and the planner plans what it always did.
///
/// `stock` is the material **as the operations ahead of this one have left it** (see
/// [`crate::cmd::cam_stock::StockModel`]): the surface each cut starts from, and the room its shank
/// has beside the wall. `None` is a caller with no sequence in hand, and then every cut is measured
/// from the blank's top with no clearance — the conservative reading, never a more permissive one.
///
/// `cleared` is the region an area-clearing row on another face **really takes**, for the levels
/// whose face carries holes: [`crate::cmd::cam_plan::level_region`] — the face with its hole mouths
/// filled in and its islands still cut out. `elsewhere.region` subtracts every inner loop, which on
/// a level leaves the holes' own mouths uncut (a full-height pillar, and every hole in that level
/// measured from the blank's top). It is `None` for every row that is not an area-clearing row on
/// another face, and then the regions here mean what they always meant.
pub(crate) fn plan_operation(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    elsewhere: Option<&FaceArea>,
    cleared: Option<&Cleared>,
    part: Option<&cam_verify::Target>,
    stock: Option<&StockModel>,
    rotary_top_z: Option<f64>,
    cmd: &'static str,
) -> Result<(Operation, OpPlacement)> {
    operation_with(job, spec, elsewhere, cleared, part, stock, rotary_top_z, cmd, &mut PlanContext::default())
}

pub(crate) fn operation_with(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    elsewhere: Option<&FaceArea>,
    cleared: Option<&Cleared>,
    part: Option<&cam_verify::Target>,
    stock: Option<&StockModel>,
    rotary_top_z: Option<f64>,
    cmd: &'static str,
    context: &mut PlanContext<'_>,
) -> Result<(Operation, OpPlacement)> {
    match plan_or_empty_rest(job, spec, elsewhere, cleared, part, stock, rotary_top_z, cmd, context)? {
        Planned::Cut(operation, placement) => Ok((operation, placement)),
        Planned::Cleared(why) => Err(bad(cmd, why)),
    }
}

/// Only automatic level finishes may disappear when the measured roughing
/// path clears more than its estimate. Manual and saved rows still refuse.
pub(crate) enum Planned {
    Cut(Operation, OpPlacement),
    Cleared(String),
}

pub(crate) fn plan_or_empty_rest(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    elsewhere: Option<&FaceArea>,
    cleared: Option<&Cleared>,
    part: Option<&cam_verify::Target>,
    stock: Option<&StockModel>,
    rotary_top_z: Option<f64>,
    cmd: &'static str,
    context: &mut PlanContext<'_>,
) -> Result<Planned> {
    if let Some(inputs) = context.staged.as_deref_mut() {
        // Face, trace and deburr never consult the optional surface map.
        let target = part.filter(|_| !matches!(spec.op.as_str(), "face" | "trace" | "deburr")).map(|map| {
            inputs.rows.iter().rev().filter_map(|row| row.target.as_ref())
                .find(|old| old.as_ref() == map).cloned().unwrap_or_else(|| std::sync::Arc::new(map.clone()))
        });
        inputs.rows.push(StagedInput { spec: spec.clone(), area: elsewhere.cloned(), cleared: cleared.cloned(), target, fallback: false });
    }
    let op = spec.op.trim().to_ascii_lowercase();
    let id = spec.id.trim().to_string();
    // **What the level reading resolved**, and whether it is that level's *leftover*: `cleared` is
    // the region an area-clearing row on another face really takes ([`cleared_elsewhere`]), and
    // `from_leftover` is true only when it is the level minus the ground the rows ahead already
    // opened — the one reading a loop-named row below is allowed to be trimmed to.
    if !spec.member_faces.is_empty() && cleared.is_none() {
        return Err(bad(cmd, format!("stepped level `{id}` needs its resolved floor faces")));
    }
    let cleared_region = cleared.map(|c| &c.region);
    let from_leftover = cleared.is_some_and(|c| c.from_leftover);
    if id.is_empty() {
        return Err(bad(cmd, "an operation needs an id"));
    }
    // **The bench, in the frame this operation's plan is made in.** `body_for_setup` turns the blank
    // *inside* the stock frame for a rotary index (`rotated_body_about`), so the moves this plan
    // emits are stock-frame numbers; a keep-out is declared in that same frame — the sheet prints it
    // from the blank's bottom-left corner — so its numbers are already the ones to compare against.
    // Reading the bench at **every** index is the point: the blank turning does not move a clamp,
    // and a pass at A90 was checked against no bench at all before this.
    let mut keepouts = job.keepouts.clone();
    if matches!(op.as_str(), "rough3d" | "parallel" | "waterline" | "pencil") {
        keepouts.extend(job.fixtures.iter().cloned());
    }
    // A drill of the machine's plate is the same operation with its positions taken from the bed
    // instead of a face: everything that names a part feature is refused rather than ignored, so a
    // selection cannot be silently combined with a region that means something else.
    let on_bed = !spec.bed_holes.is_empty();
    if on_bed && spec.op.trim().to_ascii_lowercase() != "drill" {
        return Err(bad(cmd, format!("`bed_holes` names holes of the machine's plate, and only a `drill` plunges into them: `{op}` does not")));
    }
    if on_bed && spec.region.is_some() {
        return Err(bad(cmd, "a drill of the machine's plate cuts where the plate says, not where a region on the part says: drop `region`"));
    }
    if on_bed && spec.hole_diameter.is_some() {
        return Err(bad(
            cmd,
            "a drill of the machine's plate takes every hole in `bed_holes`; `hole_diameter` narrows a face's own holes, so drop it",
        ));
    }
    // Which tool this operation runs with. A single-tool job has one and every operation names
    // none; a multi-tool job names an ATC slot, and a slot the job does not hold is refused with
    // the ones it does.
    let Some(job_tool) = job.tool_for(spec.tool) else {
        let have = job.tools.iter().map(|t| format!("T{}", t.number)).collect::<Vec<_>>().join(", ");
        return Err(bad(
            cmd,
            format!(
                "tool: this job has no tool in slot T{}: it holds {have}{}",
                spec.tool.unwrap_or(0),
                if job.tools.len() == 1 { " (a single-tool job runs every operation on that one)" } else { "" }
            ),
        ));
    };
    // A drill only plunges: its flutes do not clear a sideways cut, so every operation that
    // moves it through material other than straight down refuses it by name.
    if job_tool.tool.kind == cam_core::ToolType::Drill && op != "drill" {
        return Err(bad(
            cmd,
            format!(
                "tool: T{} is a drill, and `{op}` cuts sideways through the material: a drill only plunges, so it can run \
                 `drill` and nothing else — give this operation a flat or ball cutter with `cam.job.create {{tools: [...]}}`",
                job_tool.number
            ),
        ));
    }
    // Holding tabs are validated for sane count bounds here before `tab_keepouts_for` runs so an
    // extreme `u64` count returns a clean config error instead of attempting an OOM allocation.
    let tabs = match spec.tabs.as_ref() {
        Some(t) => {
            if t.count == 0 || t.count > cam_core::ops::contour::MAX_TABS as u64 {
                return Err(bad(
                    cmd,
                    format!(
                        "`{id}`: tabs.count ({}) must be between 1 and {}",
                        t.count,
                        cam_core::ops::contour::MAX_TABS
                    ),
                ));
            }
            Some(Tabs {
                count: usize::try_from(t.count).unwrap_or(cam_core::ops::contour::MAX_TABS),
                width: t.width,
                height: t.height,
                start_deg: t.start_deg,
            })
        }
        None => None,
    };
    if tabs.is_some() && op != "contour" {
        return Err(bad(cmd, format!("tabs are holding bridges left across a profile, and `{op}` does not cut one: only `contour` takes `tabs`")));
    }
    if spec.peck.is_some() && op != "drill" {
        return Err(bad(cmd, format!("peck is how deep one peck of a `drill` goes, and `{op}` is not a drill: only `drill` takes `peck`")));
    }
    // **The cell is a surface pass's tolerance, and nothing else reads it.** Refused by name rather
    // than ignored: a number on a pocket that changed nothing in the program would be a control
    // that lied about the accuracy the operator paid for.
    if spec.cell.is_some() && !["waterline", "parallel", "pencil", "rough3d"].contains(&op.as_str()) {
        return Err(bad(
            cmd,
            format!(
                "`cell` is the size of one sample of the part's surface, which a `waterline`, `parallel`, `pencil` or `rough3d` pass is planned on, and `{op}` cuts in a plane where no cell is read: give it to one of those passes, or drop it"
            ),
        ));
    }
    if let Some(peck) = spec.peck
        && (!peck.is_finite() || peck <= 0.0)
    {
        return Err(bad(cmd, "peck is the depth of one peck in mm, so it must be positive"));
    }
    if op == "face" && elsewhere.is_some() && !job.is_rotary() {
        return Err(bad(
            cmd,
            "the `face` operation skims the top of the stock across its whole footprint, not one face's area, so it cannot be planned on another face: use pocket, adaptive or contour",
        ));
    }
    let (face_index, face_z, face_depth, needs_depth) = match elsewhere {
        Some(a) => (a.index, a.z, a.depth_available(), a.needs_depth()),
        None => (job.face, job.face_z, job.depth_available(), job.needs_depth()),
    };
    // A drill of the machine's plate: every position and floor comes from the bed and the
    // selection, resolved once here so the planner, view and sheet read the same numbers.
    let bed = if on_bed { Some(bed_hole_drills(job, spec, cmd)?) } else { None };
    // **A cone's depth is not commanded, it is derived.** An `engrave` cuts the groove a caller's
    // width asks for, and a `vcarve` cuts as deep as the region it widens into is wide — so
    // neither takes a `depth` as its floor, and both are held to the machine where the depth is
    // known (`check_depth` below, and the plan's own `min_z` after it is made).
    let derived = matches!(op.as_str(), "engrave" | "vcarve" | "deburr");
    let mut floor = if op == "face" {
        0.0
    } else if let Some(bed) = &bed {
        // A plate-hole drill's floors are its holes': resolved against the machine's own bed now,
        // so every check below — the stock's bottom, the Z travel, the plan — sees the deepest.
        bed.iter().map(|h| h.depth).fold(0.0, f64::max)
    } else if derived {
        // Provisional, and replaced by the depth the planner derives once the region it cuts is
        // in hand (see `derived_depth` below). A caller may still give one: an `engrave` with a
        // `depth` and no `width` is a groove whose width follows from the depth, and a `vcarve`
        // with a `flat_depth` is a carve capped by it.
        spec.depth.unwrap_or(0.0)
    } else {
        // **A rest pass's depth is derived**, like a cone's: it is the floor the row it finishes cut
        // to, read from that row's own moves. Asking for it would be asking the operator to repeat a
        // number the program already holds.
        let depth = match spec.depth {
            Some(d) => d,
            None if op == "rest" => 0.0,
            None if needs_depth => {
                return Err(bad(
                    cmd,
                    format!(
                        "face {face_index} of `{}` is at the top of the stock, so there is no face below it to cut down to: give `depth`, the floor of the cut in mm below \\
                         the top of the stock",
                        job.body
                    ),
                ));
            }
            None => face_depth,
        };
        // A rest pass with no stated depth has none yet: the derivation below supplies it, and the
        // machine is held to that number there.
        let pending_rest = op == "rest" && spec.depth.is_none();
        if !pending_rest && (!depth.is_finite() || depth < MIN_CUT_MM) {
            // A subnormal prints 324 zeroes; name it the way the caller typed it.
            let shown = if depth != 0.0 && depth.abs() < 1e-6 { format!("{depth:e}") } else { format!("{depth}") };
            return Err(bad(
                cmd,
                format!(
                    "depth {shown} is not a cut: `depth` is the floor of the cut in mm below the top of the stock, so it \
                     is positive and at least {MIN_CUT_MM} mm — a float this close to zero still passes a `> 0` test, \
                     and a pocket planned to it is thousands of moves at z -0.000000 that take nothing off"
                ),
            ));
        }
        // What the machine allows, in its own words: a floor below the stock's bottom names
        // `stock.size[2]`, and past the Z travel names `envelope.z_check`.
        if !pending_rest {
            job.machine.check_depth(depth, job.stock_envelope()[2]).map_err(|v| bad(cmd, v.to_string()))?;
        }
        depth
    };
    if spec.corner_feed && !matches!(op.as_str(), "pocket" | "adaptive" | "rest" | "contour") {
        return Err(bad(cmd, "corner_feed needs a pocket, adaptive, rest or contour"));
    }
    use cam_core::ops::finish::ParallelMode;
    if (spec.step_up_mm.is_some() || spec.rest_3d || spec.residual_tolerance_mm.is_some()) && op != "rough3d"
        && !(matches!(op.as_str(), "parallel" | "waterline" | "pencil") && spec.rest_3d && spec.step_up_mm.is_none())
    {
        return Err(bad(
            cmd,
            "3D rest controls require rough3d or a parallel, waterline or pencil rest finish, step_up_mm requires rough3d",
        ));
    }
    if spec.step_up_mm.is_some_and(|v| !v.is_finite() || v < 0.001)
        || spec.residual_tolerance_mm.is_some_and(|v| !v.is_finite() || v < 0.0)
    {
        return Err(bad(cmd, "step_up_mm must be at least 0.001 mm and residual_tolerance_mm must be nonnegative"));
    }
    let parallel = match spec.parallel_mode.as_deref() {
        None => None,
        Some("one_way_climb") if op == "parallel" => Some(ParallelMode::OneWayClimb),
        Some("compensated_bidirectional") if op == "parallel" => Some(ParallelMode::CompensatedBidirectional),
        Some(_) => return Err(bad(cmd, "parallel_mode needs a parallel pass and one_way_climb or compensated_bidirectional")),
    };
    if spec.transition_feed && op != "contour" {
        return Err(bad(cmd, "transition_feed needs a contour"));
    }
    if (spec.corner_relief || spec.smart_seam || spec.finish_leads) && op != "contour" {
        return Err(bad(cmd, "corner_relief, smart_seam and finish_leads need a contour"));
    }
    let settings = op_settings(job_tool, spec, cmd)?;
    let thermal_active = spec.thermal_cut.is_some() && job_tool.allows_thermal_rates(spec);
    // Spring cleanup also needs the material floor when corner scheduling is off.
    let min_feed = if spec.transition_feed || parallel.is_some() || spec.corner_feed || (op == "contour" && spec.after.is_some()) {
        let diameter = job_tool.tool.diameter;
        let rpm = settings.rpm.unwrap_or(job_tool.tool.rpm);
        let teeth = f64::from(job_tool.tool.flutes);
        let band = cam_verify::band_for(&job.material).map_or(0.0, |b| b.lo);
        let rub = cam_verify::material_chipload(&job.material, diameter)
            .filter(|_| cam_verify::rubs_when_thin(&job.material))
            .map_or(0.0, |(chip, _)| chip * cam_verify::CHIP_RUB_SHARE);
        (rpm > 0.0 && teeth > 0.0).then_some({
            let floor = band.max(rub) * rpm * teeth;
            if thermal_active { floor.floor() + 1. } else { floor.ceil() }
        })
    } else {
        None
    };
    let corner_min_feed = min_feed.filter(|_| spec.corner_feed);
    let power_limited =
        spec.power_feed.is_some() && spec.power_feed == spec.cut.feed && !spec.cut_typed.iter().any(|name| name == "feed");
    let mut wall_settings = settings;
    if power_limited && corner_min_feed.is_some() {
        wall_settings.pin_feed = false;
    }
    // The operation's own cut numbers, held to the cutter and the blank where they are typed: a
    // stepover wider than the cutter or a stepdown thicker than the stock is refused here, not
    // planned into a cut the caller did not ask for (see `check_stepover`/`check_stepdown`).
    if let Some(v) = spec.cut.stepover {
        check_stepover(cmd, "", v, job_tool.tool.diameter)?;
    }
    if let Some(v) = spec.cut.stepdown {
        check_stepdown(cmd, "", v, job.stock.size[2])?;
    }
    // The operation's numbers are held to the machine one by one: a per-operation feed is still
    // a feed the machine has to survive.
    job.machine.check_feed(settings.feed).map_err(|v| bad(cmd, v.to_string()))?;
    job.machine.check_plunge(settings.plunge).map_err(|v| bad(cmd, v.to_string()))?;
    if let Some(rpm) = settings.rpm {
        job.machine.check_rpm(rpm).map_err(|v| bad(cmd, v.to_string()))?;
    }
    let stock_to_leave = spec.cut.stock_to_leave.unwrap_or(0.0);
    if !stock_to_leave.is_finite() || stock_to_leave < 0.0 {
        return Err(bad(cmd, "stock_to_leave is material left standing on the wall in mm, so it cannot be negative"));
    }
    // **What every pass of this operation is asked to do, against the cutter's real rotation.**
    // `climb` on an `M3` machine and `climb` on an `M4` one are opposite windings, so the mode and
    // the rotation travel together and the planners reverse a loop when the pair says to. A word
    // nobody defined is refused rather than defaulted: guessing here changes which side of every
    // wall the teeth enter from.
    let direction_mode = match spec.direction.as_deref().map(str::trim).filter(|w| !w.is_empty()) {
        None => cam_core::direction::CutMode::Climb,
        Some(word) => cam_core::direction::CutMode::from_word(word).ok_or_else(|| {
            bad(
                cmd,
                format!(
                    "`direction` is what a pass does against the cutter's rotation, so it is `climb` (the default) or \
                     `conventional` — not `{word}`"
                ),
            )
        })?,
    };
    let policy = cam_core::direction::DirectionPolicy::new(job.rotation, direction_mode);
    if stock_to_leave > 0.0 && op == "face" {
        return Err(bad(cmd, "a `face` operation cuts no wall, so `stock_to_leave` has nothing to stand on: it is for pocket, adaptive and contour"));
    }
    // A region says where on the face to cut; a `face` operation skims the whole blank footprint
    // and has no wall to shape, so a region on one would be a request it cannot honour.
    if op == "face" && spec.region.is_some() {
        return Err(bad(
            cmd,
            "a `face` operation skims the top of the stock across its whole footprint, so it takes no `region`: narrow a \
             pocket, adaptive or contour instead, or leave the region out to face the blank",
        ));
    }
    // The hole filter is how a drill or a bore picks the holes it takes off a face that carries two
    // sizes; nothing else cuts holes.
    if let Some(dia) = spec.hole_diameter {
        if !matches!(op.as_str(), "drill" | "bore") {
            return Err(bad(
                cmd,
                format!("`hole_diameter` picks which of a face's holes a `drill` or a `bore` cuts, and `{op}` cuts no holes: only those two take it"),
            ));
        }
        if !dia.is_finite() || dia <= 0.0 {
            return Err(bad(cmd, "`hole_diameter` is a hole's diameter in millimetres, so it must be positive"));
        }
    }
    // **Holes the face draws no loop of** — the countersink's neck under its wall is the case
    // (`CamOperation::holes`). Three things are checked where the row enters, so a typo never
    // becomes a program: a stated hole is a number pair and a positive diameter, only a `drill`
    // or a `bore` cuts one, and a stated list is the whole answer to *which* holes the row cuts —
    // the two other answers (`region`, `bed_holes`) ask a different question and are refused
    // beside it rather than silently merged into it.
    if !spec.holes.is_empty() {
        if !matches!(op.as_str(), "drill" | "bore") {
            return Err(bad(
                cmd,
                format!("`holes` names the holes a row cuts where the face draws no loop of them, and only a `drill` or a `bore` cuts a hole: `{op}` does not"),
            ));
        }
        for (n, h) in spec.holes.iter().enumerate() {
            if !h.at[0].is_finite() || !h.at[1].is_finite() {
                return Err(bad(cmd, format!("`holes` entry {} is a centre in millimetres, so it must be a finite [x, y] pair — got {:?}", n + 1, h.at)));
            }
            if !h.diameter.is_finite() || h.diameter <= 0.0 {
                return Err(bad(cmd, format!(
                    "`holes` entry {} is at ({:.2}, {:.2}) and its `diameter` is a hole's size in millimetres, so it must be positive — got {}",
                    n + 1, h.at[0], h.at[1], h.diameter
                )));
            }
        }
        if let Some(r) = &spec.region
            && r.given() > 0
        {
            return Err(bad(
                cmd,
                "`holes` states the holes this row cuts and `region` narrows the face's own: one row cuts the holes it names, so give it `holes`, or give it `region` to take the face's holes there, not both",
            ));
        }
        if !spec.bed_holes.is_empty() {
            return Err(bad(
                cmd,
                "`holes` states holes of the part and `bed_holes` holes of the machine's plate: one row plunges into one or the other — give it one list",
            ));
        }
        if spec.hole_diameter.is_some() {
            return Err(bad(
                cmd,
                "`hole_diameter` picks the face's holes of one size and `holes` states the holes outright: the stated holes already carry their diameters, so drop `hole_diameter`",
            ));
        }
    }
    // **A trace follows a line, and every other operation cuts an area.** The two are told apart
    // here, by name, so a `path` on a pocket is a refusal rather than a silently ignored field —
    // and a trace with no path is a refusal rather than a cut with nothing to follow.
    if op == "trace" {
        if spec.path.is_empty() {
            return Err(bad(
                cmd,
                "a `trace` cuts the line it is given, and `path` is empty: give the pieces to follow — \
                 [{\"kind\": \"line\", \"from\": [x0, y0], \"to\": [x1, y1]}, {\"kind\": \"arc\", \"centre\": [x, y], \
                 \"radius\": r, \"start_deg\": a0, \"sweep_deg\": sweep}] — in the order they are cut",
            ));
        }
        if spec.region.is_some() {
            return Err(bad(cmd, "a `trace` follows the line in `path`, not an area on a face: drop `region`"));
        }
    } else if !spec.path.is_empty() {
        return Err(bad(cmd, format!("`path` is the line a `trace` follows, and `{op}` cuts an area: only `trace` takes it")));
    }
    // How the cutter gets down, and how it gets on and off the line: checked where they enter the
    // job, so a typo is a refusal by name rather than a quiet default. An operation that states
    // nothing takes the **job's own word** (`cam.job.create`/`cam.job.set {entry}`) and falls back
    // to `auto`, which is the planner's policy — never a silent plunge.
    let spoken = if spec.entry.trim().is_empty() { job.setup.entry.as_str() } else { spec.entry.as_str() };
    let entry = entry_word(cmd, Some(spoken))?;
    let lead_in = lead_of(cmd, "lead_in", spec.lead_in.as_ref())?;
    let lead_out = lead_of(cmd, "lead_out", spec.lead_out.as_ref())?;
    let leads_supported = matches!(op.as_str(), "trace" | "contour");
    if !leads_supported && (lead_in.is_some() || lead_out.is_some()) {
        return Err(bad(
            cmd,
            format!(
                "`lead_in` and `lead_out` are how the cutter gets on and off a **line** it follows, and `{op}` \
                 cuts an area: give them to a `trace` or a `contour`"
            ),
        ));
    }
    if op == "face" && !matches!(entry, cam_core::entry::EntryMode::Auto | cam_core::entry::EntryMode::Ramp) {
        return Err(bad(cmd, format!("a `face` pass enters on its own ramp and takes no `{}` entry: give `auto` or `ramp`", entry.as_str())));
    }
    let ramp_angle = spec.ramp_angle.unwrap_or(cam_core::entry::DEFAULT_RAMP_ANGLE_DEG);
    if !ramp_angle.is_finite() || ramp_angle <= 0.0 || ramp_angle >= 90.0 {
        return Err(bad(cmd, format!("ramp_angle is the angle a ramp descends at, in degrees between 0 and 90 — got {ramp_angle}")));
    }
    if !spec.overlap.is_finite() || spec.overlap < 0.0 {
        return Err(bad(cmd, "overlap is how far past the seam a closed path keeps cutting, in mm, so it is zero or positive"));
    }
    if spec.overlap > 0.0 && !matches!(op.as_str(), "trace" | "contour") {
        return Err(bad(
            cmd,
            format!("`overlap` blends the seam of a closed `trace`, and `{op}` takes its own: use a closed trace or contour"),
        ));
    }
    // The holes the operation cuts, when it cuts any: kept on the placement so the setup sheet can
    // print what was drilled or bored, not only that something was.
    let mut holes: Vec<Hole> = Vec::new();
    // --- where on the face this operation cuts -------------------------------
    // No `region` is the whole face, and stays the job's own region handed straight to the
    // planner: that is the path every job took before a region existed, and it must not change.
    //
    // On **another** face, the placement records the region the row clears — `cleared` where the
    // caller worked one out (a level's, with its hole mouths filled: the pocket really sweeps
    // them), and the face's own subtracted region otherwise. The placement's `area` is what
    // `take_material` credits a row with, so it has to be the region the row cut, not a smaller
    // one that would leave credited-but-standing stock or standing-but-unexplained pillars.
    let (face_loops, face_region, face_outer, face_placed) = match elsewhere {
        Some(a) => (&a.loops, &a.region, &a.outer, PlacedRegion::of_face(cleared_region.unwrap_or(&a.region))),
        None => (&job.loops, &job.region, &job.outer, PlacedRegion::of_face(&job.region)),
    };
    let picked = match &spec.region {
        Some(want) if want.given() > 1 => {
            return Err(bad(
                cmd,
                "`region` is one answer to what this operation cuts: the face's loops (`{\"loops\": [2]}`), a boundary you \
                 draw (`{\"polygon\": [[x, y], …]}`), a sketch (`{\"sketch\": <id>}`) or the part's own release ring \
                 (`{\"kind\": \"silhouette\"}`). It names more than one",
            ));
        }
        // **The part's own release ring, traced here and cut outside it.**
        //
        // Every other region names a piece of the machined face's material; this one names the
        // *part*, which on a stepped part no face loop describes: the E13g lid's turned face is a
        // 52 mm pad inside a 141 mm body, and this part's machined face is a Ø5 boss, so loop 1 is
        // that boss's edge and a contour round it cuts through the part (`cam_plan::release_loop`
        // decides the same thing for the planner's own release row, and this is the operator's
        // way to ask for the same ring by name instead of copying several hundred points out of
        // a program). The ring is traced from the same height field `cam.verify` judges a program
        // against, at that target's own cell, so the cut and the check read one part.
        Some(want) if want.silhouette => {
            if op != "contour" {
                return Err(bad(
                    cmd,
                    format!(
                        "`region: {{\"kind\": \"silhouette\"}}` is the part's own release ring, and `{op}` clears an area \
                         rather than following a profile: only a `contour` cuts round it"
                    ),
                ));
            }
            let Some(part) = part else {
                return Err(bad(
                    cmd,
                    "`region: {\"kind\": \"silhouette\"}` is the part's own release ring, traced off the part's height \
                     field, and this build could not read one for this job: no surface that faces up, or a triangulation \
                     too fine to rasterise at the check's cell — `cam.verify` reports the same part as UNKNOWN",
                ));
            };
            let Some(ring) = crate::cmd::cam_plan::part_outline_ring(job, part) else {
                return Err(bad(
                    cmd,
                    "`region: {\"kind\": \"silhouette\"}` is the part's own release ring, and no cell of the part's \
                     silhouette could be traced into a ring: the blank holds no part material on the face this job \
                     machines",
                ));
            };
            let points = crate::cmd::cam_snap::snap(&ring, part.cell_mm.max(1e-3)).ring;
            Some(face_loops.ring(&points).map_err(|e| bad(cmd, e.to_string()))?)
        }
        Some(want) => Some(match want.sketch {
            Some(id) => sketch_selection(job, id, cmd)?,
            // **A release contour's ring is not part of the face.** `side: outside` rides the
            // cutter beside its boundary, so the boundary it is given may be the part's own
            // silhouette — material the machined face does not contain (see
            // [`cam_core::select::Loops::ring`], and `t_c0d77203`: the E13g lid's side B, whose
            // 52 mm pad face sits inside a 141 mm part). Every other operation still names a piece
            // of the face it cuts, and keeps the on-face test.
            None if op == "contour" && names_a_release_ring(spec) => {
                let points: Vec<P2> = want.polygon.iter().map(|p| P2::new(p[0], p[1])).collect();
                face_loops.ring(&points).map_err(|e| bad(cmd, e.to_string()))?
            }
            None => select_region(face_loops, want, cmd)?,
        }),
        None => None,
    };
    // **A rest pass's region is not given — it is derived from what the cutter before it left.**
    //
    // This is the only operation in the workspace whose *extent* comes from the stock rather than
    // from the part, so it is resolved here, where every other operation's region is resolved, and
    // the rest of the function — the keep-outs, the reaches, the depth checks — sees an ordinary
    // area to clear. `cam_rest` holds the arithmetic: the reference cutter's reach opened out of its
    // own region, the leftover that remains, and the threshold that drops feathers.
    let mut rest: Option<crate::cmd::cam_rest::Rest> = if op == "rest" {
        if spec.region.is_some() {
            return Err(bad(
                cmd,
                "a `rest` pass derives its region from the stock the rows ahead leave — that is the operation — so it takes no `region`: name the \
                 cutter it finishes (`reference_tool`) and the threshold (`ignore_below`), or cut a region you know with a `pocket`",
            ));
        }
        let source_kind = crate::cmd::cam_rest::RestSource::of_word(&spec.rest_source).ok_or_else(|| {
            bad(
                cmd,
                format!(
                    "`rest_source` is where a rest pass reads its leftover from: `previous` (the operation before it, the default) or `stock` (the \
                     whole in-process stock over the face) — not `{}`",
                    spec.rest_source
                ),
            )
        })?;
        let threshold = spec.ignore_below.unwrap_or(0.0);
        if !threshold.is_finite() || threshold < 0.0 {
            return Err(bad(
                cmd,
                "`ignore_below` is the thinnest leftover a rest pass will chase, in mm, so it is zero or positive: a negative threshold would \
                 ignore material that is not there",
            ));
        }
        let rest = if !spec.member_faces.is_empty() {
            let target = cleared_region.ok_or_else(|| bad(cmd, "missing stepped rest region"))?;
            let live = stock.ok_or_else(|| bad(cmd, "missing stock for stepped rest pass"))?;
            let depth = spec.depth.ok_or_else(|| bad(cmd, "missing stepped rest depth"))?;
            let env = envelope_of(job_tool, &job.machine);
            let (usable, _) =
                cam_keepout::clip(target, &keepouts, &env, depth, job_tool.tool.radius()).map_err(|why| bad(cmd, format!("`{id}`: {why}")))?;
            crate::cmd::cam_rest::derive_proposed_level(job, spec, live, &usable, &usable, &usable, depth, threshold)
                .map_err(|m| bad(cmd, format!("`{id}`: {m}")))?
        } else {
            match crate::cmd::cam_rest::derive(job, spec, source_kind, spec.reference_tool, threshold, spec.depth, stock) {
                Ok(r) => r,
                Err(first_err) => {
                    // During `cam.plan` measurement, proposed rows are not yet installed in `job.operations`,
                    // so a face-targeted level rest pass derives directly from the planner's in-process `stock`
                    // and the level's own kept face + safe room.
                    if let (Some(stock_model), Some(face_area), Some(depth_want)) = (stock, elsewhere, spec.depth) {
                        let base = cleared.map_or(&face_area.region, |c| &c.region);
                        let ref_r =
                            spec.reference_tool.and_then(|s| job.tool_for(Some(s))).map_or(job_tool.tool.diameter / 2.0, |t| t.tool.diameter / 2.0);
                        let tool_r = job_tool.tool.diameter / 2.0;
                        let (kept, ref_room, tool_room) = if let Some(p) = part {
                            let stand = standing_above(job.stock.size, base, p, -depth_want).unwrap_or_else(StandingAbove::empty);
                            let lr_ref = level_room_on(job.stock.size, base, p, -depth_want, ref_r, stand.clone());
                            let lr_tool = level_room_on(job.stock.size, base, p, -depth_want, tool_r, stand);
                            let kept = lr_ref.as_ref().map_or_else(|| base.clone(), |lr| lr.kept.clone());
                            let r_room = lr_ref.map_or_else(|| kept.clone(), |lr| lr.room);
                            let t_room = lr_tool.map_or_else(|| r_room.clone(), |lr| lr.room.union(&r_room).unwrap_or(lr.room));
                            (kept, r_room, t_room)
                        } else {
                            (base.clone(), base.clone(), base.clone())
                        };
                        crate::cmd::cam_rest::derive_proposed_level(job, spec, stock_model, &kept, &ref_room, &tool_room, depth_want, threshold)
                            .map_err(|m| bad(cmd, format!("`{id}`: {m} ({first_err})")))?
                    } else {
                        return Err(bad(cmd, format!("`{id}`: {first_err}")));
                    }
                }
            }
        };
        // **A rest pass with nothing left to cut is a refusal, not an empty program.** The operator
        // asked for the material the last tool left; there is none, and the row has to say which
        // reading of the stock it looked at and why the threshold left nothing.
        if rest.empty() {
            let reason = format!("`{id}`: {}", rest.nothing_left());
            if rest.remove_area < 1e-6 {
                return Ok(Planned::Cleared(reason));
            }
            return Err(bad(cmd, reason));
        }
        Some(rest)
    } else {
        // `ignore_below` is the pencil's threshold too — a corner worth less than it is left
        // alone — so it is a number the two passes share and no other operation reads.
        if spec.reference_tool.is_some() || !spec.rest_source.trim().is_empty() || (spec.ignore_below.is_some() && op != "pencil") {
            return Err(bad(
                cmd,
                format!(
                    "`reference_tool`, `rest_source` and `ignore_below` are how a `rest` pass reads what the previous cutter left (and how a `pencil` pass states its corner threshold), and `{op}` is \
                     neither: give them to one of those passes"
                ),
            ));
        }
        None
    };
    let picked = match &rest {
        Some(r) => Some(cam_core::select::Selection {
            // The **grown** region: the leftover plus the room this pass's own cutter needs to stand
            // beside it. `r.region` is the leftover itself, which is what the row reports.
            area: r.cut_region.clone(),
            outer: r.cut_region.clone(),
            loops: Vec::new(),
            holes: Vec::new(),
            chosen: Vec::new(),
        }),
        None => picked,
    };
    let placed = if let Some(r) = &rest {
        PlacedRegion {
            kind: "rest",
            loops: Vec::new(),
            area: r.cut_region.area().abs(),
            bounds: r.cut_region.bounds().map_or([0.0; 4], |b| [b.min.x, b.min.y, b.max.x, b.max.y]),
        }
    } else if op == "trace" {
        // A trace's "region" is the path itself: its box is what the viewport frames and what a
        // later operation's stock model reads as the neighbourhood it cut, and its area is zero
        // because a line clears no area — the groove is the cutter's own width along it.
        let b = trace_bounds(&spec.path);
        PlacedRegion { kind: "path", loops: Vec::new(), area: 0.0, bounds: b }
    } else {
        match (&bed, &picked) {
            // A plate-hole drill cuts where the bed says: the region it "clears" is the box round its
            // holes, and it is named for what it is so the sheet and the viewport do not call it a face.
            (Some(bed), _) => {
                let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                let radius = job_tool.tool.diameter / 2.0;
                for hole in bed {
                    x0 = x0.min(hole.at[0] - radius);
                    y0 = y0.min(hole.at[1] - radius);
                    x1 = x1.max(hole.at[0] + radius);
                    y1 = y1.max(hole.at[1] + radius);
                }
                PlacedRegion {
                    kind: "bed_holes",
                    loops: Vec::new(),
                    area: bed.len() as f64 * std::f64::consts::PI * radius * radius,
                    bounds: [x0, y0, x1, y1],
                }
            }
            (None, Some(s)) => PlacedRegion {
                kind: match spec.region.as_ref() {
                    Some(r) if r.silhouette => "silhouette",
                    Some(r) if r.sketch.is_some() => "sketch",
                    Some(r) if !r.polygon.is_empty() => "polygon",
                    _ => "loops",
                },
                loops: s.chosen.iter().map(|i| *i as u64 + 1).collect(),
                area: s.area.area().abs(),
                bounds: s.area.bounds().map_or([0.0; 4], |b| [b.min.x, b.min.y, b.max.x, b.max.y]),
            },
            (None, None) => face_placed,
        }
    };
    // **The depth a cone really cuts, checked before it is planned.** An engraving's follows from
    // the groove width it was asked for (or its width follows from the depth it states), and a
    // V-carve's from the widest part of the region it fills — `(R − tip_radius) / tan(α/2)` with
    // `R` the largest circle that fits there. Holding that number to the blank and to the
    // machine's Z travel here is what makes "too deep for this bit" a refusal rather than a
    // program that cuts into the table.
    if derived {
        let cut_region = picked.as_ref().map_or(face_region, |s| &s.area);
        if let Some(d) = derived_depth(job_tool, spec, cut_region) {
            job.machine.check_depth(d, job.stock_envelope()[2]).map_err(|v| bad(cmd, format!("`{id}`: {v}")))?;
            floor = floor.max(d);
        }
    }
    // What the cone ops have to say about the cut they planned: the groove a caller asked for,
    // the depths a carve varies between, and anything the geometry could not reach.
    let mut notes: Vec<String> = Vec::new();
    // **What this row's feed is against the cutter's published chip load**, said where the operator
    // reads it — the operation's own note, which the job view and the setup sheet print — rather
    // than left for `cam.verify` to explain at post time. The number itself was already held in
    // `op_settings`; the sentence and the hold come from the same function so the two cannot
    // disagree.
    if let Some((_, why)) = cutter_feed_hold(job_tool, spec, settings.rpm.or(Some(job_tool.tool.rpm))) {
        notes.push(why);
    }
    let mut rest_note_at: Option<usize> = None;
    // **A rest pass cuts the floor the row it finishes cut to**, and says what it found there: the
    // area that stood, the area the reference could reach, the area this pass cuts, and what the
    // threshold deliberately left behind. The sentence is the placement's note, so it reaches the
    // operation's row in `cam.job`, the setup sheet and the plan — one reading, three places.
    if let Some(r) = &rest {
        job.machine.check_depth(r.floor, job.stock_envelope()[2]).map_err(|v| bad(cmd, format!("`{id}`: {v}")))?;
        floor = r.floor;
        // The sentence is written before the program exists, so it is replaced once the program
        // has been measured: it quotes how far the descents travel, and only the built motion can
        // say that. Its slot is remembered here so the refreshed sentence keeps its place at the
        // head of the note rather than arriving after the engagement lines.
        rest_note_at = Some(notes.len());
        notes.push(r.words.clone());
    }
    let wall_top = if let Some(stock_model) = stock {
        let shank_r = job_tool.shank.max(job_tool.tool.diameter) / 2.0;
        let halo_pad = shank_r + cam_core::ops::SHANK_CLEARANCE_MM;
        if op == "trace" && !spec.path.is_empty() {
            let pts = trace_samples(&spec.path, stock_model.cell_mm().max(0.25) * 0.5);
            let offset_extra = match spec.side.as_deref().and_then(cam_core::ops::trace::TraceSide::parse) {
                Some(cam_core::ops::trace::TraceSide::Left | cam_core::ops::trace::TraceSide::Right) => {
                    job_tool.tool.radius() + stock_to_leave
                }
                _ => stock_to_leave,
            };
            let lead_reach = |lead: Option<cam_core::ops::trace::Lead>| -> f64 {
                match lead {
                    Some(l) if l.kind == cam_core::ops::trace::LeadKind::Arc => l.size.max(0.0) * std::f64::consts::SQRT_2,
                    Some(l) => l.size.max(0.0),
                    None => 0.0,
                }
            };
            let lead_extra = lead_reach(lead_in).max(lead_reach(lead_out));
            stock_model.highest_surface_along(&pts, halo_pad + offset_extra + lead_extra)
        } else {
            let probe_reg = if let Some(s) = picked.as_ref() {
                s.area.inflate(halo_pad)
            } else {
                let base = cleared_region.unwrap_or(face_region);
                base.inflate(halo_pad)
            };
            if probe_reg.is_empty() { 0.0 } else { stock_model.highest_surface_in(&probe_reg) }
        }
    } else {
        0.0
    };
    if let Some(why) = flute_depth_refusal(&id, op.as_str(), job_tool, floor, wall_top) {
        return Err(bad(cmd, why));
    }
    // The rims a `deburr` breaks, when this operation is one: the placement keeps them beside the
    // plan so `cam.verify` can measure the bevel this pass was asked for instead of guessing at it
    // from the program, and the viewport can draw the edges the operation is about.
    let mut deburr_coverage = std::collections::BTreeMap::new();
    let mut deburr_edges: Vec<crate::cmd::cam_edges::CutEdge> = Vec::new();
    let mut contour_tab_keepouts: Vec<cam_core::ops::deburr::TabKeepout> = Vec::new();
    let mut resolved_contour_side: Option<cam_core::ops::contour::Side> = None;
    // **Diagnostic hook**: `SC_CAM_POCKET_DEBUG=1` dumps, for every pocket it plans, the region it
    // was given, how much of that region the part's own surface stands above the floor on, and
    // where its cutting moves go below the part. Temporary instrumentation for
    // `t_801a1904` — remove before the fix ships if it earns no permanent home.
    let dbg_pocket = std::env::var_os("SC_CAM_POCKET_DEBUG").is_some();
    let mut dbg_region: Option<Region> = None;
    // **The region the row's path is planned over**, captured where the keep-outs are clipped out
    // of it: the coverage audit measures the row against this, not against the credited area (see
    // `OpPlacement::planned`).
    #[allow(unused_assignments)]
    let mut planned_region: Option<Region> = None;
    // **The region a level clear really cuts**, when the ground standing above its floor was cut
    // out of it: the placement and the carried stock read this, so the area a row is credited with
    // is the area its program clears — not the face's whole loop, which would tell the next setup
    // that the step beside it had been taken off.
    let mut level_kept: Option<Region> = None;
    // The area the row is **credited** with, when it is planned on a wider room than the level
    // itself (see `level_apron`): the level, not the air beside it, because the carried stock must
    // not think the ground beside the band was taken down.
    let mut level_credit: Option<Region> = None;
    let planned = {
        let (region, outer) = match &picked {
            Some(s) => (&s.area, &s.outer),
            None => (face_region, face_outer),
        };
        // **The region this operation is really planned from.** A pocket or an adaptive row on a
        // level plans on the level's own cleared region — the face with its hole mouths filled in
        // and its islands still out (see `cleared`) — so that is the region the keep-outs have to
        // come out of. Clipping the face's region and then handing the planner the level's left the
        // clamp's footprint standing in `region` under a different name: `pocket-boss` built its
        // rings from the unclipped level and drove the cutter 0.29 mm into the rear clamp's margin
        // band at its own corner, and `cam_keepout::route` below refused the whole operation for a
        // keep-out the plan should have gone round.
        // **A row that names a region of its own cuts that region, not the level it sits on.**
        //
        // `cleared` is the level's whole area — the face with its hole mouths filled in and its
        // islands still out — and that is what a level clear's row means by "this face". It is not
        // what a row that selected a loop meant: the plan's pocket for a Ø42.2 opening names loop 2
        // (the opening's own mouth), and handing the planner the whole face instead put its rings
        // 1.730 mm outside that loop. The refusal below judges a planned path against the row's own
        // selection, so the panel offered a row `cam.plan.accept` would not take ("leaves the region
        // it was given", t_c881eb69) — and a row the panel offers must be a row acceptance builds.
        // So the two readings are made the same one here: a row with a region plans its region, and
        // only a row with none (a level clear) plans the cleared level.
        // **A loop ordinal is not a drawn region.** `region: {loops: [2]}` names one of the face's
        // own boundary loops — the mouth of the bowl a rim surrounds — and the row cuts everything
        // that loop encloses down to one floor, part material standing in it included. It is exactly
        // the shape a level clear has, so it gets the level clear's reading (below). A polygon or a
        // sketch is an area the caller drew and is left alone.
        let names_own = spec.region.as_ref().is_some_and(|r| !r.polygon.is_empty() || r.sketch.is_some());
        // A row whose region is a **loop of the face itself** (`region: {loops: […]}`) names the
        // mouth of a bowl or a blind pocket. Its own boundary is the part's wall standing above the
        // floor, not a step *inside* the ground the loop encloses, so the level-clear reading below
        // may not retreat from it: see the clip-site note.
        let loop_named = spec.region.as_ref().is_some_and(|r| !r.loops.is_empty());
        let level = matches!(op.as_str(), "pocket" | "adaptive") && !names_own;
        // **Only a row that names no ground of its own is given the level's.** A row that names
        // one — a loop of the face, a polygon, a sketch — is planned on that ground and nothing
        // wider: the check below judges its path against the region it named, so a planner that
        // was handed the face instead offered a row acceptance refuses. That is what stopped
        // side B's plan of the operator's job (t_9fb43ca8): `b-plan-51-pocket` names the Ø42.2
        // opening's own loop (1402.632 mm²), the level reading handed it the whole machined face
        // with that opening's mouth filled (1395.616 mm²), its rings wandered over 4 000 mm² of
        // ground the row never declared, and `cam.plan.accept` threw the plan back — "cutter at
        // (0.831, -18.432) mm, 1.582 mm from the region's boundary". The ground a row names is the
        // ground it cuts, and a level clear (no region at all) is the row that means the face.
        let named = picked.is_some();
        // **The leftover the rows ahead left reaches a loop-named level row too.**
        //
        // A level clear that `cam.plan` proposes names the level's own boundary loop
        // (`region: {loops: [n]}`), so `named` is true and the clip above — `cleared`, the level
        // minus the ground the operations ahead of this one already opened — was thrown away for
        // it: the row claimed the clipped area (its placement is `cleared`) and then laid its path
        // over the whole loop, walking ground the recess before it had already taken.
        //
        // The clip now reaches the row's own selection: the named loop is planned over the part of
        // itself that is still standing. `cleared` is a region, not a mask, so the intersection is
        // taken with the identity that holds for regions — `A ∩ B = A − (A − B)` — rather than a
        // new boolean predicate, which would be a second way of describing the same ground.
        //
        // **Only when `cleared` really is the leftover** (`from_leftover`): a row the document
        // already holds is measured against the level's own footprint so that reopening a design
        // plans the program it was saved with, and trimming such a row to an approximated
        // intersection is exactly the "region that moves on reopen" this guard exists to prevent.
        // A polygon or a sketch a caller drew is untouched (`level` is false for it), and a
        // remainder with nothing in it keeps the whole loop: the caller's own retry
        // ([`plan_proposed_on_face`]) plans the row again on the unclipped level when a clipped
        // plan is refused, so a clip can never take a feature away.
        let kept_in_leftover: Option<Region> = if level && loop_named && from_leftover {
            cleared_region.and_then(|c| {
                let gone = region.difference(c).ok()?;
                // Nothing of the row's own ground has been taken: leave the loop exactly as it is,
                // so a row that was never overlapped keeps the geometry it always had and no
                // boolean pass gets to shave it.
                if gone.area().abs() <= 1e-6 {
                    return None;
                }
                let kept = region.difference(&gone).ok()?;
                let (kept_area, whole) = (kept.area().abs(), region.area().abs());
                (kept_area > 1e-6 && kept_area < whole - 1e-9).then_some(kept)
            })
        } else {
            None
        };
        let region = if level && !named {
            cleared_region.unwrap_or(region)
        } else {
            kept_in_leftover.as_ref().unwrap_or(region)
        };
        // **A level clear leaves the ground that stands above its floor standing.**
        //
        // A pocket that clears a level of the part cuts one depth over one loop, and on a relief the
        // loop does not stop at that level: it passes over a step — a shelf beside a terrace, the
        // top of a boss it wraps — whose own surface stands above the floor the row was given. Cut
        // the whole loop at that floor and the cutter goes through the ground the part keeps, which
        // `cam.verify` reports as a gouge as deep as the step on every move of the pass, and the
        // program is refused at post time. The ground is cut out of the region here, before anything
        // is planned from it, from the same surface map the check reads (`standing_above`), and the
        // row says what it left. A blind pocket below its face, or a region a caller drew, is
        // untouched: this reading is only about a row cutting to a level's own floor.
        // Diagnostic switch while this card measures the defect (`SC_CAM_LEVEL_KEEP=off` plans the
        // row exactly as it was); removed with the rest of the instrumentation.
        let keep_off = std::env::var("SC_CAM_LEVEL_KEEP").is_ok_and(|v| v == "off");
        // **Which rows this reading is about.** A row that names no region of its own cuts a
        // *level's* own ground: a level of another face (`elsewhere`), or the machined face itself
        // cleared down to a floor below it — the whole bowl a rim surrounds, which `cam.plan`
        // proposes as one rough row plus its finish. The ground standing above that floor is not
        // its to cut either way. The old guard asked instead whether the row's floor equalled the
        // face's own height (`(floor + face_z)`, with `face_z` the *face's* z on a face row), so it
        // held for a level of another face and failed for the face's own bowl clear: on the cover
        // lid's rotated side B that row was laid to 6.90 mm straight through a shelf standing at
        // 0.80 mm, 200 gouge findings and 2.99 M gouge cells (t_537aa27c). A pocket the operator
        // drew names its region and is still untouched by this reading.
        if matches!(op.as_str(), "pocket" | "adaptive")
            && !names_own
            && !keep_off
            && let Some(p) = part
        {
            // **A flat level is read by the same rule as a stepped one.** `standing_above`
            // answers `None` when nothing inside the loop stands above the floor — the level is
            // flat, so its own loop is kept whole — and that used to be the end of the reading:
            // the row was planned on the loop as it was, and a loop narrower than the cutter was
            // handed to the pocket planner, which refuses (`a 3.175 mm cutter does not fit in this
            // pocket`) or writes no path at all. The E13g lid's ribbons at −9.15 and −11.35 mm are
            // bands one to one-and-a-half millimetres wide with lower ground on both sides; they
            // are flat, every mill in the rack is wider than the band, and `cam.verify` charged
            // every one of them as material the program never planned to remove. Nothing standing
            // above the floor does not mean nothing to read: it means keep the loop whole, and, if
            // the loop cannot hold the disc, take the ground beside it — exactly as a stepped level
            // does. A level that *can* hold the cutter keeps its own loop byte for byte.
            // **A pocket's own wall is part of its boundary, not a step inside it.** `standing_above`
            // measures every cell of the region whose part surface rises above the floor, and the
            // wall the region is drawn along — whether named as a loop (`region: {loops: […]}`) or
            // as a flat pocket floor (`face: N`) — rises by definition. Subtracting that rim mask
            // withdrew loop-named rows from their wall by one reading cell, and on a face-based
            // circular pocket (such as the board bracket's R=4.7 mm moat) the heightfield's
            // tessellated 32-gon wall chords protrude into the outermost cell of the exact circle,
            // chewing 32 pixel bites out of the wall that offset into 0.10 mm radial scallops. The
            // cells the part keeps above the floor *inside* the region are the step this reading
            // exists for; the outermost cell of the region is the wall. Clip the standing ground to
            // the region's own interior (the region less a one-cell band) whenever the region has an
            // interior, and where nothing of it remains inside — a plain mouth, a flat pocket floor
            // — leave the boundary exactly as it was planned.
            let stepped = match standing_above(job.stock.size, region, p, -floor) {
                Some(stand) if spec.clip_shelves => Some(stand),
                Some(stand) => {
                    let cell = p.cell_mm.max(1e-3);
                    // A raster cell whose centre sits inside `region` near a wall has a square
                    // footprint whose inner corner reaches up to ~1.414*cell inward from the wall.
                    // Stripping a 1.55*cell band avoids raster-phase D-shaped bites out of flat
                    // circular counterbores and recessed pockets while still protecting real islands.
                    let core = region.inflate(-1.55 * cell);
                    if core.is_empty() {
                        if loop_named { None } else { Some(stand) }
                    } else {
                        let band = region.difference(&core).ok();
                        let bare = band.and_then(|band| stand.bare.difference(&band).ok());
                        match bare {
                            Some(bare) if !bare.is_empty() && bare.area().abs() > 1e-4 => {
                                Some(StandingAbove { bare, ..stand })
                            }
                            // Nothing stands *inside* the region above its floor: the wall was the
                            // whole of the reading, so the row is planned on its exact boundary.
                            _ => None,
                        }
                    }
                }
                None => None,
            };
            let kept = match &stepped {
                Some(stand) if spec.clip_shelves => shelf_clearance(
                    region, &stand.bare, p.cell_mm, job_tool.tool.radius(), job_tool.shank * 0.5,
                ).map_err(|why| bad(cmd, why))?,
                Some(stand) => region.difference(&stand.bare).map_err(|e| {
                    bad(
                        cmd,
                        format!("`{id}`: the ground standing above this level's floor could not be cut out of its loop: {e}"),
                    )
                })?,
                None => region.clone(),
            };
            let has_step = stepped.is_some();
            let stand = stepped.unwrap_or_else(StandingAbove::empty);
            // TEMPORARY (t_6c9d71a7): which reading a level row got, and how much each mask holds.
            if let Some(p) = part
                && std::env::var_os("SC_CAM_PROBE").is_some()
                && op == "pocket"
            {
                eprintln!(
                    "LEVEL `{id}` face {face_index} floor {:.4}: given {:.2} mm2, stands {:.2} mm2 (z {:.3}), kept {:.2}, level_kept {:.2}",
                    -floor,
                    region.area().abs(),
                    stand.area,
                    stand.z,
                    kept.area().abs(),
                    level_kept.as_ref().map_or(f64::NAN, |r| r.area().abs()),
                );
                let _ = p;
            }
            if kept.area().abs() <= 1e-6 {
                return Err(bad(cmd, level_all_standing_refusal(&id, face_index, -floor, &stand)));
            }
            // **A clip that leaves nowhere for the cutter to stand is not a plan.**
            //
            // The subtraction is coarse by construction: the mask is grown one cell so the cutter
            // keeps clear of the step it leaves, and on a level a few millimetres across that grown
            // cell is the whole level. What is left then is a sliver no disc of this cutter fits
            // in, and planning it fails *editing the job at all* — `cam.job` refuses the whole
            // session over one 12 mm² level on the E13g lid (`plan-3-pocket`: "a 3.175 mm cutter
            // does not fit in this pocket"), which takes the other sixty-nine operations down with
            // it (t_c0d77203). So the row that cannot be clipped usefully is planned exactly as it
            // was, and the note says which reading it lost; `cam.verify` still judges the program
            // move by move, which is the check that catches a step this row crosses.
            let reachable = kept.inflate(-(job_tool.tool.diameter / 2.0));
        if !reachable.is_empty() {
            // **A flat level that holds the cutter is planned exactly as it always was**: its own
            // loop, no note and no credit, because nothing about the reading changed for it.
            if has_step {
                notes.push(level_standing_note(-floor, &format!("T{} (Ø{:.3} mm)", job_tool.number, job_tool.tool.diameter), &stand));
                level_credit = Some(kept.clone());
                level_kept = Some(kept.clone());
            }
            // **And the fingers of that same level the disc cannot enter get a lap beside them.**
            // A level is planned by its *widest* place, so a band narrower than the cutter is never
            // entered by it: the ring planner stops at the band's mouth and the material over the
            // whole band stands, although a pass beside it — on ground that already stands at or
            // below the same floor, where the disc is cutting air — sweeps its top off. That is
            // room and not a rack limit ([`level_fingers`]); where the level has none the row is
            // left exactly as it was and the reading is the plan's own `skipped` entry
            // ([`crate::cmd::cam_plan`]'s `level_finish_row`).
            //
            // It is read on **every** row of the level, not only the last one: a rough row's lap is
            // coarse (its own stepover) and cuts air over ground the rows behind it will deepen, so
            // it costs a few rings and takes the bands off at the level they belong to; and the
            // check charges the material against whichever row is nearest it, so the plan must not
            // depend on a narrower row being chosen later to take what this row already names.
            let radius = job_tool.tool.diameter / 2.0;
            // **A row that named its ground is not given a lap beside it.** The room `level_fingers`
            // reads is the level's own loop grown into the air beside it — ground the row did not
            // name and the check will not allow it into (`cutter_escape` judges the path against the
            // row's own region, so a grown ring is a refusal). Growth is the level clear's privilege;
            // a named row keeps the ground it declared and the plan's `skipped` entry names what it
            // leaves.
            if !named && spec.member_faces.is_empty() && !spec.clip_shelves {
                let mut room = kept.clone();
                let mut extended = false;
                if let Some(over) = level_open_overhang(job.stock.size, &kept, p, -floor, radius) {
                    if let Ok(u) = room.union(&over) {
                        if u.area().abs() > room.area().abs() + 1e-6 {
                            room = u;
                            extended = true;
                        }
                    }
                }
                if let Some((with_fingers, fingers)) = level_fingers(job.stock.size, &room, p, -floor, radius) {
                    notes.push(level_fingers_note(
                        -floor,
                        &format!("T{} (Ø{:.3} mm)", job_tool.number, job_tool.tool.diameter),
                        fingers,
                        &with_fingers,
                        &kept,
                    ));
                    room = with_fingers;
                    extended = true;
                }
                if extended {
                    level_credit = Some(kept.clone());
                    level_kept = Some(room);
                }
            }
        } else {
            // **Nowhere inside the level for the cutter to stand.** The region this row was given is
            // narrower than the cutter after the ground above its floor is taken out, so a path
            // planned from it either does not move or is refused outright. The ground *beside* the
            // level is where the disc has to stand — over it the cutter is cutting air, because that
            // ground already stands at or below this floor — so the row is planned on the level
            // grown by the cutter's reach inside that allowance (`level_apron`). Only a level that
            // cannot be planned at all takes this path: a level wide enough to hold the cutter keeps
            // its own loop, byte for byte, which is what the pinned programs measure.
            // **A named ground is never grown.** The apron is the level's own loop opened into the
            // air beside it, and a row that declared its region may not be planned outside it (the
            // check below would refuse the row): a row whose own ground cannot hold the cutter is
            // planned as it stands, and the note says so.
            let room = if named || !spec.member_faces.is_empty() || spec.clip_shelves {
                None
            } else {
                level_apron_dist(job.stock.size, region, p, -floor, job_tool.tool.diameter + p.cell_mm.max(1e-3))
                    .and_then(|a| if has_step { a.difference(&stand.bare).ok() } else { Some(a) })
            };
            if !spec.member_faces.is_empty() || spec.clip_shelves {
                return Err(bad(cmd, format!("no room for this cutter on stepped level `{id}`")));
            }
            match room {
                Some(a) if !a.inflate(-(job_tool.tool.diameter / 2.0)).is_empty() => {
                    notes.push(level_apron_note(-floor, &format!("T{} (Ø{:.3} mm)", job_tool.number, job_tool.tool.diameter), &stand, &kept, &a));
                    if dbg_pocket {
                        let eroded = a.inflate(-(job_tool.tool.diameter / 2.0));
                        eprintln!(
                            "level-clear `{id}` face {face_index} z {:.3}: apron for a level with nowhere to stand — level {:.2} mm2 in {} ring(s), standing {:.2} mm2 up to z {:.2}, room {:.2} mm2 in {} ring(s) (cutter-sized after {:.4} mm2)",
                            -floor,
                            kept.area().abs(),
                            kept.loops().len(),
                            stand.area,
                            stand.z,
                            a.area().abs(),
                            a.loops().len(),
                            eroded.area().abs()
                        );
                    }
                    level_credit = Some(kept);
                    level_kept = Some(a);
                }
                _ if has_step => notes.push(format!(
                    "the ground standing above this level's floor covers all of it ({:.2} mm², up to z = {:.2} mm at ({:.2}, {:.2}) mm): cutting it out leaves a sliver no Ø{:.3} mm cutter fits in, so the row is planned as it stands and `cam.verify` names any step it crosses",
                    stand.area,
                    stand.z,
                    stand.at[0],
                    stand.at[1],
                    job_tool.tool.diameter
                )),
                // **Flat, and still narrower than every mill that could stand beside it**: there
                // is no ground at or below this floor within the cutter's reach, so nothing can be
                // planned here by any re-path of this row. The note says which reading narrowed it
                // so the plan is not silent about material it leaves.
                _ => notes.push(format!(
                    "this level's own loop is {:.2} mm² and narrower than the Ø{:.3} mm cutter, and there is no ground at or below its floor at z = {:.2} mm within the cutter's reach for the disc to stand in: the row is planned on the loop as it stands and `cam.verify` names the band it cannot take",
                    kept.area().abs(),
                    job_tool.tool.diameter,
                    -floor
                )),
            }
        }
    }
        let region = level_kept.as_ref().unwrap_or(region);
        // **The keep-outs, cut out of the area this operation clears.** An area-clearing operation
        // routes around a no-go volume instead of being refused: the volume's own footprint, grown
        // by whatever part of the tool can meet it at this depth, is subtracted from the region
        // before it is planned, so every path the planner builds goes round it and the check has
        // nothing left to find. `outer` — what a contour profiles — is left alone, because a
        // profile cannot be routed: a keep-out on it is refused by `cam_keepout::route` below.
        let env = envelope_of(job_tool, &job.machine);
        let mut clipped: Option<(cam_core::region::Region, Vec<String>)> = None;
        if !keepouts.is_empty() && cuts_inside(op.as_str()) {
            let (cut, took) =
                cam_keepout::clip(region, &keepouts, &env, floor, job_tool.tool.diameter / 2.0).map_err(|m| bad(cmd, format!("`{id}`: {m}")))?;
            if !took.is_empty() {
                if cut.is_empty() || cut.area().abs() <= 1e-6 {
                    return Err(bad(
                        cmd,
                        format!(
                            "the keep-out {} is in the way of `{id}`: it covers the whole area this operation was planned to cut, so there is nothing left of it that the tool can reach without entering the volume. Move the keep-out, or cut this feature somewhere the clamp is not",
                            took.iter().map(|n| format!("`{n}`")).collect::<Vec<_>>().join(" and ")
                        ),
                    ));
                }
                clipped = Some((cut, took));
            }
        }
        let region = clipped.as_ref().map_or(region, |(cut, _)| cut);
        planned_region = Some(region.clone());
        // TEMPORARY (t_6c9d71a7): the surface the planner reads at the check's failing places, and
        // whether each row is planned over them at all.
        if let (Some(t), Some(points)) = (part, std::env::var_os("SC_CAM_PROBE")) {
            for tok in points.to_string_lossy().split(';') {
                let mut it = tok.split(':');
                let (Some(xs), Some(ys)) = (it.next(), it.next()) else { continue };
                let (Ok(x), Ok(y)) = (xs.trim().parse::<f64>(), ys.trim().parse::<f64>()) else { continue };
                eprintln!(
                    "PROBE `{id}` floor {:.4}: ({x:.3}, {y:.3}) surface {:.4} in_region {}",
                    -floor,
                    t.at(x, y),
                    region.contains(P2::new(x, y)),
                );
            }
        }
        let exterior_edges = || {
            if picked.is_some() || job.is_rotary() || !job.fixtures.is_empty() || !keepouts.is_empty() || job.setup.setup_count() != 1 {
                return Vec::new();
            }
            exterior_blank_edges(region, job.stock.xy_bounds(), job_tool.tool.radius() + stock_to_leave)
        };
        let incoming = job.operations.last().and_then(|prev| {
            let prior = job.setup.operations.iter().find(|s| s.id == prev.id)?;
            if prior.setup != spec.setup || prior.tool != spec.tool || prior.id == spec.id {
                return None;
            }
            let [x, y, _] = prev.segments.last()?.to();
            Some(P2::new(x, y))
        });
        if dbg_pocket && matches!(op.as_str(), "pocket" | "adaptive") {
            dbg_region = Some(region.clone());
        }
        match op.as_str() {
            "face" => {
                // **What stands above the face at this index.** A flat job faces off the stock's
                // allowance: a skim of the top. A rotary job's blank is a *section* — round, square
                // or a bar — and the material above the face is where that section's top is at this
                // index, not where the box drawn round the blank ends. A 50 × 20 bar faced at A0 has
                // the bar's wide face on top: the pass starts there and takes what is really above
                // the part, instead of stepping down 15 mm of air to reach the frame's datum.
                //
                // `face_z` and the blank's top are both in the stock frame (Z = 0 at the highest the
                // blank ever reaches), so the difference is the material to take, and on round stock
                // the top is 0 — the same numbers, and the same program, as before.
                let index = usize::from(spec.setup);
                let a = job.setup.index_of(index);
                // R28-P0-03, R29-P0-05, R29-P2-01 & R30-P0-05: Shared authoritative facing resolver.
                let (from, _skim, floor) =
                    resolve_facing_skim_and_floor(job, spec, face_index, face_z, rotary_top_z, cmd)?;
                let mut face_bounds = job.blank_bounds_at(a);
                if job.is_rotary()
                    && let Some(stock_model) = stock
                    && matches!(stock_model.origin(), crate::cmd::cam_stock::StockOrigin::Carried { .. })
                    && let Some(active) = stock_model.bounds_above(floor)
                {
                    let min_x = face_bounds.min.x.max(active.min.x);
                    let min_y = face_bounds.min.y.max(active.min.y);
                    let max_x = face_bounds.max.x.min(active.max.x);
                    let max_y = face_bounds.max.y.min(active.max.y);
                    if max_x > min_x + 1e-3 && max_y > min_y + 1e-3 {
                        face_bounds = cam_core::geom::Bounds { min: P2::new(min_x, min_y), max: P2::new(max_x, max_y) };
                    }
                }
                let mut req = FaceRequest::new(&id, &job_tool.tool, settings, face_bounds, floor);
                req.from = from;
                // A facing pass cuts open air on one side: the wall is only the blank's edge, so it
                // has no gorge for a shank to bear on.
                req.reach = Reach { surface: highest_surface(stock, &job.region), clearance: f64::INFINITY, ..Reach::default() };
                req.policy = policy;
                // **A face pass routes round a keep-out too.** Facing is a raster over the whole
                // blank, and a clamp bolted across a corner of it is the commonest way a facing
                // pass breaks a machine: the tool-centre rectangle loses the volume's footprint,
                // grown by the widest part of the tool plus the volume's margin, and the planner
                // cuts each pass only in the spans that are left. A job with no keep-outs keeps
                // the plain raster, byte for byte.
                if !keepouts.is_empty() {
                    let env = envelope_of(job_tool, &job.machine);
                    let mut allowed = Region::rect(face_bounds.inflate(job_tool.tool.diameter / 2.0));
                    let mut in_the_way: Vec<String> = Vec::new();
                    for k in &keepouts {
                        let Some(reach) = k.reach_over(&env, floor, from) else { continue };
                        // Plus the planning slop, for the same reason as `cam_keepout::clip`: the
                        // raster is built by offsetting this boundary, and the offset rounds.
                        let blocked = Region::new(vec![k.footprint(reach + cam_keepout::PLAN_SLOP_MM)]);
                        allowed = allowed
                            .difference(&blocked)
                            .map_err(|e| bad(cmd, format!("the keep-out `{}` could not be cut out of `{id}`'s face: {e}", k.name)))?;
                        in_the_way.push(k.name.clone());
                    }
                    if allowed.area().abs() <= 1e-6 {
                        return Err(bad(
                            cmd,
                            format!(
                                "the keep-out{} {} stand{} over the whole face `{id}` clears, so there is nothing left of it the tool can reach without entering {}: move the keep-out, or face the blank before bolting it down",
                                if in_the_way.len() == 1 { "" } else { "s" },
                                in_the_way.iter().map(|n| format!("`{n}`")).collect::<Vec<_>>().join(" and "),
                                if in_the_way.len() == 1 { "s" } else { "" },
                                if in_the_way.len() == 1 { "it" } else { "them" }
                            ),
                        ));
                    }
                    if !in_the_way.is_empty() {
                        req.region = Some(allowed);
                    }
                }
                let planned = cam_core::ops::face::plan(&req);
                if let Ok(ref op) = planned {
                    let min_z = op.min_z();
                    // R29-P2-02: Reject BOTH deeper-than-floor AND non-finite `floor`/`min_z`!
                    if !floor.is_finite() || !min_z.is_finite() || min_z < floor - 1e-4 {
                        return Err(bad(
                            cmd,
                            format!(
                                "`{id}`'s facing motion produced invalid depth {min_z:.4} mm for resolved target floor {floor:.4} mm"
                            ),
                        ));
                    }
                }
                planned
            }
            "pocket" => {
                // **The level's own cleared region, hole mouths filled in**, is `region` here: a
                // pocket on a level plans on the face with its hole mouths taken and the real
                // islands still out ([`crate::cmd::cam_plan::level_region`]), and the keep-outs are
                // subtracted from that same region above, before this arm runs. The reach and the
                // room are read from the region the rows are cut in, so the cutter that enters a
                // mouth is planned against the wall it really has.
                if std::env::var_os("SOLIDCRAFT_KEEPOUT_TRACE").is_some() && !keepouts.is_empty() {
                    let rb = region.bounds();
                    let bb = rb.map_or_else(|| "none".to_string(), |b| format!("x {:.4}..{:.4} y {:.4}..{:.4}", b.min.x, b.max.x, b.min.y, b.max.y));
                    eprintln!(
                        "TRACE pocket `{id}`: region {bb} area {:.3} loops {} clipped={} cleared={} floor {floor:.3} diameter {:.4}",
                        region.area().abs(),
                        region.loops().len(),
                        clipped.is_some(),
                        cleared_region.is_some(),
                        job_tool.tool.diameter
                    );
                }
                let surf = highest_surface(stock, region);
                let mut req = PocketRequest::new(&id, &job_tool.tool, wall_settings, region, -floor);
                req.raster = spec.raster;
                if entry == cam_core::entry::EntryMode::Auto && spec.after.is_none() {
                    req.open_edges = exterior_edges();
                }
                // Only an actual predecessor on the same floor may turn a
                // new pocket into a wall pass. Prove the floor from live stock.
                if let (Some(id), Some(model)) = (&spec.after, stock)
                    && job.setup.operations.iter().any(|rough| {
                        rough.id == *id
                            && matches!(rough.op.as_str(), "pocket" | "adaptive")
                            && rough.setup == spec.setup
                            && rough.depth == spec.depth
                            && rough.cut.stock_to_leave.unwrap_or_default() > 0.
                    })
                    && stock_to_leave == 0.
                    && !spec.raster
                    && let Some(open) = crate::cmd::cam_plan::stock_open_for_finish(region, model, floor)
                    && open.area().abs() > 0.5 * region.area().abs()
                {
                    req.cleared_floor = Some(open);
                }
                req.corner_min_feed = corner_min_feed;
                req.cap_ring_feed = power_limited || thermal_active;
                req.reach =
                    Reach { surface: surf, clearance: wall_relief(job_tool), ..Reach::default() };
                req.material = job.material.clone();
                // The arc fit tolerance can span a substantial fraction of a micro-tool.
                req.arcs = job_tool.tool.diameter > 0.15;
                req.radial_stock = stock_to_leave;
                req.policy = policy;
                // **The entry the operator asked for, not the one the planner would have picked.**
                // `auto` is the planner's own policy, so an operation that never set a word plans
                // exactly what it planned before this field existed.
                req.entry = entry;
                req.ramp_angle_deg = ramp_angle;
                // Per-Z-level stock-aware air-cut clipping: when earlier shallower pockets already
                // cleared a substantial portion of this pocket's footprint down to an intermediate
                // Z level, restrict that Z level to the remaining uncut sub-region grown by
                // `2 * r_eff + cell` and intersected with `region` (proven to keep every valid
                // tool center reaching uncut stock while staying strictly inside `region`).
                if let Some(stock_model) = stock
                    && req.cleared_floor.is_none()
                    && !req.raster
                    && req.open_edges.is_empty()
                    && std::env::var_os("SC_CAM_NO_LEVEL_CLIP").is_none()
                    && !region.is_empty()
                    && surf > -floor + 1e-6
                {
                    let full_area = region.area().abs();
                    // Only clip intermediate Z levels when the pocket is genuinely cutting new
                    // depth (not a repeat/spring pass whose floor is already cleared in stock).
                    let floor_open = crate::cmd::cam_plan::stock_open_below(job.stock_envelope(), region, stock_model, floor)
                        .map_or(0.0, |o| o.area().abs());
                    let start_z = if surf.is_finite() && surf < -1e-6 && surf > -floor + 1e-6 { surf } else { 0.0 };
                    if floor_open < 0.85 * full_area
                        && let Ok(z_levels) = cam_core::ops::z_levels_from(start_z, -floor, req.settings.stepdown)
                        && z_levels.len() > 1
                    {
                        let r_eff = job_tool.tool.diameter / 2.0 + stock_to_leave;
                        let cell = stock_model.cell_mm().max(0.15);
                        for &z in &z_levels[..z_levels.len() - 1] {
                            let d = -z;
                            if !(d > 1e-6) {
                                continue;
                            }
                            let Some(open) = crate::cmd::cam_plan::stock_open_below(job.stock_envelope(), region, stock_model, d) else {
                                continue;
                            };
                            if open.area().abs() < 0.15 * full_area {
                                continue;
                            }
                            let uncut = region.difference(&open).unwrap_or_else(|_| region.clone());
                            if uncut.area().abs() <= 0.05 {
                                req.level_regions.push((z, Region::empty()));
                            } else {
                                let grown = uncut.inflate(2.0 * r_eff + cell);
                                if let Ok(work_z) = grown.intersection(region)
                                    && work_z.area().abs() < 0.85 * full_area
                                    && !work_z.inflate(-r_eff).is_empty()
                                {
                                    req.level_regions.push((z, work_z));
                                }
                            }
                        }
                    }
                }
                // Replay only the core output. Feed caps, keep-out routing,
                // cutter escape checks and placement are resolved anew.
                if let Some(hit) = context.winner
                    && hit.placement.tool == job_tool.number && hit.key.matches(&req)
                {
                    #[cfg(test)]
                    POCKET_HITS.with(|n| n.set(n.get() + 1));
                    if context.capture {
                        context.measured = Some((hit.key.clone(), hit.core.clone()));
                    }
                    Ok(hit.core.clone())
                } else {
                    let components = if spec.clip_shelves || !spec.member_faces.is_empty() {
                        floor_components(region).map_err(|why| bad(cmd, why))?
                    } else {
                        Vec::new()
                    };
                    let planned = if components.len() < 2 {
                        cam_core::ops::pocket::plan(&req)
                    } else {
                        // Each piece needs its own entry and retract. A level mask
                        // for the unsplit region could lead a piece into its neighbour.
                        let mut combined: Option<Operation> = None;
                        for piece in &components {
                            if piece.erode(job_tool.tool.radius() + stock_to_leave).is_empty() {
                                continue;
                            }
                            let mut local = req.clone();
                            local.region = piece;
                            local.level_regions.clear();
                            local.open_edges.clear();
                            let path = cam_core::ops::pocket::plan(&local).map_err(|e| bad(cmd, e.to_string()))?;
                            if let Some(first) = &mut combined {
                                if let (Some(a), Some(b)) = (&mut first.direction, &path.direction) {
                                    let offset = first.segments.iter().filter(|s| s.is_cut()).count();
                                    a.absorb(b);
                                    a.non_wall_cuts.extend(b.non_wall_cuts.iter().map(|n| n + offset));
                                }
                                first.entries.extend(path.entries);
                                first.segments.extend(path.segments);
                            } else {
                                combined = Some(path);
                            }
                        }
                        Ok(combined.ok_or_else(|| bad(cmd, "no accessible floor component"))?)
                    };
                    if context.capture && let Ok(path) = &planned {
                        context.measured = Some((PocketKey::of(&req), path.clone()));
                    }
                    planned
                }
            }
            // **A rest pass is a pocket whose region came from the stock, not from the part.** The
            // clearing arithmetic is the same one — offsets, rings, a raster — and it must be the
            // same one: a second way of clearing an area is a second way to leave a different
            // finish. Everything that makes it a *rest* pass is upstream of here: the region is the
            // leftover the reference cutter could not reach, and the floor is the level it was
            // cutting to.
            "rest" => {
                // **The shape is decided per piece, and a corner is cut along, not plunged.**
                // `cam_rest` measures each leftover standing above the floor beyond the reference
                // cutter's reach and plans it at its own scale: one level, the leftover's own
                // height. A piece wide enough to hold a ring of this cutter is planned as rings
                // over a site grown until the erosion is non-empty; a piece thinner than the
                // cutter is planned as a pencil stroke down its own medial line — the wall offset
                // the operator's own hand follows — because there is no ring to plan inside a
                // 1.24 mm lens, and the alternative the pocket planner offers is a hair of a ring
                // and five descents that take the lens by stabbing it.
                //
                // The two can stand in one pass, so this arm posts the strokes and the rings
                // together and never a ring inside a corner.
                let mut strokes = None;
                if let Some(r) = rest.as_ref() {
                    if !r.strokes.is_empty() {
                        strokes = Some(crate::cmd::cam_rest::chain_strokes(
                            &settings,
                            r.surface,
                            floor,
                            &r.strokes,
                            (keepouts.is_empty() && job.fixtures.is_empty()).then_some((&r.model, job_tool.tool.radius(), &r.limit)),
                            incoming,
                        ));
                    }
                }
                // A rest pass with neither a stroke nor a site would be an empty program; the
                // planner's own region is what such a pass was before this split, and its own
                // refusal is more use than a panic.
                let rings_site = rest.as_ref().and_then(|r| r.rings_site.clone()).or_else(|| match (rest.as_ref(), strokes.is_some()) {
                    (Some(r), false) if r.strokes.is_empty() => Some(r.cut_region.clone()),
                    (None, false) => Some((*region).clone()),
                    _ => None,
                });
                let rings = rings_site.map(|site| {
                    let mut req = PocketRequest::new(&id, &job_tool.tool, wall_settings, &site, -floor);
                    req.corner_min_feed = corner_min_feed;
                    req.cap_ring_feed = power_limited || thermal_active;
                    // The cut starts on the material that is really standing there — the swept
                    // stock's own surface, not the plan's idealised floor — so the first level it
                    // takes is the corner, and not a pass through air down to it.
                    let surface = rest.as_ref().map_or_else(|| highest_surface(stock, region), |r| r.surface);
                    req.reach = Reach { surface, clearance: f64::INFINITY, ..Reach::default() };
                    req.material = job.material.clone();
                    req.arcs = true;
                    req.radial_stock = stock_to_leave;
                    req.policy = policy;
                    req.entry = entry;
                    req.ramp_angle_deg = ramp_angle;
                    // **A rest ring enters on the floor the reference cutter already opened.** The
                    // leftover is by construction only what stood *beyond* that cutter's reach, so
                    // the widest point of the site is over the leftover itself — the one place this
                    // cutter must not plunge. The site does hold the open floor beside it (it was
                    // grown to), and `cam_rest::open_floor_beside` finds the middle of it: a
                    // descent that removes nothing, with the first ring taking the corner from the
                    // open side.
                    if let Some(r) = rest.as_ref() {
                        if let Some(at) = r.rings_entry.or(r.entry) {
                            req.entry_at = Some(at);
                            req.entry = cam_core::entry::EntryMode::Plunge;
                        }
                    }
                    cam_core::ops::pocket::plan(&req)
                });
                let operation = match (rings, strokes) {
                    (Some(rings), Some(strokes)) => match (rings, strokes) {
                        (Ok(mut op), Ok(mut moves)) => {
                            op.segments.append(&mut moves);
                            Ok(op)
                        }
                        (Err(e), _) | (_, Err(e)) => Err(e),
                    },
                    (Some(rings), None) => rings,
                    (None, Some(strokes)) => strokes.map(|segments| cam_core::model::Operation {
                        id: id.clone(),
                        kind: cam_core::model::OpType::Pocket,
                        tool: job_tool.tool.id.clone(),
                        settings,
                        segments,
                        direction: None,
                        // A rest pass cuts along the leftover; it does not descend into a hole, so
                        // it has no entries to explain.
                        entries: Vec::new(),
                    }),
                    // Unreachable: the fallback above gives a site whenever no stroke exists.
                    (None, None) => Err(cam_core::error::Error::Invariant("a rest pass planned neither a stroke nor a ring".to_string())),
                };
                // **What the pass really does**, measured against the stock it was planned from —
                // the **swept** one, not the sequence's idealised model. A pocket row claims its
                // whole region cleared, and measuring a rest pass against that reading would say
                // every move runs over open floor: the exact answer the pass exists to disprove.
                let mut measured = None;
                if let (Ok(op), Some(r)) = (&operation, rest.as_ref()) {
                    let e = crate::cmd::cam_rest::engagement(&r.model, &op.segments, floor, job_tool.tool.diameter / 2.0);
                    if e.feed_mm > 1e-6 {
                        notes.push(format!(
                            "of the {:.1} mm it feeds, {:.1} mm runs with the cutter in the leftover and {:.1} mm with it clear of every point of material; {:.1} mm of rapid runs below the stock's top",
                            e.feed_mm, e.cut_mm, e.air_mm, e.rapid_at_depth_mm
                        ));
                    }
                    // **The descents, said out loud.** The count is the difference between a corner
                    // finished by cutting along it and one stabbed twenty times, and the volume is
                    // the material the stabbing took.
                    if e.descents > 0 {
                        notes.push(format!(
                            "the program descends {} {} below the stock's top ({:.1} mm of entry), removing {:.3} mm³ of material on the way down — the rest of the {:.1} mm² is cut along the leftover",
                            e.descents,
                            if e.descents == 1 { "time" } else { "times" },
                            e.descent_mm,
                            e.descent_mm3,
                            rest.as_ref().map_or(0.0, |r| f64::from(r.cut_area))
                        ));
                    }
                    measured = Some(e);
                }
                if let (Some(r), Some(e)) = (rest.as_mut(), measured) {
                    r.engagement = e;
                    // The row's note quotes the descents' own travel, so it is said again now that
                    // the program has been measured — in the slot it already held.
                    r.refresh_words();
                    if let Some(at) = rest_note_at {
                        if let Some(slot) = notes.get_mut(at) {
                            *slot = r.words.clone();
                        }
                    }
                }
                operation
            }
            "adaptive" => {
                // Same region rule as the pocket above: on a level, the mouths of its holes are the
                // pocket's work, not its walls — and the keep-outs are already out of it.
                let mut req = AdaptiveRequest::new(&id, &job_tool.tool, wall_settings, region, -floor);
                req.cap_feed = power_limited || thermal_active;
                req.reach =
                    Reach { surface: highest_surface(stock, region), clearance: wall_relief(job_tool), ..Reach::default() };
                req.material = job.material.clone();
                req.arcs = true;
                req.radial_stock = stock_to_leave;
                req.policy = policy;
                req.entry = entry;
                req.ramp_angle_deg = ramp_angle;
                // An unstated operation inherits the resolved cutter limits.
                // Adaptive defaults may tighten those limits, never raise them.
                req.engagement = spec.cut.stepover.unwrap_or_else(|| {
                    settings.stepover.min(cam_core::ops::adaptive::default_engagement(&job_tool.tool))
                });
                let policy = job_tool.tool.diameter * cam_core::ops::adaptive::AXIAL_DEPTH_FACTOR;
                req.axial_depth = Some(spec.cut.stepdown.unwrap_or_else(|| settings.stepdown.min(policy)));
                if entry == cam_core::entry::EntryMode::Auto {
                    req.open_edges = exterior_edges();
                }
                cam_core::ops::adaptive::plan(&req)
            }
            "contour" => {
                // **The part's own release ring is cut from the outside, always.** The ring is the
                // part's shadow: inside it is part material at every depth, so a cut riding inside
                // it would pass through the part. An omitted `side` means `outside` here rather
                // than following the face's own default, which is a pocket floor's rule.
                let release_ring = spec.region.as_ref().is_some_and(|r| r.silhouette);
                let side = resolve_contour_side(spec.side.as_deref(), release_ring, needs_depth, &id, cmd)?;
                resolved_contour_side = Some(side);
                let mut req = ContourRequest::new(&id, &job_tool.tool, wall_settings, outer, side, -floor);
                req.corner_min_feed = corner_min_feed.filter(|_| !spec.transition_feed || job_tool.auto_rates);
                req.corner_relief = spec.corner_relief;
                req.smart_seam = spec.smart_seam || spec.finish_leads;
                req.overlap = spec.overlap;
                // A profile cuts one side of its loop and leaves the other in air: there is no
                // gorge whose wall a shank could bear on.
                let lead_reach = |lead: Option<cam_core::ops::trace::Lead>| -> f64 {
                    match lead {
                        Some(l) if l.kind == cam_core::ops::trace::LeadKind::Arc => l.size.max(0.0) * std::f64::consts::SQRT_2,
                        Some(l) => l.size.max(0.0),
                        None => 0.0,
                    }
                };
                let lead_pad = lead_reach(lead_in).max(lead_reach(lead_out));
                let contour_surface = match side {
                    Side::Outside => {
                        let mut probe = outer.inflate(job_tool.tool.diameter + stock_to_leave + lead_pad);
                        if !keepouts.is_empty() {
                            let env = envelope_of(job_tool, &job.machine);
                            for k in &keepouts {
                                let Some(reach) = k.reach_over(&env, -floor, 0.0) else { continue };
                                let blocker = Region::new(vec![k.footprint(reach + cam_keepout::PLAN_SLOP_MM)]);
                                if let Ok(diff) = probe.difference(&blocker)
                                    && !diff.is_empty()
                                {
                                    probe = diff;
                                }
                            }
                        }
                        highest_surface(stock, &probe)
                    }
                    Side::Inside => {
                        if lead_pad > 1e-6 {
                            let probe = outer.inflate(lead_pad + job_tool.tool.radius());
                            highest_surface(stock, &probe)
                        } else {
                            highest_surface(stock, outer)
                        }
                    }
                };
                req.reach = Reach { surface: contour_surface, clearance: f64::INFINITY, ..Reach::default() };
                req.material = job.material.clone();
                req.arcs = true;
                req.tabs = tabs;
                req.radial_stock = stock_to_leave;
                req.policy = policy;
                // Finding 4: if this contour has zero stock_to_leave and follows an earlier roughing
                // pass on the same setup, face, and matching boundary (same loop ordinals, and same
                // side for contours or `Side::Inside` when finishing a pocket/adaptive wall), treat
                // it as a light finishing wall pass (`radial_engagement = Some(prior_leave)`) so it
                // keeps its nominal finishing feed instead of being derated to 70%. Never match an
                // interior pocket when planning an `Outside` parting contour.
                if stock_to_leave <= 1e-4 {
                    let cur_loops = spec.region.as_ref().map(|r| r.loops.as_slice()).unwrap_or(&[]);
                    let prior_leave = job
                        .operations
                        .iter()
                        .rev()
                        .find_map(|p| {
                            let pspec = job.setup.operations.iter().find(|s| s.id == p.id)?;
                            if pspec.setup != spec.setup {
                                return None;
                            }
                            let place = job.placement.get(p.id.as_str())?;
                            if place.face != face_index
                                || place.stock_to_leave <= 1e-4
                                || place.depth < floor - 0.05
                            {
                                return None;
                            }
                            let p_loops = pspec.region.as_ref().map(|r| r.loops.as_slice()).unwrap_or(&[]);
                            // Empty ordinals also describe arbitrary drawn geometry.
                            // Match the resolved stock-frame selection before crediting it.
                            if p_loops != cur_loops || place.region.kind != placed.kind
                                || (place.face_z - face_z).abs() > 1e-6
                                || (cur_loops.is_empty() && picked.as_ref().is_some_and(|s| s.area != place.planned))
                            {
                                return None;
                            }
                            match p.kind {
                                cam_core::model::OpType::Contour => {
                                    let same_side = place.contour_side == Some(side);
                                    same_side.then_some(place.stock_to_leave)
                                }
                                cam_core::model::OpType::Pocket | cam_core::model::OpType::Adaptive => {
                                    (side == Side::Inside).then_some(place.stock_to_leave)
                                }
                                _ => None,
                            }
                        });
                    if let Some(ae) = prior_leave {
                        req.radial_engagement = Some(ae);
                    }
                }
                // A linked repeat of the exact same tabbed finish can start
                // in its cleared kerf. Require the actual preceding motion and
                // resolved wall as well as the document dependency. A changed
                // tool, tab, setup, seam or entry restores normal depth planning.
                if spec.corner_relief && side == Side::Outside && tabs.is_some() && stock_to_leave == 0.
                    && !spec.finish_leads && lead_in.is_none() && lead_out.is_none()
                    && let Some(parent) = spec.after.as_ref()
                    && let Some(prev) = job.operations.last().filter(|p| &p.id == parent && !p.segments.is_empty())
                    && let Some(prior) = job.setup.operations.iter().find(|s| s.id == prev.id)
                    && prior.after.is_some()
                    && let Some(place) = job.placement.get(parent)
                    && place.face == face_index && place.depth == floor && place.planned == *region
                    && place.contour_side == Some(side) && place.tool == job_tool.number
                    && *prior == (solidcraft_doc::cam::CamOperation {
                        id: prior.id.clone(), after: prior.after.clone(), reason: prior.reason.clone(),
                        thermal_cut: prior.thermal_cut, ..spec.clone()
                    })
                {
                    req.reach.surface = -floor;
                    if !job_tool.auto_rates || settings.pin_feed {
                        req.settings.pin_feed = true;
                    } else {
                        let minimum = min_feed.unwrap_or_default();
                        if minimum > req.settings.feed {
                            return Err(bad(cmd, format!("Spring pass {id} requires at least {minimum} mm/min at this spindle speed")));
                        }
                        req.settings.feed = (0.9 * req.settings.feed).max(minimum);
                    }
                }
                if let Some(t) = tabs {
                    contour_tab_keepouts = cam_core::ops::contour::tab_keepouts_for(
                        outer,
                        side,
                        job_tool.tool.diameter,
                        stock_to_leave,
                        -floor,
                        t,
                    );
                }
                // How the cutter gets on and down: its own ramp by default, a plunge where the
                // operator asked for one, and a lead where the wall should be entered along a
                // curve instead of at the seam.
                req.entry = entry;
                req.ramp_angle_deg = ramp_angle;
                req.lead_in = lead_in;
                req.lead_out = lead_out;
                let automatic = (spec.finish_leads && lead_in.is_none() && lead_out.is_none())
                    .then(|| checked_finish_leads(job, job_tool, &req, stock, part))
                    .flatten();
                let mut planned = automatic.map_or_else(|| cam_core::ops::contour::plan(&req), Ok);
                // R4-P0-06: Verify actual emitted contour + lead-in/lead-out centerline against
                // live stock so no lead (inside or outside) ever descends below surviving material.
                if let (Ok(op_built), Some(sm)) = (&planned, stock)
                    && (lead_in.is_some() || lead_out.is_some())
                {
                    let mut seg_pts: Vec<P2> = Vec::new();
                    let mut cur_xy: Option<P2> = None;
                    for seg in &op_built.segments {
                        match seg {
                            cam_core::model::Segment::Rapid { to } => {
                                cur_xy = Some(P2::new(to[0], to[1]));
                            }
                            cam_core::model::Segment::Feed { to, .. } | cam_core::model::Segment::Arc { to, .. } => {
                                let p = P2::new(to[0], to[1]);
                                if let Some(prev) = cur_xy {
                                    seg_pts.push(prev);
                                    seg_pts.push(P2::new((prev.x + p.x) * 0.5, (prev.y + p.y) * 0.5));
                                }
                                seg_pts.push(p);
                                cur_xy = Some(p);
                            }
                        }
                    }
                    if !seg_pts.is_empty() {
                        let actual_surf = sm.highest_surface_along(&seg_pts, job_tool.tool.radius());
                        if actual_surf > req.reach.surface + 0.05 {
                            req.reach.surface = actual_surf;
                            planned = cam_core::ops::contour::plan(&req);
                        }
                    }
                }
                planned
            }
            // **The passes that follow the part's surface.** They are not a mode beside this
            // planner: they are more arms of the same match, more kinds in the same
            // document, read from the same part the verifier reads. A 2.5D operation is untouched by
            // them — nothing below this arm reads a surface, and nothing in it reads a region.
            //
            // `part` is the surface query the body already answers: the same `cam_verify::Target`
            // `cam.verify` judges a program against, so a plan and the check of it are one reading
            // of one surface rather than two opinions about it. The height map this planner follows
            // is built from it at the target's own cell, which is why the tolerance the operation
            // states is the tolerance the check measures at.
            "waterline" | "parallel" | "pencil" | "rough3d" => {
                if spec.region.is_some() {
                    return Err(bad(
                        cmd,
                        format!(
                            "a `{op}` pass follows the part's own surface from one end of it to the other, so it takes no `region`: a region narrows a cut in a plane, and there is no plane here — narrow the pass with `depth` (its floor) instead"
                        ),
                    ));
                }
                let Some(surface) = part else {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{op}` is planned on the part's own surface, and this build could not read one for `{}`: no surface that faces up, or a triangulation too fine to rasterise at the check's cell — `cam.verify` reports the same part as UNKNOWN",
                            job.body
                        ),
                    ));
                };
                let profile = cam_core::surface::Profile::of_tool(&job_tool.tool);
                // **The cell is the operation's own tolerance, and it is judged here.** The map
                // below is read at the target's cell, and the target was built at the operation's
                // (`part_under`), so `surface.cell_mm` is the number the operator asked for — or a
                // coarser one the part's triangulation could actually be rasterised at, which the
                // report says rather than pretending the finer cell was used.
                let cell = surface.cell_mm;
                if let Some(wanted) = spec.cell
                    && (!wanted.is_finite() || wanted <= 0.0)
                {
                    return Err(bad(
                        cmd,
                        format!(
                            "`cell` is the size of one sample of the part's surface, in mm, so it is a positive number — not {wanted}; a {:.3} mm cell over this blank is what every pass that states none uses",
                            cam_field::DEFAULT_CELL_MM
                        ),
                    ));
                }
                let wanted_cell = spec.cell.unwrap_or(cam_field::DEFAULT_CELL_MM);
                // **The map's pitch is the request quantised to whole cells across the stock**, so
                // it is never exactly the number typed: 60 mm over 749 cells is 0.0801 mm for a
                // 0.080 mm ask, and 40 mm over 557 is 0.0727 mm the other way. Only a map *coarser*
                // than the ask by more than that rounding is a pass planned at less accuracy than
                // the operator bought — the doubling `Target::build` makes when the part's
                // triangulation is too heavy to read at the cell asked for — and that is refused by
                // name rather than followed quietly. One percent is the rounding and nothing else;
                // an exact comparison here refused every cell that did not divide the stock.
                if cell > wanted_cell * 1.01 + 1e-12 {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{op}` asks for a {wanted_cell:.3} mm cell, but the part's own surface can only be read at {cell:.3} mm (×{:.2} coarser): the pass would follow a coarser map than the one it was bought at. Ask for {cell:.3} mm (and the report will state that cell), or simplify the part's triangulation",
                            cell / wanted_cell
                        ),
                    ));
                }
                let exact_finish = spec.rest_3d || parallel == Some(ParallelMode::OneWayClimb);
                let map = if exact_finish && profile.is_ball() && op != "rough3d" {
                    surface.finishing_map(profile.radius)
                } else {
                    surface.height_map()
                };
                let stack: Vec<_> = envelope_of(job_tool, &job.machine)
                    .iter()
                    .filter(|s| s.part != cam_keepout::Part::Flute)
                    .map(|s| (s.reach() + cam_core::ops::SHANK_CLEARANCE_MM, s.z0))
                    .collect();
                let live = if spec.rest_3d {
                    let model = stock.ok_or_else(|| bad(cmd, "rest_3d requires in-process stock"))?;
                    Some(model.surface_map(&map))
                } else {
                    None
                };
                if std::env::var_os("SC_PROBE_FINISH").is_some() {
                    eprintln!("PROBE cell {cell} target cell {:?}", surface.cell_mm);
                    let (nx, ny) = map.size();
                    let i = nx / 2;
                    for j in 0..ny {
                        let p = map.cell_centre(i, j);
                        let top = map.cell_top(i as isize, j as isize);
                        if top < -0.02 {
                            eprintln!("  j={j} y={:.4} map_top={:.4} target_at={:.4}", p.y, top, surface.at(p.x, p.y));
                        }
                    }
                }
                let Some((top, part_floor)) = map.extent() else {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{op}`: the part stands over none of the stock's footprint at a {cell:.2} mm cell, so there is no surface for it to follow"
                        ),
                    ));
                };
                // A finish follows the surface upwards from its floor: a floor *below* the part's own
                // lowest surface is a level of air under the part, which no pass can follow. Both
                // numbers are Z in the stock frame, so the comparison is between two Z's — `-floor`
                // is the finish's floor as a Z, and it must not go under the part's own.
                if op == "pencil" && -floor < part_floor - 1e-9 {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{op}`: the finish's floor is {:.3} mm below the stock top and the part's own surface stops at z = {part_floor:.3} mm, so the pass would follow a surface that is not there: give `depth` at or above {:.3}",
                            -floor, -part_floor
                        ),
                    ));
                }
                let mut req = cam_core::ops::finish::FinishRequest::new(&id, &job_tool.tool, settings, &map, -floor);
                // The finish starts where the part does, not where the blank does: a level in the
                // air above the part is a level that would plan nothing.
                req.from = top.min(0.0);
                req.stock_to_leave = stock_to_leave;
                req.parallel_mode = parallel;
                req.live_stock = live.as_ref();
                req.assembly = &stack;
                let edge_mask;
                if let Some(residual) = live.as_ref().filter(|_| op != "rough3d") {
                    req.residual_tolerance = spec.residual_tolerance_mm.unwrap_or(crate::cmd::cam_coverage::RESIDUAL_TOL_MM);
                    // Run along the gentler axis to give a ramp room on
                    // narrow, steep bands. Never change a manual raster.
                    if op == "parallel" && !cam_core::ops::allows_plunge(&job.material) {
                        let (nx, ny) = residual.size();
                        let (mut dx, mut dy) = (0., 0.);
                        for j in 0..ny {
                            for i in 0..nx {
                                if residual.cell_top(i as isize, j as isize) > map.cell_top(i as isize, j as isize) + req.residual_tolerance
                                {
                                    let p = residual.cell_centre(i, j);
                                    if let Some((gx, gy)) = map.gradient_at(p.x, p.y)
                                        && gx.is_finite() && gy.is_finite()
                                    {
                                        dx += gx.abs();
                                        dy += gy.abs();
                                    }
                                }
                            }
                        }
                        if dx > dy {
                            req.angle_deg = 90.;
                        }
                    }
                    // Independent climb strokes only cut the sloped strips.
                    // Keep the full target and incoming stock for collision,
                    // shank and entry tests even where the mask is empty.
                    if spec.parallel_mode.as_deref() == Some("one_way_climb") {
                        let model = stock.ok_or_else(|| bad(cmd, "a rest finish needs live stock"))?;
                        edge_mask = map.sampled_like(|p| {
                            if crate::cmd::cam_plan::sloped_residual(surface, model, p.x, p.y, floor, req.residual_tolerance) {
                                model.surface_at(p.x, p.y)
                            } else {
                                f64::NEG_INFINITY
                            }
                        });
                        req.parallel_stock = Some(&edge_mask);
                    } else {
                        req.parallel_stock = Some(residual);
                    }
                }
                if !cam_core::ops::allows_plunge(&job.material) {
                    req.parallel_ramp_deg = Some(ramp_angle);
                }
                req.parallel_min_feed = min_feed.filter(|_| job_tool.auto_rates && !settings.pin_feed);
                // **The pencil's threshold: the least material a corner is worth a line for.** A
                // document that states none walks every concave cell, which is what every pencil
                // pass did before the control existed. Judged here as well as in `cam.toolpath.add`
                // because a saved design can carry a number that never went through that command.
                if let Some(threshold) = spec.ignore_below {
                    if !threshold.is_finite() || threshold < 0.0 {
                        return Err(bad(
                            cmd,
                            format!(
                                "`ignore_below` on a `pencil` pass is the least material a corner is worth a line for, in mm, so it is zero or positive — not {threshold}"
                            ),
                        ));
                    }
                    req.pencil_min_mm = Some(threshold);
                }
                req.policy = policy;
                // A rest path is checked locally at every run against the complete
                // stack below. A manual cut without stock gets only its tool relief.
                req.reach = Reach { surface: 0., clearance: wall_relief(job_tool), ..Reach::default() };
                // **Level-set roughing is the same map, cut in levels instead of walked.** It is a
                // separate planner, but not a separate reading of the part: the `map` above is the
                // one this pass steps down through, so a rough and the finish after it follow the
                // same surface at the same cell. Nothing here builds a second map.
                if op == "rough3d" {
                    let mut req = cam_core::ops::rough3d::Rough3DRequest::new(&id, &job_tool.tool, settings, &map, -floor);
                    // The wall allowance and the surface allowance are the same number: the section
                    // is lifted by it and every level's rings stand off by it.
                    req.stock_to_leave = stock_to_leave;
                    // **The bite, not the stepover the finishing passes use.** An adaptive clear is
                    // asked for a constant radial engagement; the job's own stepover is that number
                    // when the operator stated one, and the planner's fraction of the cutter's
                    // diameter when not. A full-width stepover is refused by the planner by name.
                    req.engagement = spec.cut.stepover.unwrap_or_else(|| cam_core::ops::adaptive::default_engagement(&job_tool.tool));
                    // **The terrace height, when the operation states one.** A level-set pass's
                    // axial depth *is* the step the finishing pass after it has to eat, so a
                    // `stepdown` on this row means the height of the staircase — the operator's
                    // number, not the crate's 2 × diameter rule (which would put 6.35 mm terraces
                    // under a Ø3.175 cutter that was asked for two). A pass that states none keeps
                    // `Rough3DRequest`'s own rule: the crate's, decided once in `cam-core`.
                    req.axial_depth = spec.cut.stepdown;
                    req.step_up_mm = spec.step_up_mm;
                    req.residual_tolerance_mm = spec.residual_tolerance_mm;
                    req.starting_stock = live.as_ref();
                    if spec.raster && spec.rest_3d {
                        req.assembly = Some(&stack);
                    }
                    req.material = job.material.clone();
                    req.arcs = true;
                    req.policy = policy;
                    req.entry = entry;
                    req.ramp_angle_deg = ramp_angle;
                    req.clearance = wall_relief(job_tool);
                    let planned = cam_core::ops::rough3d::plan(&req).map(|(operation, said)| {
                        let clock = cam_core::estimate::estimate_ops(
                            std::iter::once(&operation),
                            cam_core::estimate::DEFAULT_RAPID_MM_MIN,
                            0.0,
                            job.machine.planner_limits(),
                        );
                        notes.push(format!(
                            "`{id}` is a level-set roughing pass: {} level(s) stepped down the part's own surface at a {:.3} mm cell from z = {:.3} to z = {:.3} mm, {:.1} mm of cut, and the machine takes {} for it",
                            said.levels - said.step_up_levels, said.cell, 0.0, said.deepest, said.cut_len, clock.clock()
                        ));
                        if spec.step_up_mm.is_some() {
                            notes.push(format!("{} ascending intermediate rest shelves cut from remaining stock", said.step_up_levels));
                        }
                        // What the pass leaves standing: the allowance it was asked to leave, and
                        // the material its cutter cannot enter at all. A finishing pass with a
                        // smaller cutter is what takes that, and the operator should hear it now.
                        notes.push(said.words(&job_tool.tool));
                        if said.skipped_levels > 0 {
                            notes.push(format!(
                                "{} level(s) between z = 0 and z = {:.3} mm were skipped: the part covers the blank there, or what stands is finer than the {:.3} mm map can resolve",
                                said.skipped_levels, -floor, said.cell
                            ));
                        }
                        if stock_to_leave > 0.0 {
                            notes.push(format!(
                                "{stock_to_leave:.3} mm is left standing on the part's surface and walls for the finishing pass that follows"
                            ));
                        }
                        operation
                    });
                    planned
                } else {
                    let planned = match op.as_str() {
                        "waterline" => cam_core::ops::finish::plan_waterline(&req),
                        "parallel" => cam_core::ops::finish::plan_parallel(&req),
                        _ => cam_core::ops::finish::plan_pencil(&req),
                    };
                    let planned = planned.map(|(operation, said)| {
                    // The clock, modelled: the length the pass cuts at the feed it cuts it at, plus
                    // the corners the controller's own planner has to climb. A finishing pass is
                    // slow because it is dense, and the number an operator wants is the one the
                    // machine will take, not the length divided by the feed.
                    let clock = cam_core::estimate::estimate_ops(
                        std::iter::once(&operation),
                        cam_core::estimate::DEFAULT_RAPID_MM_MIN,
                        0.0,
                        job.machine.planner_limits(),
                    );
                    // **What the pass is, in the numbers it can be checked by** — never "finished".
                    // The cell it was planned on, what it walked, how long it takes and the material
                    // its cutter cannot reach; the check's own missed-material numbers are what say
                    // whether the three passes together took the stock off.
                    let walked = match op.as_str() {
                        "waterline" => format!(
                            "{} rings over {}/{} levels crossed, {:.1} mm of cut between z = {:.3} and z = {:.3} mm",
                            said.rings, said.levels_cut, said.levels, said.length_mm, said.from_z, said.to_z
                        ),
                        "pencil" => format!(
                            "{} corner lines, {:.1} mm of cut, the worst corner {:.3} mm deeper than the cutter's own corner",
                            said.passes, said.length_mm, said.leftover_mm
                        ),
                        _ => format!("{} rows, {:.1} mm of cut", said.passes, said.length_mm),
                    };
                    notes.push(format!(
                        "`{id}` is a {op} pass that follows the part's own surface: {walked}, and the machine takes {} for it",
                        clock.clock()
                    ));
                    notes.push(said.words(&profile));
                    if op == "parallel" {
                        notes.push(format!("the raster runs along {}, at {:.0}° from X",
                            if req.angle_deg == 90. { "Y" } else { "X" }, req.angle_deg));
                    }
                    if op == "waterline" && said.levels > said.levels_cut {
                        notes.push(format!(
                            "{} of the {} levels crossed no material between z = {:.3} and z = {:.3} mm and were skipped: the part does not reach them",
                            said.levels - said.levels_cut,
                            said.levels,
                            said.from_z,
                            said.to_z
                        ));
                    }
                    operation
                });
                    planned
                }
            }
            // Drill and bore cut the face's round holes: the job holds the drill the holes need.
            // **No canned cycle is ever emitted — and that is a decision read from the sources,
            // not a preference.** `G73`, `G81`, `G82` and `G83` are not part of either Carvera
            // controller's G-code set:
            //
            // * Makera's own supported-code page lists G0–G4, G10, G17–G21, G28, G32, G38, G53,
            //   G54, G90–G92.4 and no G73/G80–G89 at all (https://wiki.makera.com/supported-codes).
            // * In `MakeraInc/CarveraFirmware` v1.0.8 `Robot::on_gcode_received` picks a motion
            //   mode only for G0–G3; any other G number leaves `motion_mode == NONE`, the block is
            //   never turned into motion, and it is *silently ignored*. Smoothieware's
            //   `tools/drillingcycles` module — the one that would handle G80–G83 — is compiled
            //   into a CNC build, but `drillingcycles.enable` defaults to false and neither
            //   Carvera config dump (stock or Community) sets it; the shipped snippet is
            //   `ConfigSamples/Snippets/drill_cycles.config: drillingcycles.enable false`.
            // * `Carvera-Community/Carvera_Community_Firmware` release/2.2.x has the same G switch
            //   and the same default, and its supported-command list names no canned cycle either
            //   (https://github.com/Carvera-Community/docs → firmware_supported-commands_gcodes).
            //
            // A `G83` line would therefore reach a controller that ignores it: no error, no peck,
            // no hole — a part that looks drilled in the program and is not. The peck cycle is
            // explicit `G0`/`G1` moves from `cam_core::ops::drill`, and a test posts a drill job
            // and asserts the program contains no G73/G8x.
            "drill" => {
                // **A spot drill is a drill.** A chamfer-shaped cone (`kind: "chamfer"`) is the
                // cutter a countersink is cut with: plunged on a hole's axis, its flank *is* the
                // cone the drawing states, so the whole countersink comes off in one plunge with
                // no side cutting at all. `drill` is exactly that motion — a plunge at the hole
                // centres to one stated Z — so a chamfer bit runs it instead of being refused as
                // "not a drill". A cone of any other shape (a V-bit, an engraving bit) is still
                // refused: those cut a groove, not a countersink.
                let spot = job_tool.shape == "chamfer" && job_tool.tool.is_cone() && job_tool.tool.half_angle().is_some();
                if job_tool.tool.kind != cam_core::ToolType::Drill && !spot {
                    return Err(bad(
                        cmd,
                        format!(
                            "tool: `drill` needs a drill, and T{} is a {}: give the tool `kind: \"drill\"`, or a library drill bit, with `cam.toolpath.add {{tool: {}}}`",
                            job_tool.number,
                            job_tool.tool.kind.as_str(),
                            job_tool.number
                        ),
                    ));
                }
                if let Some(bed) = &bed {
                    // The plate's own positions, one drill per hole, at each hole's floor. The peck
                    // is chosen from the job's stated material, and the row says which rule chose it.
                    plan_bed_drill(&id, &job_tool.tool, settings, bed, &job.material, spec.peck, incoming, &mut notes)
                } else {
                    let found = if !spec.holes.is_empty() {
                        stated_holes(&spec)
                    } else if picked.is_some() || spec.hole_diameter.is_some() {
                        narrowed_holes(face_loops, picked.as_ref(), spec.hole_diameter, face_index, &job.body, cmd)?
                    } else {
                        round_holes(region, face_index, &job.body, cmd)?
                    };
                    // A drill cuts only the hole its own diameter. Matching the bit to each hole
                    // here, by name, is what keeps a Ø5.0 hole from being quietly drilled Ø3.175.
                    //
                    // A **spot drill is matched to the mouth it opens, not to its own OD**: a
                    // chamfer mill's cutting diameter is its waist, and it is chosen here for its
                    // angle and for reaching the wall at the depth the row states, so the size
                    // rule that governs a twist drill does not apply to it.
                    if !spot {
                        match_holes_to_drill(job, job_tool, face_index, &found, cmd)?;
                    }
                    let centres: Vec<P2> = found.iter().map(|h| h.centre).collect();
                    holes = found;
                    // **A countersink wider than the cutter is orbited, not plunged.** A chamfer
                    // bit's waist is the widest mouth a single plunge can open: plunged on the
                    // axis its flank is the wall, but only out to its own diameter. On a wider
                    // mouth one plunge leaves the rim standing and cuts a Ø-tool funnel inside it,
                    // which `cam.verify` then charges as material left behind. The same flank cuts
                    // the design's cone from outside if the cutter's axis is walked round the mouth
                    // at the radius the wall demands at each depth — `ops::orbit` derives the whole
                    // ladder from the design's own cone, and this arm takes it whenever the row's
                    // mouth is wider than the bit.
                    let mut orbited: Option<cam_core::model::Operation> = None;
                    if spot {
                        let widest = holes.iter().map(|h| h.diameter).fold(0.0, f64::max);
                        if widest > job_tool.tool.diameter + 1e-9 {
                            let mouths: Vec<cam_core::ops::orbit::Mouth> = holes
                                .iter()
                                .map(|h| cam_core::ops::orbit::Mouth::new(h.centre, h.diameter))
                                .collect();
                            let mouth_z = if spec.holes.is_empty() { face_z } else { 0.0 };
                            let orbit_depth = floor + mouth_z;
                            if !orbit_depth.is_finite() || orbit_depth <= 0.0 {
                                return Err(bad(cmd, format!("`{id}`: countersink floor is above its mouth")));
                            }
                            let req = cam_core::ops::orbit::OrbitRequest {
                                id: id.clone(),
                                tool: &job_tool.tool,
                                settings,
                                mouths: &mouths,
                                deepest: orbit_depth,
                                policy,
                                reach: Reach {
                                    surface: highest_surface_under(stock, holes.iter().map(|h| h.centre)),
                                    clearance: 0.0,
                                    bottom: material_floor(part, &holes, job.stock_envelope()[2]),
                                },
                            };
                            let out = cam_core::ops::orbit::plan_at_z(&req, mouth_z).map_err(|e| bad(cmd, e.to_string()))?;
                            notes.push(format!(
                                "`{id}` is orbited round its mouth with T{}: {}",
                                job_tool.number,
                                cam_core::ops::orbit::words(&out.ladder)
                            ));
                            orbited = Some(out.operation);
                        }
                    }
                    match orbited {
                        Some(operation) => Ok(operation),
                        None => {
                            let mut req = DrillRequest::new(&id, &job_tool.tool, settings, &centres, -floor);
                            req.incoming = incoming;
                            req.peck = spec.peck;
                            // **A drill's shank is its own hole's wall.** The bit is the size of the hole,
                            // so the body above the flutes is against the wall for every millimetre past
                            // them: clearance 0, and the flute length is the reach.
                            req.reach = Reach {
                                surface: highest_surface_under(stock, holes.iter().map(|h| h.centre)),
                                clearance: 0.0,
                                bottom: material_floor(part, &holes, job.stock_envelope()[2]),
                            };
                            cam_core::ops::drill::plan(&req)
                        }
                    }
                }
            }
            "bore" => {
                let found = if !spec.holes.is_empty() {
                    stated_holes(&spec)
                } else if picked.is_some() || spec.hole_diameter.is_some() {
                    narrowed_holes(face_loops, picked.as_ref(), spec.hole_diameter, face_index, &job.body, cmd)?
                } else {
                    round_holes(region, face_index, &job.body, cmd)?
                };
                if let Some(small) = found.iter().find(|h| h.diameter <= job_tool.tool.diameter + 1e-9) {
                    return Err(bad(
                        cmd,
                        format!(
                            "tool: T{} is {:.3} mm and the hole at ({:.2}, {:.2}) is {:.3} mm across: a `bore` needs a cutter smaller than the hole \
                             (a drill of the hole's own size is `drill`)",
                            job_tool.number, job_tool.tool.diameter, small.centre.x, small.centre.y, small.diameter
                        ),
                    ));
                }
                holes = found;
                let mut req = BoreRequest::new(&id, &job_tool.tool, settings, &holes, -floor);
                req.fast_return = spec.efficient_links;
                req.incoming = incoming;
                // **The operator's own entry preference, honoured.** This arm used to leave the
                // request at cam-core's defaults, so `entry: "helix"` on a bore was accepted,
                // stored, printed by the sheet — and never consulted: every bore was planned
                // `auto`, whatever the document said. A preference that does not reach the
                // planner is worse than none, because the operator believes it took.
                //
                // A cutter whose own row does not state what a ramp or helix rests on is the one
                // case where a preference is **refused with a reason**: asked for a helix on a bit
                // with no stated flute count, the planner plunges and says so, naming the missing
                // field, rather than assuming two teeth and an unknown grind.
                let entry_limit = job_tool.entry_limit();
                req.entry = if entry_limit.is_some() && matches!(entry, cam_core::entry::EntryMode::Auto | cam_core::entry::EntryMode::Helix | cam_core::entry::EntryMode::Ramp) {
                    cam_core::entry::EntryMode::Plunge
                } else {
                    entry
                };
                req.entry_limit = entry_limit;
                req.ramp_angle_deg = ramp_angle;
                // The orbit finishes against the wall. Only actual shank relief
                // provides clearance there, independent of the bore diameter.
                let bore_surface = match stock {
                    Some(st) => holes
                        .iter()
                        .map(|h| st.highest_surface_along(&[h.centre], (h.diameter * 0.5).max(0.05)))
                        .fold(f64::NEG_INFINITY, f64::max),
                    None => 0.0,
                };
                req.reach = Reach {
                    surface: if bore_surface.is_finite() { bore_surface } else { 0.0 },
                    clearance: wall_relief(job_tool),
                    bottom: material_floor(part, &holes, job.stock_envelope()[2]),
                };
                req.material = job.material.clone();
                req.radial_stock = stock_to_leave;
                // When the operator explicitly asked for `stock_to_leave`, keep that radial
                // allowance standing on the bore wall instead of immediately cutting it away.
                if stock_to_leave > 1e-6 {
                    req.finish = false;
                }
                req.policy = policy;
                cam_core::ops::bore::plan(&req)
            }
            // **An engraving: the cone follows the line, at one depth.** Geometrically this is the
            // contour the sketch already draws, cut by a pointed tool instead of a cylinder: the
            // groove's width and its depth are one number at a given tip angle, and the planner
            // derives the depth from the width a drawing of lettering states. It refuses a flat
            // cutter by name — a cylinder of the same waist would cut a trench of that width at
            // any depth, which is not an engraving.
            "engrave" => {
                let mut req = EngraveRequest::new(&id, &job_tool.tool, settings, region);
                req.width = spec.width;
                req.depth = spec.depth;
                req.entry = entry;
                req.ramp_angle_deg = ramp_angle;
                req.material = job.material.clone();
                req.arcs = true;
                // The groove is the cutter's own: the shank runs down the middle of what it
                // cuts, so there is no wall beside it for a shank to bear on.
                req.reach = Reach { surface: highest_surface(stock, region), clearance: 0.0, ..Reach::default() };
                match cam_core::ops::engrave::plan_at_z(&req, face_z) {
                    Ok(r) => {
                        notes.push(format!(
                            "a {:.3} mm wide groove {:.3} mm deep: tool {} at a {} point, so the depth is \
                             (width/2 − tip_radius) / tan(α/2) and the walls are its own slope",
                            r.width,
                            r.depth,
                            job_tool.tool.id,
                            job_tool.tip_angle.map_or_else(|| "unstated".to_string(), |a| format!("{a:.0}°")),
                        ));
                        notes.extend(r.findings);
                        Ok(r.operation)
                    }
                    Err(e) => Err(e),
                }
            }
            // **A V-carve: the cone widens into the region until its edge meets the boundary.**
            // The depth at every point is derived from how wide the region is there — `R` is the
            // largest circle that fits, and `depth = (R − tip_radius) / tan(α/2)` — so the cutter
            // is deepest on the medial axis and shallowest where the region is narrow. That is
            // the whole difference between carved lettering and a uniform trench, and it is the
            // planner's offsets that make it.
            "vcarve" => {
                let mut req = VCarveRequest::new(&id, &job_tool.tool, settings, region);
                req.flat_depth = spec.flat_depth;
                req.step = spec.cut.stepover;
                req.entry = entry;
                req.ramp_angle_deg = ramp_angle;
                req.material = job.material.clone();
                req.arcs = true;
                // A V-carve's shank sits in the groove it is opening, so the room beside it is
                // what the cone reaches at the floor — never more than its own waist.
                req.reach = Reach { surface: highest_surface(stock, region), clearance: 0.0, ..Reach::default() };
                match cam_core::ops::vcarve::plan(&req) {
                    Ok(r) => {
                        notes.push(format!(
                            "depth varies with the region's own width: {:.3} mm at its narrowest pass where the \
                             cone enters, {:.3} mm at the widest, over {} radial passes — depth = \
                             (R − tip_radius) / tan(α/2) with R = {:.3} mm, the largest circle that fits in the region \
                             and {:.3} mm the bit's tip",
                            r.shallowest,
                            r.cut_depth,
                            r.passes,
                            r.widest,
                            job_tool.tool.tip_radius()
                        ));
                        notes.extend(r.findings);
                        Ok(r.operation)
                    }
                    Err(e) => Err(e),
                }
            }
            // **A deburr: the rims the cuts ahead of it left standing, broken by the cutter's own
            // flank.** The geometry is not a region and not a path the caller drew — it is read
            // off the stock this row is planned against, which is why the rim a pocket left is the
            // rim this pass breaks and a reorder moves both. What the operation states is the
            // *break*; the depth follows from the cutter (`Tool::edge_break_depth`), and the plan's
            // note prints both plus the two legs the bevel measures, so the sentence the operator
            // reads and the mesh `cam.verify` measures are the same two numbers.
            "deburr" => {
                let mut req = cam_core::ops::deburr::DeburrRequest::new(&id, &job_tool.tool, settings, &[], 0.0);
                req.incoming = incoming;
                let Some(width) = spec.width else {
                    return Err(bad(
                        cmd,
                        "a `deburr` needs the edge break it is asked for: `width` is how much material comes off \
                         across the corner, in millimetres (0.2 for a light deburr, 0.5 for a visible chamfer), and \
                         the depth follows from the cutter",
                    ));
                };
                let mut trimmed = Vec::new();
                let (rims, chosen) = if let Some(want) = &spec.region {
                    if want.loops.is_empty() {
                        return Err(bad(
                            cmd,
                            "a `deburr` breaks exact face loops (`region: {loops: […]}`) or cut rims (`edges: […]`), \
                             not an arbitrary polygon or sketch",
                        ));
                    }
                    if !spec.edges.is_empty() {
                        return Err(bad(
                            cmd,
                            "a `deburr` takes either `region: {loops: […]}` (exact face loops) or `edges: […]` \
                             (cut rims from `cam.edges`), not both",
                        ));
                    }
                    let mut rims: Vec<Vec<P2>> = Vec::with_capacity(want.loops.len());
                    let mut chosen: Vec<crate::cmd::cam_edges::CutEdge> = Vec::with_capacity(want.loops.len());
                    let stock_field = stock.map(StockModel::near_surface_field);
                    let req_d = job_tool.tool.edge_break_depth(width).unwrap_or(0.1).max(0.1);
                    let clear_reach = job_tool.tool.diameter.max(job_tool.tool.shank.unwrap_or(0.0)) * 0.5;
                    for &ord in &want.loops {
                        let Some(idx) = usize::try_from(ord).ok().and_then(|i| i.checked_sub(1)) else {
                            return Err(bad(cmd, format!("`{id}`: loop ordinal {ord} is out of range")));
                        };
                        let Some(pts) = face_loops.loop_at(idx) else {
                            return Err(bad(
                                cmd,
                                format!("`{id}`: face {face_index} has {} loop(s), so there is no loop {ord}", face_loops.len()),
                            ));
                        };
                        let hole = rim_area(pts) < 0.0;
                        let prior_r = prior_cutter_radius_for_rim(
                            job,
                            spec.setup,
                            face_index,
                            face_z,
                            pts,
                            Some(ord),
                            hole,
                        )
                        .map_err(|why| bad(cmd, format!("`{id}`: cannot verify prior cutter radius for loop {ord}: {why}")))?;
                        // R10-P0-04B: Apply full authoritative final-rim verification to explicit CAD
                        // `region.loops` selections (complete swept wall + reconstructed fillet support,
                        // live stock wall depth, and overhead reachability — NEVER authorizing an entire
                        // loop from a single partial trace!).
                        if let Some(field) = &stock_field {
                            let cell = field.cell_size()[0].max(field.cell_size()[1]).max(0.25);
                            let (_, fillet_collapsed) = cam_core::ops::deburr::filleted_rims_checked(pts, hole, prior_r);
                            let swept_ok = !fillet_collapsed
                                && snapped_rim_swept_by_prior_ops_checked(job, spec.setup, pts, hole, face_z, req_d, cell, true)
                                && filleted_rim_swept_by_prior_ops(job, spec.setup, pts, hole, prior_r, face_z, req_d, cell);
                            let live_ok = validate_snapped_rim_on_field_with_fillet(
                                field,
                                pts,
                                hole,
                                face_z,
                                req_d,
                                0.0,
                                cell,
                                prior_r.unwrap_or(0.0),
                            );
                            let reach_ok = snapped_rim_reachable_on_field(field, pts, face_z, clear_reach);
                            if !swept_ok || !live_ok || !reach_ok {
                                let detail = if fillet_collapsed {
                                    "prior cutter corner fillet reconstruction collapsed on this narrow loop"
                                } else if !swept_ok {
                                    "one or more walls or corners of the loop have not been fully cut by a prior operation"
                                } else if !live_ok {
                                    "the live stock does not have an open wall of sufficient depth all around the loop"
                                } else {
                                    "standing stock obstructs tool reach above the loop"
                                };
                                return Err(bad(
                                    cmd,
                                    format!(
                                        "`{id}`: loop {ord} on face {face_index} cannot be deburred safely ({detail}) — \
                                         cut the complete feature before `{id}`, or use `edges: […]` from `cam.edges`"
                                    ),
                                ));
                            }
                        }
                        rims.push(pts.to_vec());
                        chosen.push(crate::cmd::cam_edges::CutEdge {
                            id: format!("loop-{ord}"),
                            rim: pts.to_vec(),
                            above: face_z,
                            below: face_z - job.stock_envelope()[2],
                            dihedral_deg: 90.0,
                            material: if hole {
                                crate::cmd::cam_edges::Material::Outside
                            } else {
                                crate::cmd::cam_edges::Material::Inside
                            },
                            reachable: true,
                            length: rim_length(pts),
                            kind: if hole {
                                crate::cmd::cam_edges::Rim::Pocket
                            } else {
                                crate::cmd::cam_edges::Rim::Through
                            },
                            created_by: None,
                            exact: true,
                            prior_cutter_radius: prior_r,
                            tab_keepouts: Vec::new(),
                            closed: true,
                            min_wall_mm: job.stock_envelope()[2],
                            max_floor_z: face_z - job.stock_envelope()[2],
                        });
                    }
                    (rims, chosen)
                } else {
                    let Some(stock) = stock else {
                        return Err(bad(
                            cmd,
                            "a `deburr` is planned against the stock the operations ahead of it leave, and this call has \
                             no stock in hand: add it to the job rather than measuring it in isolation",
                        ));
                    };
                    deburr_rims(job, spec, elsewhere, stock, &job_tool.tool, &mut trimmed, context.rims, cmd)?
                };
                // Pass explicit hole/outer material-side flags into `DeburrRequest` so `Region::new`
                // CCW normalisation can never flip a hole/pocket rim outward into solid metal.
                let mut final_rims: Vec<Vec<P2>> = Vec::with_capacity(rims.len());
                let mut rim_is_hole: Vec<bool> = Vec::with_capacity(rims.len());
                let mut rim_surfaces: Vec<f64> = Vec::with_capacity(rims.len());
                let mut rim_source_edge: Vec<usize> = Vec::with_capacity(rims.len());
                let first_prior = chosen.first().and_then(|e| e.prior_cutter_radius);
                let uniform_prior = chosen.iter().all(|e| match (e.prior_cutter_radius, first_prior) {
                    (Some(a), Some(b)) => (a - b).abs() <= 1e-6,
                    (None, None) => true,
                    _ => false,
                });
                for (edge_idx, (mut pts, edge)) in rims.into_iter().zip(chosen.iter()).enumerate() {
                    let is_hole = matches!(edge.material, crate::cmd::cam_edges::Material::Outside);
                    let area = rim_area(&pts);
                    let want_ccw = !is_hole;
                    if (area > 0.0) != want_ccw {
                        pts.reverse();
                    }
                    if uniform_prior {
                        final_rims.push(pts);
                        rim_is_hole.push(is_hole);
                        rim_surfaces.push(edge.above);
                        rim_source_edge.push(edge_idx);
                    } else {
                        let filleted = cam_core::ops::deburr::filleted_rims_for(&pts, is_hole, edge.prior_cutter_radius);
                        if filleted.is_empty() {
                            final_rims.push(pts);
                            rim_is_hole.push(is_hole);
                            rim_surfaces.push(edge.above);
                            rim_source_edge.push(edge_idx);
                        } else {
                            for lp in filleted {
                                final_rims.push(lp);
                                rim_is_hole.push(is_hole);
                                rim_surfaces.push(edge.above);
                                rim_source_edge.push(edge_idx);
                            }
                        }
                    }
                }
                let rims = final_rims;
                let tab_keepouts = prior_tab_keepouts(job, spec);
                let mut chosen = chosen;
                for e in &mut chosen {
                    e.tab_keepouts = tab_keepouts.clone();
                }
                req.rims = &rims;
                req.rim_is_hole = Some(&rim_is_hole);
                req.rim_surfaces = Some(&rim_surfaces);
                req.width = width;
                req.entry = entry;
                req.ramp_angle_deg = ramp_angle;
                req.material = job.material.clone();
                req.arcs = true;
                req.prior_cutter_radius = if uniform_prior { first_prior } else { None };
                req.tab_keepouts = tab_keepouts;
                req.reach = Reach { surface: chosen.iter().map(|e| e.above).fold(f64::NEG_INFINITY, f64::max), clearance: 0.0, ..Reach::default() };
                let mut open = Vec::new();
                for (idx, partial) in trimmed {
                    let edge = &chosen[idx];
                    let ri = rim_source_edge.iter().position(|&src| src == idx)
                        .ok_or_else(|| bad(cmd, "missing trimmed rim source"))?;
                    let cut: f64 = partial.coverage.iter().flat_map(|path| path.windows(2)).map(|w| w[0].dist(w[1])).sum();
                    notes.push(format!(
                        "{} — partial deburr, {} supported span{}, {cut:.1} mm cut, {:.1} mm skipped around unsupported sections",
                        edge.id, partial.coverage.len(), if partial.coverage.len() == 1 { "" } else { "s" }, (partial.cad.as_ref().map_or(edge.length, |c| c.length) - cut).max(0.0)
                    ));
                    deburr_coverage.insert(edge.id.clone(), crate::cmd::cam_edges::DeburrCoverage {
                        cad_parent: partial.cad.map(|c| (c.rim, !c.hole)),
                        spans: partial.coverage,
                        depth: partial.motion.depth,
                    });
                    open.push((ri, partial.motion));
                }
                let report = cam_core::ops::deburr::plan_with_spans(&req, &open).map_err(|e| bad(cmd, e.to_string()))?;
                // R12-P1-07 & R13-P1-04: Track EVERY source edge AND every reconstructed rim
                // emitted after offsetting and tab splitting. Explicit selections (`edges`,
                // `edge_targets`, OR explicit CAD `region.loops`!) fail atomically if ANY
                // requested rim or reconstructed lobe produced zero cutting motion!
                let mut edge_emitted = vec![false; chosen.len()];
                let mut edge_has_incomplete_rim = vec![false; chosen.len()];
                for (ri, &edge_idx) in rim_source_edge.iter().enumerate() {
                    let skipped = report.skipped_rim_indices.contains(&ri);
                    let incomplete = skipped || report.incomplete_rim_indices.contains(&ri);
                    if incomplete
                        && let Some(slot) = edge_has_incomplete_rim.get_mut(edge_idx)
                    {
                        *slot = true;
                    }
                    if !skipped
                        && let Some(slot) = edge_emitted.get_mut(edge_idx)
                    {
                        *slot = true;
                    }
                }
                let explicit_deburr = !spec.edges.is_empty()
                    || !spec.edge_targets.is_empty()
                    || spec.region.as_ref().is_some_and(|r| !r.loops.is_empty());
                let missing_ids: Vec<String> = chosen
                    .iter()
                    .enumerate()
                    .filter(|&(idx, _)| !edge_emitted[idx] || (explicit_deburr && edge_has_incomplete_rim[idx]))
                    .map(|(_, e)| format!("`{}`", e.id))
                    .collect();
                if explicit_deburr && !missing_ids.is_empty() {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{}`: explicitly selected rim(s) {} produced incomplete or no cuttable path (blocked by holding tabs or offset collapse)",
                            spec.id,
                            missing_ids.join(", ")
                        ),
                    ));
                }
                if !missing_ids.is_empty() {
                    let mut kept = Vec::with_capacity(chosen.len());
                    for (idx, e) in chosen.into_iter().enumerate() {
                        if edge_emitted[idx] {
                            kept.push(e);
                        }
                    }
                    chosen = kept;
                }
                notes.push(format!(
                    "a {:.3} mm edge break on {} rim{}: tool {} is {} so the pass is {:.3} mm deep, the top face \
                     loses {:.3} mm and the wall {:.3} mm — the tip runs on the edge, so the bevel straddles it",
                    report.width,
                    report.rims,
                    if report.rims == 1 { "" } else { "s" },
                    job_tool.tool.id,
                    shape_words(&job_tool.tool),
                    report.depth,
                    report.top_leg,
                    report.wall_leg
                ));
                for e in &chosen {
                    if report.depth > (e.above - e.below) + 1e-6 {
                        notes.push(format!(
                            "`{}`'s wall is only {:.3} mm tall and the break needs {:.3} mm: the pass reaches past \
                             its floor and cuts into the material under it",
                            e.id,
                            e.above - e.below,
                            report.depth
                        ));
                    }
                    if !e.exact {
                        notes.push(format!(
                            "`{}`'s rim was read off the stock's own height field, not the drawing: it follows the \
                             cut to within a cell, and a break this size wants the exact line — name the loop the \
                             cut was made on if the bevel matters to a tolerance",
                            e.id
                        ));
                    }
                }
                notes.extend(report.findings);
                deburr_edges = chosen;
                Ok(report.operation)
            }
            // **A trace: the line the caller drew.** One more kind in this planner, not a second
            // planner beside it — the same settings, the same depth levels, the same check, the
            // same post and the same verify as every operation above. What makes it different is
            // only that the geometry is given rather than worked out from an area.
            "trace" => {
                let side = match spec.side.as_deref().map(str::trim).filter(|s| !s.is_empty()) {
                    None => TraceSide::On,
                    Some(word) => TraceSide::parse(word).ok_or_else(|| {
                        bad(
                            cmd,
                            format!(
                                "`side` is where the cutter runs relative to the line a `trace` is given — `on` it, or \
                                 offset `left` or `right` of the direction of travel — not `{word}`"
                            ),
                        )
                    })?,
                };
                let path = trace_path(&id, &spec.path, cmd)?;
                let mut req = TraceRequest::new(&id, &job_tool.tool, settings, &path, -floor);
                req.side = side;
                req.radial_stock = stock_to_leave;
                req.material = job.material.clone();
                req.arcs = true;
                req.entry = entry;
                req.lead_in = lead_in;
                req.lead_out = lead_out;
                req.overlap = spec.overlap;
                req.ramp_angle_deg = ramp_angle;
                // A trace cuts a groove the cutter's own width: there is no room beside the shank
                // for it to hang in, so the wall is the tool's own diameter away and the flute
                // length is the reach (the same rule a drill's hole gets).
                let trace_surf = match stock {
                    Some(stock_model) if !spec.path.is_empty() => {
                        let pts = trace_samples(&spec.path, stock_model.cell_mm().max(0.25) * 0.5);
                        // For offset traces (`left`/`right`), the cutter centre shifts by
                        // `r + stock_to_leave` and its swept disc reaches another `r` beyond that
                        // (plus any lead-in/lead-out arc), so probe the full conservative envelope.
                        let lead_reach = |lead: Option<cam_core::ops::trace::Lead>| -> f64 {
                            match lead {
                                Some(l) if l.kind == cam_core::ops::trace::LeadKind::Arc => l.size.max(0.0) * std::f64::consts::SQRT_2,
                                Some(l) => l.size.max(0.0),
                                None => 0.0,
                            }
                        };
                        let lead_pad = lead_reach(lead_in).max(lead_reach(lead_out));
                        let r = match side {
                            TraceSide::On => job_tool.tool.diameter / 2.0 + stock_to_leave + lead_pad,
                            TraceSide::Left | TraceSide::Right => job_tool.tool.diameter + stock_to_leave + lead_pad,
                        };
                        stock_model.highest_surface_along(&pts, r)
                    }
                    _ => highest_surface(stock, region),
                };
                req.reach = Reach { surface: trace_surf, clearance: 0.0, ..Reach::default() };
                cam_core::ops::trace::plan(&req)
            }
            other => {
                return Err(bad(
                    cmd,
                    format!(
                        "`{other}` is not an operation this workspace plans: use face, pocket, adaptive, contour, trace, engrave, vcarve, drill, bore — or the three that follow the part's surface, waterline, parallel and pencil"
                    ),
                ));
            }
        }
    };
    match planned {
        Ok(operation) => {
            let mut operation = operation;
            // Rough rest lanes test the assembly against the evolving
            // stock inside the rougher. The other surface strategies must
            // clear the incoming stock along the entire final path.
            if matches!(op.as_str(), "waterline" | "pencil" | "parallel") || (op == "rough3d" && !(spec.rest_3d && spec.raster)) {
                check_surface_stack(job, job_tool, &operation, stock, cmd)?;
            }
            if spec.clip_shelves {
                let target = part.ok_or_else(|| bad(cmd, "protected pocket requires a surface map"))?;
                if let Some(hit) = contour_crosses_a_step(&operation, job_tool, target, job_tool.tool.radius()) {
                    return Err(bad(cmd, format!("protected pocket still crosses a step by {:.3} mm", hit.into)));
                }
            }
            // Use the same published vertical rate ceiling as verification.
            // All consumers must see the capped feed, including readback.
            if let Some(max) = job.machine.feeds.max_feed_z.or(Some(job.machine.feeds.max_feed_xy)).filter(|m| m.is_finite() && *m > 0.) {
                for segment in &mut operation.segments {
                    if let cam_core::model::Segment::Feed { air_reentry: true, feed, .. } = segment {
                        *feed = feed.min(max);
                    }
                }
            }
            if let (true, Some(region)) = (dbg_pocket, dbg_region.as_ref()) {
                pocket_debug(
                    &id,
                    face_index,
                    face_z,
                    floor,
                    region,
                    Some(face_region),
                    &operation,
                    part,
                    job_tool.tool.diameter / 2.0,
                    (P2::new(job.frame.centre.x, job.frame.centre.y), job.frame.top),
                );
            }
            // Apply the same forced breaks to the final path of every clearing strategy,
            // after link suppression and before reach, containment and verification.
            if thermal_active && !spec.efficient_links && job_tool.tool.is_flat() && job_tool.tool.diameter <= 2.5
                && matches!(op.as_str(), "pocket" | "adaptive" | "rest" | "bore")
                && cam_core::ops::thermal::resin(&job.material).is_some()
                && let Some(live) = stock
            {
                let d = job_tool.tool.diameter;
                let (w,h) = live.size_xy();
                let ground = picked.as_ref().map(|s| &s.area).or(planned_region.as_ref());
                let mut cached: Option<(f64,f64,Option<cam_core::ops::thermal::Channel>)> = None;
                cam_core::ops::thermal::evacuate(&mut operation.segments, settings.safe_z, settings.feed, settings.plunge, |[x,y,_]| {
                    if let Some((a,b,c)) = cached && (x-a).hypot(y-b) < d*0.1 { return c; }
                    let (_,bottom) = live.band(live.index_of(x,y));
                    if floor >= bottom-1e-6 || part.is_some_and(|p| !p.present_at(x,y)) { return None; }
                    let result = cam_core::ops::thermal::channel(x,y,-floor,d,|a,b| {
                        if a.abs() >= w*0.5 || b.abs() >= h*0.5 { return None; }
                        let (depth,end) = live.band(live.index_of(a,b));
                        if depth >= end { return None; }
                        if let Some(map) = part { return Some((-depth).min(map.at(a,b))); }
                        if ground.is_some_and(|g| g.contains(P2::new(a,b))) { return None; }
                        Some(-depth)
                    });
                    cached = Some((x,y,result));
                    result
                }).map_err(|e| bad(cmd, format!("`{id}`: {e}")))?;
            }
            // **Route around the keep-outs, or refuse by name.** A planned cut that would enter a
            // no-go volume cannot be lifted — the cut is the reason the move exists — so the
            // operation is refused with the volume's name in the sentence, never posted with a
            // part of it missing. A rapid that would cross one is retracted over its top, which is
            // what an operator would do by hand; a lift past the spindle's own clearance is a
            // refusal too, because there is no way over it on this machine.
            if !keepouts.is_empty() {
                let env = envelope_of(job_tool, &job.machine);
                cam_keepout::route(&mut operation, &keepouts, &env, job.machine.gantry_clearance, 0.0).map_err(|m| bad(cmd, m))?;
                // Belt and braces: every segment, as it now stands. A lift that could not clear
                // one volume by passing through another is caught here rather than posted.
                if let Some((i, k, hit)) = cam_keepout::first_hit(&operation, &keepouts, &env) {
                    return Err(bad(
                        cmd,
                        format!(
                            "`{id}` cannot be routed around the keep-out `{}`: move {i} is still {:.2} mm inside it at ({:.2}, {:.2}, {:.2}) mm, and there is no lift that clears it. Move the keep-out, or cut this operation in a region that leaves it out",
                            keepouts[k].name, hit.into, hit.at[0], hit.at[1], hit.at[2]
                        ),
                    ));
                }
            }
            // **One depth for the whole loop, held to the surface the part keeps under it.** A
            // contour's boundary can cross a step in the part's own surface — the pinned E13g face
            // 26 is a slot 3.65 mm deep, open to the edge of the part, cut into the loop that is its
            // outline — and a single depth that is right on the outside of the part then cuts
            // through the floor of the slot for the whole traverse (5.35 mm into material the part
            // keeps, over ~75 mm of cut, on the job this card is about). A tolerance cannot make
            // that safe: the plan is refused here, naming the depth the floor allows, and
            // `cam.verify` is left exactly as it was. The keep-out routing above runs first,
            // because a clamp in the path is a fact about the setup and is answered by its name.
            if op == "contour"
                && let Some(part) = part
                && let Some(under) = contour_crosses_a_step(&operation, job_tool, part, job_tool.tool.diameter / 2.0)
            {
                // **A ring ridden outside the part has no part under its axis, and that is the
                // question a single depth has to answer.** The disc of the cutter does cover the
                // cells the part's own wall stands in — it is cutting beside them — and judging
                // those as material under the cut refuses every parting pass there is. `cam.verify`
                // already distinguishes the two by where the *axis* is (its `edge_here` rule: a
                // wall is a vertical plane placed to a cell, and a cutter clearing the outside is
                // judged by its axis). So the same reading is applied here: if no cutting move of
                // the pass has its axis over part material, the ring is outside the part and there
                // is no step to stop on. A contour whose axis does cross material — the pinned
                // E13g slot floor — is refused exactly as before.
                let axis = contour_axis_in_material(&operation, job_tool, part);
                if std::env::var_os("SC_CAM_RING_DEBUG").is_some() {
                    let near: Option<(f64, [f64; 2])> = spec.region.as_ref().and_then(|r| {
                        r.polygon.iter().fold(None, |best: Option<(f64, [f64; 2])>, p| {
                            let d = (p[0] - under.at[0]).hypot(p[1] - under.at[1]);
                            if best.is_none_or(|(bd, _)| d < bd) { Some((d, *p)) } else { best }
                        })
                    });
                    let (dist, vert) = near.unwrap_or((f64::NAN, [f64::NAN, f64::NAN]));
                    eprintln!(
                        "ring-debug `{id}`: predicate={} under={under:?} axis={axis:?} near_vertex={vert:?} {dist:.3} mm away; part at axis: {:?} edge_here={} at vertex: {:?} edge_here={}",
                        names_a_release_ring(spec),
                        part.at(under.at[0], under.at[1]),
                        part.edge_here(under.at[0], under.at[1]),
                        part.at(vert[0], vert[1]),
                        part.edge_here(vert[0], vert[1]),
                    );
                }
                if !(names_a_release_ring(spec) && axis.is_none()) {
                    // **Split it before refusing it.** The loop crosses a step, so one depth cannot
                    // be right on it — but the pieces either side of each crossing each have a
                    // depth that is (see [`split_crossing_contour`]). Refusing is what this build
                    // did, and the operator rebuilt the split by hand every time (t_e0c65216). The
                    // refusal is still here, in its own words, for the loop a split cannot rescue.
                    let outside = matches!(
                        resolve_contour_side(spec.side.as_deref(), names_a_release_ring(spec), needs_depth, &id, cmd)?,
                        Side::Outside
                    );
                    let contour_outer = match &picked {
                        Some(s) => &s.outer,
                        None => face_outer,
                    };
                    // Refuse automatic contour splitting if holding tabs or radial stock allowance
                    // would be dropped by the trace-based split; otherwise re-run keepout routing
                    // and collision verification on the split operation before returning it.
                    if spec.tabs.as_ref().is_some_and(|t| t.count > 0 && t.width > 0.0)
                        || stock_to_leave > 1e-6
                        || lead_in.is_some()
                        || lead_out.is_some()
                        || spec.overlap > 0.0
                    {
                        return Err(bad(cmd, contour_depth_refusal(&id, floor, face_z, &under)));
                    }
                    match split_crossing_contour(job, job_tool, settings, floor, contour_outer, part, outside, entry, ramp_angle, stock, &id) {
                        Ok(Some((mut split_operation, note))) => {
                            if !keepouts.is_empty() {
                                let env = envelope_of(job_tool, &job.machine);
                                cam_keepout::route(&mut split_operation, &keepouts, &env, job.machine.gantry_clearance, 0.0).map_err(|m| bad(cmd, m))?;
                                if let Some((i, k, hit)) = cam_keepout::first_hit(&split_operation, &keepouts, &env) {
                                    return Err(bad(
                                        cmd,
                                        format!(
                                            "`{id}` cannot be routed around the keep-out `{}` after splitting across a step: move {i} is still {:.2} mm inside it at ({:.2}, {:.2}, {:.2}) mm",
                                            keepouts[k].name, hit.into, hit.at[0], hit.at[1], hit.at[2]
                                        ),
                                    ));
                                }
                            }
                            operation = split_operation;
                            notes.push(note);
                        }
                        Ok(None) => {
                            return Err(bad(cmd, contour_depth_refusal(&id, floor, face_z, &under)));
                        }
                        Err(why) => {
                            return Err(bad(
                                cmd,
                                format!(
                                    "{} — and cutting it as the segments either side of each crossing was attempted and failed: {why}",
                                    contour_depth_refusal(&id, floor, face_z, &under)
                                ),
                            ));
                        }
                    }
                }
            }
            // A stepped contour is now the merged trace path. Apply the
            // feed caps once to the segments that will actually be posted.
            if spec.transition_feed && job_tool.tool.is_flat() && job_tool.auto_rates
                && !job_tool.settings.pin_feed && !operation.settings.pin_feed
                && !spec.cut_typed.iter().any(|s| s == "feed")
                && let (Some(live), Some(minimum)) = (stock, min_feed)
            {
                live.schedule_transitions(&mut operation.segments, job_tool.tool.radius(), operation.settings.feed, minimum, operation.direction.as_mut());
            }
            // The plan is what runs, so the plan is what is checked: an operation that
            // reaches past the stock or the machine's Z travel never becomes part of the job. The
            // refusal names the operation as well as the two numbers, because the row that asked
            // for the cut is the row the operator has to change.
            job.machine.check_plan(operation.min_z(), job.stock_envelope()[2]).map_err(|v| bad(cmd, format!("`{id}`: {v}")))?;
            // And it is checked against the region it was planned from. The planners build every
            // path by offsetting that area inwards by the cutter radius, so this is a promise they
            // keep by construction; saying it with the plan in hand is what turns "the cutter stays
            // in the region" from a comment into a refusal. Only a narrowed operation pays for it.
            if let Some(selection) = &picked
                && cuts_inside(op.as_str())
            {
                let radius = job_tool.tool.diameter / 2.0;
                // A rest pass is held to the region the **reference** was asked to clear, not to
                // the grown site its own rings are planned in: the site exists only to give the
                // planner a disc of room at a corner, and its traced boundary is a cell staircase
                // whose offset chords sit a few microns inside the exact radius — a refusal over
                // six microns on a path that never leaves the pocket.
                let within = rest.as_ref().map_or(&selection.area, |r| &r.limit);
                // A column of stock in a hole is bounded by the mouth's *traced* ring — a ring of
                // chords, not a circle — and the offset that keeps the cutter inside it lands on the
                // chords exactly, six microns shy on the Ø42.20 opening's 940-segment ring. The row
                // cuts inside a void that no other row touches, so a micron beyond the chord is not
                // an escape; a categorical one still is (t_b4be9a31).
                let slack = if spec.region.as_ref().is_some_and(|r| r.column) { 2e-2 } else { 5e-3 };
                if let Some(escape) = cam_core::select::cutter_escape(&operation, within, radius, slack) {
                    return Err(bad(
                        cmd,
                        format!(
                            "the plan for `{id}` leaves the region it was given: {escape:?}. The region is {:.3} mm² on `{}`'s \
                             face {}; widen it (`region.loops`) or cut it with a smaller tool",
                            selection.area.area().abs(),
                            job.body,
                            face_index
                        ),
                    ));
                }
            }
            // The area this operation clears, for the rows after it: the region it was given, or —
            // for an operation that clears none — nothing at all. A drill's holes and a trace's line
            // are placed on their own, and claiming a box round them would claim material the cut
            // does not take.
            let area = match (&picked, op.as_str()) {
                (_, "deburr") => Region::empty(),
                (Some(s), _) => s.area.clone(),
                (None, "drill" | "bore" | "trace") => Region::empty(),
                // The region a row is credited with is the region it cut: on a level that is
                // `cleared` (its hole mouths taken with the shelf), not the face's subtracted
                // region — `take_material` reads this area, and the stock model it advances is what
                // the next row's holes are measured from.
                (None, "pocket" | "adaptive") => match (&level_credit, &level_kept, cleared_region) {
                    // The ground the level leaves standing is **not** cleared, so it is not credited:
                    // the carried stock tells the next setup the step is still there. Nor is the
                    // apron the row was given to stand its cutter in — that ground belongs to the
                    // level below and is cut by its own row.
                    (Some(k), _, _) => k.clone(),
                    (None, Some(c), _) => c.clone(),
                    (None, None, resolved) => resolved.unwrap_or(face_region).clone(),
                },
                (None, _) => face_region.clone(),
            };
            // **Why the cutter got in the way it did, one sentence per distinct descent.** A bore
            // records one entry per hole (`cam_core::entry::EntryRecord`), and identical holes
            // share a sentence — the count is said once rather than eight times. This is what the
            // plan row's advisory prints, so "why did this hole plunge?" is answered by the plan
            // that planned it, not by reading the program.
            push_entry_notes(&mut notes, &operation);
            Ok(Planned::Cut(
                operation,
                OpPlacement {
                    face: face_index,
                    face_z,
                    region: placed,
                    area,
                    // **The ground this row was given**, which the coverage audit measures its own
                    // path against — not the credited level, which includes mouths and aprons another
                    // row owns.
                    // A pencil rest's selected patch contains tool centres. The disc
                    // sweeps beyond that patch, up to the clipped cumulative boundary.
                    planned: match (&picked, op.as_str(), &rest) {
                        (_, "rest", Some(r)) if !spec.member_faces.is_empty() => r.limit.clone(),
                        (Some(s), _, _) => s.area.clone(),
                        (None, "drill" | "bore" | "trace", _) => Region::empty(),
                        _ => planned_region.clone().unwrap_or_else(|| face_region.clone()),
                    },
                    depth: floor,
                    tabs: spec.tabs.as_ref().map(|_| tabs).flatten(),
                    tab_keepouts: contour_tab_keepouts,
                    contour_side: resolved_contour_side,
                    rest: rest.as_ref().map(crate::cmd::cam_rest::RestNumbers::of),
                    stock_to_leave,
                    tool: job_tool.number,
                    holes,
                    bed_holes: bed.unwrap_or_default(),
                    notes,
                    edges: deburr_edges,
                    deburr_coverage,
                    nominal_feed: settings.feed,
                },
            ))
        }
        // **A leftover no mounted cutter can enter is declined by name, width and tool.** The
        // planner's own refusal for a site it cannot put a ring in says "no viable entry" or names
        // a region a few microns wide, which reads as a bug rather than as a rib the rack cannot
        // take. When the rest pass has measured the leftover and it is narrower than the cutter the
        // row runs, that measurement is the answer, and it is the one the operator can act on.
        Err(e) => match rest.as_ref().and_then(crate::cmd::cam_rest::Rest::narrow_passage) {
            Some(narrow) => Err(EngineError::Other(format!("`{id}`: {narrow}"))),
            None => Err(EngineError::Other(format!("the CAM engine could not plan `{op}`: {e}"))),
        },
    }
}

/// **How an operation's cutter got into the material, said once per distinct descent.**
///
/// cam-core records the entry it planned — mode, circle, pitch, angle, turns, and the reason the
/// other modes were refused (`cam_core::entry::EntryRecord`). An operation that cuts several
/// identical holes records the same sentence several times, so the count goes in front of it
/// (`8 holes: helixed …`) rather than eight near-identical lines. Operations that report no entry
/// (everything but a bore, today) add nothing.
fn push_entry_notes(notes: &mut Vec<String>, operation: &Operation) {
    let mut seen: Vec<(String, usize)> = Vec::new();
    for entry in &operation.entries {
        match seen.iter_mut().find(|(said, _)| *said == entry.why) {
            Some((_, n)) => *n += 1,
            None => seen.push((entry.why.clone(), 1)),
        }
    }
    for (why, n) in seen {
        notes.push(if n > 1 { format!("{n} holes: {why}") } else { why });
    }
}

/// **Diagnostic dump for a planned pocket**, enabled by `SC_CAM_POCKET_DEBUG`.
///
/// Answers the three questions a level pocket's gouge raises, in one run: what region the row was
/// given (its loops, their nesting and their boxes), how much of that region the part's own surface
/// stands above the floor on, and which of the planned cutting moves go below the part — split by
/// whether the move is inside the region (the region is wrong) or outside it (the rings escaped).
fn pocket_debug(
    id: &str,
    face: usize,
    face_z: f64,
    floor: f64,
    region: &Region,
    plain: Option<&Region>,
    operation: &Operation,
    part: Option<&cam_verify::Target>,
    tool_radius: f64,
    frame: (P2, f64),
) {
    let d = std::env::var_os("SC_CAM_POCKET_DEBUG").unwrap_or_default();
    let floor_z = -floor;
    eprintln!(
        "POCKET `{id}` face {face} face_z {face_z:.3} floor {floor_z:.3} tool_r {tool_radius:.3} frame centre ({:.4}, {:.4}) top {:.4}",
        frame.0.x, frame.0.y, frame.1
    );
    let mut out = String::new();
    if let Some(plain) = plain {
        out.push_str(&format!(
            "  face's own region (before the level's mouths were decided): {} loops, area {:.3} mm²\n",
            plain.loops().len(),
            plain.area()
        ));
        for (i, l) in plain.loops().iter().enumerate() {
            let mut lo = [f64::INFINITY, f64::INFINITY];
            let mut hi = [f64::NEG_INFINITY, f64::NEG_INFINITY];
            for p in l {
                lo[0] = lo[0].min(p.x);
                lo[1] = lo[1].min(p.y);
                hi[0] = hi[0].max(p.x);
                hi[1] = hi[1].max(p.y);
            }
            out.push_str(&format!(
                "    face loop {}: n={} hole={} area {:.3} box x {:.2}..{:.2} y {:.2}..{:.2}\n",
                i + 1,
                l.len(),
                plain.is_hole(i),
                cam_core::geom::polygon_signed_area(l),
                lo[0],
                hi[0],
                lo[1],
                hi[1]
            ));
        }
    }
    out.push_str(&format!(
        "  region: {} loops, area {:.3} mm², bounds {:?}\n",
        region.loops().len(),
        region.area(),
        region.bounds().map(|b| [b.min.x, b.min.y, b.max.x, b.max.y])
    ));
    for (i, l) in region.loops().iter().enumerate() {
        let mut lo = [f64::INFINITY, f64::INFINITY];
        let mut hi = [f64::NEG_INFINITY, f64::NEG_INFINITY];
        for p in l {
            lo[0] = lo[0].min(p.x);
            lo[1] = lo[1].min(p.y);
            hi[0] = hi[0].max(p.x);
            hi[1] = hi[1].max(p.y);
        }
        out.push_str(&format!(
            "   loop {}: n={} hole={} area {:.3} box x {:.2}..{:.2} y {:.2}..{:.2}\n",
            i + 1,
            l.len(),
            region.is_hole(i),
            cam_core::geom::polygon_signed_area(l),
            lo[0],
            hi[0],
            lo[1],
            hi[1]
        ));
    }
    let allowed = region.inflate(-tool_radius);
    out.push_str(&format!("  allowed (region eroded by r): {} loops, area {:.3}\n", allowed.loops().len(), allowed.area()));
    if let Some(part) = part {
        // How much of the region the part stands above the floor on: a raster over the region's box
        // at 0.5 mm, counting cells inside the region whose surface is over the floor.
        if let Some(b) = region.bounds() {
            let cell = 0.5;
            let (mut inside, mut above, mut lowest) = (0usize, 0usize, f64::NEG_INFINITY);
            let mut x = b.min.x;
            while x <= b.max.x {
                let mut y = b.min.y;
                while y <= b.max.y {
                    let p = P2::new(x, y);
                    if region.contains(p) {
                        inside += 1;
                        let surf = part.at(x, y);
                        if surf.is_finite() && surf > -floor + 1e-6 {
                            // The part's surface stands at or above the pocket floor here: the cut
                            // cannot take this cell without cutting material the part keeps.
                            above += 1;
                            lowest = lowest.max(surf);
                        }
                    }
                    y += cell;
                }
                x += cell;
            }
            out.push_str(&format!(
                "  part over the floor inside the region: {above}/{inside} cells ({:.3} mm²), highest such surface z {lowest:.3} (floor is z {:.3}, so {:.3} mm over it)\n",
                above as f64 * cell * cell,
                -floor,
                lowest + floor
            ));
        }
        // The cutting moves, against the part's own surface.
        let mut n = 0usize;
        let mut below_in = 0usize;
        let mut below_out = 0usize;
        let mut worst = (0.0_f64, [f64::NAN; 3]);
        let mut worst_out = (0.0_f64, [f64::NAN; 3]);
        for seg in &operation.segments {
            if !seg.is_cut() {
                continue;
            }
            let to = seg.to();
            n += 1;
            let surf = part.at(to[0], to[1]);
            if !surf.is_finite() {
                continue;
            }
            let into = surf - to[2];
            if into > 0.025 {
                if region.contains(P2::new(to[0], to[1])) {
                    below_in += 1;
                    if into > worst.0 {
                        worst = (into, to);
                    }
                } else {
                    below_out += 1;
                    if into > worst_out.0 {
                        worst_out = (into, to);
                    }
                }
            }
        }
        out.push_str(&format!(
            "  cutting moves {n}: below the part {below_in} inside the region, {below_out} outside it; worst inside {:.3} mm at {:?}, worst outside {:.3} mm at {:?}\n",
            worst.0, worst.1, worst_out.0, worst_out.1
        ));
    } else {
        out.push_str("  (no part surface in hand: nothing measured against the part)\n");
    }
    if let Some(escape) = cam_core::select::cutter_escape(operation, region, tool_radius, 5e-3) {
        out.push_str(&format!("  escape against its own region: {escape:?}\n"));
    } else {
        out.push_str("  escape against its own region: none (the cutter stays in it)\n");
    }
    eprint!("{out}");
    // The loops themselves, for a plot: `SC_CAM_POCKET_DUMP=/path/file.json` appends one record per
    // operation this run plans.
    if let Some(path) = std::env::var_os("SC_CAM_POCKET_DUMP") {
        let loops: Vec<Vec<[f64; 2]>> = region
            .loops()
            .iter()
            .map(|l| l.iter().map(|p| [p.x, p.y]).collect())
            .collect();
        let rec = serde_json::json!({
            "id": id,
            "face": face,
            "face_z": face_z,
            "floor": floor,
            "loops": loops,
            "holes": (0..region.loops().len()).map(|i| region.is_hole(i)).collect::<Vec<_>>(),
            "tool_radius": tool_radius,
        });
        if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            use std::io::Write as _;
            let _ = writeln!(f, "{rec}");
        }
    }
    if let Some(path) = d.to_str().and_then(|v| if v == "1" { None } else { Some(v.to_string()) }) {
        use std::io::Write as _;
        if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = f.write_all(out.as_bytes());
        }
    }
}

/// Plan one operation of a *proposed* plan onto a job, on the job's own face.
///
/// This is the call `cam.toolpath.add` makes, with the "another face" form unused, so a proposal
/// and a hand-built operation cannot differ: `cam.plan` measures its operations through it, and
/// `cam.plan.accept` puts them in the job through it. Same refusals, same plan, same program.
pub(crate) fn plan_proposed(
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    stock: Option<&StockModel>,
    part: Option<&cam_verify::Target>,
    cmd: &'static str,
) -> Result<(Operation, OpPlacement)> {
    // No session, so no part to read: a proposal is *measured*, and the same operation is planned
    // again through `cam.toolpath.add` or `cam.plan.accept` before it is cut, where the surface it
    // would enter is in hand. `cam.plan` is not left guessing from that: it asks this refusal's own
    // reader for the depth a contour may take (`cam::plan::contour_step_ceiling`), so the row it
    // proposes is one the acceptance path takes at that very depth.
    plan_operation(job, spec, None, None, part, stock, None, cmd)
}

/// Plan one operation of a *proposed* plan onto a job, on **the face the operation names**.
///
/// A level operation — a pocket on a shelf the machined face does not reach — carries its own
/// `face`, and planning it against the job's face would cut the wrong surface at the right depth:
/// the depth is measured from the top of the stock either way, so the numbers would look sane and
/// the program would be wrong. This resolves the face exactly as `cam.toolpath.add` does, and is
/// what `cam.plan` measures and `cam.plan.accept` installs.
/// **The face a proposed operation cuts, resolved the way the acceptance path resolves it.**
///
/// A level row names a `face` and no `region`, and both `cam.plan` and `cam.plan.accept` rebuild
/// its region from that face. They must rebuild it from **the same reading of the face**: the
/// planner's own `operation_face_with` (used to enumerate a level) and this resolution fill a
/// through-mouth differently, which left a level row measured over 1884.95 mm² and accepted over
/// 1963.48 mm² on the twin-sided fixture — a Ø10 mouth's own 78.54 mm² (t_67e2f95c). So this is
/// one function, called by [`plan_proposed_on_face`] for every row it plans and by
/// `cam_plan::blank_levels` for the region it measures a level clear on.
pub(crate) fn face_area_of(
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    cmd: &'static str,
) -> Result<Option<FaceArea>> {
    // A **facing** pass is the one operation that names no face: it skims the whole footprint of
    // the blank, so there is no area to resolve and asking for one is refused by name ("it cannot
    // be planned on another face"). On side B its skim and its place come from the setup's own view
    // of the job, which `cam.plan` planned it through.
    if spec.op.trim().eq_ignore_ascii_case("face") && !job.is_rotary() {
        Ok(None)
    } else if spec.setup == 0 && !job.is_rotary() {
        // Side A of a flat job: the number, where it is the job's own face, is the job's own face —
        // see [`named_face_area`], which is what makes an operation's view add itself back.
        named_face_area(s, job, spec.face, cmd)
    } else {
        let body = body_for_setup(s, job, spec.setup, cmd)?;
        Ok(Some(operation_area_on(&body, job, spec.face, cmd)?))
    }
}

/// Plan one operation of a *proposed* plan onto a job, on **the face the operation names**.
///
/// A level operation — a pocket on a shelf the machined face does not reach — carries its own
/// `face`, and planning it against the job's face would cut the wrong surface at the right depth:
/// the depth is measured from the top of the stock either way, so the numbers would look sane and
/// the program would be wrong. This resolves the face exactly as `cam.toolpath.add` does
/// ([`face_area_of`]), and is what `cam.plan` measures and `cam.plan.accept` installs.
pub(crate) fn plan_proposed_on_face(
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    stock: Option<&StockModel>,
    cmd: &'static str,
) -> Result<(Operation, OpPlacement)> {
    proposed_with(s, job, spec, stock, cmd, &mut PlanContext::default())
}

pub(crate) fn proposed_with(
    s: &Session,
    job: &CamJob,
    spec: &solidcraft_doc::cam::CamOperation,
    stock: Option<&StockModel>,
    cmd: &'static str,
    context: &mut PlanContext<'_>,
) -> Result<(Operation, OpPlacement)> {
    // **The face is read off the part as that setup leaves it.** A side-B operation names the face
    // of the turned-over part; resolving it on the body the world holds would plan the cut against
    // the surface that is now underneath — the right face index, the wrong surface, and a depth
    // measured from the wrong side. Side A (and every rotary index) takes the same path the
    // planner and `cam.toolpath.add` take, so an accepted row cuts where it was proposed.
    let elsewhere = face_area_of(s, job, spec, cmd)?;
    let rotary_top_z = if job.is_rotary() && spec.op.trim().eq_ignore_ascii_case("face") {
        let body = body_for_setup(s, job, spec.setup, cmd)?;
        rotary_part_top_z(&body, job)
    } else {
        None
    };
    // The surface this operation would cut, for the same refusal `cam.toolpath.add` makes: a
    // proposal that `cam.plan.accept` installs must be one the planner would accept by hand.
    let part = part_under(s, job, spec.setup, spec.cell, cmd);
    let cleared = cleared_elsewhere(s, job, spec, elsewhere.as_ref(), stock, cmd)?;
    match operation_with(job, spec, elsewhere.as_ref(), cleared.as_ref(), part.as_ref(), stock, rotary_top_z, cmd, context) {
        Ok(v) => Ok(v),
        // **A region cut back to the leftover is only taken when it still plans.** Taking out the
        // ground the rows ahead opened can leave a sliver, or a passage the row's own cutter cannot
        // enter where the face let it ride in, and a proposal that the planner itself refuses is
        // worse than one that re-passes some air. The unclipped reading is the row's own feature,
        // so that is the fallback — and it is the behaviour this build had before the clip existed.
        Err(first) if cleared.is_some() && spec.member_faces.is_empty() => {
            let full = cleared_elsewhere(s, job, spec, elsewhere.as_ref(), None, cmd)?;
            if full.is_some() {
                if let Some(row) = context.staged.as_deref_mut().and_then(|staged| staged.rows.last_mut()) {
                    row.fallback = true;
                }
                // The full-face retry is proposal-only. Never publish its
                // path under the failed request or as a canonical row.
                context.measured = None;
                plan_operation(job, spec, elsewhere.as_ref(), full.as_ref(), part.as_ref(), stock, rotary_top_z, cmd).map_err(|_| first)
            } else {
                Err(first)
            }
        }
        Err(e) => Err(e),
    }
}

/// Only a single, pre-roughed outside finish is eligible. A candidate must
/// fit the same flat at both joins, and its entire additional sweep must be
/// clear except for the thin allowance the finish is meant to remove.
pub(super) fn checked_finish_leads(
    job: &CamJob,
    tool: &JobTool,
    req: &ContourRequest<'_>,
    stock: Option<&StockModel>,
    part: Option<&cam_verify::Target>,
) -> Option<Operation> {
    let (stock, part, leave) = (stock?, part?, req.radial_engagement?);
    let r = tool.tool.radius();
    if stock.grid().0 == 0
        || stock.grid().1 == 0
        || req.side != Side::Outside
        || req.radial_stock > 1e-6
        || req.tabs.is_some()
        || !matches!(req.entry, cam_core::entry::EntryMode::Auto)
        || req.boundary.loops().len() != 1
        || leave <= 0.0
        || leave > 0.25 * r
        || req.reach.surface - req.depth > req.settings.stepdown + 1e-8
        || (job.is_rotary() && !job.keepouts.iter().any(|k| k.name.eq_ignore_ascii_case("chuck")))
    {
        return None;
    }
    let env = envelope_of(tool, &job.machine);
    if !env.iter().any(|s| {
        s.part == cam_keepout::Part::Flute && s.z0 <= 0.0 && s.z1.is_finite() && s.z1 >= -req.depth
            && s.reach().is_finite() && s.reach() >= r && r > 0.0
    }) || env
            .iter()
            .any(|s| s.part != cam_keepout::Part::Flute && s.z0 + req.depth <= 0.0)
    {
        return None;
    }
    let mut obstacles = job.keepouts.clone();
    obstacles.extend(job.fixtures.iter().cloned());
    for k in &mut obstacles {
        k.margin += 0.26;
    }
    for size in [r, 0.65 * r, 0.4 * r] {
        let mut trial = req.clone();
        trial.require_flat = true;
        trial.lead_in = Some(cam_core::ops::Lead::arc(size));
        trial.lead_out = trial.lead_in;
        trial.overlap = req.overlap.max((r * 0.2).min(0.5));
        let Ok(op) = cam_core::ops::contour::plan(&trial) else {
            continue;
        };
        if cam_keepout::first_hit(&op, &obstacles, &env).is_some() || contour_crosses_a_step(&op, tool, part, r).is_some() {
            continue;
        }
        // The opening rapid is over the approach. Project it onto the
        // intended wall and certify a straight, uninterrupted corridor.
        let [x, y, _] = op.segments.first()?.to();
        let start = P2::new(x, y);
        let boundary = req.boundary.loops().first()?;
        let pad = r + 0.02;
        for (&a, &b) in boundary.iter().zip(boundary.iter().cycle().skip(1)) {
            let mut t = (b - a).unit();
            let mut n = t.perp();
            if (start - a).dot(n) < 0.0 {
                n = -n;
            }
            if ((start - a).dot(n) - r - size).abs() > 0.001 {
                continue;
            }
            if (t.cross(n) > 0.0) != (req.policy.material_side() == cam_core::direction::MaterialSide::Right) {
                t = -t;
            }
            let end = start + t * (2.0 * size + trial.overlap);
            if (start - a).dot(t).max((start - b).dot(t)) < pad || (end - a).dot(t).min((end - b).dot(t)) > -pad {
                continue;
            }
            // Verify both actual joins and the full emitted curve, including
            // interpolation rounding. Do not infer a safe exit from the entry.
            let travel: Vec<_> = op
                .segments
                .windows(2)
                .filter_map(|pair| {
                    let [before, after] = pair else { return None };
                    let (from, to) = (before.to(), after.to());
                    (after.is_cut() && (from[0] - to[0]).hypot(from[1] - to[1]) > 1e-6).then_some((from, to))
                })
                .collect();
            let count = Arc::new(P2::ORIGIN, size, 0.0, std::f64::consts::FRAC_PI_2)
                .segments_for(0.005)
                .max(2);
            if travel.len() <= count * 2 {
                continue;
            }
            let xy = |p: [f64; 3]| P2::new(p[0], p[1]);
            let join = start + t * size - n * size;
            if xy(travel.get(count - 1)?.1).dist(join) > 1e-5
                || xy(travel.get(travel.len() - count)?.0).dist(join + t * trial.overlap) > 1e-5
                || xy(travel.last()?.1).dist(end) > 1e-5
            {
                continue;
            }
            let wall = start - n * (r + size);
            let in_corridor = |p| {
                let v = xy(p) - wall;
                v.dot(n) >= r - 1e-7
                    && v.dot(n) <= r + size + 1e-7
                    && v.dot(t) >= -1e-7
                    && v.dot(t) <= 2.0 * size + trial.overlap + 1e-7
            };
            if travel
                .iter()
                .take(count)
                .chain(travel.iter().rev().take(count))
                .any(|&(from, to)| !in_corridor(from) || !in_corridor(to) || part.cut_into(from, to, r).is_some())
            {
                continue;
            }
            let u = wall - t * pad;
            let v = wall + t * (2.0 * size + trial.overlap + pad);
            let rect = |low: f64, high: f64| Region::new(vec![vec![u + n * low, v + n * low, v + n * high, u + n * high]]);
            let outside = rect(leave, size + 2.0 * r + 0.02);
            let clearance = rect(0.0, size + 2.0 * r + 0.02);
            if outside.is_empty()
                || clearance.is_empty()
                || !clearance.intersection(req.boundary).ok()?.is_empty()
                || stock.has_material_in_depth_range(&outside, 0.0, -req.depth)
                || stock.highest_surface_along(&[start], pad) > req.depth + 1e-6
            {
                continue;
            }
            return Some(op);
        }
    }
    None
}

/// Prove a swept clearance, including chord interiors. The enclosing disc
/// of a rectangular machine body is conservative at every spindle angle.
fn check_surface_stack(job: &CamJob, tool: &JobTool, operation: &Operation, stock: Option<&StockModel>, cmd: &'static str) -> Result<()> {
    let low = operation.min_z();
    let env = envelope_of(tool, &job.machine);
    let exposed: Vec<_> = env.iter().filter(|s| s.part != cam_keepout::Part::Flute && s.z0 + low <= 0.).collect();
    if exposed.is_empty() {
        return Ok(());
    }
    let live = stock.ok_or_else(|| bad(cmd, "a deep surface cut requires in-process stock to check shank and holder clearance"))?;
    let grid = live.field();
    let heights = (0..grid.nx * grid.ny).map(|k| -live.conservative_depth_at_cell(k)).collect();
    let map = cam_core::surface::HeightMap::from_rows(job.stock.xy_bounds(), grid.nx, grid.ny, heights);
    let mut chord = Vec::new();
    push_moves(operation, tool.number, tool.tool.radius(), &mut None, PATH_CHORD, &mut chord, &mut Vec::new());
    for m in chord {
        let a = m.start.unwrap_or(m.end);
        let b = m.end;
        let start = P2::new(a[0], a[1]);
        let end = P2::new(b[0], b[1]);
        let length = start.dist(end);
        let steps = (length / map.cell_mm().min(0.05)).ceil().max(1.) as usize;
        let pad = length / (2. * steps as f64) + if m.kind == "arc" { PATH_CHORD } else { 0. };
        for section in &exposed {
            if a[2].min(b[2]) + section.z0 > 0. {
                continue;
            }
            let radius = section.reach() + cam_core::ops::SHANK_CLEARANCE_MM + pad;
            for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let point = start.lerp(end, t);
                let z = (a[2] + (b[2] - a[2]) * t - (b[2] - a[2]).abs() / (2. * steps as f64)).max(a[2].min(b[2]));
                if map.ceiling(point, radius) > z + section.z0 {
                    return Err(bad(
                        cmd,
                        format!(
                            "{}: {} lacks clearance from stock at ({:.3}, {:.3}, {:.3})",
                            operation.id,
                            section.part.name(),
                            point.x,
                            point.y,
                            z
                        ),
                    ));
                }
            }
        }
    }
    Ok(())
}

/// The whole tool, as the stack of sections a keep-out is tested against: the cutter from the tip
/// to the end of the flutes, the shank above that, the collet and holder above that.
///
/// The planner routes with this and `cam.verify` judges with the same stack — `program_of` fills
/// `ToolDims` from the same tool and `sections` builds it the same way — so a move routed clear is
/// a move the check calls clear. Both use the machine's own measured nose when its profile carries
/// one (`spindle.holder`: the collar, the cartridge boss and the head), and the widest collet the
/// spindle takes as a **lower bound** on the nut when it does not.
pub(crate) fn envelope_of(t: &JobTool, machine: &MachineProfile) -> Vec<cam_keepout::Section> {
    let radius = t.tool.diameter / 2.0;
    // The shank is the shank: a router bit's head hangs below a narrower neck, and widening it to
    // the cutter here — as this did — routed the bit as a head-diameter peg standing on its own
    // flutes, keeping it out of slots it fits. `cam.verify` fills its stack from the same tool and
    // made the same mistake; both read the row now.
    let shank = t.shank / 2.0;
    let holder = (machine.spindle.max_shank_dia / 2.0).max(shank);
    let valid = |v: Option<f64>| v.filter(|f| f.is_finite() && *f > 0.0);
    // The machine's own nose when its profile carries one: the same collar, cartridge boss and
    // head block `cam.verify` sweeps, so a region the planner clears is a region the check clears.
    // A profile with none falls back to the widest collet's cylinder, as the check does.
    ToolAssembly::of_held(
        Geometry {
            number: t.number,
            cutter: radius,
            shank,
            holder,
            flute: valid(Some(t.tool.flute_length)),
            overall: valid(t.holder_start()),
            tip: cam_assembly::Tip::Flat,
            tip_angle: None,
            tip_diameter: None,
        },
        machine.spindle.holder.as_ref(),
    )
    .sections()
    .to_vec()
}

/// Whether an operation clears the inside of the area it is given.
///
/// A pocket and an adaptive path do by definition; a contour cuts from the inside only when it was
/// asked for the inside, and from the outside it runs round the profile in the material *around*
/// it. Those are the cases where "inside the region" is the wrong test.
pub(super) fn cuts_inside(op: &str) -> bool {
    matches!(op, "pocket" | "adaptive" | "rest")
}

/// The face's round holes: centre and finished diameter, in the stock frame.
///
/// A drill and a bore only cut round holes, so a loop that is not a circle is not one they can
/// cut — and saying so is better than plunging a drill into a slot. Roundness is judged from the
/// loop's own points: all of them sit within 2 % of the loop's mean radius (or 0.02 mm, whichever
/// is larger) of one centre. A chained circle from a tessellated hole passes easily; a slot or an
/// oval does not.
pub(super) fn round_holes(region: &Region, face: usize, body: &str, cmd: &'static str) -> Result<Vec<Hole>> {
    let loops: Vec<&[P2]> = region.loops().iter().enumerate().filter(|(i, _)| region.is_hole(*i)).map(|(_, l)| l.as_slice()).collect();
    round_holes_of(&loops, face, body, cmd)
}

/// The round holes of a list of loops, refusable by name.
pub(super) fn round_holes_of(loops: &[&[P2]], face: usize, body: &str, cmd: &'static str) -> Result<Vec<Hole>> {
    let mut holes = Vec::new();
    for points in loops {
        let Some(hole) = circle_of(points) else {
            let c = centroid(points);
            return Err(bad(
                cmd,
                format!(
                    "face {face} of `{body}` has a hole at ({:.2}, {:.2}) that is not round ({} points, mean radius {:.2} mm): a drill and a bore cut round \
                     holes, so cut this one with `pocket` or `contour`",
                    c.x,
                    c.y,
                    points.len(),
                    mean_radius(points, c)
                ),
            ));
        };
        holes.push(hole);
    }
    if holes.is_empty() {
        return Err(bad(
            cmd,
            format!("face {face} of `{body}` has no hole to cut: `drill` and `bore` machine the round holes of the face they are planned on"),
        ));
    }
    Ok(holes)
}

/// The holes a `drill` or a `bore` cuts when it is narrowed: the ones the region holds, of the
/// diameter it names, or both.
///
/// A face can carry more than one hole size — the E13g head floor has Ø2.500 and Ø3.400 side by
/// side — and one bit cannot cut both. Naming the diameter is what splits that face into two
/// operations, each with the bit it takes; a region narrows it the same way, by *where* the holes
/// are instead of how big they are. Both end in this one list, so "the Ø3.4 holes" and "the holes
/// inside loop 2" cannot disagree.
pub(super) fn narrowed_holes(
    loops: &cam_core::select::Loops,
    picked: Option<&cam_core::select::Selection>,
    diameter: Option<f64>,
    face: usize,
    body: &str,
    cmd: &'static str,
) -> Result<Vec<Hole>> {
    let ordinals: Vec<usize> = match picked {
        Some(s) => s.holes.clone(),
        None => loops.holes(),
    };
    let mut holes: Vec<Hole> = Vec::new();
    let mut seen: Vec<f64> = Vec::new();
    for i in ordinals {
        let Some(points) = loops.loop_at(i) else { continue };
        let Some(hole) = circle_of(points) else {
            // Without a diameter filter a hole that is not round is refused by name; with one it
            // is simply not a hole of that size, and the refusal would be about the wrong hole.
            if diameter.is_some() {
                continue;
            }
            let c = centroid(points);
            return Err(bad(
                cmd,
                format!(
                    "face {face} of `{body}` has a hole at ({:.2}, {:.2}) that is not round ({} points, mean radius {:.2} mm): a drill and a bore cut round \
                     holes, so cut this one with `pocket` or `contour`",
                    c.x,
                    c.y,
                    points.len(),
                    mean_radius(points, c)
                ),
            ));
        };
        if !seen.iter().any(|d| (d - hole.diameter).abs() <= DRILL_MATCH_MM) {
            seen.push(hole.diameter);
        }
        if let Some(want) = diameter
            && (hole.diameter - want).abs() > DRILL_MATCH_MM
        {
            continue;
        }
        holes.push(hole);
    }
    if holes.is_empty() {
        seen.sort_by(f64::total_cmp);
        let sizes = if seen.is_empty() { "none".to_string() } else { seen.iter().map(|d| format!("Ø{d:.3}")).collect::<Vec<_>>().join(", ") };
        let why = match (diameter, picked.is_some()) {
            (Some(want), _) => format!("no hole of this operation is Ø{want:.3} mm within {DRILL_MATCH_MM} mm (the holes it can see are {sizes})"),
            (None, true) => format!("the region this operation targets holds no round hole to cut (the face's holes are {sizes})"),
            (None, false) => format!("it has no hole to cut (the face's holes are {sizes})"),
        };
        return Err(bad(cmd, format!("face {face} of `{body}`: {why}")));
    }
    Ok(holes)
}

/// The holes a `drill` or a `bore` cuts when the row **states** them, mm in the job's stock frame.
///
/// The face's loop set is not the only place a hole can be drawn: a countersink's Ø2.2 neck is a
/// cylinder face under the mouth's wall and appears as no loop at all, so a row that owes that
/// column can only name it. The list is taken as given — [`CamOperation::holes`] is checked where
/// the row enters the job (finite centres, positive diameters, and one answer to which holes) —
/// and each hole is otherwise an ordinary hole: a `drill` is matched to its bit and a `bore` to a
/// cutter that fits, exactly as one read off a loop.
pub(super) fn stated_holes(spec: &solidcraft_doc::cam::CamOperation) -> Vec<Hole> {
    spec.holes
        .iter()
        .map(|h| Hole { centre: P2::new(h.at[0], h.at[1]), diameter: h.diameter })
        .collect()
}

/// The mean point of a loop.
pub(super) fn centroid(points: &[P2]) -> P2 {
    let n = points.len().max(1);
    let (mut sx, mut sy) = (0.0, 0.0);
    for p in points {
        sx += p.x;
        sy += p.y;
    }
    P2::new(sx / n as f64, sy / n as f64)
}

/// The mean distance of a loop's points from a centre, mm.
pub(super) fn mean_radius(points: &[P2], centre: P2) -> f64 {
    if points.is_empty() {
        return 0.0;
    }
    points.iter().map(|p| p.dist(centre)).sum::<f64>() / points.len() as f64
}

/// A loop as a round hole, or `None` when it is not one.
pub(crate) fn circle_of(points: &[P2]) -> Option<Hole> {
    if points.len() < 8 {
        return None;
    }
    // Algebraic Kasa least-squares circle fit on mean-centred coordinates: unlike an unweighted
    // vertex centroid, this recovers the exact centre even when a STEP/BREP circle is split into
    // unevenly tessellated arcs (e.g. a seam dividing a cylinder into unequal halves).
    let mean = centroid(points);
    let (mut suu, mut suv, mut svv, mut sus, mut svs) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    for &p in points {
        let u = p.x - mean.x;
        let v = p.y - mean.y;
        let s = u * u + v * v;
        suu += u * u;
        suv += u * v;
        svv += v * v;
        sus += u * s;
        svs += v * s;
    }
    let det = suu * svv - suv * suv;
    let centre = if det.is_finite() && det.abs() > 1e-12 {
        let uc = 0.5 * (sus * svv - svs * suv) / det;
        let vc = 0.5 * (svs * suu - sus * suv) / det;
        if uc.is_finite() && vc.is_finite() {
            P2::new(mean.x + uc, mean.y + vc)
        } else {
            mean
        }
    } else {
        mean
    };
    let r = mean_radius(points, centre);
    if !r.is_finite() || r <= 0.0 {
        return None;
    }
    let tol = (r * 0.02).max(0.02);
    if points.iter().any(|p| (p.dist(centre) - r).abs() > tol) {
        return None;
    }
    // Also check edge midpoints so a D-shape (a circle cut by a long straight chord whose endpoints
    // lie on the circle) is never mistaken for a full circle.
    for i in 0..points.len() {
        let a = points[i];
        let b = points[(i + 1) % points.len()];
        let mid = P2::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
        if (mid.dist(centre) - r).abs() > tol {
            return None;
        }
    }
    Some(Hole { centre, diameter: 2.0 * r })
}

/// ---------------------------------------------------------------- drilling: bit to hole

/// How far a drill bit may sit from the hole it is asked to drill, mm.
///
/// A model hole is drawn at the drawing's size, which is rarely a bit's exact size — 1/8 in is
/// Ø3.175 and a drawing often rounds it to Ø3.2. A bit within 0.05 mm of the hole cuts it; a wider
/// gap is either a bit that would leave the hole undersize or one that would not enter it, and
/// both are refused by name rather than drilled.
pub(crate) const DRILL_MATCH_MM: f64 = 0.05;

/// Whether a bit is the size of a hole: within [`DRILL_MATCH_MM`]. This is the **one** notion of a
/// match in the workspace — the refusal here, the diameter filter, the plan's choice of bit and the
/// drill card's tests all ask this question, so "within 0.05 mm" cannot mean two things.
pub(crate) fn bit_matches(bit: f64, hole: f64) -> bool {
    (bit - hole).abs() <= DRILL_MATCH_MM
}

/// Refuse a `drill` whose bit does not cut the holes it was pointed at.
///
/// Every hole is judged, and a mismatch is named with the diameters that would fit: a hole a bit
/// in this job does cut says which pocket (`T4 is Ø5 and is in this job`), and one no bit cuts says
/// the nearest there are (`nearest Ø4, Ø6`). Nothing is skipped silently: an operation is either
/// wholly drilled by its own bit or refused.
pub(super) fn match_holes_to_drill(job: &CamJob, tool: &JobTool, face: usize, holes: &[Hole], cmd: &'static str) -> Result<()> {
    let bit = tool.tool.diameter;
    let mut wrong: Vec<String> = Vec::new();
    for hole in holes {
        if bit_matches(bit, hole.diameter) {
            continue;
        }
        // A bit the job already holds for this hole: the fix is a second operation, not a new tool.
        let held = job.tools.iter().find(|t| t.tool.kind == cam_core::ToolType::Drill && (t.tool.diameter - hole.diameter).abs() <= DRILL_MATCH_MM);
        wrong.push(match held {
            Some(t) => format!(
                "the {} hole at ({:.2}, {:.2}) is not T{}'s {}: T{} is {} and is in this job — plan this one with `tool: {}`",
                dia_text(hole.diameter),
                hole.centre.x,
                hole.centre.y,
                tool.number,
                dia_text(bit),
                t.number,
                dia_text(t.tool.diameter),
                t.number
            ),
            None => format!(
                "the {} hole at ({:.2}, {:.2}) has no tool: T{} is {}, and a drill cuts only the hole its own diameter — nearest {}",
                dia_text(hole.diameter),
                hole.centre.x,
                hole.centre.y,
                tool.number,
                dia_text(bit),
                nearest_drills(job, hole.diameter, tool.number, 2)
            ),
        });
    }
    if wrong.is_empty() {
        return Ok(());
    }
    Err(bad(
        cmd,
        format!(
            "drill: face {face} of `{}` cannot be drilled with T{} ({}): {}. Give the operation a bit of the hole's size, or cut the hole with `bore` and a cutter smaller than it",
            job.body,
            tool.number,
            dia_text(bit),
            wrong.join("; ")
        ),
    ))
}

/// A diameter the way a drawing and an operator say it: `Ø5`, `Ø3.175` — three decimals at most,
/// no trailing zeros.
pub(crate) fn dia_text(d: f64) -> String {
    let mut s = format!("{d:.3}");
    while s.ends_with('0') {
        s.pop();
    }
    if s.ends_with('.') {
        s.pop();
    }
    format!("Ø{s}")
}

/// The drill diameters nearest a hole, from the job's pockets and the library, as
/// `Ø4 (T3), Ø6 (T2)` — what a refusal offers instead of a bare "no tool".
pub(crate) fn nearest_drills(job: &CamJob, dia: f64, skip: i64, limit: usize) -> String {
    let mut found: Vec<(f64, Option<i64>)> = Vec::new();
    for t in &job.tools {
        if t.tool.kind == cam_core::ToolType::Drill && t.number != skip {
            found.push((t.tool.diameter, Some(t.number)));
        }
    }
    if let Ok(lib) = crate::tool_library::library() {
        for t in lib.tools.iter().filter(|t| t.kind == crate::tool_library::ToolKind::Drill) {
            if let Some(d) = t.diameter
                && !found.iter().any(|(have, _)| (have - d).abs() <= 1e-6)
            {
                found.push((d, None));
            }
        }
    }
    found.retain(|(d, _)| d.is_finite() && *d > 0.0);
    found.sort_by(|a, b| (a.0 - dia).abs().partial_cmp(&(b.0 - dia).abs()).unwrap_or(std::cmp::Ordering::Equal));
    let list: Vec<String> = found
        .into_iter()
        .take(limit)
        .map(|(d, slot)| match slot {
            Some(n) => format!("{} (T{n})", dia_text(d)),
            None => format!("{} (library)", dia_text(d)),
        })
        .collect();
    if list.is_empty() { "none in the library".to_string() } else { list.join(", ") }
}

/// The plate holes a `drill` operation cuts, resolved against the machine's own bed table.
///
/// This is the whole point of the operation: the operator picks the id printed beside a hole on
/// the table (`P3`), and the position comes from the machine profile's own `bed.holes` — never
/// from a number retyped into the job, so a plate that is measured again moves the drill with it.
/// The stock frame is the blank's whose centre sits at `blank.centre` on the plate.
///
/// A repeated id is refused rather than drilled twice: two entries for one hole is one hole and a
/// question about intent, and a drill bit returns to the same spot cutting air.
pub(super) fn bed_hole_drills(job: &CamJob, spec: &solidcraft_doc::cam::CamOperation, cmd: &'static str) -> Result<Vec<PlacedBedHole>> {
    let bed = &job.machine.bed.holes;
    if bed.is_empty() {
        return Err(bad(
            cmd,
            format!(
                "the {} profile publishes no measured bed holes, so there is nothing on the plate to drill: pick the holes on the part's face instead",
                job.machine.id
            ),
        ));
    }
    let Some(default) = spec.depth else {
        return Err(bad(
            cmd,
            "a `drill` of the machine's plate holes needs `depth`: the floor of every hole in mm below the top of the stock. \
             Give one depth for the selection, and a hole that lands on a step its own `{\"id\": \"P3\", \"depth\": 6}`",
        ));
    };
    let mut resolved: Vec<PlacedBedHole> = Vec::with_capacity(spec.bed_holes.len());
    for want in &spec.bed_holes {
        let id = want.id.trim();
        if id.is_empty() {
            return Err(bad(cmd, "a `bed_holes` entry names no hole: give the id printed on the plate, e.g. \"P3\""));
        }
        if resolved.iter().any(|h| h.id.eq_ignore_ascii_case(id)) {
            return Err(bad(cmd, format!("`{id}` is in the selection twice: a plate hole is drilled once")));
        }
        let hole = bed.iter().find(|h| h.id.eq_ignore_ascii_case(id)).ok_or_else(|| {
            let ids = bed.iter().map(|h| h.id.as_str()).collect::<Vec<_>>().join(", ");
            bad(cmd, format!("`{id}` is not a hole of the {} plate: its holes are {ids}", job.machine.id))
        })?;
        let depth = want.depth.unwrap_or(default);
        if !depth.is_finite() || depth <= 0.0 {
            return Err(bad(
                cmd,
                format!("hole {} has a depth of {depth} mm: a floor is a positive number of millimetres below the top of the stock", hole.id),
            ));
        }
        job.machine.check_depth(depth, job.stock_envelope()[2]).map_err(|v| bad(cmd, format!("hole {}: {v}", hole.id)))?;
        resolved.push(PlacedBedHole {
            id: hole.id.clone(),
            // The plate's own frame (front-left corner) into the job's (X and Y on the blank's
            // centre), which is where every move in this file is.
            at: [hole.x - job.blank.centre[0], hole.y - job.blank.centre[1]],
            depth,
            bore: hole.d,
        });
    }
    Ok(resolved)
}

/// The peck depth a hole of `depth` wants from `tool` in a job that states `material`, mm, or
/// `None` when one plunge is enough.
///
/// The bite is the material's, held to the cutter's own capacity:
///
/// * a stated aluminium takes one drill diameter ([`PECK_ALUMINIUM_DIAMETERS`]) between full
///   retracts,
/// * a stated plastic three ([`PECK_PLASTIC_DIAMETERS`]),
/// * either is capped at [`PECK_FLUTE_FRACTION`] of the flute, because the chip still has to fit in
///   the flutes that carry it out,
/// * and a job that states no material — or one this build has no rule for — gets exactly the rule
///   this planner had before it read the material: half the flute.
///
/// The peck is then chosen so the floor is reached in **whole** pecks: an 8 mm hole on a 12 mm
/// flute is two 4 mm pecks, not a 6 mm one and a 2 mm one. A hole no deeper than one bite is not
/// pecked at all — one plunge is genuinely enough, and the retract would only cost time.
pub(super) fn auto_peck(tool: &Tool, depth: f64, material: &str) -> Option<Peck> {
    let flute = tool.flute_length;
    let diameter = tool.diameter;
    if !(flute.is_finite() && flute > 0.0 && depth.is_finite() && depth > 0.0) {
        return None;
    }
    let rule = peck_rule(material);
    // The flute is the ceiling whatever the material says: a bite that does not fit in the flutes
    // packs them, which is the failure the rule exists to prevent.
    let flute_bite = flute * PECK_FLUTE_FRACTION;
    let diameter = if diameter.is_finite() && diameter > 0.0 { diameter } else { f64::NAN };
    let bite = match rule {
        PeckRule::Aluminium => (diameter * PECK_ALUMINIUM_DIAMETERS).min(flute_bite),
        PeckRule::Plastic => (diameter * PECK_PLASTIC_DIAMETERS).min(flute_bite),
        // No material stated, or one with no peck rule of its own: the flute is all there is, and
        // this is exactly the number this planner produced before it read the material at all.
        PeckRule::NoMaterial | PeckRule::OtherMaterial => flute_bite,
    };
    // A diameter the setup does not state leaves a NaN bite, which no depth can exceed: the
    // honest answer is "no material rule to apply" and the flute's own bite instead.
    let bite = if bite.is_finite() { bite } else { flute_bite };
    if depth <= bite + 1e-9 {
        return None;
    }
    let pecks = (depth / bite).ceil().max(1.0);
    Some(Peck { depth: depth / pecks, pecks, rule, bite })
}

/// Which rule chose a peck, so the operation's row can say so.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum PeckRule {
    /// A stated aluminium alloy: one drill diameter per bite ([`PECK_ALUMINIUM_DIAMETERS`]).
    Aluminium,
    /// A stated plastic: three drill diameters per bite ([`PECK_PLASTIC_DIAMETERS`]).
    Plastic,
    /// The job states no material at all: the flute-length rule, unchanged.
    NoMaterial,
    /// A stated material this build has no peck rule for (brass, hardwood, …): the flute-length
    /// rule, and the row names the material so the operator knows why.
    OtherMaterial,
}

/// The peck a hole wants: how deep one peck goes, how many whole pecks reach the floor, and the
/// rule that chose them.
#[derive(Clone, Copy, Debug)]
pub(super) struct Peck {
    /// Depth of one peck, mm.
    pub depth: f64,
    /// How many whole pecks reach the floor (a whole number, carried as a float: a depth this
    /// build cannot count then needs no clamping, and the row prints it with no decimals).
    pub pecks: f64,
    /// The rule that chose it.
    pub rule: PeckRule,
    /// The bite that rule allows, mm, after the flute's own ceiling is applied.
    pub bite: f64,
}

/// The peck rule a job's stated material selects.
///
/// The material is what decides whether a peck clears the hole, so it is read by the same keyword
/// families `cam_verify::band_for` reads its chip-load bands from: `aluminum_6061`, `ALUMINIUM` and
/// `7075` are aluminium; `acrylic`, `delrin`, `pom`, `hdpe`, `petg`, `polycarbonate`, `pvc`,
/// `vinyl`, `abs` and `cpvc` are plastic. Everything else — a material with no rule (brass,
/// hardwood) and a blank that states none at all — keeps the rule this planner had before it read
/// the material.
///
/// **No material is assumed.** A job that names none is not treated as an aluminium job: the row
/// says the flute-length rule chose the peck, which is exactly the number this build produced
/// before a material was read.
fn peck_rule(material: &str) -> PeckRule {
    let m = material.trim().to_ascii_lowercase();
    if m.is_empty() {
        PeckRule::NoMaterial
    } else if m.contains("alumin") || m.contains("6061") || m.contains("7075") {
        PeckRule::Aluminium
    } else if ["plastic", "acryl", "delrin", "pom", "hdpe", "petg", "polycarbon", "polycarb", "pvc", "vinyl", "abs", "cpvc"]
        .iter()
        .any(|k| m.contains(k))
    {
        PeckRule::Plastic
    } else {
        PeckRule::OtherMaterial
    }
}

/// What the operation's row says about the peck that was chosen: the depth, how many whole pecks
/// reach the floor, the bite, and **which rule chose it** with the number that rule is.
fn peck_note(tool: &Tool, depth: f64, material: &str, peck: &Peck) -> String {
    let flute = tool.flute_length;
    let ceiling = flute * PECK_FLUTE_FRACTION;
    let (rule, wanted) = match peck.rule {
        PeckRule::Aluminium => (
            "the aluminium rule: one drill diameter of bite before a full retract, because aluminium's chips \
             are long, continuous and pack the flutes instead of breaking"
                .to_string(),
            tool.diameter * PECK_ALUMINIUM_DIAMETERS,
        ),
        PeckRule::Plastic => (
            format!(
                "the plastic rule: {PECK_PLASTIC_DIAMETERS:.0} × Ø{:.3} mm of bite before the drill is drawn right \
                 out, because a softened plastic chip welds back onto the wall if it is left in the hole",
                tool.diameter
            ),
            tool.diameter * PECK_PLASTIC_DIAMETERS,
        ),
        PeckRule::NoMaterial => {
            ("the flute-length rule, the job stating no material: a hole deeper than half the flute is pecked".to_string(), ceiling)
        }
        PeckRule::OtherMaterial => (
            format!(
                "the flute-length rule, because the job's material `{}` has no peck rule of its own: a hole deeper \
                 than half the flute is pecked",
                material.trim()
            ),
            ceiling,
        ),
    };
    let bite = if (wanted - peck.bite).abs() <= 1e-9 {
        format!("{wanted:.3} mm of bite")
    } else {
        format!("{wanted:.3} mm of bite asked and {:.3} mm taken, the half-flute ceiling being {ceiling:.3} mm", peck.bite)
    };
    format!("peck {:.3} mm: {:.0} whole pecks to the {:.3} mm floor, {bite} — {rule}", peck.depth, peck.pecks, depth)
}

/// Plan one `drill` over plate holes: one drill per hole, no canned cycle, at each hole's own floor.
///
/// Holes at the same floor are one `DrillRequest` (the planner orders them nearest-first and hops
/// between them at `safe_z`); a hole with its own depth is a second pass, which is why the segments
/// are merged into one operation instead of emitting an operation per depth.
///
/// The peck each floor gets is the caller's when they named one, and otherwise [`auto_peck`]'s for
/// **the job's material** — so the same hole is pecked differently in plastic and in aluminium. The
/// sentence saying which rule chose it is appended to `notes`, which is what the operation's row
/// and the reply print.
#[allow(clippy::too_many_arguments)]
pub(super) fn plan_bed_drill(
    id: &str,
    tool: &Tool,
    settings: Settings,
    bed: &[PlacedBedHole],
    material: &str,
    peck: Option<f64>,
    incoming: Option<P2>,
    notes: &mut Vec<String>,
) -> std::result::Result<Operation, cam_core::Error> {
    let mut groups: Vec<(f64, Vec<P2>)> = Vec::new();
    for hole in bed {
        match groups.iter_mut().find(|(depth, _)| (*depth - hole.depth).abs() <= 1e-9) {
            Some((_, centres)) => centres.push(P2::new(hole.at[0], hole.at[1])),
            None => groups.push((hole.depth, vec![P2::new(hole.at[0], hole.at[1])])),
        }
    }
    let mut merged: Option<Operation> = None;
    for (depth, centres) in groups {
        let mut req = DrillRequest::new(id, tool, settings, &centres, -depth);
        req.incoming = merged.as_ref().and_then(|op| op.segments.last()).map(|seg| {
            let [x, y, _] = seg.to();
            P2::new(x, y)
        }).or(incoming);
        // Every peck clears the hole completely: the drill comes back to the job's `safe_z`, not
        // one peck above the last bite. This is the mode the material rules below are written for —
        // a plastic chip that is only broken off and left in the hole welds back onto the wall, and
        // an aluminium chip packs the flutes — and it is what `cam_tests` asserts on the planned
        // program and again on the text read back from the posted file. Spelled out rather than
        // left to `PeckMode::default()`, so a change of default cannot quietly weaken the cycle.
        req.peck_mode = cam_core::ops::drill::PeckMode::FullRetract;
        // The rule is the material's when the caller named no peck: a hole is pecked because of
        // what it is in, not only because of how long the drill's flutes are.
        match peck {
            Some(given) => req.peck = Some(given),
            None => {
                if let Some(chosen) = auto_peck(tool, depth, material) {
                    req.peck = Some(chosen.depth);
                    notes.push(peck_note(tool, depth, material, &chosen));
                }
            }
        }
        let planned = cam_core::ops::drill::plan(&req)?;
        match &mut merged {
            None => merged = Some(planned),
            Some(first) => first.segments.extend(planned.segments),
        }
    }
    merged.ok_or_else(|| cam_core::Error::geometry(format!("{id}: a `drill` of the machine's plate names no hole")))
}

/// The first selected plate hole that does not land on the blank, with the operation that drills
/// it: `(operation id, hole)`.
///
/// A mounting hole is only a hole if the blank covers it. A selected hole outside the blank's
/// footprint would plunge the drill into the plate — or the air beside the blank — so the check is
/// made before a program is written, and it names the hole by the id on the table so the operator
/// can find the one that is wrong.
pub(super) fn bed_hole_off_stock(job: &CamJob) -> Option<(String, PlacedBedHole)> {
    let [half_x, half_y] = [job.stock.size[0] / 2.0, job.stock.size[1] / 2.0];
    for op in &job.operations {
        let Some(place) = job.placement.get(op.id.as_str()) else { continue };
        for hole in &place.bed_holes {
            if hole.at[0].abs() > half_x + 1e-6 || hole.at[1].abs() > half_y + 1e-6 {
                return Some((op.id.clone(), hole.clone()));
            }
        }
    }
    None
}

/// The pieces of a hand-authored path, as the planner's own geometry.
///
/// This is the one place a `trace`'s line is read, so the numbers are held here rather than in the
/// planner: a radius that is not positive, a sweep of nothing, a coordinate that is not a number —
/// each is refused by piece, in the words of the field that carries it, instead of becoming a
/// degenerate cut the engine would have to guess about.
fn trace_path(id: &str, pieces: &[solidcraft_doc::cam::CamPathPiece], cmd: &'static str) -> Result<Vec<Prim>> {
    use solidcraft_doc::cam::CamPathPiece;
    let mut out: Vec<Prim> = Vec::with_capacity(pieces.len());
    for (i, piece) in pieces.iter().enumerate() {
        let n = i + 1;
        let prim = match piece {
            CamPathPiece::Line { from, to } => {
                for (which, xy) in [("from", from), ("to", to)] {
                    if !xy[0].is_finite() || !xy[1].is_finite() {
                        return Err(bad(cmd, format!("{id}: path[{i}].{which} is [{}, {}], which is not a point in the stock frame", xy[0], xy[1])));
                    }
                }
                if (from[0] - to[0]).abs() < 1e-9 && (from[1] - to[1]).abs() < 1e-9 {
                    return Err(bad(
                        cmd,
                        format!("{id}: path[{i}] is a line from [{}; {}] to the same point, so there is nothing to cut", from[0], from[1]),
                    ));
                }
                Prim::line(P2::new(from[0], from[1]), P2::new(to[0], to[1]))
            }
            CamPathPiece::Arc { centre, radius, start_deg, sweep_deg } => {
                if !centre[0].is_finite() || !centre[1].is_finite() {
                    return Err(bad(cmd, format!("{id}: path[{i}].centre is not a point in the stock frame")));
                }
                if !radius.is_finite() || *radius <= 1e-6 {
                    return Err(bad(cmd, format!("{id}: path[{i}].radius is {radius}, and an arc's radius is a positive number of millimetres")));
                }
                if !sweep_deg.is_finite() || sweep_deg.abs() < 1e-9 || sweep_deg.abs() > 360.0 + 1e-9 {
                    return Err(bad(
                        cmd,
                        format!(
                            "{id}: path[{i}].sweep_deg is {sweep_deg}: an arc sweeps more than nothing and no more than a full \
                             turn (use a negative sweep for clockwise)"
                        ),
                    ));
                }
                if !start_deg.is_finite() {
                    return Err(bad(cmd, format!("{id}: path[{i}].start_deg is not an angle")));
                }
                Prim::Arc(Arc::new(P2::new(centre[0], centre[1]), *radius, start_deg.to_radians(), sweep_deg.to_radians()))
            }
        };
        // The pieces have to meet: a trace is one path, and a gap between two of its pieces would
        // be a feed move across material the plan does not describe. The planner refuses it too —
        // this says which piece, by index, before the job holds it.
        if let Some(prev) = out.last() {
            let gap = prev.end().dist(prim.start());
            if gap > 1e-3 {
                return Err(bad(
                    cmd,
                    format!(
                        "{id}: path[{i}] starts {gap:.3} mm from where path[{}] ends — a trace is one path, so its pieces \
                         have to meet end to start (index {n} counting from 1). Reorder them, or cut them as two operations",
                        i - 1
                    ),
                ));
            }
        }
        out.push(prim);
    }
    Ok(out)
}

/// The box a hand-authored path occupies, `[min x, min y, max x, max y]` in the stock frame.
fn trace_samples(pieces: &[solidcraft_doc::cam::CamPathPiece], step: f64) -> Vec<P2> {
    let step = step.max(0.1);
    let mut out = Vec::new();
    for piece in pieces {
        match piece {
            solidcraft_doc::cam::CamPathPiece::Line { from, to } => {
                let len = (to[0] - from[0]).hypot(to[1] - from[1]);
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let n = ((len / step).ceil() as usize).clamp(1, 4096);
                for k in 0..=n {
                    #[allow(clippy::cast_precision_loss)]
                    let t = k as f64 / n as f64;
                    out.push(P2::new(from[0] + (to[0] - from[0]) * t, from[1] + (to[1] - from[1]) * t));
                }
            }
            solidcraft_doc::cam::CamPathPiece::Arc { centre, radius, start_deg, sweep_deg } => {
                let len = radius.abs() * sweep_deg.abs().to_radians();
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let n = ((len / step).ceil() as usize).clamp(4, 4096);
                for k in 0..=n {
                    #[allow(clippy::cast_precision_loss)]
                    let t = k as f64 / n as f64;
                    let a = (start_deg + sweep_deg * t).to_radians();
                    out.push(P2::new(centre[0] + radius * a.cos(), centre[1] + radius * a.sin()));
                }
            }
        }
    }
    out
}

fn trace_bounds(pieces: &[solidcraft_doc::cam::CamPathPiece]) -> [f64; 4] {
    let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for piece in pieces {
        // An arc's box is its own extremities: the ends, plus each axis extreme its sweep covers.
        let mut pts: Vec<[f64; 2]> = vec![piece.start(), piece.end()];
        if let solidcraft_doc::cam::CamPathPiece::Arc { centre, radius, start_deg, sweep_deg } = piece {
            for k in 0..=32 {
                #[allow(clippy::cast_precision_loss)]
                let f = k as f64 / 32.0;
                let a = (start_deg + sweep_deg * f).to_radians();
                pts.push([centre[0] + radius * a.cos(), centre[1] + radius * a.sin()]);
            }
        }
        for p in pts {
            x0 = x0.min(p[0]);
            y0 = y0.min(p[1]);
            x1 = x1.max(p[0]);
            y1 = y1.max(p[1]);
        }
    }
    if !x0.is_finite() {
        return [0.0; 4];
    }
    [x0, y0, x1, y1]
}

/// Coincidence with a part silhouette or a previously machined shelf
/// does not establish outside air. Require an entire straight blank edge
/// segment and room for the cutter on the inward side of its midpoint.
fn exterior_blank_edges(region: &Region, blank: cam_core::geom::Bounds, r: f64) -> Vec<(P2, P2)> {
    let mut edges = Vec::new();
    for (i, lp) in region.loops().iter().enumerate() {
        if region.is_hole(i) {
            continue;
        }
        for (&a, &b) in lp.iter().zip(lp.iter().cycle().skip(1)) {
            let on = |x: f64, y: f64, t: f64| (x - t).abs() < 1e-6 && (y - t).abs() < 1e-6;
            if a.dist(b) < 2. * r + 1.
                || !(on(a.x, b.x, blank.min.x) || on(a.x, b.x, blank.max.x) || on(a.y, b.y, blank.min.y) || on(a.y, b.y, blank.max.y))
            {
                continue;
            }
            let mid = (a + b) * 0.5;
            let n = P2::new(a.y - b.y, b.x - a.x).unit();
            let inward = if region.contains(mid + n * 0.05) { n } else { n * (-1.) };
            let p = mid + inward * (r + 0.05);
            if p.x > blank.min.x && p.x < blank.max.x && p.y > blank.min.y && p.y < blank.max.y && region.contains(p) && region.clearance(p) >= r {
                edges.push((a, b));
            }
        }
    }
    edges
}

#[test]
fn wave11_outside_entry_requires_a_real_blank_edge() {
    use cam_core::geom::Bounds;
    let blank = Bounds::new(P2::ORIGIN, P2::new(60., 40.));
    let pocket = |x| Region::rect(Bounds::new(P2::new(x, 10.), P2::new(30., 30.)));
    assert!(exterior_blank_edges(&pocket(0.1), blank, 2.).is_empty());
    assert_eq!(exterior_blank_edges(&pocket(0.), blank, 2.).len(), 1);
}
