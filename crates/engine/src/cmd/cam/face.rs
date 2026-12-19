//! Split out of `cmd::cam` by a pure move; see `super` for the module's own docs.

use super::*;

/// The face the session has selected, or the top face of the body it has selected.
pub(super) fn selected_face(s: &Session) -> Result<(String, usize)> {
    for sel in s.selection.iter().rev() {
        match sel {
            Sel::Face { body, index, .. } => return Ok((body.clone(), *index)),
            Sel::Body { name } => return Ok((name.clone(), usize::MAX)),
            _ => {}
        }
    }
    Err(bad("cam.job.create", "select the face to machine first, or name one with `face: {body, index}`: a CAM job is built from a face"))
}

/// The chord tolerance a part's own box is measured at, mm. A mesh's chords lie inside the
/// surface and stand at most this far off it, so a box made at 0.02 is within 0.04 mm of the true
/// one — closer than the 0.1 mm a job sizes and places a part by — and costs a micrometre-scale
/// fraction of the tessellation a cell-sized surface pass makes anyway.
#[allow(dead_code)]
pub(super) const PART_BOX_CHORD_MM: f64 = 0.02;

/// **The box a CAM job sizes and places the part by**, measured from the body's own triangles
/// ([`solidcraft_kernel::Body::measured_bounds`]).
///
/// [`solidcraft_kernel::Body::outline_bounds`] is a framing box, not a measurement: it keeps every
/// edge's control points, and a rational conic arc's middle control point stands where the arc's
/// end tangents meet — `r·sec(sweep/2)` from the centre, 1.41 r for a quarter turn. A Ø129 disc,
/// every one of whose rims is STEP conic arcs, was therefore framed 142.62 mm wide and **off its
/// own centre by 2.7 mm on X**: `cam.job.create` booked that as the part's size, refused the
/// 135 mm blank that physically contains it, and every facing and profiling pass afterwards
/// worked over an envelope 13 mm wider than the part. Every number a job takes from the part's
/// box — its size, the blank its centre sets, the fit refusal — comes from here, so the job, its
/// setup sheet and `cam.verify` cannot disagree about which part they were given.
fn piece_polyline(piece: &solidcraft_kernel::PlanarPiece, tol: f64) -> Vec<Vec2> {
    use solidcraft_kernel::PlanarPiece;
    match piece {
        PlanarPiece::Seg(seg) => seg.polyline(tol),
        PlanarPiece::Spline(s) => {
            let Ok(degree) = u8::try_from(s.degree) else { return Vec::new() };
            let steps = s.points.len() * (usize::from(degree) + 1);
            let Some(steps) = std::num::NonZeroUsize::new(steps) else { return Vec::new() };
            let nurbs = solidcraft_sketch::Nurbs { knots: s.knots.clone(), weights: s.weights.clone() };
            let span = steps.get() as f64;
            let mut out = Vec::with_capacity(steps.get() + 1);
            for i in 0..=steps.get() {
                let t = (i as f64 / span).min(1.0);
                if let Some(p) = nurbs.point(&s.points, degree, t) {
                    out.push(p);
                }
            }
            out
        }
    }
}

pub(super) fn part_box(body: &solidcraft_kernel::Body) -> solidcraft_geom::Aabb3 {
    body.exact_bounds().unwrap_or_else(|_| body.outline_bounds())
}

/// A face's boundary as closed loops in world millimetres, and where it sits.
pub(crate) struct FaceGeometry {
    /// The face's index in the body's face order.
    pub(super) index: usize,
    /// Closed loops, each without a repeated last point.
    pub(super) loops: Vec<Vec<Vec2>>,
    /// The height of the face in world millimetres.
    pub(super) z: f64,
    /// The body's box, world millimetres, measured from its triangles ([`part_box`]).
    pub(super) min: Vec3,
    pub(super) max: Vec3,
    /// Boundary chains of the face that did not close: they are not part of the area.
    pub(super) open_chains: usize,
}

/// A face resolved into the stock frame: the area an operation on it clears, and how deep it
/// sits. This is the one shape `cam.job.create` and an operation on another face both plan
/// from, so they cannot disagree about what a face is.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FaceArea {
    /// The face's index in the body's face order.
    pub(crate) index: usize,
    /// The face's height in the stock frame, mm (never positive).
    pub(crate) z: f64,
    /// The area to machine, in the stock frame.
    pub(crate) region: Region,
    /// The same boundary without its holes: what a contour profiles.
    pub(crate) outer: Region,
    /// The face's boundary loops, in the ordinals a region names them by. This is the one place
    /// the loop a caller picks and the loop the planner cuts are the same loop.
    pub(crate) loops: cam_core::select::Loops,
    /// Boundary chains that did not close, so the caller can say that they did not.
    pub(crate) open_chains: usize,
}

impl FaceArea {
    /// How far below the top of the stock the face is, mm.
    pub(super) fn depth_available(&self) -> f64 {
        (-self.z).max(0.0)
    }

    /// Whether the caller has to give a depth: a face at the top of the stock has nothing
    /// below it to cut down to.
    pub(super) fn needs_depth(&self) -> bool {
        self.depth_available() <= TOP_EPS
    }
}

/// **A polyline thinned to the points that carry its shape**, to `tol` off the line between them
/// (Douglas–Peucker, run as a stack so a long mesh edge cannot blow the stack). Ends are always
/// kept. A tessellated edge arrives with one vertex per mesh cell and the region booleans behind a
/// level clear cost more the denser that boundary is: on the E13g lid's 2 316 mm² floor the raw
/// polyline made one level row's leftover reading take seventy seconds, and thinning it to the
/// mesh's own accuracy costs nothing a plan can see.
fn thin(points: Vec<Vec2>, tol: f64) -> Vec<Vec2> {
    if points.len() < 3 || !(tol > 0.0) {
        return points;
    }
    let n = points.len();
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;
    let mut work = vec![(0_usize, n - 1)];
    while let Some((a, b)) = work.pop() {
        if b <= a + 1 {
            continue;
        }
        let (p, q) = (points[a], points[b]);
        let chord = q - p;
        let len = chord.len();
        let mut worst = (0.0_f64, a);
        for (i, pt) in points.iter().enumerate().take(b).skip(a + 1) {
            let off = if len > 1e-12 { chord.cross(*pt - p).abs() / len } else { pt.dist(p) };
            if off > worst.0 {
                worst = (off, i);
            }
        }
        if worst.0 > tol {
            keep[worst.1] = true;
            work.push((a, worst.1));
            work.push((worst.1, b));
        }
    }
    points.into_iter().zip(keep).filter_map(|(p, k)| k.then_some(p)).collect()
}

/// Chain open polylines that share endpoints into closed loops.
///
/// A face's edges arrive in no particular order and either direction, so this walks from one
/// piece to whichever piece starts (or ends) where it left off, rewriting the piece when it
/// has to be reversed. A chain that never returns to its own start is not a boundary: it is
/// dropped and counted, so the caller can say that it was.
pub(super) fn chain_loops(mut pieces: Vec<Vec<Vec2>>, tol: f64) -> (Vec<Vec<Vec2>>, usize) {
    pieces.retain(|p| p.len() >= 2);
    let mut loops: Vec<Vec<Vec2>> = Vec::new();
    let mut open = 0;
    while let Some(first) = pieces.pop() {
        let mut ring = first;
        let mut closed = false;
        loop {
            let Some(&end) = ring.last() else { break };
            let start = ring.first().copied().unwrap_or(end);
            if ring.len() >= 3 && end.dist(start) <= tol {
                ring.pop();
                closed = true;
                break;
            }
            // The chain grows at whichever end has a piece waiting: a boundary that never
            // closes is still one chain, so it is counted once however many pieces it took.
            let at_end = pieces.iter().position(|p| p.first().is_some_and(|a| a.dist(end) <= tol) || p.last().is_some_and(|b| b.dist(end) <= tol));
            if let Some(i) = at_end {
                let mut piece = pieces.remove(i);
                if !piece.first().is_some_and(|a| a.dist(end) <= tol) {
                    piece.reverse();
                }
                ring.extend(piece.into_iter().skip(1));
                continue;
            }
            let at_start =
                pieces.iter().position(|p| p.first().is_some_and(|a| a.dist(start) <= tol) || p.last().is_some_and(|b| b.dist(start) <= tol));
            match at_start {
                Some(i) => {
                    let mut piece = pieces.remove(i);
                    if !piece.last().is_some_and(|b| b.dist(start) <= tol) {
                        piece.reverse();
                    }
                    let mut grown = piece;
                    grown.extend(ring);
                    grown.pop();
                    ring = grown;
                }
                None => break,
            }
        }
        if closed && ring.len() >= 3 {
            loops.push(ring);
        } else {
            open += 1;
        }
    }
    (loops, open)
}

/// Project one face of a body onto its own plane and chain its boundary into loops.
pub(crate) fn face_geometry(body: &ModelBody, index: usize, cmd: &'static str) -> Result<FaceGeometry> {
    face_geometry_with(body, index, cmd, None)
}

/// [`face_geometry`] on a mesh the caller already has: a command that walks many faces (the
/// machinability check walks every machinable one) tessellates the body **once** and hands the same
/// mesh to each, so a finding and the plan it predicts are still read off one surface.
pub(crate) fn face_geometry_with(
    body: &ModelBody,
    index: usize,
    cmd: &'static str,
    mesh: Option<&solidcraft_geom::Mesh>,
) -> Result<FaceGeometry> {
    let name = body.name.clone();
    let bod = &body.body;
    if bod.is_mesh() {
        return Err(bad(cmd, format!("`{name}` is a mesh body: its faces have no exact boundary to machine")));
    }
    if index >= bod.face_count() {
        return Err(bad(cmd, format!("`{name}` has {} faces, so there is no face {index}", bod.face_count())));
    }
    // `face_plane` reads the body's construction lineage, which a body that was *transformed*
    // (the turned-over part a two-setup job plans against) does not carry: its geometry is right
    // and its faces are flat, but there is no `Box`/`ExtrudeCap` behind them any more. The exact
    // planar surface is still there to be measured, so ask for that before calling a flat face
    // curved.
    let Some(plane) = bod.face_plane(index).or_else(|| bod.planar_face(index)) else {
        return Err(bad(cmd, format!("face {index} of `{name}` is not flat: a 2.5D toolpath clears a flat area")));
    };
    let normal = plane.normal();
    if normal.z < 0.999 {
        return Err(bad(
            cmd,
            format!(
                "face {index} of `{name}` does not face up (normal {:.2}, {:.2}, {:.2}): a 2.5D job machines the top of a part, so pick a face whose normal points up",
                normal.x, normal.y, normal.z
            ),
        ));
    }
    let size = bod.size();
    let tol = (size * 1e-6).max(1e-9);
    let dbg_cost = std::env::var_os("SC_CAM_FACE_COST").is_some();
    let cost_at = std::time::Instant::now();
    let owned = match mesh {
        Some(_) => None,
        None => Some(bod.mesh(&solidcraft_kernel::MeshTolerance::chord(size * 2e-3))?),
    };
    if dbg_cost {
        eprintln!("face {index} cost · tessellate {:.2} s", cost_at.elapsed().as_secs_f64());
    }
    let mesh = match mesh.or(owned.as_ref()) {
        Some(m) => m,
        None => return Err(bad(cmd, "the part's surfaces could not be read")),
    };
    let edges = mesh.face_edges(u32::try_from(index).map_err(|_| bad(cmd, "face index too large"))?);
    if edges.is_empty() {
        return Err(bad(cmd, format!("face {index} of `{name}` has no boundary edges: there is nothing to follow")));
    }
    let proj_at = std::time::Instant::now();
    let projected = bod.planar_edges(&plane, &edges);
    if std::env::var_os("SC_CAM_FACE_COST").is_some() {
        eprintln!("face {index} cost · planar_edges {:.2} s", proj_at.elapsed().as_secs_f64());
    }
    // **An edge this kernel cannot certify as a line or an arc in the plane is not a wall.**
    //
    // `planar_edges` proves an edge lies in the face's plane exactly: a line, an arc, or a free-form
    // span whose control polygon stays inside a tolerance of a micrometre and a half. The importer
    // leaves some boundaries as splines that lie on the surface to the mesh's own accuracy but
    // wander past that certificate — face 191 of the E13g lid (2 530 mm² of the part's own floor)
    // was refused for one such edge, so the level was never enumerated and `cam.verify` charged the
    // whole floor as missed material. The meshed polyline of that same edge is in hand here, and its
    // deviation from the plane is bounded by `mesh_tol`, the tessellation the region will be planned
    // at anyway: projecting it is the height-field reading a level is entitled to. The polished
    // bounds of a pocket are cut inside the region by the cutter's own radius, so a boundary read to
    // the mesh cannot gouge — it can only leave a hair at the rim, which is the cell the check
    // already excuses along a design wall.
    let mesh_tol = (size * 2e-3).max(1e-9);
    let mut approximate = 0usize;
    let mut pieces: Vec<Vec<Vec2>> = Vec::with_capacity(projected.len());
    for (i, segs) in projected.iter().enumerate() {
        let edge = edges.get(i).copied().unwrap_or(i);
        let mut piece: Vec<Vec2> = Vec::new();
        match segs {
            Some(segs) => {
                for seg in segs {
                    for p in piece_polyline(seg, tol) {
                        if piece.last().is_none_or(|last: &Vec2| last.dist(p) > tol) {
                            piece.push(p);
                        }
                    }
                }
            }
            None => {
                let Some(line) = mesh.edges.get(edge).filter(|l| l.len() >= 2) else {
                    return Err(bad(
                        cmd,
                        format!("edge {edge} of face {index} of `{name}` is not an exact curve in that face's plane, so its boundary cannot be read"),
                    ));
                };
                let mut off = 0.0_f64;
                let mut raw: Vec<Vec2> = Vec::with_capacity(line.len());
                for p in line {
                    let local = plane.to_local(*p);
                    off = off.max(plane.height(*p).abs());
                    raw.push(local);
                }
                if off > mesh_tol {
                    return Err(bad(
                        cmd,
                        format!(
                            "edge {edge} of face {index} of `{name}` is not an exact curve in that face's plane ({off:.4} mm off it, past the {mesh_tol:.4} mm this body is read to), so its boundary cannot be read"
                        ),
                    ));
                }
                // Thinned to the mesh's own accuracy: the region built from this boundary is what
                // every boolean behind the row costs, and a mesh edge arrives with one vertex per
                // tessellation cell.
                piece = thin(raw, mesh_tol * 0.5);
                approximate += 1;
            }
        }
        if piece.len() >= 2 {
            pieces.push(piece);
        }
    }
    // A loop chained partly from the mesh closes to the mesh's accuracy, not the kernel's: the
    // seam between an exact edge and a tessellated one is that wide by construction.
    let close = if approximate > 0 { mesh_tol } else { tol * 100.0 };
    let chain_at = std::time::Instant::now();
    let (loops, left_out) = chain_loops(pieces, close);
    if std::env::var_os("SC_CAM_FACE_COST").is_some() {
        eprintln!("face {index} cost · chain_loops {:.2} s", chain_at.elapsed().as_secs_f64());
    }
    if loops.is_empty() {
        return Err(bad(cmd, format!("the boundary edges of face {index} of `{name}` do not chain into a closed loop")));
    }
    let box_at = std::time::Instant::now();
    let bounds = part_box(bod);
    if std::env::var_os("SC_CAM_FACE_COST").is_some() {
        eprintln!("face {index} cost · part_box {:.2} s", box_at.elapsed().as_secs_f64());
    }
    Ok(FaceGeometry {
        index,
        loops: loops
            .iter()
            .map(|l| {
                l.iter()
                    .map(|p| {
                        let w = plane.to_world(*p);
                        Vec2::new(w.x, w.y)
                    })
                    .collect()
            })
            .collect(),
        z: plane.origin.z,
        min: bounds.min,
        max: bounds.max,
        open_chains: left_out,
    })
}

/// The part turned about the rotary axis: a rigid +`a_deg` rotation of the body about the line
/// along X through `(axis_y, axis_z)` in model coordinates.
///
/// This is how an indexed setup is planned without a second planner: the face that will be on top
/// at index `a` is brought to the top by turning the part the way the machine will turn it, and
/// every existing face/region/operation path runs on that body unchanged. A 0° index returns the
/// body as it is, so a rotary job's first setup is planned exactly like a flat one.
pub(crate) fn rotated_body_about(body: &ModelBody, axis_y: f64, axis_z: f64, a_deg: f64, cmd: &'static str) -> Result<ModelBody> {
    if !a_deg.is_finite() {
        return Err(bad(cmd, "the 4th-axis index must be a finite number of degrees"));
    }
    if a_deg.abs() <= 1e-12 {
        return Ok(body.clone());
    }
    let (s, c) = a_deg.to_radians().sin_cos();
    // Row-major, translation in the last row (the convention `solidcraft_kernel::transform_matrix`
    // takes): y' = y·c − z·s + ty, z' = y·s + z·c + tz, with (axis_y, axis_z) fixed.
    let ty = axis_y - axis_y * c + axis_z * s;
    let tz = axis_z - axis_y * s - axis_z * c;
    let m = [[1.0, 0.0, 0.0, 0.0], [0.0, c, s, 0.0], [0.0, -s, c, 0.0], [0.0, ty, tz, 1.0]];
    let turned = solidcraft_kernel::transform_matrix(&body.body, m).map_err(|e| {
        bad(
            cmd,
            format!(
                "the part could not be turned to A{} for its setup: {e}. A body the kernel cannot rotate cannot be indexed on the 4th axis",
                trimmed(a_deg)
            ),
        )
    })?;
    Ok(ModelBody::new(body.name.clone(), turned, body.feature))
}

/// A point turned about the rotary axis by `a_deg`, in whatever frame the point is in: the axis is
/// the line along X through `(axis_y, axis_z)`. The verifier uses this to turn the part to the
/// index a setup cuts, so that setup's moves are checked against the face that is actually up.
pub(crate) fn rotate_about_x(p: [f64; 3], axis_y: f64, axis_z: f64, a_deg: f64) -> [f64; 3] {
    if a_deg.abs() <= 1e-12 {
        return p;
    }
    let (s, c) = a_deg.to_radians().sin_cos();
    let y = p[1] - axis_y;
    let z = p[2] - axis_z;
    [p[0], axis_y + y * c - z * s, axis_z + y * s + z * c]
}

/// The part as the 4th axis holds it: every point of its surface, as `(y, z)` from the rotary
/// axis, and how long it is along X, mm.
///
/// The fit check asks this of the **section** rather than of a circle round the part: a square or
/// rectangular blank contains a part the inscribed circle of the section would refuse — which is
/// the whole reason for cutting a bar out of a bar instead of out of round stock (a 40 × 20 part
/// does not fit a Ø40 box, and fits a 40 × 20 blank exactly). The section is convex, so every
/// tessellation point inside it means the whole solid is.
pub(super) fn part_about_axis(body: &ModelBody, axis: [f64; 2], cmd: &'static str) -> Result<(Vec<(f64, f64)>, f64)> {
    let size = body.body.size();
    let mesh =
        body.body
            .mesh(&solidcraft_kernel::MeshTolerance::chord((size * 2e-3).max(1e-6)))
            .map_err(|e| bad(cmd, format!("the part's outline could not be read for the 4th axis: {e}")))?;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut points = Vec::with_capacity(mesh.positions.len());
    for p in &mesh.positions {
        points.push((p.y - axis[0], p.z - axis[1]));
        lo = lo.min(p.x);
        hi = hi.max(p.x);
    }
    if points.is_empty() || !lo.is_finite() || !hi.is_finite() {
        return Err(bad(cmd, "the part has no geometry to hold in the 4th axis"));
    }
    Ok((points, hi - lo))
}

/// A face's boundary as the area an operation clears, in `frame`: the region with its holes,
/// the outer boundary a contour profiles, and the face's height there.
pub(crate) fn area_in(geometry: &FaceGeometry, frame: &StockFrame, name: &str, cmd: &'static str) -> Result<FaceArea> {
    let contours: Vec<Contour> = geometry
        .loops
        .iter()
        .map(|l| Contour::from_points(&l.iter().map(|p| P2::new(p.x - frame.centre.x, p.y - frame.centre.y)).collect::<Vec<_>>()))
        .collect();
    let region = Region::from_contours(&contours, CHORD_TOL);
    if region.is_empty() || region.area() <= 0.0 {
        return Err(bad(cmd, format!("the boundary of face {} of `{name}` does not enclose an area: there is nothing to machine", geometry.index)));
    }
    let outer_contours: Vec<Contour> = contours.iter().zip(region.depths()).filter(|(_, d)| **d == 0).map(|(c, _)| c.clone()).collect();
    let outer = Region::from_contours(&outer_contours, CHORD_TOL);
    // The same area read as nameable loops, so a region can select one of them. The loops are the
    // region's own — not a second reading of the face — which is what makes "loop 2" mean the loop
    // the planner would offset, to the point.
    let loops = cam_core::select::Loops::new(region.loops().to_vec());
    Ok(FaceArea { index: geometry.index, z: frame.z_of(geometry.z), loops, region, outer, open_chains: geometry.open_chains })
}

/// **The whole surface a setup machines: the plane its face lies in, not the one patch of it this
/// part's mesh happens to split out** (t_16e67639).
///
/// A face is a topological face of the solid, and a solid may cut one flat surface into several
/// faces: a groove, a rib boss or a shallow scribe line breaks a face into pieces that are
/// *coplanar and share an outward normal*. On side A that distinction costs nothing, because the
/// face the operator named is the one they mean. On the turned-over blank it is decisive: the
/// planner picks the face lying on top of the flipped body ([`top_face`]), and the E13g cover lid's
/// back — one flat plane split into two patches by its o-ring groove — came back as **one patch**.
/// The other patch sat at the same height, so `blank_levels` skipped it as "the stock's top", and
/// the setup planned against roughly half of the side: it pocketed the fragment, refused the level
/// standing beside it, and reported the same hole family refused twice.
///
/// So a face this workspace *chooses* is read as its plane: every face that is coplanar with it
/// (within a ten-thousandth of the part's size, 13 µm on a Ø129 disc) and faces the same way is one
/// area, its loops unioned by the region's own nesting. A face the caller **named** is left exactly
/// as it was — an operator who points at one copy of a surface is entitled to that copy — which is
/// why [`operation_area_on`](super::operation_area_on) merges only on its own choice.
pub(crate) fn plane_area(body: &ModelBody, index: usize, frame: &StockFrame, cmd: &'static str) -> Result<FaceArea> {
    // The named face resolved the ordinary way first: it is the one that must be machinable at all,
    // and it owns the sentence that says so when it is not.
    let single = operation_face(body, index, frame)?;
    let size = body.body.size();
    let tol = (size * 2e-3).max(1e-9);
    let Ok(faces) = body.body.faces(tol) else { return Ok(single) };
    let Some(chosen) = faces.iter().find(|f| f.index == index) else { return Ok(single) };
    let Some(n0) = chosen.plane_normal else { return Ok(single) };
    let height = |n: Vec3, p: Vec3| n.x * p.x + n.y * p.y + n.z * p.z;
    let d0 = height(n0, chosen.centroid);
    let plane_tol = (size * 1e-4).max(1e-6);
    let mates: Vec<usize> = faces
        .iter()
        .filter(|f| f.index != index && f.area > 0.0)
        .filter(|f| f.plane_normal.is_some_and(|n| n.x * n0.x + n.y * n0.y + n.z * n0.z >= 0.999))
        .filter(|f| f.plane_normal.is_some_and(|n| (height(n, f.centroid) - d0).abs() <= plane_tol))
        // A transformed body carries no construction lineage; `planar_face` still measures it (see
        // `face_geometry`), and a face with neither cannot be read into loops anyway.
        .filter(|f| body.body.face_plane(f.index).is_some() || body.body.planar_face(f.index).is_some())
        .map(|f| f.index)
        .collect();
    if mates.is_empty() {
        return Ok(single);
    }
    // One tessellation for the whole plane: the patches are read off the same mesh, so the area that
    // comes out is the part's surface and not two readings of it.
    let Ok(mesh) = body.body.mesh(&solidcraft_kernel::MeshTolerance::chord(size * 2e-3)) else { return Ok(single) };
    let mut pieces: Vec<FaceGeometry> = Vec::with_capacity(mates.len() + 1);
    for i in std::iter::once(index).chain(mates.iter().copied()) {
        // A patch whose boundary this reader cannot chain leaves the rest of the plane as it found
        // it rather than voiding the setup: the level list names it in its own refusal.
        if let Ok(piece) = face_geometry_with(body, i, cmd, Some(&mesh)) {
            pieces.push(piece);
        }
    }
    let mut pieces = pieces.into_iter();
    let Some(mut merged) = pieces.next() else { return Ok(single) };
    for piece in pieces {
        merged.open_chains += piece.open_chains;
        merged.loops.extend(piece.loops);
    }
    match area_in(&merged, frame, &body.name, cmd) {
        Ok(area) => Ok(area),
        Err(_) => Ok(single),
    }
}

/// The faces of a body this workspace can machine, in the body's own face order, with each
/// one's height in the stock frame: what a caller who named the wrong face needs to be told.
pub(crate) fn machinable_faces(body: &ModelBody, frame: &StockFrame) -> Vec<(usize, f64)> {
    let tol = (body.body.size() * 2e-3).max(1e-9);
    let Ok(faces) = body.body.faces(tol) else {
        return Vec::new();
    };
    let mut out: Vec<(usize, f64)> =
        faces.iter().filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 0.0).map(|f| (f.index, frame.z_of(f.centroid.z))).collect();
    out.sort_by_key(|(i, _)| *i);
    out
}

/// **The reader's own sentence for a face it cannot interpret**, with no advice attached.
///
/// `operation_face` answers a caller that asked to machine a face: its error goes on to say which
/// faces *would* work, because the caller can still choose one. A planner walking the part's levels
/// has no such choice — it must report, not redirect — so its refusal quotes this bare reason and
/// adds its own consequence (the area and the height left standing). Same reader, same words, two
/// audiences.
pub(crate) fn face_refusal_reason(body: &ModelBody, index: usize, frame: &StockFrame) -> String {
    const CMD: &str = "cam.plan";
    match face_geometry(body, index, CMD) {
        Ok(geometry) => area_in(&geometry, frame, &body.name, CMD).err().map_or_else(
            || format!("face {index} of `{}` could not be resolved into an area", body.name),
            |e| match &e {
                EngineError::BadParams { msg, .. } => msg.clone(),
                other => other.to_string(),
            },
        ),
        Err(e) => match &e {
            EngineError::BadParams { msg, .. } => msg.clone(),
            other => other.to_string(),
        },
    }
}

/// Resolve a face named by one operation of an existing job: the same path `cam.job.create`
/// takes, in the job's own frame, so a face resolved here is the face the job would have been
/// built from. When it cannot be resolved the error names the faces that do exist, with where
/// they sit, because that is the one thing the caller can act on.
pub(crate) fn operation_face(body: &ModelBody, index: usize, frame: &StockFrame) -> Result<FaceArea> {
    operation_face_with(body, index, frame, None)
}

/// [`operation_face`] on a mesh the caller already has.
///
/// Tessellating the body is the largest single cost a face read pays — seconds on the operator's
/// lid — and [`crate::cmd::cam_plan::blank_levels`] walks every level of one body under one setup.
/// Handing it the mesh it read once makes that cost per setup instead of per level; the rest of the
/// read (projecting and chaining this face's own boundary) stays per face, as it must.
pub(crate) fn operation_face_with(
    body: &ModelBody,
    index: usize,
    frame: &StockFrame,
    mesh: Option<&solidcraft_geom::Mesh>,
) -> Result<FaceArea> {
    const CMD: &str = "cam.toolpath.add";
    match face_geometry_with(body, index, CMD, mesh) {
        Ok(geometry) => area_in(&geometry, frame, &body.name, CMD),
        Err(e) => {
            let said = match &e {
                EngineError::BadParams { msg, .. } => msg.clone(),
                other => other.to_string(),
            };
            let places = machinable_faces(body, frame);
            let list = if places.is_empty() {
                "none".to_string()
            } else {
                places.iter().map(|(i, z)| format!("face {i} (z = {z:.2} mm)")).collect::<Vec<_>>().join(", ")
            };
            Err(bad(
                CMD,
                format!(
                    "{said}. The faces of `{}` this workspace can machine are: {list}; name one of those, or leave `face` out to plan on the job's own face",
                    body.name
                ),
            ))
        }
    }
}

/// The faces of a body this workspace can machine, as **the one sentence every refusal names
/// them in**: `face 3 (z = 5.00 mm), face 7 (z = 0.00 mm)`. The number is the body's own face
/// order — the one `model.faces` prints and every CAM command reads — so a caller handed this
/// sentence can use the number it names without translating anything.
pub(crate) fn machinable_face_sentence(body: &ModelBody) -> String {
    let tol = (body.body.size() * 2e-3).max(1e-9);
    let Ok(faces) = body.body.faces(tol) else {
        return String::from("the body could not be read");
    };
    let mut list: Vec<(usize, f64)> = faces
        .iter()
        .filter(|f| f.plane_normal.is_some_and(|n| n.z >= 0.999) && f.area > 0.0)
        .map(|f| (f.index, f.centroid.z))
        .collect();
    list.sort_by_key(|(i, _)| *i);
    if list.is_empty() {
        format!("`{}` has none", body.name)
    } else {
        format!(
            "`{}` can machine {}",
            body.name,
            list.iter().map(|(i, z)| format!("face {i} (z = {z:.2} mm)")).collect::<Vec<_>>().join(", ")
        )
    }
}

/// The top face of a body: the upward-facing planar face whose centre is highest.
///
/// **Ties are settled by area and then by index**, so the same part always answers the same face:
/// a surface the solid splits into coplanar patches puts several candidates at one height, and the
/// face list's own order is the mesh's business rather than ours. (Both patches are then read as
/// one area by [`plane_area`], so the choice only settles which face number the plan names.)
pub(crate) fn top_face(body: &ModelBody, cmd: &'static str) -> Result<usize> {
    let tol = (body.body.size() * 2e-3).max(1e-9);
    let faces = body.body.faces(tol)?;
    let mut best: Option<(f64, f64, usize)> = None;
    for face in faces {
        let Some(n) = face.plane_normal else { continue };
        if n.z < 0.999 || !(face.area > 0.0) {
            continue;
        }
        // A transformed body carries no construction lineage, so `face_plane` answers nothing for
        // it while `planar_face` still measures the surface exactly — see `face_geometry`.
        if body.body.face_plane(face.index).is_none() && body.body.planar_face(face.index).is_none() {
            continue;
        }
        let z = face.centroid.z;
        let betters = match best {
            None => true,
            Some((bz, barea, bindex)) => z > bz + 1e-9 || (z > bz - 1e-9 && (face.area > barea + 1e-9 || (face.area > barea - 1e-9 && face.index < bindex))),
        };
        if betters {
            best = Some((z, face.area, face.index));
        }
    }
    best.map(|(_, _, i)| i).ok_or_else(|| bad(cmd, format!("`{}` has no upward-facing flat face to machine", body.name)))
}
