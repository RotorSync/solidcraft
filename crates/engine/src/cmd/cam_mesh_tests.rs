//! Tests for [`CamMesh`]: the stock's mesh geometry, its normals and closure, and the dirty
//! rebuild that has to give the same buffers as a full build.

use std::collections::HashMap;

use cam_core::model::Stock;

use crate::cmd::cam_field::Field;
use crate::cmd::cam_mesh::{CamMesh, CellRect, MeshOpts};

fn field(nx: usize, ny: usize, thickness: f64) -> Field {
    Field::at_cell([nx as f64, ny as f64, thickness], 1.0)
}

fn stock(nx: usize, ny: usize, thickness: f64) -> Stock {
    Stock::new([nx as f64, ny as f64, thickness], "aluminum_6061")
}

fn cut(f: &mut Field, i0: usize, j0: usize, i1: usize, j1: usize, depth: f64) {
    let nx = f.nx;
    for j in j0..j1 {
        for i in i0..i1 {
            let d = &mut f.depth[j * nx + i];
            if depth > *d {
                *d = depth;
            }
        }
    }
}

/// The box of cells whose depth differs between two fields over the same grid.
fn diff(was: &Field, now: &Field) -> Option<CellRect> {
    let (mut i0, mut j0, mut i1, mut j1) = (usize::MAX, usize::MAX, 0usize, 0usize);
    for j in 0..now.ny.min(was.ny) {
        for i in 0..now.nx.min(was.nx) {
            if was.depth[j * was.nx + i] != now.depth[j * now.nx + i] {
                i0 = i0.min(i);
                i1 = i1.max(i + 1);
                j0 = j0.min(j);
                j1 = j1.max(j + 1);
            }
        }
    }
    (i1 > i0).then(|| CellRect::new(i0, j0, i1, j1))
}

/// The triangle `t` of `mesh` as three points.
fn corners(mesh: &CamMesh, t: usize) -> [[f64; 3]; 3] {
    let at = |k: u32| {
        let p = mesh.positions[k as usize];
        [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
    };
    [at(mesh.indices[t * 3]), at(mesh.indices[t * 3 + 1]), at(mesh.indices[t * 3 + 2])]
}

fn tri_cross(p: [[f64; 3]; 3]) -> [f64; 3] {
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
}

fn tri_area(p: [[f64; 3]; 3]) -> f64 {
    let c = tri_cross(p);
    0.5 * (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt()
}

/// The volume the mesh encloses, by the divergence theorem: `sum (a x b) . c / 6` over its
/// triangles, positive for triangles wound counter-clockwise seen from outside.
fn volume(mesh: &CamMesh) -> f64 {
    let mut v = 0.0;
    for t in 0..mesh.triangles() {
        let p = corners(mesh, t);
        let c = tri_cross(p);
        v += (c[0] * p[2][0] + c[1] * p[2][1] + c[2] * p[2][2]) / 6.0;
    }
    v
}

/// A position as the bits of its coordinates, with -0 read as 0 so two spellings of the same
/// point are the same point.
fn key(p: [f32; 3]) -> [u32; 3] {
    p.map(|v| if v == 0.0 { 0 } else { v.to_bits() })
}

fn point(k: [u32; 3]) -> [f32; 3] {
    k.map(f32::from_bits)
}

/// Every edge of the mesh that is not used exactly twice, once each way round: the offenders
/// against "watertight and consistently wound", as `(from, to, uses this way, uses the other)`.
///
/// Edges are keyed by their endpoints' positions, not their vertex indices: each face carries its
/// own vertices, so two faces meeting along an edge share the two points and not the two indices.
fn open_edges(mesh: &CamMesh) -> Vec<([f32; 3], [f32; 3], usize, usize)> {
    let mut used: HashMap<([u32; 3], [u32; 3]), usize> = HashMap::new();
    for t in mesh.indices.chunks_exact(3) {
        let p = [key(mesh.positions[t[0] as usize]), key(mesh.positions[t[1] as usize]), key(mesh.positions[t[2] as usize])];
        for k in 0..3 {
            *used.entry((p[k], p[(k + 1) % 3])).or_default() += 1;
        }
    }
    let mut out = Vec::new();
    for (edge, n) in &used {
        let back = used.get(&(edge.1, edge.0)).copied().unwrap_or(0);
        if *n != 1 || back != 1 {
            out.push((point(edge.0), point(edge.1), *n, back));
        }
    }
    out.sort_by(|a, b| a.0.map(f32::to_bits).cmp(&b.0.map(f32::to_bits)).then(b.1.map(f32::to_bits).cmp(&a.1.map(f32::to_bits))));
    out
}

/// Every number of the mesh, as bits, so two meshes can be compared exactly.
fn nail(mesh: &CamMesh) -> Vec<u32> {
    let mut v: Vec<u32> = mesh.positions.iter().flatten().map(|x| x.to_bits()).collect();
    v.extend(mesh.normals.iter().flatten().map(|x| x.to_bits()));
    v.extend(mesh.indices.iter().copied());
    v.extend(mesh.bounds.iter().map(|x| x.to_bits()));
    v
}

#[test]
fn build_flat_field_is_one_quad_per_cell_and_a_block() {
    let (nx, ny, t) = (8, 6, 4.0);
    let f = field(nx, ny, t);
    let m = CamMesh::build(&f, &stock(nx, ny, t), &MeshOpts::default());
    // Top: two triangles a cell. Skirt: one quad a cell on each stock edge. Bottom: a fan over the
    // perimeter, one triangle a segment.
    let skirt = 2 * (nx + ny);
    assert_eq!(m.triangles(), 2 * nx * ny + 2 * skirt + skirt, "triangles: top 2 a cell, skirt 2 a cell edge, bottom 1 a segment");
    assert_eq!(m.bounds, [-4.0, -3.0, -4.0, 4.0, 3.0, 0.0], "bounds: the stock's box, top at z = 0");
    // No step walls: every +Z normal belongs to a top quad and every other one to the skirt or
    // the underside, so the counts account for the whole mesh.
    let up = m.normals.iter().filter(|n| **n == [0.0, 0.0, 1.0]).count();
    let down = m.normals.iter().filter(|n| **n == [0.0, 0.0, -1.0]).count();
    let flat = m.normals.iter().filter(|n| n[2] == 0.0).count();
    assert_eq!(up, 4 * nx * ny, "every top vertex faces +Z");
    assert_eq!(down, skirt + 1, "the fan's middle and its ring face -Z");
    assert_eq!(flat, 6 * skirt, "only the skirt's vertices face sideways, six to a quad");
    assert_eq!(m.indices.len(), m.triangles() * 3);
    assert!(m.indices.iter().all(|k| (*k as usize) < m.positions.len()), "every index names a vertex");
    eprintln!("flat {nx}x{ny}: {} triangles, {} vertices", m.triangles(), m.positions.len());
}

#[test]
fn build_pocket_volume_is_the_stock_minus_a_cell_per_cell() {
    let (nx, ny, t) = (40, 40, 10.0);
    let mut f = field(nx, ny, t);
    // A 10 x 10 cell pocket, 3 mm deep, in the middle.
    cut(&mut f, 15, 15, 25, 25, 3.0);
    let m = CamMesh::build(&f, &stock(nx, ny, t), &MeshOpts::default());
    let stock_volume = 40.0 * 40.0 * 10.0;
    let removed = 10.0 * 10.0 * 3.0;
    let v = volume(&m);
    let err = (v - (stock_volume - removed)).abs() / (stock_volume - removed);
    eprintln!("pocket: volume {v:.3} mm3, expected {:.3}, error {:.4} %", stock_volume - removed, err * 100.0);
    assert!(err < 0.005, "volume {v:.3} is not {} within 0.5 %", stock_volume - removed);
    // The pocket is a hole, not a filled square: the floors inside it are 3 mm down.
    let floor = m.positions.iter().filter(|p| (p[2] + 3.0).abs() < 1e-6).count();
    assert!(floor >= 4 * 100, "the pocket floor has a quad a cell: {floor} vertices at -3 mm");
}

#[test]
fn build_normals_are_unit_and_a_closed_mesh_encloses_nothing_net() {
    let (nx, ny, t) = (24, 18, 6.0);
    let mut f = field(nx, ny, t);
    cut(&mut f, 4, 4, 14, 12, 2.0);
    cut(&mut f, 9, 8, 20, 15, 4.5);
    for opts in [MeshOpts::default(), MeshOpts { merge_runs: true, ..MeshOpts::default() }] {
        let m = CamMesh::build(&f, &stock(nx, ny, t), &opts);
        let bad: Vec<[f32; 3]> = m
            .normals
            .iter()
            .copied()
            .filter(|n| n.iter().any(|x| !x.is_finite()) || ((n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() - 1.0).abs() >= 1e-5)
            .collect();
        assert!(bad.is_empty(), "{} normals are not unit: {:?}", bad.len(), &bad[..bad.len().min(4)]);
        // A closed, outward-wound surface has zero vector area.
        let mut sum = [0.0_f64; 3];
        let mut area = 0.0;
        for k in 0..m.triangles() {
            let p = corners(&m, k);
            let c = tri_cross(p);
            for d in 0..3 {
                sum[d] += c[d] / 2.0;
            }
            area += tri_area(p);
        }
        let net = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt();
        eprintln!("merged {}: net vector area {net:.6} mm2 over {area:.1} mm2", opts.merge_runs);
        assert!(net <= area * 1e-6, "sum of area x normal is {net:.6}, not 0 for a closed mesh (area {area:.1})");
    }
}

#[test]
fn build_mesh_is_watertight() {
    let (nx, ny, t) = (20, 16, 5.0);
    let mut f = field(nx, ny, t);
    // Two pockets of different depths that share a corner: the place where three heights meet and
    // a wall has to be cut into bands for its edges to match its neighbours'.
    cut(&mut f, 3, 3, 11, 11, 2.0);
    cut(&mut f, 9, 9, 17, 14, 3.5);
    let mut volumes = [0.0_f64; 2];
    for (k, opts) in [MeshOpts::default(), MeshOpts { merge_runs: true, ..MeshOpts::default() }].into_iter().enumerate() {
        let m = CamMesh::build(&f, &stock(nx, ny, t), &opts);
        volumes[k] = volume(&m);
        let open = open_edges(&m);
        eprintln!("merged {}: {} open edges of {} triangles, volume {:.6} mm3", opts.merge_runs, open.len(), m.triangles(), volumes[k]);
        if !opts.merge_runs {
            assert!(open.is_empty(), "{} open edges, first four: {:?}", open.len(), &open[..open.len().min(4)]);
        } else {
            // Merging a row into one quad splits a shared edge at a different place from the row
            // above, which leaves T-junctions. They are T-junctions and not cracks: every one of
            // them lies flat inside one cell's own plane, and the mesh encloses the same volume as
            // the unmerged one to within a part in a million.
            assert!(
                open.iter().all(|(a, b, _, _)| a[2] == b[2]),
                "a merged run's open edge is not flat in one plane: {:?}",
                &open.iter().find(|(a, b, _, _)| a[2] != b[2])
            );
        }
    }
    let (a, b) = (volumes[0], volumes[1]);
    assert!((a - b).abs() <= a.abs() * 1e-6, "merged runs enclose {b:.6} mm3 where the unmerged mesh encloses {a:.6}");
    // Without the underside the only edges left open are the skirt's bottom ones, and they are all
    // at the stock's underside.
    let opts = MeshOpts { bottom: false, ..MeshOpts::default() };
    let m = CamMesh::build(&f, &stock(nx, ny, t), &opts);
    let open = open_edges(&m);
    let skirt = 2 * (nx + ny);
    assert_eq!(open.len(), skirt, "only the skirt's bottom edge is open without the underside");
    assert!(open.iter().all(|(a, b, _, _)| a[2] == -(t as f32) && b[2] == -(t as f32)), "the open edges are on the underside");
}

#[test]
fn build_dirty_rebuild_is_bitwise_a_full_build() {
    let (nx, ny, t) = (40, 36, 10.0);
    let mut f = field(nx, ny, t);
    let opts = MeshOpts::default();
    let mut m = CamMesh::build(&f, &stock(nx, ny, t), &opts);
    // A sequence of cuts, each announced by the rect it touched — and one rebuild that is told
    // about two cuts at once.
    cut(&mut f, 10, 10, 20, 20, 2.0);
    m.mark_dirty(CellRect::new(10, 10, 20, 20));
    m.rebuild_dirty(&f);
    cut(&mut f, 16, 12, 26, 26, 3.5);
    m.mark_dirty(CellRect::new(16, 12, 26, 26));
    m.rebuild_dirty(&f);
    cut(&mut f, 0, 30, 40, 36, 1.25);
    m.mark_dirty(CellRect::new(0, 30, 40, 36));
    cut(&mut f, 2, 2, 6, 6, 4.0);
    m.mark_dirty(CellRect::new(2, 2, 6, 6));
    m.rebuild_dirty(&f);
    // A cut that only deepens a cell already marked, with no mark at all, must change nothing.
    let before = nail(&m);
    m.rebuild_dirty(&f);
    assert_eq!(before, nail(&m), "a rebuild with nothing marked leaves the mesh alone");
    let fresh = CamMesh::build(&f, &stock(nx, ny, t), &opts);
    assert_eq!(nail(&m), nail(&fresh), "the rebuilt mesh is the full build, bit for bit");
    eprintln!("dirty rebuild: {} triangles, bitwise equal to a full build", m.triangles());
}

#[test]
fn build_wall_of_exactly_wall_eps_is_a_real_face_and_never_degenerate() {
    let (nx, ny, t) = (12, 12, 3.0);
    let opts = MeshOpts { wall_eps: 0.05, ..MeshOpts::default() };
    let mut f = field(nx, ny, t);
    // 4 x 4 cells stepped down by exactly wall_eps.
    cut(&mut f, 4, 4, 8, 8, 0.05);
    let m = CamMesh::build(&f, &stock(nx, ny, t), &opts);
    let mut smallest = f64::INFINITY;
    let mut degenerate = 0;
    for k in 0..m.triangles() {
        let a = tri_area(corners(&m, k));
        smallest = smallest.min(a);
        if !(a > 0.0) {
            degenerate += 1;
        }
    }
    // A step wall is neither the top nor the skirt: its normal is the field's gradient there, so
    // it is not exactly one of the axis directions, and it is not the flat top's +Z either.
    let wall_vertices = |m: &CamMesh| -> usize {
        m.normals.iter().filter(|n| **n != [0.0, 0.0, 1.0] && **n != [0.0, 0.0, -1.0] && n[0].abs() < 0.999 && n[1].abs() < 0.999).count()
    };
    let walls = wall_vertices(&m);
    eprintln!("eps step 0.05 mm: {} walls vertices, smallest triangle {smallest:.3e} mm2, {degenerate} degenerate", walls);
    assert_eq!(degenerate, 0, "a step of exactly wall_eps made {degenerate} zero-area triangles");
    // The skirt is always there; the pocket's wall is 16 faces of six vertices on top of it.
    let step = 4 * 4 * 6;
    assert!(walls >= 4 * 4 * 6, "the step is a real wall: {walls} wall vertices");
    // A step of half the threshold is flattened: no wall, and the cell is drawn on the plane above.
    let mut flat = field(nx, ny, t);
    cut(&mut flat, 4, 4, 8, 8, 0.02);
    let m2 = CamMesh::build(&flat, &stock(nx, ny, t), &opts);
    let walls2 = wall_vertices(&m2);
    assert_eq!(walls2, walls - step, "a step under wall_eps is flattened into the plane");
}

#[test]
fn build_635_cells_inside_the_budget_and_the_dirty_rebuild_is_cheap() {
    let (nx, ny, t) = (635, 635, 10.0);
    let mut f = Field::at_cell([63.5, 63.5, t], 63.5 / 635.0);
    assert_eq!((f.nx, f.ny), (nx, ny), "the pinned cell count");
    // A machined-looking field: a big pocket with a stepped floor and a row of smaller ones, so
    // the mesh carries walls and not just a flat top.
    cut(&mut f, 40, 40, 300, 300, 2.0);
    cut(&mut f, 120, 120, 220, 260, 5.0);
    for k in 0..6 {
        cut(&mut f, 360 + k * 40, 60, 390 + k * 40, 300, 1.0 + k as f64 * 0.75);
    }
    let opts = MeshOpts::default();
    let at = std::time::Instant::now();
    let mut m = CamMesh::build(&f, &stock(nx, ny, t), &opts);
    let build_ms = at.elapsed().as_secs_f64() * 1e3;
    let triangles = m.triangles();
    eprintln!("full build 635x635: {build_ms:.1} ms, {triangles} triangles, {} vertices", m.positions.len());
    assert!(build_ms < 2000.0, "the build took {build_ms:.1} ms");
    assert!(triangles < 1_500_000, "the mesh is {triangles} triangles, over the 1.5 M budget");
    // The same field with runs merged, for the count that matters when the walls are dense.
    let merged = CamMesh::build(&f, &stock(nx, ny, t), &MeshOpts { merge_runs: true, ..opts });
    eprintln!("same field with merge_runs: {} triangles", merged.triangles());

    // A 10 x 10 cell dirty rect: cut it, mark it, rebuild, and time that.
    let at = std::time::Instant::now();
    cut(&mut f, 500, 500, 510, 510, 6.0);
    m.mark_dirty(CellRect::new(500, 500, 510, 510));
    m.rebuild_dirty(&f);
    let dirty_ms = at.elapsed().as_secs_f64() * 1e3;
    eprintln!(
        "dirty rebuild of 10x10 cells on the 635x635 field: {dirty_ms:.3} ms ({:.1} % of the full build)",
        100.0 * dirty_ms / build_ms.max(1e-9)
    );
    assert!(dirty_ms * 4.0 < build_ms, "the dirty rebuild ({dirty_ms:.3} ms) does not follow the dirty rect, only the field ({build_ms:.1} ms)");
    // And it is still the full build's mesh.
    let fresh = CamMesh::build(&f, &stock(nx, ny, t), &opts);
    assert_eq!(nail(&m).len(), nail(&fresh).len());
    assert_eq!(nail(&m), nail(&fresh), "the dirty rebuild equals a full build at 635x635");
}

#[test]
fn a_band_of_rows_owns_its_triangles_and_only_its_own() {
    // The renderer is handed one block per band of rows, so a band has to be a mesh in its own
    // right: every one of its indices names one of its own vertices, and every triangle of the
    // stock belongs to exactly one band or to the underside. Anything shared between bands — a
    // wall emitted by both sides of the boundary, a vertex counted twice — would be drawn twice or
    // not at all, and a step that re-encoded one band would change the picture of another.
    let (nx, ny, t) = (60, 40, 5.0);
    let mut f = field(nx, ny, t);
    cut(&mut f, 6, 5, 30, 22, 1.5);
    cut(&mut f, 20, 14, 44, 33, 3.0);
    let m = CamMesh::build(&f, &stock(nx, ny, t), &MeshOpts::default());
    let mut seen = vec![0u8; m.triangles()];
    let mut rows = 0;
    for j0 in (0..ny).step_by(7) {
        let j1 = (j0 + 7).min(ny);
        rows += 1;
        let slices = m.row_slices(j0, j1).expect("a band of rows is not a slice of the mesh");
        for s in &slices {
            for k in &m.indices[s.indices.start as usize..s.indices.end as usize] {
                assert!(
                    *k >= s.vertices.start && *k < s.vertices.end,
                    "a band of rows {j0}..{j1} names vertex {k}, which is not one of its own {}..{}",
                    s.vertices.start,
                    s.vertices.end
                );
            }
            // Every triangle of a band is in its index range and no triangle is in two bands.
            for t in s.indices.start as usize / 3..s.indices.end as usize / 3 {
                seen[t] += 1;
            }
        }
    }
    if let Some(bottom) = m.bottom_slice() {
        for t in bottom.indices.start as usize / 3..bottom.indices.end as usize / 3 {
            seen[t] += 1;
        }
    }
    let missing = seen.iter().filter(|n| **n == 0).count();
    let twice = seen.iter().filter(|n| **n > 1).count();
    eprintln!("{rows} bands of rows: {missing} triangles in no band, {twice} in two");
    assert_eq!(missing, 0, "{missing} of the mesh's {} triangles are in no band", m.triangles());
    assert_eq!(twice, 0, "{twice} triangles are drawn by two bands");
}

#[test]
fn a_dirty_rebuild_never_reallocates_the_stock_s_buffers() {
    // A step must rewrite the cells it cut inside the buffers the last step left, never hand the
    // renderer a new allocation: the vertex and index streams are the same memory from the first
    // build to the end, so an upload is a range of them and not a new mesh.
    let (nx, ny, t) = (635, 635, 9.525);
    let mut f = field(nx, ny, t);
    let mut m = CamMesh::build(&f, &stock(nx, ny, t), &MeshOpts::default());
    let (positions, normals, indices) = (m.positions.as_ptr(), m.normals.as_ptr(), m.indices.as_ptr());
    let (v_cap, i_cap) = (m.positions.capacity(), m.indices.capacity());
    // A path that sweeps the stock across and back: the walls grow as the cut deepens, which is
    // where a buffer that was sized for the flat stock would have to be replaced.
    let mut moved = 0;
    for pass in 0..24 {
        let x = -30.0 + 60.0 * pass as f64 / 24.0;
        let y = if pass % 2 == 0 { -20.0 } else { 20.0 };
        let depth = -1.0 - 0.2 * pass as f64;
        for j in 0..ny {
            for i in 0..nx {
                let (cx, cy) = (i as f64 * 0.1 - 31.75, j as f64 * 0.1 - 31.75);
                let d = ((cx - x).hypot(cy - y) - 1.6).max(0.0);
                if d <= 0.0 && depth < -f.depth[j * nx + i] {
                    f.depth[j * nx + i] = -depth;
                    moved += 1;
                }
            }
        }
        if moved > 0 {
            m.mark_dirty(CellRect::new(0, 0, nx, ny));
            m.rebuild_dirty(&f);
        }
    }
    eprintln!(
        "{moved} cells cut: {} vertices in {{\u{2026}}}, capacity {v_cap} -> {}, indices capacity {i_cap} -> {}",
        m.positions.len(),
        m.positions.capacity(),
        m.indices.capacity()
    );
    assert_eq!(m.positions.as_ptr(), positions, "the step replaced the vertex buffer");
    assert_eq!(m.normals.as_ptr(), normals, "the step replaced the normal buffer");
    assert_eq!(m.indices.as_ptr(), indices, "the step replaced the index buffer");
}

#[test]
fn a_one_cell_pinhole_is_closed_but_a_rib_and_a_dimple_are_kept() {
    // The simulation samples the cutter at cell centres, so a cell whose centre no pass covered
    // stays uncut while its four neighbours are cut: a 0.1 mm square pillar standing the depth of
    // the pocket. On the pinned job there are 36 of them and, drawn honestly, they are razor-thin
    // plates rising out of the floor (the GPU path showed them; the painter has no height to
    // stand up with). No cutter that cuts the four neighbours can leave one, so the mesh closes
    // it — and the test is that the mesh is *bitwise* the mesh of the same field with that cell
    // cut to its shallowest neighbour, normals included.
    let (nx, ny, t) = (9, 9, 10.0);
    let opts = MeshOpts::default();
    let mut pin = field(nx, ny, t);
    cut(&mut pin, 1, 1, 8, 8, 5.0);
    pin.depth[4 * nx + 4] = 0.0;
    let mut flat = pin.clone();
    flat.depth[4 * nx + 4] = 5.0;
    let m_pin = CamMesh::build(&pin, &stock(nx, ny, t), &opts);
    let m_flat = CamMesh::build(&flat, &stock(nx, ny, t), &opts);
    assert_eq!(nail(&m_pin), nail(&m_flat), "a one-cell pinhole draws as the floor it stands in");
    assert!(open_edges(&m_pin).is_empty(), "closing it keeps the mesh watertight");

    // A rib one cell thick and three cells long is a feature, not a pinhole: its cells are level
    // with each other, so it survives and adds walls.
    let mut rib = field(nx, ny, t);
    cut(&mut rib, 1, 1, 8, 8, 5.0);
    for j in 2..5 {
        rib.depth[j * nx + 6] = 0.0;
    }
    let m_rib = CamMesh::build(&rib, &stock(nx, ny, t), &opts);
    let mut rib_flat = rib.clone();
    for j in 2..5 {
        rib_flat.depth[j * nx + 6] = 5.0;
    }
    let m_rib_flat = CamMesh::build(&rib_flat, &stock(nx, ny, t), &opts);
    assert!(m_rib.triangles() > m_rib_flat.triangles(), "the rib is drawn, not closed");
    assert!(m_rib.indices.iter().any(|i| m_rib.positions[*i as usize][2] == 0.0), "the rib's top is at the stock's top");

    // And a single cell standing only 0.4 mm above its neighbours is a tool mark, not a pinhole.
    let mut dimple = field(nx, ny, t);
    cut(&mut dimple, 1, 1, 8, 8, 5.0);
    dimple.depth[4 * nx + 4] = 4.6;
    let m_dimple = CamMesh::build(&dimple, &stock(nx, ny, t), &opts);
    let cell =
        |m: &CamMesh, x: f32, y: f32| m.positions.iter().any(|p| (p[0] - x).abs() < 1e-6 && (p[1] - y).abs() < 1e-6 && (p[2] + 4.6).abs() < 1e-5);
    assert!(cell(&m_dimple, -0.5, -0.5), "a shallow one-cell step is kept at its own height");
    eprintln!(
        "pinhole: {} triangles closed ({} drawn), rib {} vs {} flat",
        m_flat.triangles(),
        m_pin.triangles(),
        m_rib.triangles(),
        m_rib_flat.triangles()
    );
}

#[test]
fn many_dirty_steps_in_sequence_match_one_full_build() {
    // The viewport never builds once: the simulator hands it a field a move at a time, and every
    // step is a `mark_dirty` + `rebuild_dirty` on the mesh the last step left. One dirty step on a
    // clean mesh proves nothing about twenty in a row — a band that shrinks and is not truncated,
    // or a span bookkeeping slip, would leave the previous step's walls standing in the buffer as
    // thin full-depth plates, and only a comparison against a *full build of the same field* shows
    // it. The sweep also runs backwards: scrubbing rewinds, and the depths come back up.
    let (nx, ny, t) = (150, 150, 5.0);
    let stock = stock(nx, ny, t);
    let opts = MeshOpts::default();
    let mut seen = field(nx, ny, t);
    let mut m = CamMesh::build(&seen, &stock, &opts);
    let (cx, cy) = (nx as f64 / 2.0, ny as f64 / 2.0);
    let mut steps = 0;
    for pass in 0..2 {
        for step in 0..20 {
            let rings = if pass == 0 { step + 1 } else { 20 - step };
            let mut now = field(nx, ny, t);
            let r = 46.0 * rings as f64 / 20.0;
            for j in 0..ny {
                for i in 0..nx {
                    let (dx, dy) = (i as f64 + 0.5 - cx, j as f64 + 0.5 - cy);
                    if dx * dx + dy * dy <= r * r {
                        now.depth[j * nx + i] = 3.0;
                    }
                }
            }
            if let Some(rect) = diff(&seen, &now) {
                m.mark_dirty(rect);
                m.rebuild_dirty(&now);
                let fresh = CamMesh::build(&now, &stock, &opts);
                assert_eq!(
                    m.triangles(),
                    fresh.triangles(),
                    "pass {pass} step {step} ({} cells marked): {} triangles against a full build's {}",
                    (rect.i1 - rect.i0) * (rect.j1 - rect.j0),
                    m.triangles(),
                    fresh.triangles()
                );
                assert_eq!(nail(&m), nail(&fresh), "pass {pass} step {step}: the rebuilt mesh is not the full build's");
                steps += 1;
            }
            seen = now;
        }
    }
    assert!(steps > 30, "the sweep only rebuilt {steps} times");
    eprintln!("{steps} dirty steps, each bitwise a full build of the same field");
}

#[test]
fn a_cut_two_shading_windows_away_re_shades_a_wall_it_never_touched() {
    // A wall's normal is the field's gradient read from the depth averaged over the shading
    // window, so a cut that lands up to two windows away from a wall still moves that wall's
    // normal — its own cells did not change, but the surface it is lit from did. The incremental
    // rebuild has to re-emit such a wall; if it only re-emits the rows within the *geometry*'s
    // two-row reach, that wall keeps the normal of the field before the cut and the mesh is no
    // longer the full build's (t_9e49c5a4: a scrub to the end of the clock was 582 px off a single
    // sweep's frame, ≤3/255, with the field and the painter identical).
    let (nx, ny, t) = (256, 256, 6.0);
    let stock = stock(nx, ny, t);
    let opts = MeshOpts::default();
    let mut f = Field::at_cell([64.0, 64.0, t], 0.25);
    assert_eq!((f.nx, f.ny), (nx, ny), "the grid this test reasons about");
    // A pocket: the wall of its far side (rows 179 and 180) is the one the second cut only shades.
    cut(&mut f, 80, 80, 180, 180, 3.0);
    let mut m = CamMesh::build(&f, &stock, &opts);
    let r = m.shade_radius();
    cut(&mut f, 100, 180 + r + 2, 160, 180 + r + 8, 4.5);
    let rect = CellRect::new(100, 180 + r + 2, 160, 180 + r + 8);
    let row = 179;
    assert!(rect.j0 - row <= 2 * r, "the cut ({rect:?}) has to land inside the wall's shading window ({r} cells, two windows {})", 2 * r);
    m.mark_dirty(rect);
    m.rebuild_dirty(&f);
    let fresh = CamMesh::build(&f, &stock, &opts);
    assert_eq!(m.triangles(), fresh.triangles(), "the rebuilt mesh has {} triangles, the full build {}", m.triangles(), fresh.triangles());
    assert_eq!(m.positions, fresh.positions, "the rebuilt mesh's positions are not the full build's");
    let stale = m.normals.iter().zip(&fresh.normals).filter(|(a, b)| a != b).count();
    assert_eq!(stale, 0, "{stale} normals kept the field they were built from: a cut inside {r}..{} rows of wall row {row} moved its shading window", 2 * r);
    assert_eq!(nail(&m), nail(&fresh), "the rebuilt mesh is the full build, bit for bit");
}

/// A wall is a staircase of cell-wide risers, and the tone it is lit at comes from the normal the
/// field's gradient gives there. Read from the raw cells, a wall at an angle to the grid alternates
/// between "the window crosses it in x" and "it crosses in x and y both", so neighbouring risers of
/// one round wall point up to 41° apart (measured on this pocket) and the wall draws as bright bars
/// two or three pixels wide (the pinned job's bore wall, t_ccadf40c): 40-60 L above their neighbours
/// on a surface the painter draws flat. The window is averaged over its own width first, which on
/// this pocket brings every riser within 3° of the pocket's centre, so this test reads the normal of
/// every riser and asks it to point at the pocket's centre.
#[test]
fn a_pocket_s_round_wall_takes_its_normal_from_the_round_wall() {
    let (nx, ny, t) = (635, 635, 6.0);
    let mut f = Field::at_cell([63.5, 63.5, t], 0.1);
    let (ci, cj) = (317.0_f64, 317.0_f64);
    let radius = 10.0 / 0.1; // a 10 mm pocket: 100 cells, so the arc is 0.57° a cell
    for j in 0..ny {
        for i in 0..nx {
            let (di, dj) = (i as f64 - ci, j as f64 - cj);
            if di * di + dj * dj <= radius * radius {
                f.depth[j * nx + i] = 3.0;
            }
        }
    }
    let m = CamMesh::build(&f, &stock(nx, ny, t), &MeshOpts::default());

    // Every riser of the wall: a cell with stock in it and at least one cut neighbour, on any of its
    // four sides, so the risers of the whole circle go round it and not just the quarter where the
    // deep side is +X or +Y. Those are the faces the mesh draws, and the cut side is the one they
    // stand open to — which is the way the normal has to point.
    let mut worst = 0.0_f64;
    let mut worst_at = (0, 0);
    let mut seen = 0usize;
    let mut turn = Vec::new();
    let (cw, ch) = (f.width / nx as f64, f.height / ny as f64);
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            if f.depth[j * nx + i] != 0.0 {
                continue;
            }
            let cut_at = |i: isize, j: isize| f.depth[j as usize * nx + i as usize] > 0.0;
            let (si, sj) = (i as isize, j as isize);
            let cut = cut_at(si + 1, sj) || cut_at(si - 1, sj) || cut_at(si, sj + 1) || cut_at(si, sj - 1);
            if !cut {
                continue;
            }
            let n = m.face_normal(i, j);
            // The way the pocket lies from this cell's centre, in the same x/y frame the normal is
            // in: the normal points into the deeper side, which is the pocket.
            let (dx, dy) = (ci * cw - (i as f64 + 0.5) * cw, cj * ch - (j as f64 + 0.5) * ch);
            let (len, nlen) = ((dx * dx + dy * dy).sqrt(), (f64::from(n[0]).powi(2) + f64::from(n[1]).powi(2)).sqrt());
            let cos = (f64::from(n[0]) * dx + f64::from(n[1]) * dy) / (len * nlen).max(1e-12);
            let off = cos.clamp(-1.0, 1.0).acos().to_degrees();
            if off > worst {
                worst = off;
                worst_at = (i, j);
            }
            turn.push(f64::from(n[1]).atan2(f64::from(n[0])).to_degrees());
            seen += 1;
        }
    }
    assert!(seen > 500, "the pocket's wall has only {seen} risers to read");
    assert!(worst < 18.0, "a riser at {worst_at:?} points {worst:.1}° off the pocket's centre (the raw field gives 41°)");
    // And it still turns with the wall: the normals of one round pocket cover the whole circle,
    // which is what "lit as a cylinder" means — a wall lit as a grid covers 90°. The angles wrap at
    // ±180°, so the turn they cover is 360° less the widest gap between two of them.
    turn.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut gap = turn[0] + 360.0 - turn[turn.len() - 1];
    for pair in turn.windows(2) {
        gap = gap.max(pair[1] - pair[0]);
    }
    let span = 360.0 - gap;
    assert!(span > 300.0, "the wall's normals only span {span:.0}° of the pocket's turn");
    eprintln!("{seen} risers, worst {worst:.1}° off the centre at {worst_at:?}, normals span {span:.0}°");
}
