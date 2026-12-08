//! Tests for the GPU path's camera.
//!
//! The geometry the GPU draws and the overlays this file paints have to agree about where the
//! part is, to the pixel: a pocket whose walls are drawn by a depth buffer and whose rim is drawn
//! by hand is only one object if both go through one projection. `GpuCam` is that projection —
//! `View3`'s own screen mapping carried into clip space — and these tests pin the two together,
//! and pin the depth ordering the buffer will apply to the stock.

use super::*;

/// The stock the pinned job cuts: 63.5 mm square, 9.525 mm thick.
const SIZE: [f64; 3] = [63.5, 63.5, 9.525];

fn orbit(yaw_deg: f32, pitch_deg: f32) -> Orbit {
    Orbit { yaw: yaw_deg.to_radians(), pitch: pitch_deg.to_radians(), zoom: 1.0, pan: Vec2::ZERO }
}

/// Where the clip-space matrix puts a point, as the screen position and the depth the buffer
/// will hold. `Mat4` is column-major — `vp[input][output]` — and an orthographic projection has
/// w = 1 everywhere.
fn project(vp: [[f32; 4]; 4], p: [f64; 3], r: Rect) -> (f32, f32, f32) {
    let v = [p[0] as f32, p[1] as f32, p[2] as f32];
    let clip: Vec<f32> = (0..4).map(|out| (0..3).map(|i| vp[i][out] * v[i]).sum::<f32>() + vp[3][out]).collect();
    let x = r.left() + (clip[0] + 1.0) * 0.5 * r.width();
    let y = r.top() + (1.0 - clip[1]) * 0.5 * r.height();
    (x, y, clip[2])
}

/// The angles the workspace itself uses: the default three-quarter view, the Top button, the
/// shallowest pitch the drag allows, and two odd ones no button produces.
const ANGLES: [(f32, f32); 5] = [(45.0, 30.0), (0.0, 90.0), (0.0, 5.16), (137.0, 61.0), (-22.0, 12.0)];

/// Points on the stock: its top centre, a top corner, a floor corner, and a pocket floor.
const POINTS: [[f64; 3]; 4] = [[0.0, 0.0, 0.0], [31.75, 31.75, 0.0], [-31.75, 20.0, -9.525], [10.0, -31.75, -3.0]];

#[test]
fn the_gpu_camera_lands_on_the_painters_own_pixels() {
    let r = Rect::from_min_size(pos2(20.0, 40.0), vec2(900.0, 620.0));
    for (yaw, pitch) in ANGLES {
        let cam = GpuCam::fit(SIZE, r, orbit(yaw, pitch));
        let vp = cam.view_proj();
        for p in POINTS {
            let want = cam.view.at(p[0], p[1], p[2]);
            let (x, y, z) = project(vp, p, r);
            assert!((x - want.x).abs() < 0.01, "yaw {yaw} pitch {pitch} {p:?}: gpu x {x} vs painter x {}", want.x);
            assert!((y - want.y).abs() < 0.01, "yaw {yaw} pitch {pitch} {p:?}: gpu y {y} vs painter y {}", want.y);
            assert!((0.0..=1.0).contains(&z), "yaw {yaw} pitch {pitch} {p:?}: depth {z} is outside the buffer");
        }
    }
}

#[test]
fn nearer_geometry_gets_the_smaller_depth() {
    // The depth test is `LessEqual`, so what is nearer must be smaller. The painter's `nearness`
    // is the same ordering measured the other way round (bigger is nearer), and the two must
    // never disagree — that disagreement is what "the part looks inside out" was.
    let r = Rect::from_min_size(pos2(20.0, 40.0), vec2(900.0, 620.0));
    for (yaw, pitch) in ANGLES {
        let cam = GpuCam::fit(SIZE, r, orbit(yaw, pitch));
        let vp = cam.view_proj();
        let mut seen: Vec<(f32, f32, [f64; 3])> = Vec::new();
        for (x, y) in [(0.0, 0.0), (31.75, 31.75), (-31.75, 31.75), (20.0, -10.0)] {
            for z in [0.0, -4.0, -9.525] {
                seen.push((cam.view.nearness(x, y, z), project(vp, [x, y, z], r).2, [x, y, z]));
            }
        }
        for (na, da, pa) in &seen {
            for (nb, db, pb) in &seen {
                if *na > *nb + 1e-3 && !(da < db) {
                    assert!(false, "yaw {yaw} pitch {pitch}: {pa:?} is nearer ({na}) than {pb:?} ({nb}) but its depth {da} is not smaller than {db}");
                }
            }
        }
    }
}

#[test]
fn the_stock_is_drawn_the_way_up_the_painter_draws_it() {
    // The GPU path must not flip the picture: the stock's top has to be above its underside on
    // the screen at every camera the workspace offers, exactly as the painter draws it.
    let r = Rect::from_min_size(pos2(20.0, 40.0), vec2(900.0, 620.0));
    for (yaw, pitch) in ANGLES {
        let cam = GpuCam::fit(SIZE, r, orbit(yaw, pitch));
        let vp = cam.view_proj();
        // The near-bottom corner of the block, on the top face and on the underside.
        let (_, top, _) = project(vp, [0.0, 31.75, 0.0], r);
        let (_, bottom, _) = project(vp, [0.0, 31.75, -9.525], r);
        if (pitch - 90.0).abs() < 0.5 {
            // A top view looks straight down the stock's own thickness: the two faces land on
            // the same pixel, which is what the painter draws too.
            assert!((top - bottom).abs() < 0.01, "yaw {yaw} pitch {pitch}: a top view separates the faces by {} px", top - bottom);
        } else {
            assert!(top < bottom, "yaw {yaw} pitch {pitch}: the underside is drawn above the top face ({top} vs {bottom})");
            // And the eye is above the stock's top plane, which is what makes that the near face.
            assert!(cam.back()[2] > 0.0, "yaw {yaw} pitch {pitch}: the eye direction {} looks from below", cam.back()[2]);
        }
    }
}

#[test]
fn a_step_re_encodes_only_the_bands_of_stock_it_cut() {
    // The renderer caches a block's buffers by key, so what a step uploads is the bands whose key
    // moved. One patch of a few dozen cells has to move one or two bands and a few hundred
    // kilobytes, not the whole stock: that is the difference between a scrub step costing a frame
    // and costing three.
    let size = [200.0, 200.0, 10.0];
    let mut field = Field::at_cell(size, 1.0);
    let mesh = mesh_for(&field, size, &MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() });
    let (nx, ny) = (mesh.cells()[0], mesh.cells()[1]);
    let mut bands = StockBands::of(nx, ny);
    let (first, all) = bands.update(&mesh, Dirty::All);
    let stock_bytes = bands.bytes;
    assert_eq!(first, bands.len() + 1, "the first build encodes every band and the underside");
    assert!(all > 100_000 && stock_bytes == all, "the whole stock is {stock_bytes} bytes of vertices");
    eprintln!("{} bands, {all} bytes encoded for the whole stock", bands.len());

    // Nothing cut: nothing re-encoded, and every block keeps the key it had.
    let keys: Vec<u64> = bands.blocks().iter().map(|b| b.key).collect();
    let (none, bytes) = bands.update(&mesh, Dirty::Nothing);
    assert_eq!((none, bytes), (0, 0), "a step that cut nothing re-encoded {none} bands");
    let again: Vec<u64> = bands.blocks().iter().map(|b| b.key).collect();
    assert_eq!(keys, again, "a step with no change moved a band's key");

    // A ten by ten cell patch in the middle, which is what a frame of the pinned job's playback
    // cuts: one band of rows and the one either side of it (a wall's normal is read over a window),
    // and a few per cent of the stock's bytes.
    for j in ny / 2..ny / 2 + 10 {
        for i in nx / 2..nx / 2 + 10 {
            field.depth[j * nx + i] = 2.0;
        }
    }
    let mesh = mesh_for(&field, size, &MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() });
    let (encoded, bytes) = bands.update(&mesh, Dirty::Cells(CellRect::new(nx / 2, ny / 2, nx / 2 + 10, ny / 2 + 10)));
    eprintln!("a ten by ten cell patch: {encoded} bands, {bytes} of {} bytes re-encoded", bands.bytes);
    assert!(encoded >= 1, "a cut patch re-encoded no band");
    assert!(encoded <= 5, "a ten by ten cell patch re-encoded {encoded} of {} bands", bands.len());
    assert!(bytes * 10 < stock_bytes, "{bytes} bytes for a ten by ten patch against the stock's {stock_bytes}");
    // And the blocks are still the mesh: every band's triangles add up to the stock's own count.
    let triangles: usize = bands.blocks().iter().map(|b| b.bytes.vertices.len() / (TRI_SIZE * 3)).sum();
    assert_eq!(triangles, mesh.triangles(), "the bands hold {triangles} triangles against the mesh's {}", mesh.triangles());
}

#[test]
fn an_uncut_stock_is_a_closed_block_of_a_few_dozen_triangles() {
    // The frames before the simulator has cut anything draw this mesh, so it must exist, be
    // small, and be a block (a top, a skirt and an underside) rather than nothing at all. It is
    // built from a two-cell field on purpose: an uncut stock is one flat plane, and the field's
    // own tenth-of-a-millimetre grid would be 806 450 triangles for a surface with no detail.
    let coarse = Field::at_cell(SIZE, SIZE[0]);
    let mesh = mesh_for(&coarse, SIZE, &MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() });
    assert!(mesh.triangles() >= 8, "the flat stock has no surface: {} triangles", mesh.triangles());
    assert!(mesh.triangles() < 1_000, "the flat stock is {} triangles", mesh.triangles());
    assert!((mesh.bounds[5] - 0.0).abs() < 1e-6, "the stock's top is not at z = 0: {:?}", mesh.bounds);
    assert!((mesh.bounds[2] + SIZE[2] as f32).abs() < 1e-3, "the stock's underside is not at z = -{}: {:?}", SIZE[2], mesh.bounds);
}

#[test]
fn the_stocks_material_darkens_below_its_top_face() {
    // A horizontal floor at z = -6.35 has the same normal as the top face at z = 0, so the light
    // alone gives them the same value: on the pinned job the pocket floor and the stock top both
    // measured 162,161,154 and a wide floor read as the top plane continuing (t_733bebab). The
    // material carries the depth term instead, and the block the worker encodes has to carry it
    // into the palette the viewport hands the renderer, entry for entry.
    let size = [20.0, 20.0, 10.0];
    let mesh = pocketed_mesh(size, 1.0, 6.0);
    let under = mesh.bounds[2];
    assert!((under + 10.0).abs() < 1e-3, "the block's underside is at {under}, not -10");

    let (block, _) = stock_scene(&mesh, 1);
    let mut entries = std::collections::BTreeSet::new();
    for v in block.bytes.vertices.chunks_exact(TRI_SIZE) {
        let p = [0, 1, 2].map(|k| f32::from_le_bytes(v[k * 4..k * 4 + 4].try_into().unwrap()));
        let n = [0, 1, 2].map(|k| f32::from_le_bytes(v[12 + k * 4..16 + k * 4].try_into().unwrap()));
        let tint = u32::from_le_bytes([v[24], v[25], v[26], v[27]]);
        let face = stock_face_of(p, n, mesh.bounds, rim_drawn(&mesh));
        assert_eq!(tint, stock_tint(p, face, under).0, "a vertex at {p:?}, {n:?} carries palette entry {tint}");
        entries.insert(tint);
    }
    assert!(entries.contains(&0), "no vertex keeps the top face's own entry: {entries:?}");
    assert!(entries.iter().any(|t| *t > 100), "nothing is down the ramp: {entries:?}");

    let page = cam_page(Color32::from_rgb(46, 52, 64));
    let palette = stock_palette(page);
    let face = stock_face(page);
    assert_eq!(palette.get(STOCK_TINT), Some(face.to_array()), "entry 0 is not the top face's tone");
    let deep = palette.get(PaletteIndex((STOCK_DEPTH_STEPS - 1) as u32)).expect("the ramp's last entry");
    let want = (f32::from(face.r()) * STOCK_FLOOR).round() as u8;
    assert!((i32::from(deep[0]) - i32::from(want)).abs() <= 1, "the ramp ends at {deep:?}, want about {want}");
    // A floor six tenths of the way down keeps about three quarters of the top face's tone: 25 %
    // below it, which is the value the t_733bebab card asks the annulus floor to read at.
    let floor = palette.get(stock_tint([0.0, 0.0, -6.0], StockFace::Depth, under)).expect("a floor's entry");
    let ratio = f32::from(floor[0]) / f32::from(face.r());
    assert!(0.70 < ratio && ratio < 0.80, "a floor at z = -6 keeps {ratio} of the top face's tone");
}

/// A stock of `size` cut with a square pocket `depth` deep in its middle, at `cell` mm.
fn pocketed_mesh(size: [f64; 3], cell: f64, depth: f64) -> CamMesh {
    let mut field = Field::at_cell(size, cell);
    let (nx, ny) = (field.nx, field.ny);
    for j in ny / 2..ny / 2 + 4 {
        for i in nx / 2..nx / 2 + 4 {
            field.depth[j * nx + i] = depth;
        }
    }
    mesh_for(&field, size, &MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() })
}

#[test]
fn a_vertical_face_keeps_its_own_shallower_ramp() {
    // The depth ramp is the floor's term. On the block's sides it was a bed shadow that pulled
    // them into the page (t_157dfd1a): a side at z = -6 came back at 0.77 of the face on the
    // floor's ramp instead of the ~0.87 the side's own ramp gives it. A cut wall keeps the depth
    // ramp, because a wall does have a floor to shade into.
    let under = -10.0_f32;
    let page = cam_page(Color32::from_rgb(46, 52, 64));
    let palette = stock_palette(page);
    let face = stock_face(page);
    let b = [0.0, 0.0, -10.0, 20.0, 20.0, 0.0];
    let (cx, cy) = ((b[0] + b[3]) / 2.0, (b[1] + b[4]) / 2.0);
    let side_at = [b[3], cy, -6.0]; // on the block's own outline
    let wall_at = [cx, cy, -6.0]; // a wall of the pocket, in the middle of the stock
    let sideways = [1.0, 0.0, 0.0];
    assert_eq!(stock_face_of(side_at, sideways, b, true), StockFace::Side, "the block's side is not a side");
    assert_eq!(stock_face_of(wall_at, sideways, b, true), StockFace::Depth, "a cut wall left the depth ramp");
    let wall_entry = stock_tint(wall_at, StockFace::Depth, under);
    let side_entry = stock_tint(side_at, StockFace::Side, under);
    assert_ne!(wall_entry, side_entry, "a side and a wall at one depth index the same entry");
    assert!(side_entry.0 >= STOCK_SIDE_BASE && side_entry.0 < STOCK_RIM_ENTRY, "a side is not on the side ramp: {side_entry:?}");
    let wall = palette.get(wall_entry).expect("a wall's entry");
    let side = palette.get(side_entry).expect("a side's entry");
    assert!(f32::from(side[0]) > f32::from(wall[0]), "the side {side:?} is not brighter than the wall {wall:?} at the same depth");
    let ratio = f32::from(side[0]) / f32::from(face.r());
    assert!(0.85 < ratio && ratio < 0.90, "a side at z = -6 keeps {ratio} of the face's tone");
    let top = palette.get(stock_tint([b[3], 10.0, 0.0], StockFace::Side, under)).expect("the side's arris");
    let ratio = f32::from(top[0]) / f32::from(face.r());
    assert!((ratio - STOCK_SIDE_TOP).abs() < 0.01, "the side's arris keeps {ratio}, not {}", STOCK_SIDE_TOP);
}

#[test]
fn the_top_faces_rolled_edge_is_brighter_than_the_face() {
    // Fusion's simulation puts the arris at +30 % of the face; the palette's rim entry is that
    // band, and only the top face's own vertices inside `RIM_MM` of the block's outline take it —
    // a floor, a wall, or a top-face vertex in the middle of the stock must not.
    let page = cam_page(Color32::from_rgb(46, 52, 64));
    let palette = stock_palette(page);
    let face = stock_face(page);
    let rim = palette.get(PaletteIndex(STOCK_RIM_ENTRY)).expect("the rim's entry");
    let gain = f32::from(rim[0]) / f32::from(face.r());
    let want = 1.0 + STOCK_RIM_GAIN;
    assert!((gain - want).abs() < 0.01, "the rim is {gain} of the face, want {want}");

    let mesh = pocketed_mesh([20.0, 20.0, 10.0], 0.2, 6.0);
    assert!(rim_drawn(&mesh), "a 0.2 mm mesh does not resolve a 0.55 mm rim");
    let b = mesh.bounds;
    let (_, cy) = ((b[0] + b[3]) / 2.0, (b[1] + b[4]) / 2.0);
    let up = [0.0, 0.0, 1.0];
    let edge = [b[3] - 0.1, cy, b[5]];
    let inside = [b[3] - 2.0, cy, b[5]];
    assert_eq!(stock_face_of(edge, up, b, true), StockFace::Rim, "the arris takes no rim entry");
    assert_eq!(stock_face_of(inside, up, b, true), StockFace::Depth, "the middle of the top face is rimmed");
    assert_eq!(stock_face_of(edge, [1.0, 0.0, 0.0], b, true), StockFace::Side, "the block's side below the arris left the side ramp");
    // Every top-face vertex the encoder writes within the band carries the rim entry, and the
    // band is a band: some vertices have it and some do not.
    let (block, _) = stock_scene(&mesh, 1);
    let mut rimmed = 0usize;
    let mut plain = 0usize;
    for v in block.bytes.vertices.chunks_exact(TRI_SIZE) {
        let p = [0, 1, 2].map(|k| f32::from_le_bytes(v[k * 4..k * 4 + 4].try_into().unwrap()));
        let n = [0, 1, 2].map(|k| f32::from_le_bytes(v[12 + k * 4..16 + k * 4].try_into().unwrap()));
        let tint = u32::from_le_bytes([v[24], v[25], v[26], v[27]]);
        match stock_face_of(p, n, b, true) {
            StockFace::Rim => {
                assert_eq!(tint, STOCK_RIM_ENTRY, "an arris vertex at {p:?} carries entry {tint}");
                rimmed += 1;
            }
            StockFace::Depth if n[2] > 0.5 => {
                assert_ne!(tint, STOCK_RIM_ENTRY, "a top-face vertex at {p:?} inside the band was rimmed");
                plain += 1;
            }
            _ => {}
        }
    }
    assert!(rimmed > 0 && plain > 0, "the rim band is not a band: {rimmed} rimmed, {plain} plain");
}

#[test]
fn the_page_and_the_material_follow_the_themes_polarity() {
    // A dark page is what the stock is drawn against, so it is taken down until both of the
    // block's visible faces clear `STOCK_PAGE_RATIO`; a light page is left light and the block
    // goes dark instead, which is Fusion's own picture.
    let dark = Color32::from_rgb(46, 52, 64);
    let page = cam_page(dark);
    assert_eq!(page, scaled(dark, STOCK_PAGE_GAIN), "the dark page was not taken down");
    assert!(luma(page) < luma(dark), "the dark page did not get darker");
    assert_eq!(stock_face(page).to_array(), STOCK_GREY, "the material moved on a dark page");

    let light = Color32::from_rgb(240, 243, 247);
    assert_eq!(cam_page(light), light, "the light page was darkened with the dark one");
    let face = stock_face(light);
    let ratio = luma(light) / luma(face);
    assert!((ratio - STOCK_PAGE_RATIO).abs() < 0.05, "a light page separates by {ratio}, not {}", STOCK_PAGE_RATIO);
    assert!(luma(face) < luma(light), "the block is not the dark thing on a light page");
}
/// The sim panel's layer checkboxes are the control API's surface: each one publishes a handle
/// (`sim:toolpaths`, `sim:stock`, `sim:tool`, `sim:labels`, `sim:op:<id>`), a click on that
/// handle flips the flag, and `cam.view {}` reports the state the frame was drawn in. Without
/// this an agent asked to "capture the stock and look at it" could only shoot a picture with a
/// thousand blue arcs and a legend over it.
#[test]
fn a_click_on_the_sim_panels_handles_turns_the_overlay_off_and_cam_view_reports_it() {
    let mut h = crate::scenario::Harness::new();
    // A job the panel has something to show: a 40 x 30 x 10 box, its top face, one pocket.
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10})).expect("a box");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app.run("cam.job.create", json!({})).expect("a job");
    h.app.run("cam.toolpath.add", json!({"op": "pocket", "depth": 2.0})).expect("a pocket");
    let op_id = h.app.run("cam.job", json!({})).expect("the job")["job"]["operations"]
        .as_array()
        .and_then(|ops| ops.first())
        .and_then(|op| op["id"].as_str())
        .map(str::to_string)
        .expect("the operation's id");
    let op_handle = format!("sim:op:{op_id}");
    h.call("ui.manufacture", json!({"enter": true, "panel": "simulate"}));
    h.frames(3);

    /// Where a handle was drawn last frame.
    fn at(h: &mut crate::scenario::Harness, name: &str) -> [f64; 2] {
        let reply = h.call("ui.handles", json!({"prefix": "sim:"}));
        let list = reply.get("result").cloned().unwrap_or(reply);
        let hit = list.as_array().and_then(|a| a.iter().find(|r| r["name"] == json!(name))).unwrap_or_else(|| panic!("no handle `{name}` in {list}"));
        [hit["x"].as_f64().expect("x"), hit["y"].as_f64().expect("y")]
    }
    // Every handle the card names is on screen.
    for name in ["sim:toolpaths", "sim:stock", "sim:table", "sim:tool", "sim:labels", op_handle.as_str()] {
        let _ = at(&mut h, name);
    }
    // Everything on, as the workspace opens.
    let before = h.call("engine.execute", json!({"command": "cam.view", "params": {}}))["result"].clone();
    assert_eq!(
        (before["toolpaths"].clone(), before["stock"].clone(), before["table"].clone(), before["tool"].clone(), before["labels"].clone()),
        (json!(true), json!(true), json!(true), json!(true), json!(true)),
        "{before}"
    );

    // Tick them off by clicking the handle, the way a script does it — no pixel guessing.
    for name in ["sim:toolpaths", "sim:table", "sim:tool", "sim:labels"] {
        let p = at(&mut h, name);
        h.call("ui.click", json!({"x": p[0], "y": p[1]}));
        h.frames(2);
    }
    let off = h.call("engine.execute", json!({"command": "cam.view", "params": {}}))["result"].clone();
    assert_eq!(off["toolpaths"], false, "the toolpath handle did not stick: {off}");
    assert_eq!(off["table"], false, "the table handle did not stick: {off}");
    assert_eq!(off["tool"], false, "the stock handle did not stick: {off}");
    assert_eq!(off["labels"], false, "the labels handle did not stick: {off}");
    assert_eq!(off["stock"], true, "the stock was never asked to go: {off}");
    // And it is what the viewport is drawing, not a flag only the command knows about.
    assert_eq!(h.app.session.cam_view, h.app.manufacture.layers, "the panel and the command disagree");

    // A second click flips each of them back, which is what "tapping a handle" has to mean.
    for name in ["sim:toolpaths", "sim:table", "sim:tool", "sim:labels"] {
        let p = at(&mut h, name);
        h.call("ui.click", json!({"x": p[0], "y": p[1]}));
        h.frames(2);
    }
    let on = h.call("engine.execute", json!({"command": "cam.view", "params": {}}))["result"].clone();
    assert_eq!(
        (on["toolpaths"].clone(), on["table"].clone(), on["tool"].clone(), on["labels"].clone()),
        (json!(true), json!(true), json!(true), json!(true)),
        "{on}"
    );

    // The stock has its own handle, and the operation one hides one cut rather than all of them.
    let p = at(&mut h, "sim:stock");
    h.call("ui.click", json!({"x": p[0], "y": p[1]}));
    h.frames(2);
    let no_stock = h.call("engine.execute", json!({"command": "cam.view", "params": {}}))["result"].clone();
    assert_eq!(no_stock["stock"], false, "{no_stock}");
    let p = at(&mut h, op_handle.as_str());
    h.call("ui.click", json!({"x": p[0], "y": p[1]}));
    h.frames(2);
    let hidden = h.call("engine.execute", json!({"command": "cam.view", "params": {}}))["result"].clone();
    assert_eq!(hidden["ops"][op_id.as_str()], false, "the operation handle did not stick: {hidden}");
    assert_eq!(hidden["stock"], false, "the stock handle did not stay off: {hidden}");
    assert_eq!(h.app.session.cam_view, h.app.manufacture.layers, "a click left the panel and the command disagreeing");
}
/// The Carvera C1 as `cam.job` reports it: the work area, the measured plate, and the firmware's
/// own Z limit.
///
/// Every plate hole carries its `id`, which is what the engine's profile does and what the frame
/// keeps: a hole without one is not a hole the drawing can name, so `MachineFrame::of` drops it
/// (the plate-holes test found this fixture stale by indexing an empty list).
fn carvera() -> serde_json::Value {
    json!({
        "envelope": {"x": 360.0, "y": 240.0, "z": 140.0, "z_check": 135.0},
        "bed": {"x": 360.0, "y": 240.0, "holes": [
            {"id": "P1", "x": 20.0, "y": 20.0, "d": 5.5, "dowel": true},
            {"id": "A1", "x": 340.0, "y": 220.0, "d": 5.5}
        ]}
    })
}

/// The reply's `stock` object for a blank clamped at `[x, y]` mm on the plate, with the engine's
/// own verdict on the edges — the drawing reads both, it does not recompute them.
fn stock_at(x: f64, y: f64, past: [f64; 4]) -> serde_json::Value {
    json!({"blank_xy": [x, y], "past_edges": past})
}

#[test]
fn the_machine_frame_reads_the_work_area_and_the_firmware_z_limit_from_the_profile() {
    // The pinned job's blank: 63.5 mm square, 9.525 mm thick. It sits ON the table, so the plate is
    // drawn at the bottom of the blank and the envelope stands the firmware's 135 mm above it —
    // never the marketed 140, because 140 is the number a job is *not* checked against.
    let m = MachineFrame::of(SIZE, &stock_at(180.0, 120.0, [0.0; 4]), &carvera()).expect("a frame");
    assert_eq!(m.area, [360.0, 240.0], "the work area is not the profile's");
    assert_eq!(m.half(), [180.0, 120.0]);
    assert_eq!(m.z, -9.525, "the table is not under the blank");
    assert!((m.top - (-9.525 + 135.0)).abs() < 1e-9, "the envelope top is not the soft limit: {}", m.top);
    assert!(m.fits(), "63.5 mm of blank fits a 360 x 240 table");
    // Clamped at the plate's centre, the plate's centre is the work origin: the picture is where it
    // has always been, which is what makes an unplaced job unchanged.
    assert_eq!(m.centre, [0.0, 0.0], "{:?}", m.centre);

    // No usable work area reports no frame: a picture is not improved by inventing a machine.
    assert!(MachineFrame::of(SIZE, &stock_at(180.0, 120.0, [0.0; 4]), &json!({})).is_none());
    assert!(MachineFrame::of(SIZE, &stock_at(180.0, 120.0, [0.0; 4]), &json!({"envelope": {"x": 0.0, "y": 240.0, "z_check": 135.0}})).is_none());
}

#[test]
fn a_blank_clamped_past_the_plate_is_measured_per_edge_and_named_in_the_banner() {
    // The reachable case: a 160 × 100 blank clamped 60 mm past the plate's +X edge. The engine
    // accepts that setup — it refuses only a blank off the plate altogether — and reports the
    // edges; the drawing reads those numbers instead of assuming the blank is centred.
    let off = MachineFrame::of([160.0, 100.0, 12.0], &stock_at(340.0, 120.0, [0.0, 0.0, 60.0, 0.0]), &carvera()).expect("a frame");
    assert_eq!(off.past, [0.0, 0.0, 60.0, 0.0]);
    assert_eq!(off.over(), [60.0, 0.0]);
    assert!(!off.fits());
    // The plate's centre sits 160 mm to −X of the work origin, because the blank was clamped 160 mm
    // to +X of it: that is where the plate has to be drawn for the picture to be true.
    assert_eq!(off.centre, [-160.0, 0.0], "{:?}", off.centre);
    let note = overhang_note(&off, [160.0, 100.0, 12.0]);
    assert!(note.contains("160.0 × 100.0 mm"), "{note}");
    assert!(note.contains("360 × 240 mm table"), "{note}");
    assert!(note.contains("60.0 mm past +X"), "the amount and the edge: {note}");

    // The camera holds the plate as well as the blank, or the edge the banner is about is off
    // screen: the plate spans −340..20 mm in X here.
    let (lo, hi) = frame_bounds([160.0, 100.0, 12.0], Some(&off));
    assert_eq!(lo, [-340.0, -120.0, -12.0], "{lo:?}");
    assert_eq!(hi, [80.0, 120.0, 0.0], "{hi:?}");
    // A blank that fits frames the blank alone, exactly as it did before placement existed.
    let fits = MachineFrame::of([160.0, 100.0, 12.0], &stock_at(180.0, 120.0, [0.0; 4]), &carvera()).expect("a frame");
    assert_eq!(frame_bounds([160.0, 100.0, 12.0], Some(&fits)), ([-80.0, -50.0, -12.0], [80.0, 50.0, 0.0]));

    // Both sides at once — a blank bigger than the plate, which `check_stock` refuses at creation,
    // so this is the frame's arithmetic and wording only, said per edge rather than as a total.
    let big = MachineFrame::of([380.0, 260.0, 12.0], &stock_at(180.0, 120.0, [10.0; 4]), &carvera()).expect("a frame");
    assert_eq!(big.over(), [20.0, 20.0]);
    let note = overhang_note(&big, [380.0, 260.0, 12.0]);
    assert!(note.contains("10.0 mm past each X edge"), "{note}");
    assert!(note.contains("10.0 mm past each Y edge"), "{note}");

    // Taller than the travel the firmware permits: named against the 135 mm soft limit.
    let tall = MachineFrame::of([120.0, 90.0, 150.0], &stock_at(180.0, 120.0, [0.0; 4]), &carvera()).expect("a frame");
    assert_eq!(tall.over_z, 15.0);
    let note = overhang_note(&tall, [120.0, 90.0, 150.0]);
    assert!(note.contains("150.0 mm tall"), "{note}");
    assert!(note.contains("15.0 mm past the 135 mm Z travel"), "{note}");

    // And a blank that fits says nothing at all: the banner is only for a frame that is wrong.
    assert_eq!(overhang_note(&fits, [160.0, 100.0, 12.0]), "");
}

#[test]
fn the_plates_holes_are_drawn_where_the_blank_is_clamped_not_where_the_origin_is() {
    // A hole at 20 mm from the plate's front-left corner is at −160 mm in the CAM frame when the
    // blank is clamped at the plate's centre, and at −320 mm when the blank is 160 mm further along
    // the plate: the grid and the holes are what make a placement readable.
    let centred = MachineFrame::of([160.0, 100.0, 12.0], &stock_at(180.0, 120.0, [0.0; 4]), &carvera()).expect("a frame");
    assert_eq!((centred.holes[0].x, centred.holes[0].y), (-160.0, -100.0), "the dowel hole");
    assert!(centred.holes[0].dowel);
    let off = MachineFrame::of([160.0, 100.0, 12.0], &stock_at(340.0, 120.0, [0.0, 0.0, 60.0, 0.0]), &carvera()).expect("a frame");
    assert_eq!((off.holes[0].x, off.holes[0].y), (-320.0, -100.0));
    assert_eq!((off.holes[1].x, off.holes[1].y), (0.0, 100.0));
}

#[test]
fn the_warning_fill_is_the_blanks_own_silhouette_and_nothing_around_it() {
    // A box's projection under an orthographic camera is the convex hull of its eight corners, so
    // the tint that says "this blank is wrong" covers the blank exactly — not a rectangle around
    // it, which would read as a panel drawn on the table.
    let cam = GpuCam::fit(SIZE, Rect::from_min_size(pos2(20.0, 40.0), vec2(900.0, 620.0)), orbit(45.0, 30.0));
    let (w, h) = (SIZE[0] / 2.0, SIZE[1] / 2.0);
    let mut pts = Vec::new();
    for x in [-w, w] {
        for y in [-h, h] {
            for z in [-SIZE[2], 0.0] {
                pts.push(cam.view.at(x, y, z));
            }
        }
    }
    let hull = silhouette(&pts);
    assert_eq!(hull.len(), 6, "a box seen from a corner has a hexagonal silhouette, not {}", hull.len());
    for p in &hull {
        assert!(pts.iter().any(|q| (q.x - p.x).abs() < 1e-3 && (q.y - p.y).abs() < 1e-3), "the hull invented a point: {p:?}");
    }
    // Every corner of the box is inside the hull, i.e. the fill covers the part and not less.
    let inside = |p: Pos2| {
        (0..hull.len()).all(|i| {
            let (a, b) = (hull[i], hull[(i + 1) % hull.len()]);
            (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) >= -1e-3
        })
    };
    for p in &pts {
        assert!(inside(*p), "the fill misses a corner of the blank: {p:?}");
    }
}

// The stock's level of detail (t_9719d538). The machine's framing draws the blank at 2.2 px/mm
// against 13.6 for the blank's own, which puts a tenth-of-a-millimetre field cell at a fifth of a
// pixel and still meshed 814 k triangles for it: 24.7 fps against 32.6 at 1401 × 800, and the
// machine layer's own drawing measured free. What these hold down is which band a framing asks
// for, that the wheel inside a band asks for nothing new, and that one crossing is one rebuild.

#[test]
fn the_far_asks_for_a_coarser_stock_and_the_cap_holds_beyond_it() {
    let cell = field_cell_mm(SIZE);
    assert!((cell - 0.1).abs() < 1e-9, "the pinned job's field is a tenth of a millimetre, got {cell}");
    // The blank's framing: a field cell is 1.36 px across, so the field's own cells are drawn.
    assert_eq!(stock_lod((cell * 13.6) as f32), 1);
    // The machine's framing: 0.22 px a cell, so 8 field cells to a drawn one — 0.8 mm, 1.8 px.
    assert_eq!(stock_lod((cell * 2.2) as f32), 8);
    // Further out the cap holds rather than growing without bound.
    assert_eq!(stock_lod((cell * 0.2) as f32), STOCK_LOD_MAX);
    // A projection that is not a size is drawn at full detail, not at nothing.
    assert_eq!(stock_lod(0.0), 1);
    assert_eq!(stock_lod(f32::NAN), 1);
}

#[test]
fn the_wheel_inside_a_band_asks_for_the_same_stock_and_a_crossing_asks_for_a_new_one() {
    // 0.30 px and 0.35 px a cell are both served by 4 cells a drawn cell: moving inside a band
    // must not rebuild the mesh, or the far view would hitch under the wheel. The crossing is at
    // 0.45 px, where 2 cells are enough.
    assert_eq!(stock_lod(0.30), 4);
    assert_eq!(stock_lod(0.35), 4);
    assert_eq!(stock_lod(0.44), 4);
    assert_eq!(stock_lod(0.45), 2);
}

#[test]
fn a_step_on_a_coarse_stock_is_widened_to_whole_drawn_cells() {
    // A step cuts a box of the field's own cells; the mesh over the gathered field has coarser
    // ones, and the box has to cover all of every drawn cell it touches or a cut would leave a
    // sliver of its block undrawn.
    let r = lod_rect(CellRect::cell(9, 9), 8, 5, 5);
    assert_eq!((r.i0, r.j0, r.i1, r.j1), (1, 1, 2, 2));
    let r = lod_rect(CellRect::new(0, 0, 8, 8), 8, 5, 5);
    assert_eq!((r.i0, r.j0, r.i1, r.j1), (0, 0, 1, 1));
    // And a box at the far edge is clamped into the gathered grid rather than past it.
    let r = lod_rect(CellRect::new(34, 34, 40, 40), 8, 5, 5);
    assert_eq!((r.i0, r.j0, r.i1, r.j1), (4, 4, 5, 5));
}

#[test]
fn a_step_leaves_the_gpu_blocks_a_full_build_gives() {
    // Two promises in one step: `CamMesh::rebuild_dirty` gives the mesh a full `build` gives, and
    // `StockBands::update` gives the blocks a whole-stock encode gives. Both grow the step by the
    // mesh's `wall_row_margin` — a wall's normal is read over a shading window twice the width of
    // the pair of cells a wall is emitted for — and while both grew by two rows instead, a wall
    // between two and two windows from the cut kept the normal, and the block, of the field it was
    // built from (t_9e49c5a4: a scrubbed-to-the-end frame 582 px off a single sweep's, max 3/255).
    let size = [200.0, 200.0, 10.0];
    let mut field = Field::at_cell(size, 1.0);
    let opts = MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() };
    let mut mesher = Mesher::of(size, LodBand::default());
    mesher.update(&field, Dirty::All);
    // The blocks as they stand before the cut. The step's keys can only be checked against its own
    // history (they are one encoder's counter — see the end of this test), so they are captured here.
    let before = mesher.blocks().1;
    let [nx, ny] = mesher.mesh.as_ref().expect("the first step built no mesh").cells();
    // A ten-cell patch in the middle, standing four millimetres above its neighbours: the walls
    // it makes are rows 100 and 110, and the walls whose shading it moves are up to two shading
    // windows away from those.
    for j in ny / 2..ny / 2 + 10 {
        for i in nx / 2..nx / 2 + 10 {
            field.depth[j * nx + i] = 4.0;
        }
    }
    let rect = CellRect::new(nx / 2, ny / 2, nx / 2 + 10, ny / 2 + 10);
    let step = mesher.update(&field, Dirty::Cells(rect));
    assert!(step.ms < 20.0, "a ten by ten step took {:.3} ms", step.ms);
    let mesh = mesher.mesh.as_ref().expect("the step dropped the mesh");
    let fresh = mesh_for(&field, size, &opts);
    assert_eq!(mesh.triangles(), fresh.triangles(), "the step's mesh is not the full build's");
    assert_eq!(mesh.positions, fresh.positions, "the step moved a vertex the full build does not");
    assert_eq!(mesh.indices, fresh.indices, "the step's triangles are not the full build's");
    // Normals are read over a shading window, so a banded rebuild sums a narrower run than the
    // whole field does: equal to within a float's last bit, not necessarily equal. A stale wall is
    // four orders further out than this.
    let worst = mesh
        .normals
        .iter()
        .zip(&fresh.normals)
        .map(|(a, b)| (a[0] - b[0]).abs().max((a[1] - b[1]).abs()).max((a[2] - b[2]).abs()))
        .fold(0.0_f32, f32::max);
    assert_eq!(mesh.normals.len(), fresh.normals.len());
    assert!(worst < 1e-5, "the step kept a normal the full build does not, by {worst:e}");

    // And the blocks the renderer takes: the same triangles, at the same places, in every block —
    // and, inside the one encoder the renderer follows, a key that moves exactly when the block
    // does.
    //
    // The two encodings' *keys* are not compared, and cannot be. `BandBlock::key` is a sequence
    // number from that encoder's own `seal` counter, not a name for its bytes: a full build stamps
    // the bands 1.. as it walks them, while the step stamps the bands it rewrote with the numbers
    // its counter has already reached. Measured on t_5037e1bf, the four blocks the patch above
    // rewrote (rows 96..112) carry the keys their counter reaches at seal 52..55, against seal
    // 25..28 in the full build, and their bytes are identical — same length, same signature, byte
    // for byte. The renderer keeps one buffer per key and draws it when that key comes back, and it
    // only ever sees one encoder's keys, so a key is an identity *within* a history and means
    // nothing across two of them. What has to agree between the encodings is what would be
    // downloaded: the bytes.
    let mut whole = StockBands::of(nx, ny);
    whole.update(&fresh, Dirty::All);
    let want = whole.blocks();
    let got = mesher.blocks().1;
    assert_eq!(want.len(), got.len(), "the step's stock has {} blocks against the full encode's {}", got.len(), want.len());
    let mut stale = 0;
    let mut mapping = String::new();
    for (k, (a, b)) in want.iter().zip(&got).enumerate() {
        // The partition is the same in both: block `k` covers the same band of rows, because the
        // rows a band holds is a function of the row count, not of how many steps built it.
        let (j0, j1) = whole.rows_of(k);
        assert_eq!(
            mesher.bands.rows_of(k),
            (j0, j1),
            "block {k} covers rows {j0}..{j1} in the full encode and {:?} in the step's",
            mesher.bands.rows_of(k)
        );
        mapping.push_str(&format!(
            "  block {k:2}  rows {j0:3}..{j1:3}  {:5} triangles  {:7} B\n",
            b.bytes.vertices.len() / (TRI_SIZE * 3),
            b.bytes.vertices.len()
        ));
        if a.bytes.vertices != b.bytes.vertices {
            stale += 1;
        }
    }
    eprintln!("the step's stock beside the full encode's, block by block:\n{mapping}");
    assert_eq!(stale, 0, "{stale} of {} blocks hold bytes the full encode does not", want.len());

    // The keys, in the encoder the renderer actually follows: a block whose bytes moved carries a
    // new key, so that block and only that block is uploaded; a block whose bytes did not keeps the
    // key it had, so it is drawn from the buffer already on the GPU. A stale patch is precisely a
    // block that changed bytes and kept its key, so this is the assertion a stale band fails.
    assert_eq!(before.len(), got.len(), "the step changed the number of blocks");
    let margin = mesh.wall_row_margin();
    let (lo, hi) = (rect.j0.saturating_sub(margin), (rect.j1 + margin).min(ny));
    let mut moved = Vec::new();
    for (k, (old, new)) in before.iter().zip(&got).enumerate() {
        let (j0, j1) = whole.rows_of(k);
        let changed = old.bytes.vertices != new.bytes.vertices;
        let moved_key = old.key != new.key;
        assert_eq!(
            changed,
            moved_key,
            "block {k} (rows {j0}..{j1}) {} its bytes and {} its key: the renderer would {}",
            if changed { "changed" } else { "kept" },
            if moved_key { "moved" } else { "kept" },
            if changed { "keep drawing the block it has" } else { "upload a block nothing changed" }
        );
        if changed {
            moved.push((k, j0, j1));
        }
    }
    // Which blocks those are: the bands the cut's rows fall in, grown by the margin the walls and
    // their shading read. Nothing outside that range has anything new to draw, and nothing inside
    // it may be left behind.
    assert!(!moved.is_empty(), "the step rewrote no block at all");
    for &(k, j0, j1) in &moved {
        assert!(
            j0 >= lo && j1 <= hi,
            "block {k} (rows {j0}..{j1}) was re-encoded for a cut in rows {}..{} that the mesh's margin cannot reach",
            rect.j0,
            rect.j1
        );
    }
    eprintln!("the step re-encoded {} of {} blocks: {moved:?}", moved.len(), got.len());
}

#[test]
fn the_mesher_hands_the_far_view_a_coarser_stock_in_one_rebuild() {
    let band = LodBand::default();
    let field = Field::for_stock(SIZE);
    let mut mesher = Mesher::of(SIZE, band.clone());
    let near = mesher.update(&field, Dirty::All);
    assert_eq!(near.lod, 1, "a fresh mesher did not start at the field's own cells");
    let near_bytes = near.total;
    // The wheel crosses a band: the stock is built again, over 0.8 mm cells.
    band.set(8);
    let far = mesher.update(&field, Dirty::Nothing);
    assert_eq!(far.lod, 8);
    assert!(far.total * 10 < near_bytes, "the far stock is {} B against {} B near", far.total, near_bytes);
    // And staying at the band rebuilds nothing at all: the version does not move.
    let version = mesher.blocks().0;
    let again = mesher.update(&field, Dirty::Nothing);
    assert_eq!(again.lod, 8);
    assert_eq!(again.dirty, Dirty::Nothing);
    assert_eq!(mesher.blocks().0, version, "a frame inside the band rebuilt the stock");
}

// ------------------------------------------------ the tool the simulation draws

/// A rack job's motion: two operations on two cutters. The viewer has to know which pocket makes
/// each move — the drawn shape changes at a tool change — and the field has to sweep each pass at
/// its own radius; this is the data under both.
#[test]
fn a_path_keeps_the_pocket_and_the_radius_of_each_move() {
    let v = serde_json::json!({
        "moves": [
            {"start": null, "end": [0.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
             "op": "rough", "slot": 1, "radius": 1.5875},
            {"start": [0.0, 0.0, 1.0], "end": [1.0, 0.0, -1.0], "kind": "feed", "feed": 900.0, "seconds": 0.2,
             "op": "rough", "slot": 1, "radius": 1.5875},
            {"start": [1.0, 0.0, -1.0], "end": [2.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
             "op": "finish", "slot": 3, "radius": 3.0}
        ],
        "seconds": 0.4, "clock": "0s", "tool_radius": 1.5875, "cut_z": -1.0
    });
    let path = Path::parse(&v).expect("a path");
    assert_eq!(path.slots, vec![1, 1, 3]);
    assert_eq!(path.slot_at(0.05), 1);
    assert_eq!(path.slot_at(0.35), 3, "after the tool change the third move's cutter is under the playhead");
    assert!((path.moves[2].radius - 3.0).abs() < 1e-12, "each move sweeps at its own cutter");
    assert_eq!(path.moves.len(), 3);
}

/// The drawn cutter is the job's own shape: the numbers on the label are the library's, and a tool
/// with no dimensions is not drawn at a guessed size.
#[test]
fn the_drawn_tool_is_the_jobs_own_shape() {
    let v = serde_json::json!({
        "number": 2, "name": "Spiral O 3.175*17mm", "shape": "flat", "diameter": 3.175,
        "shank": 3.175, "flutes": 1, "flute_length": 17.0, "overall_length": 38.0,
        "type_name": "flat"
    });
    let t = ToolShape::of(&v);
    assert_eq!(t.radius, Some(1.5875));
    assert_eq!(t.flute, Some(17.0));
    assert_eq!(t.oal, Some(38.0));
    assert_eq!(t.flutes, 1);
    let (head, detail) = t.label();
    assert!(head.starts_with("T2"), "{head}");
    assert!(detail.contains("fl 17"), "{detail}");
    assert!(detail.contains("OAL 38"), "{detail}");

    // A drill the library gives no angle for is drawn at the ISO point; a V-bit is not, because
    // its angle is its shape.
    let drill = ToolShape::of(&serde_json::json!({
        "number": 3, "name": "3.175*12mm Drill", "shape": "drill", "diameter": 3.175,
        "flute_length": 12.0, "overall_length": 38.0
    }));
    assert_eq!(drill.drawn_angle(), Some(118.0));
    assert_eq!(drill.tip, TipShape::Drill);
    let vbit = ToolShape::of(&serde_json::json!({"number": 4, "shape": "chamfer", "tip_angle": 90.0, "tip_diameter": 0.1}));
    assert_eq!(vbit.tip, TipShape::Cone);
    assert_eq!(vbit.drawn_angle(), Some(90.0));

    // A tool with no dimensions states which field is missing and is not drawn at a guessed size.
    let empty = ToolShape::of(&serde_json::json!({"number": 5, "diameter": 0.0}));
    assert_eq!(empty.radius, None);
    assert!(empty.missing().contains("diameter"), "{}", empty.missing());
    assert!(empty.missing().starts_with("T5"), "{}", empty.missing());
}
// ---------------------------------------------------------------- the Manufacture panel's rack

/// The point a handle was drawn at last frame, or `None` when the frame did not draw it.
fn handle_at(h: &mut crate::scenario::Harness, name: &str) -> Option<[f64; 2]> {
    // `ui.handles` filters by prefix, and a name's family *is* its prefix: the rack's are
    // `manufacture:*`, the Machine & Tooling page publishes `tooling:*`.
    let family = name.split(':').next().unwrap_or("manufacture");
    let reply = h.call("ui.handles", json!({ "prefix": format!("{family}:") }));
    let list = reply.get("result").cloned().unwrap_or(reply);
    list.as_array().and_then(|a| a.iter().find(|r| r["name"] == json!(name))).map(|r| [r["x"].as_f64().expect("x"), r["y"].as_f64().expect("y")])
}

fn click_handle(h: &mut crate::scenario::Harness, name: &str) {
    let p = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}`"));
    // Move the pointer there first, the way a hand does. egui resolves a press against the position
    // it last saw: a click that teleports the pointer and presses in the same frame is a click at
    // where the pointer *was* — which, right after a pick on a popup's chip, is not on the panel's
    // Library button at all, and reads from outside as a button that ignored the click.
    h.call("ui.move", json!({ "x": p[0], "y": p[1] }));
    h.frames(1);
    // The move ran frames, and the panel's own layout may have moved with them (a posted rack adds
    // a line, a reply lands and reflows the form): read the handle again, and keep the hand on it
    // until it stands still, so the click lands on the control and not where it used to be.
    let mut p = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}` after moving onto it"));
    for _ in 0..25 {
        h.frames(1);
        let now = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}` after moving onto it"));
        if now == p {
            break;
        }
        p = now;
        h.call("ui.move", json!({ "x": p[0], "y": p[1] }));
    }
    h.call("ui.click", json!({ "x": p[0], "y": p[1] }));
    h.frames(3);
}

/// Type into a panel field the way a person does: click it, select all, type, press Enter.
fn type_handle(h: &mut crate::scenario::Harness, name: &str, text: &str) {
    click_handle(h, name);
    h.call("ui.key", json!({ "key": "A", "ctrl": true }));
    h.frames(1);
    h.call("ui.text", json!({ "text": text }));
    h.frames(1);
    h.call("ui.key", json!({ "key": "Enter" }));
    h.frames(3);
}

/// Wheel the panel until a handle is inside the window, then click it. The toolpaths column is a
/// scroll area and an operation's card sits at the bottom of it: a handle that exists but is below
/// the fold is a click at a point the window does not have. Scrolling to it is what an operator
/// does, and it is what the panel has to survive.
fn scroll_panel_to(h: &mut crate::scenario::Harness, name: &str) {
    // **Aim for the middle of the panel, not its edge.** The handle a row publishes is the centre
    // of the widget as it was laid out, which is not the same as the part of it that is on screen:
    // a row whose centre sits past the scroll area's clip is one egui will not give the click to,
    // however much of its top edge is showing. Grazing the bottom of the panel therefore reads,
    // from outside, as a button that ignores clicks — which is what the Corner press was
    // (#t_d0d2103a). Aiming at the middle costs a wheel turn or two and puts the whole widget in
    // the clear; a panel that cannot scroll that far is taken at the edge, once it stops moving.
    const MARGIN: f64 = 75.0;
    const NEAR: f64 = 125.0;
    let bottom = f64::from(h.window().y) - 105.0;
    let middle = (MARGIN + bottom) / 2.0;
    let mut last: Option<f64> = None;
    for _ in 0..85 {
        let [x, y] = handle_at(h, name).unwrap_or_else(|| panic!("no handle `{name}`"));
        if (y - middle).abs() <= NEAR {
            settle_panel(h, name);
            return;
        }
        if Some(y) == last {
            // The wheel no longer moves it: the panel is at one end of its travel and this is as
            // close to the middle as the row comes. Take it if it is in the clear.
            if (MARGIN..bottom).contains(&y) {
                settle_panel(h, name);
                return;
            }
            panic!("the panel would not scroll `{name}` into view (stuck at {y}, middle {middle}, band {MARGIN}..{bottom}, window {:?})", h.window());
        }
        last = Some(y);
        let delta = if y < middle { 185.0 } else { -185.0 };
        h.call("ui.scroll", json!({ "x": x, "y": 650.0, "delta": delta }));
        h.frames(2);
        settle_panel(h, name);
    }
    panic!("the panel would not scroll `{name}` into view");
}

/// Frame the pane until `name` stops moving under the scroll's own animation. egui animates a
/// wheel over a fifth of a second or so; a script that reads a handle one frame after the wheel and
/// clicks it lands where the row *was*, which reads from outside as a control that ignored the
/// click. Bounded, and a handle that never settles is left to the caller's own assertion.
fn settle_panel(h: &mut crate::scenario::Harness, name: &str) {
    let mut last = handle_at(h, name);
    for _ in 0..45 {
        h.frames(1);
        let now = handle_at(h, name);
        if now == last {
            return;
        }
        last = now;
    }
}

fn click_in_panel(h: &mut crate::scenario::Harness, name: &str) {
    scroll_panel_to(h, name);
    click_handle(h, name);
}

fn type_in_panel(h: &mut crate::scenario::Harness, name: &str, text: &str) {
    scroll_panel_to(h, name);
    type_handle(h, name, text);
}

fn panel_job(h: &mut crate::scenario::Harness) -> serde_json::Value {
    h.call("engine.execute", json!({ "command": "cam.job", "params": {} }))["result"]["job"].clone()
}

/// A job the panel opens onto: one pocket operation on a 40 x 30 x 10 plate, with the rack given.
fn plate_job(h: &mut crate::scenario::Harness, tools: serde_json::Value) {
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10})).expect("a box");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app.run("cam.job.create", json!({ "tools": tools })).expect("a job");
    h.app.run("cam.toolpath.add", json!({"op": "pocket", "depth": 2.0})).expect("a pocket");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    // The size the card is verified at: a 360 pt panel on a tall window holds a six-pocket rack and
    // the sheet path, so a handle is missing only when the panel really did not draw it.
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
}

/// A job the panel opens onto **before any operation is added**: the same plate and rack, so a rack
/// edit has no operation to strand.
fn uncut_job(h: &mut crate::scenario::Harness, tools: serde_json::Value) {
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10})).expect("a box");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app.run("cam.job.create", json!({ "tools": tools })).expect("a job");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
}

fn scratch_dir(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("solidcraft-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a scratch directory");
    dir
}

/// The bug this card exists for: a job created with a rack of its own was shown in the panel as
/// whatever the panel happened to hold — a 6 mm, 2-flute cutter at 7000 rpm showed as the default
/// 3.175 mm, 1 flute, 12000 rpm, and the next edit posted the panel's numbers over the job.
#[test]
fn the_panel_shows_the_jobs_own_rack_and_not_the_forms_defaults() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 2, "diameter": 6.0, "shank": 6.0, "flutes": 2, "rpm": 7000,
                "feed": 900, "plunge": 250, "stepdown": 1.5, "stepover": 3.0}]),
    );
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][0]["slot"], 2, "the job's own pocket: {job}");
    let form = &h.app.manufacture.setup_form;
    assert_eq!(form.tools.len(), 1, "the panel shows the one pocket the job holds");
    let row = &form.tools[0];
    assert_eq!(row.slot, "2", "the pocket the job holds, not T1");
    assert_eq!(row.diameter, "6", "the job's cutter, not the panel's default");
    assert_eq!(row.flutes, "2");
    assert_eq!(row.rpm, "7000");
    assert_eq!(row.stepdown, "1.5");
    assert_eq!(row.stepover, "3");
}

/// A single-tool job keeps the fields the panel always had: a script (or a habit) that typed into
/// `manufacture:field:tool_diameter` and its neighbours still finds them, and they are the first
/// pocket's own numbers rather than a second copy of the form.
#[test]
fn a_single_tool_job_keeps_the_fields_it_always_had() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}]),
    );
    for name in [
        "manufacture:field:tool_diameter",
        "manufacture:field:flutes",
        "manufacture:field:rpm_field",
        "manufacture:field:feed",
        "manufacture:field:plunge",
        "manufacture:field:stepdown",
        "manufacture:field:stepover",
        "manufacture:t1:diameter",
        "manufacture:t1:shank",
        "manufacture:t1:rpm",
        "manufacture:add_tool",
        "manufacture:create_job",
    ] {
        assert!(handle_at(&mut h, name).is_some(), "no handle `{name}`");
    }
    // The legacy names are the first pocket's own fields, not a second set beside them.
    let legacy = handle_at(&mut h, "manufacture:field:rpm_field").expect("the legacy rpm field");
    let rack = handle_at(&mut h, "manufacture:t1:rpm").expect("the rack's rpm field");
    assert_eq!(legacy, rack, "the single-tool field and T1's field are two different widgets");
}

/// **An empty cut box says what the cut will use.** The Toolpaths form used to draw all six
/// numbers blank on a job that carried them, so an operation looked like it had no speeds at all
/// and there was no way to tell an inherited 1000 from a zero. Each box now hints the number the
/// plan will use — the cutter's own, named by slot — while it is empty; typing overrides it, and
/// clearing it goes back to the inheritance.
#[test]
fn an_empty_cut_box_shows_the_cutters_number_and_a_typed_one_overrides_it() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "name": "1/8 in spiral O-flute, 25 mm", "diameter": 3.175, "shank": 3.175,
                "flutes": 2, "rpm": 12000, "feed": 1000, "plunge": 200, "stepdown": 3.0, "stepover": 0.4536}]),
    );
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(3);

    let job = panel_job(&mut h);
    // The job holds the numbers the cutter was resolved against, and so does the operation that
    // states none of its own — the two answers the form has to agree with. All six are asserted:
    // a hint that agreed with the cutter but not with the plan would be the same lie as a blank.
    let cut = job["operations"][0]["cut"].clone();
    assert_eq!(cut["feed"], json!(1000.0), "{job}");
    assert_eq!(cut["plunge"], json!(200.0), "{job}");
    assert_eq!(cut["rpm"], json!(12000.0), "{job}");
    assert_eq!(cut["stepdown"], json!(3.0), "{job}");
    assert_eq!(cut["stock_to_leave"], json!(0.0), "{job}");
    let planned_stepover = cut["stepover"].as_f64().expect("the planned stepover");
    assert!((planned_stepover - 0.4536).abs() < 1e-6, "the plan steps over {planned_stepover}, not 0.4536: {job}");
    let slot = next_cutter_slot(&h.app.manufacture);
    assert_eq!(slot, Some(1), "the next operation runs on the job's first cutter: {job}");
    let views = cut_field_views(&job, &h.app.manufacture.op_form, slot);
    let hints: Vec<Option<String>> = views.iter().map(CutFieldView::hint).collect();
    for name in ["manufacture:field:op_feed", "manufacture:field:op_stepover"] {
        assert!(handle_at(&mut h, name).is_some(), "no cut field `{name}`");
    }
    assert_eq!(
        hints,
        vec![
            Some("1000 (from T1)".to_string()),
            Some("200 (from T1)".to_string()),
            Some("12000 (from T1)".to_string()),
            Some("3.00 (from T1)".to_string()),
            Some("0.45 (from T1)".to_string()),
            Some("0.00 (from the job)".to_string()),
        ],
        "the six boxes do not say what a blank field runs at: {job}"
    );

    // A number typed into the real box is an override: the widget holds it, it prints in the box,
    // and the box stops claiming to inherit. The other five are untouched.
    type_handle(&mut h, "manufacture:field:op_feed", "750");
    assert_eq!(h.app.manufacture.op_form.feed, "750", "the typed feed did not reach the form");
    let typed = cut_field_views(&job, &h.app.manufacture.op_form, slot);
    assert_eq!(typed[0].typed, "750");
    assert_eq!(typed[0].hint(), None, "a typed feed still claims to be inherited");
    assert_eq!(typed[1].hint(), Some("200 (from T1)".to_string()), "an override leaked to the plunge");
    // What the overridden operation reports is the typed number, not the cutter's.
    h.app.run("cam.toolpath.add", json!({"op": "contour", "depth": 2.0, "feed": 750.0})).expect("a contour");
    let overridden = panel_job(&mut h);
    let op = &overridden["operations"][1];
    assert_eq!(op["cut"]["feed"], json!(750.0), "the explicit override is not what the job reports: {overridden}");
    assert_eq!(op["cut"]["plunge"], json!(200.0), "the numbers the operator left blank did not inherit: {overridden}");

    // Cleared through the box, it is back to the cutter's number.
    click_handle(&mut h, "manufacture:field:op_feed");
    h.call("ui.key", json!({ "key": "A", "ctrl": true }));
    h.call("ui.key", json!({ "key": "Backspace" }));
    h.frames(3);
    assert!(h.app.manufacture.op_form.feed.is_empty(), "the box did not clear: {:?}", h.app.manufacture.op_form.feed);
    let cleared = cut_field_views(&job, &h.app.manufacture.op_form, slot);
    assert_eq!(cleared[0].hint(), Some("1000 (from T1)".to_string()), "clearing did not restore the inheritance");
}

/// The card's walk, through the panel only: add a pocket, pick a library tool in it, edit one
/// number, re-tool the operation onto it, and watch every step land in `cam.job`'s `tools[]`.
#[test]
fn a_panel_edit_edits_the_rack_and_never_posts_one_cutter() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 12000,
                "feed": 800, "plunge": 200, "stepdown": 1, "stepover": 2}]),
    );
    assert_eq!(panel_job(&mut h)["tools"].as_array().map(Vec::len), Some(1));

    // Add a pocket: the job gains one, and the operation it already had is untouched.
    click_handle(&mut h, "manufacture:add_tool");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(2), "{job}");
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(1), "a rack edit dropped the operation: {job}");
    assert_eq!(job["operations"][0]["slot"], 1, "the operation moved on its own: {job}");

    // Pick a library tool for the new pocket: the picker opens, the family narrows it, and the
    // tool that is clicked is the one the job ends up holding.
    click_handle(&mut h, "manufacture:t2:library");
    assert!(handle_at(&mut h, "manufacture:lib:all").is_some(), "the picker never opened");
    click_handle(&mut h, "manufacture:lib:O Flute Bits");
    click_handle(&mut h, "manufacture:libtool:0");
    let job = panel_job(&mut h);
    let picked = &job["tools"][1];
    assert!(
        picked["library"].as_str().is_some_and(|id| id.starts_with("o-flute-bits/")),
        "the clicked library tool is the job's second pocket: {picked}"
    );
    assert_ne!(picked["name"].as_str(), Some("T2"), "the library names the tool: {picked}");
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(2), "picking a tool dropped a pocket: {job}");

    // One number overridden by hand: only that number changes, in that pocket.
    let rpm_before = picked["rpm"].as_f64().unwrap_or_default();
    type_in_panel(&mut h, "manufacture:t2:rpm", "9500");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][1]["rpm"], 9500.0, "the edited rpm never reached the job (was {rpm_before}): {job}");
    assert_eq!(job["tools"][1]["diameter"], picked["diameter"], "an rpm edit changed the cutter: {job}");
    assert_eq!(job["tools"][0]["rpm"], 12000.0, "an edit to T2 changed T1: {job}");

    // The operation's card names the pockets and re-tools onto the second one.
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(3);
    click_handle(&mut h, "manufacture:op0:tool2");
    let job = panel_job(&mut h);
    assert_eq!(job["operations"][0]["slot"], 2, "the operation did not re-tool: {job}");
    assert_eq!(job["operations"][0]["cut"]["rpm"], 9500.0, "it runs at its new tool's speed: {job}");

    // A pocket the operation is in cannot be dropped, and the refusal is the panel's, not a
    // silently-retooled operation.
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    h.frames(3);
    click_handle(&mut h, "manufacture:t2:remove");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(2), "a used pocket was dropped: {job}");
    assert_eq!(job["operations"][0]["slot"], 2, "the operation was re-tooled behind the operator's back: {job}");
    assert!(h.app.manufacture.error.is_some(), "the refusal never reached the panel");

    // The unused first pocket can go, and the operation stays where it is.
    click_handle(&mut h, "manufacture:t1:remove");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(1), "the unused pocket would not go: {job}");
    assert_eq!(job["tools"][0]["slot"], 2, "{job}");
    assert_eq!(job["operations"][0]["slot"], 2, "{job}");

    // A duplicated pocket is refused, and the job keeps the rack it had. The pocket Add tool fills
    // is the first *free* one — T1, since T2 is the only pocket the job holds now.
    click_handle(&mut h, "manufacture:add_tool");
    assert_eq!(panel_job(&mut h)["tools"].as_array().map(Vec::len), Some(2));
    type_handle(&mut h, "manufacture:t1:slot", "2");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"].as_array().map(Vec::len), Some(2), "a duplicate pocket was posted: {job}");
    let mut slots: Vec<i64> = job["tools"].as_array().map(|t| t.iter().filter_map(|x| x["slot"].as_i64()).collect()).unwrap_or_default();
    slots.sort_unstable();
    assert_eq!(slots, vec![1, 2], "the job's pockets are unchanged: {job}");

    // The posted program: the tool change the panel asked for, and the speed it typed. Forced: the
    // fixture pockets a solid blank, which `cam.verify` rightly refuses; this asserts the rack
    // reaches the post, not whether the cut is safe.
    let dir = scratch_dir("rack");
    let nc = dir.join("rack.nc");
    h.app.run("cam.gcode.export", json!({ "path": nc.to_string_lossy(), "force": true })).expect("a program");
    let program = std::fs::read_to_string(&nc).expect("the program");
    assert!(program.contains("M6 T2"), "the program does not change to the operation's pocket");
    assert!(program.contains("S9500"), "the program does not turn at the edited speed");
}

/// The indices the library picker published as handles in the last frame.
fn libtool_indices() -> Vec<usize> {
    crate::scenario::handles("manufacture:libtool:").iter().filter_map(|(name, _)| name.rsplit(':').next().and_then(|i| i.parse().ok())).collect()
}

/// The bug this card exists for: an open picker drew its entries and every click on one landed
/// nowhere — the pocket kept the numbers it had, the job kept its rack, and the picker stayed
/// open, so nothing said the click had been seen at all.
///
/// Driven at the window it was found in (1401 x 800, a two-pocket rack, no family narrowing: the
/// picker shows the whole library and the first entry is the one that was clicked), because the
/// picker is the one control that lives inside two scroll areas at once.
#[test]
fn a_library_pick_lands_in_the_pocket_and_in_the_job() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "name": "T1", "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 15000,
                "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": 3}]),
    );
    h.call("ui.resize", json!({ "width": 1401, "height": 800 }));
    h.frames(3);
    click_handle(&mut h, "manufacture:add_tool");
    assert_eq!(panel_job(&mut h)["tools"].as_array().map(Vec::len), Some(2), "the pocket to pick into");

    click_handle(&mut h, "manufacture:t1:library");
    assert!(handle_at(&mut h, "manufacture:libtool:0").is_some(), "the picker never drew its entries");
    click_handle(&mut h, "manufacture:libtool:0");

    assert!(h.app.manufacture.picker.is_none(), "the picker stayed open after a pick");
    let job = panel_job(&mut h);
    let picked = &job["tools"][0];
    assert_eq!(picked["library"], json!("ball-endmills/makera-metal-1-3mm"), "the pocket is not the library tool: {job}");
    assert_eq!(picked["diameter"], json!(1.0), "the pocket kept its old diameter: {job}");
    assert_eq!(picked["flutes"], json!(2), "the pocket kept its old flute count: {job}");
    assert_eq!(picked["rpm"], json!(12000.0), "the pocket did not take the library's speed: {job}");
    assert_eq!(picked["feed"], json!(500.0), "the pocket did not take the library's feed: {job}");
    // And the row says what the job holds, so the pick is visible where the operator is looking.
    let row = &h.app.manufacture.setup_form.tools[0];
    assert_eq!(row.diameter, "1", "the row still shows the old cutter: {}", row.diameter);
    assert_eq!(row.flutes, "2", "the row's flute count is {}", row.flutes);
}

/// The second PickTool path: a material preset of the tool already in the pocket fills the same
/// numbers in. A preset posts without a diameter of its own, so the pick before it is what makes
/// it resolvable — which is exactly the sequence the panel offers.
#[test]
fn a_material_pick_fills_the_pockets_numbers() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "name": "T1", "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 15000,
                "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": 3}]),
    );
    click_handle(&mut h, "manufacture:t1:library");
    click_handle(&mut h, "manufacture:libtool:0");
    // The pick ends the choice, so the picker opens again for the material of the tool it just put
    // in the pocket. Brass is that tool's own preset: 12000 rpm, 500 mm/min, 0.1 mm deep.
    click_handle(&mut h, "manufacture:t1:library");
    click_handle(&mut h, "manufacture:libmat:Brass");

    assert!(h.app.manufacture.picker.is_none(), "the picker stayed open after a material pick");
    let job = panel_job(&mut h);
    let picked = &job["tools"][0];
    assert_eq!(picked["material"], json!("Brass"), "the pocket did not take the material: {job}");
    assert_eq!(picked["library"], json!("ball-endmills/makera-metal-1-3mm"), "the material lost the tool: {job}");
    assert_eq!(picked["rpm"], json!(12000.0), "{job}");
    assert_eq!(picked["feed"], json!(500.0), "{job}");
    assert_eq!(picked["stepdown"], json!(0.1), "the brass preset's depth of cut: {job}");
}

/// The frame the picker painted in the last frame, or a panic: it publishes one every frame it is
/// open, so a missing one means the picker is not drawn at all.
fn picker_frame() -> egui::Rect {
    crate::scenario::rect_of("manufacture:lib_popup").expect("the picker painted no popup at all")
}

/// Every handle the picker publishes: its family chips, the tool rows its window shows, and the
/// material presets of the pocket's tool.
fn picker_names() -> Vec<(String, egui::Pos2)> {
    crate::scenario::handles("manufacture:lib")
}

/// The window's bottom edge the panel and its popup have to stop at: the top of the status bar the
/// live app draws. It is asked for, not spelled out, because the bar's height belongs to the bar.
/// With the bar off (the harness default) the window's own edge is the floor — and the bug this
/// card is about cannot be reproduced at all, because nothing paints over the panel's bottom.
fn panel_bottom() -> f32 {
    let window_bottom = 800.0;
    crate::scenario::rect_of("status:bar").map(|r| r.top()).unwrap_or(window_bottom)
}

/// The app the card was reported on: the status bar on, at the card's 1401 x 800. The bar is what
/// the panel's content stopped short of (its top edge is the painted panel's bottom), so a handle
/// under it is a handle a click would never reach.
fn reported_window(h: &mut crate::scenario::Harness) {
    h.call("ui.prefs", json!({ "status_bar": true }));
    h.call("ui.resize", json!({ "width": 1401, "height": 800 }));
    h.frames(3);
    let bar =
        crate::scenario::rect_of("status:bar").expect("the status bar is not drawn, so the panel's bottom edge is not the one the card reported");
    assert_eq!((bar.left(), bar.right(), bar.bottom()), (0.0, 1401.0, 800.0), "the bar is not the window's bottom edge: {bar:?}");
}

/// Open the picker on `slot` from the panel. A pocket below the panel's bottom edge names no
/// Library handle at all (it is scrolled out), so the panel is scrolled first — the same thing an
/// operator does before clicking it.
fn open_picker(h: &mut crate::scenario::Harness, slot: i64) {
    let name = format!("manufacture:t{slot}:library");
    // The popup stays open over a family chip and over a refused pick, and the button toggles:
    // clicking it again would close the picker this test is about to use.
    if h.app.manufacture.picker == Some(slot) {
        return;
    }
    let mut steps = 0;
    for _ in 0..40 {
        if handle_at(h, &name).is_some() {
            break;
        }
        h.call("ui.scroll", json!({ "x": 1180.0, "y": 420.0, "delta": -110 }));
        h.frames(1);
        steps += 1;
    }
    let at = handle_at(h, &name);
    click_handle(h, &name);
    assert!(
        !picker_names().is_empty(),
        "clicking {name} (after {steps} scroll steps, at {at:?}) opened no picker: picker={:?}, status={:?}, error={:?}, last_click={:?}",
        h.app.manufacture.picker,
        h.app.manufacture.status,
        h.app.manufacture.error,
        h.app.last_click
    );
    assert_eq!(h.app.manufacture.picker, Some(slot), "clicking {name} opened the picker of another pocket");
}

/// The picker's own controls are named where they really are: with the picker open on the last
/// pocket of a full rack at the card's 1401 x 800, nothing it publishes is outside the frame it
/// painted or under the window's bottom edge, and the point a chip names is a point the chip
/// answers at — the pick lands, with its preset's numbers.
///
/// The picker is a popup beside the panel (#t_b6b2a775), not a row of it: the promise is that a
/// handle lands inside the surface the picker painted, and that surface is inside the room the
/// app's own chrome leaves — above the status bar, on the window — not that it is inside the
/// panel's rect, which it deliberately is not.
#[test]
fn the_picker_is_a_popup_in_the_work_area_and_its_chips_answer_where_they_say() {
    let mut h = crate::scenario::Harness::new();
    let tool = |n: i64, dia: f64| {
        // A stepover is the radial engagement, so it is at most the cutter's own diameter: the
        // engine refuses anything wider in `cam.job.create`, and a fixture that asks for more is
        // a rack no job can be created from.
        json!({"number": n, "name": format!("T{n}"), "diameter": dia, "shank": 3.175, "flutes": 2,
               "rpm": 15000, "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": dia.min(1.0)})
    };
    plate_job(&mut h, json!([tool(1, 3.175), tool(2, 2.0), tool(3, 1.5)]));
    reported_window(&mut h);
    open_picker(&mut h, 3);

    let frame = picker_frame();
    let bottom = panel_bottom();
    assert!(frame.bottom() <= bottom + 0.5, "the picker paints past the panel's bottom edge: its frame ends at {} > {bottom}", frame.bottom());
    assert!(frame.top() >= 0.0 && frame.left() >= 0.0 && frame.right() <= 1401.0, "the picker is not on the window: {frame:?}");
    // It stands beside the panel, so it never covers the button that opened it or the row under it.
    let button = handle_at(&mut h, "manufacture:t3:library").expect("the Library button");
    assert!(frame.right() <= button[0] as f32, "the picker covers its own button at {button:?}: {frame:?}");
    let named = picker_names();
    assert!(!named.is_empty(), "the picker names nothing at all");
    for (name, at) in &named {
        assert!(frame.contains(*at), "`{name}` is named at {at:?}, outside the frame the picker painted ({frame:?}): {named:?}");
        assert!(at.y < bottom, "`{name}` is named under the panel's bottom edge ({at:?} >= {bottom}): {named:?}");
    }

    // A tool row, and then the preset of the tool the pocket now holds: both land at the point
    // their handle named, on the pocket at the bottom of the rack.
    click_handle(&mut h, "manufacture:libtool:0");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][2]["library"], json!("ball-endmills/makera-metal-1-3mm"), "the row's own point did not pick it: {job}");
    open_picker(&mut h, 3);
    let chips: Vec<(String, egui::Pos2)> = crate::scenario::handles("manufacture:libmat:");
    assert!(!chips.is_empty(), "the picker names no material preset at all");
    assert!(chips.iter().any(|(n, _)| n == "manufacture:libmat:Brass"), "the picked tool names no Brass preset: {chips:?}");
    let frame = picker_frame();
    for (name, at) in &chips {
        assert!(frame.contains(*at), "`{name}` is named at {at:?}, outside the frame the picker painted ({frame:?})");
    }
    click_handle(&mut h, "manufacture:libmat:Brass");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][2]["material"], json!("Brass"), "the chip's own point did not pick it: {job}");
    assert_eq!(job["tools"][2]["library"], json!("ball-endmills/makera-metal-1-3mm"), "the material lost the tool: {job}");
    // Brass's own numbers, not the tool's defaults: 12000 rpm, 500 mm/min, 0.1 mm deep.
    assert_eq!(job["tools"][2]["rpm"], json!(12000.0), "{job}");
    assert_eq!(job["tools"][2]["feed"], json!(500.0), "{job}");
    assert_eq!(job["tools"][2]["stepdown"], json!(0.1), "the pocket kept numbers that are not brass's: {job}");
}

/// The whole of the acceptance: at 1401 x 800, on the last pocket of a three-pocket rack and of a
/// full six, every handle the picker publishes answers at the point it names — a family chip
/// narrows the list, a tool row puts that cutter in the pocket, and a material chip refills the
/// pocket's numbers from its preset — and none of them is named outside the frame it painted.
#[test]
fn every_picker_handle_on_the_last_pocket_answers_where_it_names() {
    for pockets in [3_i64, 6] {
        let mut h = crate::scenario::Harness::new();
        let tool = |n: i64, dia: f64| {
            // At most the cutter's own diameter, as the engine's `cam.job.create` requires.
            json!({"number": n, "name": format!("T{n}"), "diameter": dia, "shank": 3.175, "flutes": 2,
                   "rpm": 15000, "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": dia.min(1.0)})
        };
        let rack: Vec<serde_json::Value> = (1..=pockets).map(|n| tool(n, 1.0 + 0.25 * n as f64)).collect();
        plate_job(&mut h, json!(rack));
        reported_window(&mut h);
        open_picker(&mut h, pockets);

        // Nothing the picker names is off the panel's bottom edge or outside the frame it painted.
        let frame = picker_frame();
        let bottom = panel_bottom();
        assert!(
            frame.bottom() <= bottom + 0.5,
            "{pockets} pockets: the picker paints past the panel's bottom edge: its frame ends at {} > {bottom}",
            frame.bottom()
        );
        assert!(
            frame.top() >= 0.0 && frame.left() >= 0.0 && frame.right() <= 1401.0,
            "{pockets} pockets: the picker is not on the window: {frame:?}"
        );
        let named = picker_names();
        assert!(!named.is_empty(), "{pockets} pockets: the picker names nothing");
        for (name, at) in &named {
            assert!(frame.contains(*at), "{pockets} pockets: `{name}` at {at:?} is outside the frame the picker painted ({frame:?})");
            assert!(at.y < bottom, "{pockets} pockets: `{name}` at {at:?} is under the panel's bottom edge ({bottom})");
        }

        // The family chips: each one narrows the list to its family.
        let families: Vec<String> = named
            .iter()
            .filter(|(n, _)| n.starts_with("manufacture:lib:") && n != "manufacture:lib:all")
            .map(|(n, _)| n["manufacture:lib:".len()..].to_string())
            .collect();
        assert!(!families.is_empty(), "{pockets} pockets: the picker names no family");
        for family in &families {
            click_handle(&mut h, &format!("manufacture:lib:{family}"));
            let now = h.app.manufacture.library.as_ref().map(|l| l.family.clone()).unwrap_or_default();
            assert_eq!(&now, family, "{pockets} pockets: the chip `{family}` did not narrow the list");
        }

        // The tool rows of one family a pocket operation takes, every one of them named.
        click_handle(&mut h, "manufacture:lib:Ball Endmills");
        let rows: Vec<usize> = picker_names()
            .iter()
            .filter(|(n, _)| n.starts_with("manufacture:libtool:"))
            .filter_map(|(n, _)| n.rsplit(':').next().and_then(|i| i.parse().ok()))
            .collect();
        assert!(!rows.is_empty(), "{pockets} pockets: the picker names no tool row");
        let wanted: Vec<String> = {
            let library = h.app.manufacture.library.as_ref().expect("a library");
            library
                .tools
                .iter()
                .filter(|t| t.family == "Ball Endmills")
                .filter(|t| t.diameter > 0.0 && t.kind != "laser")
                .map(|t| t.id.clone())
                .collect()
        };
        let last = (pockets - 1) as usize;
        let first_before = panel_job(&mut h)["tools"][0].clone();
        for i in &rows {
            click_handle(&mut h, &format!("manufacture:libtool:{i}"));
            assert!(h.app.manufacture.error.is_none(), "{pockets} pockets: tool row {i} was refused: {:?}", h.app.manufacture.error);
            let job = panel_job(&mut h);
            assert_eq!(
                job["tools"][last]["library"],
                json!(wanted[*i]),
                "{pockets} pockets: tool row {i} named a point that picked something else: {job}"
            );
            assert!(h.app.manufacture.picker.is_none(), "{pockets} pockets: the picker stayed open over a pocket it changed");
            open_picker(&mut h, pockets);
        }
        // The row was the last pocket's, not the first's or the job's.
        assert_eq!(
            panel_job(&mut h)["tools"][0]["library"],
            first_before["library"],
            "{pockets} pockets: a pick on the last pocket changed the first"
        );

        // The material chips of the cutter that pocket now holds: each lands, and the numbers
        // follow the preset rather than staying the cutter's defaults.
        let materials: Vec<String> =
            crate::scenario::handles("manufacture:libmat:").iter().map(|(n, _)| n["manufacture:libmat:".len()..].to_string()).collect();
        assert!(materials.len() >= 2, "{pockets} pockets: the picked cutter names fewer than two presets: {materials:?}");
        let mut depths: Vec<(String, f64)> = Vec::new();
        for material in &materials {
            click_handle(&mut h, &format!("manufacture:libmat:{material}"));
            assert!(h.app.manufacture.error.is_none(), "{pockets} pockets: the `{material}` preset was refused: {:?}", h.app.manufacture.error);
            let job = panel_job(&mut h);
            let row = &job["tools"][last];
            assert_eq!(row["material"], json!(material), "{pockets} pockets: the `{material}` chip's point did not pick it: {job}");
            depths.push((material.clone(), row["stepdown"].as_f64().unwrap_or(f64::NAN)));
            open_picker(&mut h, pockets);
        }
        assert!(
            depths.iter().any(|(_, d)| *d != depths[0].1),
            "{pockets} pockets: every preset left the pocket's depth of cut the same, so the numbers did not follow the chip: {depths:?}"
        );
    }
}

/// The other half of the card: the picker names the tools it really shows, and no others. The
/// library is 124 tools in a 150 pt window, and the list remembers where it was left — a handle
/// for a row scrolled out of that window is a click target that lands on nothing at all, which is
/// what "picking a tool changes nothing" looked like from outside.
#[test]
fn the_picker_opens_at_its_top_and_names_only_the_tools_its_window_shows() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "name": "T1", "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 15000,
                "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": 3}]),
    );
    h.call("ui.resize", json!({ "width": 1401, "height": 800 }));
    h.frames(3);
    click_handle(&mut h, "manufacture:t1:library");
    click_handle(&mut h, "manufacture:lib:Ball Endmills");
    let named = libtool_indices();
    assert!(named.contains(&0), "the picker opens at its own top: {named:?}");
    assert!(named.len() < 124, "all 124 tools are click targets although the window shows a few rows: {}", named.len());

    // Scroll the list: the rows that leave the window stop being click targets, so a script
    // cannot pick a tool that is not on screen and be told the click landed.
    let at = crate::scenario::handle_at("manufacture:libtool:3").expect("the fourth row");
    h.call("ui.scroll", json!({ "x": at.x, "y": at.y, "delta": -140 }));
    h.frames(2);
    let scrolled = libtool_indices();
    assert!(!scrolled.contains(&0), "a row scrolled out of the window is still named: {scrolled:?}");
    assert!(scrolled.iter().min().is_some_and(|first| *first > 0), "{scrolled:?}");

    // A name is a promise: the last row the list still names can be clicked where the handle
    // says, even where the window cuts the row in half — that is the row under the edge whose
    // centre is off the list, and the one a script used to get wrong.
    let last = *scrolled.last().expect("a row to click");
    click_handle(&mut h, &format!("manufacture:libtool:{last}"));
    let job = panel_job(&mut h);
    let family = job["tools"][0]["library"].as_str().unwrap_or_default().to_string();
    assert!(family.starts_with("ball-endmills/"), "the named row was not where the handle said: {job}");
    assert!(h.app.manufacture.picker.is_none(), "the picker stayed open over a pocket it changed");

    // Closing and reopening it brings the list back to its own top: the pick that follows is the
    // library's first tool, at a place the operator can see and click.
    click_handle(&mut h, "manufacture:t1:library");
    let reopened = libtool_indices();
    assert!(reopened.contains(&0), "the reopened picker is still scrolled away from its top: {reopened:?}");
    click_handle(&mut h, "manufacture:libtool:0");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][0]["library"], json!("ball-endmills/makera-metal-1-3mm"), "the pick did not land: {job}");
}

/// The popup's own cost is the window's, not the family's (#t_47b067ab).
///
/// The whole library is 124 millable tools in a list that shows a dozen rows, and the picker used
/// to build a `selectable_label` and a handle for every one of them on every frame. `show_rows`
/// lays out the rows its window shows and nothing else: with the whole library listed, the rows it
/// names still fit on one screen, the labels are built once when the family changes and not once a
/// frame, and the rows it does name are still the row at their own index.
#[test]
fn an_open_picker_lays_out_only_the_rows_its_window_shows_and_labels_them_once() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "name": "T1", "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 15000,
                "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": 3}]),
    );
    h.call("ui.resize", json!({ "width": 1401, "height": 800 }));
    h.frames(3);
    click_handle(&mut h, "manufacture:t1:library");

    let library = h.app.manufacture.library.as_ref().expect("the library the session read");
    let listed = library.rows().len();
    assert!(listed > 100, "the whole library is not on offer ({listed} tools), so this proves nothing about a long list");
    let named = libtool_indices();
    assert!(!named.is_empty(), "the picker named no row at all");
    assert!(named.len() * 4 < listed, "the picker laid out {} of {listed} rows: it is still building the whole family every frame", named.len());
    assert_eq!(named.iter().min(), Some(&0), "the rows it names are not the ones at the top of the list: {named:?}");

    // Every named row is inside the popup it was named in, and no two rows share a slot.
    let frame = picker_frame();
    let mut ys: Vec<f32> = Vec::new();
    for i in &named {
        let at = crate::scenario::handle_at(&format!("manufacture:libtool:{i}")).expect("a named row");
        assert!(frame.contains(at), "row {i} is named at {at:?}, outside the popup it was drawn in ({frame:?})");
        ys.push(at.y);
    }
    ys.dedup();
    assert_eq!(ys.len(), named.len(), "two rows were named at the same height: {named:?}");

    // Five more frames of the same open picker: the labels are not built again, and the same rows
    // are laid out. That is the whole per-frame cost this card was about.
    let builds = h.app.manufacture.library.as_ref().map(|l| l.builds).unwrap_or_default();
    h.frames(5);
    assert_eq!(
        h.app.manufacture.library.as_ref().map(|l| l.builds).unwrap_or_default(),
        builds,
        "the picker rebuilt its labels while nothing about the family changed"
    );
    assert_eq!(libtool_indices(), named, "the rows the picker lays out moved while nothing changed");

    // A family narrows the list to that family's tools, and the list is rebuilt for it once.
    click_handle(&mut h, "manufacture:lib:Ball Endmills");
    let ball = h.app.manufacture.library.as_ref().map(|l| l.rows().len()).unwrap_or_default();
    assert!(ball > 0 && ball < listed, "the family chip did not narrow the list ({ball} of {listed})");
    // Only the rows the window shows are named, so the narrowed list names the top of its own
    // rows — the family's tools from the first — and never a row of the family it left.
    let narrowed = libtool_indices();
    assert!(!narrowed.is_empty(), "the narrowed family names no row at all");
    assert!(narrowed.len() <= ball, "the narrowed family names {} rows for {ball} tools", narrowed.len());
    assert_eq!(narrowed, (0..narrowed.len()).collect::<Vec<usize>>(), "the narrowed family's rows are not the top of its own list: {narrowed:?}");
    assert_eq!(
        h.app.manufacture.library.as_ref().map(|l| l.builds).unwrap_or_default(),
        builds + 1,
        "a family change is one rebuild of the labels, not one per frame"
    );
}

/// The library is read beside the window, not on the frame that first wants it (#t_47b067ab).
///
/// `tool.library` answers with 209 kB for the 126 tools this build ships, which is 45-65 ms spent
/// on the frame that first drew the Setup page — exactly when the page looks like it has hung. The
/// read is started once, on a worker, and taken up when it lands: the frame that starts it does
/// not wait, and the frame after it has the library.
#[test]
fn the_tool_library_is_read_beside_the_window_and_taken_up_when_it_lands() {
    let ctx = egui::Context::default();
    crate::fonts::setup_bundled_fonts(&ctx);
    let mut app = SolveApp::new(solidcraft_engine::Session::default(), crate::Services::default());
    // Nothing is read for a session that never opens CAM: the catalogue is the picker's.
    library_tick(&mut app, &ctx);
    assert!(app.manufacture.reading.is_none() && app.manufacture.library.is_none(), "the library was read for a workspace nobody opened");
    app.ui.tab = crate::workspace::MANUFACTURE_TAB.to_string();
    library_tick(&mut app, &ctx);
    assert!(app.manufacture.library.is_none(), "the first frame read the whole catalogue on the window's own thread");
    assert!(app.manufacture.reading.is_some(), "no read was started at all");
    library_wait(&mut app);
    let tools = app.manufacture.library.as_ref().map(|l| l.tools.len()).unwrap_or_default();
    assert!(tools > 100, "the read came back with {tools} tools");
    assert!(!app.manufacture.library_missing, "a library that arrived is not a failed read");
    // Once it is here, a frame costs nothing: no second read, no thread, the same library.
    library_tick(&mut app, &ctx);
    assert!(app.manufacture.reading.is_none(), "a second read was started over a library that is here");
    assert_eq!(app.manufacture.library.as_ref().map(|l| l.tools.len()), Some(tools));
}

/// A pick the engine refuses is not a pick that did nothing: the pocket keeps its cutter and the
/// picker stays open, with the engine's reason in the panel's own error line, so the operator can
/// choose another tool instead of clicking a list that closes over a pocket that never changed.
#[test]
fn a_refused_pick_keeps_the_picker_open_beside_the_reason() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "name": "T1", "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 15000,
                "feed": 1800, "plunge": 300, "stepdown": 1, "stepover": 3}]),
    );
    click_handle(&mut h, "manufacture:t1:library");
    click_handle(&mut h, "manufacture:lib:Drill Bits");
    click_handle(&mut h, "manufacture:libtool:0");

    let error = h.app.manufacture.error.clone().expect("the engine's refusal");
    assert!(error.contains("drill"), "{error}");
    assert_eq!(h.app.manufacture.picker, Some(1), "the picker closed over a pocket that did not change");
    assert!(handle_at(&mut h, "manufacture:libtool:0").is_some(), "the list is gone: nothing says the pick was refused");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][0]["diameter"], json!(3.175), "the refused cutter reached the job: {job}");
    assert_eq!(job["tools"][0]["name"], json!("T1"), "{job}");
}

/// The Setup sheet action: it writes the page the command writes, at the path the panel was given,
/// and the panel says where it went.
#[test]
fn the_setup_sheet_action_writes_the_page_the_command_writes() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                              "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}]),
    );
    let dir = scratch_dir("sheet");
    let page = dir.join("setup.html");
    type_in_panel(&mut h, "manufacture:sheet_path", &page.to_string_lossy());
    click_in_panel(&mut h, "manufacture:sheet");
    assert!(page.exists(), "the panel did not write the sheet: {:?}", h.app.manufacture.error);
    let html = std::fs::read_to_string(&page).expect("the page");
    assert!(html.to_lowercase().contains("<html"), "the sheet is not a page");
    assert!(html.contains("T1"), "the sheet does not list the pocket");
    let said = h.app.manufacture.status.clone().unwrap_or_default();
    assert!(said.contains(&page.to_string_lossy().to_string()), "the panel did not say where it wrote it: {said}");
}

/// What a frame of a view advances, and where a step stops: the spread that keeps a missed
/// present from becoming a burst of work (#t_c2b54f61).
#[test]
fn a_step_advances_at_most_one_frames_worth_while_playing() {
    let frame = 1.0 / 60.0;
    let base = step_base_s(frame, 1.0);
    assert!(base >= frame && base < 0.03, "a 60 fps view's step base is {base} s");

    // A normal frame is one step, and the cap does not bind on it: 60 fps playback is untouched.
    assert!((step_end(0.0, frame, Some(base)) - frame).abs() < 1e-12);

    // A frame that took 40 ms — a missed present, 2.5 vsyncs — is spread, not paid for at once.
    let forty = 0.040;
    let first = step_end(0.0, forty, Some(base));
    assert!(first < forty, "a 40 ms frame still went in one step of {first} s");
    assert!(first <= 3.0 * base + 1e-12, "the first step is {} ms of program", first * 1e3);

    // And it is caught up in three steps at most, so the picture never trails by more than that.
    let mut at = 0.0;
    let mut steps = 0;
    while at < forty - 1e-12 {
        at = step_end(at, forty, Some(base));
        steps += 1;
        assert!(steps <= 3, "40 ms of program took {steps} steps");
    }
    assert!((at - forty).abs() < 1e-12);

    // A scrub is one step: the operator asked for one time, once, and no frames are drawing.
    assert!((step_end(0.0, 120.0, None) - 120.0).abs() < 1e-12);

    // A view that has been running at 30 fps is not capped below its own frame: the cap follows
    // the view's period, so the clock can never fall behind it.
    let slow = step_base_s(1.0 / 30.0, 1.0);
    assert!(slow > 1.0 / 30.0, "a 30 fps view's step base is {slow} s");
    assert!((step_end(0.0, 1.0 / 30.0, Some(slow)) - 1.0 / 30.0).abs() < 1e-12);

    // Playback speed scales both: at 4x a frame advances four frames' worth of program.
    let fast = step_base_s(frame, 4.0);
    assert!((fast - 4.0 * base).abs() < 1e-12, "{fast} against {base}");
    assert!((step_end(0.0, 4.0 * frame, Some(fast)) - 4.0 * frame).abs() < 1e-12);

    // High-speed playback (e.g. 60x) with a large deficit must catch up quickly and never
    // throttle below `base`: previously clamping to 0.2 s took 300 steps and left the stock
    // minutes behind the tool.
    let turbo = step_base_s(1.0 / 30.0, 60.0);
    let mut at = 100.0;
    let target = 160.0;
    let mut steps = 0;
    while at < target - 1e-9 {
        let next = step_end(at, target, Some(turbo));
        assert!(next - at >= turbo - 1e-9 || (target - next).abs() < 1e-9, "step shrank below base: {}", next - at);
        at = next;
        steps += 1;
        assert!(steps <= 12, "60x playback deficit took {steps} steps");
    }
    assert!((at - target).abs() < 1e-9);
}

/// The period a step's cap is built from does not believe an idle view: a window that has not
/// drawn for a second must not license a second of program in one step.
#[test]
fn an_idle_gap_does_not_widen_the_step_cap() {
    let base = step_base_s(2.0, 1.0);
    assert!(base <= STEP_MARGIN * STEP_PERIOD_MAX_S + 1e-12, "a 2 s frame gave a step base of {base} s");
    assert!(step_base_s(f64::NAN, 1.0) > 0.0);
    assert!(step_base_s(0.0, 1.0) > 0.0);
}
/// The panel's own notes: the refusals the rack can see before it posts, so an operator is told
/// what the command would say without having to press anything.
#[test]
fn the_rack_notes_name_the_rack_it_cannot_post() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                              "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}]),
    );
    // No pockets at all: a job cuts with at least one tool.
    h.app.manufacture.setup_form.tools.clear();
    let notes = rack_notes(&h.app.manufacture, 6);
    assert!(notes.iter().any(|n| n.contains("at least one tool")), "{notes:?}");

    // A pocket used twice, and more rows than the machine has pockets.
    let mut row = ToolRow::default();
    row.slot = "1".to_string();
    h.app.manufacture.setup_form.tools = vec![row.clone(), row.clone(), row.clone(), row.clone(), row.clone(), row.clone(), row.clone()];
    let notes = rack_notes(&h.app.manufacture, 6);
    assert!(notes.iter().any(|n| n.contains("used twice")), "{notes:?}");
    assert!(notes.iter().any(|n| n.contains("7 > 6")), "{notes:?}");

    // An operation left in a pocket the form no longer holds, named with the operation's id so the
    // operator knows which card to re-tool.
    h.app.manufacture.job = Some(json!({"tools": [], "operations": [{"id": "rough", "slot": 4}]}));
    let notes = rack_notes(&h.app.manufacture, 6);
    assert!(notes.iter().any(|n| n.contains("`rough`") && n.contains("T4")), "{notes:?}");
} // ---------------------------------------------------------------- picking a region

fn ok_of(v: &Value) -> bool {
    v["ok"].as_bool().or_else(|| v["result"]["ok"].as_bool()).unwrap_or(false)
}

/// The reply of a control call, whether the method wraps it in `result` or not.
fn body(v: Value) -> Value {
    v.get("result").cloned().unwrap_or(v)
}

/// Where a loop's handle was drawn last frame.
fn loop_at(h: &mut crate::scenario::Harness, n: u64) -> [f64; 2] {
    let list = body(h.call("ui.handles", json!({ "prefix": "manufacture:loop:" })));
    let hit = list
        .as_array()
        .and_then(|a| a.iter().find(|r| r["name"] == json!(format!("manufacture:loop:{n}"))))
        .unwrap_or_else(|| panic!("no handle for loop {n} in {list}"));
    [hit["x"].as_f64().expect("x"), hit["y"].as_f64().expect("y")]
}

/// Where a named button was drawn last frame (the panel's own handles, not a loop's).
fn button_at(h: &mut crate::scenario::Harness, name: &str) -> [f64; 2] {
    let list = body(h.call("ui.handles", json!({ "prefix": "manufacture:" })));
    let hit = list.as_array().and_then(|a| a.iter().find(|r| r["name"] == json!(name))).unwrap_or_else(|| panic!("no handle `{name}` in {list}"));
    [hit["x"].as_f64().expect("x"), hit["y"].as_f64().expect("y")]
}

/// The strokes in the last frame that are exactly `color`: the accent a picked region is drawn in,
/// counted so that "the picture changed" is a number rather than an opinion.
fn strokes_in(shapes: &[egui::epaint::ClippedShape], color: egui::Color32) -> usize {
    fn walk(shape: &egui::Shape, color: egui::Color32, n: &mut usize) {
        match shape {
            egui::Shape::LineSegment { stroke, .. } => {
                if stroke.color == color {
                    *n += 1;
                }
            }
            egui::Shape::Path(p) => {
                if matches!(p.stroke.color, egui::epaint::ColorMode::Solid(c) if c == color) {
                    *n += 1;
                }
            }
            egui::Shape::Vec(v) => {
                for s in v {
                    walk(s, color, n);
                }
            }
            _ => {}
        }
    }
    let mut n = 0;
    for c in shapes {
        walk(&c.shape, color, &mut n);
    }
    n
}

/// A 60 x 40 x 8 plate with a 20 x 20 pocket in the middle of its top face, a job on that face and
/// one whole-face pocket operation: two loops, and the operation on neither of them yet.
fn plate_with_a_pocket_job(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Plate"})).expect("a plate");
    h.app.run("solid.box", json!({"length": 20, "width": 20, "height": 6, "corner": [20, 10, 5], "body_name": "Pocket"})).expect("a pocket");
    h.app.run("solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"})).expect("the pocket cut");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: "Plate".to_string() }];
    h.app
        .run("cam.job.create", json!({"tool_diameter": 3.175, "rpm": 9000, "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}))
        .expect("a job");
    h.app.run("cam.toolpath.add", json!({"op": "pocket", "depth": 3.5})).expect("a pocket op");
}

#[test]
fn a_click_on_a_loop_binds_it_to_the_operation_and_the_frame_says_so() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    h.call("ui.manufacture", json!({"enter": true, "panel": "toolpaths"}));
    h.frames(4);

    // The region layer is what makes the picking surface exist, and it is on by default.
    let view = h.call("engine.execute", json!({"command": "cam.view", "params": {}}))["result"].clone();
    assert_eq!(view["region"], json!(true), "the region layer is on: {view}");
    // The toolpaths off: the accent is then the region's own colour and nothing else is drawn in
    // it, so the count below is the highlight rather than the number of moves.
    h.call("engine.execute", json!({"command": "cam.view", "params": {"toolpaths": false}}));
    h.frames(3);

    // Both of the face's loops are on screen, and the operation starts on the whole face.
    let job = h.app.run("cam.job", json!({})).expect("the job");
    assert_eq!(job["job"]["loops"].as_array().map(Vec::len), Some(2), "the outline and the mouth: {job}");
    assert_eq!(job["job"]["operations"][0]["region"]["kind"], "face", "before the click: {job}");
    let outline = loop_at(&mut h, 1);
    let before = h.call("ui.handles", json!({"prefix": "manufacture:region"}));
    let mouth = loop_at(&mut h, 2);
    assert!((outline[0] - mouth[0]).abs() + (outline[1] - mouth[1]).abs() > 20.0, "the two spots are distinct: {outline:?} {mouth:?}");

    let accent = solidcraft_theme::Tokens::get().warning;
    h.frames(2);
    let before = strokes_in(&h.shapes, accent);

    // The click: the pointer goes down and up on the pocket's mouth, inside the canvas.
    let reply = h.call("ui.click", json!({"x": mouth[0], "y": mouth[1]}));
    assert!(ok_of(&reply), "the click landed: {reply}");
    h.frames(4);

    let after = h.app.run("cam.job", json!({})).expect("the job");
    assert_eq!(
        after["job"]["operations"][0]["region"]["kind"], "loops",
        "the click bound loop 2: {after}; panel error {:?}, status {:?}",
        h.app.manufacture.error, h.app.manufacture.status
    );
    assert_eq!(after["job"]["operations"][0]["region"]["loops"], json!([2]), "{after}");
    let area = after["job"]["operations"][0]["region"]["area"].as_f64().expect("an area");
    assert!((area - 400.0).abs() < 1.0, "the region is the 20 x 20 mouth, not {area}");

    // The frame changed with it: the picked loop is now drawn in the accent, which it was not.
    let picked = strokes_in(&h.shapes, accent);
    assert!(picked > before, "the highlight is in the frame: {picked} accent strokes, {before} before");
    // And the panel's own line names the loop it bound, so the panel and the plan agree.
    let said = h.app.manufacture.status.clone().unwrap_or_default();
    assert!(said.contains('2'), "the panel says which loop it bound: {said:?}");

    // A click on the card's `whole face` button puts the operation back on all of it. (The canvas
    // binds a loop; undoing that is a button, because on a face with a pocket in the middle the
    // only place that means "the face" is the ring, which may be a few dozen pixels wide.)
    let op_id = h.app.run("cam.job", json!({})).expect("the job")["job"]["operations"][0]["id"].as_str().unwrap_or_default().to_string();
    // The card sits at the bottom of the toolpaths column: a button below the fold names a point the
    // window does not have, so the panel is scrolled to it first — what an operator does before the
    // click that puts the operation back on the whole face.
    scroll_panel_to(&mut h, &format!("manufacture:region_face:{op_id}"));
    let back_at = button_at(&mut h, &format!("manufacture:region_face:{op_id}"));
    let reply = h.call("ui.click", json!({"x": back_at[0], "y": back_at[1]}));
    assert!(ok_of(&reply), "the second click landed: {reply}");
    h.frames(4);
    let cleared = h.app.run("cam.job", json!({})).expect("the job");
    let seen = body(h.call("ui.handles", json!({"prefix": "manufacture:region"})));
    assert_eq!(
        cleared["job"]["operations"][0]["region"]["kind"], "face",
        "the whole face again: at {outline:?}, hit handle {seen}, panel error {:?}, status {:?}",
        h.app.manufacture.error, h.app.manufacture.status
    );
    assert_eq!(cleared["job"]["operations"][0]["region"]["loops"], json!([]), "{cleared}");
    h.frames(2);
    assert_eq!(strokes_in(&h.shapes, accent), before, "and the highlight went with it");
}

#[test]
fn the_region_layer_off_means_no_picking_surface_and_the_click_changes_nothing() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    h.call("ui.manufacture", json!({"enter": true, "panel": "toolpaths"}));
    h.frames(4);
    let before = h.call("ui.handles", json!({"prefix": "manufacture:region"}));
    let mouth = loop_at(&mut h, 2);
    // Off: the face is drawn as the workspace drew it before regions existed.
    h.call("engine.execute", json!({"command": "cam.view", "params": {"region": false}}));
    h.frames(3);
    let list = body(h.call("ui.handles", json!({"prefix": "manufacture:loop:"})));
    assert_eq!(list.as_array().map(Vec::len), Some(0), "no loop handles with the layer off: {list}");
    // A click where the loop's handle was is a click on the canvas and nothing else: no operation
    // is narrowed by a picture that is not drawn.
    let before = h.app.run("cam.job", json!({})).expect("the job");
    body(h.call("ui.click", json!({"x": mouth[0], "y": mouth[1]})));
    h.frames(3);
    let after = h.app.run("cam.job", json!({})).expect("the job");
    assert_eq!(after["job"]["operations"], before["job"]["operations"], "the click should not reach the job: {after}");
}
/// A 60 x 40 x 8 plate with a 20 x 20 pocket in it, and two pockets on the top face: one narrowed
/// to the pocket's mouth (loop 2) and one skimming the whole face. Two operations' worth of moves
/// on one face — the frame that shows whether the annotations collide.
fn plate_with_two_pockets(h: &mut crate::scenario::Harness) {
    plate_with_a_pocket_job(h);
    h.app.run("cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": {"loops": [2]}})).expect("a pocket narrowed to the mouth");
    h.app.run("cam.toolpath.add", json!({"op": "pocket", "depth": 0.5})).expect("a skim");
    // The viewport binds a region to the operation the list is *showing*, so the narrowed one is
    // picked — that is what a click on its card in the panel sets, and what makes the highlight
    // (and its veil) appear at all.
    let narrowed = h.app.run("cam.job", json!({})).expect("the job")["job"]["operations"][1]["id"].as_str().map(str::to_string);
    h.app.manufacture.current_op = narrowed;
}

/// The last frame's shapes as one flat list, in the order they paint: `Shape::Vec` unwrapped, so a
/// shape being inside a container never reads as "drawn first".
fn painted(shapes: &[egui::epaint::ClippedShape]) -> Vec<egui::Shape> {
    fn walk(s: &egui::Shape, out: &mut Vec<egui::Shape>) {
        match s {
            egui::Shape::Vec(v) => {
                for s in v {
                    walk(s, out);
                }
            }
            other => out.push(other.clone()),
        }
    }
    let mut out = Vec::new();
    for c in shapes {
        walk(&c.shape, &mut out);
    }
    out
}

/// The frame's two-point strokes of exactly `color`, with the index each painted at.
fn segments_in(shapes: &[egui::epaint::ClippedShape], color: egui::Color32) -> Vec<(usize, egui::Pos2, egui::Pos2)> {
    painted(shapes)
        .iter()
        .enumerate()
        .filter_map(|(i, s)| match s {
            egui::Shape::LineSegment { points, stroke } if stroke.color == color => Some((i, points[0], points[1])),
            egui::Shape::Path(p) if matches!(p.stroke.color, egui::epaint::ColorMode::Solid(c) if c == color) && p.points.len() == 2 => {
                Some((i, p.points[0], p.points[1]))
            }
            _ => None,
        })
        .collect()
}

/// The operation callouts on the last frame: the box painted in the callout's own fill, and the
/// text that box carries.
fn callouts(shapes: &[egui::epaint::ClippedShape]) -> Vec<(egui::Rect, String)> {
    let flat = painted(shapes);
    let fill = egui::Color32::from_rgba_unmultiplied(14, 16, 22, 235);
    let texts: Vec<(egui::Rect, String)> = flat
        .iter()
        .filter_map(|s| match s {
            egui::Shape::Text(t) => Some((egui::Rect::from_min_size(t.pos, t.galley.size()), t.galley.text().to_owned())),
            _ => None,
        })
        .collect();
    flat.iter()
        .filter_map(|s| match s {
            egui::Shape::Rect(r) if r.fill == fill => Some(r.rect),
            _ => None,
        })
        .map(|b| {
            let text = texts.iter().find(|(r, _)| b.contains_rect(*r)).map(|(_, t)| t.clone()).unwrap_or_default();
            (b, text)
        })
        .collect()
}

/// The tool's chips on the last frame: the monospaced label the cutter is drawn with. A person reads
/// these to know which ATC pocket the cutter came out of.
fn tool_chips(shapes: &[egui::epaint::ClippedShape]) -> Vec<(egui::Rect, String)> {
    painted(shapes)
        .iter()
        .filter_map(|s| match s {
            egui::Shape::Text(t) => {
                let mono = t.galley.job.sections.first().is_some_and(|s| s.format.font_id.family == egui::FontFamily::Monospace);
                let text = t.galley.text().to_owned();
                (mono && text.starts_with('T')).then(|| (egui::Rect::from_min_size(t.pos, t.galley.size()), text))
            }
            _ => None,
        })
        .collect()
}

/// A stroke's own bounding box: the coarse test, which is the one that matters here — a callout is
/// placed clear of the *box* its operation's moves cover, so no move of that operation can reach it
/// even by its bounding box.
fn stroke_box(a: egui::Pos2, b: egui::Pos2) -> egui::Rect {
    egui::Rect::from_two_pos(a, b)
}

#[test]
fn the_frame_is_painted_in_the_layers_it_declares() {
    let mut h = crate::scenario::Harness::new();
    plate_with_two_pockets(&mut h);
    h.call("ui.manufacture", json!({"enter": true, "panel": "toolpaths"}));
    h.frames(4);
    let order = h.app.manufacture.paint_order.clone();
    assert!(order.windows(2).all(|w| w[0] < w[1]), "the passes read in `Paint` order: {order:?}");
    let at = |p: Paint| order.iter().position(|q| *q == p).unwrap_or_else(|| panic!("{p:?} is not in {order:?}"));
    assert!(at(Paint::Region) < at(Paint::Paths), "the region is under the work: {order:?}");
    assert!(at(Paint::Paths) < at(Paint::Tool), "the cutter is over the path it is on: {order:?}");
    assert!(at(Paint::Tool) < at(Paint::Furniture), "the legend is over the work: {order:?}");
    assert!(at(Paint::Furniture) < at(Paint::Callouts), "the callouts are last: {order:?}");
}

#[test]
fn the_region_highlight_is_painted_under_the_toolpaths() {
    let mut h = crate::scenario::Harness::new();
    plate_with_two_pockets(&mut h);
    h.call("ui.manufacture", json!({"enter": true, "panel": "toolpaths"}));
    h.frames(4);
    let t = solidcraft_theme::Tokens::get();
    // The veil over the region, and the moves inside it. The veil's own colour is the warning tone
    // at a fifth, which nothing else in the frame is painted in.
    let veil = segments_in(&h.shapes, t.warning.gamma_multiply(0.20));
    let moves = segments_in(&h.shapes, t.accent);
    assert!(!veil.is_empty(), "the targeted region is veiled");
    assert!(!moves.is_empty(), "the toolpaths are in the frame");
    let last_veil = veil.iter().map(|(i, _, _)| *i).max().unwrap_or(0);
    let first_move = moves.iter().map(|(i, _, _)| *i).min().unwrap_or(0);
    assert!(last_veil < first_move, "the veil is under the moves: veil up to {last_veil}, moves from {first_move}");
}

#[test]
fn a_callout_is_placed_off_the_cut_it_names() {
    let mut h = crate::scenario::Harness::new();
    plate_with_two_pockets(&mut h);
    h.call("ui.manufacture", json!({"enter": true, "panel": "toolpaths"}));
    h.frames(4);
    let notes = callouts(&h.shapes);
    let ops = h.app.run("cam.job", json!({})).expect("the job")["job"]["operations"].as_array().map(Vec::len).unwrap_or(0);
    assert_eq!(notes.len(), ops, "one callout per operation: {notes:?}");
    assert!(notes.len() >= 2, "the frame has more than one operation to place: {notes:?}");
    for (b, text) in &notes {
        assert!(!text.is_empty(), "the box at {b:?} carries the operation it names");
        assert!(text.starts_with("pocket-"), "and names a pocket: {text:?}");
    }
    // No two cross: a label drawn through another label is a label nobody can read.
    for (i, (a, an)) in notes.iter().enumerate() {
        for (b, bn) in notes.iter().skip(i + 1) {
            assert!(!a.intersects(*b), "`{an}` and `{bn}` overlap: {a:?} {b:?}");
        }
    }
    // And neither sits on the moves it names, nor on any other operation's moves.
    let t = solidcraft_theme::Tokens::get();
    for (box_, text) in &notes {
        for (_, a, b) in segments_in(&h.shapes, t.accent) {
            assert!(!box_.intersects(stroke_box(a, b)), "`{text}` sits on a toolpath: {box_:?} against {a:?}-{b:?}");
        }
    }
}

#[test]
fn a_callout_never_covers_the_tools_chip() {
    let mut h = crate::scenario::Harness::new();
    plate_with_two_pockets(&mut h);
    h.call("ui.manufacture", json!({"enter": true, "panel": "toolpaths"}));
    h.frames(4);
    let notes = callouts(&h.shapes);
    let chips = tool_chips(&h.shapes);
    assert!(!chips.is_empty(), "the cutter is labelled");
    for (chip, what) in &chips {
        for (box_, text) in &notes {
            assert!(!box_.intersects(*chip), "`{text}` covers the tool's chip `{what}` at {chip:?}: {box_:?}");
        }
    }
}
/// A rotary job's path says which index every move runs at, so the playback turns with the
/// program instead of pressing four faces into one height map. A path that is not indexed — every
/// flat job — says nothing, and every viewer that existed before an index did is unchanged.
#[test]
fn a_rotary_path_carries_the_index_of_every_move() {
    let v = serde_json::json!({
        "moves": [
            {"start": null, "end": [0.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
             "op": "face-1", "slot": 1, "radius": 1.5875, "a": 0.0},
            {"start": [0.0, 0.0, 1.0], "end": [1.0, 0.0, -1.0], "kind": "feed", "feed": 900.0, "seconds": 0.2,
             "op": "face-1", "slot": 1, "radius": 1.5875, "a": 0.0},
            {"start": [1.0, 0.0, -1.0], "end": [2.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
             "op": "face-2", "slot": 1, "radius": 1.5875, "a": 90.0}
        ],
        "seconds": 0.4, "clock": "0s", "tool_radius": 1.5875, "cut_z": -1.0
    });
    let path = Path::parse(&v).expect("a path");
    assert_eq!(path.index, vec![0.0, 0.0, 90.0]);
    assert_eq!(path.index_at(0.05), Some(0.0), "the first face before the turn");
    assert_eq!(path.index_at(0.35), Some(90.0), "the second face after it");
    // Not indexed: no `a` on any move, and the viewer asks the axis nothing.
    let v = serde_json::json!({
        "moves": [
            {"start": null, "end": [0.0, 0.0, 1.0], "kind": "rapid", "feed": 2000.0, "seconds": 0.1,
             "op": "face-1", "slot": 1, "radius": 1.5875}
        ],
        "seconds": 0.1, "clock": "0s", "tool_radius": 1.5875, "cut_z": 0.0
    });
    let path = Path::parse(&v).expect("a path");
    assert!(path.index.is_empty(), "a flat job's path says nothing about an axis");
    assert_eq!(path.index_at(0.05), None);
}

/// Every drawn text on the last frame, for the assertions below: a label is one accesskit node
/// with the whole string on it, so "is the reason on screen" is a substring question.
fn drawn_text(h: &crate::scenario::Harness) -> Vec<String> {
    h.output
        .accesskit_update
        .as_ref()
        .map(|tree| tree.nodes.iter().filter_map(|(_, n)| n.label().or(n.value()).map(str::to_string)).collect())
        .unwrap_or_default()
}

fn drawn(h: &crate::scenario::Harness, needle: &str) -> bool {
    drawn_text(h).iter().any(|text| text.contains(needle))
}

/// The bug this card exists for: `cam.plan` writes a paragraph for every feature it refuses, and
/// the panel printed `2 not planned`. The report keeps the planner's own words — both halves of
/// each refusal, and the warnings that are decisions rather than refusals — and the coverage line
/// that says how much of the job they are missing from.
#[test]
fn the_plan_report_keeps_each_refusal_and_warning_and_never_a_bare_count() {
    let plan = json!({
        "ops": [
            {"id": "plan-1-face", "kind": "face", "stage": "single"},
            {"id": "plan-2-pocket", "kind": "pocket", "stage": "rough"},
            {"id": "plan-3-pocket", "kind": "pocket", "stage": "finish"},
        ],
        "skipped": [{
            "feature": "the Ø26.6 opening at (0.00, -0.00) on the part",
            "why": "it is Ø26.6 wide and the widest cutter mounted is T1 (Ø3.175): load one with `cam.tools.set`, or clear it as a pocket by hand",
        }],
        "warnings": ["the two Ø2.5 holes are planned as a pocket on T1, one roughing pass and one finishing pass"],
    });
    let report = plan_report(&plan);
    // Two features, not three operations: the finishing pass is the second half of the pocket.
    assert_eq!(report.coverage, "2 of 3 features planned");
    assert_eq!(report.skipped.len(), 1);
    assert_eq!(report.skipped[0].0, "the Ø26.6 opening at (0.00, -0.00) on the part");
    assert_eq!(
        report.skipped[0].1,
        "it is Ø26.6 wide and the widest cutter mounted is T1 (Ø3.175): load one with `cam.tools.set`, or clear it as a pocket by hand",
        "the planner's reason is printed whole, not summarised"
    );
    assert_eq!(
        report.warnings,
        vec!["the two Ø2.5 holes are planned as a pocket on T1, one roughing pass and one finishing pass".to_string()],
        "a warning carries a decision worth knowing, not only a refusal"
    );
    // A cell with nothing to cut is not "0 of 0 features planned".
    let report = plan_report(&json!({"ops": [], "skipped": [], "warnings": []}));
    assert_eq!(report.coverage, "nothing on this face needs cutting");
}

/// A plan that refused nothing gets no section at all: no heading over an empty list, and no "0".
#[test]
fn a_plan_with_no_refusals_draws_no_empty_section() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(3);
    // The proposal on screen, with both features planned and nothing refused.
    h.app.manufacture.plan = Some(json!({
        "body": "Plate",
        "face": 0,
        "ops": [
            {"id": "plan-1-pocket", "kind": "pocket", "stage": "single", "reason": "the 20 x 20 pocket is 3.5 mm deep", "tool": 1, "passes": 3, "depth": 3.5, "clock": "0m 40s", "state": "proposed", "alternatives": []},
            {"id": "plan-2-drill", "kind": "drill", "stage": "single", "reason": "two Ø3.175 holes", "tool": 1, "passes": 2, "depth": 8.0, "clock": "0m 20s", "state": "proposed", "alternatives": []},
        ],
        "skipped": [],
        "warnings": [],
        "clock": "1m 00s",
    }));
    h.frames(3);
    assert!(drawn(&h, "2 of 2 features planned"), "the coverage line names the whole job: {:?}", drawn_text(&h));
    assert!(!drawn(&h, "Not planned, and why"), "no heading over an empty list: {:?}", drawn_text(&h));
}

/// A 60 x 40 x 8 plate with a 0.1 mm wide slot cut through it, a job on its top face, and a rack
/// of one Ø3.175 mill. No cutter in the library is narrow enough to enter that slot — the
/// narrowest is Ø0.2, whose half-width is 0.1 mm, against the slot's 0.05 mm — so the planner has
/// to refuse it whatever it proposes elsewhere. That is the shape the card is about: a plan that
/// covers part of the part, and a reason the operator has to be able to read.
fn plate_with_a_slot_no_cutter_fits(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Plate"})).expect("a plate");
    h.app.run("solid.box", json!({"length": 0.1, "width": 20, "height": 12, "corner": [30, 10, -2], "body_name": "Slot"})).expect("the slot");
    h.app.run("solid.combine", json!({"target": "Plate", "tools": ["Slot"], "operation": "cut"})).expect("the slot cut");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: "Plate".to_string() }];
    h.app
        .run("cam.job.create", json!({"tool_diameter": 3.175, "rpm": 9000, "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}))
        .expect("a job");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
}

/// Pressing Plan draws the planner's explanation of every feature it left out, in full, without a
/// second click: this is the card's whole point, and a count would pass a test that only looked
/// for the number.
///
/// How many features a plan refuses is the planner's business, and two cards beside this one are
/// changing it — so this holds the panel to what the card owns: every feature and every sentence
/// the planner returned is on screen, with the coverage line above them, whatever the count is.
#[test]
fn pressing_plan_draws_every_refusal_and_warning_the_planner_gave() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_slot_no_cutter_fits(&mut h);
    click_handle(&mut h, "manufacture:plan");
    h.frames(3);

    let plan = h.app.manufacture.plan.clone().expect("the card holds the proposal");
    let report = plan_report(&plan);
    assert!(!report.skipped.is_empty(), "this part's slot is narrower than the narrowest cutter made, so the plan has to refuse it: {plan}");
    // The whole report is on screen, not a count of it: the planner's feature names and its
    // reasons, whole, and the decisions in `warnings` the same way.
    assert!(drawn(&h, "Not planned, and why"), "the refusals have a heading: {:?}", drawn_text(&h));
    for (feature, why) in &report.skipped {
        assert!(!why.is_empty(), "the planner wrote a reason for `{feature}`");
        assert!(drawn(&h, feature), "`{feature}` is on screen: {:?}", drawn_text(&h));
        assert!(drawn(&h, why), "the reason for `{feature}` is on screen in full: {:?}\n{why:?}", drawn_text(&h));
    }
    for warning in &report.warnings {
        assert!(drawn(&h, warning), "the warning is on screen in full: {:?}\n{warning:?}", drawn_text(&h));
    }
    // And the line above them says how much of the part that is.
    assert!(drawn(&h, &report.coverage), "`{}` leads the card: {:?}", report.coverage, drawn_text(&h));
    // The status line keeps the same answer, so the panel and the line above it cannot disagree.
    assert_eq!(h.app.manufacture.status.as_deref(), Some(report.coverage.as_str()));
    // Not a count, in any of the shapes the old panel printed.
    for n in 0..=12 {
        assert!(!drawn(&h, &format!("{n} not planned")), "the card fell back to a count: {:?}", drawn_text(&h));
    }
}

/// The refusal and the warning, drawn from a plan the card is holding: the shape `cam.plan`
/// answers with on the E13g lid, and the shape the panel used to reduce to `2 not planned`. One of
/// each is the smallest case that can catch the panel dropping either list again.
#[test]
fn the_plan_card_prints_a_refusal_and_a_warning_in_full() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(3);
    let feature = "the Ø26.6 opening at (0.00, -0.00) on the part";
    let why = "it is Ø26.6 wide and the widest cutter mounted is T1 (Ø3.175): load one with `cam.tools.set`, or clear it as a pocket by hand";
    let warning = "the two Ø2.5 holes are planned as a pocket on T1, one roughing pass and one finishing pass";
    h.app.manufacture.plan = Some(json!({
        "body": "Plate",
        "face": 0,
        "ops": [{"id": "plan-1-face", "kind": "face", "stage": "single", "reason": "the blank's top stands above the part, so a facing pass takes 0.50 mm off it", "tool": 1, "passes": 3, "depth": 0.5, "clock": "0m 30s", "state": "proposed", "alternatives": []}],
        "skipped": [{"feature": feature, "why": why}],
        "warnings": [warning],
        "clock": "0m 30s",
    }));
    h.call("ui.resize", json!({ "width": 1600, "height": 1100 }));
    h.frames(3);

    let text = drawn_text(&h);
    assert!(drawn(&h, "1 of 2 features planned"), "the coverage line leads the card: {text:?}");
    assert!(drawn(&h, feature), "the refused feature is named: {text:?}");
    assert!(drawn(&h, why), "the planner's reason is printed whole: {text:?}");
    assert!(drawn(&h, warning), "the warning is printed whole: {text:?}");
    assert!(drawn(&h, "Not planned, and why"), "the refusals have a heading: {text:?}");
    assert!(drawn(&h, "Worth knowing"), "the warning has a heading of its own, not the refusals': {text:?}");
    assert!(!drawn(&h, "1 not planned"), "the card never falls back to a count: {text:?}");
}

/// A plan the engine refuses outright answers with a sentence. It is drawn in the card, in full,
/// and it stays there while the proposal is absent — not a status line the next action overwrites.
#[test]
fn a_refused_plan_keeps_the_engines_sentence_in_the_card() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(3);
    let why = "a 2.5D job machines the top of a part: face 0 points at -Z, so there is nothing above it to cut";
    h.app.manufacture.plan = None;
    h.app.manufacture.plan_error = Some(why.to_string());
    h.frames(3);
    assert!(drawn(&h, "The plan could not be made"), "the card names the refusal: {:?}", drawn_text(&h));
    assert!(drawn(&h, why), "the engine's sentence is on screen in full: {:?}", drawn_text(&h));
    assert!(h.app.manufacture.plan.is_none());
    // A reply that adopts the job clears it with the proposal it belonged to: the refusal described
    // a job that is no longer the one on screen.
    let reply = h.app.run("cam.job", json!({})).expect("the job");
    adopt_job(&mut h.app, &reply);
    h.frames(2);
    assert!(h.app.manufacture.plan_error.is_none());
    assert!(!drawn(&h, "The plan could not be made"), "the refusal goes when the job it described does");
}

/// The card's own part. The E13g lid, imported from the STEP the operator loads (face 26 faces +Z
/// there), gets a job on that face, and Plan is pressed once in the panel — exactly what Austin
/// did. The panel then has to print the planner's whole answer without another click: the coverage
/// line, every feature it refused with its reason, and every warning; and never a bare count.
///
/// What the planner *decides* on this part is another card's contract (two of them were changing
/// it while this landed), so this holds the panel to what this card owns: every sentence the
/// planner returned is on screen in full, whatever it returned.
#[test]
fn pressing_plan_on_the_e13g_lid_draws_the_planners_answer_in_full() {
    let mut h = crate::scenario::Harness::new();
    let step = h.dir.join("E13g_r18_CPVC_head_floor_slot.step");
    std::fs::write(&step, include_bytes!("../../engine/tests/cam/e13g-face26.step")).expect("the STEP writes");
    h.app.run("doc.open", json!({ "path": step.to_string_lossy() })).expect("the STEP opens");
    let insp = h.app.run("document.inspect", json!({})).expect("the part");
    let body = insp["bodies"][0]["name"].as_str().expect("the STEP imports a body").to_string();
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body.clone() }];
    h.app
        .run(
            "cam.job.create",
            json!({
                "face": {"body": body, "index": 26},
                "tools": [
                    {"number": 1, "library": "o-flute-bits/spiral-o-3-175-17mm"},
                    {"number": 2, "library": "drill-bits/2-5-12mm-drill"},
                    {"number": 3, "library": "o-flute-bits/spiral-o-6-22mm-bright"},
                    {"number": 4, "library": "drill-bits/3-175-12mm-drill"}
                ],
                "material": "Softwood",
                "stock": [160.0, 160.0, 26.0],
                "part_offset": [0.0, 0.0, 0.9]
            }),
        )
        .expect("a job on the E13g face 26");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);

    click_handle(&mut h, "manufacture:plan");
    h.frames(3);
    let plan = h.app.manufacture.plan.clone().expect("the panel holds the proposal");
    assert!(h.app.manufacture.plan_error.is_none(), "the E13g lid plans: {:?}", h.app.manufacture.plan_error);
    let report = plan_report(&plan);
    eprintln!("E13g face 26, as the panel prints it: {report:?}");

    let text = drawn_text(&h);
    assert!(drawn(&h, &report.coverage), "the coverage line leads the card: {text:?}");
    for (feature, why) in &report.skipped {
        assert!(!why.is_empty(), "the planner wrote a reason for `{feature}`");
        assert!(drawn(&h, feature), "`{feature}` is on screen: {text:?}");
        assert!(drawn(&h, why), "the reason for `{feature}` is on screen in full: {text:?}");
    }
    for warning in &report.warnings {
        assert!(drawn(&h, warning), "the warning is on screen in full: {text:?}");
    }
    // A plan that refused nothing gets no heading over an empty list, and no "0".
    if report.skipped.is_empty() {
        assert!(!drawn(&h, "Not planned, and why"), "no heading over an empty list: {text:?}");
    }
    for n in 0..=12 {
        assert!(!drawn(&h, &format!("{n} not planned")), "the card fell back to a count: {text:?}");
    }
}

// ---------------------------------------------------------------- the post gate on the POST card

/// The engine's refusal, read back into rows. The classifier is the card's own test — the error
/// names `cam.verify` and a verdict — and it is what separates a check the operator can read and
/// overrule from an export that simply failed (a path, a post, a job).
#[test]
fn a_gate_refusal_is_read_into_one_row_per_finding() {
    let said = "invalid parameters for `cam.gcode.export`: the program was not posted: `cam.verify` says GOUGE — 2 failing findings, and nothing was written. \
                Each one is the operation, the move, how deep it goes and which way, and what to change:
  line 2147, gouge · pocket-1 · move 4121 · 0.40 mm into the part · at (1.20, 0.50, -3.90) · the cutter is below the part's floor — cut to -3.50 mm, the design's floor
  gouge · pocket-2 · move 12 · 1.20 mm into the part · at (2.00, 0.00, -4.70) · the cutter is below the part's floor — cut to -3.50 mm
Fix what is named and post again. To post the program as it stands — the operator is the authority on their own machine — post it with `force: true`: the finding count and the findings are then written into the program's header comment and onto the setup sheet.";
    let gate = gate_refusal(said).expect("the check's own refusal");
    assert_eq!(gate.verdict, "GOUGE");
    assert_eq!(gate.judged, "the program");
    assert_eq!(gate.failures, 2);
    assert_eq!(gate.more, 0);
    assert!(!gate.forced);
    assert_eq!(gate.rows.len(), 2, "{:?}", gate.rows);
    assert_eq!(gate.rows[0].op, "pocket-1");
    assert_eq!(gate.rows[0].step, "move 4121");
    assert_eq!(gate.rows[0].how, "0.40 mm into the part");
    assert_eq!(gate.rows[0].point, "at (1.20, 0.50, -3.90)");
    assert!(gate.rows[0].what.contains("line 2147"), "{:?}", gate.rows[0]);
    assert!(
        gate.rows[0].advice.starts_with("the cutter is below the part's floor") && gate.rows[0].advice.ends_with("the design's floor"),
        "the engine's sentence, whole — its own em dash is not the separator: {:?}",
        gate.rows[0]
    );
    assert_eq!(gate.rows[1].op, "pocket-2");

    // An air cut is a different file from the program it was planned from, and the refusal says so;
    // the row keeps that fact rather than reporting the cutting program as judged.
    let air = said.replace("the program was not posted", "the air cut (every Z word 8.00 mm higher) was not posted");
    assert_eq!(gate_refusal(&air).expect("an air cut's refusal").judged, "the air cut (every Z word 8.00 mm higher)");

    // Everything that is not the check keeps the error line it has always had: a path that cannot be
    // written, a post that does not exist, and the readback's own refusal (a fault in the post, not
    // a finding on the part) — that one points at `force` too, and it is still not a check.
    assert!(gate_refusal("the program could not be written to `/nope/x.nc`: Permission denied").is_none());
    assert!(gate_refusal("the CAM job has no operation yet: add one with `cam.toolpath.add` before posting").is_none());
    assert!(
        gate_refusal(
            "the program was not written: reading the posted text back says it is not the program the plan describes — 2 faults, each naming its line and the move:\n  line 3, G1 X…"
        )
        .is_none(),
        "a readback fault is a fault in the post, not a finding to overrule"
    );
}

/// The card this closes: the check refuses the program, and the operator's own surface both shows
/// the finding — the operation, the move, the depth and the direction, and what to change — and
/// gives them the way past it. One press to see the findings, one press to post over them; the
/// file that results carries the same facts in its header, and the card keeps the marker.
#[test]
fn the_post_card_shows_the_checks_findings_and_posts_anyway() {
    let mut h = crate::scenario::Harness::new();
    // A 60 x 40 x 8 plate with a 20 x 20 pocket, and a whole-face pocket 3.5 mm deep: it cuts the
    // plate's top down past the design's pocket floor, which is a gouge the check has to catch.
    plate_with_a_pocket_job(&mut h);
    let dir = scratch_dir("post-gate");
    let path = dir.join("refused.nc");
    let _ = std::fs::remove_file(&path);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &path.to_string_lossy());

    // The plain press: refused, nothing written, and the findings on the card.
    click_handle(&mut h, "manufacture:export");
    assert!(!path.exists(), "the check refused, so no file was written");
    assert!(h.app.manufacture.error.is_none(), "a refusal is not an unexplained export error: {:?}", h.app.manufacture.error);
    let gate = h.app.manufacture.gate.clone().expect("the card holds the refusal");
    assert!(!gate.forced, "nothing has been posted yet: {gate:?}");
    assert_eq!(gate.verdict, "GOUGE", "{gate:?}");
    assert!(gate.failures >= 1, "{gate:?}");
    // **The heading's number is the whole number.** `cam.verify` lists what fits its cap and
    // reports the rest as `more`; the sentence, the file's header and the setup sheet all count
    // both, so the count here has to be the rows plus the remainder — not the rows, which would
    // make the panel's own "… and N more" contradict the line above it.
    assert_eq!(gate.failures, gate.rows.len() as u64 + gate.more, "the refusal's count is every failure it found, listed or not: {gate:?}");
    let row = gate.rows.first().expect("one row per failing finding").clone();
    assert!(row.op.starts_with("pocket"), "the row names the operation: {row:?}");
    assert!(!row.step.is_empty(), "and the move: {row:?}");
    assert!(row.how.contains("into the part"), "and how deep and which way: {row:?}");
    assert!(!row.advice.is_empty(), "and the sentence that says what to change: {row:?}");

    // Drawn: the refusal, its reason, the row's own facts, and the one control that can overrule it.
    let text = drawn_text(&h);
    assert!(drawn(&h, "The check refused this program"), "{text:?}");
    assert!(drawn(&h, "says GOUGE"), "the verdict leads the card: {text:?}");
    assert!(drawn(&h, &row.op), "the operation is on screen: {text:?}");
    assert!(drawn(&h, &row.how), "the depth and the way are on screen: {text:?}");
    assert!(drawn(&h, &row.advice), "the engine's sentence is on screen in full: {text:?}");
    assert!(handle_at(&mut h, "manufacture:post_anyway").is_some(), "the way past it is on the card: {text:?}");
    assert!(
        h.app.manufacture.status.as_deref().is_some_and(|s| s.contains("cam.verify")),
        "the status line says why: {:?}",
        h.app.manufacture.status
    );

    // Post anyway: the same export with `force: true`, and a file at last.
    click_handle(&mut h, "manufacture:post_anyway");
    assert!(path.exists(), "Post anyway writes the program: {:?}", h.app.manufacture.error);
    let gate = h.app.manufacture.gate.clone().expect("the card keeps the marker");
    assert!(gate.forced, "the card says the program was posted over the check: {gate:?}");
    assert_eq!(gate.verdict, "GOUGE", "{gate:?}");
    let text = drawn_text(&h);
    assert!(drawn(&h, "Posted over a failed check"), "{text:?}");
    let count = gate.failures.to_string();
    assert!(
        drawn(&h, &count) && (drawn(&h, "finding was overridden") || drawn(&h, "findings were overridden")),
        "the marker counts the findings: {text:?}"
    );
    // The control only appears when there is something to override.
    assert!(handle_at(&mut h, "manufacture:post_anyway").is_none(), "there is nothing left to override: {text:?}");

    // The file carries the same facts: the header names the operation and the depth, so a reader at
    // the machine — a day later — sees what the operator overrode.
    let file = std::fs::read_to_string(&path).expect("the forced program");
    let head: String = file.lines().take(8).collect::<Vec<_>>().join("\n");
    assert!(head.contains("POSTED OVER A FAILED CHECK"), "the header carries the override: {head}");
    assert!(head.contains("GOUGE"), "with the verdict: {head}");
    assert!(head.contains(&row.op) && head.contains(&row.how), "and the finding, in full: {head}");

    // The marker is not a status line: it stays on the card while the job does not change…
    h.frames(3);
    assert!(h.app.manufacture.gate.as_ref().is_some_and(|g| g.forced), "the marker stays on the card");
    // …and goes when it does.
    h.app.run("cam.toolpath.remove", json!({ "index": 0 })).expect("the operation goes");
    h.frames(3);
    assert!(h.app.manufacture.gate.is_none(), "a job that changed ends the marker: {:?}", h.app.manufacture.gate);
    assert!(handle_at(&mut h, "manufacture:post_forced").is_none(), "and the card draws no override marker");
}

/// A post that passes replaces the marker a forced post left: the card must never go on claiming
/// that a clean file was written over a check, and the file itself must not carry the override.
///
/// The job is untouched between the two posts — only the air cut changes, and the check judges the
/// lifted program — so this is the "until … a clean post replaces it" half of the card; the test
/// above proves the "until the job changes" half.
#[test]
fn a_clean_post_replaces_the_override_marker() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    let dir = scratch_dir("post-gate-clean-after-force");
    let path = dir.join("forced-then-air.nc");
    let _ = std::fs::remove_file(&path);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &path.to_string_lossy());

    // Over the gouge first, so there is a marker to replace.
    click_handle(&mut h, "manufacture:export");
    assert!(!path.exists(), "the check refuses the program first");
    click_handle(&mut h, "manufacture:post_anyway");
    assert!(path.exists(), "Post anyway writes it: {:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.gate.as_ref().is_some_and(|g| g.forced), "the marker is on the card");

    // The same job, rehearsed: every Z word lifted, so the check passes and the card stops
    // claiming an override.
    click_handle(&mut h, "manufacture:air_cut");
    h.frames(2);
    let _ = std::fs::remove_file(&path);
    click_handle(&mut h, "manufacture:export");
    assert!(path.exists(), "the air cut posts on one press: {:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.gate.is_none(), "a clean post clears the marker: {:?}", h.app.manufacture.gate);
    assert!(handle_at(&mut h, "manufacture:post_forced").is_none(), "and the card draws no marker");
    let file = std::fs::read_to_string(&path).expect("the air cut");
    assert!(!file.contains("POSTED OVER A FAILED CHECK"), "a clean file carries no override");
}

/// A program the check passes keeps today's behaviour exactly: one press, a file, a status line —
/// no dialog, no confirmation, no prompt state, and no button to override anything.
#[test]
fn a_clean_job_posts_on_the_first_press_and_sets_no_prompt() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    // The blank's 0.5 mm comes off with a facing pass, and the pocket stops on the design's own
    // floor: the program the check passes.
    h.app.run("cam.toolpath.remove", json!({ "index": 0 })).expect("the whole-face pocket goes");
    h.app.run("cam.toolpath.add", json!({ "op": "face" })).expect("a facing pass");
    h.app.run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.5, "region": { "loops": [2] } })).expect("the pocket on its own floor");
    let dir = scratch_dir("post-clean");
    let path = dir.join("clean.nc");
    let _ = std::fs::remove_file(&path);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &path.to_string_lossy());

    // One press.
    click_handle(&mut h, "manufacture:export");
    assert!(path.exists(), "a clean program writes on the first press: {:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.error.is_none(), "{:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.gate.is_none(), "a clean post sets no prompt state: {:?}", h.app.manufacture.gate);
    assert!(handle_at(&mut h, "manufacture:post_anyway").is_none(), "and offers nothing to override");
    assert!(!drawn(&h, "Posted over a failed check"), "and claims no override: {:?}", drawn_text(&h));
    let said = h.app.manufacture.status.clone().unwrap_or_default();
    assert!(said.contains(solidcraft_ui_text::tr("ui.manufacture_lines")), "the status line is the one it always was: {said}");
    // The advice a passing post carries is drawn where the button is, in full, and blocks nothing.
    for warning in &h.app.manufacture.post_warnings {
        assert!(drawn(&h, warning), "the advice is on screen in full: {warning:?}\n{:?}", drawn_text(&h));
    }
    if !h.app.manufacture.post_warnings.is_empty() {
        assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_post_advice")), "with its own heading: {:?}", drawn_text(&h));
    }
}

/// **One press writes the dry-run twin beside the program, and the cutting file is not touched.**
/// The card has a second switch beside the air cut's, sharing its lift field; with it on the POST
/// button writes `…_dryrun.nc` and the preflight below it describes that twin — its verdict, its
/// lines and bytes, the lift, and the deepest point of the shifted program — rather than the
/// cutting file's plan. A lift too small to clear is refused on the card with the number that
/// would work, and the cutting file keeps the bytes it had.
#[test]
fn the_post_card_writes_the_dry_run_twin_and_shows_its_judgement() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    // The program the check passes: a facing pass and the pocket on the design's own floor.
    h.app.run("cam.toolpath.remove", json!({ "index": 0 })).expect("the whole-face pocket goes");
    h.app.run("cam.toolpath.add", json!({ "op": "face" })).expect("a facing pass");
    h.app.run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.5, "region": { "loops": [2] } })).expect("the pocket on its own floor");
    let dir = scratch_dir("post-dry-run");
    let cut_path = dir.join("part.nc");
    let twin_path = dir.join("part_dryrun.nc");
    for p in [&cut_path, &twin_path] {
        let _ = std::fs::remove_file(p);
    }
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    // The post card is tall — the preflight, the air-cut form and the dry run's own rows put Export
    // near y 2900 in this sidebar — so the scenario's window is sized to hold the whole card. A
    // shorter window clips the button, and a clipped widget cannot be clicked by point.
    h.call("ui.resize", json!({ "width": 2601, "height": 3130 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &cut_path.to_string_lossy());

    // The real program first: the file the dry run must leave exactly as it is.
    click_handle(&mut h, "manufacture:export");
    assert!(cut_path.exists(), "the clean program writes on one press: {:?}", h.app.manufacture.error);
    let cut_bytes = std::fs::read(&cut_path).expect("the cutting file's bytes");

    // The second switch sits beside the first and shares its lift field; turning it on clears the
    // air cut, because a press writes one file, not two.
    click_handle(&mut h, "manufacture:air_cut");
    h.frames(2);
    assert!(h.app.manufacture.air_cut, "the air-cut switch is on");
    click_handle(&mut h, "manufacture:dry_run");
    h.frames(4);
    assert!(h.app.manufacture.dry_run, "the dry-run switch is on");
    assert!(!h.app.manufacture.air_cut, "and the air cut is off: one mode at a time");
    assert!(handle_at(&mut h, "manufacture:field:air_cut_mm").is_some(), "the lift field is shared and drawn for the dry run");

    // The preflight is the twin's, before it exists: the least lift that clears and the deepest
    // point of the shifted program, not the cutting plan's depth.
    let pf = h.app.manufacture.preflight.clone().expect("the dry run is preflighted");
    assert!(pf.dry_run, "the preflight names the dry run: {pf:?}");
    assert_eq!(pf.source, cut_path.to_string_lossy().to_string(), "the twin's source is the cutting file: {pf:?}");
    assert_eq!(pf.path, twin_path.to_string_lossy().to_string(), "the twin goes beside the program: {pf:?}");
    assert!((pf.lift_mm - 15.5).abs() < 1e-6, "a blank lift is the least that clears: {pf:?}");
    assert!((pf.min_z - 12.0).abs() < 2e-3, "the deepest point is the shifted program's: {pf:?}");
    let text = drawn_text(&h);
    assert!(drawn(&h, &solidcraft_ui_text::tr("ui.manufacture_dry_run")), "the switch is on the card: {text:?}");
    assert!(
        drawn(&h, &solidcraft_ui_text::format("ui.manufacture_post_preflight_dry_run_values", &[("lift", "15.5"), ("min", "+12.00")])),
        "the preflight states the lift and the shifted depth: {text:?}"
    );
    assert!(pf.written.is_none(), "a preview makes no file: {pf:?}");

    // One press: the twin appears, the cutting file is byte-for-byte what it was.
    click_handle(&mut h, "manufacture:export");
    assert!(
        twin_path.exists(),
        "the dry run is written on one press: error {:?} · status {:?} · gate {:?} · preflight {:?}",
        h.app.manufacture.error,
        h.app.manufacture.status,
        h.app.manufacture.gate,
        h.app.manufacture.preflight
    );
    assert_eq!(std::fs::read(&cut_path).expect("the cutting file is still there"), cut_bytes, "the real file is untouched");
    let twin = std::fs::read_to_string(&twin_path).expect("the twin");
    assert!(
        twin.lines().next().unwrap_or_default().contains("AIR CUT"),
        "the lift is in its header: {}",
        twin.lines().take(3).collect::<Vec<_>>().join("\n")
    );
    assert!(twin.contains("DRY RUN — the air-cut twin of"), "and so is the fact that it is the twin");
    let pf = h.app.manufacture.preflight.clone().expect("the card describes the file it wrote");
    assert!(pf.dry_run && pf.written.is_some(), "the written twin keeps its judgement and gains its stamp: {pf:?}");
    assert!(
        h.app.manufacture.status.as_deref().is_some_and(|s| s.contains("DRY RUN")),
        "the status line says which file was written: {:?}",
        h.app.manufacture.status
    );

    // A lift too small to clear: refused with the number, nothing written, the real file intact.
    let _ = std::fs::remove_file(&twin_path);
    type_handle(&mut h, "manufacture:field:air_cut_mm", "6");
    h.frames(4);
    assert!(
        h.app.manufacture.preflight_reason.as_deref().is_some_and(|why| why.contains("still reach the stock")),
        "the preflight refuses it before the press: {:?}",
        h.app.manufacture.preflight_reason
    );
    click_handle(&mut h, "manufacture:export");
    let error = h.app.manufacture.error.clone().expect("a too-small lift is an error on the card");
    assert!(error.contains("still reach the stock"), "{error}");
    assert!(error.contains("15.5"), "and it names the lift that would work: {error}");
    assert!(!twin_path.exists(), "a refused dry run writes no twin");
    assert_eq!(std::fs::read(&cut_path).expect("the cutting file"), cut_bytes, "and never the cutting file");
}

/// Advice is advice: a job whose chipload sits outside the aluminium band posts on one press, and
/// the card prints the check's own sentence under its own heading — never as a refusal, never as a
/// second click. The engine's `a_chip_load_warning_is_reported_counted_and_never_blocks_a_post`
/// is the same job from the other side.
#[test]
fn a_warning_is_drawn_as_advice_and_never_holds_the_post() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Plate"})).expect("a plate");
    h.app.run("solid.box", json!({"length": 20, "width": 20, "height": 6, "corner": [20, 10, 5], "body_name": "Pocket"})).expect("a pocket");
    h.app.run("solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"})).expect("the pocket cut");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: "Plate".to_string() }];
    // 2 900 mm/min on two flutes at 1 000 rpm is outside the 6061 band: the check says so.
    h.app
        .run(
            "cam.job.create",
            json!({"tool_diameter": 3.175, "flutes": 2, "rpm": 1000, "feed": 2900, "plunge": 381,
                   "stepdown": 1.016, "stepover": 1.27, "material": "aluminum_6061"}),
        )
        .expect("a job");
    h.app.run("cam.toolpath.add", json!({"op": "face"})).expect("a facing pass");
    h.app.run("cam.toolpath.add", json!({"op": "pocket", "depth": 3.5, "region": { "loops": [2] }})).expect("the pocket on its own floor");
    let dir = scratch_dir("post-advice");
    let path = dir.join("advice.nc");
    let _ = std::fs::remove_file(&path);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &path.to_string_lossy());

    click_handle(&mut h, "manufacture:export");
    assert!(path.exists(), "advice does not hold the post: {:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.gate.is_none(), "and it is not a refusal: {:?}", h.app.manufacture.gate);
    let warnings = h.app.manufacture.post_warnings.clone();
    assert!(!warnings.is_empty(), "the check had something to advise: {:?}", h.app.manufacture.status);
    let text = drawn_text(&h);
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_post_advice")), "under its own heading: {text:?}");
    for warning in &warnings {
        assert!(drawn(&h, warning), "the advice is on screen in full: {warning:?}\n{text:?}");
    }
    assert!(!drawn(&h, "The check refused this program"), "advice is not drawn as a refusal: {text:?}");
    assert!(handle_at(&mut h, "manufacture:post_anyway").is_none(), "and there is nothing to override");
}

/// A plate with a pocket and a job whose program the check passes: one facing pass and one pocket
/// that stops on the design's own floor. `plate_with_a_pocket_job`'s single whole-face pocket cuts
/// below that floor — a gouge the check refuses — which is the subject of the tests above, not of
/// the card these tests are about.
fn plate_job_that_posts_clean(h: &mut crate::scenario::Harness) {
    plate_with_a_pocket_job(h);
    h.app.run("cam.toolpath.remove", json!({ "index": 0 })).expect("the whole-face pocket goes");
    h.app.run("cam.toolpath.add", json!({ "op": "face" })).expect("a facing pass");
    h.app.run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.5, "region": { "loops": [2] } })).expect("the pocket on its own floor");
}

/// **The card this task is about.** A job whose toolpath was made over the control port has
/// operations the engine will post, and a program file the card fills in from the design; the card
/// used to answer "Add a toolpath before posting: there is no program to write yet", because this
/// window had not computed the path it draws *and* the Program file box was empty. Pressing Export
/// wrote nothing, and the operator's way through was to compute the path by hand first.
///
/// The two are separate now, and neither is a gate in front of the button: the engine plans the
/// program from the job's own operations when it posts, so the first press is the whole job.
#[test]
fn a_job_whose_toolpath_was_made_elsewhere_posts_on_the_first_press() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    // A design on disk: the program's default is its own folder and name, with no typing at all.
    let dir = scratch_dir("post-first-press");
    h.app.session.path = Some(dir.join("bracket.sc").to_string_lossy().to_string());
    let program = dir.join("bracket.nc");
    let _ = std::fs::remove_file(&program);

    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);

    // The toolpath was made elsewhere: this window has never computed the list it draws, and
    // `poll_job` does not ask for one while the job itself is unchanged.
    h.app.manufacture.path = None;
    h.frames(2);
    assert!(h.app.manufacture.path.is_none(), "the window has not computed the path");

    assert_eq!(
        h.app.manufacture.out_path,
        program.to_string_lossy().to_string(),
        "the Program file box is filled from the design before anyone types"
    );
    let text = drawn_text(&h);
    assert!(!drawn(&h, "Add a toolpath before posting"), "there is a toolpath, so that sentence is false: {text:?}");
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_needs_operation")), "the job has operations: {text:?}");
    assert!(
        drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_not_computed")),
        "the card says what it has not done, and that Export does it: {text:?}"
    );

    // One press — no CAM Path first, no typing — and the program is on disk.
    click_handle(&mut h, "manufacture:export");
    assert!(program.exists(), "the first press writes the program: {:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.error.is_none(), "{:?}", h.app.manufacture.error);
    let file = std::fs::read_to_string(&program).expect("the program");
    assert!(file.lines().count() > 10, "a whole program: {} lines", file.lines().count());
    assert!(
        h.app.manufacture.status.as_deref().is_some_and(|s| s.contains(solidcraft_ui_text::tr("ui.manufacture_lines"))),
        "the status line says what was written: {:?}",
        h.app.manufacture.status
    );
}

/// A job with no operation and a job with a toolpath but nowhere to write it are two different
/// problems, and the card names each one — with the control that fixes it where the sentence is.
#[test]
fn the_post_card_names_which_of_the_two_is_missing() {
    let dir = scratch_dir("post-missing");

    // (1) No operation: nothing to post, and the card says exactly that.
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket_job(&mut h);
    h.app.run("cam.toolpath.remove", json!({ "index": 0 })).expect("the only operation goes");
    h.app.session.path = Some(dir.join("empty.sc").to_string_lossy().to_string());
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    let text = drawn_text(&h);
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_needs_operation")), "the job has no operation, and the card says so: {text:?}");
    assert!(!drawn(&h, "Add a toolpath before posting"), "not the one message for both: {text:?}");
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_needs_destination")), "the box is filled: {text:?}");
    // The disabled button writes nothing, and the panel that adds an operation is one press away.
    let program = dir.join("empty.nc");
    let _ = std::fs::remove_file(&program);
    click_handle(&mut h, "manufacture:export");
    assert!(!program.exists(), "a job with no operation posts nothing");
    click_handle(&mut h, "manufacture:post_toolpaths");
    assert_eq!(h.app.manufacture.panel, Panel::Toolpaths, "the card opens the panel that adds one");

    // (2) A toolpath and nowhere to write it: the card asks where, and offers the default.
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    h.app.session.path = Some(dir.join("bracket.sc").to_string_lossy().to_string());
    let program = dir.join("bracket.nc");
    let _ = std::fs::remove_file(&program);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    // The operator clears the box, as a fresh card used to be.
    type_handle(&mut h, "manufacture:field:out_path", " ");
    h.frames(2);
    let text = drawn_text(&h);
    assert!(
        drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_needs_destination")),
        "there is a toolpath; what is missing is the destination: {text:?}"
    );
    assert!(!drawn(&h, "Add a toolpath before posting"), "the false sentence is gone: {text:?}");
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_needs_operation")), "{text:?}");
    click_handle(&mut h, "manufacture:export");
    assert!(!program.exists(), "there is nowhere to write it, so nothing is written");
    // The default is offered beside the sentence, in one press.
    click_handle(&mut h, "manufacture:out_path_use");
    assert_eq!(h.app.manufacture.out_path, program.to_string_lossy().to_string(), "the default is offered and taken");
    click_handle(&mut h, "manufacture:export");
    assert!(program.exists(), "and the card posts on the next press: {:?}", h.app.manufacture.error);
}

/// **What the button is about to write.** The POST card is the last page before the machine, and it
/// drew a dialect, a path, a checkbox and a button: the program's own numbers were in the reply and
/// on the file, and nowhere on the screen. The preflight puts them in front of the button — read
/// from the plan, before any file exists.
#[test]
fn the_post_card_preflights_the_program_before_it_is_written() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    let dir = scratch_dir("post-preflight");
    let program = dir.join("bracket.nc");
    let _ = std::fs::remove_file(&program);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &program.to_string_lossy());
    h.frames(3);

    // The numbers cost no file: this is a preview, and nothing was written to get it.
    assert!(!program.exists(), "a preflight writes nothing: {:?}", h.app.manufacture.error);
    assert!(h.app.manufacture.error.is_none(), "{:?}", h.app.manufacture.error);
    let pf = h.app.manufacture.preflight.clone().expect("the card holds the program's numbers");
    assert_eq!(pf.verdict, "OK", "{pf:?}");
    assert_eq!(pf.failures, 0, "{pf:?}");
    assert!(pf.lines > 10, "a whole program: {pf:?}");
    assert!(pf.bytes > pf.lines, "one byte a line at least: {pf:?}");
    // **From the plan, not from the last export.** This job has one setup, so its program is the
    // job's own totals: a card that computed its own clock would be a second estimate.
    let totals = h.app.manufacture.job.as_ref().expect("a job")["totals"].clone();
    let floor = totals["min_z"].as_f64().unwrap_or_default();
    assert_eq!(pf.clock, totals["clock"].as_str().unwrap_or_default(), "the job's own clock: {pf:?} vs {totals}");
    assert!((pf.min_z - floor).abs() < 1e-6, "{pf:?} vs {totals}");
    assert!((pf.max_z - totals["max_z"].as_f64().unwrap_or_default()).abs() < 1e-6, "{pf:?} vs {totals}");
    // **Measured against the stock top, not the clearance plane.** The deepest cut is the plan's
    // `min_z` below zero; the clearance plane is above it and is never part of the figure.
    assert!((pf.depth() - -floor).abs() < 1e-6, "the depth is the floor below the stock top: {pf:?} vs {floor}");
    assert!(pf.max_z > 0.0 && pf.depth() < pf.max_z - pf.min_z, "and it is shorter than the travel: {pf:?}");
    assert!(pf.depth() > 3.0, "the pocket reaches below the stock top: {pf:?}");
    assert!(pf.cut_mm > 100.0, "a 100 × 60 face and a pocket: {pf:?}");
    assert_eq!(pf.tabs, 0, "no contour, so no tabs: {pf:?}");
    assert!(!pf.anchors.is_empty(), "the machine publishes anchors, and the card has both: {pf:?}");
    assert_eq!(pf.anchors.len(), 2, "both anchors, as the controller numbers them: {pf:?}");

    // Drawn: the heading, and each number the acceptance names — verdict, line count, byte size, Z
    // range and depth, tabs, clock, and the anchors in the sheet's own words.
    let text = drawn_text(&h);
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_post_preflight")), "the block has a heading: {text:?}");
    assert!(drawn(&h, &pf.verdict), "the verdict: {text:?}");
    assert!(drawn(&h, &format!("{} lines", pf.lines)), "the line count: {text:?}");
    assert!(drawn(&h, &format!("{} bytes", pf.bytes)), "the byte size: {text:?}");
    assert!(drawn(&h, &format!("{:.2} mm below the stock top", pf.depth())), "the depth below the top: {text:?}");
    // **The two Z ends are named, and are not one range.** The retract row is the clearance plane
    // the program retreats to; the cut row starts at the stock top and ends at the deepest word.
    let retract = solidcraft_ui_text::format("ui.manufacture_post_preflight_retract", &[("max", &format!("{:+.2}", pf.max_z))]);
    assert!(drawn(&h, &retract), "the retract is its own row, named as the clearance plane: {text:?}");
    let cuts =
        solidcraft_ui_text::format("ui.manufacture_post_preflight_z", &[("min", &format!("{:+.2}", pf.min_z)), ("depth", &format!("{:.2}", pf.depth()))]);
    assert!(drawn(&h, &cuts), "the cut runs from the stock top to the floor: {text:?}");
    let travel = format!("{:+.2} to {:+.2}", pf.max_z, pf.min_z);
    assert!(!drawn_text(&h).iter().any(|line| line.contains(&travel)), "the retract is not part of the cut: {travel:?}\n{text:?}");
    assert!(drawn(&h, &pf.clock), "the estimated time: {text:?}");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_post_preflight_tabs")), "and the tabs row: {text:?}");
    for words in &pf.anchors {
        assert!(drawn(&h, words), "the anchor offset in the sheet's own words: {words:?}\n{text:?}");
    }
}

/// The preflight follows the plan: an operation added after it was read shows up in the block
/// without anyone pressing Export, and the card still writes nothing to find that out.
#[test]
fn the_preflight_follows_the_plan_and_not_the_last_export() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    let dir = scratch_dir("post-preflight-follows");
    let program = dir.join("follows.nc");
    let _ = std::fs::remove_file(&program);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &program.to_string_lossy());
    h.frames(3);
    let before = h.app.manufacture.preflight.clone().expect("a preflight");

    // A second pass on the same pocket: the program grows, and nothing has been exported.
    h.app.run("cam.toolpath.add", json!({ "op": "pocket", "depth": 3.5, "region": { "loops": [2] }, "id": "again" })).expect("another pocket");
    h.frames(4);
    assert!(!program.exists(), "still no file: {:?}", h.app.manufacture.error);
    let after = h.app.manufacture.preflight.clone().expect("the block is still there");
    assert!(
        after.lines != before.lines || after.clock != before.clock,
        "a program with one more pass is a different program: {before:?} → {after:?}"
    );
    let totals = h.app.manufacture.job.as_ref().expect("a job")["totals"].clone();
    assert_eq!(after.clock, totals["clock"].as_str().unwrap_or_default(), "and the job's clock moved with it");
    let text = drawn_text(&h);
    assert!(drawn(&h, &format!("{} lines", after.lines)), "the card shows the new line count: {text:?}");
}

/// **Pressing Export keeps the block and stamps it with the file's mtime.** The numbers stop being a
/// might-be and become the file on disk: same program, same size, and the moment the filesystem says
/// it was written.
#[test]
fn exporting_keeps_the_preflight_and_stamps_it_with_the_files_mtime() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    let dir = scratch_dir("post-preflight-stamp");
    let program = dir.join("stamp.nc");
    let _ = std::fs::remove_file(&program);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &program.to_string_lossy());
    h.frames(3);
    let before = h.app.manufacture.preflight.clone().expect("a preflight");
    assert!(before.written.is_none(), "nothing is written yet: {before:?}");
    assert!(handle_at(&mut h, "manufacture:preflight_written").is_none(), "and there is no stamp to draw");

    click_handle(&mut h, "manufacture:export");
    assert!(program.exists(), "the press writes the program: {:?}", h.app.manufacture.error);
    h.frames(2);
    let after = h.app.manufacture.preflight.clone().expect("the block survives the write");
    assert_eq!(after.lines, before.lines, "the same program: {before:?} → {after:?}");
    assert_eq!(after.bytes, before.bytes, "the same bytes: {before:?} → {after:?}");
    let when = after.written.expect("the block carries the file's mtime");
    let file = std::fs::metadata(&program).expect("the file");
    let mtime = file.modified().expect("an mtime").duration_since(std::time::UNIX_EPOCH).expect("after the epoch").as_secs();
    assert_eq!(when, mtime, "the stamp is the file's own mtime");
    assert_eq!(u64::try_from(file.len()).unwrap_or(u64::MAX), after.bytes, "and the size is the file's");
    let stamp = written_at(when);
    let text = drawn_text(&h);
    assert!(drawn(&h, &stamp), "the card says when: {stamp:?}\n{text:?}");
    assert!(drawn(&h, &after.path), "and which file: {text:?}");
    assert!(handle_at(&mut h, "manufacture:preflight_written").is_some(), "the stamp is on the card");
    // The numbers on the card are the numbers in the file.
    let content = std::fs::read_to_string(&program).expect("the program");
    assert_eq!(content.lines().count() as u64, after.lines);
}

/// **A file that cannot be posted names the first reason, not a bare button.** A destination folder
/// that is not there is refused before anything is drawn about the program, in the engine's own
/// words.
#[test]
fn a_destination_that_cannot_be_written_is_named_before_the_button() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    let dir = scratch_dir("post-preflight-nowhere");
    let nowhere = dir.join("no-such-folder").join("part.nc");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &nowhere.to_string_lossy());
    h.frames(3);

    assert!(h.app.manufacture.preflight.is_none(), "there is no program to number: {:?}", h.app.manufacture.preflight);
    let reason = h.app.manufacture.preflight_reason.clone().expect("the card names the reason");
    assert!(reason.contains("could not be written to"), "the engine's sentence: {reason}");
    assert!(reason.contains("does not exist"), "and the folder is why: {reason}");
    assert!(!nowhere.exists(), "nothing was created to find that out");
    let text = drawn_text(&h);
    assert!(drawn(&h, "Cannot be posted"), "the block says it: {text:?}");
    assert!(drawn(&h, &reason), "in the engine's own words: {text:?}");
    assert!(handle_at(&mut h, "manufacture:preflight_refused").is_some(), "and the reason is on the card");
}

/// The check's refusal is the first reason too: a program that would gouge the part says so before
/// the button, naming the finding the post would stop on.
#[test]
fn a_program_the_check_refuses_names_its_first_finding_before_the_button() {
    let mut h = crate::scenario::Harness::new();
    // The whole-face pocket cuts below the design's floor: the gouge the check refuses.
    plate_with_a_pocket_job(&mut h);
    let dir = scratch_dir("post-preflight-refused");
    let program = dir.join("gouge.nc");
    let _ = std::fs::remove_file(&program);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &program.to_string_lossy());
    h.frames(3);

    assert!(!program.exists(), "a preview writes nothing");
    assert!(h.app.manufacture.preflight.is_none(), "there is no postable program: {:?}", h.app.manufacture.preflight);
    let reason = h.app.manufacture.preflight_reason.clone().expect("the card names the reason");
    assert!(reason.contains("`cam.verify` says GOUGE"), "the verdict leads the reason: {reason}");
    assert!(reason.contains("into the part"), "and the first finding is in it: {reason}");
    let text = drawn_text(&h);
    assert!(drawn(&h, &reason), "the reason is on the card: {text:?}");
    // And the press still refuses it, in the download the operator already knows.
    click_handle(&mut h, "manufacture:export");
    assert!(!program.exists(), "the press did not write it either");
}

/// The card's own **Compute the toolpath**: the press that fills in the path the card says it has
/// not computed, and clears the sentence once it has.
#[test]
fn the_cards_compute_button_fills_the_path_it_says_is_missing() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    let dir = scratch_dir("post-compute");
    h.app.session.path = Some(dir.join("bracket.sc").to_string_lossy().to_string());
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    h.app.manufacture.path = None;
    h.frames(2);
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_not_computed")), "{:?}", drawn_text(&h));
    assert!(handle_at(&mut h, "manufacture:post_compute").is_some(), "the button that does it is on the card");

    click_handle(&mut h, "manufacture:post_compute");
    let path = h.app.manufacture.path.as_ref().expect("the card's own press computed the path");
    assert!(!path.moves.is_empty(), "with the moves the viewport draws");
    assert!(
        h.app.manufacture.status.as_deref().is_some_and(|s| s.contains(&path.moves.len().to_string())),
        "and says how many: {:?}",
        h.app.manufacture.status
    );
    h.frames(2);
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_export_not_computed")), "the sentence goes once it is done: {:?}", drawn_text(&h));
}

/// **A path computed anywhere is this window's path.** The ribbon's CAM Path button (and a script,
/// and an agent) run `cam.path`; the reply carries the moves, and the window takes them rather than
/// going on saying it has not computed a path the operator just computed.
#[test]
fn a_path_computed_anywhere_is_this_windows_path() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.frames(3);
    h.app.manufacture.path = None;
    h.frames(1);
    assert!(h.app.manufacture.path.is_none(), "a window that has not computed it");

    let reply = h.app.run("cam.path", json!({ "all": true })).expect("a path");
    let moves = reply["moves"].as_array().expect("moves").len();
    let path = h.app.manufacture.path.as_ref().expect("the reply's path is adopted");
    assert_eq!(path.moves.len(), moves, "the moves the command answered with");
    assert_eq!(path.seconds, reply["seconds"].as_f64().unwrap_or(-1.0), "and its clock");
}

/// The Program file box follows the design — an Open, a Save As — while nobody has touched it, and
/// is never overwritten once the operator has typed their own path.
#[test]
fn the_program_file_box_follows_the_document_and_never_a_typed_path() {
    let mut h = crate::scenario::Harness::new();
    plate_job_that_posts_clean(&mut h);
    let dir = scratch_dir("post-default-follows");
    h.app.session.path = Some(dir.join("bracket.sc").to_string_lossy().to_string());
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    assert_eq!(h.app.manufacture.out_path, dir.join("bracket.nc").to_string_lossy().to_string(), "the design's own folder and name");

    // Save As: an untouched box follows the document.
    h.app.session.path = Some(dir.join("bracket-v2.sc").to_string_lossy().to_string());
    h.frames(2);
    assert_eq!(h.app.manufacture.out_path, dir.join("bracket-v2.nc").to_string_lossy().to_string(), "a save-as moves it");

    // A path the operator typed stays theirs, whatever the document is called next.
    let typed = dir.join("cnc/bracket-finish.nc");
    type_handle(&mut h, "manufacture:field:out_path", &typed.to_string_lossy());
    h.app.session.path = Some(dir.join("bracket-v3.sc").to_string_lossy().to_string());
    h.frames(2);
    assert_eq!(h.app.manufacture.out_path, typed.to_string_lossy().to_string(), "a typed path is never overwritten");
}

/// **A played-out program that is not the part says so on the panel.**
///
/// The card's bug: the Simulate view draws the cut height field and nothing else, so a lid with
/// its face off and its pockets roughed reads as a finished lid, and the only completion signal
/// was `Material removed N %`. Here the part has a pocket and the program only faces it: the stock
/// at the end is **not** the part, and the panel must say so, name the place, and draw it — with
/// the job's own skipped list beside it, because a feature nobody planned is a feature the
/// program can never reach.
#[test]
fn a_played_out_fragment_is_marked_not_the_part_and_the_place_is_drawn() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("solid.box", json!({"length": 60, "width": 40, "height": 8, "body_name": "Plate"})).expect("a plate");
    h.app.run("solid.box", json!({"length": 20, "width": 20, "height": 6, "corner": [20, 10, 5], "body_name": "Pocket"})).expect("a pocket");
    h.app.run("solid.combine", json!({"target": "Plate", "tools": ["Pocket"], "operation": "cut"})).expect("the pocket cut");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: "Plate".to_string() }];
    h.app
        .run(
            "cam.job.create",
            json!({"tool_diameter": 3.175, "flutes": 2, "rpm": 9000, "feed": 889, "plunge": 381,
                   "stepdown": 1.016, "stepover": 1.27, "material": "aluminum_6061"}),
        )
        .expect("a job");
    // The facing pass only: the pocket is never cut, so the stock keeps 3 mm of material the
    // design wants gone.
    h.app.run("cam.toolpath.add", json!({"op": "face"})).expect("a facing pass");
    // A skip the plan named, saved on the job: the panel reads the job, not the proposal.
    let mut job = h.call("engine.execute", json!({"command": "cam.job", "params": {}}))["result"]["job"].clone();
    job["skipped"] = json!([{
        "feature": "the Ø3.400 hole at (43.09, 55.85)",
        "why": "no mounted cutter both fits the hole and reaches its floor",
        "setup": 0
    }]);

    // Enter the workspace **before** injecting: `enter` refreshes the job from the session, and a
    // job written into the panel first is gone by the time the first frame draws.
    h.call("ui.manufacture", json!({ "enter": true, "panel": "simulate" }));
    h.frames(1);
    h.app.manufacture.job = Some(job);
    // The panel polls `cam.job` every frame and a *different document* clears the job before the
    // injection can be drawn. This design is the one already loaded, so say so: the poll then
    // compares fingerprints (which do not include the skip list) and leaves the injected job be.
    h.app.manufacture.doc = h.app.session.document_id.clone();
    h.frames(3);
    // Before the program has played, the panel does not pretend to know: no verdict at all.
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_sim_unjudged")), "an unplayed program is not judged: {:?}", drawn_text(&h));
    // The skip is on the panel from the moment the job is open — the list outlives the proposal.
    assert!(drawn(&h, "the Ø3.400 hole at (43.09, 55.85)"), "the job's skip is listed: {:?}", drawn_text(&h));

    // Play to the end: the playhead is the clock, and the field catches up over the next frames.
    h.call("ui.manufacture", json!({ "at": 1.0e9 }));
    let mut judged = false;
    for _ in 0..300 {
        h.frames(1);
        if h.app.manufacture.verdict.is_some() {
            judged = true;
            break;
        }
    }
    assert!(judged, "the played-out field was judged: {:?}", h.app.manufacture.verdict_error);
    let verdict = h.app.manufacture.verdict.clone().expect("a verdict");
    assert_eq!(verdict["verdict"], "incomplete", "a faced plate with its pocket standing is not the part: {verdict}");
    assert!(verdict["places_found"].as_u64().unwrap_or(0) >= 1, "{verdict}");
    h.frames(2);

    // The panel says it in words, and the places are drawn over the stock.
    let text = drawn_text(&h);
    assert!(drawn(&h, "NOT THE PART"), "the verdict is a statement, not a percentage: {text:?}");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_sim_places")), "under its own heading: {text:?}");
    let place = &verdict["places"][0];
    assert!(drawn(&h, place["feature"].as_str().unwrap_or_default()), "the place is named: {text:?}");
    assert!(drawn(&h, "the Ø3.400 hole at (43.09, 55.85)"), "and the skip is still on screen: {text:?}");
    assert!(
        h.app.manufacture.paint_order.contains(&crate::manufacture::Paint::Uncut),
        "the places are painted over the stock: {:?}",
        h.app.manufacture.paint_order
    );
    assert!(handle_at(&mut h, "manufacture:uncut:0").is_some(), "the first place has a handle, so a capture can point at it");
}

// ---- the Machine & Tooling page (t_599e7104) ----------------------------------------------

/// A handle the tooling page published, by its full name.
fn tooling_handle(h: &mut crate::scenario::Harness, name: &str) -> Option<[f64; 2]> {
    let reply = h.call("ui.handles", json!({ "prefix": "tooling:" }));
    let list = reply.get("result").cloned().unwrap_or(reply);
    list.as_array().and_then(|a| a.iter().find(|r| r["name"] == json!(name))).map(|r| [r["x"].as_f64().expect("x"), r["y"].as_f64().expect("y")])
}

/// Open the page at a size where its three columns fit, the way a person does: enter the
/// Manufacture workspace, then click the ribbon's Tool Library button.
fn machine_page(h: &mut crate::scenario::Harness) {
    h.call("ui.resize", json!({ "width": 1600, "height": 1000 }));
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    h.frames(2);
    let reply = h.call("ui.manufacture", json!({ "panel": "machine" }));
    h.frames(3);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Machine, "the page is not the panel on show: {reply}");
    assert!(h.app.manufacture.library.is_some(), "the library was not read");
}

/// The page Austin asked for is a ribbon button beside the CAM actions, and one click on it opens
/// the page: the ribbon's own Tool Library button, not a menu three levels down.
#[test]
fn one_click_on_the_ribbon_opens_the_machine_and_tooling_page() {
    let mut h = crate::scenario::Harness::new();
    h.call("ui.resize", json!({ "width": 1600, "height": 1000 }));
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    h.frames(3);
    let reply = h.call("ui.handles", json!({ "prefix": "toolbar:tool.library" }));
    let list = reply.get("result").cloned().unwrap_or(reply);
    let p = list
        .as_array()
        .and_then(|a| a.first())
        .map(|r| [r["x"].as_f64().expect("x"), r["y"].as_f64().expect("y")])
        .expect("the ribbon has no Machine & Tooling button");
    h.call("ui.move", json!({ "x": p[0], "y": p[1] }));
    h.frames(1);
    h.call("ui.click", json!({ "x": p[0], "y": p[1] }));
    h.frames(3);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Machine, "the ribbon button did not open the page");
    assert!(tooling_handle(&mut h, "tooling:search").is_some(), "the library's search box is not on the page");
    assert!(tooling_handle(&mut h, "tooling:add").is_some(), "the page has no Add tool button");
    assert!(tooling_handle(&mut h, "tooling:row:0").is_some(), "the library drew no rows");
}

/// The page's way out (#t_9996923a): its header carries the shared close target, the Escape key
/// is the same action, and neither leaves a selection behind it cleared. The control port's
/// `{panel: "setup"}` answers with the panel the page returned to, so a script can see it too.
#[test]
fn the_page_leaves_by_its_header_close_escape_and_the_port() {
    let mut h = crate::scenario::Harness::new();
    h.call("ui.resize", json!({ "width": 1600, "height": 1000 }));
    // Something is picked before the page opens: it is what an Escape aimed at the page must not
    // take away.
    h.app.run("solid.box", json!({ "length": 20, "width": 20, "height": 5 })).expect("a box");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    h.frames(2);
    h.call("ui.manufacture", json!({ "panel": "machine" }));
    h.frames(3);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Machine, "the page is not on show");
    assert!(!h.app.session.selection.is_empty(), "the fixture lost its selection before the page opened");

    // The shared header, and its close, are on the page: the operator can see the way out.
    assert!(handle_at(&mut h, "dialog:close").is_some(), "the page draws no close target");
    click_handle(&mut h, "dialog:close");
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Setup, "the header's close did not go back to Setup");

    // Escape is the same action, and the press stops at the page: the selection behind it stays.
    h.call("ui.manufacture", json!({ "panel": "machine" }));
    h.frames(2);
    assert!(!h.app.session.selection.is_empty(), "the fixture lost its selection on the way back in");
    h.step(&json!({ "key": "Escape" })).expect("Escape");
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Setup, "Escape did not leave the page");
    assert!(!h.app.session.selection.is_empty(), "the Escape that left the page also cleared the viewport's selection behind it");

    // And the port: the panel it names is the panel it reports, and it goes back in one press.
    h.call("ui.manufacture", json!({ "panel": "machine" }));
    h.frames(2);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Machine);
    let reply = h.call("ui.manufacture", json!({ "panel": "setup" }));
    assert_eq!(reply["result"]["panel"], json!("setup"), "the port did not report the panel it left to: {reply}");
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Setup, "the port's own route off the page did not reach Setup");
}

/// The page is opened from a column, and its close goes back there rather than to Setup — the
/// operator's place in the workspace is not thrown away to leave a page they only looked at.
#[test]
fn the_page_goes_back_to_the_column_it_was_opened_from() {
    let mut h = crate::scenario::Harness::new();
    h.call("ui.resize", json!({ "width": 1600, "height": 1000 }));
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(2);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Toolpaths, "the column is not Toolpaths");
    h.call("ui.manufacture", json!({ "panel": "machine" }));
    h.frames(3);
    h.step(&json!({ "key": "Escape" })).expect("Escape");
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Toolpaths, "the page forgot the column it was opened from");
}

/// Both states the page is opened in — the library Browser, and the add-tool form the ribbon's
/// Add Tool puts up — carry the shared close handle, so a first-time operator has a way out of
/// either. The ribbon's own buttons are what opens them, as a person does.
#[test]
fn both_halves_of_the_page_publish_the_close_handle() {
    // The library Browser, through the ribbon's Tool Library button.
    let mut h = crate::scenario::Harness::new();
    h.call("ui.resize", json!({ "width": 1600, "height": 1000 }));
    h.call("ui.manufacture", json!({ "enter": true, "panel": "setup" }));
    h.frames(3);
    h.call("ui.start", json!({ "command": "tool.library" }));
    h.frames(3);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Machine, "Tool Library did not open the page");
    assert!(handle_at(&mut h, "dialog:close").is_some(), "the Tool Library page has no close target");
    click_handle(&mut h, "dialog:close");
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Setup, "the Tool Library page had no way back");

    // The add-tool form, through the ribbon's Add Tool button.
    h.call("ui.start", json!({ "command": "tool.add" }));
    h.frames(3);
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Machine, "Add Tool did not open the page");
    assert!(h.app.manufacture.tooling.form.is_some(), "Add Tool did not open the form");
    assert!(handle_at(&mut h, "dialog:close").is_some(), "the add-tool page has no close target");
    click_handle(&mut h, "dialog:close");
    assert_eq!(crate::manufacture::panel(&h.app), Panel::Setup, "the add-tool page had no way back");
}

/// Search narrows 126 tools on the first keystroke, and the list lays out a window of rows rather
/// than the whole library: the drawn count is the window's, not the match count's.
#[test]
fn the_library_search_narrows_the_catalogue_and_the_list_stays_virtualised() {
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let all = h.app.manufacture.library.as_ref().map(|l| l.tools.len()).unwrap_or(0);
    assert!(all > 100, "the library the page reads has {all} tools");
    assert_eq!(h.app.manufacture.tooling.matched, all, "the unfiltered list is the whole library");
    let drawn = h.app.manufacture.tooling.drawn;
    assert!(drawn < all, "every row of {all} was laid out for a window that shows {drawn}");

    type_handle(&mut h, "tooling:search", "drill");
    let matched = h.app.manufacture.tooling.matched;
    assert!(matched > 0 && matched < all / 2, "`drill` matched {matched} of {all}");
    let drawn = h.app.manufacture.tooling.drawn;
    assert!(drawn <= matched && drawn < all, "the filtered list laid out {drawn} of {matched}");

    // And it is the filtered list, not a count: every tool still listed has "drill" in it.
    let names: Vec<String> = h
        .app
        .manufacture
        .tooling
        .rows(h.app.manufacture.library.as_ref().expect("the library"))
        .iter()
        .filter_map(|i| h.app.manufacture.library.as_ref().and_then(|l| l.tools.get(*i)))
        .map(|t| t.name.to_lowercase())
        .collect();
    assert!(!names.is_empty(), "no rows survived the filter");
    assert!(names.iter().all(|n| n.contains("drill")), "a row does not match: {names:?}");
}

/// The manufacturer's page is a button where the library has one (124 of 126 tools) and visibly
/// absent where it does not, rather than a dead link.
#[test]
fn the_product_page_button_is_only_on_a_tool_the_catalogue_links() {
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let (linked, unlinked) = {
        let lib = h.app.manufacture.library.as_ref().expect("the library");
        (
            lib.tools.iter().find(|t| t.product_link.is_some()).map(|t| t.id.clone()),
            lib.tools.iter().find(|t| t.product_link.is_none()).map(|t| t.id.clone()),
        )
    };
    h.app.manufacture.tooling.selected = linked.clone();
    h.frames(2);
    assert!(tooling_handle(&mut h, "tooling:product").is_some(), "{} has a product page and the page shows no button", linked.unwrap_or_default());
    let Some(unlinked) = unlinked else { panic!("no tool without a product link to check the other half of the rule") };
    h.app.manufacture.tooling.selected = Some(unlinked.clone());
    h.frames(2);
    assert!(tooling_handle(&mut h, "tooling:product").is_none(), "`{unlinked}` has no product page and the page shows a button anyway");
}

/// The drawing is the library's own numbers, not a house style: the radius is the catalogue's
/// diameter over two, and the flute takes the share of the drawn length that the catalogue's
/// flute takes of the overall length — for three tools of different lengths and diameters.
#[test]
fn the_drawn_tool_keeps_the_catalogues_proportions() {
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let picked: Vec<String> = {
        let lib = h.app.manufacture.library.as_ref().expect("the library");
        // Three tools with very different flute-to-overall ratios.
        let mut with: Vec<&super::setup::LibraryTool> =
            lib.tools.iter().filter(|t| t.diameter > 0.0 && t.flute_length.unwrap_or(0.0) > 0.0 && t.overall_length.unwrap_or(0.0) > 0.0).collect();
        with.sort_by(|a, b| {
            let ra = a.flute_length.unwrap_or(0.0) / a.overall_length.unwrap_or(1.0);
            let rb = b.flute_length.unwrap_or(0.0) / b.overall_length.unwrap_or(1.0);
            ra.total_cmp(&rb)
        });
        let n = with.len();
        vec![with[0].id.clone(), with[n / 2].id.clone(), with[n - 1].id.clone()]
    };
    let rect = Rect::from_min_size(pos2(10.0, 20.0), vec2(320.0, 420.0));
    for id in &picked {
        let (shape, dia, flute, oal) = {
            let lib = h.app.manufacture.library.as_ref().expect("the library");
            let tool = lib.tools.iter().find(|t| &t.id == id).expect("the tool");
            (super::tooling::shape_of(tool), tool.diameter, tool.flute_length.unwrap_or(0.0), tool.overall_length.unwrap_or(0.0))
        };
        assert_eq!(shape.radius, Some(dia * 0.5), "{id}: the drawing's radius is not the catalogue's diameter");
        let view = super::tooling::fitted(rect, &shape, 30.0);
        let tip = view.at(0.0, 0.0, 0.0).y;
        let end_of_flute = view.at(0.0, 0.0, flute).y;
        let top = view.at(0.0, 0.0, oal).y;
        let drawn = (tip - end_of_flute) / (tip - top);
        let catalogue = (flute / oal) as f32;
        assert!(
            (drawn - catalogue).abs() < 1e-3,
            "{id}: the flute is {drawn:.4} of the drawn length and {catalogue:.4} of the catalogue's (Ø{dia}, flute {flute}, OAL {oal})"
        );
    }
    assert_eq!(picked.len(), 3);
}

/// `shoulder_length` is catalogue metadata, not a height any geometry consumer reads: the detail
/// card shows the flute and overall lengths and no "Shoulder" row, so a number the drawing ignores
/// cannot read as a fourth measurement of the head. The engine's advisory for a legal-but-odd
/// ratio is shown on the same card, not only in the reply to the write that filed it.
#[test]
fn the_tool_card_shows_the_advisory_and_not_the_shoulder_length() {
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let id = {
        let lib = h.app.manufacture.library.as_ref().expect("the library");
        let tool = lib
            .tools
            .iter()
            .find(|t| t.diameter > 0.0 && t.shoulder_length.is_some() && t.flute_length.is_some() && t.overall_length.is_some())
            .expect("a catalogue tool that states its shoulder length");
        tool.id.clone()
    };
    let advisory = "Ø63.5 mm head on a Ø6.35 mm shank: the head is 10.0 times its shaft — check the diameter";
    h.app
        .manufacture
        .library
        .as_mut()
        .expect("the library")
        .advisories
        .insert(id.clone(), vec![advisory.to_string()]);
    h.app.manufacture.tooling.selected = Some(id);
    h.frames(3);
    assert!(drawn(&h, "Flute length"), "the detail card did not draw for the selected tool");
    assert!(drawn(&h, "10.0 times its shaft"), "the row's advisory is not on the card");
    assert!(!drawn(&h, "Shoulder"), "the card still presents the shoulder length as a measurement");
}

/// Every shape the drawing hands to egui lands inside the box it was given, for every tool of the
/// library: a cutter that emits a point outside its own card draws a line across the page.
#[test]
fn every_drawn_tool_stays_inside_the_box_it_is_drawn_in() {
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let ctx = egui::Context::default();
    let mut worst: Vec<String> = Vec::new();
    {
        let lib = h.app.manufacture.library.as_ref().expect("the library");
        // The biggest and the smallest, a drill, a ball and a V-bit: the shapes that take a
        // different branch of the tip and the shank.
        let mut ids: Vec<String> = Vec::new();
        for kind in ["drill", "ball", "flat", "engraving", "thread_mill"] {
            if let Some(t) = lib.tools.iter().find(|t| t.kind == kind && t.diameter > 0.0) {
                ids.push(t.id.clone());
            }
        }
        for id in &ids {
            let Some(tool) = lib.tools.iter().find(|t| &t.id == id) else { continue };
            // Both sizes the page draws at: the detail card's 40-face drawing and the list's
            // 30 pt thumbnail, which is where a stray point becomes a line across the rows.
            for (rect, faces, thumb) in [
                (Rect::from_min_size(pos2(10.0, 20.0), vec2(320.0, 420.0)), 40, false),
                (Rect::from_min_size(pos2(564.0, 290.0), vec2(28.0, 34.0)), 8, false),
                (Rect::from_min_size(pos2(564.0, 290.0), vec2(28.0, 34.0)), 8, true),
            ] {
                let out = ctx.run_ui(egui::RawInput::default(), |ui| {
                    let painter = ui.painter().clone();
                    if thumb {
                        super::tooling::draw_thumb(&painter, rect, tool, faces, 30.0);
                    } else {
                        super::tooling::draw_cutter(&painter, rect, tool, faces, 46.0);
                    }
                });
                // epaint panics on a dropped `TexturesDelta` with deltas that were never applied;
                // nothing is uploaded here, so clear them (the harness does the same).
                let mut out = out;
                out.textures_delta.clear();
                let boxed = rect.expand(1.0);
                let mut points = 0;
                let mut outside = 0;
                for clipped in &out.shapes {
                    // A thumbnail is drawn with the shank running past its box on purpose, so what has
                    // to hold there is the clip, not the points: every shape it hands egui is cut at
                    // the row, and nothing it emits can be painted over the rows beside it.
                    if thumb {
                        assert!(
                            rect.expand(0.5).contains_rect(clipped.clip_rect),
                            "{id}: a thumbnail shape carries the clip {:?}, outside its row {rect:?}",
                            clipped.clip_rect
                        );
                    }
                    for p in shape_points(&clipped.shape) {
                        points += 1;
                        if !boxed.contains(p) {
                            outside += 1;
                            if worst.len() < 8 && !thumb {
                                worst.push(format!("{id}: ({:.1}, {:.1}) is outside {rect:?}", p.x, p.y));
                            }
                        }
                    }
                }
                assert!(points > 100, "{id}: the drawing emitted only {points} points");
                if !thumb {
                    assert_eq!(outside, 0, "{id}: {outside} of {points} points left the {faces}-face drawing box {rect:?}");
                }
            }
        }
    }
    assert!(worst.is_empty(), "{}", worst.join("\n"));
}

/// Every point a shape can paint at, flattened.
fn shape_points(shape: &egui::Shape) -> Vec<Pos2> {
    let mut out = Vec::new();
    match shape {
        egui::Shape::Vec(v) => {
            for s in v {
                out.extend(shape_points(s));
            }
        }
        egui::Shape::Path(p) => out.extend_from_slice(&p.points),
        egui::Shape::LineSegment { points, .. } => out.extend_from_slice(points),
        egui::Shape::Circle(c) => {
            out.push(c.center - vec2(c.radius, c.radius));
            out.push(c.center + vec2(c.radius, c.radius));
        }
        egui::Shape::Mesh(m) => out.extend(m.vertices.iter().map(|v| v.pos)),
        // The turned dimension numbers are text, and a label that leaves the card is exactly the
        // fault this test exists for: take the four corners of the text's own bounding box.
        egui::Shape::Text(t) => {
            let r = t.visual_bounding_rect();
            out.extend_from_slice(&[r.left_top(), r.right_top(), r.right_bottom(), r.left_bottom()]);
        }
        _ => {}
    }
    out
}

/// **The preview's tip is the shape the row says it is.** Every point of the card's drawing is
/// `Elevation::radius_at`, so this pins the one profile to the four grinds the acceptance names:
/// a square end, a hemisphere of r = Ø/2, a cone at the included angle, and a drill's 118° point.
#[test]
fn the_preview_grinds_the_tip_each_shape_is_cut_with() {
    let tool = |kind: &str, dia: f64, flute: f64, oal: f64, tip_angle: Option<f64>, tip_dia: Option<f64>| {
        let shape = ToolShape::of(&json!({
            "number": 1,
            "name": kind,
            "shape": kind,
            "diameter": dia,
            "shank": 3.175,
            "flutes": 2,
            "flute_length": flute,
            "overall_length": oal,
            "tip_angle": tip_angle,
            "tip_diameter": tip_dia,
        }));
        super::tooling::Elevation::of(&shape).expect("a tool with a diameter and a length draws")
    };

    // A square end: full diameter at the deepest point and no point above it.
    let flat = tool("flat", 3.175, 10.0, 38.0, None, None);
    assert!(flat.tip_h.abs() < 1e-12, "a flat end has no point: tip_h {}", flat.tip_h);
    assert!((flat.radius_at(0.0).unwrap() - 1.5875).abs() < 1e-12, "a flat end is full width at the face");

    // A ball: a hemisphere of r = Ø/2 — a point at the bottom, full radius one radius up.
    let ball = tool("ball", 3.175, 10.0, 38.0, None, None);
    assert!(ball.radius_at(0.0).unwrap().abs() < 1e-9, "a ball's deepest point is a point");
    assert!((ball.radius_at(1.5875).unwrap() - 1.5875).abs() < 1e-9, "the ball reaches full diameter one radius up");
    let quarter = ball.radius_at(0.793_75).unwrap();
    let want = (1.5875_f64 * 1.5875 - (1.5875_f64 - 0.793_75).powi(2)).sqrt();
    assert!((quarter - want).abs() < 1e-9, "the ball's flank is a circle: {quarter} vs {want}");

    // A drill: the ISO 118° point — full diameter r/tan(59°) above the apex.
    let drill = tool("drill", 0.2, 3.5, 38.0, None, None);
    let h = 0.1 / 59.0_f64.to_radians().tan();
    assert!((drill.tip_h - h).abs() < 1e-9, "the drill's point is {} mm tall, not {h}", drill.tip_h);
    assert!((drill.radius_at(h).unwrap() - 0.1).abs() < 1e-9, "the point reaches the diameter at its top");
    assert!((drill.radius_at(h * 0.5).unwrap() - 0.05).abs() < 1e-9, "the point's flank is straight at 59°");
    // And the grind steps out to the shank above the flutes: the cutting length is its own body.
    assert!((drill.radius_at(3.5).unwrap() - 0.1).abs() < 1e-9, "at the flute's end the cut is still Ø0.2");
    assert!(drill.radius_at(4.2).unwrap() > 0.9, "the step to the shank begins above the flutes");
    assert!((drill.radius_at(38.0).unwrap() - 1.5875).abs() < 1e-9, "the shank runs on at its own diameter");

    // A V-bit: the cone is the included angle the row states, truncated at its flat.
    let vbit = tool("engraving", 3.175, 9.0, 38.0, Some(30.0), Some(0.2));
    let vh = (1.5875 - 0.1) / 15.0_f64.to_radians().tan();
    assert!((vbit.tip_h - vh).abs() < 1e-9, "the 30° cone is {} mm tall, not {vh}", vbit.tip_h);
    assert!((vbit.radius_at(0.0).unwrap() - 0.1).abs() < 1e-9, "the V-bit's flat is Ø0.2 at the point");
    assert!((vbit.radius_at(vh).unwrap() - 1.5875).abs() < 1e-9, "the cone opens to the full diameter");
}

/// **One groove across the face per flute.** The relief band is what tells an operator at a glance
/// that the bit in their hand is the 2-flute the row says, not the 4-flute beside it on the rack.
#[test]
fn the_preview_lays_one_groove_across_the_face_for_each_flute() {
    let bands = |flutes: usize| {
        let (tip_h, top) = (0.3_f64, 4.0_f64);
        let z = tip_h + 0.4 * (top - tip_h);
        let mut count = 0;
        let mut inside = false;
        for i in 0..=400 {
            let across = -1.0 + 2.0 * i as f32 / 400.0;
            let dark = super::tooling::flute_relief(flutes, tip_h, top, across, z) > 0.5;
            if dark && !inside {
                count += 1;
            }
            inside = dark;
        }
        count
    };
    assert_eq!(bands(1), 1, "a single-flute cutter shows one groove");
    assert_eq!(bands(2), 2, "a two-flute cutter shows two grooves");
    assert_eq!(bands(4), 4, "a four-flute cutter shows four");
    // Above the cutting length the body is plain shank: no flute band on it.
    assert_eq!(super::tooling::flute_relief(2, 0.3, 4.0, -0.39, 4.5), 0.0, "the shank is not fluted");
    assert_eq!(super::tooling::flute_relief(2, 0.3, 4.0, -0.39, 0.1), 0.0, "the tip's grind is not fluted");
}

/// **The brackets live in the gutter.** On the three tools the card was filed against — the
/// reported Ø0.2 drill, a ball endmill and a V-bit — both dimension lines sit left of the widest
/// part of the silhouette, their numbers fit inside the card to the left of them, and the detail
/// box is on the other side of the tool and inside the frame.
#[test]
fn the_preview_dimensions_sit_outside_the_cutter_and_inside_the_card() {
    let frame = Rect::from_min_size(pos2(20.0, 30.0), vec2(376.0, 352.0));
    let tools = [("drill", 0.2_f64, 3.5_f64, 38.0_f64, None), ("ball", 3.175, 10.0, 38.0, None), ("engraving", 3.175, 9.0, 38.0, Some(30.0))];
    for (kind, dia, flute, oal, angle) in tools {
        let shape = ToolShape::of(&json!({
            "number": 1, "name": kind, "shape": kind, "diameter": dia, "shank": 3.175,
            "flutes": 2, "flute_length": flute, "overall_length": oal, "tip_angle": angle,
            "tip_diameter": if angle.is_some() { json!(0.2) } else { json!(null) },
        }));
        let el = super::tooling::Elevation::of(&shape).expect("the tool draws");
        let lay = super::tooling::preview_layout(frame, &el);
        assert!(lay.dimensions, "{kind}: a mounted tool card has room for its brackets");
        let widest_left = lay.axis_x - (el.max_r() as f32) * lay.scale;
        assert!(lay.oal_x < widest_left - 20.0, "{kind}: the OAL line at {} is on the silhouette at {widest_left}", lay.oal_x);
        assert!(lay.flute_x < widest_left - 6.0, "{kind}: the flute line at {} is on the silhouette at {widest_left}", lay.flute_x);
        // Each number is turned beside its own line, so it needs a column ~12 pt wide to the left
        // of it and 18 pt between the two columns. Inside the card is the whole of the contract:
        // a label that runs off the left edge is the drawing the card complained about.
        assert!(lay.oal_x - 16.0 >= frame.left(), "{kind}: the OAL number runs off the card at {}", lay.oal_x - 16.0);
        assert!(lay.oal_x > frame.left() && lay.flute_x > lay.oal_x, "{kind}: the two brackets are ordered");
        assert!(
            lay.flute_x - lay.oal_x >= 18.0,
            "{kind}: the two number columns are {} pt apart and their labels are ~12 pt deep",
            lay.flute_x - lay.oal_x
        );
        // The whole tool, at the card's own scale, is inside the frame.
        assert!(lay.tip_y - (el.oal as f32) * lay.scale >= frame.top() - 0.5, "{kind}: the shank's end leaves the top");
        assert!(lay.tip_y <= frame.bottom() && lay.tip_y > frame.top(), "{kind}: the tip is off the card");
        match lay.detail {
            Some(boxed) => {
                assert!(frame.contains_rect(boxed), "{kind}: the detail box {boxed:?} leaves the card {frame:?}");
                assert!(boxed.left() > lay.axis_x + (el.max_r() as f32) * lay.scale, "{kind}: the detail box sits over the tool");
                assert!(
                    lay.detail_scale > lay.scale * 1.4,
                    "{kind}: a detail at ×{} is not an enlargement of a {:.1} pt/mm drawing",
                    lay.detail_scale / lay.scale,
                    lay.scale
                );
                assert!(lay.detail_span > 0.0, "{kind}: the detail has nothing to show");
            }
            None => assert!(lay.scale > 0.0, "{kind}: no drawing at all"),
        }
    }
}

#[test]
fn probe_shapes_outside_their_clip() {
    fn walk(shape: &egui::Shape, clip: egui::Rect, depth: usize, out: &mut Vec<String>) {
        match shape {
            egui::Shape::Vec(items) => {
                for item in items {
                    walk(item, clip, depth + 1, out);
                }
            }
            egui::Shape::Path(p) => {
                let (mut lo, mut hi) = (p.points[0], p.points[0]);
                for q in &p.points {
                    lo = lo.min(*q);
                    hi = hi.max(*q);
                }
                let (w, h) = (hi.x - lo.x, hi.y - lo.y);
                if w > 200.0 || h > 200.0 || !clip.contains_rect(egui::Rect::from_min_max(lo, hi)) {
                    out.push(format!(
                        "path d={depth} n={} {:.0}x{:.0} ({:.0},{:.0})..({:.0},{:.0}) stroke {:?}",
                        p.points.len(),
                        w,
                        h,
                        lo.x,
                        lo.y,
                        hi.x,
                        hi.y,
                        p.stroke.color
                    ));
                }
            }
            egui::Shape::Mesh(m) => {
                let (mut lo, mut hi) = (m.vertices[0].pos, m.vertices[0].pos);
                for v in &m.vertices {
                    lo = lo.min(v.pos);
                    hi = hi.max(v.pos);
                }
                let (w, h) = (hi.x - lo.x, hi.y - lo.y);
                if w > 200.0 || h > 200.0 || !clip.contains_rect(egui::Rect::from_min_max(lo, hi)) {
                    out.push(format!("mesh d={depth} v={} {:.0}x{:.0} ({:.0},{:.0})..({:.0},{:.0})", m.vertices.len(), w, h, lo.x, lo.y, hi.x, hi.y));
                }
            }
            egui::Shape::LineSegment { points, stroke } => {
                let span = (points[1] - points[0]).length();
                if span > 200.0 {
                    out.push(format!("segment d={depth} span {span:.0} {:?}..{:?} stroke {:?}", points[0], points[1], stroke.color));
                }
            }
            other => match other {
                egui::Shape::Rect(r) => {
                    if !clip.contains_rect(r.rect) {
                        out.push(format!("rect d={depth} {:?} fill {:?}", r.rect, r.fill));
                    }
                }
                _ => {}
            },
        }
    }
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let mut out = Vec::new();
    let mut top = 0;
    for clipped in &h.shapes {
        if matches!(&clipped.shape, egui::Shape::Vec(_)) {
            top += 1;
        }
        walk(&clipped.shape, clipped.clip_rect, 0, &mut out);
    }
    println!("{} shapes, {top} of them vectors, {} suspects", h.shapes.len(), out.len());
    for line in out.iter().take(40) {
        println!("{line}");
    }
}

/// The page paints its own background before anything else: the GPU's last frame is still in the
/// surface behind the UI, so a page that filled only its cards showed the model's edges through
/// the gaps — a wireframe line drawn across the library and the detail card.
#[test]
fn the_page_fills_the_whole_area_it_was_given() {
    let mut h = crate::scenario::Harness::new();
    machine_page(&mut h);
    let t = solidcraft_theme::Tokens::get();
    let area = h.app.shell.content.expect("the shell laid out a content area");
    let covered = h.shapes.iter().any(|clipped| match &clipped.shape {
        egui::Shape::Rect(r) => r.fill == t.panel && r.rect.width() >= area.width() * 0.9 && r.rect.contains(area.center()),
        _ => false,
    });
    assert!(covered, "the page painted no opaque background over {area:?}: {} shapes, none of them a filling rect", h.shapes.len());
}

// ------------------------------------------------- a hand-drawn trace, from the panel alone

/// A job with a sketch on the part's top face and no operation yet: the panel is asked to make the
/// first one itself, which is the whole point of the card — a trace used to be reachable only
/// through `cam.toolpath.add`, i.e. only by an agent.
///
/// The sketch is a 20 mm line down the middle of a 60 x 40 blank: in the stock frame that is
/// (0, 0) to (20, 0), so the row and the plan can be read without a second transformation.
fn trace_job(h: &mut crate::scenario::Harness) -> u64 {
    h.app.run("solid.box", json!({"length": 60, "width": 40, "height": 10})).expect("a box");
    let sketch = h.app.run("sketch.create", json!({"name": "Slot", "plane": "XY", "offset": "10"})).expect("a sketch")["sketch"]
        .as_u64()
        .expect("a sketch id");
    h.app.run("sketch.line", json!({"points": [[30.0, 20.0], [50.0, 20.0]]})).expect("a line");
    h.app.run("sketch.finish", json!({})).expect("a finished sketch");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app
        .run(
            "cam.job.create",
            json!({"face_allowance": 2.0, "tools": [{"number": 1, "diameter": 3.175, "shank": 3.175,
                   "flutes": 2, "rpm": 12000, "feed": 800, "plunge": 200, "stepdown": 1.0, "stepover": 2.0}]}),
        )
        .expect("a job");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    // The size the card is verified at: a 360 pt panel on a tall window holds the whole form.
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    sketch
}

/// An operation's row on the toolpaths card, as the panel names it: `Trace · slot`, and never
/// `Contour · slot`.
fn row_named(h: &mut crate::scenario::Harness, kind: &str, id: &str) -> bool {
    let name = format!("{} · {id}", solidcraft_ui_text::tr(kind));
    h.widget(&name).is_some()
}

/// **A trace is made in the panel.** Pick the sketch, say the cutter runs to the left of the line,
/// press Add: one operation on the job that follows the drawing, and a row that calls it a trace.
#[test]
fn a_trace_is_added_from_the_panel_and_its_row_names_it() {
    let mut h = crate::scenario::Harness::new();
    let sketch = trace_job(&mut h);

    // The kind is one of the chooser's chips, and choosing it asks where the line is.
    click_handle(&mut h, "manufacture:kind:trace");
    assert_eq!(h.app.manufacture.op, Op::Trace);
    assert!(handle_at(&mut h, &format!("manufacture:trace_sketch:{sketch}")).is_some(), "the sketch is not offered");
    // The depth is the operator's: 1.5 mm into a 2 mm allowance.
    type_handle(&mut h, "manufacture:field:depth", "1.5");
    click_handle(&mut h, &format!("manufacture:trace_sketch:{sketch}"));
    click_handle(&mut h, "manufacture:trace_side:left");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    let op = &job["operations"][0];
    assert_eq!(op["op"], "trace", "the panel added something else: {job}");
    assert_eq!(op["path"]["side"], "left", "the side chip did not reach the job: {job}");
    assert_eq!(op["path"]["pieces"], 1, "the sketch's one line is one piece: {job}");
    let length = op["path"]["length_mm"].as_f64().expect("a length");
    assert!((length - 20.0).abs() < 0.01, "the trace follows the drawn line, not {length} mm: {job}");
    let deepest = op["min_z"].as_f64().expect("a depth");
    assert!((deepest + 1.5).abs() < 0.01, "the trace is not cut 1.5 mm deep, but to {deepest}: {job}");

    // **And the row says Trace.** It used to read `Contour · slot` — the `_ => contour` fallback —
    // for a line the operator drew.
    let id = op["id"].as_str().expect("an id").to_string();
    assert!(row_named(&mut h, "ui.manufacture_op_trace", &id), "the row is not named a trace: {job}");
    assert!(h.widget(&format!("{} · {id}", solidcraft_ui_text::tr("ui.manufacture_op_contour"))).is_none(), "the row still wears Contour");
    // The card says what it follows rather than "whole face", which a trace does not cut.
    assert!(crate::scenario::handles("manufacture:op0").len() > 3, "the operation has no card");
    assert_eq!(h.app.manufacture.status.as_deref(), Some(format!("{} {id}", solidcraft_ui_text::tr("ui.manufacture_trace_added"))).as_deref());
}

/// A line typed in the panel, with no sketch at all: the operator who cannot be bothered to draw
/// one still gets the operation, and it follows the numbers he typed in the job's own frame.
#[test]
fn a_typed_line_is_a_trace_with_no_sketch_in_the_design() {
    let mut h = crate::scenario::Harness::new();
    trace_job(&mut h);
    click_handle(&mut h, "manufacture:kind:trace");
    click_handle(&mut h, "manufacture:trace_kind:line");
    type_handle(&mut h, "manufacture:field:depth", "1.5");
    type_handle(&mut h, "manufacture:field:trace_x", "-15");
    type_handle(&mut h, "manufacture:field:trace_y", "5");
    type_handle(&mut h, "manufacture:field:trace_x2", "15");
    type_handle(&mut h, "manufacture:field:trace_y2", "5");
    click_handle(&mut h, "manufacture:add_toolpath");

    let job = panel_job(&mut h);
    let op = &job["operations"][0];
    assert_eq!(op["op"], "trace", "the panel refused the typed line: {:?} — {job}", h.app.manufacture.error);
    assert_eq!(op["path"]["pieces"], 1, "{job}");
    let length = op["path"]["length_mm"].as_f64().expect("a length");
    assert!((length - 30.0).abs() < 0.01, "the typed line is 30 mm long, not {length}: {job}");
    assert_eq!(op["path"]["side"], "on", "no side chip was pressed, so it runs on the line: {job}");
}

/// A trace with neither a sketch nor a number is refused where the operator can read it, and the
/// job is left with no operation at all rather than a guessed one.
#[test]
fn a_trace_with_no_path_is_refused_in_the_panel() {
    let mut h = crate::scenario::Harness::new();
    trace_job(&mut h);
    click_handle(&mut h, "manufacture:kind:trace");
    type_handle(&mut h, "manufacture:field:depth", "1.5");
    click_handle(&mut h, "manufacture:add_toolpath");
    let job = panel_job(&mut h);
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(0), "{job}");
    let error = h.app.manufacture.error.clone().expect("a refusal on the panel");
    assert!(error.contains(solidcraft_ui_text::tr("ui.manufacture_trace_from_x")), "the refusal does not name the field: {error}");
}

/// **The entry, the leads and the blocks are the panel's.** Every one of them is a per-operation
/// choice `cam.toolpath.set` has always taken and no control could reach: this walks the card's
/// editor and reads the job back.
#[test]
fn an_operations_entry_leads_and_blocks_are_editable_from_its_card() {
    let mut h = crate::scenario::Harness::new();
    trace_job(&mut h);
    // A closed path — a full circle typed in the panel — because the seam blend is a closed path's
    // number: the engine refuses it on a line with a sentence naming the gap, which is the right
    // answer and not the one this test is about.
    click_handle(&mut h, "manufacture:kind:trace");
    click_handle(&mut h, "manufacture:trace_kind:arc");
    type_handle(&mut h, "manufacture:field:depth", "1.5");
    type_handle(&mut h, "manufacture:field:trace_x", "0");
    type_handle(&mut h, "manufacture:field:trace_y", "0");
    type_handle(&mut h, "manufacture:field:trace_r", "10");
    type_handle(&mut h, "manufacture:field:trace_start", "0");
    type_handle(&mut h, "manufacture:field:trace_sweep", "360");
    type_handle(&mut h, "manufacture:field:trace_overlap", "0.3");
    click_handle(&mut h, "manufacture:add_toolpath");
    let opened = panel_job(&mut h);
    assert_eq!(opened["operations"][0]["path"]["closed"], true, "the circle did not close: {opened}");
    assert_eq!(opened["operations"][0]["overlap"], 0.3, "the seam blend on the form did not reach the job: {opened}");
    let id = opened["operations"][0]["id"].as_str().expect("an id").to_string();

    // The card's editor opens on the operation, holding what the job holds now.
    click_in_panel(&mut h, "manufacture:op0:edit");
    assert_eq!(h.app.manufacture.edit_op.as_deref(), Some(id.as_str()), "the editor did not open");
    assert_eq!(h.app.manufacture.edit.entry, "auto", "the form is not what the operation holds");

    // Ramp at 3°, an arc lead-in of 2 mm to the left, and one literal line at the start.
    click_in_panel(&mut h, "manufacture:op0:entry:ramp");
    assert_eq!(h.app.manufacture.edit.entry, "ramp", "the ramp chip did not take");
    type_in_panel(&mut h, "manufacture:op0:ramp_angle", "3");
    click_in_panel(&mut h, "manufacture:op0:lead_in:arc");
    type_in_panel(&mut h, "manufacture:op0:lead_in:size", "2");
    click_in_panel(&mut h, "manufacture:op0:lead_in:side:left");
    type_in_panel(&mut h, "manufacture:op0:overlap", "0.4");
    type_in_panel(&mut h, "manufacture:op0:blocks:start", "(probe the setter)");
    click_in_panel(&mut h, "manufacture:op0:apply");

    let job = panel_job(&mut h);
    let op = &job["operations"][0];
    assert!(h.app.manufacture.error.is_none(), "the panel refused the edit: {:?}", h.app.manufacture.error);
    assert_eq!(op["entry"], "ramp", "the entry did not reach the job: {job}");
    assert_eq!(op["ramp_angle"], 3.0, "{job}");
    assert_eq!(op["lead_in"]["kind"], "arc", "the lead-in did not reach the job: {job}");
    assert_eq!(op["lead_in"]["size"], 2.0, "{job}");
    assert_eq!(op["lead_in"]["side"], "left", "{job}");
    assert_eq!(op["overlap"], 0.4, "the seam blend did not reach the job: {job}");
    let blocks: Vec<&str> = op["block_groups"][0]["lines"].as_array().expect("the block").iter().filter_map(|l| l.as_str()).collect();
    assert!(blocks.contains(&"(probe the setter)"), "the literal line is not in the job: {job}");

    // The editor closes on the answer, and the card shows the job again.
    assert!(h.app.manufacture.edit_op.is_none(), "the editor stayed open over the answer");

    // A lead is a choice like any other: None takes it off, and the job says so.
    click_in_panel(&mut h, "manufacture:op0:edit");
    assert_eq!(h.app.manufacture.edit.lead_in_kind, "arc", "the reopened editor does not show the lead");
    assert_eq!(h.app.manufacture.edit.overlap, "0.4", "the reopened editor does not show the seam blend");
    click_in_panel(&mut h, "manufacture:op0:lead_in:");
    click_in_panel(&mut h, "manufacture:op0:apply");
    let job = panel_job(&mut h);
    assert!(job["operations"][0]["lead_in"].is_null(), "the lead survived `None`: {job}");
}

/// The label match has no `_ => contour` arm: a kind the panel has no form for is named as the
/// engine names it, and a trace is named a trace.
#[test]
fn no_operation_kind_borrows_another_ones_label() {
    assert_eq!(kind_label("trace"), solidcraft_ui_text::tr("ui.manufacture_op_trace"));
    assert_eq!(kind_label("engrave"), solidcraft_ui_text::tr("ui.manufacture_op_engrave"));
    assert_eq!(kind_label("vcarve"), solidcraft_ui_text::tr("ui.manufacture_op_vcarve"));
    // A `bore` is a drilling operation this panel has no form for: it is printed in the engine's
    // own word, not as a contour.
    assert_eq!(kind_label("bore"), "bore");
    assert_ne!(kind_label("bore"), kind_label("contour"));
    // And every kind the chooser offers names itself.
    for op in Op::ALL {
        assert_eq!(kind_label(op.id()), solidcraft_ui_text::tr(op.label()), "{} is labelled as something else", op.id());
        // A contour's own row is a contour; every other kind's must not be.
        if op != Op::Contour {
            assert_ne!(solidcraft_ui_text::tr(op.label()), solidcraft_ui_text::tr("ui.manufacture_op_contour"), "{} is named Contour", op.id());
        }
    }
}

// ------------------------------------------------- the blank is a field of the job, not a re-create

/// The card's second acceptance: an operator types a blank size and then presses **Corner**, and
/// the size is still there.
///
/// Both halves of the defect met here. The size reaches the engine as `cam.job.set` on Enter, so
/// nothing is re-created to apply it; and `cam.job.origin` — which moves the zero and not the
/// blank — answers with a job whose stock is unchanged, so the form keeps the text it was given
/// instead of being refilled from a job that never had the number.
#[test]
fn typing_a_stock_size_and_then_pressing_corner_keeps_the_typed_size() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}]),
    );
    // A zero that is still the default makes the Corner button a no-op — it cycles
    // bottom-left → bottom-right → … — and a guard asserting "the zero moved" would then fail for
    // the one reason that is not this card's. Start where an operator with a jig starts, on the
    // far corner, so the click really does move the zero.
    // The engine has one vocabulary for the blank's corners — front and back, the words
    // `doc/cam.rs` documents. The older `bottom_*` spelling arrives only as an alias and is read
    // back as the front one, so seeding through it and then asserting the words that came out is
    // how this fixture used to disagree with itself. Seed in the engine's own vocabulary.
    h.app.run("cam.job.origin", json!({"kind": "stock_corner", "corner": "front_right", "side": "top"})).expect("an origin");
    h.frames(3);
    let before = panel_job(&mut h);
    let id = before["operations"][0]["id"].as_str().expect("an operation").to_string();
    let origin_before = before["origin"]["label"].as_str().expect("an origin").to_string();
    assert!(origin_before.contains("front-right"), "the fixture's zero is the blank's front-right corner: {origin_before}");

    type_in_panel(&mut h, "manufacture:field:stock_size_0", "50");
    type_in_panel(&mut h, "manufacture:field:stock_size_1", "38");
    type_in_panel(&mut h, "manufacture:field:stock_size_2", "10.5");

    let typed = panel_job(&mut h);
    let size: Vec<f64> = typed["stock"]["size"].as_array().expect("a stock").iter().map(|v| v.as_f64().expect("a number")).collect();
    assert_eq!(size, vec![50.0, 38.0, 10.5], "the blank typed into the panel did not reach the job: {typed}");

    click_in_panel(&mut h, "manufacture:origin:corner");

    let job = panel_job(&mut h);
    let size: Vec<f64> = job["stock"]["size"].as_array().expect("a stock").iter().map(|v| v.as_f64().expect("a number")).collect();
    assert_eq!(size, vec![50.0, 38.0, 10.5], "pressing Corner put the blank back: {job}");
    assert_ne!(
        job["origin"]["label"].as_str().expect("an origin"),
        origin_before,
        "Corner did not move the zero: status {:?}, error {:?}, {job}",
        h.app.manufacture.status,
        h.app.manufacture.error
    );
    // **The toolpath is still the toolpath.** This is the whole card: a blank edit used to cost
    // every operation, and the operator's program went with the size they corrected.
    assert_eq!(job["operations"][0]["id"], json!(id), "the toolpath was dropped by the blank edit: {job}");
    let form = &h.app.manufacture.setup_form;
    assert_eq!(form.stock, ["50", "38", "10.5"], "the panel lost the size it was given");
}

/// The reply's own refill, with nothing committed: a field the reply did not move keeps what is in
/// the form. This is the regression on its own — `cam.job.origin` carries the job, and the
/// unconditional `SetupForm::of` in `adopt_job` put the job's blank back over the operator's.
#[test]
fn a_reply_that_did_not_move_the_blank_leaves_the_typing_in_the_form() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}]),
    );
    let before = panel_job(&mut h);
    // Typed and not yet committed: the state a text field is in between two keystrokes.
    h.app.manufacture.setup_form.stock[0] = "61.5".to_string();
    h.app.manufacture.setup_form.offset[1] = "-2.25".to_string();

    click_in_panel(&mut h, "manufacture:origin:corner");

    let form = &h.app.manufacture.setup_form;
    assert_eq!(form.stock[0], "61.5", "an unrelated reply overwrote the typed blank");
    assert_eq!(form.offset[1], "-2.25", "an unrelated reply overwrote the typed part offset");
    let after = panel_job(&mut h);
    assert_eq!(after["stock"]["size"], before["stock"]["size"], "a corner click moved the blank: {after}");
}

/// A blank that cannot hold the part is refused, and the operator keeps both the reason and the
/// number they typed: `cam.job.set` writes nothing when the setup cannot be planned.
#[test]
fn a_blank_too_small_for_the_part_is_refused_in_the_panel() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000,
                "feed": 889, "plunge": 381, "stepdown": 1.016, "stepover": 1.27}]),
    );
    let before = panel_job(&mut h);
    type_in_panel(&mut h, "manufacture:field:stock_size_0", "10");

    let after = panel_job(&mut h);
    assert_eq!(after["stock"]["size"], before["stock"]["size"], "a refused blank moved the job: {after}");
    assert_eq!(after["operations"][0]["id"], before["operations"][0]["id"], "a refused blank dropped the toolpath: {after}");
    let why = h.app.manufacture.error.clone().expect("the refusal is on the panel");
    assert!(why.contains("does not fit"), "the reason is the engine's own: {why}");
    assert_eq!(h.app.manufacture.setup_form.stock[0], "10", "the refused number left the field");
}

/// **Create job asks before it costs the toolpaths.** `cam.job.create` plans a new job and the old
/// one's operations, origin and rack lengths go with it; the button sits beside the blank fields,
/// so a stock edit aimed at the wrong one must not be able to take a cut contour silently.
#[test]
fn create_job_asks_before_dropping_the_toolpaths() {
    let mut h = crate::scenario::Harness::new();
    plate_job(&mut h, json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 9000}]));
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(1), "the fixture holds one toolpath");

    click_in_panel(&mut h, "manufacture:create_job");
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(1), "Create job dropped the toolpath without asking");
    assert!(handle_at(&mut h, "manufacture:create_confirm").is_some(), "there is no way to go ahead with it");
    assert!(handle_at(&mut h, "manufacture:create_cancel").is_some(), "there is no way to keep the job");

    // **Keep the job** leaves it exactly as it was and takes the question away.
    click_handle(&mut h, "manufacture:create_cancel");
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(1));
    assert!(handle_at(&mut h, "manufacture:create_confirm").is_none(), "the question stayed after it was answered");

    // **Create anyway** is what the operator asked for the second time.
    click_in_panel(&mut h, "manufacture:create_job");
    click_handle(&mut h, "manufacture:create_confirm");
    assert_eq!(panel_job(&mut h)["operations"].as_array().map(Vec::len), Some(0), "the confirmed Create job did not start a new job");
}

/// The materials the blank's combo offers: the tool library's own list, in the order it publishes.
fn library_materials(h: &mut crate::scenario::Harness) -> Vec<String> {
    h.app.manufacture.library.as_ref().map(|l| l.materials.clone()).expect("the tool library was never read")
}

/// Press **Create job** the way an operator does, walking past the question it asks when the job it
/// would replace holds toolpaths — and straight through when the program is empty.
fn create_from_panel(h: &mut crate::scenario::Harness) {
    click_in_panel(h, "manufacture:create_job");
    if handle_at(h, "manufacture:create_confirm").is_some() {
        click_handle(h, "manufacture:create_confirm");
    }
}

/// **The job's blank has a material, and the Setup page is where it is read and set.**
///
/// The panel drew every number of the blank and no material at all: an operator could neither see
/// what the cut was priced for nor change it, and the only word the engine ever heard was its own
/// default. The combo in the Stock group offers `tool.library`'s own `materials` — never a list
/// written into this file, which would drift from the numbers the engine derives — and a pick posts
/// `cam.job.set {material}`, which is what re-prices the rack and re-plans every operation.
#[test]
fn the_blank_material_is_offered_and_a_pick_reaches_the_job() {
    let mut h = crate::scenario::Harness::new();
    plate_job(
        &mut h,
        json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 9100,
                "feed": 895, "plunge": 412, "stepdown": 0.912, "stepover": 1.533}]),
    );
    let materials = library_materials(&mut h);
    assert!(materials.iter().any(|m| m == "PVC"), "the library publishes PVC: {materials:?}");

    // The form holds the job's own word for the material, so the combo starts where the job is.
    let job_material = panel_job(&mut h)["material"].as_str().expect("the job's material").to_string();
    assert_eq!(
        h.app.manufacture.setup_form.material, job_material,
        "the panel shows a material the job does not: {job_material}"
    );

    // **Every material the library publishes is one handle in the combo.** The library's dozen rows
    // are taller than the popup the kit draws, and the popup's own scroll area is what reaches the
    // rest: a row is named only while it is on screen (`publish_shown`), so the wheel an operator
    // turns is the wheel this test turns, and a material missing after the last turn is one the
    // combo really does not offer.
    click_in_panel(&mut h, "manufacture:material");
    let mut offered: Vec<String> = Vec::new();
    for _ in 0..40 {
        for (name, _) in crate::scenario::handles("manufacture:material:") {
            if let Some(material) = name.strip_prefix("manufacture:material:")
                && !offered.iter().any(|o| o == material)
            {
                offered.push(material.to_string());
            }
        }
        if materials.iter().all(|m| offered.iter().any(|o| o == m)) {
            break;
        }
        // Wheel over the lowest row on screen: a wheel outside the popup's scroll area turns the
        // panel behind it instead, and the row below the fold never comes up.
        let Some((_, at)) = crate::scenario::handles("manufacture:material:").last().cloned() else {
            panic!("the combo published no row to wheel over, so it offers nothing at all");
        };
        h.call("ui.scroll", json!({ "x": at.x, "y": at.y, "delta": -120.0 }));
        h.frames(2);
    }
    assert_eq!(offered, materials, "the combo does not offer the library's own materials: {offered:?}");

    // PVC sits in the middle of the list: bring it back up if the wheel passed it.
    for _ in 0..40 {
        if handle_at(&mut h, "manufacture:material:PVC").is_some() {
            break;
        }
        let Some((_, at)) = crate::scenario::handles("manufacture:material:").first().cloned() else {
            panic!("the combo closed while scrolling back to PVC");
        };
        h.call("ui.scroll", json!({ "x": at.x, "y": at.y, "delta": 120.0 }));
        h.frames(2);
    }
    click_handle(&mut h, "manufacture:material:PVC");
    let job = panel_job(&mut h);
    assert_eq!(job["material"], json!("PVC"), "the pick did not reach the job: {job}");
    assert_eq!(h.app.manufacture.setup_form.material, "PVC", "the combo fell back after the reply");
}

/// **The rack row says whether its cutter is in a pocket at all**, and saying so reaches the job.
///
/// A hand-loaded cutter is fitted and zeroed before the run, so the program posts no `M6` for it
/// and nothing measures it: the toggle is a fact about the bench, and the row repeats the
/// consequence the operator has to act on (his own Z zero is the cutter's length) as soon as it is
/// on. One click posts `cam.tools.set` — the same command a rack edit posts — and the engine's
/// answer comes back on the row.
#[test]
fn the_rack_row_says_whether_a_cutter_is_hand_loaded() {
    let mut h = crate::scenario::Harness::new();
    plate_job(&mut h, json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 12000}]));
    let row = panel_job(&mut h);
    let row = &row["tools"][0];
    assert_eq!(row["hand_loaded"], json!(false), "a pocketed cutter is the default: {row}");
    assert!(
        !row["notes"].as_array().is_some_and(|n| n.iter().any(|s| s.as_str().unwrap_or("").contains("hand-loaded"))),
        "and it carries no hand-loaded note: {row}"
    );

    click_in_panel(&mut h, "manufacture:t1:hand_loaded");
    let job = panel_job(&mut h);
    let row = &job["tools"][0];
    assert_eq!(row["hand_loaded"], json!(true), "the toggle did not reach the job: {job}");
    assert!(h.app.manufacture.setup_form.tools[0].hand_loaded, "and the row did not keep it");
    let notes: Vec<&str> = row["notes"].as_array().into_iter().flatten().filter_map(|n| n.as_str()).collect();
    assert!(
        notes.iter().any(|n| n.contains("hand-loaded") && n.contains("no `M6`")),
        "the row says what the program does not do: {notes:?}"
    );

    // Off again: the same click, and the job goes back to a rack cutter.
    click_in_panel(&mut h, "manufacture:t1:hand_loaded");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][0]["hand_loaded"], json!(false), "the second click left it on: {job}");
}

/// **Create job builds the blank the panel names.** A job created from the button was aluminium
/// whatever the operator meant, because `material` was the one field of the blank `create_job` never
/// sent. It is sent now, and an unchosen one still sends nothing: the engine's own default job, which
/// is every job this button built before the control existed, so no script changes meaning.
#[test]
fn create_job_posts_the_blanks_material_and_nothing_when_it_is_unset() {
    let mut h = crate::scenario::Harness::new();
    plate_job(&mut h, json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2}]));
    let engine_default = panel_job(&mut h)["material"].as_str().expect("a material").to_string();
    assert_eq!(engine_default, "aluminum_6061", "the engine's default blank");

    // The material the panel shows is the material the next Create job builds.
    h.app.manufacture.setup_form.material = "PVC".to_string();
    h.frames(2);
    create_from_panel(&mut h);
    let created = panel_job(&mut h);
    assert_eq!(created["material"], json!("PVC"), "Create job built the engine's default: {created}");

    // …and clearing it is going back to the job this button always built.
    h.app.manufacture.setup_form.material.clear();
    h.frames(2);
    create_from_panel(&mut h);
    let job = panel_job(&mut h);
    assert_eq!(job["material"], json!(engine_default), "an unset material stopped being the engine's default: {job}");
}

/// **The tip's height over the blank is drawn as a line to the face.** The reported frame read
/// `Z 10.00` while the drawn tip looked to be sitting on the stock: the badge and the tool agree
/// (both are `path.at`), but with nothing under the tip the 10 mm gap had no cue at all. The gauge
/// is that cue, and its two ends are the tool's own X/Y with the face at the CAM datum — so what a
/// screenshot measures between them is the number the badge prints.
#[test]
fn the_tip_height_is_measured_from_the_blank_face() {
    let size = [304.8, 240.0, 10.03];
    let (face, tip) = standoff([-124.0, 95.33, 10.0], size).expect("a rapid 10 mm over the blank has a gap to draw");
    assert_eq!(face, [-124.0, 95.33, 0.0], "the gauge must rise from the stock top");
    assert_eq!(tip, [-124.0, 95.33, 10.0], "and end at the tool's own tip");
    assert!((tip[2] - face[2] - 10.0).abs() < 1e-9, "10.00 on the badge is 10.00 mm of daylight");

    // Inside the material the same line measures the engagement: the tip is the bottom end.
    let (face, tip) = standoff([-124.0, 95.33, -6.0], size).expect("a tip 6 mm into the blank still has a datum");
    assert_eq!((face[2], tip[2]), (0.0, -6.0));

    // On the face there is no gap, and beside the blank there is no face under the tip.
    assert!(standoff([0.0, 0.0, 0.0], size).is_none(), "a cutter on the face has no daylight to draw");
    assert!(standoff([0.0, 0.0, 10.0], size).is_some());
    assert!(standoff([size[0], 0.0, 10.0], size).is_none(), "beside the blank there is nothing to measure from");
}

// ---------------------------------------------------------------- the spindle nose

/// The machine profile the app reads for a C1 job, as `cam.job` replies with it.
fn c1_profile() -> Value {
    serde_json::from_str(include_str!("../../engine/machines/carvera_c1.json")).expect("the C1 profile parses")
}

/// Every point the frame painted, so a test can measure the picture instead of trusting the code
/// that computed it.
fn painted_points(output: &egui::FullOutput) -> Vec<Pos2> {
    fn walk(shape: &egui::Shape, out: &mut Vec<Pos2>) {
        match shape {
            egui::Shape::Path(path) => out.extend(path.points.iter().copied()),
            egui::Shape::Circle(circle) => out.push(circle.center),
            egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, out)),
            _ => {}
        }
    }
    let mut out = Vec::new();
    for clipped in &output.shapes {
        walk(&clipped.shape, &mut out);
    }
    out
}

/// The nose the viewport draws is the profile's own section list — the same one `cam.verify`
/// sweeps — so the shape on the page and the clearance line beside it are one machine.
#[test]
fn the_nose_is_the_profiles_own_measured_sections() {
    let nose = Nose::of(&c1_profile()).expect("the C1 profile carries a measured nose");
    assert_eq!(nose.sections.len(), 3, "collar, cartridge boss, head");
    assert_eq!(nose.sections[0].from, 0.0, "the stack starts where the tool leaves the spindle");
    assert_eq!(nose.sections[0].shape.reach(), [8.30, 8.30], "the Ø16.6 collet collar");
    assert_eq!(nose.sections[0].to, 22.64);
    assert_eq!(nose.sections[1].shape.reach(), [20.78, 20.89], "the 41.6 × 41.8 cartridge boss");
    assert_eq!((nose.sections[1].from, nose.sections[1].to), (22.64, 46.98));
    // The head is drawn at the STEP body's own size — 84.84 × 130 mm — not at the padded envelope
    // the clearance check sweeps (106 × 166 mm, `half: [53, 83]`). Both numbers are the profile's;
    // the drawing uses the one an operator can measure against the machine.
    assert_eq!(nose.sections[2].shape.reach(), [42.42, 65.0], "the 84.84 × 130 mm head block");
    assert_eq!(nose.sections[2].envelope.as_ref().map(NoseShape::reach), Some([53.0, 83.0]), "and the sweep still walks the 106 × 166 mm envelope");
    assert_eq!((nose.sections[2].from, nose.sections[2].to), (46.98, 186.24));
    assert!(nose.sections[0].envelope.is_none(), "the collar has one size: nothing padded about it");
    assert!(nose.sections[1].envelope.is_none(), "nor the boss");
    // A section that is a body of revolution, and two that are boxes: the collar is drawn as a
    // ring, the boss and the head as rectangles.
    assert!(matches!(nose.sections[0].shape, NoseShape::Disc { .. }), "the collar is round");
    assert!(nose.sections[1].shape.corners([0.0, 0.0]).is_some(), "the boss is a box");
    assert!(nose.sections[2].shape.corners([0.0, 0.0]).is_some(), "the head is a box");
}

/// A machine whose profile never measured a nose draws nothing invented: no sections, a stack
/// that does not start at the tool's exit, or a section that is neither a disc nor a box all come
/// back `None`, which is what keeps the drawn nut and its label.
#[test]
fn a_profile_with_no_measured_nose_keeps_the_drawn_nut() {
    assert!(Nose::of(&json!({})).is_none(), "a reply with no machine");
    assert!(Nose::of(&json!({"spindle": {}})).is_none(), "a spindle with no holder");
    assert!(Nose::of(&json!({"spindle": {"holder": {"sections": []}}})).is_none(), "an empty stack");
    assert!(
        Nose::of(&json!({"spindle": {"holder": {"sections": [{"from": 2.0, "to": 9.0, "radius": 8.3}]}}})).is_none(),
        "a stack that starts above the tool's exit cannot be placed"
    );
    assert!(Nose::of(&json!({"spindle": {"holder": {"sections": [{"from": 0.0, "to": 9.0}]}}})).is_none(), "a section with no shape");
}

/// The cartridge boss sits round the **tool**, not round the machine origin: its box is the
/// profile's half-sizes about the tool's own X/Y, which is why the picture and the check agree
/// about where the body is.
#[test]
fn the_cartridge_boss_is_drawn_round_the_tool_it_stands_on() {
    let at = [31.59, -24.92];
    let boss = NoseShape::Rect { half: [20.78, 20.89], centre: [0.0, 0.0] };
    let corners = boss.corners(at).expect("a rectangle has corners");
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for c in corners {
        lo = [lo[0].min(c[0]), lo[1].min(c[1])];
        hi = [hi[0].max(c[0]), hi[1].max(c[1])];
    }
    assert!((hi[0] - lo[0] - 41.56).abs() < 1e-9, "41.56 mm across X: {lo:?} … {hi:?}");
    assert!((hi[1] - lo[1] - 41.78).abs() < 1e-9, "41.78 mm across Y: {lo:?} … {hi:?}");
    assert!(((lo[0] + hi[0]) / 2.0 - at[0]).abs() < 1e-9, "centred on the tool's X");
    assert!(((lo[1] + hi[1]) / 2.0 - at[1]).abs() < 1e-9, "centred on the tool's Y");
    // An off-axis section keeps its own offset from the tool, as the head block's profile says.
    let off = NoseShape::Rect { half: [5.0, 4.0], centre: [10.0, -6.0] };
    let corners = off.corners(at).expect("a rectangle has corners");
    assert!(((corners[0][0] + corners[2][0]) / 2.0 - (at[0] + 10.0)).abs() < 1e-9);
    assert!(((corners[0][1] + corners[2][1]) / 2.0 - (at[1] - 6.0)).abs() < 1e-9);
}

/// What the page shows for a Ø3.175 cutter in the C1's nose: the collar's drawn width is the
/// profile's Ø16.6 mm at the view's own scale, not a multiple of the cutter. The clearance line
/// beside it names the same Ø16.6, so one pixel of the picture is the number the check reports.
#[test]
fn the_drawn_collar_is_the_profiles_diameter_on_the_page() {
    let scale = 6.0_f32; // px per mm, stated: a 40 mm part is 240 px across
    let view = View3 {
        origin: pos2(200.0, 200.0),
        scale,
        // The workspace's own three-quarter view (yaw 45°, pitch 30°): horizontal extents are
        // exact under this projection at any yaw, which is what makes the width measurable.
        yaw: (std::f32::consts::FRAC_1_SQRT_2, std::f32::consts::FRAC_1_SQRT_2),
        pitch: (0.5, 0.866_025_4),
        spin: Spin::NONE,
    };
    let tool = ToolShape {
        number: 1,
        name: "T1".to_string(),
        kind: "flat".to_string(),
        tip: TipShape::Flat,
        radius: Some(1.5875),
        flute: Some(16.0),
        oal: Some(22.0),
        shank: Some(1.5875),
        flutes: 2,
        angle: None,
        tip_dia: None,
        corner_r: None,
    };
    // One body only — the collar — so every point painted wider than the cutter belongs to it.
    let nose = Nose { sections: vec![NoseSection { from: 0.0, to: 22.64, shape: NoseShape::Disc { radius: 8.30 }, envelope: None }] };
    let ctx = egui::Context::default();
    let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
        let _ = draw_tool(ui.painter(), &CamView::Painter(view), [0.0, 0.0, 0.0], &tool, false, &solidcraft_theme::Tokens::get(), 40, Some(&nose), false);
    });
    output.textures_delta.clear();
    let points = painted_points(&output);
    assert!(!points.is_empty(), "the tool and its nose painted nothing");
    let (mut min_x, mut max_x) = (f32::MAX, f32::MIN);
    for p in &points {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
    }
    let drawn_mm = (max_x - min_x) / scale;
    assert!(
        (drawn_mm - 16.6).abs() < 0.2,
        "the drawn collar is {drawn_mm:.2} mm across at {scale} px/mm, the profile's Ø16.6 is the \
         clearance line's number: {} px wide",
        max_x - min_x
    );
}

/// The camera's own axis, the one the projection measures along: a face whose normal points along
/// it is a face the camera can see. Checked against `nearness`, which is what the projection and
/// the painter's occlusion are both built on, so the two can never drift apart again.
#[test]
fn the_eye_direction_is_the_axis_nearness_measures_along() {
    let h = 0.05_f64;
    for yaw_deg in [0.0_f32, 17.0, 45.0, 90.0, 137.0, 180.0, 271.0, 355.0] {
        for pitch_deg in [0.0_f32, 8.0, 30.0, 71.0, 90.0] {
            let (sy, cy) = yaw_deg.to_radians().sin_cos();
            let (sp, cp) = pitch_deg.to_radians().sin_cos();
            let view = View3 { origin: pos2(100.0, 100.0), scale: 4.0, yaw: (sy, cy), pitch: (sp, cp), spin: Spin::NONE };
            let back = view.back();
            // `nearness` is linear, so a central difference over 2h is its gradient exactly.
            let g = [
                (view.nearness(h, 0.0, 0.0) - view.nearness(-h, 0.0, 0.0)) / (2.0 * h) as f32,
                (view.nearness(0.0, h, 0.0) - view.nearness(0.0, -h, 0.0)) / (2.0 * h) as f32,
                (view.nearness(0.0, 0.0, h) - view.nearness(0.0, 0.0, -h)) / (2.0 * h) as f32,
            ];
            let len = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
            for (i, dir) in g.iter().enumerate() {
                let want = (dir / len) as f32;
                assert!(
                    (back[i] - want).abs() < 1e-5,
                    "yaw {yaw_deg} pitch {pitch_deg}: the eye is at {back:?}, but nearness grows \
                     toward {:?} — a camera a quarter turn out in yaw culls the faces it can see",
                    [g[0] / len, g[1] / len, g[2] / len]
                );
            }
        }
    }
}

/// Every face the frame painted, so a test can ask what the page shows rather than what the code
/// meant to show.
fn painted_faces(output: &egui::FullOutput) -> Vec<Vec<Pos2>> {
    fn walk(shape: &egui::Shape, out: &mut Vec<Vec<Pos2>>) {
        match shape {
            egui::Shape::Path(path) => out.push(path.points.clone()),
            egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, out)),
            _ => {}
        }
    }
    let mut out = Vec::new();
    for clipped in &output.shapes {
        walk(&clipped.shape, &mut out);
    }
    out
}

/// A body, not a roof: level with the machine the page has to show the cartridge boss's sides
/// running from the collar's top to its own. With the eye a quarter turn out in yaw every side
/// face failed the facing test and the boss painted as its top face alone — a 41.6 mm lid floating
/// 22.64 mm above the collar with a hole where its sides should be.
#[test]
fn the_cartridge_boss_is_painted_as_sides_and_not_only_a_roof() {
    let scale = 6.0_f32; // px per mm, stated: the boss is ~250 px across the page
    let view = View3 {
        origin: pos2(200.0, 200.0),
        scale,
        // Level with the machine: the camera an operator uses to see the collar against the work.
        yaw: (0.0, 1.0),
        pitch: (0.139_173_1, 0.990_268_07), // 8°
        spin: Spin::NONE,
    };
    let (oal, from, to, half) = (22.0_f64, 22.64_f64, 46.98_f64, [20.78_f64, 20.89]);
    let tool = ToolShape {
        number: 1,
        name: "T1".to_string(),
        kind: "flat".to_string(),
        tip: TipShape::Flat,
        radius: Some(1.5875),
        flute: Some(16.0),
        oal: Some(oal),
        shank: Some(1.5875),
        flutes: 2,
        angle: None,
        tip_dia: None,
        corner_r: None,
    };
    let nose = Nose { sections: vec![NoseSection { from, to, shape: NoseShape::Rect { half, centre: [0.0, 0.0] }, envelope: None }] };
    let ctx = egui::Context::default();
    let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
        let _ = draw_tool(ui.painter(), &CamView::Painter(view), [0.0, 0.0, 0.0], &tool, false, &solidcraft_theme::Tokens::get(), 40, Some(&nose), false);
    });
    output.textures_delta.clear();
    // What a side of this section is on the page: the span of its own height `to − from`
    // foreshortened by `cos pitch` down the page, and its width `2 × half[1]` across it.
    let (sp, cp) = view.pitch;
    let want_h = (to - from) * cp as f64 * scale as f64;
    let want_w = 2.0 * half[1] * scale as f64;
    let mut sides = 0;
    let mut painted = 0;
    let axis = view.at(0.0, 0.0, 0.0).x;
    for face in painted_faces(&output) {
        if face.len() != 4 {
            continue;
        }
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        let (mut lx, mut hx) = (f32::MAX, f32::MIN);
        for p in &face {
            lo = lo.min(p.y);
            hi = hi.max(p.y);
            lx = lx.min(p.x);
            hx = hx.max(p.x);
        }
        // Tall enough to be a side of the boss rather than its roof or the cutter's own facets,
        // and standing over the tool's axis.
        if (hi - lo) < want_h as f32 * 0.5 || (lx + hx) / 2.0 - axis > 2.0 || axis - (lx + hx) / 2.0 > 2.0 {
            continue;
        }
        painted += 1;
        let (across, up) = ((hx - lx) as f64, (hi - lo) as f64);
        assert!(
            (up - want_h).abs() < 1.0,
            "a side of the boss is {up:.1} px tall, its {:.2} mm of height at {scale} px/mm and \
             pitch {:.0}° is {want_h:.1} px",
            to - from,
            (sp as f64).asin().to_degrees()
        );
        assert!(
            (across - want_w).abs() < 1.0,
            "the boss's side is {across:.1} px across, the profile's {:.2} mm is {want_w:.1} px \
             at {scale} px/mm",
            want_w / scale as f64
        );
        sides += 1;
    }
    assert!(
        sides >= 1,
        "the cartridge boss painted no side at all ({painted} candidate faces in the frame): it \
         is a roof with a hole under it, not the 41.6 × 41.8 mm body the clearance line names"
    )
}

/// **The travel-envelope cage is a diagnostic, not part of the table.** The reported frame carried
/// a grey dashed box standing over the stock — the firmware's Z-limit volume — with its verticals
/// reading as leader lines. It is drawn only when `Layer::Envelope` is asked for; the plate, its
/// grid, the job's zero and the measured spindle nose are the default frame.
#[test]
fn the_travel_envelope_cage_is_behind_the_diagnostic_layer() {
    let m = MachineFrame::of(SIZE, &stock_at(180.0, 120.0, [0.0; 4]), &carvera()).expect("a frame");
    let (yaw, pitch) = ANGLES[0];
    let view = View3 { origin: pos2(0.0, 0.0), scale: 3.0, yaw: yaw.to_radians().sin_cos(), pitch: pitch.to_radians().sin_cos(), spin: Spin::NONE };
    let t = solidcraft_theme::Tokens::get();
    let cage = separate_from_page(super::machine::ENVELOPE_EDGE, cam_page(t.viewport_top));
    let frame = |envelope: bool| {
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            super::machine::draw_table(ui.painter(), &CamView::Painter(view), &m, SIZE, &t, &[], None, false, envelope);
        });
        output.textures_delta.clear();
        output
    };
    let count = |output: &egui::FullOutput| {
        fn walk(shape: &egui::Shape, colour: egui::Color32, n: &mut usize) {
            match shape {
                egui::Shape::LineSegment { stroke, .. } if stroke.color == colour => *n += 1,
                egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, colour, n)),
                _ => {}
            }
        }
        let mut n = 0;
        for clipped in &output.shapes {
            walk(&clipped.shape, cage, &mut n);
        }
        n
    };
    assert_eq!(count(&frame(false)), 0, "the default table frame still draws the travel-envelope cage");
    assert!(count(&frame(true)) > 0, "asking for the diagnostic drew no cage at all");
}

/// Every path the frame painted, with its own fill and stroke: what a test reads to ask which
/// body a face belongs to. The spindle head is the only translucent thing on the page, so its
/// alpha identifies it; a body's tone is its fill.
fn painted_paths(output: &egui::FullOutput) -> Vec<(Vec<Pos2>, egui::Color32, Option<egui::Color32>)> {
    fn colour(stroke: &egui::epaint::PathStroke) -> Option<egui::Color32> {
        match stroke.color {
            egui::epaint::ColorMode::Solid(c) => Some(c),
            _ => None,
        }
    }
    fn walk(shape: &egui::Shape, out: &mut Vec<(Vec<Pos2>, egui::Color32, Option<egui::Color32>)>) {
        match shape {
            egui::Shape::Path(path) => out.push((path.points.clone(), path.fill, colour(&path.stroke))),
            egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, out)),
            egui::Shape::LineSegment { points, stroke } => {
                out.push((points.to_vec(), egui::Color32::TRANSPARENT, Some(stroke.color)));
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    for clipped in &output.shapes {
        walk(&clipped.shape, &mut out);
    }
    out
}

/// The cutter the reported job runs: Ø3.175 flat, 17 mm of flute, 25 mm overall.
fn o_flute_shape(oal: f64) -> ToolShape {
    ToolShape {
        number: 1,
        name: "T1".to_string(),
        kind: "flat".to_string(),
        tip: TipShape::Flat,
        radius: Some(1.5875),
        flute: Some(17.0),
        oal: Some(oal),
        shank: Some(1.5875),
        flutes: 2,
        angle: None,
        tip_dia: None,
        corner_r: None,
    }
}

/// **The head block is drawn at the size the STEP body has, not at the box the clearance check
/// pads it to.** The card measured the reported frame against the stock and found the head
/// missing altogether — it was drawn as the outline of its 106 × 166 mm envelope, a wireframe
/// fence standing over the work. It is now a body, and its own 84.84 × 130 mm block is what the
/// page measures: at a yaw where a screen axis is exact, the drawn width is the profile's number
/// and is *not* the envelope's.
#[test]
fn the_spindle_head_is_drawn_as_the_step_block_and_not_as_its_envelope() {
    let scale = 3.0_f32; // px per mm, stated: the 130 mm head is 390 px across
    let nose = Nose::of(&c1_profile()).expect("the C1 profile carries a measured nose");
    let tool = o_flute_shape(25.0);
    // Yaw 0 puts the machine's Y across the page (`x1 = −y`), yaw 90 its X: both are exact at any
    // pitch, which is what makes the two spans measurable without unpicking the projection.
    for (yaw_deg, want_mm, envelope_mm) in [(0.0_f32, 130.0_f32, 166.0_f32), (90.0, 84.84, 106.0)] {
        let view = View3 {
            origin: pos2(600.0, 1600.0),
            scale,
            yaw: yaw_deg.to_radians().sin_cos(),
            pitch: 30.0_f32.to_radians().sin_cos(),
            spin: Spin::NONE,
        };
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            let _ =
                draw_tool(ui.painter(), &CamView::Painter(view), [0.0, 0.0, 0.0], &tool, false, &solidcraft_theme::Tokens::get(), 40, Some(&nose), false);
        });
        output.textures_delta.clear();
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        let mut glazed = 0;
        for (points, fill, _) in painted_paths(&output) {
            if fill.a() != SPINDLE_HEAD_ALPHA || points.len() != 4 {
                continue;
            }
            glazed += 1;
            for p in &points {
                lo = lo.min(p.x);
                hi = hi.max(p.x);
            }
        }
        assert!(glazed >= 2, "the head painted no body at yaw {yaw_deg}°: {glazed} glazed faces");
        let drawn = (hi - lo) / scale;
        assert!(
            (drawn - want_mm).abs() < 0.2,
            "the head is drawn {drawn:.2} mm across at yaw {yaw_deg}°, and the STEP body measures \
             {want_mm:.2} mm there (the sweep's envelope would be {envelope_mm:.2})"
        );
    }
}

/// **The glass head is a body you look through, not a cage of bright edges.** The reported frame
/// had the head and cartridge as translucent boxes outlined in white against a ghost volume: the
/// near faces were painted and nothing else, so the block was four edges round the page and every
/// seam read as wire. The fix is a far tint: the head's back faces are painted at a quarter of its
/// near alpha, which is what gives the volume something to be seen through. This pins both ends —
/// the near faces at the declared alpha, and at least one interior face at the body's own tint.
#[test]
fn the_glass_head_is_painted_with_a_body_and_not_only_its_edges() {
    let nose = Nose::of(&c1_profile()).expect("the C1 profile carries a measured nose");
    let tool = o_flute_shape(25.0);
    let view = View3 {
        origin: pos2(600.0, 1600.0),
        scale: 3.0,
        yaw: 45.0_f32.to_radians().sin_cos(),
        pitch: 30.0_f32.to_radians().sin_cos(),
        spin: Spin::NONE,
    };
    let ctx = egui::Context::default();
    let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
        let _ = draw_tool(ui.painter(), &CamView::Painter(view), [0.0, 0.0, 0.0], &tool, false, &solidcraft_theme::Tokens::get(), 40, Some(&nose), false);
    });
    output.textures_delta.clear();
    let (mut near, mut far) = (0, 0);
    for (points, fill, _) in painted_paths(&output) {
        if points.len() != 4 {
            continue;
        }
        if fill.a() == SPINDLE_HEAD_ALPHA {
            near += 1;
        } else if fill.a() == SPINDLE_HEAD_ALPHA / 4 {
            far += 1;
        }
    }
    assert!(near >= 2, "the head painted {near} near faces at alpha {SPINDLE_HEAD_ALPHA}");
    assert!(
        far >= 1,
        "the head painted no interior face: {far} at alpha {} — with near faces alone it is a \
         wire cage round the page again",
        SPINDLE_HEAD_ALPHA / 4
    );
}

/// **The tip's height gauge is legible over the stock it is drawn on.** The gauge reads the same
/// `path.at` the badge prints, but its first pass drew that line in the theme's near-white text
/// colour over a pale machined face: the 10 mm rapid measured under 1.2:1 and the card read the
/// tip as sitting on the stock. The ink now has to clear the stock's own top tone by 3:1 — the
/// figure the CAM palette is already judged by — or it is a line nobody can follow.
#[test]
fn the_tip_gauge_reads_against_the_stock_it_is_drawn_over() {
    use super::palette::{GAUGE_INK, TOP_FACE, luma};
    let (ink, face) = (luma(GAUGE_INK), luma(TOP_FACE));
    let ratio = (face.max(ink) + 5.0) / (face.min(ink) + 5.0);
    assert!(
        ratio >= 3.0,
        "the gauge ink is L {ink:.1} on a stock face of L {face:.1}: {ratio:.2}:1, under the 3:1 \
         the picture holds every body to"
    );
}

/// **Three bodies, three tones, and the sweep is behind a view option.** The frame that was
/// reported drew the collar and the boss as one near-black mass, and drew the head's envelope as
/// a grey wireframe over the stock. Now: every face of the nose is lighter than the page it is
/// painted on by a readable margin, the collar and the boss are at least a fifth of the scale
/// apart in luminance, and the sweep's own tone is nowhere in the default frame — only in a frame
/// that asked for it.
#[test]
fn the_nose_is_three_readable_bodies_and_the_sweep_is_a_view_option() {
    use super::palette::{cam_page, lit, luma};
    let t = solidcraft_theme::Tokens::get();
    let page = luma(cam_page(t.viewport_top));
    let top = |c: egui::Color32| luma(lit(c, [0.0, 0.0, 1.0]));
    let (collar, boss, head) = (top(SPINDLE_COLLAR), top(SPINDLE_BOSS), top(SPINDLE_HEAD));
    let gap = |a: f32, b: f32| (a - b).abs();
    for (what, tone) in [("collar", collar), ("boss", boss), ("head", head)] {
        assert!(
            tone - page > 25.0,
            "the {what} is drawn at L {tone:.1} on a page of L {page:.1}: it disappears into the \
             canvas, which is the reported small unlit cube"
        );
    }
    assert!(gap(collar, boss) > 20.0, "collar L {collar:.1} against boss L {boss:.1}: one mass, not two bodies");
    assert!(gap(boss, head) > 20.0, "boss L {boss:.1} against head L {head:.1}");
    assert!(gap(collar, head) > 20.0, "collar L {collar:.1} against head L {head:.1}");

    // And the renderer really paints them: with the profile's nose, the frame carries three or
    // more distinct tones above the tool's own exit, and the sweep's tone is absent.
    let nose = Nose::of(&c1_profile()).expect("the C1 profile carries a measured nose");
    let tool = o_flute_shape(25.0);
    let view = View3 {
        origin: pos2(600.0, 1600.0),
        scale: 3.0,
        yaw: 45.0_f32.to_radians().sin_cos(),
        pitch: 30.0_f32.to_radians().sin_cos(),
        spin: Spin::NONE,
    };
    let sweep_tone = separate_from_page(SPINDLE_SWEEP, cam_page(t.viewport_top));
    let frame = |envelope: bool| {
        let ctx = egui::Context::default();
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            let _ = draw_tool(ui.painter(), &CamView::Painter(view), [0.0, 0.0, 0.0], &tool, false, &t, 40, Some(&nose), envelope);
        });
        output.textures_delta.clear();
        output
    };
    let above_the_tool = view.at(0.0, 0.0, 25.0).y;
    let default = frame(false);
    let mut tones: Vec<f32> = Vec::new();
    for (points, fill, _) in painted_paths(&default) {
        if fill.a() < 200 || points.len() != 4 || points.iter().any(|p| p.y >= above_the_tool) {
            continue;
        }
        let l = luma(fill);
        if !tones.iter().any(|t| (t - l).abs() < 12.0) {
            tones.push(l);
        }
    }
    assert!(
        tones.len() >= 3,
        "the nose is painted in {} tone(s) above the tool ({tones:?}): the collar, the boss and \
         the head have to be told apart",
        tones.len()
    );
    assert!(
        !painted_paths(&default).iter().any(|(_, fill, stroke)| *fill == sweep_tone || *stroke == Some(sweep_tone)),
        "the clearance sweep is in the default frame: a fence over the work, which is what the \
         card called construction debris"
    );
    let with_sweep = frame(true);
    assert!(
        painted_paths(&with_sweep).iter().any(|(_, fill, stroke)| *fill == sweep_tone || *stroke == Some(sweep_tone)),
        "the sweep layer asked for the envelopes and nothing was drawn"
    );
}

/// **The cartridge boss draws two faces, not one flat silhouette.** The reported frame's box was
/// lit by the scene's overhead key, which puts both of its vertical faces within four luma of each
/// other; the box then paints as a dark cut-out — the "small unlit dark cube". The nose's boxes are
/// lit from the operator's side instead, and this pins that: at the three-quarter view the frame
/// carries two visibly different boss tones, and the shaded one still clears the page.
#[test]
fn the_cartridge_boss_draws_two_faces_and_not_one_flat_silhouette() {
    use super::palette::{cam_page, lit_face, luma};
    let t = solidcraft_theme::Tokens::get();
    let page = luma(cam_page(t.viewport_top));
    // The two faces a yaw-45° frame shows: +X and −Y.
    let right = luma(lit_face(SPINDLE_BOSS, [1.0, 0.0, 0.0]));
    let front = luma(lit_face(SPINDLE_BOSS, [0.0, -1.0, 0.0]));
    assert!(
        (right - front).abs() >= 20.0,
        "the boss's two visible faces are L {right:.1} and L {front:.1}: one flat silhouette, \
         which is the unlit cube the operator reported"
    );
    assert!(
        right.min(front) - page >= 25.0,
        "the boss's shaded face is L {:.1} on a page of L {page:.1}: it disappears into the canvas",
        right.min(front)
    );

    // And the painter really walks those two normals: both tones are on the page.
    let nose = Nose::of(&c1_profile()).expect("the C1 profile carries a measured nose");
    let view = View3 {
        origin: pos2(600.0, 1600.0),
        scale: 3.0,
        yaw: 45.0_f32.to_radians().sin_cos(),
        pitch: 30.0_f32.to_radians().sin_cos(),
        spin: Spin::NONE,
    };
    let ctx = egui::Context::default();
    let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
        let _ = draw_tool(ui.painter(), &CamView::Painter(view), [0.0, 0.0, 0.0], &o_flute_shape(25.0), false, &t, 40, Some(&nose), false);
    });
    output.textures_delta.clear();
    let fills: Vec<f32> = painted_paths(&output).into_iter().filter(|(_, fill, _)| fill.a() == 255).map(|(_, fill, _)| luma(fill)).collect();
    for (what, tone) in [("bright", right.max(front)), ("shaded", right.min(front))] {
        assert!(fills.iter().any(|l| (l - tone).abs() <= 1.0), "the frame has no {what} boss face at L {tone:.1}: painted tones {fills:?}");
    }
}

// ------------------------------------------------------- the operation card's Z heights
/// The Z heights a posted program **feeds flat at**, read off the text as modal G-code: a `G1`
/// block carrying no Z word cuts at the height the block before it left — that is a pass. A ramp
/// always carries its Z, so its many steps are never mistaken for levels. The second number is the
/// highest Z any `G1` names: the height the cut's entry plunges from, the top of its span.
fn modal_cutting_z(program: &str) -> (Vec<f64>, f64) {
    let mut fed: Vec<f64> = Vec::new();
    let mut z: Option<f64> = None;
    let mut highest = f64::NEG_INFINITY;
    for line in program.lines() {
        let code = line.split(';').next().unwrap_or_default().trim();
        if !code.starts_with("G1 ") {
            continue;
        }
        match code.split_whitespace().find(|w| w.starts_with('Z')) {
            Some(word) => {
                z = word[1..].parse::<f64>().ok();
                if let Some(v) = z {
                    highest = highest.max(v);
                }
            }
            None => {
                if let Some(v) = z
                    && !fed.contains(&v)
                {
                    fed.push(v);
                }
            }
        }
    }
    (fed, highest)
}

/// **The card's level count is the number of passes the posted program makes.**
///
/// The r43a blank is a through contour 10.025 mm deep at `down 3.00` holding four tabs 1.25 mm
/// high. The program makes four passes — −3.00, −6.00, −9.00 and −10.025 — and also feeds at the
/// tab bridge (−8.775) and at the blank's top as it enters. Counting every height the path feeds
/// at said "6 Z levels", straight beneath `down 3.00`: a number no operator could reconcile with
/// the four passes in front of him. The count is the passes now, the bridge is named beside it,
/// and the range is the span of the cut rather than the height the machine retracts to.
#[test]
fn the_cards_level_count_is_the_passes_the_posted_program_makes() {
    let mut h = crate::scenario::Harness::new();
    h.app.run("solid.box", json!({"length": 40, "width": 30, "height": 10.025})).expect("a box");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
    h.app
        .run(
            "cam.job.create",
            json!({
                "stock": [60.0, 50.0, 10.025],
                "tools": [{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 12000,
                           "feed": 1000, "plunge": 200, "stepdown": 3.0, "stepover": 0.45,
                           "flute_length": 25.0, "overall_length": 38.0}],
            }),
        )
        .expect("a job");
    h.app
        .run(
            "cam.toolpath.add",
            json!({
                "op": "contour", "depth": 10.025, "stepdown": 3.0, "side": "outside", "id": "contour-2",
                "tabs": {"count": 4, "width": 5.0, "height": 1.25},
            }),
        )
        .expect("a through contour");

    // The program the card is checked against: the engine's own post of this job. Forced because
    // the blank is larger than the part by design (the offcut the tabs hold it in), which
    // `cam.verify` rightly reports as material left standing; this asserts the Z heights the
    // program feeds at, not whether the outline parts the block.
    let dir = scratch_dir("depth-levels");
    let nc = dir.join("contour-2.nc");
    h.app.run("cam.gcode.export", json!({ "path": nc.to_string_lossy(), "force": true })).expect("a program");
    let program = std::fs::read_to_string(&nc).expect("the program");

    // The Z levels the program **cuts flat at**, read off the text as modal G-code: a pass is a
    // `G1` block that carries no Z word and therefore runs at the previous block's height.
    let (fed, highest) = modal_cutting_z(&program);
    assert!(fed.len() > 2, "the program cuts flat at {fed:?}, not the passes the card is about");

    // The card, and the one height in the program that is not a pass: the tab bridge, which the
    // cutter crosses over air.
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    scroll_panel_to(&mut h, "manufacture:op0");
    let job = panel_job(&mut h);
    let op = &job["operations"][0];
    let bridge = op["tabs"]["top_z"].as_f64().expect("the tabs' bridge height");
    let floor = op["min_z"].as_f64().expect("the cut's floor");
    let mut passes: Vec<f64> = fed.iter().copied().filter(|v| (*v - bridge).abs() > 1e-6).collect();
    passes.sort_by(|a, b| a.total_cmp(b));
    assert_eq!(passes, vec![-10.025, -9.0, -6.0, -3.0], "the program's cutting levels: it also faces {fed:?}");

    let line = drawn_text(&h)
        .into_iter()
        .find(|text| text.contains(&solidcraft_ui_text::tr("ui.manufacture_z_levels")) && text.contains("·"))
        .expect("the card does not count the passes");
    let count: usize = line.split_whitespace().next().and_then(|n| n.parse().ok()).expect("a count");
    assert_eq!(
        count,
        passes.len(),
        "the card says {line:?}; the program cuts {} level(s) at {passes:?} of the {fed:?} it cuts flat at",
        passes.len()
    );
    // The height that is not a pass is named, so the `-8.78` in the program has an explanation.
    let named = solidcraft_ui_text::format("ui.manufacture_z_tab", &[("z", &format!("{bridge:.2}"))]);
    assert!(line.contains(&named), "the card does not name the tab bridge {bridge}: {line:?}");

    // And the range above it is the cut: top of the material to the floor, never the retract.
    let span =
        drawn_text(&h).into_iter().find(|text| text.starts_with("Z ") && text.contains("…")).expect("the card does not state the range it cuts over");
    assert_eq!(span, format!("Z {highest:.2} … {floor:.2} mm"), "the Z range does not span the cut: {span:?}");
}

/// **The report's own job: the 12-inch r43a blank strip, its saved rack and its posted program.**
///
/// The card was reported from this design — `contour-2`, 10.025 mm deep at `down 3.00`, four tabs
/// 1.25 mm high, a Ø3.175 O-flute. Opened as saved, the job states `min_z -10.025`, `max_z 10.00`
/// and a tab bridge at −8.775, and the program it posts descends to −10.025 in four passes. The
/// card must say **4** beside `down 3.00`, name the −8.78 bridge so the fifth flat height has an
/// explanation, and span `Z 0.00 … -10.03 mm` — not the floor-to-retract range that read
/// `-10.03 … -10.00`.
#[test]
fn the_reported_r43a_blank_strips_card_counts_the_passes_its_own_program_makes() {
    let mut h = crate::scenario::Harness::new();
    let dir = scratch_dir("r43a-12in-levels");
    let design = dir.join("r43a_blank_strip_12in.solidcraft");
    std::fs::write(&design, include_bytes!("../tests/fixtures/r43a-blank-strip-12in.solidcraft")).expect("the reported job writes");
    h.app.open_path(design.to_str().expect("the scratch path is utf-8"));
    h.frames(3);

    let job = h.call("engine.execute", json!({ "command": "cam.job", "params": {} }))["result"]["job"].clone();
    let op = job["operations"].as_array().and_then(|ops| ops.first()).unwrap_or_else(|| panic!("the saved job planned no operation: {job}"));
    assert_eq!(op["id"], "contour-2", "{job}");
    let bridge = op["tabs"]["top_z"].as_f64().expect("the tabs' bridge height");
    let floor = op["min_z"].as_f64().expect("the cut's floor");
    assert_eq!((floor, op["max_z"].as_f64()), (-10.025, Some(10.0)), "the job is not the reported one: {op}");
    assert_eq!(bridge, -8.775, "the tab bridge is not the saved 1.25 mm over a -10.025 floor: {op}");

    let nc = dir.join("contour-2.nc");
    h.app.run("cam.gcode.export", json!({ "path": nc.to_string_lossy(), "force": true })).expect("the saved job posts");
    let program = std::fs::read_to_string(&nc).expect("the program");
    let (fed, highest) = modal_cutting_z(&program);
    let mut passes: Vec<f64> = fed.iter().copied().filter(|v| (*v - bridge).abs() > 1e-6).collect();
    passes.sort_by(|a, b| a.total_cmp(b));
    assert_eq!(passes, vec![-10.025, -9.0, -6.0, -3.0], "the saved program's cutting levels: it also faces {fed:?}");

    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    scroll_panel_to(&mut h, "manufacture:op0");
    let line = drawn_text(&h)
        .into_iter()
        .find(|text| text.contains(&solidcraft_ui_text::tr("ui.manufacture_z_levels")) && text.contains("·"))
        .expect("the card does not count the passes");
    let count: usize = line.split_whitespace().next().and_then(|n| n.parse().ok()).expect("a count");
    assert_eq!(count, passes.len(), "the card says {line:?}; the saved program cuts {} level(s) at {passes:?}", passes.len());
    let named = solidcraft_ui_text::format("ui.manufacture_z_tab", &[("z", &format!("{bridge:.2}"))]);
    assert!(line.contains(&named), "the card does not name the tab bridge {bridge}: {line:?}");

    let span =
        drawn_text(&h).into_iter().find(|text| text.starts_with("Z ") && text.contains("…")).expect("the card does not state the range it cuts over");
    assert_eq!(span, format!("Z {highest:.2} … {floor:.2} mm"), "the Z range does not span the cut: {span:?}");
    assert_eq!(span, "Z 0.00 … -10.03 mm", "the reported card's range: {span:?}");
}

/// **The two presentation faults the report saw on the real r43a blank strip.**
///
/// (1) The preflight printed `+10.00 to -10.03 mm — 10.03 mm below the stock top`: the `+10.00` is
/// the clearance plane the program retreats to, so the line read as 20 mm of travel for 10 mm of
/// cutting. The retract is now its own dim row and the cut starts at the stock top — 0.00 in the
/// stock frame — and ends at the plan's `min_z`. (2) The air-cut switch wore its whole explanation
/// as a label, so the paragraph stood with no visible toggle beside it; the switch now carries the
/// name and one grey line of help sits directly under it while it is off.
#[test]
fn the_reported_post_card_names_the_retract_and_keeps_the_air_cut_help_with_its_switch() {
    let mut h = crate::scenario::Harness::new();
    let dir = scratch_dir("r43a-12in-post-z");
    let design = dir.join("r43a_blank_strip_12in.solidcraft");
    std::fs::write(&design, include_bytes!("../tests/fixtures/r43a-blank-strip-12in.solidcraft")).expect("the reported job writes");
    h.app.open_path(design.to_str().expect("the scratch path is utf-8"));
    h.frames(3);

    let nc = dir.join("r43a.nc");
    h.call("ui.manufacture", json!({ "enter": true, "panel": "post" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
    type_handle(&mut h, "manufacture:field:out_path", &nc.to_string_lossy());
    h.frames(3);

    // **The deep cut is the plan's floor below the stock top.** `contour-2` stops at −10.025 mm;
    // the clearance plane above it is travel, and must not lengthen the figure.
    let job = h.app.manufacture.job.clone().expect("the saved job is on the card");
    let floor = job["operations"]
        .as_array()
        .and_then(|ops| ops.iter().find(|op| op["id"] == "contour-2"))
        .and_then(|op| op["min_z"].as_f64())
        .unwrap_or_else(|| panic!("the reported contour is not in the job: {job}"));
    assert!((floor + 10.025).abs() < 1e-9, "the reported job's floor is not the saved one: {job}");
    let pf = h.app.manufacture.preflight.clone().expect("the card holds the program it would write");
    assert!((pf.depth() - -floor).abs() < 1e-6, "the depth is the floor below the stock top: {pf:?} vs {floor}");
    assert!(pf.max_z > 0.0, "the clearance plane is above the stock top: {pf:?}");
    assert!(pf.depth() < pf.max_z - pf.min_z, "and it is shorter than the travel to and from it: {pf:?}");
    assert!(pf.depth() < 10.075, "measured against the stock top, not the clearance plane: {pf:?}");

    let text = drawn_text(&h);
    let retract = solidcraft_ui_text::format("ui.manufacture_post_preflight_retract", &[("max", &format!("{:+.2}", pf.max_z))]);
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_post_preflight_retract_to")), "the retract has its own label: {text:?}");
    assert!(drawn(&h, &retract), "and says it is the clearance plane, not the cut: {text:?}");
    let cuts =
        solidcraft_ui_text::format("ui.manufacture_post_preflight_z", &[("min", &format!("{:+.2}", pf.min_z)), ("depth", &format!("{:.2}", pf.depth()))]);
    assert!(drawn(&h, &format!("{:.2} mm below the stock top", pf.depth())), "the depth clause stays: {text:?}");
    assert!(drawn(&h, &cuts), "the cut runs from the stock top to the floor: {text:?}");
    let travel = format!("{:+.2} to {:+.2}", pf.max_z, pf.min_z);
    assert!(!text.iter().any(|line| line.contains(&travel)), "the retract is not part of the cut: {travel:?}\n{text:?}");

    // **(2) The switch and its one grey line.** Off: the toggle is named, the help is the compressed
    // line, and the paragraph is not drawn at all.
    let toggle = handle_at(&mut h, "manufacture:air_cut").expect("the air-cut switch is on the card");
    let help = handle_at(&mut h, "manufacture:air_cut_help").expect("its help is drawn with it");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_air_cut_off")), "the off state is one line of help: {text:?}");
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_air_cut_help")), "and not the paragraph: {text:?}");
    assert!((help[1] - toggle[1]).abs() < 40.0, "the help belongs to the switch and sits on the line below it: switch {toggle:?}, help {help:?}");

    // On: the paragraph replaces the line, still directly under the same switch, which keeps its
    // own name rather than wearing the explanation.
    click_handle(&mut h, "manufacture:air_cut");
    assert!(h.app.manufacture.air_cut, "the switch turned on");
    let text = drawn_text(&h);
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_air_cut_help")), "the full help is drawn while on: {text:?}");
    assert!(!drawn(&h, solidcraft_ui_text::tr("ui.manufacture_air_cut_off")), "and the off line is gone: {text:?}");
    let toggle = handle_at(&mut h, "manufacture:air_cut").expect("the switch is still there");
    let help = handle_at(&mut h, "manufacture:air_cut_help").expect("and its help");
    assert!((help[1] - toggle[1]).abs() < 60.0, "the help stays with the switch: switch {toggle:?}, help {help:?}");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_air_cut")), "and the switch keeps its own name: {text:?}");
}

// ------------------------------- the three surface passes in Manufacture (t_513ae1e3)

/// A domed part in a blank, with the two ball cutters a surface pass uses: Ø6 for the wall and the
/// raster, Ø3 for the corners. The dome is a real body (a sphere), so the height map the planner
/// follows is the part as the check reads it, not a reconstruction.
fn dome_part(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({ "length": 60.0, "width": 40.0, "height": 10.0, "body_name": "Plate" })).expect("a plate");
    // A hemisphere standing on the plate: a real body on a face the job can be built from, and a
    // curved surface with a vertical equator for the waterline and shallow ground for the raster.
    h.app.run("solid.sphere", json!({ "radius": 12.0, "center": [0.0, 0.0, 10.0], "body_name": "Dome" })).expect("a dome");
    h.app.run("solid.combine", json!({ "target": "Plate", "tools": ["Dome"], "operation": "join" })).expect("one part");
    let body = h.app.session.model.state().bodies.first().map(|b| b.name.clone()).expect("a body");
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: body }];
}

/// The job the panel is opened onto, resized to the size a card is verified at.
fn open_toolpaths(h: &mut crate::scenario::Harness) {
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.call("ui.resize", json!({ "width": 2501, "height": 1408 }));
    h.frames(3);
}

fn dome_job(h: &mut crate::scenario::Harness) {
    dome_part(h);
    h.app
        .run(
            "cam.job.create",
            json!({
                "stock": [80.0, 60.0, 24.0],
                "part_offset": [0.0, 0.0, 0.0],
                "face_allowance": 0.0,
                "material": "acrylic",
                "margin": 0.0,
                "tools": [
                    {"number": 1, "kind": "ball", "diameter": 6.0, "shank": 6.0, "flute_length": 20.0,
                     "overall_length": 45.0, "rpm": 12000.0, "feed": 800.0, "plunge": 200.0,
                     "stepdown": 0.5, "stepover": 1.0},
                    {"number": 2, "kind": "ball", "diameter": 3.0, "shank": 3.175, "flute_length": 12.0,
                     "overall_length": 40.0, "rpm": 14000.0, "feed": 500.0, "plunge": 150.0,
                     "stepdown": 0.3, "stepover": 0.5}
                ]
            }),
        )
        .expect("a job");
    open_toolpaths(h);
}

/// The same relief with a rack a **roughing** pass would choose: a Ø3.175 flat for the terraces and
/// a Ø3 ball for the finish behind it. The flat is listed second on purpose — the form has to put
/// it first itself, on the strength of what a terraced cut is, not on the order of the rack.
fn relief_job(h: &mut crate::scenario::Harness) {
    dome_part(h);
    h.app
        .run(
            "cam.job.create",
            json!({
                "stock": [80.0, 60.0, 28.0],
                "part_offset": [0.0, 0.0, 0.0],
                "face_allowance": 0.0,
                "material": "acrylic",
                "margin": 0.0,
                "tools": [
                    {"number": 2, "kind": "ball", "diameter": 3.0, "shank": 3.175, "flute_length": 12.0,
                     "overall_length": 40.0, "rpm": 14000.0, "feed": 500.0, "plunge": 150.0,
                     "stepdown": 0.3, "stepover": 0.5},
                    {"number": 1, "kind": "flat", "diameter": 3.175, "shank": 3.175, "flute_length": 18.0,
                     "overall_length": 45.0, "rpm": 12000.0, "feed": 900.0, "plunge": 250.0,
                     "stepdown": 1.0, "stepover": 1.2794}
                ]
            }),
        )
        .expect("a job");
    open_toolpaths(h);
}

/// **Waterline, Raster and Pencil are operations an operator can make.** They are chips beside the
/// planar ten, each has its own form, the cell is a control rather than a constant, and a raster
/// added from the panel reaches the job with its cell and its report's cusp.
#[test]
fn the_three_surface_passes_are_chips_with_their_own_forms_and_plan_from_the_panel() {
    let mut h = crate::scenario::Harness::new();
    dome_job(&mut h);
    for (kind, label) in
        [("waterline", "ui.manufacture_op_waterline"), ("parallel", "ui.manufacture_op_raster"), ("pencil", "ui.manufacture_op_pencil")]
    {
        assert!(handle_at(&mut h, &format!("manufacture:kind:{kind}")).is_some(), "no chip for {kind}");
        assert!(drawn(&h, solidcraft_ui_text::tr(label)), "the chip does not wear its own name: {label}");
    }

    // ---- Raster: its form says which way the rows run, and the cell it is sampled at is ours.
    click_in_panel(&mut h, "manufacture:kind:parallel");
    assert_eq!(h.app.manufacture.op, Op::Parallel);
    assert!(handle_at(&mut h, "manufacture:finish_direction").is_some(), "no direction row on the raster form");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_finish_direction_x")), "the direction row does not say the raster is X-only");
    assert!(handle_at(&mut h, "manufacture:field:finish_cell").is_some(), "no cell control");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_finish_raster_blurb")), "the raster's blurb is not drawn");
    type_in_panel(&mut h, "manufacture:field:finish_cell", "0.08");
    type_in_panel(&mut h, "manufacture:field:op_stepover", "1");
    click_in_panel(&mut h, "manufacture:add_toolpath");
    let job = panel_job(&mut h);
    let raster = &job["operations"][0];
    assert_eq!(raster["op"], "parallel", "the panel added something else: {:?} — {job}", h.app.manufacture.error);
    assert_eq!(raster["cell"].as_f64(), Some(0.08), "the cell the raster was bought at did not reach the job: {job}");
    let notes = raster["notes"].as_array().into_iter().flatten().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("0.080 mm cell"), "the report does not state the cell it used: {notes}");
    assert!(notes.contains("cusp"), "the raster's cusp is not in the report: {notes}");
    assert!(notes.contains("along X"), "the report does not say the raster runs along X: {notes}");
    assert!(handle_at(&mut h, "manufacture:op0:cell").is_some(), "the card does not print the cell it was planned at");
    assert_eq!(
        h.app.manufacture.status.as_deref(),
        Some(format!("{} {}", solidcraft_ui_text::tr("ui.manufacture_finish_added"), raster["id"].as_str().unwrap_or_default())).as_deref()
    );

    // ---- Waterline: one chip, a floor, and the level spacing it states as its stepdown.
    click_in_panel(&mut h, "manufacture:kind:waterline");
    // **A waterline is asked for at the cell it can be planned at.** Its ring is a level set of the
    // cutter's own clearance field (`HeightMap::tip_z`), and that field is sampled once per cell per
    // level over a window the cutter's radius spans: at the 0.08 mm cell the raster was bought at,
    // a Ø6 ball is a 40-cell radius on a 750 x 563 map, which is hours of arithmetic for a demo of a
    // chip. The cell box is the form's own control (one number for the surface passes), so the
    // operator — and this test — states a coarser one here; the assertions below are about the
    // chip, its blurb, its row and the levels it reports, and none of them is about the cell.
    type_in_panel(&mut h, "manufacture:field:finish_cell", "0.4");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_finish_waterline_blurb")), "the waterline's blurb is not drawn");
    click_in_panel(&mut h, "manufacture:add_toolpath");
    let job = panel_job(&mut h);
    let wall = &job["operations"][1];
    assert_eq!(wall["op"], "waterline", "the panel added something else: {:?} — {job}", h.app.manufacture.error);
    let notes = wall["notes"].as_array().into_iter().flatten().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("levels"), "the waterline does not report the levels it crossed: {notes}");

    // ---- Pencil: the threshold is its own control, and the number reaches the engine — the row
    // that comes back states the threshold the pass was planned at.
    click_in_panel(&mut h, "manufacture:kind:pencil");
    assert!(handle_at(&mut h, "manufacture:field:pencil_threshold").is_some(), "no threshold control");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_finish_pencil_blurb")), "the pencil's blurb is not drawn");
    type_in_panel(&mut h, "manufacture:field:pencil_threshold", "0.05");
    click_in_panel(&mut h, "manufacture:add_toolpath");
    assert!(h.app.manufacture.error.is_none(), "the pencil was refused: {:?}", h.app.manufacture.error);
    let job = panel_job(&mut h);
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(3), "the pencil was not added: {job}");
    let corner = &job["operations"][2];
    assert_eq!(corner["op"], "pencil", "{job}");
    let notes = corner["notes"].as_array().into_iter().flatten().filter_map(|n| n.as_str()).collect::<Vec<_>>().join("\n");
    assert!(notes.contains("0.050 mm threshold"), "the report does not state the threshold it was given: {notes}");
}

// ------------------------------- the level-set roughing pass in Manufacture (t_be840d65)

/// **Level-set roughing is an operation an operator can make.** The chip is in the chooser beside
/// the planar ten and the three finishes, the form names the two numbers the pass lives by (the
/// terrace height and the radial engagement) instead of leaving them to be learned from a refusal,
/// it puts the **flat** first although the rack lists the ball first, it says the full-width bite
/// the planner refuses by name before the press, and the row it adds is the row `cam.toolpath.add`
/// makes for the same JSON — same depth, cell, stepdown, engagement and allowance, and the same
/// notes, level count and clock on the card.
#[test]
fn the_level_set_roughing_pass_is_a_chip_with_its_own_form_and_plans_from_the_panel() {
    let mut h = crate::scenario::Harness::new();
    relief_job(&mut h);

    // ---- the chooser: the kind is offered, in the panel's own word for it.
    assert!(handle_at(&mut h, "manufacture:kind:rough3d").is_some(), "no rough3d chip in the chooser");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_op_rough3d")), "the chip does not wear its own name");

    // ---- its form: the blurb, the two numbers named as what they are, and the cell.
    click_handle(&mut h, "manufacture:kind:rough3d");
    assert_eq!(h.app.manufacture.op, Op::Rough3D, "the chip did not pick the roughing pass");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_rough3d_blurb")), "the roughing form's blurb is not drawn");
    assert!(handle_at(&mut h, "manufacture:rough3d_numbers").is_some(), "the form does not say what its numbers mean");
    assert!(drawn(&h, "terrace"), "the form does not name the stepdown as the terrace height");
    assert!(drawn(&h, "radial engagement"), "the form does not name the stepover as the engagement");
    assert!(handle_at(&mut h, "manufacture:field:finish_cell").is_some(), "no cell control on the roughing form");

    // ---- a flat is first although the rack lists the ball first: terraces are a flat's work.
    let ball = handle_at(&mut h, "manufacture:finish_tool:2").expect("the ball's chip");
    let flat = handle_at(&mut h, "manufacture:finish_tool:1").expect("the flat's chip");
    let flat_first = if (flat[1] - ball[1]).abs() < 8.0 { flat[0] < ball[0] } else { flat[1] < ball[1] };
    assert!(flat_first, "the ball is listed before the flat: ball {ball:?}, flat {flat:?}");

    // ---- the one bite the planner refuses by name is said on the form, before the press.
    type_handle(&mut h, "manufacture:field:op_stepover", "3.175");
    assert!(handle_at(&mut h, "manufacture:rough3d_bite").is_some(), "a full-width stepover is not warned about");
    assert!(drawn(&h, "full-width bite"), "the warning does not name the bite: {:?}", drawn_text(&h));
    // ... and a real bite withdraws it.
    type_handle(&mut h, "manufacture:field:op_stepover", "1.2");
    assert!(handle_at(&mut h, "manufacture:rough3d_bite").is_none(), "the warning outlived the stepover that earned it");

    // ---- add it, with the numbers the pass is bought at: floor -6, a 0.200 mm terrace, a 1.2 mm
    // engagement at a 0.200 mm allowance, on a 0.200 mm cell.
    type_handle(&mut h, "manufacture:field:depth", "6");
    type_handle(&mut h, "manufacture:field:finish_cell", "0.2");
    type_handle(&mut h, "manufacture:field:op_stepdown", "1.5");
    type_handle(&mut h, "manufacture:field:op_stock_to_leave", "0.2");
    click_handle(&mut h, "manufacture:add_toolpath");
    assert!(h.app.manufacture.error.is_none(), "the roughing pass was refused: {:?}", h.app.manufacture.error);
    h.frames(3);
    let job = panel_job(&mut h);
    assert_eq!(job["operations"].as_array().map(Vec::len), Some(1), "the pass was not added: {job}");
    let rough = job["operations"][0].clone();
    assert_eq!(rough["op"], "rough3d", "the panel added something else: {rough}");
    assert_eq!(rough["cell"].as_f64(), Some(0.2), "the cell did not reach the job: {rough}");
    let notes_of =
        |op: &serde_json::Value| op["notes"].as_array().into_iter().flatten().filter_map(|n| n.as_str()).map(str::to_string).collect::<Vec<_>>();
    let notes = notes_of(&rough).join("\n");
    assert!(notes.contains("level-set roughing pass"), "the row's notes do not say what the pass is: {notes}");
    assert!(notes.contains("level(s) stepped down"), "the row does not report its levels: {notes}");
    assert!(notes.contains("0.200 mm is left standing"), "the row does not report the allowance: {notes}");
    assert!(notes.contains("the machine takes"), "the row does not carry its clock: {notes}");
    // The card, not just the job: the kind wears its own name and the cell it was planned at.
    assert!(handle_at(&mut h, "manufacture:op0").is_some(), "the row has no card");
    assert!(drawn(&h, solidcraft_ui_text::tr("ui.manufacture_op_rough3d")), "the card does not name the kind");
    assert!(handle_at(&mut h, "manufacture:op0:cell").is_some(), "the card does not print the cell it was planned at");
    assert_eq!(
        h.app.manufacture.status.as_deref(),
        Some(format!("{} {}", solidcraft_ui_text::tr("ui.manufacture_rough3d_added"), rough["id"].as_str().unwrap_or_default())).as_deref()
    );

    // ---- **the same JSON through `cam.toolpath.add` is the same row.** Remove the panel's row and
    // ask the engine for it directly with the numbers the form held; a row that planned differently
    // would mean the form posted something else.
    let id = rough["id"].as_str().unwrap_or_default().to_string();
    h.app.run("cam.toolpath.remove", json!({ "index": 0 })).expect("remove the row");
    let direct = h
        .app
        .run(
            "cam.toolpath.add",
            json!({
                "op": "rough3d", "id": id, "depth": 6.0, "cell": 0.2,
                "stepdown": 1.5, "stepover": 1.2, "stock_to_leave": 0.2, "tool": 1
            }),
        )
        .expect("the same row, by hand");
    let direct_op = &direct["job"]["operations"][0];
    assert_eq!(direct_op["op"], "rough3d", "{direct}");
    assert_eq!(notes_of(direct_op), notes_of(&rough), "the form's row and `cam.toolpath.add` disagree about the plan");
    assert_eq!(direct_op["cut"], rough["cut"], "the cutter's numbers differ between the form and the engine call");
}

/// **A pocket is a number or the program's own word.** A slot typed as `T3` used to fall through
/// `ToolRow::number()`'s parse and post as the row's place in the list — the `T` was swallowed and
/// the pocket quietly became another number. The row reads the same two spellings the engine does,
/// and the pocket it posts is the one on screen.
#[test]
fn a_slot_typed_as_the_program_word_is_that_pocket() {
    let mut h = crate::scenario::Harness::new();
    // No operation yet: a rack edit then renumbers the cutter outright, which is the row's own
    // claim under test. (With an operation on it the engine refuses the rename by name — see the
    // engine's `a_rack_row_reads_the_program_word_and_renames_the_cutter`.)
    uncut_job(&mut h, json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 12000}]));
    // The row and the command read a pocket in the same three ways.
    assert_eq!(slot_number("3"), Some(3));
    assert_eq!(slot_number("T3"), Some(3));
    assert_eq!(slot_number("t3"), Some(3));
    assert_eq!(slot_number("ten"), None, "a word is not a number typed without its T");

    type_in_panel(&mut h, "manufacture:row0:slot", "T3");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][0]["slot"], json!(3), "the T word did not reach the job: {job}");
    // The row's `T` is the header's, drawn over the bare number: `T3` on screen, never `TT3`.
    assert_eq!(h.app.manufacture.setup_form.tools[0].slot, "3", "the field keeps the number the header prefixes");
    h.frames(2);
    assert!(handle_at(&mut h, "manufacture:t3:slot").is_some(), "the pocket the row now holds is named T3");
}

/// **A slot that is not a pocket keeps its text and says why.** `ten` used to be committed as
/// `i + 1`: a typo became a different pocket with nothing said. Now the row holds what was typed,
/// the job keeps the pocket it had, and the refusal is the engine's own sentence.
#[test]
fn a_slot_that_is_not_a_pocket_keeps_its_text_and_says_why() {
    let mut h = crate::scenario::Harness::new();
    plate_job(&mut h, json!([{"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 1, "rpm": 12000}]));
    type_in_panel(&mut h, "manufacture:row0:slot", "ten");
    let job = panel_job(&mut h);
    assert_eq!(job["tools"][0]["slot"], json!(1), "a typo renumbered the pocket: {job}");
    assert_eq!(h.app.manufacture.setup_form.tools[0].slot, "ten", "the row kept what was typed");
    let said = h.app.manufacture.error.clone().expect("the rack's refusal, on the panel's own line");
    assert!(
        said.contains("a tool is a slot number (`10`) or its program word (`T10`), not `ten`"),
        "the panel says the engine's sentence rather than a number it guessed: {said}"
    );
    // Honest handles: the row is still named, the pocket it does not claim is not.
    assert!(handle_at(&mut h, "manufacture:row0:slot").is_some(), "the field is still there to correct");
    assert!(handle_at(&mut h, "manufacture:t1:slot").is_none(), "a row that claims no pocket is not published as T1");
}

// ---------------------------------------------------------------------------------------------
// **The plan beside the window** (t_fa6c5724): the press returns at once, the answer is adopted
// only for the design it was computed for, and Stop applies nothing.
// ---------------------------------------------------------------------------------------------

/// A 40 × 30 × 10 plate with a Ø6 pocket in its top, and a rack of two: the job the planner has
/// real work to do on, small enough that a test can wait for the answer.
fn plate_with_a_pocket(h: &mut crate::scenario::Harness) {
    h.app.run("solid.box", json!({ "length": 40, "width": 30, "height": 10 })).expect("a plate");
    h.app
        .run("solid.cylinder", json!({ "base": [20.0, 15.0, 4.0], "radius": 6.0, "height": 10.0 }))
        .expect("a pocket");
    let bodies: Vec<String> = h.app.session.model.state().bodies.iter().map(|b| b.name.clone()).collect();
    let plate = bodies.first().cloned().expect("a plate body");
    if let Some(cutter) = bodies.get(1) {
        h.app
            .run("solid.combine", json!({ "target": plate, "tools": [cutter], "operation": "cut" }))
            .expect("the pocket is cut");
    }
    h.app.session.selection = vec![solidcraft_engine::Sel::Body { name: plate }];
    h.app
        .run(
            "cam.job.create",
            json!({
                "face_allowance": 0.0,
                "material": "aluminum_6061",
                "tools": [
                    {"number": 1, "diameter": 3.175, "shank": 3.175, "flutes": 2, "rpm": 12000,
                     "feed": 800, "plunge": 200, "stepdown": 1.0, "stepover": 1.5},
                    {"number": 3, "diameter": 6.0, "shank": 6.0, "flutes": 3, "rpm": 9000,
                     "feed": 900, "plunge": 250, "stepdown": 1.5, "stepover": 3.0}
                ]
            }),
        )
        .expect("a job");
}

/// The operations the job holds, as the panel's own view reports them.
fn panel_operations(h: &crate::scenario::Harness) -> Value {
    h.app.manufacture.job.clone().unwrap_or(Value::Null)["operations"].clone()
}

/// **The press returns at once, the window keeps drawing, and the answer lands adopted.**
///
/// This is the operator's report answered: `cam.plan` on his two-sided job held the window for ten
/// to fifteen minutes, and the panel could show nothing while it did. Here the press starts the
/// planner on a worker, the frames that follow still run (two of them, with the plan still
/// computing), and what lands is the proposal *and the job it was computed for*.
#[test]
fn the_plan_computes_beside_the_window_and_its_answer_lands_adopted() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket(&mut h);
    h.call("ui.manufacture", json!({ "enter": true, "panel": "toolpaths" }));
    h.frames(2);
    assert!(
        crate::manufacture::start_plan(&mut h.app, "cam.plan", json!({})),
        "the plan starts beside the window"
    );
    assert!(crate::manufacture::plan_running(&h.app), "and it is running, not already run");
    assert!(h.app.manufacture.plan.is_none(), "nothing is proposed until it is in");
    // **The window is still a window.** What it says while the planner works is the progress line —
    // the stage, the rows and the seconds — read from the handle the panel drew this frame.
    let words = crate::manufacture::progress_words(h.app.manufacture.planning.as_ref().expect("still computing"));
    assert!(!words.is_empty(), "the panel has a line to draw while it waits: {words:?}");
    assert!(words.contains("s") || words.contains("seconds"), "and the line counts what it spent: {words:?}");
    // The harness's frames wait for a plan computed beside the window (a script drives frames, not
    // wall-clock time — see `scenario::Harness::draw`), so the answer is taken up across these two
    // frames rather than by a wait of ours.
    h.frames(2);
    assert!(!crate::manufacture::plan_running(&h.app), "the answer was taken up, not waited on");
    let plan = h.app.manufacture.plan.clone().expect("the proposal landed");
    assert!(h.app.manufacture.plan_error.is_none(), "nothing was refused: {:?}", h.app.manufacture.plan_error);
    assert!(
        plan["ops"].as_array().is_some_and(|ops| !ops.is_empty()),
        "the proposal has rows: {plan}"
    );
    assert!(h.app.manufacture.job.is_some(), "and the panel draws the job it was computed for");
}

/// **A plan computed for a design that has since changed is discarded, saying so.**
///
/// This is the rule that keeps an off-thread plan from posting a program nobody checked: the answer
/// describes the job as it was when it was asked for. An operator's edit in the meantime is newer
/// than the planner's whole run, and the proposal for the old job is not applied to the new one.
#[test]
fn a_plan_computed_for_a_design_that_changed_is_discarded_saying_so() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket(&mut h);
    assert!(crate::manufacture::start_plan(&mut h.app, "cam.plan", json!({})));
    // The operator edits the design while it computes.
    h.app.run("solid.box", json!({ "length": 44, "width": 30, "height": 10, "body_name": "Added" })).expect("a body");
    crate::manufacture::planning_wait(&mut h.app);
    assert!(h.app.manufacture.plan.is_none(), "the proposal is not applied to a design it does not describe");
    let why = h.app.manufacture.plan_error.clone().expect("it says why");
    assert!(why.contains("changed"), "the sentence names the reason: {why}");
}

/// **Stop leaves the job exactly as it was.**
///
/// The planner's stop flag is read between rows, so its own error is the outcome; the panel abandons
/// the answer either way, and nothing of a half-built plan reaches the session.
#[test]
fn stopping_a_plan_computing_beside_the_window_applies_nothing() {
    let mut h = crate::scenario::Harness::new();
    plate_with_a_pocket(&mut h);
    let before = panel_operations(&h);
    assert!(crate::manufacture::start_plan(&mut h.app, "cam.plan", json!({})));
    crate::manufacture::stop_plan(&mut h.app);
    assert!(!crate::manufacture::plan_running(&h.app), "nothing is left computing");
    assert!(h.app.manufacture.plan.is_none(), "no proposal was applied");
    assert!(
        h.app.manufacture.status.as_deref().is_some_and(|s| s.contains("stopped")),
        "the panel says the plan was stopped: {:?}",
        h.app.manufacture.status
    );
    assert_eq!(panel_operations(&h), before, "the job on screen kept every operation it had");
}

/// **A panic inside the planner is a sentence in the panel, never a dead window.**
///
/// This is the crash path the operator hit — the window went away during side B's accept, taking the
/// unsaved work with it. The planner now runs on a worker and its answer is taken through
/// [`caught`], so a fault that breaks the engine's no-panic rule is answered as a message: the window
/// is still there, the design is untouched, and nothing is applied. The sentence is what the panel
/// draws, so the test holds its two promises — it says the work is safe, and it says nothing was
/// applied — and that an ordinary answer passes through unchanged.
#[test]
fn the_planner_s_panic_is_a_sentence_and_not_a_dead_window() {
    let why = crate::manufacture::caught(|| panic!("a fault inside the planner")).expect_err("a panic is answered, not propagated");
    assert!(why.contains("internal fault"), "the sentence names the fault: {why}");
    assert!(why.contains("unsaved work are untouched"), "and says the work is safe: {why}");
    assert!(why.contains("nothing was applied"), "and that no program came of it: {why}");
    let ok = crate::manufacture::caught(|| Ok(json!({ "ops": [] }))).expect("an answer is an answer");
    assert_eq!(ok["ops"], json!([]), "a plan that did not panic is passed through as it came");
}
