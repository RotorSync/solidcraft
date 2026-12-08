//! `manufacture` — gpu_stock.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// Draw the simulated stock through the GPU renderer: one scene of lit, depth-buffered
/// triangles in the app's own matte material, handed to the renderer as a paint callback over the
/// stock's canvas.
///
/// The scene is rebuilt only when the *mesh* changes, and it is built from blocks that the worker
/// keeps across steps: a band of the stock whose geometry did not change comes back with the same
/// key, so the renderer draws the buffers it already has and uploads nothing for it. A step that
/// cuts one patch therefore uploads the band it is in — Kiri:Moto's `mesh_update` versus
/// `mesh_add`, expressed as the renderer's own block cache.
pub(super) fn draw_stock_gpu(app: &mut SolveApp, painter: &egui::Painter, r: Rect, cam: &GpuCam, size: [f64; 3]) {
    let t = solidcraft_theme::Tokens::get();
    let ppp = painter.ctx().pixels_per_point();
    let version = app.manufacture.sim.mesh_version;
    let page = cam_page(t.viewport_top);
    let key = stock_key(version, size, page);
    if key != app.manufacture.gpu_key || app.manufacture.gpu_stats.scenes == 0 {
        // The geometry: the simulator's own bands for this step, or the uncut stock as it came off
        // the shelf.
        let (blocks, triangles, bytes) = if app.manufacture.sim.blocks.is_empty() {
            let mesh = flat_stock_mesh(app, size, page);
            let (block, bytes) = stock_scene(&mesh, stock_key(0, size, page));
            (vec![block], mesh.triangles(), bytes)
        } else {
            let blocks = (*app.manufacture.sim.blocks).clone();
            let bytes = app.manufacture.sim.block_bytes;
            let triangles = usize::try_from(bytes / (TRI_SIZE as u64 * 3)).unwrap_or(0);
            (blocks, triangles, bytes)
        };
        let mut scene = GpuScene::with_palette(stock_palette(page));
        // The stock's vertices index the palette's entries; the scene has to carry exactly those
        // colours, or the blocks draw in whatever the renderer's palette holds.
        debug_assert_eq!(
            scene.palette.len(),
            if stock_palette_legacy() { STOCK_DEPTH_STEPS } else { STOCK_ENTRIES },
            "the stock's palette is not the two ramps and the rim"
        );
        debug_assert_eq!(
            scene.palette.get(STOCK_TINT),
            Some(stock_face(page).to_array()),
            "the stock's top tone moved"
        );
        scene.blocks = blocks;
        app.manufacture.gpu_scene = Some(scene);
        app.manufacture.gpu_key = key;
        app.manufacture.gpu_stats = GpuStats {
            triangles,
            bytes,
            scene_ms: 0.0,
            mesh_ms: app.manufacture.sim.mesh_ms,
            cells: app.manufacture.sim.mesh_cells,
            scenes: app.manufacture.gpu_stats.scenes + 1,
            frames: app.manufacture.gpu_stats.frames,
        };
        // The cost of a scrub step, where whoever is measuring it can read it back: what the
        // worker carried forward, meshed, and re-encoded, and what the renderer has to upload.
        eprintln!(
            "SolidCraft CAM gpu: field {:.1} ms, mesh {:.1} ms, encode {:.1} ms, solve {:.1} ms on {} cells, {} bands / {} KiB re-encoded of {} KiB, version {version}, lod {}",
            app.manufacture.sim.field_ms,
            app.manufacture.sim.mesh_ms,
            app.manufacture.sim.encode_ms,
            app.manufacture.sim.solve_ms,
            app.manufacture.sim.mesh_cells,
            app.manufacture.sim.bands_encoded,
            app.manufacture.sim.band_bytes / 1024,
            app.manufacture.sim.block_bytes / 1024,
            app.manufacture.sim.mesh_lod
        );
    }
    app.manufacture.gpu_stats.frames += 1;
    // Offer the stock to the renderer every frame, not only when its scene was rebuilt: the
    // device keeps one scene per role, so a Design-viewport frame in between has already
    // replaced this frame's model slot with the part itself. The renderer skips an upload whose
    // key it already holds, so a still frame or a camera move still costs nothing.
    if let Some(scene) = app.manufacture.gpu_scene.clone()
        && let Ok(mut slot) = app.manufacture.gpu_slot.lock()
    {
        *slot = Some(scene);
    }
    let eye = cam.eye();
    let stock_diagonal = (size[0] * size[0] + size[1] * size[1] + size[2] * size[2]).sqrt();
    let cb = GpuFrame {
        selection_all: false,
        occlusion: false,
        hover_body: None,
        product_lights: None,
        product: false,
        upload_error: None,
        key: app.manufacture.gpu_key,
        slot: app.manufacture.gpu_slot.clone(),
        // Nothing else is in this frame: the Manufacture workspace draws one thing, and the
        // stock is the model of it (the plan's §8: the model role needs no new scene slot).
        //
        // The three slots this frame does not draw still have to be given something: the
        // renderer keeps the last scene uploaded to a slot and only replaces it when a slot
        // arrives under a different key, so an empty slot under key 0 leaves the Design
        // viewport's scenes standing in this one — its origin widget (three warm planes and the
        // dashed RGB axes, the unexplained cube in the pocket), its sketch, a live preview, all
        // drawn with the CAM camera. One empty scene each, under this workspace's own key,
        // replaces them; a fresh one every frame, because a Design frame in between puts its own
        // scene back. `viewport::forget_scenes` clears the Design viewport's keys with it, so
        // the Design viewport rebuilds what this frame displaced.
        sketch_key: CAM_EMPTY_KEY,
        sketch_slot: blank_slot(),
        hl_key: CAM_EMPTY_KEY,
        hl_slot: blank_slot(),
        pv_key: CAM_EMPTY_KEY,
        pv_slot: blank_slot(),
        pv_hide: false,
        view_proj: cam.view_proj(),
        back: cam.back(),
        size_px: [r.width() * ppp, r.height() * ppp],
        // No section, and no cut faces to hatch: this workspace has no cutting plane.
        clip: [[0.0; 4]; solidcraft_viewport_gpu::view::MAX_SECTION_PLANES],
        clip_hatch: [0; solidcraft_viewport_gpu::view::MAX_SECTION_PLANES],
        cap: [0.0; 4],
        images: Vec::new(),
        clouds: Vec::new(),
        analysis: [0.0; 8],
        analysis_colors: solidcraft_viewport_gpu::view::analysis_colors(&t.analysis),
        access: None,
        // No silhouette term: a milled block's outline is its own geometry, and the shader's
        // outline is a stylistic edge the design viewport only draws in some styles.
        outline: false,
        eye: [eye[0], eye[1], eye[2], 0.0],
        // Contact occlusion, always: a pocket floor beside the wall that stands over it is the one
        // shading term that tells a hole from a raised pad, and the prepass is already there for
        // the model viewport. The preference switches *that* viewport's occlusion; this one is a
        // machining picture, where the shadow in a pocket is the depth cue the painter faked by
        // hand.
        ao_radius: (stock_diagonal * STOCK_AO_SHARE) as f32,
        ao_samples: AO_SAMPLES,
        // A milling picture holds still: the fine edges and the still AO sample count.
        edge_px: solidcraft_viewport_gpu::view::EDGE_PX,
        ssaa: 1.0,
        hover_tint: [0.0; 3],
        selection_tint: [0.0; 3],
        // The camera is this frame's whole view; the viewport's own scene previews, section hatch
        // tints and sky shading belong to the Design window, not to a milling picture.
        turned_depth: None,
        preview_bounds: None,
        hatch: [[0.0; 3]; solidcraft_viewport::hatch::HATCH_COLOURS],
        sky: [0.0; 4],
        moving: None,
        // Nothing is drawn moved in a milling picture, and its ground is the model scene's.
        motions: crate::gpu::Motions::default(),
        ground: None,
    };
    painter.add(egui_wgpu::Callback::new_paint_callback(r, ViewportCallback(cb)));
    // The Design viewport's scenes are off the device now (this frame filled all three roles),
    // so its keys must stop claiming otherwise: it uploads its model, sketch and highlight again
    // the first frame it is shown, instead of finding its slots taken and its keys current.
    crate::viewport::forget_scenes(app);
}

/// The key the Manufacture frame gives the empty scenes that stand in for the Design viewport's
/// sketch, highlight and preview slots (see [`draw_stock_gpu`]). Never 0, which the renderer reads
/// as "nothing uploaded yet", and never a value a scene key is hashed to in practice.
pub(super) const CAM_EMPTY_KEY: u64 = 0x00c0_ffee_0000_0001;

/// A scene slot holding an empty scene: what the renderer needs to be told a slot is empty,
/// because an empty slot alone leaves the last scene uploaded to it in place.
pub(super) fn blank_slot() -> SceneSlot {
    Arc::new(Mutex::new(Some(GpuScene::default())))
}

/// The stock as one GPU block: the mesh's triangles in the stock's depth-ramped material.
///
/// A block (not the scene's own `tris`) because a block is cached by key: the same `key` coming
/// back means the renderer draws what it already uploaded, and a new one costs exactly one
/// vertex buffer of [`stock_scene`]'s size.
pub(super) fn stock_scene(mesh: &CamMesh, key: u64) -> (SceneBlock, u64) {
    let mut block = BlockBuilder::default();
    block.reserve_triangles(mesh.triangles());
    let under = mesh.bounds[2];
    let bounds = mesh.bounds;
    let rim = rim_drawn(mesh);
    for i in mesh.indices.chunks_exact(3) {
        let i = [i[0] as usize, i[1] as usize, i[2] as usize];
        let p = [mesh.positions[i[0]], mesh.positions[i[1]], mesh.positions[i[2]]];
        let n = [mesh.normals[i[0]], mesh.normals[i[1]], mesh.normals[i[2]]];
        let c = [
            stock_tint(p[0], stock_face_of(p[0], n[0], bounds, rim), under),
            stock_tint(p[1], stock_face_of(p[1], n[1], bounds, rim), under),
            stock_tint(p[2], stock_face_of(p[2], n[2], bounds, rim), under),
        ];
        block.triangle_shaded(p, n, c, TriClass::Opaque);
    }
    let bytes = block.vertices_len() as u64 * TRI_SIZE as u64;
    let frozen = block.freeze();
    (SceneBlock { key, bytes: frozen }, bytes)
}

/// A fingerprint of what the stock scene holds: the mesh version, the stock it is over, the page
/// its palette is derived from and the palette's own figures. The same key means the same bytes,
/// which is what lets the renderer skip an upload; it is never 0, which is "nothing uploaded yet".
pub(super) fn stock_key(version: u64, size: [f64; 3], page: Color32) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325_u64;
    for word in [version]
        .into_iter()
        .chain(size.map(f64::to_bits))
        .chain(STOCK_GREY.map(u64::from))
        .chain([u64::from(STOCK_FLOOR.to_bits()), STOCK_DEPTH_STEPS as u64])
        .chain([u64::from(STOCK_SIDE_TOP.to_bits()), u64::from(STOCK_SIDE_FLOOR.to_bits()), u64::from(STOCK_RIM_GAIN.to_bits())])
        .chain([u64::from(STOCK_PAGE_GAIN.to_bits()), (u64::from(page.r())) | (u64::from(page.g()) << 8) | (u64::from(page.b()) << 16)])
        .chain([u64::from(stock_palette_legacy())])
    {
        h = (h ^ word).wrapping_mul(0x0100_0000_01b3);
    }
    h | 1
}

/// The uncut stock's mesh, for the frames before the simulator has produced one.
pub(super) fn flat_stock_mesh(app: &mut SolveApp, size: [f64; 3], page: Color32) -> Arc<CamMesh> {
    let key = stock_key(0, size, page);
    if let Some((was, mesh)) = &app.manufacture.flat_mesh
        && *was == key
    {
        return mesh.clone();
    }
    // An uncut stock is one flat plane over a box: it needs no cells to describe it, and the
    // field's own resolution (a tenth of a millimetre, 403 225 cells) would be 806 450 triangles
    // for a surface with no detail on it at all. Two cells a side is the block's own outline.
    let coarse = Field::at_cell(size, size[0].max(size[1]).max(1e-3));
    let opts = MeshOpts { merge_runs: STOCK_MERGE_RUNS, ..MeshOpts::default() };
    let mesh = Arc::new(mesh_for(&coarse, size, &opts));
    app.manufacture.flat_mesh = Some((key, mesh.clone()));
    mesh
}

/// What the GPU path cost the last time it built a scene, and how many frames it has drawn since.
#[derive(Clone, Copy, Default, Debug)]
pub struct GpuStats {
    /// Triangles in the drawn stock.
    pub triangles: usize,
    /// Bytes of vertex stream the renderer uploaded for it.
    pub bytes: u64,
    /// Milliseconds spent turning the mesh into that stream (UI thread).
    pub scene_ms: f64,
    /// Milliseconds the worker spent rebuilding the mesh for the last step it finished, and how
    /// many cells that step rewrote.
    pub mesh_ms: f64,
    pub cells: usize,
    /// Scenes built, and frames drawn, since the workspace was opened.
    pub scenes: u64,
    pub frames: u64,
}

