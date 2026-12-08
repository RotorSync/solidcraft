//! `manufacture` — palette.rs, moved out of the one 8 000-line file; see `super`.

use super::*;

/// How many cells of the drawn surface the view will build for one frame. The field is finer
/// than this; the mesh strides over it to stay inside the budget. This has to stay above the
/// field's own cell count or the stride goes to 2 and a wall is drawn coarser than it was
/// measured: at a tenth of a millimetre a 50 mm square is 250 000 cells.
pub(super) const MESH_CELLS: f64 = 400_000.0;
/// The narrowest a drawn cell of the stock may be, in screen pixels, before the stock is meshed
/// at the next coarser level of detail.
///
/// One field cell is a tenth of a millimetre, so at the machine's framing — the whole Carvera bed,
/// which draws the blank at 2.2 px/mm — a cell covers a fifth of a pixel. The mesh is still
/// 814 k triangles, and rasterising them at under a pixel each cost 8 ms of the frame (t_9719d538:
/// table on 24.7 fps against table off 32.6 fps at 1401 × 800, and the layer's own drawing measured
/// free). Detail finer than the screen is not drawn, so below this the stock is meshed over a
/// field gathered into blocks instead, and the far picture costs what can be seen.
pub(super) const STOCK_CELL_PX: f32 = 0.9;
/// The coarsest level of detail the stock is ever drawn at, in field cells a drawn cell. The
/// machine's framing lands on 8 (0.8 mm blocks, 1.8 px each); a view zoomed further out than that
/// has the blank 30 px across and there is nothing left to resolve.
pub(super) const STOCK_LOD_MAX: usize = 32;
/// The colour of the edge along the top of every wall. A machined edge catches the light, and
/// it is also what covers the tread of the staircase the wall is sampled on: at a tenth of a
/// millimetre a wall's lip is 2-3 px of tread that a 1 px edge reads as a chamfer instead.
pub(super) const LIP: egui::Color32 = crate::manufacture::scene_palette::SCENE.stock_lip;
/// The key light the CAM viewport is lit by, in the CAM frame's own axes (x, y, up). The
/// field's walls are lit by it inside the mesh pass, and so are the stock's vertical faces,
/// so a wall a cutter left and the block it was cut out of agree about where the light is.
pub(super) const KEY_LIGHT: [f32; 3] = [0.36, -0.28, 0.89];
/// The stock's top face, as the tone an uncut cell is drawn at. It is also the tone the pale
/// "the top is showing through a wall" measurement looks for, so it does not move when the
/// palette around it does.
pub(super) const TOP_FACE: egui::Color32 = crate::manufacture::scene_palette::SCENE.stock_top;
/// The 4th axis's chuck, in the tones the stock is judged against: the body's outside, the face
/// the blank is held against, and the jaws. The body is the cool grey a machined casting reads as,
/// the face a step lighter because it is the datum a person lines the stock up on, and the jaws the
/// warm tone of hardened steel beside the pale blank — the one pair in the picture that must not
/// read as part of the work it is holding.
pub(super) const CHUCK_BODY: egui::Color32 = crate::manufacture::scene_palette::SCENE.chuck_body;
pub(super) const CHUCK_FACE: egui::Color32 = crate::manufacture::scene_palette::SCENE.chuck_face;
pub(super) const CHUCK_JAW: egui::Color32 = crate::manufacture::scene_palette::SCENE.chuck_jaw;
/// The spindle nose the tool stands in: the collet collar, the cartridge boss and the head behind
/// them are three machined bodies, and the picture has to say so. The collar is the polished
/// steel an operator's eye lands on (the brightest of the three, and the first thing under the
/// spindle); the boss is the dark anodised cartridge it screws into; the head is a lighter
/// painted casting. Their *tones* differ rather than only their shading, because the three are
/// often read at a glance, stacked one over the other.
pub(super) const SPINDLE_COLLAR: egui::Color32 = crate::manufacture::scene_palette::SCENE.spindle_collar;
/// The cartridge: dark anodising, but not black. At the viewport's page (L 37) the first pass
/// painted its faces at L 50–74 and the box read as an unlit cube; this tone keeps it the darkest
/// of the three bodies while its shaded face still clears the page by more than 2:1.
pub(super) const SPINDLE_BOSS: egui::Color32 = crate::manufacture::scene_palette::SCENE.spindle_boss;
/// The head block: the same casting family, lightened so it reads as the cabinet it is, and
/// drawn at [`SPINDLE_HEAD_ALPHA`] — it is the one body big enough to stand over the work. Its
/// tone sits between the collar's polished steel and the boss's anodising, which is what keeps
/// the three readable as three bodies when they are stacked one over the other.
pub(super) const SPINDLE_HEAD: egui::Color32 = crate::manufacture::scene_palette::SCENE.spindle_head;
/// How opaque the head block is drawn, of 255. Glass, not a fence: it covers the stock on a
/// top-down frame, and a machine drawn solid there would hide the part the job was planned for.
pub(super) const SPINDLE_HEAD_ALPHA: u8 = 128;
/// The line every body of the nose is edged with: what draws the joint between the collar and
/// the boss, and the silhouette of the head against the page.
pub(super) const SPINDLE_EDGE: egui::Color32 = crate::manufacture::scene_palette::SCENE.spindle_edge;
/// The clearance sweep's boxes: the padded envelopes `cam.verify` walks around the measured
/// bodies. A diagnostic, drawn only when the view options ask for it, in a warm tone that cannot
/// be mistaken for a body of the machine.
pub(super) const SPINDLE_SWEEP: egui::Color32 = crate::manufacture::scene_palette::SCENE.chuck_jaw;

/// The ink the tip's height gauge is drawn in, over the stock's own pale machined face.
///
/// The gauge cannot be drawn in the UI's text colour: the theme's `text` is near-white and the
/// stock's top face is L 74+, so the 10 mm rapid that started this card read as a cutter resting
/// on the work — the line and its label were there, invisible. This is the darkest ink the
/// picture uses on a lit face: it clears the top face by better than 4:1 at the angle the gauge
/// is drawn from, and it is neutral so it never competes with the depth ramp.
pub(super) const GAUGE_INK: egui::Color32 = crate::manufacture::scene_palette::SCENE.gauge_ink;
/// The plate behind the gauge's label: the tool chip's own slate, so a number printed over the
/// stock is as legible as the cutter's name printed beside it.
pub(super) const GAUGE_PLATE: egui::Color32 = crate::manufacture::scene_palette::SCENE.gauge_plate;

/// The light the nose's castings are modelled under, in the CAM frame's own axes.
///
/// The viewport's key light is nearly overhead ([`KEY_LIGHT`] z 0.89), which suits a milled face —
/// but two vertical faces of a box then take almost the same value (the boss's came out at L 73
/// and L 74) and the box paints as one flat silhouette: the "small unlit dark cube" the operator
/// reported. The machine's bodies are lit from the operator's front-left instead, so the cartridge
/// and the head show one bright face and one shaded face and read as boxes, while their lids stay
/// as bright as the stock's.
pub(super) const NOSE_LIGHT: [f32; 3] = [0.21, -0.70, 0.68];

/// [`lit`] under a stated light direction: the same ambient floor and gain, so a body lit by this
/// is as bright overall as one lit by the scene's key — only the faces' relative values differ.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub(super) fn lit_in(base: egui::Color32, n: [f32; 3], light: [f32; 3]) -> egui::Color32 {
    let lam = (n[0] * light[0] + n[1] * light[1] + n[2] * light[2]).max(0.0);
    let s = 0.58 + 0.58 * lam;
    crate::manufacture::scene_palette::tinted(base, |c| (f32::from(c) * s).clamp(0.0, 255.0) as u8)
}

/// A face of one of the nose's boxes — the cartridge boss and the head block — seen from the
/// operator's side. See [`NOSE_LIGHT`] for why they are not lit by the scene key.
pub(super) fn lit_face(base: egui::Color32, n: [f32; 3]) -> egui::Color32 {
    lit_in(base, n, NOSE_LIGHT)
}

/// [`lit_face`], with an alpha: the head block is drawn as glass.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub(super) fn lit_face_alpha(base: egui::Color32, n: [f32; 3], alpha: u8) -> egui::Color32 {
    crate::manufacture::scene_palette::wash(lit_face(base, n), alpha)
}

/// The tone a face takes from the light, from a normal in the machine's own axes.
///
/// The chuck is the one thing this viewport paints as a solid of its own rather than as a field, so
/// its shading lives here with the tones it shades: a face is the base tone scaled by an ambient
/// floor plus the key light's own cosine, which is how the table and the stock are lit too.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub(super) fn lit(base: egui::Color32, n: [f32; 3]) -> egui::Color32 {
    let lam = (n[0] * KEY_LIGHT[0] + n[1] * KEY_LIGHT[1] + n[2] * KEY_LIGHT[2]).max(0.0);
    let s = 0.58 + 0.58 * lam;
    crate::manufacture::scene_palette::tinted(base, |c| (f32::from(c) * s).clamp(0.0, 255.0) as u8)
}

/// How much of that tone a vertical face keeps with no light on it, and how much more it
/// gains facing the key. A side face is then 0.46 … 0.55 of the top face's own tone, i.e.
/// L ≈ 89 … 107 on the 188 top face, against the page at L 36: **2.5 … 3.0 : 1**, which is
/// Fusion's own separation for its part (2.81 : 1) measured on this frame. The first painter
/// pass used 0.36 … 0.52, one side of which read 1.93 : 1 — a body, but a weak one.
pub(super) const SIDE_AMBIENT: f32 = 0.46;
pub(super) const SIDE_DIFFUSE: f32 = 0.32;
/// The rolled edge: stock comes off a mill with a fraction of a millimetre of roundover, and
/// that roundover is what catches the light along a block's silhouette. The band is specified
/// in millimetres of the CAM frame, so it does not move when the view is zoomed or turned:
/// the last `RIM_MM` of each side ramps from the side's tone to the top's, and the top face
/// carries the same band inside its outline.
pub(super) const RIM_MM: f64 = 0.55;
/// How much brighter than the flat face the roundover reads, i.e. the rim highlight. Fusion's
/// simulation shows +30 % of the face; that is a specular term on a darker material, and at
/// this face value +30 % would be a white outline. A tenth is the same *cue* without the glow.
pub(super) const RIM_GAIN: f32 = 0.10;
/// The difference in L a face is kept apart from the page it is drawn on. A face within a few
/// levels of the page is a silhouette with no volume, which is exactly the defect this pass
/// removes, so the separation is clamped and not merely chosen for the default theme.
pub(super) const PAGE_SEPARATION: f32 = 16.0;
/// The separation the CAM stock keeps from the page it stands on, as a ratio: Fusion's own, a
/// part's side at L 90.5 on a background at L 255. The painter's [`PAGE_SEPARATION`] is the floor
/// below which a face has no silhouette at all; this is the figure the CAM picture was measured
/// against, and the page and the palette are both derived from it.
pub(super) const STOCK_PAGE_RATIO: f32 = 2.81;
/// How much of the theme's own page tone the CAM canvas keeps behind the stock.
///
/// The block's two visible faces are lit far apart (a lit side at L 145, a shadow side at L 116 at
/// the pinned camera) and the page sits right underneath the shadow one, so a page at the theme's
/// tone leaves the block's darker side at 2.25:1 — under the ratio above — while lifting the sides
/// instead would put a side within 1.16:1 of the top face, which is grey on grey. So the page
/// moves, by less than a third of its own tone: the dark theme's (46,52,64, L 51.6) canvas becomes
/// (32,36,45, L 35.8), and both sides clear 2.81:1 with the top face at 4.5:1.
pub(super) const STOCK_PAGE_GAIN: f32 = 0.70;
/// Seconds a tool change is not simulated for: the timeline is the motion, and a pause in it
/// would look like the machine had stopped cutting.
pub(super) const FRAME_EPS: f64 = 1e-9;

// The GPU path's own figures. They are constants and not preferences because the Fusion gap
// list (t_9cfac927) is measured, not guessed: the ~21 % it attributes to palette is a painter
// question and stays with the painter, while the ~76 % it attributes to depth shading, per-pixel
// normals and AO is exactly what this path is for. Change these three and the picture changes;
// nothing else in the path carries a number.

/// The stock as the GPU path draws its top face: the tone the painter calls the stock's top face,
/// in sRGB with alpha 1.
pub(super) const STOCK_GREY: [u8; 4] = [
    crate::manufacture::scene_palette::SCENE.stock_top.r(),
    crate::manufacture::scene_palette::SCENE.stock_top.g(),
    crate::manufacture::scene_palette::SCENE.stock_top.b(),
    255,
];

/// How much of the top face's tone a floor at the stock's underside keeps.
///
/// A horizontal face at z = -6.35 and one at z = 0 have the same normal, so a material lit by its
/// normal alone gives them the same value: on the pinned job the pocket floor and the stock top
/// both measured (162,161,154, luma 160.7), and a wide floor read as the top plane continuing.
/// Fusion shades a machined surface by depth. The GPU path keeps lighting by normals — that "depth
/// shading" is what the per-pixel normals and the occlusion prepass are for — and gives the
/// *material* the missing term instead: the stock's albedo ramps from the top face down to this
/// fraction at the underside, so an annulus floor (2/3 of the way down) reads recessed across its
/// whole area and a bore floor (1/3 down) a little less, with every wall carrying a gradient into
/// the floor it stands on. 0.62 puts the annulus floor at ~0.75 of the top's value and the bore at
/// ~0.88; the value is one number because the picture is one material's.
pub(super) const STOCK_FLOOR: f32 = 0.62;

/// Depth levels the stock's ramp is quantized to — the palette entries its vertices index. 128 over
/// a 9.525 mm stock is 0.074 mm a step, about one pixel of wall at the pinned camera, so the ramp is
/// a gradient rather than a set of bands.
pub(super) const STOCK_DEPTH_STEPS: usize = 128;

/// How much of the top face's tone the arris of the block's own sides keeps, and how much it keeps
/// at the bed: the side ramp.
///
/// [`STOCK_FLOOR`] is the *floor's* term — it is what tells a machined surface lying at z = -6.35
/// from the same material at z = 0, and a cut wall keeps it so that every wall shades into the
/// floor it stands on. Carried onto the block's four sides it became a bed shadow nobody asked
/// for: the lit side fell from L 145 at the arris to L 94 at the bed, 1.8:1 on a page at L 51.6,
/// and the shadow side to L 74, 1.4:1 — the block's lower half dissolving into the page. The
/// block's sides have no floor of their own, so they get this ramp instead: a tenth of the tone
/// over the full height, which keeps a gradient (the sides are not flat plates) while the darkest
/// point of either visible side stays inside the separation [`STOCK_PAGE_RATIO`] asks for.
pub(super) const STOCK_SIDE_TOP: f32 = 0.90;
/// The same at the stock's underside.
pub(super) const STOCK_SIDE_FLOOR: f32 = 0.84;

/// How much brighter than the top face the stock's rolled edge reads, as a share of the face's own
/// tone: Fusion puts its arris at +30 % of the face it bounds, and the CAM palette draws the same
/// relation, in a band [`RIM_MM`] wide inside the top face's outline.
///
/// A palette tone of 1.30 × the face is not a white outline here: the face's base is 190 and the
/// shader renders it at L 161, so the band's base 247 comes out at L 208 — a bright ten-pixel arris
/// with a straight step to the face, which is the cue and not a glow. (The painter's [`RIM_GAIN`]
/// is +10 %, and it is a different measurement: the painter draws its face at the palette tone
/// itself, so its band is +10 % of 190, not +30 % of a lit value.)
pub(super) const STOCK_RIM_GAIN: f32 = 0.30;

/// Where the palette's second ramp starts: the block's own side at depth step `k` is entry
/// `STOCK_SIDE_BASE + k`, so a side and a wall of a pocket at the same depth are told apart by the
/// ramp they index rather than by a different entry count.
pub(super) const STOCK_SIDE_BASE: u32 = STOCK_DEPTH_STEPS as u32;

/// The rolled edge's own entry: the brightest tone the stock's material is drawn at.
pub(super) const STOCK_RIM_ENTRY: u32 = STOCK_SIDE_BASE + STOCK_DEPTH_STEPS as u32;

/// Entries the stock's palette holds: two depth ramps and the rim.
pub(super) const STOCK_ENTRIES: usize = STOCK_RIM_ENTRY as usize + 1;

/// The palette entry the stock's blocks carried before the depth ramp, kept for the tests and the
/// comments that name it: the top face's own tone, which is entry 0 of [`stock_palette`].
pub(super) const STOCK_TINT: PaletteIndex = PaletteIndex(0);

/// How much of the stock's diagonal the GPU path's occlusion prepass reaches (mm per mm of
/// diagonal): the pocket's floors darken beside the walls that stand over them and the block's
/// feet darken against the bed, which is the contact shading a painter cannot produce.
///
/// 0.055 of a 90.3 mm diagonal is a 5.0 mm reach, about 80 px of shadow at the pinned camera: wide
/// enough that the floor keeps darkening toward the wall over the whole contact band instead of
/// returning to its own value 40 px out, and still short of the pocket's own half-width so a floor's
/// middle is the material's tone and nothing else.
pub(super) const STOCK_AO_SHARE: f64 = 0.055;
/// Whether the rendered stock merges runs of equally deep cells into one quad.
///
/// `true` is what keeps the drawn mesh at ~26 k triangles instead of ~824 k for a 635 × 635
/// field: it is exact (cells at one depth are one plane, so the merged quad covers the same
/// area), costs nothing visually, and is the difference between a 2 MB and a 69 MB upload per
/// simulation step. `CamMesh::rebuilds_in_place` turns false with it — see `Mesher::update`.
pub(super) const STOCK_MERGE_RUNS: bool = false;

/// One cell of the field the viewport draws, mm.
///
/// It is the same grid [`Field::for_stock`] builds, which is the field the simulation worker
/// hands the mesher — the stock's longer side divided into [`FIELD_SIDE`] cells, no bigger than
/// [`FIELD_CELL_MM`] each. The level of detail is a comparison between this and the screen.
pub(super) fn field_cell_mm(size: [f64; 3]) -> f64 {
    let (w, h) = (size[0].max(1e-3), size[1].max(1e-3));
    (w.max(h) / FIELD_SIDE as f64).min(FIELD_CELL_MM)
}

/// How many field cells one drawn cell of the stock holds when a field cell covers `cell_px`
/// screen pixels: the smallest power of two that is at least [`STOCK_CELL_PX`] across.
///
/// This is the stock's level of detail, and it is a function of the projection alone: the same
/// view always asks for the same stock, so the wheel crossing a band is the only thing that
/// changes it, and the mesher rebuilds once per crossing instead of once per frame. 1 is the
/// field's own resolution — what the operator gets when they are close enough to see a wall.
pub(super) fn stock_lod(cell_px: f32) -> usize {
    let px = if cell_px.is_finite() && cell_px > 0.0 { cell_px } else { 1.0 };
    let mut lod = 1;
    while lod < STOCK_LOD_MAX && (lod as f32) * px < STOCK_CELL_PX {
        lod *= 2;
    }
    lod
}

/// The cells of a `lod`-cells-a-cell grid that a rectangle of the field's cells covers: what a
/// step's dirty box becomes before it is handed to a mesh built over the gathered field.
pub(super) fn lod_rect(r: CellRect, lod: usize, nx: usize, ny: usize) -> CellRect {
    CellRect::new(r.i0 / lod, r.j0 / lod, r.i1.div_ceil(lod).min(nx), r.j1.div_ceil(lod).min(ny))
}

/// Luminance on the 0-255 scale the CAM palette is judged on: Rec. 709 luma of the sRGB bytes,
/// which is what the measurement scripts report, so a face value here and a measured value on
/// the frame are the same number.
pub(super) fn luma(c: Color32) -> f32 {
    0.2126 * f32::from(c.r()) + 0.7152 * f32::from(c.g()) + 0.0722 * f32::from(c.b())
}

/// The stock's alloy multiplied by `k`: the depth ramp, where a deeper floor is a darker tone of
/// the same metal.
pub(super) fn stock_shaded(k: f32) -> Color32 {
    lit_stock(k)
}

/// The stock's alloy weighted by the shader's own light term, for a face drawn outside `lit`.
pub(super) fn lit_stock(s: f32) -> Color32 {
    crate::manufacture::scene_palette::tinted(crate::manufacture::scene_palette::SCENE.stock, |v| (f32::from(v) * s).clamp(0.0, 255.0) as u8)
}

/// The same tone at `k` times the brightness, hue kept (the CAM frame's alloy is warm grey).
pub(super) fn scaled(c: Color32, k: f32) -> Color32 {
    crate::manufacture::scene_palette::tinted(c, |v| (f32::from(v) * k).clamp(0.0, 255.0) as u8)
}

/// A face drawn against the page: on a dark viewport it is lifted until it is at least
/// `PAGE_SEPARATION` lighter than the page, on a light one dropped until it is that much
/// darker. The direction follows the page's own polarity — a dark face on a dark page has no
/// silhouette (the defect this pass removes: the sides measured L 44.66 on a canvas of 51.59),
/// while a dark face on a white page is Fusion's own look and is left alone. Clamped rather
/// than assumed so the invariant holds on a user's theme as well as the default one.
pub(super) fn separate_from_page(c: Color32, page: Color32) -> Color32 {
    let (here, there) = (luma(c), luma(page));
    if there < 128.0 {
        let want = (there + PAGE_SEPARATION).max(there * 1.28);
        if here >= want || here <= 0.5 {
            return c;
        }
        return scaled(c, want / here);
    }
    let want = (there - PAGE_SEPARATION).min(there * 0.78);
    if here <= want {
        return c;
    }
    scaled(c, want / here)
}

/// The CAM viewport's page: the theme's own viewport tone, taken down by [`STOCK_PAGE_GAIN`]
/// while the theme is dark, and left as it is while it is light (there the stock is the dark
/// thing, see [`stock_face`]).
///
/// The page is what the block's faces are judged against, so the canvas and the palette are
/// derived together: [`stock_palette`] takes this colour. It is not a preference — a face within
/// `STOCK_PAGE_RATIO` of its page is the defect this card measures — but it is taken *from* the
/// theme, so a lighter theme's page stays lighter and the invariant travels with it.
pub(super) fn cam_page(page: Color32) -> Color32 {
    if stock_palette_legacy() || luma(page) >= 128.0 { page } else { scaled(page, STOCK_PAGE_GAIN) }
}

/// The tone the stock's faces are drawn at on `page`: the material's own grey on a dark page,
/// dropped to the same separation as Fusion's part-on-white on a light one.
///
/// This is the polarity rule [`separate_from_page`] applies to the painter's faces, at the ratio
/// the CAM picture is judged by: on a dark page the faces are the bright thing and the page moves
/// ([`cam_page`]); on a light page the block is the dark thing and the material moves, which is
/// exactly how Fusion draws a simulated part on its white canvas.
pub(super) fn stock_face(page: Color32) -> Color32 {
    let face = crate::manufacture::scene_palette::SCENE.stock_top;
    let there = luma(page);
    if there < 128.0 {
        return face;
    }
    // The palette tone a face separates by, before the shader's own 0.42…1.0 light weighting:
    // the rule is stated on the face value, as `separate_from_page` states it.
    scaled(face, (there / STOCK_PAGE_RATIO) / luma(face))
}

/// Whether the stock is drawn with the palette this card is judged on, or with the one it
/// replaced.
///
/// `SOLIDCRAFT_STOCK_PALETTE=legacy` gives the pre-t_157dfd1a material and the page it was drawn
/// on — one depth ramp over the whole block, no side ramp, no rim, the theme's own canvas — so the
/// two palettes can be captured from one build at one camera, which is the A/B every number in the
/// card is taken from. Read once; the shipped default is the palette above.
pub(super) fn stock_palette_legacy() -> bool {
    static LEGACY: std::sync::LazyLock<bool> =
        std::sync::LazyLock::new(|| std::env::var("SOLIDCRAFT_STOCK_PALETTE").is_ok_and(|v| v.trim() == "legacy"));
    *LEGACY
}

/// The stock's material palette, laid out so that a vertex is one number: its own step down the
/// ramp its face earns, or the rolled edge's entry.
///
/// * `0 .. STOCK_SIDE_BASE` — the depth ramp: every face that has a floor under it, which is the
///   top face at entry 0 and [`STOCK_FLOOR`] at the stock's underside (the floor term, t_733bebab).
/// * `STOCK_SIDE_BASE .. STOCK_RIM_ENTRY` — the block's own four sides: [`STOCK_SIDE_TOP`] at 0,
///   down to [`STOCK_SIDE_FLOOR`] at the bed.
/// * `STOCK_RIM_ENTRY` — the rolled edge: the face's tone lifted by [`STOCK_RIM_GAIN`].
///
/// Stable entries, in the same order for the same page, because the blocks the worker encodes
/// carry these indices and are cached by block key across steps. The *colours* follow the page
/// ([`stock_face`]) and the blocks' bytes never do, so a theme change re-colours the stock without
/// re-encoding a vertex — the scene key carries the page, and the scene carries the palette.
pub(super) fn stock_palette(page: Color32) -> Palette {
    if stock_palette_legacy() {
        return Palette::with_stable((0..STOCK_DEPTH_STEPS).map(stock_tone).collect());
    }
    let face = stock_face(page);
    let mut entries = Vec::with_capacity(STOCK_ENTRIES);
    for (top, floor) in [(1.0, STOCK_FLOOR), (STOCK_SIDE_TOP, STOCK_SIDE_FLOOR)] {
        entries.extend((0..STOCK_DEPTH_STEPS).map(|k| stock_step(face, k, top, floor)));
    }
    entries.push(scaled(face, 1.0 + STOCK_RIM_GAIN).to_array());
    debug_assert_eq!(entries.len(), STOCK_ENTRIES, "the stock's palette is not two ramps and a rim");
    Palette::with_stable(entries)
}

/// The tone of depth step `k` on a ramp from `top` × `face` down to `floor` × `face`.
pub(super) fn stock_step(face: Color32, k: usize, top: f32, floor: f32) -> [u8; 4] {
    let t = k as f32 / (STOCK_DEPTH_STEPS - 1) as f32;
    let f = top + (floor - top) * t;
    let s = |v: u8| (f32::from(v) * f).round().clamp(0.0, 255.0) as u8;
    [s(face.r()), s(face.g()), s(face.b()), face.a()]
}

/// The tone of depth step `k` of the pre-t_157dfd1a palette: [`STOCK_GREY`] scaled toward
/// [`STOCK_FLOOR`] over the descent.
pub(super) fn stock_tone(k: usize) -> [u8; 4] {
    stock_step(crate::manufacture::scene_palette::SCENE.stock_top, k, 1.0, STOCK_FLOOR)
}

/// Whether a vertex stands on the stock's own outline: its four sides, at the stock's own size.
///
/// The skirt is emitted on the outline exactly; a cut wall stands inside it, wherever the cut left
/// it, so this is the line between "the block's side" and "a wall of the pocket".
pub(super) fn on_outline(p: [f32; 3], bounds: [f32; 6]) -> bool {
    let dx = (p[0] - bounds[0]).abs().min((bounds[3] - p[0]).abs());
    let dy = (p[1] - bounds[1]).abs().min((bounds[4] - p[1]).abs());
    dx.min(dy) < RIM_MM as f32
}

/// Which face of the stock a vertex is on, as far as the palette is concerned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum StockFace {
    /// A face with a floor under it — the top plane, a pocket's floor, a cut wall: the depth ramp.
    Depth,
    /// The block's own four sides: the side ramp.
    Side,
    /// A top-face vertex inside the rolled edge's band: the rim's own entry.
    Rim,
}

/// The face a vertex belongs to: the rim and the side are both read off the stock's outline, and
/// the side ramp is only drawn where the mesh resolves the band (a one-cell-a-side stock has every
/// one of its vertices on the outline, and would be drawn entirely in side tone).
pub(super) fn stock_face_of(p: [f32; 3], n: [f32; 3], bounds: [f32; 6], rim_drawn: bool) -> StockFace {
    if stock_palette_legacy() {
        return StockFace::Depth;
    }
    if !on_outline(p, bounds) {
        return StockFace::Depth;
    }
    if n[2] > 0.5 {
        if rim_drawn { StockFace::Rim } else { StockFace::Depth }
    } else if n[2].abs() < 0.5 {
        StockFace::Side
    } else {
        StockFace::Depth
    }
}

/// Whether the drawn mesh is fine enough to carry the rim band: the uncut stock is one cell a
/// side, so *every* one of its vertices is on the outline and the whole top face would be rim.
pub(super) fn rim_drawn(mesh: &CamMesh) -> bool {
    let [nx, ny] = mesh.cells();
    if nx == 0 || ny == 0 {
        return false;
    }
    let cw = (mesh.bounds[3] - mesh.bounds[0]) / nx as f32;
    let ch = (mesh.bounds[4] - mesh.bounds[1]) / ny as f32;
    cw.max(ch) <= RIM_MM as f32 * 0.5
}

/// The palette entry a vertex takes: its own depth down its face's ramp, or the rim's entry.
///
/// `under` is the mesh's own z minimum (mm), so a job whose deepest cut sets the block's height is
/// still a full ramp from face to base.
pub(super) fn stock_tint(p: [f32; 3], face: StockFace, under: f32) -> PaletteIndex {
    let t = if under < -1e-6 { (p[2] / under).clamp(0.0, 1.0) } else { 0.0 };
    let k = (t * (STOCK_DEPTH_STEPS - 1) as f32).round() as u32;
    match face {
        StockFace::Rim => PaletteIndex(STOCK_RIM_ENTRY),
        StockFace::Side if !stock_palette_legacy() => PaletteIndex(STOCK_SIDE_BASE + k),
        StockFace::Depth | StockFace::Side => PaletteIndex(k),
    }
}

/// The stock's triangles of `slices`, as one block: `TRI_SIZE` bytes a vertex, three a triangle,
/// every index rebased onto the block's own vertex stream so the band stands alone.
pub(super) fn encode(mesh: &CamMesh, slices: &[MeshSlice]) -> Option<Arc<BlockBytes>> {
    let verts: usize = slices.iter().map(|s| s.vertices.len()).sum();
    if verts == 0 {
        return None;
    }
    let mut out: Vec<u8> = Vec::with_capacity(verts * TRI_SIZE / 2);
    let under = mesh.bounds[2];
    let bounds = mesh.bounds;
    let rim = rim_drawn(mesh);
    for slice in slices {
        let mut wrote = 0usize;
        for tri in mesh.indices.get(slice.indices.start as usize..slice.indices.end as usize)?.chunks_exact(3) {
            for k in tri {
                if k.checked_sub(slice.vertices.start)? >= slice.vertices.len() as u32 {
                    return None;
                }
                let p = *mesh.positions.get(*k as usize)?;
                let n = *mesh.normals.get(*k as usize)?;
                let mut record = [0u8; TRI_SIZE];
                for (slot, v) in record.as_chunks_mut::<4>().0.iter_mut().zip(p.iter().chain(n.iter())) {
                    *slot = v.to_le_bytes();
                }
                // The vertex's own depth on the ramp its face earns, not the triangle's: a wall's
                // three corners can stand at three heights and the face between them is a
                // gradient, not a plate; and the block's side is not a wall of the pocket.
                let face = stock_face_of(p, n, bounds, rim);
                record[24..28].copy_from_slice(&stock_tint(p, face, under).0.to_le_bytes());
                out.extend_from_slice(&record);
            }
            wrote += 9;
        }
        if wrote == 0 {
            return None;
        }
    }
    let count = u32::try_from(out.len() / TRI_SIZE).ok()?;
    Some(Arc::new(BlockBytes {
        vertices: Arc::new(out),
        bodies: Arc::new(Vec::new()),
        opaque: Arc::new(vec![0..count]),
        closed: Arc::new(Vec::new()),
        glass: Arc::new(Vec::new()),
        faded: Arc::new(Vec::new()),
        pbr: Arc::new(Vec::new()),
        lines: Arc::new(Vec::new()),
        hidden: Arc::new(Vec::new()),
    }))
}

// ---------------------------------------------------------------- drawing
