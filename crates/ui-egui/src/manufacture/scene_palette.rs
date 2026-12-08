//! The tones the Manufacture pages paint and the constructor they are spelled with.
//!
//! These depict material — alloy, castings, gauges, probing markers — rather than chrome, so they
//! do not follow the theme. Upstream's UI kit used to carry them (`crate::theme::{SCENE, rgb,
//! tinted, wash}`); the kit no longer holds SolidCraft content, so the port owns them here, beside
//! the pages that draw with them. Keeping them in this crate's own module is the seam: a merge of
//! upstream's theme never collides with them again.

use egui::Color32;

/// A colour from its three sRGB channels, for a tone the scene computes rather than names.
///
/// The theme boundary is the one place that spells a colour constructor, so tones derived by
/// arithmetic — a lit face, a depth ramp, a tint — come through here and stay accountable.
pub const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

/// `c`'s channels mapped through `f`, its alpha kept: the scene's shading and depth ramps.
pub fn tinted(c: Color32, f: impl Fn(u8) -> u8) -> Color32 {
    rgb(f(c.r()), f(c.g()), f(c.b()))
}

/// `c` at `alpha` of 255, its channels kept, for a translucency over a token.
pub const fn wash(c: Color32, alpha: u8) -> Color32 {
    Color32::from_rgba_unmultiplied_const(c.r(), c.g(), c.b(), alpha)
}

/// The tones the manufacture scene paints: the stock's alloy, the machine's castings, the gauges
/// printed over them and the probing markers. They depict material rather than chrome, so they do
/// not follow the theme, but they are named here so no model and no test spells an RGB triple.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SceneColors {
    /// The uncut alloy every stock face starts from; shading and depth scale it.
    pub stock: Color32,
    /// The stock's top face as an uncut cell is drawn: a shade under `stock`, and the tone the
    /// "top showing through a wall" measurement looks for, so it does not move with the palette.
    pub stock_top: Color32,
    /// The darker lip along the stock's edges, where the light falls away from the top face.
    pub stock_lip: Color32,
    /// The stock's own shadow on the machine, and the same tone as an outline.
    pub stock_shade: Color32,
    pub stock_shade_edge: Color32,
    /// A legend or label plate floating over the canvas: dark glass, not quite opaque.
    pub plate: Color32,
    pub label_plate: Color32,
    pub gauge_ink: Color32,
    pub gauge_plate: Color32,
    pub table_plate: Color32,
    pub table_grid: Color32,
    pub table_edge: Color32,
    pub table_hole: Color32,
    pub dowel_ring: Color32,
    pub envelope_edge: Color32,
    pub chuck_body: Color32,
    pub chuck_face: Color32,
    pub chuck_jaw: Color32,
    pub spindle_collar: Color32,
    pub spindle_boss: Color32,
    pub spindle_head: Color32,
    pub spindle_edge: Color32,
    /// The warning the machine view paints: a clamp fouling the envelope, a missing tool.
    pub warn: Color32,
    /// Soft shadows under a hovering callout, warm and cool respectively.
    pub shade_soft: Color32,
    pub shade_warm: Color32,
    pub shade_plate: Color32,
    /// Axis tags on the machine's own gnomon, kept apart from the engine's datum colours.
    pub axis_x: Color32,
    pub axis_y: Color32,
    pub axis_z: Color32,
    pub axis_ring: Color32,
    /// The tool library's blueprint drawing: paper, ruled line, section ink, hatching.
    pub blueprint_paper: Color32,
    pub blueprint_line: Color32,
    pub blueprint_rule: Color32,
    pub blueprint_ink: Color32,
    /// Striping probes behind `SOLIDCRAFT_PROBE_FLOOR`: the top showing through, and a floor.
    pub probe_top: Color32,
    pub probe_floor: Color32,
}

/// The scene tones, fixed across both themes.
pub const SCENE: SceneColors = SceneColors {
    stock: Color32::from_rgb(196, 194, 186),
    stock_top: Color32::from_rgb(190, 188, 180),
    stock_lip: Color32::from_rgb(96, 94, 88),
    stock_shade: Color32::from_rgba_unmultiplied_const(28, 32, 40, 64),
    stock_shade_edge: Color32::from_rgba_unmultiplied_const(28, 32, 40, 120),
    plate: Color32::from_rgba_unmultiplied_const(14, 16, 22, 232),
    label_plate: Color32::from_rgba_unmultiplied_const(14, 16, 22, 235),
    gauge_ink: Color32::from_rgb(36, 40, 48),
    gauge_plate: Color32::from_rgba_premultiplied(16, 18, 24, 225),
    table_plate: Color32::from_rgb(52, 60, 74),
    table_grid: Color32::from_rgb(68, 78, 95),
    table_edge: Color32::from_rgb(130, 148, 172),
    table_hole: Color32::from_rgb(33, 38, 48),
    dowel_ring: Color32::from_rgb(214, 168, 90),
    envelope_edge: Color32::from_rgb(112, 130, 154),
    chuck_body: Color32::from_rgb(92, 98, 112),
    chuck_face: Color32::from_rgb(118, 125, 140),
    chuck_jaw: Color32::from_rgb(150, 132, 96),
    spindle_collar: Color32::from_rgb(186, 192, 202),
    spindle_boss: Color32::from_rgb(104, 111, 126),
    spindle_head: Color32::from_rgb(138, 146, 162),
    spindle_edge: Color32::from_rgb(196, 204, 218),
    warn: Color32::from_rgb(236, 104, 62),
    shade_soft: Color32::from_rgba_unmultiplied_const(8, 10, 14, 170),
    shade_warm: Color32::from_rgba_unmultiplied_const(30, 14, 10, 236),
    shade_plate: Color32::from_rgba_unmultiplied_const(10, 12, 16, 214),
    axis_x: Color32::from_rgb(232, 96, 88),
    axis_y: Color32::from_rgb(118, 204, 132),
    axis_z: Color32::from_rgb(104, 164, 240),
    axis_ring: Color32::from_rgb(250, 236, 208),
    blueprint_paper: Color32::from_rgb(234, 240, 250),
    blueprint_line: Color32::from_rgba_unmultiplied_const(226, 232, 244, 190),
    blueprint_rule: Color32::from_rgb(166, 174, 190),
    blueprint_ink: Color32::from_rgba_unmultiplied_const(198, 206, 220, 150),
    probe_top: Color32::from_rgb(0, 160, 0),
    probe_floor: Color32::from_rgb(255, 0, 255),
};
