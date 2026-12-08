//! Built-in physical materials: densities in g/cm³ and sRGB colours.

/// The default material's name: what a body without a usable material of its own is made of.
/// Assigning it clears a body's assignment.
pub const DEFAULT_MATERIAL: &str = "Default";
/// Density of the default material (g/cm³).
pub const DEFAULT_DENSITY: f64 = 1.29;

/// Physical materials: name and density (g/cm³).
pub const MATERIALS: &[(&str, f64)] = &[
    (DEFAULT_MATERIAL, DEFAULT_DENSITY),
    ("Steel", 7.85),
    ("Stainless Steel", 8.0),
    ("Aluminum", 2.70),
    ("Brass", 8.50),
    ("Copper", 8.96),
    ("Titanium", 4.43),
    ("Cast Iron", 7.20),
    ("ABS Plastic", 1.06),
    ("PLA", 1.24),
    ("Nylon", 1.14),
    ("Polycarbonate", 1.20),
    ("Oak", 0.75),
    // Birch plywood: 0.680 g/cm³ (680 kg/m³), the nominal panel density a job that states only
    // `plywood` is weighed at. Sourced, not assumed: Paged Pisz's "Paged BirchPly" product
    // specification sheet (Baltic birch; density per EN 323, measured at 8–12 % moisture
    // content) declares a density average of 640–760 kg/m³, and 0.68 lies inside that declared
    // band as well as inside the 0.63–0.70 range timber handbooks give for birch plywood by
    // species and glue. It is a nominal value for an under-specified blank, not a grade
    // certificate — species, glue, layup and moisture move the real sheet — so a design that
    // knows them should assign its own material.
    // Source: https://www.dhhpanelproducts.co.uk/wp-content/uploads/2023/04/EURO-BIRCH-Technical-Datasheet-Polish.pdf
    // (accessed 2026-11-25).
    ("Birch Plywood", 0.68),
    // Softwood (Pine): 0.45 g/cm³ (450 kg/m³), nominal air-dry density at 12 % moisture content
    // for a job that states `softwood` or `pine`. Sourced from USDA Forest Products Laboratory,
    // *Wood Handbook: Wood as an Engineering Material* (FPL-GTR-282, 2021), Ch. 4 & 5 (Tables 4-3
    // and 5-3, density at 12 % MC = G_12 * 1.12 * 1000 kg/m³): Ponderosa pine (*Pinus ponderosa*)
    // G_12 = 0.40 -> 448 kg/m³, Lodgepole pine (*Pinus contorta*) G_12 = 0.41 -> 465 kg/m³,
    // Eastern white pine (*Pinus strobus*) 385–432 kg/m³, Southern yellow pine (Loblolly)
    // G_12 = 0.51 -> 571 kg/m³. 0.45 g/cm³ sits on Ponderosa pine and in the middle of the
    // common pine band; a design that knows its exact species should assign its own material.
    ("Softwood (Pine)", 0.45),
    ("Glass", 2.50),
];

/// The library material a **CAM stock material** names, when the library holds that material:
/// `Some("Aluminum")` for CAM's `aluminum_6061`.
///
/// A job and the material library spell a material differently — the job says `aluminum_6061`,
/// `brass`, `hardwood`, the library says `Aluminum`, `Brass`, `Oak` — so a body with no material
/// of its own is weighed by its job's blank through this table rather than by an exact name
/// match. Matching is on whole underscore-separated words, so `6061` (or `aluminum_7075`)
/// names aluminium while a word that merely contains those letters does not.
///
/// Only a family the library has a density for is mapped, and only where its figure is the
/// family's. `plywood` maps to `Birch Plywood`, the library's sourced birch-panel density.
/// `pvc_foam` and `acrylic` stay unmapped: PVC foam's density is a property of its grade —
/// Diab's Divinycell H data sheet (rev. 26) lists nominal densities from 48 kg/m³ (H45) to
/// 250 kg/m³ (H250), with H60 alone spanning 48–67 kg/m³ — so a job that says only `pvc_foam`
/// names no single figure within a factor of five, and a "representative" number would be a
/// guess presented as a measurement, which is exactly what the default placeholder's silent use
/// did. A material becomes weighable here when it carries a figure with a source, never before.
pub fn stock_material(name: &str) -> Option<&'static str> {
    let slug: String =
        name.trim().to_ascii_lowercase().chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
    let has = |word: &str| slug.split('_').any(|part| part == word);
    let material = if slug.contains("stainless") {
        "Stainless Steel"
    } else if has("aluminum") || has("aluminium") || has("6061") || has("7075") || has("2024") {
        "Aluminum"
    } else if has("brass") {
        "Brass"
    } else if has("copper") {
        "Copper"
    } else if has("titanium") {
        "Titanium"
    } else if slug.contains("cast_iron") {
        "Cast Iron"
    } else if has("steel") {
        "Steel"
    } else if has("abs") {
        "ABS Plastic"
    } else if has("pla") {
        "PLA"
    } else if has("nylon") || has("pa12") || has("pa6") || has("pa66") {
        "Nylon"
    } else if has("polycarbonate") || has("pc") {
        "Polycarbonate"
    } else if has("glass") {
        "Glass"
    } else if has("oak") {
        "Oak"
    } else if has("plywood") {
        "Birch Plywood"
    } else if has("softwood") || has("pine") {
        "Softwood (Pine)"
    } else {
        return None;
    };
    Some(material)
}

/// How a physical material looks (sRGB); the default material has no colour of its own.
pub fn material_color(name: &str) -> Option<[u8; 3]> {
    Some(match name {
        "Steel" => [158, 164, 172],
        "Stainless Steel" => [186, 191, 198],
        "Aluminum" => [204, 208, 214],
        "Brass" => [208, 172, 88],
        "Copper" => [204, 122, 80],
        "Titanium" => [150, 148, 158],
        "Cast Iron" => [104, 104, 110],
        "ABS Plastic" => [222, 222, 216],
        "PLA" => [110, 160, 222],
        "Nylon" => [236, 230, 214],
        "Polycarbonate" => [196, 216, 232],
        "Oak" => [190, 146, 92],
        "Birch Plywood" => [212, 182, 138],
        "Softwood (Pine)" => [214, 184, 134],
        "Glass" => [170, 208, 218],
        _ => return None,
    })
}
