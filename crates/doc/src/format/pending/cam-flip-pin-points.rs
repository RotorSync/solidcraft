//! A flip's registration can be **positions the operator defines**, not only holes of the plate:
//! `SetupPlacement.pins` becomes `SetupPins`, read from `["Q3", "C9"]` (unchanged) or from
//! `[{"x": 98, "y": 76}, {"x": 262, "y": 164}]` in the plate's frame.
//!
//! A part that nearly fills its blank has no annulus inside the blank for a plate dowel, so the
//! six holes of a Carvera's plate hold none of its 160 mm blanks: the operator drills his own two
//! holes into a carrier, a sub-plate or a spoilboard, screws that to the plate, and registers the
//! flip on those. Once the two points are known the flip is the same reflection about the line
//! through them that a pair of plate holes gives, so both sides still post from one machine frame.
//!
//! An older design names its pins by id and loads exactly as it did — `SetupPins::Plate` is the
//! spelling it already has, and a placement with no pins still saves no field at all. A design
//! written with defined positions is refused by the last release's newer-format check like any
//! other pending change: its reader expects a string where the file now holds an object.
