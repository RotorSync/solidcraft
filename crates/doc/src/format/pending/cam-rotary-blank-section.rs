//! A 4th-axis blank's **cross-section and its centre**: a bar that is not a cylinder or a square,
//! and a blank that is not hung on the axis.
//!
//! `CamStock.shape` gains `rect`, whose `size` is `[length, width, height]` — a 50 × 20 bar is
//! `[60, 50, 20]` where it used to have to be declared `[60, 50, 50]` (a lie the planner cut 15 mm
//! of air into) or `[60, 20, 20]` (a blank the part does not fit). `CamRotary` gains `centre`, the
//! section's centre from the rotary axis in mm along Y and Z: a bar clamped off-centre in a 4-jaw
//! chuck is the normal case, and until now there was nowhere to say so.
//!
//! A design written before this change opens with `shape: "cylinder"` or `"square"` and no
//! `centre`, which is exactly the blank it always meant, so no step is needed: nothing is
//! rewritten and every stored program is the program it was. `centre` is omitted again when it is
//! `[0, 0]`, and `shape` when the blank is a box, so a flat job's JSON is byte-identical. A design
//! written by this build and opened by the last release is refused by that release's newer-format
//! check like any other pending change; nothing has shipped, so no released reader has to
//! understand it yet.