//! A CAM operation's region can be a **sketch**: `CamRegion` gains `sketch: Option<u64>`, the
//! feature id of a sketch whose closed profiles the operation follows.
//!
//! This is the change that lets the cutter follow letterforms. A text is sketch geometry
//! (`sketch.text`), an engraving or a V-carve is a cone following loops, and the loops are the
//! sketch's own — resolved against the model every time the job is planned, so editing the text
//! moves the cut instead of leaving yesterday's letters in the program.
//!
//! An older design opens with `sketch` absent and every operation cuts exactly the region it cut
//! before — the loops it named, the polygon it drew, or the whole face — and posts byte-for-byte
//! the program it posted. A design written by this build and opened by the last release is
//! refused by that release's newer-format check like any other pending change; nothing has
//! shipped, so no released reader has to understand it yet.