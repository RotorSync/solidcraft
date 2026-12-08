//! A CAM operation's **hand-authored path**: the line a `trace` follows, how the cutter enters it,
//! the lead that takes it onto the wall, and the literal blocks the operator typed.
//!
//! `CamOperation` gains `path: [CamPathPiece]` (straight and circular pieces in the job's stock
//! frame), `entry` (`helix`, `ramp` or `plunge`; empty is the planner's own choice), `lead_in` and
//! `lead_out` (`arc` or `line`, with a size and a side), `overlap` (how far past the seam a closed
//! path keeps cutting), `ramp_angle`, and `blocks` (literal G-code spliced at the start or the end
//! of the operation).
//!
//! This is the change that lets an operation follow a line the operator drew rather than the
//! boundary of an area: a slot's centreline, an arc from a sketch, the edge of a body. Nothing is
//! recomputed from the model when the design is reopened — the pieces are the geometry that was
//! asked for — so a trace cuts where it was drawn even if the sketch it came from is edited.
//!
//! An older design opens with an empty `path`, no entry word, no leads, no blocks and an overlap of
//! zero: every operation cuts the area it always cut, enters the way it always entered, and posts
//! byte-for-byte the program it posted before — the pinned E13g and end_cap_r7 programs among them.
//! A design written by this build and opened by the last release is refused by that release's
//! newer-format check like any other pending change; nothing has shipped, so no released reader has
//! to understand it yet.