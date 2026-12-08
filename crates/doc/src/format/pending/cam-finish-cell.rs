//! A CAM operation can state **the cell its surface was read at**: `CamOperation` gains
//! `cell: Option<f64>`, the height-map resolution the three surface-following passes
//! (`waterline`, `parallel`, `pencil`) are planned on.
//!
//! Until now the planner read the part at the check's own default (0.15 mm) and no document could
//! buy a finer one. The cell is the accuracy the operator is buying — the tightest a pass can
//! follow the surface, the number the report's cusp means anything beside — so it belongs in the
//! file with the operation, not in a rebuild's default. `ignore_below` is unchanged on disk; a
//! `pencil` pass now reads the same field as its threshold.
//!
//! An older design opens with `cell` absent and every operation plans exactly as it did — the
//! 0.15 mm cell every surface pass was planned at before the control existed — and posts
//! byte-for-byte the program it posted. A design written by this build and opened by the last
//! release is refused by that release's newer-format check like any other pending change; nothing
//! has shipped, so no released reader has to understand it yet.
