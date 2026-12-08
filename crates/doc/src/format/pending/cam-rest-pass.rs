//! A CAM operation can be a **rest pass**: `CamOperation` gains `reference_tool: Option<i64>`,
//! `rest_source: String` and `ignore_below: Option<f64>`.
//!
//! These three are what makes a rest pass a decision rather than a cut: which cutter's work it
//! finishes, where the leftover is read from (the operation before it, or the in-process stock), and
//! the threshold below which leftover is deliberately left alone.
//!
//! The region itself is **not** stored: it is derived from the stock the operations ahead of the pass
//! leave — each of their real toolpaths swept by their own cutter — so a reorder, a re-depth or a
//! retool re-derives the corners instead of cutting yesterday's.
//!
//! Every design that never rest-machines serialises exactly as it did before these fields existed:
//! `reference_tool` and `ignore_below` are absent and `rest_source` is empty. A design written by
//! this build and opened by the last release is refused by that release's newer-format check like
//! any other pending change; nothing has shipped, so no released reader has to understand it yet.