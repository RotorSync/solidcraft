//! A CAM setup's **run order being the operator's**, and a finishing pass's **place behind its
//! rough**: `CamSetup` gains `order_pinned`, `CamOperation` gains `after`.
//!
//! `cam.toolpath.move` has always let the operator put an operation where he wants it in the
//! program, and nothing recorded that the order was his rather than the planner's — so a plan, or
//! the pass that groups rows one block per cutter to save tool changes, had no way to tell a
//! hand-made order from its own and would have re-sorted his rows without a word. `order_pinned`
//! remembers the decision: set when a row is moved by hand, cleared when the operator asks for the
//! grouped order (`cam.order` with `force: true`, which applies it).
//!
//! `after` is the other half of an order that must not be taken apart: a finishing pass names the
//! rough it was planned from, and the two travel as one unit through any reorder. The allowance the
//! rough leaves standing is 0.15 mm, finer than the cell the stock model is read on, so the safety
//! proof cannot see whether a row slipped between them disturbed it. The pair is carried whole
//! instead, by record.
//!
//! A design written by this build and opened by the last release is refused by that release's
//! newer-format check like any other pending change; nothing has shipped, so no released reader has
//! to understand it yet. An older design opens with `order_pinned: false` — its order is the
//! planner's, which is exactly what a setup that never had a move in it means — and `after` absent,
//! which reads as "this row follows nothing"; both fields are written only when they say something,
//! so a job with no hand move and no finishing pass posts and saves the JSON it always did.