//! A CAM job's **plan skips**: the features `cam.plan` could not cut, saved with the job.
//!
//! `CamSetup` gains `skipped: [CamSkip]` — each entry the feature as an operator points at it
//! (`the Ø3.400 hole at (43.09, 55.85)`), the reason the planner gave, and which setup's program
//! it is a statement about. They are written by `cam.plan.accept`, which is the one command that
//! puts a proposal into the job, so a design reopened tomorrow still says what its program is not:
//! the list used to live only in the reply and in the Toolpaths panel, and closing the design lost
//! every feature the planner had named.
//!
//! An older design opens with no `skipped` at all, which is a job whose plan (or hand-built
//! operations) named nothing it could not cut. It plans, checks and posts byte-for-byte what it
//! did before, and nothing is added to its program. A design written by this build and opened by
//! the last release is refused by that release's newer-format check like any other pending
//! change; nothing has shipped, so no released reader has to understand it yet.