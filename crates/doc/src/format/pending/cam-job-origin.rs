//! A CAM job's **work origin**: which point of the part the machine calls X0 Y0 Z0.
//!
//! `CamSetup` gains `origin: CamOrigin` — the *pick* the operator made (a blank corner, a face's
//! centre, a hole's axis of the part or of the machine's bed, an edge's midpoint, or a feature
//! already cut), not the resolved point. The point is resolved against the model on every plan, so
//! the same pick re-zeroes a second setup to the same physical feature after a flip.
//!
//! An older design opens with no `origin` at all, which is the zero every job had before one could
//! be picked: the blank's front-left corner at its top face. It plans and posts byte-for-byte what
//! it posted before, and its G-code carries no extra header line. A design written by this build
//! and opened by the last release is refused by that release's newer-format check like any other
//! pending change; nothing has shipped, so no released reader has to understand it yet.
//!
//! Each setup of a two-sided job then carries `placement.zero_corner` — the corner of the block it
//! is registered on, in the same four words the sheet prints and the program's header states. Left
//! empty it inherits the job's origin carried through this setup's fold, which is the corner the
//! operator can reach after turning the blank over, and what every two-sided job before a per-side
//! zero meant. Set, it moves the program: `CamJob::setup_zero` (engine, `cmd::cam`) is the one
//! resolution the post, the header, the sheet and the flip plan all read.