//! A CAM job's **keep-out volumes**: the no-go zones the program must stay out of.
//!
//! `CamSetup` gains `keepouts: [CamKeepOut]` — a list of boxes, cylinders and design bodies, each
//! with the operator's own name (`rear clamp`, `fixture plate`, `chuck`) and the safety margin it
//! is held to. The volumes are saved in the job's own frame (X and Y centred on the blank, Z = 0 at
//! its top), so reopening a design plans the same program it had: the planner retracts the moves
//! that would cross one, the check refuses a program that enters one, the viewport draws it and the
//! setup sheet prints it.
//!
//! An older design opens with no `keepouts` at all, which means no no-go zone: the job only has the
//! part and the bench it stands on, and it posts byte-for-byte the program it posted before — the
//! pinned E13g and end_cap_r7 programs among them. A design written by this build and opened by the
//! last release is refused by that release's newer-format check like any other pending change;
//! nothing has shipped, so no released reader has to understand it yet.