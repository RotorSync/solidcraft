//! A CAM job's **probing routine**: what the wireless probe finds before the first cut.
//!
//! `CamSetup` gains `probe: CamProbe` — *what to find* (a corner's two faces, a face's Z, a bore's
//! or boss's centre, the 4th axis's centreline) plus the numbers that bound the search: the probing
//! feed, the maximum travel of one hit, the stand-off, the retract, the probe tip's diameter and the
//! rack position the probe lives at (T0). The routine is written into the program at the head of the
//! file, and its last line sets the zero with `G10 L2`, so the cutting moves after it are in the
//! frame the machine just measured instead of a number typed into the controller.
//!
//! An older design opens with no `probe` at all, which means no routine: the job is zeroed by hand
//! and posts byte-for-byte the program it posted before — the pinned E13g program among them. A
//! design written by this build and opened by the last release is refused by that release's
//! newer-format check like any other pending change; nothing has shipped, so no released reader has
//! to understand it yet.