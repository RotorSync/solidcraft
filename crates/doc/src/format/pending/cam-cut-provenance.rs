//! A CAM job records **which cut numbers somebody stated**, at both levels that carry them:
//! `CamOperation` gains `cut_typed: Vec<String>` and `CamSetup` the same, each listing the field
//! names a request gave (`feed`, `plunge`, `rpm`, `stepdown`, `stepover`, `stock_to_leave` on an
//! operation; the four without `rpm` and `stock_to_leave` on a setup).
//!
//! The numbers themselves are unchanged on disk. What the list adds is the difference between a
//! number an operator decided and a number the build derived — from the blank's material preset,
//! or from the engine's defaults — and that difference is what lets a job that learns its material
//! stop planning with the number it was born with. A cutter of the rack that states no numbers of
//! its own runs at the job's, and until now those were a snapshot: an aluminium job's 800/200 for
//! ever, whatever the blank turned out to be.
//!
//! With this, `None` means "follow the material": a rack row that states nothing takes the
//! preset's feed at the speed the job runs (0.032 mm of chip per mm of diameter for PVC, so
//! 1 218 mm/min on a Ø3.175 mm single flute at 12 000 rpm) and the preset's plunge, re-derived
//! every time the job is planned. `cam.toolpath.set {refresh_cut: true}` is the same rule applied
//! to an operation that already carries numbers nobody typed, and it names every number it moved.
//!
//! An older design opens with both lists absent, which reads as "nobody stated any of these" —
//! exactly right for a document written when every number was derived — and plans and posts
//! byte-for-byte as it did until someone asks for a refresh or edits a cutter's material. A design
//! written by this build and opened by the last release is refused by that release's newer-format
//! check like any other pending change; nothing has shipped, so no released reader has to
//! understand it yet.
