//! A CAM job's rack can say a cutter is **hand-loaded**: fitted by hand, not in the ATC.
//!
//! `CamTool` gains `hand_loaded: bool`. True, the post writes the change block for that cutter
//! without the fetch — `M5`, the dwell, a comment saying no length is measured, `M3 S…` — so the
//! program contains no `M6 T<n>` for it and the machine never parks or measures on its behalf.
//! False, which is what an absent field reads as, is a cutter in a pocket and posts exactly the
//! program it posted before: the field is skipped when it is false, so a design that never says it
//! is written byte for byte as it was.
//!
//! An older design opens with the field absent and plans its rack as ATC tools, which is what it
//! was made with. A design written by this build and opened by the last release is refused by that
//! release's newer-format check like any other pending change; nothing has shipped, so no released
//! reader has to understand it yet.
