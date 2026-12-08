//! A CAM setup's `skipped` list can say **what kind of refusal each entry is**, which face it is
//! about and how much area it leaves standing: `CamSkip` gains `kind`, `face` and `area_mm2`.
//!
//! Before this, an entry carried its words and a depth and nothing a program could read. A face the
//! reader could not interpret was not even that: the planner dropped it without an entry, so a part
//! went to the machine with material standing on it and no line on the page that said so. The kind
//! separates a face that cannot be read from a level the rack cannot enter from a feature the plan
//! has no tool for — three different cures — and the face number is the identity every other CAM
//! command hands out, so an entry can be acted on by name rather than by description.
//!
//! An older design opens with all three absent: `kind` reads as the empty string (an entry written
//! before the vocabulary existed, which is what `feature` also meant then), `face` and `area_mm2` as
//! `None`. Nothing is inferred for old entries, so `cam.job` and the setup sheet print them exactly
//! as they did. A design written by this build and opened by the last release is refused by that
//! release's newer-format check like any other pending change; nothing has shipped, so no released
//! reader has to understand it yet.
