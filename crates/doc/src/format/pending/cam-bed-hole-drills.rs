//! A CAM drill's **bed holes**: the tapped holes of the machine's plate an operation cuts, picked
//! on the table render.
//!
//! `CamOperation` gains `bed_holes: [CamBedHole]` — each one a hole's id on the plate (`P3`) and,
//! when the hole's floor is not the operation's own, a `depth`. Only the id is saved: the position
//! is read from the machine profile when the operation is planned, so a plate measured again moves
//! the drill with it.
//!
//! An older design opens with no `bed_holes` at all, which is the same operation it always was: a
//! drill of the face's own holes, selected by `hole_diameter`. It plans and posts byte-for-byte what
//! it posted before, and nothing is added to its program. A design written by this build and opened
//! by the last release is refused by that release's newer-format check like any other pending
//! change; nothing has shipped, so no released reader has to understand it yet.