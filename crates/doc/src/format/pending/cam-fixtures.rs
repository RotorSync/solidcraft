//! A CAM job's **fixtures**: the solids that really stand on the table.
//!
//! `CamSetup` gains `fixtures: [CamKeepOut]` — the vise jaws, the parallels and the clamp straps,
//! declared as the geometry they are: a box, a cylinder, a design body, or a **prism** whose closed
//! profile is extruded along one axis, which is how a jaw's L or a clamp strap's step is drawn. They
//! are saved in the job's own frame (X and Y centred on the blank, Z = 0 at its top), with the
//! operator's own name and the margin each is held to, so reopening a design checks the same bench
//! it checked before: `cam.verify` sweeps the whole tool stack — tip, flutes, shank, collet and
//! holder, as one composite — against every one of them, refuses a program whose tool enters one
//! naming the fixture, the part of the tool and the line of the program, and the setup sheet prints
//! them in the blank's frame beside the keep-outs.
//!
//! A fixture is a separate list from `keepouts` (the other pending change) because the two answer
//! different questions: a keep-out is a volume the planner is told to route around, and a fixture is
//! a solid to be measured. A job that declares none stores no `fixtures` at all — which is every
//! design written before this — and then the check and the post are byte for byte what they were,
//! the pinned E13g and end_cap_r7 programs among them. A design written by this build and opened by
//! the last release is refused by that release's newer-format check like any other pending change;
//! nothing has shipped, so no released reader has to understand it yet.