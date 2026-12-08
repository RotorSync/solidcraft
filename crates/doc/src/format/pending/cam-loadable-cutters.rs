//! A CAM job can say **which cutters the machine may be loaded with**: `CamSetup` gains
//! `loadable: Vec<String>`, the library ids the operator keeps in his drawer.
//!
//! It is the permit `cam.plan`'s `auto_load` reads. The rack (`tools`) is what the ATC really
//! carries; the library is a catalogue of cutters that *exist*, which is not the same thing.
//! Naming a library cutter outside both and calling it a "loading" asked the operator to accept an
//! `M6` to a pocket holding nothing — on the board bracket the plan offered a phantom Makera Ø1.6
//! drill in slot 4 of a four-tool rack that has never carried it (t_5bcc74fd).
//!
//! An empty list is the default and it serialises nothing, so a design that never says it is
//! written byte for byte as it was, and an older design opens with no drawer — its plans propose
//! no cutter at all, which is the mounted-rack planner. A design written by this build and opened
//! by the last release is refused by that release's newer-format check like any other pending
//! change.
