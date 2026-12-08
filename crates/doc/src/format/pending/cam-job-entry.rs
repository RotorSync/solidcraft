//! A CAM setup carries **how it wants every operation to get down into the material**:
//! `CamSetup` gains `entry` — `auto`, `helix`, `ramp` or `plunge`, empty meaning `auto`.
//!
//! Until now the preference existed only per operation (`CamOperation.entry`), so an operator who
//! wanted a job bored on a helix had to say it once per hole-pattern row, and a row added later
//! quietly went back to whatever the planner chose. A setup-level word is the job's answer for
//! every row it does not override, and the operation's own word still wins.
//!
//! The field is a *preference* and is documented as one: the planner honours it where the geometry
//! and the cutter allow, refuses it by name on the row where they do not, and — whenever the
//! descent ends in a straight plunge — prints the reason and the tool limit that forced it. An
//! empty field is `auto` and is not serialised, so a design written before this existed opens
//! exactly as it did; a design written by this build is refused by an older release's newer-format
//! check like any pending change.
