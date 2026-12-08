//! A CAM setup can record **the leftover material its operator has accepted**, each place with the
//! reason: `CamSetup` gains `accepted: Vec<CamAccepted>` — the kind of finding, the operation, the
//! place, the depth that stood there and the operator's own sentence.
//!
//! The export gate stops refusing a program for findings somebody has already considered. Before
//! this field there was no record of that decision anywhere but the file a forced post wrote, so a
//! job whose leftovers were known and deliberate had to be forced on every post — and a check that
//! is defeated every time is a check nobody reads, which is how the one refusal that mattered gets
//! clicked through.
//!
//! An older design opens with `accepted` absent and every failure still stops its post: nothing is
//! acknowledged, so the gate behaves exactly as it did. A design written by this build and opened
//! by the last release is refused by that release's newer-format check like any other pending
//! change; nothing has shipped, so no released reader has to understand it yet.
