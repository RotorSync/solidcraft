//! A CAM operation can name **the cut edges it deburrs**: `CamOperation` gains
//! `edges: Vec<String>`.
//!
//! This is the record half of deburring. The rims themselves are not stored — they are read from
//! the stock the operations ahead of the deburr leave, because the edge a cut creates only exists
//! once that cut has been made — but *which* of them the operator chose is a decision about the
//! part and has to survive a save. An empty list is the default the operation is added with
//! (every reachable rim on the machined face), so a design that never deburrs serialises exactly
//! as it did before this field existed.
//!
//! A design written by this build and opened by the last release is refused by that release's
//! newer-format check like any other pending change; nothing has shipped, so no released reader
//! has to understand it yet.