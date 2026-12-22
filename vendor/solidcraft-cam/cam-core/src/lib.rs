//! cam-core: 2.5D CAM for solidcraft-cam.
//!
//! The crate turns closed 2D contours (from DXF) into the machine-independent
//! `toolpath.json` document defined in `docs/BRIEF.md`. It knows nothing about any
//! particular machine's G-code dialect: the `post` crate consumes this output.
//!
//! ## Frame
//!
//! Every position in this crate is in the **stock frame**, the same one the contract
//! uses: X/Y centred on the stock (`stock.origin = "top_center"`), Z = 0 at the top
//! surface of the stock: **Z is negative into the material**. `safe_z` and `retract_z`
//! are therefore positive clearance heights.
//!
//! ## Compensation
//!
//! Tool radius compensation is computed here, never left to `G41`/`G42`: every path this
//! crate emits is the *centre line* of the cutter, offset from the part boundary by the
//! tool radius (plus any finishing stock).

#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::panic
    )
)]

pub mod calibration;
pub mod contour;
pub mod direction;
pub mod dxf;
pub mod emit;
pub mod entry;
pub mod error;
pub mod estimate;
pub mod geom;
pub mod job;
pub mod model;
pub mod ops;
pub mod order;
pub mod post;
pub mod region;
pub mod select;
pub mod surface;
pub mod tool;
pub mod util;

pub use error::Error;
pub use geom::{Bounds, Contour, P2, P3};
pub use model::Toolpath;
pub use region::Region;
pub use tool::{Settings, Tool, ToolType};

/// Convenience: the `toolpath.json` contract version this crate emits.
pub const SCHEMA: &str = "solidcraft-cam/toolpath/1";