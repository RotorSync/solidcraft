//! Error type shared by the crate.

use std::fmt;
use std::path::PathBuf;

/// Everything that can go wrong. No variant wraps an opaque `Box<dyn Error>`: the
/// caller (the CLI) has to be able to say which part of the input was wrong.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// A file could not be read or written.
    Io { path: PathBuf, message: String },
    /// The DXF could not be parsed.
    Dxf(String),
    /// A job configuration document was invalid.
    Config(String),
    /// Geometry that cannot be cut the way it was asked for.
    Geometry(String),
    /// The generated path violated one of this crate's own invariants. Always a bug
    /// in the planner, never in the input.
    Invariant(String),
    /// Polygon offsetting failed.
    Offset(String),
    /// Serialisation failure.
    Json(String),
    /// A feature of the input that this phase does not implement.
    Unsupported(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Io { path, message } => write!(f, "{}: {message}", path.display()),
            Error::Dxf(m) => write!(f, "DXF: {m}"),
            Error::Config(m) => write!(f, "job configuration: {m}"),
            Error::Geometry(m) => write!(f, "geometry: {m}"),
            Error::Invariant(m) => write!(f, "internal invariant violated: {m}"),
            Error::Offset(m) => write!(f, "polygon offset failed: {m}"),
            Error::Json(m) => write!(f, "JSON: {m}"),
            Error::Unsupported(m) => write!(f, "unsupported: {m}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<serde_json::Error> for Error {
    fn from(e: serde_json::Error) -> Self {
        Error::Json(e.to_string())
    }
}

impl Error {
    pub fn io(path: impl Into<PathBuf>, e: &std::io::Error) -> Self {
        Error::Io {
            path: path.into(),
            message: e.to_string(),
        }
    }

    pub fn io_msg(path: impl Into<PathBuf>, message: impl Into<String>) -> Self {
        Error::Io {
            path: path.into(),
            message: message.into(),
        }
    }

    pub fn config(message: impl Into<String>) -> Self {
        Error::Config(message.into())
    }

    pub fn dxf(message: impl Into<String>) -> Self {
        Error::Dxf(message.into())
    }

    pub fn offset(message: impl Into<String>) -> Self {
        Error::Offset(message.into())
    }

    pub fn json(message: impl Into<String>) -> Self {
        Error::Json(message.into())
    }

    pub fn geometry(message: impl Into<String>) -> Self {
        Error::Geometry(message.into())
    }

    pub fn invariant(message: impl Into<String>) -> Self {
        Error::Invariant(message.into())
    }

    pub fn unsupported(message: impl Into<String>) -> Self {
        Error::Unsupported(message.into())
    }
}

/// `Result` with this crate's error.
pub type Result<T> = std::result::Result<T, Error>;