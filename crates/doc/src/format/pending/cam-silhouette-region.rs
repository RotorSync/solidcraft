//! A CAM operation's region can be **the part's own release ring**: `CamRegion` gains
//! `silhouette: bool`.
//!
//! A release cut has to follow the part's silhouette whenever the machined face's outer loop lies
//! inside the part — a face that is a boss or a pad makes loop 1 that boss's edge, and a contour
//! round it passes through the part. The ring is traced from the same height-field cells
//! `cam.verify` judges a program against, so no loop ordinal names it, and it is several hundred
//! points long, so it is not saved as a polygon either: the document carries the word, and the
//! ring is traced again from the design every time the job is planned.
//!
//! An older design opens with `silhouette` absent and every operation cuts exactly the region it
//! cut before — the loops it named, the polygon it drew, the sketch it was defined from or the
//! whole face — and posts byte-for-byte the program it posted. A design written by this build and
//! opened by the last release is refused by that release's newer-format check like any other
//! pending change; nothing has shipped, so no released reader has to understand it yet.
