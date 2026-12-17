//! Pocket operations can save a raster clearing preference. Older designs
//! omit it and keep offset clearing. New rows also save efficient_links
//! for safe-plane transitions and fast bore pilot returns. Without it,
//! those two behaviours stay unchanged. Peck drills use cleared columns
//! independently of this field. The last release opens a newer design
//! with a warning and preserves fields it cannot read on save.
