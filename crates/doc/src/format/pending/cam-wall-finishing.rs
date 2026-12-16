//! CAM operations can request concave corner feeds, straight-wall seams and checked finish leads.
//! The optional power_feed records a planner limit separately from an operator pin.
//! Absent flags default to false and absent provenance preserves legacy feed pins.
//! Defaults are omitted on save. Legacy contours without leads or new flags keep their motion.
//! Explicit contour lead arcs now use 0.005 mm chord error instead of fixed 0.4 mm sampling.
//! Lead-outs follow the actual overlap exit, and leads crossing holding tabs are refused.
//! The last release warns on a newer format and preserves unknown fields on save.
