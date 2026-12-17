//! New tools may record auto_rates when all cutting rates were derived.
//! New pocket proposals can retain thermal_cut (rpm, feed, plunge) separately from typed overrides.
//! Missing fields leave older speeds and feeds unchanged. Defaults are omitted.
//! The last release warns on a newer format and preserves unknown fields on save.
