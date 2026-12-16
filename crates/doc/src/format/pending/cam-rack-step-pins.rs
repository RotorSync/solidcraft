//! Optional step_pins records the stepover and stepdown explicitly supplied per cutter.
//! Missing pins preserve legacy resolved rack numbers. Existing operations keep their motion.
//! The last release warns about the newer format and preserves unknown fields on save.
