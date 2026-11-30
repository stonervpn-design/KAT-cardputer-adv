//! Minimal capture types the decoders' metadata and the presets reference.
//! KAT's full capture/analysis/DSP pipeline is host-only; on the Cardputer-ADV
//! the firmware feeds the decoders CC1101 pulse timings directly, so only the
//! modulation enums are kept here (KAT's `info` aliases these as `Coding`/`Rf`).

/// Line coding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModulationType {
    Unknown,
    Pwm,
    Manchester,
    DifferentialManchester,
    /// Non-return-to-zero: one level per bit period.
    Nrz,
    /// Miller (delay modulation).
    Miller,
}

/// RF modulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(clippy::upper_case_acronyms)]
pub enum RfModulation {
    AM,
    FM,
    /// Used with both AM and FM.
    Both,
    Unknown,
}
