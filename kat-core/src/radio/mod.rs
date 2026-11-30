//! Radio-facing types shared with the decoders. The decoders need only
//! `LevelDuration` and the preset register images; the live CC1101 driver lives
//! in the firmware crate.

pub mod demodulator;
pub mod preset;

pub mod tx;
pub use demodulator::LevelDuration;
