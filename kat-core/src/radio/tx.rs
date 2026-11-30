//! TX helpers the decoders reference. KAT's full transmit path (modulator, FSK
//! loopback DSP) is host-only; the firmware drives the CC1101 directly, so only
//! the air-time limit constant is kept here.

/// Longest transmission KAT will build/send (µs); KAT `radio::tx::MAX_TX_AIR_US`.
pub const MAX_TX_AIR_US: u64 = 60_000_000;
