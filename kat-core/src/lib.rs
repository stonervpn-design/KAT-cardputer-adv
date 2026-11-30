//! kat-core — KAT's decoder / keystore core, `no_std` + `alloc`, for the
//! Cardputer-ADV (ESP32-S3) port of KAT (KaraZajac/KAT, BSD-3-Clause).
//!
//! The decode path is a faithful lift of KAT's own Rust sources: every
//! `ProtocolDecoder` consumes `(level, duration_us)` pulse pairs — exactly what
//! a CC1101 async-OOK capture yields — so no IQ/DSP runs on-device. All of KAT's
//! `std`-bound periphery (ratatui UI, libhackrf/rtl-sdr radios, wgpu, serde) is
//! left in the firmware crate (`kat-adv`); here we keep only `core` + `alloc`.
//!
//! The in-file `#[cfg(test)]` modules carried over from KAT reference host-only
//! helpers (`crate::export`, `crate::capture`, test vectors) and are excluded
//! from the bare-metal build; validate with `cargo build`, not `cargo test`.

#![no_std]
#![allow(dead_code)]
#![allow(clippy::all)]

extern crate alloc;

/// `alloc` items the lifted KAT sources expect from the `std` prelude.
pub(crate) mod prelude {
    pub use alloc::borrow::ToOwned;
    pub use alloc::boxed::Box;
    pub use alloc::format;
    pub use alloc::string::{String, ToString};
    pub use alloc::vec;
    pub use alloc::vec::Vec;
}

/// ProtoPirate's `DURATION_DIFF`: |actual − expected|. `#[macro_export]` so the
/// decoders keep their original `use crate::duration_diff;`.
#[macro_export]
macro_rules! duration_diff {
    ($actual:expr, $expected:expr) => {
        if $actual > $expected {
            $actual - $expected
        } else {
            $expected - $actual
        }
    };
}

pub mod sync;
pub mod capture;
pub mod keystore;
pub mod protocols;
pub mod radio;

/// Pluralizing suffix ("" for 1, else "s"), KAT's `main::plural`.
pub fn plural(n: usize) -> &'static str {
    if n == 1 {
        ""
    } else {
        "s"
    }
}

// No-op logging macros: KAT logs via `tracing`; the firmware core drops it.
#[macro_export] macro_rules! info  { ($($t:tt)*) => {{}} }
#[macro_export] macro_rules! error { ($($t:tt)*) => {{}} }
#[macro_export] macro_rules! warn  { ($($t:tt)*) => {{}} }
#[macro_export] macro_rules! debug { ($($t:tt)*) => {{}} }
#[macro_export] macro_rules! trace { ($($t:tt)*) => {{}} }
