//! `LevelDuration`: one RF pulse as a (level, duration) pair — KAT's decoder
//! input. On the Cardputer-ADV these come straight from the CC1101 (GDO0 edge
//! timings captured by the ESP32 RMT peripheral), not from an IQ demodulator, so
//! only the type itself is kept here; KAT's `Demodulator`/DSP stay in the host.

/// A signal level held for a duration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LevelDuration {
    /// Signal level (true = high, false = low).
    pub level: bool,
    /// Duration in microseconds.
    pub duration_us: u32,
}

impl LevelDuration {
    pub fn new(level: bool, duration_us: u32) -> Self {
        Self { level, duration_us }
    }
}
