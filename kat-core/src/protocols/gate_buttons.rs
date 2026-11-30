//! Lean gate/garage button labels for the firmware: just the hex fallback label
//! KAT's `gate_buttons::hex_label` provides. KAT's OnceLock-cached full table is
//! dropped (native labels come from `native_button_name`, empty in the lean core).
#[allow(unused_imports)]
use crate::prelude::*;

/// `Btn:%X` style hex label for a button code (KAT `gate_buttons::hex_label`).
pub fn hex_label(code: u8) -> &'static str {
    const NAMES: [&str; 16] = [
        "Btn 0", "Btn 1", "Btn 2", "Btn 3", "Btn 4", "Btn 5", "Btn 6", "Btn 7",
        "Btn 8", "Btn 9", "Btn A", "Btn B", "Btn C", "Btn D", "Btn E", "Btn F",
    ];
    NAMES.get(code as usize).copied().unwrap_or("Other")
}
