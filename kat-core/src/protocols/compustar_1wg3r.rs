//! Lean stub of the Compustar 1WG3R rtl_433 port (receive-only; excluded from the
//! firmware). Only the cross-check Scher-Khan calls is kept, as a no-op.
#[allow(unused_imports)]
use crate::prelude::*;

/// KAT `compustar_1wg3r::is_valid_frame`: stubbed to false on-device.
pub(super) fn is_valid_frame(_frame: u64) -> bool {
    false
}
