//! Lean stub of the Continental KR5V2X rtl_433 port (receive-only, needs the
//! rtl_433 slicer; excluded from the firmware). Only the cross-check Honda V10
//! calls is kept, as a no-op (no Continental frame is ever claimed here).
#[allow(unused_imports)]
use crate::prelude::*;
use super::DecodedSignal;

/// KAT `continental_kr5v2x::frame_in_half_bits`: stubbed to None on-device.
pub(super) fn frame_in_half_bits(_hb: &[u8]) -> Option<DecodedSignal> {
    None
}
