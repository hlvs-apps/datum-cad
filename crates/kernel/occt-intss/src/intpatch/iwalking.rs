// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! IntPatch_TheIWalking and its IWLine: IntWalk_IWalking instantiated with IntPatch_TheSurfFunction (the port is
//! generic over `IWFunction`; see crate::intwalk::iwalking).

pub use crate::intwalk::iwalking::{CountingFunction, IWFunction, IWLine, IWalking};

/// IntPatch_TheIWalking
pub type TheIWalking = IWalking;
/// IntPatch_TheIWLineOfTheIWalking
pub type TheIWLineOfTheIWalking = IWLine;
