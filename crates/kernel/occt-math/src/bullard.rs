// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! math_BullardGenerator (TKMath/math/math_BullardGenerator.hxx).

/// math_BullardGenerator (xorshift-like 32-bit generator).
#[derive(Clone, Debug)]
pub struct BullardGenerator {
    hi: u32,
    lo: u32,
}

impl Default for BullardGenerator {
    fn default() -> Self {
        Self::new(1)
    }
}

impl BullardGenerator {
    pub fn new(seed: u32) -> Self {
        BullardGenerator { hi: seed, lo: seed ^ 0x4961_6E42 }
    }
    pub fn next_int(&mut self) -> u32 {
        self.hi = (self.hi >> 2).wrapping_add(self.hi << 2);
        self.hi = self.hi.wrapping_add(self.lo);
        self.lo = self.lo.wrapping_add(self.hi);
        self.hi
    }
    pub fn next_real(&mut self) -> f64 {
        self.next_int() as f64 / 0xFFFF_FFFFu32 as f64
    }
}
