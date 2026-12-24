//! What several tests need.

/// Noise that looks random but is the same every time.
pub(crate) struct Rng(pub(crate) u64);

impl Rng {
    /// Standard normal, as the sum of twelve uniform numbers.
    pub(crate) fn normal(&mut self) -> f64 {
        let mut sum = -6.0;
        for _ in 0..12 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            sum += (self.0 >> 11) as f64 / (1_u64 << 53) as f64;
        }
        sum
    }
}
