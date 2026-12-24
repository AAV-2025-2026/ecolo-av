//! A small seeded generator: SplitMix64 for the bits, Box and Muller for a normal.
//!
//! `gen_vectors.py` has the same few lines in Python, so a test stream is made the same
//! on both sides from its seed: the shared vectors hold the Python's answers, not samples.

/// SplitMix64 (Steele, Lea and Flood, 2014): 64 bits a call from a counter.
#[derive(Debug, Clone)]
pub struct Gauss {
    state: u64,
}

impl Gauss {
    /// Seeded.
    #[must_use]
    pub fn new(seed: u64) -> Self {
        Gauss { state: seed }
    }

    /// The next 64 bits.
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1): the top 53 bits.
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }

    /// A standard normal: one Box-Muller draw from two uniforms.
    pub fn normal(&mut self) -> f64 {
        let u1 = 1.0 - self.uniform();
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }

    /// `n` standard normals.
    pub fn normals(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.normal()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_numbers_are_splitmix64s() {
        // SplitMix64 from 0: its published first output.
        assert_eq!(Gauss::new(0).next_u64(), 0xE220_A839_7B1D_CDAF);
    }

    #[test]
    fn normals_have_mean_0_and_spread_1() {
        let x = Gauss::new(7).normals(200_000);
        let mean = x.iter().sum::<f64>() / x.len() as f64;
        let var = x.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / x.len() as f64;
        assert!(
            mean.abs() < 0.01 && (var - 1.0).abs() < 0.01,
            "{mean} {var}"
        );
    }
}
