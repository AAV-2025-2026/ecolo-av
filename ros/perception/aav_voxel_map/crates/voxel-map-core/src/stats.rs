//! One voxel's sums, and how they move to its parent.

use crate::Vec3;

/// A hit's log-odds: ln(0.7 / 0.3), OctoMap's `prob_hit` 0.7.
pub const HIT_LOG_ODDS: f64 = 0.847_297_860_387_203_9;
/// A miss's log-odds: ln(0.4 / 0.6), OctoMap's `prob_miss` 0.4.
pub const MISS_LOG_ODDS: f64 = -0.405_465_108_108_164_4;
/// OctoMap's clamp, below: 0.12 as a probability.
pub const LOG_ODDS_MIN: f64 = -2.0;
/// OctoMap's clamp, above: 0.97.
pub const LOG_ODDS_MAX: f64 = 3.5;

/// A voxel's sums. Every field adds (or takes the min or max), so a parent is exact from
/// its children: [`Stats::shifted`] moves the sums from a child's centre to the parent's.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stats {
    /// Points.
    pub n: u32,
    /// Σ (p − c), c the voxel's centre (m).
    pub s: Vec3,
    /// Σ (p − c)(p − c)ᵀ, its upper triangle: xx, xy, xz, yy, yz, zz (m²).
    pub ss: [f64; 6],
    /// Clouds that put a point here (saturating).
    pub hits: u32,
    /// Rays that passed through (saturating).
    pub misses: u32,
    /// m: the lowest point's z, in the map's frame.
    pub z_min: f64,
    /// m: the highest point's z.
    pub z_max: f64,
    /// ms since the map began: the last cloud that hit it.
    pub last_seen: u64,
}

impl Default for Stats {
    fn default() -> Self {
        Stats {
            n: 0,
            s: [0.0; 3],
            ss: [0.0; 6],
            hits: 0,
            misses: 0,
            z_min: f64::INFINITY,
            z_max: f64::NEG_INFINITY,
            last_seen: 0,
        }
    }
}

impl Stats {
    /// Add one point `p`, the voxel's centre `c`.
    pub fn add_point(&mut self, p: Vec3, c: Vec3) {
        let d = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
        self.n = self.n.saturating_add(1);
        for (s, v) in self.s.iter_mut().zip(d) {
            *s += v;
        }
        for (slot, value) in self.ss.iter_mut().zip(outer(d, d)) {
            *slot += value;
        }
        self.z_min = self.z_min.min(p[2]);
        self.z_max = self.z_max.max(p[2]);
    }

    /// The same sums about a centre `d` away: from c to c' = c − d (the parallel-axis rule).
    ///
    /// ```text
    /// s'  = s + n·d          ss' = ss + d·sᵀ + s·dᵀ + n·d·dᵀ
    /// ```
    #[must_use]
    pub fn shifted(&self, d: Vec3) -> Stats {
        let n = f64::from(self.n);
        let s = [
            self.s[0] + n * d[0],
            self.s[1] + n * d[1],
            self.s[2] + n * d[2],
        ];
        let (ds, sd, dd) = (outer(d, self.s), outer(self.s, d), outer(d, d));
        let mut ss = self.ss;
        for (k, slot) in ss.iter_mut().enumerate() {
            *slot += ds[k] + sd[k] + n * dd[k];
        }
        Stats { s, ss, ..*self }
    }

    /// Add `other`'s sums (about the same centre) to these.
    pub fn merge(&mut self, other: &Stats) {
        self.n = self.n.saturating_add(other.n);
        for (a, b) in self.s.iter_mut().zip(other.s) {
            *a += b;
        }
        for (a, b) in self.ss.iter_mut().zip(other.ss) {
            *a += b;
        }
        self.hits = self.hits.saturating_add(other.hits);
        self.misses = self.misses.saturating_add(other.misses);
        self.z_min = self.z_min.min(other.z_min);
        self.z_max = self.z_max.max(other.z_max);
        self.last_seen = self.last_seen.max(other.last_seen);
    }

    /// m: the points' mean, the voxel's centre `c`; `None` with no points.
    #[must_use]
    pub fn mean(&self, c: Vec3) -> Option<Vec3> {
        (self.n > 0).then(|| {
            let n = f64::from(self.n);
            [
                c[0] + self.s[0] / n,
                c[1] + self.s[1] / n,
                c[2] + self.s[2] / n,
            ]
        })
    }

    /// m²: the points' sample covariance, divided by n − 1 as `ndt-core`'s cubes
    /// (`ndt-core/src/map.rs`), its upper triangle; `None` under two points.
    #[must_use]
    pub fn covariance(&self) -> Option<[f64; 6]> {
        (self.n > 1).then(|| {
            let n = f64::from(self.n);
            let m = self.s.map(|v| v / n);
            let mm = outer(m, m);
            let mut c = [0.0; 6];
            for (k, slot) in c.iter_mut().enumerate() {
                *slot = (self.ss[k] - n * mm[k]) / (n - 1.0);
            }
            c
        })
    }

    /// OctoMap's log-odds from the counts, clamped: worked out, never stored, so the
    /// counts still add up to the parent's.
    #[must_use]
    pub fn log_odds(&self) -> f64 {
        let raw = f64::from(self.hits) * HIT_LOG_ODDS + f64::from(self.misses) * MISS_LOG_ODDS;
        raw.clamp(LOG_ODDS_MIN, LOG_ODDS_MAX)
    }

    /// Occupied: more for than against (log-odds over 0).
    #[must_use]
    pub fn occupied(&self) -> bool {
        self.log_odds() > 0.0
    }

    /// Keep the counts inside OctoMap's clamp, as a live map at its ring levels must: past
    /// [`LOG_ODDS_MAX`] a hit adds nothing, so about nine misses clear even a voxel hit for
    /// minutes (a person who walked away). Only for voxels filled straight from clouds;
    /// the coarse levels keep true sums.
    pub fn clamp_counts(&mut self) {
        let misses = f64::from(self.misses) * -MISS_LOG_ODDS;
        #[expect(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "a small positive count"
        )]
        let most = ((LOG_ODDS_MAX + misses) / HIT_LOG_ODDS).floor().max(1.0) as u32;
        self.hits = self.hits.min(most);
    }

    /// A ray passed through: one miss, unless the voxel is already as empty as the clamp
    /// lets it be (with `clamp`), so a later hit tells at once.
    pub fn add_miss(&mut self, clamp: bool) {
        if !clamp || self.log_odds() > LOG_ODDS_MIN {
            self.misses = self.misses.saturating_add(1);
        }
    }

    /// Halve every count and sum (the live map's decay): the mean and covariance stay.
    pub fn halve(&mut self) {
        let keep = self.n / 2;
        if self.n > 0 {
            let k = f64::from(keep) / f64::from(self.n);
            self.s = self.s.map(|v| v * k);
            self.ss = self.ss.map(|v| v * k);
        }
        self.n = keep;
        self.hits /= 2;
        self.misses /= 2;
    }
}

/// a·bᵀ's upper triangle: xx, xy, xz, yy, yz, zz. With a = b it is symmetric; with a ≠ b
/// the sum a·bᵀ + b·aᵀ is, which is how [`Stats::shifted`] uses it.
fn outer(a: Vec3, b: Vec3) -> [f64; 6] {
    [
        a[0] * b[0],
        a[0] * b[1],
        a[0] * b[2],
        a[1] * b[1],
        a[1] * b[2],
        a[2] * b[2],
    ]
}
