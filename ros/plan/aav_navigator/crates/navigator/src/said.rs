//! A line said once, then counted: a repeat within [`EVERY`] s is said with its count the
//! next time it comes after that (20 Dec: "IsPathValid: the kept path is blocked" came
//! dozens of times a second while the car waited behind a car).

/// s between two sayings of the same line.
pub const EVERY: f64 = 10.0;

/// One line's sayings.
#[derive(Debug, Clone, Default)]
pub struct Repeats {
    /// When it was last said, and how often it came since.
    last: Option<(f64, u32)>,
}

impl Repeats {
    /// It came again at `now` (s): `Some(n)` to say it now, n the times it came since it
    /// was last said (1: the first, or the first after a quiet [`EVERY`] s); `None`: count it.
    pub fn came(&mut self, now: f64) -> Option<u32> {
        match &mut self.last {
            Some((said, count)) if now - *said < EVERY => {
                *count += 1;
                None
            }
            Some((said, count)) => {
                let n = *count + 1;
                *said = now;
                *count = 0;
                Some(n)
            }
            None => {
                self.last = Some((now, 0));
                Some(1)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn said_once_then_with_a_count_every_ten_seconds() {
        let mut r = Repeats::default();
        assert_eq!(r.came(0.0), Some(1));
        let quiet: Vec<_> = (1..50).map(|k| r.came(f64::from(k) * 0.1)).collect();
        assert!(quiet.iter().all(Option::is_none), "{quiet:?}");
        // The 49 counted, and this one.
        assert_eq!(r.came(10.5), Some(50));
        assert_eq!(
            r.came(30.0),
            Some(1),
            "after a quiet spell: the first again"
        );
    }
}
