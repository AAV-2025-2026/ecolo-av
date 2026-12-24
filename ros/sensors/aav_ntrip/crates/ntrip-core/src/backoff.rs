//! How long to wait before trying the caster again: doubling from `min` up to `max`, and
//! back to `min` once a connection has streamed for a while.

use std::time::Duration;

/// The wait before each try.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Backoff {
    min: Duration,
    max: Duration,
    next: Duration,
}

impl Backoff {
    /// Starts at `min`; never longer than `max` (`max` below `min` is taken as `min`).
    pub fn new(min: Duration, max: Duration) -> Self {
        Self {
            min,
            max: max.max(min),
            next: min,
        }
    }

    /// The wait before the next try; the one after it is twice as long, up to `max`.
    pub fn next_wait(&mut self) -> Duration {
        let wait = self.next;
        self.next = (self.next * 2).min(self.max);
        wait
    }

    /// The longest wait at once: for a refusal that won't fix itself (a wrong login or
    /// mountpoint), so the caster isn't hammered.
    pub fn give_up_wait(&mut self) -> Duration {
        self.next = self.max;
        self.max
    }

    /// A good connection: the next wait is `min` again.
    pub fn reset(&mut self) {
        self.next = self.min;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn doubles_to_the_cap_and_resets() {
        let s = Duration::from_secs;
        let mut b = Backoff::new(s(1), s(30));
        let waits: Vec<u64> = (0..7).map(|_| b.next_wait().as_secs()).collect();
        assert_eq!(waits, [1, 2, 4, 8, 16, 30, 30]);
        b.reset();
        assert_eq!(b.next_wait(), s(1));
        assert_eq!(b.give_up_wait(), s(30));
        assert_eq!(b.next_wait(), s(30));
        assert_eq!(Backoff::new(s(5), s(1)).give_up_wait(), s(5));
    }
}
