//! The steering rate's lease (the audit's 9 gate 6, 24 Dec): an actuator test lifts ego's
//! `max_steering_rate` for its run and puts it back at the end. A test killed hard (a dropped
//! SSH session, `kill -9`) never puts it back, and every later driver would steer at the
//! test's rate. So a rate above the one ego started with is a lease: it holds while the tests
//! slot (`/drivers/tests/cmd_vel`, 50 Hz while a test runs) is heard, and ends
//! [`LEASE`] s after the slot goes quiet.
//!
//! ```
//! use ego_core::lease::RateLease;
//!
//! let mut lease = RateLease::new(0.6);
//! assert_eq!(lease.check(0.6, 0.0, None), None); // the start rate: nothing to do
//! assert_eq!(lease.check(3.0, 1.0, None), None); // lifted at 1 s
//! assert_eq!(lease.check(3.0, 5.0, Some(4.9)), None); // the test drives
//! assert_eq!(lease.check(3.0, 10.1, Some(4.9)), Some(0.6)); // quiet 5 s: back to 0.6
//! ```

/// How long (s) a lifted rate outlives the tests slot's last message.
pub const LEASE: f64 = 5.0;

/// A lifted steering rate, and since when it is leased.
#[derive(Debug, Clone, PartialEq)]
pub struct RateLease {
    start: f64,
    lifted_at: Option<f64>,
}

impl RateLease {
    /// The rate ego started with (rad/s): never leased.
    #[must_use]
    pub fn new(start: f64) -> Self {
        Self {
            start,
            lifted_at: None,
        }
    }

    /// The rate ego started with.
    #[must_use]
    pub fn start(&self) -> f64 {
        self.start
    }

    /// At `now` s, the rate in force is `rate`; the tests slot was last heard at `tests`
    /// (s, `None`: never). The rate to go back to, once the lease has ended.
    pub fn check(&mut self, rate: f64, now: f64, tests: Option<f64>) -> Option<f64> {
        if rate <= self.start {
            self.lifted_at = None;
            return None;
        }
        let lifted = *self.lifted_at.get_or_insert(now);
        let last = tests.map_or(lifted, |t| t.max(lifted));
        (now - last > LEASE).then(|| {
            self.lifted_at = None;
            self.start
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lower_rate_is_never_leased() {
        let mut lease = RateLease::new(0.6);
        assert_eq!(lease.check(0.3, 100.0, None), None);
        assert_eq!(lease.check(0.6, 200.0, None), None);
    }

    #[test]
    fn a_lifted_rate_with_no_test_ends_after_the_lease() {
        let mut lease = RateLease::new(0.6);
        assert_eq!(lease.check(3.0, 10.0, None), None);
        assert_eq!(lease.check(3.0, 14.9, None), None);
        assert_eq!(lease.check(3.0, 15.1, None), Some(0.6));
    }

    #[test]
    fn a_test_that_drives_keeps_it_and_a_quiet_one_loses_it() {
        let mut lease = RateLease::new(0.6);
        assert_eq!(lease.check(3.0, 0.0, None), None);
        for i in 1..200 {
            let t = f64::from(i) * 0.1;
            assert_eq!(lease.check(3.0, t, Some(t - 0.02)), None);
        }
        assert_eq!(lease.check(3.0, 24.8, Some(19.88)), None);
        assert_eq!(lease.check(3.0, 25.0, Some(19.88)), Some(0.6));
    }

    #[test]
    fn an_old_test_message_doesnt_end_a_new_lift_at_once() {
        let mut lease = RateLease::new(0.6);
        // The slot last heard long ago; the rate lifted now: the lease starts now.
        assert_eq!(lease.check(3.0, 100.0, Some(10.0)), None);
        assert_eq!(lease.check(3.0, 104.0, Some(10.0)), None);
        assert_eq!(lease.check(3.0, 105.5, Some(10.0)), Some(0.6));
    }
}
