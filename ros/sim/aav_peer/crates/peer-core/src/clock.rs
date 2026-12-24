//! The clock check, both ways (section 2, DQ4). Watching stamps alone only catches a clock
//! that runs **ahead** (a clock behind looks like network delay), so each `PeerInfo` also
//! carries a ping list: the last `PeerInfo` stamp it heard from each other peer, and when
//! (its own clock). From that each pair works out a round trip and an offset, as NTP does:
//!
//! ```text
//!   us   t1 ──PeerInfo──▶            ◀──PeerInfo (ping: t1 heard at t2)── t4
//!   them            t2 (heard)   t3 (sent)
//!   offset = ((t2 - t1) + (t3 - t4)) / 2     their clock minus ours
//!   delay  = (t4 - t1) - (t3 - t2)           the network's round trip
//! ```

use crate::body::Seconds;

/// Warn at 50 ms (15 cm at 3 m/s).
pub const WARN: Seconds = Seconds(0.050);
/// Refuse a peer at 250 ms (75 cm at 3 m/s).
pub const REFUSE: Seconds = Seconds(0.250);

/// One entry of a `PeerInfo`'s ping list: a peer heard, the stamp of its last `PeerInfo`,
/// and when it was heard (the sender's clock).
#[derive(Clone, Debug, PartialEq)]
pub struct Ping {
    pub peer: String,
    pub sent: Seconds,
    pub heard: Seconds,
}

/// A round trip worked out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Offset {
    /// Their clock minus ours.
    pub offset: Seconds,
    /// The network's round trip.
    pub delay: Seconds,
}

/// The NTP sum for one round trip: our `PeerInfo` sent at `t1` (ours), heard by them at
/// `t2` (theirs); theirs sent at `t3` (theirs), heard by us at `t4` (ours).
#[must_use]
pub fn round_trip(t1: Seconds, t2: Seconds, t3: Seconds, t4: Seconds) -> Offset {
    Offset {
        offset: Seconds(((t2.0 - t1.0) + (t3.0 - t4.0)) / 2.0),
        delay: Seconds((t4.0 - t1.0) - (t3.0 - t2.0)),
    }
}

/// How far off a peer's clock is, by the thresholds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ClockVerdict {
    /// No round trip yet: only the one-way check (a stamp ahead of ours) applies.
    Unknown,
    Fine(Seconds),
    /// 50-250 ms: yellow on every screen.
    Warn(Seconds),
    /// Over 250 ms: its bodies refused.
    Refuse(Seconds),
}

impl ClockVerdict {
    /// The verdict for an offset.
    #[must_use]
    pub fn of(offset: Seconds) -> Self {
        let off = offset.0.abs();
        if off > REFUSE.0 {
            Self::Refuse(offset)
        } else if off > WARN.0 {
            Self::Warn(offset)
        } else {
            Self::Fine(offset)
        }
    }

    /// The offset, if known.
    #[must_use]
    pub fn offset(self) -> Option<Seconds> {
        match self {
            Self::Unknown => None,
            Self::Fine(o) | Self::Warn(o) | Self::Refuse(o) => Some(o),
        }
    }
}

/// A one-way look: a stamp from the future (by more than [`REFUSE`]) means a clock ahead,
/// whatever the round trip says.
#[must_use]
pub fn ahead(stamp: Seconds, arrived: Seconds) -> bool {
    stamp.0 - arrived.0 > REFUSE.0
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Their clock is `skew` ahead of ours; each way takes `lag`.
    fn exchange(skew: f64, lag: f64) -> Offset {
        let t1 = 100.0; // ours
        let t2 = t1 + lag + skew; // theirs
        let t3 = t2 + 1.3; // theirs, later
        let t4 = t3 - skew + lag; // ours
        round_trip(Seconds(t1), Seconds(t2), Seconds(t3), Seconds(t4))
    }

    #[test]
    fn a_clock_ahead_or_behind_is_caught() {
        for skew in [0.3, -0.3] {
            let o = exchange(skew, 0.02);
            assert!((o.offset.0 - skew).abs() < 1e-9, "{o:?}");
            assert!((o.delay.0 - 0.04).abs() < 1e-9);
            assert!(matches!(
                ClockVerdict::of(o.offset),
                ClockVerdict::Refuse(_)
            ));
        }
        assert!(matches!(
            ClockVerdict::of(exchange(0.1, 0.01).offset),
            ClockVerdict::Warn(_)
        ));
        assert!(matches!(
            ClockVerdict::of(exchange(-0.01, 0.01).offset),
            ClockVerdict::Fine(_)
        ));
    }

    #[test]
    fn one_way_sees_only_ahead() {
        assert!(ahead(Seconds(10.3), Seconds(10.0)));
        assert!(
            !ahead(Seconds(9.0), Seconds(10.0)),
            "behind looks like delay"
        );
    }
}
