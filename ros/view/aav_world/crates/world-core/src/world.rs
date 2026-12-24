//! The world domain as the world sim watches it (`docs/designs/2026-12-14_p2p-world.md`,
//! section 7): every peer from `/world/peers`, every body from `/world/bodies`. It places
//! nothing anywhere; each car's own `sim_bodies` does that.
//!
//! | Rule | Value |
//! |---|---|
//! | moved to now | at its twist, at most 0.5 s ahead |
//! | dropped | over 2 s old, or its peer said `leaving` |
//! | refused | a body whose id doesn't start with its peer and `/` |

use std::collections::BTreeMap;

/// Moved to now at most this far, s.
pub const MOVE_AHEAD: f64 = 0.5;
/// Dropped when older than this, s.
pub const DROP_AFTER: f64 = 2.0;

/// What a body is (`Body.kind`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    Car,
    Person,
    Cyclist,
    Cone,
    Drone,
    Other,
}

impl BodyKind {
    /// From `Body.kind`; anything unknown is `Other`.
    #[must_use]
    pub fn from_code(code: u8) -> Self {
        match code {
            0 => Self::Car,
            1 => Self::Person,
            2 => Self::Cyclist,
            3 => Self::Cone,
            4 => Self::Drone,
            _ => Self::Other,
        }
    }

    /// Its word, for labels.
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::Car => "car",
            Self::Person => "person",
            Self::Cyclist => "cyclist",
            Self::Cone => "cone",
            Self::Drone => "drone",
            Self::Other => "thing",
        }
    }
}

/// One body as heard: map frame, its base on the ground.
#[derive(Clone, Debug, PartialEq)]
pub struct Seen {
    pub id: String,
    pub kind: BodyKind,
    /// Length, width, height, m.
    pub size: [f64; 3],
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    /// Map frame, m/s.
    pub vx: f64,
    pub vy: f64,
    /// rad/s.
    pub wz: f64,
    /// `#rrggbb`.
    pub colour: String,
}

impl Seen {
    /// Where it is `dt` s on, at its twist (straight; short times only).
    #[must_use]
    pub fn moved(&self, dt: f64) -> Self {
        Self {
            x: self.x + self.vx * dt,
            y: self.y + self.vy * dt,
            yaw: self.yaw + self.wz * dt,
            ..self.clone()
        }
    }
}

/// One peer as heard.
#[derive(Clone, Debug, Default)]
struct Peer {
    kind: Option<u8>,
    slow: bool,
    /// When its newest bodies arrived (the watcher's clock).
    heard: Option<f64>,
    bodies: Vec<Seen>,
}

/// Every peer and its bodies.
#[derive(Clone, Debug, Default)]
pub struct WorldSeen {
    peers: BTreeMap<String, Peer>,
}

impl WorldSeen {
    /// A `PeerInfo`: its kind, slow, and leaving (its bodies go at once).
    pub fn hear_note(&mut self, peer: &str, kind: u8, slow: bool, leaving: bool) {
        let p = self.peers.entry(peer.to_owned()).or_default();
        p.kind = Some(kind);
        p.slow = slow;
        if leaving {
            p.bodies.clear();
            p.heard = None;
        }
    }

    /// A `WorldBodies` from `peer`, arrived at `now`. Bodies not its own are left out.
    pub fn hear_bodies(&mut self, peer: &str, bodies: Vec<Seen>, now: f64) {
        let prefix = format!("{peer}/");
        let p = self.peers.entry(peer.to_owned()).or_default();
        p.bodies = bodies
            .into_iter()
            .filter(|b| b.id.starts_with(&prefix))
            .collect();
        p.heard = Some(now);
    }

    /// Every fresh body, moved to `now` (at most 0.5 s ahead).
    #[must_use]
    pub fn bodies(&self, now: f64) -> Vec<Seen> {
        self.peers
            .values()
            .filter_map(|p| p.heard.map(|t| (p, now - t)))
            .filter(|(_, age)| *age <= DROP_AFTER)
            .flat_map(|(p, age)| p.bodies.iter().map(move |b| b.moved(age.min(MOVE_AHEAD))))
            .collect()
    }

    /// Peers heard (by note or bodies), by name.
    pub fn peers(&self) -> impl Iterator<Item = &str> {
        self.peers.keys().map(String::as_str)
    }

    /// Peers that said their sim can't keep real time.
    pub fn slow(&self) -> impl Iterator<Item = &str> {
        self.peers
            .iter()
            .filter(|(_, p)| p.slow)
            .map(|(n, _)| n.as_str())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn person(id: &str, x: f64) -> Seen {
        Seen {
            id: id.into(),
            kind: BodyKind::Person,
            size: [0.5, 0.5, 1.8],
            x,
            y: 0.0,
            z: 0.0,
            yaw: 0.0,
            vx: 1.0,
            vy: 0.0,
            wz: 0.0,
            colour: String::new(),
        }
    }

    #[test]
    fn bodies_move_to_now_then_drop() {
        let mut w = WorldSeen::default();
        w.hear_bodies("lap/crowd", vec![person("lap/crowd/walker-1", 3.0)], 10.0);
        let at = w.bodies(10.3);
        assert_eq!(at.len(), 1);
        assert!((at[0].x - 3.3).abs() < 1e-9);
        // Held at 0.5 s ahead...
        assert!((w.bodies(11.5)[0].x - 3.5).abs() < 1e-9);
        // ...dropped after 2 s.
        assert!(w.bodies(12.1).is_empty());
    }

    #[test]
    fn a_body_not_its_peers_is_left_out_and_leaving_drops_at_once() {
        let mut w = WorldSeen::default();
        w.hear_bodies(
            "lap/crowd",
            vec![person("lap/crowd/a", 0.0), person("other/b", 0.0)],
            1.0,
        );
        assert_eq!(w.bodies(1.0).len(), 1);
        w.hear_note("lap/crowd", 2, false, true);
        assert!(w.bodies(1.0).is_empty());
        assert_eq!(w.peers().collect::<Vec<_>>(), vec!["lap/crowd"]);
    }
}
