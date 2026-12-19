//! Pretend cars, as a [`Watch`]: no ROS. Two virtual cars on circles (61, 62) and the real
//! car on a straight road (42), each announced as `/system/car` would.

use std::f64::consts::TAU;

use world_core::{
    cars::{Announcement, Part, WORLD_DOMAIN},
    pose::{Heard, Pose},
    world::{BodyKind, Seen},
};

use crate::link::{clock, News, Watch};

/// How often a pose comes, seconds: the EKF's 10 Hz.
const POSE_GAP: f64 = 0.1;

/// Pretend data.
#[derive(Default)]
pub struct PretendWatch {
    announced: bool,
    last_pose: f64,
    attached: Option<u8>,
}

/// Where each pretend car is at `t` seconds.
fn where_at(domain: u8, t: f64) -> Pose {
    match domain {
        42 => Pose {
            x: -30.0 + (2.0 * t) % 60.0,
            y: -12.0,
            yaw: 0.0,
        },
        _ => {
            let (radius, speed, phase) = if domain == 61 {
                (15.0, 3.0, 0.0)
            } else {
                (9.0, 2.0, 2.0)
            };
            let angle = phase + speed / radius * t;
            Pose {
                x: radius * angle.cos(),
                y: radius * angle.sin(),
                yaw: (angle + TAU / 4.0).rem_euclid(TAU),
            }
        }
    }
}

fn car(name: &str, colour: &str, kind: u8, domain: u8) -> (u8, News) {
    (
        domain,
        News::Car(Announcement {
            name: name.into(),
            colour: colour.into(),
            kind,
            domain,
            car_file: "pretend".into(),
        }),
    )
}

impl Watch for PretendWatch {
    fn label(&self) -> &'static str {
        "PRETEND"
    }

    fn drain(&mut self) -> Vec<(u8, News)> {
        let now = clock();
        let mut news = Vec::new();
        if !self.announced {
            self.announced = true;
            news.push(car("orin", "#3cb44b", 0, 42));
            news.push(car("twin-1", "#e6194b", 1, 61));
            news.push(car("mpc-1", "#4363d8", 1, 62));
            for domain in [61, 62] {
                let part = |slot: &str, source| Part {
                    slot: slot.into(),
                    part: "sim".into(),
                    source,
                };
                news.push((
                    domain,
                    News::Parts(vec![part("gps", 1), part("follower", 0)]),
                ));
            }
        }
        if now - self.last_pose >= POSE_GAP {
            self.last_pose = now;
            for domain in [42, 61, 62] {
                let heard = Heard {
                    pose: where_at(domain, now),
                    stamp: now,
                    arrived: now,
                };
                news.push((domain, News::Pose(heard)));
            }
            // A pretend crowd on the world domain: a person walking beside the real car and
            // a cone, as `crowd` sends them (the peer-to-peer world).
            let orin = where_at(42, now);
            let body = |id: &str, kind, size, dx: f64, vx| Seen {
                id: format!("laptop/crowd/{id}"),
                kind,
                size,
                x: orin.x + dx,
                y: orin.y + 4.0,
                z: 0.0,
                yaw: 0.0,
                vx,
                vy: 0.0,
                wz: 0.0,
                colour: "#911eb4".into(),
            };
            news.push((
                WORLD_DOMAIN,
                News::Bodies {
                    peer: "laptop/crowd".into(),
                    bodies: vec![
                        body("walker-1", BodyKind::Person, [0.5, 0.5, 1.8], 6.0, 1.2),
                        body("cone-1", BodyKind::Cone, [0.3, 0.3, 0.5], 10.0, 0.0),
                    ],
                },
            ));
            if let Some(domain) = self.attached {
                // A ring of lidar points round the attached car, 1.5 m up.
                let at = where_at(domain, now);
                let ring = (0..720)
                    .map(|i| {
                        let a = f64::from(i) * TAU / 720.0;
                        let r = 12.0 + 3.0 * (3.0 * a).sin();
                        [
                            (at.x + r * a.cos()) as f32,
                            (at.y + r * a.sin()) as f32,
                            0.3,
                        ]
                    })
                    .collect();
                news.push((domain, News::Lidar(ring)));
            }
        }
        news
    }

    fn attach(&mut self, domain: Option<u8>) -> Result<(), String> {
        self.attached = domain;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn announces_three_cars_once() {
        let mut watch = PretendWatch::default();
        let cars = |news: &[(u8, News)]| {
            news.iter()
                .filter(|(_, n)| matches!(n, News::Car(_)))
                .count()
        };
        assert_eq!(cars(&watch.drain()), 3);
        assert_eq!(cars(&watch.drain()), 0);
    }
}
