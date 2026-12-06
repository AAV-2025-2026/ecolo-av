//! The campus's street lamps after dark, with no engine: where each stands (`lamps.yaml`
//! and RavenTiles' `lamps/` layer, `tools/campus_world.py`, from OpenStreetMap's
//! `highway=street_lamp`), how much they are on, and which few get a real light.
//!
//! | Part | Here | The views (`world-look` `street_lamps`) |
//! |---|---|---|
//! | [`Lamp`], [`read`] | a lamp's foot, height, arm; a chunk's file | a post, an arm, a head |
//! | [`on_share`] | on from the sun 1 degree under the horizon, whole by 3 under | the head's glow, the pool of light, the lights |
//! | [`nearest`] | the `n` lamps nearest the eye | real spot lights (WebGPU); the rest glow and a pool |
//! | [`Lamp::head`], [`pool_radius`] | where its light comes from, how far its pool reaches | |
//! | [`lit_windows`] | the share of the buildings' windows lit at an hour (after dark) | `world-look` `facade`'s `Windows` |
//!
//! Drawn only: no body, so neither the lidar nor NDT's map sees a lamp. Map frame, metres
//! and radians (REP-103).

use serde::Deserialize;

use crate::sun::elevation_degrees;
use crate::Vec3;

/// One street lamp.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
pub struct Lamp {
    /// Its foot, m (map frame): east.
    pub x: f64,
    /// North.
    pub y: f64,
    /// Up: the road's level, or the grass's a kerb up.
    pub z: f64,
    /// Its height, m: the head's.
    pub height: f64,
    /// The way its arm reaches (rad, from x, counter-clockwise): to the nearest road.
    #[serde(default)]
    pub yaw: f64,
    /// How far its arm reaches, m (0: the head on top of the post).
    #[serde(default)]
    pub arm: f64,
    /// The ground's level under its head, m: where its pool of light lies. `None` (an
    /// older file): the road's, with an arm; else its foot's.
    #[serde(default)]
    pub under: Option<f64>,
    /// Its height (or the whole lamp) is a guess.
    #[serde(default)]
    pub guessed: bool,
}

/// A lamps file: `lamps.yaml`, or one chunk's (`chunks/lamps/<i>_<j>.yaml`).
#[derive(Debug, Deserialize)]
struct LampsFile {
    #[serde(default)]
    lamps: Vec<Lamp>,
}

/// The lamps of a file's text.
///
/// # Errors
///
/// Why the text isn't a lamps file.
pub fn read(text: &str) -> Result<Vec<Lamp>, String> {
    serde_yaml_ng::from_str::<LampsFile>(text)
        .map(|f| f.lamps)
        .map_err(|e| e.to_string())
}

/// A chunk's lamps file, under the map's folder.
#[must_use]
pub fn file((i, j): (i32, i32)) -> String {
    format!("chunks/lamps/{i}_{j}.yaml")
}

impl Lamp {
    /// Where its light comes from: the head, at the arm's end, a little under the top.
    #[must_use]
    pub fn head(&self) -> Vec3 {
        let (s, c) = self.yaw.sin_cos();
        Vec3::new(
            self.x + c * self.arm,
            self.y + s * self.arm,
            self.z + self.height - HEAD_DROP,
        )
    }
}

impl Lamp {
    /// The ground's level under its head ([`Lamp::under`]).
    #[must_use]
    pub fn ground_under_head(&self) -> f64 {
        self.under
            .unwrap_or(if self.arm > 0.0 { 0.0 } else { self.z })
    }
}

/// How far under the top of the post the light leaves the head, m.
pub const HEAD_DROP: f64 = 0.15;

/// The pool of light's radius on the ground, m: about the lamp's height (a street
/// light's spread), at least 4 m.
#[must_use]
pub fn pool_radius(lamp: &Lamp) -> f64 {
    (1.1 * lamp.height).max(4.0)
}

/// How much the lamps are on, 0 to 1, for the sun's light travelling this way: off with
/// the sun 1 degree under the horizon or higher (a photocell switches them on at dusk),
/// whole from 3 under.
#[must_use]
pub fn on_share(light_direction: Vec3) -> f32 {
    let t = ((-1.0 - elevation_degrees(light_direction)) / 2.0).clamp(0.0, 1.0);
    (t * t * (3.0 - 2.0 * t)) as f32
}

/// The `n` lamps nearest `eye` (the camera's spot on the ground, m) whose head is within
/// `reach` m, nearest first: the ones a real light is given.
#[must_use]
pub fn nearest<'a>(
    lamps: impl IntoIterator<Item = &'a Lamp>,
    eye: [f64; 2],
    n: usize,
    reach: f64,
) -> Vec<Lamp> {
    let mut near: Vec<(f64, Lamp)> = lamps
        .into_iter()
        .map(|l| {
            let h = l.head();
            ((h.x - eye[0]).hypot(h.y - eye[1]), *l)
        })
        .filter(|(d, _)| *d <= reach)
        .collect();
    near.sort_by(|a, b| a.0.total_cmp(&b.0));
    near.into_iter().take(n).map(|(_, l)| l).collect()
}

/// The share of the campus's windows lit at `hours` (Ottawa's clock, 0 to 24), once it is
/// dark (times [`on_share`]): most in the evening, while classes and the library run
/// (17:00 to 22:00), fewer after 23:00, a few all night (corridors, labs), more again from
/// 06:00. A guess, not a count.
#[must_use]
pub fn lit_windows(hours: f64) -> f32 {
    let h = hours.rem_euclid(24.0);
    // (hour, share): straight lines between.
    const AT: [(f64, f64); 7] = [
        (0.0, 0.14),
        (5.5, 0.1),
        (7.5, 0.3),
        (16.0, 0.45),
        (21.5, 0.45),
        (23.0, 0.25),
        (24.0, 0.14),
    ];
    AT.windows(2)
        .find(|w| h >= w[0].0 && h <= w[1].0)
        .map_or(0.14, |w| {
            let span = (w[1].0 - w[0].0).max(1e-9);
            w[0].1 + (w[1].1 - w[0].1) * (h - w[0].0) / span
        }) as f32
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sun::SunPosition;

    const CHUNK: &str = "# a note\nversion: 1\nlamps:\n\
        - {x: 10.0, y: 2.0, z: 0.3, height: 9.0, yaw: 1.5708, arm: 1.5}\n\
        - {x: -4.0, y: 0.0, z: 0.0, height: 6.0, guessed: true}\n";

    #[test]
    fn reads_a_chunk_of_lamps() {
        let lamps = read(CHUNK).unwrap();
        assert_eq!(lamps.len(), 2);
        assert!((lamps[0].height - 9.0).abs() < 1e-9 && !lamps[0].guessed);
        assert!(lamps[1].guessed && lamps[1].arm == 0.0);
        // No `under`: the road with an arm, else the foot.
        assert!(lamps[0].ground_under_head().abs() < 1e-9);
        assert!(lamps[1].ground_under_head().abs() < 1e-9);
        let on_grass = read("lamps: [{x: 0, y: 0, z: 0.3, height: 5, under: 0.3}]").unwrap();
        assert!((on_grass[0].ground_under_head() - 0.3).abs() < 1e-9);
        assert!(read("lamps: 3").is_err());
        assert!(read("version: 1\n").unwrap().is_empty());
        assert_eq!(file((3, -2)), "chunks/lamps/3_-2.yaml");
    }

    #[test]
    fn the_head_is_at_the_arm_end() {
        let lamps = read(CHUNK).unwrap();
        let h = lamps[0].head();
        assert!(
            (h.x - 10.0).abs() < 1e-3 && (h.y - 3.5).abs() < 1e-3,
            "{h:?}"
        );
        assert!((h.z - (0.3 + 9.0 - HEAD_DROP)).abs() < 1e-9);
        assert!((pool_radius(&lamps[0]) - 9.9).abs() < 1e-9);
        assert!(
            (pool_radius(&Lamp {
                height: 2.0,
                ..lamps[1]
            }) - 4.0)
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn on_after_sunset() {
        let at = |deg: f64| {
            on_share(
                SunPosition {
                    elevation: deg.to_radians(),
                    azimuth: 4.0,
                }
                .light_direction(),
            )
        };
        assert_eq!(at(20.0), 0.0);
        assert_eq!(at(-1.0), 0.0);
        assert!(at(-2.0) > 0.3 && at(-2.0) < 0.7);
        assert_eq!(at(-3.0), 1.0);
        assert_eq!(at(-30.0), 1.0);
    }

    #[test]
    fn more_windows_lit_in_the_evening_than_after_23() {
        let evening = lit_windows(19.0);
        assert!((evening - 0.45).abs() < 1e-6);
        assert!(lit_windows(23.5) < evening && lit_windows(23.5) > lit_windows(3.0));
        assert!(lit_windows(2.0) > 0.0);
        assert!(lit_windows(8.0) > lit_windows(3.0));
        // The clock wraps.
        assert!((lit_windows(43.0) - evening).abs() < 1e-6);
        assert!((lit_windows(-5.0) - evening).abs() < 1e-6);
    }

    #[test]
    fn the_nearest_few_get_a_light() {
        let lamps: Vec<Lamp> = (0..10)
            .map(|k| Lamp {
                x: f64::from(k) * 10.0,
                y: 0.0,
                z: 0.0,
                height: 6.0,
                yaw: 0.0,
                arm: 0.0,
                under: None,
                guessed: false,
            })
            .collect();
        let near = nearest(&lamps, [42.0, 0.0], 3, 100.0);
        let xs: Vec<f64> = near.iter().map(|l| l.x).collect();
        assert_eq!(xs, vec![40.0, 50.0, 30.0]);
        assert!(nearest(&lamps, [500.0, 0.0], 3, 100.0).is_empty());
    }
}
