//! Winter on the campus, with no engine (`season:=christmas`, Ben, 5 Dec: "snow and grass
//! and stuff"): what each surface wears, and the shapes winter adds.
//!
//! | Part | Here | Looks like |
//! |---|---|---|
//! | each surface | [`Dress::of`] | grass under snow with some green showing ([`snow_cover`]); roofs white; roads, lots, paths and kerbs cleared and wet: darker, shiny |
//! | the trees | [`is_evergreen`], [`conifer`], [`bare_limbs`] | three in ten evergreen (tiers of dark needles, snow on each tier's top); the rest bare: a leader and forked limbs |
//! | snow banks | [`snow_banks`] | a ploughed ridge along every kerb |
//! | the lights | [`bulbs`] | round a bare tree's crown as before; up an evergreen's cone |
//!
//! Only the pretty pictures draw it; the lidar and radar read the same shapes as in
//! summer, and the simple pictures never change. The same every run.

use crate::lawn::Role;
use crate::pretty::{cell, fbm, hash};
use crate::season::{self, Bulb, Crown, Season};
use crate::world::Look;

/// Of the campus's trees, the share that are evergreen (spruce and pine; the rest maples,
/// oaks and ashes, bare in winter).
pub const EVERGREEN_SHARE: f64 = 0.3;
/// m: half a snow bank's width across its kerb.
pub const BANK_HALF_WIDTH: f64 = 0.45;
/// A wet surface: its colour times this.
pub const WET_DARKEN: f32 = 0.6;
/// A wet surface's roughness (Bevy's perceptual roughness): a sheen, not a mirror.
pub const WET_ROUGHNESS: f32 = 0.38;

/// What a surface wears in a season.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dress {
    /// As in summer.
    AsIs,
    /// Snow with some green showing: lawns and parks ([`snow_cover`]).
    SnowCover,
    /// Snow-white, its bumps kept: roofs.
    Snow,
    /// Cleared and wet: roads, lots, paths and kerbs.
    Wet,
    /// Drawn another way: a tree's crown (an evergreen, or bare limbs).
    Replaced,
}

impl Dress {
    /// What a shape wears (by its own name, as [`Role`] and the surfaces read it).
    #[must_use]
    pub fn of(season: Season, name: &str, look: &Look) -> Self {
        if season == Season::None {
            return Self::AsIs;
        }
        let own = own_name(name);
        match Role::of(name, look) {
            Role::Skip => Self::Replaced,
            Role::Lawn => Self::SnowCover,
            Role::Cover if own.contains("roof") => Self::Snow,
            Role::Cover
                if ["road", "lot", "path", "tarmac", "asphalt", "kerb", "curb"]
                    .iter()
                    .any(|w| own.contains(w)) =>
            {
                Self::Wet
            }
            Role::Cover => Self::AsIs,
        }
    }
}

/// A shape's own name: its last part (`campus/link/visual/kerb` is `kerb`).
#[must_use]
pub fn own_name(name: &str) -> String {
    name.rsplit('/')
        .find(|p| !p.is_empty() && *p != "visual")
        .unwrap_or("")
        .to_ascii_lowercase()
}

/// Whether a shape is a kerb, which winter banks snow along.
#[must_use]
pub fn is_kerb(name: &str) -> bool {
    let own = own_name(name);
    own.contains("kerb") || own.contains("curb")
}

/// A tiling picture of snow over grass: its colour (RGBA, sRGB) and its bumps (RGBA,
/// linear), `size` pixels square. Drifts, a little blue in their hollows; about one part in
/// eight green and straw showing through where the snow is thin.
#[must_use]
pub fn snow_cover(size: u32) -> (Vec<u8>, Vec<u8>) {
    let n = size.max(8);
    let mut heights = Vec::with_capacity((n * n) as usize);
    let colour: Vec<u8> = (0..n * n)
        .flat_map(|i| {
            let (u, v) = (
                (f64::from(i % n) + 0.5) / f64::from(n),
                (f64::from(i / n) + 0.5) / f64::from(n),
            );
            let drift = fbm(u, v, 3, 4, 41);
            let thin = fbm(u, v, 8, 3, 43);
            let sparkle = hash(cell(u, n), cell(v, n), 47);
            // Where the snow is thin, the grass shows: soft-edged patches.
            let show = smoothstep(0.64, 0.71, thin);
            let grass = if hash(cell(u, n), cell(v, n), 45) > 0.5 {
                [96.0, 112.0, 62.0]
            } else {
                [134.0, 128.0, 88.0]
            };
            let k = 0.93 + 0.07 * drift + if sparkle > 0.995 { 0.05 } else { 0.0 };
            let snow = [236.0 * k, 241.0 * k, 250.0 * (0.98 + 0.02 * k)];
            heights.push(drift - 0.6 * show);
            let c: [f64; 3] = [0, 1, 2].map(|j| snow[j] * (1.0 - show) + grass[j] * show);
            c.map(|x| x.round().clamp(0.0, 255.0) as u8)
                .into_iter()
                .chain([255])
        })
        .collect();
    // Bumps from the heights: drifts are soft, so a gentle strength.
    let as_picture: Vec<u8> = heights
        .iter()
        .flat_map(|h| {
            let b = ((h + 1.0) * 100.0).round().clamp(0.0, 255.0) as u8;
            [b, b, b, 255]
        })
        .collect();
    let bumps = crate::pretty::bumps_from(&as_picture, n, n, 1.5);
    (colour, bumps)
}

fn smoothstep(a: f64, b: f64, x: f64) -> f64 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// A crown's ball's own radius: `season::crowns` measures its box, and an icosahedron's
/// box is 0.85 of its ball across (`tools/campus_world.py`'s trees).
fn ball(crown: &Crown) -> f64 {
    crown.radius / 0.85
}

/// Where the trunk stops, under a crown (`tools/campus_world.py`: the ball's middle sits
/// 0.8 of its radius above the trunk's top).
fn trunk_top(crown: &Crown) -> [f64; 3] {
    [
        crown.centre[0],
        crown.centre[1],
        crown.centre[2] - 0.8 * ball(crown),
    ]
}

/// Whether a tree is evergreen: [`EVERGREEN_SHARE`] of them, by where it stands.
#[must_use]
pub fn is_evergreen(crown: &Crown) -> bool {
    let key = |v: f64| (v * 10.0).round() as i64 as u32;
    hash(key(crown.centre[0]), key(crown.centre[1]), 61) < EVERGREEN_SHARE
}

/// An evergreen's three tiers, from the trunk's top up: (bottom, top, radius) of each, m.
fn tiers(crown: &Crown) -> [(f64, f64, f64); 3] {
    let r = ball(crown);
    let bottom = crown.centre[2] - 1.0 * r;
    let height = 2.5 * r;
    [0.0, 0.3, 0.55].map(|k| {
        let b = bottom + k * height;
        let t = if k > 0.5 {
            bottom + height
        } else {
            b + 0.5 * height
        };
        (b, t, r * (1.05 - 0.75 * k))
    })
}

/// Sides of an evergreen's tiers and a limb.
const SIDES: usize = 8;

/// An evergreen in place of a crown: its needles and its snow (triangles, three corners
/// each, anticlockwise seen from outside, in the crowns' frame). Each tier is a cone; its
/// upper half is snow, its skirt and underside needles.
#[must_use]
pub fn conifer(crown: &Crown) -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
    let (mut needles, mut snow) = (Vec::new(), Vec::new());
    let [cx, cy, _] = crown.centre;
    let spin = hash(crown.centre[0].to_bits() as u32, 0, 63) * std::f64::consts::TAU;
    for (bottom, top, radius) in tiers(crown) {
        let ring = |z: f64, r: f64, k: usize| {
            let a = spin + k as f64 * std::f64::consts::TAU / SIDES as f64;
            [
                (cx + r * a.cos()) as f32,
                (cy + r * a.sin()) as f32,
                z as f32,
            ]
        };
        let apex = [cx as f32, cy as f32, top as f32];
        let mid = (bottom + top) / 2.0;
        for k in 0..SIDES {
            let (a0, a1) = (ring(bottom, radius, k), ring(bottom, radius, k + 1));
            let (m0, m1) = (ring(mid, radius / 2.0, k), ring(mid, radius / 2.0, k + 1));
            snow.extend([m0, m1, apex]);
            needles.extend([a0, a1, m1, a0, m1, m0]);
            // The underside, facing down.
            needles.extend([[cx as f32, cy as f32, bottom as f32], a1, a0]);
        }
    }
    (needles, snow)
}

/// A bare tree's wood in place of a crown (triangles, in the crowns' frame): a leader up
/// the middle and seven limbs out from the trunk's top, each with a fork.
#[must_use]
pub fn bare_limbs(crown: &Crown) -> Vec<[f32; 3]> {
    let r = ball(crown);
    let thick = 0.05 + 0.02 * r;
    let mut out = limb(
        trunk_top(crown),
        [0.0, 0.0, 1.0],
        1.7 * r,
        thick,
        thick * 0.3,
    );
    for (main, fork) in limbs(crown) {
        out.extend(limb(
            main.from,
            main.way,
            main.length,
            thick * 0.7,
            thick * 0.25,
        ));
        out.extend(limb(
            fork.from,
            fork.way,
            fork.length,
            thick * 0.4,
            thick * 0.15,
        ));
    }
    out
}

/// One limb's line: where it starts, its way (unit) and its length (m).
#[derive(Clone, Copy, Debug)]
struct Line {
    from: [f64; 3],
    way: [f64; 3],
    length: f64,
}

impl Line {
    /// The point a share `t` of the way along it.
    fn at(&self, t: f64) -> [f64; 3] {
        [0, 1, 2].map(|j| self.from[j] + self.way[j] * self.length * t)
    }
}

/// A bare tree's seven limbs out from the trunk's top, each with its fork from halfway
/// out, turned aside and steeper: the same every run for the same tree.
fn limbs(crown: &Crown) -> Vec<(Line, Line)> {
    let r = ball(crown);
    let base = trunk_top(crown);
    let seed = crown.centre[0].to_bits() as u32 ^ crown.centre[1].to_bits() as u32;
    (0..7u32)
        .map(|k| {
            let a = f64::from(k) * std::f64::consts::TAU / 7.0 + hash(seed, k, 65) * 0.6;
            let rise = 0.6 + 0.5 * hash(seed, k, 67);
            let main = Line {
                from: base,
                way: unit([a.cos(), a.sin(), rise]),
                length: r * (1.1 + 0.3 * hash(seed, k, 69)),
            };
            let b = a + if k % 2 == 0 { 0.7 } else { -0.7 };
            let fork = Line {
                from: main.at(0.5),
                way: unit([b.cos(), b.sin(), rise + 0.6]),
                length: main.length * 0.6,
            };
            (main, fork)
        })
        .collect()
}

/// One limb: a three-sided prism from `from` along `way`, tapering.
fn limb(from: [f64; 3], way: [f64; 3], length: f64, r0: f64, r1: f64) -> Vec<[f32; 3]> {
    // Two directions across the limb.
    let side = if way[2].abs() > 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let u = unit(cross(way, side));
    let v = cross(way, u);
    let to = [0, 1, 2].map(|j| from[j] + way[j] * length);
    let at = |c: [f64; 3], r: f64, k: usize| {
        let a = k as f64 * std::f64::consts::TAU / 3.0;
        let (s, t) = (r * a.cos(), r * a.sin());
        [0, 1, 2].map(|j| (c[j] + u[j] * s + v[j] * t) as f32)
    };
    (0..3)
        .flat_map(|k| {
            let (a0, a1) = (at(from, r0, k), at(from, r0, k + 1));
            let (b0, b1) = (at(to, r1, k), at(to, r1, k + 1));
            [a0, a1, b1, a0, b1, b0]
        })
        .collect()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt().max(1e-12);
    a.map(|x| x / l)
}

/// The lights in winter (`season::bulbs`' colours and twinkle): a bare tree's along its
/// limbs and forks, an evergreen's wound up its cone, just outside the needles.
#[must_use]
pub fn bulbs(crowns: &[Crown]) -> Vec<Bulb> {
    let mut out = season::bulbs(crowns);
    // season::bulbs keeps each tree's bulbs together, in the crowns' order.
    let mut at = 0;
    for crown in crowns {
        let count = season::bulb_count(crown);
        if !is_evergreen(crown) {
            // On the wood itself, not round the summer crown's ball, which isn't there in
            // winter (the bulbs hung in the air, 6 Dec): along each limb and fork in turn,
            // from a third of the way out to near the tips.
            let lines: Vec<Line> = limbs(crown).into_iter().flat_map(|(m, f)| [m, f]).collect();
            let per = count.div_ceil(lines.len()).max(1);
            for (k, bulb) in out[at..at + count].iter_mut().enumerate() {
                let t = 0.35 + 0.6 * ((k / lines.len()) as f64 + 0.5) / per as f64;
                bulb.at = lines[k % lines.len()].at(t);
            }
        } else {
            let [bottom, ..] = tiers(crown);
            let top = tiers(crown)[2].1;
            let r = ball(crown);
            for (k, bulb) in out[at..at + count].iter_mut().enumerate() {
                let t = (k as f64 + 0.5) / count as f64;
                let z = bottom.0 + 0.1 * r + t * (top - bottom.0 - 0.5 * r);
                let ring = cone_radius(crown, z) + 0.06;
                let a = (bulb.at[1] - crown.centre[1]).atan2(bulb.at[0] - crown.centre[0]);
                bulb.at = [
                    crown.centre[0] + ring * a.cos(),
                    crown.centre[1] + ring * a.sin(),
                    z,
                ];
            }
        }
        at += count;
    }
    out
}

/// How far out an evergreen's needles reach at height `z`: its widest tier there.
fn cone_radius(crown: &Crown, z: f64) -> f64 {
    tiers(crown)
        .iter()
        .filter(|(b, t, _)| (*b..=*t).contains(&z))
        .map(|(b, t, r)| r * (t - z) / (t - b))
        .fold(0.0, f64::max)
}

/// Snow banks along kerbs (triangles, three corners each, in the same frame as
/// `positions`, z up). A kerb's top, as `tools/campus_world.py` writes it, is a run of
/// quads, each two triangles `(a, b, b')` then `(a, b', a')` looking up, the front `a b`
/// and the back `a' b'` on its left; neighbours share their ends, mitred round a bend. Each
/// carries a ridge [`BANK_HALF_WIDTH`] each side of its middle, from the road's level over
/// the kerb and down into the grass, its ends across the kerb along the shared ends: so a
/// street's bank is one smooth ridge with no step where quads meet (Ben, 5 Dec: the banks
/// were blocky), capped only where the kerb ends. Its height wanders smoothly along the
/// street. A top of lone right-angled triangles (an older world's rectangles) still gets
/// one bank each.
#[must_use]
pub fn snow_banks(positions: &[[f32; 3]]) -> Vec<[f32; 3]> {
    let tris = positions.as_chunks::<3>().0;
    let mut tops = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let mut i = 0;
    while i < tris.len() {
        if let Some(top) = tris.get(i + 1).and_then(|next| kerb_quad(tris[i], *next)) {
            tops.push(top);
            i += 2;
            continue;
        }
        if let Some(top) = kerb_top(tris[i]).filter(|t| seen.insert(t.key())) {
            tops.push(top);
        }
        i += 1;
    }
    // Where two tops share an end, the ridge runs on: no cap there.
    let mut ends: std::collections::HashMap<[i64; 2], u32> = std::collections::HashMap::new();
    for top in &tops {
        *ends.entry(end_key(top.a)).or_default() += 1;
        *ends.entry(end_key(top.b)).or_default() += 1;
    }
    let open = |p: [f64; 2]| ends.get(&end_key(p)).is_none_or(|n| *n < 2);
    tops.iter()
        .flat_map(|t| t.bank(open(t.a), open(t.b)))
        .collect()
}

fn end_key(p: [f64; 2]) -> [i64; 2] {
    p.map(|v| (v * 100.0).round() as i64)
}

/// A kerb top's piece: its two ends' middles, the way across the kerb at each (unit, to
/// the back), its top.
#[derive(Clone, Copy, Debug)]
struct Top {
    a: [f64; 2],
    b: [f64; 2],
    across_a: [f64; 2],
    across_b: [f64; 2],
    z: f64,
}

impl Top {
    fn key(&self) -> [i64; 4] {
        let (a, b) = (end_key(self.a), end_key(self.b));
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        [a[0], a[1], b[0], b[1]]
    }

    /// The ridge's triangles: five points across each end, a cap at each open end.
    fn bank(&self, cap_a: bool, cap_b: bool) -> Vec<[f32; 3]> {
        let (a, b) = (self.a, self.b);
        let length = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        if length < 1e-3 {
            return Vec::new();
        }
        let w = BANK_HALF_WIDTH;
        let section = |p: [f64; 2], n: [f64; 2]| {
            let peak = self.z + bank_height(p);
            [
                (-w, 0.0),
                (-w / 2.0, 0.6),
                (0.0, 1.0),
                (w / 2.0, 0.6),
                (w, 0.0),
            ]
            .map(|(t, k): (f64, f64)| {
                [
                    (p[0] + n[0] * t) as f32,
                    (p[1] + n[1] * t) as f32,
                    (k * peak) as f32,
                ]
            })
        };
        let (s0, s1) = (section(a, self.across_a), section(b, self.across_b));
        let mut out = Vec::with_capacity(3 * (8 + 6));
        for k in 0..4 {
            out.extend([s0[k + 1], s0[k], s1[k], s0[k + 1], s1[k], s1[k + 1]]);
        }
        for k in 1..4 {
            if cap_a {
                out.extend([s0[0], s0[k], s0[k + 1]]);
            }
            if cap_b {
                out.extend([s1[0], s1[k + 1], s1[k]]);
            }
        }
        out
    }
}

/// m a bank stands above its kerb's top at a place: 0.07 to 0.23, smoothly varying.
fn bank_height(p: [f64; 2]) -> f64 {
    0.15 + 0.04 * (p[0] * 0.7 + p[1] * 0.3).sin() + 0.04 * (p[1] * 0.9 - p[0] * 0.4).sin()
}

/// Whether a triangle looks up (a kerb's top, not its face or its chamfer).
fn looks_up(p: &[[f64; 3]; 3]) -> bool {
    unit(cross(sub(p[1], p[0]), sub(p[2], p[0])))[2] > 0.95
}

/// A kerb top's quad from its two triangles `(a, b, b')`, `(a, b', a')`, both looking up.
fn kerb_quad(first: [[f32; 3]; 3], second: [[f32; 3]; 3]) -> Option<Top> {
    let p = first.map(|q| q.map(f64::from));
    let q = second.map(|q| q.map(f64::from));
    if first[0] != second[0] || first[2] != second[1] || !looks_up(&p) || !looks_up(&q) {
        return None;
    }
    let (a, b, b_back, a_back) = (p[0], p[1], p[2], q[2]);
    let middle = |f: [f64; 3], k: [f64; 3]| [(f[0] + k[0]) / 2.0, (f[1] + k[1]) / 2.0];
    let across = |f: [f64; 3], k: [f64; 3]| {
        let d = [k[0] - f[0], k[1] - f[1]];
        let l = d[0].hypot(d[1]);
        (l > 1e-6).then(|| [d[0] / l, d[1] / l])
    };
    Some(Top {
        a: middle(a, a_back),
        b: middle(b, b_back),
        across_a: across(a, a_back)?,
        across_b: across(b, b_back)?,
        z: [a, b, b_back, a_back]
            .iter()
            .map(|c| c[2])
            .fold(f64::MIN, f64::max),
    })
}

/// A kerb top's rectangle from one of its two triangles: the corner with the right angle
/// has the rectangle's two sides; the longer runs along the kerb.
fn kerb_top([a, b, c]: [[f32; 3]; 3]) -> Option<Top> {
    let p = [a, b, c].map(|q| q.map(f64::from));
    let normal = unit(cross(sub(p[1], p[0]), sub(p[2], p[0])));
    if normal[2].abs() < 0.95 {
        return None;
    }
    (0..3).find_map(|k| {
        let (o, x, y) = (p[k], p[(k + 1) % 3], p[(k + 2) % 3]);
        let (e, f) = (sub(x, o), sub(y, o));
        let (le, lf) = (norm(e), norm(f));
        if le < 1e-6 || lf < 1e-6 || (dot(e, f) / (le * lf)).abs() > 0.02 {
            return None;
        }
        // Along the longer side, through the middle of the shorter.
        let (along, across) = if le >= lf { (e, f) } else { (f, e) };
        let start = [0, 1, 2].map(|j| o[j] + across[j] / 2.0);
        let l = along[0].hypot(along[1]);
        let n = [-along[1] / l, along[0] / l];
        Some(Top {
            a: [start[0], start[1]],
            b: [start[0] + along[0], start[1] + along[1]],
            across_a: n,
            across_b: n,
            z: p.iter().map(|q| q[2]).fold(f64::MIN, f64::max),
        })
    })
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::Rgb;

    fn look() -> Look {
        Look {
            colour: Rgb::new(1.0, 1.0, 1.0),
            texture: Some("textures/x.png".into()),
            normal_map: None,
        }
    }

    #[test]
    fn each_surface_dresses_for_winter_and_summer_stays() {
        let of = |name| Dress::of(Season::Christmas, name, &look());
        assert_eq!(of("campus/link/grass"), Dress::SnowCover);
        assert_eq!(of("campus/link/green"), Dress::SnowCover);
        assert_eq!(of("campus/link/roof"), Dress::Snow);
        assert_eq!(of("campus/link/road"), Dress::Wet);
        assert_eq!(of("campus/link/lot"), Dress::Wet);
        assert_eq!(of("campus/link/kerb"), Dress::Wet);
        assert_eq!(of("campus/link/leaves"), Dress::Replaced);
        assert_eq!(of("campus/link/brick"), Dress::AsIs);
        assert_eq!(
            Dress::of(Season::None, "campus/link/grass", &look()),
            Dress::AsIs
        );
        assert!(is_kerb("campus/link/visual/kerb") && !is_kerb("campus/link/road"));
    }

    #[test]
    fn snow_cover_is_mostly_white_with_some_green() {
        let (colour, bumps) = snow_cover(64);
        assert_eq!(colour.len(), 64 * 64 * 4);
        assert_eq!(bumps.len(), colour.len());
        let px = colour.as_chunks::<4>().0;
        let white = px.iter().filter(|p| p[0] > 200 && p[2] > 200).count();
        let green = px.iter().filter(|p| p[1] < 150).count();
        let share = |n: usize| n as f64 / px.len() as f64;
        assert!(share(white) > 0.6, "white {}", share(white));
        assert!(
            share(green) > 0.02 && share(green) < 0.35,
            "green {}",
            share(green)
        );
        assert_eq!(snow_cover(64), (colour, bumps), "the same every run");
    }

    fn crown(x: f64) -> Crown {
        Crown {
            centre: [x, 2.0, 6.0],
            radius: 2.0,
        }
    }

    #[test]
    fn about_three_trees_in_ten_are_evergreen() {
        let ever = (0..1000)
            .filter(|&i| is_evergreen(&crown(f64::from(i) * 7.3)))
            .count();
        assert!((200..400).contains(&ever), "{ever}");
    }

    #[test]
    fn an_evergreen_has_needles_below_its_snow_and_a_bare_tree_its_limbs() {
        let c = crown(0.0);
        let (needles, snow) = conifer(&c);
        assert_eq!(needles.len() % 3, 0);
        assert_eq!(snow.len(), 3 * 3 * SIDES);
        let top = |t: &[[f32; 3]]| t.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
        assert!(top(&snow) >= top(&needles));
        // Every snow face looks up.
        for t in snow.as_chunks::<3>().0 {
            let n = cross(
                sub(t[1].map(f64::from), t[0].map(f64::from)),
                sub(t[2].map(f64::from), t[0].map(f64::from)),
            );
            assert!(n[2] > 0.0);
        }
        let wood = bare_limbs(&c);
        // A leader and seven limbs with a fork each: 15 prisms of six triangles.
        assert_eq!(wood.len(), 15 * 6 * 3);
        let lowest = wood.iter().map(|p| p[2]).fold(f32::MAX, f32::min);
        assert!((f64::from(lowest) - trunk_top(&c)[2]).abs() < 0.2);
    }

    #[test]
    fn an_evergreens_lights_hug_its_cone() {
        let crowns = [crown(0.0), crown(30.0), crown(60.0), crown(90.0)];
        let summer = season::bulbs(&crowns);
        let winter = bulbs(&crowns);
        assert_eq!(summer.len(), winter.len());
        for (c, b) in crowns.iter().flat_map(|c| {
            winter
                .iter()
                .filter(move |b| (b.at[0] - c.centre[0]).abs() < 10.0)
                .map(move |b| (c, b))
        }) {
            if is_evergreen(c) {
                let out = (b.at[0] - c.centre[0]).hypot(b.at[1] - c.centre[1]);
                assert!((out - cone_radius(c, b.at[2]) - 0.06).abs() < 1e-6);
            } else {
                // A bare tree's bulb sits on one of its limbs or forks, never in the air.
                let on_wood = limbs(c).iter().flat_map(|(m, f)| [*m, *f]).any(|l| {
                    let d = [0, 1, 2].map(|j| b.at[j] - l.from[j]);
                    let along = dot(d, l.way);
                    let off = sub(d, l.way.map(|w| w * along));
                    (0.0..=l.length).contains(&along) && norm(off) < 1e-6
                });
                assert!(on_wood, "{:?}", b.at);
            }
        }
        assert!(
            crowns.iter().any(|c| !is_evergreen(c)),
            "a bare tree tested"
        );
    }

    #[test]
    fn a_kerb_top_carries_one_bank() {
        // A kerb top 10 m long, 0.3 m wide, at 0.306 m: two triangles.
        let z = 0.306f32;
        let (a, b, c, d) = (
            [0.0, -0.15, z],
            [10.0, -0.15, z],
            [10.0, 0.15, z],
            [0.0, 0.15, z],
        );
        let banks = snow_banks(&[a, b, c, a, c, d]);
        assert_eq!(banks.len(), 3 * (8 + 6), "one bank, not two");
        let top = banks.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
        assert!(top > z + 0.06 && top < z + 0.24, "{top}");
        let across = banks.iter().map(|p| p[1]).fold(f32::MIN, f32::max);
        assert!((f64::from(across) - BANK_HALF_WIDTH).abs() < 1e-3);
        // A kerb's side (a wall) carries none.
        assert!(snow_banks(&[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.3]]).is_empty());
    }

    #[test]
    fn a_kerb_round_a_bend_carries_one_joined_bank() {
        // Two top quads meeting at a mitred end, (5, 0) to (5.12, 0.29), turning left.
        let z = 0.306f32;
        let (a, b, b2, a2) = ([0.0, 0.0, z], [5.0, 0.0, z], [5.12, 0.29, z], [0.0, 0.3, z]);
        let (c, c2) = ([9.0, 4.0, z], [8.79, 4.21, z]);
        let banks = snow_banks(&[a, b, b2, a, b2, a2, b, c, c2, b, c2, b2]);
        assert_eq!(
            banks.len(),
            3 * (2 * 8 + 2 * 3),
            "two pieces, capped at the ends only"
        );
        // The shared end's five points are the very same in both ridges (the first
        // piece: 8 triangles, then its cap at its open start; then the second).
        let mid = [(b[0] + b2[0]) / 2.0, (b[1] + b2[1]) / 2.0];
        let at_mid = banks
            .iter()
            .filter(|p| (p[0] - mid[0]).abs() < 0.5 && (p[1] - mid[1]).abs() < 0.5)
            .count();
        assert!(at_mid > 0);
        let first: std::collections::HashSet<[u32; 3]> =
            banks[..24].iter().map(|p| p.map(f32::to_bits)).collect();
        let second: std::collections::HashSet<[u32; 3]> =
            banks[33..57].iter().map(|p| p.map(f32::to_bits)).collect();
        assert_eq!(first.intersection(&second).count(), 5);
    }
}
