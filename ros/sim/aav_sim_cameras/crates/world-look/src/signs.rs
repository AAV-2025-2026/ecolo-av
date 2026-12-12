//! The campus's stop signs, drawn where Ravensim puts their bodies (`camera_core::stop_sign`:
//! each `model://stop_sign` the world file includes, the model's own measures): a grey
//! post and an octagon, red inside a white rim, facing the traffic that stops; grey behind.
//! Ben, 5 Dec: "I love that it stops at stop signs (although the stop signs aren't there)".
//! Drawn from facts only (the shape and the colours a stop sign has), no picture; Ravensim's
//! own cameras draw the model's mesh and picture.

use bevy::{
    asset::RenderAssetUsages, camera::visibility::RenderLayers, mesh::PrimitiveTopology, prelude::*,
};
use camera_core::stop_sign::{self, Placed};

/// The white rim's share of the plate across: the red is the rest (MUTCD R1-1's border).
const RED_SHARE: f32 = 0.9;
/// The post's sides.
const POST_SIDES: usize = 8;

/// Spawns every sign (one mesh a colour) under `parent` on `layers`; returns the entities.
pub fn spawn(
    ecs: &mut World,
    signs: &[Placed],
    layers: &RenderLayers,
    parent: Option<Entity>,
) -> Vec<Entity> {
    if signs.is_empty() {
        return Vec::new();
    }
    let parts: [(&str, Color, Vec<[f32; 3]>); 5] = [
        (
            "stop signs' posts",
            Color::srgb(0.55, 0.56, 0.58),
            posts(signs),
        ),
        (
            "stop signs' rims",
            Color::srgb(0.95, 0.95, 0.95),
            plates(signs, 1.0, 0.0015),
        ),
        (
            "stop signs' faces",
            Color::srgb(0.80, 0.06, 0.08),
            plates(signs, RED_SHARE, 0.0030),
        ),
        (
            "stop signs' words",
            Color::srgb(0.97, 0.97, 0.97),
            words(signs, 0.0045),
        ),
        (
            "stop signs' backs",
            Color::srgb(0.6, 0.6, 0.62),
            backs(signs),
        ),
    ];
    parts
        .into_iter()
        .map(|(name, colour, corners)| {
            let normals = flat_normals(&corners);
            let mesh = Mesh::new(
                PrimitiveTopology::TriangleList,
                RenderAssetUsages::RENDER_WORLD,
            )
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, corners)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
            let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
            let material = ecs
                .resource_mut::<Assets<StandardMaterial>>()
                .add(StandardMaterial {
                    base_color: colour,
                    perceptual_roughness: 0.5,
                    // The rim, the face and the word sit 1.5 mm in front of each other.
                    depth_bias: match name {
                        "stop signs' faces" => 2.0,
                        "stop signs' words" => 4.0,
                        _ => 0.0,
                    },
                    ..default()
                });
            let mut e = ecs.spawn((
                Mesh3d(mesh),
                MeshMaterial3d(material),
                Transform::default(),
                layers.clone(),
                Name::new(name),
            ));
            if let Some(parent) = parent {
                e.insert(ChildOf(parent));
            }
            e.id()
        })
        .collect()
}

/// A point in a sign's model frame (x out of its face, y left, z up) in the map frame.
fn place(sign: &Placed, p: [f32; 3]) -> [f32; 3] {
    let (s, c) = (sign.yaw as f32).sin_cos();
    [
        sign.x as f32 + p[0] * c - p[1] * s,
        sign.y as f32 + p[0] * s + p[1] * c,
        sign.z as f32 + p[2],
    ]
}

/// The octagon at `share` of its size, `x` in front of the plate's middle, facing +x: a
/// fan of eight triangles a sign.
fn plates(signs: &[Placed], share: f32, x: f32) -> Vec<[f32; 3]> {
    let ring = stop_sign::plate_corners();
    let mid = [0.0, 0.0, stop_sign::PLATE_HEIGHT];
    let scaled = |c: [f32; 3]| [x, c[1] * share, mid[2] + (c[2] - mid[2]) * share];
    let mut out = Vec::new();
    for sign in signs {
        for k in 0..ring.len() {
            let (a, b) = (scaled(ring[k]), scaled(ring[(k + 1) % ring.len()]));
            // Counter-clockwise seen from +x: the middle, then b, then a (the ring runs
            // clockwise seen from the front).
            out.extend([
                place(sign, [x, 0.0, mid[2]]),
                place(sign, b),
                place(sign, a),
            ]);
        }
    }
    out
}

/// The word STOP: each letter's strokes on a grid 3 wide and 5 high, (left, bottom, right,
/// top), as a sign's block capitals.
const LETTERS: [&[[f32; 4]]; 4] = [
    // S
    &[
        [0.0, 4.0, 3.0, 5.0],
        [0.0, 2.0, 1.0, 5.0],
        [0.0, 2.0, 3.0, 3.0],
        [2.0, 0.0, 3.0, 3.0],
        [0.0, 0.0, 3.0, 1.0],
    ],
    // T
    &[[0.0, 4.0, 3.0, 5.0], [1.0, 0.0, 2.0, 5.0]],
    // O
    &[
        [0.0, 0.0, 1.0, 5.0],
        [2.0, 0.0, 3.0, 5.0],
        [0.0, 4.0, 3.0, 5.0],
        [0.0, 0.0, 3.0, 1.0],
    ],
    // P
    &[
        [0.0, 0.0, 1.0, 5.0],
        [0.0, 4.0, 3.0, 5.0],
        [0.0, 2.0, 3.0, 3.0],
        [2.0, 2.0, 3.0, 5.0],
    ],
];
/// The word's width, a share of the plate across.
const WORD_SHARE: f32 = 0.74;

/// The white STOP across each face's middle, `x` in front of the plate, facing +x (Ben,
/// 6 Dec: a plain red octagon looked unfinished). Seen from the front, the face's right is
/// the model's +y.
fn words(signs: &[Placed], x: f32) -> Vec<[f32; 3]> {
    // Four letters 3 units wide with a unit between: 15 units across, 5 high.
    let unit = WORD_SHARE * stop_sign::PLATE_ACROSS / 15.0;
    let mut out = Vec::new();
    for sign in signs {
        for (k, strokes) in LETTERS.iter().enumerate() {
            let left = 4.0 * k as f32 - 7.5;
            for &[u0, v0, u1, v1] in *strokes {
                let at = |u: f32, v: f32| {
                    place(
                        sign,
                        [
                            x,
                            (left + u) * unit,
                            stop_sign::PLATE_HEIGHT + (v - 2.5) * unit,
                        ],
                    )
                };
                // Counter-clockwise seen from +x (y to the right, z up).
                out.extend([at(u0, v0), at(u1, v0), at(u1, v1)]);
                out.extend([at(u0, v0), at(u1, v1), at(u0, v1)]);
            }
        }
    }
    out
}

/// The plate's back, facing -x.
fn backs(signs: &[Placed]) -> Vec<[f32; 3]> {
    let ring = stop_sign::plate_corners();
    let x = -stop_sign::PLATE_THICKNESS / 2.0;
    let mut out = Vec::new();
    for sign in signs {
        for k in 0..ring.len() {
            let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
            let at = |c: [f32; 3]| place(sign, [x, c[1], c[2]]);
            out.extend([place(sign, [x, 0.0, stop_sign::PLATE_HEIGHT]), at(a), at(b)]);
        }
    }
    out
}

/// Each post: an eight-sided tube from the ground to its top.
fn posts(signs: &[Placed]) -> Vec<[f32; 3]> {
    let r = stop_sign::POST_RADIUS;
    let h = stop_sign::POST_HEIGHT;
    let mut out = Vec::new();
    for sign in signs {
        for k in 0..POST_SIDES {
            let angle = |k: usize| std::f32::consts::TAU * k as f32 / POST_SIDES as f32;
            let (a, b) = (angle(k), angle(k + 1));
            let at =
                |t: f32, z: f32| place(sign, [stop_sign::POST_X + r * t.cos(), r * t.sin(), z]);
            out.extend([
                at(a, 0.0),
                at(b, 0.0),
                at(b, h),
                at(a, 0.0),
                at(b, h),
                at(a, h),
            ]);
        }
    }
    out
}

/// Each triangle's own normal, for its three corners.
fn flat_normals(corners: &[[f32; 3]]) -> Vec<[f32; 3]> {
    corners
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|t| {
            let (a, b, c) = (Vec3::from(t[0]), Vec3::from(t[1]), Vec3::from(t[2]));
            let n = (b - a).cross(c - a).normalize_or(Vec3::Z).to_array();
            [n, n, n]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sign(yaw: f64) -> Placed {
        Placed {
            x: 10.0,
            y: -4.0,
            z: 0.0,
            yaw,
        }
    }

    #[test]
    fn the_face_looks_the_signs_way() {
        // Facing north: the red face's normals point north.
        let face = plates(&[sign(std::f64::consts::FRAC_PI_2)], RED_SHARE, 0.003);
        for n in flat_normals(&face) {
            assert!(n[1] > 0.99, "{n:?}");
        }
        // The word too, inside the red, reading left to right from the front: S at the
        // viewer's left (east, -x, for a sign facing north).
        let word = words(&[sign(std::f64::consts::FRAC_PI_2)], 0.0045);
        for n in flat_normals(&word) {
            assert!(n[1] > 0.99, "{n:?}");
        }
        let half = RED_SHARE * stop_sign::PLATE_ACROSS / 2.0;
        for p in &word {
            assert!((p[0] - 10.0).abs() < half * 0.85, "{p:?}");
            assert!((p[2] - stop_sign::PLATE_HEIGHT).abs() < half * 0.5, "{p:?}");
        }
        let s_middle = word[..30].iter().map(|p| p[0]).sum::<f32>() / 30.0;
        assert!(
            s_middle > 10.0,
            "facing north, the viewer's left is east: {s_middle}"
        );
        for n in flat_normals(&backs(&[sign(std::f64::consts::FRAC_PI_2)])) {
            assert!(n[1] < -0.99, "{n:?}");
        }
    }

    #[test]
    fn the_sign_is_the_bodys_size_and_place() {
        let rim = plates(&[sign(0.0)], 1.0, 0.0);
        let (lo, hi) = rim
            .iter()
            .fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p[2]), b.max(p[2])));
        assert!((hi - lo - stop_sign::PLATE_ACROSS).abs() < 1e-4);
        assert!(((hi + lo) / 2.0 - stop_sign::PLATE_HEIGHT).abs() < 1e-4);
        let post = posts(&[sign(0.0)]);
        assert!(post
            .iter()
            .all(|p| (p[0] - (10.0 + stop_sign::POST_X)).abs() <= 0.031));
        assert!(post.iter().any(|p| p[2] == 0.0) && post.iter().any(|p| p[2] == 2.0));
    }
}
