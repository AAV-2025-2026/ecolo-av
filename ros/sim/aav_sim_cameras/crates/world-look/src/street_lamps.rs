//! The campus's street lamps (`camera_core::lamps`: OpenStreetMap's, `tools/campus_world.py`),
//! drawn only (no body: the lidar and NDT's map never see them). By day a dark grey post,
//! its arm and its head; after dark (`camera_core::lamps::on_share`) the head glows warm and
//! a pool of light lies on the ground under it. The views add a real light to the nearest
//! few (WebGPU: [`LampLights`]); WebGL2 has the glow and the pools only.
//!
//! | Part | Drawn as | Cost |
//! |---|---|---|
//! | the posts and arms of a chunk | one mesh, a dark metal | one draw a chunk |
//! | the heads of a chunk | one mesh, warm emissive when on | one draw a chunk |
//! | each pool of light | a flat disc of a soft round picture, added to what is under it (no light) | one mesh and material for all: batched |
//! | the nearest lamps' lights | spot lights pointing down, no shadows | [`LampLights`]: at most its `n` |
//!
//! The scene is in the map frame (z up), under the caller's root.

use bevy::{
    asset::RenderAssetUsages,
    camera::visibility::RenderLayers,
    mesh::{Indices, PrimitiveTopology},
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat},
};
use camera_core::lamps::{self, Lamp};

/// The lamps' light: LED street lights, a warm white (about 3000 K).
pub const WARM: [f32; 3] = [1.0, 0.72, 0.45];
/// The post's side, m.
const POST: f32 = 0.16;
/// The arm's side, m.
const ARM: f32 = 0.09;
/// The head: long, wide and thick, m (a cobra head); on a post with no arm, a lantern.
const HEAD: [f32; 3] = [0.7, 0.32, 0.14];
const LANTERN: [f32; 3] = [0.42, 0.42, 0.3];
/// How bright a head glows when on, on the screen (linear, before the tone curve).
const HEAD_GLOW: f32 = 2.5;
/// The pool of light's brightness at its middle, on the screen (linear, added).
const POOL_GLOW: f32 = 0.22;
/// A real light's brightness: the pool's middle under a 9 m lamp at about this, on a
/// white surface (linear, before the tone curve).
const LIGHT_GLOW: f32 = 0.45;
/// How far a light on an arm leans over the road: tan of its angle from straight down.
const LEAN: f32 = 0.35;
/// How far a real light reaches, m.
const LIGHT_RANGE: f32 = 35.0;

/// The lamps' materials, shared by every chunk: [`set_on`] changes them for all.
#[derive(Resource, Clone)]
pub struct LampLook {
    /// The posts' and arms' metal.
    pub post: Handle<StandardMaterial>,
    pub head: Handle<StandardMaterial>,
    pub pool: Handle<StandardMaterial>,
    pub pool_mesh: Handle<Mesh>,
    /// How much the lamps are on, 0 to 1.
    pub on: f32,
    /// The cameras' exposure times their gain (`sky_look`): a glow's brightness on the
    /// screen is its emission times this.
    pub exposure: f32,
}

/// The lamps' materials, made once (and the pool's picture); `exposure`: the cameras'
/// exposure times their gain.
pub fn look(ecs: &mut World, exposure: f32) -> LampLook {
    if let Some(look) = ecs.get_resource::<LampLook>() {
        return look.clone();
    }
    let picture = ecs.resource_mut::<Assets<Image>>().add(pool_picture(64));
    let mut materials = ecs.resource_mut::<Assets<StandardMaterial>>();
    let post = materials.add(StandardMaterial {
        base_color: Color::srgb(0.22, 0.23, 0.24),
        perceptual_roughness: 0.5,
        metallic: 0.3,
        ..default()
    });
    let head = materials.add(StandardMaterial {
        base_color: Color::srgb(0.35, 0.35, 0.36),
        perceptual_roughness: 0.4,
        // The glow through the cameras' exposure, as the lights are (Bevy's default
        // leaves emission out of it): `set_on` divides by the exposure.
        emissive_exposure_weight: 1.0,
        ..default()
    });
    let pool = materials.add(StandardMaterial {
        base_color: Color::BLACK,
        base_color_texture: Some(picture),
        unlit: true,
        alpha_mode: AlphaMode::Add,
        // Over the road, never fighting it.
        depth_bias: 8.0,
        ..default()
    });
    let pool_mesh = ecs.resource_mut::<Assets<Mesh>>().add(disc());
    let look = LampLook {
        post,
        head,
        pool,
        pool_mesh,
        on: 0.0,
        exposure,
    };
    ecs.insert_resource(look.clone());
    look
}

/// Turns the lamps on (`on` 1), off (0) or between: the heads' glow and the pools; the
/// cameras' `exposure` (times their gain) keeps the glow's brightness on the screen.
pub fn set_on(ecs: &mut World, on: f32, exposure: f32) {
    let Some(mut look) = ecs.get_resource::<LampLook>().cloned() else {
        return;
    };
    look.on = on;
    look.exposure = exposure;
    let glow = |k: f32| LinearRgba::rgb(WARM[0] * k, WARM[1] * k, WARM[2] * k);
    let mut materials = ecs.resource_mut::<Assets<StandardMaterial>>();
    if let Some(mut head) = materials.get_mut(&look.head) {
        // Emission is scaled by the exposure on the screen.
        head.emissive = glow(HEAD_GLOW * on / exposure.max(1e-9));
    }
    if let Some(mut pool) = materials.get_mut(&look.pool) {
        pool.base_color = Color::LinearRgba(glow(POOL_GLOW * on));
    }
    ecs.insert_resource(look);
}

/// A chunk's lamps: its posts and arms, its heads (one mesh each), and a pool of light each
/// (hidden while off), under `parent` on `layers`. Returns the entities, the pools last,
/// in the lamps' order.
pub fn spawn_chunk(
    ecs: &mut World,
    found: &[Lamp],
    layers: &RenderLayers,
    parent: Option<Entity>,
) -> Vec<Entity> {
    let Some(look) = ecs.get_resource::<LampLook>().cloned() else {
        return Vec::new();
    };
    if found.is_empty() {
        return Vec::new();
    }
    let mut posts = Boxes::default();
    let mut heads = Boxes::default();
    for lamp in found {
        let (x, y, z) = (lamp.x as f32, lamp.y as f32, lamp.z as f32);
        let h = lamp.height as f32;
        let yaw = lamp.yaw as f32;
        posts.add([x, y, z + h / 2.0], [POST / 2.0, POST / 2.0, h / 2.0], yaw);
        let head = lamp.head();
        let (hx, hy, hz) = (head.x as f32, head.y as f32, head.z as f32);
        if lamp.arm > 0.0 {
            let arm = lamp.arm as f32;
            let (s, c) = yaw.sin_cos();
            let top = z + h - ARM / 2.0;
            posts.add(
                [x + c * arm / 2.0, y + s * arm / 2.0, top],
                [arm / 2.0, ARM / 2.0, ARM / 2.0],
                yaw,
            );
            heads.add(
                [hx, hy, hz + 0.05],
                [HEAD[0] / 2.0, HEAD[1] / 2.0, HEAD[2] / 2.0],
                yaw,
            );
        } else {
            heads.add(
                [hx, hy, z + h + LANTERN[2] / 2.0 - 0.1],
                [LANTERN[0] / 2.0, LANTERN[1] / 2.0, LANTERN[2] / 2.0],
                yaw,
            );
        }
    }
    let mut out = Vec::new();
    for (name, boxes, material) in [
        ("street lamps' posts", posts, look.post.clone()),
        ("street lamps' heads", heads, look.head.clone()),
    ] {
        let mesh = ecs.resource_mut::<Assets<Mesh>>().add(boxes.mesh());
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
        out.push(e.id());
    }
    for lamp in found {
        let head = lamp.head();
        // On the ground under its head: the road's, or the grass's a kerb up.
        let z = lamp.ground_under_head() + 0.02;
        let r = lamps::pool_radius(lamp) as f32;
        let mut e = ecs.spawn((
            Mesh3d(look.pool_mesh.clone()),
            MeshMaterial3d(look.pool.clone()),
            Transform::from_xyz(head.x as f32, head.y as f32, z as f32)
                .with_scale(Vec3::new(r, r, 1.0)),
            if look.on > 0.0 {
                Visibility::Inherited
            } else {
                Visibility::Hidden
            },
            bevy::light::NotShadowCaster,
            LampPool {
                head: [head.x, head.y],
            },
            layers.clone(),
            Name::new("a street lamp's pool"),
        ));
        if let Some(parent) = parent {
            e.insert(ChildOf(parent));
        }
        out.push(e.id());
    }
    out
}

/// A pool of light: under which lamp's head (m, map frame).
#[derive(Component, Clone, Copy, Debug)]
pub struct LampPool {
    pub head: [f64; 2],
}

/// Shows every pool while the lamps are on, but those under a head in `lit` (a real
/// light lights the ground there: two would double it).
pub fn show_pools(ecs: &mut World, lit: &[[f64; 2]]) {
    let on = ecs.get_resource::<LampLook>().is_some_and(|l| l.on > 0.0);
    let mut pools = ecs.query::<(&LampPool, &mut Visibility)>();
    for (pool, mut v) in pools.iter_mut(ecs) {
        let replaced = lit
            .iter()
            .any(|h| (h[0] - pool.head[0]).abs() < 0.01 && (h[1] - pool.head[1]).abs() < 0.01);
        let want = if on && !replaced {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
        if *v != want {
            *v = want;
        }
    }
}

/// The real lights the views give the nearest lamps (WebGPU): `n` spot lights, moved to
/// the nearest lamps each time the eye moves on or the lamps change.
#[derive(Resource, Default)]
pub struct LampLights {
    /// The lights, made once.
    pub lights: Vec<Entity>,
    /// Where each stands now (its lamp's head), for the pools they replace.
    pub at: Vec<Option<[f64; 2]>>,
}

/// Spawns `n` spot lights, off, under `parent` on `layers`, into [`LampLights`].
pub fn spawn_lights(ecs: &mut World, n: usize, layers: &RenderLayers, parent: Option<Entity>) {
    let lights: Vec<Entity> = (0..n)
        .map(|_| {
            let mut e = ecs.spawn((
                SpotLight {
                    color: Color::linear_rgb(WARM[0], WARM[1], WARM[2]),
                    intensity: 0.0,
                    range: LIGHT_RANGE,
                    radius: 0.2,
                    shadow_maps_enabled: false,
                    outer_angle: 1.15,
                    inner_angle: 0.6,
                    ..default()
                },
                Transform::default(),
                Visibility::Hidden,
                layers.clone(),
                Name::new("a street lamp's light"),
            ));
            if let Some(parent) = parent {
                e.insert(ChildOf(parent));
            }
            e.id()
        })
        .collect();
    let at = vec![None; lights.len()];
    ecs.insert_resource(LampLights { lights, at });
}

/// Puts the lights on `nearest` (`camera_core::lamps::nearest`), pointing down, at the
/// lamps' brightness; the rest off. Returns the heads lit, for the pools they replace.
pub fn place_lights(ecs: &mut World, nearest: &[Lamp]) -> Vec<[f64; 2]> {
    let Some(look) = ecs.get_resource::<LampLook>().cloned() else {
        return Vec::new();
    };
    let Some(lights) = ecs.get_resource::<LampLights>().map(|l| l.lights.clone()) else {
        return Vec::new();
    };
    let mut lit = Vec::new();
    let mut at = Vec::new();
    for (k, light) in lights.into_iter().enumerate() {
        let lamp = nearest.get(k).filter(|_| look.on > 0.0);
        let Ok(mut e) = ecs.get_entity_mut(light) else {
            continue;
        };
        match lamp {
            Some(lamp) => {
                let head = lamp.head();
                let h = (lamp.head().z - lamp.z).max(2.0) as f32;
                // Straight down, leaning a little over the road its arm reaches for.
                let (s, c) = (lamp.yaw as f32).sin_cos();
                let lean = if lamp.arm > 0.0 { LEAN } else { 0.0 };
                let down = Vec3::new(c * lean, s * lean, -1.0).normalize();
                if let Some(mut t) = e.get_mut::<Transform>() {
                    *t = Transform::from_xyz(head.x as f32, head.y as f32, head.z as f32)
                        .looking_to(down, Vec3::new(c, s, 0.0));
                }
                if let Some(mut s) = e.get_mut::<SpotLight>() {
                    s.intensity = intensity(h, look.exposure) * look.on;
                }
                if let Some(mut v) = e.get_mut::<Visibility>() {
                    *v = Visibility::Inherited;
                }
                lit.push([head.x, head.y]);
                at.push(Some([head.x, head.y]));
            }
            None => {
                if let Some(mut v) = e.get_mut::<Visibility>() {
                    *v = Visibility::Hidden;
                }
                at.push(None);
            }
        }
    }
    if let Some(mut l) = ecs.get_resource_mut::<LampLights>() {
        l.at = at;
    }
    lit
}

/// A spot light's power (Bevy's lumens) for a head `h` m up, so a white floor right under
/// it shows [`LIGHT_GLOW`] on the screen: Lambert's albedo / pi times the illuminance,
/// intensity / h^2, Bevy's lumens / 4 pi, times the cameras' exposure.
#[must_use]
pub fn intensity(h: f32, exposure: f32) -> f32 {
    let illuminance = LIGHT_GLOW * std::f32::consts::PI / exposure.max(1e-9);
    illuminance * h * h * 4.0 * std::f32::consts::PI
}

/// Boxes as one mesh: each with its own flat faces.
#[derive(Default)]
struct Boxes {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

impl Boxes {
    /// A box round `centre`, `half` its half sizes (along, across, up), turned `yaw`.
    fn add(&mut self, centre: [f32; 3], half: [f32; 3], yaw: f32) {
        let (s, c) = yaw.sin_cos();
        let turn = |v: [f32; 3]| [v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]];
        let at = |v: [f32; 3]| {
            let t = turn([v[0] * half[0], v[1] * half[1], v[2] * half[2]]);
            [centre[0] + t[0], centre[1] + t[1], centre[2] + t[2]]
        };
        // Each face: its normal and two axes, counter-clockwise seen from outside.
        let faces: [([f32; 3], [f32; 3], [f32; 3]); 6] = [
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
            ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ([0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
        ];
        for (n, u, v) in faces {
            let base = self.positions.len() as u32;
            for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                self.positions.push(at([
                    n[0] + a * u[0] + b * v[0],
                    n[1] + a * u[1] + b * v[1],
                    n[2] + a * u[2] + b * v[2],
                ]));
                self.normals.push(turn(n));
            }
            self.indices
                .extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }

    fn mesh(self) -> Mesh {
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::RENDER_WORLD,
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.positions)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.normals)
        .with_inserted_indices(Indices::U32(self.indices))
    }
}

/// A flat disc of radius 1 facing up (z), its picture across it: a pool of light is one
/// scaled to its radius.
fn disc() -> Mesh {
    const SIDES: u32 = 24;
    let mut positions = vec![[0.0, 0.0, 0.0]];
    let mut uvs = vec![[0.5, 0.5]];
    for k in 0..=SIDES {
        let a = k as f32 / SIDES as f32 * std::f32::consts::TAU;
        let (s, c) = a.sin_cos();
        positions.push([c, s, 0.0]);
        uvs.push([0.5 + 0.5 * c, 0.5 - 0.5 * s]);
    }
    let indices: Vec<u32> = (1..=SIDES).flat_map(|k| [0, k, k + 1]).collect();
    let normals = vec![[0.0, 0.0, 1.0]; positions.len()];
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(Indices::U32(indices))
}

/// The pool's picture: white in the middle, falling off as a lamp's light does on the
/// ground (the cosine cubed of the angle from straight down), to nothing at the edge.
fn pool_picture(size: u32) -> Image {
    let data: Vec<u8> = (0..size * size)
        .flat_map(|i| {
            let (x, y) = (i % size, i / size);
            let u = (f32::from(x as u16) + 0.5) / size as f32 * 2.0 - 1.0;
            let v = (f32::from(y as u16) + 0.5) / size as f32 * 2.0 - 1.0;
            let byte = (pool_falloff((u * u + v * v).sqrt()) * 255.0).round() as u8;
            [byte, byte, byte, 255]
        })
        .collect();
    Image::new(
        Extent3d {
            width: size,
            height: size,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8Unorm,
        RenderAssetUsages::RENDER_WORLD,
    )
}

/// The pool's brightness at `r` (its radius 1): a lamp a radius up lights the ground by
/// the cosine cubed of the angle, eased to 0 at the edge.
fn pool_falloff(r: f32) -> f32 {
    if r >= 1.0 {
        return 0.0;
    }
    let cos = 1.0 / (1.0 + r * r).sqrt();
    let edge = 1.0 - r * r;
    cos.powi(3) * edge * edge
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pool_is_brightest_under_the_lamp_and_gone_at_its_edge() {
        assert!((pool_falloff(0.0) - 1.0).abs() < 1e-6);
        assert!(pool_falloff(0.5) < pool_falloff(0.2));
        assert_eq!(pool_falloff(1.0), 0.0);
        let p = pool_picture(16);
        assert_eq!(p.width(), 16);
    }

    #[test]
    fn a_box_has_six_faces() {
        let mut b = Boxes::default();
        b.add([0.0, 0.0, 1.0], [0.5, 0.5, 1.0], 0.3);
        assert_eq!(b.positions.len(), 24);
        assert_eq!(b.indices.len(), 36);
        let top = b.positions.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
        assert!((top - 2.0).abs() < 1e-6);
    }

    #[test]
    fn a_light_twice_as_high_needs_four_times_the_power() {
        let e = 0.003;
        assert!((intensity(10.0, e) / intensity(5.0, e) - 4.0).abs() < 1e-3);
        assert!(intensity(9.0, e) > intensity(9.0, e * 3.0));
    }
}
