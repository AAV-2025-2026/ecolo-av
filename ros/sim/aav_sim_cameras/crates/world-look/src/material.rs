//! A shape as a Bevy mesh and material.
//!
//! [`Graphics::Simple`] draws as Gazebo did: plain colours, matte. [`Graphics::Pretty`]
//! adds (`camera_core::pretty`): grain on the ground (a small picture made in code, laid
//! in metres), each surface's own roughness, the campus's bump maps. Pictures are tiled
//! with their mipmaps, so a far-off road is its average colour, not a flicker.

use std::f32::consts::FRAC_PI_2;
use std::path::Path;

use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor};
use bevy::{
    asset::RenderAssetUsages,
    camera::visibility::RenderLayers,
    math::Affine2,
    mesh::{Indices, PrimitiveTopology, VertexAttributeValues},
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat},
};
use camera_core::{Geometry, Graphics, Look, Shape, Surface, TriMesh};

use crate::{Files, LookError};

/// Pixels across a detail picture: small, cheap even in software.
const DETAIL_PIXELS: u32 = 256;

/// Snow's colour (linear): a little blue, as snow in shade is.
pub const SNOW: [f32; 3] = [0.82, 0.86, 0.92];

/// A pose in ROS's axes as Bevy's transform (the same axes: no conversion but the types).
#[must_use]
pub fn transform(pose: &camera_core::Pose) -> Transform {
    let t = pose.translation;
    let [x, y, z, w] = pose.rotation.to_quaternion();
    Transform {
        translation: Vec3::new(t.x as f32, t.y as f32, t.z as f32),
        rotation: Quat::from_xyzw(x as f32, y as f32, z as f32, w as f32).normalize(),
        scale: Vec3::ONE,
    }
}

/// Spawns one shape, its files (its OBJ, its pictures) from `files`. `snow`: Christmas's
/// snow-white, its bumps kept.
///
/// # Errors
///
/// [`LookError`] if a mesh or a picture can't be read.
pub fn spawn_shape(
    ecs: &mut World,
    shape: &Shape,
    layers: RenderLayers,
    parent: Option<Entity>,
    graphics: Graphics,
    snow: bool,
    files: &dyn Files,
) -> Result<Entity, LookError> {
    let pretty = graphics == Graphics::Pretty;
    let flat = matches!(
        shape.geometry,
        Geometry::Plane { .. } | Geometry::Cuboid { .. }
    );
    // Grain only where it can be laid in metres: planes and boxes.
    let surface = if pretty && flat {
        Surface::guess(&shape.name, &shape.look)
    } else {
        Surface::Plain
    };
    let mut mesh = mesh(&shape.geometry, files)?;
    if surface != Surface::Plain {
        uv_in_metres(&mut mesh);
    }
    let bumps = pretty && shape.look.normal_map.is_some() && mesh.generate_tangents().is_ok();
    let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
    let material = if snow {
        snow_material(ecs, &shape.look, bumps, files)?
    } else {
        material(ecs, &shape.look, surface, bumps, files)?
    };
    let mut e = ecs.spawn((
        Mesh3d(mesh),
        MeshMaterial3d(material),
        transform(&shape.pose),
        layers,
        Name::new(shape.name.clone()),
    ));
    if let Some(parent) = parent {
        e.insert(ChildOf(parent));
    }
    Ok(e.id())
}

/// SDF's shapes in SDF's own axes (a cylinder along z, a plane facing z).
fn mesh(geometry: &Geometry, files: &dyn Files) -> Result<Mesh, LookError> {
    Ok(match *geometry {
        Geometry::Plane { x, y } => {
            Plane3d::new(Vec3::Z, Vec2::new(x as f32 / 2.0, y as f32 / 2.0))
                .mesh()
                .build()
        }
        Geometry::Cuboid { x, y, z } => Cuboid::new(x as f32, y as f32, z as f32).mesh().build(),
        Geometry::Cylinder { radius, length } => Cylinder::new(radius as f32, length as f32)
            .mesh()
            .resolution(24)
            .build()
            .rotated_by(Quat::from_rotation_x(FRAC_PI_2)),
        Geometry::Octagon { across, thickness } => octagon(across as f32, thickness as f32),
        Geometry::Mesh { ref file, scale } => obj_mesh(read_obj(file, files)?, scale),
    })
}

/// An OBJ file's triangles, from `files`.
///
/// # Errors
///
/// [`LookError::Mesh`] if it can't be read or isn't an OBJ.
pub fn read_obj(file: &Path, files: &dyn Files) -> Result<TriMesh, LookError> {
    let bytes = files
        .bytes(file)
        .map_err(|e| LookError::Mesh(format!("{}: {e}", file.display())))?;
    let text = std::str::from_utf8(&bytes)
        .map_err(|e| LookError::Mesh(format!("{}: {e}", file.display())))?;
    TriMesh::from_obj(text).map_err(|e| LookError::Mesh(format!("{}: {e}", file.display())))
}

/// Picture coordinates in metres, as a box would cast them: each face takes the two axes
/// across it. The material's `uv_transform` then repeats the picture every tile.
fn uv_in_metres(mesh: &mut Mesh) {
    let (
        Some(VertexAttributeValues::Float32x3(positions)),
        Some(VertexAttributeValues::Float32x3(normals)),
    ) = (
        mesh.attribute(Mesh::ATTRIBUTE_POSITION),
        mesh.attribute(Mesh::ATTRIBUTE_NORMAL),
    )
    else {
        return;
    };
    let uvs: Vec<[f32; 2]> = positions
        .iter()
        .zip(normals)
        .map(|(p, n)| {
            let [ax, ay, az] = n.map(f32::abs);
            if az >= ax && az >= ay {
                [p[0], -p[1]]
            } else if ax >= ay {
                [p[1], -p[2]]
            } else {
                [p[0], -p[2]]
            }
        })
        .collect();
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
}

/// An OBJ's triangles, scaled, with the file's normals and picture coordinates.
fn obj_mesh(soup: TriMesh, scale: [f64; 3]) -> Mesh {
    let soup = soup.scaled(scale.map(|s| s as f32));
    // OBJ's v grows upwards; a picture's rows go down.
    let uvs: Vec<[f32; 2]> = soup.uvs.iter().map(|[u, v]| [*u, 1.0 - v]).collect();
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, soup.positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, soup.normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
}

/// A picture, tiled (the campus's road and grass repeat every few metres), with its
/// smaller copies (mipmaps), so a far-off road is its average colour, not a flicker.
/// `format`: sRGB for a colour picture, linear for bumps and detail.
#[must_use]
pub fn tiled_image(picture: image::RgbaImage, format: TextureFormat) -> Image {
    let (w, h) = picture.dimensions();
    let levels = 32 - w.max(h).max(1).leading_zeros();
    let mut data = picture.as_raw().clone();
    let mut level = picture;
    for _ in 1..levels {
        let (lw, lh) = ((level.width() / 2).max(1), (level.height() / 2).max(1));
        level = image::imageops::resize(&level, lw, lh, image::imageops::FilterType::Triangle);
        data.extend_from_slice(level.as_raw());
    }
    let mut img = Image::new_uninit(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        format,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.data = Some(data);
    img.texture_descriptor.mip_level_count = levels;
    let mut sampler = ImageSamplerDescriptor::linear();
    sampler.set_address_mode(ImageAddressMode::Repeat);
    sampler.set_anisotropic_filter(16);
    img.sampler = ImageSampler::Descriptor(sampler);
    img
}

/// A PNG from `files`, tiled with its mipmaps, as `format`.
fn load_tiled(
    ecs: &mut World,
    path: &Path,
    format: TextureFormat,
    files: &dyn Files,
) -> Result<Handle<Image>, LookError> {
    let bytes = files
        .bytes(path)
        .map_err(|e| LookError::Texture(format!("{}: {e}", path.display())))?;
    let picture = image::load_from_memory(&bytes)
        .map_err(|e| LookError::Texture(format!("{}: {e}", path.display())))?
        .to_rgba8();
    Ok(ecs
        .resource_mut::<Assets<Image>>()
        .add(tiled_image(picture, format)))
}

/// A flat octagon facing +x, its flats up, down and to the sides. The picture's square
/// fills the square around it: its right edge at +y (seen from in front, +x).
fn octagon(across: f32, thickness: f32) -> Mesh {
    let r = across / 2.0 / (std::f32::consts::PI / 8.0).cos();
    let corners: Vec<Vec2> = (0..8)
        .map(|k| {
            let a = std::f32::consts::PI / 8.0 + k as f32 * std::f32::consts::PI / 4.0;
            Vec2::new(r * a.cos(), r * a.sin()) // (y, z)
        })
        .collect();
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut uvs = Vec::new();
    let mut indices = Vec::new();
    for (x, normal) in [(thickness / 2.0, 1.0f32), (-thickness / 2.0, -1.0)] {
        let base = positions.len() as u32;
        for p in std::iter::once(Vec2::ZERO).chain(corners.iter().copied()) {
            positions.push([x, p.x, p.y]);
            normals.push([normal, 0.0, 0.0]);
            uvs.push([0.5 + p.x / across, 0.5 - p.y / across]);
        }
        for k in 0..8u32 {
            let (a, b) = (base + 1 + k, base + 1 + (k + 1) % 8);
            // Counter-clockwise seen from the side the normal points to.
            if normal > 0.0 {
                indices.extend([base, a, b]);
            } else {
                indices.extend([base, b, a]);
            }
        }
    }
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs)
    .with_inserted_indices(Indices::U32(indices))
}

/// Christmas's snow on a shape: snow-white, no picture, its own bumps kept.
fn snow_material(
    ecs: &mut World,
    look: &Look,
    bumps: bool,
    files: &dyn Files,
) -> Result<Handle<StandardMaterial>, LookError> {
    let normal_map = match (&look.normal_map, bumps) {
        (Some(path), true) => Some(load_tiled(ecs, path, TextureFormat::Rgba8Unorm, files)?),
        _ => None,
    };
    let [r, g, b] = SNOW;
    Ok(ecs
        .resource_mut::<Assets<StandardMaterial>>()
        .add(StandardMaterial {
            base_color: Color::linear_rgb(r, g, b),
            normal_map_texture: normal_map,
            perceptual_roughness: 0.8,
            reflectance: 0.2,
            ..default()
        }))
}

/// A shape's material. `surface`: its grain and roughness (pretty), or
/// [`Surface::Plain`]: matte, its plain colour, as Gazebo drew. `bumps`: draw its normal map.
fn material(
    ecs: &mut World,
    look: &Look,
    surface: Surface,
    bumps: bool,
    files: &dyn Files,
) -> Result<Handle<StandardMaterial>, LookError> {
    let texture = match &look.texture {
        Some(path) => Some(load_tiled(ecs, path, TextureFormat::Rgba8UnormSrgb, files)?),
        None => None,
    };
    let normal_map = match (&look.normal_map, bumps) {
        (Some(path), true) => Some(load_tiled(ecs, path, TextureFormat::Rgba8Unorm, files)?),
        _ => None,
    };
    let (detail, gain) = match surface.detail(DETAIL_PIXELS) {
        Some(d) => {
            let picture = image::RgbaImage::from_raw(d.size, d.size, d.rgba)
                .ok_or_else(|| LookError::Texture("a detail picture's size".to_owned()))?;
            let img = tiled_image(picture, TextureFormat::Rgba8Unorm);
            (Some(ecs.resource_mut::<Assets<Image>>().add(img)), d.gain)
        }
        None => (None, 1.0),
    };
    let shiny = surface != Surface::Plain || normal_map.is_some();
    let c = look.colour;
    Ok(ecs
        .resource_mut::<Assets<StandardMaterial>>()
        .add(StandardMaterial {
            // The detail picture's average is 1 / gain: the colour comes back to its own.
            base_color: Color::linear_rgb(c.r * gain, c.g * gain, c.b * gain),
            base_color_texture: texture.or(detail),
            normal_map_texture: normal_map,
            // Matte, as Gazebo's plain materials: almost no shine. Pretty: each surface's.
            perceptual_roughness: surface.roughness(),
            reflectance: if shiny { 0.3 } else { 0.05 },
            // The detail picture's coordinates are in metres: one picture each tile.
            uv_transform: if surface == Surface::Plain {
                Affine2::IDENTITY
            } else {
                Affine2::from_scale(Vec2::splat(1.0 / surface.tile() as f32))
            },
            ..default()
        }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tiled_picture_has_every_mipmap() {
        let img = tiled_image(image::RgbaImage::new(8, 8), TextureFormat::Rgba8Unorm);
        // 8, 4, 2, 1.
        assert_eq!(img.texture_descriptor.mip_level_count, 4);
        assert_eq!(img.data.as_ref().map_or(0, Vec::len), 4 * (64 + 16 + 4 + 1));
    }

    #[test]
    fn an_obj_comes_from_the_files_given() {
        let mut files = std::collections::BTreeMap::new();
        files.insert(
            std::path::PathBuf::from("m.obj"),
            b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n".to_vec(),
        );
        let soup = read_obj(Path::new("m.obj"), &files).unwrap();
        assert_eq!(soup.triangles(), 1);
        assert!(matches!(
            read_obj(Path::new("n.obj"), &files),
            Err(LookError::Mesh(_))
        ));
    }
}
