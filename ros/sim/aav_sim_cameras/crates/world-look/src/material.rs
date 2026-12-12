//! A shape as a Bevy mesh and material.
//!
//! [`Graphics::Simple`] draws as Gazebo did: plain colours, matte. [`Graphics::Pretty`]
//! adds (`camera_core::pretty`): grain on the ground (a small picture made in code, laid
//! in metres), each surface's own roughness, the campus's bump maps, the campus's
//! buildings' glass (`crate::facade`). Pictures are tiled with their mipmaps, so a far-off
//! road is its average colour, not a flicker. A mesh's corner colours (the campus's
//! buildings' tints) multiply its picture in both.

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
use camera_core::winter::Dress;
use camera_core::{Geometry, Graphics, Look, Season, Shape, Surface, TriMesh};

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

/// How a shape is dressed: the graphics, the season, and where its bumps come from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dressing {
    /// Simple (as Gazebo drew) or pretty.
    pub graphics: Graphics,
    /// The time of year (pretty only): winter's snow, wet roads and trees.
    pub season: Season,
    /// Pretty, a picture with no bumps of its own: make them from its light and dark
    /// (`camera_core::pretty::bumps_from`). The views in a browser: the bumps without their
    /// 29.5 MB. Ravensim reads the campus's own `_n.png` from the disk.
    pub derive_bumps: bool,
    /// The world brings its paint from the lane map (`SimWorld::markings`): its own paint
    /// shapes are left out (pretty only).
    pub lane_paint: bool,
}

impl Dressing {
    /// Ravensim's: its graphics and season; bumps from the disk.
    #[must_use]
    pub fn ravensim(graphics: Graphics, season: Season) -> Self {
        Self {
            graphics,
            season,
            derive_bumps: false,
            lane_paint: false,
        }
    }
}

/// Bumps made from a picture: as strong as `tools/campus_world.py`'s pavement and grass.
const DERIVED_STRENGTH: f32 = 4.0;
/// Pixels across the snow-over-grass picture.
const SNOW_PIXELS: u32 = 512;
/// The snow picture's coordinates: the campus's lawn repeats its picture every 6 m; snow
/// every 4 of those.
const SNOW_REPEAT: f32 = 0.25;

/// Spawns one shape, its files (its OBJ, its pictures) from `files`, dressed by `dressing`
/// (`camera_core::winter::Dress`). A shape winter draws another way (a crown), or paint the
/// lane map replaces, is an empty entity.
///
/// # Errors
///
/// [`LookError`] if a mesh or a picture can't be read.
pub fn spawn_shape(
    ecs: &mut World,
    shape: &Shape,
    layers: RenderLayers,
    parent: Option<Entity>,
    dressing: Dressing,
    files: &dyn Files,
) -> Result<Entity, LookError> {
    let pretty = dressing.graphics == Graphics::Pretty;
    let dress = if pretty {
        Dress::of(dressing.season, &shape.name, &shape.look)
    } else {
        Dress::AsIs
    };
    let replaced = dress == Dress::Replaced
        || (pretty && dressing.lane_paint && camera_core::paint::replaces(&shape.name));
    if replaced {
        let mut e = ecs.spawn((
            transform(&shape.pose),
            Visibility::Hidden,
            Name::new(shape.name.clone()),
        ));
        if let Some(parent) = parent {
            e.insert(ChildOf(parent));
        }
        return Ok(e.id());
    }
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
    if pretty
        && camera_core::water::is_water(&shape.name)
        && ecs.contains_resource::<Assets<crate::water::WaterMaterial>>()
    {
        return Ok(spawn_water(
            ecs, shape, mesh, layers, parent, dressing, files,
        ));
    }
    if surface != Surface::Plain {
        uv_in_metres(&mut mesh);
    }
    if matches!(dress, Dress::Snow | Dress::SnowCover) {
        // Snow is white whatever the roof's tint.
        mesh.remove_attribute(Mesh::ATTRIBUTE_COLOR);
    }
    let derived = dressing.derive_bumps && shape.look.texture.is_some();
    let wants_bumps =
        pretty && (shape.look.normal_map.is_some() || derived || dress == Dress::SnowCover);
    let bumps = wants_bumps && mesh.generate_tangents().is_ok();
    let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
    let material = match dress {
        Dress::Snow => snow_material(ecs, &shape.look, bumps, files)?,
        Dress::SnowCover => snow_cover_material(ecs, bumps),
        Dress::Wet => {
            let m = material(ecs, &shape.look, surface, bumps, derived, files)?;
            wet(ecs, &m);
            m
        }
        Dress::AsIs | Dress::Replaced => {
            let glass = crate::facade::is_facade(&shape.name).filter(|_| {
                pretty && ecs.contains_resource::<Assets<crate::facade::FacadeMaterial>>()
            });
            if let Some(glass) = glass {
                let base = standard(ecs, &shape.look, surface, bumps, derived, files)?;
                let facade = crate::facade::material(ecs, base, glass);
                let mut e = ecs.spawn((
                    Mesh3d(mesh),
                    MeshMaterial3d(facade),
                    transform(&shape.pose),
                    layers,
                    Name::new(shape.name.clone()),
                ));
                if let Some(parent) = parent {
                    e.insert(ChildOf(parent));
                }
                return Ok(e.id());
            }
            material(ecs, &shape.look, surface, bumps, derived, files)?
        }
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

/// The water (pretty): its own material (`crate::water`), its picture coordinates the
/// map's metres, its map from beside its picture if the world has one. The sheet lies
/// under all the land: it casts no shadow.
fn spawn_water(
    ecs: &mut World,
    shape: &Shape,
    mut mesh: Mesh,
    layers: RenderLayers,
    parent: Option<Entity>,
    dressing: Dressing,
    files: &dyn Files,
) -> Entity {
    let pose = transform(&shape.pose);
    if let Some(VertexAttributeValues::Float32x3(positions)) =
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
    {
        let metres: Vec<[f32; 2]> = positions
            .iter()
            .map(|p| {
                let at = pose.transform_point(Vec3::from_array(*p));
                [at.x, at.y]
            })
            .collect();
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, metres);
    }
    let map = camera_core::water::map_path(shape)
        .and_then(|path| files.bytes(&path).ok())
        .and_then(|bytes| crate::water::map_image(&bytes));
    let material = crate::water::material(ecs, dressing.season, map);
    let mesh = ecs.resource_mut::<Assets<Mesh>>().add(mesh);
    let mut e = ecs.spawn((
        Mesh3d(mesh),
        MeshMaterial3d(material),
        pose,
        layers,
        bevy::light::NotShadowCaster,
        Name::new(shape.name.clone()),
    ));
    if let Some(parent) = parent {
        e.insert(ChildOf(parent));
    }
    e.id()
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
    // A mesh already read (the browser's scene chunks): no OBJ to parse.
    if let Some(mesh) = files.mesh(file) {
        return Ok(mesh);
    }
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

/// An OBJ's triangles, scaled, with the file's normals, picture coordinates and corner
/// colours (linear: Bevy multiplies the material's colour by them).
fn obj_mesh(soup: TriMesh, scale: [f64; 3]) -> Mesh {
    let soup = soup.scaled(scale.map(|s| s as f32));
    // OBJ's v grows upwards; a picture's rows go down.
    let uvs: Vec<[f32; 2]> = soup.uvs.iter().map(|[u, v]| [*u, 1.0 - v]).collect();
    let colours: Vec<[f32; 4]> = soup
        .colours
        .iter()
        .map(|&[r, g, b]| [r, g, b, 1.0])
        .collect();
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, soup.positions)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, soup.normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    if colours.is_empty() {
        mesh
    } else {
        mesh.with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colours)
    }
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

/// A PNG from `files`, as RGBA.
fn decode(path: &Path, files: &dyn Files) -> Result<image::RgbaImage, LookError> {
    let bytes = files
        .bytes(path)
        .map_err(|e| LookError::Texture(format!("{}: {e}", path.display())))?;
    Ok(image::load_from_memory(&bytes)
        .map_err(|e| LookError::Texture(format!("{}: {e}", path.display())))?
        .to_rgba8())
}

/// What a picture became: one file can be a colour picture and the bumps made from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Made {
    /// As it is, sRGB (a colour picture).
    Colour,
    /// As it is, linear (a normal map).
    Linear,
    /// Bumps made from its light and dark.
    Derived,
}

/// Each picture made once and shared by every shape that draws with it: the browser's
/// scene comes in chunks, a shape's picture in every chunk it reaches (the screens in the
/// browser, step 3), and a picture decoded again for each would fill the GPU.
#[derive(Resource, Default)]
struct Pictures(std::collections::HashMap<(std::path::PathBuf, Made), Option<Handle<Image>>>);

/// A picture from `files`, made into an image by `make` once; the same handle after.
fn picture(
    ecs: &mut World,
    path: &Path,
    made: Made,
    files: &dyn Files,
    make: impl FnOnce(image::RgbaImage) -> Option<Image>,
) -> Result<Option<Handle<Image>>, LookError> {
    let key = (path.to_path_buf(), made);
    if let Some(found) = ecs
        .get_resource::<Pictures>()
        .and_then(|p| p.0.get(&key).cloned())
    {
        return Ok(found);
    }
    let image = make(decode(path, files)?);
    let handle = image.map(|img| ecs.resource_mut::<Assets<Image>>().add(img));
    ecs.get_resource_or_insert_with(Pictures::default)
        .0
        .insert(key, handle.clone());
    Ok(handle)
}

/// A PNG from `files`, tiled with its mipmaps, as `format`: made once ([`Pictures`]).
fn load_tiled(
    ecs: &mut World,
    path: &Path,
    format: TextureFormat,
    files: &dyn Files,
) -> Result<Handle<Image>, LookError> {
    let made = if format == TextureFormat::Rgba8UnormSrgb {
        Made::Colour
    } else {
        Made::Linear
    };
    picture(ecs, path, made, files, |p| Some(tiled_image(p, format)))?
        .ok_or_else(|| LookError::Texture(format!("{}: no picture", path.display())))
}

/// Bumps made from a picture's own light and dark, tiled with their mipmaps.
fn derived_bumps(picture: &image::RgbaImage) -> Option<Image> {
    let (w, h) = picture.dimensions();
    let normals = camera_core::pretty::bumps_from(picture.as_raw(), w, h, DERIVED_STRENGTH);
    let normals = image::RgbaImage::from_raw(w, h, normals)?;
    Some(tiled_image(normals, TextureFormat::Rgba8Unorm))
}

/// The snow-over-grass picture and its bumps, made once and shared by every lawn.
#[derive(Resource, Clone)]
struct SnowCover {
    colour: Handle<Image>,
    bumps: Handle<Image>,
}

/// Winter's lawn: snow with some green showing (`camera_core::winter::snow_cover`).
fn snow_cover_material(ecs: &mut World, bumps: bool) -> Handle<StandardMaterial> {
    let pictures = match ecs.get_resource::<SnowCover>() {
        Some(p) => p.clone(),
        None => {
            let (colour, normals) = camera_core::winter::snow_cover(SNOW_PIXELS);
            let as_image = |bytes: Vec<u8>, format| {
                image::RgbaImage::from_raw(SNOW_PIXELS, SNOW_PIXELS, bytes)
                    .map(|p| tiled_image(p, format))
                    .unwrap_or_default()
            };
            let mut images = ecs.resource_mut::<Assets<Image>>();
            let p = SnowCover {
                colour: images.add(as_image(colour, TextureFormat::Rgba8UnormSrgb)),
                bumps: images.add(as_image(normals, TextureFormat::Rgba8Unorm)),
            };
            ecs.insert_resource(p.clone());
            p
        }
    };
    ecs.resource_mut::<Assets<StandardMaterial>>()
        .add(StandardMaterial {
            base_color_texture: Some(pictures.colour),
            normal_map_texture: bumps.then_some(pictures.bumps),
            perceptual_roughness: 0.75,
            reflectance: 0.25,
            uv_transform: Affine2::from_scale(Vec2::splat(SNOW_REPEAT)),
            ..default()
        })
}

/// Winter's cleared ground: the same picture, darker and with a wet sheen.
fn wet(ecs: &mut World, handle: &Handle<StandardMaterial>) {
    if let Some(mut m) = ecs
        .resource_mut::<Assets<StandardMaterial>>()
        .get_mut(handle)
    {
        let c = m.base_color.to_linear();
        let k = camera_core::winter::WET_DARKEN;
        m.base_color = Color::linear_rgb(c.red * k, c.green * k, c.blue * k);
        m.perceptual_roughness = camera_core::winter::WET_ROUGHNESS;
        m.reflectance = 0.5;
    }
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
/// [`Surface::Plain`]: matte, its plain colour, as Gazebo drew. `bumps`: draw its normal map,
/// or with `derived` and none of its own, bumps made from its picture.
fn material(
    ecs: &mut World,
    look: &Look,
    surface: Surface,
    bumps: bool,
    derived: bool,
    files: &dyn Files,
) -> Result<Handle<StandardMaterial>, LookError> {
    let m = standard(ecs, look, surface, bumps, derived, files)?;
    Ok(ecs.resource_mut::<Assets<StandardMaterial>>().add(m))
}

/// [`material`]'s material, not yet added: its pictures are.
fn standard(
    ecs: &mut World,
    look: &Look,
    surface: Surface,
    bumps: bool,
    derived: bool,
    files: &dyn Files,
) -> Result<StandardMaterial, LookError> {
    let texture = match &look.texture {
        Some(path) => Some(load_tiled(ecs, path, TextureFormat::Rgba8UnormSrgb, files)?),
        None => None,
    };
    let normal_map = match (&look.normal_map, &look.texture, bumps) {
        (Some(path), _, true) => Some(load_tiled(ecs, path, TextureFormat::Rgba8Unorm, files)?),
        (None, Some(path), true) if derived => {
            picture(ecs, path, Made::Derived, files, |p| derived_bumps(&p))?
        }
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
    Ok(StandardMaterial {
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
    })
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
    fn a_picture_is_made_once_for_every_shape() {
        let mut png = Vec::new();
        image::RgbaImage::new(4, 4)
            .write_to(&mut std::io::Cursor::new(&mut png), image::ImageFormat::Png)
            .unwrap();
        let mut files = std::collections::BTreeMap::new();
        files.insert(std::path::PathBuf::from("road.png"), png);
        let mut ecs = World::new();
        ecs.init_resource::<Assets<Image>>();
        let path = Path::new("road.png");
        let srgb = TextureFormat::Rgba8UnormSrgb;
        let a = load_tiled(&mut ecs, path, srgb, &files).unwrap();
        let b = load_tiled(&mut ecs, path, srgb, &files).unwrap();
        assert_eq!(a, b, "one image for both");
        let bumps = load_tiled(&mut ecs, path, TextureFormat::Rgba8Unorm, &files).unwrap();
        assert_ne!(a, bumps, "a linear copy is another image");
        assert_eq!(ecs.resource::<Assets<Image>>().len(), 2);
    }

    #[test]
    fn a_mesh_already_read_is_not_parsed() {
        struct Ready;
        impl Files for Ready {
            fn bytes(&self, _: &Path) -> Result<std::borrow::Cow<'_, [u8]>, String> {
                Err("no OBJ here".into())
            }
            fn mesh(&self, _: &Path) -> Option<TriMesh> {
                Some(TriMesh {
                    positions: vec![[0.0; 3]; 3],
                    normals: vec![[0.0, 0.0, 1.0]; 3],
                    uvs: vec![[0.0; 2]; 3],
                    colours: Vec::new(),
                })
            }
        }
        assert_eq!(
            read_obj(Path::new("scene/0_0/road"), &Ready)
                .unwrap()
                .triangles(),
            1
        );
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
