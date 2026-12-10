//! The illustrated map on the graphics card: each tile's triangles (map-core's `mesh`)
//! are sent once, then one small program (a shader) puts them on the screen every frame.
//!
//! What lies in front of what is the card's depth buffer's work: each wall, roof and tree
//! carries how far from the eye it is (map-core's `Tilt::farness`), so two long buildings
//! side by side are right whatever order they come in, and nothing is sorted per frame.
//!
//! If the card refuses the program (an old OpenGL), [`Card::new`] says so and the window
//! draws the flat street map instead (`streets::draw`). Needs GLSL 330, as the map window's blur: the
//! Pi 4 has it (tools/car_screen.sh).

use std::{
    collections::HashMap,
    sync::{Arc, Weak},
};

use anyhow::{bail, Result};
use hud_core::theme::{Illustrated, Rgba};
use map_core::{
    mesh::{Batch, TileMesh, TREE_CORNERS, TREE_SHADOW_CORNERS},
    view::{View, Viewport},
};
use raylib::{ffi, prelude::*};

use super::streets::Tile;

const VS: &str = r#"#version 330
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform int kind;
// Pixels per metre, and the window's scale.
uniform float k;
uniform float u;
// A ribbon's extra pixels on each side, and the colour it then has.
uniform float grow;
uniform vec4 tint;
// One metre east, north and up, in pixels; one pixel in clip space; how far a point is.
uniform vec2 east;
uniform vec2 north;
uniform vec2 up;
uniform vec2 pixel;
uniform vec4 far;
uniform float first_shadow;
out vec4 colour;
out vec2 cell;
void main() {
    vec3 at = vertexPosition;
    vec2 nudge = vec2(0.0);
    float z = 0.0;
    colour = vertexColor;
    cell = vec2(-1.0);
    if (kind == 1) {
        float half_px = max(vertexTexCoord.x * k, vertexTexCoord.y * u) + grow;
        at.xy += vertexNormal.xy * half_px / k;
        if (tint.a > 0.0) colour = tint;
        if (vertexNormal.z > 0.0) {
            colour.a *= clamp((k / vertexNormal.z - 1.0) / 1.2, 0.0, 1.0);
        }
    } else if (kind == 2) {
        // Each shadow a hair farther than the last: where two overlap, only one darkens.
        z = min(0.5 + (first_shadow + float(gl_VertexID / 3)) * 5e-7, 0.999);
    } else if (kind >= 3) {
        z = dot(far.xyz, at) + far.w;
        if (kind == 3) {
            cell = vertexTexCoord;
        } else if (kind == 4) {
            vec2 way = vertexNormal.x * east + vertexNormal.y * north + vertexNormal.z * up;
            float size = length(way);
            way = size > 1e-4 ? way / size : vec2(0.0);
            nudge = (vec2(-way.y, way.x) * vertexTexCoord.x + way * vertexTexCoord.y) * grow;
            // Half a metre nearer, so a line shows on the wall it edges.
            z += 0.5 * far.z;
        } else {
            nudge = vec2(vertexNormal.x, -vertexNormal.y) * k;
        }
        z = clamp(z, -0.999, 0.49);
    }
    gl_Position = mvp * vec4(at, 1.0);
    gl_Position.xy += nudge * pixel * gl_Position.w;
    gl_Position.z = z * gl_Position.w;
}
"#;

const FS: &str = r#"#version 330
in vec4 colour;
in vec2 cell;
uniform vec4 glass;
out vec4 finalColor;
float band(float at, float from, float to, float soft) {
    return smoothstep(from - soft, from + soft, at) * (1.0 - smoothstep(to - soft, to + soft, at));
}
void main() {
    vec2 w = max(fwidth(cell), vec2(1e-4));
    vec3 c = colour.rgb;
    if (cell.x >= 0.0) {
        // A row of windows on each storey; too small to see, it blurs into a tint.
        float tall = mix(band(fract(cell.y), 0.32, 0.8, 0.6 * w.y), 0.45,
                         smoothstep(0.35, 0.8, w.y));
        float wide = mix(band(fract(cell.x), 0.09, 0.91, 0.6 * w.x), 0.82,
                         smoothstep(0.1, 0.25, w.x));
        c = mix(c, glass.rgb, tall * wide * glass.a);
    }
    finalColor = vec4(c, colour.a);
}
"#;

/// What the program is told a batch is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Flat = 0,
    Ribbon = 1,
    Shadow = 2,
    Solid = 3,
    Ink = 4,
    Tree = 5,
}

/// Closer than this (pixels per metre), every tree is drawn; farther out, fewer.
const ALL_TREES: f32 = 1.6;
/// Farther out than this, houses have no outline and no shadow: they'd be noise.
const INK_FROM: f32 = 0.75;
/// At most this many tiles are sent to the card in one frame.
const SENT_A_FRAME: usize = 2;

/// One batch on the card; `None` when it has nothing.
type OnCard = Option<Mesh>;

struct Drawing {
    areas: OnCard,
    thin: OnCard,
    roads: OnCard,
    shadows: OnCard,
    solids: OnCard,
    ink: OnCard,
    trees: OnCard,
    tree_shadows: OnCard,
}

impl Drawing {
    fn new(thread: &RaylibThread, mesh: &TileMesh) -> Self {
        let send = |b: &Batch| send(thread, b);
        Self {
            areas: send(&mesh.areas),
            thin: send(&mesh.thin),
            roads: send(&mesh.roads),
            shadows: send(&mesh.shadows),
            solids: send(&mesh.solids),
            ink: send(&mesh.ink),
            trees: send(&mesh.trees),
            tree_shadows: send(&mesh.tree_shadows),
        }
    }
}

fn send(thread: &RaylibThread, b: &Batch) -> OnCard {
    if b.is_empty() {
        return None;
    }
    let three = |v: &[[f32; 3]]| -> Vec<Vector3> {
        v.iter().map(|p| Vector3::new(p[0], p[1], p[2])).collect()
    };
    let at = three(&b.at);
    let push = three(&b.push);
    let extra: Vec<Vector2> = b.extra.iter().map(|p| Vector2::new(p[0], p[1])).collect();
    let colour: Vec<Color> = b
        .colour
        .iter()
        .map(|c| Color::new(c[0], c[1], c[2], c[3]))
        .collect();
    Mesh::gen_mesh(&at, &extra)
        .normals(&push)
        .colors(&colour)
        .build(thread)
        .inspect_err(|e| eprintln!("street map: a tile didn't reach the graphics card: {e}"))
        .ok()
}

/// Where the program's settings are.
struct Places {
    kind: i32,
    k: i32,
    u: i32,
    grow: i32,
    tint: i32,
    east: i32,
    north: i32,
    up: i32,
    pixel: i32,
    far: i32,
    first_shadow: i32,
    glass: i32,
}

/// The program, and the tiles on the card.
pub struct Card {
    shader: Shader,
    material: WeakMaterial,
    places: Places,
    /// Map metres to the window's points, this frame.
    transform: ffi::Matrix,
    tiles: HashMap<usize, (Weak<Tile>, Drawing)>,
    /// The campus's own tile: parking lots and the lane map's roads.
    campus: Option<Drawing>,
}

/// The view this frame, as the program wants it.
#[derive(Clone, Copy)]
pub struct Frame<'a> {
    pub look: &'a Illustrated,
    pub view: &'a View,
    pub vp: &'a Viewport,
    /// The window's scale: 1 at 1600 x 900.
    pub u: f32,
    /// The window's size in points.
    pub window: (f32, f32),
}

impl Card {
    /// Loads the program. Needs the window open. An error when the card refuses it.
    pub fn new(rl: &mut RaylibHandle, thread: &RaylibThread) -> Result<Self> {
        let shader = rl.load_shader_from_memory(thread, Some(VS), Some(FS));
        // SAFETY: reads the id of the default shader raylib loaded with the window.
        let default = unsafe { ffi::rlGetShaderIdDefault() };
        if shader.as_ref().id == default {
            bail!("the graphics card refused the map's program (GLSL 330)");
        }
        let at = |name| shader.get_shader_location(name);
        let places = Places {
            kind: at("kind"),
            k: at("k"),
            u: at("u"),
            grow: at("grow"),
            tint: at("tint"),
            east: at("east"),
            north: at("north"),
            up: at("up"),
            pixel: at("pixel"),
            far: at("far"),
            first_shadow: at("first_shadow"),
            glass: at("glass"),
        };
        let mut material = rl.load_material_default(thread);
        material.set_shader(&shader);
        Ok(Self {
            shader,
            material,
            places,
            transform: ffi::Matrix::default(),
            tiles: HashMap::new(),
            campus: None,
        })
    }

    /// The campus's own shapes, once they are read.
    pub fn set_campus(&mut self, thread: &RaylibThread, mesh: &TileMesh) {
        self.campus = Some(Drawing::new(thread, mesh));
    }

    /// Before drawing: sends new tiles to the card, a few a frame, and drops those the
    /// cache has forgotten.
    pub fn prepare(&mut self, thread: &RaylibThread, tiles: &[Arc<Tile>]) {
        self.tiles.retain(|_, (tile, _)| tile.strong_count() > 0);
        let mut sent = 0;
        for tile in tiles {
            if sent >= SENT_A_FRAME {
                break;
            }
            if let Some(mesh) = tile.take_mesh() {
                let drawing = Drawing::new(thread, &mesh);
                self.tiles
                    .insert(key(tile), (Arc::downgrade(tile), drawing));
                sent += 1;
            }
        }
    }

    /// The ground: woods, water, lots, paths, then every road's edge, then every road.
    pub fn ground(&mut self, _frame: &mut impl RaylibDraw, f: Frame, tiles: &[Arc<Tile>]) {
        self.begin(&f);
        let u = f.u;
        self.each(tiles, Kind::Flat, |d| &d.areas, 1.0);
        self.grow(0.0, None);
        self.each(tiles, Kind::Ribbon, |d| &d.thin, 1.0);
        self.grow(1.4 * u, Some(f.look.edge));
        self.each(tiles, Kind::Ribbon, |d| &d.roads, 1.0);
        self.grow(0.0, None);
        self.each(tiles, Kind::Ribbon, |d| &d.roads, 1.0);
        self.end();
    }

    /// What stands on it: shadows, buildings, trees.
    pub fn solids(&mut self, _frame: &mut impl RaylibDraw, f: Frame, tiles: &[Arc<Tile>]) {
        self.begin(&f);
        let k = f.view.scale.0 as f32;
        // SAFETY: rlgl state on the main thread, inside a frame; `end` puts it back.
        unsafe { ffi::rlEnableDepthTest() };
        let trees = ((k - 0.35) / (ALL_TREES - 0.35)).clamp(0.0, 1.0);
        if k >= INK_FROM {
            let mut before = 0.0;
            for t in tiles {
                let Some((_, d)) = self.tiles.get(&key(t)) else {
                    continue;
                };
                let buildings = d.shadows.as_ref().map(|m| *m.as_ref());
                let under_trees = d
                    .tree_shadows
                    .as_ref()
                    .map(|m| first(*m.as_ref(), TREE_SHADOW_CORNERS, trees));
                for mesh in [buildings, under_trees].into_iter().flatten() {
                    self.shader
                        .set_shader_value(self.places.first_shadow, before);
                    self.mesh(mesh, Kind::Shadow);
                    before += mesh.triangleCount as f32;
                }
            }
        }
        self.each(tiles, Kind::Solid, |d| &d.solids, 1.0);
        if k >= INK_FROM {
            self.grow((0.25 * k).clamp(0.45, 0.9) * f.u, None);
            self.each(tiles, Kind::Ink, |d| &d.ink, 1.0);
        }
        self.each(tiles, Kind::Tree, |d| &d.trees, trees);
        // SAFETY: as above.
        unsafe { ffi::rlDisableDepthTest() };
        self.end();
    }

    /// Draws what was waiting, then tells the program about this view.
    fn begin(&mut self, f: &Frame) {
        // SAFETY: rlgl calls on the main thread, inside a frame: the batch so far is
        // drawn under what comes next; both sides of a triangle count until `end`.
        unsafe {
            ffi::rlDrawRenderBatchActive();
            ffi::rlDisableBackfaceCulling();
        }
        let k = f.view.scale.0;
        let [east, north, up, _] = f.view.axes(f.vp);
        self.transform = transform(f.view, f.vp);
        let two = |p: map_core::view::ScreenPoint| Vector2::new(p.x as f32, p.y as f32);
        let p = &self.places;
        let s = &mut self.shader;
        s.set_shader_value(p.k, k as f32);
        s.set_shader_value(p.u, f.u);
        s.set_shader_value(p.east, two(east));
        s.set_shader_value(p.north, two(north));
        s.set_shader_value(p.up, two(up));
        s.set_shader_value(p.pixel, Vector2::new(2.0 / f.window.0, -2.0 / f.window.1));
        s.set_shader_value(p.far, farness(f.view, f.vp));
        s.set_shader_value(p.glass, colour(f.look.glass.alpha(230)));
    }

    fn end(&mut self) {
        // SAFETY: as in `begin`: raylib's own setting again.
        unsafe { ffi::rlEnableBackfaceCulling() };
    }

    fn grow(&mut self, px: f32, tint: Option<Rgba>) {
        self.shader.set_shader_value(self.places.grow, px);
        let tint = tint.map_or(Vector4::zero(), colour);
        self.shader.set_shader_value(self.places.tint, tint);
    }

    /// One kind of batch, of the campus and of every tile. `share`: how much of it.
    fn each(
        &mut self,
        tiles: &[Arc<Tile>],
        kind: Kind,
        pick: impl Fn(&Drawing) -> &OnCard,
        share: f32,
    ) {
        // The campus's lots go over the tiles' ground, its roads beside the tiles' own.
        let drawings = tiles
            .iter()
            .filter_map(|t| self.tiles.get(&key(t)).map(|(_, d)| d))
            .chain(&self.campus);
        let meshes: Vec<ffi::Mesh> = drawings
            .filter_map(|d| pick(d).as_ref())
            .map(|m| {
                if share < 1.0 {
                    first(*m.as_ref(), TREE_CORNERS, share)
                } else {
                    *m.as_ref()
                }
            })
            .filter(|m| m.vertexCount > 0)
            .collect();
        for mesh in meshes {
            self.mesh(mesh, kind);
        }
    }

    fn mesh(&mut self, mesh: ffi::Mesh, kind: Kind) {
        self.shader.set_shader_value(self.places.kind, kind as i32);
        // SAFETY: on the main thread, inside a frame; `mesh` is a view of one this struct
        // owns, with no more corners than it has, and the material uses our shader.
        unsafe { ffi::DrawMesh(mesh, *self.material.as_ref(), self.transform) };
    }
}

/// The first `share` of a batch of trees (or of their shadows), whole ones only: an even
/// thinning, as they are shuffled.
fn first(mut mesh: ffi::Mesh, corners_each: usize, share: f32) -> ffi::Mesh {
    let each = corners_each as i32;
    mesh.vertexCount = ((mesh.vertexCount / each) as f32 * share) as i32 * each;
    mesh.triangleCount = mesh.vertexCount / 3;
    mesh
}

fn key(tile: &Arc<Tile>) -> usize {
    Arc::as_ptr(tile) as usize
}

fn colour(c: Rgba) -> Vector4 {
    let part = |v: u8| f32::from(v) / 255.0;
    Vector4::new(part(c.r), part(c.g), part(c.b), part(c.a))
}

/// Map metres (east, north, up) to window points, as a matrix.
pub fn transform(view: &View, vp: &Viewport) -> ffi::Matrix {
    let [east, north, up, zero] = view.axes(vp).map(|p| (p.x as f32, p.y as f32));
    ffi::Matrix {
        m0: east.0,
        m4: north.0,
        m8: up.0,
        m12: zero.0,
        m1: east.1,
        m5: north.1,
        m9: up.1,
        m13: zero.1,
        m2: 0.0,
        m6: 0.0,
        m10: 0.0,
        m14: 0.0,
        m3: 0.0,
        m7: 0.0,
        m11: 0.0,
        m15: 1.0,
    }
}

/// How far a point is from the eye, as a row of numbers for the program: near the
/// middle of the view 0, everything that shows within -0.9 to 0.4 (beyond is the
/// shadows').
fn farness(view: &View, vp: &Viewport) -> Vector4 {
    let tilt = view.tilt;
    let [e, n, h] = tilt.farness();
    // From the middle of the view to its top edge, on the ground; and a tall tower.
    let half = vp.height / 2.0 / (view.scale.0 * tilt.squash);
    let span = half * tilt.rise * 1.5 + 90.0;
    let by = 0.65 / span;
    let middle = view.centre.x * e + view.centre.y * n;
    Vector4::new(
        (e * by) as f32,
        (n * by) as f32,
        (h * by) as f32,
        (-middle * by - 0.2) as f32,
    )
}
