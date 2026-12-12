//! aav_web_views — the MAP view as the dash's bright campus map (`campus.rs`): the dash's own
//! program (hud-app's `ground/card.rs`) for Bevy, on WebGPU and WebGL2 alike. Each corner
//! comes from map-core's `mesh` with a `push` and an `extra` (its table); what must stay
//! readable at any zoom (a road's least width, an outline) is worked out here.
//!
//! What lies over what is the depth buffer's: the flat layers (ground, roads, route) each
//! have a depth of their own, all of them behind the buildings, whose depth is their real
//! one; so nothing depends on the order the tiles come in.

import bevy_pbr::render::{
    mesh_functions,
    mesh_view_bindings::view,
    view_transformations::position_world_to_clip,
};

struct Paint {
    /// x: pixels a metre; y: the window's scale (its smallest widths); z: extra pixels on
    /// each side (an outline's half width; a car arrow's size); w: pixels a metre as the
    /// dash counts them, for what fades in.
    scale: vec4<f32>,
    /// Alpha over 0: this colour instead of the corner's.
    tint: vec4<f32>,
    /// The windows' colour, and how much of it.
    glass: vec4<f32>,
    /// x: the shape (`Shape` in campus.rs); y: a flat layer's depth; z: how many of the
    /// trees (and their shadows) show, 0 to 1; w: 1 for a shadow (blended as the dash
    /// blends it).
    what: vec4<f32>,
    /// Ben's circle: the car (world); w: the radius in pixels, 0 with no car.
    car: vec4<f32>,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(0) var<uniform> paint: Paint;

const RIBBON: f32 = 1.0;
const SOLID: f32 = 2.0;
const INK: f32 = 3.0;
const TREE: f32 = 4.0;
const ARROW: f32 = 5.0;
/// The buildings' depths start here; every flat layer is below (farther).
const SOLIDS_FROM: f32 = 0.2;

struct Corner {
    @builtin(instance_index) instance_index: u32,
    @location(0) at: vec3<f32>,
    @location(1) push: vec3<f32>,
    @location(2) extra: vec2<f32>,
    @location(3) colour: vec4<f32>,
}

struct Pixel {
    @builtin(position) position: vec4<f32>,
    @location(0) colour: vec4<f32>,
    @location(1) cell: vec2<f32>,
    @location(2) world: vec3<f32>,
}

@vertex
fn vertex(in: Corner) -> Pixel {
    var out: Pixel;
    let model = mesh_functions::get_world_from_local(in.instance_index);
    let shape = paint.what.x;
    let k = paint.scale.x;
    let grow = paint.scale.z;
    // A step on the map as a step on the screen, pixels, y up.
    let half_view = view.viewport.zw * 0.5;
    let axes = mat3x3<f32>(
        (view.clip_from_world * model[0]).xyz,
        (view.clip_from_world * model[1]).xyz,
        (view.clip_from_world * model[2]).xyz,
    );
    var at = in.at;
    var nudge = vec2<f32>(0.0);
    out.colour = in.colour;
    out.cell = vec2<f32>(-1.0);
    if (shape == RIBBON) {
        let half_px = max(in.extra.x * k, in.extra.y * paint.scale.y) + grow;
        at = vec3<f32>(at.xy + in.push.xy * half_px / k, at.z);
        if (paint.tint.a > 0.0) {
            out.colour = paint.tint;
        }
        if (in.push.z > 0.0) {
            out.colour.a *= clamp((paint.scale.w / in.push.z - 1.0) / 1.2, 0.0, 1.0);
        }
    } else if (shape == SOLID) {
        out.cell = in.extra;
    } else if (shape == INK) {
        let way = (axes * in.push).xy * half_view;
        let size = length(way);
        let on = select(vec2<f32>(0.0), way / max(size, 1e-6), size > 1e-4);
        nudge = (vec2<f32>(-on.y, on.x) * in.extra.x + on * in.extra.y) * grow;
    } else if (shape == TREE) {
        // Each tree has its number, 0 to 1 (`extra`): an even thinning, whole trees only.
        nudge = select(vec2<f32>(0.0), in.push.xy * k, in.extra.x <= paint.what.z);
    } else if (shape == ARROW) {
        // Its own shape whatever the tilt: squashed, it would seem to point aside.
        let way = normalize((axes * vec3<f32>(1.0, 0.0, 0.0)).xy * half_view);
        nudge = (way * in.push.x + vec2<f32>(-way.y, way.x) * in.push.y) * grow;
    }
    if (paint.what.w > 0.5 && in.extra.x > paint.what.z) {
        // A shadow with no tree: every corner in one place, nothing to draw.
        at = vec3<f32>(0.0);
    }
    let world = mesh_functions::mesh_position_local_to_world(model, vec4<f32>(at, 1.0));
    out.world = world.xyz;
    var clip = position_world_to_clip(world.xyz);
    clip = vec4<f32>(clip.xy + nudge / half_view * clip.w, clip.zw);
    if (shape == SOLID || shape == INK || shape == TREE) {
        // Half a metre nearer (the camera sees 1000 m), so a line shows on its own wall.
        let nearer = select(0.0, 0.0005, shape == INK);
        clip.z = (SOLIDS_FROM + (0.9 - SOLIDS_FROM) * (clip.z / clip.w + nearer)) * clip.w;
    } else {
        clip.z = paint.what.y * clip.w;
    }
    out.position = clip;
    return out;
}

/// sRGB (the theme's colours) to linear (what the screen's surface takes).
fn linear(c: vec3<f32>) -> vec3<f32> {
    return select(
        pow((c + 0.055) / 1.055, vec3<f32>(2.4)),
        c / 12.92,
        c <= vec3<f32>(0.04045),
    );
}

fn band(at: f32, low: f32, high: f32, soft: f32) -> f32 {
    return smoothstep(low - soft, low + soft, at) * (1.0 - smoothstep(high - soft, high + soft, at));
}

@fragment
fn fragment(in: Pixel) -> @location(0) vec4<f32> {
    let w = max(fwidth(in.cell), vec2<f32>(1e-4));
    if (paint.car.w > 0.0) {
        // The car on the screen, in the framebuffer's pixels (as in.position).
        let clip = view.clip_from_world * vec4<f32>(paint.car.xyz, 1.0);
        let px = view.viewport.xy
            + (clip.xy / clip.w * vec2<f32>(0.5, -0.5) + 0.5) * view.viewport.zw;
        let away = distance(in.position.xy, px);
        let toward_camera = normalize(view.world_from_view[2].xyz);
        let in_front = dot(in.world - paint.car.xyz, toward_camera) > 0.5;
        if (in_front && away < paint.car.w) {
            let cell = vec2<u32>(in.position.xy) % vec2<u32>(2u);
            // The inside: one pixel in four kept (a ghost of the walls); the edge: half.
            let edge = away > paint.car.w * 0.8;
            if (!select(cell.x == 0u && cell.y == 0u, cell.x == cell.y, edge)) {
                discard;
            }
        }
    }
    var c = in.colour.rgb;
    if (in.cell.x >= 0.0) {
        // A row of windows on each storey; too small to see, it blurs into a tint.
        let tall = mix(
            band(fract(in.cell.y), 0.32, 0.8, 0.6 * w.y), 0.45, smoothstep(0.35, 0.8, w.y));
        let wide = mix(
            band(fract(in.cell.x), 0.09, 0.91, 0.6 * w.x), 0.82, smoothstep(0.1, 0.25, w.x));
        c = mix(c, paint.glass.rgb, tall * wide * paint.glass.a);
    }
    var a = in.colour.a;
    if (paint.what.w > 0.5) {
        // The dash blends in sRGB, the browser in linear: as dark over light ground.
        a = 1.0 - pow(1.0 - a, 2.2);
    }
    return vec4<f32>(linear(c), a);
}
