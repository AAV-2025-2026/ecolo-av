//! world_look::water — the campus's water (`water.rs`): the Rideau River and the Rideau
//! Canal. Summer: a moving surface (ripples that fade before they shimmer), the sky's
//! colour by Fresnel, the sun's glint by Bevy's own lighting. Winter: the canal frozen, a
//! skating surface with snow patches; the river iced along its banks, dark and open in
//! the middle; the ponds under snow. Forward only.
//!
//! The mesh's picture coordinates are the map's metres (x east, y north): `water.rs` sets
//! them. The water map (`camera_core::water`): red, metres from a bank; green, the kind.

import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    mesh_view_bindings::{view, globals, lights},
};
import bevy_pbr::render::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

struct Water {
    /// The map: west, south (m), 1 / its width, 1 / its height (1 / m).
    place: vec4<f32>,
    /// The sky's colour (linear, its brightest 1); w: how bright its reflection is.
    sky: vec4<f32>,
    /// x: winter (1) or not (0); y: 1 with a map; z: the map's farthest (m).
    look: vec4<f32>,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> water: Water;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var map_texture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(102) var map_sampler: sampler;

const SNOW: vec3<f32> = vec3<f32>(0.82, 0.86, 0.92);
/// The most of the sky the water mirrors, at the lowest angle (Fresnel's 1 there).
const MOST_MIRROR: f32 = 0.42;
/// The grey-blue the mirrored sky is mixed towards: a December river's.
const GREY_SKY: vec3<f32> = vec3<f32>(0.36, 0.42, 0.45);

/// Dave Hoskins' hash: no sine, so the same on every GPU, however far from the origin.
fn hash12(p: vec2<f32>) -> f32 {
    var p3 = fract(vec3<f32>(p.x, p.y, p.x) * 0.1031);
    p3 = p3 + dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

/// Smooth value noise, 0 to 1.
fn noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash12(i);
    let b = hash12(i + vec2<f32>(1.0, 0.0));
    let c = hash12(i + vec2<f32>(0.0, 1.0));
    let d = hash12(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

/// Three octaves of it, 0 to 1.
fn fbm(p: vec2<f32>) -> f32 {
    return 0.5 * noise(p) + 0.3 * noise(p * 2.03 + 17.1) + 0.2 * noise(p * 4.01 + 41.7);
}

/// One wave's slope (d height / d x, d y) at `p`: wavelength `l` m, height `a` m, along
/// `dir`, at `speed` m/s; none once a pixel covers a quarter of it (`footprint`, m).
fn wave(p: vec2<f32>, dir: vec2<f32>, l: f32, a: f32, speed: f32, t: f32, footprint: f32) -> vec2<f32> {
    let k = 6.2831853 / l;
    let fade = clamp(1.0 - footprint * 4.0 / l, 0.0, 1.0);
    let d = normalize(dir);
    return d * (a * k * cos(k * (dot(d, p) - speed * t))) * fade;
}

/// The slope of the moving surface: four waves and some noise. `calm`: 1 still, 0 windy.
fn ripples(p: vec2<f32>, t: f32, footprint: f32, flow: vec2<f32>, calm: f32) -> vec2<f32> {
    // Warped a few metres by slow noise, so the waves never line up into stripes.
    let warp = vec2<f32>(fbm(p * 0.04), fbm(p * 0.04 + 9.3)) - 0.5;
    let q = p - flow * t + warp * 9.0;
    var s = wave(q, vec2<f32>(1.0, 0.31), 3.7, 0.018, 1.1, t, footprint);
    s += wave(q, vec2<f32>(-0.42, 1.0), 2.1, 0.016, 0.8, t, footprint);
    s += wave(q, vec2<f32>(0.83, -0.65), 1.1, 0.008, 0.6, t, footprint);
    s += wave(q, vec2<f32>(-0.9, -0.2), 0.55, 0.004, 0.45, t, footprint);
    // Gusts: patches rougher than the rest, drifting.
    let e = 0.35;
    let g = q * 0.9 + vec2<f32>(t * 0.13, -t * 0.07);
    let n = vec2<f32>(fbm(g + vec2<f32>(e, 0.0)) - fbm(g - vec2<f32>(e, 0.0)),
                      fbm(g + vec2<f32>(0.0, e)) - fbm(g - vec2<f32>(0.0, e)));
    let gust = 0.6 + 0.8 * fbm(p * 0.05 + vec2<f32>(t * 0.02, 0.0));
    let fine = clamp(1.0 - footprint * 4.0 / 1.5, 0.0, 1.0);
    return (s * gust + n * 0.25 * fine) * (1.0 - 0.6 * calm);
}

/// The sky seen along `r`: whiter at the horizon, its own colour higher up.
fn sky_along(r: vec3<f32>, up: vec3<f32>) -> vec3<f32> {
    let height = clamp(dot(r, up), 0.0, 1.0);
    let horizon = mix(water.sky.rgb, vec3<f32>(1.0), 0.15);
    return mix(horizon, water.sky.rgb, sqrt(height));
}

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    var p = vec2<f32>(0.0);
@if(VERTEX_UVS_A)
    p = in.uv;
    // Derivatives and the map first, while every pixel still runs the same code.
    let footprint = max(length(fwidth(p)), 1e-4);
    let dp1 = dpdx(in.world_position.xyz);
    let dp2 = dpdy(in.world_position.xyz);
    let duv1 = dpdx(p);
    let duv2 = dpdy(p);
    let m = textureSample(map_texture, map_sampler,
                          vec2<f32>((p.x - water.place.x) * water.place.z,
                                    1.0 - (p.y - water.place.y) * water.place.w));
    let up = normalize(pbr_input.world_normal);
    // The map's east and north in the world (a cotangent frame: no tangents needed).
    let dp2perp = cross(dp2, up);
    let dp1perp = cross(up, dp1);
    var east = dp2perp * duv1.x + dp1perp * duv2.x;
    var north = dp2perp * duv1.y + dp1perp * duv2.y;
    let scale = inverseSqrt(max(max(dot(east, east), dot(north, north)), 1e-20));
    east = east * scale;
    north = north * scale;

    let has_map = water.look.y > 0.5;
    // Metres from the bank, and the kind: 1 river, 2 canal, 3 pond. No map: a canal far
    // from any bank.
    let bank = select(1000.0, m.r * water.look.z, has_map);
    let kind = select(2.0, round(m.g * 3.0), has_map);
    let river = kind < 1.5;
    let pond = kind > 2.5;
    let t = globals.time;
    let winter = water.look.x > 0.5;

    // Summer's surface, and winter's open water in the river (calmer, darker).
    let flow = select(vec2<f32>(0.03, 0.02), vec2<f32>(0.35, 0.22), river);
    let calm = select(select(0.3, 0.6, pond), 0.0, river);
    var slope = ripples(p, t, footprint, flow, select(calm, 0.5, winter));
    // Shallow by the banks: the bottom shows a little, brown-green.
    let shallow = 1.0 - smoothstep(0.5, 6.0, bank);
    var body = mix(vec3<f32>(0.010, 0.024, 0.028), vec3<f32>(0.040, 0.048, 0.036), shallow);
    if (river) {
        // Deep teal-grey, the colour of the Ottawa under a winter sky.
        body = mix(vec3<f32>(0.011, 0.022, 0.024), vec3<f32>(0.048, 0.050, 0.038), shallow);
    }
    var roughness = 0.06;
    var mirror = 1.0;    // how much of the sky it shows: water all, ice some, snow none

    if (winter) {
        // The river freezes from its banks: a shelf 4 to 16 m wide, its edge ragged.
        let shelf = 4.0 + 12.0 * fbm(p * 0.03) + 1.5 * noise(p * 0.6);
        let frozen = select(1.0, step(bank, shelf), river);
        // Snow on the ice: patches blown about, banked along the edges. The canal is a
        // skating surface (the Rideau Canal Skateway): mostly bare and polished.
        let drift = fbm(p * 0.09 + 3.0) + 0.25 * noise(p * 0.9);
        let edge_snow = 1.0 - smoothstep(1.5, 3.5 + 2.0 * noise(p * 0.2), bank);
        var cover = select(smoothstep(0.66, 0.78, drift), smoothstep(0.30, 0.45, drift), pond || river);
        cover = max(cover, edge_snow);
        // Skate marks: faint long scratches, lighter where the ice is scraped.
        let along = vec2<f32>(dot(p, vec2<f32>(0.96, 0.28)), dot(p, vec2<f32>(-0.28, 0.96)));
        let scratch = noise(vec2<f32>(along.x * 0.15, along.y * 9.0)) * clamp(1.0 - footprint * 8.0, 0.0, 1.0);
        let ice = mix(vec3<f32>(0.30, 0.40, 0.46), vec3<f32>(0.52, 0.60, 0.66), 0.4 * fbm(p * 0.3) + 0.4 * scratch);
        let surface = mix(ice, SNOW, cover);
        // The river's open water ends in a grey rim of new ice.
        let rim = select(0.0, 1.0 - smoothstep(0.0, 1.2, shelf - bank), river) * frozen;
        let solid = mix(surface, vec3<f32>(0.22, 0.27, 0.30), rim * (1.0 - cover));
        // Open water in winter: near black under the ice's edge, a dimmer sky in it.
        body = mix(body * 0.4, solid, frozen);
        roughness = mix(0.08, mix(0.22, 0.85, cover), frozen);
        mirror = mix(0.6, 0.25 * (1.0 - cover), frozen);
        // Ice is flat; snow has gentle drifts.
        let e = 0.5;
        let bumps = vec2<f32>(fbm(p * 0.4 + vec2<f32>(e, 0.0)) - fbm(p * 0.4 - vec2<f32>(e, 0.0)),
                              fbm(p * 0.4 + vec2<f32>(0.0, e)) - fbm(p * 0.4 - vec2<f32>(0.0, e)));
        slope = mix(slope, bumps * 0.15 * cover, frozen);
    }

    let n = normalize(up - slope.x * east - slope.y * north);
    pbr_input.N = n;
    pbr_input.material.base_color = vec4<f32>(body, 1.0);
    pbr_input.material.perceptual_roughness = roughness;
    // Water's own: 2 % straight on (F0 0.02; Bevy's 0.16 * reflectance^2).
    pbr_input.material.reflectance = vec3<f32>(0.35);
    pbr_input.material.metallic = 0.0;
    // Bevy's own ambient (and the Atmosphere's environment) specular is one even sky
    // colour, which at a low angle washed the whole river pale blue; the sky by Fresnel
    // below is the water's mirror, so Bevy's is mostly held back.
    pbr_input.specular_occlusion = 0.3;

    var out: FragmentOutput;
    var colour = apply_pbr_lighting(pbr_input);
    // The sky, by Fresnel (Schlick's), as bright as the ambient light says the sky is.
    let v = pbr_input.V;
    let r = reflect(-v, n);
    let cos_v = clamp(dot(n, v), 0.0, 1.0);
    // Ben, 5 Dec: "too light blue". The Ottawa in December is dark blue-grey: its ripples
    // and its murk keep the sky's mirror to under half even at a low angle, and what it
    // shows of the sky is greyed by the water's own colour.
    let fresnel = min(0.02 + 0.98 * pow(1.0 - cos_v, 5.0), MOST_MIRROR);
    let seen = mix(sky_along(r, up), GREY_SKY, 0.45);
    let sky = seen * lights.ambient_color.rgb * water.sky.w * view.exposure;
    colour = vec4<f32>(colour.rgb + sky * fresnel * mirror, 1.0);
    out.color = main_pass_post_lighting_processing(pbr_input, colour);
    return out;
}
