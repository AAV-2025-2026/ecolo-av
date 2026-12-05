//! world_look::facade — Carleton's buildings (`facade.rs`): the wall the picture's grey
//! times the building's tint (the corner's colour); the windows, where the picture's alpha
//! is 0, dark glass: untinted (a glass curtain wall's: tinted), smooth, with the sky's
//! colour by Fresnel, as the water's. Forward only.

import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    mesh_view_bindings::{view, lights},
};
import bevy_pbr::render::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

struct Facade {
    /// The sky's colour (linear, its brightest 1); w: how bright its reflection is.
    sky: vec4<f32>,
    /// x: 1 if the glass takes the tint (a glass curtain wall), else 0.
    look: vec4<f32>,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> facade: Facade;

/// The sky seen along `r`: whiter at the horizon, its own colour higher up.
fn sky_along(r: vec3<f32>) -> vec3<f32> {
    // The world's up is +z in ROS; the scene hangs under a root turned to Bevy's +y.
    let height = clamp(r.y, 0.0, 1.0);
    let horizon = mix(facade.sky.rgb, vec3<f32>(1.0), 0.3);
    return mix(horizon, facade.sky.rgb, sqrt(height));
}

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    // The picture's alpha, times the corner's (1): 0 on glass, 1 on the wall.
    let glass = 1.0 - clamp(pbr_input.material.base_color.a, 0.0, 1.0);
    var tint = vec3<f32>(1.0);
@if(VERTEX_COLORS)
    tint = in.color.rgb;
    var own = pbr_input.material.base_color.rgb / max(tint, vec3<f32>(1e-3));
    if (facade.look.x > 0.5) {
        // A curtain wall's glass is the building's colour, darker: the sky adds the rest.
        own = pbr_input.material.base_color.rgb * 0.45;
    }
    let base = mix(pbr_input.material.base_color.rgb, own, glass);
    pbr_input.material.base_color = vec4<f32>(base, 1.0);
    pbr_input.material.perceptual_roughness = mix(pbr_input.material.perceptual_roughness, 0.08, glass);
    // Glass: 4 % straight on (F0 0.04; Bevy's 0.16 * reflectance^2).
    pbr_input.material.reflectance = mix(pbr_input.material.reflectance, vec3<f32>(0.5), glass);
    pbr_input.material.metallic = 0.0;

    var out: FragmentOutput;
    var colour = apply_pbr_lighting(pbr_input);
    // The sky, by Fresnel (Schlick's), as bright as the ambient light says the sky is.
    let n = pbr_input.N;
    let v = pbr_input.V;
    let r = reflect(-v, n);
    let cos_v = clamp(dot(n, v), 0.0, 1.0);
    let fresnel = 0.04 + 0.96 * pow(1.0 - cos_v, 5.0);
    let sky = sky_along(r) * lights.ambient_color.rgb * facade.sky.w * view.exposure;
    colour = vec4<f32>(colour.rgb + sky * fresnel * glass, 1.0);
    out.color = main_pass_post_lighting_processing(pbr_input, colour);
    return out;
}
