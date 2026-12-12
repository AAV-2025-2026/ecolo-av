//! world_look::markings — the road paint (`markings.rs`): Bevy's standard lighting, then
//! the line faded where it is thinner than a pixel or two on the screen, so far-off lines
//! (the lots' rows of stalls, Ben, 5 Dec: "hard to look at") blend into the road instead of
//! crawling. Forward only; blended.

import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

struct Paint {
    /// x: the narrowest line's width, m; y: how many pixels it must span to show whole.
    look: vec4<f32>,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> paint: Paint;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    // The metres of road one pixel spans here, the most along any way (low angles: long).
    let dx = dpdx(in.world_position.xyz);
    let dy = dpdy(in.world_position.xyz);
    let span = max(length(dx), length(dy));
    let coverage = clamp(paint.look.x / max(span * paint.look.y, 1e-5), 0.0, 1.0);
    var out: FragmentOutput;
    var colour = apply_pbr_lighting(pbr_input);
    colour = vec4<f32>(colour.rgb, colour.a * coverage * coverage);
    out.color = main_pass_post_lighting_processing(pbr_input, colour);
    return out;
}
