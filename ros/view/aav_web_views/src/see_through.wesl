//! aav_web_views — the MAP view's blocks (`blocks.rs`): Bevy's unlit standard material
//! (the walls' and roofs' colours are the mesh's), with Ben's circle: a block's pixels in
//! front of the car and within `car.w` pixels of it on the screen are mostly left out (a
//! screen-door dither, one pixel in four kept, a softer ring at the edge), so the car and
//! its lane show through. Opaque all the same: the depth buffer orders the blocks, no
//! sorting, on WebGPU and WebGL2 alike.

import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    mesh_view_bindings::view,
};
import bevy_pbr::render::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::main_pass_post_lighting_processing,
};

struct SeeThrough {
    /// The car (world, Bevy's axes); w: the circle's radius, physical pixels.
    car: vec4<f32>,
    /// x: 1 with a car, 0 without.
    on: vec4<f32>,
}

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> see: SeeThrough;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    let pbr_input = pbr_input_from_standard_material(in, is_front);
    if (see.on.x > 0.5) {
        // The car on the screen, in the framebuffer's pixels (as in.position).
        let clip = view.clip_from_world * vec4<f32>(see.car.xyz, 1.0);
        let ndc = clip.xy / clip.w;
        let px = view.viewport.xy + (ndc * vec2<f32>(0.5, -0.5) + 0.5) * view.viewport.zw;
        let d = distance(in.position.xy, px);
        // In front: nearer the camera than the car, along the view.
        let toward_camera = normalize(view.world_from_view[2].xyz);
        let in_front = dot(in.world_position.xyz - see.car.xyz, toward_camera) > 0.5;
        if (in_front && d < see.car.w) {
            let cell = vec2<u32>(in.position.xy) % vec2<u32>(2u);
            let edge = d > see.car.w * 0.8;
            // The inside: one pixel in four kept (a ghost of the walls); the edge: half.
            let keep = select(cell.x == 0u && cell.y == 0u, cell.x == cell.y, edge);
            if (!keep) {
                discard;
            }
        }
    }
    var out: FragmentOutput;
    out.color = main_pass_post_lighting_processing(pbr_input, pbr_input.material.base_color);
    return out;
}
