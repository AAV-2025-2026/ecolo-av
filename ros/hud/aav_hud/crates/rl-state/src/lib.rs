//! Safe calls for the few rlgl settings raylib-rs doesn't wrap.
//!
//! The screens (hud, map, debug_hud) set the viewport, the projection, the matrix stack,
//! depth testing, culling and framebuffers between raylib's own draw calls. raylib-rs only
//! offers those as `unsafe` C calls. This crate is the one place that makes them:
//!
//! - every call is an rlgl state change: it reads or writes no Rust memory;
//! - rlgl needs it on the thread that opened the window, inside a frame. Each function takes
//!   a drawing handle (`&mut impl RaylibDraw`), which only that thread holds and only
//!   inside a frame, so the type system checks the rule;
//! - [`default_shader_id`] only needs the window open, so it takes the [`RaylibHandle`].
//!
//! A pushed matrix must be popped in the same frame: [`with_matrix`] does both.

use raylib::ffi;
use raylib::prelude::{RaylibDraw, RaylibHandle};

/// An OpenGL framebuffer's id; 0 is the window's own.
pub type FramebufferId = u32;

/// The window's own framebuffer.
pub const WINDOW: FramebufferId = 0;

// rlgl's names for the framebuffer targets and the colour bit (rlgl.h; raylib-rs leaves
// them out).
const RL_READ_FRAMEBUFFER: u32 = 0x8CA8;
const RL_DRAW_FRAMEBUFFER: u32 = 0x8CA9;
const RL_FRAMEBUFFER: u32 = 0x8D40;
const GL_COLOR_BUFFER_BIT: i32 = 0x4000;

/// Draws everything batched so far, so the settings that follow don't apply to it.
pub fn flush(_frame: &mut impl RaylibDraw) {
    // SAFETY: an rlgl state call; the handle proves the thread and the frame (above).
    unsafe { ffi::rlDrawRenderBatchActive() }
}

/// The part of the window drawn into, in pixels from the bottom left.
pub fn viewport(_frame: &mut impl RaylibDraw, x: i32, y: i32, width: i32, height: i32) {
    // SAFETY: as in `flush`.
    unsafe { ffi::rlViewport(x, y, width, height) }
}

/// A perspective projection, as glFrustum takes it; then back to the model-view matrix.
/// Inside `begin_mode3D`, which pushed the projection (`end_mode3D` pops it).
pub fn frustum(_frame: &mut impl RaylibDraw, [left, right, bottom, top, near, far]: [f64; 6]) {
    // SAFETY: as in `flush`.
    unsafe {
        ffi::rlMatrixMode(ffi::RL_PROJECTION as i32);
        ffi::rlLoadIdentity();
        ffi::rlFrustum(left, right, bottom, top, near, far);
        ffi::rlMatrixMode(ffi::RL_MODELVIEW as i32);
    }
}

/// Runs `draw` with the current matrix pushed, and pops it after: what `draw` turns or
/// moves stays inside.
pub fn with_matrix<D: RaylibDraw>(frame: &mut D, draw: impl FnOnce(&mut D)) {
    // SAFETY: as in `flush`; the pop below matches this push.
    unsafe { ffi::rlPushMatrix() }
    draw(frame);
    // SAFETY: as in `flush`.
    unsafe { ffi::rlPopMatrix() }
}

/// Turns what follows by `degrees` about the z axis.
pub fn rotate_z(_frame: &mut impl RaylibDraw, degrees: f32) {
    // SAFETY: as in `flush`.
    unsafe { ffi::rlRotatef(degrees, 0.0, 0.0, 1.0) }
}

/// Moves what follows by (x, y, z).
pub fn translate(_frame: &mut impl RaylibDraw, x: f32, y: f32, z: f32) {
    // SAFETY: as in `flush`.
    unsafe { ffi::rlTranslatef(x, y, z) }
}

/// Multiplies the current matrix by `by_columns`, a 4x4 matrix column after column.
pub fn multiply(_frame: &mut impl RaylibDraw, by_columns: &[f32; 16]) {
    // SAFETY: as in `flush`; rlgl reads 16 floats from the pointer, which the array has.
    unsafe { ffi::rlMultMatrixf(by_columns.as_ptr()) }
}

/// Depth testing on or off: on, nearer triangles hide farther ones.
pub fn depth_test(_frame: &mut impl RaylibDraw, on: bool) {
    // SAFETY: as in `flush`.
    unsafe {
        if on {
            ffi::rlEnableDepthTest();
        } else {
            ffi::rlDisableDepthTest();
        }
    }
}

/// Back-face culling on (raylib's setting) or off (both sides of a triangle drawn).
pub fn backface_culling(_frame: &mut impl RaylibDraw, on: bool) {
    // SAFETY: as in `flush`.
    unsafe {
        if on {
            ffi::rlEnableBackfaceCulling();
        } else {
            ffi::rlDisableBackfaceCulling();
        }
    }
}

/// Copies the window's picture so far into the framebuffer `into`, `width` x `height`
/// pixels (the same size as the window's, as a copy from a multisampled one needs), then
/// binds the window's again, as raylib expects.
pub fn copy_window(frame: &mut impl RaylibDraw, into: FramebufferId, width: i32, height: i32) {
    flush(frame);
    // SAFETY: as in `flush`.
    unsafe {
        ffi::rlBindFramebuffer(RL_READ_FRAMEBUFFER, WINDOW);
        ffi::rlBindFramebuffer(RL_DRAW_FRAMEBUFFER, into);
        ffi::rlBlitFramebuffer(
            0,
            0,
            width,
            height,
            0,
            0,
            width,
            height,
            GL_COLOR_BUFFER_BIT,
        );
        ffi::rlBindFramebuffer(RL_FRAMEBUFFER, WINDOW);
    }
}

/// The id of the shader raylib loaded with the window: a shader of ours with this id is one
/// the graphics card refused (raylib fell back to its default).
pub fn default_shader_id(_window: &RaylibHandle) -> u32 {
    // SAFETY: reads an id rlgl set when the window opened, which the handle proves.
    unsafe { ffi::rlGetShaderIdDefault() }
}
