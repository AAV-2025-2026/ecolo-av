# rl-state

## Overview

Safe calls for the few rlgl settings raylib-rs doesn't wrap: the viewport, the
projection, the matrix stack, depth testing, culling, copying the window into a
framebuffer, and the default shader's id. raylib-rs only offers these as `unsafe` C calls;
this crate is the one place the raylib screens make them.

## Interface

| Function | Does |
|---|---|
| `flush` | draws what is batched, before a setting changes |
| `viewport` | the part of the window drawn into |
| `frustum` | a perspective projection, then back to the model-view matrix |
| `with_matrix` | pushes the matrix, runs the drawing, pops it |
| `rotate_z`, `translate`, `multiply` | change the current matrix |
| `depth_test`, `backface_culling` | on or off |
| `copy_window` | the window's picture so far into a framebuffer |
| `default_shader_id` | raylib's own shader: ours with this id was refused |

## Invariants

- Every call only changes rlgl's state; none reads or writes Rust memory.
- Each takes a drawing handle (`&mut impl RaylibDraw`): only the window's thread holds one,
  and only inside a frame, which is when rlgl allows these calls. `default_shader_id`
  takes the `RaylibHandle`: it needs the window open.
- `with_matrix` pops every matrix it pushes, in the same frame.
- Calls that depend on who owns a mesh, a shader or a string (`DrawMesh`,
  `WeakShader::from_raw`, `GetMonitorName`) stay beside their owner, with their own
  safety notes.

## Side Effects

OpenGL state, through rlgl.

## Verification

Built and linted with the screens: `cargo clippy -p rl-state`. It has no logic of its own
to test; the screens' `--screenshot` runs draw through it.
