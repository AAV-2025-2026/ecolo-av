# world-look

## Overview

**Ravensim's pretty world in Bevy**, shared by two programs in two Cargo workspaces, so
the campus in a browser looks like Ravensim's own window (Ben, 5 Dec: "I would love it if
it looked like Ravensim with snow and grass and all that stuff"):

| User | Files from | Grass blades |
|---|---|---|
| `sim_cameras` (this workspace) | the disk (`Disk`) | yes (feature `blades`) |
| `aav_web_views`, WebGPU build | what the browser fetched from `/views/assets/` (a map of bytes) | yes (60 m round the camera, bevy_grass's `MEDIUM`) |
| `aav_web_views`, WebGL2 build | the same | no: no compute shaders |

The sky itself is `sky-look`'s; where blades grow, the snow caps and the bulbs are
`camera-core`'s (no Bevy, tested in `tools/test.sh`).

## Interface

| Item | Does |
|---|---|
| `spawn_light(world, sim_world, pretty, sky, cameras, rotation, shadows, layers, root)` | the clear colour, the ambient, the shadow picture's size, each camera's sky, the sun |
| `Shadows::ravensim(pretty)`, `Shadows::browser(webgl2)` | the sun's cascades and biases: Ravensim's as before; the browser's reach 300 m (WebGL2: one cascade, 80 m) |
| `material::spawn_shape(world, shape, layers, parent, graphics, snow, files)` | one shape: its mesh (OBJ), its picture, bumps and grain, its material |
| `Files`, `Disk` | where the files come from: the disk, or a `BTreeMap<PathBuf, Vec<u8>>` of fetched bytes |
| `christmas::{snowy, spawn, twinkle, Lights}` | snow on grass, roofs and crowns; the trees' lights and their twinkle |
| `grass::{spawn_field, plugins, ravensim_settings, browser_settings, wind, for_camera}` (feature `blades`) | bevy_grass's blades over a `camera_core::Lawn` |
| `ros_to_bevy()` | ROS's axes (z up) in Bevy's (y up): the root everything hangs under |

## Invariants

- **Reads no file itself**: everything through `Files`, so it runs in a browser.
- Bevy with `default-features = false`, never `3d`: the web build stays WebGPU-only or
  WebGL2-only.
- **Ravensim's look did not change** when its code moved here (5 Dec): `sim_cameras`
  on the campus, Christmas on, gave the same pictures before and after, pixel for pixel
  with `--grass off`, and within the blades' own run-to-run noise with them.

## Verification

Its tests compile Bevy, so they are not in `tools/test.sh`:

```sh
cd ros/sim/aav_sim_cameras && cargo test -p world-look   # and sim_cameras' render tests
pixi run web-views                                        # the web builds compile it for wasm32
```
