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

The sky itself is `sky-look`'s; where blades grow, winter's dress, trees and snow banks,
the road paint, the bulbs and the water map are `camera-core`'s (`lawn`, `winter`, `paint`, `season`, `water`: no
Bevy, tested in `tools/test.sh`).

## Interface

| Item | Does |
|---|---|
| `spawn_light(world, sim_world, pretty, season, sky, cameras, rotation, shadows, layers, root)` | the clear colour, the ambient, the shadow picture's size, each camera's sky, the sun. At night (the sun 6 degrees under the horizon) the ambient keeps a moonlight floor, a cool blue-grey (Ben, 5 Dec: "too dark"). Under the atmosphere, round sunset, the sun shines up to 100 times brighter into the air (the sky brightens as an eye adapts; the air already puts it out for the ground and the walls under the horizon), and at night the clear colour behind the air is the city's glow, a dark slate blue (`camera_core::sun::dusk`, `night_glow`; 6 Dec). In winter (`season` Christmas, pretty) the sun is neutral white and 1.3 times stronger and the daylight ambient 1.7 times (the light the snow throws back), as a camera balances for snow: the snow had come out the colour of sand (6 Dec: 172, 158, 143 at noon; now 187, 178, 170) |
| `Shadows::ravensim(pretty)`, `Shadows::browser(webgl2)` | the sun's cascades and biases: Ravensim's as before; the browser's reach 300 m (WebGL2: one cascade, 80 m) |
| `material::spawn_shape(world, shape, layers, parent, Dressing, files)` | one shape: its mesh (OBJ), its picture, bumps and grain, its material, dressed for the season (`camera_core::winter::Dress`: snow over the grass with green showing, white roofs, wet roads and kerbs; a crown is left to `christmas`) |
| `Dressing { graphics, season, derive_bumps, lane_paint }`, `Dressing::ravensim` | `derive_bumps`: bumps made from a picture with none of its own (the browser); `lane_paint`: the world's own `paint` and `edge` shapes left out |
| `markings::spawn(world, marks, layers, parent)` | the lane map's road paint (`SimWorld::markings`, from `lanes.yaml`): crisp, 6 mm over the road and a depth bias, no shadow. With `PaintPlugin` added (both apps), each line fades where it is under 2 pixels wide (`paint.wesl`), so a far lot's lines no longer shimmer (Ben, 5 Dec) |
| `signs::spawn(world, signs, layers, parent)` | the stop signs (`camera_core::stop_sign::placed`, from `campus.sdf`): a grey post, a white rim, a red octagon face with the white word STOP (6 Dec), a grey back, Ravensim's model's sizes |
| `street_lamps::{look, set_on, spawn_chunk, show_pools, spawn_lights, place_lights}` | the campus's street lamps (`camera_core::lamps`), drawn only: a chunk's posts and arms one mesh, its heads one mesh, warm emissive when on; a pool of light under each head (a soft disc added to the ground, no light: batched); a few real spot lights (no shadows) moved to the nearest lamps, whose pools they hide (6 Dec). Ravensim's cameras draw none |
| `Files`, `Disk` | where the files come from: the disk, or a `BTreeMap<PathBuf, Vec<u8>>` of fetched bytes; `Files::mesh` a mesh already read (the browser's scene chunks: no OBJ parsed), `None` by default |
| `material::Pictures` | each picture decoded once and shared by every shape that uses it (the browser draws the campus chunk by chunk) |
| `christmas::{spawn, twinkle, Lights}` | winter's trees (evergreens with snow on each tier, bare trees), snow banks along the kerbs (one smooth ridge each, 6 Dec); the trees' lights and their twinkle (a bare tree's on its limbs, not in the air round its summer crown, 6 Dec) |
| `grass::{spawn_field, plugins, ravensim_settings, browser_settings, wind, for_camera}` (feature `blades`) | bevy_grass's blades over a `camera_core::Lawn` |
| `water::{WaterPlugin, WaterMaterial, SkyGlow}` | the river and the canal, pretty: moving water with the sky in it by Fresnel (at most 25 %, the sky greyed, Bevy's own even sky sheen held back: a December river's dark blue-grey, Ben, 5 Dec); frozen at Christmas (the canal a skating surface, the river iced along its banks). `spawn_shape` uses it for a shape named `water` when the app added `WaterPlugin` (both do); its map, `textures/water_map.png`, beside the water's picture (`camera_core::water`); `spawn_light` sets `SkyGlow` |
| `facade::{FacadePlugin, FacadeMaterial, is_facade}` | Carleton's buildings, pretty: the wall the grey picture times the mesh's corner colours (each building's tint), the windows (the picture's alpha 0) dark glass, smooth, with the sky by Fresnel; a glass curtain wall's glass takes the tint; after dark (`Windows`, `set_windows`, from the views' time of day) a share of the windows lit warm, each window and each building its own (by its cell in the picture's repeat and its tint), emission only: none by day, and none in Ravensim's cameras, which never set it. `spawn_shape` uses it for the campus's facade meshes (`brick_punched`, `glass`...) when the app added `FacadePlugin` (both do). Simple: a plain material, alpha ignored |
| `ros_to_bevy()` | ROS's axes (z up) in Bevy's (y up): the root everything hangs under |

## Invariants

- **Reads no file itself**: everything through `Files`, so it runs in a browser.
- Bevy with `default-features = false`, never `3d`: the web build stays WebGPU-only or
  WebGL2-only.
- **Ravensim's look did not change** when its code moved here (5 Dec): `sim_cameras`
  on the campus, Christmas on, gave the same pictures before and after, pixel for pixel
  with `--grass off`, and within the blades' own run-to-run noise with them.
- **The simple pictures never change**: winter, the lane map's paint and made bumps are
  pretty only. Checked 5 Dec (winter, paint): `sim_cameras --graphics simple` on the
  campus, pixel for pixel the same before and after. Again 5 Dec (the water): the same on the new
  campus at the road, lot P4 and Bronson Avenue's bridge over the river. **Except the
  buildings, on purpose** (5 Dec, Ben: "make them look correct"): 49 of Carleton's
  buildings have their own colour, material, height and roof in every look, as the world
  itself; every other pixel stays the same (an empty `tools/campus_buildings.yaml` writes
  the campus byte for byte as before).
- A mesh's corner colours (OBJ `v x y z r g b`) multiply its picture in every look; snow
  drops them.
- The water's and the facades' shaders are WGSL-in-WESL, embedded
  (`embedded://world_look/water.wesl`, `facade.wesl`): no file read; they run on WebGPU and
  WebGL2 (uniforms all `vec4`).

## Verification

Its tests compile Bevy, so they are not in `tools/test.sh`:

```sh
cd ros/sim/aav_sim_cameras && cargo test -p world-look   # and sim_cameras' render tests
pixi run web-views                                        # the web builds compile it for wasm32
```
