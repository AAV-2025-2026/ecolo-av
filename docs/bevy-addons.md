# Bevy add-ons for the twin's screens

A survey of Bevy add-ons for the digital twin's screens (3 Dec): what each would give us, its
licence, whether it runs on **Bevy 0.20** (ours), and whether it runs in a browser on **WebGL2**
(step 8 of [the digital twin design](designs/2026-12-03_digital-twin.md)). Nothing here is in a
build yet: this page only picks.

The screens it is for:

| Screen | Where |
|---|---|
| The developer window and its `world-view` crate | `ros/view/aav_dev_window` |
| The world sim | `ros/view/aav_world` |
| The simulated cameras (`graphics:=pretty`: `bevy_grass`, Skybox, DistanceFog) | `ros/sim/aav_sim_cameras` |
| The views in a browser (step 8, not built) | `ros/view/aav_web_views` |

## The short version

| Verdict | What | Why |
|---|---|---|
| **use** | `ewebsock` | the WebSocket for step 8, one API on the desktop and in the browser |
| **use** | Bevy's own picking, gizmos, infinite grid, camera controllers | built in to 0.20, run on WebGL2, no new crate |
| **use** | `bevy_egui`, `bevy-inspector-egui` | we already use `bevy_egui` 0.43; the inspector matches it |
| **use** | Bevy's `Atmosphere` (the desktop and the browser's WebGPU build) and volumetric fog (desktop only) | a real sky and sun for `graphics:=pretty` and the browser views; Atmosphere needs compute shaders, so the WebGL2 build keeps the skybox |
| **maybe** | `bevy_water`, `bevy_panorbit_camera`, `bevy_gaussian_splatting`, `bevy_vector_shapes`, `bevy_mod_outline` | on 0.20 and useful, but each solves a want, not a need |
| **maybe** | Rerun's web viewer | a strong recorder and debug view, but a second app beside ours, not step 8 |
| **skip** | `bevy_feronia`, `bevy-clipmap`, `bevy_points`, `bevy_polyline`, `bevy_atmosphere`, `bevy_mod_picking`, `bevy_hanabi`, SSR | not on 0.20 yet, replaced by Bevy's own, or no WebGL2 |

**The rule for WebGL2:** no compute shaders and no storage buffers. That rules out the atmosphere,
the grass, particles and SSR in the browser. The browser views stay plain: gizmos, meshes,
`DistanceFog`, a `Skybox` picture.

## (a) Sky, sun, water, fog, reflections

| Add-on | Licence | Bevy 0.20? | WebGL2? | For us | Verdict |
|---|---|---|---|---|---|
| Bevy `Atmosphere` (built in) | MIT / Apache-2.0 | yes | **no**: needs compute shaders (`bevy_pbr` `atmosphere/mod.rs` refuses to load without them) | a sky and sun from the time of day, for `graphics:=pretty` | **used** (4 Dec): `graphics:=pretty` and `sun_time:=` ([own-simulator.md](own-simulator.md#a-real-sky-bevys-atmosphere-and-sun_time-4-dec)); runs on lavapipe too. **And in the browser** (5 Dec): the views' WebGPU build, 60 fps in Chrome on an M4 Max ([screens in the browser](designs/2026-12-05_screens-in-the-browser.md)); one setup for both, `sky-look` |
| Bevy `VolumetricFog` (built in) | MIT / Apache-2.0 | yes | in Bevy's web examples; untested by us | light shafts and haze in the sim cameras, to test the camera models | **tried, left out** (4 Dec): cheap (1.4 ms a round), but with the atmosphere it darkened the sky |
| Bevy `DistanceFog`, `Skybox` (built in) | MIT / Apache-2.0 | yes (we use both) | yes | stay as they are; the browser's sky | **use** (already) |
| Bevy screen-space reflections (built in) | MIT / Apache-2.0 | yes | **no**: Bevy's docs say WebGL2's depth sampling breaks it | wet roads | **skip**: costly, and wet roads aren't a test we run |
| [`bevy_water`](https://github.com/Neopallium/bevy_water) 0.20.0 | MIT OR Apache-2.0 | yes | yes (its demo has a WebGL build) | the Rideau River and canal on the campus model | **maybe**: pretty, but the car never drives on water |
| [`bevy_atmosphere`](https://github.com/JonahPlusPlus/bevy_atmosphere) 0.13 | MIT OR Apache-2.0 | no (0.16) | - | a procedural sky | **skip**: Bevy's own Atmosphere replaced it |
| [`bevy_volumetric_clouds`](https://github.com/evroon/bevy-volumetric-clouds) 0.2 | MIT | no (0.18) | - | clouds | **skip** |

## (b) Foliage, trees, terrain

| Add-on | Licence | Bevy 0.20? | WebGL2? | For us | Verdict |
|---|---|---|---|---|---|
| [`bevy_grass`](https://github.com/GEMI/bevy-grass) 0.20.6 | MIT | yes (we use it) | **no**: storage buffers in the vertex shader; WebGPU only | the grass in `graphics:=pretty` | **use** (already, desktop only) |
| [`bevy_feronia`](https://github.com/NicoZweifel/bevy_feronia) 0.8.4 | MIT OR Apache-2.0 | **no** (0.18) | not checked | trees and bushes on the campus | **skip for now**: look again when it reaches 0.20 |
| [`bevy-clipmap`](https://github.com/kirillsurkov/bevy-clipmap) 1.0.4 | MIT | **no** (crates.io 0.18, git 0.19) | not checked | terrain from a height map, levels of detail | **skip**: the campus is nearly flat; our 64 m chunks already cover it |
| [`bevy_procedural_tree`](https://github.com/Affinator/bevy_procedural_tree) 0.4 | MIT OR Apache-2.0 | no (0.19) | not checked | trees from a seed | **skip for now** |

## (c) Picking, gizmos, cameras

| Add-on | Licence | Bevy 0.20? | WebGL2? | For us | Verdict |
|---|---|---|---|---|---|
| Bevy picking (`MeshPickingPlugin`, built in) | MIT / Apache-2.0 | yes | yes | click a thing or a lane to see its numbers | **use** |
| Bevy gizmos (built in) | MIT / Apache-2.0 | yes (the dev window draws the plan with them) | yes | lines, plans, arrows | **use** (already) |
| Bevy infinite grid (`bevy_dev_tools`, built in) | MIT / Apache-2.0 | yes | yes | a metre grid under the car on the stands | **use** |
| Bevy camera controllers (`free_camera`, `pan_orbit_camera` features, built in) | MIT / Apache-2.0 | yes | yes | orbit the car; fly over the campus | **use**: try first |
| [`bevy_panorbit_camera`](https://github.com/Plonq/bevy_panorbit_camera) 0.36 | MIT OR Apache-2.0 | yes | yes (input only) | the same, with smoothing and egui-aware input | **maybe**: only if Bevy's own falls short |
| [`bevy_mod_outline`](https://github.com/komadori/bevy_mod_outline) 0.14 | MIT OR Apache-2.0 | yes | not checked | outline the picked thing | **maybe** |
| [`bevy_editor_cam`](https://github.com/aevyrie/bevy_editor_cam), [`transform-gizmo-bevy`](https://github.com/urholaukkarinen/transform-gizmo) | MIT OR Apache-2.0 | no (0.19) | - | a CAD camera; drag handles | **skip**: the views only watch, they don't move things |
| [`bevy_mod_picking`](https://github.com/aevyrie/bevy_mod_picking) | MIT OR Apache-2.0 | no (0.14) | - | - | **skip**: moved into Bevy |

## (d) Point clouds and many instances

| Add-on | Licence | Bevy 0.20? | WebGL2? | For us | Verdict |
|---|---|---|---|---|---|
| Bevy automatic instancing (built in) | MIT / Apache-2.0 | yes | yes | the 3,000 voxel cubes: one mesh, one material, one draw call | **use** |
| [`bevy_gaussian_splatting`](https://github.com/mosure/bevy_gaussian_splatting) 9.0.1 | MIT OR Apache-2.0 | yes | yes (its README: WebGL2 and WebGPU) | a photo-real campus from a splat capture, later | **maybe**: a future look, not a need |
| [`bevy_vector_shapes`](https://github.com/james-j-obrien/bevy_vector_shapes) 0.14 | MIT OR Apache-2.0 | yes | wasm builds; WebGL2 not checked | thick lines and discs (lanes, the stop zone) | **maybe**: if gizmo lines are too thin on a big screen |
| [`bevy_points`](https://github.com/mattatz/bevy_points) 0.10 | MIT | no (0.18) | - | lidar points as sized dots | **skip for now**: a mesh of points in our own material does the same |
| [`bevy_polyline`](https://github.com/fslabs/bevy_polyline) 0.14 | MIT OR Apache-2.0 | no (0.18) | - | wide lines | **skip**: `bevy_vector_shapes` is on 0.20 |
| [`bevy_hanabi`](https://github.com/djeedai/bevy_hanabi) 0.20 | MIT OR Apache-2.0 | yes | **no** (compute shaders; WebGPU only) | rain, dust | **skip** |

## (e) egui and inspectors

| Add-on | Licence | Bevy 0.20? | WebGL2? | For us | Verdict |
|---|---|---|---|---|---|
| [`bevy_egui`](https://github.com/vladbat00/bevy_egui) 0.43 | MIT | yes (we use it; egui 0.36) | yes (live wasm demo) | every panel | **use** (already) |
| [`bevy-inspector-egui`](https://github.com/jakobhellermann/bevy-inspector-egui) 0.38 | MIT OR Apache-2.0 | yes (needs `bevy_egui` 0.43, as ours) | yes | see and tune any entity, live; behind a debug key | **use** (desktop, debug builds) |
| [`bevy_mod_debugdump`](https://github.com/jakobhellermann/bevy_mod_debugdump) 0.17 | MIT OR Apache-2.0 | yes | n/a (a tool) | draw the systems' schedule, for the docs | **maybe** |
| [`iyes_perf_ui`](https://github.com/IyesGames/iyes_perf_ui), [`bevy_screen_diagnostics`](https://github.com/laundmo/bevy_screen_diagnostics) | MIT OR Apache-2.0 | no (0.16) | - | an FPS overlay | **skip**: Bevy's `fps_overlay` is built in |

## (f) Browser-ready pieces (step 8)

| Add-on | Licence | Bevy 0.20? | WebGL2? | For us | Verdict |
|---|---|---|---|---|---|
| [`ewebsock`](https://github.com/rerun-io/ewebsock) 0.8.0 | MIT OR Apache-2.0 | no Bevy dependency | yes (native and wasm, one API) | `/ws/views`, the views' only link to the Orin | **use** (as the design says) |
| Bevy's `webgl2` feature (built in) | MIT / Apache-2.0 | yes | yes | the build of `aav_web_views` | **use** |
| [`bevy_asset_loader`](https://github.com/NiklasEi/bevy_asset_loader) 0.28 | MIT OR Apache-2.0 | yes | yes | wait for the map chunks and meshes before showing a view | **maybe**: a loading screen we could write in 30 lines |
| [`bevy_web_asset`](https://github.com/johanhelsing/bevy_web_asset) 0.11 | MIT OR Apache-2.0 | no (0.16) | - | load assets from a URL | **skip**: in the browser Bevy already loads over HTTP from the page's own server |

## (g) Rerun's viewer instead of step 8?

| | Rerun web viewer | Our Bevy views (step 8) |
|---|---|---|
| Licence | MIT OR Apache-2.0 (`rerun` 0.45, `@rerun-io/web-viewer` 0.45) | ours |
| In a browser | yes: WebGPU, falls back to WebGL | WebGL2 |
| Shows | points, images, transforms, plots, over time; scrub back | the same world as the dev window, the same code (`world-view`) |
| ROS | reads MCAP recordings; live needs our own logger on the Orin | `aav_web` already reads ROS |
| Shares code with the dev window | no (its egui 0.38 ≠ our 0.36) | yes |

**Verdict: maybe, as a tool, not as step 8.** Rerun is very good for looking back at a drive (scrub a
recording, plots beside the lidar). But it is a second app with its own look; step 8's point is the
same `world-view` code on the desktop and in the browser. Worth a separate trial: open a recorded
MCAP in Rerun and compare with the dev window's replay.

## How this was checked (3 Dec)

* The crates were picked from [bevy.org/assets](https://bevy.org/assets/) and Bevy's own crates.
* Version, licence and `bevy` requirement: the latest release on [crates.io](https://crates.io/)
  (its `Cargo.toml`). "No (0.18)" means the latest release needs Bevy 0.18.
* WebGL2: each crate's README, or Bevy 0.20.1's source (`bevy_pbr`) and its
  [examples list](https://github.com/bevyengine/bevy/blob/v0.20.1/Cargo.toml). Nothing was built
  for wasm: "yes" is what the authors say, untested by us.
* When we add one, it gets a row in [Acknowledgements](acknowledgements.md) in the same commit.
