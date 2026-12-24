# ros/view

## Overview

**RavenView: watching from outside.** The screens for laptops and browsers, in Bevy:
the developer window, the world sim (the digital twin) and the views in a browser. None
is a colcon package: each is its own Cargo workspace, built on a laptop, never on the car
(the Orin runs no graphics). The car's own screens are in [ros/hud](../hud/README.md).

## Subdirectories & Boundaries

| Package | What it is |
|---|---|
| [aav_dev_window](./aav_dev_window/README.md) | the developer window in Bevy, for laptops only: live on the simulator's topics, or with pretend data (`pixi run dev-window`). Outside colcon, so the car never builds it. Also the map editor and the test ladder's window (`pixi run ladder-window`; logic: [ladder-core](./aav_dev_window/crates/ladder-core/README.md)) |
| [aav_world](./aav_world/README.md) | the world sim in Bevy, for laptops only (the digital twin, step 4; `pixi run world`): every car on one campus, each in its colour, name and domain; attach to one for its lidar, voxels and follow camera. Watches the real car's domain (42) with no publishers. Outside colcon. Draws with the developer window's scene and panels ([world-view](./aav_dev_window/crates/world-view/README.md)); logic: [world-core](./aav_world/crates/world-core/README.md) |
| [aav_web_views](./aav_web_views/README.md) | the views in a browser (the digital twin, step 8; `pixi run web-views`): one Bevy app for wasm32, built twice (WebGPU with Bevy's Atmosphere, WebGL2 the fallback; the page's loader picks), the world, the lidar's cubes and the map on one canvas, in the web page's Views tab (`aav_web --views`). Built on a laptop, never on the car; outside colcon. Draws `world-view`'s `web` model |

## Invariants

- They only watch: the world sim has no publishers on the real car's domain (42).
- Never built on the car; outside colcon.

## Side Effects

- Opens windows (needs a screen); the views in a browser build into
  `aav_web_views/dist/` (not in git).

## Verification

- Run: `pixi run test` (the logic crates' `cargo test`), `pixi run rust-lint ros/view/aav_dev_window`.
