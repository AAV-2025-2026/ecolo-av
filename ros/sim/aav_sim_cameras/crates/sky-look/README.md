# sky-look

## Overview

**The pretty sky in Bevy**, shared by two programs in two Cargo workspaces
([screens in the browser](../../../../../docs/designs/2026-12-05_screens-in-the-browser.md), section 5):

| User | Sky |
|---|---|
| `sim_cameras` (this workspace) | flat, the skybox, or with `sun_time:=` the Atmosphere |
| `aav_web_views` (its own workspace) | WebGPU build: the Atmosphere; WebGL2 build: the skybox and fog |

Which sky is `camera-core::sky` (no Bevy, tested in `tools/test.sh`); this crate only
draws it.

## Interface

| Item | Does |
|---|---|
| `gpu_caps(adapter, device)` | what Bevy's adapter offers, as `camera_core::GpuCaps` |
| `set_sky(world, sky, base, sun, rotation, cameras)` | the cameras' sky: removes the old one, adds the new; returns the atmosphere's entity, if any |
| `dusk_air(dusk)` | round sunset (`camera_core::sun::dusk`) Bevy's Earth air with more ozone, its red more again: the top of the sky deep blue at dusk, not the dark red-brown Bevy's own air gave (6 Dec); by day Bevy's Earth as it is |
| `atmosphere`, `skybox_and_fog`, `sky_cube` | the pieces, as `sim_cameras` had them |
| `exposure()`, `sky_gain(sky)`, `SKY_GAIN` | the cameras' exposure, and how much they open up under the atmosphere |

## Invariants

- Bevy with `default-features = false`, never `3d`: the web build stays WebGPU-only or
  WebGL2-only (Bevy picks its GPU API when compiled).
- The look is `sim_cameras`' as it was on 4 Dec: moving it here changed no picture.
- **Dusk only** (6 Dec): with the sun 2 degrees up or more, the sky is as it was (noon's
  pictures the same before and after, but for the twinkling lights). Under it: the
  Atmosphere's air thickened (`dusk_air`), the skybox and fog turn to a dusk and a night
  (`camera_core::pretty::sky`, `haze_at`). The flat sky (simple) never changes.

## Verification

Its tests compile Bevy, so they are not in `tools/test.sh`:

```sh
cd ros/sim/aav_sim_cameras && cargo test -p sky-look   # and sim_cameras' render tests
pixi run web-views                                      # the web builds compile it for wasm32
```
