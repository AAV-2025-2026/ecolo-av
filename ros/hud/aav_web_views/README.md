# aav_web_views

## Overview

The views in a browser (the digital twin, step 8;
[the design, section 10](../../../docs/designs/2026-12-03_digital-twin.md#10-the-views-in-a-browser-step-8-ben-3-dec)):
one Bevy app built for **wasm32 and WebGL2**, served by the Orin's web page
(`aav_web --views`) and shown in its **Views** tab. Any laptop at the car opens it; nothing
to install.

```text
  Orin: aav_web --views DIR --views-assets maps/campus
     ROS ──▶ /ws/views (frames, read only) ─┐
     files ─▶ /views/, /views/assets/ ──────┤
                                            ▼
  browser: the Views tab = an iframe of /views/: one canvas, three viewports
  ┌──────────────────────────┬──────────────┐
  │ WORLD: the campus model,  │ LIDAR: cubes │
  │ the car, the plan, the    ├──────────────┤
  │ things, the cubes         │ MAP          │
  └──────────────────────────┴──────────────┘
```

**One canvas, three viewports** (the spike, 3 Dec): two Bevy windows on two canvases
panic in wgpu's WebGL2 backend ("Fallback system failed to choose present mode"), in
Safari and in Chrome alike. One canvas `#views` with three cameras works in both.

## Interface

| File | What |
|---|---|
| `src/main.rs` | the Bevy app: three cameras on three viewports; draws `world_view::view::ViewModel` (the logic, tested there) |
| `src/ws_feed.rs` | `WsFeed`, the `ViewFeed`: `/ws/views` (`ewebsock`) and the files; tries again every 2 s |
| `src/assets.rs` | the campus model's files over HTTP (`ehttp`): `chunks/chunks.yaml`, the coarse chunks near the car, `campus.osm`, 12 small meshes |
| `index.html` | the page: the canvas, the views' names, a status line |
| `dist/` | what `pixi run web-views` builds (not in git): the page, the JS glue, the wasm, each gzipped beside it |
| `src/spike.rs`, `spike.html` | step 0 of [screens in the browser](../../../docs/designs/2026-12-05_screens-in-the-browser.md#measured-step-0), a measurement spike: egui, text, the tone-mapping tables, a demo orbit and a frame counter; with `webgpu`, Bevy's Atmosphere. Only with the `spike` feature |
| `dist-spike/` | what `tools/web_views_spike.sh` builds (not in git): `webgpu/` and `webgl2/` |

| Command | Does |
|---|---|
| `pixi run web-views` | builds `dist/` on a laptop (about 1-4 min; 6.7 MB gzipped on 3 Dec) |
| `pixi run -e webviews tools/web_views_spike.sh [--serve]` | step 0's two builds and their sizes; `--serve`: `http://localhost:8799/webgpu/` and `/webgl2/`, the campus model from `--maps DIR` |
| `pixi run web-views --to-orin [HOST]` | builds, then copies `dist/` to `HOST:~/aav/web-views/` (`aav-orin`) |
| `ros2 launch aav_hud web.launch.py views:=DIR views_assets:=maps/campus` | serves it; open `http://HOST:8780/#views` |

| View | Shows |
|---|---|
| WORLD | the campus model (road, kerbs, paint, lots, buildings, water), the lane lines, the car (white box and arrow), the plan (green), the things (boxes in their kind's colours), the cubes; a chase camera |
| LIDAR | the cubes from above the car, its way up: grey still, orange moving (inside a moving thing) |
| MAP | the coarse chunks' saved map (roads light), the lanes, the car, north up, 300 m |

## Invariants

- **Built on a laptop, never on the car**: its own Cargo workspace, no `package.xml`, so
  colcon and the Orin never compile Bevy. The Orin only serves files.
- **Read only**: it sends nothing on `/ws/views`; `aav_web` ignores anything it gets.
- **No threads, no files**: `world-view`'s `web` feature (no rclrs, no file reads, no
  `rayon`); no `SharedArrayBuffer`, so no special page headers.
- WebGL2 only by default: no compute shaders, no storage buffers (`docs/bevy-addons.md`).
  Bevy picks its GPU API when compiled: the `webgpu` feature replaces `webgl2` (step 0's
  spike; step 1 makes both builds).
- Under 10 MB gzipped (`tools/tests/test_web_views.py`).

## Verification

```sh
pixi run web-views                                         # builds; prints the size
pixi run python3 -m pytest tools/tests/test_web_views.py   # under 10 MB gzipped
```

Seen 3 Dec on the virtual car (domain 140, this computer only), in Safari and in Chrome
(headless): the three views live, 46 chunks, 12 meshes, about 1,900 cubes and 10 things;
the pose 33 ms behind `/localization/odom/global` at the socket (median, 95 % under 67 ms),
the car parked. Not checked on the Orin yet.
