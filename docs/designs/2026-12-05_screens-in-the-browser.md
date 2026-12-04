# Every debug screen in the browser

* **Author:** Ben Woodhead
* **Status:** Proposed
* **Date:** 2026-12-05
* **Builds on:** [the digital twin](2026-12-03_digital-twin.md) (step 8, the views in a browser),
  [web screens](2026-11-27_web-screens.md), [Bevy add-ons](../bevy-addons.md), [map tiles](../map-tiles.md)

---

## Overview

Ben, 5 Dec: "Basically we want the same functionality as what we have in stand alone debug gui
all ported over to webassembly. Except for the actual car hud and maps."

Every Bevy debug screen runs in a browser: one wasm app, served by `aav_web` on the Orin or on
a laptop. The browser draws. The Orin only serves files and data.

```text
  laptop or Orin: aav_web (axum)                      any browser on the car's network
  ┌─────────────────────────────────┐                 ┌────────────────────────────────┐
  │ /views/       the app (2 builds) │ ── HTTP ──────▶ │ loader: WebGPU? ─yes─▶ pretty  │
  │ /maps/        chunk files        │ ── HTTP ──────▶ │                  └no─▶ WebGL2  │
  │ /ws/car/<d>   one car's live data│ ── WebSocket ─▶ │ [car: the real car (42) ▼]     │
  │ /api/cars     who is heard       │                 │ WORLD · DEVELOPER · EDITOR ·   │
  │ ROS: domain 42 (+ 61-80 laptop)  │                 │ TESTS                          │
  └─────────────────────────────────┘                 └────────────────────────────────┘
```

| Ben's decision (5 Dec) | What this design does |
|---|---|
| "lets go with webgpu and gl2 as a fall back" | two builds of one app; the page loads the WebGPU one when the browser has it |
| "We want the pretty version with atmosphere running on the website" | WebGPU draws Bevy's `Atmosphere`; WebGL2 draws today's skybox |
| "The screens could be just being served from the orin" | `aav_web` serves them; the same from a laptop |
| "our own streaming (chunk) scene loading" | the chunk streamer: RavenTiles near the view or the car, over HTTP |
| "attach to a car and see all its sensor information" | attach: that car's lidar, cameras, panels |
| "a car selector defaulted to the real car" | one selector in the page's top bar; default domain 42 |

---

## Glossary

| Word | Means |
|---|---|
| **screen** | one of the app's four: WORLD, DEVELOPER, EDITOR, TESTS |
| **build** | the app compiled once: `webgpu` (pretty) or `webgl2` (the fallback) |
| **loader** | `index.html`'s few lines of JS that pick a build |
| **car selector** | the top bar's list of cars `aav_web` hears; default the real car |
| **attach** | follow one car and receive its sensors |
| **focus** | the point the chunk streamer loads round: the attached car, or the camera's ground point |
| **chunk streamer** | the app's part that fetches the chunks near the focus, every layer |
| **scene layer** | new RavenTiles layer: the campus model's meshes cut into 64 m chunks |


---

## What exists today

| Screen today | Where | Runs on |
|---|---|---|
| the developer window (the scene, lidar, map, the pages; what `pixi run ravensim` shows) | `ros/hud/aav_dev_window/src/main.rs`, `crates/world-view` | laptop, Bevy + egui |
| the map editor | `aav_dev_window/src/map_edit/` (`map_edit`) | laptop, no ROS |
| the tests screen | `aav_dev_window/src/ladder_window/` (`ladder_window`) | laptop, no ROS |
| the world sim | `ros/hud/aav_world` (`aav_world`) | laptop, joins 42 and 61-80 |
| the views in a browser (twin step 8) | `ros/hud/aav_web_views`: WebGL2, one canvas, three viewports, no text, no egui | any browser; built 4 Dec: **6.8 MB gzipped** (27 MB raw) |
| the in-car HUD, street map, hardware panel | `aav_hud` (raylib, the Pi) | **stays as it is** this round |

`sim_cameras` draws offscreen for the camera topics: not a screen, not ported; WORLD copies its sky.

---

## Goals

| # | Goal | Done when |
|---|---|---|
| G1 | **Every debug screen in a browser** | WORLD, DEVELOPER, EDITOR and TESTS do what `aav_world`, `dev_window`, `map_edit` and `ladder_window` do, from `http://HOST:8780/#views` |
| G2 | **Pretty on WebGPU, working on WebGL2** | On WebGPU: Atmosphere sky at Ottawa's time; on WebGL2: the same screens, plainer (the table in §2) |
| G3 | **Served by the Orin or a laptop** | the same `dist/` from either; the Orin compiles and draws nothing |
| G4 | **A car selector on every screen** | default the real car (42); virtual cars listed where heard; switching takes under 2 s |
| G5 | **Chunks stream as you move** | flying at 30 m/s over the campus, no chunk within 200 m of the focus is missing for more than 2 s |
| G6 | **Edit the twin and save** | a lane line's type, a lane's direction, a stop line, a stop sign, an object, a test area: saved as a new folder |
| G7 | **Nothing gets less safe** | nothing written into domain 42; no edit reaches a running car |

## Non-goals

* The in-car HUD and street map (raylib, on the Pi): Future Improvements.
* The Orin compiling Bevy or drawing anything.
* ROS or DDS in the browser: `aav_web` is the only reader.
* Loading an edited map into a running car: a person restarts it with the new folder.
* Phones. Tablets and Firefox: best effort, untested.
* Removing the desktop windows: they stay, built from the same code (§4).

---

## Critical User Journeys (CUJs)

### CUJ 1: Watch the real car from the Orin's page

* **Given:** the real car driving; a MacBook on the car's WiFi.
* **When:** open `http://aav-orin:8780/#views`. The selector already says "the real car (42)". Press **Attach**.
* **Then:** WORLD follows the car on the campus under an Atmosphere sky; the lidar's cubes and
  points, both front cameras and the SENSORS page light up. Nothing goes into domain 42.

### CUJ 2: Fly over the campus while chunks stream

* **Given:** WORLD, detached.
* **When:** fly from the University Centre to the river at 30 m/s.
* **Then:** roads, lane lines, kerbs, buildings and trees appear ahead before you reach them;
  far chunks are dropped; the status line says how many chunks are held and how many are coming.

### CUJ 3: Edit a lane marker and save

* **Given:** the laptop's page, `aav_web --edit-maps maps/`.
* **When:** EDITOR, click a lane line, change it from dashed to solid; **Save as**.
* **Then:** a new folder `maps/campus/chunks-edit-2026-12-05-1/`, every chunk the lanelet touches
  rewritten there; the old folder untouched; the car uses it only after a restart with it.

### CUJ 4: Run a ladder rung and watch it

* **Given:** the laptop's page with `--ladder`; `pixi run dry-run` open.
* **When:** TESTS, rung 2, **Run**; then WORLD, select the dry run's car, attach.
* **Then:** the rung's steps tick on TESTS; WORLD shows the car drive it; the verdict and graphs come
  back as on the desktop.

### CUJ 5: A browser without WebGPU

* **Given:** a laptop whose browser has no WebGPU.
* **When:** open the page.
* **Then:** the loader picks `webgl2`; every screen works; the status line says "WebGL2: plain sky".

---

## Technical Plan

### 1. Two builds, one loader

**Checked in Bevy 0.20.1 and wgpu 30.0.2 sources (`~/.cargo/registry`, 4 Dec):**

| Fact | Where |
|---|---|
| Bevy has both `webgpu` and `webgl2` features | `bevy-0.20.1/Cargo.toml` |
| wgpu itself can choose at run time: with both compiled, `Instance::new` takes WebGPU if `navigator.gpu` exists, else WebGL | `wgpu-30.0.2/src/api/instance.rs` |
| **but Bevy decides at compile time**: with `webgpu` on, the WebGL2 layouts are compiled out (`all(feature = "webgl", target_arch = "wasm32", not(feature = "webgpu"))`): `MAX_DIRECTIONAL_LIGHTS` 1 vs 10, `MAX_CASCADES_PER_LIGHT` 1 vs 4, the globals' WebGL2 padding, the deferred and mesh bindings | `bevy_pbr` `render/light.rs`, `deferred/mod.rs`; `bevy_render` `globals.rs` |
| with `webgpu` on, Bevy's default backends on wasm are WebGPU only | `bevy_render` `settings.rs` |
| `Atmosphere` needs compute shaders, `Rgba16Float` storage textures and storage-texture slots; it logs and skips without them | `bevy_pbr` `atmosphere/mod.rs` (as our `atmosphere_works`) |

**So: one source, two builds.** One binary with both features would run WebGPU layouts on WebGL2.

```text
  index.html (the loader)
    gl = ?gl= in the URL, or sessionStorage "gl"
    if not gl: gl = (navigator.gpu && await navigator.gpu.requestAdapter()) ? "webgpu" : "webgl2"
    import(`./${gl}/aav_web_views.js`)
    the app fails to start a renderer in 10 s on webgpu → sessionStorage gl=webgl2, reload
```

**Not verified yet (step 0 measures):** Safari 27.2 and Chrome on a MacBook giving a WebGPU
adapter to Bevy 0.20.1; Atmosphere drawing in the browser; the size of each build.

### 2. What WebGL2 loses

| Piece | WebGPU build | WebGL2 build | Source |
|---|---|---|---|
| sky | Bevy `Atmosphere`, the sun at Ottawa's time now (or `#sun=` a time) | today's skybox picture and `DistanceFog` | verified: Atmosphere needs compute |
| grass blades (`bevy_grass`) | tried in step 0; on if it draws | flat grass | storage buffers in the vertex shader |
| sun shadows | 4 cascades | 1 cascade | verified, `light.rs` |
| directional lights | up to 10 | 1 | verified |
| frame rate target | 60 fps | 30 fps | our budget |
| **everything else**: screens, panels, selector, chunks, editor, tests | same | same | |

The desktop's default look does not change (`sim_cameras` keeps the atmosphere only with `sun_time:=`).

### 3. One app, not several

| | One app, four screens | One bundle per screen |
|---|---|---|
| Bevy, wgpu, egui (most of the size) | downloaded once | downloaded again per screen |
| Over the car's WiFi | about one download, then cached | 4 × the engine |
| Switching screens | instant (a Bevy `State`) | a new page load |
| Shared car selector, chunk cache | one copy | four |

**Decided: one app.** wasm can't share Bevy between bundles, so per-screen bundles only repeat
the engine. **Lazy loading is of data, not code:** a screen fetches its chunks, street tiles or
ladder state only when opened.

**Size control:** files named by content hash, `Cache-Control: immutable` (one download per
release); `.br` and `.gz` made on the laptop beside each file (`aav_web` sends whichever the
browser takes; the Orin never compresses); Bevy features only as used; `wasm-opt -Oz`.

### 4. Code shared with the desktop windows

| Crate | Today | After |
|---|---|---|
| `world-view` | the scene, panels, feed; a `web` feature without egui | panels (egui) in the web build too; `files` feature for file reads |
| `map-edit-view` (new, `aav_dev_window/crates/`) | in the `map_edit` binary | the editor's Bevy and egui, for both |
| `ladder-view` (new) | `ladder_window/draw.rs` | the tests screen's egui, for both |
| `world-scene` (new, `aav_world/crates/`) | in `world-app` | every car in its colour, for both |
| `sky-look` (new, `aav_sim_cameras/crates/`) | in `sim_cameras/src/scene.rs` | the sky and sun choice (`Atmosphere` / skybox) for `sim_cameras` and WORLD |

The desktop binaries become thin hosts. Each logic crate stays without Bevy and is tested.

### 5. The car selector

```text
  top bar (HTML, every tab of aav_web's page):  [ the real car (42) ▼ ]  ● live  [Attach]
        │ the choice: URL #car=42 → the Views iframe and the HTML tabs read it
        ▼
  aav_web: CarRegistry (world-core's `cars.rs`, reused)  ←  /system/car on each domain it joins
        GET /api/cars           [{name, domain, kind, colour, heard_s, fake_parts}]
        GET /ws/car/<domain>    that car's frames; the browser reconnects on a switch
```

* **One UI:** the page's top bar, not one per screen. **One model:** world-core's registry
  inside `aav_web`. The CARS window of the world sim becomes this list.
* **Default:** domain 42, shown even when not heard ("the real car: not heard").
* **Joining domains:** `aav_web --domains 42,61-80`, one rclrs context per domain, as `aav_world`
  does (twin DQ5, measured 3 Dec). The domain rules and the guard come from `world-core`.
* **What each server hears:** virtual cars run `LOCALHOST`, so the **laptop's** page lists 42 and
  61-80; the **Orin's** lists 42 and any car running on the Orin (DQ1, answered yes).
* The heavy topics (lidar, cameras) are subscribed only while a browser is attached to that car.

### 6. The read-only rule

| Domain | `aav_web` may |
|---|---|
| **42** | subscribe, best-effort only; no publishers, no service calls, rosout and parameter services off (world-core's guard, tested as in `aav_world`) |
| 61-80 | the same; with `--developer`, also what `dev_window --live` does: a goal, the e-stop (true only), cancel, behind its gates (every sensor SIM) |

The Orin's existing Drive tab (`--drive`) is unchanged and separate.

**The editor writes files, never ROS:**

| May | May not |
|---|---|
| write a **new** folder under `--edit-maps DIR`, on the laptop or the Orin | write over any file; write outside `DIR` |
| hard-link the unchanged files (never edited in place, so safe) | reload a running car's map |

### 7. The chunk streamer

| Choice | Decided | Why |
|---|---|---|
| chunk files | **HTTP** `GET /maps/<map>/chunks/<layer>/<i_j>.<ext>` | browser cache, ETags, parallel requests, no Orin state; the files already exist |
| live data | the WebSocket | small, frequent |
| who decides which chunks | **the browser** | it knows its focus; the Orin keeps no per-client state |
| the rule | `map_chunks::wanted` itself, compiled for wasm (a `no-fs` feature) | the browser shows what the car loads |

**Which chunks, which layers:**

| Ring round the focus | Layers |
|---|---|
| 3 × 3 (the car's own 64 m all round) | fine costmap, NDT (only when the N or M key is on), everything below |
| to 200 m (today's `CHUNK_REACH`); 400 m when flying above 100 m | coarse costmap, lanes, stops, objects, scene |
| attached: the car's route 100 m ahead (`CHUNKS_AHEAD`, as the costmap) | the same, fetched first |

* **Scene layer (new):** the campus meshes cut per chunk, `scene/<i_j>.bin` (positions, normals,
  indices per material; no glTF). Written by `pixi run campus` (`tile-layers`). Today the 12
  small meshes are whole files (3.7 MB gzipped); the trees and grass (12 MB more) only become
  possible cut into chunks.
* **Cache:** in memory, at most 150 chunks, the farthest dropped first; the browser's HTTP cache
  below it, revalidated by ETag (304s are cheap).
* **Staleness:** the page shows the map folder and its manifest's hash. `aav_web` sends
  `{"t":"maps","rev"}` when `chunks.yaml` changes; the app refetches. Attached to a car, it
  warns when the car's map folder (from `/system/parts`) is not the one served.

**Sizes measured 4 Dec (`maps/campus/chunks`):** fine about 67 KB a chunk, coarse 4 KB, NDT about
200 KB; 625 costmap chunks, 699 NDT. At 30 m/s a new row of 7 chunks about every 2 s: under
200 KB/s, NDT off.

### 8. Attached: a car's frames

`views-wire` gains frames; each is sent only while a browser is attached to that car.

| Frame | From | Rate | About |
|---|---|---|---|
| pose, plan, things, voxels | today's step 8 frames | as today | 200 KB/s |
| lidar points | `/sensors/lidar/points`, 0.2 m grid, at most 20,000, i16 cm | 5 Hz | 600 KB/s |
| a camera | `.../image_raw/compressed` (JPEG); the real car: the preview, or a link to the camera Pi's WebRTC | 5 Hz, the cameras shown | 150 KB/s each |
| the pages' rows | what `dev_window`'s `ros.rs` reads (SENSORS, WHERE AM I, PLOTS, EVENTS, DIAGNOSTICS, CAR) | 2-10 Hz | 20 KB/s |
| parts, car | `/system/parts`, `/system/car` | on change | small |

### 9. Performance budgets

| What | Budget | Measured in |
|---|---|---|
| Orin: `aav_web`, one browser, not attached | under 5 % of one core (twin G7) | step 2 |
| Orin: `aav_web`, 3 browsers attached, lidar and 2 cameras | under 15 % of one core | step 4 |
| Orin: chunk files | sent from disk, precompressed: no CPU but the send | step 3 |
| Browser, WebGPU, WORLD with Atmosphere, MacBook | 16.7 ms a frame (60 fps) | step 1 |
| Browser, WebGL2 | 33 ms a frame (30 fps) | step 1 |
| Browser tab memory | under 1.5 GB | step 3 |
| WiFi, one attached browser | under 1.5 MB/s | step 4 |
| First load | no hard limit (DQ2): cached after the first load; CI warns above 15 MB brotli | step 0, then CI |

---

## Alternatives Considered

| Option | Why not |
|---|---|
| A. One build with both features | Bevy compiles the WebGL2 layouts out (§1): WebGPU layouts on WebGL2 |
| B. One wasm bundle per screen | the engine downloads four times (§3) |
| C. Rewrite the screens in JS (three.js) | two codebases; the desktop and the browser drift apart |
| D. Rerun's or Lichtblick's web viewer | can't show our campus, editor or ladder; stays a yardstick (`docs/bevy-addons.md`) |
| E. Draw on a server, stream video | the Orin would draw; a laptop must stay on |
| F. Chunks over the WebSocket | no browser cache, the Orin tracks each client |
| G. The server chooses the chunks | per-client state on the Orin; the browser knows its focus |
| H. rosbridge or Zenoh in the browser | ROS in the browser, and writes into 42 become possible |

---

## Risks & Mitigations

| Risk | What goes wrong | Mitigation | Step |
|---|---|---|---|
| WebGPU missing or broken in a browser | a blank page | the loader's fallback and the 10 s retry on WebGL2; `?gl=webgl2` | 0, 1 |
| Bundle too big with egui, text, Atmosphere | slow first load over WiFi | measure first; brotli; hashed names, cached once; DQ2 | 0 |
| Orin overloaded | the car's own nodes slowed | heavy topics only while attached; precompressed files; measured budgets; `--views` off by default | 2, 4 |
| Two builds drift | a screen works only on one | one source; CI builds both; the WebGL2 one smoke-tested in headless Chrome | 1 |
| Stale chunks | the browser shows a map the car isn't using | the folder and hash shown; the car's folder compared; `rev` frames | 3 |
| An edit reaches the car | the car drives on an unchecked map | new folders only; no reload; `--edit-maps` off by default | 7 |
| Domain 42 written by mistake | a stray message to the real car | world-core's guard; a test counts the context's publishers | 2 |
| Desktop windows break in the move | the team loses a working screen | each move keeps the desktop binary and its screenshot test | 5-8 |

---

## Open Questions

| # | Question | Status |
|---|---|---|
| DQ1 | Should the **Orin's** page list virtual cars? | **Answered (Ben, 5 Dec): yes.** "We need a way of identifying other cars in the world and injecting them into the Orin's digital twin" (needed later for race cars). This design: the Orin's page lists every car it can hear: the real car (42), virtual cars running on the Orin itself, and a laptop's virtual cars through a relay that only forwards each car's `/system/car` and pose, watch-only (Future step). Showing them is safe. **Feeding** a virtual car into the real car's own perception (the real car brakes for it) is a write into domain 42: its own design (only adds obstacles, never removes; stale after 0.5 s; off by default; the car's own sensors still win) |
| DQ2 | The first-load budget | **Answered (Ben, 5 Dec): no hard limit.** The browser keeps the build in its cache after the first load (hashed file names, `Cache-Control: immutable`), and a cable to the car network is fine for that first load; after that only live data flows. CI warns above 15 MB brotli instead of failing |
| DQ3 | The car's WiFi while it drives | **Answered (Ben, 5 Dec):** driving doesn't use the WiFi; only the ESP32's debugging stream does, while someone watches. Follow-up (its own TODO row): timing diagrams on the ESP32 (each control loop's period and deadline misses, with and without a page watching) to show its WiFi stream never makes it miss a deadline. Assumed budget kept as a guide: 1.5 MB/s per attached browser |
| DQ4 | May a page served by the **Orin** save maps? | **Answered (Ben, 5 Dec): yes.** "This is not a public network ... Security can come later." `--edit-maps` is allowed on the Orin; saves still go to a **new** folder only, never over a map, never reloaded into the running car; a login is a Future Improvement |
| DQ5 | One app or several? | Answered here: one (§3) |
| DQ6 | HTTP or the WebSocket for chunks? | Answered here: HTTP (§7) |
| DQ7 | Where is the car selector? | Answered here: the page's top bar, world-core's registry behind it (§5) |
| DQ8 | Tests screen on the Orin's page (web-screens W4) | Answered here: the progress always; **Run** only where `aav_web --ladder` runs beside a Ravensim (the laptop by default) |

## Future Improvements

* **The in-car HUD and street map in the browser** (Ben: "maybe we want that too. I don't know").
* The Orin's page listing virtual cars through a relay (if DQ1 changes).
* Gaussian splats of the campus (`bevy_gaussian_splatting`, WebGL2 and WebGPU).
* Editing the costmap and NDT layers in the browser (only lanes, stops, objects and test areas now).
* Several people editing at once.

---

## Detailed Implementation Plan

### Every step also

* A `save/` tag first; it merges alone; its switch defaults to today.
* `docs/features.md` row; `docs/acknowledgements.md` for any new crate; `PROVENANCE.md` if ported.
* A new pixi task: README "Every command" row. New crates: `cargo fmt`, `cargo clippy` clean;
  logic crates in `tools/test.sh`.
* `docs/codemap.md` regenerated; `aav_web_views/README.md` and `aav_hud/README.md` updated.

### Step 0: measure (no switch; nothing merged but the numbers)

| Do | Record |
|---|---|
| build step 8's app with `webgpu`, `tonemapping_luts`, Atmosphere, `bevy_egui`, `default_font` | size raw, gzip, brotli |
| the same with `webgl2` | size; what draws |
| Safari 27.2 and Chrome on a MacBook | WebGPU adapter? Atmosphere draws? frame time at full window; grass? |
| the Orin serving it | first load over the car's WiFi; `aav_web` CPU |

**Proves:** §1's unverified rows, §9's budgets. Results go in this design ("Measured").

### Step 1: two builds and the loader (switch `pixi run web-views --gpu both|webgl2`, default `both` once step 0 passes)

| File | Change |
|---|---|
| `ros/hud/aav_web_views/Cargo.toml` | features `webgpu` and `webgl2`, each pulling Bevy's own |
| `ros/hud/aav_web_views/index.html` | the loader (§1) and the status line's "WebGPU" or "WebGL2" |
| `ros/sim/aav_sim_cameras/crates/sky-look/` (new) | the sky choice from the adapter; `sim_cameras` uses it unchanged |
| `ros/hud/aav_web_views/src/main.rs` | Atmosphere on WebGPU, skybox on WebGL2, through `sky-look` |
| `tools/web_views.sh` | builds both into `dist/webgpu/`, `dist/webgl2/`; hashed names; `.br` and `.gz` |
| `ros/hud/aav_hud/crates/web-app/src/views.rs` | serves `.br`; `immutable` for hashed files |
| `.github/workflows/web-views.yml` (new) | Linux x86_64: both builds, the size test, a headless Chrome smoke test of `webgl2`; on pull requests touching the Bevy crates, and nightly. Making it required is Arsh's (repo settings) |

**Tests:** `cargo test -p sky-look` (the choice per adapter); `sim_cameras`' render tests unchanged;
`tools/tests/test_web_views.py`: each build under the DQ2 budget, the loader picks `webgl2` without
`navigator.gpu`; `cargo test -p web-app views`: `.br` sent when accepted.
**Proves:** G2, CUJ 5.

### Step 2: the car selector and several domains (switch `aav_web --domains`, default `42`)

| File | Change |
|---|---|
| `hud/web-app/src/cars.rs` (new), `cars_ros.rs` (new) | world-core's `CarRegistry` and guard (by path); one rclrs context per domain |
| `hud/web-app/src/views.rs` | `/api/cars`, `/ws/car/<domain>` (`/ws/views` stays as 42's) |
| `hud/web-app/web/index.html` | the top bar selector; `#car=` |
| `ros/hud/aav_web_views/src/ws_feed.rs` | follows `#car=`; reconnects |
| `ros/hud/aav_hud/launch/web.launch.py` | `domains:=` |

**Tests:** `cargo test -p web-app cars`: default 42 even unheard; domain 42's context has no
publishers and only best-effort subscriptions; a car on 61 listed with its colour; a switch
reconnects. **Proves:** G4, G7 (domain 42).

### Step 3: the chunk streamer and the scene layer (switch: the app's `stream` default on; `--views-assets` unchanged)

| File | Change |
|---|---|
| `ros/bringup/aav_description/map-chunks/` | a `no-fs` feature so `wanted` builds for wasm |
| `ros/bringup/aav_description/map-tiles/` | the `scene` layer: write and read `scene/<i_j>.bin`; listed in `chunks.yaml`'s `layers` |
| `tools/campus_world.py` | `tile-layers --scene` |
| `ros/hud/aav_dev_window/crates/world-view/src/stream.rs` (new, no Bevy) | the focus, the rings, the 150-chunk cache, the order (route first) |
| `hud/web-app/src/views.rs` | `/maps/`, ETags, the `rev` frame |
| `docs/map-tiles.md` | the scene layer |

**Tests:** `cargo test -p map-tiles scene` (a mesh cut and read back, no triangle lost);
`cargo test -p world-view stream` (a 30 m/s fly-over in sim time: no chunk within 200 m
missing over 2 s; never over 150 held; NDT only with its key). **Proves:** G5, CUJ 2.

### Step 4: attach and the sensors (switch: frames only while attached)

| File | Change |
|---|---|
| `ros/hud/aav_hud/crates/views-wire` | the frames in §8 |
| `hud/web-app/src/views_ros.rs` | subscribe on the first attach, drop on the last; the lidar grid; JPEGs passed through |
| `world-view` `ViewFeed` from the WebSocket | the pages' rows |

**Tests:** `cargo test -p views-wire` (each frame round-trips); `cargo test -p web-app views`
(no lidar subscription without an attach; at most 20,000 points; 5 Hz). Measure §9's Orin and
WiFi rows. **Proves:** CUJ 1.

### Step 5: DEVELOPER in the browser (switch `aav_web --developer`, off)

| File | Change |
|---|---|
| `world-view` | the panels, pages, keys and console in the web build (egui) |
| `ros/hud/aav_web_views/src/screens.rs` (new) | the four screens as Bevy states; DEVELOPER first |
| `hud/web-app/src/developer.rs` (new) | goal, e-stop (true), cancel: domains 61-80 only, `feed.rs`'s gates |

**Tests:** `cargo test -p world-view --features web` (the pages from a recorded feed);
`cargo test -p web-app developer` (refused on 42, refused unless every sensor SIM, refused
without `--developer`). The desktop `dev_window --seconds 8 --screenshot` still works.

### Step 6: WORLD in the browser (no switch: a screen)

`aav_world/crates/world-scene` (new) from `world-app`; both hosts use it. **Tests:** `cargo test
-p world-core` unchanged; the desktop's `--pretend` screenshot; the web build's pretend cars.
**Proves:** G1 for the world sim.

### Step 7: EDITOR in the browser (switch `aav_web --edit-maps DIR`, off)

| File | Change |
|---|---|
| `ros/bringup/aav_description/map-edit/` | new edits: a lane line's type, a lanelet's direction, its centre line, stop lines, stop signs, a `test_area` object (polygon, name) |
| `aav_dev_window/crates/map-edit-view` (new) | the editor's window, from `src/map_edit/` |
| `hud/web-app/src/maps.rs` (new) | `POST /api/maps/save`: the edits in, a new folder out (hard links for unchanged files); Origin checked |
| street tiles | `/tiles/z/x/y` from the local `.pmtiles` (`map-core`): no internet |

**Tests:** `cargo test -p map-edit` (each edit; a lanelet's edit rewrites every chunk it touches;
never writes over); `cargo test -p web-app maps` (refused without `--edit-maps`, outside `DIR`,
or from another Origin). **Proves:** G6, CUJ 3.

### Step 8: TESTS in the browser (switch `aav_web --ladder`, off; never in `car.launch.py`)

`aav_dev_window/crates/ladder-view` (new) from `ladder_window/draw.rs`; `hud/web-app/src/ladder.rs`
runs `tools/ladder.py` through `ladder-core`, sends its state, takes Run and Stop. **Tests:**
`cargo test -p ladder-core` unchanged; `cargo test -p web-app ladder` (no Run without
`--ladder`; no car-test command); `bringup/test/test_car_launch.py`: no `--ladder` on the car.
**Proves:** CUJ 4.

### Step 9: the page's own tabs follow the selector (no switch)

The HTML tabs (snapshot, graphs, Parts) read `#car=` and ask for that domain. **Tests:**
`cargo test -p web-app snapshot` (per domain). Then CUJs 1-5 on the Orin and a laptop.

### Verification Plan

| Kind | Command |
|---|---|
| Unit and logic | `tools/test.sh` |
| Full | `pixi run test` |
| wasm | `pixi run web-views` (both builds); the CI job; `tools/tests/test_web_views.py` |
| End to end | CUJ 5 (step 1), 2 (step 3), 1 (step 4), 3 (step 7), 4 (step 8) |
| Measured | step 0's table; §9 on the Orin in steps 2 and 4 |
