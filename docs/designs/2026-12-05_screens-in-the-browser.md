# Every debug screen in the browser

* **Author:** Ben Woodhead
* **Status:** Proposed; revised 4 Dec after its review; R6, R10 and M12 settled 5 Dec (step 1);
  R1, R2, R7, R8, R9 and R14 settled 5 Dec (step 2); R3, R4, R13, M7 and R10 settled 5 Dec (step 3);
  section 4 revised 6 Dec (Ben: three windows as separate components; step 5 revised, DEVELOPER now step 5b)
  ([2026-12-05_screens-in-the-browser_review.md](2026-12-05_screens-in-the-browser_review.md))
* **Date:** 2026-12-05
* **Builds on:** [the digital twin](2026-12-03_digital-twin.md) (twin step 8, the views in a browser),
  [web screens](2026-11-27_web-screens.md), [Bevy add-ons](../bevy-addons.md), [map tiles](../map-tiles.md)

---

## Overview

Ben, 5 Dec: "Basically we want the same functionality as what we have in stand alone debug gui
all ported over to webassembly. Except for the actual car hud and maps."

Every Bevy debug screen runs in a browser: one wasm app, served by `aav_web` on the Orin or on
a laptop. The browser draws. The Orin only serves files and data.

```text
  laptop or Orin: aav_web (axum)                        any browser on the car's network
  ┌───────────────────────────────────┐                 ┌──────────────────────────────────┐
  │ /views/      the app (2 builds)   │ ─ HTTP(S) ────▶ │ top bar: [the real car (42) ▼]   │
  │ /maps/       chunk files          │ ─ HTTP(S) ────▶ │ tabs: CAR HOPS ROS Parts Views   │
  │ /ws/car/<id> one car's live data  │ ─ WebSocket ──▶ │  Views tab = the app:            │
  │ /api/cars    the cars it hears    │                 │   WORLD DEVELOPER EDITOR TESTS   │
  │ ROS: its own domain (+ --domains) │                 │   WebGPU (pretty) or WebGL2      │
  └───────────────────────────────────┘                 └──────────────────────────────────┘
```

| Ben's decision (5 Dec) | What this design does |
|---|---|
| "lets go with webgpu and gl2 as a fall back" | two builds of one app; the page loads the WebGPU one when the browser has it |
| "We want the pretty version with atmosphere running on the website" | WebGPU draws Bevy's `Atmosphere`; WebGL2 draws today's skybox. WebGPU needs HTTPS (section 2) |
| "The screens could be just being served from the orin" | `aav_web` serves them; the same from a laptop |
| "our own streaming (chunk) scene loading" | the chunk streamer: RavenTiles near the view or the car, over HTTP |
| "attach to a car and see all its sensor information" | attach: that car's lidar, cameras, info pages |
| "a car selector defaulted to the real car" | one selector in the page's top bar; default domain 42 |

**What this changes from earlier decisions** (each doc is updated in the step named):

| Earlier | Now | Updated in |
|---|---|---|
| Twin design section 10: "WebGL2, not WebGPU" | WebGPU first, WebGL2 the fallback | step 1 |
| `docs/bevy-addons.md`: Atmosphere "desktop only" | also the browser's WebGPU build | step 1 |
| `aav_web_views/README.md`: WebGL2 only, under 10 MB gzipped, no egui, sends nothing | two builds, a warning above 15 MB brotli, egui, sends attach and detach | step 1, step 4 |
| dev window README: "never the raw cloud (about 9 MB/s over WiFi)" | still never the raw cloud: a 0.2 m grid, at most 20,000 points, 5 Hz, only while attached (about 600 KB/s) | step 4 |

---

## Problem Statement

| Today | Why it hurts |
|---|---|
| Each debug screen is a desktop Bevy program | a teammate needs a laptop with Rust, Bevy and ROS set up to see anything |
| The views in a browser (twin step 8) have no text, no egui, no panels | the browser shows the world but not the info pages, the editor or the tests |
| Nothing in a browser shows the real car's lidar or cameras | watching a drive needs a laptop running ROS on domain 42 |
| The world sim's CARS window is on one laptop | nobody else can pick which car to watch |

---

## Glossary

Acronyms: wasm = WebAssembly; JS = JavaScript; CI = GitHub's checks; DDS = ROS's network layer;
CUJ = a user journey below; DQ = a design question below; HUD = the in-car screen.

| Word | Means |
|---|---|
| **Orin** | the car's main computer (Jetson AGX Orin): runs ROS, no graphics, no simulator |
| **`aav_web`** | the Orin's web server (`ros/hud/aav_hud/crates/web-app`); also runs on laptops |
| **domain** | a ROS network number (`ROS_DOMAIN_ID`): **42** the real car; **61-80** virtual cars, each on its own laptop (`LOCALHOST`) |
| **real car / virtual car** | the car on domain 42 / a Ravensim car on 61-80 |
| **Ravensim** | our simulator (laptop or desktop only) |
| **RavenTiles** | our map format: 64 m chunks, one folder per layer (`docs/map-tiles.md`) |
| **chunk** | one 64 m square of one layer: costmap fine (0.25 m) or coarse (1 m), NDT points, lanes, stops, objects, scene |
| **NDT** | the lidar map the car matches against to find itself |
| **lanelet** | one lane piece in the lane map (Lanelet2) |
| **ladder, rung** | the test ladder (`tools/ladder.py`) and one of its ten tests |
| **tab** | one of the HTML page's tabs: CAR, HOPS, ROS, Parts, Views |
| **screen** | one of the app's four, inside the Views tab: WORLD, DEVELOPER, EDITOR, TESTS |
| **info pages** | the developer window's panels: SENSORS, WHERE AM I, PLOTS, EVENTS, DIAGNOSTICS, CAR |
| **build** | the app compiled once: `webgpu` (pretty) or `webgl2` (the fallback) |
| **pretty** | the WebGPU build's look: Atmosphere sky, 4 shadow cascades |
| **loader** | `/views/index.html`'s JS: picks a build and starts it |
| **manifest** | `/views/manifest.json`: the build's file names, with their hashes |
| **secure context** | a page on HTTPS or on `localhost`: the only pages browsers give WebGPU |
| **car selector** | the top bar's list of the cars `aav_web` hears; default the real car |
| **car id** | how a page names a car (R1): its domain (`42`, `61`) for a car on a domain this `aav_web` joins; `61@<laptop>` for one relayed from a laptop (step 10) |
| **selected** | the car the screens follow: its pose, plan and things flow |
| **attached** | the selected car's heavy streams flow too: lidar, cameras, info pages |
| **focus** | the point the chunk streamer loads round: the attached car, or the ground point at the view's centre |
| **chunk streamer** | the app's part that fetches the chunks near the focus, every layer |
| **scene layer** | new RavenTiles layer: the campus model's meshes cut into 64 m chunks |
| **relay** | a laptop's `aav_web` sending its virtual cars' names and poses to the Orin's page (step 10) |
| **twin step 8** | the digital twin design's step 8 (built 4 Dec); "step N" alone means this design's |

---

## What exists today

| Screen today | Where | Runs on |
|---|---|---|
| the developer window (`dev_window`: the scene, lidar, map, info pages; what `pixi run ravensim` shows) | `ros/hud/aav_dev_window/src/main.rs`, `ros/hud/aav_dev_window/crates/world-view` | laptop, Bevy + egui |
| the map editor (`map_edit`) | `ros/hud/aav_dev_window/src/map_edit/` | laptop, no ROS |
| the tests screen (`ladder_window`) | `ros/hud/aav_dev_window/src/ladder_window/` | laptop, no ROS |
| the world sim (`aav_world`) | `ros/hud/aav_world` | laptop, joins 42 and 61-80 |
| the views in a browser (twin step 8) | `ros/hud/aav_web_views`: WebGL2, one canvas, three viewports, no text, no egui | any browser; about 6.8 MB gzipped (27 MB raw), measured 4 Dec |
| the in-car HUD, street map, hardware panel | `aav_hud` (raylib, the Pi) | **stays as it is** this round |

`sim_cameras` draws offscreen for the camera topics: not a screen, not ported; WORLD shares its sky.
Twin step 8's one canvas and three viewports become the four screens on the same one canvas.

---

## Goals

| # | Goal | Done when | CUJ | Proved in |
|---|---|---|---|---|
| G1 | **Every debug screen in a browser** | each row of the parity table (section 5) is "same" or "changed" as written there | 1, 3, 4, 6 | steps 5-9 |
| G2 | **Pretty on WebGPU, working on WebGL2** | WebGPU: Atmosphere sky at Ottawa's time; WebGL2: the same screens, plainer (section 3) | 5 | step 1 |
| G3 | **Served by the Orin or a laptop** | the same `dist/`, copied by `pixi run web-views --to-orin`, served by both | 1, 2 | steps 1, 3 |
| G4 | **A car selector on every screen** | default the real car (42); virtual cars listed where heard; from a choice in the selector to the new car's first pose drawn: under 2 s | 7 | step 2 |
| G5 | **Chunks stream as you move** | flying at 30 m/s over the campus, no chunk within 200 m of the focus is missing for more than 2 s | 2 | step 3 |
| G6 | **Edit the twin and save** | today's edits (Align, Delete, Label); then a lane line's type, a lanelet's direction and centre line, stop lines, stop signs, objects, test areas: saved as a new folder | 3 | steps 7, 8 |
| G7 | **Nothing gets less safe** | without `--developer`, the new screens add no writer in any new context, and never one on 42 with it (no publisher, client, rosout or parameter service: R14); `--drive` and `--parts` unchanged; no edit reaches a running car | 1 | steps 2, 7 |

## Non-goals

* The in-car HUD and street map (raylib, on the Pi): Future Improvements. EDITOR's street
  tiles are only its background, not the in-car street map.
* The Orin compiling Bevy, drawing anything, or running a simulator.
* ROS or DDS in the browser: `aav_web` is the only reader.
* Loading an edited map into a running car: a person restarts it with the new folder.
* Feeding a virtual car into the real car's own perception (a write into 42): its own design, later.
* Phones. Tablets: best effort. Firefox: best effort (it needs the team certificate in its own store).
* Removing the desktop windows: they stay, built from the same code (section 5).

---

## Open Questions

| # | Question | Status |
|---|---|---|
| DQ1 | Should the **Orin's** page list virtual cars? | **Answered (Ben, 5 Dec): yes.** The Orin runs no simulator, so they come from laptops: a laptop's `aav_web` relays its virtual cars' names and poses to the Orin's page, watch-only (section 6, step 10). Feeding them into the real car's perception is a Non-goal |
| DQ2 | The first-load budget | **Answered (Ben, 5 Dec): no hard limit.** Cached after the first load; a cable is fine for that one. The size test **warns** above 15 MB brotli, never fails (decided 4 Dec) |
| DQ3 | The car's WiFi while it drives | **Answered (Ben, 5 Dec):** driving doesn't use it; only the ESP32's debug stream does, while watched. Follow-up: `TODO.md` row 327 (ESP32 timing diagrams). Guide kept: 1.5 MB/s per attached browser |
| DQ4 | May a page served by the **Orin** save maps? | **Answered (Ben, 5 Dec): yes.** "This is not a public network ... Security can come later." New folders only (section 10); a login is a Future Improvement |
| DQ5 | One app or several? | Answered here: one (section 4) |
| DQ6 | HTTP or the WebSocket for chunks? | Answered here: HTTP (section 9) |
| DQ7 | Where is the car selector? | Answered here: the page's top bar, world-core's registry behind it (section 6) |
| DQ8 | Tests screen on the Orin's page (web-screens W4) | Answered here: progress wherever `aav_web --ladder REPO` runs; **Run** only with `--ladder-run`, beside a Ravensim (a laptop); the car's launch never passes it (step 9) |

---

## Critical User Journeys (CUJs)

### CUJ 1: Watch the real car from the Orin's page

* **Given:** the real car driving; a MacBook on the car's WiFi that trusts the team certificate.
* **When:** open `https://aav-orin:8781/#views`. The selector already says "the real car (42)". Press **Attach**.
* **Then:** WORLD follows the car on the campus under an Atmosphere sky; the lidar's cubes and
  points, both front cameras' previews and the SENSORS info page update. Nothing goes into domain 42.
  Over plain `http://aav-orin:8780` the same, with WebGL2's sky.

### CUJ 2: Fly over the campus while chunks stream

* **Given:** WORLD, nothing attached.
* **When:** fly from the University Centre to the river at 30 m/s.
* **Then:** roads, lane lines, kerbs and buildings appear before you reach them; far chunks are
  dropped; the status line (the app's bottom line) says how many chunks are held and coming.

### CUJ 3: Edit a lane marker and save

* **Given:** the laptop's page, `aav_web --edit-maps maps/`.
* **When:** EDITOR, open `campus`, click a lane line, change it from dashed to solid; **Save**.
* **Then:** a new folder `maps/campus-edit-1/`, every chunk the lanelet touches rewritten there;
  `maps/campus/` untouched; the car uses it only after a person restarts it with that folder.

### CUJ 4: Run a ladder rung and watch it

* **Given:** the laptop's page with `--ladder . --ladder-run`; `pixi run dry-run` open.
* **When:** TESTS, rung 2, **Run**; then WORLD, select the dry run's car, attach.
* **Then:** the rung's steps tick on TESTS; WORLD shows the car drive it; the verdict and graphs
  come back as on the desktop.

### CUJ 5: A browser without WebGPU

* **Given:** a laptop whose browser has no WebGPU (or a plain `http://` page from another computer).
* **When:** open the page.
* **Then:** the loader picks `webgl2`; every screen works; the status line says "WebGL2: plain sky".

### CUJ 6: Send a virtual car a goal from DEVELOPER

* **Given:** the laptop's page with `--developer`; a virtual car on 61, every part SIM.
* **When:** select it, DEVELOPER, click a goal; then press E-STOP.
* **Then:** it drives to the goal, then stops. Selecting the real car greys both buttons:
  "watch only: the real car".

### CUJ 7: Switch cars

* **Given:** the laptop's page, `--domains 42,61-80`, virtual cars on 61 and 62.
* **When:** pick 62 in the selector.
* **Then:** within 2 s every screen follows 62.

### CUJ 8: A laptop's virtual car on the Orin's page

* **Given:** a laptop runs a virtual car on 61 and `aav_web --relay-to https://aav-orin:8781`.
* **When:** open the Orin's page.
* **Then:** the selector lists "the real car (42)" and "<car name> (61, from <laptop>)"; selecting it
  shows its pose on WORLD; **Attach** is greyed: "relayed: pose only".

---

## Technical Plan

### 1. Two builds, one loader

**Checked in Bevy 0.20.1 and wgpu 30.0.2 sources (`~/.cargo/registry`, 4 Dec):**

| Fact | Where |
|---|---|
| Bevy has both `webgpu` and `webgl2` features | `bevy-0.20.1/Cargo.toml` |
| wgpu alone could choose at run time (WebGPU if `navigator.gpu`, else WebGL) | `wgpu-30.0.2/src/api/instance.rs` |
| **Bevy chooses when compiled**: with `webgpu` on, the WebGL2 layouts are compiled out (see below) | `bevy_pbr` `render/light.rs`, `deferred/mod.rs`; `bevy_render` `globals.rs`, `batched_uniform_buffer.rs`, `pipeline_cache.rs` |
| with `webgpu` on, Bevy's default backend on wasm is WebGPU only | `bevy_render` `settings.rs` |
| `Atmosphere` needs compute shaders and `Rgba16Float` storage textures; it logs and skips without them | `bevy_pbr` `atmosphere/mod.rs` (our `atmosphere_works`) |
| WebGL2 ties the adapter to the first canvas: one canvas only | `wgpu-hal-30.0.2/src/gles/web.rs` |

The compile-time switch: `all(feature = "webgl", target_arch = "wasm32", not(feature = "webgpu"))`
sets `MAX_DIRECTIONAL_LIGHTS` 1 (else 10), `MAX_CASCADES_PER_LIGHT` 1 (else 4) and WebGL2's padding.

**So: one source, two builds.** One binary with both features would use WebGPU's layouts on
WebGL2, and the browser would draw nothing.

**The build's files** (decided 4 Dec; written by `tools/web_views.sh`):

```text
  dist/
  ├── index.html               the loader               Cache-Control: no-cache
  ├── manifest.json            names the two folders    no-cache
  ├── webgpu-3f2a9c41d0e7/     a folder per build, named by its files' hash: immutable
  │   ├── aav_web_views.js
  │   └── aav_web_views_bg.wasm (+ .br, .gz beside each file)
  └── webgl2-9c1d77ab2f30/ ...
```

`manifest.json`: `{"version":1,"builds":{"webgpu":{"js":"webgpu-3f2a…/aav_web_views.js","wasm":"webgpu-3f2a…/aav_web_views_bg.wasm"},"webgl2":{…}}}`.
Hashing the folder, not the files, keeps wasm-bindgen's own file names.

**The loader** (`index.html`; decided 4 Dec):

```text
  manifest = fetch("manifest.json", no-cache)        (no answer: "the car's page isn't answering", again every 5 s)
  gl = ?gl= in the URL, or sessionStorage "gl"
  if not gl: gl = webgpu if an adapter AND a test shader with a texture in a `let` compiles, else webgl2
  wasm = fetch(manifest.builds[gl].wasm) to its end      (the card: "Downloading the app (3.0 of 7.2 MB)")
  init({ module_or_path: wasm }) from import(manifest.builds[gl].js)
  watch: 30 s of this tab being SEEN (a tab behind another one waits, and says so)
  the app calls aavStarted(gl) once its first frame draws  → watch off
  the app panics or hits a GPU error (aavFailed), or the watch ends, on webgpu → sessionStorage gl=webgl2, reload
  on webgl2 → the card says why it stopped, and what to try
```

(Changed 5 Dec, after Ben's black screen in Safari: [the loading screen](#the-loading-screen-5-dec-later).)

* `aavStarted` is called from a Bevy system after the second frame (the first has been shown).
* On wasm the renderer starts after the app, so the sky choice (Atmosphere or skybox) runs in a
  system once the adapter is known, not at start-up.
* winit's on-purpose start-up exception is still not an error (today's check).

**Measured in step 0 (5 Dec, "Measured" below):** Chrome gives Bevy 0.20.1 a WebGPU adapter
and the Atmosphere draws, at 60 fps; both builds' sizes. **Still untested:** Safari 27.2 on
screen (Ben's check).

### 2. HTTPS: where a browser gives WebGPU (decided 4 Dec)

Browsers give `navigator.gpu` only to a **secure context**: HTTPS, or `localhost`. Over plain
`http://aav-orin:8780` every browser gets WebGL2.

| Page | WebGPU? |
|---|---|
| `https://aav-orin:8781` (the team certificate) | yes |
| `http://aav-orin:8780` (today's address, kept) | no: WebGL2 |
| `http://localhost:8780` on a laptop (its own page) | yes: localhost is secure |

**Decided 4 Dec:**

* `aav_web --tls-cert FILE --tls-key FILE [--tls-port 8781]` serves HTTPS beside today's plain
  HTTP. Both stay: plain HTTP gives WebGL2.
* The server: `axum-server` 0.9 with its **`tls-rustls-ring`** feature: rustls 0.23 with the
  `ring` provider (R6, checked 5 Dec in axum-server 0.9.2's `Cargo.toml`). Its plain
  `tls-rustls` feature turns on `rustls/aws-lc-rs`, which builds aws-lc's C with cmake (and
  needs it on the Orin, in the car kit's offline build); `ring` builds with `cc` alone, and
  ring 0.17 is already in `aav_web_views/Cargo.lock`. With only `ring` compiled in,
  axum-server picks it itself (its `provider_from_features`): nothing to install in `main`.
  `aav_hud/Cargo.lock` gains axum-server, rustls, tokio-rustls, ring and `gethostname`.
  axum-server's hyper has `http2` on and it offers `h2` by ALPN: over TLS the browser gets
  HTTP/2, so chunks are not held to 6 connections. (axum's own `http2` feature is for plain
  HTTP, not needed.)
* **The team certificate:** made with mkcert on one laptop, for `aav-orin`, `aav-orin.local`,
  `localhost`, `127.0.0.1` and the Orin's address. `tools/tls.sh` (`pixi run tls`) wraps it.
* **Where the files live** (never in git, logs or docs):

| File | Where | Who has it |
|---|---|---|
| the certificate and its key | `~/.config/aav/tls/aav.pem`, `aav-key.pem` | the Orin, and each laptop that serves |
| the team's root certificate (public) | `~/.config/aav/tls/rootCA.pem` | every MacBook, trusted with `mkcert -install` (Safari and Chrome use the Mac's keychain) |
| the root's own key (`rootCA-key.pem`) | mkcert's folder on the laptop that made it | that laptop only; never copied |

* `same_origin` today accepts only `http://`: it also accepts `https://` (step 1).
* **On the car (R10, decided 5 Dec):** `car.launch.py` passes `aav_web` the views, TLS and host
  flags from four launch arguments, each with the Orin's path as its default, and only when
  the files are there (else plain HTTP and no Views tab, as today, with a log line saying why):

| `car.launch.py` argument | Default (the Orin) | Passed when | Becomes |
|---|---|---|---|
| `web_views` | `~/aav/web-views` (`pixi run web-views --to-orin`) | its `index.html` exists | `views:=` |
| `web_views_assets` | `~/aav/maps/campus` (`pixi run campus --to-orin`) | the folder exists and `web_views` is on | `views_assets:=` |
| `web_tls` | `~/.config/aav/tls` (`pixi run tls --to-orin`) | `aav.pem` and `aav-key.pem` both exist | `tls_cert:=`, `tls_key:=` (port 8781) |
| `web_host` | `aav-orin` | always | `host:=` |

  An empty value turns that one off. `test_car_launch.py` checks each row.
* The WebSocket follows the page: `wss://` on HTTPS (the app already checks the protocol).

### 3. What WebGL2 loses

| Piece | WebGPU build | WebGL2 build | How we know |
|---|---|---|---|
| sky | Bevy `Atmosphere`, the sun at Ottawa's time now (or `#sun=` a time) | today's skybox and `DistanceFog` | Atmosphere needs compute (checked) |
| sun shadows | 4 cascades out to 300 m, 4096 px (`world-look` `Shadows::browser`) | 1 cascade out to 80 m, 2048 px | `light.rs` (checked) |
| the campus's look: pictures, trees, Christmas's snow and lights (5 Dec) | yes (`world-look`, Ravensim's own code) | yes | measured 5 Dec |
| grass blades (`bevy_grass`, 5 Dec) | yes, 60 m round the camera | **no**: compute shaders | bevy_grass's README; measured 5 Dec |
| bumps (normal maps) | only with `#bumps`: 33 MB more | the same | the download |
| directional lights | up to 10 | 1 | `light.rs` (checked) |
| frame rate | at least 30 fps (step 0's rule); 60 fps the aim | at least 30 fps | our budget |
| **everything else**: screens, panels, selector, chunks, editor, tests | same | same | |

The desktop's look does not change: `sim_cameras` draws the Atmosphere only when given `sun_time:=`.

### 4. One app, run as separate components (revised 6 Dec)

Ben, 5-6 Dec: "a full web version with the 3 windows provided by 3 web assembly components
then a console to show what's going on"; "we need the graphics in one screen and the cubes
in another and the map in another, so can we not stream the correct information"; "they
are just components so I can swap them in, like maybe we just want the rendering screen
full screen later or the debug screen".

**Decided: one wasm file, several instances.** The page runs the same app once per
window, each in its own `<iframe>` and canvas, each told its job by `?panel=`:

```text
  Views tab (the page's red bar picks the car for all five)
  ┌──────────────────────────────┬──────────────────┐
  │ WORLD   /views/?panel=world  │ DEBUG  ?panel=debug│
  │ the campus, the cars, the     │ blue cubes, lanes │
  │ plan, the sky                 ├──────────────────┤
  │                               │ MAP    ?panel=map │
  ├───────────────┬───────────────┴──────────────────┤
  │ CONSOLE (HTML) │ INPUTS GRAPH (HTML canvas)       │
  └───────────────┴──────────────────────────────────┘
  each: ⤢ full screen · ↗ alone (/views/?panel=world&car=61#sun=12:00)
```

| `panel=` | Draws | Streams (section 9) | Socket |
|---|---|---|---|
| `world` | the campus (scene), the cars, the plan, the sky, the view panel | `scene`; `campus.sdf`, `lanes.yaml` (paint), its pictures | selected frames |
| `debug` | the map's cells (blue cubes), the road's lines and paint, the lanes, the plan, what moves (orange), the things; ATTACH and the cameras | `cells`, `lanes`; `lanes.yaml` | selected; attached when ATTACH is on |
| `map` | the coarse map, the lanes, the buildings, the cars | `coarse`, `objects`, `lanes` | selected frames |
| `all` | today's one canvas with three viewports | every layer | as today |

| Why separate | |
|---|---|
| swap and resize | each window is its own element: full screen, alone in a tab, or left out |
| stream only what it draws | a map alone never fetches the 41 MB scene layer |
| one fails alone | a GPU error in one window doesn't take the others |

| What it costs | Kept small by |
|---|---|
| the wasm compiled 3 times, 3 copies of Bevy's memory, 3 GPU devices | the file is downloaded once: hashed, `immutable` (the browser's cache serves the other two) |
| 3 sockets to `aav_web` | the selected frames are about 8-19 kB/s each; only one attaches |
| the same camera in WORLD and DEBUG | WORLD sends its eye on a `BroadcastChannel` (same origin only); DEBUG and MAP follow it while it is fresh, else follow the car themselves |

Measured in step 5 (memory, fps, bytes, first picture: 3 instances against one).
**Lazy loading is of data, not code:** each instance fetches only its own layers.
`panel=all` stays, unchanged, for comparison and as a fallback.

**Size control:**

* hashed build folders, `Cache-Control: immutable`: one download per release;
* `.br` (brotli) and `.gz` made on the laptop beside each file; `aav_web` sends the one the
  browser takes and never compresses on the Orin;
* Bevy features only as used; `wasm-opt -Os` as today (step 0 also measures `-Oz`).

### 5. Code shared with the desktop windows

| Crate | Today | After |
|---|---|---|
| `world-view` (`ros/hud/aav_dev_window/crates/`) | scene, panels, feed; `web` feature without egui | a `panels` feature (egui, Bevy with `default-features = false`); `feed::Update` gets serde behind a `wire` feature |
| `feed-ros` (new, `aav_dev_window/crates/`, rclrs, no Bevy) | inside `dev_window`'s `src/ros.rs` | ROS messages to `feed::Update`, for `dev_window` and `aav_web` |
| `map-edit-view` (new, `aav_dev_window/crates/`) | in the `map_edit` binary | the editor's Bevy and egui, for both |
| `ladder-view` (new, `aav_dev_window/crates/`) | `ladder_window/draw.rs` | the tests screen's egui, for both |
| `world-scene` (new, `ros/hud/aav_world/crates/`) | in `world-app` | every car in its colour, for both |
| `world-ros` (new, `aav_world/crates/`, rclrs, no Bevy) | `world-app/src/ros.rs` `open_context`, `plan_node`, `qos`; `main.rs` `parse_domains` | the same, for `aav_world` and `aav_web` |
| `sky-look` (new, `ros/sim/aav_sim_cameras/crates/`, Bevy) | in `sim_cameras/src/lib.rs` | the Atmosphere or skybox setup, for `sim_cameras` and WORLD |
| `world-look` (new 5 Dec, `ros/sim/aav_sim_cameras/crates/`, Bevy) | `sim_cameras`' `scene.rs`, `christmas.rs`, `grass.rs` | Ravensim's pretty world (materials, pictures, sun and shadows, Christmas, blades) for `sim_cameras` and WORLD; files through a `Files` trait, never read itself |

* The logic stays Bevy-free and tested in `tools/test.sh`: `camera-core::sun`,
  `camera-core::pretty::{sky, haze}`, and the sky choice from an adapter's limits (new, in `camera-core`).
* `sky-look` is a Bevy crate on purpose: the one Atmosphere setup shared across two Cargo
  workspaces. Its tests compile Bevy, so they run in the web CI job, not in `tools/test.sh`.
* `world-view`'s `desktop` feature pulls Bevy's `3d` (and with it `webgl2`, threads, x11);
  shared crates never turn on `3d`.

**Parity: what each desktop window keeps** (G1):

| Desktop window | Same in the browser | Changed | Left out |
|---|---|---|---|
| `dev_window` | the scene, map, info pages, keys, console | lidar: a 0.2 m grid, not the raw cloud; goal, e-stop, cancel only on virtual cars with `--developer` | nothing |
| `aav_world` | every car in its colour, attach | the CARS window becomes the top bar's selector | placing other cars' bodies in a virtual car (`aav_world`'s own job) |
| `map_edit` | Align, Delete, Label; street tiles behind; save as a new folder | edits run on the server (section 10) | nothing |
| `ladder_window` | rungs, steps, verdicts, graphs, Run, Stop, the jacks | Run and Stop only with `--ladder-run` | nothing |

### 6. The car selector, the domains, the relay

**Where the choice lives:** the page's URL holds the car's **id** as `?car=42` (the hash stays
the tab: `#views`). The page sets the Views iframe's `src` to `/views/?car=42`; on a change it
sends the iframe `{"car":"61"}` by `postMessage` (same origin checked) and the app switches
without reloading.

**A car's id (R1, settled 5 Dec):** a domain alone can't name a relayed car (two laptops
may both run 61, and the Orin joins neither). So every place that names a car (`?car=`,
`postMessage`, `/ws/car/<id>`, `/api/snapshot?car=`, step 5b's `/api/car/<id>/...`) takes an id:

| Car | Id | Example |
|---|---|---|
| on a domain this `aav_web` joins (its own, or `--domains`) | the domain | `42`, `61`, `140` |
| relayed from a laptop (step 10) | domain `@` the laptop's name | `61@bens-mbp` |

Ids are this server's: the same laptop's `61` is `61` on its own page and `61@bens-mbp` on the
Orin's. A relayed car is never on a domain the server joins, so the two kinds can't clash.

**Selected and attached:**

| State | How | Socket | Frames (section 7) | ROS on that domain |
|---|---|---|---|---|
| listed | heard on a domain `aav_web` joins | none | none | `/system/car`, `/system/parts`, the pose (always) |
| selected | chosen in the top bar | `/ws/car/<id>` open | `car`, `parts`, `pose`, `plan`, `things`, `maps` | + `/plan`, `/world/things`, the other tabs' topics (the panel's listener) |
| relayed (step 10) | a laptop's relay | `/ws/car/<id>` open | `car`, `pose` only | none: no ROS; **Attach** greyed |
| attached | **Attach** pressed | the same, after `attach` | + `voxels`, `lidar`, `camera`, `update` | + the voxels, lidar, the asked cameras, the info pages' topics |

* One subscription per topic, shared by every browser; dropped 5 s after the last one leaves.
* **A hidden tab (R2, settled 5 Dec):** the app closes its socket on `visibilitychange`
  (hidden), and the page stops asking for `/api/snapshot`; shown again, the socket opens
  again and its first frames are the latest of each, as on a new selection. So a hidden tab
  costs nothing, not even `pose` (section 11). `detach` stays for the Attach button.
* **The other tabs follow the car too** (Ben, 5 Dec, step 2's brief: "every tab follows the
  selected car"): CAR, HOPS, NODES, ROS and Parts read `/api/snapshot?car=<id>`, made from
  that car's domain by a watch-only copy of the page's own listener (panel-feed). On another
  car than the page's own they are read only: no Drive, no Parts swaps, and the server
  refuses a `POST /api/drive` or `/api/parts` that names another car.
* A domain's selected-only subscriptions start at the first ask (a socket, or a snapshot)
  and are dropped 10 s after the last; the pose and `/system/car` stay (listed).
* G4's 2 s: from the choice to the new car's first pose drawn. The pose is already heard on
  every listed domain, so there is no DDS discovery to wait for.

**The registry:** world-core's `cars::Registry`, by path, inside `aav_web`. `Car` keeps no
last-heard time, so `aav_web` keeps one beside it (`heard_s`). Domain 42 is always listed when
it is joined, even unheard ("the real car: not heard"): new code in `aav_web`, not in `Registry`.

**The page's own car (R7, settled 5 Dec):** always listed, first after the real car, whatever
its domain, heard or not ("this page's car (domain 140): not heard"). `Registry::hear_own_car`
keeps the domain rule on 42 and 61-80 and takes either kind on any other domain (a test run's
94, 117, 140...), as long as the car says the domain it was heard on. Who feeds the registry:

| Domain | Node (`/system/car`, `/system/parts`) | The pose (`heard_s`) |
|---|---|---|
| its own | `web_parts` (`parts_ros.rs`), as today | `web_views` (`views_ros.rs`), only with `--views` |
| each other | `web_cars` (`cars_ros.rs`), watch only | the same node |

`/api/cars` doesn't need `--views`; without it the own car's `heard_s` is from `/system/car`
alone (said again every 2 s).

**Domains (decided 4 Dec):**

| | Decided |
|---|---|
| `--domains` default | `aav_web`'s own `ROS_DOMAIN_ID`: today's behaviour. Virtual cars (61-80) and test runs (94, 140...) keep working |
| the own domain | today's nodes (`web`, `web_parts`, `web_views`) as they are: `--drive`, `--parts` and the rosout they have today unchanged |
| each other domain in the list | a new **watch-only** context: no publishers, no clients, rosout and parameter services off, best-effort keep-last-1 (latched topics transient-local), as `aav_world` does |
| allowed others | 42 (`SUBNET`) and 61-80 (`LOCALHOST`): `guard::plan`'s rule |
| the Orin | `car.launch.py` passes `domains='42'` explicitly (its own domain; no extra context). Never 61-80: a test checks |
| a laptop | `--domains 42,61-80` when asked: the real car and its own virtual cars |

* **`Plan::watch_only(domain)`** (new, world-core): today's plan without the virtual car's
  `spawn_entity` and `set_entity_state` clients and `/vehicle/sim/truth`; each subscription
  marked `Always`, `Selected` or `Attached` (today's `attached_only` becomes this). The panel's
  listener in that context (the other tabs) follows the same rules: no publisher or timer that
  sends, rosout and parameter services off, every subscription best-effort on 42.
* **Contexts are opened before tokio starts**, one at a time: `open_context` sets discovery
  variables in the process's environment (`world-ros`, moved from `world-app`).
* The HTML tabs (CAR, HOPS, NODES, ROS, Parts) follow the selector (above); the Drive tab and
  the Parts swaps stay on the page's own car, labelled "this page's car: domain N".

**What each server lists:**

| Page | Lists |
|---|---|
| the Orin's | the real car (42); a laptop's virtual cars through the relay, pose only |
| a laptop's | its own domain, and 42 and 61-80 when given `--domains` |

**The relay (DQ1; decided 4 Dec: a relay, not DDS over the network):**

```text
  laptop: virtual cars (61-80, LOCALHOST)          the Orin
  aav_web --domains 61-80 --relay-to URL ── wss /ws/relay ──▶ aav_web --relay-in
       sends only: hello, car, pose (≤ 5 Hz a car)              lists them, pose only; no ROS
```

| Way | Why not / why |
|---|---|
| The Orin's `aav_web` joins 61-80 over `SUBNET` | the virtual cars would have to leave `LOCALHOST`: their DDS traffic on the car's WiFi, and two laptops both using 61 would clash; 20 more DDS participants on the Orin |
| **A relay over one WebSocket** (chosen) | virtual cars stay `LOCALHOST`; about 1 KB/s a car; the Orin joins no domain for them and writes nothing to ROS; cars are keyed by (laptop, domain), so laptops can't clash |

The Orin's side accepts only `hello`, `car` and `pose`; at most 4 relays and 20 cars each; a car
claiming domain 42 or kind real is refused; a car goes 5 s after its last frame.

### 7. The wire (decided 4 Dec)

**Endpoints** (`aav_web`; every one also over HTTPS):

| Endpoint | What | Step |
|---|---|---|
| `GET /views/`, `/views/manifest.json` | the app (section 1) | 1 |
| `GET /api/cars` | the cars it hears (below) | 2 |
| `WS /ws/car/<id>` | one car's frames ([car id](#6-the-car-selector-the-domains-the-relay)); takes `attach`, `detach`, `cameras` | 2, 4 |
| `GET /api/snapshot?car=<id>` | the other tabs' JSON for that car (no `car`: the page's own) | 2 |
| `WS /ws/views` | today's frames, own domain; kept until the app moves to `/ws/car/<id>`, then removed | 4 |
| `GET /api/maps` | `[{"map":"campus","rev":"1733300000-48213","layers":["fine","coarse","ndt","lanes","stops","objects","scene"]}]` | 3 |
| `GET /maps/<map>/chunks/<layer>/<i>_<j>.<ext>?rev=<rev>` | a chunk file; `immutable` (the `rev` changes the address) | 3 |
| `POST /api/car/<id>/goal`, `/estop`, `/cancel` | DEVELOPER's commands: virtual cars, `--developer` only | 5b |
| `/api/edit/...` | the editor (section 10) | 7 |
| `GET /tiles/<z>/<x>/<y>.json` | street lines for EDITOR's background, from `--streets FILE.pmtiles` | 7 |
| `GET /api/ladder`, `POST /api/ladder/run`, `/stop` | TESTS (step 9) | 9 |
| `WS /ws/relay` | the relay's way in, `--relay-in` only | 10 |

`rev` = the map folder's newest file and its whole size (`<seconds>-<bytes>`), every file
in it counted (`chunks.yaml`, each layer's folder, `campus.sdf`, `textures/`...), checked every
10 s. **R4 (settled 5 Dec, step 3):** not `chunks.yaml` alone: `ndt-chunks` writes `ndt/`
without touching it, and a browser would keep the old chunks under `immutable`. A walk of the
campus (about 5,000 files) takes milliseconds. The test: a rewritten `ndt/` chunk changes the `rev`.

**`/api/cars`:** a JSON array, one object a car, the real car first, then the page's own car,
then the rest by domain:

| Field | Type | From |
|---|---|---|
| `id` | string | the car's id (section 6) |
| `own` | bool | the page's own car (its `ROS_DOMAIN_ID`): Drive and Parts swaps only there |
| `default` | bool | the car a page without `?car=` opens on: the real car if heard, else the page's own (`/api/cars` only, not the `car` frame) |
| `name` | string | `/system/car` (`Announcement::name`); "the real car" for an unheard 42 |
| `domain` | number | the domain heard on |
| `kind` | `"real"` or `"virtual"` | `Kind::word` |
| `colour` | `"#rrggbb"` | `Car::colour` |
| `car_file` | string | `Car::car_file` |
| `fake_parts` | bool | `Car::has_fake_part()` |
| `heard_s` | number or `null` | seconds since `/system/car` or the pose was last heard; `null`: never |
| `relayed_from` | string or `null` | the laptop's name for a relayed car |

**Frames from `aav_web`** (in `views-wire`). Text frames are JSON with a tag `t`; binary frames
start with a kind byte, little-endian. Everything in `map`: metres, radians, seconds, m/s.

| Frame | Kind | Fields | Rate | When |
|---|---|---|---|---|
| `car` | text | `{"t":"car", …}`: the `/api/cars` fields (step 2) | first, then on change | selected |
| `parts` | text | `{"t":"parts","list":[{"slot","part","source"}]}` (world-core's `Part`) | first, then on change | selected |
| `pose` | text (today) | `x, y, yaw, v, stamp` | ≤ 10 Hz | selected |
| `plan` | text (today) | `xy` | on change | selected |
| `things` | text (today) | `list: [{id, kind, x, y, l, w, yaw}]` | ≤ 10 Hz | selected |
| `maps` | text | `{"t":"maps","map","rev"}` | first, then on change | selected |
| `voxels` | binary 1 (today) | `u32 n`, n × (`f32 x, y, z`, `u8 band`) | ≤ 5 Hz, 3,000 | attached |
| `lidar` | binary 2 | below | ≤ 5 Hz, ≤ 20,000 points | attached |
| `camera` | binary 3 | below | ≤ 5 Hz a camera, only the asked ones | attached |
| `update` | text | `{"t":"update","u": <world-view feed::Update>}`: the info pages' rows | each kind ≤ 10 Hz; logs in batches at 2 Hz | attached |

```text
  lidar   u8 2 | f64 stamp | f64 x0 | f64 y0 | u32 n | n × (i16 dx, i16 dy, i16 z)
          dx, dy, z in cm from (x0, y0) = the car's map position at the stamp (±327 m round it);
          the cloud thinned to one point per 0.2 m cell, the nearest 20,000 kept
  camera  u8 3 | u8 name length | name (UTF-8, "front_left") | f64 stamp | u16 width | u16 height | JPEG
```

**The camera path (one for both kinds of car):**

| Car | Source | Done where |
|---|---|---|
| real | `/perception/camera/<c>/preview/compressed` (`camera_stream` on the Orin: 320 px JPEG, once a second today) | passed through as it is |
| virtual | `/sensors/camera/<c>/image_raw` (`sim_cameras`) | shrunk to 320 px and JPEG'd on the laptop by `stream-core::preview::jpeg` |

The real car's previews come at `preview_period` (1 s). Faster is a change to the car's
config, measured first (step 4). The camera Pi's WebRTC page stays for people; the app doesn't use it.

**Which step sends which frame (R9, settled 5 Dec):** step 2 adds only `car` to
`views-wire`, the selection's summary; on `/ws/car/<id>` it sends `car` and today's frames
(`pose`, `plan`, `things`, `others`, and `voxels` while selected, as `/ws/views` does today).
`maps` starts in step 3; `parts`, `lidar`, `camera`, `update` and Attach in step 4 (then
`voxels` moves behind Attach).

**The `update` frame (R11, settled 5 Dec, step 4):** world-view's `feed::Update` crosses
the wire as JSON, all but six of its variants.

| Part | Settled as |
|---|---|
| serde | a `wire` feature in `hud-core`, `map-core`, `debug-core` and `nav-core`: `#[cfg_attr(feature = "wire", derive(Serialize, Deserialize))]` on each type `Update` carries; off by default, so the car's screens build as before. A `Fraction` is read back through `Fraction::new` (kept inside 0..=1) |
| `world-view` gating | a new `feed` feature (`feed`, `car_frames`, `diagnostics`, `events`, `plots`, `radar`: no Bevy, no rayon); `desktop` takes it; `wire` = `feed` + the serde features. `map-core`'s SQLite (the place search) goes behind a default `places` feature, so `wire` builds for wasm32 (`cargo build -p world-view --no-default-features --features web,wire --target wasm32-unknown-unknown`) |
| on the wire | every variant but **Cubes, Road** (the `voxels` and `lidar` frames carry them), **Picture** (the `camera` frame), **Map, Costmap, LocalCostmap** (the grids: the map streams as chunks): `#[serde(skip)]`, so writing one is an error, never a frame. feed-ros's `Which::Wire` doesn't subscribe to them, nor to Ravensim's truth (the watch-only plan has none) |
| budget | each kind at most 10 Hz, keyed by its variant and row (`Debug.Heard.Imu`, `Sample.EkfSpeed`); the logs in a batch every 0.5 s, at most 50 a batch (then one line says how many were left out) |
| `lidar_mount()` | reads no file: `include_str!` of `vehicle.yaml` at compile time (as `body()`, `car_shape()` and `radar::mount()`), on wasm too |
| views-wire | carries `u` as JSON (`views_wire::Json`), so it needs no world-view; `aav_web` writes it with world-view's `wire`, the browser counts it by variant in step 4 and decodes it with `wire` in step 5 (the pages) |
| `web-app`'s new dependencies | `world-view` (`wire`, no default features), `feed-ros` (with `ros`), `stream-core` (a virtual car's pictures made JPEGs) |

**From the browser** on `/ws/car/<id>` (text, at most 10 a second; anything else is ignored and logged):

| Message | Does |
|---|---|
| `{"t":"attach"}` | start the attached frames for this socket |
| `{"t":"detach"}` | stop them (closing the socket does the same) |
| `{"t":"cameras","list":["front_left","front_right"]}` | which cameras to send; `[]`: none |

These change only what `aav_web` subscribes to. Nothing from the browser reaches ROS on this socket.

**The relay's frames** (`/ws/relay`, laptop to Orin): `{"t":"hello","from":"<laptop name>"}`
first, then `car` and `pose` frames as above, each with a `"domain"` field.

### 8. Safety and security

| Domain | `aav_web` may |
|---|---|
| **42** in a new context | subscribe, best-effort only; nothing else (`guard::check`) |
| **42** as the Orin's own domain | today's: rosout and parameter events of `web`; with `--drive`, its buttons and e-stop (unchanged) |
| 61-80 | watch-only; with `--developer`, also a goal, the e-stop (may set it, never clear it) and cancel, only while every part in `/system/parts` is SIM |

* The command rule moves into world-core: `guard::may_command(car, developer)`. `dev_window`'s
  `may_command` (`src/ros.rs`) and `aav_web` both use it. `Plan::developer(domain)` adds the goal
  and e-stop publishers and the cancel client; `check()` refuses it on 42.
* **The rule changes (R14, settled 5 Dec), and says so:**

| | Today (`dev_window`'s `may_command`) | From step 5b (`guard::may_command`) |
|---|---|---|
| asks | `--developer`, and the car's ROS on this computer | `--developer`, **and** a virtual car (never 42), **and** every part in `/system/parts` SIM |
| where the writers live | the developer window's own node | a `Plan::developer` context, made only with `--developer`; on `aav_web`'s own domain a node `web_developer` in its own context, with the same plan's writers |

  Stricter than today: a virtual car with one REAL part (a bench part, replayed data) gets no
  goal. G7 and step 2's guard test say "without `--developer`": that test makes no
  `Plan::developer`, and it checks the whole process's new contexts.
* **Host allowlist (new, every request):** `Host` must be `localhost`, this computer's name
  (the `gethostname` crate) or `<name>.local`, an IP address, or a `--host NAME` (the Orin's
  launch adds `aav-orin`). This stops DNS rebinding, which needs a name the attacker controls:
  any IP literal is let through, so no crate lists the computer's own addresses (R6, decided 5 Dec). `Origin`, when sent, must be `http://` or `https://`
  and an allowed host, for every `POST` and every WebSocket.
* No login (DQ4): anyone on the car's network may use what the flags turn on. `--developer`,
  `--edit-maps`, `--ladder-run` and `--relay-in` are off by default.

### 9. The chunk streamer

| Choice | Decided | Why |
|---|---|---|
| chunk files | **HTTP**, `GET /maps/...?rev=` | the browser's cache, parallel requests, no Orin state; the files already exist |
| live data | the WebSocket | small, frequent |
| who decides which chunks | **the browser** | it knows its focus; the Orin keeps no per-client state |
| the rule | `world-view`'s `view.rs` and `chunks.rs` (`ChunkGrid::near`, `ViewModel::wanted`, `CHUNK_REACH`), extended; no new module | one copy of the rule |

**Which chunks:**

| Ring round the focus | Layers |
|---|---|
| the car's own: 3 × 3 chunks and its route 100 m ahead (`map_chunks::wanted`, `CHUNKS_AHEAD`) | fine costmap; NDT only while its key (N) is on; everything in the next row |
| to 200 m (`CHUNK_REACH`); 400 m when the camera is above 100 m | coarse costmap, lanes, stops, objects, scene |

The first ring is what the car itself loads; the 200 m and 400 m rings are the browser's own.

* **Order:** nearest first; at most 6 requests at once (HTTP/1.1) or 16 (HTTP/2); a request whose
  chunk has left the ring is cancelled (`AbortController`). A focus jump starts again from the
  new focus.
* **Cancel (R13, settled 5 Dec, step 3):** `ehttp` 0.5 can't abort a fetch, so the app's files
  go through the browser's own `fetch` (`web-sys`), each with an `AbortController`; the
  answer's bytes are read with `wasm-bindgen-futures`. `web-sys` features added: `AbortController`,
  `AbortSignal`, `RequestInit`, `Response` (and the crate `wasm-bindgen-futures`). On a laptop (no browser) `ehttp` stays,
  and a cancelled answer is dropped when it comes.
* **Cache:** at most 64 MB of chunk data in memory, the farthest dropped first (a 400 m ring is
  about 13 × 13 = 169 chunks a layer, so a count limit would be too small). The browser's own
  HTTP cache sits below it; with `rev` in the address, nothing is revalidated.
* **Served:** `ServeDir` with `precompressed_br().precompressed_gzip()` and no
  `CompressionLayer`; a chunk with no `.br` beside it is sent plain. `pixi run campus` writes the
  `.br` and `.gz`. (`ServeDir` sends `Last-Modified`, no ETag: the `rev` makes that moot.)
* **Staleness:** the status line shows the map and its `rev`; a `maps` frame with a new `rev`
  makes the app fetch again. Comparing with the attached car's own map folder is a Future Improvement.
* **map-chunks on wasm:** its `rayon` goes behind a `parallel` default feature; the web build
  uses `default-features = false`.

**Sizes measured 4 Dec (`maps/campus/chunks`):** fine about 67 KB a chunk, coarse 4 KB, NDT
about 200 KB; 625 costmap chunks, 699 NDT. At 30 m/s a new row of 7 chunks about every 2 s:
under 200 KB/s with NDT off. The scene layer is not counted yet (step 3 measures it; today's 12
meshes are 3.7 MB gzipped for the whole campus).

**The scene layer (decided 4 Dec):** today's campus meshes (`meshes/*.obj`) cut into chunks.
**Trees and grass are in** (Ben, 5 Dec: "I would love it if it looked like Ravensim with snow
and grass and all that stuff"): since 5 Dec WORLD reads `campus.sdf` and draws every visual
shape with Ravensim's look (`world-look`), the whole campus at once (about 24 MB gzipped the
first time, cached a day). Step 3 cuts the same shapes, trees and grass included, into chunks.

```text
  scene/<i>_<j>.bin        little-endian; no file = no triangles there
  offset  size  field
  0       4     magic "AAVS"
  4       2     version = 1 (a reader refuses any other, and says so)
  6       2     material count M
  8       4     i (i32)
  12      4     j (i32)
  16      8     origin x (f64, m): the chunk's lower-left corner in map (chunks.yaml's grid)
  24      8     origin y (f64, m)
  32      ...   M materials: u8 name length, name (UTF-8), u8 r, g, b, a (sRGB),
                f32 roughness, f32 metallic, u8 flags (1: picture coordinates,
                2: corner colours)
  then, per material in the same order:
                u32 vertex count V, u32 index count I,
                V × f32 x, y, z (m from the origin, z up), V × f32 nx, ny, nz (unit),
                with flag 1: V × f32 u, v (OBJ's: v grows upwards),
                with flag 2: V × u8 r, g, b, a (linear, as the OBJ's corner colours),
                I × u32 index (triangles, counter-clockwise seen from outside)
```

The flags byte came in while building step 3: the campus's pictures (bricks, tarmac) need
their coordinates, and the trees their corner colours, to look as Ravensim draws them. A
material's name is the `campus.sdf` shape it came from, so WORLD draws it with that
shape's own look (`world-look`); a reader without the world has the colour.

* **Edge rule:** a triangle belongs to the one chunk that holds its centroid; it is not cut.
  The tiler first splits any triangle longer than 32 m, so none sticks out more than that.
* `chunks.yaml` **version 3** lists `scene` in its `layers`. **R3 (settled 5 Dec, step 3): both.**
  The version goes up to 3: the format changed. A reader built before step 3 refuses the file
  (it reads every layer name into a strict enum before its version check, so it says "unknown
  variant `scene`"): a refusal, never a wrong map. From step 3 on, a reader checks the version
  first, then skips a layer name it doesn't know (`Manifest::skipped` lists them): the next new
  layer needs no new version; only a change to an existing layer's meaning does.
  `pixi run campus` rewrites the local file.
* **Why not glTF or OBJ:** glTF needs Bevy's `gltf` loader in the web build (more size) and a
  JSON parse per chunk; OBJ is text, several times bigger, slow to parse in wasm. This layout
  is read straight into a Bevy `Mesh`.

### 10. The editor on the server (decided 4 Dec)

The browser draws and sends **edit commands**; `aav_web` applies them with the existing
`map-edit` crate and saves. No map logic runs in the browser.

| Endpoint | Body | Reply |
|---|---|---|
| `POST /api/edit/open?map=<name>` | none | the session: the map's labels, alignment, cells, points removed. One session per server; another page gets 409 "open on another page" |
| `POST /api/edit/apply` | one `map_edit::Edit` as JSON (its serde) | its `Effect` |
| `POST /api/edit/undo` | none | the edit undone |
| `GET /api/edit/kept/<i>_<j>` | none | that chunk's NDT points kept: one bit a point |
| `POST /api/edit/save` | none | `{"saved":"campus-edit-1"}` |
| `POST /api/edit/close` | none | |

**Saves:**

* `Editor::save` as it is: the whole map into `<out>.partial/`, then renamed; never over a folder.
* `<out>` = `next_free(source)`: `<source>-edit-<n>`, beside the source, inside `--edit-maps DIR`.
* **One save at a time:** a lock in `aav_web`, and `DIR/.aav-save.lock` made with `create_new`
  against another process. (`Editor::save` deletes a leftover `.partial`, so two saves must not overlap.)
* Files are copied as today, **no hard links**.
* A saved folder is never loaded into a driving car; a person restarts the car with it.
* DQ4: the Orin may run `--edit-maps` too.

**New edit types (step 8, after the port):** `map_edit::Edit` gains

| Edit | Fields |
|---|---|
| `LaneLineType` | lanelet id, side (left or right), type (solid, dashed, none) |
| `LaneDirection` | lanelet id, reversed |
| `CentreLine` | lanelet id, points (map, m) |
| `StopLine` | add, move or delete; two end points |
| `StopSign` | position, yaw |
| `Object` | class, outline (map, m), height (m) |
| `TestArea` | name, outline: stored in the `objects` layer as class `test_area`, height 0 |

A lanelet's edit rewrites every `lanes/<i>_<j>.osm` it touches, and `lanes.osm`.

### 11. Performance budgets

| What | Budget | How measured | Step |
|---|---|---|---|
| Orin: `aav_web`, one browser selected | at most 5 % of one core above today's (about 12 %, 3 Dec) | `top -b -d 1 -n 60 -p <pid>`, the mean, with and without the browser | 2 |
| Orin: `aav_web`, 3 browsers attached, lidar and 2 cameras | at most 15 % of one core above today's | the same | 4 |
| Orin: chunk files | no compressing on the Orin | the route test (no `CompressionLayer` on `/maps/`) | 3 |
| Browser, WebGPU, WORLD with Atmosphere, MacBook, 1440 × 900 | at least 30 fps (60 the aim) | the app's frame time in its status line, mean over 30 s of the demo orbit | 0, 6 |
| Browser, WebGL2 | at least 30 fps | the same | 0, 6 |
| Browser tab memory | under 1.5 GB | Chrome's task manager after CUJ 2's flight 3 times | 3 |
| WiFi, one attached browser | under 1.5 MB/s | the browser's network panel: bytes over 60 s attached, ÷ 60 | 4 |
| WiFi, a hidden tab | nothing: its socket closed, no snapshot asked (R2) | the same, tab hidden | 2, 4 |
| First load | no limit (DQ2); CI warns above 15 MB brotli | the network panel's load time, cable to the Orin, cache off | 0, CI |

* The lidar subscription is best-effort keep-last-1; a cloud less than 200 ms after the last one
  sent is dropped before it is thinned. If step 4 measures the Orin over budget, the real car
  sends only its voxels (as today) and the lidar frame stays for virtual cars.

---

## Measured (step 0)

Measured 5 Dec on the spike branch `screens-0`, on an M4 Max MacBook (macOS 27.2).
How it was measured: the spike's `tools/web_views_spike.sh`, removed in step 1; to repeat
the numbers now, `pixi run web-views` (both builds and their sizes) and
`pixi run web-views-check` (which build starts, its frame rate). Pictures: `~/aav-tests/2026-12-screens-0/`.

**What the spike adds** to twin step 8's app, in both builds: `bevy_egui` (a panel, its fonts),
Bevy's text and `default_font` (a label), `tonemapping_luts`; a demo orbit while no car is
heard; a frame counter (mean over 30 s after 8 s warm-up). The WebGPU build adds Bevy's
`Atmosphere` on the world view (the sun over Carleton from `camera-core::sun`; `#sun=` a time).

### Size (the wasm and its JS glue)

| Build | wasm-opt | raw | gzip -9 | brotli -q 11 |
|---|---|---|---|---|
| today's (WebGL2, no egui, no text), 4 Dec | -Os | 26.7 MB | 6.84 MB | 4.12 MB |
| **WebGPU** + Atmosphere, egui, text, LUTs | -Os | 39.1 MB | 10.5 MB | **6.64 MB** |
| WebGPU | -Oz | 33.3 MB | 10.3 MB | 6.62 MB |
| **WebGL2** + egui, text, LUTs | -Os | 41.1 MB | 11.3 MB | **7.18 MB** |
| WebGL2 | -Oz | 35.3 MB | 11.1 MB | 7.16 MB |

* Both are under the 15 MB brotli warning line (DQ2). Brotli saves a third over gzip.
* `-Oz` saves 6 MB raw but only 0.02 MB brotli: **keep `-Os`** (faster code, same download).
* The WebGL2 build is the bigger one (its shaders go through naga's GLSL writer).

### In the browser (1440 x 900, demo orbit, campus model from `maps/campus`)

| What | WebGPU build | WebGL2 build |
|---|---|---|
| Chrome 158 (headless shell, `--enable-unsafe-webgpu --use-angle=metal`), `http://localhost`: starts? | **yes**: adapter "apple metal-3", Bevy `BrowserWebGpu` | **yes**: ANGLE Metal, Apple M4 Max |
| the same: Atmosphere? | **yes**: the plugin loads, the sky draws (`chrome-webgpu.png`) | no (as designed): "AtmospherePlugin not loaded ... compute shaders"; flat dark sky (`chrome-webgl2.png`) |
| the same: frame rate, vsync on (30 s mean, p95 frame) | **60.0 fps**, p95 17.3 ms, worst 18.4 ms | **60.0 fps**, p95 17.0 ms, worst 18.1 ms |
| the same, vsync and frame cap off (headroom) | 681 fps, p95 1.9 ms | 474 fps, p95 3.7 ms, worst 87.5 ms (one stall) |
| the same: console errors | none but `ewebsock` (no `/ws/views` without `aav_web`: expected); warning: egui's `TEXTURE_BINDING_ARRAY` missing (harmless) | the same, plus Bevy's "plugin not loaded" warnings for compute-only features |
| Chrome headless **without** a GPU (SwiftShader) | WebGPU adapter found, then `DeviceLost` ("valid external Instance reference no longer exists"): no frame | 2.6 fps |
| WebKit off screen (`tools/page_shot.swift`) | offers a WebGPU adapter ("apple"); the app drew no frame in a hidden window: **inconclusive** | not tried |
| **Safari 27.2 on screen** | **waits on Ben's check** (`~/aav-tests/2026-12-screens-0/OPEN-ME.md`) | waits on Ben's check |
| over HTTPS from another MacBook | not measured: no team certificate yet (step 1's `pixi run tls`); localhost is a secure context too | not measured |
| first load from the Orin, by cable | not measured (no Orin on this network) | not measured |
| `aav_web` CPU on the Orin, serving it | not measured | not measured |

### Against the pass rule

| Rule | Now |
|---|---|
| WebGPU starts and draws the Atmosphere in **Chrome**, >= 30 fps at 1440 x 900 | **pass** (localhost, headless, Metal) |
| the same in **Safari** | **waits on Ben** (on screen; WebKit can't be judged off screen) |
| over HTTPS from a laptop | waits on step 1's certificate (localhost stood in) |
| WebGL2 >= 30 fps | **pass** in Chrome; Safari waits on Ben |
| first load from the Orin by cable, measured | waits on the Orin |

* For CI (M12): headless Chrome on SwiftShader can't run the WebGPU build (`DeviceLost`), so
  its WebGPU smoke test needs a GPU runner (the nightly Mac) or a newer SwiftShader; WebGL2
  on SwiftShader starts (2.6 fps), enough for a smoke test.
* **Where the browser comes from (M12, decided 5 Dec):** Playwright for Python from
  conda-forge, in pixi's `webviews` environment (`playwright-python`); its Chromium from
  Playwright's own download, once per computer: `pixi run -e webviews playwright install
  chromium` (on CI with `--with-deps`, for Ubuntu's libraries). Neither is in git. Flags:
  WebGPU on a Mac `--enable-unsafe-webgpu --use-angle=metal`; WebGL2 on CI
  `--use-angle=swiftshader --enable-unsafe-swiftshader`; `--disable-features=WebGPU` stands
  in for a browser without it.

### Built in step 1 (5 Dec)

Both builds from one source (`pixi run web-views`): **WebGPU 6.64 MB, WebGL2 7.19 MB brotli**
(39.1 and 41.2 MB raw), as step 0 measured. The served headers, checked with curl: the
`.br` sent when the browser takes it, `immutable` only inside a hashed folder, `no-cache` for
`index.html` and `manifest.json`, HTTP/2 over TLS, 421 for a foreign `Host`.

| Check (5 Dec, M4 Max, headless Chrome for Testing 159 via Playwright, 1440 x 900, `aav_web` on domain 181 with `--views` and a throwaway mkcert certificate) | Build picked | Sky | Frame rate | Console errors |
|---|---|---|---|---|
| `https://localhost:8792/views/` (HTTPS, HTTP/2), `#sun=` midday | WebGPU | Atmosphere (blue sky drawn) | 60.0 fps mean over 30 s, p95 18.4 ms | none |
| `http://127.0.0.1:8791/views/` (a secure page: loopback) | WebGPU | Atmosphere | 60 fps | none |
| the same with no `navigator.gpu` (a browser without WebGPU) | WebGL2, "this browser has no WebGPU" | skybox | 60.0 fps mean, p95 20.9 ms | none |
| WebGPU offered, then broken (`--broken-webgpu`) | WebGPU, then WebGL2 at once (the loader's fallback) | skybox | 60 fps | none after the fallback |
| CI's way: WebGL2 forced on SwiftShader (no GPU) | WebGL2 | skybox | 3.4 fps | none |

* Still to check by hand: Safari on screen; HTTPS from another MacBook with the team
  certificate trusted (`pixi run tls --install`); the Orin (`car.launch.py`'s new arguments, R10).
* Seen: Bevy's default font has no middle dot (the label uses dashes); the campus model's
  buildings show shadow stripes under the Atmosphere's sun, as in step 0: fixed 5 Dec (below).

### The look (5 Dec)

Ben, in Safari (WebGPU, 61 fps): "it's flickering a lot and it's not very nicely coloured ...
I would love it if it looked like Ravensim with snow and grass and all that stuff."

| Problem | Cause | Fix |
|---|---|---|
| salmon and beige patches crawling over walls and roofs as the camera moves | **z-fighting**: the views drew `solids.obj` (the campus's collision mesh, one colour) in exactly the place of the brick and stone walls | WORLD draws `campus.sdf`'s visual shapes only, as Ravensim does |
| shadows smeared and swimming | Bevy's default cascades (150 m, 2048 px; WebGL2 one cascade) over a 250 m view | `Shadows::browser`: 4 cascades to 300 m, 4096 px, stronger biases; WebGL2 one cascade to 80 m |
| plain colours, grey ground, no trees or grass | 12 meshes in flat colours, no pictures | `campus.sdf` read as Ravensim reads it (`sim-core` `World::drawn_from_text`: no file reads); each shape by `world-look`, shared with `sim_cameras` |

**Checked 5 Dec**, headless Chrome on an M4 Max, `web-views-check --serve --assets maps/campus`:

| Check | Before (step 1) | After |
|---|---|---|
| walls changing between still frames 0.05 degrees of orbit apart (pixels no 4 px shift explains) | 2.4 to 3.9 % of WORLD | 0.03 % (the Christmas bulbs' twinkle) |
| WebGPU, demo orbit | 60 fps | 60 fps (p95 17 to 19 ms), blades on |
| WebGL2, demo orbit (no WebGPU) | 60 fps | 30 fps (p95 34 ms): the whole campus, trees and pictures |
| bundle, brotli | WebGPU 6.65 MB, WebGL2 7.20 MB | WebGPU 7.04 MB, WebGL2 7.29 MB |
| campus files, gzip, first load | 3.8 MB (12 meshes) | about 24 MB (14 MB meshes, 9.5 MB pictures; cached a day) |
| Ravensim's own pictures (`sim_cameras` on the campus, Christmas) | | the same: pixel for pixel with `--grass off`; with blades, within their run-to-run noise |

* Safari on screen: waits on Ben (`~/aav-tests/2026-12-screens-look/OPEN-ME.md`).
  bevy_grass's README says Safari 27 rejected a shader in Bevy 0.20's standard material;
  step 1's build drew in Ben's Safari, so it is untested here: `#grass=off` if it stops.
* The page's address takes `#sun=`, `orbit=` (held still), `height=`, `season=`, `bumps`,
  `grass=off`; `web-views-check` takes `--assets DIR` and `--hash`, `--shots N` for frame diffs.

### The campus like the real Carleton (5 Dec, later)

Ben: "snow and grass and stuff. That bevy foliage (grass and trees) and atmosphere stuff";
"some roads, road markings and bump mapping to make it look like pavement". All of it is
`world-look` and `camera-core`, so Ravensim's pretty pictures get the same; **the simple
pictures do not change** (checked pixel for pixel).

| Part | What it does | Where |
|---|---|---|
| winter (Christmas, by the date) | grass under snow, some green and straw showing; roofs white; roads, lots, paths and kerbs cleared and wet (darker, a sheen); a snow bank along every kerb | `camera-core` `winter.rs`; `material::spawn_shape` |
| winter trees | three in ten evergreen (three tiers, snow on each top), the rest bare (a leader, seven forked limbs); the lights up an evergreen's cone | `winter.rs`, `christmas.rs` |
| summer | as before: green grass, round crowns, blades within 60 m on WebGPU | - |
| trees | from OpenStreetMap already (`natural=tree`, tree rows, a scatter in woods: 7,918) | `tools/campus_world.py` |
| road paint | from the lane map (`lanes.yaml`): yellow centre dashed, solid or double as OpenStreetMap's tags say, none on a one-way road; white dashed lane lines; white edge lines; stop lines. 6 mm over the road and a depth bias: no flicker | `camera-core` `paint.rs`, `world-look` `markings.rs` |
| pavement bumps | **made from each picture in the browser** (its light and dark as height), not fetched | `camera-core` `pretty::bumps_from` |

**Bumps: the choice.** The campus's `_n.png` are 29.5 MB gzipped. Options: smaller or
JPEG normals (still MBs, a JPEG decoder in the bundle), KTX2 (an encoder in the build),
normals in a shader (a material of our own, on two GPU APIs). Recommended and done: **make
them from the pictures on the CPU** at load. `tools/campus_world.py` draws each picture
from the same noise as its height, so the bumps come back for **0 bytes**: 7 ms a 1024
picture natively, one shape a frame. `#bumps` still fetches the real ones.

**Checked 5 Dec**, headless Chrome on an M4 Max, the campus, Christmas, demo orbit:

| Check | Before | After |
|---|---|---|
| bundle, brotli | WebGPU 7.05 MB, WebGL2 7.29 MB | WebGPU 7.07 MB, WebGL2 7.31 MB |
| campus files, gzip, first load | 24.84 MB (no bumps) | 24.26 MB, bumps included (lanes.yaml in, `paint.obj` and `edge.obj` no longer fetched) |
| WebGPU, mean fps after warm-up (p95) | 60.0 (17.5 ms) | 60.0 (18.5 ms) |
| WebGL2, mean fps after warm-up (p95) | 27.5 (37.8 ms) | 60.0 (18.7 ms) |
| Ravensim, `sim_cameras --graphics simple` on the campus, 2 places x 4 cameras | | the same, pixel for pixel |

WebGL2 was under 30 because of the Christmas bulbs: 9,000 entities (64 m tile x colour x
twinkle group), costly in WebGL2 even where none was drawn. Now one mesh per 128 m tile and
twinkle group, the colours in the mesh, drawn within 150 m; bare limbs and banks within
220 m. Bevy's dithered fade between distances dropped WebGL2 to 3 fps: cut off instead.

Pictures: `~/aav-tests/2026-12-campus-ground/` (`OPEN-ME.md`). The page also takes
`#at=X,Y,DEG`: a still camera 1.6 m up there (`height=` changes it), close to a road.

### The water (5 Dec, later)

Ben: "There is also water on either side of the campus that would look nice. It's like a V,
it has some going across river road and some across the highway going a different
direction." The Rideau Canal (west, to Dow's Lake) and the Rideau River (south and east,
under Bronson Avenue's and Riverside Drive's bridges). Shared by Ravensim's pretty pictures
and the browser (`world-look` `water.rs`, `water.wesl`); the world in `tools/campus_world.py`
([the campus](../campus.md)).

| Season | River | Canal, Dow's Lake | Ponds |
|---|---|---|---|
| summer | ripples that flow, the sky by Fresnel, the sun's glint | the same, calmer | calmer |
| Christmas | ice 4 to 16 m out from each bank, under snow; a grey rim of new ice; dark open water | frozen across: a polished skating surface (the Skateway), skate marks, snow patches, snow banked at the edges | under snow |

| Part | How | Where |
|---|---|---|
| the shapes | the river comes whole from Overpass (the map's box had 4 of its 123 ways) | `get_carla_osm.sh --water` |
| the surface | one sheet 1 m down, under all the land; stone banks to the grass | `campus_world.py` |
| bank and kind | a 2 m picture over the water: red, metres from a bank; green, river, canal or pond; where it lies in a PNG text chunk (77 KB) | `textures/water_map.png`, `camera-core` `water.rs` |
| the look | Bevy's `StandardMaterial` extended (`ExtendedMaterial`): our fragment shader sets the normal, colour and roughness, then Bevy lights it; the sky added by Fresnel | `world-look` `water.rs`, `water.wesl` |
| ripples | four waves and drifting noise, warped so they never line up; each fades before a pixel covers a quarter of it, so far water doesn't shimmer | `water.wesl` |

**Reflections: the choice.** Options: Bevy's screen-space reflections (deferred rendering
only: not on WebGL2, and a second pipeline), a mirrored camera under the water (the campus
drawn twice: WebGL2 was at 30 fps with the campus once), or **the sky's colour along each
reflected ray, by Schlick's Fresnel** (no extra pass). Chosen: the last. The water shows the
sky (whiter at the horizon) as bright as the ambient light, and the sun's glint from Bevy's
own lighting; not the trees or buildings.

**Checked 5 Dec**, headless Chrome on an M4 Max, the campus:

| Check | Before | After |
|---|---|---|
| bundle, brotli | WebGPU 7.07 MB, WebGL2 7.31 MB | WebGPU 7.10 MB, WebGL2 7.35 MB |
| campus files, gzip, first load | 23.01 MB | 23.61 MB (banks 0.33 MB, the water map 0.08 MB, more grass past the box) |
| WebGPU, demo orbit, Christmas: mean fps (p95) | 60.0 (18.5 ms) | 60.0 (18.7 ms) |
| WebGL2, demo orbit, Christmas | 60.0 (18.7 ms) | 60.0 (18.7 ms) |
| WebGPU / WebGL2, over the river by the bridge, summer and Christmas | | 60.0 / 60.0 |
| Ravensim, `sim_cameras --graphics simple`, 3 places (road, lot P4, Bronson's bridge) x 4 cameras, summer and Christmas | | the same as before, pixel for pixel |
| the campus's costmap (`campus.pgm`) | | the same, cell for cell |

Pictures: `~/aav-tests/2026-12-campus-water/` (`OPEN-ME.md`).

### The buildings (5 Dec, later)

Ben: "Can you find photos of each of the buildings and make them look correct". 49 of
Carleton's buildings (every one on the campus map's legend that OpenStreetMap has, and
ARISE, Health Sciences, Nicol and Rideau House) were read off Carleton's building pages
and Wikimedia Commons: wall material and colour, storeys, roof, windows. **Only facts go
in git** (`tools/campus_buildings.yaml`), never a photo: Carleton's are copyrighted, and the
repository is public. The other 525 buildings keep their old look.

```text
  tools/campus_buildings.yaml ──▶ tools/campus_world.py ──▶ maps/campus/
  (way id: material, colour,       per building: its wall mesh      brick_punched.obj ...
   storeys, roof, windows)         (family x windows), its tint     glass.obj, fabric.obj
                                   in the corners' colours, its     roof_flat.obj, roof_metal.obj
                                   height, its roof                 textures: grey + alpha
```

| Part | How | Where |
|---|---|---|
| material | 8 families of picture, made in code with bumps: brick (red, brown and tan share it), precast panels, board-formed concrete, ribbed metal, ashlar stone, glass curtain wall, and the dome's fabric | `campus_world.py` `facade_picture` |
| windows | each family drawn four ways: punched, ribbon, full glass (between piers), blank; the glass is the picture's alpha 0 | the same |
| colour | each building's own: its tint is written in the mesh's corners (`v x y z r g b`) and multiplies the grey picture, so 49 colours cost no pictures | `campus_world.py` `Mesh`; `camera-core` `obj.rs`; `world-look` `material.rs` |
| height | storeys x 3.6 m from the facts file, where OSM's levels are missing or wrong (SA, MB, ARISE, HC, Rideau, AT, AC, TT, VS, MC, IH) | `add_building` |
| roofs | flat: a light grey membrane (`#b9c0c8`, the aerial photo); the Tennis Centre: a white air dome; the Ice House: two barrel vaults of metal; Nesbitt: its three narrow wings drawn as glass greenhouses with pitched roofs (OSM has no outline of their own) | `dome`, `vault`, `gable`, `split_wings` |
| glass, pretty | our own material (`ExtendedMaterial`, as the water's): the wall tinted, the glass not (a curtain wall's is), smooth, the sky by Fresnel | `world-look` `facade.rs`, `facade.wesl`, `FacadePlugin` |
| glass, simple | Bevy's plain material, the picture's alpha ignored: tinted and matte, as Gazebo drew | `material.rs` |

**Colours: the choice.** Options: a picture per building (49 more downloads), a mesh per
colour (49 materials, each picture decoded again), or **each corner's colour** times one
grey picture. Chosen: the last. Colours read in shade, cloud or dusk are brightened toward
their sunlit value (linear x 1.2 overcast, x 1.35 part shade, x 1.6 shade or dusk) or
judged by eye; the file says which.

**The simple pictures change, on purpose**, for these 49 buildings only: the buildings are
the world, as the water is, and Ben asked for them to look correct. Every other pixel is
the same: the generator with an empty facts file writes every mesh, picture, `campus.sdf`
and `objects.yaml` byte for byte as before, and the renderer only acts on corner colours
and facade names that only styled buildings have.

**Checked 5 Dec**, the campus on an M4 Max: see [the campus](../campus.md#the-buildings-5-dec)
for the numbers. Pictures: `~/aav-tests/2026-12-campus-buildings/` (`OPEN-ME.md`).

### The map: north, and 2.5D (5 Dec, later)

Ben: "we should identify what way is north on the map"; "it might even be cool to create a
2.5D map for the screen ... would that be more or less confusing". Agreed: a toggle,
**2D north up by default**; 2.5D an option. One logic module, `world-view`'s `map_look`
(tested, no egui), and one set of marks, `map_marks` (egui), for every map view: the
browser's MAP and the developer window's map.

| Part | How |
|---|---|
| north | the map frame is ENU at the campus's datum (`campus_world.py`'s `geodetic_to_enu`): +y is true north; the meridians turn under 0.01 degrees across the campus, so no grid convergence. The arrow points along the projected +y, so it turns with car up |
| scale bar | 1, 2 or 5 times a power of ten, at most 30 % of the view; measured across the screen (tilted, along the screen is shorter) |
| 2.5D camera | orthographic, tilted 50 degrees, north or the car's way up: a ground point and a roof both land by one affine map (`Tilt`), so every flat layer keeps its shape and the developer window's pictures are two triangles each |
| blocks | the chunks' buildings (RavenTiles' `objects/<i>_<j>.yaml`, fetched with the coarse chunks near the car), half their real height, at least 3 m; roofs cut by ear clipping |
| options | the buttons over the view; `#map=2.5d`, `#map-up=car` in the browser; `--map 2.5d`, `--map-up car` in the developer window |

**Painter's order or a depth buffer?** Ben's idea: sort the buildings back to front by
their nearest base point and paint them. **The developer window does exactly that** (egui
has no depth buffer): buildings far to near, in each its walls that face the viewer, then
its roof. **The browser uses the GPU's depth buffer** instead: per pixel, so it is always
right, where a painter's order can be wrong (a long building beside a short one, an L
round a courtyard, two blocks that each cover part of the other), and it needs no sort
each frame when the car turns the map. For blocks standing on flat ground the two agree
nearly everywhere; the depth buffer also costs nothing more on a GPU that already has one.

**Ben's circle.** A block in front of the car that covers the circle round it (40 px):

| View | How |
|---|---|
| browser | `see_through.wesl` (Bevy's unlit material, then ours): a block's pixel within 40 px of the car on the screen and nearer the camera than the car is dropped, one in four kept (a screen-door dither, softer at the edge). Still opaque: no sorting, the same on WebGPU and WebGL2 |
| developer window | the whole block drawn faint (alpha), so the car and its lane show through; egui can't cut a circle |

The car itself is a big arrow in a ring over everything, so it is never lost.

**Checked 5 Dec**, `web-views-check --serve --assets maps/campus`, headless Chrome on an
M4 Max, a pretend car (`#car=2.1,-401.2,35`) on the road behind a 21.6 m building:

| Build | 2D | 2.5D | console |
|---|---|---|---|
| WebGPU | 59 fps | 59 fps, the circle shows the car | no errors |
| WebGL2 | 60 fps | 60 fps (car up), the circle shows the car | no errors |

Sizes: WebGPU 7.2 MB, WebGL2 7.4 MB brotli (0.2 MB more). The developer window: its tests,
and 55 fps tilted in its speed test; not yet seen by eye (the screen was locked). Pictures:
`~/aav-tests/2026-12-map-view/` (`OPEN-ME.md`).

---

### The loading screen (5 Dec, later)

Ben, 5 Dec (`pixi run twin-demo --cars 4`, Safari, the Mac busy): "I just got a black screen.
I didn't wait very long for it to load."

**Why it was black** (reproduced with WebKit off screen, `~/aav-tests/2026-12-views-loading/`):

| Cause | Seen | Now |
|---|---|---|
| Safari's WebGPU refuses Bevy's PBR shader (`let texture = ...`: "'texture_2d<f32>' cannot be used as the type of a 'let'"); Bevy's default answer to a GPU error is to quit without a word, after the first frame, so the loader's timer was already off | WebGPU build: "STARTING" forever, a black canvas | the loader compiles a tiny shader with a texture in a `let` before it picks: Safari went straight to WebGL2 (later the same day: [Safari gets WebGPU](#safari-gets-webgpu-5-dec-evening)). A GPU error now calls `aavFailed` (`overlay.rs`) |
| twin-demo opened the views first, then the cars' pages: the views' tab was behind, where a browser draws nothing; the 10 s timer still ran | WebGPU, then WebGL2, then "THE VIEWS STOPPED: nothing drawn 10 s after the download" | the watch counts only while the tab is seen (30 s); twin-demo opens the views last, in front |
| the download (7 MB) and the campus (25 MB) showed a near-black canvas and one small status line; the campus drew in the world file's order, the lawn's 4 MB first | 15 s before anything at 20 Mbit/s | a loading card from the first byte, over a sky-coloured page; the roads first |
| WebKit ended the page at about 1 GB, 30 s in (its memory limit; the off-screen test's app, not Safari itself) | WebGL2 build, the campus in, then a reload | each shape's files let go once drawn; the files asked for six at a time, none while 96 MB wait to be drawn; aav_web sends `.gz` made once. Since then one 64 s WebKit run, four cars beside it, kept its page |

**The card** (`index.html`, plain HTML before the app): three steps (download the app, start
it, load the campus), the one now in bold, a bar and "Next: ...". The app sends the campus's
progress (`aavProgress`, from `world_view::loading`): "Loading the campus: the buildings (7.7
of 24.6 MB)". Once the roads are drawn the card moves to the world view's corner; once all is
in, it goes. Errors in plain words, with a button: the car's page isn't answering (tried
again every 5 s), WebGPU failed (switching to the simpler build), the views stopped (reload;
the console), no campus served. At night over Carleton a line says why the world is dark.

**The order** (`world_view::loading::Group`): the roads, the water, the buildings, the lawns,
the fences, the trees; each mesh asked for beside its picture, each shape drawn as soon as its
own files are in.

**Lighter**: `tools/views_assets.py` gzips the campus's text files once (226.6 MB to 17.8 MB;
run by `campus_world.py` and `twin_demo.sh`); aav_web sends the `.gz` as it is and lists each
file's size on the wire in `/views/assets/sizes.json` (the card's "of 24.6 MB").

| Time to (s) | Before | After |
|---|---|---|
| cold, no throttle: anything drawn / all drawn | 4.3 / 8.2 | 1.5 (roads 2.1) / 5.3 |
| cold, 20 Mbit/s: the roads / all | 14.7 / 17.0 | 7.0 / 16.3 |
| cold, 20 Mbit/s, four cars running: the roads / all | 15.0 / 17.6 | 7.4 / 16.7 |
| a black canvas | 0 to 3.6 (the download) | never: the card over a sky from the first byte |

Headless Chromium (Playwright), a fresh profile each, on Ben's M4 Max; "four cars" =
`twin-demo --cars 4` running beside it. Safari itself, on screen: Ben's eyes.

### Safari gets WebGPU (5 Dec, evening)

The loading screen sent Safari to WebGL2: no Atmosphere. Now Safari gets the WebGPU build,
with the whole look.

**The cause** (WebKit off screen, every shader's `getCompilationInfo`):

| What | Where |
|---|---|
| `'texture_2d<f32>' cannot be used as the type of a 'let'` | Bevy 0.20.1's `pbr_fragment.wesl` and the prepass: `let texture = pbr_bindings::base_color_texture;` and `let sampler_ = ...`, in every material with UVs |
| Who is right | WebKit: WGSL allows a `let` only of a constructible type or a pointer, and a texture is neither. Chrome's Tint and wgpu's naga let it through |
| Nothing else | with only those `let`s written out, no other shader fails: the materials, normal maps, water, facades, the see-through blocks, the grass blades, shadows, tonemapping |

**The fix** (`index.html`, our loader; Bevy untouched):

```text
  probe: a texture in a `let` ──compiles──▶ WebGPU, Bevy's shaders as they are (Chrome)
            │ refused
            ▼
  the same probe through wgslForWebKit ──compiles──▶ WebGPU, every shader rewritten (Safari)
            │ refused
            ▼
          WebGL2
```

`wgslForWebKit` wraps the page's `createShaderModule`: in each shader, a `let` that holds a
texture or a sampler goes, and its name is replaced by what it stood for, to the end of its
block. The probe still tests the real failure, so once Safari or Bevy changes, Safari gets
Bevy's shaders untouched. `?gl=webgpu` and a tab's remembered WebGPU get the same check.

| | Safari (WebKit) | Chrome |
|---|---|---|
| build, sky | WebGPU, the Atmosphere | the same, unchanged (no rewrite: `window.aavShaders` unset) |
| the look | everything: pictures, bumps, water, facades, shadows (four cascades), grass blades, Christmas | the same |
| frames | 60 fps over 75 s | 60 fps over 60 s |

Checked off screen in WebKit (Safari's engine) and headless Chrome on Ben's M4 Max;
pictures `~/aav-tests/2026-12-safari-webgpu/`. Safari on screen: Ben's eyes.

### Built in step 2: the car picker (5 Dec, later)

Ben, 5 Dec: one page lists every car; the views and **every tab** follow the car picked.

```text
  aav_web (its own domain: car 1's, 61)       browser: the page
  ├── web, web_parts, web_views (as before)   ┌ [mppi_lag-1 (61, virtual) ▼] ─────────────┐
  └── --domains 61,62: per domain, watch only │ Car Hops Nodes ROS Drive Parts Views       │
      ├── web_cars   (always: car, parts, pose)│  /api/snapshot?car=62  (every tab)        │
      └── web_watch + the views' topics        │  /ws/car/62            (the Views tab)    │
          (only while a browser picks it)      └────────────────────────────────────────────┘
```

| Part | What it does |
|---|---|
| the picker | the page's top bar: name, colour, domain, real or virtual, "this page's", "not heard"; `/api/cars` every 2 s; `?car=<id>` in the address; a line under the bar while watching another car |
| the default | the real car (42) if joined and heard, else the page's own car (`/api/cars`'s `default`) |
| the views | the iframe gets `?car=<id>`; a new pick goes by `postMessage`; the app's socket moves to `/ws/car/<id>` with no reload, and a `car` frame naming another car forgets the last car's pose, plan, things and cubes |
| the other tabs | `/api/snapshot?car=<id>`: a watch-only copy of the page's own listener on that domain, started at the first ask, dropped 10 s after the last |
| writes | Drive and the Parts swaps only on the page's own car: their buttons off, and a `POST` naming another car gets 403 |
| a hidden tab | its socket closed, no snapshot asked (R2) |

**Checked 5 Dec**, `AAV_NO_OPEN=1 pixi run twin-demo --cars 2` on Ben's M4 Max (cars on 61 and
62; the page `aav_web --domains 61,62` on 61), headless Chrome (Playwright), WebGPU:

| Check | Seen |
|---|---|
| `/api/cars` | both cars, each its name, colour, kind, domain, `heard_s`; 61 `own` and `default` |
| the picker opens on | 61, this page's own (no real car on this network); `?car=61` written in the address |
| pick 62, then 61 (G4: choice to the new car's pose on the views' status line) | 0.15 s, 0.36 s (the line is redrawn every 0.5 s) |
| every tab follows | CAR, HOPS, NODES, Parts and the views show 62's own data (its parts, its position); 61's again after |
| writes on another car | Drive's buttons all off and Parts without swaps on 62; `POST /api/drive?...&car=62` 403 |
| domain 62, while picked: `ros2 node info /web_cars`, `/web_watch` | subscribers only: **no publisher, no service server or client**, no `/rosout` |
| the guard test in ROS (`test_web_guard.py`, colcon) | pass: no publisher, service or client; every subscription best-effort; a pose there in its frames within 2 s |
| console | no errors but three 404s for building chunks the campus has none of (`chunks/objects/`), as before |

Not checked yet: the Orin (its page lists only 42: `test_car_launch.py` checks the flag); a
hidden tab's socket in a real browser (headless pages are never hidden); Safari on screen;
four cars. Pictures: `~/aav-tests/2026-12-screens-2/` (`OPEN-ME.md`).

### Built in step 3: the chunk streamer and the scene layer (5 Dec, night)

The campus now comes **chunk by chunk round the camera**, from `aav_web --maps DIR` (off
by default; the car: `~/aav/maps` when it is there). Without it, the views load the whole
campus model as before.

```text
  aav_web --maps ~/aav/maps                  browser: the views
  ├── GET /api/maps   [{map, rev, layers}]   1. ask /api/maps (no answer: --views-assets, as before)
  ├── /ws/views: a maps frame (rev changed)  2. rings round the car and the camera (world-view stream)
  └── /maps/campus/chunks/<layer>/i_j?rev=   3. nearest first, 6 at once; out of every ring: abort()
      .br or .gz as made, immutable          4. scene chunks drawn one a frame (world-look's look)
```

| R item | Settled as |
|---|---|
| R3 | both: `chunks.yaml` version 3, and a reader skips layer names it doesn't know (`Manifest::skipped`); a reader from before refuses, never misreads |
| R4 | `rev` = the newest change time and the total bytes of every file in the map's folder, looked at every 10 s |
| R13 | the browser's own `fetch` with an `AbortController` (`web-sys`, `wasm-bindgen-futures`); `ehttp` on a laptop, a cancelled answer dropped |
| M7 | `world-view`'s `web` takes `map-chunks` without `rayon` (`parallel`, a default feature); the streamer in its own module, `stream.rs` (`view.rs` was 1,200 lines), still one copy |
| R10 | `car.launch.py web_maps:=~/aav/maps`, passed only when the folder is there; `web.launch.py maps:=`; tested both ways |

Beside the plan: the scene layout gained a **flags byte** per material (picture
coordinates, corner colours; section 9), the **water** stays whole (one moving surface),
and each picture is decoded once for every chunk (`world-look`'s `Pictures`).

**Checked 5 Dec** on Ben's M4 Max: `AAV_NO_OPEN=1 pixi run twin-demo --cars 1 --maps DIR`
(one virtual car, domain 61, driving the ring), `aav_web` on 8790 with `--maps` and a second
on 8791 without, headless Chrome (Playwright), WebGPU unless said, a fresh cache each run.
`DIR` was a copy of `maps/campus` with the scene layer (Ben's own `maps/campus` untouched).

| Check | Today (`--views-assets`) | Streamed (`--maps`) |
|---|---|---|
| first picture, this computer | the roads at 2.4 s | the first scene chunk at 2.0 s |
| first picture, 20 Mbit/s | the roads at 7.9 s | the first scene chunk at 7.7 s |
| everything near the car, 20 Mbit/s | the whole campus at 18.9 s | the car's 200 m at 9.7 s |
| bytes on the wire (the app's 7.2 MB in both) | 33.0 MB | 19.1 to 19.5 MB |
| the frame rate | 60 fps | 60 fps; 40 fps flying 60 m up over the trees' Christmas lights |
| WebGL2 (`?gl=webgl2`) | | 60 fps, 51 scene chunks drawn |

| Streamer check | Seen |
|---|---|
| a flight (`#fly=-300,-450,500,250,40,60`, 1,060 m at 40 m/s), 10 Mbit/s | 680 chunks asked, all came; never more than 6 out; 170 scene chunks drawn; 34.5 MB held (cap 64) |
| the same at 100 m/s, 3 Mbit/s | 18 chunks cancelled by the streamer, 18 `ERR_ABORTED` in Chrome: cancel works |
| a chunk with no file in a layer | one 404 each, then known absent (20 in the 90 s car run): console noise, no harm |
| a file changed in the map's folder | a new `rev` on `/api/maps` within 15 s |
| the scene layer, the campus | 6,226 chunk files, 223 MB raw, 41.0 MB brotli whole; the car's 200 m about 60 chunks, 1.8 MB |

Found: the **pictures** (about 10 MB) come before the first scene chunk, so on a slow link
they decide the first picture (45 s at 3 Mbit/s); the far grass sheet makes 4,000 tiny
chunks. Both are Future Improvements (smaller pictures, an index of the chunks a layer has).

| Code check | Result |
|---|---|
| `cargo test`: map-chunks, map-tiles (`--features sdf`), map-edit, world-look, views-wire, web-app, world-view (`web`) | pass |
| `cargo clippy -D warnings`: those, the dev window's workspace, both wasm builds | clean |
| `pixi run web-views` | WebGPU 7.23 MB, WebGL2 7.48 MB brotli |

Not checked yet: the Orin over WiFi (CUJ 2 there); Safari on screen; HTTP/2 (16 at once;
the tests only). Pictures and the timings: `~/aav-tests/2026-12-screens-3/` (`OPEN-ME.md`).

### Built in step 4: attach and the sensors (5 Dec, night)

A page now **attaches** to the car it shows. Attached, `aav_web` subscribes to that car's
lidar, voxels, the cameras asked for and the info pages' topics, and sends them on the
car's socket. The last page to let go drops the subscriptions 5 s later. Nothing attached:
nothing subscribed, nothing sent.

```text
  browser (aav_web_views)                     aav_web: a hub a car (web-app views.rs)
  ATTACH (panel, #attach, postMessage)        attach count ─▶ Wants ─▶ views_ros / cars_ros
  ── {"t":"cameras","list":[..]} ──────────▶  cameras per socket       subscribe by When
  ── {"t":"attach"} / {"t":"detach"} ──────▶  (last detach + 5 s)      (feed-ros: the pages)
  ◀── lidar 5 Hz · camera 5 Hz each · voxels 5 Hz · update 10 Hz a kind, logs 2 Hz
  tab hidden: detach, then the socket closes
```

| Part | Built as |
|---|---|
| frames | `views-wire`: `parts` (text), `lidar` (binary, cm from the car, at most 20,000), `camera` (binary, the JPEG as it is), `update` (text, JSON); `Ask` for the browser's three messages |
| the hub | `web-app` `views.rs`: one `Views` a car; each socket's `Attachment` counts itself and its cameras; `Wants` says what to subscribe to; the rates held there, with a tenth of a period for jitter |
| the lidar | one point per 0.2 m cell, the nearest 20,000; a cloud sooner than 180 ms after the last one sent is dropped before it is read |
| the cameras | the real car's preview passed through; a virtual car's `image_raw` made a 320 px JPEG (`stream-core`), only when one is due |
| the pages | the new `feed-ros` crate (was `dev_window`'s `src/ros.rs`): the developer window and `aav_web` share it; `Which::Wire` leaves out the six heavy variants (R11) |
| `/ws/views` | gone: every socket names its car; the loader puts the default car in the address |
| other cars | the same attached topics through the watch-only plan: best-effort, no writer (the guard test attaches a camera too) |
| the views | an ATTACH panel (and `#attach`, `#cameras=`); the lidar's points coloured by height; the pictures as `<img>`s in the world view's corner; detaching clears them |

**Checked 5 Dec** on Ben's M4 Max: `AAV_NO_OPEN=1 pixi run twin-demo --cars 2 --cameras --maps maps`
(two virtual cars driving, domains 63 and 64), headless Chromium (Playwright, WebGPU),
one tab at a time, two cameras each, 60 s attached. `aav_web`'s CPU from its CPU time.

| Check | Car 63 (`aav_web`'s own) | Car 64 (watch only) |
|---|---|---|
| selected only | 18.9 kB/s | 7.8 kB/s |
| attached, two cameras | 654 kB/s | 466 kB/s |
| of which the lidar | 301 kB/s, 4.95 a second, about 10,000 points | 236 kB/s, 4.94 a second, about 8,100 points |
| of which the cameras | 95 kB/s, 4.9 a second each | 66 kB/s, 4.9 a second each |
| of which the voxels | 101 kB/s, 4.9 a second | 64 kB/s, 4.9 a second |
| of which the pages' rows | 145 kB/s, 284 frames a second (25 kinds) | 95 kB/s, 283 frames a second |
| after detach | 12.7 kB/s, no attached frame | 9.6 kB/s, no attached frame |
| hidden | `detach` sent, socket closed, 0 B/s | the same |
| subscriptions after detach / hidden | gone after 5 to 6 s; back within 1 s of `attach` | the same |
| `aav_web`'s CPU (no tab: 8.8 %) | 9.0 % selected, 18.7 % attached | 14.7 % selected, 24.5 % attached |
| three tabs attached to car 63 | 679 kB/s each, `aav_web` 20.1 % | |
| console errors | none (the 404s of chunks a layer lacks, as in step 3) | none |

Against section 11: one attached browser is about 0.5 to 0.7 MB/s (budget 1.5 MB/s);
a hidden tab costs nothing. `aav_web` on this Mac rose about 11 % of a core for three
attached tabs (budget 15 % on the Orin: not measured there).

Found and fixed during the run: the rates were held to a strict 200 ms, so a 10 Hz lidar
went out at 3.8 a second (each cloud 190 to 210 ms after the last): a tenth of the period
is now allowed for jitter, and the test feeds a jittered stream. Detaching by the page's
message left the last pictures on screen: the panel now clears them however it was let go.

Found, left: the pages' rows are 284 small frames a second (each row its own); one frame
a tick holding every row due would cut the frame count, not the bytes. A Future
Improvement for step 5, when the pages draw them.

| Code check | Result |
|---|---|
| `cargo test`: views-wire, hud-core, map-core, debug-core, web-app (`ros`, with the guard test), feed-ros, world-view (`wire`), world-core | pass |
| `cargo clippy -D warnings`: those, `map-core --no-default-features --features wire`, the dev window (`ros`), both wasm builds | clean |
| `pixi run web-views` | WebGPU 7.25 MB, WebGL2 7.49 MB brotli |

Not checked yet: the Orin (section 11's CPU row), the real car's previews (once a second
there), WiFi. Pictures and the numbers: `~/aav-tests/2026-12-screens-4/` (`OPEN-ME.md`).

### Built in step 5: the components (6 Dec)

Ben, 6 Dec: "3 web assembly components then a console"; "they are just components so I can
swap them in". The Views tab now holds five components; the one canvas stays behind a choice.

```text
  aav_web page, Views tab (?layout=components, the default)
  ┌ WORLD  /views/?panel=world ───────┬ DEBUG  ?panel=debug ─┐  one wasm file, three instances
  │ scene chunks, campus.sdf, paint    │ cells, lanes, paint  │  (the world downloads it; the
  │ tells its eye ── BroadcastChannel ─▶ follows that eye    │   others start once it is in
  │                                    ├ MAP  ?panel=map ─────┤   the browser's cache)
  │                                    │ coarse, objects,     │
  │                                    │ lanes; 30 frames     │
  ├ CONSOLE ───────────────────────────┼ INPUTS ──────────────┤
  │ /ws/car/<id> {"t":"console"}       │ the snapshot's lines │
  │ + the plan, the pose, the snapshot │ steering, throttle,  │
  └────────────────────────────────────┴ brake, 60 s ─────────┘
  top bar's car picker ──postMessage──▶ every frame; the console's socket moves too
```

| Part | Built as |
|---|---|
| `?panel=` | `world-view` `panel.rs` (no Bevy, tested): each panel's streamed layers and whole files; `ViewModel::panel` asks only those; the loading screen waits for the panel's own layer (scene, cells, coarse) |
| one window, whole canvas | `aav_web_views` `main.rs`: only that panel's camera, plugins and egui panels (the world: the view panel; the debug view: ATTACH, folded; the map: its buttons) |
| the same camera | `share.rs`: the world says its eye each frame on `BroadcastChannel("aav-views-eye")`; the debug view and the map follow it while it is fresh (0.5 s) and names their car, else ride with the car themselves (a window opened alone) |
| the map at 30 frames | `Panel::frame_cap`, `#fps=N` for any window: the page's windows share **one main thread** (same-origin iframes are one renderer process); three at 60 left the debug view at 41 to 45 |
| the app downloaded once | the page starts the first window, and the others when its loader says `aavDownloaded`: three at once on a cold cache fetched 7.3 MB three times |
| the console | its own socket with views-wire's new `{"t":"console"}`: `aav_web` sends it only the console's kinds (`CONSOLE_KINDS`: logs, states, the gate, the watchdog, who drives, the stop zone) and keeps the info pages' topics, never the lidar's (`Wants::pages`); goals and stops from the plan and the pose; the snapshot's changes (the e-stop, the source, a sensor going quiet, nodes in trouble). A line only when the words change. Open only while it shows |
| the inputs graph | the snapshot's own lines (ego and the mux: steering, throttle, brake, 60 s), drawn by the page's `plot()`; on the Car tab beside the table too |
| swap | the Layout picker (`?layout=`, kept in the browser): the five, one alone, or `all`; a window not shown is unloaded; ⤢ full screen (the Fullscreen API), ↗ alone in a tab with its car and hash |

**Measured 6 Dec** on Ben's M4 Max: `AAV_NO_OPEN=1 pixi run twin-demo --cars 2 --maps maps`
(cars on 61 and 63, driving), `tools/views_components.py` (headless Chromium, 1440 × 900,
an empty profile each run, 45 s, `#views&sun=12:00`), the Views tab with `?layout=all`
against `?layout=components`:

| WebGPU | One canvas (`all`) | Components: WORLD | DEBUG | MAP |
|---|---|---|---|---|
| frames a second (mean, lowest half second) | 60.0 (58.0) | 59.8 (51.6) | 59.9 (54.0) | 30.0 (28.9), held |
| started (the loader's `aavStarted`) | 1.04 s | 0.97 s | 2.44 s | 2.44 s |
| first picture (the loading card shrinks) | 2.24 s | 2.08 s | 3.48 s | 3.48 s |
| wasm heap | 213 MB | 173 MB | 92 MB | 71 MB |
| bytes fetched (the app 7.3 MB) | 20.3 MB | 19.7 MB | 0.3 MB | 0.08 MB |

| Whole browser | One canvas | Components | More |
|---|---|---|---|
| Chromium's processes (RSS), WebGPU | 1,545 MB | 2,218 MB | +673 MB (+44 %) |
| of which the GPU process | 357 MB | 580 MB | +223 MB |
| of which the page's renderer (one for all its frames) | 1,049 MB | 1,494 MB | +445 MB |
| the page's JS heap | 15 MB | 31 MB | |
| WebSocket in (three sockets and the console's, against one) | 6.2 kB/s | 55.8 kB/s | |
| WebGL2: frames a second | 60.0 | WORLD 58.8, DEBUG 57.2, MAP 30.0 | |
| WebGL2: Chromium's processes | 1,304 MB | 1,464 MB | +160 MB |

| Check | Seen |
|---|---|
| pick car 63 in the top bar | every window followed (its status line names the car) in 0.15 to 0.7 s; the console said the new car's goal |
| each window alone (`/views/?panel=...&car=61#sun=12:00`) | WORLD 60 fps, DEBUG 60 fps (its own chase camera), MAP 30 fps |
| the debug view alone, `#attach` | 94 lidar frames in 20 s, 8,399 points, 1,838 voxels, 25 kinds of rows |
| each layout in turn | only the windows shown have an address; `?layout=` written |
| console errors | none (but the 404s of chunks a layer lacks, as before) |

**Decided: the components are the default** (`DEFAULT_LAYOUT`): WORLD and DEBUG hold 60 fps
on WebGPU and about 58 on WebGL2 with three instances, the map its 30, and a window that
draws only a map fetches 0.08 MB, not 20. The cost is memory: +44 % for the browser on
WebGPU (+12 % on WebGL2), and the debug view and map start about 1.4 s after the world.
`?layout=all` keeps the one canvas for a laptop short of memory.

Not checked yet: Safari on screen, the Orin over WiFi, the full screen button in a real
window (headless has none), a phone. Pictures and the numbers: `~/aav-tests/2026-12-components/`
(`OPEN-ME.md`).

## Alternatives Considered

| Option | Why not |
|---|---|
| A. One build with both features | Bevy compiles the WebGL2 layouts out (section 1): nothing drawn on WebGL2 |
| B. WebGL2 only, one build | no Atmosphere: Ben wants the pretty sky |
| C. One wasm bundle per screen | the engine downloads four times (section 4) |
| D. Rewrite the screens in JS (three.js) | two codebases; the desktop and the browser drift apart |
| E. Rerun's or Lichtblick's web viewer | can't show our campus, editor or ladder; stays a yardstick (`docs/bevy-addons.md`) |
| F. Draw on a server, stream video | the Orin would draw; a laptop must stay on |
| G. Chunks over the WebSocket | no browser cache; the Orin tracks each client |
| H. The server chooses the chunks | per-client state on the Orin; the browser knows its focus |
| I. rosbridge or Zenoh in the browser | ROS in the browser, and writes into 42 become possible |
| J. A browser flag marking the Orin as secure | set by hand in every browser on every MacBook; Safari has none |
| K. Virtual cars to the Orin by DDS over the network | section 6: clashes, and sim traffic on the car's WiFi |
| L. Cameras from the camera Pi's WebRTC | real car only, a second path; the preview topic serves both kinds of car |

---

## Risks & Mitigations

| Risk | What goes wrong | Mitigation | Step |
|---|---|---|---|
| WebGPU missing or broken in a browser | a blank page | the loader's test shader before it picks; the fallback after `aavFailed` (a panic or a GPU error) or 30 s of the tab seen; `?gl=webgl2` | 0, 1 |
| The page opened over plain HTTP | WebGL2 only | HTTPS with the team certificate; the status line says "WebGL2: not a secure page" | 1 |
| The certificate expires or a MacBook doesn't trust it | a browser warning | `pixi run tls` remakes it; `docs/try-the-car.md` gives the steps | 1 |
| Bundle too big with egui, text, Atmosphere | slow first load | measured first; brotli; cached once; CI warns (DQ2) | 0 |
| Orin overloaded | the car's own nodes slowed | heavy topics only while attached; precompressed files; measured budgets; `--views` off unless the launch's `views:=` is set | 2, 4 |
| Two builds drift | a screen works only on one | one source; CI builds both and starts each in headless Chromium | 1 |
| Stale chunks | the browser shows an old map | the `rev` in each address and in the status line | 3 |
| An edit reaches the car | the car drives on an unchecked map | new folders only; one save at a time; no reload; `--edit-maps` off by default | 7 |
| Domain 42 written by mistake | a stray message to the real car | `Plan::watch_only` and `guard::check`; a ROS test counts the process's writers | 2 |
| Someone on the network uses a write | a goal, a save or a test run from another computer | flags off by default; Host allowlist and Origin check; goals only on virtual cars; no login (DQ4) | 1, 5 |
| A bad relay | made-up cars on the Orin's page | `--relay-in` only; only `car` and `pose`; domain 42 refused; caps; never into ROS | 10 |
| Desktop windows break in the move | the team loses a working screen | each move keeps the desktop binary and its screenshot test | 5-9 |

---

## Future Improvements

* **The in-car HUD and street map in the browser** (Ben: "maybe we want that too. I don't know").
* A login for the web page (DQ4: "Security can come later").
* Feeding a virtual car into the real car's perception (only adds obstacles; stale after 0.5 s;
  off by default; the car's own sensors win): its own design.
* The campus's pictures as KTX2 (zstd) and its meshes in step 3's binary layout: today's
  first load is about 24 MB gzipped (OBJ text and PNG); bumps (33 MB more) only with `#bumps`.
* The campus's stop signs (`model://stop_sign`, not under `maps/campus`).
* Warning when the attached car's map folder isn't the one served.
* Gaussian splats of the campus (`bevy_gaussian_splatting`, WebGL2 and WebGPU).
* Editing the costmap and NDT layers' cells by hand in the browser.
* Several people editing at once.
* The info pages' rows in one `update` frame a tick (step 4 sends each row as its own: about
  280 small frames a second while attached).

---

## Detailed Implementation Plan

### Every step also

* A `save/` git tag before a step that replaces something; the step merges alone.
* Its switch (named in its heading) defaults to today's behaviour, except where the heading says otherwise.
* `docs/features.md` row; `docs/acknowledgements.md` row for each new crate or tool; `PROVENANCE.md` if ported.
* Each new crate: a `README.md` and a `CLAUDE.md` holding `@README.md`; `cargo fmt`, `cargo clippy`
  clean; Bevy-free ones in `tools/test.sh`.
* A new pixi task: a README "Every command" row.
* `docs/codemap.md` regenerated; `aav_web_views/README.md` and `aav_hud/README.md` updated.
* Test commands for `web-app` need `--no-default-features` (its default is `ros`);
  `world-view`'s need `--no-default-features --features web`.
* **Checked by hand at the end of each step**, on the Orin and on a laptop: the CUJs it names.

### Step 0: measure (a spike branch; only the numbers merge, into "Measured")

| Do | Record |
|---|---|
| build twin step 8's app with `webgpu`, `tonemapping_luts`, Atmosphere, `bevy_egui`, `default_font` | size raw, gzip, brotli; `-Os` and `-Oz` |
| the same with `webgl2` | size; what draws |
| serve both from a laptop over HTTPS (the spike's `--tls-cert`, the team certificate), open from another MacBook | |
| Safari 27.2 and Chrome, window 1440 × 900 | starts? Atmosphere? frame time over 30 s of the demo orbit |
| copy to the Orin, open over a cable | first load time; `aav_web` CPU |

**Pass (decided 4 Dec):**

* the WebGPU build starts and draws the Atmosphere in Safari and in Chrome on a MacBook, at
  ≥ 30 fps at 1440 × 900, over HTTPS from a laptop;
* the WebGL2 build at ≥ 30 fps;
* the first load from the Orin by cable measured (no limit, DQ2).

If WebGPU fails in one browser, `both` still ships and that browser gets WebGL2 (the loader's
fallback; a browser step 0 saw fail goes straight to WebGL2).

### Step 1: two builds, the loader, HTTPS (switches: `pixi run web-views --gpu both|webgl2`, default `both`; `aav_web --tls-cert`, off without it)

| File | Change |
|---|---|
| `ros/hud/aav_web_views/Cargo.toml` | features `webgpu` and `webgl2`, each pulling Bevy's own; `webgl2` out of the base list |
| `ros/hud/aav_web_views/index.html` | the loader (section 1): the manifest, `aavStarted`, `aavFailed`, the timer |
| `ros/hud/aav_web_views/src/main.rs` | calls `aavStarted` after the first frame; panic hook calls `aavFailed`; the sky through `sky-look`, chosen once the adapter is known |
| `ros/sim/aav_sim_cameras/crates/sky-look/` (new) | the Atmosphere or skybox setup; `sim_cameras` uses it unchanged |
| `ros/sim/aav_sim_cameras/Cargo.toml` | `sky-look` in the workspace's members and `sim_cameras`' dependencies (M7) |
| `ros/sim/aav_sim_cameras/crates/camera-core/` | the sky choice from an adapter's limits (no Bevy) |
| `tools/web_views.sh` | both builds into hashed folders, `manifest.json`, `.br` (`brotli -q 11`) and `.gz` |
| `pixi.toml` | `brotli`, `mkcert`, `python` and `playwright-python` (conda-forge) in the `webviews` feature; the `tls` and `web-views-check` tasks |
| `tools/tls.sh` (new) | makes the team certificate into `~/.config/aav/tls/`; copies it to the Orin |
| `ros/hud/aav_hud/crates/web-app/Cargo.toml`, `aav_hud/Cargo.lock` | `axum-server` (`tls-rustls-ring`, R6), `gethostname`; tower-http as it is (`ServeDir::precompressed_br` is in its `fs`) |
| `ros/hud/aav_hud/crates/web-app/src/main.rs` | `--tls-cert`, `--tls-key`, `--tls-port`; `/views/`: `no-cache` for `index.html` and `manifest.json`, `immutable` for the hashed folders, `.br` then `.gz`, no `CompressionLayer`; the Host allowlist and `--host`; `same_origin` takes `https://` |
| `ros/hud/aav_hud/launch/web.launch.py` | `tls_cert:=`, `tls_key:=`, `tls_port:=`, `host:=` |
| `ros/bringup/aav_bringup/launch/car.launch.py` | `web_views`, `web_views_assets`, `web_tls`, `web_host` (section 2, R10) |
| `ros/bringup/aav_bringup/test/test_car_launch.py` | each passed only when its files are on the Orin; empty turns it off |
| `tools/web_views_check.py` (new) | the browser check (Playwright, M12): opens `/views/`, waits for `aavStarted`, reads which build and the frame rate, fails on a console error but the no-feed ones |
| `.github/workflows/web-views.yml` (new) | Linux x86_64: both builds, the size warning, `pixi run web-views-check --gl webgl2` on SwiftShader; the WebGPU build is **skipped with its reason** (step 0: SwiftShader's WebGPU loses its device), and checked on a Mac with a GPU by hand. On pull requests touching `ros/hud/**`, `ros/sim/aav_sim_cameras/**`, `tools/web_views*`, and nightly. Making it required is Arsh's (repo settings) |
| `tools/tests/test_web_views.py` | warns (never fails) above 15 MB brotli per build; `index.html` reads `manifest.json` (replaces line 35's fixed `./aav_web_views.js` check); the manifest's files exist |
| docs | `aav_web_views/README.md` invariants; twin design section 10; `docs/bevy-addons.md`; `docs/try-the-car.md` (the HTTPS address, trusting the certificate); `docs/acknowledgements.md` (axum-server, rustls, mkcert, brotli, Playwright) |

**Tests:** `cargo test -p camera-core` (the choice per adapter); `sim_cameras`' render tests
unchanged; `cargo test -p web-app --no-default-features views` (`.br` sent when accepted,
`immutable` only for hashed folders, a TLS listener answers, a wrong Host refused, an
`https://` Origin accepted); the CI smoke test.
**Proves:** G2, CUJ 5. **Check:** CUJ 1's sky over HTTPS from the Orin; CUJ 5 over plain HTTP.

### Step 2: the car selector and the domains (switch `aav_web --domains`, default its own domain)

| File | Change |
|---|---|
| `ros/hud/aav_world/crates/world-core/src/guard.rs` | `Plan::watch_only`; `When` (`Always`, `Selected`, `Attached`) replaces `attached_only` |
| `ros/hud/aav_world/crates/world-core/src/cars.rs` | `Registry::hear_own_car` (R7); `guard::parse_domains` (from `world-app`, no ROS) |
| `ros/hud/aav_world/crates/world-ros/` (new) | `open_context`, `plan_node`, `qos`, from `world-app`; `world-app` uses it |
| `ros/hud/aav_hud/crates/panel-feed/src/ros.rs` | `RosSource::watch_only(context, ...)`: the listener in a given context, rosout and parameter services off, best-effort (the latched topics reliable only on a virtual car) |
| `ros/hud/aav_hud/crates/views-wire/src/lib.rs` | the `car` frame (R9) |
| `ros/hud/aav_hud/crates/web-app/src/cars.rs` (new, no ROS) | car ids; the registry wrapper: `heard_s`, 42 and the own car always listed, the order, the `/api/cars` JSON |
| `ros/hud/aav_hud/crates/web-app/src/cars_ros.rs` (new) | one watch-only context per other domain, opened before tokio starts; its node `web_cars`; on demand its views and the panel's listener; the guard test |
| `ros/hud/aav_hud/crates/web-app/src/main.rs` | `--domains`; `/api/cars`; `/ws/car/<id>`; `/api/snapshot?car=`; writes refused for another car |
| `ros/hud/aav_hud/crates/web-app/src/views_ros.rs`, `parts_ros.rs` | their subscriptions shared with `cars_ros`; the own car's `/system/car` and pose into the registry |
| `ros/hud/aav_hud/crates/web-app/web/index.html` | the top bar, `?car=`, the iframe's `src`, `postMessage`; every tab from `/api/snapshot?car=` |
| `ros/hud/aav_web_views/src/ws_feed.rs` | reads `?car=`; listens for the parent's message; reconnects to `/ws/car/<id>`; closes while hidden (R2) |
| `ros/hud/aav_dev_window/crates/world-view/src/view.rs` | a `car` frame naming another car forgets the last car's pose, plan, things, cubes |
| `ros/hud/aav_hud/test/test_web_guard.py` (new), `CMakeLists.txt` | colcon runs the guard test (R8) |
| `tools/twin_demo.sh` | its page joins every car's domain (`--domains`) and opens the page's Views tab |
| `ros/hud/aav_hud/launch/web.launch.py` | `domains:=` (empty: its own domain) |
| `ros/bringup/aav_bringup/launch/car.launch.py` | passes `domains='42'` |
| `ros/bringup/aav_bringup/test/test_car_launch.py` | the car's `aav_web` gets `--domains 42`, never 61-80 |

**Tests:**
* `cargo test -p world-core` (`watch_only` has no writer; `check` refuses one on 42);
* `cargo test -p web-app --no-default-features cars` (default own domain; 42 listed unheard;
  the `/api/cars` fields; a car on 61 with its colour);
* the guard test (R8, settled 5 Dec): `web-app` keeps no `[lib]`; the test is a unit test of
  the binary, `cars_ros::tests` (`#[cfg(all(test, feature = "ros"))]`, so it reaches the
  modules), run by `colcon test` through `ros/hud/aav_hud/test/test_web_guard.py`
  (`ament_add_pytest_test`): `cargo test --release --locked -p web-app --bin aav_web
  watch_only_guard` on the pytest run's own domain (`aav_ros_domain`), `LOCALHOST`. It opens a
  watch-only context with the real car's rules on that test domain
  (`Plan::watch_only_for_kind(Kind::Real, ...)`), selects it (the views and the panel's
  listener start), and checks: no publisher, no service, every subscription best-effort; a
  pose published there reaches the car's frames within 2 s. `--drive` can't reach a
  watch-only context: `cars_ros` takes no such switch (the type says so). By hand:
  `ROS_DOMAIN_ID=151 tools/ros.sh --local python3 -m pytest ros/hud/aav_hud/test/test_web_guard.py`.

**Proves:** G4, G7 (domains). **Check:** CUJ 7 on a laptop; the Orin's page lists only 42.

### Step 3: the chunk streamer and the scene layer (switch: `aav_web --maps DIR`, off; the app streams when `/api/maps` answers, else today's `--views-assets`)

| File | Change |
|---|---|
| `ros/bringup/aav_description/map-chunks/Cargo.toml` | `rayon` behind a `parallel` default feature |
| `ros/bringup/aav_description/map-chunks/src/scene.rs` (new) | the scene file's bytes, written and read (section 9): no files, no deps, so the browser reads it |
| `ros/bringup/aav_description/map-tiles/` | the `scene` layer: cut the world's meshes into `scene/<i>_<j>.bin` (section 9); `chunks.yaml` version 3 lists it; unknown layers skipped (R3); `tile-layers --scene WORLD.sdf` (feature `sdf`: `camera-core` reads the world) |
| `tools/campus_world.py` | `tile-layers --scene`; writes `.br` and `.gz` beside each chunk file |
| `ros/hud/aav_dev_window/crates/world-view/Cargo.toml`, `src/lib.rs` (M7, settled 5 Dec) | `web` gains `map-chunks` with `default-features = false` (no `rayon`); `desktop` keeps it with `parallel`; `chunks` and `feed` stay `desktop` only (they read files; `feed` waits for step 4's `wire`); a new `stream` module, `web` only |
| `ros/hud/aav_dev_window/crates/world-view/src/stream.rs` (new), `view.rs` | the focus, the rings, nearest-first order, cancel, the 64 MB cap; the scene layer in the model. `view.rs` was 1,200 lines: the rule went into its own module, still one copy |
| `ros/sim/aav_sim_cameras/crates/world-look/` | `Files::mesh` (a mesh already read, no OBJ); each picture decoded once and shared by every chunk |
| `ros/hud/aav_web_views/src/assets.rs` | the browser's `fetch` with an `AbortController` (R13); absolute paths (`/api/maps`, `/maps/...`) |
| `ros/hud/aav_web_views/src/scene.rs`, `main.rs` | the scene chunks drawn as they come and dropped as they go; `#fly=` for the flight |
| `ros/hud/aav_hud/crates/views-wire/src/lib.rs` | the `maps` frame |
| `ros/hud/aav_hud/crates/web-app/src/main.rs`, `src/maps.rs` (new) | `--maps DIR`; `/maps/` (precompressed, `immutable` with `?rev=`); `/api/maps`; the `maps` frame; `rev` (R4) |
| `ros/hud/aav_hud/launch/web.launch.py` | `maps:=` |
| `ros/bringup/aav_bringup/launch/car.launch.py`, `test/test_car_launch.py` (R10, settled 5 Dec) | `web_maps:=~/aav/maps`, passed only when the folder is there (`web_options`); the test checks both |
| `docs/map-tiles.md` | the scene layer and its layout |

**Tests:** `cargo test -p map-tiles scene` (a mesh cut and read back: no triangle lost or doubled;
the centroid rule; long triangles split; another magic or version refused);
`cargo test -p world-view --no-default-features --features web view` (a 30 m/s flight in sim
time: no chunk within 200 m missing over 2 s; a focus jump: nearest first, old requests
cancelled; never over 64 MB; NDT only with its key); `cargo test -p web-app --no-default-features maps`
(`.br` served, plain when missing, a path outside `DIR` refused).
**Proves:** G3, G5, CUJ 2. **Check:** CUJ 2 from the Orin over WiFi and on a laptop; measure the scene layer's size.

### Step 4: attach and the sensors (switch: none; attached frames flow only after `attach`)

| File | Change |
|---|---|
| `ros/hud/aav_hud/crates/views-wire/src/lib.rs` | the frames and messages in section 7 |
| `ros/hud/aav_hud/crates/web-app/src/views.rs` | per-domain hubs; attach counting; rates; the lidar grid; `/ws/views` removed |
| `ros/hud/aav_hud/crates/web-app/src/views_ros.rs`, `cars_ros.rs` | subscriptions by `When`; lidar best-effort keep-last-1; cameras: the preview passed through, or `stream-core::preview::jpeg` |
| `ros/hud/aav_dev_window/crates/feed-ros/` (new) | the ROS-to-`Update` mapping from `dev_window`'s `src/ros.rs`; `dev_window` uses it |
| `ros/hud/aav_dev_window/crates/world-view/src/feed.rs` | `Update` serde, behind a `wire` feature that builds for wasm (its cores are Bevy-free: untested on wasm until this step) |
| `ros/hud/aav_web_views/src/ws_feed.rs` | sends `attach`, `detach`, `cameras`; detaches when hidden |
| `ros/hud/aav_hud/crates/{hud-core,map-core,debug-core}`, `aav_dev_window/crates/nav-core` (R11) | the `wire` feature: serde on what `Update` carries; `map-core`'s `places` (SQLite) a default feature |
| `ros/hud/aav_dev_window/crates/world-view/Cargo.toml`, `src/lib.rs` (R11) | the `feed` feature (the news without Bevy) and `wire` |
| `ros/hud/aav_hud/crates/web-app/Cargo.toml` (R11) | `world-view` (`wire`), `feed-ros` (`ros`), `stream-core` |
| `ros/hud/aav_world/crates/world-core/src/guard.rs` | the voxels back behind `Attached` in `Plan::watch_only` |
| `ros/hud/aav_web_views/src/main.rs`, `index.html` | the ATTACH panel (and `#attach`, `#cameras=`), the lidar's points, the pictures; the loader puts the default car in the address when it has none |
| `docs/interfaces.yaml` | `web_views` and `web_cars` read the lidar, the cameras and the pages' topics |
| docs | `ros/hud/aav_dev_window/README.md` (the lidar row); `aav_web_views/README.md` (sends attach and detach) |

**Tests:** `cargo test -p views-wire` (each frame and message round-trips; the lidar's ±327 m);
`cargo test -p web-app --no-default-features views` (no lidar without an attach; at most 20,000
points; 5 Hz; the last detach drops the subscription after 5 s; an unknown message ignored).
Measure section 11's Orin and WiFi rows.
**Proves:** CUJ 1's sensors. **Check:** CUJ 1 (lidar, cameras) on the Orin; a hidden tab's WiFi.

### Step 5 (revised 6 Dec): components (switch: the Views tab's layout, `?layout=`; `panel=all` keeps today's)

Section 4's shape: one wasm file, an instance a window, each streaming only its own layers;
a console and an inputs graph beside them; the page's car picker drives all five.

| File | Change |
|---|---|
| `ros/hud/aav_dev_window/crates/world-view/src/panel.rs` (new, no Bevy) | `Panel` (`All`, `World`, `Debug`, `Map`): read from `?panel=`; which stream layers and which whole files each wants; the layer its loading screen waits for |
| `ros/hud/aav_dev_window/crates/world-view/src/view.rs` | `ViewModel::panel`; `wanted()` and `wanted_streamed()` ask only the panel's files; the loading progress counts the panel's own layer |
| `ros/hud/aav_web_views/src/main.rs` | one camera on the whole canvas for `world`, `debug`, `map`; the plugins and panels each one needs |
| `ros/hud/aav_web_views/src/share.rs` (new) | the world's eye on a `BroadcastChannel` (`aav-views-eye`); DEBUG and MAP follow it while fresh (0.5 s), else the car |
| `ros/hud/aav_web_views/index.html` | the panel's own label and loading words |
| `ros/hud/aav_hud/crates/views-wire/src/lib.rs` | `Ask::Console`: the console's lines only |
| `ros/hud/aav_hud/crates/web-app/src/views.rs`, `main.rs`, `views_ros.rs` | a console socket counts for the info pages' topics, not the lidar's; it gets only the console's kinds (logs, states, the gate, the watchdog, who drives, the stop zone) |
| `ros/hud/aav_hud/crates/web-app/web/index.html` | the Views tab: three iframes, the console, the inputs graph; a layout picker; ⤢ full screen and ↗ alone on each; the picker's car sent to every frame; the Car tab's graph beside its table |
| `tools/web_views_check.py` | `--panel world|debug|map|all`; `--page` (the Views tab, every frame) |
| `tools/views_components.py` (new) | the measurement: 3 instances against `panel=all` |

**Tests:** `cargo test -p world-view --no-default-features --features web,wire panel`
(each panel's layers and files; a debug panel asks no `campus.sdf`, a map no scene chunk);
`cargo test -p views-wire` (`console` round-trips); `cargo test -p web-app --no-default-features views`
(a console socket gets a log line, not the lidar; it wants the pages, not the lidar);
`tools/tests/test_web_views_check.py` (the panel's verdicts).

**Checks:** `web-views-check --panel` each; the Views tab with `twin-demo --cars 2`, each
component alone, switching cars; the measurement (memory, fps, bytes, first picture).

### Step 5b: DEVELOPER's commands in the browser (switch `aav_web --developer`, off; was step 5)

| File | Change |
|---|---|
| `ros/hud/aav_dev_window/crates/world-view/` | a `panels` feature: the info pages, keys and console on egui, Bevy without default features |
| `ros/hud/aav_web_views/src/screens.rs` (new) | the four screens as Bevy states on the one canvas; DEVELOPER first |
| `ros/hud/aav_world/crates/world-core/src/guard.rs` | `may_command`; `Plan::developer` |
| `ros/hud/aav_dev_window/src/ros.rs` | its `may_command` uses world-core's |
| `ros/hud/aav_hud/crates/web-app/src/developer.rs` (new) | `POST /api/car/<d>/goal` (body `{"x","y","yaw"}`, map), `/estop` (true only), `/cancel`: 200, or 403 and the reason |

**Tests:** `cargo test -p world-view --no-default-features --features web,panels` (the info pages
from a recorded feed); `cargo test -p web-app --no-default-features developer` (refused on 42,
refused unless every part is SIM, refused without `--developer`, refused from another Host or
Origin); the desktop `dev_window --seconds 8 --screenshot FILE` still works.
**Proves:** G1 (developer window), CUJ 6. **Check:** CUJ 1's info pages on the Orin; CUJ 6 on a laptop.

### Step 6: WORLD in the browser (switch: none, a new screen)

| File | Change |
|---|---|
| `ros/hud/aav_world/crates/world-scene/` (new) | every car in its colour, the attach marker, from `world-app` |
| `ros/hud/aav_world/crates/world-app/` | draws through `world-scene`; keeps its CARS window |
| `ros/hud/aav_web_views/src/screens.rs` | WORLD: `world-scene`, the sky, the chunk streamer |

**Tests:** `cargo test -p world-core` unchanged; the desktop's `--pretend` screenshot; the web
build's pretend cars in the CI smoke test.
**Proves:** G1 (world sim), CUJ 1 whole. **Check:** CUJ 1 on the Orin, CUJ 7 on a laptop; section 11's frame rates.

### Step 7: EDITOR in the browser, today's edits (switch `aav_web --edit-maps DIR`, off)

| File | Change |
|---|---|
| `ros/bringup/aav_description/map-edit/` | serde on `Effect` if missing; nothing else |
| `ros/hud/aav_dev_window/crates/map-edit-view/` (new) | the editor's window, from `src/map_edit/`; sends edits through a trait (desktop: in-process; web: HTTP) |
| `ros/hud/aav_hud/crates/web-app/src/edit.rs` (new) | the endpoints of section 10; the session; the save lock |
| `ros/hud/aav_hud/crates/web-app/src/main.rs` | `--edit-maps DIR`; `--streets FILE`: `/tiles/<z>/<x>/<y>.json` decoded on the server by `map-core` (`pmtiles`, `streets`), no internet |

**Tests:** `cargo test -p map-edit` unchanged; `cargo test -p web-app --no-default-features edit`
(refused without `--edit-maps`, outside `DIR`, through `..` or a link, from another Host or
Origin; two saves at once give `-edit-1` and `-edit-2`; a save stopped halfway leaves only
`.partial`; a second page gets 409).
**Proves:** G6 (today's edits), G7 (edits). **Check:** add a label and save, on a laptop and on the Orin.

### Step 8: EDITOR's new edit types (switch: none; they appear in EDITOR)

| File | Change |
|---|---|
| `ros/bringup/aav_description/map-edit/src/editor.rs` | the edits of section 10's second table |
| `ros/bringup/aav_description/map-edit/src/save.rs`, `tiles.rs` | rewrite every chunk a lanelet touches; `lanes.osm`; stops and objects |
| `ros/hud/aav_dev_window/crates/map-edit-view/` | a tool for each (desktop and browser) |

**Tests:** `cargo test -p map-edit` (each edit; undo; a lanelet's edit rewrites every chunk it
touches; a test area saved as an object; never writes over).
**Proves:** G6, CUJ 3. **Check:** CUJ 3 on a laptop.

### Step 9: TESTS in the browser (switches `aav_web --ladder REPO` and `--ladder-run`, off; never `--ladder-run` in `car.launch.py`)

**Built 10 Dec, differently:** a **Tests** tab in the page's own HTML (`web/index.html`, `web-app/src/ladder.rs`),
not a Bevy panel, so there is no `ladder-view` crate: it opens on a phone, loads at once, and its
text can be read and copied. `GET /api/ladder/session?rung=` gives one rung's answer. The tool is asked
only while the tab is open. `--ladder-run` is refused with `--profile car`.

| File | Change |
|---|---|
| `ros/hud/aav_dev_window/crates/ladder-view/` (new) | the tests screen's egui, from `src/ladder_window/draw.rs`; `ladder_window` uses it |
| `ros/hud/aav_dev_window/crates/ladder-core/` | serde on the session's state |
| `ros/hud/aav_hud/crates/web-app/src/ladder.rs` (new) | `ladder-core::session`: `tools/ladder.py --json` every 2 s from `REPO`; `GET /api/ladder` (the state); with `--ladder-run`, `POST /api/ladder/run?rung=<n>` and `/stop` (one run at a time, stopped by its process group); commands only from `ladder-core::command` |
| `ros/bringup/aav_bringup/test/test_car_launch.py` | no `--ladder-run` on the car |

**Tests:** `cargo test -p ladder-core` unchanged; `cargo test -p web-app --no-default-features ladder`
(no Run without `--ladder-run`; no car-side command, as `ladder-core` has none; refused from
another Host or Origin).
**Proves:** G1 (tests screen), CUJ 4, DQ8. **Check:** CUJ 4 on a laptop; the Orin's page shows TESTS without Run.

### Step 10: the relay (switches `aav_web --relay-to URL` on a laptop, `--relay-in` on the Orin; both off by default)

| File | Change |
|---|---|
| `ros/hud/aav_hud/crates/views-wire/src/lib.rs` | `hello`; `domain` on relayed `car` and `pose` |
| `ros/hud/aav_hud/crates/web-app/src/relay.rs` (new) | the laptop's side (a WebSocket client, `tokio-tungstenite` with rustls, trusting the team root); the Orin's `/ws/relay` with its limits (section 6) |
| `ros/hud/aav_hud/launch/web.launch.py` | `relay_to:=`, `relay_in:=` |
| `ros/bringup/aav_bringup/launch/car.launch.py` | `relay_in='true'` (DQ1) |

**Tests:** `cargo test -p web-app --no-default-features relay` (only `hello`, `car`, `pose`
accepted; domain 42 or kind real refused; caps; a car dropped after 5 s; no ROS context made).
**Proves:** DQ1, CUJ 8. **Check:** CUJ 8 with a laptop and the Orin.

### Verification Plan

| Kind | Command |
|---|---|
| Unit and logic | `tools/test.sh` |
| Full | `pixi run test` (with the ROS tests of steps 2 and 4) |
| wasm | `pixi run web-views` (both builds); the CI job; `tools/tests/test_web_views.py` |
| End to end | each step's **Check** line, on the Orin and a laptop |
| Measured | step 0's table; section 11 in steps 2, 3, 4 and 6 |
