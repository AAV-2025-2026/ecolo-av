# Review: every debug screen in the browser

* **Design:** [2026-12-05_screens-in-the-browser.md](2026-12-05_screens-in-the-browser.md) (main, a498f695)
* **Date:** 2026-12-05
* **How:** EGM consolidated review, stages 5-9, seven reviewers in fresh contexts
* **Verdict:** **not ready to build.** The direction holds: the code check confirms that Bevy
  picks WebGPU or WebGL2 when it is compiled, so two builds are right. But the Orin can't give
  a browser WebGPU over plain HTTP, and the wire formats, the domain plan and step 0's pass
  rule are missing.

## The short version

| | |
|---|---|
| What holds | One app, two builds, a loader, chunks over HTTP, one car selector on world-core's registry. Bevy 0.20.1 and wgpu 30.0.2 features and APIs are named correctly |
| What breaks | The pretty build from the Orin (needs HTTPS); undefined frames, attach and `/api/cars`; how domains and the existing `aav_web` nodes fit |
| Biggest idea from the review | Build steps 0-3 as a port, with nothing new added. Cut TESTS in the browser, the new edit types, the browser commands and step 9 (see "What to cut") |
| DQ1-DQ4 | Not reopened. DQ1's wording contradicts itself (lines 219, 330, 342), and DQ2 contradicts the size test (line 383) |

## 🔴 Blockers

| # | Finding | Stages | Fix |
|---|---|---|---|
| B1 | **WebGPU needs a secure page.** Browsers only offer `navigator.gpu` on HTTPS or `localhost`. From `http://aav-orin:8780` the loader always picks WebGL2, so CUJ 1's Atmosphere and Ben's "pretty version on the website" can't happen. The design never mentions HTTPS | 7 | Pick one: (a) HTTPS from `aav_web`, with a team certificate authority (mkcert), its key out of git (this also gives HTTP/2); (b) a browser flag that marks the Orin as secure; (c) WebGL2 from the Orin, and change CUJ 1. Step 0 tests from the Orin's hostname, not localhost |
| B2 | **The wire is undefined.** Missing: the WebSocket frames (JSON or binary, a tag, fields, units, which socket); `{"t":"maps","rev"}` (not valid JSON); the attach message (the browser sends nothing today); `/api/cars` fields (`kind`, `heard_s`: no source in `Car`, `fake_parts`); what "selected" vs "attached" opens; the real car's camera path ("preview, or a WebRTC link") | 6, 7, 9 | One table per frame and endpoint in `views-wire`. A 3-row state table (none / selected / attached): sockets, frames, ROS subscriptions. Choose one camera path. Define G4's 2 s from what to what |
| B3 | **The loader can't find hashed files, and the app never says it started.** `import(./${gl}/aav_web_views.js)` vs content-hashed names. wasm-bindgen looks for `_bg.wasm` by a fixed name. `test_web_views.py:35` checks the literal path. A 15 MB first download would trip the 10 s timer and fall back for the whole session | 6, 7, 9 | `dist/manifest.json` (`index.html` and the manifest `no-cache`, hashed files `immutable`); pass the wasm URL to `init()`. The app sets `window.aavRendererReady` after its first frame. The timer starts after wasm starts up. A panic hook reports failure. Update the test |
| B4 | **Domains don't fit today's `aav_web`.** `aav_web` joins its own `ROS_DOMAIN_ID` today: virtual cars run on 61-80, tests on 94 and 140, which `guard::plan` refuses. Its nodes on 42 already publish `/rosout`, `/parameter_events`, and with `--drive` buttons and the e-stop. `web_views` subscribes reliable. The guard's virtual-car plan has `spawn_entity`/`set_entity_state` clients. "Virtual cars running on the Orin" breaks "the Orin runs no simulator". `/ws/views` is the process's own domain, not "42's" | 5, 7, 9 | Default `--domains` = own domain; the car's `web.launch.py` passes `domains:=42` and never 61-80 (with a test). Say which context each existing node lives in. Add `Plan::watch_only`. G7 becomes "the new screens add no writer on 42; `--drive` unchanged", tested across the whole process |
| B5 | **Step 0 has no pass rule**, yet step 1's default (`both`) depends on it passing. No build recipe | 6, 9 | Recipe, and pass = a WebGPU adapter in Safari and Chrome, Atmosphere draws, frame time ≤ 16.7 ms. Step 1 ships `webgl2` and switches to `both` in a follow-up |
| B6 | **The scene chunk format is unspecified.** No byte layout for `scene/<i_j>.bin`, no `chunks.yaml` entry, no rule for triangles on a chunk edge; trees and grass left open | 7, 9 | Magic and version, little-endian, chunk-relative f32, a material table, per-material vertex and index arrays, triangles assigned by centroid. Say why not glTF. Trees and grass out (see cuts) |
| B7 | **Step 7's editor is open and its saves are unsafe.** Undecided: does the edit run in wasm or on the server? Also undefined: the save body, the folder rule, the `test_area` schema, the MVT crate. Saves can be half-written, or two can clash over the same name. Hard links share storage and fail across filesystems. `map-edit` today copies, names `<source>-edit-<n>` and writes `.partial`, then renames. The new edit types are not a port | 5, 7, 9 | Reuse `Editor::save` (copy, `.partial`, rename, no overwrite). The server applies an edit list. Add an `EDITED-UNREVIEWED` marker that the car's launch refuses without a flag. Port today's edits only |

## 🟡 Major

| # | Finding | Fix |
|---|---|---|
| M1 | Line 330: a remark about a later use that CLAUDE.md keeps out of the repo | Delete it; keep the DQ1 cell to this design |
| M2 | DQ1 contradicts itself: line 342 says "if DQ1 changes"; line 330 says the relay is a Future step | One line: the Orin lists 42; the relay is a Future Improvement (DQ1) |
| M3 | `#car=42` collides with the page's tabs: `index.html:169` treats the whole hash as the tab; the app reads its iframe's own URL (`aav_web_views/src/main.rs:98`) | `#views&car=42` or `?car=`; the parent rewrites the iframe's `src` |
| M4 | Chunk streamer: the 150-chunk cap is under one 400 m ring (~169 per layer); bandwidth leaves out the scene layer; a focus jump asks for the whole ring; HTTP/1.1 allows ~6 connections; `ServeDir` sends **no ETag** (only Last-Modified); nothing writes `.br`/`.gz` beside chunks, and `/views/assets` gzips on the fly today | Cap by bytes or per layer; nearest-first queue with cancel; hash in the URL + `immutable`; precompress in `pixi run campus`; `precompressed_br().precompressed_gzip()` with no `CompressionLayer` |
| M5 | `stream.rs` repeats `world-view` `ViewModel::wanted` / `ChunkGrid::near` / `CHUNK_REACH`. `map_chunks::wanted` is 3x3 plus the route, not the rings, so "the browser shows what the car loads" is wrong | Extend `view.rs`/`chunks.rs`; say the rings are browser-only |
| M6 | One rclrs context per domain: `world-app` `open_context` sets discovery variables in the process environment, behind a lock only it takes; `aav_web` runs tokio and 3 contexts | Open every context before tokio starts, or one shared lock. Move `open_context`, `parse_domains` into a crate with no Bevy |
| M7 | Bevy features: world-view's `desktop` pulls `3d` → `default_platform` (`webgl2`, `multi_threaded`, x11...). `aav_web_views/Cargo.toml:24` lists `webgl2` unconditionally. `sky-look` is Bevy, against "logic crates stay without Bevy". `no-fs` is a negative feature; the real wasm problem is `rayon` | A `panels` feature with `default-features = false`; split `sky-core` (no Bevy) / `sky-look`; `parallel` and `fs` default features on map-chunks |
| M8 | The Origin check can be beaten by DNS rebinding, and it now guards map save, the developer's goal and e-stop, and ladder Run. Risks has no security row | A Host allowlist with a test; `--developer`/`--ladder`/`--edit-maps` bind 127.0.0.1 on laptops; a security row (login stays Future, DQ4) |
| M9 | DEVELOPER's goal, e-stop and cancel are a new write path. "`feed.rs`'s gates" can't be used from `web-app`: they are desktop-only, and the gate is `may_command` in `aav_dev_window/src/ros.rs:362-370` | Port DEVELOPER watch-only (cut), or move the gate into `panel-core` |
| M10 | Performance: `aav_web` already uses ~12 % of a core (aav_hud README), against "under 5 %". Lidar decodes every full cloud to send 5 Hz. A background tab keeps receiving ~1.1 MB/s. No measurement method | Budgets as additions to today; best-effort keep-last-1; detach on `visibilitychange`; a method per budget (tool, duration, statistic) |
| M11 | Goals untraced: G1 can't be checked (no list of what each screen keeps); G3 unproved; G4's 2 s untested; no CUJ for DEVELOPER or a switch; step 4 "Proves CUJ 1", which needs step 5's panels | A parity table; Proves lines; a timed switch test in step 2; move CUJ 1's proof to step 5 |
| M12 | Build and CI: CI runs only the WebGL2 build (WebGPU is the Mac default); no brotli or Chromium in pixi `webviews`; `-Oz` vs today's `-Os`; no path globs; the size test fails at 10 MB gzip, against DQ2 | A WebGPU smoke test (SwiftShader or the nightly Mac job); pixi deps pinned; CI **warns** above 15 MB brotli |
| M13 | Wrong files and commands: routes and cache constants are in `web-app/src/main.rs`, not `views.rs`. `CarRegistry` is `cars::Registry`. `cargo test -p web-app` and `-p world-view` need `--no-default-features` (and `--features web`). The domain-42 test needs ROS. Short paths (`hud/web-app/...`, `bringup/test/...`) | Fix names; `web-app/tests/real_car_guard.rs` under `ros`; full paths |
| M14 | Steps 5, 6, 8 are summaries: no file tables, no `developer.rs` endpoint, no ladder protocol, no step 6 file list | File tables like steps 1-3 (or cut, see below) |
| M15 | Earlier decisions overturned without a word: twin §10 "WebGL2, not WebGPU", bevy-addons "Atmosphere desktop only", the dev-window README's "never the raw cloud (~9 MB/s over WiFi)", the `aav_web_views` README rules (WebGL2 only, 10 MB, no egui) | One Overview line; the README and doc updates listed in step 1 |
| M16 | No Problem Statement; the glossary misses domain, Orin, wasm, RavenTiles, NDT, costmap, ladder/rung, lanelet, CUJ, DQ; "page", "screen", "tab" and "step 8" each mean two things | A "Today / why it hurts" table; glossary rows; "info pages" and "twin step 8" |
| M17 | The every-step list misses a README + CLAUDE.md for each new crate and `docs/acknowledgements.md` rows (bevy_egui, brotli, Chromium) | Add them to each step's file table |

## 🟢 Nits (selected)

* Line 157: "Not verified yet"; write "untested".
* Line 276: "i16 cm" covers only ±327 m; make the points relative to the car's pose.
* Line 368: points to a "Measured" section that doesn't exist.
* Line 353: "its switch defaults to today" doesn't fit steps 3, 4, 6 and 9.
* Line 342: DQ4's login is missing from Future Improvements.
* DQ1's perception feed is in neither Non-goals nor Future.
* DQ3's ESP32 timing points to a TODO row with no path.
* Line 175: empty header cell. Lines 53-54: double blank line. Line 338: missing `---`.
* Line 143: the cell is too long. The "Source" column holds statuses. Lines 186-188 and 255-258 are long chains of clauses.
* Open Questions sits after Risks; the twin puts it after Non-Goals.
* No "WebGL2 only, one build" alternative (rejected: Ben wants the sky).
* State the one-canvas rule: wgpu ties the WebGL2 adapter to the first canvas (`wgpu-hal` `gles/web.rs`).
* On wasm, the sky choice runs in a system after start-up.
* 6.8 MB vs the README's 6.7 MB.
* The local `chunks.yaml` is version 1, without lanes, stops or objects.
* Consider moving the Detailed Implementation Plan to its own page (480 lines).

## Stage 8: what the review says to cut

| Cut | Saves |
|---|---|
| Step 8, TESTS in the browser; show progress through web-screens' planned Tests tab (W4) | `ladder-view`, `web-app/ladder.rs`, a process runner in `aav_web`, a third tests screen |
| New edit types in step 7 (lanelet direction, centre line, stops, `test_area`); port today's Align, Delete, Label | new map logic across chunks; G6 and CUJ 3 get smaller; most of B7 |
| Browser commands in DEVELOPER (goal, e-stop, cancel) | a write path, its gates and tests (M9); G7 with no exceptions |
| Step 9, the HTML tabs following the selector | a panel feed per domain, its cost |
| Trees and grass in the scene layer | 12 MB of chunked meshes; easier memory and WiFi budgets |
| The `rev` frame and the folder comparison | a file watcher, a frame type, the `/system/parts` comparison |
| `stream.rs` (extend `view.rs`/`chunks.rs`) | a second copy of the chunk rule |
| `--domains` beyond 42 on the Orin | extra contexts on the car computer; ends the Orin rule conflict |

## Reuse the review found

| Need | Already there |
|---|---|
| Sun and sky colours | `camera-core::sun`, `camera-core::pretty::{sky, haze}` (no Bevy) |
| Per-domain contexts, `--domains` | `world-app/src/ros.rs` `open_context`, `plan_node`; `main.rs` `parse_domains` |
| Attach-only subscriptions | `world-core::guard::Plan::subscriptions(attached)` |
| Chunks near the view | `world-view::view::{ChunkGrid::near, ViewModel::wanted, CHUNK_REACH}` |
| Safe saves, tiles | `map-edit` `Editor::save`, `tiles::write_tile_layers`; `map-core` PMTiles; `map_edit/streets.rs` |
| Command gate | `panel-core` `gate` (already used by `web-app/src/drive.rs`) |

## Traceability

Stage reports (outside git): `~/aav-tests/egm-screens-browser/review/`:

| Stage | Report file(s) |
|---|---|
| 5 (also 8) | `zoom_out_report.md` |
| 6 | `comprehension_report.md` |
| 7 | `critic_design_report.md`, `critic_structural_report.md` |
| 9 | `ir_readiness_report.md`, `ir_codebase_report.md` |
| Style | `style_report.md` |

| Item | From |
|---|---|
| B1 | 7 design (B1) |
| B2 | 6 (1, 2, 9, 11), 7 design (N2), 9 readiness (B3, M7), 9 codebase (N4) |
| B3 | 6 (8), 7 design (M10), 9 readiness (B1), 9 codebase (M4, N11) |
| B4 | 5 (2, 3), 6 (26), 7 design (M1, M2), 9 readiness (B5), 9 codebase (M6, M7, N5) |
| B5 | 6 (21), 9 readiness (M14), style (M17) |
| B6 | 5 (8), 7 design (N3), 9 readiness (B2) |
| B7 | 5 (5), 7 design (M4), 9 readiness (B4), 9 codebase (N8), structural (16) |
| M1 | 5 (1) |
| M2 | 5 (2), 6 (5), structural (6), style (M13) |
| M3 | 6 (3), 9 codebase (M5) |
| M4 | 7 design (M5, M6), 9 readiness (M6), 9 codebase (M1, M2) |
| M5 | 5 (6), 7 design (N4), 9 codebase (M11) |
| M6 | 9 codebase (M8) |
| M7 | 9 readiness (M2, M3), 9 codebase (M9, M12) |
| M8 | 7 design (M3), structural (5) |
| M9 | 5 (7), 6 (10), 9 codebase (M10) |
| M10 | 7 design (M7, M8, M9), 9 readiness (M12, M13) |
| M11 | 6 (25), 7 design (M12), structural (2, 3, 4), 9 readiness (M9), style (M17) |
| M12 | 5 (12), 6 (22), 7 design (M11), 9 readiness (M4, M5), 9 codebase (N9, N10), style (M15) |
| M13 | 5 (16), 6 (27), 9 readiness (M7, M8), 9 codebase (M3, N4, N6, N7), style (M3) |
| M14 | 9 readiness (M10, M11) |
| M15 | 5 (13), 9 readiness (M1) |
| M16 | structural (1, 7), 6 (4, 6, 7), style (M1, M2, M4) |
| M17 | 9 readiness (M1, N4) |

**Next:** revise the design with these fixes and the cuts Ben accepts. Then one re-audit
(EGM allows one).

## Revision (4 Dec)

The design was revised with Ben's decisions of 4 Dec. Section numbers are the revised design's.

### Blockers

| # | Resolved how |
|---|---|
| B1 | **HTTPS (option a).** `aav_web --tls-cert --tls-key [--tls-port 8781]` (axum-server, rustls 0.23 with `ring`, HTTP/2) beside today's plain HTTP, which gives WebGL2. A team certificate from mkcert (`pixi run tls`); the certificate and key in `~/.config/aav/tls/`, the root's key only on the laptop that made it; never in git. localhost is a secure context, so a laptop's own page gets WebGPU over HTTP. `same_origin` also takes `https://`. Section 2; step 0 tests over HTTPS from a laptop |
| B2 | **The wire is defined** (section 7): every endpoint; `/api/cars`'s eight fields and their sources (`heard_s` kept by `aav_web`, since `Car` has none); every frame's encoding, fields, rate and state; the lidar and camera binary layouts (kind bytes 2 and 3, points relative to the car); `maps` as valid JSON; the browser's `attach`, `detach`, `cameras`. Selected vs attached: a state table (section 6). One camera path: the Orin's `preview/compressed` for the real car, `stream-core`'s JPEG of `image_raw` for virtual cars. G4's 2 s: choice to first pose drawn |
| B3 | Hashed **build folders** (keeping wasm-bindgen's own names) named by `manifest.json`; `index.html` and the manifest `no-cache`, the folders `immutable`; the wasm URL passed to `init()`; the app calls `aavStarted()` after its first frame and `aavFailed()` on a panic; the 10 s timer counts from the download's end. `test_web_views.py:35` is updated in step 1 |
| B4 | `--domains` defaults to `aav_web`'s own domain (today unchanged; virtual cars and tests keep working); `car.launch.py` passes `42` explicitly, never 61-80 (a test). The own domain keeps today's nodes and `--drive`; each other domain is a new watch-only context (`Plan::watch_only`: no clients, no truth topic, rosout and parameter services off, best-effort), opened before tokio starts. The Orin runs no simulator: DQ1's other cars come from a **relay** on the laptop (chosen over the Orin joining 61-80 over `SUBNET`: that would put sim traffic on the car's WiFi and let two laptops' 61 clash). DQ1's wording now matches in section 6, the Open Questions and Future Improvements; the remark from M1 is gone. G7 reworded to "no writer in any new context; `--drive` unchanged", tested across the process |
| B5 | Step 0 has a recipe and the pass rule: the WebGPU build starts and draws the Atmosphere in Safari and Chrome on a MacBook at ≥ 30 fps at 1440 × 900 over HTTPS from a laptop; WebGL2 ≥ 30 fps; the first load from the Orin by cable measured (no limit). If WebGPU fails in a browser, `both` still ships and that browser gets WebGL2. A "Measured" section waits for the numbers |
| B6 | `scene/<i>_<j>.bin` has a byte layout (magic `AAVS`, version 1, chunk origin, a material table, per-material vertices, normals and `u32` indices); a triangle belongs to the chunk holding its centroid, long ones split first; `chunks.yaml` version 2 lists the layer; why not glTF or OBJ. Trees and grass moved to Future Improvements |
| B7 | Edits run **on the server**: the browser sends `map_edit::Edit` JSON, `aav_web` applies it with `map-edit` (section 10 lists the endpoints). Saves use `Editor::save` (`.partial`, rename, never over), `next_free`'s `<source>-edit-<n>`, a lock in-process and a `create_new` lock file, copies not hard links, never reloaded into a driving car; DQ4 lets the Orin save. The new edit types stay (Ben asked for them) as their own step 8 after the port, each with its fields; `test_area` is an object of class `test_area`. The street tiles are decoded on the server by `map-core` (no MVT crate in the browser) |

### Major

| # | Resolved how |
|---|---|
| M1 | The remark is deleted |
| M2 | DQ1 says one thing in all three places (see B4) |
| M3 | The car is `?car=` in the page's URL; the hash stays the tab; the iframe gets `?car=` and then `postMessage` |
| M4 | A 64 MB byte cap; nearest-first queue, 6 or 16 at once, cancel; `rev` in the address with `immutable` (no revalidation; `ServeDir`'s lack of ETag no longer matters); `.br`/`.gz` written by `pixi run campus`; `/maps/` precompressed with no `CompressionLayer`. The scene layer's bandwidth is measured in step 3 |
| M5 | No `stream.rs`: `view.rs` and `chunks.rs` are extended; the doc says the 200 and 400 m rings are the browser's own and only the first ring is `map_chunks::wanted` |
| M6 | Contexts are opened before tokio starts; `open_context`, `plan_node`, `qos`, `parse_domains` move to a new Bevy-free `world-ros` crate |
| M7 | A `panels` feature with Bevy `default-features = false`; `webgl2` out of the base list; the sky choice's logic in `camera-core` (no Bevy), `sky-look` kept as the one Bevy setup shared across two workspaces (justified), its tests in the web CI job; `rayon` behind a `parallel` default feature |
| M8 | A Host allowlist on every request (stops DNS rebinding), the Origin check on every POST and WebSocket, a security row in Risks. Accepted, not done: binding `--developer` and friends to 127.0.0.1 (DQ4: not a public network; the Orin may save) |
| M9 | DEVELOPER's goal, e-stop and cancel kept for virtual cars only (Ben). The rule moves into world-core (`guard::may_command`, `Plan::developer`), used by `dev_window` and `aav_web` |
| M10 | Budgets are now increments over today's 12 %; each has a method; lidar best-effort keep-last-1 and dropped before thinning; a hidden tab detaches; a fallback if the Orin is over budget |
| M11 | A parity table (section 5); Goals have CUJ and "Proved in" columns; CUJ 6 (DEVELOPER), 7 (a switch) and 8 (the relay) added; a timed switch test in step 2; CUJ 1 is proved across steps 4-6 |
| M12 | CI builds both and starts each in headless Chromium (WebGPU on SwiftShader); `brotli` in pixi; Playwright named; path globs; the size test warns above 15 MB brotli, never fails (DQ2); `-Os` kept, `-Oz` measured |
| M13 | Routes in `web-app/src/main.rs`; `cars::Registry`; `--no-default-features` (and `--features web`) on the test commands; the domain test is `web-app/tests/real_car_guard.rs` under `ros`; full paths |
| M14 | Steps 5-10 have file tables, endpoints, the ladder's protocol and test paths |
| M15 | An Overview table lists each earlier decision this changes and the step that updates its doc |
| M16 | A Problem Statement; the glossary gains domain, Orin, `aav_web`, RavenTiles, NDT, lanelet, ladder, tab, screen, info pages, secure context, relay, twin step 8 and an acronyms line |
| M17 | "Every step also" requires a README and CLAUDE.md per new crate and the acknowledgements rows; step 1 names them |

### Nits

| Nit | Done |
|---|---|
| "Not verified yet" | "Untested" |
| i16 cm range | points relative to the car's position (±327 m) |
| "Measured" section missing | added |
| "its switch defaults to today" | reworded; each step's heading names its switch and any exception |
| DQ4's login, DQ1's perception feed | in Future Improvements; the feed also in Non-goals |
| DQ3's TODO row | `TODO.md` row 327 |
| Empty header cell, double blank line, missing `---` | fixed |
| Long cell in section 1; "Source" column | the cfg moved under the table; column renamed "How we know" |
| Open Questions' place | after Non-goals |
| No "WebGL2 only" alternative | added (B), with J, K, L |
| One-canvas rule | stated (section 1) |
| Sky choice on wasm | runs once the adapter is known |
| 6.8 vs 6.7 MB | "about 6.8 MB" kept: the 4 Dec measurement |
| Local `chunks.yaml` version 1 | step 3 rewrites it (as version 3: R3) |
| Move the plan to its own page | **accepted, not done**: the EGM tools read one file |

### The review's cuts (Ben, 4 Dec)

| Cut | Decision |
|---|---|
| TESTS in the browser | **kept** (Ben's scope: every standalone debug screen): step 9 |
| The editor's new edit types | **kept**, as step 8 after the port |
| DEVELOPER's commands | **kept for virtual cars only** |
| Step 9 (HTML tabs follow the selector) | cut to Future Improvements; its end-to-end checks folded into each step's **Check** line |
| Trees and grass | cut to Future Improvements |
| The `rev` frame and folder comparison | `rev` kept (it makes chunks `immutable`, cheaply: a file's time and size); the folder comparison cut to Future |
| `stream.rs` | cut (M5) |
| `--domains` beyond 42 on the Orin | cut: the relay instead (B4) |
| `sky-look` | kept, justified (M7) |

### Not changed, and why

* The `EDITED-UNREVIEWED` marker the car's launch would refuse: not added. `edits.yaml` already
  records that a map was edited, and loading a map into the car stays a person's choice
  (Non-goal). It can be its own TODO row if the team wants the launch to refuse.

## Re-audit after the revision (4 Dec)

* **How:** the one EGM re-audit. Two reviewers in fresh contexts, in parallel:
  egm-design on lines 1-713, egm-implementation-readiness on the Detailed Implementation
  Plan (lines 714-928), checked against the repo and `~/.cargo/registry`.
* **Raw reports** (outside git): `~/aav-tests/egm-screens-browser/review/reaudit_design.md`,
  `reaudit_readiness.md`.
* **Verdict:** **no 🔴 left and no NOT.** Steps 0, 6 and 9 are ready to build. The other
  steps each wait on short text edits (14 new 🟡, below); no redesign is needed.
  DQ1-DQ4 and Ben's 4 Dec decisions read consistently, and none of the research came back.

### The earlier findings

Where both reviewers checked an item, the stricter status is kept.

| # | Status | Why (design lines) |
|---|---|---|
| B1 | PARTLY | HTTPS is designed (271-300). But `car.launch.py:839-841` passes no TLS, `host` or `views` flags, so the Orin can't serve it (R10); the crypto provider may be wrong (R6) |
| B2 | PARTLY | Endpoints, frames, layouts and the state table are defined (367-503). But a car is picked by domain alone, which breaks for relayed cars (R1), and the `update` frame is unbounded (R11) |
| B3 | RESOLVED | Manifest, hashed folders, `init()`, `aavStarted`/`aavFailed`, the timer, the test update (234-266, 765) |
| B4 | PARTLY | Own-domain default, `Plan::watch_only`, contexts before tokio, no simulator on the Orin (384-424). But the registry refuses the own domain when it is a test domain (R7), and the guard test can't be built (R8) |
| B5 | RESOLVED | Recipe and pass rule (729-747) |
| B6 | RESOLVED | Byte layout, edge rule, why not glTF (560-587). Listing `scene` in `chunks.yaml` is a new problem (R3) |
| B7 | PARTLY | Server-side edits through `Editor::save` and `next_free` match `save.rs:113-169`. But the locks never expire (R5) and `campus` isn't a folder `MapFolder::load` can open (R12) |
| M1 | RESOLVED | The remark is gone |
| M2 | RESOLVED | DQ1 reads the same at 93, 143, 410-424, 703 and step 10 |
| M3 | RESOLVED | `?car=`, the hash stays the tab, `postMessage` (363-365) |
| M4 | PARTLY | Byte cap, nearest-first, `rev` + `immutable`, `precompressed_br` (in tower-http 0.6.11) are right. Cancel can't be done with `ehttp` 0.5 (R13) |
| M5 | RESOLVED | `view.rs`/`chunks.rs` extended; the rings are the browser's own (530-539) |
| M6 | RESOLVED | Contexts open before `serve()` builds the runtime (`main.rs:458`); `world-ros` planned |
| M7 | PARTLY | Features named. Missing rows: `sky-look` in `aav_sim_cameras/Cargo.toml`'s workspace members; `world-view`'s `Cargo.toml`/`lib.rs` (today `chunks` and `feed` build only with `desktop`, and `web` has no `map-chunks`) |
| M8 | RESOLVED | Host allowlist, Origin check, a security row (516-521, 693); 127.0.0.1 binding waived under DQ4, consistently |
| M9 | PARTLY | The gate moves to world-core. But see R14 |
| M10 | PARTLY | Budgets on top of 12 %, methods, keep-last-1, a fallback. The hidden-tab budget contradicts the state table (R2) |
| M11 | RESOLVED | Parity table, CUJ and Proved-in columns, CUJs 6-8. (Small gap: the step-7 port has no CUJ of its own) |
| M12 | PARTLY | Both builds, brotli warning, path globs. Missing: where Playwright and Chromium come from, and the Chrome flags for SwiftShader WebGPU |
| M13 | PARTLY | Names and paths fixed. But "run by `colcon test`" (793) is false: `aav_hud` runs no cargo tests in colcon (R8) |
| M14 | RESOLVED | Steps 5-10 have file tables, endpoints and the ladder protocol |
| M15 | RESOLVED | The earlier-decisions table (40-47) |
| M16 | RESOLVED | Problem Statement, glossary, acronyms (51-94). "Costmap" still undefined (nit) |
| M17 | RESOLVED | README, CLAUDE.md and acknowledgements in "Every step also" (720-724) |

### New findings (all 🟡, no new 🔴)

| # | Finding (design lines) | Fix | Step |
|---|---|---|---|
| R1 | **A relayed car can't be selected.** Relayed cars are keyed by (laptop, domain), but `?car=`, `postMessage` and `/ws/car/<domain>` use the domain alone. Two laptops' 61 clash; the Orin has no context for 61; "selected" promises frames the relay doesn't carry (208, 363-373, 421, 434, 457) | One car id (`42`, `61`, `61@<laptop>`) everywhere; a "relayed" row in the state table (`car` and `pose` only, no Attach) | 2, 10 |
| R2 | **The hidden-tab budget contradicts the state table.** `detach` leaves the socket "selected", so `car`, `parts`, `pose`, `plan`, `things`, `maps` keep flowing; "a hidden tab: nothing but `pose`" will fail (372, 376, 638) | Change the budget, or add a `{"t":"pause"}` that leaves only `pose` | 2 |
| R3 | **`scene` in a version-2 `chunks.yaml` breaks today's readers.** `Manifest::read` deserialises into a strict `Layer` enum; a reader built before step 3 refuses the file, and the version check never fires. `write_layers` already writes version 2 (583-584) | Version 3, or skip unknown layers; say which | 3 |
| R4 | **`rev` misses a rebuilt layer.** `rev` is `chunks.yaml`'s time and size, but `ndt-chunks` writes `ndt/` without touching `chunks.yaml`; browsers then keep old chunks under `immutable` (437, 444, 546) | `rev` from every layer folder's newest time (or a hash), or every writer rewrites `chunks.yaml`; a test | 3 |
| R5 | **The editor's locks never expire.** A `create_new` lock file left by a crash blocks every save; one session per server has no timeout or takeover; `map=<name>` isn't validated (596, 607-608, 691) | An OS lock (`flock`/`fs2`) or a PID check; idle expiry with "take over"; a map name must be one folder inside `--edit-maps DIR`, with a test | 7 |
| R6 | **The TLS crypto provider.** axum-server's `tls-rustls` likely pulls `aws-lc-rs`, not `ring` (not in the local registry: check before step 1). `aav_hud/Cargo.lock` has no rustls today and CMake builds `--locked` (286-287, 761) | `tls-rustls-no-provider` + rustls with `ring`; install the provider in `main`; list `aav_hud/Cargo.lock`; name the crate for the Host allowlist's own addresses | 1, 10 |
| R7 | **The server's own car isn't listed by default.** `cars.rs:152` `hear_car` refuses domains other than 42 and 61-80, so on 117, 140 or 94 `/api/cars` shows nothing of its own. Which node feeds the registry (`parts_ros.rs`, `views_ros.rs` behind `--views`) isn't said (371, 380-392, 780-782) | A rule for the own domain; rows for `parts_ros.rs` and `views_ros.rs`; say whether `/api/cars` needs `--views` | 2 |
| R8 | **The ROS guard test can't be built.** `web-app` has no `[lib]`; `--domains` goes through `guard::plan`, which refuses test domains; colcon runs no cargo tests for `aav_hud` (793-796) | A `[lib]` or `cars_ros::start_plans(Vec<Plan>)`; `[[test]] required-features = ["ros"]`; the run command as in `aav_world/README` (`ROS_DOMAIN_ID=140 tools/ros.sh --local cargo test --features ros --test real_car_guard`) | 2 |
| R9 | **Step 2 sends frames step 4 defines.** `car` and `parts` are sent in step 2 (372) but join `views-wire` in step 4 (823); `maps` in step 3 | A `views-wire` row in step 2; say `maps` starts in step 3 | 2 |
| R10 | **The car's launch passes none of the new flags.** `car.launch.py:839-841` passes bind, port, profile, esp32, use_sim_time only; no step adds `views`, maps, `tls_cert`/`tls_key` or `host`, so the Orin Checks of steps 1, 3 and 10 can't run (763, 786, 913) | `car.launch.py` and `test_car_launch.py` rows in steps 1 and 3, with the Orin's paths | 1, 3, 10 |
| R11 | **The `update` frame is more than one file.** `feed` builds only with `desktop`; `Update` carries types from debug-core, hud-core, map-core and nav-core with no `Serialize`; `Map(Grid)` and `Picture` are large and have no budget; `lidar_mount()` reads a file (473, 826-827) | Serde derives behind a feature in those crates; `world-view` gating rows; say which variants are sent (leave out `Map`, `Costmap`, `Picture`); add `stream-core` and `world-view` to web-app | 4 |
| R12 | **EDITOR can't open `campus`.** `MapFolder::load` (`map-edit/src/folder.rs:3-6`) needs `ndt.pcd` and `map2d.*`; `campus` has neither in that shape, so CUJ 3 fails. Step 8's `lanes.osm` rewrite needs a whole-map Lanelet2 writer that `lanelet-map` lacks (173-176, 596, 625, 878, 890) | Say which folders `--edit-maps` lists, or add a RavenTiles loader to `map-edit`; a `lanelet-map` writer row in step 8 | 7, 8 |
| R13 | **Cancel can't be done with `ehttp` 0.5.** Its `fetch` can't be aborted (541-543, 807, 814) | `web-sys` `fetch` with `AbortController` (list the features), or "dropped on arrival, at most N in flight" | 3 |
| R14 | **The write rules contradict each other.** G7 (124) and step 2's test (795) say new contexts have no publisher or client; step 5's `Plan::developer` adds them in 61-80 contexts (514). Line 511 gates on "every part SIM", while today's `may_command` (`aav_dev_window/src/ros.rs:362-370`) gates on `--developer` plus local ROS: the rule changes without saying so. No writer is named when the virtual car is `aav_web`'s own domain | Scope G7 and the test to "without `--developer`, never on 42"; state the new gate rule against today's; a step 5 row for the own-domain write path | 2, 5 |

### Per step

| Step | Verdict |
|---|---|
| 0 | ready to build |
| 1 | after R6, R10, and where Playwright and Chromium come from (M12). **Settled 5 Dec** in the design: R6 `tls-rustls-ring` (section 2); R10 four `car.launch.py` arguments (section 2); M12 Playwright from conda-forge, its own Chromium download (Measured) |
| 2 | after R1, R2, R7, R8, R9, and R14's test wording. **Settled 5 Dec** in the design: R1 car ids (`42`, `61@<laptop>`) everywhere a car is named, and a relayed row in the state table (section 6); R2 a hidden tab closes its socket and stops asking for snapshots, the budget is nothing (sections 6, 11); R7 the page's own car always listed, `Registry::hear_own_car`, and who feeds the registry (section 6); R8 the guard test is a unit test of the binary, run by colcon through a pytest (step 2); R9 step 2 adds only the `car` frame (section 7); R14 G7 says "without `--developer`", and the gate's new rule beside today's (section 8) |
| 3 | after R3, R4, R13, the `world-view` rows (M7), and R10 for the Orin Check. **Settled 5 Dec** in the design: R3 both: `chunks.yaml` version 3, and readers skip a layer they don't know (section 9); R4 `rev` from every file in the map folder, with a test (section 7); R13 the browser's `fetch` with an `AbortController`, its `web-sys` features listed (section 9); M7 the `world-view` rows (step 3); R10 `car.launch.py`'s `web_maps:=` and its test (step 3) |
| 4 | after R11. **Settled 5 Dec** in the design: R11 a `wire` feature (serde) in hud-core, map-core, debug-core and nav-core; world-view's `feed` and `wire` features, map-core's SQLite behind `places` so `wire` builds for wasm32; every `Update` variant on the wire but Cubes, Road, Picture, Map, Costmap, LocalCostmap (`serde(skip)`), each kind at most 10 Hz, logs batched at 2 Hz; `lidar_mount()` is `include_str!` (no file read); web-app gains world-view, feed-ros and stream-core (section 7) |
| 5 | after R14 |
| 6 | ready to build (add Bevy's `bevy_scene` feature to the web build for `world-scene`'s `bsn!`) |
| 7 | after R5, R12 |
| 8 | after R12 (the folder rule and the `lanelet-map` writer) |
| 9 | ready to build |
| 10 | after R1, R6, R10 |
