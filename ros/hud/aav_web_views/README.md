# aav_web_views

## Overview

The views in a browser (the digital twin, step 8;
[the design, section 10](../../../docs/designs/2026-12-03_digital-twin.md#10-the-views-in-a-browser-step-8-ben-3-dec);
[screens in the browser](../../../docs/designs/2026-12-05_screens-in-the-browser.md), step 1):
one Bevy app for **wasm32, built twice**, served by the Orin's web page (`aav_web --views`)
and shown in its **Views** tab. Any laptop at the car opens it; nothing to install.

```text
  Orin: aav_web --views DIR --views-assets maps/campus [--tls-cert .. --tls-key ..]
     ROS ──▶ /ws/car/<id> (frames; attach) ─┐
     files ─▶ /views/, /views/assets/ ──────┤      HTTP :8780, HTTPS :8781
                                            ▼
  browser: the Views tab = an iframe of /views/
     index.html (the loader) ── manifest.json ──▶ webgpu-<hash>/  (WebGPU offered: pretty)
                                              └─▶ webgl2-<hash>/  (else, or WebGPU failed)
  ┌──────────────────────────┬──────────────┐
  │ WORLD: the campus model,  │ LIDAR: cubes │
  │ the car, the plan, the    ├──────────────┤
  │ things, the cubes; a sky  │ MAP          │
  └──────────────────────────┴──────────────┘
```

| Build | Sky | When the loader picks it |
|---|---|---|
| `webgpu` (pretty) | Bevy's `Atmosphere`, the sun over Carleton now (`#sun=2026-06-21T17:30`: then) | the browser offers a WebGPU adapter (a secure page only: HTTPS, or `localhost`) that compiles a test shader with a texture in a `let`, as Bevy's materials have, as it is or (Safari) after `wgslForWebKit` |
| `webgl2` (fallback) | the skybox and distance fog (`sky-look`) | otherwise; or the WebGPU build panicked, hit a GPU error, or drew nothing after 30 s of the tab being seen (this tab only); `?gl=webgl2` forces it |

**The loading screen** (Ben, 5 Dec: "I just got a black screen"; [the design](../../../docs/designs/2026-12-05_screens-in-the-browser.md#the-loading-screen-5-dec-later)):
a card from the first byte, plain HTML before the app, over a sky-coloured page:

| Step | The card says | From |
|---|---|---|
| 1 | Downloading the app (3.0 of 7.2 MB) | the loader's count; MB on the wire (`Content-Length`) |
| 2 | Starting the app (WebGPU): getting it ready for this computer's graphics card | the loader; "Still starting: this takes longer on a busy computer" after 8 s; "This tab is behind another one" while hidden |
| 3 | Loading the campus: the buildings (7.7 of 24.6 MB), Next: the lawns | the app's `aavProgress` (`world_view::loading`), the sizes from `aav_web`'s `sizes.json` (else files counted) |
| then | the card moves to the world view's corner once the roads are drawn, and goes once all is in | |
| errors | the car's page isn't answering (again every 5 s); WebGPU failed: switching to the simpler build; the views stopped (Reload; the console); no campus served | |

At night over Carleton a line says why the world is dark (`#sun=12:00` shows it by day).
The campus loads the roads first, then the water, the buildings, the lawns, the fences and
the trees, a few files at a time; each shape drawn as soon as its own files are in, and its
files let go once no shape needs them (the browser's memory).

**The campus looks like Ravensim's own window** (Ben, 5 Dec): `campus.sdf` read as
Ravensim reads it, each shape drawn by the same code (`world-look`, shared with
`sim_cameras`): its pictures, the trees, the grass (blades on WebGPU), Christmas's snow
and lights (by the date), the sun's shadows.

| Look | WebGPU build | WebGL2 build |
|---|---|---|
| pictures and materials on the ground, roads, kerbs, paint, lots, paths, water, buildings, trees | yes | yes |
| the sun's shadows | four cascades out to 300 m, 4096 px | one cascade out to 80 m, 2048 px |
| Christmas: winter (snow over the grass with green showing, white roofs, wet roads and kerbs, snow banks, evergreens and bare trees) and the trees' lights | yes | yes |
| grass blades (bevy_grass) | yes, 60 m round the camera | no: compute shaders |
| road paint from `lanes.yaml`: centre, lane, edge and stop lines, crisp (the campus's `paint.obj` and `edge.obj` not fetched) | yes | yes |
| the river and the canal (`world-look` `water`): moving, the sky in them by Fresnel; at Christmas the canal a skating surface, the river iced along its banks (`textures/water_map.png` fetched with the water) | yes | yes |
| bumps (normal maps) | made from each picture at load (0 bytes); the campus's own with `#bumps` (29.5 MB more) | the same |
| the campus's stop signs (`model://stop_sign`) | left out: not under `maps/campus` | the same |

The page's address may end in `#key=value&...`: `sun=2026-06-21T12:00`, `orbit=30` (the
demo orbit held still: frame diffs), `height=2` (the orbit that high), `at=60.9,4,106` (a
still camera there, 1.6 m up, looking 106 degrees from east: University Drive),
`season=none`, `bumps`, `grass=off`; for the MAP view, `map=2.5d` (tilted, the buildings as
blocks), `map-up=car` (the car's way up) and `car=X,Y,DEG` (a pretend car there while none
is heard: the chunks and buildings load round it); `fly=X0,Y0,X1,Y1[,SPEED[,HEIGHT]]` and
`fly-wait=S` (while no car is heard: a flight along the line, 30 m/s and 40 m up by default,
after S seconds; the chunks stream round it).

**Streamed chunks** (the screens in the browser, step 3; `aav_web --maps DIR`, off by
default): the app asks `/api/maps` first. When it answers, the campus comes chunk by chunk
round the camera and the car (RavenTiles' `scene` layer and the rest), nearest first, from
`/maps/<map>/chunks/...?rev=`; a chunk that left every ring is cancelled. When it doesn't,
the whole campus model as before. The status line says the map, its `rev`, the chunks held
and their MB, the requests out and cancelled (`window.aavStream` too, for the checks).

**One canvas, three viewports** (the spike, 3 Dec): two Bevy windows on two canvases
panic in wgpu's WebGL2 backend ("Fallback system failed to choose present mode"), in
Safari and in Chrome alike. One canvas `#views` with three cameras works in both.

**Safari gets WebGPU too** ([the design](../../../docs/designs/2026-12-05_screens-in-the-browser.md#safari-gets-webgpu-5-dec-evening)):
Bevy 0.20's material shaders keep a texture in a `let`, which WGSL doesn't allow and Safari
refuses ("'texture_2d<f32>' cannot be used as the type of a 'let'"). Where the test shader
fails, the loader rewrites every shader first (`wgslForWebKit`: the `let` goes, its name
replaced by the texture), and Safari draws the Atmosphere and the whole look. Chrome gets
Bevy's shaders untouched.

## Interface

| File | What |
|---|---|
| `src/main.rs` | the Bevy app: three cameras on three viewports; draws `world_view::view::ViewModel` (the logic, tested there); a demo orbit while no car is heard |
| `src/map.rs` | the MAP view's look (`world_view::map_look`, tested there): its camera, flat or tilted 50 degrees, north or car up; the buildings as one mesh of blocks; the car's arrow and ring; the north arrow, the scale bar and the 2D / 2.5D, north up / car up buttons (`world_view::map_marks`, egui) |
| `src/see_through.wesl` | the blocks' material: Ben's circle, a block's pixels in front of the car within 40 px of it dithered away (one in four kept) |
| `src/scene.rs` | the campus world with Ravensim's look (`world-look`): its light once the sky is known, then one shape a frame, the first in the load order whose files are in; the lawn and the Christmas lights at the end; the files let go once drawn; `aavProgress` for the loading screen. Streamed (`aav_web --maps`): one scene chunk a frame, the nearest whose pictures are in, each part drawn as its `campus.sdf` shape (its lights and grass blades with it); a chunk let go takes its entities |
| `src/overlay.rs` | the sky once the GPU is known (`camera-core::Sky::choose`); `aavStarted` and `aavFailed` for the loader (a panic, or a GPU error: Bevy's own answer is to quit quietly); the frame counter (the status line, `#measure`, the wasm heap's MB); a Bevy text label and a small egui panel |
| `src/ws_feed.rs` | `WsFeed`, the `ViewFeed`: the car's frames on `/ws/car/<id>` for the page's `?car=<id>` (the loader puts the server's default car there when the address has none: `/ws/views` went in step 4) (`ewebsock`) and the files; tries again every 2 s. **Sends** `cameras` then `attach` when ATTACH is on (the panel, `#attach`, or a `postMessage` `{"attach": true}`), `detach` when it goes off, and `detach` before it closes for a hidden tab; each new socket is told again (the screens in the browser, step 4). The page around it (`aav_web`'s car picker) sends `{"car":"62"}` by `postMessage` (same origin only): it switches the socket with no reload, and the views forget the last car's frames (`world-view`'s `car` frame). While the browser's tab is hidden the socket is closed (the screens in the browser, R2) |
| `src/assets.rs` | the files over HTTP: in the browser its own `fetch`, each with an `AbortController`, so a chunk that left the rings is cancelled (R13); on a laptop `ehttp`, a cancelled answer dropped. Paths from the server's root too (`/api/maps`, `/maps/...`). Today's campus model: `sizes.json`, `chunks/chunks.yaml`, the coarse chunks and their buildings (`chunks/objects/`) near the car, `campus.osm`, `lanes.yaml` (the road paint), `campus.sdf` and the meshes and pictures it names (about 25 MB gzipped, the first time; cached a day; `tools/views_assets.py` makes the `.gz` files once) |
| `index.html` | the loader and the loading screen: `manifest.json`, the build (WebGPU's test shader; `wgslForWebKit` for Safari), the download's count, the start's watch (30 s of the tab seen), the fallback, the card; the canvas, the views' names, a status line |
| `dist/` | what `pixi run web-views` builds (not in git): `index.html`, `manifest.json`, `webgpu-<hash>/` and `webgl2-<hash>/`, a `.br` and `.gz` beside every file |

| Command | Does |
|---|---|
| `pixi run web-views` | builds both into `dist/` on a laptop (a few minutes), prints their sizes |
| `pixi run web-views --gpu webgl2` | only the fallback |
| `pixi run web-views --to-orin [HOST]` | builds, then swaps `dist/` into `HOST:~/aav/web-views/` (`aav-orin`); `car.launch.py` serves it from there |
| `pixi run web-views-check --serve` | headless Chromium (Playwright) opens it: which build, its sky, fps, console errors; `--url` a running `aav_web`; `--no-webgpu --expect webgl2` |
| `pixi run tls` | the team's HTTPS certificate (mkcert), for `aav_web --tls-cert` |
| `ros2 launch aav_hud web.launch.py views:=DIR views_assets:=maps/campus` | serves it; open `http://HOST:8780/#views` (add `tls_cert:=`, `tls_key:=` for `https://HOST:8781/#views`) |

| View | Shows |
|---|---|
| WORLD | the campus as Ravensim draws it (pictures, trees, grass, the season), the lane lines, the car (white box and arrow), the plan (green), the things (boxes in their kind's colours), the cubes, the other virtual cars (a box and arrow each, in its colour); a chase camera |
| LIDAR | the cubes from above the car, its way up: grey still, orange moving (inside a moving thing); attached, the lidar's points too, blue on the ground to yellow at 3 m |
| ATTACH (a panel, bottom left) | ATTACH / DETACH, and a box for each camera (`front_left`, `front_right`, `rear`): attached, the lidar (20,000 points at most, 5 a second), the voxels, the cameras ticked (320 px pictures in the world view's top left, 5 a second at most: a real car's once a second) and the info pages' rows (counted on the status line; drawn in step 5). `#attach&cameras=front_left` opens attached |
| MAP | the coarse chunks' saved map, the lanes, the buildings, the car (a blue arrow in a white ring), a north arrow and a scale bar; the other virtual cars, a smaller arrow each in its colour. **2D** (the default): north up, 300 m. **2.5D** (the button, or `#map=2.5d`): tilted 50 degrees, 200 m, the buildings as blocks half their height; a block in front of the car is see-through in a 40 px circle round it. **Car up** turns the map and the north arrow with the car |

## Invariants

- **Built on a laptop, never on the car**: its own Cargo workspace, no `package.xml`, so
  colcon and the Orin never compile Bevy. The Orin only serves files, never compresses them.
- **One GPU API a build**: Bevy compiles WebGL2's layouts out when `webgpu` is on, so the
  `webgpu` (default) and `webgl2` features never go together.
- **Watch only**: on its socket it sends only `attach`, `detach` and `cameras`, which change
  what `aav_web` subscribes to, never anything in ROS; `aav_web` ignores anything else (and
  more than 10 a second).
- **No threads, no files**: `world-view`'s `web` feature (no rclrs, no file reads, no
  `rayon`); no `SharedArrayBuffer`, so no special page headers.
- **Nothing from the internet**; no build's file name is fixed in the page (the manifest
  names them), so a new build never meets an old cached file.
- Size: a warning above 15 MB brotli a build, never a failure (DQ2; `tools/tests/test_web_views.py`).

## Verification

```sh
pixi run web-views                              # both builds; prints the sizes
pixi run python3 -m pytest tools/tests/test_web_views.py
pixi run web-views-check --serve --expect webgpu          # on a Mac with a GPU
pixi run web-views-check --serve --no-webgpu --expect webgl2
```

Seen 3 Dec on the virtual car (domain 140, this computer only), in Safari and in Chrome
(headless): the three views live, 46 chunks, 12 meshes, about 1,900 cubes and 10 things;
the pose 33 ms behind `/localization/odom/global` at the socket (median, 95 % under 67 ms),
the car parked. Not checked on the Orin yet.

Seen 5 Dec (screens in the browser, step 1), served by `aav_web` on a Mac, in headless
Chrome: WebGPU and its Atmosphere at 60 fps over HTTPS and on `127.0.0.1`; WebGL2 and the
skybox at 60 fps without WebGPU; the fallback when WebGPU breaks; no console errors. Sizes:
WebGPU 6.6 MB, WebGL2 7.2 MB brotli ([the numbers](../../../docs/designs/2026-12-05_screens-in-the-browser.md#built-in-step-1-5-dec)).
Safari on screen and the Orin: not checked yet.

Seen 5 Dec (the look), `web-views-check --serve --assets maps/campus`, headless Chrome on
an M4 Max: the 16 drawn shapes of `campus.sdf`; WebGPU 60 fps with the Atmosphere and the
blades, WebGL2 30 fps (the skybox); no console errors. Ben's "flicker" (salmon and beige
patches crawling over the walls) was the step-1 build drawing `solids.obj`, the
collision mesh, in the same place as the walls: gone, with the browser's own shadow
cascades. Sizes: WebGPU 7.0 MB, WebGL2 7.3 MB brotli. Pictures:
`~/aav-tests/2026-12-screens-look/`.

Seen 5 Dec (the loading screen), `aav_web` on a Mac with `twin-demo --cars 4` beside it,
headless Chrome (a fresh profile each, `--mbit 20` throttled) and WebKit off screen (Safari's
engine, a window outside every screen): Safari's engine picks WebGL2 at once and draws the
campus; the roads show at 7.0 s at 20 Mbit/s (14.7 s before), all of it at 16.3 s; never a
black canvas. Safari on screen: Ben's eyes. Pictures and the timelines:
`~/aav-tests/2026-12-views-loading/`.

Seen 5 Dec (the map's north arrow and 2.5D), `web-views-check --serve --assets
maps/campus --hash 'car=2.1,-401.2,35&map=2.5d'`, headless Chrome on an M4 Max: WebGPU 59 fps
(2D and 2.5D), WebGL2 60 fps (2D, and 2.5D car up); the circle shows the car through the
block in front of it on both; no console errors. Sizes: WebGPU 7.2 MB, WebGL2 7.4 MB
brotli. Pictures: `~/aav-tests/2026-12-map-view/`.

Seen 5 Dec (Safari gets WebGPU), WebKit off screen (Safari's engine): the loader picks
WebGPU, rewrites the shaders, the Atmosphere and the whole look (grass blades too) at 60 fps
for 75 s, no shader errors but the loader's own probe; `?gl=webgpu` the same. Headless
Chrome: WebGPU at 60 fps, shaders untouched, no console errors; `--no-webgpu` still WebGL2.
Safari on screen: Ben's eyes. Pictures: `~/aav-tests/2026-12-safari-webgpu/`.
