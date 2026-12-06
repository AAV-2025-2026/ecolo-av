# views-wire

## Overview

The frames on `aav_web`'s `/ws/car/<id>` WebSocket (`/ws/views` until step 4 of the screens in the browser) (the digital twin, step 8;
[the design, section 10](../../../../../docs/designs/2026-12-03_digital-twin.md#10-the-views-in-a-browser-step-8-ben-3-dec)).
One crate, so both ends agree:

```text
aav_web (the Orin, web-app's views.rs) ──Frame::to_wire──▶ /ws/car/<id> ──Frame::from_text / from_binary──▶ the views (aav_web_views, wasm)
```

## Interface

| Frame | On the wire | Rate (aav_web's) |
|---|---|---|
| `Frame::Pose(Pose)` | text `{"t":"pose","x","y","yaw","v","stamp"}`: the car in `map` (m, rad, m/s, s) | 10 Hz |
| `Frame::Plan(Plan)` | text `{"t":"plan","xy":[[x,y],...]}`: `/plan` in `map`, a point every 0.5 m (`resample`) | on change |
| `Frame::Things(Things)` | text `{"t":"things","list":[{"id","kind","x","y","l","w","yaw"}]}` in `map` | 10 Hz |
| `Frame::Others(Others)` | text `{"t":"others","list":[{"name","x","y","yaw"}]}` in `map`: the other virtual cars this car's Ravensim holds; `Other::colour` is `tools/virtual_cars.py`'s colour for car n | 10 Hz |
| `Frame::Car(Car)` | text `{"t":"car","id","own","name","domain","kind","colour","car_file","fake_parts","heard_s","relayed_from"}`: which car `/ws/car/<id>` follows, one `/api/cars` row ([screens in the browser](../../../../../docs/designs/2026-12-05_screens-in-the-browser.md), step 2) | first, then on change |
| `Frame::Maps(Maps)` | text `{"t":"maps","map","rev"}`: which map the chunks stream from (step 3) | first, then on change |
| `Frame::Parts(Parts)` | text `{"t":"parts","list":[{"slot","part","source"}]}`: the followed car's parts (step 4) | first, then on change |
| `Frame::Voxels(Vec<Voxel>)` | binary `[u8 kind=1][u32 n][n × (f32 x, f32 y, f32 z, u8 band)]`, little-endian, in `map`; band 0 still, 1 moving; **attached only** since step 4 | 5 Hz, at most 3,000 (`nearest_first`) |
| `Frame::Lidar(Lidar)` | binary `[u8 kind=2][f64 stamp][f64 x0][f64 y0][u32 n][n × (i16 dx, i16 dy, i16 z)]`: cm from the car's place (±327.67 m, `Lidar::encode`); attached only | 5 Hz, at most 20,000 (`MAX_LIDAR`) |
| `Frame::Camera(Camera)` | binary `[u8 kind=3][u8 name length][name][f64 stamp][u16 width][u16 height][JPEG]`; attached, the cameras asked for | 5 Hz a camera |
| `Frame::Update(Json)` | text `{"t":"update","u":<world-view's feed::Update>}`: the info pages' rows, as JSON (`Json` is serde_json's `Value`: no world-view here); attached only | each kind 10 Hz; logs in a batch at 2 Hz |

**From the browser** (`Ask`, text): `{"t":"attach"}`, `{"t":"detach"}`,
`{"t":"cameras","list":["front_left"]}` (names checked: `camera_name_ok`, at most 8), and
`{"t":"console"}` (the page's console, step 5: only the console's `update` lines, the logs,
states and locks; no lidar, voxels or cameras). They change only what `aav_web` subscribes to.

`Kind::attached()` says which frames only an attached socket gets.

Also `Frame::kind` (one latest frame of each kind is kept for a new client), `MAX_VOXELS`,
`PLAN_STEP`.

## Invariants

- No ROS, no Bevy, no file reads: it builds for the Orin (aarch64) and for the browser (wasm32).
- Little-endian on the wire, whatever the computer.
- A frame that doesn't read is an error, never a panic.

## Verification

```sh
cd ros/hud/aav_hud && cargo test --locked -p views-wire   # tools/test.sh runs it
```
