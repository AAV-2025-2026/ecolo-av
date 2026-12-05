# views-wire

## Overview

The frames on `aav_web`'s `/ws/views` WebSocket (the digital twin, step 8;
[the design, section 10](../../../../../docs/designs/2026-12-03_digital-twin.md#10-the-views-in-a-browser-step-8-ben-3-dec)).
One crate, so both ends agree:

```text
aav_web (the Orin, web-app's views.rs) ──Frame::to_wire──▶ /ws/views ──Frame::from_text / from_binary──▶ the views (aav_web_views, wasm)
```

## Interface

| Frame | On the wire | Rate (aav_web's) |
|---|---|---|
| `Frame::Pose(Pose)` | text `{"t":"pose","x","y","yaw","v","stamp"}`: the car in `map` (m, rad, m/s, s) | 10 Hz |
| `Frame::Plan(Plan)` | text `{"t":"plan","xy":[[x,y],...]}`: `/plan` in `map`, a point every 0.5 m (`resample`) | on change |
| `Frame::Things(Things)` | text `{"t":"things","list":[{"id","kind","x","y","l","w","yaw"}]}` in `map` | 10 Hz |
| `Frame::Others(Others)` | text `{"t":"others","list":[{"name","x","y","yaw"}]}` in `map`: the other virtual cars this car's Ravensim holds; `Other::colour` is `tools/virtual_cars.py`'s colour for car n | 10 Hz |
| `Frame::Car(Car)` | text `{"t":"car","id","own","name","domain","kind","colour","car_file","fake_parts","heard_s","relayed_from"}`: which car `/ws/car/<id>` follows, one `/api/cars` row ([screens in the browser](../../../../../docs/designs/2026-12-05_screens-in-the-browser.md), step 2) | first, then on change |
| `Frame::Voxels(Vec<Voxel>)` | binary `[u8 kind=1][u32 n][n × (f32 x, f32 y, f32 z, u8 band)]`, little-endian, in `map`; band 0 still, 1 moving | 5 Hz, at most 3,000 (`nearest_first`) |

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
