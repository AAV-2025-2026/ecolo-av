# world-app

## Overview

The world sim's window, `aav_world` (Bevy and egui). It draws with the developer
window's scene and panels (`world-view`) and adds every car, their labels and the CARS
window.

## Interface

| File | What it is |
|---|---|
| `src/main.rs` | the app: options, the registry, the cars and their labels, the CARS window, the scene's feed (the attached car only; every command refused) |
| `src/car_scene.rs` | the one car scene every car is drawn with, in Bevy 0.20's `bsn!` (bevy_scene): the body, four wheels, the seat, the sensor mast and a name tag, from `vehicle.yaml` (world-view `car_shape`); each car's colour and name are its overrides |
| `src/link.rs` | `News` and `Watch`: what it hears (and, for virtual cars, `send`: the other cars' bodies), with no ROS |
| `src/pretend.rs` | three pretend cars (`--pretend`) |
| `src/ros.rs` | the `ros` feature: one context per domain from its `Plan`; its docstring lists the topics |
| `examples/dq5.rs` | DQ5's measurement |
| `tests/real_car_guard.rs` | the real car's rules counted in ROS (`ros` feature, a test domain) |

## Verification

```sh
cd ros/view/aav_world && cargo test --release -p world-app    # options, pretend data
```
