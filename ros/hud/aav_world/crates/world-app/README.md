# world-app

## Overview

The world sim's window, `aav_world` (Bevy and egui). It draws with the developer
window's scene and panels (`world-view`) and adds every car, their labels and the CARS
window.

## Interface

| File | What it is |
|---|---|
| `src/main.rs` | the app: options, the registry, the cars and their labels, the CARS window, the scene's feed (the attached car only; every command refused) |
| `src/link.rs` | `News` and `Watch`: what it hears, with no ROS |
| `src/pretend.rs` | three pretend cars (`--pretend`) |
| `src/ros.rs` | the `ros` feature: one context per domain from its `Plan`; its docstring lists the topics |
| `examples/dq5.rs` | DQ5's measurement |
| `tests/real_car_guard.rs` | the real car's rules counted in ROS (`ros` feature, a test domain) |

## Verification

```sh
cd ros/hud/aav_world && cargo test --release -p world-app    # options, pretend data
```
