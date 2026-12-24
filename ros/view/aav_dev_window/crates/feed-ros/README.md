# feed-ros

## Overview

ROS messages to world-view's `feed::Update`: the developer window's news, as a library,
shared with `aav_web` (the screens in the browser, step 4;
[the design](../../../../../docs/designs/2026-12-05_screens-in-the-browser.md)).
rclrs, no Bevy, no window. It was `dev_window`'s `src/ros.rs` until 5 Dec.

```text
  ROS topics (config/dev_window.yaml) ──subscribe(node, rules, which, sink)──▶ Update ──▶ the sink
                                                                        dev_window: its queue
                                                                        aav_web: the hub, the `update` frame
```

## Interface

| Item | What |
|---|---|
| `Topics::builtin()` | every name, from `../../config/dev_window.yaml` (the only place they live) |
| `subscribe(node, topics, rules, which, sink)` | every subscription on `node`; returns them (`Kept`): dropped, they go |
| `Which::All { picture }` | the developer window's: every topic, the picture into a newest-only slot |
| `Which::Wire` | `aav_web`'s: no cubes, road, picture, `/map`, costmaps or truth (R11: the `voxels`, `lidar` and `camera` frames carry what the browser needs) |
| `Rules::Own` | the developer window's QoS, as before |
| `Rules::WatchOnly { reliable_latched }` | every subscription best-effort; the latched ones reliable only on a virtual car (never 42) |

The topic table is the module docstring of `src/lib.rs`.

## Invariants

- Subscriptions only: no publisher, no client, no service, whatever the caller. The
  developer window's goal, e-stop, cancel and heartbeat stay in its own `src/ros.rs`.
  `it_only_subscribes` checks the source.
- The maths stays in the logic crates (`debug-core`, `hud-core`, `map-core`, `nav-core`,
  `world-view`): this crate only turns messages into their types.

## Verification

Needs ROS's messages (a built workspace), as the developer window's `ros` feature:

```sh
pixi run bash -c 'source install/setup.bash && cd ros/view/aav_dev_window \
  && export LIBRARY_PATH=$(ls -d $PWD/../../../install/*/lib | tr "\n" ":")$CONDA_PREFIX/lib \
  && cargo test --release -p feed-ros && cargo clippy --release -p feed-ros --all-targets -- -D warnings'
```

`aav_web`'s ROS guard test (`aav_hud/test/test_web_guard.py`) checks it makes no writer
on a watch-only domain, and every subscription there is best-effort with the real car's rules.
