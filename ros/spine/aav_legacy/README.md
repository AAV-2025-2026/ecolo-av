# aav_legacy

## Overview

`legacy_uart_bridge` in Rust (rclrs): the **default** since 17 Nov, in place of
`aav_legacy_py`'s Python one. Ben, 17 Nov: "Rust tomorrow ... I don't think we want to do
this again later". The same node name, topics, QoS, parameters and frames.
`legacy_impl:=python` falls back until a car day proves it.

```
/control/car/actuator_cmd ─┐
/control/car/heartbeat ────┼─> legacy_uart_bridge ──frames (v1-v4)──> ESP32 (UART)
/safety/estop ─────────────┤          │  │
/vehicle/odom (pi, or v4) ─┘          │  ▲
                                      │  └── uplink frames (uplink: true)
            /vehicle/status, /vehicle/rc, /vehicle/steering, ... <─┘
            /safety/legacy_uart_bridge/lock, /control/car/link_frame, /system/source
```

**One source of truth for the bytes**: every frame is packed and decoded by the
firmware's own crate, `firmware/spine/crates/legacy-link`, the code the Rust ESP32 runs.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/legacy-bridge` | the logic: the mapping, the relay (counter, stale stop, e-stop, the steering calibration's rules, the lock), the `pi` speed loop and after it the adaptive brake (`firmware/spine/crates/adaptive-brake`, TODO 258; why here: `aav_legacy_py`'s README), the uplink reader, the link report | no: `cargo test` on any laptop |
| `crates/legacy-node` | the nodes: binary `legacy_uart_bridge`, and `encoder_udp` (`src/bin`); the serial port (`serialport`, no libudev) or `socket://host:port` (Ravensim's `sim_esp32`) | yes (rclrs 0.8, `ros-env` 0.3) |

colcon builds it through `CMakeLists.txt` (`cargo build --release --locked`), installed as
`lib/aav_legacy/legacy_uart_bridge`. `aav_legacy_py`'s `legacy.launch.py` starts it with
`config/legacy.yaml`; `ravensim.launch.py esp32:=true` too.

### Node `legacy_uart_bridge`

The same as the Python's (`aav_legacy_py`'s README): every topic, QoS, parameter and default.

### Node `encoder_udp` (since 17 Dec; the Python went then)

The 2025-26 wheel encoder (a Pico 2 with a W5500) on UDP, as `/vehicle/odom`. Run it on
the Motor Pi: the encoder sends only there. `legacy.launch.py encoder:=true` starts it.

| Receives | Publishes |
|---|---|
| UDP on `port`: a big-endian `i32` spoke count a packet, about every 0.1 s | `/vehicle/odom` (nav_msgs/Odometry, 10 Hz, reliable, depth 10): forward speed only, `odom` → `base_link` |

| Parameter (`config/legacy.yaml`) | Default |
|---|---|
| `port`, `bind_address` | 10111, 0.0.0.0 |
| `wheel_diameter`, `counts_per_rev` | from `vehicle.yaml` (launch) |
| `window_s`, `timeout_s` | 0.5, 0.3: the speed averaged over the window; nothing published after `timeout_s` of silence, rather than 0 m/s |
| `speed_variance` | 0.05; standing still the twist is nearly certain (1e-6, TODO 191) |

Never run it where the `spine` part runs: two `/vehicle/odom` publishers stop the output mux.

### `legacy-bridge`

| Module | Holds | From |
|---|---|---|
| `mapping` | `Mapping`, `to_legacy`, `from_pedals`, `stop_command`, `clamp1` | `legacy_protocol.py` |
| `relay` | `Relay` (each tick's frame), `FrameVersion`, `CalWhere`, `CalMode`, `CalRefusal`, `programs_locked` | `uart_relay.py` |
| `speed` | `SpeedControl`, `SpeedConfig`, `Pedals`, `Stance` (on the ground, or on stands: the free wheels' model) | `speed_control.py` |
| `uplink` | `UplinkParser`, `UplinkReader`, `status`, `rc`, `raw`, `calibration_line`, `Health` | `legacy_protocol.py`, `uplink_reader.py` |
| `link` | `LinkReport`, `frame_fields` | `link_report.py` |
| `encoder` | `encoder_counts`, `metres_per_count`, `EncoderSpeed`, `twist_covariance` (checked with `firmware/udp/wheel_encoder_vectors.txt`) | `legacy_protocol.py`, `encoder_udp.py` (removed 17 Dec) |

## Invariants

- **The same answers as the Python, exactly**: `tests/vectors.rs` reads `vectors.json`,
  which `gen_vectors.py` writes by running the Python modules: every frame byte for byte
  (versions 1, 2, 3, 4; open and pi; forward and backwards; the calibration on stands; version 4's wheel speed fresh, stale and never heard), every pedal (the pi loop on
  the ground and on stands), every uplink
  field, every word of the calibration line. Change one, change both, then
  `pixi run python ros/spine/aav_legacy/gen_vectors.py`.
- The bridge only relays the Orin's counter, never makes one up.
- A stale command or an e-stop sends brake frames; on exit, five stop frames.
- Same node name and topics: nothing downstream can tell which runs. Only one runs.
- `legacy-bridge` has no ROS. Rust API Guidelines: enums, `Result`, no `unwrap` in
  library code; `cargo fmt` and `cargo clippy -D warnings` clean. `Cargo.lock` committed.

## Side Effects

- Writes and reads the serial port; drives the real car's throttle, brake and steering.

## Verification

```sh
cd ros/spine/aav_legacy && cargo test -p legacy-bridge   # tools/test.sh runs it
```

`encoder_udp`'s process: `test/test_encoder_udp_node.py` (`colcon test`). The bridge's
process: `aav_legacy_py`'s chain tests run each test with both bridges
(`test_heartbeat_chain.py` with the Rust muxes too, `test_uplink_chain.py` with the Rust
`rc_driver`, `test_no_timeout_lock.py`, `test_steering_calibration_chain.py`, `test_wheel_speed_chain.py`).
