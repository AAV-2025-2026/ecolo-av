# aav_battery_victron

`battery_monitor`, in Rust (rclrs): reads the battery monitor's Victron VE.Direct serial
text and publishes it as a `sensor_msgs/BatteryState`, plus a heartbeat. Ported on
17 Dec 2026 from the 2024-25 team's Python (`Carleton-AAV-Capstone/Battery-Monitor-ROS`),
with its node names, parameters, topics and fields: see [PROVENANCE.md](./PROVENANCE.md).
The Python is in git at the tag `save/battery-victron-py-2026-12-17`.

`aav_sensors`' `sensors.launch.py battery:=true` starts it. In bench mode,
`aav_bench`'s `mock_battery` stands in.

## Overview

```
Victron monitor ─VE.Direct serial─> vedirect::Parser ─> Reading ─> /vehicle/battery
                                                               └─> /vehicle/battery/heartbeat
```

VE.Direct sends text lines, `KEY \t VALUE \r \n`, in blocks that end with a
`Checksum` line. A block whose bytes don't sum to 0 (mod 256) is dropped.

| Crate | What | ROS? |
|---|---|---|
| `crates/vedirect` | the parser, the checksum, the newest block, the reading in SI units | no |
| `crates/battery-node` | the ROS process: reads the port, publishes each reading | yes |

## Interface

### Executable: `battery_monitor`

It runs two nodes in one process, as the Python did.

| Node | Publishes | Type |
|---|---|---|
| `battery_state_publisher` | `/vehicle/battery` | `sensor_msgs/BatteryState`, frame `base_link` |
| `heartbeat_publisher` | `/vehicle/battery/heartbeat` | `std_msgs/String`: "Current Time: ..." (local `ctime`) |

Both publish once per good block that brings `V`, `I`, `SOC` or `VS`, once all four are
known. A history block (H1, H2...) publishes nothing. QoS: the default (reliable, depth 10).

| Parameter (on `battery_state_publisher`) | Default | Means |
|---|---|---|
| `port` | `/dev/aav/battery` | the udev name (`tools/udev/99-aav.rules`) |
| `baud` | 19200 | VE.Direct's speed; 0 leaves it alone (a pseudo-terminal in a test) |

### What goes in `BatteryState`

| Field | From | Unit |
|---|---|---|
| `voltage` | `V` / 1000 | V (VE.Direct sends mV) |
| `current` | `I` / 1000 | A (VE.Direct sends mA) |
| `percentage` | `SOC` / 1000 | 0 to 1 (VE.Direct sends tenths of a percent) |
| `cell_voltage` | [`V`, `VS`] / 1000 | [pack, 12 V regulator], V |
| `location`, `serial_number` | fixed | `Battery Pack`, `BW12500` |
| the rest | NaN, or UNKNOWN | |

## Invariants

- Only blocks with a good checksum update the data.
- Nothing is published until `V`, `I`, `SOC` and `VS` are all known.
- SI units out: volts, amps, a 0 to 1 share.

## Side Effects

- Opens the serial port and reads it until Ctrl-C; exits with an error if the port goes.
- Publishes the two topics above. Logs a warning for a bad block (once a second at most).

## Verification

```sh
(cd ros/sensors/aav_battery_victron && cargo test -p vedirect)   # also in tools/test.sh
colcon build --packages-select aav_battery_victron
colcon test --packages-select aav_battery_victron                 # + the process on a pty
```

Untested on the car.

## Known gaps

- `serial_number` is fixed at `BW12500`.
- VE.Direct's hex messages (lines starting `:`) are not read, as before.
