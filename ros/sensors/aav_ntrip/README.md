# aav_ntrip

## Overview

`ntrip_client` in Rust (rclrs): **RTK corrections** from an NTRIP caster on the internet,
for an RTK GPS receiver (TODO 11; Ben, 9 Dec: "port RTK to our localization code now").
**Off by default**: `sensors.launch.py rtk:=true` starts it.

```
caster (internet) ──NTRIP──► ntrip_client ──► /sensors/gps/rtcm ──► ublox_dgnss ──► receiver
        ▲                         │  └── serial_port (optional) ──► the receiver's UART
        └── $GPGGA (where the car is) ◄── /sensors/gps/fix
```

## Can the car's GPS use it? Not for centimetres

| Receiver | Bands | Takes RTCM? | With corrections |
|---|---|---|---|
| **NEO-M9N** (on the car since 3 Dec) | one (L1) | yes, RTCM 3.3 in, for DGNSS | still about a metre: **no RTK** |
| ZED-F9R (the car's until 3 Dec; its antenna input failed) | two (L1 + L2) | yes | 1-2 cm when fixed, plus its own IMU |
| ZED-F9P | two | yes | 1-2 cm when fixed |

**For centimetres the car needs an RTK receiver again: a ZED-F9P or ZED-F9R**, with a
dual-band antenna. Which one is the hardware lead's choice. This node is ready for it.

## Which driver takes the corrections

| `gps_driver:=` | RTCM in? | How |
|---|---|---|
| `ublox_dgnss` (apt, the car) | yes | it reads `/ntrip_client/rtcm`; `sensors.launch.py` remaps that to `/sensors/gps/rtcm` |
| `ublox` (`ublox_gps` 2.3.0, the default) | **no** RTCM topic (checked in its library: no `rtcm_msgs`) | set `serial_port` to a USB-serial cable on the receiver's UART |
| `nmea` | no | — |

## The login

Never in git, a launch file, a parameter or a log. Two places, first found wins:

| Where | What |
|---|---|
| environment | `AAV_NTRIP_USER`, `AAV_NTRIP_PASSWORD` |
| file `~/.config/aav/ntrip.env` (`credentials_file`) | two lines, `user=` and `password=`; untracked; `chmod 600` |

Neither: no login. The password never prints (`Credentials`'s `Debug` hides it).

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/ntrip-core` | the request, the reply, chunked bodies, the RTCM 3 framer and CRC-24Q, GGA, backoff, the login, one session, the reconnecting client | no: `cargo test` on any laptop |
| `crates/ntrip-node` | the process, binary `ntrip_client` | yes (rclrs 0.8, `ros-env` 0.3) |

### Node `ntrip_client`

| In / out | Topic | Type |
|---|---|---|
| in | `/sensors/gps/fix` | `sensor_msgs/NavSatFix`, best effort: sent as `$GPGGA` |
| out | `/sensors/gps/rtcm` | `rtcm_msgs/Message`: one whole, checked RTCM 3 frame each |

| Parameter | Default | Means |
|---|---|---|
| `host`, `port`, `mountpoint` | `''`, 2101, `''` | the caster; both names must be set |
| `ntrip_version` | 2 | 1 for casters that only answer `ICY 200 OK` |
| `gga_interval` | 10.0 s | the car's position to the caster; 0 = never |
| `stall_timeout` | 10.0 s | nothing for this long: reconnect |
| `credentials_file` | `~/.config/aav/ntrip.env` | the login file (above) |
| `serial_port`, `serial_baud` | `''`, 38400 | also write the frames to this port |
| `frame_id` | `gps_link` | the messages' header |

`config/ntrip.yaml` holds them. Which caster to use is still open: a provincial or
commercial network, or our own base station.

## With the GPS drift fix (`ndt_gate:=wide`)

The drift fix opens `ekf_global`'s gate for NDT from 5 to 20 sigma. With an RTK fix the
GPS's sigma drops from about 1 m to about 2 cm, so:

| | Today (no RTK) | With RTK fixed |
|---|---|---|
| the filter's own sigma | 0.2 m | about 2 cm |
| NDT accepted within (20 sigma of NDT + filter) | about 0.5 m | about 0.6 m: NDT can still pull a centimetre filter by decimetres |
| the GPS accepted within (10 sigma, `odom1`) | metres | about 0.3 m: an RTK float-to-fixed jump, or an NDT map off true north, gets the GPS refused |

So RTK and the wide gate must be **scored together** (the TODO's "How the pieces fit"):
either make the NDT map from RTK drives, or let NDT lead and the GPS only check
(`pose_source:=ndt`). Nothing is changed yet: no RTK drive exists to score.

## Invariants

- Only frames whose CRC-24Q checks are passed on: noise never reaches a receiver.
- After a refusal (401, no such mountpoint) the client waits the longest (30 s), so
  the caster isn't hammered; a session that streamed resets the wait to 1 s.
- `ntrip-core` has no ROS; no `unwrap` in library code; `cargo fmt` and
  `cargo clippy -D warnings` clean. `Cargo.lock` committed; builds use `--locked`.

## Side Effects

- A TCP connection to the caster; with `serial_port`, writes to that port.
- Publishes `/sensors/gps/rtcm`. Stops cleanly on SIGINT, SIGTERM or SIGHUP.

## Verification

```sh
cd ros/sensors/aav_ntrip && cargo test --locked -p ntrip-core     # tools/test.sh
pixi run build && colcon test --packages-select aav_ntrip && colcon test-result --verbose
```

| Test | Covers |
|---|---|
| `ntrip-core` unit tests | base64 (RFC 4648), CRC-24Q's check value, RTCM 10403's example 1005, frames cut anywhere, noise, both NTRIP versions' requests and replies, chunked bodies, GGA, backoff, the login file |
| `tests/caster.rs` | a pretend caster on 127.0.0.1: a dropped stream, the reconnect, GGA uploads, backoff with nobody listening |
| `test/test_ntrip_client_node.py` | the process: frames out on `/sensors/gps/rtcm`, the login sent, a fix back as `$GPGGA`, no password in the log |

**Needs hardware:** a real caster and an RTK receiver. Not tried on either.
