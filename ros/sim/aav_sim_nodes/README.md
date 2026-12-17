# aav_sim_nodes

Ravensim's car and sensor nodes in Rust (rclrs): one process each, as each sensor on the
car has its own driver. Drop-ins for the Python nodes of `aav_sim_models` and
`aav_bench` (0.6, 17 Dec): the same node names, parameters, topics, QoS, timing and
noise, so nothing upstream can tell. `docs/interfaces.yaml` is the contract.

`aav_sim_models` keeps the worlds, the models and `ravensim.launch.py`, which starts
these nodes.

## Overview

| Crate | What | ROS? |
|---|---|---|
| `crates/sim-parts` | the rules: faults on purpose, the radar, GPS and IMU readings, the sources, the battery | no |
| `crates/sim-node` | one binary per node (`src/bin/`), and what they share (`src/lib.rs`) | yes |

| Node | Was (Python) | Since |
|---|---|---|
| `mock_battery` | `aav_bench` `sensors.py` | 17 Dec |

## Interface

### `mock_battery`

The bench's battery; Ravensim borrows it (`sim.launch.py esp32:=true`, `source: sim`).

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Publishes | `/vehicle/battery` | `sensor_msgs/BatteryState` | 1 Hz on the node's clock, `base_link`; the voltage drains from full to empty over `hours`; DISCHARGING |
| Publishes | `/system/source` | `aav_interfaces/DataSource` | latched, once: battery is BENCH (SIM with `source: sim`) |

Parameters: `full_voltage` (50.9 V), `empty_voltage` (46.0 V), `hours` (2.0): the
numbers are `aav_bench`'s `config/bench.yaml`; `source` (bench or sim; never real).

## Invariants

- A stand-in never says REAL on `/system/source`.
- `sim-parts` has no ROS; `cargo fmt` and `cargo clippy -D warnings` clean.
- Each node is its own process.

## Side Effects

- Publishes the topics above; reads nothing from disk except the IMU's sensor model file.

## Verification

```sh
(cd ros/sim/aav_sim_nodes && cargo test -p sim-parts)    # also in tools/test.sh
colcon build --packages-select aav_sim_nodes
colcon test --packages-select aav_sim_nodes              # + each process, on its own domain
```
