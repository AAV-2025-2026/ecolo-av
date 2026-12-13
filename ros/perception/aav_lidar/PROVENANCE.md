# Provenance

Ported for `ecolo-av` on 2026-11-17 (TODO 185): a Rust rewrite of our own Python node,
`aav_lidar` (`ros/perception/aav_lidar` at commit `3e1aa38e`). No outside code: nothing to
add to `docs/acknowledgements.md`.

| Part | From the Python |
|---|---|
| `crates/lidar-scan/src/lib.rs` | `aav_lidar/scan.py`: `ScanShape`, `body_box`, `flatten`, `SELF_MARGIN`, `FRONT_MARGIN` (`rotation` and `to_base` are `aav_voxels`'s `Mount`, reused) |
| `crates/lidar-scan/src/ground.rs` | `aav_lidar/ground.py`: `ground_hit`, `worst_ground_height`, `max_safe_roll`, `VLP16_ELEVATIONS` |
| `crates/lidar-scan/src/tests.rs` | `test/test_scan.py`, `test/test_ground.py` |
| `crates/lidar-scan-node` | `aav_lidar/lidar_scan.py`: the same name, topics, QoS, frame and parameters |
| `gen_vectors.py`, `tests/vectors.rs` | new: `scan.py`'s ranges on 7 clouds |
| `test/test_lidar_scan_node.py` | new, after `aav_voxels`' node test |

## Where it differs, on purpose

| | Python | Rust |
|---|---|---|
| `vehicle.yaml` | read by the node | read by `navigation.launch.py`, passed as `lidar_xyz`, `lidar_rpy`, `body` |
| A bad cloud (no x field, too short) | an exception in the callback | a warning, every 2 s at most; the cloud is skipped |
| A bad shape (an increment of 0) | a division by zero | the node refuses to start |

## Changes

- 2026-11-17: written; `scan.py`'s ranges the same float32 on 7 clouds; `lidar_impl:=` in
  `navigation.launch.py`, `sim.launch.py` and `car.launch.py`.
- 2026-11-22: the Python node (`aav_lidar/lidar_scan.py`) removed (Ben: "lets start removing
  the python fall back after being tested enough times"; tag `save/python-fallbacks-1`).
  `scan.py` and `ground.py` stay in `aav_lidar`, so `gen_vectors.py` still runs.

**13 Dec 2026 (Ben: "the final cleanup for real"):** moved to `ros/perception/aav_lidar` (the folders by the car's parts) and merged with the Python `aav_lidar` into one package, `aav_lidar` (it was `aav_lidar_rs`); the Python modules, launch file and config came along unchanged.
- 2026-12-13 (the lidar group, docs/designs/2026-12-13_lidar-merge.md): the node's logic moved from `crates/lidar-scan-node/src/main.rs` into the same crate's `lib.rs` (`LidarScan`), its behaviour unchanged (it also hands back what it published, for the group); `main.rs` keeps only the wiring. `aav_lidar_group`'s `lidar_group` builds the node from it too, so the two answer the same (its `test_same_answers.py`, to the bit).
