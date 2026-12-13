# Provenance

Ported for `ecolo-av` on 2026-11-15 (TODO 185): a Rust rewrite of our own Python node,
`aav_voxels_py` (Ben's idea and code, 30 Oct; `ros/perception/aav_voxels_py` at commit
`5dbd51b2`, where `cubes.py` was last changed by `6ded423c`). No outside code: nothing to
add to `docs/acknowledgements.md`. The Python stays, as the default.

| Part | From the Python |
|---|---|
| `crates/voxels/src/lib.rs` | `aav_voxels_py/cubes.py`: `CubeShape`, `Ground` (now `Road`, an enum), `fit_ground`, `lowest_per_cell`, `nearest_per_cube`, `cube_centres`, `cubes` |
| `crates/voxels/src/mount.rs` | `aav_lidar/scan.py`: `rotation`, `to_base` |
| `crates/voxels/src/cloud.rs` | new: `sensor_msgs_py`'s `read_points_numpy` and `create_cloud_xyz32`, as bytes |
| `crates/voxels-node` | `aav_voxels_py/voxels_node.py`: the same name, topics, QoS, frames, status keys |
| `crates/voxels/src/tests.rs` | `aav_voxels_py/test/test_cubes.py`, the cases that need no lidar turn |
| `test/capture_python_vectors.py` | new: `cubes.py`'s answers on `aav_voxels_py/test/lot.py`'s clouds and others |

## Where it differs, on purpose

| | Python | Rust |
|---|---|---|
| The plane | `numpy.linalg.lstsq` (SVD) | the normal equations about the points' mean: the same to 1e-15 on the vectors |
| Candidates exactly on one line | lstsq's least-norm plane, then the checks | no plane: the road taken as flat |
| `vehicle.yaml` | read by the node | read by `navigation.launch.py`, passed as `lidar_xyz`, `lidar_rpy`, `body` |
| A bad cloud (no x field, too short) | an exception in the callback | a warning, every 2 s at most; the cloud is skipped |
| A bad shape (size 0, min above max) | cuts nonsense | the node refuses to start |

## Changes

- 2026-11-15: written; the Python's answers on 9 recorded clouds and one whole turn;
  `voxels_impl:=` in `navigation.launch.py`, `sim.launch.py` and `car.launch.py`.
- 2026-11-15 (TODO 176): the Rust API Guidelines pass: `#[must_use]` on pure functions, doc comments, `Debug`, and the lints that keep them; no change in behaviour.
- 2026-11-16 (TODO 119): ours, not ported: the kerbs' step finder (`steps.rs`), the node's
  `steps:=true` and `/perception/voxels/steps`. The Python has none; the cubes are unchanged.
- 2026-11-20 (TODO 189): ours: `kerbs_only` drops the steps at the foot and up the face
  of anything taller than a kerb before the memory keeps them (a walker's foot, under
  every beam, held the car for good in `sim-check --moving`). The cubes are unchanged.
- 2026-11-20 (TODO 176): `cloud.rs` reads through the shared `cloud-view` crate (`ros/bringup/aav_description/cloud-view`), the four copies of `CloudView` now one; the same points, all vectors pass.
- 2026-12-13: `patchwork.rs` (Patchwork++'s idea, TODO 215) and the node's `ground`, `patch_min_height` removed with the league's kerbs option `patchwork` (it swayed more than `kerbs:=true` on 2 Dec). Tag `save/patchwork-2026-12-13`.

**13 Dec 2026 (Ben: "the final cleanup for real"):** moved from `ros/perception/aav_voxels_rs` to `ros/perception/aav_voxels` (the folders by the car's parts), and renamed `aav_voxels_rs` → `aav_voxels` (the Rust node takes the plain name). No code changed.
- 2026-12-13 (the lidar group, docs/designs/2026-12-13_lidar-merge.md): the node's logic moved from `crates/voxels-node/src/main.rs` into the same crate's `lib.rs` (`Voxels`), its behaviour unchanged (it also hands back what it published, for the group); `main.rs` keeps only the wiring. `aav_lidar_group`'s `lidar_group` builds the node from it too, so the two answer the same (its `test_same_answers.py`, to the bit).
