# Provenance

Ported for `ecolo-av` on 2026-11-17: a Rust rewrite of our own Python node and modules
(Ben's code): `ros/perception/aav_detector_py`'s `stop_sign_watcher.py`, `stop_sign.py`, and
`normal_label` (`boxes.py`) and `is_optical` (`ground.py`), at commit `c0fd92db`. No
outside code: nothing new for `docs/acknowledgements.md`.

**22 Nov:** the Python node (`stop_sign_watcher.py`) was removed (Ben: "lets start removing
the python fall back after being tested enough times"; tag `save/python-fallbacks-1`).
`stop_sign.py` stays in `aav_detector_py`, so `gen_vectors.py` still runs.

| Part | From the Python |
|---|---|
| `crates/stop-sign-core` | `stop_sign.py`: `StopRule`, `StopSignWatcher` (its states as the enum `State`), `sign_distance_m`, `sign_point`, `biggest_sign`, `lidar_sign`; `normal_label`, `is_optical`; the node's `facing_forward` |
| `crates/stop-sign-node` | `stop_sign_watcher.py`: the same node name, topics, QoS and parameters; the TF buffer is `aav_behaviour`'s, reused |
| `gen_vectors.py` | new: `stop_sign.py`'s answers, for `tests/vectors.rs` |
| `test/test_stop_sign_node.py` | new: the process (both languages until 22 Nov) |

## Where it differs

With `lidar_distance` (off by default; the simulator turns it on with things named), TF
comes from `aav_behaviour`'s buffer, not tf2's: the same lookups at the picture's stamp.

**13 Dec 2026 (Ben: "the final cleanup for real"):** moved from `ros/perception/aav_stop_sign_rs` to `ros/perception/aav_stop_sign` (the folders by the car's parts), and renamed `aav_stop_sign_rs` → `aav_stop_sign` (the Rust node takes the plain name). No code changed.

**17 Dec 2026 (TODO 2a):** `aav_detector_py` was removed (tag
`save/camera-stream-detector-py-2026-12-17`). Its `stop_sign.py` moved here, to
`aav_stop_sign/stop_sign.py` (not installed: the Rust's yardstick), with `normal_label` and
`is_optical` in `aav_stop_sign/labels.py`; its tests to `test/test_stop_sign_rules.py` and
`test/test_stop_sign_vectors.py`. `vectors.json` written again: only its note changed.
