# Provenance

Ported for `ecolo-av` on 2026-12-17 (TODO 2a, the last Python off the car): a Rust
rewrite of our own Python node and modules (Ben's code): `ros/perception/aav_detector_py`'s
`camera_obstacles.py`, `ground.py`, `recent.py` and `normal_label` (`boxes.py`), at the tag
`save/camera-stream-detector-py-2026-12-17`. No outside code: nothing new for
`docs/acknowledgements.md`.

| Part | From the Python |
|---|---|
| `crates/ground-core` | `ground.py` (`Lens`, `Mount`, `on_road`, `box_points`, `view_edge`, `counts`, `ROAD_USERS`, `NEVER`), `recent.py` (`Recent`), `normal_label`; `xyz32` is `sensor_msgs_py`'s `create_cloud_xyz32`. Their tests' cases, ported |
| `crates/camera-obstacles-node` | `camera_obstacles.py`: the same node name, topics and parameters. TF is `aav_ego`'s `ego-core` tree (the newest of each link), reused: the Python asked tf2 for the newest too |
| `config/camera_obstacles.yaml` | moved from `aav_detector_py`, unchanged but its first line |
| `test/test_camera_obstacles_node.py` | new: the process |
