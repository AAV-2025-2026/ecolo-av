# Provenance

Ported for `ecolo-av` on 2026-11-16 (TODO 185): a Rust rewrite of our own Python node and
modules (Ben's code, 5 Nov onward): `ros/drivers/aav_behaviour`,
`ros/bringup/aav_description` and `ros/safety/aav_safety` at commit `4cdecda3`. No outside
code: nothing new for `docs/acknowledgements.md` (CPython's `hypot` is ego-core's, reused;
its `sum()` is below). The Python stays, as the default.

| Part | From the Python |
|---|---|
| `crates/behaviour-core/src/machine.rs` | `aav_behaviour/behaviour.py`: `Behaviour`, `Settings`, `Stop`, `World`, `Decision`, `diagnostic`; `aav_description/stop_law.py`'s `nav2_cap`. The states, reasons and locks are enums |
| `crates/behaviour-core/src/paths.rs` | `behaviour.py`: `active_plan`, `path_left`, `along_until`, `lane_ahead`, `moving_ahead`, `Seen`, `Crossing` |
| `crates/behaviour-core/src/road.rs` | `aav_description/road_ahead.py`, the writer: `resample`, `build`, `Strip`, `StopOnLine` (the readers are ego-core's) |
| `crates/behaviour-core/src/lanes.rs` | `aav_description/lane_map.py`: `Road`, `Lane`, `LaneMap.lane_at`, `lane_offset`, `load`, `lane_line`, `with_edges` (not `roads_at` or `costmap_block`: the node doesn't use them) |
| `crates/behaviour-core/src/fence.rs` | `aav_safety/geofence.py`: `Polygon` (`contains`, `depth`) |
| `crates/behaviour-core/src/tf.rs` | new: tf2's buffer, the part the node uses (each link's history, interpolated as tf2's `TimeCache`, slerp as tf2's `Quaternion::slerp`) |
| `crates/behaviour-core/src/lib.rs` `py_sum` | CPython 3.12's `sum()` of floats (Neumaier's compensated sum, `Python/bltinmodule.c`), so the goal's distance gets Python's last bit. PSF License; the algorithm, not its code |
| `crates/behaviour-node` | `aav_behaviour/behaviour_node.py`: the same node name, topics, QoS, parameters; `params.rs` is `aav_ego`'s, cut to what this node uses |
| `gen_vectors.py` | new: the Python modules' answers, for `tests/vectors.rs` |

## Where it differs, on purpose

| | Python | Rust |
|---|---|---|
| A stop sign with no TF at its picture's stamp | `lookup_transform` waits up to 0.1 s (blocking the node), then drops it | dropped at once, with the same warning: the TF can't arrive while the callback runs anyway |
| A fence of 3+ corners under 1 m² | `Polygon` raises in the callback | logged, and no fence |
| The lane line off every road, and at its ends (22 Dec) | averaged over 3 m each side, one-sided at the ends: a goal off every road came 1.5 m short | the route kept as it is off every road; the window as wide each side, so the line starts at the car and ends at the route's end. `tests/vectors.rs` checks a port of the Python's rule against the golden numbers |

**20 Nov:** the Python (`aav_behaviour`) was removed (Ben, 16 Nov: "lets remove python were possible"; tag `save/python-behaviour`). `gen_vectors.py` went with it; `vectors.json` is a golden fixture now.

- 2026-11-29 (Ben: the stop for people): ours, new: `people.rs` (Mobileye RSS's reachable set), `StopReason::Person` (held on release as an obstacle), `MovingFor::is_sure`; the node's `people*` parameters, and with them on the 10 m moving hold for named vehicles only. Not in the Python, so not in the vectors; every vector still passes.
- 2026-12-01 (Ben: the trajectories design, D1, "Start now"): ours, new: `trajectory.rs` (the forward-backward speed profile, Autoware's jerk-free baseline as an idea); the node's `trajectory` switch (off), `max_acceleration`, `max_lateral_accel`, `track`, `cg_height`, `tyre_grip` parameters, and `/world/trajectory`. Not in the Python; no vectors.
- 2026-12-03 (Ben, 2 Dec: "lets get that working"): the `trajectory` parameter's default true, as the launches' `trajectory:=true`; `trajectory:=false` the fallback.

**13 Dec 2026 (Ben: "the final cleanup for real"):** moved from `ros/drivers/aav_behaviour_rs` to `ros/plan/aav_behaviour` (the folders by the car's parts), and renamed `aav_behaviour_rs` → `aav_behaviour` (the Rust node takes the plain name). No code changed.

**17 Dec 2026 (0.6 timing fixes):** ours, new: `paths.rs` `HoldPatience`: after `moving_patience` s of holds by something moving, only a gap on the road's first `moving_gap_ahead` m within `moving_gap_within` s holds the car (a pacing walker held it 50-110 s on `s-course-walker`); the node's four `moving_*` parameters.

**19 Dec 2026 (0.8, cross traffic):** ours, new: `paths.rs` `Nearby::across` and the node's `person_hold_across` (0.785 rad): past `person_hold_ahead`, a thing whose path comes onto the road at 45° or more across it still holds the car. `sim-check --movers`' cross traffic (an unnamed box, so a person) had not held since 15 Dec; the gap rule leaves it off.

**22 Dec 2026 (0.9, the lane layer the default):** `lanes.rs` `load_lanemap` leaves a lot's aisles out of the lanes, as the planner does (their stop lines stay); `lane_line` as in the table above. The s-course on the lane layer stopped 2.4 m short of its first gate before; it passes now. In a lot (the car on no road of the lane map, nor its plan's first 10 m: `lanes::off_every_road`) the pass-or-wait rules are the lot's, as without a lane map: it had read as out of the lane, going round, and went round a walker it should have waited for (s-course-walker hit them 2 of 3 on the lane layer, 0 of 2 on lanes.yaml). The oncoming lane on the lane layer: `LaneMap::two_way_at` (a lane with an `opposite`); `pass_stretch` had asked lanes.yaml's road list, empty with the layer, so the oncoming hold never held (`sim-check --pass-wait` long-blocked pulled out 1.2 m with a car coming, 0 of 3).
