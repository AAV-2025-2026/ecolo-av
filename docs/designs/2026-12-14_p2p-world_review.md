# Review: one world, many peers

* **Design:** [2026-12-14_p2p-world.md](2026-12-14_p2p-world.md)
* **Date:** 2026-12-14
* **How:** EGM-style review: two reviewers in fresh contexts (design and safety; codebase
  accuracy), plus a structure and style pass by the author
* **Verdict before the fixes:** needs revision. One blocker (behaviour), four wrong facts.
* **Verdict after the fixes:** steps 0-4 ready to build; step 5 ready once step 0 has answered
  DQ1; step 6 needs a second computer on the car's router.

## The short version

| | |
|---|---|
| What holds | Bodies only on a shared domain; one owner per body; the car's own link pulls bodies in; the stop zone already adds every source's points, so "only adds" holds there |
| What broke | Merging virtual things into behaviour's one tracker; replay claims; the world domain's number; `open_context` "as is" |
| Biggest change | Behaviour gets a **second, separate** tracker for virtual things and takes the stricter answer |

## 🔴 Blockers and wrong facts

| # | Finding | From | Fix in the design |
|---|---|---|---|
| R1 | Behaviour keeps state per thing id (`MovingFor`, a 1.5 s settle). A union with virtual things could reset a real person's history and delay a real hold. A one-frame test wouldn't catch it | design | §6: a separate tracker; the stricter of the two; G5 tested on **sequences** ("every real stop starts no later") |
| R2 | `/system/run_info` doesn't exist: `aav_run_info` publishes `/system/algorithms` | codebase | §6 and step 5 use `/system/algorithms` |
| R3 | Replay runs no Ravensim, and no behaviour without `nav:=true` | codebase | §8: `replay.launch.py virtual_things:=`, `nav:=true`; `sim_bodies` out of replay |
| R4 | Domain 90 is inside the colcon tests' 1-100 (`aav_ros_domain.py`, `domain_coordinator`); "tests 150-230" was only `free_domain` | codebase | **101**; DQ2 rewritten; participant limit noted |
| R5 | `open_context` can't be reused as is: `guard::plan()` knows only 42 and 61-80; it can't set static peers; `ros.sh --local` unsets `ROS_STATIC_PEERS` | codebase | §4, §9, step 0: a world kind in `plan()`, `Plan.peers` set per context from the car file |

## 🟡 Major

| # | Finding | Fix in the design |
|---|---|---|
| M1 | More MPC circles is not the same as "only adds"; 64 circles slow the solve | cap 8 virtual circles; say plainly the stop zone is what guarantees G5 |
| M2 | No costmap layer: the planner drives at a standing virtual cone; behaviour ignores still things | `virtual_layer`, as `ghost_layer` |
| M3 | "On only while standing" misses late peers, a link coming back, `start_after` | every new body admitted only beyond stopping distance + 2 m, or while standing (DQ6, §6) |
| M4 | Scan stamps and frames unsaid; a stale EKF pose would place bodies wrongly | scan in `base_link`, stamped with the car's now; EKF over 0.5 s old: no scan, so the stop zone stops |
| M5 | Sim-to-wall offset fixed at the first truth drifts when the sim slows | worked out on every truth message |
| M6 | The clock check only caught a clock running ahead | a round trip carried in `PeerInfo` (ping fields); the Orin serves time on the car's router |
| M7 | Cyclone without multicast limits participants per computer | step 0 counts them; `MaxAutoParticipantIndex` |
| M8 | Behaviour's `things` is a switch fixed on `/world/things`; a stale list falls back, it doesn't hold | "silent means WAIT" marked as new, on the second tracker only |
| M9 | The ghost reaches the stop zone through `vehicle.py` `nav2_tuned` and `nav2.yaml`, not `navigation.launch.py` alone | step 5 lists them; a launch test that the sources are today's with the switch off |
| M10 | Cameras draw a placed model where it was put, so they step at 10 Hz | §3 says so; smoother cameras are a Future Improvement |
| M11 | `/vehicle/sim/contacts` isn't built (physics step 1b) | §3 marks it |
| M12 | `domain:` isn't a key `interfaces.yaml` knows | step 1 teaches the header, the generator and `check_graph.py` |
| M13 | Registering `aav_peer`: `package.xml`, `CMakeLists.txt`, Cargo files, `tools/test.sh`, codemap, `ros/sim/README.md`; the "stand-ins stay local" rule | step 1 and step 4 rows; `crowd --world` a named exception |

## 🟢 Nits

| # | Finding | Fix |
|---|---|---|
| N1 | Adding a stop zone source is a config change to a lock's inputs | said plainly (§6, NFRs) |
| N2 | Peer names are self-declared | a body's id must start with its peer; allow-list a filter, not security |
| N3 | On/off can't be replayed from a service call | on `/system/virtual_things`, latched, recorded |
| N4 | Too few scan points on a far person | 0.25° steps: 3 points at 30 m |
| N5 | Virtual list's frame | `odom`, ids from 1,000,000 |
| N6 | Course paths are in the course's own frame | fixed |
| N7 | `models/post` already stands in for a person | reused; no new model |
| N8 | `virtual_goal.py --others` counts `entity_poses`, not the world sim | kept unchanged |

## Confirmed by the codebase reviewer

`others.rs` (spawn once, place at 10 Hz, zero twist); `spawn_entity`, `set_entity_state`,
`delete_entity`; Ravensim's `/clock` starts at 0; `virtual_cars.py` already sets
`real_time_factor:=1.0` and `camera_lockstep:=false`; `/world` is an allowed area; the mpc's
`barriers.things_topic`, `things_max` and the ghost's `barriers.topic`; `vehicle.yaml`'s `body`
and three camera links; the stop zone adds every source's points (`stop-zone` `lib.rs`).

## Left open, on purpose

| Item | Why |
|---|---|
| DQ1 (Cyclone static peers or Zenoh) | measured in step 0 |
| DQ3 (the allow-list) and DQ6 (on only standing) | recommended; Ben may pick otherwise |
| DQ8 (drones) | waits for a team that asks |

EGM's one re-audit has not been used: a further change gets a fresh review.
