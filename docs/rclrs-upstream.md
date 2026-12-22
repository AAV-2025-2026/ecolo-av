# rclrs: the upstream issues and us

Which open issues in ros2-rust (rclrs) touch our Rust nodes, checked on 21 Dec against
the rclrs we build: 0.8.0 plus our wait fix (rev `97588cf`, see
[Languages](languages.md#rclrs-from-bens-fork)).

**Ben posts upstream himself.** Nothing here was posted. The tests and fixes are
branches on Ben's fork, `zander1976/ros2_rust`.

## The answer in one table

| Issue | What goes wrong | Hits us? | Where in our code | Test | Fix |
|---|---|---|---|---|---|
| (not filed yet) `is_ready` | after every wake-up, **every** entity in a wait set runs, ready or not | **Now** (every node) | every Rust node: each wake tries a take on each subscription, service and client | fork `test/wait-set-ready` | fork `fix/wait-set-ready-0.8` (on our rev), `fix/wait-set-ready` (on upstream main) |
| [#720](https://github.com/ros2-rust/ros2_rust/issues/720) | dropping a handle removes its entity | **Now** (mild) | 25 read-only parameters in 11 files vanish from `ros2 param` after start-up; the values are right | `tools/tests/test_rclrs_handles.py` | ours: keep the handles (to do) |
| [#627](https://github.com/ros2-rust/ros2_rust/issues/627) | each `spin()` starts a thread | **Now**, harmless | `aav_web` (5 loops of 100 ms), `arm_when_open` (20 ms), `drive_to_point`'s client | none | not needed |
| [#725](https://github.com/ros2-rust/ros2_rust/issues/725) | `keep_last(N)` ignored when a node's callback is slow | Could | node-scoped subscriptions with real work (below) | fork `test/issue-725` | none upstream ([#727](https://github.com/ros2-rust/ros2_rust/pull/727) closed) |
| [#613](https://github.com/ros2-rust/ros2_rust/issues/613) | a panic in a Worker's callback: that Worker goes deaf, the process lives | Could (**serious**) | the safety locks run on Workers | fork `test/issue-613` | upstream [#660](https://github.com/ros2-rust/ros2_rust/pull/660) (open); ours: below |
| [#724](https://github.com/ros2-rust/ros2_rust/issues/724) / [#726](https://github.com/ros2-rust/ros2_rust/pull/726) | one wait set's error isn't reported; `spin_once` waits on idle Workers | Could | nodes with Workers and node-scoped entities (navigator, costmap, planner...) | in #726 | upstream #726 (open) |
| [#601](https://github.com/ros2-rust/ros2_rust/issues/601) | a node disappears, its process lives | Could | through #613, #724, or #741 (fixed in our fork) | — | — |
| [#664](https://github.com/ros2-rust/ros2_rust/issues/664) | reading a small message array in a dynamic message panics | Not now | `parts_keeper` subscribes dynamically but never reads a field | — | upstream [#732](https://github.com/ros2-rust/ros2_rust/pull/732) (open) |
| [#659](https://github.com/ros2-rust/ros2_rust/issues/659) | primitive sequences laid out wrong | No | Lyrical only: Jazzy's `primitives_sequence.h` has no buffer fields (checked) | — | partly in upstream main (#714) |
| [#666](https://github.com/ros2-rust/ros2_rust/issues/666) | 100 % CPU with tokio futures in rclrs callbacks | No | only `aav_web` has tokio; its rclrs spins on plain threads, callbacks are plain | — | — |
| [#750](https://github.com/ros2-rust/ros2_rust/issues/750) | `Logger::set_level` while spinning can crash | No | we never call it; 0.8 has no logger service | — | — |

## Hits us now

### `is_ready` checks the wrong pointer

`rcl_wait` sets every entity that is **not** ready to null. rclrs 0.8 checks the address
of the slot (never null) instead of what is in it (`rclrs/src/wait_set/waitable.rs`). So:

| After each wake-up | Cost |
|---|---|
| each subscription, service, client tries a take | one failed take each, then thrown away |
| each timer asks rcl again if it's ready | small |
| a Worker's activity listeners run | every time |

Nothing breaks, but the work after a wake grows with the **number of entities**, not
the number that are ready. A node with 40 subscriptions (the developer window's feed)
tries 40 takes for each message on any of them.

- **Test:** two guard conditions, one triggered: two run, not one. Fails on our rev
  and on upstream main.
- **Fix:** read the slot (`*wait_set.subscriptions.add(index)`). All 124 rclrs tests pass
  on our rev, all 138 on upstream main (Jazzy, Cyclone, macOS).

### Parameters dropped after reading (#720)

`node.declare_parameter(..).read_only()?.get()` reads the value, then drops the handle,
which undeclares the parameter. The node runs with the right value; `ros2 param get`
and `ros2 param list` no longer see it.

| Files | Parameters |
|---|---|
| `aav_stop_zone` (`stop-zone-node/src/main.rs`), `aav_pose_check`, `aav_costmap`'s map server | 4 |
| `aav_parts` (`parts_keeper`, `car_announcer`), `aav_run_info` | 7 |
| the simulator's `aav_spine_sim`, `aav_peer` | 14 |

No subscription, service or timer is dropped. `test_rclrs_handles.py` fails on any
new one, and on a file whose count went down (lower it).

## Could hit us

### #725: a slow node-scoped callback

A node's subscription takes **every** message as it arrives and queues its callback:
with `keep_last(1)` and a slow callback, all messages run, each older than the last.
A **Worker's** subscription takes just before its callback, so it gets the newest.

| Test (fork `test/issue-725`) | Result |
|---|---|
| node-scoped, 50 messages 2 ms apart, 20 ms callback | all 50, in order (3 runs of 3): fails |
| the same on a Worker | a few, ending with the last: passes |

Our heavy nodes (detector, lane finders, lidar, voxels, NDT, AMCL, planner, MPC) use
Workers. Node-scoped ones that do real work: the HUD's camera picture
(`hud-app/src/ros.rs`, `keep_last(1)`), the radar clusters (`clusters-node`), the
lidar group's radar. **Rule:** put a callback that can be slower than its topic on a
Worker.

### #613: a panic in a Worker

A Worker's wait set runs on its own thread. A panic ends that thread; rclrs logs
`WaitSetRunner unexpectedly dropped` and spins on without it. The process stays up,
so launch does not restart it. The watchdog, stop zone, self test, output mux and ego
all run on Workers.

- **Test (fork `test/issue-613`):** a Worker's timer panics: the spin runs to its 2 s
  timeout and reports only that timeout.
- **Ours, to decide:** `panic = "abort"` in the release profiles, so a panic ends the
  process and is seen.

## The fork's branches

| Branch | Base | Holds |
|---|---|---|
| `test/wait-set-ready` | `rclrs-0.8.0-wait-retry` | the failing test |
| `fix/wait-set-ready-0.8` | `rclrs-0.8.0-wait-retry` | the test and the fix (`7bd1826`) |
| `fix/wait-set-ready` | upstream `main` | the same two commits, for a pull request |
| `test/issue-725` | `rclrs-0.8.0-wait-retry` | #725's test, and the Worker one beside it |
| `test/issue-613` | `rclrs-0.8.0-wait-retry` | #613's test |

To run one: `cd ~/Code/rclrs-test-env && pixi run bash -c 'cd <worktree>/rclrs &&
cargo test --lib <name>'`, with `CARGO_TARGET_DIR`, a `ROS_DOMAIN_ID` of your own and
`DYLD_FALLBACK_LIBRARY_PATH=$CONDA_PREFIX/lib` (`run-tests.sh` there).

## For Ben to decide

1. **Build the `is_ready` fix?** It means moving every `[patch.crates-io]` rev from
   `97588cf` to `7bd1826` (57 `Cargo.toml`s, their locks; `test_rclrs_patch.py` checks
   they agree). Not done.
2. **Post it upstream?** No issue exists for it yet; the fix branch's commit message
   says what to say.
3. **`panic = "abort"`** for our nodes (#613)?
4. **Keep the 25 parameter handles** (#720)? Small, but touches 11 files.
