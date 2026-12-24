# 0.9: the release candidate for car day

<p class="release-line">The AAV 2026–27 autonomy stack · 23 December 2026</p>

> **0.9 is a phase, not a tag** (Ben, 17 Nov: the numbers are "just for me to make sense of
> the phases"). It is 0.6 to 0.9 together, on Ben's fork, branch `next-09`, waiting for the
> team to review (winter break). What is true right now: [Status](status.md) and
> [Features](features.md).

<div class="pitch"><p><b>Nothing new: finished, tested, ready for the car.</b> Rust on
every computer of the car; the lane layer is the map's lanes; rclrs carries the upstream
fixes we need. The simulator's checks found three behaviour bugs that 2,196 unit tests
missed; all three are fixed. Next: the car, on stands first.</p></div>

<div class="tiles">
<div class="tile"><b>2,196</b><span>tests, 0 failures (`pixi run test`)</span></div>
<div class="tile"><b>0</b><span>Python programs on the car</span></div>
<div class="tile"><b>8</b><span>upstream rclrs fixes we build (#753 ours)</span></div>
<div class="tile"><b>0</b><span>runs of the stack on the real car since 0.5</span></div>
</div>

## What's new since 0.5

Each row's details are in [Features](features.md), under its date.

| Phase | What |
|---|---|
| **0.6** (15-17 Dec) | Python off the car: every node the car starts is Rust (ego, behaviour, the watchdogs, the muxes, the radar, the battery, the camera stream, the scripted driver, the UART bridge, the RC); the detector (RF-DETR Nano) in Rust through ONNX; MPPI removed, the one MPC the only follower; the timing fixes |
| **0.7** (17-18 Dec) | profiling (`pixi run profile`, `benchmark`, `latency`); the map joiner's steps 1-7; the lane layer in the map tiles; RavenBody's steps 0-9 |
| **0.8** (18-21 Dec) | Places as the home, RUN ALL, the Lab page and the Monitor; pass or wait behind what stands in the lane; the people stop's cross traffic; the rclrs `is_ready` fix; Rust 1.100 |
| **0.9** (21-23 Dec) | the lane layer the default (`lane_graph:=lanemap`); the ghost obstacle in Rust; kerbs baked into the tiles (`kerb-bake`); the level body's speed from the wheels, and a hard-stop verdict with its uncertainty; the ROS watcher in every Rust node, on by default (`watch:=false` turns it off; `trace:=`); the results and Health pages; rclrs from `aav/0.8-fixes`; a panic ends a program loudly (`panic = "abort"`) |

### Found and fixed on 22 Dec

The lane layer became the default, and the simulator's checks found what the unit tests
could not:

| Bug | What it did | Found by |
|---|---|---|
| The lane line was smoothed off every road | in a lot, the road ahead ended 1.5 m short of the goal: the car stopped short | `course s-course` |
| A lot read as "out of the lane" | the car went round a walker instead of waiting; the walker walked into its side | `course s-course-walker` (2 of 3) |
| The oncoming lane was never found | `pass_stretch` asked lanes.yaml's road list, empty with the layer: the car pulled out with a car coming | `sim-check --pass-wait` long-blocked (0 of 3) |

## Tested on 22-23 Dec

On Ben's MacBook (M4 Max), Ravensim, `next-09`. Each run waited for a quiet computer (load
under 6).

### The checks

| Check | Result |
|---|---|
| `pixi run test` | 23 Dec: 2,195 tests, 0 failures, 5 skipped (22 Dec's 2,214 counted a removed package's old results) |
| `ladder all --sim`, `lab-sim`, `run-all`, `showcase` | pass; showcase 9 of 9 |
| `sim-check` (the road world) | 9 of 9 |
| pass or wait (`--pass-wait`, 6 cases × 3 runs) | 22 Dec: 18 of 18; long-blocked off the lane 0.20 m at most |
| the same, 23 Dec (rclrs with #652, `panic = "abort"`) | 16 of 18; the two that failed (traffic, person), run again 5 times each: 5 of 5 and 5 of 5 (Known issues) |
| the oncoming lane, movers, people, faults, ghost | pass |
| `course s-course`, `s-course-walker`, `parked-car` (`nightly`) | 3 of 3 each |
| after the audit fixes (23 Dec, night): `pixi run test` | 2,196 tests, 0 failures, 5 skipped |
| the same: `sim-check`; `--pass-wait` (6 cases × 1 run); `--parked-car`; `--faults`; `--movers` | 10 of 10; 6 of 6, the person 0.71 m clear; pass; 28 of 28; 22 of 22. Every session's new "nothing touched": pass |
| the same: `course s-course`, `s-course-walker` (once each; a wall contact now fails a course) | passed, passed |
| `hard-stop --runs 6` | the level body +6.7 % (±2.2) at the peak: good |
| perception | every thing kept; 0.09-0.27 m off; cars named 100 %, people 1 of 2, cones 0 |
| the drone and the robot | pass |
| `rust-lint`, the docs build | clean, pass |

### Latency (medians, from the lidar's picture)

| Lidar | Cubes | Costmap | Plan | Steering | The car moves |
|---|---|---|---|---|---|
| 0.07 s | 0.11 s | 0.27 s | 0.47 s | 0.78 s | 1.32 s |

### CPU (the whole stack, share of one core)

| Run | Mean of 3 |
|---|---|
| `/clock` 1000 Hz (the default), watcher off | 130.0 % |
| `/clock` 1000 Hz, watcher on (`watch:=true`) | 132.3 % (+2.3: the watcher's cost) |
| `/clock` 100 Hz, watcher off (2 runs) | 119 % (75 % without the simulator) |

`/clock` costs about 11 points: the car has none. Compare runs only at the same load: the
same code measured 18 % higher on a busy evening.

## Audit fixes, 23 Dec

[The audit](history/audit-2026-12-23-code-and-design.md) (Ben, 23 Dec). The small,
confirmed fixes are in 0.9; the rest are in [TODO.md](../TODO.md)'s "Audit, 23 Dec".

| Fix | Audit |
|---|---|
| The behaviour planner holds when the things go silent ("things silent"), no longer reading it as "nothing there" | 1.6 (a) |
| Ego's road-ahead strip has an age: a stale one allows 0 m/s | 1.6 (b) |
| Ego's time step is never negative (a clock stepped back) | 1.12, part |
| The real car waits behind a thing standing in its lane (`go_round:=false`; Ben's pick); the sim keeps passing | 9 plan 1-2, part |
| The lattice planner: a lethal cell blocks even beside an unknown one | 9 plan 3 |
| The MPC's "reached" check resets for a new goal | 6 |
| The spine's timeout test fails if the brake comes late | 6 |
| `boards/pico2` holds the brake while idle | 9 fw 11, part |
| A lost RC on `rc via ros` holds a stop instead of letting go of the slot | 9 gate 4 |
| The web page refuses a write with no `Origin` header | 5.4, part |
| The radar driver restarts after a USB glitch | 9 pose 10 |
| `car_kit.sh` refuses to delete a folder that isn't a kit | 6 |
| `replay_commands.sh` refuses `--loop` and needs the word `replay` typed | 9 gate 9 |
| Ravensim's car outline from `vehicle.yaml` | 9 sim 4 |
| Every sim-check session fails on a contact; a wall contact fails a course | 9 sim 1 |
| The docs: the ESP32's firmware (Rust since 28 Nov), the e-stop's layers, a lost RC on Computer, `gps_guard`, the back-up line, no Python fall-backs | 4, 6, 9 pose 10 |

Reversing stays on the car (Ben, 23 Dec: "We need reverse on the car becasue it has
terrible turning").

## Run it

| To | Command |
|---|---|
| a virtual car (Ravensim, the whole stack, the web page on 8780) | `pixi run virtualcar` |
| every screen for whichever car runs | `pixi run screens` |
| the test ladder, every rung in the simulator | `pixi run ladder all --sim --headless` |
| a Lab session in the simulator, on stands | `pixi run lab-sim` |
| the nightly scores | `pixi run nightly` |
| is this laptop ready for car day? | `pixi run car-day-check` |
| the kit for the car's computers | `pixi run car-kit` |

---

## On the real car

**Nothing of 0.6 to 0.9 has run on the real car yet.** The car still runs what it ran in
0.5 ([Release 0.5](release-0.5.md#on-the-real-car)). The order for car day:
[TODO.md](../TODO.md)'s "Car day" rows, then [the ladder](car-day.md).

## Known issues

| Issue | Where it stands |
|---|---|
| The oncoming hold waits briefly beside a parked box with nothing coming | TODO 5e: a little over-careful, seen on lanes.yaml too |
| Going round a person keeps 0.68-1.08 m clear; the check asks 0.7 m | 1 fail in 8 runs (23 Dec): a thin margin, not a touch |
| Behind traffic, a stop-line wait first can leave only 5 s of standing before the car ahead drives off | 1 fail in 8 runs: the check's timing, the car stood |
| Removing lanes.yaml waits for the cameras' paint, the street maps and the tiles' stops | TODO 4b, step 11 |
| The sim's CPU numbers overstate the car's: every node wakes for each of `/clock`'s 1000 ticks a second | measured above (CPU); the car has no `/clock` |

## Before 0.9 is done

| # | What | State |
|---|---|---|
| 1 | One pull request, 0.5 to 0.9 (`next-09`; #86 closed into it, 23 Dec), reviewed and merged | ⬜ needs a teammate (winter break) |
| 2 | The car kit on the Orin and the Motor Pi, then the ladder on stands | ⬜ needs the car |
| 3 | The safety questions for the hardware lead: what each stop cuts, the brake on power loss, the e-stop input (B3, B4, Q3, Q6) | ⬜ |
| 4 | A licence (TODO, upstream 1) | ⬜ the team decides |

## Older releases

[0.5](release-0.5.md) (12 Dec) · [0.4-rc1 on the car](history/release-0.4-rc1.md) (18 Nov) ·
[0.4](history/release-0.4.md) · [0.2 and 0.3](history/release-0.2.md)
