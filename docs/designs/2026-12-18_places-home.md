# Places as the home (0.8)

**Status: Later (0.8).** [Review](2026-12-18_places-home_review.md) folded in (18 Dec). Ben, 18 Dec: "I pick the place like lab and then it has all the
needed options. or I pick the hall and that is a different set of sensible recording and
tests. Then maybe a testing track (pilon course) and finally driving around."

It grows [the Places tab](2026-12-13_places-tab.md) into the web page's home. It takes
in the Body panel from [the level body](2026-12-18_level-body.md) (its step 7).

## The idea

Pick the place first. Every place has the same five steps, each filled in for that place.

```
 Places:  [ Lab ]  [ Hall ]  [ Test track ]  [ Campus ]
             │
             ▼
 ① Map    ② Watch    ③ Test    ⑤ Process
 ─────────── ④ Record: at the top of every step ───────────
```

| Step | Means, at every place |
|---|---|
| ① Map | go round a few times to learn what is static; see the map fill in as you go |
| ② Watch | the stack runs (parked, pushed or driving a test); you see what moves against the map |
| ③ Test | the place's tests, a button each, scored |
| ④ Record | REC, MARK, STOP on every step; the last 60 s kept before REC |
| ⑤ Process | the last drive here, and the jobs that fit it; on the Orin while parked, or a laptop |

## Each place

| | Lab | Hall | Test track | Campus |
|---|---|---|---|---|
| ① Map | the room ×2-3, still passes (the car is on stands; people moved between them), BAKE (today's Lab RECORD) | the hall ×2+, LEARN (today's) | in any parking lot (Ben, 18 Dec): drive round it first to find what is in the way, then lay out the cones; ③ stays grey until it is mapped (its area is the geofence). A **Real / Virtual** switch keeps the Lot's virtual runs (Ravensim's car on the course) | an area, then the map joiner's BAKE and Approve |
| ② Watch | walk in front: an orange pill; the camera names it; a stop sign named; the IMU's noise and its lines | the body and the IMU, pushed or slow; perception on the hall's map | speed, braking and turning on one screen, with pitch and roll | sensors, body, plan, things: the short list |
| ③ Test | steering, pedals, brake (today's Lab steps); "walk in front", "stop sign at 3 m" | steering steps, speed steps, slow stops | the s-course, the walker, hard stops, sharp turns | point to point, a route |
| ④ Record | a still stretch, the room | each test, marked by itself | each run, marked by itself | the whole drive |
| ⑤ Process | IMU noise (Allan), the room's bake, perception's score | actuator lags, springs (gentle), IMU noise on still stops | springs from hard stops, the course's score, lags at speed | map chunks (joiner), springs and noise on the way |

## ① Map: see what you record

```
 Lab ─ ① Map        pass 2 of 3                      ● REC 00:48 [MARK][STOP]
┌──────────────────────────────────────────────┐
│ top down, filling in as you go               │
│   ████████░░░░   light: seen once            │
│   ██  ▓▓▓▓▓░░░   dark: seen again (static)   │
│   ██▓▓▓▓      ← gap: not seen yet            │
│   ▭ car                                      │
├──────────────────────────────────────────────┤
│ static 84 %   moved between passes: 3 (left out)
│ [END PASS]   [BAKE] once every pass is in    │
└──────────────────────────────────────────────┘
```

## ② Watch: what moves against the map

Three layouts to choose from (Ben picks).

**A. Four panels** (the same at every place; the bottom half changes by place)

```
┌───────────────────────────────┬──────────────────────────────────┐
│ TOP DOWN (the map grey)       │ FRONT CAMERA                     │
│      (●══) ← you, 2.4 m       │  ┌──────┐ person 0.91            │
│    ▭ car   ▒ stop zone        │  └──────┘ stop sign: none        │
├───────────────────────────────┼──────────────────────────────────┤
│ IMU NOISE (30 s)              │ BODY (10 s)                      │
│ gyro 1.1× ✓  accel 1.0× ✓     │ pitch ─── springs ···            │
│ ▁▁▂▁▁▁▁▅▁▁  10 Hz 0.02 g      │ roll  ───                        │
└───────────────────────────────┴──────────────────────────────────┘
```

**B. Big view, strip of graphs** (most of the screen for what the car sees)

```
┌──────────────────────────────────────────────────────────────────┐
│ TOP DOWN, with the camera's picture in a corner                  │
│      (●══) you          ┌──────┐                                  │
│    ▭ car  ▒ stop zone   │camera│                                  │
├──────────┬──────────┬──────────┬──────────────────────────────────┤
│ pitch    │ roll     │ speed    │ noise 1.1× ✓  10 Hz 0.02 g      │
└──────────┴──────────┴──────────┴──────────────────────────────────┘
```

**C. Graphs first** (for the test track: the car's motion large)

```
┌──────────────────────────────────────────────────────────────────┐
│ speed: asked ─── actual ───        braking ───                   │
│ steering: asked ─── actual ───     turning (yaw rate) ───        │
│ pitch ─── springs ···              roll ─── springs ···          │
├────────────────────────────────┬─────────────────────────────────┤
│ top down, small                │ sensors: ● lidar ● IMU ● GPS    │
└────────────────────────────────┴─────────────────────────────────┘
```

Each place picks its own (Ben, 18 Dec: "we want to see different things on each screen"):

| Place | Layout | What it is for (Ben, 18 Dec) |
|---|---|---|
| Lab | **A** | the noise, things moving round, naming them |
| Hall | **C** | steering, acceleration and braking; record the car's characteristics |
| Test track | **C**, with the model's line over each graph | the characteristics put to the test again: another bag of all the car's dynamics |
| Campus | **B**, with a controls strip | building the map, still watching the controls, recording |

## ④ Record

| Part | How |
|---|---|
| Where | on the Orin: it has the sensors (`tools/record.sh`, MCAP) |
| How the 60 s is kept | two `ros2 bag record --snapshot-mode` recorders the page starts with `--places`: the small topics (64 MB cap, about 60 s) and the lidar with the **compressed** cameras (256 MB cap, about 10 s). REC asks both for their snapshot and moves the files into the bag's `before/`. If the page restarts, the 60 s starts again (the strip says "keeping since") |
| The strip | on every step: ● REC, time, size, free disk; MARK; STOP |
| Before REC | kept in memory and saved with it (PH2, Ben, 18 Dec): 60 s of the small topics (IMU, odometry, commands, the car's state), 10 s of the raw lidar and cameras. Press REC after a good hard stop and it is in the bag |
| Tags | each recording knows its place, step and marks (`recording.yaml` beside the bag). MARK is `/system/record/mark` (`std_msgs/String`, in the contract): in the bag and in `recording.yaml` |
| Disk | REC refuses below 20 GB free; the strip shows what is left |
| STOP | SIGINT to the recorder's process group (the recorders ignore TERM) |
| Safety | recording only listens; REC and MARK send no command |

## ⑤ Process

| Part | How |
|---|---|
| Where | on the Orin **while [parked](#parked)**, `nice` 19, one job at a time; the page stops it the moment the car is no longer parked. Or a laptop, on a copied bag |
| What it offers | the jobs the recording's data allows (springs only with hard stops; noise only with still stops of 30 s+) |
| The jobs | `car-fit` (Allan, springs, lags; it reads the MCAP bag itself, in Rust), the joiner's BAKE, the room's bake, the course's score, perception's score |
| Results | beside the bag; the car's numbers are taken by the data's own checks, not a person's view ([The car is what it is](#the-car-is-what-it-is)); the map still through the joiner's Approve |
| Older drives | one list, under Tests |

**Built 19 Dec:** `car-fit` reads zstd chunks too (a mapping drive's, `ruzstd`, pure Rust), so every recording here can be processed. Later the same day the Allan job writes Betsi's
whole report (`report.json`, `imu_yahboom.yaml`, `allan.svg`), matched to her Python on the
same inputs (every number equal, [IMU noise](../imu-noise.md#the-tool-moved-to-rust)); the
Python went (tag `save/allan-python-2026-12-19`). ② Watch's walker is named now: Ravensim's
person was a post (the detector named it 0 %) floating 0.9 m up; a figure on the ground
(standing, or mid-step for a walker) is named 93 % on perception's course, and the
s-course's walker 66 % of the time it is in front (2-20 m; was 0 %).

**Built 20 Dec:** the Lab's checklist on its page (the session in order, ticks saved), IMU
STANDING STILL (10 min, then car-fit's Allan against Betsi's: same, noisier, quieter) and
STEERING STEPS (each run recorded and fitted: the lag's verdict against RUN ALL's
turn-arounds); a whole session in Ravensim with `pixi run lab-sim`
([the Lab](../car-day.md#lab-the-lab-page-on-stands)).

The joiner's BAKE stays "on a laptop only" until it has been tried on the Orin (KISS-SLAM's memory there is unknown; review M11). `car-fit` runs on the Orin while parked.

### Parked

All of these, read by the page every loop:

| Check | Value |
|---|---|
| the source | REAL (on the car), or any (a laptop's copied bag) |
| standing | the speed under 0.05 m/s for 10 s |
| no driver | nothing on `/control/cmd_vel` but zeros for 10 s; the Drive tab's GO, the Lab's pedals, the hall's moves and RUN ALL all idle |

The moment one breaks, the page sends SIGINT to the job's process group (the result is left unfinished). While a job runs, GO, the pedals, the held moves and RUN ALL refuse, saying why.

## The car is what it is

Ben, 18 Dec: "I don't want to have an opinion about how the car actually moves. Its what
it is. The real world is what it is. I just need to model it."

The real car is the truth; the simulator is the model. A person runs the tests safely;
the numbers come from the data.

```
 RUN ALL ──▶ the car runs the place's tests ──▶ each recorded, marked
                                                    │
 car-fit: springs, lags, noise, the delay, the pivots
                                                    │
 Ravensim replays the same commands with the fitted car ──▶ sim against real: the gap
                                                    │
 the checks pass ──▶ the numbers are taken (a new version of the file; the old kept)
```

| Part | How |
|---|---|
| ③ Test is **RUN ALL** | the place's test list, run by the scripted driver, one after another; a person only starts it and holds the E-STOP and the RC |
| Sim against real | each real test's commands played into Ravensim's car with the fitted numbers; the gap in speed, steering, path, pitch and roll, per test, as a score |
| The numbers are taken when | the data says they're good, not when someone likes them: each test repeated (3 runs), the fits agree with each other, the fit explains the data (its residual), and the sim with the new numbers is closer to the real runs than with the old |
| They are not taken when | a check fails: the report says which (a bump in the hall read as a spring shows as runs that disagree) and the old numbers stay |
| History | each taken set is a new version of `vehicle.yaml`'s measured block and the IMU file, with its bag, date and scores; any version can be put back ([Versions](#versions)) |
| A person | runs the tests safely (E-STOP, RC; never removed), says the area is clear, and reads the report if they want to. No opinion on how the car moves |

### RUN ALL

Straight through, on the real car too (Ben, 19 Dec: "The car may need to turn around and
stuff before it does the next step. So I guess we need to know the size of the parking lot
and make that part of the test").

| | Ravensim | The real car |
|---|---|---|
| the area | `--area 60x36` (a lot's size), or a course's | the place's map: its area is the geofence (PH3) |
| before it moves | **the plan**: every run laid out in the area | the same |
| start | RUN ALL | RUN ALL, then GO held, as today |
| between tests | drives itself to the next start (our planner, 1 m/s, inside the fence), then stands still 3 s | the same; the person with the E-STOP and the RC is there |
| each test | the scripted driver's run (`aav_scripted`), marked in the recording | the same |
| ends it | the E-STOP, the RC or joystick, a lock (geofence, sensor watchdog, stop hold: an obstacle), leaving the area | the same; nothing is taken |

```text
 the area (the lot's map)                        each run's sweep: the car's outline
 +------------------------------------------+    along its drive, and at every step
 |  1 m margin                              |    the room to stop from that speed
 |   start ●──▶ the test ... ⟶ stop room    |    (the stopping law)
 |            ◀── drive back to the next ── |
 +------------------------------------------+
```

**The plan** (`tools/run_all_plan.py`, no ROS, tested):

| A test | Then |
|---|---|
| fits at its speed | placed: its start nearest the last run's end |
| fits only slower | **shortened**: its speeds lowered step by step, never under the lowest that still measures it (steer 0.5 m/s, springs 1.5 m/s) |
| does not fit even then | **skipped**; the report says why (the room it needs, the room there is) |

The safety locks are never loosened, and the "no driver" idle rule stays.

**Built 19 Dec, in Ravensim** (`pixi run run-all`, the virtual "real" car with hidden numbers):

| Lot | Steering test | Springs' drive | Drives to a start |
|---|---|---|---|
| 60 x 36 m (the s-course's area) | fits, 1 m/s, 3 runs | fits, 2.5 m/s, 3 runs | 5 of 5 on the first try |
| 30 x 20 m | **shortened** to 0.73 m/s, 3 runs | **skipped**: needs 29 x 18 m at 1.5 m/s, the lot gives 26 x 16 | 2 of 2 on the first try |

All 20 checks passed in the 60 x 36 m lot; the steering's 5 in the 30 x 20 m one.

What the first tries taught (each is in `run_all_plan.py` now):

| Seen | So |
|---|---|
| the navigator stops within 1 m and 0.75 rad: a start 21° off took the springs' drive out of the lot | the run is checked from where the car really stands; each start keeps 6 m straight behind it to arrive along, and 1 m more room; not fitting, it is placed again (at most 3 drives) |
| the car turned less than asked (ego's limits) | each sweep is the union of the full turn and 0.7 of it, each 20° either way |
| a hidden steering lag of 0.3 s (3 times the file's) | the sensor watchdog's STUCK (0.15 rad off for 1 s) ended RUN ALL on the planner's full-lock turns between tests, as it must. A finding for the real car: a steering that slow trips STUCK too |

The scripted driver gains what the place's tests need: speed steps, hard stops, steering
steps (a held curvature), each from a test list per place.

### Sim against real

In **one process, with no ROS**: the Rust car model (`car-model`, Ravensim's own) is fed
the bag's actuator commands (`/ego/actuator_cmd`) from the recorded start. Nothing is sent
to any car. Scored over time, per test: speed, steering, pitch and roll (RMS of the gap);
the path only over 5 s windows (open-loop paths drift).

**Built 19 Dec (5b):** the steering's lag and dead time, replayed through the lag model
(`car-fit` `lag`), checked and taken (`car-fit check`, `pixi run run-all`).

**Built 19 Dec (0.8):** the brake's lag and dead time, and the body's springs (pitch and
roll: Hz, damping, gyration, delay), each through the same five checks. RUN ALL's hidden
car, three runs each (Ravensim, the IMU measured, the wheels exact):

| Number | Hidden | Found |
|---|---|---|
| steer lag, dead time (s) | 0.300, 0.060 | 0.304, 0.070 |
| brake lag, dead time (s) | 0.350, 0.050 | 0.352, 0.030 (0.05 s is on a 50 Hz step's edge: 0.04 or 0.06) |
| pitch Hz, damping, gyration (m), delay (s) | 1.40, 0.50, 0.70, 0.080 | 1.41, 0.51, 0.69, 0.074 |
| roll Hz, damping, gyration (m), delay (s) | 2.60, 0.25, 0.45, 0.030 | 2.57, 0.27, 0.45, 0.029 |

Straight through in a 60 x 36 m lot ([RUN ALL](#run-all), 19 Dec), a quicker brake hidden:

| Number | Hidden | Found | Taken |
|---|---|---|---|
| steer lag, dead time (s) | 0.120, 0.020 | 0.120, 0.030 | the same |
| brake lag, dead time (s) | 0.120, 0.000 | 0.109, 0.000 | **0.200**, 0.000: the stopping law's (the cap) |
| pitch Hz, delay (s) | 1.40, 0.080 | 1.42, 0.077 | the same |
| roll Hz, delay (s) | 2.60, 0.030 | 2.61, 0.031 | the same |

All five checks pass for each. Not fitted: the IMU's mast (8 Hz, under the averages the
push needs: held at the file's) and the pivots (the gyro can't see them; the accelerometer's
lever arm swings with the mast). The pitch needs a wheel speed better than Ravensim's
measured-wheels guess (8 spokes over 0.5 s: 0.25 s late, in 0.36 m/s steps): a question for
the wheel node's window. The whole `car-model` replay is next.

### The checks

The numbers are taken only when all pass:

| # | Check | Pass |
|---|---|---|
| 1 | repeats | 3 runs of the test |
| 2 | they agree | each number's spread (max − min) under 15 % of its mean, fitted on each run alone |
| 3 | the fit explains the data | its residual under 30 % of the signal's own spread (RMS) |
| 4 | **closer than the old**, on a held-out run | fit on runs 1-2, replay run 3: the gap with the new numbers smaller than with the old |
| 5 | **the stop check** | the new numbers never shorten the planned stop. A brake quicker than the stopping law assumes is **capped** at the law's numbers (Ben, 19 Dec: "set that to the max. It still gives us what that force is"); the measured ones are always saved and shown. A slower one is taken, the plans only more careful. The steering, the throttle and the springs don't change a stop |

**Two brake numbers** (check 5):

| Number | Is | Where |
|---|---|---|
| the stopping law's | the brake's lag and dead time the locks and every planned stop assume: the cap | `vehicle.yaml` (`MEASURED ...; measured X s, capped at the stopping law's`) |
| the measured | what the brakes did in the runs | car-fit's `brake_lag_measured:`, `versions/<stamp>/scores-brake.yaml` (`measured:`), RUN ALL's last lines on the page |

### Versions

`vehicle.yaml` stays the one place the numbers live. Taking a set:

1. copies the old blocks (`actuators:`, `body_springs:`) and the IMU file to
   `config/versions/<stamp>/`, with `scores.yaml` (the bag, the date, the checks);
2. writes the new numbers into `vehicle.yaml`, each line `MEASURED <date> (car-fit, <bag>)`;
3. the page says: **from the next launch** (the stack reads them at launch).

Putting a version back is the same, the other way. The change reaches git as any other
does: a pull request.

## The page's tabs after

| Group | Tabs |
|---|---|
| Home | **Places**: Lab, Hall, Test track, Campus, each with ① to ⑤ |
| Driving | Drive, Car |
| After | Tests (scores and every recording) |
| Inside | Nodes, ROS, Hops, Parts, Views, under one tab |

## Rules

- Watch never drives: a test drives only from ③, with today's rules (the Lab's pedal rules, GO held, E-STOP always there).
- Process never runs while the car drives.
- The car's numbers change only through the data's checks, each version kept; the maps only through the joiner's Approve.
- The safety locks don't depend on any of it.

## Steps

| Step | What | Tested by |
|---|---|---|
| 1 | this design, its review; Ben picks the Watch layouts | read |
| 2 | the record strip: REC, MARK, STOP, the 60 s before, tags, the disk floor | `web-app` tests; a record on the bench |
| 3 | ① Map live: passes, static against moved, gaps | `scene-core` tests; the Lab in Ravensim |
| 4 | ② Watch: the chosen layouts; the Body panel (the level body's topics) | `web-app` tests; walk in front in Ravensim (`aav_ghost`) |
| 5 | ⑤ Process: the jobs list, `car-fit` from the page reading the bag (MCAP, Rust); parked-only on the Orin | tests; a recorded hard stop |
| 5b | RUN ALL per place (the scripted driver's test lists), sim against real (the bag's commands into `car-model`, the gap scored), the checks and the versions | Ravensim playing the real car: a virtual car with other numbers is the "real" one, and the fit must find them |
| 6 | the regrouping: Places home, Inside | `web-app` tests |
| 7 | the Test track place (cones from the course file) | the s-course from the page |

## Open questions

| # | Question |
|---|---|
| PH1 | Which Watch layout for each place? **Decided 18 Dec:** Lab A, Hall C, Test track C, Campus B ([Watch](#②-watch-what-moves-against-the-map)) |
| PH2 | How much before REC? **Decided 18 Dec:** 60 s of the small topics, 10 s of the lidar and cameras |
| PH3 | The test track: its own place? **Decided 18 Dec:** yes, in any parking lot, mapped first |
