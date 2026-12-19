# Status in pictures

One page for the supervisor and the team: what works, what has run on the real car, and
what comes next. 17 December 2026. The detail, part by part: [Status](status.md).

## The short answer

| | |
|---|---|
| **In the simulator** | the whole stack drives itself: maps, planning, the MPC, every safety lock |
| **On the real car** | people drive it, by RC, and by joystick through the Motor Pi's part of our stack and our Rust ESP32 firmware. **Our stack has not yet driven the car by itself** |
| **Next** | finish 0.6 (docs, Python off the car), then the testing ladder on the real car, rung by rung |

## The nine parts

🟢 works where it runs today · 🟡 works in the simulator, untested on the car · ⚪ designed, not built

```text
                       ┌───────────────────────── RavenSafety 🟡 ─────────────────────────┐
  sensors ─▶ RavenPerception 🟡 ─┐                                                         │
          ─▶ RavenPose 🟡 ───────┼─▶ RavenPlan 🟡 ─▶ RavenControl (ego) 🟡 ─┬─▶ RavenSpine 🟢  (the real car)
             RavenWorld 🟡 ──────┘                                          └─▶ RavenBody 🟢   (a virtual car)
                       └──────────────────────────────────────────────────────────────────┘
  RavenView 🟡 watches every part, from outside
```

| Part | Does | Status | Why that colour |
|---|---|---|---|
| [RavenPerception](arch-perception.md) | what's around the car | 🟡 | lidar, cubes, kerbs, things, the detector in the sim; the real sensors not yet together |
| [RavenPose](arch-pose.md) | where the car is | 🟡 | the EKFs and NDT in the sim; real GPS recorded (22 min, a fix every epoch), not yet in our stack on the car |
| [RavenWorld](arch-world.md) | the map | 🟡 | the campus from OpenStreetMap; the map joiner and lane layer are 0.7 designs (⚪) |
| [RavenPlan](arch-plan.md) | what to do | 🟡 | route, rules, path; replans round a parked car in 1-2 s |
| [RavenControl](arch-control.md) | how to move | 🟡 | the MPC: 30 of 30 legs on three tours |
| [RavenSafety](arch-safety.md) | the locks, never swapped | 🟡 | every lock in its tests, the sim's faults and on the bench; not yet timed on stands |
| [RavenSpine](arch-spine.md) | the hardware link | 🟢 | the Rust ESP32 drives the car since 28 Nov (people at the controls) |
| [RavenBody](arch-virtual.md) | a virtual car's body | 🟢 | the virtual car: every topic the car has, up to 4 cars |
| [RavenView](arch-view.md) | every screen | 🟡 | the web page and windows on the virtual car; the Orin's page untested |

## What it looks like

| | |
|---|---|
| ![The virtual campus](img/ravensim-campus-after.png) | ![The car's web page](img/web-orin-car.png) |
| Ravensim: the virtual campus | The car's web page (on the virtual car) |
| ![A course with a car in the way](img/course-s-in-the-way.png) | ![The trajectory line](img/dev-window-trajectory-line-live.png) |
| The s-course test, something in the way | The trajectory line: where the car will go |
| ![The street map](img/map-campus.png) | ![The dash screens in the car](img/car/dash-screens.jpg) |
| The street map, on the campus | The dash screens, in the car |

## Numbers from the simulator

| Test | Result | When |
|---|---|---|
| The MPC on three tours | 30 of 30 legs | 13 Dec |
| s-course, the MPC | 5 of 5 | 15 Dec |
| s-course with a walker | 3 of 5 | 15 Dec |
| The timing fixes | 12 of 12 runs | 17 Dec |
| Every test (`pixi run test`) | 2,374 tests, 0 failures | 12 Dec |

## What has run on the real car

| When | What |
|---|---|
| Oct-Nov | read-only audits of every computer |
| 28 Nov | the Rust ESP32 firmware drives the car (RC) |
| 30 Nov-1 Dec | the joystick through our stack on the Motor Pi, on stands; it starts at boot |
| 2-3 Dec | the RC's Eco and Sport modes |
| 4 Dec | a 22-minute RC drive, about 1.2 km, GPS recorded |
| 8 Dec | 18 measured numbers in `vehicle.yaml` |
| 16 Dec | the Lab test: the car's lidar and a USB camera on a Mac (no car computer) |

**Not yet:** our stack in charge of the car (a program driving, not a person), even on stands.

## What's next

```text
  0.6 (now) ──────▶ 0.7 ─────────────────────▶ the real car, rung by rung
  reviews, runbook,   RavenBody, the map         1 Lab ▶ 2a checklist ▶ 2b stands ▶ 3 Hall ▶ 4 Lot ▶ 5 campus
  checklist, Python   joiner, the lane layer,      🟡       ⬜            ⬜          ⬜       ⬜      ⬜
  off the car         profiling
```

| When | What | Where |
|---|---|---|
| 0.6 | design reviews ✅, the Orin's upgrade runbook ✅, the first-drive checklist ✅, Python off the car (most done), driving scores every night | `TODO.md` |
| Hardware lead | the Orin to JetPack 7.2; power; speed sensors on the driven wheels; the people for car days | [Car-computer upgrade](car-computer-upgrade.md) |
| 0.7 | [RavenBody](designs/2026-12-15_raven-body.md), [the map joiner](designs/2026-12-15_map-joiner.md), [the lane layer](designs/2026-12-15_lane-layer-plan.md); profiling | `TODO.md` |
| The ladder | 1 the Lab (tried 16 Dec) · 2a the [first-drive checklist](first-drive-checklist.md) · 2b on stands · 3 the Hall · 4 the Lot · 5 the campus | `TODO.md`, [Try the car](try-the-car.md) |
