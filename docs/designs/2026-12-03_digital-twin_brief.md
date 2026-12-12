# One stack for every car, real or virtual (the digital twin)

* **Author:** Ben Woodhead
* **Date:** 2026-12-03
* **Status:** brainstorm, after six reviewers (design, codebase, zoom-out, comprehension, readiness, structure)

## Overview

Every car, the real one on the Orin or a virtual one on a laptop, runs the same stack in its own
ROS domain. A car is a brain (ego and the algorithms) plus **parts**: sensor drivers, fake
sensors, algorithms, and relays that bring another car's data in. Parts can be swapped. A **world
sim** on the laptop holds the campus twin and shows every car; its screens attach to one car at a
time.

**First piece (Ben's choice):** the real car on stands. Real camera, lidar and motors; position,
IMU and GPS from a twin that "drives" the campus. Walk in front of it, or hold up a stop sign, and
watch it react.

## Analysis

### What already exists (reuse)

| Need | Already there |
|---|---|
| Swap an algorithm | drop-in rule, `tracker:=`, `*_impl:=`, `pixi run pick` |
| Say where data comes from | `/system/source`, `provenance.py` |
| The campus twin | `twin_world.py`, `campus_world.py`, `map_drive.py`, map chunks |
| Fake sensors from a model car | `aav_bench`, `aav_sim_models` |
| An obstacle that isn't there | `aav_ghost` (`ghost ahead 10`) |
| A domain per run | `domains.py` `free_domain`; rclrs `InitOptions::with_domain_id` |

### The objections (all six agree on the first three)

| # | Objection | Severity |
|---|---|---|
| 1 | **The safety gate stops a mixed car, by design.** The real car moves only while every source is REAL; one SIM source latches STOP. A mixed car needs a new kind (MIXED or STANDS), and proof that the car is **on stands** that software can't fake: a stand switch or a firmware speed cap. Today the "stands" flag exists only in the sim, and the firmware has no command timeout yet. | 🔴 |
| 2 | **A relay looks like a real sensor.** A publisher that never announces itself counts as REAL. A bridged lidar would pass as real. Every relay must announce what it carries. | 🔴 |
| 3 | **The world sim must never write into the real car's domain.** It publishes `/clock`; two publishers on one topic trips the sensor gate; one process in every domain can stop every car at once. Use one-way, allow-listed relays (pose, ego state, tf out of the car). The real car keeps wall time. | 🔴 |
| 4 | **Live attach and detach is fragile.** A hot swap leaves zero or two publishers for a moment: the gate and ego's 0.3 s timeout trip. rclrs has no lifecycle nodes. Five of six say: a start-time parts file per car first; live swaps for virtual cars and screens only. | 🟡 |
| 5 | **The stands twin doesn't exist.** Ravensim's stands keep the body still. The twin must move from the real wheel speeds and the commanded steering. | 🟡 |
| 6 | **The near/far lidar merge is the riskiest part.** Two clocks, two frames, a seam, about 56 Mbit/s per car over WiFi. The zoom-out reviewer would cut it: a real-lidar crop plus ghost obstacles gives the same test. The readiness reviewer gives rules if kept (far points drawn at the real scan's time; near only if the far points are late). | 🟡 |
| 7 | **"Virtual car" already means ego** (`ros/README.md`). Needs a glossary: car, twin, brain, part. | 🟡 |
| 8 | **Domain 42 is fixed everywhere** (runbooks, `doctor`, car-screens). Keep the real car on 42; virtual cars in their own range below 150. | 🟡 |
| 9 | **Who swaps parts on the real car, from where?** The Orin's web page is read-only today. Swapping there is a security change. Every swap logged. | 🟡 |
| 10 | **Time before April.** The stack hasn't had its first recorded drive on the car yet. Time-box this. | 🟡 |

### The strongest counter-argument

Drop-in topics, launch switches and one domain per run already give about 80 % of this. A
supervisor plus a world sim across domains is a second control layer, right at the safety
boundary, for a team that will rarely run more than two or three cars.

### Three ways in (the design reviewer)

| Way | What | Safety change |
|---|---|---|
| **A. Shadow twin** | The real car runs all-real; the laptop shows its relayed pose in the campus world | none |
| **B. Virtual cars** | Several cars on the laptop, each its own domain and algorithm, one world view | none |
| **C. Stands target** | `target:=stands`: sim position allowed only with a stand switch and a firmware speed cap | new, gated on hardware |

## Goals vs. Non-Goals

* **In scope:** one domain per car; a parts file per car with live swapping (guarded on the real
  car); the world sim joining every domain and telling each car where the others are; virtual
  cars side by side; the real car on stands with a fake position and the near/far lidar merge,
  behind a hardware interlock; every screen shows the car's domain, colour and what's fake.
* **Not now:** the campus twin that learns as it drives (a mapping project of its own); WebGL on
  the Orin.

## Key Decisions & Staging for Next Steps

| # | Decision | Reviewers' answer | Ben (3 Dec) |
|---|---|---|---|
| D1 | Order | A and B first, then C | **A and B first**; the stands (C) after the hardware interlock |
| D2 | Proof of "on stands" | a stand switch or firmware speed cap | **the hardware lead's call** (open) |
| D3 | Swapping parts | start-time file; live only for virtual cars | **Revised 3 Dec, after the review: live on virtual cars only, pause and resume (no grace in the gate).** First choice was live everywhere: on the real car only while stopped with the e-stop held; every swap logged with who and from where; the safety locks never swap |
| D4 | World sim and the real car | read-only relays out | **Revised 3 Dec: joins domain 42 to watch only; nothing written into it.** First choice was join fully, so it can tell each car the space the other cars take up (as things, like `aav_ghost`: they add obstacles, never hide a real one). Guards: never `/clock`, actuator or sensor topics into a REAL domain |
| D5 | Lidar on stands | crop plus ghosts | **merge from the start**, with the readiness rules: far points drawn at the real scan's time in `lidar_link`; near only (and a WARN) if the far points are over 50 ms apart or missing; a merge health topic |
| D6 | Names | car, twin, brain, part | open |

Steps that each merge alone, each behind a switch that is off by default:

1. The domain table and the glossary.
2. The parts file per car, which makes today's launch switches (no behaviour change; a test that the same nodes start).
3. Relays that announce themselves; the world sim joins each domain as a watcher (A).
4. Virtual cars side by side (B); the world sim tells each car where the others are.
5. Live swapping: virtual cars first, then the real car under D3's guards.
6. The MIXED/STANDS source kind in the gate, with its tests (no car uses it yet).
7. The stands twin from real wheel speeds and the near/far lidar merge, behind the hardware interlock (C).
