# The Places tab: test the car where it stands

* **Author:** Ben Woodhead
* **Date:** 2026-12-13
* **Status:** Proposed (Ben's answers of 13 Dec are in; the open questions are at the end)

## What this is

A new **Places** tab on the Orin's web page (`aav_hud`'s `web-app`), beside **Tests**.
Each place is a page of buttons that walks the team through one kind of test, in order,
on the real car. Nobody reads a document on the day: the page says what to do next.

Ben, 13 Dec: *"We need places on the website that are just like click here to run the
room test. Record everything. Do it a second time with everybody in different places.
Bake the results then have people walk around."*

```
┌ Car │ Drive │ Tests │ Places │ Views │ Nodes ... ┐
│  [ Lab ]  [ Hall ]  [ Lot: Real | Virtual ]  [ Campus ]          │
│                                                                  │
│  Lab ─ step 3 of 7: Record the room                              │
│  ☑ 1 Slacken steering   ☑ 2 Car steers   ☐ 3 Record ×2-3 ...     │
│  [ RECORD 30 s ]   "Press it 2-3 times. Move people between."    │
│  ┌ Monitor ───────────────────────────┐  Passes: 1 of 2         │
│  │ grey voxels, orange pills, labels  │  "Slowing for the       │
│  └────────────────────────────────────┘   person, 4.2 m ahead"  │
└──────────────────────────────────────────────────────────────────┘
```

## The order (Ben's roadmap)

Software first, then the bench, then point to point, then a course. Record all along.

| # | Place | Where the car is | Scene | GPS? |
|---|---|---|---|---|
| 1 | **Lab** | on stands, wheels in the air | the room, one file | no |
| 2 | **Hall** | on the ground, very slow | the hall, one file | no: NDT + IMU |
| 3 | **Lot** | a campus parking lot, or the same lot in Ravensim | a lot from `tools/courses/lots.yaml` | yes (real) |
| 4 | **Campus** | the streets | the campus, chunked (RavenTiles) | yes |

**Lot** has a switch at the top: **Real** or **Virtual**. They are the same page, the
same cones and the same tests; Virtual runs them in Ravensim. This is Ben's fifth
section, the virtual course.

## The pages

### 1. Lab (on stands)

| Step | Button | What happens | Built today |
|---|---|---|---|
| 0 | **Start** | sensor check (each one heard, at its rate); recording starts and runs to Stop | `record.sh`, the watchdog |
| 1 | **Slacken steering** | the steering actuator's motor goes off; people push the wheels full left, full right, centre; the live number shows; **Save** keeps the three numbers | the panel's STEERING CAL page (limp), legacy-link `steer_cal` |
| 2 | **Car steers** | the car jogs the wheels itself, lock to lock, inside the saved numbers, and stops on resistance | the panel's lock-to-lock check (jog) |
| 3 | **Accelerate** | held button; wheels in the air; capped at 0.3 m/s | panel-core's gate, `--stands` rules, `actuator-test --stands` |
| 4 | **Brake** | from that speed to a stop; the stop time is shown | the same |
| 5 | **Record room** ×2-3 | 30 s still each press; the page says "move people between presses" | new (still passes) |
| 6 | **Bake** | keeps what was in every pass: walls, desks. People go. Shows the room from above. **Start again** if the room changed | `passes.py` (map-area's maths) |
| 7 | **Monitor** | people walk round: orange pills, labels, what the car would do | below |

No typing for the wheel numbers (Ben: *"the car already has them"*). They are
calibration, so they belong in the firmware: Save writes them to the ESP32's settings, and
a copy goes in the session's record.

### 2. Hall

| Step | Button | What happens |
|---|---|---|
| 0 | **Start** | sensor check; recording on |
| 1 | **Learn the hall** ×2+ | someone drives slowly down the hall and back (RC or joystick); people move between passes |
| 2 | **Bake** | the hall's map: NDT points and static cells, people out. NDT + IMU only, no GPS |
| 3 | **Where am I** | NDT finds the car on the baked hall; the page shows it on the map |
| 4 | **Straight, very slow** | held button; 0.3 m/s straight down the hall |
| 5 | **Speed up, hold, slow down** | the scripted driver; graphs (asked vs measured) and pass or fail |
| 6 | **Monitor** | as in the Lab |

The hallway test's maths already exist: `car-test --hallway`, ladder rungs 2-3.

### 3. Lot (Real or Virtual)

| Step | Button | What happens |
|---|---|---|
| 1 | **Pick the lot** | one of the 12 (`lots.yaml`); Virtual opens it in Ravensim |
| 2 | **Place cones and poles** | on the lot's map, by click; Real: the page shows where to put them |
| 3 | **Tell the car where it is** | GPS, or click the car's place and heading |
| 4 | **One test at a time** | the characteristic tests: S-course, stop at a line, a parked car, people crossing; each with its score | `tools/courses.py`, `course_run.py` |

### 4. Campus

What exists: the map, click a target, drive. Plus **Record the drive** (a mapping drive,
`record-drive`), so the campus map grows with each drive. Click a lot to open it in Lot.

## The Monitor (the same on every page)

| Shows | From |
|---|---|
| **grey voxels**: the baked scene | the scene's `cells/` layer |
| **orange pills**: anything moving | the things tracker, after the scene is taken out (map subtraction) |
| a **label** on each pill: person, car, stop sign | the cameras' detector, joined to the thing |
| one line: *"Slowing for the person, 4.2 m ahead"* | the MPC's keep-out list and the behaviour planner's state |

Pill shapes (Ben's choice): vehicles a long pill along their heading; people and bikes a
short pill along their motion; cones and small things a circle.

## Scenes: the files

`maps/places/` already holds the street search's database, so the rooms are **scenes**:

```
maps/scenes/<name>/            lab-4170, hall-mackenzie-4, ...
  scene.yaml                   kind (room, hall, lot, campus), when baked, passes used
  ndt/                         the points NDT localizes on
  cells/                       RavenTiles' static cells (1 m cubes), for the voxels
  passes/                      each pass's cloud and its record, until the next bake
```

The campus stays as today (chunked RavenTiles). Every scene can be edited in the editor:
remove a parked car or a person, add a cone. Like `maps/` today, scenes are not in git.

## How the page runs things

- The page starts a tool as a command in its **own process group**, as the Tests tab's
  ladder does (`ladder.rs`), and stops it by that group. Never by name.
- A button that moves anything is **held**: the browser's heartbeat every 50 ms, as the
  Drive tab's GO. Let go, and it stops.
- Writes happen only through the routes that exist: the buttons slot
  (`/drivers/buttons/cmd_vel`), the steering calibration topic, the scripted driver.

## Safety: nothing changes

| Lock | Stays |
|---|---|
| e-stop, RC, joystick | always win; nothing clears the e-stop by itself |
| twist_mux, ego, the output gate | between every button and the car |
| stands rules | panel-core's gate and preflight, unchanged (0.3 m/s cap) |
| steering calibration | the bridge's and the firmware's checks: `steering_calibration` set by the hardware lead (stands or bench), standing still, braked, no e-stop |
| the car on the ground | the Drive tab's rules, unchanged |

One contract change: `/drivers/buttons/steering_calibration` says *"only from the panel"*.
The web page sends it as the panel's twin (the same held button and 10 Hz), so its note
changes to *"the panel, or the Orin's page as the panel's twin"*. Change
`docs/interfaces.yaml` first.

## What is new

| Part | New work |
|---|---|
| `web-app` | `places.rs` (the steps, no ROS, tested) and the tab in `index.html` |
| still passes | record N still clouds; bake with `passes.py` (no SLAM needed: the car doesn't move) |
| moving passes (Hall) | `map-area` on the hall's drives (KISS-SLAM); see the risks |
| scenes | `maps/scenes/`, `scene.yaml`, load a scene into NDT and the voxels |
| map subtraction | the things tracker skips points inside the scene's static cells |
| pills by kind | in `aav_mpc`'s keep-out, from the thing's kind |
| the "doing" line | a small topic if no existing one carries it (contract first) |
| save the wheel numbers | the ESP32's settings, from the calibration page's marks |

## Build order

1. **Lab**: scenes, still passes and bake, the Monitor, the bench steps (0-7). Tested in
   the virtual car first: the virtual ESP32 already does limp, jog and lock to lock.
2. **Hall**: moving passes, NDT on the baked hall, the slow tests.
3. **Lot**: Real and Virtual on the 12 lots.
4. **Campus**: Record the drive, and the link to Lot.

Each step: its tests, a run on the virtual car (`virtualcar`), then the car.

## Risks

| Risk | What we do |
|---|---|
| Baking a hall needs KISS-SLAM (the slam env); it may not run on the Orin | bake on a laptop on the car's network; the page shows the progress and fetches the result |
| A still pass sees only one side of the room | 2-3 passes; the page can ask for one with the car turned (it is on stands) |
| Map subtraction hides a real thing sitting where a wall was | the stop zone still reads the raw voxels (a safety lock, unchanged) |
| `steer_cal` limp has run only in tests, never on the car | the first Lab day: limp with the hardware lead there, before any jog |
| Accelerate on stands is refused until a driven-wheel speed exists (TODO 49b), the Rust ESP32 runs and its speed loop is open (panel-core's preflight) | the page shows the refusal's reason; steps 3-4 wait for them |

## Open questions

1. Accelerate and brake on stands are refused today until the car measures the driven
   wheels' speed (TODO 49b) and runs the Rust ESP32 firmware. Are both in for the next
   bench day, or does the Lab page skip steps 3-4 until they are?
2. Names for the first two scenes (the lab's room number, the hall's building and floor).
