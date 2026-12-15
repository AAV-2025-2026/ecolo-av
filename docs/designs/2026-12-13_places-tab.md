# The Places tab: test the car where it stands

* **Author:** Ben Woodhead
* **Date:** 2026-12-13
* **Status:** Proposed, reviewed 14 Dec (`2026-12-13_places-tab_review.md`); Ben's answers of
  13 Dec are in; the open questions are at the end

## What this is

A new **Places** tab on the Orin's web page (`aav_hud`'s `web-app`), after **Tests**.
Each place is a page of buttons that walks the team through one kind of test, in order,
on the real car. Nobody reads a document on the day: the page says what to do next.

Ben, 13 Dec: *"We need places on the website that are just like click here to run the
room test. Record everything. Do it a second time with everybody in different places.
Bake the results then have people walk around."*

```
┌ Car │ Hops │ Nodes │ ROS │ Drive │ Parts │ Views │ Tests │ Places ┐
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

## Ben 14 Dec: the layout

Two tabs, by what you do:

| Tab | Pages | What each does |
|---|---|---|
| **Places**: map a place | Lab, Hall, Campus | Lab: record the room 2-3 times, bake. Hall: LEARN passes both ways, bake. Campus: RECORD THE DRIVE, a live view of what the lidar sees, and the campus split into **areas** (each road between two junctions, each parking lot), ✓ mapped or ✗ not yet |
| **Tests**: run a test there | Bench, Hall, Lot | Bench (the Lab, on stands): steering, pedals, the Monitor. Hall: where am I, straight, speed up/hold/slow down. Lot: pick P1..P15, a test, Real or Virtual; the test ladder sits here as the virtual lot's tests |

- A test is greyed out, with the reason, until its place is mapped: Bench needs the baked
  Lab, Hall the baked hall, a lot's **Real** test that lot ✓ on the Campus page. A
  **Virtual** test always runs (Ravensim builds the lot from OpenStreetMap).
- An area is mapped when the recorded campus drives passed within 12 m of 70 % of it
  (the lidar's useful reach; `tools/campus_areas.py`, the drives' GPS).
- The sections below are the first design; where they differ, this table wins.

## The pages

### 1. Lab (on stands)

| Step | Button | What happens | Built today |
|---|---|---|---|
| 0 | **Start** | sensor check (each one heard, at its rate); recording starts and runs to Stop | `record.sh`, the watchdog |
| 1 | **Slacken steering** | the steering actuator's motor goes off; people push the wheels full left, full right, centre; the live number shows; **Save** keeps the three numbers | the panel's STEERING CAL page (limp), legacy-link `steer_cal`; needs `steering_calibration: stands` in `legacy.yaml` (the hardware lead's) |
| 2 | **Car steers** | the car jogs the wheels itself, lock to lock, inside the saved numbers, and stops on resistance | the panel's lock-to-lock check (jog) |
| 3 | **Accelerate, release** | held button; wheels in the air; a capped throttle for a capped time, then released; what the actuators report is recorded | the buttons slot (below: *Pedals on stands*) |
| 4 | **Brake, release** | held button; the brake as ego brakes at speed 0, then released; its travel and time recorded | the same |
| 4b | **Hold brake (parked)** | the brake held as when parked; the page shows it holding | the same |
| 5 | **Record room** ×2-3 | 30 s still each press; the page says "move people between presses" | new (still passes) |
| 6 | **Bake** | keeps what was in every pass: walls, desks. People go. Shows the room from above. **Start again** if the room changed | `passes.py` (map-area's maths) |
| 7 | **Monitor** | people walk round: orange pills, labels, what the car would do | below |

No typing for the wheel numbers (Ben: *"the car already has them"*). They are
calibration, so they belong in the firmware:

| When | Save does |
|---|---|
| today (the 2025-26 ESP32) | writes a file in the scene's folder and the session record; the hardware lead copies the numbers into the firmware |
| once the Rust ESP32 is flashed | writes them to the ESP32's settings too |

The page has its own **E-STOP** on every place (not only on the Drive tab), and a real
e-stop is in a hand all the time.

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

The hallway test's maths already exist: `car-test --hallway` (`docs/actuator-tests.md`).
The hallway is not a ladder rung; rungs 2-5 reuse its maths.

**Speed in the hall, before the wheel sensor** (Ben, 13 Dec: *"we can measure based on
the baked in world (Monte Carlo or NDT localization)... let's start testing what we
have"*): the speed is the change in the car's place on the baked hall, from NDT, with
AMCL (Monte Carlo) beside it as a check. Over a 1 s window this is good enough at
0.3-1 m/s. The page shows both, and the IMU's.

AMCL is ours (`aav_amcl`, Rust), but today it runs only in Ravensim, off by default. For
the hall it needs: a `car.launch.py` switch, a 2D map of the hall from the bake, and a
start pose (the NDT one). NDT's fit is `score_per_point` on `/localization/ndt/status`
(poor below `min_score_per_point`, 2.0).

| Risk | What we do |
|---|---|
| A long plain hall: NDT can slide along it (walls look the same every metre) | Ben's hall has seating cutouts and tables along it, so NDT has plenty to hold on to; the page still shows NDT's fit score, and a few tape marks on the floor are the truth check on the first day |
| NDT and AMCL disagree | the page says so, and the speed test waits |
| the fit drops, or they disagree, mid-run | the held run stops (zeros, as a let-go), not only before it starts |

Safety in the hall is what the car already has: the stop zone on the raw voxels (walls
and people), the MPC's keep-out, the held button, and the e-stop, RC and joystick.

### 3. Lot (Real or Virtual)

| Step | Button | What happens |
|---|---|---|
| 1 | **Pick the lot** | one of the 12 (`lots.yaml`: P1 to P15, with gaps; bays not yet measured); Virtual opens it in Ravensim |
| 2 | **Place cones and poles** | on the lot's map, by click; Real: the page shows where to put them |
| 3 | **Tell the car where it is** | GPS, or click the car's place and heading |
| 4 | **One test at a time** | the characteristic tests: S-course, stop at a line, a parked car, people crossing; each with its score (`tools/courses.py`, `course_run.py`) |

### 4. Campus

What exists: the map, click a target, drive. Plus **Record the drive** (a mapping drive,
`record-drive`), so the campus map grows with each drive. Click a lot to open it in Lot.

## The Monitor (the same on every page)

| Shows | From |
|---|---|
| **grey voxels**: the baked scene | the scene's `cells/` layer |
| **orange pills**: anything moving | the things tracker, after the scene is taken out (map subtraction: `things_background` exists; new is taking the scene's `cells/` as the background) |
| a **label** on each pill: person, car, stop sign | the cameras' detector, joined to the thing (`things_names`; needs calibrated camera mounts, Q22) |
| one line: *"Slowing for the person, 4.2 m ahead"* | the MPC's keep-out list and the behaviour planner's state |

Pill shapes (Ben's choice): vehicles a long pill along their heading; people and bikes a
short pill along their motion; cones and small things a circle. The MPC already keeps out
of these pills (`aav_mpc`'s `pill.rs`, 13 Dec).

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
- Writes happen only through ROS routes: the buttons slot (`/drivers/buttons/cmd_vel`),
  the steering calibration topic, later the scripted driver. `aav_web` reads only unless a
  switch says so: `drive:=` for the Drive tab, **`lab:=`** for the Lab page (new). The
  page has no steering-calibration publisher or scripted-driver client today: each is new
  work, contract first.

## One URL, and the ESP32 link (Ben, 13 Dec)

Ben: *"If we build this so it runs on the orin website then we can go to 1 url and do
everything... The orin page maybe can talk directly to the esp32 page too."*

The Orin's page is the one place. It already reads the ESP32's status lines over its
WebSocket (`web-app --esp32 ws://HOST:PORT/ws`) and shares its look (`aav.css`, `aav.js`).

| What | Route |
|---|---|
| **bench tests** (slacken, steer left and right in steps, pedals) | Orin page → the ESP32's WebSocket, **directly** (Ben's call: the ESP32's graph then shows exactly what arrives) |
| **driving** (Hall, Lot, Campus) | through ROS, as today: twist_mux, ego, the output gate, the bag |
| **reading** (raw inputs, graphs, timings) | the ESP32's WebSocket, directly |
| **saving** the lock-to-lock numbers | the ESP32's settings, directly |

So nothing goes unrecorded, the Orin page writes into the session's record every command
the ESP32 says it accepted (its echo, below), and every reply.

### The ESP32's own page: simple, for the bench

Speed up, slow down, slacken, turn left and right in steps; the graph of its inputs as
always; who is connected.

### Who may send: everybody, for now (Ben, 13 Dec)

Ben: *"I see no issue with multiple people sending commands. It's all going to the same
page on the same esp32 with the same limits... everybody being able to connect is fine
for now."*

| Rule | Why |
|---|---|
| any number of pages connect, and any may send; the ESP32 takes the newest command | one board, one set of limits: three people pressing speed up is one speed up, capped |
| every page shows how many are connected, and who sent the last command | so nobody is surprised |
| while any page sends bench commands, the ESP32 ignores ROS's **throttle and steering**; 1 s with no page's heartbeat and ROS may drive again | ROS sends 50 times a second and would drown a click |
| ROS's **stops are never ignored**: brake, throttle 0 and e-stop from ROS always win | the stop zone and the watchdog must reach the car while a page sends |
| no heartbeat from anyone for 1 s: throttle 0, brake on | a closed laptop stops the car |
| any page's **let go** or **STOP** ends every page's press | one person's stop is everybody's |
| the firmware keeps the caps itself: throttle share, 2 s a press, a rest between presses | a page is only a convenience; a script or an old page can't go past them |
| the ESP32 echoes every command it accepts (sender, number) on its status stream | the Orin page records that stream: commands sent from other pages are recorded too |
| the RC and the e-stop outrank every page; the firmware's own checks stay (standing, braked, analog feedback before limp or jog) | unchanged |

A lease (one driver at a time) can come later if sharing causes trouble.

### Before the Rust ESP32 is flashed

The direct commands and the new page are our Rust firmware (`firmware/spine/boards/esp32-umod`);
flashing it is the hardware lead's call. Until then, the Lab page does its bench steps
through ROS (the panel's routes, which work today) and says so. Test what we have first.

## Safety: the locks stay

There are two routes, and each has its own locks.

| Lock | ROS route (today; all driving) | Direct to the ESP32 (bench, later) |
|---|---|---|
| e-stop, RC, joystick | always win; nothing clears the e-stop by itself | the same: the RC and e-stop outrank every page |
| twist_mux, ego, the output gate | between every button and the car | **not there**: the firmware's checks stand in (the rules above) |
| stands rules | panel-core's gate, unchanged; the Lab's pedal mode beside it (below) | the firmware's caps; whether it knows it is on stands is open question 2 |
| steering calibration | the bridge's and the firmware's checks: `steering_calibration` set by the hardware lead (stands or bench), standing still, braked, no e-stop | the firmware's same checks |
| the car on the ground | the Drive tab's rules, unchanged | no direct throttle (open question 2) |
| the record | the bag, the session record | the ESP32's echo, recorded by the Orin page |

Contract changes, in `docs/interfaces.yaml` first:

| Topic | Change |
|---|---|
| `/drivers/buttons/steering_calibration` | `pub:` adds `web`; the note *"only from the panel"* becomes *"the panel, or the Orin's page as the panel's twin"* (the same held button and 10 Hz) |
| `/drivers/buttons/cmd_vel` | the note adds the Lab's pedal mode (below) as the one exception to *"on stands only once a driven-wheel speed exists"* |

## Pedals on stands, before the wheel speed (Ben, 13 Dec)

Ben: *"Just do the speed up and slow down (accelerate and release) we won't know the
actual speed until we get the sensor but that's fine since it's not moving. The brake
same thing... lock to lock, accelerate and release and brake and release and then hold
brake when parked."*

So steps 3-4 send **pedal levels**, not speeds. panel-core's speed gate (which needs a
wheel speed) is not loosened; this is a separate, smaller mode:

| Limit | Value (to tune with the hardware lead) |
|---|---|
| where | the real car only with `car.launch.py stands:=true` (the stands setting, said loudly; the real car never announces STANDS on `/system/source` today); SIM, BENCH and STANDS too |
| button | held (50 ms heartbeat, let go after 0.2 s without one, as the Drive tab); let go = 0.5 s of zeros |
| throttle | at most a small fixed share (start 15 %), for at most 2 s a press, then 0 while still held |
| brake | as ego brakes at speed 0 (its standing hold); fixed levels come with the Rust ESP32 |
| refused | an e-stop, a person on RC or joystick, any other driver through twist_mux, a throttle reading over the cap, **no fresh throttle reading** |

**How the share is made today.** The 2025-26 ESP32's open mode turns the buttons slot's
speed into a throttle share: speed / 3.0 m/s (`legacy.yaml`'s `full_throttle_speed`). So
0.3 m/s is 10 %, under the cap. With a speed loop that closes on a wheel speed (none yet),
the share could climb; the page then stops on the measured throttle, and refuses when
there is no fresh one.

What we measure: what the throttle and brake actuators report, their delay and travel,
and the IMU (the car shakes on its stands). The speed comes when the sensor does.

## What is new

| Part | New work |
|---|---|
| `web-app` | `lab.rs` (the steps, no ROS, tested), `lab_ros.rs`, the `lab:=` switch and the tab in `index.html` |
| ESP32 firmware | the bench page's controls, the direct command and settings messages, the caps, the echo (logic in a laptop-tested crate, `aav.dbc`-style contract for the messages) |
| still passes | record N still clouds; bake with `passes.py`'s maths (no SLAM needed: the car doesn't move; `passes.py` today takes drives lined up by ICP, so still passes need new glue) |
| moving passes (Hall) | `map-area` on the hall's drives (KISS-SLAM); see the risks |
| scenes | `maps/scenes/`, `scene.yaml`, load a scene into NDT and the voxels |
| map subtraction | the things tracker skips points inside the scene's static cells (`things_background` already does it for `/map` and NDT's chunks) |
| AMCL on the car | a `car.launch.py` switch, a 2D hall map from the bake, a start pose |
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
| No driven-wheel speed yet (TODO 49b): the car can't see how fast the wheels turn | steps 3-4 are **open-loop pedal pulses**, not speed commands (below) |

## Open questions

Each has a recommended answer; Ben's 13 Dec decisions stand.

| # | Question | Recommended |
|---|---|---|
| 1 | Names for the first two scenes (the lab's room number, the hall's building and floor) | Ben or the hardware lead names them on the first day |
| 2 | The ESP32 can't see `/system/source`: how does it know it is on stands before taking a direct throttle? | a firmware "stands" flag, set only by the hardware lead (a switch or a held button on the ESP32's own page), cleared at every boot; no flag, no direct throttle |
| 3 | `stands:=true` is set at launch and stays on if the car is lowered | the Lab page asks "wheels in the air?" once a session, and again after any restart |
| 4 | The 1 s heartbeat (Ben's) lets a direct throttle run up to 1 s after a laptop closes | keep 1 s for "ROS may drive again"; a press's own hold lapses after 0.2 s, as the Drive tab |
| 5 | "No heartbeat from **anyone**": an old tab's heartbeat keeps another person's press alive | count heartbeats per page; a press ends when its own page goes quiet |
| 6 | A rest between throttle presses (2 s on, a short let-go, 2 s on...) | at least 2 s off after each pulse, kept in the firmware and the page |
