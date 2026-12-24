# Audit, 23 December 2026: the code and the design

Ben asked for an audit of the code and the design: what needs to be addressed, what could
be better, what to change. This page is the answer, for `next-09` at `fa3ca3f3b` (the
branch that goes on the car; `main` is 638 commits behind it).

**How:** six read-only reviews, one per area (the command path and firmware; the safety
nodes; planning and control; localization and perception; tests and the simulator; the
install and the network), plus a read of the design pages. The top claims were then read
again in the code by hand. **Nothing was built, launched or run.**

| Mark | Means |
|---|---|
| ✔ | the lines were read again by hand, and the finding holds |
| ◐ | part of it was read again; the rest is one reviewer's reading |
| R | one reviewer's reading only, not read again |

**Read section 9 with the tables:** a second, sceptical reading of the R and ◐ rows
corrected several of them, and a second round of reviews added about 60 more findings.
Section 9 ends with what they add to the order of work.

!!! note "Fixed in 0.9 (23 Dec)"
    The small, confirmed fixes are listed in [release 0.9](../release-0.9.md#audit-fixes-23-dec);
    every other row is in [TODO.md](../../TODO.md)'s "Audit, 23 Dec". Section 9's "rest of
    pose and perception", row 2: rechecked, the lane pose is **off** on the car
    (`car.launch.py`, `lane_pose: false`).

## The short version

- **The code is careful where it was looked at hardest.** The firmware's boot state, the
  heartbeat chain, the lock timeouts and the NaN handling are well made. No reviewer found
  a way for the car to move with nothing commanding it.
- **The weak side is "fails open".** Several layers treat silence as "nothing there", and
  the car starts again by itself after most stops. Section 1.
- **The last-resort stop can't see low things on the car.** The radar is off on every car
  computer, and the roof lidar passes over anything under about 1 m near the bumpers.
  Section 1, row 1.
- **The simulator's green checks are worth less than they look.** The simulated car is the
  controller's own model with the same guessed numbers. Section 3.
- **The stack is bigger than the team can review.** 365,000 lines of Rust, 643 launch
  switches, one pull request of 464,000 lines. Section 4.

## 1. Before a program drives the car

These come first: each one is a way the car fails to stop, or starts again when nobody
asked.

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **The stop zone is blind to low things on the car.** Every car machine file has `radar: false`, so the roof lidar is its only sensor. From the measured mount (1.52 m up, 1.9° nose down) the lowest beam is about 1.15 m high at the front bumper and 0.84 m at the zone's far edge; behind, worse. A crouching person, a child or a 0.8 m box in the zone is not seen. Reversing is on by default with the same lidar. The sim's stop tests run with the radar on | `machines/orin.yaml:14`, `nav2.yaml:532-538` (its own comment says so), `vehicle.yaml:218`, `car.launch.py:1224,1618` | No program drives without a near sensor feeding the zone (the radar, or the camera obstacles). `reversing:=false` on the car until something sees low behind. Test on stands with a 0.8 m box at the bumper, not a standing person | ✔ |
| 2 | **The car starts again by itself after most stops.** Navigation keeps its goal through a hold. Let go of the joystick's deadman, clear the e-stop, or a sensor comes back: it drives 0.5 s later. The scripted and point drivers end their goal on a takeover; navigation does not. Most watchdog faults clear themselves too | `twist_mux.yaml:22`, `watch.rs:684-760`, `sensor_watchdog.yaml:109` | One "autonomy armed" latch beside the mux. Any person's input, e-stop or latched fault disarms it; only a RESUME button arms it again | ◐ |
| 3 | **The e-stop is a message, not a state.** `pixi run estop` sends 5 messages; the joystick sends one. twist_mux, ego and the bridge each keep their own true/false, starting at false. A node that restarts has forgotten it (systemd restarts the launch 5 s after a crash). Any `false` from anywhere clears it. Ego doesn't brake on it, as the safety case says: it only drops the pedal | `twist_mux.yaml:64-67`, `ego.rs:419,606`, `relay.rs:308`, `aav-car.service:27`, `pixi.toml:107` | One small e-stop node owns the state: sends it 10 times a second, clears only by a service, and silence means stopped | ✔ |
| 4 | **On the UART link the firmware's latch lets go without a person.** A lost heartbeat or an actuator fault brakes and latches. The next stop frame followed by a drive frame releases it: every direct command counts as "armed". Navigation dipping under 0.05 m/s for one tick is enough | `spine.rs:351-359,632-638`, `fsm.rs:173-181` | A fault, a timeout or an e-stop releases only on a re-arm a person sends, as the CAN path already does | ✔ |
| 5 | **The joystick can die and nothing says so.** The pad's three nodes run on the Motor Pi, on WiFi, with no respawn. The watchdog watches the HUD's heartbeat but not the joystick. If the chain dies, the program keeps driving and the stick does nothing | `sensor_watchdog.yaml` (no joystick input), `teleop.launch.py` | `/drivers/joy/alive` as a watchdog input that stops the programs. Respawn the three nodes. Add "kill joy_node while a program drives" to the first-drive checklist | ✔ |
| 6 | **Three inputs fail open when they go quiet.** (a) The behaviour planner: things older than 1 s means "no things", so a car waiting for a person drives off if the tracker hangs. (b) Ego keeps the last road-ahead strip for ever, with no age. (c) The MPC keeps the last things list for ever | `behaviour-node/src/main.rs:1380-1401`, `ego.rs:425-429`, `road_ahead.rs:148-167`, `mpc-node/src/lib.rs:441-463` | One rule everywhere: an input that permits motion carries an age, and stale means hold | ✔ |
| 7 | **An MPC solve that didn't converge is sent to the car.** `solved` only goes into the status text; the half-way answer steers, and becomes the next warm start. The solve has no time limit either (up to 1,600 iterations; timed only on an M4 Max). The stop rule sits outside the solver, so speed is still guarded; steering is not | `tracker.rs:848-870,1205-1221`, `mpc-node/src/lib.rs:844-850` | Unsolved: send the last solved plan shifted one tick, then slow to a stop. Give the solve a time budget. Time the worst case on the Orin | ◐ |
| 8 | **Throttle and brake share one I2C bus, with no way out if it hangs.** A stuck bus leaves the throttle DAC at its last value, and the brake command can't get through either. No bus recovery in the firmware, and no line that cuts the throttle. A firmware panic also holds the last throttle until the chip has rebooted | `actuators.rs:314-334`, `esp32-umod/src/main.rs:484-491` | Firmware: nine-clock bus recovery after a failed write. Hardware (the hardware lead's call): a throttle-enable line that is low at reset, on a panic and on any stop | ✔ |
| 9 | **Anything on the network can drive.** No hop checks who publishes its input. `tools/record.sh` records `/safety/estop` and the live command topics under their own names, so a plain `ros2 bag play` beside a running car can send old commands to the bridge, or a recorded `false` that clears the e-stop. DDS has no peer list | `record.sh:37,81`, `legacy-node/src/main.rs:269-299`, `output_mux.rs:108` | The bridge and the output mux refuse unless exactly one, expected, publisher is on each command topic (`/safety/stands` already does this). A `pixi run play` that never replays command topics. A Cyclone peer list | ◐ |
| 10 | **`stands:=true` takes the fence away, and nothing checks the wheels are up.** It also removes the COASTING hold that keeps programs off today's car. The Hall session, on the ground, uses it. And `lidar:=false` on the Orin starts navigation with no obstacle sensor at all | `geofence.rs:637-647`, `car.launch.py:1224-1250`, `docs/car-day.md:1014,1034` | Split it: `geofence:=off` and `wheels_up:=true`. In stands mode, latch if the pose moves 1 m. Refuse navigation with no forward sensor | ◐ |
| 11 | **The timeouts add up.** The smoother repeats the follower's last command for 1.0 s, so ego's 0.3 s dead-man never sees the silence. The MPC drives on a frozen pose for 1.0 s. The stop zone and the watchdog accept a lidar scan 1.0 s old, which at 1 m/s is the zone's whole 1 m | `nav2.yaml:458,478`, `mpc.yaml:9`, `sensor_watchdog.yaml:138-147` | One written budget from "stale" to "braking", shared out by stage. About 0.2-0.3 s each for these three | ◐ |
| 12 | **Ego and the CAN bridge time commands on the wall clock.** The Pis have no clock battery; a time sync that steps back makes an old command look fresh, and gives ego a negative time step. The UART bridge was fixed for exactly this | `ego.rs:487-489,578`, fixed in `legacy-node/src/main.rs:421-430` | The same steady clock in ego, the CAN bridge and the watchdog. Start the stack after the time sync | ◐ |
| 13 | **The boot self-test gates nothing on today's car.** Only the CAN bridge reads it. On UART it is a display | `car.launch.py:1316` | The output mux stays closed until READY | R |
| 14 | **The tests slot (60) outranks every lock but the e-stop**, and RUN ALL, which runs unattended, uses it. The stop zone never looks at its commands | `twist_mux.yaml:34-37`, `tools/run_all.py:189-200` | RUN ALL through the scripted slot, or its own slot under the locks, before it goes on the car | R |

## 2. Where am I, and what is there

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **With a map, NDT owns the pose and nothing checks it against the GPS.** Its covariance (about 2.5 cm, fitted in Gazebo) swamps the GPS. The check that compares the two (`pose_check`) runs only with `pose_source:=ndt`, not in the car's default. Localization health only warns. A slow slide along a hedge or a corridor passes every gate | `car.launch.py:919-926`, `ekf_global_ndt.yaml`, `localization_health.yaml:1-2` | The NDT-against-GPS check in every mode, on the watchdog, stopping the car. A floor of 5-10 cm on NDT's sigma until it is fitted on real bags | ◐ |
| 2 | **Two map projections.** `navsat_transform` uses UTM; the campus tools, the lane map and the simulator use true metres. At our datum UTM is 0.036 % short: 0.33 m at 900 m from it | `navsat.yaml` (no `use_local_cartesian`), `map-core/src/earth.rs:27`, `tools/campus_osm.py:38` | `use_local_cartesian: true`, and one test that 1 km east is 1000.00 m in every converter | ✔ |
| 3 | **NDT on the car runs with the simulator's settings.** `ground: above` (the file says `lowest` is for the car) and a score floor fitted in Gazebo; no launch file sets either | `ndt.yaml:8,13` | A site file for NDT's settings, refused on the real car while it holds Gazebo's numbers | ✔ |
| 4 | **The live lidar cloud isn't corrected for the car's motion** before NDT and the tracker read it (`fixed_frame: ''`). The maps were built corrected. The simulator's lidar is instant, so no test shows it. The voxel map has its own correction, but it is off and `car.launch.py` can't turn it on | `sensors.launch.py:149-153` | `fixed_frame: odom` with `target_frame: lidar_link` in the stock driver (the first alone would relabel the cloud as `odom`). Add the sweep's skew to Ravensim | ◐ |
| 5 | **A person beside a long thing isn't a "thing".** Cubes within 0.6 m join one group, and a group over 8 m is dropped as a wall | `things-core/src/groups.rs` | Split a big group; drop only the part on the map | R |
| 6 | **The detector can fall to the CPU with one log line.** The watchdog stays green while frames come under 1 s apart | `onnx-session/src/provider.rs:96-111` | `device:=tensorrt` on the car (that or nothing). Publish the provider and the time per frame | ◐ |
| 7 | **The stop sign rule is one frame, and guesses the lens** (the simulator's 343 px) until a calibration arrives | `stop-sign-core/src/lib.rs` | N of M frames. No distance without a calibration. Time the stop from standing still | R |

## 3. What the simulator's evidence is worth

Almost everything we know about the stack comes from Ravensim. These limit what it proves.

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **The simulated car is the controller's own model.** The simulator and the MPC use the same `car-model` crate and the same `actuators:` numbers, every one tagged UNMEASURED. A wrong number cancels out. Scored runs use `lag_scale` 1.0 | `sim-parts/Cargo.toml:13`, `mpc-core/Cargo.toml:14`, `vehicle.yaml:85-109` | A hidden-car rule: every scored run draws a car the stack wasn't told about (gains ×0.5-2, lags ×0.5-3, dead time to 0.3 s, a steering offset), seed logged. Publish where it still stops and tracks | ✔ |
| 2 | **The car's speed chain isn't the one the checks drive.** The car's bridge is open loop, mapped to 3.0 m/s where the car gave 0.9; the sim runs a PI loop on perfect wheel speed. The real wheels give 8 counts a turn: steps of 0.28 m/s | `legacy.yaml:49,65`, `sim.launch.py:380` | One "as on the car" profile for every safety check. Choose open or PI before car day and test that one | ✔ |
| 3 | **Plain noise, one seed.** Scored runs use `sensor_noise:=plain` and `noise_seed` 1, so "3 runs" aren't three samples. GPS drift, dropouts and the encoder's steps exist but are off | `sim.launch.py:1480,1525` | Measured noise and a fresh, logged seed for every scored run | ✔ |
| 4 | **Nothing behavioural runs in CI.** A pull request gets the build, the unit tests and a names-and-types check. The nightly sim job may fail without turning red, and has "not yet seen to pass". Every result in the 0.9 note is a hand run on one laptop | `test.yml:151-159,526-536` | A self-hosted runner (the Mac) that runs the faults, obstacle and pass-wait checks each night on the branch that gets installed | ✔ |
| 5 | **Checks retry, and call a failure "the computer's load".** A command gap over 0.2 s is retried up to 3 times and can end as no verdict. On the car that gap is a hard brake. A fault may take 6 s to stop the car, with the distance printed but not judged. The obstacle check passes on any stop between 0 and 2 m | `sim_check.py:425-432,1211-1216,2566-2590` | Count every retry as a result. Pass on a distance budget, not a time-out. Say pass rates with their n | ✔ |
| 6 | **The ROS side of key nodes has no tests**: the stop zone's node, the MPC's, the navigator's, the CAN bridge's. Their cores are well tested; the wiring is only seen by hand runs | `docs/codemap.md` | One process test each: points in the box give zero; a silent source gives zero in time | R |
| 7 | **The shared vectors prove the port, not the answer.** Rust and Python came from the same sessions, and the MPC's Python is gone. "2,195 tests" is mostly tools and launch descriptions; the Rust that drives has about 4,100 of its own | `tools/tests/test_vectors_fresh.py` | Decode the CAN vectors with an outside tool (cantools). Mutation tests on the five safety cores | R |
| 8 | **"Drop-in" is checked for names and types only**, not QoS, rates, frames or stamps. The radar stand-in is a clean ray caster, nothing like the TI radar's clutter | `tools/check_graph.py:69-86` | Add QoS, rate and frame to the contract. Replay one real lidar and radar recording in CI | R |

## 4. The design: what I would change

### Too big to review

| Measure | Number |
|---|---|
| Rust, Python | 365,000 and 146,000 lines |
| ROS packages, Cargo workspaces | 107 and 72 |
| Launch arguments | 643 (`sim.launch.py` 160, `car.launch.py` 85, about 20 of those dead: every `*_impl` has one value left) |
| `pixi run` tasks | 224 |
| Docs | about 976,000 words |
| Commits | about 2,860 of 3,200 by one person |
| Pull request #86 | +464,000 and −217,000 lines, 3,332 files, no review yet |

No teammate can read a pull request of that size, so "one teammate approves" checks
nothing. For a car that people stand beside, that is the largest risk in the project, and
it isn't in the code.

- **Name the car path.** The packages `car.launch.py` starts on the Orin and the Motor Pi
  are a small part of the tree. List them on one page.
- **Give each safety piece a human owner** who has read it: the stop zone, the muxes, the
  watchdog, the bridge, the firmware. About 15,000 lines in all. That review is worth more
  than any new feature.
- **Delete the dead switches**, and replace typed combinations with presets
  (`session:=lab`, `hall`, `lot`) that are the only tested ones.

### Safety by priority number

Today each protection is a twist_mux lock at a priority, so what protects the car depends
on which slot is driving. Obstacles stop only navigation. The watchdog doesn't hold the
scripted driver. The tests slot is above nearly everything.

- **One safety point after the mux**, on `/control/cmd_vel`: the stop zone, the armed
  latch and the locks apply to every program, with people exempt by name.
- **One stopping law.** The stop zone's 1 m is a hand constant. The geofence and the
  behaviour planner compute theirs. All from one function of `vehicle.yaml` and the
  measured delay, and refuse a `max_speed` the zone doesn't cover.
- **One staleness rule, failing closed** (section 1, rows 6 and 11).
- **Every lock a heartbeat.** Three locks have timeout 0, so a dead publisher means free:
  the e-stop, the stop sign and the stop hold.
- **A policy for a dead node.** Only navigation's nodes respawn. Each core node should be
  marked "respawn" or "takes the stack down", so a death is loud.

### Docs that disagree on safety facts

`docs/car-day.md:61` says the ESP32 runs the 2025-26 C++ with **no command timeout**. Five
other pages say Rust since 28 Nov. The safety case's own "biggest gaps" table says the Rust
one is unflashed, three sections after saying it has run since 28 Nov. Which is true
decides whether layer 5 exists. Three of five claims sampled from `status.md` and
`CLAUDE.md` were out of date (for example "`*_impl:=python` falls back": no Python is
left).

- One table, "what is on each computer today", owned by one page; the others link to it.
- Less text. A million words can't be kept true.

## 5. Getting it onto the car

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **No way back on car day.** The installer deletes the old environment before the new one is in. An older kit "updates" to nothing (a fast-forward of an ancestor) and prints the newer commit. A failed package keeps its old binary beside new ones, and the script still succeeds | `car_install.sh:148,157-163,290` | `releases/<commit>/` with a `current` link that flips only after a full build. Fail when a needed package failed | ✔ |
| 2 | **The documented undo deletes the recordings.** "Undo everything: `rm -rf ~/aav-jazzy`"; the bags and baked maps live inside it | `car_install.sh:326`, `docs/car-computer-upgrade.md:52` | Data in `~/aav-data`, outside the install | ✔ |
| 3 | **Two stacks at once.** The runbook enables the boot service, then starts a second stack by hand; nothing refuses. The 0.3 m/s cap is only in `car.env`; by hand the cap is 1.0 | `car.env:14`, `ego.yaml:9` | The launch refuses when a mux already answers. 0.3 as the launch default | ◐ |
| 4 | **The web page listens on every interface**, and a write with no `Origin` header passes (`curl`). Read-only by default; the Lab and Hall sessions turn writes on | `web-app/src/main.rs:1254-1265`, `car.launch.py:1545` | Bind to the car's card. A token made at each boot for every write | ✔ |
| 5 | **Recording is by hand, and a bag doesn't say what was running**: no commit, no launch arguments, no disk guard | `tools/record.sh` | An always-on small recorder on the Orin that writes the commit and the arguments beside each bag | R |
| 6 | **The 100 ms heartbeat crosses WiFi with no priority.** The Motor Pi is on WiFi; the control path runs as ordinary processes beside the detector and NDT. A 120 ms stall is a full brake at speed | `motor_pi.yaml`, `spine.rs:206` | Wire the Motor Pi. Log the heartbeat's gaps on stands, then choose the timeout from the data | R |
| 7 | **rclrs is pinned to a personal fork** in 59 files. Pinned by commit, which is right; but if the fork goes, no fresh build works | 59 `Cargo.toml` | Mirror the fork into the team's organisation | ✔ |

## 6. Smaller ones

- The MPC's barrier shape is hard-coded (`ahead 0.8`, `body_radius 1.12`), not read from
  `vehicle.yaml`; the rear corners sit 0.18 m outside its circle. ✔
- A new goal doesn't reset the follower's "reached" latch: the car can report goal B
  reached while 50 m short. ◐
- Barriers are off when reversing, and the navigator's back-up line isn't checked against
  the costmap. R
- An open-loop command can flip direction while the car still rolls; the RC path waits for
  a standstill, this one doesn't. ◐
- One failed I2C transfer, or any Jrk flag, is a full-brake latch with nothing kept to say
  which. R
- `docs/esp32-safety.md` says a lost RC with the switch on Computer does nothing; the code
  brakes and latches. R
- A GPS that repeats the same fix, or a camera that repeats the same picture, passes the
  watchdog. R
- The spine's timeout test asserts after 250 ms of silence for a 100 ms setting: it would
  pass at 240. ✔
- `tools/car_kit.sh` runs `rm -rf` on its first argument with no guard. R
- `archive/` is over 150 MB of the public repo, and holds the old leaked WiFi credentials
  (Q34: rotation is still the only fix). R

## 7. Done well

- **The safety case is honest.** "Nothing here has been measured on the car", UNMEASURED
  tags on every guess, failed runs kept in the record. Most projects don't write this down.
- **Logic apart from ROS**, everywhere, with its own tests. It made this audit possible.
- **The firmware's habits**: latched at boot, throttle down before the direction pin moves,
  the worst throttle remembered after a failed write, wrapping counters, a frozen heartbeat
  treated as silence.
- **Heartbeat locks with the reasoning beside each number** in `twist_mux.yaml`; the stop
  zone sits in the command path, so its death stops the car.
- **One worker per node** in the Rust nodes: no shared locks, no poisoned-lock unwraps
  found. NaN is dropped at every edge so it goes stale and stops.
- **An outside oracle where one existed**: the Rust UART link is tested against the
  2025-26 C++ compiled on the laptop.

## 8. A first order of work

| Order | What | Section |
|---|---|---|
| 1 | Settle which firmware is on the ESP32, and write it in one place | 4 |
| 2 | A near sensor for the stop zone; reversing off on the car until then | 1, row 1 |
| 3 | The armed latch and the e-stop as a state | 1, rows 2-4 |
| 4 | The joystick in the watchdog | 1, row 5 |
| 5 | Stale means hold: the things, the strip, the MPC's list; the unsolved plan | 1, rows 6-7 |
| 6 | The timeout budget, and the steady clock | 1, rows 11-12 |
| 7 | The hidden-car sweep and the "as on the car" profile, in the simulator | 3, rows 1-3 |
| 8 | Releases with a way back; data outside the install | 5, rows 1-2 |
| 9 | A human reads each safety piece | 4 |
| 10 | On stands: the heartbeat's gaps, a stuck I2C bus, a forced panic, a 0.8 m box | 1, 5 |

## 9. The second round (23 Dec, evening)

Ben asked for more. A second reader tried to **refute** every row marked R or ◐, and new
reviews read what round one had not.

### Corrections to the tables above

None of the rows read again was refuted. These change:

| Row | Verdict | What changes |
|---|---|---|
| 1.7, the MPC's unconverged solve | holds, overstated | Its steering is still clipped to the lock and the rate; it isn't checked against the path or the barriers. 1,600 iterations only when a barrier is present (400 without). The only timing in the repo is a Mac's |
| 1.9, anything can drive | holds, a little worse | A whole-bag replay closes the output mux (doubled sensor topics), but its recorded command and heartbeat go in after the mux, straight to the bridge: the bag alone drives. `/control/car/heartbeat` is in the bag. Nothing sends the e-stop again after a replayed `false`. A remapping replay script exists (`tools/replay_commands.sh`); nothing makes people use it |
| 1.10, `stands:=true` | confirmed, worse | `gps:=false` forces `stands:=true` (`geofence.launch.py:64-66`), so every run without GPS on the ground must claim the wheels are up. `lidar:=false` with navigation is confirmed: no stop zone, no behaviour planner, no watchdog lidar input, and nothing refuses |
| 1.11, the timeouts | mostly confirmed | The smoother's 1.0 s repeat is real (ego's own comment says so). The frozen-pose case is bounded to about 0.6 s by the watchdog's 0.5 s check on the local odometry. At the car's 0.3 m/s cap a 1 s old scan costs 0.3 m of the zone, not all of it |
| 1.12, the wall clock | facts hold, effect overstated | A step back most likely stalls ego's timers, so the car stops; it doesn't obey an old command. The clock that matters is the Orin's (the time server), not the Pis'. Still add `dt.max(0.0)` at `ego.rs:678`, and wait for chrony before the stack starts |
| 1.13, the self-test on UART | confirmed | |
| 1.14, RUN ALL on the tests slot | holds, not live today | RUN ALL runs only in its own local Ravensim, the page refuses it on a real car (`places.rs:1139`), and it watches the locks itself. Must be fixed before it is wired to the car. twist_mux holds only slots strictly below a lock, so the no-timeout lock (60) doesn't hold the tests slot (60) either |
| 2.1, NDT owns the pose | confirmed | A GPS fix the filter rejects is dropped with no status of ours. After losing its fit, NDT restarts from the same filter it led astray. The geofence reads that filter too |
| 2.4, the lidar's motion | holds | Small at 0.3 m/s; real in turns near 1 m/s (0.5 m of smear at 17 m). The fix and the voxel map's note are corrected in the row |
| 2.5, a person beside a long thing | confirmed, narrower | Beside anything over 0.7 m tall, or not on the map. The stop zone and the costmap still see them; the tracker, the behaviour planner and the MPC don't |
| 2.6, the detector on the CPU | holds | The strict mode exists already: `device: tensorrt` in `orin.yaml` means that or nothing. The line is commented out |
| 2.7, the stop sign | confirmed | With the simulator's lens on a 1280x720 camera the car stops about twice too early, not late. The launch warns, and only warns |

New from the second reader: the watchdog watches `/sensors/lidar/points`, but the stop zone
reads `/sensors/lidar/scan`, so a dead `lidar_scan` node is caught only by the stop zone's
own 1.0 s.

### The gate to the real car, and the input drivers (new)

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **The muxes count publishers by bare node name.** Names go into a set before "more than one?" is asked. Two stacks with the same node names (the boot service and one started by hand) look like one; a second node with the stands publisher's name passes as the interlock | `io-mux-node/src/lib.rs:47-54`, `provenance.rs:455-460` | Count endpoints before removing duplicates; compare namespace and name; latch on a duplicate | ✔ |
| 2 | **REAL means "nobody said otherwise".** With `source:=real`, a lone publisher that announces nothing is REAL. A topic nobody publishes is skipped. With no sensors at all the verdict is "all real: no sensors yet", and the gate opens. A bag of the radar (off on the car, so no second publisher) is REAL for ever | `provenance.rs:461-486`, `muxes.rs:189-199` | An allow-list: the car file names the one publisher expected on each sensor and whether it is required. An unknown one is STOP; a missing required one is WAIT | ✔ |
| 3 | **The plain-English drive server on `--car` drives up to 200 m with no obstacle stop.** It uses the scripted slot (50), above the sensor lock, the stop sign and the stop zone. Only `talk` asks for "yes"; the server alone does not | `aav_language/safety.py:21-24`, `drive_tools.py:237,279` | On `--car`: a button a person holds, a cap of 10-20 m, and a slot under the stop zone | ✔ |
| 4 | **A lost RC transmitter lets go of the slot.** No signal while driving by RC gives one zero, then nothing; 0.5 s later the mux passes the next input, and a kept navigation goal drives off | `rc-core/src/lib.rs:229-243` | No signal after driving is held as a stop until the switch says Computer | ✔ |
| 5 | **A scripted distance goal has no time limit**, and checks that odometry arrives, not that it moves. Frozen wheel sensors: the car holds its speed. A lock that lets go mid-goal: the full target speed as a step | `scripted-core/src/lib.rs:235-244` | A time limit of twice the ideal; the point driver's stuck and overspeed checks | R |
| 6 | **A killed actuator test leaves ego's steering rate at five times normal** (3.0 against 0.6 rad/s) for every later driver, until ego restarts. The restore runs only on Ctrl-C; a dropped SSH session skips it | `actuator_test.py:445-457,849-868` | A lease that ego drops when the tester's heartbeat stops. Handle SIGTERM and SIGHUP | R |
| 7 | **The heartbeat proves the mux passed a message, not whose it was.** It counts every message on `/ego/actuator_cmd`, from any publisher; command and counter travel on two topics. Two output muxes both feed it, so one latched at STOP is hidden by the other | `output_mux.rs:108-111,169-180`, `relay.rs:403-404` | Command, counter and stamp in one message. The mux refuses to start if `/control/car/*` already has a publisher | R |
| 8 | **The gate's latch is only in memory.** A restarted output mux starts clean: OPEN after 4 s with no person. A doubt that comes and goes never latches | `provenance.rs:549-563,622,798-811` | The latch in a file. Latch any closing that happens while moving | R |
| 9 | **`tools/replay_commands.sh` has no guard**: no `--local`, no source check, no typed word, no cap, and `--loop` passes through. Slot 40 is above the obstacle locks | `tools/replay_commands.sh:12` | Refuse unless the source is a stand-in or a person types a word; clamp the speed | ✔ |
| 10 | **The drive server's "is this the real car?" test can be fooled** by a `/clock` or a `spine_sim` on the network (suspected) | `aav_language/safety.py:144-152` | Decide from `/system/source`, as the point driver does | R |
| 11 | Smaller: the RC driver and the scripted driver time staleness on the wall clock; `go_to_gps` uses a fix of any age; the joystick's e-stop button is still "TODO pick the button" and car-day step 4 doesn't name its file; a frozen pad drives for 2 s; `tools/keyboard.sh` with no flag drives whatever is on the domain at priority 90 | `rc-node/src/main.rs:80-104`, `estop_button.yaml:10`, `joy_alive.yaml:15` | | R |

Done well here: the gate closes at once on doubt and latches on evidence; the Pi only
copies the heartbeat's counter, so a Pi cut off from the Orin can't keep the car going;
the drive server's limits are in code, not in the prompt; the read-only MCP server holds
(no publisher, no client); the point driver has a corridor, a time limit and a stuck check.

### Do the simulator's scores measure what they say? (new)

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **A run can pass after the car hit something.** Ravensim reports every contact, but `sim_check` fails on one only in the movers and pass-or-wait sessions (`no_touch=True`). The obstacle, kerb, plan-around, people and fault sessions never judge contacts. In the courses a person or a cone fails the run; a wall (a kerb, a building, a parked car) does not | `sim_check.py:3997,4076,4393,4415`, `courses.py:458-461,534-538` | `no_touch=True` by default. Wall contacts fail a course | ✔ |
| 2 | **Clearances from movers are measured to a predicted mover**, which leads the real one by its speed × the delay of a `ros2 service call`: about 1 m for a walker, 3 m or more for cross traffic. "2.4-3.5 m clear", "19 m clear" and long-blocked's "0.20 m out while it was ahead" are not real gaps. Rung 7 was fixed; the older checks were not | `sim_check.py:2945-2960,3027-3045,3368-3388` | Read the mover's real pose; movers publish their truth with stamps | R |
| 3 | **"In the lane" is the rear axle's centre point**, not the body. With that point 0.2 m left and 10° of yaw, the front-left corner is about 1 m over. Long-blocked passes up to 1.0 m at that point | `lane_score.py:341-352`, `sim_check.py:3043-3048` | Score the four corners | ✔ |
| 4 | **The simulated car's outline isn't `vehicle.yaml`'s.** 2.0 × 1.0 m with the rear bumper 0.20 m behind the axle; the car is 2.121 × 1.015 m with 0.40 m. No launch file passes the real one. Reversing, the real bumper can be 0.20 m inside a thing with no contact | `sim-node/src/main.rs:1567-1571` | The launch passes `vehicle.yaml`'s body; the node refuses its defaults | ✔ |
| 5 | **"Reached" is the stack's own word**: the navigator's SUCCEEDED, within 1.0 m and 43° of where it believes it is. The true end error is printed, never judged | `controller_compare.py:820`, `drive_metrics.py:603` | Reached = succeeded and the truth within X m | R |
| 6 | **The simulated odometry is better than the car's**: the true yaw rate and the exact signed rear-axle speed. The car gives a front-wheel mean, unsigned, in 0.28 m/s steps, with no yaw rate. Every localization score comes from an EKF fed better than the car's | `sim_adapter.rs:633-643`, `ekf_local.yaml:31-35` | In the "as on the car" profile: the front wheels' mean, no yaw rate | R |
| 7 | **No slope, no rolling resistance, no stiction** in the speed. A stopped car on a hill always stays; downhill stops are as on the flat. The safety case's dead-brake "9.7 m" is close to speed ÷ the guessed drag (0.9 ÷ 0.1 = 9 m): the guess, read back | `car-model/src/lib.rs:399-406` | Gravity along the slope and a rolling term; one sloped world; a "stays on 8 %" check | R |
| 8 | **Every sensor is stamped and sent at its true instant.** On the car add 0.1-0.2 s before the first stage: 10-20 cm of the stop zone at 1 m/s | `sim-node/src/main.rs:750-753` | A `latency:` in each sensor's model file | R |
| 9 | **The people are easy ones**: a 0.5 × 0.5 × 1.8 m box, in open view before the goal is sent, walking square across at 0.8-1.2 m/s, always arriving in front. Never from behind a parked car, never child height, never a runner or a bicycle, never one who stops in the lane | `sim_check.py:2906-2913,3355-3369`, `courses/s-course-walker.yaml` | A scenario generator: height, speed, angle, an occluder, drawn per run, seed logged | R |
| 10 | Smaller: the speed loop closes on the model's own speed, so wheel noise never reaches it; the virtual ESP32's I2C never fails and its clock stalls with the computer; the sim's lidar keeps points from 0.5 m (the driver drops under 0.9 m); the simulated car has no command timeout of its own | `sim-parts/src/car.rs:133-135`, `spine-board/src/stand_in.rs:45-66` | | R |

Done well here: braking and drag can't reverse the car; the bicycle model is about the rear
axle with the right signs; the obstacle gap is measured from the bumper, not `base_link`;
the virtual ESP32 runs the firmware's own crates, not a copy.

### The rest of the firmware (new)

Two corrections first. **Row 1.4** (the latch lets go without a person) is narrower on the
ESP32: after an e-stop, an actuator fault or a lost RC the RC owns the car, and the
computer can't drive until a person holds the right stick up for 0.5 s. With no person,
only a lost heartbeat releases, or the switch on RC via ROS. **Row 3.2**: the car's Motor Pi
already overrides the open map to 0.9 m/s in its `car.env`; `legacy.yaml`, which the
simulator shares, keeps 3.0.

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **In open mode the car barely brakes.** Slowing from 1.0 to 0.5 m/s sends less throttle and no brake. The brake comes only under 0.05 m/s, as `hold_brake` 0.3: about a fifth of the actuator's travel, near a touch point that is a guess. When the stop zone zeroes the speed at 1 m/s, the car coasts. Full brake comes only on a stale command, an e-stop or the firmware's own stops | `legacy-bridge/src/mapping.rs:87-106`, `legacy.yaml` | A real brake level for a stop asked while moving (measure what stops the car within 1 m from 1 m/s) | ✔ |
| 2 | **Open loop has no speed limit on the ESP32** (suspected). The cap is "the throttle that gives `max_speed`": 1.0 ÷ 0.9, so full. Version 2 frames carry no speed, so the overspeed rule is off. If the motor controller sets torque, not speed, a fixed throttle keeps speeding the car up. Arsh's notes fit that: the wheels turn at 475 on stands; 513 didn't move the car on the ground | `esp32-umod/src/main.rs:149-155`, `spine.rs:1071-1076` | No ground driving on version 2 frames. Measure speed against throttle code on the ground at three codes | ◐ |
| 3 | **A wheel sensor that reads 0 drives the closed loop to full throttle.** "Fresh" means a frame arrived; nobody reads the frames' counter or pulse count. A fallen wire that still sends 0: the `pi` loop sees a car that won't move and holds full throttle. The same in `pi` on stands with `on_stands` left false | `legacy-bridge/src/speed.rs:288-361`, `spine-bridge/src/wheels.rs:159-205` | Throttle over a floor for N seconds with no speed is a hard stop, latched. Check the frames' counter | R |
| 4 | **RC direct has no dead-man the firmware can check** (suspected). A lost radio is seen only if the transmitter was set to send its failsafe value. If not, the receiver may keep sending the last sticks, and the left stick doesn't spring back | `ibus/src/rc.rs:134,175-185`, `docs/esp32-safety.md:278` | Switch the transmitter off once on the bench and watch; show "failsafe seen: yes or no"; no RC direct until it says yes | R |
| 5 | **The firmware clears the Jrks' own latched errors every tick**, then sends a target again. A flaky steering pot wire: the Jrk stops itself, the ESP32 un-stops it within 10 ms, again and again. And nothing reads the Jrks' own serial timeout: if the ESP32 dies, each Jrk holds its last target | `actuators.rs:164,175`, `jrk-g2/src/lib.rs:176-186` | After a fault, read errors without clearing; clear only on a re-arm. At boot, read each Jrk's timeout and fail the first check if it is 0 | ✔ |
| 6 | **Full brake is 3500 counts, held for ever**, past the unmeasured `safe_max` (3200) and its 5 s hold time. Every firmware stop, and every idle minute after boot, commands it | `calibration.rs:152-155`, `vehicle.yaml:170-173` | Measure the end and the holding current first. `safe_max` as the firmware's "full"; a lower holding level at a standstill | R |
| 7 | **The RC stick in the middle means no brake; the safety page says full brake.** On a slope the car rolls | `spine.rs:997-1005`, `docs/esp32-safety.md:115-119` | Decide which, and make the code and the page agree | ✔ |
| 8 | **Every start has about 0.8 s of dead time the models don't know.** Any throttle is at least code 475, but the rise limit runs from 0. The models assume 0.1 s of lag and no dead time | `actuators.rs:213-214`, `calibration.rs:166,173` | Jump to the start code when leaving 0; limit the rise only above it | R |
| 9 | **Giving the car back from the RC starts it moving at once.** The bridge kept sending drive frames, and in `pi` mode its loop sat at full throttle the whole time | `fsm.rs:313-329`, `spine.rs:1066-1077` | Taking the car latches the computer; the bridge sends stops while the RC owns | R |
| 10 | **The steering's limits are unconfirmed constants** (range, gain and sign: Q1, Q2). The firmware reads each Jrk's feedback mode but drives it whatever it says. After a reset it sends the centre target with no slew: the wheels snap straight | `calibration.rs:133-150`, `actuators.rs:141-146` | No leaving the self-test unless both Jrks report feedback. At start, hold the measured position | R |
| 11 | **`boards/pico2` would be dangerous on the car as it is**: the brake lets go on the first tick (`idle_brake` 0.0), a wheel size of 0.30 m (the car's is 0.455 m, so speed reads 34 % low), and the watchdog paused with a probe attached | `boards/pico2/src/main.rs:174,222` | A "bench only" marker; the ESP32's idle brake; the wheel size from one checked constant | ✔ |
| 12 | Smaller: the ESP32's CAN build drops the wheel frames, so it is open loop too; no CAN acceptance filter; `wifi-control`, if ever flashed, lets any phone on the WiFi release the brake (it is off in every car-day build, and the gating is airtight); a dev-profile build turns a debug check into a live panic while driving; a reversed calibration (`min` over `max`) would boot-loop | `link.rs:76-99`, `bench-core/src/controls.rs:594` | The firmware prints its build profile and features; the first check refuses a dev build | R |

Done well here: after any stop the RC's left stick must leave where it was before it drives
again; the watchdog is fed from the control loop itself; no ESP32 pin drives an actuator at
reset; the e-stop input is fail-safe by design (but switched off, its pin a guess); the
direction pin moves only with the throttle at 0.

### The planner and the behaviour rules (new)

The pass into the oncoming lane is the most serious thing the second round found.

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **The pass pulls out on "nothing seen within 30 m".** The gap test wants the oncoming lane clear for the pass's time plus 2 s, but only counts things the tracker lists, and the tracker's cubes stop 30 m out. An oncoming car at 5 m/s, 22 s away, is 110 m out. Nothing compares the sight needed with the sight there is. The test also assumes the pass is driven at 1 m/s or more; at the car's 0.3 m/s cap it takes three times as long | `behaviour-core/src/paths.rs:574-585,692-711`, `nav2.yaml:341` | **No pass into an oncoming lane by itself this year**: stop behind, say why, a person approves. Or refuse unless the sight distance covers the pass at the road's speed limit | ✔ |
| 2 | **A pass has no abort.** Once 1 m out of its lane the oncoming check is dropped on purpose. What is left is the moving hold, which stops the car where it is: head-on in the oncoming lane | `behaviour-node/src/main.rs:1084-1104`, `machine.rs:676-683` | States for a pass: before, beside (finish or tuck in), returning. No hold inside a conflict zone | R |
| 3 | **An unknown cell under the car's outline hides lethal cells.** The check keeps the highest cost: unknown is 255, lethal 254. Once one unknown cell is under the outline, a wall under the same outline no longer blocks (`allow_unknown: true`). Carried over from Nav2 in the port | `lattice-planner/src/collision.rs:282-318`, `nav2.yaml:387,418` | Track lethal and unknown apart; lethal always blocks. A test with both on one outline | ✔ |
| 4 | **The costmap forgets a low thing as the car closes on it.** Clearing is flat: a ray to a far point frees every cell on the way, whatever its height. Inside the lidar's blind cone the beams pass over a 0.6 m box and erase its mark; the next replan runs through it. With row 1.1, neither the stop zone nor the planner knows it is there | `costmap/src/obstacle.rs:244-283`, `nav2.yaml:208-220` | Don't clear a mark inside the blind radius unless a sensor that sees that height says it is empty | R |
| 5 | **At junctions the car looks 3 s ahead, however long it needs to cross.** After the 2 s stand at a stop line the only test is the moving hold (3 s, 10 m). At 0.3 m/s an 8 m junction takes 27 s. A cross car beyond 30 m is unseen; the hold then stops the car inside the junction. `gives_way_to` is stored and not used | `paths.rs:409-420`, `stop_lines.rs:223-231` | Gap = the time to clear the junction at the real speed, plus a margin | R |
| 6 | **"Coming towards us" is measured on the car's heading, not the road's.** Round a 70° bend an oncoming car's closing speed reads a third of the truth; past 78° it isn't "oncoming" at all | `paths.rs:645-647,697-709` | Project the speed on the road's heading where the thing is | ✔ |
| 7 | **"Unsure" is coded as "coming at 1 m/s"**, not as "wait". A new track 28 m out doing 6 m/s is given 1 m/s for its first 1.5-2 s | `paths.rs:650-656` | An unsure thing in the oncoming lane is a hold | ✔ |
| 8 | **Path rounding isn't checked against the car's outline.** Smoothing runs after the collision check and tests only the cell under the rear axle; the bumper is 1.72 m ahead of it | `lattice-planner/src/smoother.rs:46-52,140-144` | Check every pose of the path that is published, whatever made it | R |
| 9 | **A queue that crawled, then stopped, is "in the way" after 2 s**, and gets passed. So is a car stopped for a person it hides. "Moved" needs 0.8 m/s for 1 s | `traffic.rs:417-433` | A vehicle seen moving at all stays traffic. Never pass a vehicle-shaped thing without a person's OK, nor anything near a crossing | R |
| 10 | **A person the camera hasn't named gets no reach circle for 1.5 s** (2-3 m of walking); the rule assumes 0.5 s | `people.rs:65-72`, `paths.rs:302-310` | Person-shaped and unnamed counts as a walker | R |
| 11 | **Something that stays in front of the bumper can end in a blind reverse of 4-5 m** (suspected): while the stop zone says STOP, a failed attempt picks the back-up first | `navigator/src/machine.rs:474-490,633-673` | Held by STOP means wait and ask. Back up only on a person's press, or with a rear near sensor | R |
| 12 | Smaller: a named person standing within about 2.6 m of the lane's centre stops the car for good, and the simulator's "person" is an unnamed post, so this was never tested; a replan from the oncoming lane mid-pass falls to the lattice (suspected); a goal "succeeds" when the follower finishes its path, wherever the path ends; following a moving lead, a parked thing nearer than the lead gets no stop (suspected); `fits_driving(...).unwrap_or(true)` turns a checker error into "fits" | `people.rs:125-138`, `lane.rs:589-603,1190,1220` | | R |

Done well here: the behaviour's cap only ever slows and never clears a lock; the traffic
rule waits by default; the search returns an error on a timeout, never half a path; the
planner plans so that the stop zone won't trip; every navigator stage has a deadline.

### The web page, the HUD and the car's tools (new)

The HTTP server is sound (axum, strict input checks, no path traversal found, no shell).

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **The Hall's held moves drive on the ground with no obstacle stop.** STRAIGHT (0.3 m/s) and the profile (to 0.5 m/s) use the buttons slot (45), which the sensor lock and the stop zone don't hold. The page's own rules check the e-stop, NDT against AMCL, 8 m, takeover and runaway; nothing about what is in front | `twist_mux.yaml:42-47`, `web-app/src/places.rs:1295-1348` | The held moves through the stop zone, or `still_ok` needs a fresh, clear stop-zone state | ✔ |
| 2 | **The held move's beat has no owner and no order.** Each beat is its own POST, timed on arrival. WiFi stalls, beats queue, the person lets go: when the link returns the queued beats look fresh and the car restarts for a burst. Two phones: one lets go, the other holds, the car keeps going | `web/index.html:1015-1027`, `places.rs:1044-1110` | One WebSocket per hold (close = let go), or a hold id and a sequence on each beat | R |
| 3 | **The page's E-STOP is one silent POST**, queued for the busy feed thread, with no retry and no "not sent" | `index.html:1014,1376`, `main.rs:2391-2396` | The handler sets the e-stop itself. The page retries until it sees E-STOP ON | R |
| 4 | **File and process work blocks the thread that sends commands and the e-stop**: `df` every 2 s, bag folders parsed every 5 s, the bakes run inline. A 0.5 s stall is twist_mux's whole timeout | `places.rs:1413`, `record.rs:216,644`, `process.rs:456` | A worker thread for files and processes | R |
| 5 | **REC checks the disk only at the start.** Free space is read again but never acted on; closing the tab doesn't stop it. The bags are on the disk the stack runs from | `record.rs:522-526,641-645` | Stop under a floor (5 GB). A longest time. REC shown on every tab | R |
| 6 | **"Parked only" has two holes.** WHAT CAN IT DO? runs `cargo run --release` on the Orin with no parked check; and a source of Unknown counts as parked | `process.rs:135-138,374-384` | Both behind the parked rule. `car-fit` prebuilt in the kit | R |
| 7 | Smaller: recorders and jobs outlive a killed page (two more pre-roll recorders on restart); no time limits or connection cap in the HTTP server (suspected); the recorders' output is piped and never read; `survey_car.sh` accepts a new host key and then hands it the password (the password itself never touches a disk or a command line); any client can restart AMCL at NDT's pose; WHEELS IN THE AIR is a toggle; `pixi run esp flash` has none of the walk's guards (no port, no backup); the GPS udev rule matches any u-blox, and the devices are world-writable | `places.rs:952-964,1034`, `lab.rs:605-611`, `tools/esp32.sh:154-158`, `tools/udev/99-aav.rules` | | R |

Done well here: the HUD's heartbeat counts frames really drawn; the hardware panel's GO is
polled state, so a lost key-up can't leave it on; the watch-only screens have no publisher
at all; every name from a request reaches a process as one argument, never a shell.

### The last corrections from the second reader

| Row | Verdict | What changes |
|---|---|---|
| 3.6, node glue untested | overstated | Only the stop zone's node has no process test at all. The MPC, the navigator and the CAN bridge are started by tests in other packages, but none tests a silent or stale input |
| 3.7, the vectors | confirmed | The CAN codec is also checked against the DBC's text and the CRC's published check value, by our own parser |
| 3.8, drop-in | first half wrong | Rate, frame and reliability are checked for 11 sensor streams by `pixi run drop-in`: a hand run, never in CI, and never stamps |
| 5.3, two stacks | confirmed | `docs/car-computer-upgrade.md:150` says `pixi run car orin` (1.0 m/s) beside a service it has just confirmed is running |
| 5.5, recording | overstated | The mapping mode saves the commit and checks the disk; the web REC refuses under 20 GB at the start. Plain `record.sh` does neither, and nothing saves the launch arguments |
| 5.6, the heartbeat over WiFi | confirmed | The 100 ms is compiled into the firmware: changing it is a reflash. Whether the Pi is still on WiFi isn't known (the comment is from 21 Nov) |
| 6, the "reached" latch | narrow | Needs a new goal while the car sits within 1 m of the old one and over 0.75 rad off its heading |
| 6, the direction flip | partly | People's slots get a 1 s hold in ego, and navigation holds at a cusp. Other programs can still flip the pin while the car rolls, with no brake on that tick |
| 6, the I2C latch | "nothing kept" is wrong | The USB log names the device and the flags. But a driver fault has no sticky bit, so the latched state itself can read `faults=0x0000` |
| 6, a frozen GPS | partly | Caught indirectly after about 10 s of driving, by the wheels-against-GPS check. A frozen picture on the car's stream cameras passes |
| 6, back-up line, lost RC page, `car_kit.sh`, `archive/` | confirmed | The navigator's comment "checking the costmap as it goes" is wrong: the MPC reads no costmap |

### The rest of pose and perception (new)

| # | Finding | Where | Change | Mark |
|---|---|---|---|---|
| 1 | **A dead rear camera is hidden by a live front one.** Every camera's obstacle points go out as one cloud, stamped with the newest picture from any camera. The stop zone checks one stamp per source. The rear camera is what allows reversing | `ground-core/src/lib.rs:290-312`, `car.launch.py:1222-1226` | One stop-zone source per camera. "Silent" must never read as "empty" | R |
| 2 | **The lane pose can push the global pose sideways by up to 1.5 m**, and can lock onto the next lane. With one line seen the width check is skipped. Its gates compare against the filter it feeds. The paint mask takes a kerb top or a sunlit strip for a line. Whether it is on by default on the car wasn't rechecked | `lane-fix/src/lib.rs:89,267,379-393`, `ekf_global_lane.yaml` | Off on the car until scored on real pictures. Gate against a GPS-only pose | R |
| 3 | **The radar has a hole right at the bumper.** Points nearer than 0.2 m from the radar are dropped as clutter. With row 1.1, a person against the front bumper at the start is seen by nothing | `nav2.yaml:529`, `vehicle.yaml:199` | No first motion unless the near field was seen clear, or a person confirms. Measure with a 0.8 m box at 0.1 to 0.5 m | R |
| 4 | **Every radar frame goes out one frame late, stamped "now"**: a frame is cut only when the next one starts, 100 ms on | `ti-mmwave/src/lib.rs:418-424`, `pcl_pub.rs:67` | Cut by the header's length. Stamp at the first byte | R |
| 5 | **The simulator's costmap is fed by something the car can't select.** The sim's default is the one voxel map (its own motion correction and ray clearing); `car.launch.py` has no `voxel_map` argument, though two doc pages name it. "Drives round the cone" in the sim says nothing about the car's feed | `sim.launch.py:891`, `docs/arch-perception.md` | Run the obstacle checks on the car's feed, or give the car the switch and pick one | ✔ |
| 6 | **The kerb memory is never reset**, and uses a pose with no age. Its `clear()` ("odometry jumped") is never called. After the local EKF restarts, held kerbs sit in the wrong place, and those inside the blind circle never age: a phantom kerb holds the car until the node restarts | `voxels/src/memory.rs:184,266-270` | Call `clear()` on a jump or stale odometry. Go silent when the odometry is old | ✔ |
| 7 | **The camera's distance assumes a flat road and a fixed mount.** The nose dips 2° under braking: a person at 10 m reads 13 m, past `max_range`, and is dropped just as the car brakes for them. Hidden feet always read too far | `ground-core/src/lib.rs:160-218` | Use the body's pitch. Clamp to `max_range`, don't drop. Better: the camera gives a bearing, the lidar or radar the range | R |
| 8 | **The camera stream has no stall rule.** If the camera Pi loses power, ffmpeg can block for ever (suspected); the watchdog sees the silence, but the camera never comes back without a restart. After a stall, buffered pictures arrive in a burst stamped as 60 ms old | `stream-core/src/reader.rs`, `decoders.rs:204-250` | Restart the decoder after 2 s with no frame. Stamps from the stream's own time | R |
| 9 | **A change of slope becomes a wall.** One plane is fitted from 2 to 20 m; at the start of a ramp the fit fails, the road is taken as flat, and ground 0.3 m up is an obstacle. It fails safe, and will end test drives on any campus hill | `voxels/src/lib.rs:114,123,476-497` | A ground height per range, not one plane. "Road not fitted" as a reason to go slow | R |
| 10 | Smaller: the radar driver exits on a USB glitch and nothing restarts it (its README says a respawn does; the launch has none); its config file's header disagrees with its commands; its axes were never checked on the car; the GPS heading trusts a wheel sign that may be the command's; NDT calls a failed line search "converged" and loads map chunks inside its cloud callback; `gps_guard` doesn't hold back a jump, though `docs/arch-pose.md` says so; two parsers take a size from their input unchecked; `vehicle.yaml`'s front bumper (1.72 m) is behind the front tyres (1.79 m) and the radar (1.74 m) | `pcl_pub.rs:296,315`, `sensors.launch.py:194-203`, `ndt-core/src/matcher.rs:251`, `vehicle.yaml:26-53,199` | | R |

Done well here: the TI radar parser is bounds-checked throughout; NDT's maths matches the
paper, with damping and a line search; the IMU chain claims no absolute yaw; the NTRIP
client has a stall timeout and never logs its credentials; the map files' readers check
every count before allocating.

### What round two changes in the order of work (section 8)

| Add | Where |
|---|---|
| **No pass into the oncoming lane by itself** (`lane_pass:=false` on roads) until the sight distance is checked: before any drive on a road | the planner, rows 1-2, 6-7, 9 |
| **Lethal beats unknown** in the collision check; check the published path against the outline | the planner, rows 3, 8 |
| **A real brake in open mode**, and no ground driving on version 2 frames until speed against throttle is measured | the firmware, rows 1-2 |
| **The gate to the real car as an allow-list** | the gate, rows 1-2 |
| **Any contact fails a run**; score the car's corners, with `vehicle.yaml`'s outline | the scores, rows 1, 3, 4 |
| **The Hall's held moves under the stop zone**, with one owner per hold | the web page, rows 1-2 |
| On the bench, with the hardware lead: the RC's failsafe, the Jrks' own timeouts and limits, the brake's end and holding current | the firmware, rows 4-6, 10 |

### Not done: two experiments worth running

Reading can't answer these; they need builds and the simulator.

| Experiment | What it tells us |
|---|---|
| The hidden-car sweep (section 3, row 1) on the s-course, the obstacle and pass-wait | how wrong the car model may be before the car stops tracking or stopping |
| Mutation tests (`cargo-mutants`) on the five safety cores | whether the safety tests would notice a changed timeout or comparison |

## Not covered

- Nothing was run: every finding is from reading. Rows marked R or ◐ should be read again
  before code changes on them.
- Not read: the lattice planner's search, the behaviour's rule tables, AMCL's filter, the
  lane finders, the camera renderer, the Pico boards, the screens (about a third of the
  Rust).
- twist_mux's own source (its lock rules are taken from our YAML's comments).
- Timing on the Orin, the ESP32's reboot time, and how often a heartbeat gap happens: they
  need the hardware.
- The git history wasn't searched for secrets; the tracked tree outside `archive/` is
  clean.
