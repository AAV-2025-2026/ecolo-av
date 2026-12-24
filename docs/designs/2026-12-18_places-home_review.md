# Review: Places as the home

* **Design:** [2026-12-18_places-home.md](2026-12-18_places-home.md)
* **Reviewer:** an independent design review (EGM's design critic), 18 Dec, on the draft
  with Ben's PH1-PH3 answers (those were not up for review)

## Findings, and what changed

| # | Severity | Finding | Folded in |
|---|---|---|---|
| H1 | high | Numbers taken with no person feed ego, the MPC and the stopping law: a too-short brake lag shrinks stopping distances, a lock loosened without anyone touching it | [Taking](2026-12-18_places-home.md#the-checks): check 5, the **stop check**: the fitted car must not stop later than the old one in the same loaded stop. A data check, not a person's view |
| H2 | high | Sim against real didn't say where the commands are replayed. `replay_commands.sh` moves whatever shares the domain: on the Orin, the car. Open-loop paths drift | [Sim against real](2026-12-18_places-home.md#sim-against-real): in one process, no ROS (`car-model` fed the bag's actuator commands from the recorded start). Speed, steering, pitch and roll over time; the path only over 5 s windows |
| H3 | high | "Parked" undefined; the job left in charge of stopping itself | [Parked](2026-12-18_places-home.md#parked): source REAL, speed under 0.05 m/s for 10 s, no driver sending. The page stops the job by its process group the moment any of these breaks; GO, RUN ALL and the pedals refuse while a job runs |
| H4 | high | `vehicle.yaml` is in git and read at launch: rewriting it on the Orin is not seen until a relaunch, and the history needs a home | [Versions](2026-12-18_places-home.md#versions): `vehicle.yaml` stays the one place; the old block is kept in `config/versions/<stamp>/` with its bag and scores; new numbers count from the next launch; the page says so; the change goes into git like any other (a pull request) |
| H5 | high | The checks had no numbers, and "closer than the old" is scored on the runs that were fitted, so it always passes | [The checks](2026-12-18_places-home.md#the-checks): numbers for each, and a **held-out run**: fit on runs 1-2, judge on run 3 |
| M6 | medium | The pre-roll's memory and mechanism unsaid: 10 s of lidar is about 90 MB; rosbag2's snapshot has one byte cap for all topics | [④ Record](2026-12-18_places-home.md#④-record): two snapshot recorders (small topics, 64 MB; lidar and compressed cameras, 256 MB), started by the page; lost if the page restarts (it says so) |
| M7 | medium | `aav_scripted` drives one speed profile; the car's test drivers wait for a person before each test; RUN ALL chained them | [RUN ALL](2026-12-18_places-home.md#run-all): on the real car, a NEXT press (area clear) before each test, GO held, as today. In Ravensim it runs straight through |
| M8 | medium | Step 5's checks need 5b's replay | [Steps](2026-12-18_places-home.md#steps): step 5 is the jobs and the fits; the checks and taking move to 5b |
| M9 | medium | "Any parking lot" has no geofence | [Test track](2026-12-18_places-home.md#each-place): ① Map makes its area first; ③ stays grey until then (the Places tab's rule) |
| M10 | medium | The Lab car is on stands: it can't "go round" | [① Map](2026-12-18_places-home.md#①-map-see-what-you-record): in the Lab a pass is a still recording, people moved between passes |
| M11 | medium | "Low priority" limits neither memory nor the GPU; KISS-SLAM is not proven on the Orin | [⑤ Process](2026-12-18_places-home.md#⑤-process): car-fit on the Orin (`nice`, one at a time); the joiner's BAKE stays laptop-only until it is tried on the Orin |
| M12 | medium | The Lot's Real/Virtual switch and the ladder's virtual tests vanished without a word | [Each place](2026-12-18_places-home.md#each-place): the Test track keeps a Real / Virtual switch |
| L13 | low | MARK's carrier unsaid | `/system/record/mark` (`std_msgs/String`), in the contract, in the bag and in `recording.yaml` |
| L14 | low | No disk floor number | 20 GB |
| L15 | low | REC's stop unsaid | SIGINT to its process group (the recorders ignore TERM) |

## What this changes of Ben's decisions

| Ben said | Now | Why |
|---|---|---|
| "a person only starts it" (RUN ALL) | on the **real** car, a NEXT press (area clear) before each test; Ravensim runs straight through | today's rule that a test waits for a person; the Lab's and the hall's rules stay |
| numbers taken by the data's checks | the same, plus a **stop check** | a data check, not an opinion: the fitted car may not stop later than the old |
| the Orin bakes while parked | car-fit there, yes; the joiner's BAKE when tried on the Orin | KISS-SLAM's memory is unknown there |
