# Review: the Places tab design

* **Design:** `2026-12-13_places-tab.md`
* **Date:** 2026-12-14
* **Reviews:** design and safety; codebase accuracy; structure and style
* **Checked against:** the Lab page being built (branch `lab-page`, not yet committed)

## Verdict

**Ready to build, after the fixes below (now folded in).** The plan is sound and Ben's
13 Dec decisions stand. The weak part was safety on the **direct ESP32 route**: the doc
said "nothing changes", but that route skips twist_mux, ego, the output gate and the bag.
The doc now gives each route its own locks, and six open questions have a recommended
answer each.

## Design and safety

| # | Sev | Finding | Fix in the design |
|---|---|---|---|
| D1 | high | "Safety: nothing changes" claimed twist_mux, ego and the gate sit between every button and the car; the direct ESP32 route skips them | the Safety table now has two columns: ROS route and direct route |
| D2 | high | the ESP32 can't see `/system/source`, so it can't know it is on stands | open question 2: a firmware stands flag, set by the hardware lead |
| D3 | high | "ESP32 ignores ROS's driving" could also drop ROS's brake and e-stop | only throttle and steering are ignored; ROS's stops always win |
| D4 | high | "no heartbeat from anyone": an old tab keeps another person's press alive | any page's let go or STOP ends every press; per-page heartbeats are open question 5 |
| D5 | med | the direct route's 1 s heartbeat against the Drive tab's 0.2 s | open question 4 (Ben's 1 s kept) |
| D6 | med | re-pressing beats the 2 s cap | the firmware keeps a rest between presses; open question 6 |
| D7 | med | the Orin page can't record what other pages send straight to the ESP32 | the ESP32 echoes every accepted command; the Orin page records the echo |
| D8 | med | brake "any level" and "capped level" disagree | brake = ego's standing hold at speed 0 today; fixed levels with the Rust ESP32 |
| D9 | low | Save "writes the ESP32's settings", but the 2025-26 firmware can't | a table: today a file and the record; later the settings |
| D10 | low | the Hall run only checked NDT's fit before it starts | the held run stops when the fit drops mid-run |
| D11 | med | `/system/source` STANDS: the real car never announces it | the real car's pedals need `car.launch.py stands:=true`; open question 3 |

## Codebase accuracy

| Claim | Was | Now |
|---|---|---|
| tab picture "Car, Drive, Tests, Places, Views, Nodes" | wrong | Car, Hops, Nodes, ROS, Drive, Parts, Views, Tests, Places |
| hallway = "ladder rungs 2-3" | wrong | not a rung; rungs 2-5 reuse its maths |
| AMCL beside NDT on the hall | only in Ravensim | `aav_amcl` needs a car switch, a 2D map, a start pose (new work row) |
| NDT's fit score | unnamed | `score_per_point`, floor `min_score_per_point` 2.0 |
| pills by kind are new work | already built (`pill.rs`, 13 Dec) | removed from "What is new" |
| map subtraction is new | partly built (`things_background`) | new is only the scene's `cells/` |
| stands rules "0.3 m/s cap" in panel-core | the gate refuses REAL on stands today | the pedal mode is described beside the gate |
| writes "only through routes that exist" | the web page has no calibration or scripted-driver writer | each is new work, behind `lab:=` |
| `steering_calibration` contract change | note only | `pub:` adds `web` too |
| `places.rs` | the builder named it `lab.rs` | `lab.rs`, `lab_ros.rs` |
| `passes.py` bakes still passes | it takes ICP-aligned drives | new glue noted |
| the lease | Ben dropped it (13 Dec) | the leftover word in "Before the Rust ESP32" fixed |

Checked true: `tools/record.sh`, `map_area.py`, `record_drive.py`, `lots.yaml` (12 lots),
`courses.py`, `course_run.py`, `car-test --hallway`, `ladder.rs` process groups,
`web-app --esp32`, `esp32-umod`, `maps/places/`, `/drivers/buttons/cmd_vel`,
`steer_cal`, `legacy.yaml`'s `steering_calibration`, the Drive tab's 50 ms GO, TODO 49b,
the virtual ESP32's limp, jog and lock to lock.

## Structure and style

| Finding | Fix |
|---|---|
| the Lot table had a 4-cell row under 3 columns | the tools moved into the cell |
| the open questions were one line | now a table, each with a recommended answer |
| the contract change was a paragraph | now a table, one row a topic |
| Save's two cases were in one sentence | now a small table |

## The Lab page being built (for its builder)

Passed on separately; summary here so the design and code meet.

| Sev | Where | Finding |
|---|---|---|
| high | `lab.rs` `pedal_step`, the cap check | no fresh throttle reading = the cap check passes (fails open) |
| med | `lab.rs` `let_go` / `pedal_beat` | a new press right after a let-go starts a fresh 2 s: no rest |
| med | `main.rs` `lab_reply` | ignores `car=`, unlike the Drive tab's 403 |
| med | `index.html` Places section | no E-STOP on the page; the Drive tab's needs `drive:=` |
| med | `main.rs` `--lab` | turns on publishing without `--drive`: the README's "reads only unless --drive" needs `--lab` added |
| low | `lab.rs` pass save | a failed pass file write is dropped silently |
