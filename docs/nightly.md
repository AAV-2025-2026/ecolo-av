# Nightly driving scores

The same drives every night, one row a run, and a graph of every night so far.
**Scores, not gates** (Ben, 19 Nov): a bad night is a row, never a failed build.

## What it runs

| Test | Runs | Scored by |
|---|---|---|
| `s-course` | `pixi run course s-course` | gates passed, time, the closest cone |
| `s-course-walker` | `pixi run course s-course-walker` | the same, with a person crossing |
| `parked-car` | `pixi run sim-check --parked-car-only` | named a vehicle, the clearance, round it or stopped, its box |

Each test 3 times, one run at a time. A run starts only when the computer's 1-minute load
is under 6 (it waits up to 30 min, then runs anyway and writes the load down). Each run is
on this computer only (`tools/ros.sh --local`), on a ROS domain of its own, in its own
process group.

## Run it

```sh
pixi run nightly                   # 3 tests x 3 runs: about 20 minutes
pixi run nightly --runs 1          # once each
pixi run nightly --tests parked-car
pixi run nightly --graph           # only draw the graph again
```

## What it writes

Into `~/aav-tests/nightly/` (never into git):

| File | Holds |
|---|---|
| `scores.csv` | one row a run, added to every night |
| `scores.png` | the graph: a row a test; passes a night, each run's time, its closest |
| `<date>/<time>-<test>-<n>/` | that run's own files and `print.log` |

Each row also goes into the one store of results, `~/aav-tests/results/<computer>.jsonl`
([results website](designs/2026-12-21_results-website.md)), beside every other test's runs.

After the drives (21 Dec): the benchmarks every night (`tools/benchmark.sh`), and on Sundays
the profile of the s-course (`tools/profile_run.py`). Both add their runs to the store, for
the Tests tab's Performance page. `--no-extras`: the drives only.

The columns of `scores.csv`:

| Column | Means |
|---|---|
| `date`, `commit` | when, and the commit (`+`: with changes not committed) |
| `test`, `run` | which test; 1, 2, 3 that night |
| `passed` | `1`, `0`, or empty: no score (the run could not be made) |
| `gates` | a course: `5/5`; the parked car: `named` or `not named` |
| `time_s` | a course: start to the last gate |
| `closest_m` | a course: the nearest cone; the parked car: our body to its body |
| `box_m` | the parked car: its box's longest side once named |
| `cpu_pct`, `mem_mb` | this workspace's programs: mean % of one core, peak MB |
| `load`, `wall_s`, `note` | the load at the start, how long it took, why no score |

In the graph a filled dot passed and a hollow dot failed.

## Every night on a Mac (launchd)

An example only: **it is not installed**. Save it as
`~/Library/LaunchAgents/ca.carleton.aav.nightly.plist`, change the two paths to your
checkout and your `pixi`, then load it.

```xml
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN"
  "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key>
  <string>ca.carleton.aav.nightly</string>
  <key>WorkingDirectory</key>
  <string>/Users/YOU/Code/ecolo-av</string>
  <key>ProgramArguments</key>
  <array>
    <string>/Users/YOU/.pixi/bin/pixi</string>
    <string>run</string>
    <string>nightly</string>
  </array>
  <!-- 2:30 every night -->
  <key>StartCalendarInterval</key>
  <dict>
    <key>Hour</key><integer>2</integer>
    <key>Minute</key><integer>30</integer>
  </dict>
  <key>StandardOutPath</key>
  <string>/tmp/aav-nightly.log</string>
  <key>StandardErrorPath</key>
  <string>/tmp/aav-nightly.log</string>
</dict>
</plist>
```

```sh
launchctl load ~/Library/LaunchAgents/ca.carleton.aav.nightly.plist     # start
launchctl start ca.carleton.aav.nightly                                 # one run now
launchctl unload ~/Library/LaunchAgents/ca.carleton.aav.nightly.plist   # stop
```

| Mind | Why |
|---|---|
| the Mac must be awake | launchd runs a missed time when the Mac wakes; or keep it awake (`caffeinate`, or Energy settings) |
| nothing else heavy that night | a busy computer moves the scores; the run waits for a load under 6 |
| it runs the checkout as it is | `git pull` first if you want main's scores; the commit is in each row |
| one helper at a time | don't run it beside a full `pixi run test` or a league |

## The first night (17 Dec, by hand)

On `61a62d2eb`, Ben's MacBook, nothing else running:

| Test | Passed | Numbers |
|---|---|---|
| `s-course` | **0 of 3** | 0 of 5 gates each, 395-491 s: the car wandered in loops, then "the car doesn't fit at the start" |
| `s-course-walker` | **0 of 3** | 0 of 5 gates, 600 s each (no end) |
| `parked-car` | 3 of 3 | named, round it, 0.79, 1.25, 1.16 m clear |

**It found a regression on its first night.** The courses run the virtual car with the
ESP32 in the loop (`setup:=car`, `esp32:=true`); since 17 Dec that stand-in is the Rust
one (`virtual_esp32`). The same course with `--launch esp32:=false` passed at once (5 of
5 gates, 119 s, 3.11 m from the cones), as all the courses did on 17 Dec with the
Python stand-in. So the Rust ESP32 stand-in, not the courses: TODO 10a.

## Read it

- A **pass rate** that falls, night to night: something broke. Look at that night's
  `print.log`.
- A **time** that grows, or a **closest** that shrinks, while still passing: worth a look
  before it fails.
- One bad run among good ones: the simulator's noise. Three bad runs: real.
