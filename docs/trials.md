# Trials: a challenger beside the champion

A **trial** is a new algorithm that runs **beside** today's default, chosen at launch, and
is **scored on the same routes**. It becomes the default only once it wins (Ben, 29 Oct).

**The current list of areas, champions and challengers, and how they are scored, is
[The league](league.md).** This page keeps the commands and the fair-scoring rules for
localizers.

| You want | Go to |
|---|---|
| Which algorithm leads each area, and its challengers | [The league](league.md) |
| The latest scores (2 Dec) | [League results, 2 Dec](league-results-2026-12-02.md) |
| Every trial's dated results (29 Oct-15 Nov, most in Gazebo inside Nav2) | [The trials' log](history/trials-log.md) |
| The followers | [MPPI that knows the lag](mppi.md), [the one MPC](../ros/control/aav_mpc/README.md) |
| The first design | [`designs/2026-10-29_trials.md`](designs/2026-10-29_trials.md) |

## Run it

```bash
pixi run virtualcar world:=test_lot tracker:=mpc                # watch the one MPC
pixi run virtualcar world:=test_lot amcl:=true                         # AMCL beside the EKF
pixi run measure controllers --trackers mppi mpc --runs 3
pixi run measure controllers --amcl                              # score AMCL too
pixi run ndt-map drive                                          # NDT's map, once (~6 min)
pixi run measure controllers --amcl --ndt                        # score NDT beside AMCL
pixi run measure controllers --ndt-ekf --runs 3 --tours lot      # NDT into the global EKF
pixi run sim-check --lidar-obstacle --voxels                     # the cubes stop for a post?
pixi run measure controllers --voxels --tours lot                 # the lot tour on cubes
```

| Localizer trial | Scored against | Switch |
|---|---|---|
| AMCL (ours in Rust, `aav_amcl`) | the global EKF | `amcl:=true` |
| NDT on a saved lidar map | the global EKF, and AMCL | `ndt:=true` (after `pixi run ndt-map drive`) |
| NDT's pose into the global EKF | the global EKF on GPS alone | `ndt_ekf:=true` (`pose:=ndt_ekf`) |
| The lidar as 0.25 m cubes (`aav_voxels_py`) | the flat scan | `voxels:=true` |

## Scoring a localizer fairly

| Number | Why |
|---|---|
| off: mean, worst; heading worst | each pose against the truth at its own stamp |
| the same on one 10 Hz grid (each pose held until the next) | one that publishes more often isn't scored on more samples |
| time over 1 m off, or no pose yet; the longest stretch | lost, and how long it took to recover |
| NDT: share of clouds that gave a pose; each match's wall-clock time | simulated time can hide a slow match |

## Scoring an odometry fairly (KISS-ICP, ekf_local)

An odometry says only **how far the car moved**, in its own frame. So:

| Number | Why |
|---|---|
| lined up with the truth at its first pose (position and heading) | its frame starts anywhere |
| drift per 100 m driven: the last pose's gap, over the distance | the usual odometry number (KITTI's is a % of distance) |
| worst gap; heading off at the end | a drift that comes back still steered the car wrong |
| per leg, and over the whole tour | short legs flatter it |
| KISS-ICP's match time (wall clock) | simulated time hides a slow match |

The simulated lidar has **no sweep** (one instant per turn), so KISS-ICP's deskew does
nothing there; the car's VLP-16 has a `time` field, and its scans are smeared by the car's
motion.

## Before a winner goes on the car

- The simulator's map is perfect and its GPS noise simple: **AMCL feeds the EKF only after
  it also wins on a bag from the real lot.** On the car, slam_toolbox's map needs aligning
  to the GPS `map` frame first.
- AMCL publishes only after the car moves (`update_min_d`): parked, few samples.
- A follower must also pass the obstacle tours: MPPI reads the costmap, the one MPC keeps
  off things by its barriers.

## The GPS drifts: NDT's gate in the global EKF (6 Dec)

**Decided 14 Dec (Ben):** both are Ravensim's default: `ndt_gate:=wide` and the campus's
floor 1.3 (`worlds.CAMPUS_NDT_MIN_SCORE`). The car keeps the narrow gate until it is
scored on real drives.

With Ravensim's measured GPS (`sensor_noise:=measured`: a slow drift, about 1 m over
300 s), `ekf_global` sat 1.4-1.8 m off for about 100 s on the campus's route north, while
NDT was right to 5 cm. The real GPS drifts too.

### Why: two steps, from a bag of the run

| Step | Time | What happened |
|---|---|---|
| 1. NDT lost | 77 s | Near the roundabout NDT's score per point sits at 1.4-1.5, on the campus floor (1.5). Its fits were still right to 2 cm, but under the floor: LOST, 153 restarts. `ekf_global` had only the GPS, and followed its drift 1.1 m off |
| 2. NDT refused | 35 s | NDT came back right, 1.1 m from the filter. The filter, on the GPS alone, said it was sure to 0.19 m (it takes the GPS's drift as white noise and averages it away): 6 sigma, so the 5-sigma gate refused every fit (311 of 311) until the GPS drifted back |

The GPS was never refused (its gate is 10 sigma, its own sigma 1.04 m).
Tool: `gate_check.py` (in the run folder, below) puts each NDT fit and GPS position
against the filter's output and covariance, as robot_localization's gate does.

### The challengers

| Switch | Changes | Aims at |
|---|---|---|
| `ndt_gate:=wide` | NDT refused only past 20 sigma, not 5 (`ekf_global_ndt_wide.yaml`). NDT's own checks still hold back a poor fit | step 2 |
| `ndt_min_score:=1.3` | NDT's poor-fit floor on the campus, 1.3, not 1.5 | step 1 |
| both | | steps 1 and 2 |
| `pose_source:=ndt` | NDT leads, the GPS checks (TODO 210): the GPS kept out while NDT is trusted | both, in part |

### Scores

On their way (6 Dec): each against the default, on the same seeds, measured and plain.

## The diffusion planner (gone 13 Dec)

Its Orin trial is kept with the code in git: tag `save/diffusion-2026-12-13`.
