#!/usr/bin/env bash
# The hot paths timed with criterion (0.7, P4), so a slowdown shows the day it lands:
# one voxel-map cloud, an NDT match, the costmap's updates, the planner's legs, an MPC tick.
# criterion keeps each run in target/bench/criterion and says how far the next one moved
# ("change: ... Performance has regressed" or "improved"). Run it on a quiet computer,
# alone: two at once time each other. No ROS.
#
# usage: pixi run benchmark [voxel|ndt|costmap|planner|mpc]...   (none: all five)
#        pixi run benchmark mpc -- --save-baseline before         (criterion's own flags after --)
set -uo pipefail
cd "$(dirname "$0")/.."
root=$PWD

# name, folder (a Cargo workspace), package
BENCHES="
voxel ros/perception/aav_voxel_map voxel-map-core
ndt ros/pose/aav_ndt ndt-core
costmap ros/plan/aav_costmap costmap
planner ros/plan/aav_planner lattice-planner
mpc ros/control/aav_mpc mpc-core
"

names=()
while [[ $# -gt 0 && $1 != -- ]]; do
  if ! grep -q "^$1 " <<<"$BENCHES"; then
    echo "benchmark: no $1: voxel, ndt, costmap, planner, mpc" >&2
    exit 2
  fi
  names+=("$1"); shift
done
[[ ${1:-} == -- ]] && shift
[[ ${#names[@]} -eq 0 ]] && names=(voxel ndt costmap planner mpc)

export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-$root/target/bench}
failed=()
for name in "${names[@]}"; do
  read -r _ dir package <<<"$(grep "^$name " <<<"$BENCHES")"
  echo "== $name ($package)"
  (cd "$dir" && cargo bench --locked -q -p "$package" -- "$@") || failed+=("$name")
done
if [[ ${#failed[@]} -gt 0 ]]; then
  echo "benchmark: failed: ${failed[*]}" >&2
  exit 1
fi
