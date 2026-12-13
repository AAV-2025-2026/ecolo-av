#!/usr/bin/env bash
# The world sim (ros/view/aav_world; the digital twin, step 4): every car on one campus.
#
#   pixi run world                     # joins 42 (the real car, over the network, watch
#                                      # only) and 61-80 (virtual cars, this computer only)
#   pixi run world --domains 61,62     # only these domains
#   pixi run world --attach mppi-1     # attached to that car as soon as it is heard
#   pixi run world --pretend           # three pretend cars: no ROS, no build
#
# Any other arguments go to the program (--seconds S, --screenshot FILE, --cubes N).
# Not through tools/ros.sh --local: it must reach the real car's domain. Each domain's
# discovery range is set by the program itself, per domain (DQ5): the virtual cars'
# stay on this computer whatever this shell says.
# Needs pixi run build first (the message types), except with --pretend.
#
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

manifest=ros/view/aav_world/Cargo.toml

if [ ! -x ros/view/aav_world/target/release/aav_world ]; then
  echo "aav_world: the first time, cargo builds the window (Bevy): about 2-5 min" >&2
fi

for arg in "$@"; do
  if [ "$arg" = "--pretend" ]; then
    exec cargo run --release --manifest-path "$manifest" --bin aav_world -- "$@"
  fi
done
exec tools/ros.sh cargo run --release --manifest-path "$manifest" --features ros \
  --bin aav_world -- "$@"
