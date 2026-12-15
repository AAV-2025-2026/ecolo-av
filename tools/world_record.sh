#!/usr/bin/env bash
# Record the world domain (the peer-to-peer world, step 7): every peer's bodies and notes,
# /world/bodies and /world/peers, into bags/world-<time> (MCAP). Each car's own bag
# (tools/record.sh) holds what that car heard (/world/virtual/bodies); this one holds the
# whole world, as a watcher hears it. Only listens.
#
#   pixi run world-record                 # the world domain on this computer only
#   pixi run world-record --subnet        # the world domain on the network (101 only)
#   AAV_WORLD_DOMAIN=194 pixi run world-record   # another world domain (a test's)
set -euo pipefail
cd "$(dirname "$0")/.."
local_flag=(--local)
if [[ "${1:-}" == "--subnet" ]]; then
  local_flag=()
  shift
fi
out="${1:-bags/world-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$(dirname "$out")"
export ROS_DOMAIN_ID="${AAV_WORLD_DOMAIN:-101}"
exec tools/ros.sh ${local_flag[@]+"${local_flag[@]}"} ros2 bag record -s mcap -o "$out" \
  /world/bodies /world/peers
