#!/usr/bin/env bash
# Drive a recorded drive again: play the bag's /control/cmd_vel (what ego obeyed last time)
# into twist_mux as /drivers/replay/cmd_vel (priority 40). The joystick still outranks it and
# /safety/estop still stops it. Open loop: the car will drift from the original path.
#
# usage: tools/replay_commands.sh <bag directory> [extra ros2 bag play args, e.g. --rate 0.5]
#
# ego and twist_mux judge freshness by arrival time, so the bag's old stamps are fine.
#
# It drives whatever car shares this ROS domain, above the obstacle locks (the stop zone and
# the sensor watchdog hold only navigation), so it asks first: a person types `replay`
# (audit 23 Dec). `--loop` is refused: a replay ends.
set -euo pipefail
bag="${1:?usage: tools/replay_commands.sh <bag> [ros2 bag play args]}"
shift
for a in "$@"; do
  case "$a" in
    -l|--loop) echo "refused: $a (a replay drives once, then ends)" >&2; exit 1 ;;
  esac
done
echo "This drives the car on ROS domain ${ROS_DOMAIN_ID:-0} from $bag, open loop, with no" >&2
echo "obstacle stop. The joystick and the e-stop still win. Type replay to go on:" >&2
read -r word
[[ "$word" == replay ]] || { echo "not replayed" >&2; exit 1; }
exec ros2 bag play "$bag" --topics /control/cmd_vel --remap /control/cmd_vel:=/drivers/replay/cmd_vel "$@"
