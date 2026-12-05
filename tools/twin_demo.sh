#!/usr/bin/env bash
# The digital twin in one command: two virtual cars, the world sim, and the views in a
# browser (twin steps 4, 5 and 8).
#
#   pixi run twin-demo                  # MPPI and the MPC, no cameras, each to its goal spot
#   pixi run twin-demo --cameras        # with the cameras (about 3 cores a car)
#   pixi run twin-demo mppi_lag mppi_lag  # other followers (docs/trials.md)
#   AAV_NO_OPEN=1 pixi run twin-demo    # no browser tabs (a test, a computer with no screen)
#
# What opens:
#   the world sim (a window)            every car on the campus; Attach rides with one
#   http://127.0.0.1:8781, :8782        each car's page: Car, Hops, ROS, Nodes, Parts, Drive
#   http://127.0.0.1:8790/views/        the views in the browser (Bevy, WebGL2), car 1's
#
# The first time it builds the browser views (pixi run web-views, 1-4 min) and the world
# sim (2-5 min). Needs pixi run build first. Every car stays on this computer
# (tools/ros.sh --local). Ctrl-C, or a SIGINT or SIGTERM to this script alone, stops
# everything it started, by process group; so does virtual_cars.py ending.
#
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

cameras=--no-cameras
followers=()
for arg in "$@"; do
  case "$arg" in
    --cameras) cameras= ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) followers+=("$arg") ;;
  esac
done
if [ ${#followers[@]} -eq 0 ]; then
  followers=(mppi_lag mpc_lag_rs)
fi
goal=87.7,-72.6,-1.18          # University Drive, from lot P4 (spot:=p4; the twin tests' route)
views_port=8790
dist=ros/hud/aav_web_views/dist

if [ ! -f install/setup.bash ]; then
  echo "twin-demo: not built yet: run 'pixi run build' first." >&2
  exit 1
fi
if [ ! -d maps/campus ]; then
  echo "twin-demo: no campus map yet: run 'pixi run campus' first." >&2
  exit 1
fi
if [ ! -f "$dist/index.html" ]; then
  echo "twin-demo: building the browser views the first time (pixi run web-views)" >&2
  pixi run web-views
fi

folder=$(mktemp -d "${TMPDIR:-/tmp}/aav-twin-demo.XXXXXX")
set -m                        # each background job in its own process group
pids=()                       # the cars (virtual_cars.py), the world sim, the views
tail_pid=
alive() {                     # is any process of these groups still running?
  local pid
  for pid in "$@"; do
    if kill -0 -- "-$pid" 2>/dev/null; then return 0; fi
  done
  return 1
}
stop() {
  trap - INT TERM EXIT
  echo
  echo "twin-demo: stopping (logs in $folder)"
  if [ -n "$tail_pid" ]; then kill -- "-$tail_pid" 2>/dev/null || true; fi
  for pid in "${pids[@]+"${pids[@]}"}"; do
    kill -INT -- "-$pid" 2>/dev/null || true
  done
  # virtual_cars.py stops each car by its own process group (SIGINT, SIGTERM, SIGKILL:
  # up to 27 s), so wait for it rather than leave a car behind.
  waited=0
  while [ $waited -lt 30 ] && alive "${pids[@]+"${pids[@]}"}"; do
    sleep 1; waited=$((waited + 1))
  done
  for sig in TERM KILL; do
    alive "${pids[@]+"${pids[@]}"}" || break
    for pid in "${pids[@]+"${pids[@]}"}"; do
      kill -"$sig" -- "-$pid" 2>/dev/null || true
    done
    sleep 3
  done
  echo "twin-demo: stopped"
}
# The trap runs at once only while bash waits in the `wait` builtin (below), not while a
# foreground command runs: so nothing long runs in the foreground.
trap 'stop; exit 130' INT
trap 'stop; exit 143' TERM
trap stop EXIT

echo "twin-demo: starting ${followers[*]} ($folder)"
# shellcheck disable=SC2086  # $cameras: empty or one flag
tools/ros.sh --local python3 tools/virtual_cars.py "${followers[@]}" $cameras \
  --goal "$goal" spot:=p4 > "$folder/virtualcars.log" 2>&1 &
pids+=($!)

# Each car's domain and log, from virtual_cars.py's lines.
waited=0
while [ "$(grep -c ' on domain ' "$folder/virtualcars.log" || true)" -lt ${#followers[@]} ]; do
  sleep 1; waited=$((waited + 1))
  if [ $waited -gt 60 ] || ! kill -0 "${pids[0]}" 2>/dev/null; then
    echo "twin-demo: the cars didn't start:" >&2; cat "$folder/virtualcars.log" >&2; exit 1
  fi
done
grep ' on domain ' "$folder/virtualcars.log"
first_domain=$(grep -m1 ' on domain ' "$folder/virtualcars.log" | sed -E 's/.* on domain ([0-9]+),.*/\1/')
logs=$(grep ' on domain ' "$folder/virtualcars.log" | sed -E 's/.*; log (.*)$/\1/')
domains=$(grep ' on domain ' "$folder/virtualcars.log" | sed -E 's/.* on domain ([0-9]+),.*/\1/' | paste -sd, -)

# The world sim and the views join the cars' domains only after each launch's domain check
# (a node already there makes a car refuse its domain: virtual_cars.py, launched()).
echo "twin-demo: waiting for every car to start (about 20 s)"
for log in $logs; do
  until grep -q 'process started with pid' "$log" 2>/dev/null; do
    sleep 1
    if ! kill -0 "${pids[0]}" 2>/dev/null; then
      echo "twin-demo: a car stopped: $log" >&2
      grep -m3 -E 'ERROR|not found' "$log" | cut -c1-300 >&2 || true
      if grep -q "package '.*' not found" "$log"; then
        echo "twin-demo: a package is missing: run 'pixi run build' (main has new ones), then again" >&2
      fi
      exit 1
    fi
  done
done
sleep 5

echo "twin-demo: the world sim (a window), domains $domains: these cars only, not the real car"
tools/world.sh --domains "$domains" > "$folder/world.log" 2>&1 &
pids+=($!)

echo "twin-demo: the views on http://127.0.0.1:$views_port/views/ (car 1, domain $first_domain)"
ROS_DOMAIN_ID=$first_domain tools/ros.sh --local ros2 run aav_hud aav_web \
  --bind 127.0.0.1 --port "$views_port" --profile virtual \
  --views "$dist" --views-assets maps/campus > "$folder/views.log" 2>&1 &
pids+=($!)
sleep 4

if [ -z "${AAV_NO_OPEN:-}" ] && command -v open > /dev/null; then
  open "http://127.0.0.1:$views_port/views/" "http://127.0.0.1:8781" "http://127.0.0.1:8782"
else
  echo "twin-demo: open http://127.0.0.1:$views_port/views/, :8781 and :8782 in a browser"
fi
echo "twin-demo: running. The cars drive to their goal spots; Ctrl-C stops everything."
# In the background, with a short wait in the foreground: a signal to this script alone
# (kill -INT <pid>) runs the trap at once, and the script ends when the cars do.
tail -f "$folder/virtualcars.log" &
tail_pid=$!
disown "$tail_pid"            # stopped by stop(), without a "Terminated" line
set +m                        # the short sleeps below stay in this script's group
while kill -0 "${pids[0]}" 2>/dev/null; do
  sleep 1 &
  wait $! || true
done
echo "twin-demo: the cars stopped (virtual_cars.py ended)"
