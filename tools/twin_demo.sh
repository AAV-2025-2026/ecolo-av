#!/usr/bin/env bash
# The digital twin in one command: virtual cars driving round the campus, the world sim,
# and the views in a browser (twin steps 4, 5 and 8).
#
#   pixi run twin-demo                  # two MPC cars, no cameras, round the campus
#   pixi run twin-demo --cars 4         # four cars (at most 4), the followers in turn
#   pixi run twin-demo --once           # each to its goal spot once, as before 5 Dec
#   pixi run twin-demo --cameras        # with the cameras (about 3 cores a car)
#   pixi run twin-demo mpc mpc    # the followers by name (docs/trials.md)
#   pixi run twin-demo --maps DIR       # the maps the views stream and the bright MAP reads
#                                       # (maps; as on the car); --maps= for none
#   AAV_NO_OPEN=1 pixi run twin-demo    # no windows at all: no browser tabs, and the world
#                                       # sim hidden (a test, a helper, a computer with no
#                                       # screen); it still places each car's body in the
#                                       # others' Ravensim, without which no car drives
#
# The routes are tools/campus_routes.yaml's (ring, north), in turn, each car starting at
# its own spot on its route, so they meet at the junctions and on University Drive.
#
# What opens:
#   the world sim (a window)            every car on the campus; Attach rides with one
#                                       (hidden with AAV_NO_OPEN: --hidden)
#   http://127.0.0.1:8781, :8782...     each car's page: Car, Hops, ROS, Nodes, Parts, Drive
#   http://127.0.0.1:8790/#views        one page for every car: the car picker at the top,
#                                       the views in the browser (Bevy) and every tab follow it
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
cars=2
once=
want=
maps=maps
for arg in "$@"; do
  case "$arg" in
    --cameras) cameras= ;;
    --once) once=1 ;;
    --cars) want=cars ;;
    --cars=*) cars=${arg#--cars=} ;;
    --maps) want=maps ;;
    --maps=*) maps=${arg#--maps=} ;;
    -h|--help) sed -n '2,31p' "$0"; exit 0 ;;
    *)
      if [ "$want" = cars ]; then cars=$arg; want=
      elif [ "$want" = maps ]; then maps=$arg; want=
      else followers+=("$arg"); fi ;;
  esac
done
case "$cars" in
  1|2|3|4) ;;
  *) echo "twin-demo: --cars $cars: give 1 to 4" >&2; exit 2 ;;
esac
if [ ${#followers[@]} -eq 0 ]; then
  turn=(mpc mpc)     # the followers in turn (the MPC alone since 15 Dec)
  n=0
  while [ $n -lt "$cars" ]; do
    followers+=("${turn[$((n % ${#turn[@]}))]}"); n=$((n + 1))
  done
fi
goal=87.7,-72.6,-1.18          # University Drive, from lot P4 (spot:=p4; the twin tests' route)
if [ -n "$once" ]; then
  drive=(--goal "$goal" spot:=p4)
else
  drive=(--loop)
fi
views_port=8790
dist=ros/view/aav_web_views/dist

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

# The campus files gzipped once (missing or old .gz only; a few seconds the first time):
# aav_web sends them as they are, and the views' loading screen knows their sizes.
python3 tools/views_assets.py maps/campus || true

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
  "${drive[@]}" > "$folder/virtualcars.log" 2>&1 &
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
# (a node already there makes a car refuse its domain: virtual_cars.py, launched()), and
# once every car is ready (virtual_cars.py starts them one at a time): joining while a
# car still starts slowed its discovery (5 Dec).
echo "twin-demo: waiting for every car to start (one at a time, about a minute each)"
while [ "$(grep -c -E '^virtualcars: .* (ready|not ready yet) after ' "$folder/virtualcars.log" || true)" -lt ${#followers[@]} ]; do
  sleep 1
  if ! kill -0 "${pids[0]}" 2>/dev/null; then
    echo "twin-demo: a car stopped:" >&2
    for log in $logs; do
      grep -m3 -E 'ERROR|not found' "$log" 2>/dev/null | cut -c1-300 >&2 || true
      if grep -q "package '.*' not found" "$log" 2>/dev/null; then
        echo "twin-demo: a package is missing: run 'pixi run build' (main has new ones), then again" >&2
      fi
    done
    exit 1
  fi
done
grep -E '^virtualcars: .* (ready|not ready yet) after ' "$folder/virtualcars.log"
sleep 5

# The world sim also puts each car's body into the others' Ravensim: each car waits for
# that before it drives. With AAV_NO_OPEN its window stays hidden (Ben saw a helper's
# test window on his screen, 5 Dec).
hidden=
if [ -n "${AAV_NO_OPEN:-}" ]; then hidden=--hidden; fi
echo "twin-demo: the world sim (${hidden:+hidden: no window}${hidden:-a window}), domains $domains: these cars only, not the real car"
# shellcheck disable=SC2086  # $hidden: empty or one flag
tools/world.sh --domains "$domains" --chunks maps/campus/chunks $hidden > "$folder/world.log" 2>&1 &
pids+=($!)

echo "twin-demo: one page for every car on http://127.0.0.1:$views_port/#views (its own: car 1, domain $first_domain; the picker: $domains)"
# Its own domain is car 1's; the others joined watch only (--domains): the car picker lists
# every car, and the views and the tabs follow the one picked.
# shellcheck disable=SC2086  # $cameras: empty or --no-cameras, aav_web's switch too
ROS_DOMAIN_ID=$first_domain tools/ros.sh --local ros2 run aav_hud aav_web \
  --bind 127.0.0.1 --port "$views_port" --profile virtual --domains "$domains" $cameras \
  --views "$dist" --views-assets maps/campus ${maps:+--maps "$maps"} --ladder . \
  > "$folder/views.log" 2>&1 &
pids+=($!)
sleep 4

pages=$(grep ' on domain ' "$folder/virtualcars.log" | sed -E 's|.*(http://127.0.0.1:[0-9]+).*|\1|')
if [ -z "${AAV_NO_OPEN:-}" ] && command -v open > /dev/null; then
  # The views last, so theirs is the tab in front: a tab behind draws nothing (5 Dec).
  # shellcheck disable=SC2086  # one page a word
  open $pages "http://127.0.0.1:$views_port/#views"
else
  echo "twin-demo: open http://127.0.0.1:$views_port/#views (every car: the picker at the top) and each car's own page in a browser:" $pages
fi
if [ -n "$once" ]; then
  echo "twin-demo: running. The cars drive to their goal spots; Ctrl-C stops everything."
else
  echo "twin-demo: running. The cars drive round the campus until stopped; Ctrl-C stops everything."
fi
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
