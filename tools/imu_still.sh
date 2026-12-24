#!/usr/bin/env bash
# The IMU standing still, then its noise against Betsi's: the Lab's IMU STANDING STILL
# button from a terminal (the Lab's checklist, step 9; docs/car-day.md, the Lab).
#
# usage: tools/imu_still.sh [--minutes N] [--no-record BAG]
#   records the small topics (tools/record.sh lab-imu-still: the IMU, odometry, commands)
#   for N minutes (10), stops the recorder with Ctrl-C, then runs car-fit's Allan
#   deviation on it (pixi run allan), against config/sensors/imu_yahboom.yaml:
#   bags/<time>_lab-imu-still/fit/allan/ (report.json, allan.svg) and the verdict line
#   (same, noisier, quieter). --no-record BAG: only the fit, on a recording made before.
#
# Why 10 minutes: the white noise shows in under a minute, but the bias's part needs
# averaging times of tens of seconds and a recording many times longer; 10 minutes reads
# it roughly (Betsi's 2 hours, 17 Dec, read it well). Only listens: it sends nothing.
set -euo pipefail
cd "$(dirname "$0")/.."
minutes=10 bag=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --minutes) minutes="${2:?--minutes N}"; shift 2 ;;
    --no-record) bag="${2:?--no-record BAG}"; shift 2 ;;
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) echo "imu_still.sh: $1? (--minutes N, --no-record BAG)" >&2; exit 2 ;;
  esac
done
case "$minutes" in ''|*[!0-9]*) echo "--minutes: a whole number" >&2; exit 2 ;; esac
if [[ -z "$bag" ]]; then
  before=$(ls -d bags/*_lab-imu-still 2>/dev/null | tail -1 || true)
  echo "imu_still: recording ${minutes} min; nobody touches the car or the stands"
  tools/record.sh lab-imu-still &
  recorder=$!
  # Ctrl-C here stops the recorder too, its bag closed.
  trap 'kill -INT "$recorder" 2>/dev/null || true; wait "$recorder" 2>/dev/null || true; exit 130' INT TERM
  sleep $((minutes * 60))
  kill -INT "$recorder" 2>/dev/null || true
  wait "$recorder" 2>/dev/null || true
  trap - INT TERM
  bag=$(ls -d bags/*_lab-imu-still 2>/dev/null | tail -1 || true)
  if [[ -z "$bag" || "$bag" == "$before" ]]; then
    echo "imu_still: no new recording in bags/" >&2
    exit 1
  fi
fi
exec cargo run --release -q --manifest-path ros/bringup/aav_description/car-fit/Cargo.toml -- \
  allan "$bag" --out "$bag/fit/allan" \
  --against ros/bringup/aav_description/config/sensors/imu_yahboom.yaml
