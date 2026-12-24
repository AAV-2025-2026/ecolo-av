#!/usr/bin/env bash
# Clippy, Rust's linter, on every Rust program we have, warnings as errors: the ROS nodes,
# the windows (Bevy, raylib) and the map editor too. tools/test.sh checks only the crates
# that build without ROS, so a program nothing else builds can stop compiling unseen: the
# map editor did (10 Dec). The ESP32 board has its own check (pixi run esp check).
#
# usage: pixi run rust-lint [folder...]     (after pixi run build: the nodes need our messages)
# The first run compiles everything (about half an hour); after that, about a minute.
set -uo pipefail
cd "$(dirname "$0")/.."
root=$PWD
failed=()

lint() {
  local dir=$1; shift
  echo "== $dir"
  (cd "$dir" && cargo clippy -q --locked --workspace "$@") || failed+=("$dir")
}

if [[ $# -gt 0 ]]; then
  folders=("$@")
else
  folders=()
  while IFS= read -r lock; do
    folders+=("$(dirname "$lock")")
  done < <(git ls-files '*Cargo.lock' ':!archive')
fi
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-$root/target/clippy}
for dir in "${folders[@]}"; do
  case "${dir%/}" in
    */boards/esp32-umod) ;;
    */boards/*)
      if [[ -d $(rustc --print target-libdir --target thumbv8m.main-none-eabihf) ]]; then
        lint "$dir" -- -D warnings
      else
        echo "== $dir: skipped: Rust here can't build for the Pico 2"
      fi
      ;;
    # Built for the browser: what only the browser calls is unused here.
    */aav_web_views) lint "$dir" -- -D warnings -A dead_code ;;
    *) lint "$dir" --all-targets -- -D warnings ;;
  esac
done

if [[ ${#failed[@]} -gt 0 ]]; then
  printf 'Clippy failed in %s\n' "${failed[@]}" >&2
  exit 1
fi
echo "Clippy: every program is clean"
