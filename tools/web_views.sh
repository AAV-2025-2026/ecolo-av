#!/usr/bin/env bash
# The views in a browser (the digital twin, step 8): build the Bevy app for wasm32 and
# WebGL2 into ros/hud/aav_web_views/dist/, which aav_web --views serves as /views/.
#
#   pixi run web-views                    # build dist/ (about 1-4 min; not in git)
#   pixi run web-views --to-orin [HOST]   # build, then copy dist/ to HOST:~/aav/web-views/
#                                         # (HOST: aav-orin, the Orin's planned name)
#
# Built on a laptop, never on the car: the Orin runs no graphics and never compiles Bevy.
# Runs in pixi's webviews environment: Rust's wasm32 target, wasm-bindgen (the same
# version as the crate's, in Cargo.lock) and wasm-opt (binaryen).
#
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

to_orin=0 host=aav-orin
while [ $# -gt 0 ]; do
  case "$1" in
    --to-orin)
      to_orin=1
      if [ $# -gt 1 ] && [ "${2#-}" = "$2" ]; then host=$2; shift; fi ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *) echo "web-views: unknown option $1 (--to-orin [HOST])" >&2; exit 2 ;;
  esac
  shift
done

app=ros/hud/aav_web_views
dist=$app/dist
wasm=$app/target/wasm32-unknown-unknown/release/aav_web_views.wasm

echo "web-views: cargo build for wasm32 (Bevy, WebGL2)"
cargo build --release --locked --target wasm32-unknown-unknown --manifest-path "$app/Cargo.toml"

rm -rf "$dist"
mkdir -p "$dist"
wasm-bindgen --target web --no-typescript --out-dir "$dist" "$wasm"
echo "web-views: wasm-opt -Os"
wasm-opt -Os --enable-bulk-memory --enable-nontrapping-float-to-int --enable-sign-ext \
  --enable-reference-types --enable-mutable-globals \
  -o "$dist/aav_web_views_bg.wasm" "$dist/aav_web_views_bg.wasm"
cp "$app/index.html" "$dist/index.html"
# Gzipped beside each file: aav_web sends the .gz to a browser that takes gzip, so the
# Orin never compresses the bundle itself.
for f in "$dist"/*; do
  gzip -9 -k -f "$f"
done

total=0
for f in "$dist"/*.gz; do
  total=$((total + $(wc -c < "$f")))
done
echo "web-views: $dist, $((total / 1024)) KiB gzipped (the budget: 10 MB)"

if [ $to_orin = 1 ]; then
  echo "web-views: copying $dist/ to $host:~/aav/web-views/"
  ssh "$host" 'mkdir -p ~/aav/web-views'
  scp -q "$dist"/* "$host":aav/web-views/
  echo "web-views: on the Orin: aav_web --views ~/aav/web-views --views-assets <the campus maps>"
fi
