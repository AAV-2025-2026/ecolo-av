#!/usr/bin/env bash
# Step 0 of docs/designs/2026-12-05_screens-in-the-browser.md (a measurement spike): the
# views built twice, with egui, Bevy's text and the tone-mapping tables (the `spike`
# feature), into ros/hud/aav_web_views/dist-spike/ (not in git):
#
#   webgpu/   Bevy's webgpu feature, and Bevy's Atmosphere (the sun over Carleton now)
#   webgl2/   Bevy's webgl2 feature (today's), the same less the Atmosphere
#
#   pixi run -e webviews tools/web_views_spike.sh           # build both; print the sizes
#   pixi run -e webviews tools/web_views_spike.sh --serve   # build if needed, then serve
#       http://localhost:8799/webgpu/ and http://localhost:8799/webgl2/ (this computer only)
#
# --port N (8799), --maps DIR (maps/campus: the campus model, so there is something to
# draw), --rebuild. --serve alone builds only what is missing, and skips the sizes.
# Today's build, pixi run web-views, is not touched: it builds with the crate's default
# features (WebGL2, no spike).
#
# Sizes: wasm-opt -Os (what is served) and -Oz (measured only); gzip -9; brotli -q 11 if
# brotli is installed. Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

serve=0 port=8799 maps=maps/campus rebuild=0
while [ $# -gt 0 ]; do
  case "$1" in
    --serve) serve=1 ;;
    --port) port=$2; shift ;;
    --maps) maps=$2; shift ;;
    --rebuild) rebuild=1 ;;
    -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
    *) echo "web-views-spike: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done

app=ros/hud/aav_web_views
out=$app/dist-spike
opt_flags="--enable-bulk-memory --enable-nontrapping-float-to-int --enable-sign-ext \
  --enable-reference-types --enable-mutable-globals"

size() { wc -c < "$1" | tr -d ' '; }
mb() { awk -v b="$1" 'BEGIN { printf "%.2f MB", b / 1000000 }'; }

build() {
  local gpu=$1 features
  if [ "$gpu" = webgpu ]; then
    features="--no-default-features --features webgpu,spike"
  else
    features="--features spike"
  fi
  echo "web-views-spike: cargo build ($gpu, spike)"
  # shellcheck disable=SC2086
  cargo build --release --locked --target wasm32-unknown-unknown \
    --manifest-path "$app/Cargo.toml" --target-dir "$app/target/spike-$gpu" $features
  local dir=$out/$gpu
  rm -rf "$dir"
  mkdir -p "$dir"
  wasm-bindgen --target web --no-typescript --out-dir "$dir" \
    "$app/target/spike-$gpu/wasm32-unknown-unknown/release/aav_web_views.wasm"
  local wasm=$dir/aav_web_views_bg.wasm
  # shellcheck disable=SC2086
  wasm-opt -Oz $opt_flags -o "$dir/oz.wasm.measure" "$wasm"
  # shellcheck disable=SC2086
  wasm-opt -Os $opt_flags -o "$wasm" "$wasm"
  cp "$app/spike.html" "$dir/index.html"
}

# One row: the build, its -Os and -Oz wasm plus the JS glue, raw, gzip -9, brotli -q 11.
report() {
  local gpu=$1 dir=$out/$1 level js_raw js_gz js_br raw gz br f
  js_raw=$(size "$dir/aav_web_views.js")
  js_gz=$(gzip -9 -c "$dir/aav_web_views.js" | wc -c | tr -d ' ')
  js_br=0
  if command -v brotli > /dev/null; then
    js_br=$(brotli -q 11 -c "$dir/aav_web_views.js" | wc -c | tr -d ' ')
  fi
  for level in Os Oz; do
    if [ $level = Os ]; then f=$dir/aav_web_views_bg.wasm; else f=$dir/oz.wasm.measure; fi
    raw=$(( $(size "$f") + js_raw ))
    gz=$(( $(gzip -9 -c "$f" | wc -c | tr -d ' ') + js_gz ))
    if command -v brotli > /dev/null; then
      br="$(mb $(( $(brotli -q 11 -c "$f" | wc -c | tr -d ' ') + js_br )))"
    else
      br="(no brotli)"
    fi
    echo "| $gpu | -$level | $(mb $raw) | $(mb $gz) | $br |"
  done
}

built=0
for gpu in webgpu webgl2; do
  if [ $rebuild = 1 ] || [ $serve = 0 ] || [ ! -f "$out/$gpu/aav_web_views_bg.wasm" ]; then
    build $gpu
    built=1
  fi
done

# The sizes after a build (brotli -q 11 takes a few minutes); --serve alone skips them.
if [ $built = 1 ]; then
  echo
  echo "| Build | wasm-opt | raw | gzip -9 | brotli -q 11 |"
  echo "|---|---|---|---|---|"
  report webgpu
  report webgl2
  echo "(the wasm and its JS glue; the page itself is under 4 kB)"
fi

if [ $serve = 1 ]; then
  if [ ! -d "$maps/meshes" ]; then
    echo "web-views-spike: no campus model in $maps (--maps DIR): the sky only" >&2
  fi
  echo
  exec python3 tools/web_views_spike_serve.py "$out" "$maps" "$port" "$out/browser.log"
fi
