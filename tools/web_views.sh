#!/usr/bin/env bash
# The views in a browser: build the Bevy app for wasm32 twice, WebGPU (the pretty one, Bevy's
# Atmosphere) and WebGL2 (the fallback), into ros/view/aav_web_views/dist/, which
# aav_web --views serves as /views/ (docs/designs/2026-12-05_screens-in-the-browser.md, section 1).
#
#   pixi run web-views                    # both builds (a few minutes; not in git)
#   pixi run web-views --gpu webgl2       # only the fallback
#   pixi run web-views --to-orin [HOST]   # build, then copy dist/ to HOST:~/aav/web-views/
#                                         # (HOST: aav-orin, the Orin's planned name)
#
#   dist/index.html               the loader: picks a build           (served no-cache)
#   dist/manifest.json            each build's files                  (no-cache)
#   dist/webgpu-<hash>/...        a folder per build, named by its files' hash: kept for good
#   dist/webgl2-<hash>/...
#   (a .br and a .gz beside every file: aav_web sends the one the browser takes)
#
# Built on a laptop, never on the car: the Orin runs no graphics and never compiles Bevy.
# Runs in pixi's webviews environment: Rust's wasm32 target, wasm-bindgen (the crate's
# version, in Cargo.lock), wasm-opt (binaryen) and brotli. Each build has its own target
# folder, so a rebuild after a change is quick.
#
# Portable: bash 3.2 (a Mac), no GNU-only flags.
set -euo pipefail
cd "$(dirname "$0")/.."

to_orin=0 host=aav-orin gpu=both
while [ $# -gt 0 ]; do
  case "$1" in
    --to-orin)
      to_orin=1
      if [ $# -gt 1 ] && [ "${2#-}" = "$2" ]; then host=$2; shift; fi ;;
    --gpu)
      [ $# -gt 1 ] || { echo "web-views: --gpu both|webgl2" >&2; exit 2; }
      gpu=$2; shift
      case "$gpu" in both|webgl2) ;; *) echo "web-views: --gpu both|webgl2, not $gpu" >&2; exit 2 ;; esac ;;
    -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
    *) echo "web-views: unknown option $1 (--gpu both|webgl2, --to-orin [HOST])" >&2; exit 2 ;;
  esac
  shift
done

app=ros/view/aav_web_views
dist=$app/dist
# The size above which the build only warns (DQ2: no hard limit; the first load is cached).
warn_mb=15

# The first 12 hex digits of the files' SHA-256, together (sha256sum on Linux, shasum on a Mac).
hash12() {
  if command -v sha256sum > /dev/null; then cat "$@" | sha256sum; else cat "$@" | shasum -a 256; fi \
    | cut -c1-12
}
bytes() { wc -c < "$1" | tr -d ' '; }

# One build into dist/<gl>-<hash>/; prints the folder's name.
build() {
  local gl=$1 features target tmp folder
  if [ "$gl" = webgpu ]; then features=""; else features="--no-default-features --features webgl2"; fi
  target=$app/target/$gl
  echo "web-views: cargo build for wasm32 ($gl)" >&2
  # shellcheck disable=SC2086
  cargo build --release --locked --target wasm32-unknown-unknown \
    --manifest-path "$app/Cargo.toml" --target-dir "$target" $features >&2
  tmp=$dist/.tmp-$gl
  rm -rf "$tmp"
  mkdir -p "$tmp"
  wasm-bindgen --target web --no-typescript --out-dir "$tmp" \
    "$target/wasm32-unknown-unknown/release/aav_web_views.wasm"
  echo "web-views: wasm-opt -Os ($gl)" >&2
  wasm-opt -Os --enable-bulk-memory --enable-nontrapping-float-to-int --enable-sign-ext \
    --enable-reference-types --enable-mutable-globals \
    -o "$tmp/aav_web_views_bg.wasm" "$tmp/aav_web_views_bg.wasm"
  folder=$gl-$(hash12 "$tmp/aav_web_views.js" "$tmp/aav_web_views_bg.wasm")
  mv "$tmp" "$dist/$folder"
  echo "$folder"
}

rm -rf "$dist"
mkdir -p "$dist"
builds=""
if [ "$gpu" = both ]; then
  builds="webgpu:$(build webgpu)"
fi
builds="$builds webgl2:$(build webgl2)"

# manifest.json: each build's two files, and the wasm's size for the loader's count.
{
  printf '{"version":1,"builds":{'
  sep=""
  for b in $builds; do
    gl=${b%%:*} folder=${b#*:}
    printf '%s"%s":{"js":"%s/aav_web_views.js","wasm":"%s/aav_web_views_bg.wasm","wasm_bytes":%s}' \
      "$sep" "$gl" "$folder" "$folder" "$(bytes "$dist/$folder/aav_web_views_bg.wasm")"
    sep=","
  done
  printf '}}\n'
} > "$dist/manifest.json"
cp "$app/index.html" "$dist/index.html"

# Compressed beside each file, so the Orin never compresses: brotli (a third smaller than
# gzip on the wasm) and gzip for a browser without it.
echo "web-views: brotli -q 11 and gzip -9 beside each file (brotli takes a minute or two)"
find "$dist" -type f ! -name '*.br' ! -name '*.gz' | while read -r f; do
  gzip -9 -k -f "$f"
  brotli -q 11 -k -f "$f"
done

echo
echo "| Build | folder | raw | gzip -9 | brotli -q 11 |"
echo "|---|---|---|---|---|"
for b in $builds; do
  gl=${b%%:*} folder=${b#*:}
  raw=0 gz=0 br=0
  for f in "$dist/$folder"/aav_web_views.js "$dist/$folder"/aav_web_views_bg.wasm; do
    raw=$((raw + $(bytes "$f"))) gz=$((gz + $(bytes "$f.gz"))) br=$((br + $(bytes "$f.br")))
  done
  awk -v g="$gl" -v f="$folder" -v r="$raw" -v z="$gz" -v b="$br" \
    'BEGIN { printf "| %s | %s | %.2f MB | %.2f MB | %.2f MB |\n", g, f, r / 1e6, z / 1e6, b / 1e6 }'
  if [ "$br" -gt $((warn_mb * 1000 * 1000)) ]; then
    echo "web-views: WARNING: $gl is over $warn_mb MB brotli (DQ2: a warning, not a limit)" >&2
  fi
done

if [ $to_orin = 1 ]; then
  # Into a new folder, then swapped in whole: a browser never sees half a build.
  echo "web-views: copying $dist/ to $host:~/aav/web-views/"
  ssh "$host" 'rm -rf ~/aav/web-views.new && mkdir -p ~/aav/web-views.new'
  scp -q -r "$dist"/* "$host":aav/web-views.new/
  ssh "$host" 'rm -rf ~/aav/web-views.old && { [ ! -d ~/aav/web-views ] || mv ~/aav/web-views ~/aav/web-views.old; } && mv ~/aav/web-views.new ~/aav/web-views && rm -rf ~/aav/web-views.old'
  echo "web-views: on the Orin, car.launch.py serves it (web_views:=~/aav/web-views, the default)"
fi
