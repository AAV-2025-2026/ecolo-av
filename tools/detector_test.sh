#!/bin/bash
# The detector test (docs/detector-test.md): RF-DETR nano, D-FINE N and S, YOLO11n, each
# for N seconds on the same camera, through cam_check.py --backend (no ROS). One JSON
# line a run into /tmp/detector-test/results.jsonl; the camera opens only while a run goes.
#
#   tools/detector_test.sh mac  [seconds] [camera]   # Core ML (and ONNX Runtime on the CPU)
#   tools/detector_test.sh orin [seconds] [camera]   # ONNX Runtime + TensorRT FP16, tegrastats
#
# mac: pixi's ml environment. orin: JetPack's python3, with onnxruntime-gpu (TensorRT
# built in), OpenCV, psutil and ultralytics (YOLO's .engine); the models in models/
# (docs/detector-test.md says how to make each). Bash 3.2: a Mac's too.
set -u
where=${1:-}
seconds=${2:-30}
camera=${3:-0}
cd "$(dirname "$0")/.." || exit 1
M=${AAV_MODELS:-models}
out=/tmp/detector-test
mkdir -p "$out"

case "$where" in
  mac)
    py=${AAV_PY:-pixi run -e ml python3}
    runs="$M/rf-detr-nano.onnx ort-cpu
$M/rf-detr-nano.onnx ort-coreml
$M/rf-detr-nano.mlpackage coreml
$M/dfine_n_coco.onnx ort-coreml
$M/dfine_n_coco.mlpackage coreml
$M/dfine_s_coco.onnx ort-coreml
$M/dfine_s_coco.mlpackage coreml
$M/yolo11n.mlpackage ultralytics" ;;
  orin)
    py=${AAV_PY:-python3}
    runs="$M/rf-detr-nano.onnx ort-cpu
$M/rf-detr-nano.onnx ort-trt
$M/dfine_n_coco.onnx ort-trt
$M/dfine_s_coco.onnx ort-trt
$M/yolo11n.engine ultralytics" ;;
  *)
    echo "usage: $0 <mac, orin> [seconds] [camera]" >&2
    exit 2 ;;
esac

: > "$out/results.jsonl"
i=0
echo "$runs" | while read -r model backend; do
  i=$((i + 1))
  if [ ! -e "$model" ]; then
    echo "run $i: $model is missing: skipped (docs/detector-test.md)"
    continue
  fi
  load=$(uptime | sed 's/.*average[s]*: *//; s/,//g' | awk '{print $1}')
  tegra=""
  if [ "$where" = orin ] && command -v tegrastats >/dev/null; then
    tegrastats --interval 500 --logfile "$out/tegrastats-$i.log" &
    tegra=$!
  fi
  $py tools/cam_check.py --backend "$backend" --model "$model" --camera "$camera" \
    --seconds "$seconds" --json > "$out/run-$i.log" 2> "$out/run-$i.err"
  ram=null
  if [ -n "$tegra" ]; then
    kill "$tegra" 2>/dev/null
    wait "$tegra" 2>/dev/null
    # tegrastats: "RAM 5123/62841MB": the most used during the run, MB (the GPU's too)
    ram=$(sed -n 's/.*RAM \([0-9]*\)\/.*/\1/p' "$out/tegrastats-$i.log" | sort -n | tail -1)
    ram=${ram:-null}
  fi
  result=$(tail -1 "$out/run-$i.log")
  case "$result" in
    '{'*) ;;
    *) result="{\"error\": \"see $out/run-$i.err\"}" ;;
  esac
  echo "{\"run\": $i, \"load\": $load, \"tegrastats_ram_mb_peak\": $ram, \"result\": $result}" \
    >> "$out/results.jsonl"
  echo "run $i: $model on $backend: done (load $load)"
  sleep 3
done
python3 - "$out/results.jsonl" <<'EOF'
import json, sys
print('| Model | Backend | Graph on it | /s | ms median | ms 95 % | CPU % | MB | Load | Seen (pictures) |')
print('|---|---|---|---|---|---|---|---|---|---|')
for line in open(sys.argv[1]):
    d = json.loads(line)
    r = d['result']
    if 'error' in r:
        print(f"| run {d['run']} | | {r['error']} |")
        continue
    mb = d['tegrastats_ram_mb_peak'] or r['rss_mb_peak']
    seen = ', '.join(f'{k} {v}' for k, v in r['pictures_with'].items())
    print(f"| {r['model']} | {r['backend']} | {r['coverage']} | {r['per_second']} | "
          f"{r['infer_ms_median']} | {r['infer_ms_95']} | {r['cpu_percent']:.0f} | {mb} | "
          f"{d['load']} | {seen} |")
EOF
