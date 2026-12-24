# The detector test: three detectors, a Mac, then the Orin

Ben, 15 Dec: "try all 3 on my mac using coreml and then try it again on the orin".

The three: **RF-DETR Nano** (our detector), **D-FINE** N and S, **YOLO11n**. Each runs
30 s on the same live camera, through `cam_check.py --backend` (no ROS).

> **The short version (Mac, 15 Dec)**
> - All three keep up with the camera (30 pictures a second) on Core ML.
> - Native Core ML (`.mlpackage`) is the fastest and lightest: **18 ms** a picture,
>   **~55 % of one core**, for RF-DETR Nano and D-FINE N alike.
> - ONNX Runtime's Core ML provider is close in time but uses 3-5 times the CPU, and for
>   RF-DETR 3 GB of memory.
> - All found the same things: Ben (0.96-0.97), his chair, the books, the bottles.
>   YOLO11n missed the books and most bottles.
> - The Orin: **not run yet**. One command, below, once it is on JetPack 7.2.

## The Mac's numbers

MacBook (M-series, 16 cores), the built-in camera at 1920 x 1080, 30 pictures a second.
The scene: Ben at his desk, a chair, a shelf of books and bottles (no cup in view).

| Model | Backend | Graph on Core ML | /s | ms median | ms 95 % | CPU % | MB | Load |
|---|---|---|---|---|---|---|---|---|
| RF-DETR Nano | ONNX Runtime, CPU (reference) | none | 18.6 | 40.0 | 93.6 | 600 | 824 | 12.4 |
| RF-DETR Nano | ONNX Runtime + Core ML | 802 / 808 nodes, 2 pieces | 30.0 | 23.6 | 27.5 | 202 | 3100 | 12.7 |
| RF-DETR Nano | Core ML `.mlpackage` (FP32) | all (Core ML's own split) | 30.0 | **18.4** | 22.1 | **58** | 993 | 7.7 |
| D-FINE N | ONNX Runtime + Core ML | 788 / 802 nodes, 6 pieces | 29.6 | 20.3 | 24.3 | 251 | 771 | 4.9 |
| D-FINE N | Core ML `.mlpackage` (FP16) | all | 30.0 | **18.0** | **19.3** | **54** | 916 | 5.6 |
| D-FINE S | ONNX Runtime + Core ML | 857 / 871 nodes, 6 pieces | 30.0 | 23.5 | 29.0 | 237 | 1073 | 6.2 |
| D-FINE S | Core ML `.mlpackage` (FP16) | all | 25.8 | 28.1 | 63.6 | 77 | 1095 | 15.9 |
| YOLO11n | Core ML `.mlpackage`, Ultralytics | all | 28.7 | 22.2 | 41.0 | 119 | 1052 | 21.8 |

- **ms**: the detector alone, with its own resize before and decoding after.
- **/s**: capped at 30 by the camera.
- **CPU %**: this process only (100 = one core). The GPU's and the Neural Engine's work is not in it.
- **MB**: this process's memory, at its highest.
- **Load**: the Mac's 1-minute load when the run started. Other helpers were building, so the
  later runs (D-FINE S's Core ML, YOLO) ran on a busy Mac. Their 95 % is the load, not the model.

### What each saw

The share of the run's pictures with each name, and the best score.

| Model | Backend | Person | Chair | Book | Bottle |
|---|---|---|---|---|---|
| RF-DETR Nano | CPU, ort + Core ML, `.mlpackage` | all, 0.96-0.97 | all, 0.87-0.88 | 84-100 %, 0.71 | 5-25 %, 0.65-0.72 |
| D-FINE N | ort + Core ML, `.mlpackage` | all, 0.97 | all, 0.79-0.80 | under 1 %, 0.55 | all, 0.77 |
| D-FINE S | ort + Core ML, `.mlpackage` | all, 0.96-0.97 | all, 0.65-0.73 | all, 0.68 | all, 0.69-0.73 |
| YOLO11n | `.mlpackage` | all, 0.95 | 99 %, 0.68 | none | 1 %, 0.54 |

The same scene each run, a threshold of 0.5. No false person anywhere.

## How the Core ML part ran

- **ONNX Runtime + Core ML** (`MLProgram`, all compute units): the "nodes" column is ONNX
  Runtime's own line. RF-DETR: 6 nodes on the CPU; D-FINE: 14 (its postprocessor's
  top-k and gather), so the graph is cut into 6 pieces.
- **Native Core ML**: RF-DETR from `tools/export_model.py --format coreml` (8 s).
  D-FINE from `tools/export_dfine.py --coreml`: the model alone. Core ML can't convert
  its postprocessor, so `cam_direct.py` decodes the boxes as it does RF-DETR's.
- YOLO11n's `.mlpackage` runs through Ultralytics (its own NMS on the CPU).

## The Rust detector on Core ML itself (17 Dec)

`aav_detector` now runs the `.mlpackage` through Core ML directly on a Mac
(`backend:=auto`, the default there), not ONNX Runtime's Core ML provider. Same boxes:
`cargo test --features ort,coreml,coreml-native --test parity` finds every one of the
Python's (ONNX Runtime's) boxes on the four saved pictures, worst IoU 0.9999, scores
within 0.0001.

RF-DETR Nano, the Rust detector alone (`examples/timing.rs`, one runtime a process),
60 passes over the two 640 x 360 pictures, back to back (not paced to a camera); the
Mac's 1-minute load 5-7 (a full test ran beside it):

| Runtime | Load (s) | ms median | ms 90 % | CPU % | Peak MB |
|---|---|---|---|---|---|
| ONNX Runtime, CPU | 0.1 | 32.8 | 39.8 | 502 | 255 |
| ONNX Runtime + Core ML provider (before) | 6.1 (29 s uncached) | 9.0 | 12.8 | 77 | 1705 |
| **Core ML itself (now)** | **0.1** (0.5 compiling) | **6.7-7.9** | **6.9-8.7** | **46-53** | **251-278** |

- About **15 % faster**, **a third less CPU**, and **one seventh of the memory** (1.7 GB
  to 0.26 GB). Back to back, the CPU gap is smaller than at the camera's 30 a second
  (above: 202 % against 58 %), where ONNX Runtime's fixed cost per picture shows more.
- Core ML compiles the package once (0.5 s) into `models/rf-detr-nano.cache/coreml-native/`.

```sh
cd ros/perception/aav_detector
DETECTOR_ONNX=$PWD/../../../models/rf-detr-nano.onnx cargo run --release -p detector-core \
    --features ort,coreml,coreml-native --example timing -- 60 native   # or cpu, coreml
```

## Licences

| Model | Code and weights | For our public repo |
|---|---|---|
| RF-DETR Nano | Apache-2.0 (Roboflow) | fine |
| D-FINE N, S | Apache-2.0 ([Peterande/D-FINE](https://github.com/Peterande/D-FINE)) | fine |
| YOLO11n | **AGPL-3.0** (Ultralytics) | fine to test; to ship it, the whole stack would fall under AGPL. Keep it a test only |

## How to run it

### On the Mac

```sh
pixi run get models                          # RF-DETR Nano, YOLO11n
pixi run -e ml python3 tools/export_model.py --format coreml models/rf-detr-nano.pth
git clone https://github.com/Peterande/D-FINE /tmp/dfine-src
curl -L -o /tmp/dfine_n_coco.pth https://github.com/Peterande/storage/releases/download/dfinev1.0/dfine_n_coco.pth
curl -L -o /tmp/dfine_s_coco.pth https://github.com/Peterande/storage/releases/download/dfinev1.0/dfine_s_coco.pth
pixi run -e ml python3 tools/export_dfine.py --src /tmp/dfine-src --weights /tmp/dfine_n_coco.pth --coreml
pixi run -e ml python3 tools/export_dfine.py --src /tmp/dfine-src --weights /tmp/dfine_s_coco.pth --coreml
tools/detector_test.sh mac 30                # camera 0, 30 s a run; the table at the end
```

One model alone, with its boxes on <http://localhost:8791>:

```sh
pixi run -e ml python3 tools/cam_check.py --backend coreml --model models/dfine_n_coco.mlpackage
```

### On the Orin (once it runs JetPack 7.2)

ONNX Runtime with TensorRT, FP16 (`--backend ort-trt`). Each engine is built on the
first run and kept in `/tmp/detector-test-trt/`, so the first run of a model is slow.

1. **On the Mac**, the ONNX files are already made (above). Copy them to the Orin's
   `models/`: `rf-detr-nano.onnx`, `dfine_n_coco.onnx`, `dfine_s_coco.onnx`, `yolo11n.pt`.
2. **On the Orin**, JetPack's Python needs `onnxruntime-gpu` (TensorRT built in, from
   NVIDIA's Jetson wheels), `opencv-python`, `psutil` and `ultralytics`.
3. YOLO's TensorRT engine, on the Orin:
   `yolo export model=models/yolo11n.pt format=engine half=True imgsz=640`.
4. A USB camera on the Orin, then:

```sh
tools/detector_test.sh orin 30 0
```

The same table, plus `tegrastats`' memory (the GPU shares it) as the MB column. Each
run's numbers: `/tmp/detector-test/results.jsonl`; `tegrastats` per run beside them.
