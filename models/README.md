# Models

Trained model files for the perception nodes. They stay out of git: only this file is
tracked (see `.gitignore`).

| File | What it is | How to get it |
|---|---|---|
| `rf-detr-nano.pth` | the stock RF-DETR Nano model (Roboflow, Apache-2.0): **the car's detector** (Ben, 23 Oct; `detector:=rfdetr`, the default). It knows the same 80 everyday things | `pixi run get models` (366 MB) |
| `yolo11n.pt` | the stock YOLO11 nano model (`detector:=yolo`). It knows 80 everyday things, "stop sign" among them | `pixi run get models` |
| `dfine_n_coco.onnx`, `dfine_s_coco.onnx` and `.mlpackage` | D-FINE N and S (Apache-2.0), COCO's 80 things: the detector test only ([detector-test](../docs/detector-test.md)) | `tools/export_dfine.py` |
| `best.pt` | the 2024-25 team's own stop-sign model: its trained weights, one label (`Stop_Sign`). Training saves two files, `best.pt` (the round that scored best) and `last.pt`. Their code loaded it from `~/Yolo/Capstone/runs/detect/train7/weights/best.pt`, on one student's computer | ask the team. Then `pixi run detect detector:=yolo model:=models/best.pt labels:="stop sign"` |
| `label-seg.onnx`, `.json`, `.pt` | our small point segmenter (TODO 252): each lidar point's class (background, tree, building, parked car, pole, other); the `.json` has its features, classes and scores | `pixi run label-train <map>...` (about 90 s on a Mac's GPU) |

The detector (Rust, `aav_detector`) reads two formats, both made on a laptop from the
`.pth` (`pixi run get models`), which is only the export's input now:

| Format | Runs on | Make it with |
|---|---|---|
| `.pth`, `.pt` | the export (PyTorch, the `ml` environment) | `pixi run get models`, or the training |
| `.onnx` | everywhere: ONNX Runtime (TensorRT, then CUDA, then the CPU on the Orin) | `pixi run -e ml python3 tools/export_model.py --format onnx`: `rf-detr-nano.onnx` |
| `.mlpackage` | Macs, with Core ML | `pixi run -e ml python3 tools/export_model.py --format coreml`, on a Mac: `rf-detr-nano.mlpackage` |
| `<name>.cache/` | written by the detector: TensorRT's engine on the Orin, Core ML's compiled model on a Mac | nothing: the first start makes it |

An exported RF-DETR keeps `rf-detr` in its name: that's how the detector knows it isn't YOLO's.

The Ultralytics models and code are licensed AGPL-3.0; RF-DETR's Nano to Large, Apache-2.0.
