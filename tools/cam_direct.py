"""
cam-check's direct path: the camera and one detector in this process, no ROS (--backend).

For trying detectors and backends side by side on the same scene (docs/detector-test.md):

    pixi run -e ml python3 tools/cam_check.py --backend ort-coreml --model models/rf-detr-nano.onnx
    --backend ort-cpu | ort-coreml | ort-trt (ONNX Runtime) | coreml (a .mlpackage, coremltools)
    | ultralytics (any YOLO file Ultralytics opens: .pt, .mlpackage, .engine)

The model's kind comes from its file name: rf-detr, dfine, or yolo. Each picture's boxes,
names and numbers go on the same page as cam-check's ROS path (http://localhost:8791).
At the end: ms a picture (the detector alone and picture-to-boxes), pictures a second,
this process's CPU % and memory, how much of the graph the provider took (ONNX Runtime's
own log line), and the pictures each name was in. No picture is saved unless --snapshot
names a file (keep it in /tmp).
"""

import contextlib
import os
from pathlib import Path
import re
import sys
import tempfile
import threading
import time

from _source_tree import ROOT

BACKENDS = ('ort-cpu', 'ort-coreml', 'ort-trt', 'coreml', 'ultralytics')
COREML_OPTIONS = {'ModelFormat': 'MLProgram', 'MLComputeUnits': 'ALL',
                  'RequireStaticInputShapes': '1'}
CAPABILITY = re.compile(r'number of partitions supported by \w+: (\d+) number of nodes in '
                        r'the graph: (\d+) number of nodes supported by \w+: (\d+)')
TRT_CACHE = Path(tempfile.gettempdir()) / 'detector-test-trt'


def coco_names():
    """Return {COCO id: name} from detector-core's table (1 person ... 90 toothbrush)."""
    text = (ROOT / 'ros/perception/aav_detector/crates/detector-core/src/coco.rs').read_text()
    return {int(i): n for i, n in re.findall(r'\((\d+), "([^"]+)"\)', text)}


def kind_of(model):
    """Return 'rfdetr', 'dfine' or 'yolo' from the model's file name."""
    name = Path(model).name.lower().replace('_', '-')
    for key, kind in (('rf-detr', 'rfdetr'), ('rfdetr', 'rfdetr'), ('dfine', 'dfine'),
                      ('d-fine', 'dfine'), ('yolo', 'yolo')):
        if key in name:
            return kind
    raise ValueError(f'which model is {model}? Its name needs rf-detr, dfine or yolo')


@contextlib.contextmanager
def captured_stderr():
    """Catch what C++ writes to fd 2 (ONNX Runtime's log) into a list's one string."""
    out = []
    sys.stderr.flush()
    saved = os.dup(2)
    with tempfile.TemporaryFile(mode='w+b') as f:
        os.dup2(f.fileno(), 2)
        try:
            yield out
        finally:
            sys.stderr.flush()
            os.dup2(saved, 2)
            os.close(saved)
            f.seek(0)
            out.append(f.read().decode(errors='replace'))


def ort_session(model, backend):
    """Return (an ONNX Runtime session on the backend, then the CPU; its coverage text)."""
    import onnxruntime as ort
    opts = ort.SessionOptions()
    opts.log_severity_level = 3 if backend == 'ort-cpu' else 1
    if backend == 'ort-coreml':
        chain = [('CoreMLExecutionProvider', COREML_OPTIONS)]
    elif backend == 'ort-trt':
        TRT_CACHE.mkdir(exist_ok=True)
        chain = [('TensorrtExecutionProvider', {
            'trt_fp16_enable': True, 'trt_engine_cache_enable': True,
            'trt_engine_cache_path': str(TRT_CACHE), 'trt_timing_cache_enable': True,
            'trt_timing_cache_path': str(TRT_CACHE)}), ('CUDAExecutionProvider', {})]
    else:
        chain = []
    chain.append(('CPUExecutionProvider', {}))
    with captured_stderr() as log:
        sess = ort.InferenceSession(str(model), sess_options=opts,
                                    providers=[n for n, _ in chain],
                                    provider_options=[o for _, o in chain])
    found = CAPABILITY.findall(log[0])
    if backend == 'ort-cpu':
        cover = 'all on the CPU'
    elif found:
        parts, nodes, taken = (int(v) for v in found[-1])
        cover = f'{taken}/{nodes} nodes in {parts} pieces'
    else:
        cover = 'no capability line (' + ','.join(sess.get_providers()) + ')'
    return sess, cover


class Detector:
    """One model on one backend: detect(bgr) -> [(name, score, x1, y1, x2, y2)]."""

    def __init__(self, model, backend, threshold=0.5):
        from aav_detector_py.detr import input_size
        self.kind, self.backend, self.threshold = kind_of(model), backend, threshold
        self.names = coco_names()
        # D-FINE's 80 classes are COCO's ids in order.
        self.dfine_ids = sorted(self.names)
        self.coverage = 'n/a'
        if backend == 'ultralytics':
            from ultralytics import YOLO
            self.yolo = YOLO(str(model), task='detect')
            self.coverage = 'Ultralytics (its own choice of compute units)'
            return
        if backend == 'coreml':
            import coremltools as ct
            self.ml = ct.models.MLModel(str(model), compute_units=ct.ComputeUnit.ALL)
            first = self.ml.get_spec().description.input[0]
            self.input = first.name
            self.height, self.width = input_size(first.type.multiArrayType.shape)
            self.coverage = 'Core ML, all compute units (its own split)'
            return
        self.sess, self.coverage = ort_session(model, backend)
        first = self.sess.get_inputs()[0]
        self.input = first.name
        self.height, self.width = input_size(first.shape)

    def run(self, feeds):
        if self.backend == 'coreml':
            return self.ml.predict(feeds)
        names = [o.name for o in self.sess.get_outputs()]
        return dict(zip(names, self.sess.run(None, feeds)))

    def detect(self, bgr):
        import numpy as np
        from aav_detector_py.detr import decode, preprocess, split_outputs
        if self.backend == 'ultralytics':
            r = self.yolo.predict(bgr, conf=self.threshold, imgsz=640, verbose=False)[0]
            return [(r.names[int(c)], float(s), *map(float, b)) for b, s, c in
                    zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist())]
        h, w = bgr.shape[:2]
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        if self.kind == 'rfdetr':
            out = self.run({self.input: preprocess(rgb, self.height, self.width)})
            corners, scores, classes = decode(*split_outputs(out), w, h, self.threshold)
            ids = classes.tolist()
        else:   # D-FINE: RGB 0-1, 640 x 640, no mean or spread
            import cv2
            x = cv2.resize(rgb, (self.width, self.height), interpolation=cv2.INTER_LINEAR)
            x = np.ascontiguousarray((x.astype(np.float32) / 255.0).transpose(2, 0, 1)[None])
            if self.backend == 'coreml':   # the model alone: boxes and logits, as RF-DETR's
                corners, scores, classes = decode(*split_outputs(self.run({self.input: x})),
                                                  w, h, self.threshold)
            else:   # the official export, its postprocessor inside: labels, boxes, scores
                out = self.run({self.input: x,
                                'orig_target_sizes': np.array([[w, h]], dtype=np.int64)})
                keep = out['scores'][0] > self.threshold
                corners, scores, classes = (out['boxes'][0][keep], out['scores'][0][keep],
                                            out['labels'][0][keep])
            ids = [self.dfine_ids[int(c)] for c in classes]
        return [(self.names.get(int(i), str(i)), float(s), *map(float, c))
                for i, s, c in zip(ids, scores.tolist(), corners.tolist())]


class Camera:
    """The newest picture from a camera (a number) or a file, read on its own thread."""

    def __init__(self, source):
        import cv2
        self.still = None
        if not source.isdigit() and Path(source).suffix.lower() in ('.jpg', '.jpeg', '.png'):
            self.still = cv2.imread(source)
            if self.still is None:
                raise RuntimeError(f'cannot read {source}')
            return
        self.cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open the camera {source}')
        self.lock = threading.Lock()
        self.frame, self.stamp, self.seq, self.running = None, 0.0, 0, True
        self.thread = threading.Thread(target=self.grab, daemon=True)
        self.thread.start()

    def grab(self):
        while self.running:
            ok, frame = self.cap.read()
            if ok:
                with self.lock:
                    self.frame, self.stamp, self.seq = frame, time.monotonic(), self.seq + 1

    def newest(self, after):
        """Return (picture, its time, its number) newer than `after`, waiting up to 2 s."""
        if self.still is not None:
            return self.still, time.monotonic(), after + 1
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            with self.lock:
                if self.frame is not None and self.seq > after:
                    return self.frame, self.stamp, self.seq
            time.sleep(0.002)
        raise RuntimeError('the camera sent no picture for 2 s')

    def close(self):
        if self.still is None:
            self.running = False
            self.thread.join(2.0)
            self.cap.release()


def draw(bgr, boxes):
    """Return a JPEG of the picture with each box and its name."""
    import cv2
    picture = bgr.copy()
    for name, score, x1, y1, x2, y2 in boxes:
        cv2.rectangle(picture, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 2)
        cv2.putText(picture, f'{name} {score:.2f}', (int(x1), max(20, int(y1) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    ok, jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, 75])
    return jpeg.tobytes() if ok else b''


def run(args, shared, stop):
    """Run the detector on the camera until stop or --seconds; return the summary dict."""
    import psutil
    from cam_stats import percentile
    me = psutil.Process()
    load_start = time.perf_counter()
    det = Detector(args.model, args.backend, args.threshold)
    load_s = time.perf_counter() - load_start
    cam = Camera(args.camera)
    try:
        seq = 0
        frame, _, seq = cam.newest(seq)
        for _ in range(5):   # warm-up: Core ML and TensorRT compile on the first runs
            det.detect(frame)
        me.cpu_percent(None)
        rss_peak, infer, scores = 0, [], {}
        start = time.monotonic()
        best_jpeg = None
        while not stop.is_set():
            frame, stamp, seq = cam.newest(seq)
            t0 = time.perf_counter()
            boxes = det.detect(frame)
            infer.append(1000.0 * (time.perf_counter() - t0))
            now = time.monotonic()
            for name, score, *_ in boxes:
                scores.setdefault(name, []).append(score)
            jpeg = draw(frame, boxes)
            with shared.lock:
                shared.stats.add(now, stamp, [b[0] for b in boxes])
                shared.jpeg = jpeg
                shared.lock.notify_all()
            best_jpeg = jpeg
            rss_peak = max(rss_peak, me.memory_info().rss)
            if args.seconds and now - start >= args.seconds:
                break
        cpu = me.cpu_percent(None)
    finally:
        cam.close()
    if args.snapshot and best_jpeg:
        Path(args.snapshot).write_bytes(best_jpeg)
    with shared.lock:
        s = shared.stats.summary()
    s.update({
        'model': Path(args.model).name, 'backend': args.backend, 'coverage': det.coverage,
        'load_s': round(load_s, 1),
        'infer_ms_median': round(percentile(infer, 0.5), 1),
        'infer_ms_95': round(percentile(infer, 0.95), 1),
        'cpu_percent': round(cpu, 0), 'rss_mb_peak': round(rss_peak / 2**20),
        'top_score': {n: round(max(v), 2) for n, v in sorted(scores.items())},
    })
    return s
