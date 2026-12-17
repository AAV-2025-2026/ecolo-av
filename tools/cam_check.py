#!/usr/bin/env python3
"""
The camera and the detector, live: boxes, names and numbers on a page of their own.

    pixi run cam-check                    # camera 0 (a MacBook's own), until Ctrl-C
    pixi run cam-check --camera 1         # a USB camera
    pixi run cam-check --camera picture.jpg --seconds 20
    pixi run cam-check --seconds 30 --json   # the run's numbers at the end, as JSON
    pixi run -e ml python3 tools/cam_check.py --backend ort-coreml --model models/rf-detr-nano.onnx

--backend runs one detector in this process, no ROS (cam_direct.py): ONNX Runtime on the
CPU, Core ML or TensorRT, a Core ML .mlpackage, or Ultralytics; for comparing detectors
on the same scene (docs/detector-test.md). The page is the same.

It starts lab.launch.py with the camera (the Rust detector, Core ML on a Mac) in its own
process group, and stops it when this stops: Ctrl-C, --seconds, or an error. The camera
closes with it. Open http://localhost:8791: the picture with each box and its name, and
the numbers: pictures a second, ms from picture to boxes, people now, most at once.

Subscribes /perception/detections (vision_msgs/Detection2DArray), and the camera's
/sensors/camera/front_left/image_raw (sensor_msgs/Image) only while a page shows it, drawn
5 times a second. Publishes nothing. The detector publishes no outlined picture here.
"People now" and "most at once" count a box only once it is in 3 pictures in a row.
Saves no picture: the page's JPEG lives in memory only. The numbers: cam_stats.py.
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from cam_direct import BACKENDS
from cam_stats import CamStats

ROOT = Path(__file__).resolve().parents[1]
IMAGE = '/sensors/camera/front_left/image_raw'
DRAW_HZ = 5.0           # pictures a second on the page
DRAW_WIDTH = 960.0      # px across on the page
PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>cam-check</title>
<style>body{font:18px system-ui;margin:12px;background:#fff;color:#111}
#n{font-size:26px;font-weight:600;margin:8px 0}img{max-width:100%;border:1px solid #ccc}</style>
</head><body><div id="n">waiting for the camera...</div><img src="/stream.mjpg">
<script>setInterval(async()=>{try{const r=await fetch('/numbers');
document.getElementById('n').textContent=(await r.json()).line}catch(e){}},500)</script>
</body></html>"""


class Shared:
    """What the ROS thread hands the page: the newest JPEG and the numbers."""

    def __init__(self):
        self.lock = threading.Condition()
        self.jpeg = b''
        self.stats = CamStats()
        self.watching = 0       # pages showing the picture: only then is it read


def serve(shared, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path == '/numbers':
                with shared.lock:
                    body = json.dumps({'line': shared.stats.line(),
                                       **shared.stats.summary()}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(body)
            elif self.path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
                self.end_headers()
                with shared.lock:
                    shared.watching += 1
                try:
                    while True:
                        with shared.lock:
                            shared.lock.wait(2.0)
                            jpeg = shared.jpeg
                        if jpeg:
                            self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\n'
                                             b'Content-Length: %d\r\n\r\n' % len(jpeg))
                            self.wfile.write(jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with shared.lock:
                        shared.watching -= 1
            else:
                body = PAGE.encode()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.end_headers()
                self.wfile.write(body)

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def watch(shared, stop):
    """Run the ROS node until stop is set: the numbers, and the picture with its names."""
    import cv2
    import numpy
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection2DArray

    rclpy.init()
    node = Node('cam_check')
    boxes = []

    def on_detections(msg):
        now = node.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        found = []
        for d in msg.detections:
            if d.results:
                best = max(d.results, key=lambda r: r.hypothesis.score)
                found.append((best.hypothesis.class_id, best.hypothesis.score, d.bbox))
        boxes[:] = found
        with shared.lock:
            shared.stats.add(now, stamp, [f[0] for f in found])

    last_drawn = [0.0]

    def on_image(msg):
        # At most DRAW_HZ, made small first: the picture is 6 MB at 1080p, and drawing it
        # whole every frame starved the numbers (Ben's run, 15 Dec: 3.8 pictures/s).
        now = time.monotonic()
        if now - last_drawn[0] < 1.0 / DRAW_HZ:
            return
        last_drawn[0] = now
        picture = numpy.frombuffer(msg.data, numpy.uint8).reshape(msg.height, msg.width, -1)
        scale = min(1.0, DRAW_WIDTH / msg.width)
        picture = cv2.resize(picture, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if msg.encoding == 'rgb8':
            picture = cv2.cvtColor(picture, cv2.COLOR_RGB2BGR)
        for name, score, box in list(boxes):
            x0 = int((box.center.position.x - box.size_x / 2) * scale)
            y0 = int((box.center.position.y - box.size_y / 2) * scale)
            x1, y1 = int(x0 + box.size_x * scale), int(y0 + box.size_y * scale)
            cv2.rectangle(picture, (x0, y0), (x1, y1), (0, 0, 255), 2)
            cv2.putText(picture, f'{name} {score:.2f}', (max(0, x0), max(20, y0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        ok, jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with shared.lock:
                shared.jpeg = jpeg.tobytes()
                shared.lock.notify_all()

    node.create_subscription(Detection2DArray, '/perception/detections', on_detections, 10)
    pictures = None
    try:
        while not stop.is_set() and rclpy.ok():
            with shared.lock:
                watching = shared.watching > 0
            # The camera's picture only while a page shows it (reliable, newest only: a big
            # picture best-effort is lost whole when one piece is).
            if watching and pictures is None:
                pictures = node.create_subscription(Image, IMAGE, on_image, 1)
            elif not watching and pictures is not None:
                node.destroy_subscription(pictures)
                pictures = None
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def start_lab(camera, port, extra):
    """Start lab.launch.py with the camera, in its own process group."""
    cmd = ['ros2', 'launch', 'aav_bringup', 'lab.launch.py', f'camera:={camera}',
           f'port:={port}', *extra]
    log = open(os.path.join('/tmp', f'cam-check-{os.getpid()}.log'), 'w')
    return subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True), log.name


def stop_group(proc):
    """Stop the launch and everything it started (the camera closes): its process group."""
    for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(wait)
        except subprocess.TimeoutExpired:
            continue


def direct(args, shared, stop, server):
    """Run one model here (cam_direct.py) until --seconds or Ctrl-C; print its numbers."""
    import cam_direct
    if not args.model:
        print('cam-check: --backend needs --model', file=sys.stderr)
        return 2
    print(f'cam-check: {args.model} on {args.backend}, the camera {args.camera}; the page: '
          f'http://localhost:{args.port}. Ctrl-C stops.', flush=True)
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        summary = cam_direct.run(args, shared, stop)
    except KeyboardInterrupt:
        stop.set()
        return 1
    finally:
        server.shutdown()
    print(json.dumps(summary) if args.json else
          f"cam-check: {summary['model']} on {summary['backend']} ({summary['coverage']}): "
          f"{summary['per_second']} /s, detector {summary['infer_ms_median']} ms "
          f"(95 %: {summary['infer_ms_95']}), picture to boxes {summary['ms_median']} ms; "
          f"CPU {summary['cpu_percent']} %, {summary['rss_mb_peak']} MB; "
          f"seen: {summary['pictures_with'] or 'none'}. The camera is closed.")
    return 0 if summary['pictures'] else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--camera', default='0',
                    help="a camera's number (0: a MacBook's own; a USB one 1), or a file")
    ap.add_argument('--seconds', type=float, default=0.0, help='stop after; 0: Ctrl-C')
    ap.add_argument('--port', type=int, default=8791, help="this page's port")
    ap.add_argument('--web-port', type=int, default=8780, help="the Lab page's port")
    ap.add_argument('--json', action='store_true', help='the numbers at the end as JSON')
    ap.add_argument('--backend', choices=('ros',) + BACKENDS, default='ros',
                    help='ros: the launch and the Rust detector; else one model here, no ROS')
    ap.add_argument('--model', default='', help='the model file, with --backend')
    ap.add_argument('--threshold', type=float, default=0.5, help='lowest score kept')
    ap.add_argument('--snapshot', default='', help='with --backend: the last picture, boxed')
    ap.add_argument('launch', nargs='*', help='name:=value for lab.launch.py')
    args = ap.parse_args()

    shared = Shared()
    stop = threading.Event()
    server = serve(shared, args.port)
    if args.backend != 'ros':
        return direct(args, shared, stop, server)
    lab, log = start_lab(args.camera, args.web_port, args.launch)
    print(f'cam-check: the camera {args.camera} and the detector; the page: '
          f'http://localhost:{args.port} (the launch log: {log}). Ctrl-C stops.', flush=True)
    ros = threading.Thread(target=watch, args=(shared, stop), daemon=True)
    ros.start()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    start = time.monotonic()
    try:
        while not stop.is_set():
            time.sleep(1.0)
            with shared.lock:
                print(shared.stats.line(), flush=True)
            if lab.poll() is not None:
                print(f'cam-check: the launch stopped (exit {lab.returncode}): see {log}',
                      file=sys.stderr)
                break
            if args.seconds and time.monotonic() - start >= args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        stop_group(lab)
        server.shutdown()
        ros.join(3.0)
    with shared.lock:
        summary = shared.stats.summary()
    print(json.dumps(summary) if args.json else
          f'cam-check: {summary["pictures"]} pictures in {summary["seconds"]} s, '
          f'{summary["per_second"]} /s, {summary["ms_median"]} ms (95 %: {summary["ms_95"]}); '
          f'pictures with each name: {summary["pictures_with"] or "none"}; '
          f'most people at once: {summary["most_people"]}. The camera is closed.')
    return 0 if summary['pictures'] else 1


if __name__ == '__main__':
    sys.exit(main())
