"""
models: the detector choice, the Rust stream-core models.rs's yardstick.

Until 17 Dec the Python camera_stream loaded aav_detector_py's models here (RF-DETR or
YOLO, in PyTorch, Core ML or TensorRT). Both are gone (tag
save/camera-stream-detector-py-2026-12-17): the streams run `none`, and the detector
(aav_detector, Rust) reads their pictures. make() for a model raises ImportError.
"""

DETECTORS = ('rfdetr', 'yolo', 'none')


class NoModel:
    """No detector: every picture has no boxes."""

    detector, model, device = 'none', '', ''

    def detect(self, bgr, confidence=0.5, labels=None):
        return []


def make(detector: str, model: str, device: str, image_size: int, log, root: str):
    """
    Return the stream's detector: none only.

    ValueError for a bad choice; ImportError for a model (the streams run none since 17 Dec).
    """
    kind = detector.strip().lower()
    if kind not in DETECTORS:
        raise ValueError(f'detector:={detector}: use one of {", ".join(DETECTORS)}')
    if kind == 'none':
        return NoModel()
    raise ImportError(f'detector:={kind}: the streams run no model since 17 Dec; '
                      "aav_detector's detector reads their pictures")
