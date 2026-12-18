"""
Two helpers stop_sign.py's yardstick needs, kept from aav_detector_py (removed 17 Dec).

normal_label was boxes.py's, is_optical ground.py's (tag
save/camera-stream-detector-py-2026-12-17). No ROS.
"""


def normal_label(label: str) -> str:
    """'Stop_Sign' (the 2024-25 model) and 'stop sign' (the stock model) are the same label."""
    return ' '.join(label.replace('_', ' ').replace('-', ' ').lower().split())


def is_optical(frame_id: str) -> bool:
    """Return True for an optical frame's name (REP-103: z forward, x right, y down)."""
    return frame_id.endswith(('_optical', '_optical_frame'))
