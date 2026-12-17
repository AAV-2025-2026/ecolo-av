"""Which detector runs: what was asked, or for auto whichever can run here."""

from aav_description.vehicle import DEFAULT_DETECTOR_IMPL, pick_detector_impl
import pytest


def test_auto_takes_rust_only_where_it_can_run():
    assert DEFAULT_DETECTOR_IMPL == 'auto'
    assert pick_detector_impl('auto', built=True, has_model=True) == 'rust'
    assert pick_detector_impl('auto', built=False, has_model=True) == 'python'   # Linux
    assert pick_detector_impl('auto', built=True, has_model=False) == 'python'


@pytest.mark.parametrize('settings', [
    {'detector': 'yolo'},
    {'model': 'models/rf-detr-nano.engine'},     # the Orin's TensorRT file
    {'model': 'models/rf-detr-small.pth'},
    {'compressed': 'true'},
])
def test_auto_takes_python_for_what_rust_cannot_read(settings):
    assert pick_detector_impl('auto', built=True, has_model=True, **settings) == 'python'


def test_an_onnx_model_named_by_hand_is_rusts():
    assert pick_detector_impl('auto', True, False, model='models/mine.onnx') == 'rust'


def test_what_is_asked_for_by_name_is_what_runs():
    assert pick_detector_impl('Rust', built=False, has_model=False) == 'rust'
    assert pick_detector_impl('python', built=True, has_model=True) == 'python'
    with pytest.raises(ValueError, match='pick one of auto, python, rust'):
        pick_detector_impl('cpp', True, True)


def test_a_core_ml_package_named_by_hand_is_rusts():
    """The Rust detector runs Core ML itself on a Mac (backend:=auto or coreml)."""
    assert pick_detector_impl('auto', True, False, model='models/mine.mlpackage') == 'rust'
    assert pick_detector_impl('auto', False, False, model='models/mine.mlpackage') == 'python'
