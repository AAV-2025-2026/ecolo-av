"""
The object detector, on the camera's images: RF-DETR by default, or YOLO.

  pixi run detect                       # RF-DETR Nano, on /sensors/camera/front_left/image_raw
  pixi run detect picture:=ros/perception/aav_detector_py/test/stop_sign.jpg   # a test picture
  pixi run detect detector:=yolo        # YOLO instead (models/yolo11n.pt)
  pixi run detect detector:=yolo model:=models/best.pt labels:="stop sign"

What you can set:
  detector    rfdetr (the default: RF-DETR, Apache-2.0) or yolo (YOLO, AGPL-3.0)
  model       the model file; empty (the default) = the detector's own:
              rfdetr: models/rf-detr-nano.pth (or rf-detr-small.pth...)
              yolo:   models/yolo11n.pt (or a .mlpackage, Core ML; or a .engine, TensorRT)
  device      auto (the default): the GPU this computer has, CUDA or a Mac's Metal, else
              the CPU. Or PyTorch's own names: cuda, cuda:N, mps (Metal) or cpu. A .engine
              or .mlpackage model picks its own hardware
  confidence  the lowest score kept, 0 to 1
  labels      the labels to keep, comma-separated; empty keeps them all
  image       the camera topic to read
  extra_images  more camera topics for the same model, comma-separated (the rear camera:
              /sensors/camera/rear/image_raw); empty, the default: none
  compressed  true: read <image>/compressed (JPEG) instead: for a laptop on the car's WiFi
  picture     an image or video file, published as the camera (image_publisher), for tests
  node_name   the node's name: object_detector, or object_detector_<machine> on the car. One
              detector per computer, each under its own name, all on /perception/detections
  use_sim_time  true in Ravensim (sim.launch.py): the detector is a process, not a launch_ros
              Node, so launch_ros's SetParameter doesn't reach it
  detector_impl  auto (the default): rust where it is built and can read the model, else
              python. rust: aav_detector, RF-DETR through Core ML itself on a Mac
              (models/rf-detr-nano.mlpackage) or ONNX Runtime (models/rf-detr-nano.onnx;
              device: auto, cpu, coreml, tensorrt); raw pictures only (docs/onnx.md; not
              built on Linux yet). python: aav_detector_py, PyTorch
  detector_backend  the Rust detector's runtime: auto (the default: Core ML itself on a Mac,
              when its .mlpackage is here; else ONNX Runtime), coreml or ort

The detector runs as `python3 -m aav_detector_py.detector`: the python3 of the environment that
started the launch, so the ml environment's PyTorch is the one it finds. The Rust one is
aav_detector's `detector`, with the same arguments, name and topics.
"""

import os

from aav_description import vehicle
from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage


def rust_is_built():
    """Return whether aav_detector's detector is installed (docs/onnx.md: not on Linux)."""
    try:
        prefix = get_package_prefix('aav_detector')
    except PackageNotFoundError:
        return False
    return os.path.isfile(os.path.join(prefix, 'lib', 'aav_detector', 'detector'))


def detector(context):
    """Return the detector's process: the Rust one or the Python one (pick_detector_impl)."""
    arg = LaunchConfiguration

    def now(name):
        return arg(name).perform(context)

    root = os.environ.get('PIXI_PROJECT_ROOT', os.getcwd())
    models = [os.path.join(root, 'models', name)
              for name in ('rf-detr-nano.onnx', 'rf-detr-nano.mlpackage')]
    impl = vehicle.pick_detector_impl(
        now('detector_impl'), rust_is_built(), any(os.path.exists(m) for m in models),
        detector=now('detector'), model=now('model'), compressed=now('compressed'))
    program = ([ExecutableInPackage('detector', 'aav_detector')] if impl == 'rust'
               else ['python3', '-m', 'aav_detector_py.detector'])
    # The same for both: the node's name, its parameters and its topics.
    args = ['--ros-args',
            '-r', ['__node:=', arg('node_name')],
            '-p', ['detector:=', arg('detector')],
            '-p', ['model:="', arg('model'), '"'],
            '-p', ['device:=', arg('device')],
            '-p', ['confidence:=', arg('confidence')],
            '-p', ['labels:="', arg('labels'), '"'],
            '-p', ['compressed:=', arg('compressed')],
            '-p', ['publish_image:=', arg('publish_image')],
            '-p', ['extra_images:="', arg('extra_images'), '"'],
            '-p', ['use_sim_time:=', arg('use_sim_time')],
            '-r', ['image:=', arg('image')],
            '-r', 'detections:=/perception/detections',
            '-r', 'detections/image:=/perception/detections/image']
    if impl == 'rust':
        # The Rust node's own: which runtime (the Python has none).
        args += ['-p', ['backend:=', arg('detector_backend')]]
    print(f'[detector.launch.py] the detector: {impl}', flush=True)
    return [ExecuteProcess(name=arg('node_name'), output='screen', emulate_tty=True,
                           cmd=program + args)]


def generate_launch_description():
    arg = LaunchConfiguration
    picture = PythonExpression(["'", arg('picture'), "' != ''"])

    return LaunchDescription([
        DeclareLaunchArgument('detector', default_value='rfdetr',
                              description='rfdetr (RF-DETR) or yolo (YOLO)'),
        DeclareLaunchArgument('model', default_value='',
                              description="the model file; empty = the detector's own"),
        DeclareLaunchArgument('device', default_value='auto'),
        DeclareLaunchArgument('detector_backend', default_value='auto',
                              description="the Rust detector's runtime: auto (Core ML itself "
                                          'on a Mac, else ONNX Runtime), coreml or ort'),
        DeclareLaunchArgument('confidence', default_value='0.5'),
        DeclareLaunchArgument('labels', default_value=''),
        DeclareLaunchArgument('image', default_value='/sensors/camera/front_left/image_raw'),
        DeclareLaunchArgument('extra_images', default_value='',
                              description='more camera topics, comma-separated'),
        DeclareLaunchArgument('publish_image', default_value='true',
                              description='false: no /perception/detections/image (a big '
                                          'picture a frame that nobody may read)'),
        DeclareLaunchArgument('compressed', default_value='false',
                              description='read <image>/compressed (JPEG), for WiFi'),
        DeclareLaunchArgument('picture', default_value=''),
        DeclareLaunchArgument('node_name', default_value='object_detector'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('detector_impl', default_value=vehicle.DEFAULT_DETECTOR_IMPL,
                              description='auto, python (aav_detector_py) or rust '
                              '(aav_detector, ONNX Runtime)'),
        Node(
            package='image_publisher', executable='image_publisher_node', name='test_camera',
            parameters=[{'filename': arg('picture'), 'publish_rate': 10.0,
                         'frame_id': 'camera_left_link'}],
            remappings=[('image_raw', arg('image')),
                        ('camera_info', '/sensors/camera/front_left/camera_info')],
            condition=IfCondition(picture),
        ),
        OpaqueFunction(function=detector),
    ])
