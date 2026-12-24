"""
A virtual car's IMU part alone: the imu slot of a car file (physics and sensor parts, step 1).

  ros2 launch aav_sim_models part_imu.launch.py [imu_part:=sim|off] [use_sim_time:=true]
      [model_file:=] [model_rate:=200] [model_noise:=]

ravensim.launch.py includes this file, so the IMU starts exactly as before; with
keeper_slots naming imu (sim.launch.py keeper:=true), the parts keeper starts it alone
instead, as one slot's process group (docs/designs/2026-12-03_digital-twin.md, sections
4 and 5; docs/designs/2026-12-06_physics-and-sensor-parts.md, step 1).

  imu_part:=sim    sim_imu as always (the default): Ravensim's IMU, with covariances
  imu_part:=off    nothing: no /sensors/imu/data_raw (the sensor watchdog then holds the car)

model_file, model_rate, model_noise (empty, the default: sim_imu's own covariances, as
always): under sensor_noise:=measured, ravensim.launch.py passes the IMU component's model
file, rate and overrides (aav_description car_file.py imu_relay_params), so sim_imu's
covariances say what Ravensim adds.

The IMU's place is vehicle.yaml's imu_link. sim_imu subscribes vehicle/sim/imu and
vehicle/sim/odom and publishes /sensors/imu/data_raw (aav_sim_models sim_imu.py).
"""

from aav_description import vehicle, watching
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

IMU_PARTS = ('sim', 'off')


def check_imu_part(name):
    """Return imu_part:= checked: sim or off."""
    name = name.strip().lower()
    if name not in IMU_PARTS:
        raise ValueError(f'imu_part:={name}: pick one of {", ".join(IMU_PARTS)}')
    return name


def model_parameters(model_file, model_rate, model_noise):
    """Return sim_imu's model parameters: none without a model file (today's covariances)."""
    if not model_file.strip():
        return {}
    return {'model_file': model_file.strip(), 'model_rate': float(model_rate or 200.0),
            'model_noise': model_noise}


def imu_nodes(context):
    part = check_imu_part(LaunchConfiguration('imu_part').perform(context))
    if part == 'off':
        return []
    mount = vehicle.load()['sensors']['imu_link']['xyz']
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    model = model_parameters(*(LaunchConfiguration(name).perform(context)
                               for name in ('model_file', 'model_rate', 'model_noise')))
    # Rust (aav_sim_nodes): namespace='/' so these dicts reach it as they reach Python.
    return [Node(package='aav_sim_nodes', executable='sim_imu', name='sim_imu', namespace='/',
                 parameters=[{'imu_x': float(mount[0]), **model},
                             {'use_sim_time': sim_time},
                             # watch:=, trace:= (aav_watch), for the keeper's own launch.
                             watching.node_parameters(watching.from_configurations(
                                 context.launch_configurations))])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('imu_part', default_value=IMU_PARTS[0],
                              description='sim (sim_imu as always) or off (no IMU)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('model_file', default_value='',
                              description="the IMU's sensor model file (empty: sim_imu's "
                                          'own covariances, as always)'),
        DeclareLaunchArgument('model_rate', default_value='',
                              description='Hz: the IMU component rate (empty: 200)'),
        DeclareLaunchArgument('model_noise', default_value='',
                              description="the model's overrides, YAML text"),
        OpaqueFunction(function=imu_nodes),
    ])
