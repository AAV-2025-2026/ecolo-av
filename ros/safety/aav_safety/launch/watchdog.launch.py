"""
The sensor watchdog: stops Nav2 and the AI slot when a sensor they need dies or lies.

  ros2 launch aav_safety watchdog.launch.py inputs:=odom,imu,gps,local,global
      [use_sim_time:=false] [watchdog_impl:=rust] [stands_topic:=] [stands_max_age:=0]

inputs: the names in config/sensor_watchdog.yaml to watch, comma-separated; each profile
passes the sensors it has (sim.launch.py, bench.launch.py, car.launch.py with Nav2).
twist_mux's sensors lock (aav_command_mux config/twist_mux.yaml) reads its
/safety/sensor_watchdog/lock. docs/simulation.md ("Sensor failures on purpose").

stands_topic: a std_msgs/Bool saying the car is on its stands, where the wheels turn while
the car stands still: the wheels' cross check (against the IMU and the GPS) pauses while it
says true, and starts afresh once it says false. Empty (the default): never on stands.
Both read the stands interlock's heartbeat, /safety/stands (stands_max_age 0.3 s): on the
car with target:=stands, the hardware's; in sim.launch.py, sim_adapter's while Ravensim's car
is on its jacks.

watchdog_impl (rust): aav_watchdog, the default since Ben decided (16 Nov: "watchdog in
rust sure"). The Python node went on 20 Nov (tag save/python-safety-nodes); this package
keeps its maths, config and launch files.
"""

from aav_description import vehicle
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def watchdog(context):
    names = [n.strip() for n in LaunchConfiguration('inputs').perform(context).split(',')
             if n.strip()]
    config = FindPackageShare('aav_safety').perform(context) + '/config/sensor_watchdog.yaml'
    sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    impl = vehicle.check_watchdog_impl(LaunchConfiguration('watchdog_impl').perform(context))
    stands_topic = LaunchConfiguration('stands_topic').perform(context).strip()
    stands_max_age = float(LaunchConfiguration('stands_max_age').perform(context))
    # inputs isn't in the file, so this dict adds it rather than losing to the file.
    return [Node(package=vehicle.WATCHDOG_IMPLS[impl], executable='sensor_watchdog',
                 name='sensor_watchdog', namespace='/',
                 output='screen',
                 parameters=[config, {'inputs': names, 'use_sim_time': sim_time,
                                      'stands_topic': stands_topic,
                                      'stands_max_age': stands_max_age}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('inputs', default_value='odom,imu,gps,local,global',
                              description='which of config/sensor_watchdog.yaml to watch'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('stands_topic', default_value='',
                              description='true on it: the car is on its stands (the '
                                          "wheels' cross check pauses); empty: never"),
        DeclareLaunchArgument('stands_max_age', default_value='0.0',
                              description="s a true on stands_topic counts; 0: latched"),
        DeclareLaunchArgument('watchdog_impl', default_value=vehicle.DEFAULT_WATCHDOG_IMPL,
                              description='rust (aav_watchdog; the Python removed '
                                          '20 Nov)'),
        OpaqueFunction(function=watchdog),
    ])
