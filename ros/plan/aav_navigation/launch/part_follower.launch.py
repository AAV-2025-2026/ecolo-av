"""
Navigation's path follower alone: the follower slot of a car file.

  ros2 launch aav_navigation part_follower.launch.py [tracker:=mppi|mpc]
      [reversing:=false] [max_speed:=] [speed_loop:=default] [map_correction:=slow]
      [mppi_steer_gamma:=] [mppi_batch:=] [mppi_sampling:=]
      [mpc_corridor:=false] [car_command:=false] [reference:=trajectory]
      [trajectory:=true] [behaviour:=false] [lane_map:=] [lane_route:=] [lane_costs:=]
      [ghost:=false] [virtual_things:=false] [use_sim_time:=false]

The digital twin, step 2 (docs/designs/2026-12-03_digital-twin.md, section 4).
navigation.launch.py includes this file with its own arguments, so the follower starts
exactly as before; the parts keeper (step 3) can start it alone. The arguments mean what
they mean in navigation.launch.py.

| tracker | Node | Package |
|---|---|---|
| mppi (the default) | mppi | aav_mppi: Nav2's MPPI with the actuators' lag |
| mpc | mpc | aav_mpc: the one MPC, a challenger |

Each serves /follow_path (the navigator calls it), reads the local costmap, /tf and the
odometry, and publishes cmd_vel_nav (the smoother reads it); with car_command:=true also
its steering angle on /drivers/nav/follower/car_cmd; with reference:=trajectory it reads
/world/trajectory. Nav2's own numbers (nav2.yaml's speed and checks), so every follower
is held to the same.
"""

from aav_description import vehicle
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

# The ghost's marker (aav_ghost), which mpc's barriers read with ghost:=true.
GHOST_MARKER = '/safety/ghost/marker'
# The virtual things (aav_peer virtual_things), which mpc's barriers read with
# virtual_things:=true.
VIRTUAL_THINGS = '/world/virtual/things'
# As navigation.launch.py's other nodes: restarted 1 s after it dies.
RESPAWN_DELAY = 1.0


def text(context, name):
    return LaunchConfiguration(name).perform(context)


def flag(context, name):
    return text(context, name).lower() == 'true'


def follower(context):
    """Return the follower node tracker:= names, with navigation's settings."""
    name, package, parameters = follower_spec(context)
    return [Node(package=package, executable=name, name=name, namespace='/',
                 output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
                 parameters=parameters)]


def follower_spec(context):
    """
    Return the follower tracker:= names: (node name, package, parameters).

    Its own node (follower), or a part of the navigation group (navigation.launch.py
    nav_group:=true, which loads this file to ask): the same name and parameters.
    """
    use_sim_time = flag(context, 'use_sim_time')
    ghost = flag(context, 'ghost')
    virtual_things = flag(context, 'virtual_things')
    reversing = flag(context, 'reversing')
    behaviour = flag(context, 'behaviour')
    tracker = vehicle.check_tracker(text(context, 'tracker'), reversing)
    # The spine's speed loop profile the car runs: every model of the car here assumes it.
    speed_loop = vehicle.check_speed_loop(text(context, 'speed_loop'), tracker)
    speed = text(context, 'max_speed').strip()
    max_speed = float(speed) if speed else None
    cfg = vehicle.load()
    share = FindPackageShare('aav_navigation').perform(context)
    with open(f'{share}/config/nav2.yaml') as f:
        nav2 = yaml.safe_load(f)
    with open(FindPackageShare('aav_ego').perform(context) + '/config/ego.yaml') as f:
        ego = yaml.safe_load(f)['ego']['ros__parameters']
    # car_command:=true (1 Dec): the follower's steering angle beside each twist.
    car_command = vehicle.check_car_command(text(context, 'car_command'), tracker)
    car_topic = {'car_topic': '/drivers/nav/follower/car_cmd' if car_command else ''}
    # reference:=trajectory: the follower's speed from /world/trajectory, which only the
    # behaviour planner with trajectory:=true writes; else the path's.
    reference = vehicle.check_reference(text(context, 'reference'), tracker,
                                        flag(context, 'trajectory') and behaviour)
    trajectory_topic = {'trajectory_topic': vehicle.TRAJECTORY_TOPIC
                        if reference == 'trajectory' else ''}
    lane_costs = text(context, 'lane_costs').strip()
    lane_route = text(context, 'lane_route').strip()
    # behaviour:=true with a lane map: the road ahead has edges. mppi's LaneCritic
    # keeps the car between them (TODO 169). Without one, the path as planned.
    lane = behaviour and bool(text(context, 'lane_map').strip())
    # TODO 186: slow, the nodes' own rates; newest, the old way (no slew). A switch of
    # its own, not a rate: the node's file would win over a rate set here.
    correction = text(context, 'map_correction')
    if correction not in ('slow', 'newest'):
        raise ValueError(f'map_correction:={correction}: slow or newest')
    slew = {'map_correction': correction == 'slow'}
    # TODO 168: mppi's control cost on its steering (empty: nav2.yaml's steer_gamma, 0.05).
    gamma = text(context, 'mppi_steer_gamma').strip()
    if gamma:
        slew['steer_gamma'] = vehicle.check_steer_gamma(gamma)
    # TODO 152: mppi's samples a tick (empty: nav2.yaml's batch_size, 1000).
    batch = text(context, 'mppi_batch').strip()
    if batch:
        slew['batch_size'] = vehicle.check_mppi_batch(batch)
    # TODO 212: mppi samples the steering's change (smooth), a challenger.
    sampling = text(context, 'mppi_sampling').strip()
    if sampling:
        slew['sampling'] = vehicle.check_mppi_sampling(sampling)
    if tracker == 'mpc':
        # aav_mpc (Rust): the one MPC, a challenger to mppi. Its calm line, the
        # sideways jerk's cost and the barriers are always on: config/mpc.yaml.
        own = FindPackageShare('aav_mpc').perform(context) + '/config/mpc.yaml'
        # The tube (0.3 m) and the barriers' gamma are tuned in that yaml, not here.
        extra = {}
        # The behaviour's holds for something moving: its progress check waits (4 Dec).
        if behaviour:
            extra['road_ahead_topic'] = vehicle.ROAD_AHEAD_TOPIC
        # The ghost's circles: read only when the ghost runs (ghost:=true), so the car
        # never subscribes a pretend person's topic.
        if ghost:
            extra['barriers.topic'] = GHOST_MARKER
        # The virtual things (the peer-to-peer world): their own few circles, only then.
        if virtual_things:
            extra['barriers.virtual_things_topic'] = VIRTUAL_THINGS
        # The corridor (Ben, 26 Nov; a challenger, off by default): the room each side to
        # the lane's two lines, from the lane map the planner or the costmap reads.
        if vehicle.check_mpc_corridor(text(context, 'mpc_corridor')):
            lanes_file = lane_route or lane_costs or text(context, 'lane_map').strip()
            if lanes_file:
                extra.update(vehicle.mpc_corridor_params(cfg, lanes_file))
            else:
                print('[navigation.launch.py] mpc_corridor:=true, but no lane map '
                      '(lane_route:=, lane_costs:= or lane_map:=): the tube only', flush=True)
        return ('mpc', 'aav_mpc',
                [own, vehicle.mpc_params(nav2, cfg, ego, max_speed, speed_loop,
                                         reversing=reversing),
                 {'use_sim_time': use_sim_time,
                  'map_correction': slew['map_correction'], **extra, **car_topic,
                  **trajectory_topic}])
    # aav_mppi (Rust): Nav2's MPPI with the actuators' lag in its model. nav2.yaml's
    # MPPI block and checks, vehicle.yaml's actuators, ego.yaml's ramps; our local costmap.
    own = FindPackageShare('aav_mppi').perform(context) + '/config/mppi.yaml'
    return ('mppi', 'aav_mppi',
            [own, vehicle.mppi_params(nav2, cfg, ego, max_speed, reversing, lane, speed_loop),
             {'use_sim_time': use_sim_time,
              'costmap_topic': vehicle.COSTMAP_RAW_TOPICS['own'], **slew,
              **car_topic, **trajectory_topic}])


# Each argument and its default: navigation.launch.py's own.
ARGUMENTS = {
    'tracker': vehicle.DEFAULT_TRACKER, 'reversing': 'false', 'max_speed': '',
    'speed_loop': vehicle.DEFAULT_SPEED_LOOP, 'map_correction': 'slow',
    'mppi_steer_gamma': '', 'mppi_batch': '', 'mppi_sampling': '',
    'mpc_corridor': 'false', 'car_command': 'false',
    'reference': vehicle.DEFAULT_REFERENCE, 'trajectory': vehicle.DEFAULT_TRAJECTORY,
    'behaviour': 'false', 'lane_map': '', 'lane_route': '', 'lane_costs': '',
    'ghost': 'false', 'virtual_things': 'false', 'use_sim_time': 'false'}


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default)
         for name, default in ARGUMENTS.items()]
        + [OpaqueFunction(function=follower)])
