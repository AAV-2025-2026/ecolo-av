"""
Navigation's path follower alone: the follower slot of a car file.

  ros2 launch aav_navigation part_follower.launch.py [tracker:=mpc]
      [reversing:=false] [max_speed:=] [speed_loop:=default] [map_correction:=slow]
      [mpc_corridor:=false] [car_command:=false] [reference:=trajectory]
      [trajectory:=true] [behaviour:=false] [lane_map:=] [lane_route:=] [lane_costs:=]
      [lanemap:=] [lane_graph:=lanemap]
      [ghost:=false] [virtual_things:=false] [use_sim_time:=false]

The digital twin, step 2 (docs/designs/2026-12-03_digital-twin.md, section 4).
navigation.launch.py includes this file with its own arguments, so the follower starts
exactly as before; the parts keeper (step 3) can start it alone. The arguments mean what
they mean in navigation.launch.py.

| tracker | Node | Package |
|---|---|---|
| mpc (the only one since 15 Dec) | mpc | aav_mpc: the one MPC, with its barriers |

It serves /follow_path (the navigator calls it), reads the local costmap, /tf and the
odometry, and publishes cmd_vel_nav (the smoother reads it); with car_command:=true also
its steering angle on /drivers/nav/follower/car_cmd; with reference:=trajectory it reads
/world/trajectory. Nav2's own numbers (nav2.yaml's speed and checks).
"""

from aav_description import lane_map, vehicle, watching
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
    # watch:=, trace:= (aav_watch): not declared, so navigation.launch.py's reach this; the
    # parts keeper's own launch of this file passes them as arguments.
    watched = watching.from_configurations(context.launch_configurations)
    return [Node(package=package, executable=name, name=name, namespace='/',
                 output='screen', respawn=True, respawn_delay=RESPAWN_DELAY,
                 parameters=[*parameters, watching.node_parameters(watched)])]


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
    # TODO 186: slow, the nodes' own rates; newest, the old way (no slew). A switch of
    # its own, not a rate: the node's file would win over a rate set here.
    correction = text(context, 'map_correction')
    if correction not in ('slow', 'newest'):
        raise ValueError(f'map_correction:={correction}: slow or newest')
    map_correction = correction == 'slow'
    if tracker == 'mpc':
        # aav_mpc (Rust): the one MPC. Its calm line, the sideways jerk's cost and the
        # barriers are always on: config/mpc.yaml.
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
            # lanemap:= (or lane_graph:=lanemap, the default): the lane layer's lines
            # instead (step 5); no layer beside the lane map: lanes.yaml.
            lanemap = lane_map.lanemap_for(text(context, 'lanemap'),
                                           text(context, 'lane_graph'), lanes_file)
            if lanes_file or lanemap:
                extra.update(vehicle.mpc_corridor_params(cfg, lanes_file, lanemap))
            else:
                print('[navigation.launch.py] mpc_corridor:=true, but no lane map '
                      '(lane_route:=, lane_costs:=, lane_map:= or lanemap:=): the tube only',
                      flush=True)
        return ('mpc', 'aav_mpc',
                [own, vehicle.mpc_params(nav2, cfg, ego, max_speed, speed_loop,
                                         reversing=reversing),
                 {'use_sim_time': use_sim_time,
                  'map_correction': map_correction, **extra, **car_topic,
                  **trajectory_topic}])
    raise ValueError(f'tracker:={tracker}: no such follower')


# Each argument and its default: navigation.launch.py's own.
ARGUMENTS = {
    'tracker': vehicle.DEFAULT_TRACKER, 'reversing': 'false', 'max_speed': '',
    'speed_loop': vehicle.DEFAULT_SPEED_LOOP, 'map_correction': 'slow',
    'mpc_corridor': 'false', 'car_command': 'false',
    'reference': vehicle.DEFAULT_REFERENCE, 'trajectory': vehicle.DEFAULT_TRAJECTORY,
    'behaviour': 'false', 'lane_map': '', 'lane_route': '', 'lane_costs': '',
    'lanemap': '', 'lane_graph': lane_map.DEFAULT_LANE_GRAPH,
    'ghost': 'false', 'virtual_things': 'false', 'use_sim_time': 'false'}


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default)
         for name, default in ARGUMENTS.items()]
        + [OpaqueFunction(function=follower)])
