"""
Which algorithms a run uses, in words for a screen: planner, follower, localizers.

No ROS. The launch file knows its choices (its launch arguments, already checked); this
turns them into rows of (what, which) for the cockpit's table, and one line for a
title. Unknown names are refused, so a screen never shows a planner that doesn't exist.
"""

from dataclasses import dataclass

# Nav2's planners and controllers went on 17 Nov (TODO 184): ours only.
PLANNERS = {
    'own': 'ours in Rust (aav_planner: the lattice, or Hybrid-A* with planner_search:=hybrid)',
}
CONTROLLERS = {
    'mppi': "MPPI's block (nav2.yaml), read by mppi",
}
# pure_pursuit, stanley and lqr went on 26 Nov (Ben); the Python MPCs on 3 Dec (the one MPC).
TRACKERS = ('mppi', 'mpc')
# The champion: no "trial" beside its name.
CHAMPION = 'mppi'
# Each tracker's package.
TRACKER_PACKAGES = {'mppi': 'aav_mppi', 'mpc': 'aav_mpc'}
# How a trial localizer is used: not at all, scored beside the EKFs, or fused into one.
USES = ('off', 'scored', 'fused')


@dataclass(frozen=True)
class Choices:
    """One run's choices, as the launch resolved them."""

    profile: str = 'sim'
    nav: bool = True
    planner: str = 'own'
    controller: str = 'mppi'
    tracker: str = 'mppi'
    lidar: bool = False
    radar: bool = False
    voxels: bool = False
    amcl: bool = False
    ndt: str = 'off'
    # The peer-to-peer world's virtual people and cones (virtual_things:=true).
    virtual_things: bool = False

    def __post_init__(self):
        checks = (('planner', self.planner, PLANNERS),
                  ('controller', self.controller, CONTROLLERS),
                  ('tracker', self.tracker, TRACKERS), ('ndt', self.ndt, USES))
        for name, value, known in checks:
            if value not in known:
                raise ValueError(f'{name}: {value!r} is none of {", ".join(known)}')
        if self.voxels and not self.lidar:
            raise ValueError('voxels: the cubes come from the lidar, and there is none')


def use(on, fused):
    """Return how a trial localizer is used, from its two launch switches."""
    return 'fused' if fused else 'scored' if on else 'off'


def rows(c):
    """Return the run's algorithms as (what, which) pairs, in the order a person reads them."""
    if c.nav:
        planner = PLANNERS[c.planner]
        package = TRACKER_PACKAGES.get(c.tracker, 'unknown')
        follower = f'{c.tracker} ({package}' + (')' if c.tracker == CHAMPION else ', trial)')
    else:
        planner = follower = 'off (no navigation: nav:=false)'
    sensors = (['voxels: the lidar as 0.25 m cubes (trial)'] if c.voxels
               else ['lidar scan'] if c.lidar else [])
    sensors += ['radar'] if c.radar else []
    globl = ('wheels, IMU, GPS, GPS heading'
             + (', NDT pose (trial)' if c.ndt == 'fused' else ''))
    trial = {'off': 'off', 'scored': 'on, scored only (drives nothing)'}
    virtual = ([('virtual things', "on: other peers' people and cones (they only add "
                                   'caution)')] if c.virtual_things else [])
    return [
        ('run', c.profile),
        ('planner', planner),
        ('path follower', follower),
        ('obstacles', ' + '.join(sensors) if sensors else 'none'),
        ('local EKF', 'wheels, IMU'),
        ('global EKF', globl),
        ('NDT', trial.get(c.ndt, 'on, into the global EKF')),
        ('AMCL', 'on, scored only (drives nothing)' if c.amcl else 'off'),
    ] + virtual


def summary(c):
    """Return one short line: the planner, the follower and the trials that are on."""
    if c.nav:
        parts = [c.planner, c.tracker]
    else:
        parts = ['no navigation']
    parts += ['voxels'] if c.voxels else []
    parts += [f'NDT {c.ndt}'] if c.ndt != 'off' else []
    parts += ['AMCL scored'] if c.amcl else []
    parts += ['VIRTUAL things'] if c.virtual_things else []
    return ', '.join(parts)
