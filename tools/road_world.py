#!/usr/bin/env python3
"""
The road world: Ravensim's two-way road, its lane map and its lane layer (Ben, 20 Dec).

    pixi run python3 tools/road_world.py           write the world (in git)
    pixi run python3 tools/road_world.py --check   is the world in git what this makes?

Ben, 20 Dec: "lets put two lanes on the road so we have a place to drive", and "put the
trees and grass and two lanes in the test. i think it would be nice to be pretty". So the
road world is a two-way road, one lane each way, dressed as the campus is:

    y (m)    5.75 ┌──────────────── kerb, sidewalk, lamps, trees, buildings far off
             5.25 │ ─────────────── edge line (white)
             3.5  │   ◀── the west lane
             1.75 │ ─ ─ ─ ─ ─ ─ ─   centre line (yellow, dashed 3 m on, 6 m off)
             0.0  │   ──▶ the east lane: the car starts here, at x = 0
            -1.75 │ ─────────────── edge line (white); the stop line across it at x = 25
            -2.25 └──────────────── kerb, sidewalk, the stop sign (25, -2), lamps, trees

The east lane is the road world's one lane as it was (the car, the obstacle, the stop sign
and the bench's road keep their places: aav_bench bench.yaml); the west lane was grass.

| Part | Where | Seen by |
|---|---|---|
| tarmac, lines, stop line | x = -20 to 100; 8 m wide | the cameras (paint, no body) |
| kerbs, sidewalks | 0.12 m kerbs at the tarmac's edges, 2 m sidewalks | the cameras only |
| lamps | on the sidewalks every 30 m | the cameras only (as the campus's: the views draw them) |
| trees | 12 m and more off the tarmac | everything (solid) |
| buildings | 30 m and more off the tarmac | everything (solid) |

Nothing solid stands within 12 m of the tarmac, so no test meets a thing it was not given,
and the hard stop's "cubes on the road ahead" (4 m each side of the car) stay the road's.
The materials take the campus's looks by their names (`tarmac`, `kerb`, `pavement`,
`grass`, `brick`; aav_sim_cameras pretty.rs), and in the pretty pictures the lines come
from the lane map (`road.lanes.yaml`, as the campus's `lanes.yaml`: camera_core paint.rs),
the world's own `paint` and `edge` shapes in their place. Trees: campus_world.py's.

It writes, in ros/sim/aav_sim_models/worlds/: road.sdf; road/ (the trees' meshes);
road.lanes.yaml (aav_description lane_map.py); road.lanemap/ (the lane layer, lanelet-map's
tiles: chunks.yaml and lanemap/). The same code makes the same files, so they are kept in
git and --check compares (tools/tests/test_road_world.py). No ROS.
"""

import argparse
import math
from pathlib import Path
import random
import sys

from proving_ground import colour, CONCRETE, GRASS, obj_text, TARMAC, WHITE, World

ROOT = Path(__file__).resolve().parent.parent
WORLDS = ROOT / 'ros' / 'sim' / 'aav_sim_models' / 'worlds'
SDF = WORLDS / 'road.sdf'
FILES = WORLDS / 'road'
LANES = WORLDS / 'road.lanes.yaml'
LANEMAP = WORLDS / 'road.lanemap'

X0, X1 = -20.0, 100.0   # m: the road's ends (the lane map's too)
LANE = 3.5              # m between the lines' centres: the bench's lane_width
EDGE_INSET = 0.5        # m of tarmac outside each edge line: the bench's shoulder
LINE_WIDTH = 0.15       # m: the bench's line_width
EAST_Y = 0.0            # the east lane's centre: the bench's road_y
CENTRE_Y = EAST_Y + LANE / 2           # the centre line, and the road's middle
WIDTH = 2 * LANE + 2 * EDGE_INSET      # 8 m of tarmac, kerb to kerb
RIGHT_EDGE = CENTRE_Y - WIDTH / 2      # -2.25
LEFT_EDGE = CENTRE_Y + WIDTH / 2       # 5.75
STOP_X = 25.0           # the stop line, for the east lane (at the stop sign)
SIGN = (25.0, -2.0)     # the stop sign's post (the bench's stop_signs), facing west
DASH = (3.0, 6.0)       # m on, m off (Ontario's; camera_core paint.rs DASH)
KERB = (0.30, 0.12)     # m wide, m tall
SIDEWALK = 2.0          # m
TREES_OFF = 12.0        # m off the tarmac: the nearest tree
BUILDINGS_OFF = 30.0    # m off the tarmac: the nearest building
GROUND = (-200.0, 200.0, -200.0, 200.0)
DATUM = (45.3860, -75.6960)    # navsat.yaml's datum: world = map
YELLOW = (0.95, 0.78, 0.15)
LAMP_GREY = (0.35, 0.36, 0.38)
EYES_ONLY = False               # World.box's rays: the cameras alone draw it
# The surfaces' heights, the campus's (campus_world.py ROAD_Z, PAINT_Z): the pretty pictures
# paint the lane map's lines at PAINT_Z (world_look markings.rs), so the tarmac's top lies
# under it and the grass under that. The car drives on the ground plane's collision, at 0.
GRASS_Z, ROAD_Z, PAINT_Z = -0.02, -0.01, -0.004


def paint(world):
    """Paint the tarmac, the edge lines, the dashed centre line and the stop line."""
    length, middle = X1 - X0, (X0 + X1) / 2
    world.box('road', 'tarmac', (middle, CENTRE_Y, ROAD_Z - 0.002), (length, WIDTH, 0.004), TARMAC)
    for model, y in (('right_line', EAST_Y - LANE / 2), ('left_line', CENTRE_Y + LANE)):
        world.box(model, 'edge', (middle, y, PAINT_Z - 0.002), (length, LINE_WIDTH, 0.004), WHITE)
    on, off = DASH
    x, k = X0, 0
    while x + on <= X1:
        world.box(f'centre_line_{k}', 'paint', (x + on / 2, CENTRE_Y, PAINT_Z - 0.002),
                  (on, LINE_WIDTH, 0.004), YELLOW)
        x, k = x + on + off, k + 1
    # The stop line: 0.45 m deep, its far edge on the line, across the east lane.
    world.box('stop_line', 'edge', (STOP_X - 0.225, EAST_Y, PAINT_Z - 0.002), (0.45, LANE, 0.004),
              WHITE)


def kerbs(world):
    """Add the kerbs and sidewalks either side, for the cameras only."""
    length, middle = X1 - X0, (X0 + X1) / 2
    wide, tall = KERB
    for side, edge, sign in (('south', RIGHT_EDGE, -1.0), ('north', LEFT_EDGE, 1.0)):
        world.box(f'{side}_kerb', 'kerb', (middle, edge + sign * wide / 2, tall / 2),
                  (length, wide, tall), CONCRETE, rays=EYES_ONLY)
        world.box(f'{side}_sidewalk', 'pavement',
                  (middle, edge + sign * (wide + SIDEWALK / 2), tall - 0.01),
                  (length, SIDEWALK, 0.02), (0.70, 0.69, 0.66), rays=EYES_ONLY)


def lamps(world):
    """Street lamps on the sidewalks, every 30 m, staggered: for the cameras only."""
    wide, tall = KERB
    for k, x in enumerate(range(int(X0) + 5, int(X1), 30)):
        for side, edge, sign in (('south', RIGHT_EDGE, -1.0), ('north', LEFT_EDGE, 1.0)):
            lx = x + (15.0 if side == 'north' else 0.0)
            if lx > X1 - 2.0 or abs(lx - SIGN[0]) < 3.0:
                continue
            y = edge + sign * (wide + SIDEWALK - 0.4)
            name = f'lamp_{side}_{k}'
            world.box(name, 'pole', (lx, y, tall + 3.0), (0.14, 0.14, 6.0), LAMP_GREY,
                      rays=EYES_ONLY)
            # The arm reaches over the road; the lamp hangs at its end.
            world.box(f'{name}_arm', 'arm', (lx, y - sign * 0.75, tall + 5.95),
                      (0.08, 1.5, 0.08), LAMP_GREY, rays=EYES_ONLY)
            world.box(f'{name}_head', 'lamp', (lx, y - sign * 1.4, tall + 5.85),
                      (0.5, 0.3, 0.12), (0.92, 0.90, 0.80), rays=EYES_ONLY)


def scenery(world):
    """Trees 12 m and more off the road, buildings 30 m and more: solid, out of every test."""
    rng = random.Random(20)
    for x in range(-60, 141, 11):
        for off in (TREES_OFF + 1.5, TREES_OFF + 8.0):
            for edge, sign in ((RIGHT_EDGE, -1.0), (LEFT_EDGE, 1.0)):
                if rng.random() < 0.25:
                    continue        # a gap now and then
                at = (x + rng.uniform(-3.0, 3.0), edge + sign * (off + rng.uniform(0.0, 3.0)))
                world.tree(at, rng)
    for i, (x, sign, sx, sy, sz) in enumerate((
            (-40.0, 1.0, 28.0, 14.0, 10.0), (15.0, -1.0, 24.0, 16.0, 14.0),
            (55.0, 1.0, 36.0, 14.0, 18.0), (105.0, -1.0, 26.0, 18.0, 8.0),
            (125.0, 1.0, 20.0, 20.0, 22.0))):
        edge = LEFT_EDGE if sign > 0 else RIGHT_EDGE
        y = edge + sign * (BUILDINGS_OFF + sy / 2)
        world.building(f'building_{i}', (x, y), (sx, sy, sz),
                       [(0.62, 0.34, 0.24), (0.70, 0.66, 0.58), (0.45, 0.48, 0.52)][i % 3])


def lanes_yaml():
    """Return road.lanes.yaml: aav_description lane_map.py's format."""
    head = [
        "The road world's lane map (road.sdf; MADE by tools/road_world.py: change that, "
        'not this).',
        'The format: aav_description lane_map.py. A two-way road, one lane each way '
        '(Ben, 20 Dec),',
        f"{LANE:g} m between the painted lines' centres, {EDGE_INSET:g} m of tarmac outside "
        'each edge',
        f'line, its middle (the dashed centre line) along y = {CENTRE_Y:g} from x = {X0:g} to '
        f'{X1:g} m;',
        f"the east lane's centre on y = {EAST_Y:g}, where the car starts (and the bench's "
        'road).',
        'The behaviour planner reads it with sim.launch.py lane_map:=world, and its stops with',
        "map_stops:=world (the default): the stop sign's line, at the sign (road.sdf: "
        f'{STOP_X:g} m',
        'east), for the traffic going east (heading 0 rad), across the east lane. The pretty',
        'pictures paint its lines (aav_sim_cameras, camera_core paint.rs).']
    return ''.join(f'# {line}\n' for line in head) + f"""roads:
- name: road
  width: {WIDTH:g}        # m, kerb to kerb: the tarmac
  edge_inset: {EDGE_INSET:g}   # m from the tarmac's edge to the painted line's centre
  lanes: 2          # one each way
  oneway: false
  points: [[{X0:.1f}, {CENTRE_Y}], [{X1:.1f}, {CENTRE_Y}]]
stops:
- {{x: {STOP_X:.1f}, y: {EAST_Y:.1f}, heading: 0.0, road: road}}
"""


def lanemap_files():
    """
    Return road.lanemap's files: {name: text}, lanelet-map's tile schema.

    Lines: each edge and the centre, cut at the stop line. Lanes: east 10 (to the stop
    line) and 20 (after it); west 21 and 11, over the same centre line, `reversed`. Each
    item lives in its home tile (64 m chunks from (-64, -64)): its first point's, a lane's
    its left line's.
    """
    east, centre, west = EAST_Y - LANE / 2, CENTRE_Y, CENTRE_Y + LANE
    lines = {   # id: (paint, y, x0, x1)
        1: ('solid', east, X0, STOP_X), 2: ('dashed', centre, X0, STOP_X),
        5: ('solid', west, X0, STOP_X), 3: ('solid', east, STOP_X, X1),
        4: ('dashed', centre, STOP_X, X1), 6: ('solid', west, STOP_X, X1)}
    lanes = [   # id, left, right, and the rest, as the file writes them
        (10, 2, 1, ['next: [20]', 'opposite: 11', 'stop: 90']),
        (20, 4, 3, ['opposite: 21', 'dead_end: true']),
        (11, 2, 5, ['reversed: true', 'opposite: 10', 'dead_end: true']),
        (21, 4, 6, ['reversed: true', 'next: [11]', 'opposite: 20'])]

    def tile(x, y):
        return f'{math.floor((x + 64.0) / 64.0)}_{math.floor((y + 64.0) / 64.0)}'

    files = {}

    def put(name, key, text):
        files.setdefault(name, {'lines': [], 'lanes': [], 'stops': []})[key].append(text)

    for i, (kind, y, x0, x1) in lines.items():
        put(tile(x0, y), 'lines', f'- {{id: {i}, paint: {kind}, points: [[{x0:.1f}, {y}], '
                                  f'[{x1:.1f}, {y}]]}}')
    for i, left, right, rest in lanes:
        _, y, x0, _ = lines[left]
        body = '\n'.join(f'  {r}' for r in [f'left: {left}', f'right: {right}', *rest,
                                            'road: "road"'])
        put(tile(x0, y), 'lanes', f'- id: {i}\n{body}')
    put(tile(STOP_X, east), 'stops', f'- {{id: 90, lanes: [10], points: [[{STOP_X:.1f}, {east}], '
                                     f'[{STOP_X:.1f}, {centre}]]}}')
    out = {}
    for name, parts in sorted(files.items()):
        text = ('# The lane layer (lanelet-map; docs/map-tiles.md): lines, lanes, stop lines.\n'
                '# MADE by tools/road_world.py: change that, not this.\nversion: 1\n')
        for key in ('lines', 'lanes', 'stops'):
            text += f'{key}:' + (('\n' + '\n'.join(parts[key])) if parts[key] else ' []') + '\n'
        out[f'lanemap/{name}.yaml'] = text
    out['chunks.yaml'] = (
        '# RavenTiles: the map in fixed chunks, every layer of a chunk named i_j\n'
        "# (map-tiles; docs/map-tiles.md). The road world's lane layer alone: MADE by\n"
        '# tools/road_world.py. layers: each layer and its number of chunk files.\n'
        'version: 3\norigin:\n- -64.0\n- -64.0\nsize: 64.0\nlayers:\n'
        f'  lanemap: {len(files)}\nnext_id: 100\n')
    return out


def build():
    """Return the world: (SDF text, {path under worlds/: text}, the solids)."""
    world = World()
    paint(world)
    kerbs(world)
    lamps(world)
    scenery(world)
    trees = ('    <model name="trees">\n      <static>true</static>\n      <link name="link">\n'
             + ''.join(
                 f'        <visual name="{name}"><geometry><mesh><uri>road/meshes/{name}.obj'
                 '</uri></mesh></geometry>\n          '
                 + colour((0.33, 0.24, 0.17) if name == 'bark' else (0.25, 0.48, 0.20))
                 + '\n        </visual>\n' for name in ('bark', 'leaves'))
             + '      </link>\n    </model>\n')
    sign = (f'    <!-- Facing west, at the traffic, which drives east. -->\n'
            f'    <include>\n      <uri>model://stop_sign</uri>\n      <name>stop_sign</name>\n'
            f'      <pose>{SIGN[0]:g} {SIGN[1]:g} 0 0 0 3.14159265</pose>\n    </include>\n')
    files = {f'road/meshes/{name}.obj': obj_text(mesh) for name, mesh in world.meshes.items()}
    files['road.lanes.yaml'] = lanes_yaml()
    files.update({f'road.lanemap/{k}': v for k, v in lanemap_files().items()})
    return world_sdf(''.join(world.models) + trees + sign), files, world.solids


def world_sdf(models):
    x0, x1, y0, y1 = GROUND
    sx, sy, cx, cy = x1 - x0, y1 - y0, (x0 + x1) / 2, (y0 + y1) / 2
    c, sgx, sgy = CENTRE_Y, SIGN[0], -SIGN[1]
    return f"""<?xml version="1.0"?>
<!--
  The road world: MADE by tools/road_world.py (Ben, 20 Dec: two lanes, trees and grass);
  change that and run it again, never this file (tools/tests/test_road_world.py checks).

    the road       two-way, one lane each way, {LANE:g} m between the lines, east along
                   y = {c:g} (the dashed centre line) from x = {X0:g} to {X1:g} m; the east lane's
                   centre on y = {EAST_Y:g}, where the car starts: the bench's road
                   (aav_bench/config/bench.yaml); kerbs and sidewalks for the cameras
    a stop sign    {sgx:g} m east, {sgy:g} m right of the east lane's centre, facing the traffic;
                   its stop line across the east lane (models/stop_sign)
    an obstacle    off by default: ravensim.launch.py obstacle:=true puts the bench's 1 m box
                   in the east lane at x = 15-16 m (models/obstacle)
    around it      grass, lamps (the cameras only), trees 12 m and more off the road,
                   buildings 30 m and more

  The road, its paint, kerbs and lamps are pictures only (no collision): the car drives on
  the ground. Pairs with the empty map. The ravensim::sensors plugin draws the car's cameras,
  radar stand-in and lidar. Every world is named "aav"; spherical_coordinates puts the
  origin on navsat.yaml's datum, so world (x, y) = map (x, y), x east, y north.
-->
<sdf version="1.9">
  <world name="aav">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <!-- Ravensim draws the cameras and casts the lidar and radar here (worlds.has_sensors). -->
    <plugin filename="ravensim" name="ravensim::sensors"/>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{DATUM[0]}</latitude_deg>
      <longitude_deg>{DATUM[1]}</longitude_deg>
      <elevation>70.0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <scene>
      <ambient>0.55 0.55 0.58 1</ambient>
      <background>0.62 0.76 0.92 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.3 -0.8</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <pose>{cx:g} {cy:g} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{sx:g} {sy:g}</size></plane></geometry>
        </collision>
        <visual name="grass">
          <pose>0 0 {GRASS_Z:g} 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{sx:g} {sy:g}</size></plane></geometry>
          {colour(GRASS)}
        </visual>
      </link>
    </model>

{models}  </world>
</sdf>
"""


def everything():
    """Return {path under worlds/: text}: road.sdf and every file beside it."""
    sdf, files, _ = build()
    return {'road.sdf': sdf, **files}


def differences(files):
    """Return the files in git that differ from what build() makes (names), or []."""
    wrong = [name for name, text in files.items()
             if not (WORLDS / name).is_file() or (WORLDS / name).read_text() != text]
    for folder in (FILES, LANEMAP):
        for path in folder.rglob('*'):
            name = str(path.relative_to(WORLDS))
            if path.is_file() and name not in files:
                wrong.append(name)
    return sorted(wrong)


def write(files):
    for name, text in files.items():
        path = WORLDS / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    for folder in (FILES, LANEMAP):
        for path in folder.rglob('*'):
            if path.is_file() and str(path.relative_to(WORLDS)) not in files:
                path.unlink()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('--check', action='store_true',
                   help='exit 1 if the world in git is not what this makes')
    args = p.parse_args(argv)
    files = everything()
    if args.check:
        wrong = differences(files)
        if wrong:
            print('The road world is not what tools/road_world.py makes: ' + ', '.join(wrong)
                  + '. Run: pixi run python3 tools/road_world.py', file=sys.stderr)
            return 1
        print('The road world is current.')
        return 0
    write(files)
    print(f'Wrote {len(files)} files in {WORLDS.relative_to(ROOT)}/: road.sdf, road/, '
          'road.lanes.yaml, road.lanemap/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
