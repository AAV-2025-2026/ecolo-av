#!/usr/bin/env python3
"""
The lot world: an empty parking lot for RUN ALL, dressed as the campus (Ben, 20 Dec).

    pixi run python3 tools/lot_world.py           write the world (in git)
    pixi run python3 tools/lot_world.py --check   is the world in git what this makes?

RUN ALL (`tools/run_all.py`) lays its tests into a 60 x 36 m area with its corner on the
map's origin. In the empty world there was nothing to see: the showcase's scene 8 said "no
picture yet". Here the area is an open tarmac lot, so the chase camera has a place to show:

    y (m)  41 ┌──────────────────────────────────┐ the tarmac's edge, a kerb, lamps
           36 │ ┌──────────────────────────────┐ │ the area's edge: a white line
              │ │   RUN ALL's tests, the car   │ │
              │ │   driving itself to each     │ │
            0 │ └──────────────────────────────┘ │
           -5 └──────────────────────────────────┘ x = -5 to 65
                 grass; trees 12 m and more off the tarmac, buildings 30 m and more

| Part | Where | Seen by |
|---|---|---|
| tarmac, the area's line, stalls | x -5 to 65, y -5 to 41 | the cameras (paint, no body) |
| kerbs, lamps | round the tarmac | the cameras only |
| trees | 12 m and more off the tarmac | everything (solid) |
| buildings | 30 m and more off the tarmac | everything (solid) |

Nothing solid stands within 12 m of the tarmac, so no run meets a thing it was not given.
The materials take the campus's looks by their names (`tarmac`, `kerb`, `grass`, `brick`).
Trees: campus_world.py's, as the road world's (`road_world.py`).

It writes ros/sim/aav_sim_models/worlds/lot.sdf and lot/ (the trees' meshes). The same
code makes the same files, so they are kept in git and --check compares
(tools/tests/test_lot_world.py). No ROS.
"""

import argparse
from pathlib import Path
import random
import sys

from proving_ground import colour, CONCRETE, obj_text, TARMAC, WHITE, World
import road_world

ROOT = Path(__file__).resolve().parent.parent
WORLDS = road_world.WORLDS
SDF = WORLDS / 'lot.sdf'
FILES = WORLDS / 'lot'

AREA = (0.0, 60.0, 0.0, 36.0)      # RUN ALL's area (run_all.py AREA, --corner 0,0,0)
MARGIN = 5.0                       # m of tarmac round it
TARMAC_XY = (AREA[0] - MARGIN, AREA[1] + MARGIN, AREA[2] - MARGIN, AREA[3] + MARGIN)
LINE_WIDTH = 0.15
STALL = (2.7, 5.0)                 # m wide, m deep: the stalls painted along the north side
KERB = road_world.KERB
TREES_OFF = road_world.TREES_OFF   # 12 m off the tarmac: the nearest tree
BUILDINGS_OFF = road_world.BUILDINGS_OFF
EYES_ONLY = False
GRASS_Z, ROAD_Z, PAINT_Z = road_world.GRASS_Z, road_world.ROAD_Z, road_world.PAINT_Z


def paint(world):
    """Paint the tarmac, the area's line round it, and stalls along the north side."""
    x0, x1, y0, y1 = TARMAC_XY
    world.box('lot', 'tarmac', ((x0 + x1) / 2, (y0 + y1) / 2, ROAD_Z - 0.002),
              (x1 - x0, y1 - y0, 0.004), TARMAC)
    a0, a1, b0, b1 = AREA
    for name, at, size in (
            ('area_south', ((a0 + a1) / 2, b0), (a1 - a0, LINE_WIDTH)),
            ('area_north', ((a0 + a1) / 2, b1), (a1 - a0, LINE_WIDTH)),
            ('area_west', (a0, (b0 + b1) / 2), (LINE_WIDTH, b1 - b0)),
            ('area_east', (a1, (b0 + b1) / 2), (LINE_WIDTH, b1 - b0))):
        world.box(name, 'edge', (at[0], at[1], PAINT_Z - 0.002), (size[0], size[1], 0.004),
                  WHITE)
    # The stalls: their lines from the tarmac's north edge in, outside the area.
    wide, deep = STALL
    x, k = a0, 0
    while x <= a1:
        world.box(f'stall_{k}', 'paint', (x, y1 - deep / 2, PAINT_Z - 0.002),
                  (LINE_WIDTH, deep - 0.5, 0.004), WHITE)
        x, k = x + wide, k + 1


def kerbs(world):
    """Add a kerb round the tarmac, and lamps outside it: for the cameras only."""
    x0, x1, y0, y1 = TARMAC_XY
    wide, tall = KERB
    for name, at, size in (
            ('kerb_south', ((x0 + x1) / 2, y0 - wide / 2), (x1 - x0 + 2 * wide, wide)),
            ('kerb_north', ((x0 + x1) / 2, y1 + wide / 2), (x1 - x0 + 2 * wide, wide)),
            ('kerb_west', (x0 - wide / 2, (y0 + y1) / 2), (wide, y1 - y0)),
            ('kerb_east', (x1 + wide / 2, (y0 + y1) / 2), (wide, y1 - y0))):
        world.box(name, 'kerb', (at[0], at[1], tall / 2), (size[0], size[1], tall), CONCRETE,
                  rays=EYES_ONLY)
    grey = road_world.LAMP_GREY
    k = 0
    for x in range(int(x0) + 5, int(x1), 20):
        for y in (y0 - 1.0, y1 + 1.0):
            world.box(f'lamp_{k}', 'pole', (x, y, 3.0), (0.14, 0.14, 6.0), grey, rays=EYES_ONLY)
            world.box(f'lamp_{k}_head', 'lamp', (x, y, 6.0), (0.5, 0.5, 0.12),
                      (0.92, 0.90, 0.80), rays=EYES_ONLY)
            k += 1


def scenery(world):
    """Trees 12 m and more off the tarmac, buildings 30 m and more: solid, out of every run."""
    x0, x1, y0, y1 = TARMAC_XY
    rng = random.Random(21)
    for ring in (TREES_OFF + 1.5, TREES_OFF + 8.0):
        for x in range(int(x0 - ring), int(x1 + ring) + 1, 10):
            for y in (y0 - ring, y1 + ring):
                if rng.random() >= 0.25:
                    world.tree((x + rng.uniform(-3.0, 3.0), y + rng.uniform(-3.0, 0.0)
                                if y < y0 else y + rng.uniform(0.0, 3.0)), rng)
        for y in range(int(y0), int(y1) + 1, 10):
            for x in (x0 - ring, x1 + ring):
                if rng.random() >= 0.25:
                    world.tree((x + (rng.uniform(-3.0, 0.0) if x < x0 else rng.uniform(0.0, 3.0)),
                                y + rng.uniform(-3.0, 3.0)), rng)
    for i, (at, size) in enumerate((
            ((10.0, y1 + BUILDINGS_OFF + 8.0), (30.0, 16.0, 14.0)),
            ((55.0, y1 + BUILDINGS_OFF + 10.0), (26.0, 20.0, 9.0)),
            ((x1 + BUILDINGS_OFF + 9.0, 18.0), (18.0, 30.0, 18.0)),
            ((30.0, y0 - BUILDINGS_OFF - 8.0), (40.0, 16.0, 11.0)))):
        world.building(f'building_{i}', at, size,
                       [(0.62, 0.34, 0.24), (0.70, 0.66, 0.58), (0.45, 0.48, 0.52)][i % 3])


def build():
    """Return the world: (SDF text, {path under worlds/: text}, the solids)."""
    world = World()
    paint(world)
    kerbs(world)
    scenery(world)
    trees = ('    <model name="trees">\n      <static>true</static>\n      <link name="link">\n'
             + ''.join(
                 f'        <visual name="{name}"><geometry><mesh><uri>lot/meshes/{name}.obj'
                 '</uri></mesh></geometry>\n          '
                 + colour((0.33, 0.24, 0.17) if name == 'bark' else (0.25, 0.48, 0.20))
                 + '\n        </visual>\n' for name in ('bark', 'leaves'))
             + '      </link>\n    </model>\n')
    files = {f'lot/meshes/{name}.obj': obj_text(mesh) for name, mesh in world.meshes.items()}
    return world_sdf(''.join(world.models) + trees), files, world.solids


def world_sdf(models):
    """Return the road world's SDF (sky, sun, grass, datum) with this header and models."""
    a0, a1, b0, b1 = AREA
    tx0, tx1, ty0, ty1 = TARMAC_XY
    text = road_world.world_sdf(models)
    start, end = text.index('<!--'), text.index('-->') + 3
    header = f"""<!--
  The lot world: MADE by tools/lot_world.py (Ben, 20 Dec: RUN ALL with a picture); change
  that and run it again, never this file (tools/tests/test_lot_world.py checks).

    the lot        open tarmac, x = {tx0:g} to {tx1:g}, y = {ty0:g} to {ty1:g} m; RUN ALL's
                   area (x = {a0:g} to {a1:g}, y = {b0:g} to {b1:g} m) lined in white,
                   stalls along the north
    around it      a kerb and lamps (the cameras only), grass, trees 12 m and more off the
                   tarmac, buildings 30 m and more

  The tarmac, its paint, kerbs and lamps are pictures only (no collision): the car drives on
  the ground. Pairs with the empty map. The ravensim::sensors plugin draws the car's cameras,
  radar stand-in and lidar. Every world is named "aav"; spherical_coordinates puts the
  origin on navsat.yaml's datum, so world (x, y) = map (x, y), x east, y north.
-->"""
    return text[:start] + header + text[end:]


def everything():
    """Return {path under worlds/: text}: lot.sdf and every file beside it."""
    sdf, files, _ = build()
    return {'lot.sdf': sdf, **files}


def differences(files):
    """Return the files in git that differ from what build() makes (names), or []."""
    wrong = [name for name, text in files.items()
             if not (WORLDS / name).is_file() or (WORLDS / name).read_text() != text]
    for path in FILES.rglob('*'):
        name = str(path.relative_to(WORLDS))
        if path.is_file() and name not in files:
            wrong.append(name)
    return sorted(wrong)


def write(files):
    for name, text in files.items():
        path = WORLDS / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    for path in FILES.rglob('*'):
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
            print('The lot world is not what tools/lot_world.py makes: ' + ', '.join(wrong)
                  + '. Run: pixi run python3 tools/lot_world.py', file=sys.stderr)
            return 1
        print('The lot world is current.')
        return 0
    write(files)
    print(f'Wrote {len(files)} files in {WORLDS.relative_to(ROOT)}/: lot.sdf, lot/')
    return 0


if __name__ == '__main__':
    sys.exit(main())
