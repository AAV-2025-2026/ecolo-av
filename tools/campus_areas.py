#!/usr/bin/env python3
"""
The campus in areas, and which ones the recorded drives have mapped (Ben, 14 Dec).

The Places tab's Campus page shows the campus split into areas: each road stretch between
two junctions (OpenStreetMap's roads, `maps/osm/carleton.osm`) and each parking lot
(`tools/courses/lots.yaml`). An area is **mapped** once the recorded campus drives
(`bags/*_campus*`, the page's RECORD THE DRIVE) have passed close enough to most of it
for the lidar to have seen it, so the team sees where to drive next.

| Step | What |
|---|---|
| areas | the roads near the lots, cut at every junction (a point two roads share); the lots |
| samples | a road: a point every `ROAD_STEP` m along it; a lot: a `LOT_STEP` m grid inside it |
| seen | a sample within `SEEN_WITHIN` m of a GPS fix of a drive (the lidar's useful reach) |
| mapped | at least `MAPPED` of an area's samples seen |

Each drive is read once (its GPS fixes, `/sensors/gps/fix`, in the map frame by
navsat.yaml's datum); what it saw is kept in `maps/campus/coverage.json`, so the page's
answer stays quick.

Each area's mark (the map joiner, step 7):

| Mark | State | Means |
|---|---|---|
| ✗ | `none` | no drive saw it |
| ◐ n | `driven` | n drives saw it, not joined |
| ⏳ | `waiting` | baked into a new tiles folder (`tile-join`), waiting for Approve |
| ✓ | `joined` | joined and approved: in the folder `maps/campus/chunks` names |

    python3 tools/campus_areas.py --page     # the areas and their coverage, JSON, for aav_web
    python3 tools/campus_areas.py --footprint lot:P4      # the area's footprint, for tile-join
    pixi run -e slam python3 tools/campus_areas.py --bake lot:P4   # map-area, tile-join, kerbs

`--bake` (a laptop, the slam environment: the web page's BAKE): `map-area` on the drives
that saw the area (2 at least, DQ4) into `maps/areas/<area>/`, then `tile-join` into a new
`maps/campus/chunks-<n+1>/`, its `cells/` made again, and `kerb-bake` (the joiner's step 9:
the kerbs the drives saw, into its `kerbs/`). Nothing reads it until Approve.
"""

import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import sys

from _source_tree import ROOT
from aav_description import tiles_link
import courses

ROAD_KINDS = {'primary', 'secondary', 'tertiary', 'unclassified', 'residential', 'service'}
NEAR_LOTS = 150.0   # m: the roads kept are those within this of a lot's bounding box
ROAD_STEP = 5.0     # m between a road's samples
LOT_STEP = 6.0      # m between a lot's samples
SEEN_WITHIN = 12.0  # m: a sample this near a drive's path was in the lidar's view
MAPPED = 0.7        # share of an area's samples seen for it to count as mapped
SHORTEST = 10.0     # m: shorter stretches (a junction's stub) are left out
COVERAGE = ROOT / 'maps' / 'campus' / 'coverage.json'
CAMPUS = ROOT / 'maps' / 'campus'
AREAS = ROOT / 'maps' / 'areas'
BAGS = ROOT / 'bags'
GPS = '/sensors/gps/fix'
BAKE_DRIVES = 2         # drives at least before an area may be baked (DQ4: 3 asked for)
ROAD_HALF_WIDTH = 3.5   # m: a road's half width when its footprint is written
MARKS = {'none': '✗', 'driven': '◐', 'waiting': '⏳', 'joined': '✓'}


def length(points):
    """Return a line's length, m."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def split_at_junctions(lines):
    """Return the lines cut at every point two or more of them share (their junctions)."""
    count = {}
    for line in lines:
        for p in {tuple(p) for p in line}:
            count[p] = count.get(p, 0) + 1
    out = []
    for line in lines:
        piece = [tuple(line[0])]
        for p in line[1:]:
            piece.append(tuple(p))
            if count[tuple(p)] > 1 and p is not line[-1]:
                out.append(piece)
                piece = [tuple(p)]
        if len(piece) > 1:
            out.append(piece)
    return out


def along(points, step=ROAD_STEP):
    """Return a point every `step` m along a line, its ends included."""
    out = [points[0]]
    left = step
    for a, b in zip(points, points[1:]):
        d = math.dist(a, b)
        t = left
        while t <= d:
            out.append((a[0] + (b[0] - a[0]) * t / d, a[1] + (b[1] - a[1]) * t / d))
            t += step
        left = t - d
    if out[-1] != tuple(points[-1]):
        out.append(tuple(points[-1]))
    return out


def grid_inside(ring, step=LOT_STEP):
    """Return a `step` m grid of points inside the ring (at least its first corner)."""
    xs, ys = [p[0] for p in ring], [p[1] for p in ring]
    out = []
    y = min(ys) + step / 2
    while y < max(ys):
        x = min(xs) + step / 2
        while x < max(xs):
            if courses.inside((x, y), ring):
                out.append((x, y))
            x += step
        y += step
    return out or [tuple(ring[0])]


def areas(roads, lots):
    """
    Return the areas: [{id, kind, name, points, samples}].

    roads: [(name, points)] in the map frame; lots: {name: outline}. Only the road
    stretches near a lot are kept (the campus, not the whole of Ottawa in the file).
    """
    out = []
    if lots:
        xs = [p[0] for ring in lots.values() for p in ring]
        ys = [p[1] for ring in lots.values() for p in ring]
        box = (min(xs) - NEAR_LOTS, min(ys) - NEAR_LOTS, max(xs) + NEAR_LOTS, max(ys) + NEAR_LOTS)
    else:
        box = (-math.inf, -math.inf, math.inf, math.inf)

    def near(points):
        return any(box[0] <= x <= box[2] and box[1] <= y <= box[3] for x, y in points)

    names = {}
    pieces = split_at_junctions([p for _, p in roads])
    named = {tuple(map(tuple, p)): n for n, p in roads}
    for piece in sorted(pieces, key=lambda p: (round(p[0][0], 1), round(p[0][1], 1))):
        if not near(piece) or length(piece) < SHORTEST:
            continue
        name = next((n for line, n in named.items() if piece[0] in line and piece[1] in line),
                    'road')
        names[name] = names.get(name, 0) + 1
        out.append({'id': f'road:{name}:{names[name]}', 'kind': 'road', 'name': name,
                    'points': [list(p) for p in piece], 'samples': along(piece)})
    for name, ring in lots.items():
        out.append({'id': f'lot:{name}', 'kind': 'lot', 'name': name,
                    'points': [list(p) for p in ring], 'samples': grid_inside(ring)})
    return out


def seen_by(samples, path, within=SEEN_WITHIN):
    """Return the indices of the samples within `within` m of any point of the path."""
    return [i for i, s in enumerate(samples)
            if any(abs(s[0] - p[0]) <= within and abs(s[1] - p[1]) <= within
                   and math.dist(s, p) <= within for p in path)]


def drive_path(folder, project):
    """Return a drive's GPS path in the map frame (one fix in ten), from its bag (rosbag2)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import NavSatFix
    folder = Path(folder)
    bag = folder / 'bag' if (folder / 'bag').is_dir() else folder
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[GPS]))
    path, i = [], 0
    while reader.has_next():
        _, data, _ = reader.read_next()
        fix = deserialize_message(data, NavSatFix)
        if i % 10 == 0 and math.isfinite(fix.latitude) and fix.status.status >= 0:
            path.append(project(fix.latitude, fix.longitude))
        i += 1
    return path


def coverage(found, drives, path_of, store):
    """
    Return {area id: set of seen sample indices}, adding each drive not yet in `store`.

    store: {'drives': [...], 'seen': {id: [...]}}, updated in place.
    """
    if 'by_area' not in store:
        # A store from before the drives were counted by area: read every drive again.
        store.clear()
    seen = {k: set(v) for k, v in store.get('seen', {}).items()}
    by_area = {k: set(v) for k, v in store.get('by_area', {}).items()}
    done = set(store.get('drives', []))
    for drive in drives:
        if drive in done:
            continue
        try:
            path = path_of(drive)
        except (RuntimeError, OSError, ValueError) as e:  # a broken or unfinished bag: next time
            print(f'{drive}: not read ({e})', file=sys.stderr)
            continue
        for area in found:
            got = seen_by(area['samples'], path)
            if got:
                seen.setdefault(area['id'], set()).update(got)
                by_area.setdefault(area['id'], set()).add(drive)
        done.add(drive)
    store['drives'] = sorted(done)
    store['seen'] = {k: sorted(v) for k, v in seen.items()}
    store['by_area'] = {k: sorted(v) for k, v in by_area.items()}
    return seen


def join_states(campus):
    """
    Return {area id: 'joined' or 'waiting'} from the campus's tiles folders.

    joined: in the `joined:` records of the folder the link names (approved). waiting: in
    a newer `chunks-<n>` that has no approval yet, and not in the linked one.
    """
    now = tiles_link.linked(campus)
    if now is None:
        return {}
    states = {}
    for record in tiles_link.manifest(now).get('joined') or []:
        states[record.get('area')] = 'joined'
    linked_n = tiles_link.number_of(now.name)
    for n, folder in tiles_link.folders(campus):
        if (linked_n is not None and n <= linked_n) or tiles_link.approval(folder):
            continue
        for record in tiles_link.manifest(folder).get('joined') or []:
            states.setdefault(record.get('area'), 'waiting')
    return states


def footprint_of(area, half_width=ROAD_HALF_WIDTH):
    """Return the footprint file tile-join reads for an area (`--footprint`), as text."""
    points = '[' + ', '.join(f'[{x:.2f}, {y:.2f}]' for x, y in area['points']) + ']'
    if area['kind'] == 'lot':
        shape = f'ring: {points}\n'
    else:
        shape = f'line: {points}\nhalf_width_m: {half_width}\n'
    return (f'# {area["name"]}: written by tools/campus_areas.py --footprint\n'
            f'area: "{area["id"]}"\n{shape}widen_m: 12.0\n')


def state_of(drives, joined):
    """Return an area's state: joined or waiting (the tiles' say), else driven or none."""
    return joined or ('driven' if drives else 'none')


def page_of(found, seen, by_area=None, joins=None):
    """
    Return the page's JSON: each area and its marks.

    Its share seen, whether it is mapped, how many drives saw it, its state and mark
    (✗ ◐ ⏳ ✓), and whether BAKE may run (2 drives).
    """
    by_area, joins = by_area or {}, joins or {}
    out = []
    for a in found:
        share = len(seen.get(a['id'], ())) / len(a['samples'])
        drives = len(by_area.get(a['id'], ()))
        state = state_of(drives, joins.get(a['id']))
        out.append({'id': a['id'], 'kind': a['kind'], 'name': a['name'], 'points': a['points'],
                    'seen': round(share, 2), 'mapped': share >= MAPPED, 'drives': drives,
                    'state': state, 'mark': MARKS[state],
                    'bake': drives >= BAKE_DRIVES and state != 'waiting'})
    return {'areas': out, 'mapped': sum(a['mapped'] for a in out), 'of': len(out),
            'joined': sum(a['state'] == 'joined' for a in out),
            'waiting': sum(a['state'] == 'waiting' for a in out),
            'needs': MAPPED, 'within_m': SEEN_WITHIN, 'bake_drives': BAKE_DRIVES}


def bake_commands(area, drives, campus=CAMPUS, out_root=AREAS, python=sys.executable):
    """
    Return the bake's steps for one area: (its map's folder, the new tiles, the commands).

    map-area on its drives, tile-join into `chunks-<n+1>/`, then kerb-bake into its kerbs/.

    Refused (ValueError) with fewer than BAKE_DRIVES drives, or no campus tiles.
    """
    if len(drives) < BAKE_DRIVES:
        raise ValueError(f'{area["id"]}: {len(drives)} drive(s) saw it; {BAKE_DRIVES} at least '
                         '(3 asked for): drive it again, RECORD THE DRIVE')
    if tiles_link.linked(campus) is None:
        raise ValueError(f'{campus}/chunks: none: pixi run campus first')
    folder = out_root / re.sub(r'[^A-Za-z0-9_-]+', '_', area['id']).strip('_')
    tiles = tiles_link.next_folder(campus)
    crate = ROOT / 'ros' / 'bringup' / 'aav_description' / 'map-tiles' / 'Cargo.toml'
    return folder, tiles, [
        [python, str(ROOT / 'tools' / 'map_area.py'), folder.name,
         *[str(BAGS / d) for d in drives], '--out', str(folder)],
        ['cargo', 'run', '-q', '--release', '--locked', '--manifest-path', str(crate),
         '--bin', 'tile-join', '--', str(folder), '--footprint', str(folder / 'footprint.yaml'),
         '--tiles', str(campus / tiles_link.LINK), '--out', str(tiles)],
        ['cargo', 'run', '-q', '--release', '--locked', '--manifest-path', str(crate),
         '--features', 'bag', '--bin', 'kerb-bake', '--', str(folder), '--tiles', str(tiles),
         '--area', area['id'], '--root', str(ROOT)],
    ]


def bake(area, drives, campus=CAMPUS, run=subprocess.run, out_root=AREAS):
    """Bake one area into a new tiles folder (map-area, tile-join, cells/, kerbs/); return it."""
    folder, tiles, commands = bake_commands(area, drives, campus, out_root)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'footprint.yaml').write_text(footprint_of(area))
    run(commands[0], check=True)
    joined = run(commands[1], check=True, capture_output=True, text=True)
    print(joined.stdout, end='')
    chunks = re.search(r'--chunks (\S+)', joined.stdout or '')
    if chunks:
        run([sys.executable, str(ROOT / 'tools' / 'map_cells.py'), str(campus),
             '--out', str(tiles), '--chunks', chunks[1]], check=True)
    run(commands[2], check=True)
    print(f'campus_areas: {area["id"]} baked into {tiles}: check it in the map editor '
          f'(pixi run map-edit {tiles}) and press Approve')
    return tiles


def project_from_datum():
    """Return project(lat, lon) to the map frame (navsat.yaml's datum, as pixi run campus)."""
    import campus_world as cw
    from campus_osm import geodetic_to_enu
    import yaml
    datum = yaml.safe_load(cw.NAVSAT.read_text())['navsat_transform']['ros__parameters']['datum']
    return lambda lat, lon: tuple(geodetic_to_enu(datum[0], datum[1], 0.0, lat, lon, 0.0)[:2])


def main(argv=None):
    """Print the page's JSON (--page), an area's footprint, or bake one area."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--page', action='store_true', help="print the Campus page's JSON")
    parser.add_argument('--footprint', metavar='AREA', help="print an area's footprint file")
    parser.add_argument('--bake', metavar='AREA',
                        help='map-area, tile-join, then kerb-bake (a laptop, slam env)')
    args = parser.parse_args(argv)
    if not (args.page or args.footprint or args.bake):
        parser.print_help()
        return 2
    import campus_world as cw
    project = project_from_datum()
    lots = courses.lots()
    roads = []
    if cw.OSM.exists():
        campus = cw.read_osm(cw.OSM, project)
        roads = [(line.tags.get('name') or line.tags.get('highway'), line.points)
                 for line in campus.lines if line.tags.get('highway') in ROAD_KINDS]
    found = areas(roads, lots)
    store = json.loads(COVERAGE.read_text()) if COVERAGE.exists() else {}
    drives = sorted(p.name for p in BAGS.glob('*_campus*') if p.is_dir()) if BAGS.is_dir() else []
    wanted = args.footprint or args.bake
    if wanted:
        area = next((a for a in found if a['id'] == wanted), None)
        if area is None:
            print(f'campus_areas: no area {wanted!r}', file=sys.stderr)
            return 2
        if args.footprint:
            print(footprint_of(area), end='')
            return 0
    seen = coverage(found, drives, lambda d: drive_path(BAGS / d, project), store)
    COVERAGE.parent.mkdir(parents=True, exist_ok=True)
    COVERAGE.write_text(json.dumps(store))
    by_area = {k: set(v) for k, v in store.get('by_area', {}).items()}
    if args.bake:
        try:
            bake(area, sorted(by_area.get(area['id'], ())))
        except (ValueError, subprocess.CalledProcessError) as e:
            print(f'campus_areas: not baked: {e}', file=sys.stderr)
            return 1
        return 0
    print(json.dumps(page_of(found, seen, by_area, join_states(CAMPUS))))
    return 0


if __name__ == '__main__':
    sys.exit(main())
