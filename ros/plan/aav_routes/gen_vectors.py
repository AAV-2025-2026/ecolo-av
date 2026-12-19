#!/usr/bin/env python3
"""
Write route-core's agreement vectors from aav_routes' Python modules (no ROS).

The Rust crate (crates/route-core) must give the Python's answers: this runs route.py,
osrm_route.py and campus_graph.py on the recorded router answers (test/fixtures) and on
the test's tiny made-up campus, and writes what they say to
crates/route-core/tests/vectors.json (and the tiny campus beside it, tiny.osm and
tiny_site.yaml). After changing a Python rule, run it again:

    pixi run python ros/plan/aav_routes/gen_vectors.py
"""

import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / 'test')]

from aav_routes import campus_graph as cg  # noqa: E402
from aav_routes import osrm_route  # noqa: E402
from aav_routes import route as geo  # noqa: E402
from test_campus_graph import ll, ORIGIN, write_osm  # noqa: E402, I100
import yaml  # noqa: E402, I100

OUT = HERE / 'crates' / 'route-core' / 'tests'
FIXTURES = HERE / 'test' / 'fixtures'
CARLETON = (45.3876, -75.6960)
LANSDOWNE = (45.3983, -75.6838)


def error_of(fn):
    """Return {'error': message} if fn raises ValueError, else {'ok': its answer}."""
    try:
        return {'ok': fn()}
    except ValueError as e:
        return {'error': str(e)}


def route_dict(r):
    return {'points': [list(p) for p in r.points], 'length': r.length, 'duration': r.duration}


def waypoint_list(ws):
    return [[w.lat, w.lon, w.yaw] for w in ws]


def geo_cases():
    shapes = {
        'corner': [ll(0, 0), ll(50, 0), ll(100, 0), ll(100, 50), ll(100, 100)],
        'bend': [ll(0, 0), ll(50, 0.5), ll(100, 0), ll(150, 3), ll(200, 0)],
        'u_turn': [ll(0, 0), ll(100, 0), ll(0, 0.0)],
        'close': [ll(0, 0), ll(3, 0), ll(6, 0), ll(25, 0), ll(29, 0)],
        'one': [ll(5, 5)],
        'two_same': [ll(5, 5), ll(5, 5)],
        'antimeridian': [(10.0, 179.999), (10.0, -179.999), (10.001, -179.998)],
    }
    out = []
    for name, pts in shapes.items():
        out.append({
            'name': name, 'points': [list(p) for p in pts],
            'distances': [geo.distance(a, b) for a, b in zip(pts, pts[1:])],
            'bearings': [geo.bearing(a, b) for a, b in zip(pts, pts[1:])],
            'simplify_1': [list(p) for p in geo.simplify(pts, 1.0)],
            'simplify_5': [list(p) for p in geo.simplify(pts, 5.0)],
            'space_out_10': [list(p) for p in geo.space_out(pts, 10.0)],
            'headings': geo.headings(pts),
            'fill_in_20': [list(p) for p in osrm_route.fill_in(pts, 20.0)],
        })
    return out


def osrm_cases():
    answers = {}
    for path in sorted(FIXTURES.glob('*.json')):
        if path.stat().st_size:
            answers[path.name] = json.loads(path.read_text())
    bad = [None, [], {'routes': []}, {'code': 'NoRoute'},
           {'routes': [{'distance': 1, 'duration': 1, 'geometry': {'type': 'LineString'}}]},
           {'routes': [{'distance': 1, 'duration': 1,
                        'geometry': {'coordinates': [[-75.0, 45.0]]}}]},
           {'routes': [{'distance': 1, 'duration': 1,
                        'geometry': {'coordinates': [[-75.0, 95.0], [-75.0, 45.0]]}}]},
           {'routes': [{'geometry': {'coordinates': [[-75.0, 45.0], [-75.0, 45.1]]}}]},
           {'code': 'NoRoute', 'message': 'nothing near'}]
    for i, b in enumerate(bad):
        answers[f'bad_{i}'] = b
    parsed = []
    for name, data in answers.items():
        result = error_of(lambda: route_dict(osrm_route.parse_response(data)))
        case = {'name': name, 'answer': data, **result}
        if 'ok' in result:
            route = osrm_route.parse_response(data)
            case['waypoints'] = {
                f'{t}_{lo}_{hi}': error_of(
                    lambda t=t, lo=lo, hi=hi: waypoint_list(
                        osrm_route.waypoints(route.points, t, lo, hi)))
                for t, lo, hi in ((1.0, 10.0, 30.0), (1.0, 5.0, 0.0), (2.0, 40.0, 30.0))}
            case['summary'] = osrm_route.summary(route, 7)
            case['summary_car'] = osrm_route.summary(route, 3, 'this car at 2.5 m/s')
        parsed.append(case)
    polylines = [
        {'text': '_p~iF~ps|U_ulLnnqC_mqNvxq`@', 'precision': 5},
        {'text': '_p~iF~ps|', 'precision': 5}, {'text': '_p~iF', 'precision': 5},
        {'text': '_p~iF~ps|U ', 'precision': 5}]
    for p in polylines:
        p.update(error_of(lambda p=p: [list(q) for q in osrm_route.decode_polyline(
            p['text'], p['precision'])]))
    requests = []
    for router, start, end in (('valhalla', CARLETON, LANSDOWNE), ('osrm', CARLETON, LANSDOWNE),
                               ('osrm', (91.0, 0.0), LANSDOWNE),
                               ('valhalla', (45.0, 200.0), LANSDOWNE)):
        r = error_of(lambda: osrm_route.request(router, 'http://127.0.0.1:8002/', start, end))
        if 'ok' in r:
            r = {'ok': {'url': r['ok'].url, 'body': r['ok'].body}}
        requests.append({'router': router, 'start': list(start), 'end': list(end), **r})
    return {'answers': parsed, 'polylines': polylines, 'requests': requests}


def campus_cases():
    osm_path = write_osm(OUT / 'tiny.osm')
    osm = cg.read_osm(osm_path)
    graph = cg.CampusGraph.from_osm_data(osm)
    both = cg.CampusGraph.from_osm_data(osm, oneway=False)
    points = {'A': (0, 0), 'C': (300, 0), 'D': (0, 100), 'mid_AB': (50, 3),
              'near_C': (250, -4), 'on_AB_20': (20, 0), 'on_AB_80': (80, 0),
              'on_DC': (30, 90), 'on_DC_far': (270, 10), 'J': (1350, 0), 'far': (150, -40)}
    snaps = []
    for name, (e, n) in points.items():
        r = error_of(lambda e=e, n=n: list(graph.snap(ll(e, n), max_snap=20)))
        snaps.append({'name': name, 'point': list(ll(e, n)), 'max_snap': 20.0, **r})
    routes = []
    pairs = [('A', 'C'), ('D', 'C'), ('C', 'D'), ('mid_AB', 'near_C'), ('on_AB_20', 'on_AB_80'),
             ('on_AB_80', 'on_AB_20'), ('on_DC', 'on_DC_far'), ('on_DC_far', 'on_DC'),
             ('A', 'J'), ('A', 'A')]
    for a, b in pairs:
        start, end = ll(*points[a]), ll(*points[b])
        routes.append({'from': a, 'to': b, 'start': list(start), 'end': list(end),
                       'speed': 2.0,
                       'oneway': error_of(lambda: route_dict(graph.route(start, end, 2.0))),
                       'both': error_of(lambda: route_dict(both.route(start, end, 2.0)))})
    places = cg.places_from_osm(osm)
    finds = []
    for text in ('Minto Hall', 'minto', '  p4 ', 'kenzie', 'Tory', 'n', '   ', "O'Neil"):
        finds.append({'text': text, **error_of(lambda t=text: cg.find_place(places, t).name)})
    site = {'datum': list(ORIGIN), 'osm': 'tiny.osm', 'roads': ['service'], 'max_snap': 30,
            'places': [{'name': 'Minto', 'kind': 'building', 'lat': ll(70, 45)[0],
                        'lon': ll(70, 45)[1], 'osm': 'Minto Hall', 'stop': list(ll(70, 0))}]}
    (OUT / 'tiny_site.yaml').write_text(yaml.safe_dump(site))
    campus = cg.Campus(OUT / 'tiny_site.yaml', OUT)
    minto = campus.find('minto')
    return {
        'corners': len(graph), 'parts': graph.parts(), 'corners_both': len(both),
        'snaps': snaps, 'routes': routes,
        'places': [[p.name, p.lat, p.lon, p.kind] for p in places.values()],
        'finds': finds,
        'site': {'corners': len(campus.graph), 'places': sorted(campus.places),
                 'minto_target': list(cg.target(minto)),
                 'route': route_dict(campus.route(ll(0, 0), cg.target(minto)))},
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    data = {'note': 'Written by gen_vectors.py from aav_routes; do not edit.',
            'geo': geo_cases(), 'osrm': osrm_cases(), 'campus': campus_cases()}
    text = json.dumps(data, indent=1, allow_nan=False)
    (OUT / 'vectors.json').write_text(text + '\n')
    print(f'wrote {OUT / "vectors.json"}')


if __name__ == '__main__':
    main()
