"""campus_world: no step between the drivable surfaces where a lot meets a road (21 Dec)."""

import campus_world as c
import cv2
import numpy as np

# A 30 x 30 m lot; a painted road along its south side; a driveway from the road into the
# lot; an aisle inside it (stall lines both sides); and a painted road across its north
# end, so its paint lies on the lot.
OSM = """<osm>
 <node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="30"/>
 <node id="3" lat="30" lon="30"/><node id="4" lat="30" lon="0"/>
 <node id="5" lat="-8" lon="-10"/><node id="6" lat="-8" lon="40"/>
 <node id="7" lat="-8" lon="15"/><node id="8" lat="10" lon="15"/>
 <node id="9" lat="10" lon="2"/><node id="10" lat="10" lon="28"/>
 <node id="11" lat="27" lon="-10"/><node id="12" lat="27" lon="40"/>
 <node id="13" lat="0" lon="15"/>
 <node id="14" lat="27" lon="0"/><node id="15" lat="27" lon="30"/>
 <way id="20"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="1"/>
   <tag k="amenity" v="parking"/></way>
 <way id="21"><nd ref="5"/><nd ref="7"/><nd ref="6"/><tag k="highway" v="tertiary"/></way>
 <way id="22"><nd ref="7"/><nd ref="13"/><nd ref="8"/><tag k="highway" v="service"/></way>
 <way id="23"><nd ref="9"/><nd ref="8"/><nd ref="10"/><tag k="highway" v="service"/>
   <tag k="service" v="parking_aisle"/></way>
 <way id="24"><nd ref="11"/><nd ref="14"/><nd ref="15"/><nd ref="12"/>
   <tag k="highway" v="tertiary"/></way>
</osm>"""
BOX = (-10.0, -20.0, 40.0, 40.0)
CELL = 0.05        # m
LIMIT = 0.005      # m: a road's paint over the road, the most a wheel may climb


def top_heights(meshes):
    """Return the drivable top's height in each CELL square (NaN where none lies)."""
    west, south, east, north = BOX
    rows, cols = int((north - south) / CELL), int((east - west) / CELL)
    top = np.full((rows, cols), -np.inf)
    for name in ('lot', 'road', 'paint', 'edge'):
        v = np.array(meshes[name].vertices).reshape(-1, 3, 3)
        for tri in v:
            z = tri[0][2]
            if z <= c.UNDER_Z:     # the pavement under everything: seen only in a gap
                continue
            px = np.round(np.stack([(tri[:, 0] - west) / CELL,
                                    (north - tri[:, 1]) / CELL], axis=1)).astype(np.int32)
            layer = np.zeros((rows, cols), dtype=np.uint8)
            cv2.fillPoly(layer, [px], 1)
            top[layer == 1] = np.maximum(top[layer == 1], z)
    top[np.isinf(top)] = np.nan
    return top


def test_the_drivable_layers_lie_within_a_paint_line_of_each_other():
    assert 0.0 < c.ROAD_Z - c.LOT_Z <= LIMIT, 'the road over the lot: drawn on top'
    assert 0.0 < c.PAINT_Z - c.ROAD_Z <= LIMIT
    assert 0.0 < c.LOT_PAINT_Z - c.LOT_Z <= LIMIT


def test_no_step_over_5_mm_where_a_lot_meets_a_road(tmp_path):
    path = tmp_path / 'lot.osm'
    path.write_text(OSM)
    campus = c.read_osm(path, lambda lat, lon: (lon, lat))
    meshes, _, _, _, _, report, _, (_, _, stalls), _ = c.build(campus, BOX)
    assert report['lots'] == 1 and stalls, 'the lot, its aisle and stall lines are there'
    assert any(abs(p[2] - c.LOT_PAINT_Z) < 1e-9 for p in meshes['paint'].vertices), \
        "the north road's paint lies on the lot"
    top = top_heights(meshes)
    # Every pair of neighbouring squares, across and down, both with a surface.
    steps = [np.abs(np.diff(top, axis=axis)) for axis in (0, 1)]
    worst = max(np.nanmax(s) for s in steps)
    assert worst <= LIMIT + 1e-9, f'a {worst * 1000:.1f} mm step'
    # The test sees the lot's mouths: road squares touch lot squares.
    road, lot = np.isclose(top, c.ROAD_Z), np.isclose(top, c.LOT_Z)
    assert (road[1:] & lot[:-1]).any() or (road[:-1] & lot[1:]).any()
