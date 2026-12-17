"""
Carleton's OpenStreetMap box round our datum, and metres <-> degrees. No ROS.

The datum (aav_localization navsat.yaml) is map (0, 0): x east, y north. The campus tools
(campus_world, campus_lanelet, campus_areas, courses, label_drive) turn OpenStreetMap's
latitudes and longitudes into metres from it with geodetic_to_enu().

tools/get_campus_osm.sh downloads the .osm for bbox() round the datum:

    python3 tools/campus_osm.py ros/pose/aav_localization/config/navsat.yaml

prints `lat lon west south east north`. Moved here from the CARLA backend's georef.py
and frames.py when CARLA was dropped (17 Dec; tag save/carla-2026-12-17).
"""

from __future__ import annotations

import argparse
import math
import re

# The earth, for the flat-earth step from metres to degrees near the datum (WGS-84).
EARTH_A = 6378137.0                   # m, equatorial radius
EARTH_E2 = 6.69437999014e-3           # first eccentricity squared

# Carleton's campus and the streets round it, from the datum (m): west, south, east, north.
# About 1.6 x 1.6 km: the campus between Bronson Avenue, the canal and the Rideau River.
CARLETON = (900.0, 900.0, 700.0, 700.0)


def _radii(lat0: float) -> tuple[float, float, float]:
    """Return (phi, metres per radian of latitude, metres per radian of longitude / cos)."""
    phi = math.radians(lat0)
    w = math.sqrt(1.0 - EARTH_E2 * math.sin(phi) ** 2)
    return phi, EARTH_A * (1.0 - EARTH_E2) / w ** 3, EARTH_A / w


def enu_to_geodetic(lat0: float, lon0: float, alt0: float,
                    east: float, north: float, up: float) -> tuple[float, float, float]:
    """
    Return latitude, longitude and altitude for metres east, north and up.

    Metres east, north and up of (lat0, lon0, alt0) as latitude, longitude (degrees) and
    altitude (m). A flat earth at the datum: good to centimetres over a few kilometres.
    """
    phi, meridian, normal = _radii(lat0)
    lat = lat0 + math.degrees(north / meridian)
    lon = lon0 + math.degrees(east / (normal * math.cos(phi)))
    return (lat, lon, alt0 + up)


def geodetic_to_enu(lat0: float, lon0: float, alt0: float,
                    lat: float, lon: float, alt: float) -> tuple[float, float, float]:
    """Return metres east, north and up of (lat0, lon0, alt0): the inverse."""
    phi, meridian, normal = _radii(lat0)
    north = math.radians(lat - lat0) * meridian
    east = math.radians(lon - lon0) * normal * math.cos(phi)
    return (east, north, alt - alt0)


def bbox(lat0: float, lon0: float, around=CARLETON) -> tuple[float, float, float, float]:
    """
    Return the box round the datum, as OpenStreetMap wants it.

    (west lon, south lat, east lon, north lat), degrees. around: metres west, south, east
    and north of the datum.
    """
    west, south, east, north = (float(v) for v in around)
    if min(west, south, east, north) < 0.0:
        raise ValueError(f'the box goes the wrong way round the datum: {around}')
    s_lat, w_lon, _ = enu_to_geodetic(lat0, lon0, 0.0, -west, -south, 0.0)
    n_lat, e_lon, _ = enu_to_geodetic(lat0, lon0, 0.0, east, north, 0.0)
    return (round(w_lon, 5), round(s_lat, 5), round(e_lon, 5), round(n_lat, 5))


def datum_from_navsat(text: str) -> tuple[float, float, float]:
    """Read navsat.yaml's datum: [lat, lon, yaw], as text."""
    m = re.search(r'^\s*datum:\s*\[([^\]]*)\]', text, re.M)
    if not m:
        raise ValueError('navsat.yaml has no datum: [lat, lon, yaw]')
    values = [float(v) for v in m.group(1).split(',')]
    if len(values) != 3:
        raise ValueError(f'the datum is [lat, lon, yaw], not {values}')
    lat, lon, yaw = values
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        raise ValueError(f'the datum is not on the earth: {values}')
    return (lat, lon, yaw)


def main(argv=None):
    """Print the box round navsat.yaml's datum (tools/get_campus_osm.sh's helper)."""
    p = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    p.add_argument('navsat', help="aav_localization's config/navsat.yaml")
    p.add_argument('--around', default=','.join(str(v) for v in CARLETON),
                   help='m west,south,east,north of the datum')
    a = p.parse_args(argv)
    with open(a.navsat) as f:
        lat, lon, _ = datum_from_navsat(f.read())
    around = [float(v) for v in a.around.split(',')]
    if len(around) != 4:
        p.error('--around is west,south,east,north (m)')
    print(lat, lon, *bbox(lat, lon, around))


if __name__ == '__main__':
    main()
