#!/usr/bin/env bash
# Download Carleton's OpenStreetMap data into maps/osm/, lined up with our datum: the
# campus world (campus_world.py), the lane map, the street map's lots and storeys, the
# campus routes. Kept in git since 19 Dec (maps/osm/README.md): a new download shows as a
# change to commit, and the old copy stays in git's history.
#
# usage: tools/get_campus_osm.sh            (or: pixi run get campus-osm)
#        tools/get_campus_osm.sh --roads    the roads alone (much smaller)
#        tools/get_campus_osm.sh --water    the water round the campus, whole (campus_world.py):
#                                           the Rideau River and Canal, Dow's Lake, the ponds
#        CAMPUS_OSM_AROUND=1500,1500,1500,1500 tools/get_campus_osm.sh   a bigger box (m
#                                           west,south,east,north of the datum)
#
# The box: round navsat.yaml's datum (aav_localization), 900 m west and south, 700 m
# east and north by default: the campus and its streets (campus_osm.CARLETON).
# Until 17 Dec the folder was maps/carla/ (the CARLA backend, dropped): an old download
# there is moved here.
#
# The data is © OpenStreetMap contributors, under the ODbL: whatever shows it must say
# so. Overpass API (overpass-api.de) is a free public server: one download now and then
# is fine, a loop is not (https://dev.overpass-api.de/overpass-doc/en/preface/commons.html).
set -euo pipefail
cd "$(dirname "$0")/.."

roads=false
water=false
if [[ "${1:-}" == "--roads" ]]; then
  roads=true
elif [[ "${1:-}" == "--water" ]]; then
  water=true
fi
around=${CAMPUS_OSM_AROUND:-900,900,700,700}
# The water reaches 800 m past the box (campus_world.WATER_REACH): the rest of the V the
# river and the canal make round the campus, Hog's Back to Dow's Lake.
if [[ $water == true ]]; then
  around=${CAMPUS_OSM_AROUND:-1700,1700,1500,1500}
fi
server=${OVERPASS_SERVER:-https://overpass-api.de/api}
# Overpass refuses curl's own name (HTTP 406, found 15 Oct): say who we are. A busy server
# answers 502 or 504: wait and try again.
fetch=(curl -fsS --retry 2 --retry-delay 10 -A "aav-capstone-get_campus_osm/1.0 (github.com/AAV-2025-2026/ecolo-av)")

# The datum and the box round it (no ROS needed).
read -r lat lon west south east north < <(python3 tools/campus_osm.py \
  ros/pose/aav_localization/config/navsat.yaml --around "$around")
echo "datum $lat, $lon; box west $west, south $south, east $east, north $north"

dir=maps/osm
if [[ -d maps/carla && ! -e $dir ]]; then
  mv maps/carla "$dir"
  echo "moved maps/carla/ to $dir/ (the folder's new name, 17 Dec)"
fi
mkdir -p "$dir"
if [[ $water == true ]]; then
  file=$dir/carleton-water.osm
  # The map's own box gives a river only in pieces: OpenStreetMap's Rideau River is one
  # shape (a relation) of 123 ways, and a box brings only the ways inside it. Overpass
  # gives each water shape in the box whole ((._;>;): its ways and their nodes).
  query="[out:xml][timeout:90];(way[\"natural\"=\"water\"]($south,$west,$north,$east);relation[\"natural\"=\"water\"]($south,$west,$north,$east);way[\"waterway\"=\"riverbank\"]($south,$west,$north,$east););(._;>;);out body;"
  if ! "${fetch[@]}" -o "$file.part" --data-urlencode "data=$query" "$server/interpreter"; then
    echo "Overpass is busy: try again later (the campus is built without the river meanwhile)" >&2
    exit 1
  fi
elif [[ $roads == true ]]; then
  file=$dir/carleton-roads.osm
  # Overpass QL: every way tagged highway in the box (south,west,north,east), and its nodes.
  query="[out:xml][timeout:90];(way[\"highway\"]($south,$west,$north,$east);>;);out body;"
  if ! "${fetch[@]}" -o "$file.part" --data-urlencode "data=$query" "$server/interpreter"; then
    echo "Overpass is busy: try again later, or take the whole map (no --roads), which" >&2
    echo "falls back on the OpenStreetMap API" >&2
    exit 1
  fi
else
  file=$dir/carleton.osm
  # Overpass first; when it's too busy (often: 15 Oct, all three public servers), the
  # OpenStreetMap API itself, which serves boxes this small (up to 0.25 square degrees,
  # 50,000 nodes) the way an editor like JOSM downloads them. Once, not in a loop:
  # https://operations.osmfoundation.org/policies/api/
  if ! "${fetch[@]}" -o "$file.part" "$server/map?bbox=$west,$south,$east,$north"; then
    echo "Overpass is busy: asking the OpenStreetMap API instead" >&2
    "${fetch[@]}" -o "$file.part" \
      "https://api.openstreetmap.org/api/0.6/map?bbox=$west,$south,$east,$north"
  fi
fi

# Overpass answers an overload with a short XML remark instead of data: refuse that.
if ! grep -q '<way ' "$file.part"; then
  echo "the download has no roads in it (the server may be busy: try again later):" >&2
  head -c 400 "$file.part" >&2
  rm -f "$file.part"
  exit 1
fi
mv "$file.part" "$file"
echo "$file: $(grep -c '<way ' "$file") ways, $(du -h "$file" | cut -f1 | tr -d ' ')"
if git diff --quiet -- "$file" 2>/dev/null; then
  echo "the same as the copy in git"
else
  echo "changed from the copy in git: pixi run campus, the tests, then commit $file (maps/osm/README.md)"
fi
