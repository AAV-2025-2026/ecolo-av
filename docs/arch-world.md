# RavenWorld: the map

**Its job:** keep the map the car drives on: the costmap's cells, NDT's lidar map, the
lanes, the stop lines and the objects, cut into 64 m tiles (RavenTiles) and loaded as the
car moves.

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). The map crates
live in `ros/bringup/aav_description/` (no ROS); the maps themselves in `maps/` (made, not
kept in git). How maps and the shared world fit together:
[One world: peers and maps](arch-one-world.md).

## The picture

```text
 OpenStreetMap ─▶ pixi run campus ─▶ maps/campus/chunks/     (the guess: every layer)
 recorded drives ─▶ pixi run map-area ─▶ maps/<area>/          (NDT, 2D map, labels)
 the Places bakes (Lab, Hall) ─▶ one place folder each
                                  │
                                  ▼
                  ┌──────── one 64 m chunk (RavenTiles v3) ────────┐
                  │ fine and coarse cells · NDT · lanes · stops ·   │
                  │ objects · scene (the world's meshes)            │
                  └────────────────────────────────────────────────┘
                     │            │            │             │
                 costmap        NDT      lanes and route   Ravensim, screens
              (RavenPlan)  (RavenPose)   (RavenPlan)     (RavenVirtual, RavenView)
```

## Topics in and out

RavenWorld is mostly files, read at start and as the car moves. Its few topics:

| Out | Read by |
|---|---|
| `/map` (`map_server`) | costmap, things, screens |
| `/localization/amcl/map` (`amcl_map_server`) | AMCL |
| the chunks, from disk | costmap (`costmap_chunks`), NDT, the lane route, Ravensim, the map editor |

## Packages and tools

| Where | Does |
|---|---|
| `aav_description`'s `map-chunks`, `map-tiles` | the 64 m chunks, every layer, one reader ([Map tiles](map-tiles.md)) |
| `aav_description`'s `lanelet-map` | reads Lanelet2 `.osm` lanes (an importer only) |
| `aav_description`'s `map-edit` | the map editor's logic ([Map editor](map-editor.md)) |
| `tools/campus_world.py` (`pixi run campus`) | Carleton from OpenStreetMap ([The campus](campus.md)) |
| `pixi run map-drive`, `pixi run map-area` | maps from recorded drives, with KISS-SLAM ([Maps from drives](maps-from-drives.md)) |
| `pixi run ndt-map` | NDT's map of a simulated world |
| `aav_voxel_map` (in `ros/perception/`) | the one voxel map: the simulator's costmap, the car's challenger |

## Defaults and challengers

| Level | Default | Challenger | Where it stands |
|---|---|---|---|
| The map of a place | `pixi run campus` (OpenStreetMap) | drives baked in by the map joiner | [design](designs/2026-12-15_map-joiner.md), proposed, nothing built |
| Lanes | `lanes.yaml` | our own lane layer in the tiles | [build plan](designs/2026-12-15_lane-layer-plan.md), proposed |
| Costmap chunks | the whole map (the car's map is empty) | `ours_all_chunks` | [The league](league.md) |
| The live lidar map | the flat scan and cubes | the one voxel map (`voxel_map:=true`) | **no win yet** ([Trials](trials.md#the-one-voxel-map-feeds-the-costmap-15-dec)) |

## What is tested

| What | How | Status |
|---|---|---|
| The tile crates | `cargo test` in `aav_description` | [[works]] |
| The campus drives in Ravensim | `pixi run virtualcar world:=campus` | [[works]] |
| A map from three drives | `pixi run map-area` on Ravensim bags | [[works]] in Ravensim |
| A map of a real place | a real lidar drive | [[missing]]: nobody has driven one yet |

## Read more

[One world: peers and maps](arch-one-world.md) · [Map tiles](map-tiles.md) ·
[Maps and position](maps-and-position.md) · [Maps from drives](maps-from-drives.md) ·
[The campus](campus.md)
