//! A tiles folder written and read back: every layer, an old folder with only the costmap
//! and NDT, a folder with the Lanelet2 layer of before 18 Dec, a layer missing.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};

use map_chunks::files::write_chunks;
use map_chunks::{wanted, ChunkKey, Detail, Grid, Point, WholeMap};
use map_tiles::items::{objects_from_world_yaml, stops_from_lanes_yaml};
use map_tiles::write::{write_layers, Sources};
use map_tiles::{all_at, Layer, Manifest, Object, ObjectClass, ObjectSource, Stop, Tiles};

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("map-tiles-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a scratch folder");
    dir
}

/// 64 m chunks from (0, 0).
fn grid() -> Grid {
    Grid::new(Point::new(0.0, 0.0), 64.0).expect("a grid")
}

/// A folder as `chunk-map` and `ndt-chunks` leave it: a costmap free round (0..128,
/// 0..64), NDT points in chunks 0_0 and 1_0, a version 1 `chunks.yaml`.
fn old_folder(dir: &Path) {
    let data = vec![0i8; 128 * 64];
    let map = WholeMap {
        origin: Point::new(0.0, 0.0),
        resolution: 1.0,
        width: 128,
        height: 64,
        data: &data,
    };
    write_chunks(&grid(), &map, dir).expect("the costmap's chunks");
    let points = [
        ndt_core::Point::new(10.0, 10.0, 1.0),
        ndt_core::Point::new(80.0, 10.0, 2.0),
    ];
    ndt_core::chunks::write_chunks(&dir.join("ndt"), &grid(), &points).expect("NDT's chunks");
}

fn stops() -> Vec<Stop> {
    vec![Stop {
        x: 100.0,
        y: 11.75,
        heading: 0.0,
        road: "Test Road".into(),
    }]
}

fn objects() -> Vec<Object> {
    vec![
        Object {
            id: 1,
            class: ObjectClass::Building,
            ring: vec![[50.0, 30.0], [80.0, 30.0], [80.0, 50.0], [50.0, 50.0]],
            height_m: Some(9.0),
            band_m: None,
            source: ObjectSource::Map,
        },
        Object {
            id: 2,
            class: ObjectClass::ParkedCar,
            ring: vec![[10.0, 20.0], [14.5, 20.0], [14.5, 22.0], [10.0, 22.0]],
            height_m: None,
            band_m: Some([0.0, 2.0]),
            source: ObjectSource::Person,
        },
    ]
}

fn full_folder(name: &str) -> PathBuf {
    let dir = scratch(name);
    let tiles = dir.join("chunks");
    old_folder(&tiles);
    let stops = stops();
    let objects = objects();
    write_layers(
        &tiles,
        &Sources {
            stops: Some(&stops),
            objects: Some(&objects),
            scene: None,
            lanemap: None,
            datum: Some([45.386, -75.696]),
        },
    )
    .expect("the layers");
    tiles
}

#[test]
fn every_layer_round_trips() {
    let tiles_dir = full_folder("round");
    let tiles = Tiles::open(&tiles_dir).expect("opens");
    let m = tiles.manifest();
    assert_eq!(m.version, 3);
    assert_eq!(m.datum, Some([45.386, -75.696]));
    assert_eq!(m.layers[&Layer::Fine], 2);
    assert_eq!(m.layers[&Layer::Ndt], 2);
    assert_eq!(m.layers[&Layer::Stops], 1);
    assert_eq!(
        tiles.keys(Layer::Objects),
        BTreeSet::from([ChunkKey::new(0, 0), ChunkKey::new(1, 0)])
    );

    let want = all_at(tiles.all_keys(), Detail::Coarse);
    let loaded = tiles.load(&want).expect("loads");
    assert_eq!(loaded.costmap.as_ref().map(BTreeMap::len), Some(2));
    let ndt = loaded.ndt.expect("NDT");
    assert_eq!(ndt[&ChunkKey::new(1, 0)][0].z, 2.0);
    assert_eq!(loaded.stops, Some(stops()));
    assert_eq!(loaded.objects, Some(objects()), "each object once, by id");
    // The manifest reads back the same after it is written again.
    m.write(&tiles_dir).expect("writes");
    assert_eq!(&Manifest::read(&tiles_dir).expect("reads"), m);
}

#[test]
fn an_old_folder_still_loads() {
    let dir = scratch("old");
    old_folder(&dir);
    let tiles = Tiles::open(&dir).expect("opens a version 1 folder");
    assert_eq!(tiles.manifest().version, 1);
    assert_eq!(
        tiles.manifest().layers.keys().copied().collect::<Vec<_>>(),
        vec![Layer::Fine, Layer::Coarse, Layer::Ndt]
    );
    let loaded = tiles
        .load(&wanted(&grid(), Point::new(10.0, 10.0), &[], 0.0))
        .expect("loads");
    assert_eq!(loaded.costmap.map(|c| c.len()), Some(2));
    assert_eq!(loaded.ndt.map(|n| n.len()), Some(2));
    assert!(loaded.stops.is_none() && loaded.objects.is_none());
}

#[test]
fn a_folder_with_the_lanelet2_layer_reads_and_keeps_it() {
    // Before 18 Dec (the lane layer plan's step 10) a folder had lanes/ (.osm) and named
    // the whole Lanelet2 map as its road_graph: both read as things this crate doesn't
    // know, kept on a rewrite, never read.
    let tiles_dir = full_folder("lanelet2");
    fs::write(
        tiles_dir.join("chunks.yaml"),
        "version: 3\norigin: [0.0, 0.0]\nsize: 64.0\n\
         layers: {fine: 2, coarse: 2, ndt: 2, lanes: 2, stops: 1, objects: 2}\n\
         road_graph: ../campus.osm\n",
    )
    .expect("written");
    let m = Manifest::read(&tiles_dir).expect("reads");
    assert_eq!(m.skipped, BTreeMap::from([("lanes".to_owned(), 2)]));
    assert!(m.extra.contains_key("road_graph"));
    m.write(&tiles_dir).expect("writes");
    let again = fs::read_to_string(tiles_dir.join("chunks.yaml")).expect("reads");
    assert!(again.contains("lanes: 2") && again.contains("road_graph: ../campus.osm"));
    let tiles = Tiles::open(&tiles_dir).expect("opens");
    let loaded = tiles
        .load(&all_at(tiles.all_keys(), Detail::Coarse))
        .expect("loads");
    assert_eq!(loaded.stops, Some(stops()));
}

#[test]
fn a_missing_layer_or_chunk_file() {
    let tiles_dir = full_folder("missing");
    // A chunk with no file in a layer the folder has: nothing there.
    fs::remove_file(Layer::Stops.path(&tiles_dir, ChunkKey::new(1, 0))).expect("removed");
    // A layer the manifest doesn't list: None, even with its folder still there.
    let mut manifest = Manifest::read(&tiles_dir).expect("reads");
    manifest.layers.remove(&Layer::Objects);
    manifest.write(&tiles_dir).expect("writes");

    let tiles = Tiles::open(&tiles_dir).expect("opens");
    let loaded = tiles
        .load(&all_at(
            [ChunkKey::new(0, 0), ChunkKey::new(1, 0)],
            Detail::Fine,
        ))
        .expect("loads");
    assert_eq!(loaded.stops, Some(Vec::new()));
    assert!(loaded.objects.is_none());
    // Far from everything: every layer there, and empty.
    let far = tiles
        .load(&all_at([ChunkKey::new(9, 9)], Detail::Fine))
        .expect("loads");
    assert_eq!(far.stops.map(|s| s.len()), Some(0));
    assert_eq!(far.costmap.map(|c| c.len()), Some(0));
}

#[test]
fn the_campus_files_read() {
    let stops = stops_from_lanes_yaml(
        "roads: []\nstops:\n- {heading: -1.0277, road: \"L\\xE9onard Avenue\", x: 602.5, y: 696.1}\n",
    )
    .expect("reads");
    assert_eq!(stops[0].road, "Léonard Avenue");
    let objects = objects_from_world_yaml(
        "objects:\n- class: tree\n  height: 9.42\n  ring:\n  - [1, 2]\n  - [3, 4]\n  - [5, 2]\n\
         - class: building\n  ring: [[0, 0], [1, 0], [1, 1]]\n",
    )
    .expect("reads");
    assert_eq!(objects[1].id, 2);
    assert_eq!(objects[0].height_m, Some(9.42));
    assert_eq!(objects[1].class, ObjectClass::Building);
    assert!(objects_from_world_yaml("objects:\n- class: dragon\n  ring: []\n").is_err());
}

#[test]
fn a_layer_this_reader_doesnt_know_is_skipped_and_a_newer_version_refused() {
    let dir = std::env::temp_dir().join(format!("map-tiles-skip-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a folder");
    let file = dir.join("chunks.yaml");
    std::fs::write(
        &file,
        "version: 3\norigin: [0, 0]\nsize: 64\nlayers: {coarse: 4, scene: 2, weather: 7}\n",
    )
    .expect("written");
    let m = Manifest::read(&dir).expect("reads");
    assert_eq!(m.layers[&Layer::Scene], 2);
    assert_eq!(m.skipped, BTreeMap::from([("weather".to_owned(), 7)]));
    assert!(!m.layers.keys().any(|l| l.dir() == "weather"));
    // A newer version is refused before its layers are read, and says so.
    std::fs::write(
        &file,
        "version: 4\norigin: [0, 0]\nsize: 64\nlayers: [not, a, map]\n",
    )
    .expect("written");
    let err = Manifest::read(&dir).expect_err("refused");
    assert!(err.to_string().contains("version 4"), "{err}");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_write_keeps_the_layers_it_skipped_the_joins_and_the_keys_it_doesnt_know() {
    let dir = std::env::temp_dir().join(format!("map-tiles-keep-{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a folder");
    std::fs::write(
        dir.join("chunks.yaml"),
        "version: 3\norigin: [0.0, 0.0]\nsize: 64.0\n\
         layers: {fine: 4, ndt: 3, cells: 3, lamps: 1, voxels: 2}\n\
         joined:\n- area: lot:P4\n  drives: [d1, d2]\n  \
         footprint: {ring: [[0, 0], [10, 0], [10, 10]], widen_m: 12.0}\n  \
         moved: {x_m: 0.41, y_m: -0.22, yaw_deg: 0.3, about: [5.0, 5.0]}\n  \
         fit_m: 0.12\n  baked: 2026-12-21T15:02Z\n  from: chunks-6\n\
         made_by: {tool: campus_world, runs: [1, 2]}\nnote: kept\n",
    )
    .expect("written");
    let read = Manifest::read(&dir).expect("reads");
    assert_eq!(read.skipped.len(), 3);
    assert_eq!(read.joined.len(), 1);
    assert_eq!(read.joined[0].fit_m, Some(0.12));
    assert_eq!(read.extra.len(), 2);
    read.write(&dir).expect("writes");
    let again = Manifest::read(&dir).expect("reads again");
    assert_eq!(again, read);
    let text = std::fs::read_to_string(dir.join("chunks.yaml")).expect("reads");
    for word in [
        "cells: 3",
        "lamps: 1",
        "voxels: 2",
        "area: lot:P4",
        "made_by",
        "note: kept",
    ] {
        assert!(text.contains(word), "{word} lost:\n{text}");
    }
    let _ = std::fs::remove_dir_all(dir);
}
