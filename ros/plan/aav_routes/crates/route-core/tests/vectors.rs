//! The Python modules' answers (gen_vectors.py, from route.py, osrm_route.py and
//! campus_graph.py) replayed: route-core must give each, to the last few bits.

use std::path::Path;

use route_core::campus::{self, Campus, CampusGraph};
use route_core::geo::{self, LatLon};
use route_core::osrm::{self, Router, StreetRoute, PRECISION};
use serde_json::Value;

const TOL: f64 = 1e-9;

fn vectors() -> Value {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/vectors.json");
    let text = std::fs::read_to_string(path).unwrap_or_default();
    serde_json::from_str(&text).unwrap_or(Value::Null)
}

fn num(v: &Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

fn points(v: &Value) -> Vec<LatLon> {
    v.as_array()
        .into_iter()
        .flatten()
        .map(|p| (num(&p[0]), num(&p[1])))
        .collect()
}

fn close(a: f64, b: f64, what: &str) {
    assert!(
        (a - b).abs() <= TOL * b.abs().max(1.0),
        "{what}: {a} against the Python's {b}"
    );
}

fn same_points(got: &[LatLon], want: &[LatLon], what: &str) {
    assert_eq!(got.len(), want.len(), "{what}: {got:?} against {want:?}");
    for (g, w) in got.iter().zip(want) {
        close(g.0, w.0, what);
        close(g.1, w.1, what);
    }
}

fn same_route(got: &StreetRoute, want: &Value, what: &str) {
    same_points(&got.points, &points(&want["points"]), what);
    close(got.length, num(&want["length"]), what);
    close(got.duration, num(&want["duration"]), what);
}

#[test]
fn geo_as_route_py() {
    let v = vectors();
    let cases = v["geo"].as_array().cloned().unwrap_or_default();
    assert!(cases.len() >= 6);
    for c in &cases {
        let name = c["name"].as_str().unwrap_or("?");
        let pts = points(&c["points"]);
        for (i, pair) in pts.windows(2).enumerate() {
            close(
                geo::distance(pair[0], pair[1]),
                num(&c["distances"][i]),
                name,
            );
            close(geo::bearing(pair[0], pair[1]), num(&c["bearings"][i]), name);
        }
        same_points(&geo::simplify(&pts, 1.0), &points(&c["simplify_1"]), name);
        same_points(&geo::simplify(&pts, 5.0), &points(&c["simplify_5"]), name);
        same_points(
            &geo::space_out(&pts, 10.0),
            &points(&c["space_out_10"]),
            name,
        );
        same_points(&osrm::fill_in(&pts, 20.0), &points(&c["fill_in_20"]), name);
        let headings = geo::headings(&pts);
        let want: Vec<f64> = c["headings"]
            .as_array()
            .into_iter()
            .flatten()
            .map(num)
            .collect();
        assert_eq!(headings.len(), want.len(), "{name}");
        for (g, w) in headings.iter().zip(&want) {
            close(*g, *w, name);
        }
    }
}

#[test]
fn router_answers_as_osrm_route_py() {
    let v = vectors();
    let answers = v["osrm"]["answers"].as_array().cloned().unwrap_or_default();
    assert!(answers.len() >= 10);
    for c in &answers {
        let name = c["name"].as_str().unwrap_or("?");
        let got = osrm::parse_response(&c["answer"], PRECISION);
        match (&got, c.get("error")) {
            (Err(e), Some(want)) => assert_eq!(Some(e.0.as_str()), want.as_str(), "{name}"),
            (Ok(route), None) => {
                same_route(route, &c["ok"], name);
                for (key, want) in c["waypoints"].as_object().into_iter().flatten() {
                    let k: Vec<f64> = key.split('_').filter_map(|x| x.parse().ok()).collect();
                    let ws = osrm::waypoints(&route.points, k[0], k[1], k[2]);
                    match (ws, want.get("error")) {
                        (Err(e), Some(w)) => assert_eq!(Some(e.0.as_str()), w.as_str()),
                        (Ok(ws), None) => {
                            let w = want["ok"].as_array().cloned().unwrap_or_default();
                            assert_eq!(ws.len(), w.len(), "{name} {key}");
                            for (g, w) in ws.iter().zip(&w) {
                                close(g.lat, num(&w[0]), name);
                                close(g.lon, num(&w[1]), name);
                                close(g.yaw, num(&w[2]), name);
                            }
                        }
                        (got, want) => panic!("{name} {key}: {got:?} against {want:?}"),
                    }
                }
                assert_eq!(
                    Some(osrm::summary(route, 7, "a normal car").as_str()),
                    c["summary"].as_str()
                );
                assert_eq!(
                    Some(osrm::summary(route, 3, "this car at 2.5 m/s").as_str()),
                    c["summary_car"].as_str()
                );
            }
            (got, want) => panic!("{name}: {got:?} against {want:?}"),
        }
    }
}

#[test]
fn polylines_and_requests_as_osrm_route_py() {
    let v = vectors();
    for c in v["osrm"]["polylines"].as_array().into_iter().flatten() {
        let text = c["text"].as_str().unwrap_or_default();
        let precision = c["precision"].as_u64().map_or(6, |p| p as u32);
        match (osrm::decode_polyline(text, precision), c.get("error")) {
            (Err(e), Some(w)) => assert_eq!(Some(e.0.as_str()), w.as_str(), "{text}"),
            (Ok(p), None) => same_points(&p, &points(&c["ok"]), text),
            (got, want) => panic!("{text}: {got:?} against {want:?}"),
        }
    }
    for c in v["osrm"]["requests"].as_array().into_iter().flatten() {
        let router = Router::from_name(c["router"].as_str().unwrap_or_default());
        let Some(router) = router else {
            panic!("a router the vectors name");
        };
        let (start, end) = (
            points(&Value::Array(vec![c["start"].clone()]))[0],
            points(&Value::Array(vec![c["end"].clone()]))[0],
        );
        match (
            osrm::request(router, "http://127.0.0.1:8002/", start, end, "auto"),
            c.get("error"),
        ) {
            (Err(e), Some(w)) => assert_eq!(Some(e.0.as_str()), w.as_str()),
            (Ok(r), None) => {
                assert_eq!(Some(r.url.as_str()), c["ok"]["url"].as_str());
                assert_eq!(r.body.unwrap_or(Value::Null), c["ok"]["body"]);
            }
            (got, want) => panic!("{got:?} against {want:?}"),
        }
    }
}

fn tiny() -> campus::Osm {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/tiny.osm"))
        .unwrap_or_default();
    match campus::read_osm(&text) {
        Ok(osm) => osm,
        Err(e) => panic!("tiny.osm: {e}"),
    }
}

#[test]
fn the_campus_as_campus_graph_py() {
    let v = vectors();
    let c = &v["campus"];
    let osm = tiny();
    let roads: Vec<String> = campus::DRAWN_ROADS
        .iter()
        .map(|r| (*r).to_owned())
        .collect();
    let graph = CampusGraph::from_osm(&osm, &roads, true);
    let both = CampusGraph::from_osm(&osm, &roads, false);
    assert_eq!(graph.len() as u64, c["corners"].as_u64().unwrap_or(0));
    assert_eq!(both.len() as u64, c["corners_both"].as_u64().unwrap_or(0));
    assert_eq!(graph.parts() as u64, c["parts"].as_u64().unwrap_or(0));

    for s in c["snaps"].as_array().into_iter().flatten() {
        let name = s["name"].as_str().unwrap_or("?");
        let p = points(&Value::Array(vec![s["point"].clone()]))[0];
        match (graph.snap(p, num(&s["max_snap"])), s.get("error")) {
            (Err(e), Some(w)) => assert_eq!(Some(e.0.as_str()), w.as_str(), "{name}"),
            (Ok(snap), None) => {
                let w = &s["ok"];
                assert_eq!(snap.a as u64, w[0].as_u64().unwrap_or(u64::MAX), "{name}");
                assert_eq!(snap.b as u64, w[1].as_u64().unwrap_or(u64::MAX), "{name}");
                close(snap.t, num(&w[2]), name);
                close(snap.lat, num(&w[3]), name);
                close(snap.lon, num(&w[4]), name);
                close(snap.off, num(&w[5]), name);
            }
            (got, want) => panic!("{name}: {got:?} against {want:?}"),
        }
    }

    for r in c["routes"].as_array().into_iter().flatten() {
        let what = format!("{} to {}", r["from"], r["to"]);
        let start = points(&Value::Array(vec![r["start"].clone()]))[0];
        let end = points(&Value::Array(vec![r["end"].clone()]))[0];
        for (g, key) in [(&graph, "oneway"), (&both, "both")] {
            match (
                g.route(start, end, num(&r["speed"]), campus::MAX_SNAP),
                r[key].get("error"),
            ) {
                (Err(e), Some(w)) => assert_eq!(Some(e.0.as_str()), w.as_str(), "{what}"),
                (Ok(route), None) => same_route(&route, &r[key]["ok"], &what),
                (got, want) => panic!("{what} {key}: {got:?} against {want:?}"),
            }
        }
    }

    let places = campus::places_from_osm(&osm);
    let want = c["places"].as_array().cloned().unwrap_or_default();
    assert_eq!(places.len(), want.len());
    for (p, w) in places.iter().zip(&want) {
        assert_eq!(Some(p.name.as_str()), w[0].as_str());
        close(p.lat, num(&w[1]), &p.name);
        close(p.lon, num(&w[2]), &p.name);
        assert_eq!(Some(p.kind.as_str()), w[3].as_str());
    }
    for f in c["finds"].as_array().into_iter().flatten() {
        let text = f["text"].as_str().unwrap_or_default();
        match (places.find(text), f.get("error")) {
            (Err(e), Some(w)) => assert_eq!(Some(e.0.as_str()), w.as_str(), "{text:?}"),
            (Ok(p), None) => assert_eq!(Some(p.name.as_str()), f["ok"].as_str(), "{text:?}"),
            (got, want) => panic!("{text:?}: {got:?} against {want:?}"),
        }
    }
}

#[test]
fn a_site_file_as_campus_graph_py() {
    let v = vectors();
    let want = &v["campus"]["site"];
    let dir = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/tests"));
    let campus = match Campus::load(&dir.join("tiny_site.yaml"), dir) {
        Ok(c) => c,
        Err(e) => panic!("{e}"),
    };
    assert_eq!(
        campus.graph.len() as u64,
        want["corners"].as_u64().unwrap_or(0)
    );
    let mut names: Vec<&str> = campus.places.iter().map(|p| p.name.as_str()).collect();
    names.sort_unstable();
    let want_names: Vec<&str> = want["places"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .collect();
    assert_eq!(names, want_names);
    let target = match campus.find("minto") {
        Ok(p) => p.target(),
        Err(e) => panic!("{e}"),
    };
    same_points(
        &[target],
        &points(&Value::Array(vec![want["minto_target"].clone()])),
        "target",
    );
    let start = points(&want["route"]["points"])[0];
    match campus.route(start, target, 1.0) {
        Ok(route) => same_route(&route, &want["route"], "the site's route"),
        Err(e) => panic!("{e}"),
    }
    let missing = Campus::load(&dir.join("tiny_site.yaml"), Path::new("/nowhere"));
    assert!(missing.is_err_and(|e| e.0.contains("pixi run campus")));
}
