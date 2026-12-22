//! The Tests tab's results (TODO 0.9 row 1; `docs/designs/2026-12-21_results-website.md`):
//! every test run of every computer, from the one store (`tools/results.py`), read by
//! `results-core`. No ROS; GET only.
//!
//! | Route | Gives |
//! |---|---|
//! | `GET /api/results/tests` | each tool's tests on each computer: how many runs, the last's time, commit and pass |
//! | `GET /api/results/runs?tool=&n=20` | the last N runs, newest first (at most [`MOST`]) |
//! | `GET /api/results/series?tool=&test=&machine=&name=` | one number's history, each point flagged |
//! | `GET /api/results/stacked?tool=&test=&machine=&prefix=cpu/&n=20` | the last runs' numbers under a prefix, a band each |
//! | `GET /api/results/tree?tool=benchmark&machine=` | the names as package ▸ file ▸ function, each leaf's last value and flag |
//! | `GET /api/results/changed?from=<id>&to=<id>` | the biggest moves, new and gone names, and the commits between (`git log`, with `--ladder REPO`) |
//!
//! The store is `AAV_RESULTS_DIR`, or `~/aav-tests/results`. It is read again only when one
//! of its files changed ([`results_core::Cached`]); each answer is a few kB. The page asks
//! only when the tab opens or its Refresh is pressed: no polling.

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
    process::Command,
    sync::{Arc, Mutex},
};

use axum::{
    http::{header, StatusCode, Uri},
    response::{IntoResponse, Response},
    routing::get,
    Router,
};
use results_core::{changed, Cached, Of, Record, Store};
use serde_json::{json, Value};

/// The most runs one answer gives.
pub const MOST: usize = 200;
/// Runs given when the page doesn't say.
pub const RUNS: usize = 20;
/// The most commits listed between two runs.
pub const COMMITS: usize = 50;

/// The store's folder: `AAV_RESULTS_DIR`, or `~/aav-tests/results`.
#[must_use]
pub fn folder() -> PathBuf {
    match std::env::var_os("AAV_RESULTS_DIR").filter(|v| !v.is_empty()) {
        Some(dir) => PathBuf::from(dir),
        None => std::env::var_os("HOME")
            .map_or_else(|| PathBuf::from("."), PathBuf::from)
            .join("aav-tests")
            .join("results"),
    }
}

/// A request's answer: JSON, or a code and why.
type Answer = Result<Value, (u16, String)>;

/// One query value, percent-decoded (`+` is a space).
#[must_use]
pub fn param(query: Option<&str>, name: &str) -> Option<String> {
    query?
        .split('&')
        .filter_map(|pair| pair.split_once('='))
        .find(|(k, _)| *k == name)
        .map(|(_, v)| decode(v))
}

/// `%XX` and `+` undone; a broken escape kept as it is.
fn decode(text: &str) -> String {
    let bytes = text.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'+' => out.push(b' '),
            b'%' => {
                let hex = text
                    .get(i + 1..i + 3)
                    .and_then(|h| u8::from_str_radix(h, 16).ok());
                if let Some(byte) = hex {
                    out.push(byte);
                    i += 2;
                } else {
                    out.push(b'%');
                }
            }
            b => out.push(b),
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// A query value that must be there.
fn needed(query: Option<&str>, name: &str) -> Result<String, (u16, String)> {
    param(query, name)
        .filter(|v| !v.is_empty())
        .ok_or_else(|| (400, format!("needs {name}=")))
}

/// How many runs a query asks for (`n=`), within 1..=[`MOST`].
fn count(query: Option<&str>) -> usize {
    param(query, "n")
        .and_then(|n| n.parse().ok())
        .unwrap_or(RUNS)
        .clamp(1, MOST)
}

/// A run without its files: what the page draws.
fn light(r: &Record) -> Value {
    json!({
        "id": r.id, "tool": r.tool, "test": r.test, "time": r.time, "commit": r.commit,
        "dirty": r.dirty, "machine": r.machine, "load": r.load, "wall_s": r.wall_s,
        "passed": r.passed, "note": r.note, "numbers": r.numbers,
    })
}

/// Each tool's tests on each computer, and their last run.
#[must_use]
pub fn tests(store: &Store) -> Value {
    let mut seen: BTreeMap<(&str, &str, &str), (usize, &Record)> = BTreeMap::new();
    for r in store.records() {
        let entry = seen.entry((&r.tool, &r.test, &r.machine)).or_insert((0, r));
        entry.0 += 1;
        entry.1 = r;
    }
    let rows: Vec<Value> = seen
        .into_iter()
        .map(|((tool, test, machine), (runs, last))| {
            json!({"tool": tool, "test": test, "machine": machine, "runs": runs,
                   "last": {"id": last.id, "time": last.time, "commit": last.commit,
                            "passed": last.passed,
                            "names": last.numbers.iter().map(|n| &n.name).collect::<Vec<_>>()}})
        })
        .collect();
    json!({"tests": rows, "skipped": store.skipped})
}

/// The answer to one route of this module, from the store as it is now.
///
/// # Errors
/// A missing or wrong query value (400), a run that isn't there (404).
pub fn answer(route: &str, query: Option<&str>, store: &Store, repo: Option<&Path>) -> Answer {
    let machine_of = |query| needed(query, "machine");
    match route {
        "tests" => Ok(tests(store)),
        "runs" => {
            let tool = param(query, "tool").filter(|t| !t.is_empty());
            let runs: Vec<Value> = store
                .runs(tool.as_deref(), count(query))
                .map(light)
                .collect();
            Ok(json!({ "runs": runs }))
        }
        "series" => {
            let (tool, test, machine) = (
                needed(query, "tool")?,
                needed(query, "test")?,
                machine_of(query)?,
            );
            let name = needed(query, "name")?;
            let of = Of {
                tool: &tool,
                test: &test,
                machine: &machine,
            };
            Ok(json!({ "name": name, "points": store.series(of, &name) }))
        }
        "stacked" => {
            let (tool, test, machine) = (
                needed(query, "tool")?,
                needed(query, "test")?,
                machine_of(query)?,
            );
            let prefix = param(query, "prefix").unwrap_or_else(|| "cpu/".to_owned());
            let of = Of {
                tool: &tool,
                test: &test,
                machine: &machine,
            };
            Ok(
                serde_json::to_value(store.stacked(of, &prefix, count(query)))
                    .unwrap_or(Value::Null),
            )
        }
        "tree" => {
            let (tool, machine) = (needed(query, "tool")?, machine_of(query)?);
            Ok(serde_json::to_value(store.tree(&tool, &machine)).unwrap_or(Value::Null))
        }
        "changed" => {
            let (from, to) = (needed(query, "from")?, needed(query, "to")?);
            let find = |id: &str| store.get(id).ok_or_else(|| (404, format!("no run {id}")));
            let (from, to) = (find(&from)?, find(&to)?);
            let mut out = serde_json::to_value(changed(from, to)).unwrap_or(Value::Null);
            out["commits"] = json!(repo.map(|r| commits(r, &from.commit, &to.commit)));
            Ok(out)
        }
        _ => Err((404, "not here".to_owned())),
    }
}

/// Is this a commit's name (hex), safe to hand to git?
fn is_commit(text: &str) -> bool {
    (4..=40).contains(&text.len()) && text.bytes().all(|b| b.is_ascii_hexdigit())
}

/// The commits after `from` up to `to` (`git log --oneline from..to`), newest first; empty
/// when either is unknown or git can't say.
#[must_use]
pub fn commits(repo: &Path, from: &str, to: &str) -> Vec<String> {
    if !is_commit(from) || !is_commit(to) || from == to {
        return Vec::new();
    }
    Command::new("git")
        .arg("-C")
        .arg(repo)
        .args([
            "log",
            "--oneline",
            "--no-decorate",
            &format!("-{COMMITS}"),
            &format!("{from}..{to}"),
        ])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| {
            String::from_utf8_lossy(&o.stdout)
                .lines()
                .map(str::to_owned)
                .collect()
        })
        .unwrap_or_default()
}

/// `/api/results/*`, reading the store in `folder`; `repo` lists the commits between runs.
pub fn routes_at(folder: PathBuf, repo: Option<PathBuf>) -> Router {
    let cached = Arc::new(Mutex::new(Cached::new(folder)));
    let repo = Arc::new(repo);
    Router::new().route(
        "/api/results/{route}",
        get(
            move |axum::extract::Path(route): axum::extract::Path<String>, uri: Uri| {
                let (cached, repo) = (Arc::clone(&cached), Arc::clone(&repo));
                async move {
                    let work = move || {
                        let mut cached = cached.lock().unwrap_or_else(|p| p.into_inner());
                        match cached.get() {
                            Ok(store) => answer(&route, uri.query(), store, repo.as_deref()),
                            Err(e) => Err((500, e.to_string())),
                        }
                    };
                    let answer = tokio::task::spawn_blocking(work)
                        .await
                        .unwrap_or_else(|e| Err((500, e.to_string())));
                    reply(answer)
                }
            },
        ),
    )
}

/// `/api/results/*` on the store's own folder ([`folder`]).
pub fn routes(repo: Option<PathBuf>) -> Router {
    routes_at(folder(), repo)
}

/// An answer as the page gets it, never cached by the browser.
fn reply(answer: Answer) -> Response {
    let (code, body) = match answer {
        Ok(json) => (200, json),
        Err((code, why)) => (code, json!({ "error": why })),
    };
    (
        StatusCode::from_u16(code).unwrap_or(StatusCode::INTERNAL_SERVER_ERROR),
        [(header::CACHE_CONTROL, "no-store")],
        axum::Json(body),
    )
        .into_response()
}

#[cfg(test)]
mod tests {
    use super::*;
    use results_core::{Better, Number, VERSION};

    fn run(id: &str, time: &str, tool: &str, test: &str, numbers: &[(&str, f64)]) -> Record {
        Record {
            v: VERSION,
            id: id.to_owned(),
            tool: tool.to_owned(),
            test: test.to_owned(),
            time: time.to_owned(),
            commit: format!("abc{id}"),
            dirty: false,
            machine: "mac".to_owned(),
            load: Some(1.0),
            wall_s: None,
            passed: Some(true),
            numbers: numbers
                .iter()
                .map(|&(name, value)| Number {
                    name: name.to_owned(),
                    value,
                    unit: "%".to_owned(),
                    better: Better::Lower,
                })
                .collect(),
            files: vec!["secret/path.md".to_owned()],
            note: String::new(),
        }
    }

    fn store() -> Store {
        Store::from_records(vec![
            run(
                "1",
                "2026-12-01T00:00:00Z",
                "profile",
                "s-course",
                &[("cpu/ego", 5.0)],
            ),
            run(
                "2",
                "2026-12-02T00:00:00Z",
                "profile",
                "s-course",
                &[("cpu/ego", 6.0), ("cpu/ndt", 20.0)],
            ),
            run(
                "3",
                "2026-12-03T00:00:00Z",
                "benchmark",
                "ndt-core",
                &[("ndt-core/align/ndt match, yard", 2.5e6)],
            ),
        ])
    }

    #[test]
    fn query_values_are_decoded() {
        let q = Some("name=ndt-core%2Falign%2Fndt+match%2C+yard&n=5&bad=%zz");
        assert_eq!(
            param(q, "name").as_deref(),
            Some("ndt-core/align/ndt match, yard")
        );
        assert_eq!(param(q, "bad").as_deref(), Some("%zz"));
        assert_eq!(count(q), 5);
        assert_eq!(count(Some("n=100000")), MOST);
        assert_eq!(count(None), RUNS);
    }

    #[test]
    fn runs_are_newest_first_without_their_files() {
        let got = answer("runs", Some("tool=profile&n=1"), &store(), None).expect("runs");
        assert_eq!(got["runs"].as_array().map(Vec::len), Some(1));
        assert_eq!(got["runs"][0]["id"], "2");
        assert!(got["runs"][0].get("files").is_none());
    }

    #[test]
    fn each_test_with_its_count_and_last_run() {
        let got = answer("tests", None, &store(), None).expect("tests");
        let rows = got["tests"].as_array().expect("rows");
        assert_eq!(rows.len(), 2);
        assert_eq!(
            (rows[1]["tool"].as_str(), rows[1]["runs"].as_u64()),
            (Some("profile"), Some(2))
        );
        assert_eq!(rows[1]["last"]["names"], json!(["cpu/ego", "cpu/ndt"]));
    }

    #[test]
    fn series_stacked_and_tree() {
        let s = store();
        let series = answer(
            "series",
            Some("tool=profile&test=s-course&machine=mac&name=cpu%2Fego"),
            &s,
            None,
        )
        .expect("series");
        assert_eq!(series["points"].as_array().map(Vec::len), Some(2));
        let stacked = answer(
            "stacked",
            Some("tool=profile&test=s-course&machine=mac"),
            &s,
            None,
        )
        .expect("stacked");
        assert_eq!(stacked["bands"], json!(["ego", "ndt"]));
        let tree = answer("tree", Some("tool=benchmark&machine=mac"), &s, None).expect("tree");
        assert_eq!(
            tree["children"][0]["children"][0]["children"][0]["name"],
            "ndt match, yard"
        );
    }

    #[test]
    fn a_missing_value_or_run_is_said() {
        let s = store();
        assert_eq!(
            answer("series", Some("tool=profile"), &s, None).map(|_| ()),
            Err((400, "needs test=".to_owned()))
        );
        assert_eq!(
            answer("changed", Some("from=1&to=9"), &s, None).map(|_| ()),
            Err((404, "no run 9".to_owned()))
        );
        assert_eq!(
            answer("nothing", None, &s, None)
                .map(|_| ())
                .map_err(|e| e.0),
            Err(404)
        );
    }

    #[test]
    fn changed_without_a_repository_lists_no_commits() {
        let got = answer("changed", Some("from=1&to=2"), &store(), None).expect("changed");
        assert_eq!(got["new"], json!(["cpu/ndt"]));
        assert_eq!(got["moves"][0]["name"], "cpu/ego");
        assert!(got["commits"].is_null());
    }

    #[test]
    fn only_a_commits_name_goes_to_git() {
        assert!(is_commit("117eb7255"));
        assert!(!is_commit("--all"));
        assert!(!is_commit("abc; rm"));
        assert!(commits(Path::new("/no/such/repo"), "--all", "abc1").is_empty());
    }

    #[tokio::test]
    async fn the_routes_answer_from_a_folder() {
        use tower::ServiceExt;
        let dir = std::env::temp_dir().join(format!("web-results-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("folder");
        let line = serde_json::to_string(&run(
            "1",
            "2026-12-01T00:00:00Z",
            "nightly",
            "s-course",
            &[("time_s", 110.0)],
        ))
        .expect("json");
        std::fs::write(dir.join("mac.jsonl"), format!("{line}\n")).expect("write");
        let app = routes_at(dir, None);
        let ask = |uri: &str| {
            axum::http::Request::get(uri)
                .body(axum::body::Body::empty())
                .expect("request")
        };
        let ok = app
            .clone()
            .oneshot(ask("/api/results/runs"))
            .await
            .expect("answer");
        assert_eq!(ok.status(), StatusCode::OK);
        assert_eq!(ok.headers()[header::CACHE_CONTROL], "no-store");
        let bad = app
            .oneshot(ask("/api/results/series"))
            .await
            .expect("answer");
        assert_eq!(bad.status(), StatusCode::BAD_REQUEST);
    }
}
