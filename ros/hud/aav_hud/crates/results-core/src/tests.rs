//! The store read, a number's flags, the stacked bands, the tree and what changed.

use super::*;

fn record(id: &str, time: &str, tool: &str, test: &str, numbers: &[(&str, f64, Better)]) -> Record {
    Record {
        v: VERSION,
        id: id.to_owned(),
        tool: tool.to_owned(),
        test: test.to_owned(),
        time: time.to_owned(),
        commit: format!("c{id}"),
        dirty: false,
        machine: "mac".to_owned(),
        load: None,
        wall_s: None,
        passed: None,
        numbers: numbers
            .iter()
            .map(|&(name, value, better)| Number {
                name: name.to_owned(),
                value,
                unit: String::new(),
                better,
            })
            .collect(),
        files: Vec::new(),
        note: String::new(),
    }
}

const BENCH: Of<'static> = Of {
    tool: "benchmark",
    test: "ndt-core",
    machine: "mac",
};

#[test]
fn no_flag_with_too_few_runs_before() {
    assert_eq!(flag(&[1.0, 1.0], 5.0, Better::Lower), Flag::Steady);
}

#[test]
fn a_move_past_ten_percent_and_twice_the_spread_is_flagged_the_way_it_went() {
    let before = [100.0, 101.0, 99.0, 100.0];
    assert_eq!(flag(&before, 120.0, Better::Lower), Flag::Worse);
    assert_eq!(flag(&before, 80.0, Better::Lower), Flag::Better);
    assert_eq!(flag(&before, 120.0, Better::Higher), Flag::Better);
    assert_eq!(flag(&before, 120.0, Better::None), Flag::Moved);
}

#[test]
fn a_move_inside_the_usual_spread_or_under_ten_percent_is_steady() {
    // A noisy number: 20 % moves are its usual spread.
    assert_eq!(
        flag(&[80.0, 120.0, 100.0], 125.0, Better::Lower),
        Flag::Steady
    );
    assert_eq!(
        flag(&[100.0, 100.0, 100.0], 109.0, Better::Lower),
        Flag::Steady
    );
}

#[test]
fn only_the_last_five_runs_count() {
    let before = [1000.0, 100.0, 100.0, 100.0, 100.0, 100.0];
    assert_eq!(flag(&before, 130.0, Better::Lower), Flag::Worse);
}

fn bench_store() -> Store {
    let n = "ndt-core/align/ndt match";
    Store::from_records(vec![
        record(
            "4",
            "2026-12-04T10:00:00-05:00",
            "benchmark",
            "ndt-core",
            &[(n, 130.0, Better::Lower)],
        ),
        record(
            "1",
            "2026-12-01T10:00:00-05:00",
            "benchmark",
            "ndt-core",
            &[(n, 100.0, Better::Lower)],
        ),
        record(
            "2",
            "2026-12-02T10:00:00-05:00",
            "benchmark",
            "ndt-core",
            &[(n, 101.0, Better::Lower)],
        ),
        record(
            "3",
            "2026-12-03T10:00:00-05:00",
            "benchmark",
            "ndt-core",
            &[(n, 99.0, Better::Lower)],
        ),
        record(
            "p",
            "2026-12-03T11:00:00-05:00",
            "profile",
            "s-course",
            &[("cpu/ndt_node", 20.0, Better::Lower)],
        ),
    ])
}

#[test]
fn a_series_is_oldest_first_each_point_flagged() {
    let points = bench_store().series(BENCH, "ndt-core/align/ndt match");
    let values: Vec<f64> = points.iter().map(|p| p.value).collect();
    assert_eq!(values, [100.0, 101.0, 99.0, 130.0]);
    assert_eq!(points[3].flag, Flag::Worse);
    assert_eq!(points[3].commit, "c4");
}

#[test]
fn runs_are_the_newest_first_of_one_tool_or_all() {
    let store = bench_store();
    let all: Vec<&str> = store.runs(None, 2).map(|r| r.id.as_str()).collect();
    assert_eq!(all, ["4", "p"]);
    let profile: Vec<&str> = store
        .runs(Some("profile"), 9)
        .map(|r| r.id.as_str())
        .collect();
    assert_eq!(profile, ["p"]);
}

#[test]
fn stacked_gives_a_band_a_program_and_a_new_one_its_own() {
    let of = Of {
        tool: "profile",
        test: "s-course",
        machine: "mac",
    };
    let store = Store::from_records(vec![
        record(
            "a",
            "2026-12-01T00:00:00Z",
            "profile",
            "s-course",
            &[
                ("cpu/ego", 5.0, Better::Lower),
                ("mem/ego", 30.0, Better::Lower),
            ],
        ),
        record(
            "b",
            "2026-12-02T00:00:00Z",
            "profile",
            "s-course",
            &[
                ("cpu/ego", 6.0, Better::Lower),
                ("cpu/ndt", 20.0, Better::Lower),
            ],
        ),
    ]);
    let stacked = store.stacked(of, "cpu/", 20);
    assert_eq!(stacked.bands, ["ego", "ndt"]);
    let columns: Vec<&[f64]> = stacked.runs.iter().map(|c| c.values.as_slice()).collect();
    assert_eq!(columns, [&[5.0, 0.0][..], &[6.0, 20.0][..]]);
    assert_eq!(store.stacked(of, "cpu/", 1).runs.len(), 1);
}

#[test]
fn the_tree_is_package_file_function_with_the_last_value_and_flag() {
    let tree = bench_store().tree("benchmark", "mac");
    let package = &tree.children[0];
    assert_eq!(package.name, "ndt-core");
    let leaf = &package.children[0].children[0];
    assert_eq!(
        (leaf.name.as_str(), leaf.last, leaf.flag),
        ("ndt match", Some(130.0), Some(Flag::Worse))
    );
}

#[test]
fn changed_lists_the_biggest_moves_first_and_new_and_gone_names() {
    let a = record(
        "a",
        "t1",
        "profile",
        "s",
        &[
            ("cpu/ego", 10.0, Better::Lower),
            ("cpu/ndt", 20.0, Better::Lower),
            ("cpu/old", 1.0, Better::Lower),
        ],
    );
    let b = record(
        "b",
        "t2",
        "profile",
        "s",
        &[
            ("cpu/ego", 11.0, Better::Lower),
            ("cpu/ndt", 40.0, Better::Lower),
            ("cpu/new", 3.0, Better::Lower),
        ],
    );
    let changes = changed(&a, &b);
    let names: Vec<&str> = changes.moves.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, ["cpu/ndt", "cpu/ego"]);
    assert_eq!(changes.moves[0].share, Some(1.0));
    assert_eq!(
        (changes.new, changes.gone),
        (vec!["cpu/new".to_owned()], vec!["cpu/old".to_owned()])
    );
    assert_eq!(
        (changes.from_commit.as_str(), changes.to_commit.as_str()),
        ("ca", "cb")
    );
}

/// A folder of its own under the target folder, emptied first.
fn folder(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("results-core-{}-{name}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("a temp folder");
    dir
}

/// A line as tools/results.py writes it.
const LINE: &str = r#"{"tool":"perception","test":"perception","time":"2026-12-21T17:18:11-05:00","commit":"117eb7255","dirty":false,"machine":"bens-macbook-pro","load":1.4,"wall_s":null,"passed":null,"numbers":[{"name":"person/named","value":86.0,"unit":"%","better":"higher"}],"files":["perception.md"],"note":"","id":"20261221T171811-perception-perception-bens-macbook-pro","v":1}"#;

#[test]
fn every_jsonl_file_is_read_and_bad_lines_skipped() {
    let dir = folder("read");
    fs::write(
        dir.join("mac.jsonl"),
        format!("{LINE}\nnot json\n{{\"v\":2}}\n"),
    )
    .expect("write");
    fs::write(dir.join("notes.txt"), "not a store").expect("write");
    let store = Store::read_dir(&dir).expect("read");
    assert_eq!(store.records().len(), 1);
    assert_eq!(store.skipped, 2);
    let r = store
        .get("20261221T171811-perception-perception-bens-macbook-pro")
        .expect("there");
    assert_eq!(
        (r.value("person/named"), r.load, r.passed),
        (Some(86.0), Some(1.4), None)
    );
    assert_eq!(r.numbers[0].better, Better::Higher);
}

#[test]
fn no_folder_is_an_empty_store() {
    let store = Store::read_dir(Path::new("/no/such/results/folder")).expect("empty");
    assert!(store.records().is_empty());
}

#[test]
fn cached_reads_again_only_when_a_file_grew() {
    let dir = folder("cached");
    let file = dir.join("mac.jsonl");
    fs::write(&file, format!("{LINE}\n")).expect("write");
    let mut cached = Cached::new(&dir);
    assert_eq!(cached.get().expect("read").records().len(), 1);
    let second = LINE.replace("20261221T171811", "20261222T090000");
    fs::write(&file, format!("{LINE}\n{second}\n")).expect("write");
    assert_eq!(cached.get().expect("read").records().len(), 2);
}
