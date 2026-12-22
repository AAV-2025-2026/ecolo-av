//! watch-core's numbers, the trace's file and the merge's arrows.

use std::time::{Duration, Instant};

use serde_json::Value;
use watch_core::trace::{merge, parse, TraceWriter};
use watch_core::{CallbackStats, Level, Take, TopicStats, Watcher};

const MS: Duration = Duration::from_millis(1);

#[test]
fn topic_rate_gap_and_age() {
    let t0 = Instant::now();
    let mut s = TopicStats::default();
    for (i, gap) in [0u64, 100, 100, 300, 100]
        .iter()
        .scan(0, |at, g| {
            *at += g;
            Some(*at)
        })
        .enumerate()
    {
        let age = Some(MS * u32::try_from(i + 1).unwrap());
        s.took(
            t0 + MS * u32::try_from(gap).unwrap(),
            &Take {
                age,
                publisher: 1,
                seq: i as u64 + 1,
            },
        );
    }
    let r = s.window(Duration::from_secs(1));
    assert_eq!(r.count, 5);
    assert!((r.hz - 5.0).abs() < 1e-9);
    assert_eq!(r.gap_max, Some(MS * 300));
    assert_eq!(r.age_mean, Some(MS * 3));
    assert_eq!(r.age_max, Some(MS * 5));
    assert_eq!(r.lost, 0);
    // A new window starts empty, but the gap spans the edge.
    s.took(t0 + MS * 700, &Take::default());
    let r = s.window(Duration::from_secs(1));
    assert_eq!((r.count, r.gap_max, r.age_mean), (1, Some(MS * 100), None));
}

#[test]
fn lost_counts_skipped_sequence_numbers_per_publisher() {
    let now = Instant::now();
    let mut s = TopicStats::default();
    for (publisher, seq) in [(1, 1), (2, 10), (1, 2), (1, 5), (2, 11), (2, 14)] {
        s.took(
            now,
            &Take {
                age: None,
                publisher,
                seq,
            },
        );
    }
    assert_eq!(s.window(Duration::from_secs(1)).lost, 2 + 2);
    // Kept across windows; a publisher that restarts (goes back) loses nothing.
    s.took(
        now,
        &Take {
            age: None,
            publisher: 1,
            seq: 7,
        },
    );
    s.took(
        now,
        &Take {
            age: None,
            publisher: 2,
            seq: 1,
        },
    );
    assert_eq!(s.window(Duration::from_secs(1)).lost, 1);
    // seq 0: the RMW doesn't say; never a loss.
    s.took(
        now,
        &Take {
            age: None,
            publisher: 3,
            seq: 0,
        },
    );
    assert_eq!(s.window(Duration::from_secs(1)).lost, 0);
}

#[test]
fn callback_runs_and_overruns() {
    let mut c = CallbackStats::default();
    for run in [2, 4, 12] {
        c.ran(MS * run, Some(MS * 10));
    }
    let r = c.window();
    assert_eq!(
        (r.count, r.run_mean, r.run_max, r.overruns),
        (3, Some(MS * 6), Some(MS * 12), 1)
    );
    assert_eq!(c.window().count, 0);
}

#[test]
fn watcher_reports_every_part_and_warns() {
    let t0 = Instant::now();
    let mut w = Watcher::new(t0);
    w.took(
        "vehicle/odom",
        t0,
        &Take {
            age: Some(MS),
            publisher: 1,
            seq: 1,
        },
    );
    w.took(
        "vehicle/odom",
        t0 + MS * 20,
        &Take {
            age: Some(MS),
            publisher: 1,
            seq: 3,
        },
    );
    w.ran("tick", MS * 50, Some(MS * 20));
    w.sent("system/algorithms");
    let r = w.report(t0 + Duration::from_secs(1));
    let names: Vec<&str> = r.items.iter().map(|i| i.name.as_str()).collect();
    assert_eq!(
        &names[..3],
        [
            "topic vehicle/odom",
            "callback tick",
            "sent system/algorithms"
        ]
    );
    assert_eq!(r.items[0].level, Level::Warn); // one lost
    assert_eq!(r.items[1].level, Level::Warn); // overran
    assert_eq!(r.level(), Level::Warn);
    let hz = r.items[0].values.iter().find(|(k, _)| k == "hz").unwrap();
    assert_eq!(hz.1, "2.00");
    // The next window is quiet.
    let r = w.report(t0 + Duration::from_secs(2));
    assert_eq!(r.level(), Level::Ok);
}

#[test]
fn trace_file_opens_unclosed_and_merge_draws_arrows() {
    let mut a = TraceWriter::new(Vec::new(), 10, "run_info").unwrap();
    a.timer("tick", 1, 1000.0, 50.0).unwrap();
    a.publish("/system/algorithms", 1, 1040.0).unwrap();
    a.publish("system/algorithms", 1, 9000.0).unwrap();
    let mut b = TraceWriter::new(Vec::new(), 20, "watcher").unwrap();
    // Taken 300 µs later; DDS stamped it 5 µs after our publish event.
    b.take("system/algorithms", 1, 1340.0, 20.0, Some(1045.0))
        .unwrap();
    // A take whose publisher wasn't traced.
    b.take("system/other", 1, 2000.0, 5.0, Some(1990.0))
        .unwrap();
    let a = parse(std::str::from_utf8(a.out_ref()).unwrap()).unwrap();
    let b = parse(std::str::from_utf8(b.out_ref()).unwrap()).unwrap();
    assert_eq!(a.len(), 4); // the name, the timer, two publishes
    let (merged, found) = merge(vec![a, b], 2000.0);
    assert_eq!((found.linked, found.unlinked), (1, 1));
    let events = merged["traceEvents"].as_array().unwrap();
    let flow: Vec<&Value> = events.iter().filter(|e| e["cat"] == "flow").collect();
    assert_eq!(flow.len(), 2);
    assert_eq!(
        (
            flow[0]["ph"].as_str(),
            flow[0]["pid"].as_u64(),
            flow[0]["ts"].as_f64()
        ),
        (Some("s"), Some(10), Some(1040.0))
    );
    assert_eq!(
        (
            flow[1]["ph"].as_str(),
            flow[1]["pid"].as_u64(),
            flow[1]["ts"].as_f64()
        ),
        (Some("f"), Some(20), Some(1340.0))
    );
    assert_eq!(flow[0]["id"], flow[1]["id"]);
}

#[test]
fn parse_takes_closed_arrays_and_objects() {
    assert_eq!(parse("[{\"a\":1}]").unwrap().len(), 1);
    assert_eq!(parse("[\n{\"a\":1},\n").unwrap().len(), 1);
    assert_eq!(
        parse("{\"traceEvents\":[{\"a\":1},{\"b\":2}]}")
            .unwrap()
            .len(),
        2
    );
    assert!(parse("not json").is_err());
}

/// The design's budget: a watched callback's bookkeeping under 2 µs (release builds).
#[test]
fn cost_of_watching_one_callback() {
    let mut w = Watcher::new(Instant::now());
    let n: u32 = 200_000;
    let start = Instant::now();
    for i in 0..n {
        let t = Instant::now();
        w.took(
            "vehicle/odom",
            t,
            &Take {
                age: Some(MS),
                publisher: 1,
                seq: u64::from(i) + 1,
            },
        );
        w.ran("vehicle/odom", t.elapsed(), None);
    }
    let each = start.elapsed() / n;
    eprintln!("watching one callback: {each:?}");
    if !cfg!(debug_assertions) {
        assert!(
            each < Duration::from_micros(2),
            "{each:?} per callback, budget 2 µs"
        );
    }
}
