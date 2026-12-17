//! How fast is the detector here, how much CPU does it take, and which provider runs which
//! nodes?
//!
//!     cargo run --release -p detector-core --features ort,coreml,coreml-native \
//!         --example timing -- [RUNS] [cpu|coreml|native]
//!
//! For each runtime this build has (ONNX Runtime on the CPU; on Core ML's provider with
//! `coreml`; Core ML itself on the .mlpackage with `coreml-native`), or only the one named:
//! the time to load, then, after 5 warm-up runs, the median and 90th-percentile time per
//! picture over RUNS passes (default 30) of the 640 x 360 test pictures: resize, model and
//! decode together; and this process's CPU over those runs (100 % = one core; the GPU's and
//! Neural Engine's work is not in it) and its peak memory (one runtime a run, for that to
//! be its own). Then one profiled run: ONNX Runtime's trace says which provider ran each
//! node. The models: $DETECTOR_ONNX, else models/rf-detr-nano.onnx; $DETECTOR_MLPACKAGE,
//! else the same name with .mlpackage.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use detector_core::{Detector, Picture, PixelOrder, Provider};

#[path = "../tests/common/mod.rs"]
mod common;

/// One way to run the model.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Way {
    Ort(Provider),
    Native,
}

impl Way {
    fn name(self) -> String {
        match self {
            Self::Ort(p) => format!("rust ort-{p}"),
            Self::Native => "rust coreml-native".into(),
        }
    }

    fn open(self) -> Result<Detector, Box<dyn std::error::Error>> {
        match self {
            Self::Ort(p) => Ok(Detector::open(common::model(), p)?),
            #[cfg(all(feature = "coreml-native", target_os = "macos"))]
            Self::Native => Ok(Detector::open_coreml(
                common::package(),
                detector_core::ComputeUnits::All,
            )?),
            #[cfg(not(all(feature = "coreml-native", target_os = "macos")))]
            Self::Native => Err("this build has no coreml-native".into()),
        }
    }
}

/// This process's CPU time so far (user and system), and its peak memory in MB.
fn usage() -> (Duration, f64) {
    // SAFETY: getrusage fills the struct it's given; zeroed is a valid start.
    let r = unsafe {
        let mut r: libc::rusage = std::mem::zeroed();
        libc::getrusage(libc::RUSAGE_SELF, &mut r);
        r
    };
    let t = |v: libc::timeval| {
        Duration::from_secs(v.tv_sec as u64) + Duration::from_micros(v.tv_usec as u64)
    };
    // macOS gives bytes, Linux kilobytes.
    let scale = if cfg!(target_os = "macos") {
        1.0
    } else {
        1024.0
    };
    (
        t(r.ru_utime) + t(r.ru_stime),
        r.ru_maxrss as f64 * scale / 1e6,
    )
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let runs: usize = std::env::args().nth(1).map_or(Ok(30), |s| s.parse())?;
    let only = std::env::args().nth(2);
    let pictures: Vec<_> = common::pictures()
        .into_iter()
        .filter(|(_, _, w, h)| (*w, *h) == (640, 360))
        .collect();
    let mut ways = vec![Way::Ort(Provider::Cpu)];
    if cfg!(all(feature = "coreml", target_os = "macos")) {
        ways.push(Way::Ort(Provider::CoreMl));
    }
    if cfg!(all(feature = "coreml-native", target_os = "macos")) {
        ways.push(Way::Native);
    }
    if let Some(only) = only.as_deref() {
        ways.retain(|w| match (only, w) {
            ("native", Way::Native) => true,
            (name, Way::Ort(p)) => p.name() == name,
            _ => false,
        });
        if ways.is_empty() {
            return Err(format!("{only}: cpu, coreml or native (if this build has it)").into());
        }
    }
    println!("| runtime | load (s) | ms per picture, median | 90th percentile | CPU % | peak MB |");
    println!("|---|---|---|---|---|---|");
    for &way in &ways {
        let start = Instant::now();
        let mut detector = way.open()?;
        let load = start.elapsed().as_secs_f64();
        let (name, rgb, w, h) = &pictures[0];
        let first = Picture::packed(rgb, *w, *h, PixelOrder::Rgb)?;
        for _ in 0..5 {
            detector.detect(&first, 0.5)?;
        }
        let mut times = Vec::with_capacity(runs * pictures.len());
        let (cpu_before, _) = usage();
        let wall = Instant::now();
        for _ in 0..runs {
            for (_, rgb, w, h) in &pictures {
                let picture = Picture::packed(rgb, *w, *h, PixelOrder::Rgb)?;
                let start = Instant::now();
                detector.detect(&picture, 0.5)?;
                times.push(start.elapsed().as_secs_f64() * 1000.0);
            }
        }
        let wall = wall.elapsed();
        let (cpu_after, peak) = usage();
        let cpu = 100.0 * (cpu_after - cpu_before).as_secs_f64() / wall.as_secs_f64();
        times.sort_by(f64::total_cmp);
        let at = |q: f64| times[((times.len() - 1) as f64 * q).round() as usize];
        println!(
            "| {} | {load:.1} | {:.1} | {:.1} | {cpu:.0} | {peak:.0} |",
            way.name(),
            at(0.5),
            at(0.9)
        );
        let found = detector.detect(&first, 0.5)?;
        for d in found {
            eprintln!("  {name}: {} {:.2} {:?}", d.class, d.score, d.corners);
        }
    }

    println!("\nWhich provider ran which nodes (one profiled run):\n");
    for &way in &ways {
        let Way::Ort(provider) = way else {
            println!("- coreml-native: Core ML's own split (no ONNX Runtime trace)");
            continue;
        };
        let prefix = std::env::temp_dir().join(format!("detector-core-{provider}"));
        let mut detector = Detector::open_with(common::model(), provider, Some(&prefix))?;
        let (_, rgb, w, h) = &pictures[0];
        detector.detect(&Picture::packed(rgb, *w, *h, PixelOrder::Rgb)?, 0.5)?;
        let file = detector.end_profiling()?;
        let counts = placements(&std::fs::read_to_string(&file)?)?;
        let line: Vec<String> = counts.iter().map(|(p, n)| format!("{p}: {n}")).collect();
        println!("- {provider}: {} ({file})", line.join(", "));
        for note in detector.notes() {
            println!("  - onnxruntime: {note}");
        }
    }
    Ok(())
}

/// Count the nodes each provider ran, from an ONNX Runtime profile (its JSON trace).
/// A provider that fuses a part of the graph (Core ML) counts that part as one node.
fn placements(trace: &str) -> Result<BTreeMap<String, usize>, serde_json::Error> {
    let events: Vec<serde_json::Value> = serde_json::from_str(trace)?;
    let mut nodes: BTreeMap<String, String> = BTreeMap::new();
    for e in &events {
        if e["cat"] == "Node" {
            if let (Some(name), Some(provider)) =
                (e["name"].as_str(), e["args"]["provider"].as_str())
            {
                let node = name.trim_end_matches("_kernel_time").to_owned();
                nodes.insert(node, provider.to_owned());
            }
        }
    }
    let mut counts = BTreeMap::new();
    for provider in nodes.into_values() {
        *counts.entry(provider).or_insert(0) += 1;
    }
    Ok(counts)
}
