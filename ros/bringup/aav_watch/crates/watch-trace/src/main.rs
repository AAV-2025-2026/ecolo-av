//! watch-trace: join the trace files of a run into one timeline for Perfetto.
//!
//!     watch-trace merge <folder or files...> [--window-us 2000] > run.json
//!
//! Each node started with `trace:=true` writes `<node>-<pid>.json` into its trace folder
//! (docs/designs/2026-12-21_watching-ros.md). This reads them all, adds an arrow from each
//! publish to the take it became, and prints one Chrome trace. Open it in
//! ui.perfetto.dev (the file stays on this computer). How many takes were joined goes to
//! stderr.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

fn files(args: &[String]) -> Result<Vec<PathBuf>, String> {
    let mut out = Vec::new();
    for a in args {
        let p = Path::new(a);
        if p.is_dir() {
            let mut found: Vec<PathBuf> = std::fs::read_dir(p)
                .map_err(|e| format!("{a}: {e}"))?
                .filter_map(|e| e.ok().map(|e| e.path()))
                .filter(|p| p.extension().is_some_and(|x| x == "json"))
                .collect();
            found.sort();
            out.extend(found);
        } else {
            out.push(p.to_path_buf());
        }
    }
    Ok(out)
}

fn run(args: &[String]) -> Result<(), String> {
    let Some((cmd, rest)) = args.split_first() else {
        return Err("usage: watch-trace merge <folder or files...> [--window-us N]".into());
    };
    if cmd != "merge" {
        return Err(format!("{cmd}: the only command is merge"));
    }
    let mut window = 2000.0;
    let mut paths = Vec::new();
    let mut it = rest.iter();
    while let Some(a) = it.next() {
        if a == "--window-us" {
            window = it
                .next()
                .and_then(|v| v.parse().ok())
                .ok_or("--window-us needs a number")?;
        } else {
            paths.push(a.clone());
        }
    }
    let mut traces = Vec::new();
    for f in files(&paths)? {
        let text = std::fs::read_to_string(&f).map_err(|e| format!("{}: {e}", f.display()))?;
        traces.push(watch_core::trace::parse(&text).map_err(|e| format!("{}: {e}", f.display()))?);
    }
    if traces.is_empty() {
        return Err("no trace files".into());
    }
    let (merged, found) = watch_core::trace::merge(traces, window);
    println!("{merged}");
    eprintln!(
        "watch-trace: {} takes joined to their publish, {} not (their publisher not traced)",
        found.linked, found.unlinked
    );
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("watch-trace: {e}");
            ExitCode::from(2)
        }
    }
}
