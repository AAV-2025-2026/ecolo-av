//! The process itself: CPU and memory, on macOS and Linux.

use std::time::{Duration, Instant};

/// A window's numbers for the process.
#[derive(Clone, Debug, PartialEq)]
pub struct ProcessReport {
    /// CPU used in the window, as a share of one core (100 = one core whole).
    pub cpu_pct: f64,
    /// Memory now (Linux: resident; macOS: the peak, all `getrusage` gives).
    pub rss_mb: f64,
}

/// Samples the process's CPU time between windows.
#[derive(Debug)]
pub struct ProcessStats {
    last: Option<(Instant, Duration)>,
}

impl Default for ProcessStats {
    fn default() -> Self {
        Self::new()
    }
}

impl ProcessStats {
    /// Starts counting from now.
    #[must_use]
    pub fn new() -> Self {
        Self {
            last: cpu_time().map(|cpu| (Instant::now(), cpu)),
        }
    }

    /// The share of a core used since the last window, and memory now; `None` if the
    /// system wouldn't say.
    pub fn window(&mut self, now: Instant) -> Option<ProcessReport> {
        let cpu = cpu_time()?;
        let (then, cpu_then) = self.last.replace((now, cpu))?;
        let wall = now.saturating_duration_since(then).as_secs_f64();
        let used = cpu.saturating_sub(cpu_then).as_secs_f64();
        Some(ProcessReport {
            cpu_pct: if wall > 0.0 { 100.0 * used / wall } else { 0.0 },
            rss_mb: rss_bytes().unwrap_or(0) as f64 / 1e6,
        })
    }
}

fn usage() -> Option<libc::rusage> {
    // SAFETY: getrusage fills the struct it is given; all zeros is a valid rusage.
    let mut u: libc::rusage = unsafe { std::mem::zeroed() };
    // SAFETY: a valid pointer to a rusage, RUSAGE_SELF.
    (unsafe { libc::getrusage(libc::RUSAGE_SELF, &mut u) } == 0).then_some(u)
}

fn timeval(t: libc::timeval) -> Duration {
    Duration::from_secs(u64::try_from(t.tv_sec).unwrap_or(0))
        + Duration::from_micros(u64::try_from(t.tv_usec).unwrap_or(0))
}

/// User plus system CPU time used by the whole process.
fn cpu_time() -> Option<Duration> {
    usage().map(|u| timeval(u.ru_utime) + timeval(u.ru_stime))
}

#[cfg(target_os = "linux")]
fn rss_bytes() -> Option<u64> {
    let statm = std::fs::read_to_string("/proc/self/statm").ok()?;
    let pages: u64 = statm.split_whitespace().nth(1)?.parse().ok()?;
    // SAFETY: sysconf has no preconditions.
    let page = u64::try_from(unsafe { libc::sysconf(libc::_SC_PAGESIZE) }).ok()?;
    Some(pages * page)
}

#[cfg(not(target_os = "linux"))]
fn rss_bytes() -> Option<u64> {
    // macOS gives ru_maxrss in bytes (Linux in KiB): the peak, not now.
    usage().and_then(|u| u64::try_from(u.ru_maxrss).ok())
}
