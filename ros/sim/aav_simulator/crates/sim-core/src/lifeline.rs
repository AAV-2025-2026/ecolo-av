//! Ending with whoever started us: a simulator that outlives its launch holds its ROS
//! domain (its clock and its topics) until someone finds it and kills it by hand.
//!
//! | Case | What ends the process |
//! |---|---|
//! | SIGINT, SIGTERM, SIGHUP | the node's own handler asks for a clean stop; [`exit_after`] makes sure it ends |
//! | the parent dies (launch killed with SIGKILL) | [`watch_parent`] sees it and asks for the same stop |
//! | the clean stop hangs | [`exit_after`]: `_exit` after a grace, skipping every destructor |
//!
//! The parent is watched by polling: macOS has no `PR_SET_PDEATHSIG`, and Linux's fires
//! when the parent *thread* ends, not the process. An orphan is handed to another process
//! (init, launchd or a subreaper), so its parent's id changes: that is the sign.

use std::time::Duration;
#[cfg(unix)]
use std::{io, thread};

/// How often [`watch_parent`] looks.
pub const POLL: Duration = Duration::from_millis(250);

/// How long a clean stop may take before [`exit_after`] ends the process.
pub const GRACE: Duration = Duration::from_millis(1500);

/// Whether a process started under `first` and now under `now` has lost its parent.
///
/// Started under pid 1 (init or launchd itself), there is no parent to lose.
#[must_use]
pub fn orphaned(first: u32, now: u32) -> bool {
    first != 1 && now != first
}

/// The parent this process started under, read on the first call and kept.
///
/// Call it first thing in `main`: [`watch_parent`] compares against it, so a parent that
/// dies while the process is still starting (before the watch begins) is not missed. Read
/// only when the watch starts, an orphan would see pid 1 as its "first" parent and never
/// stop (seen 5 Dec: a test killed the parent right after the world was read).
#[cfg(unix)]
pub fn first_parent() -> u32 {
    static FIRST: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *FIRST.get_or_init(std::os::unix::process::parent_id)
}

/// Call `on_orphaned` once, from a thread of its own, if this process's parent dies.
///
/// Compares against [`first_parent`]: call that at the start of `main`.
///
/// # Errors
///
/// The thread could not be started.
#[cfg(unix)]
pub fn watch_parent(on_orphaned: impl FnOnce() + Send + 'static) -> io::Result<()> {
    let first = first_parent();
    thread::Builder::new()
        .name("parent watch".into())
        .spawn(move || {
            while !orphaned(first, std::os::unix::process::parent_id()) {
                thread::sleep(POLL);
            }
            on_orphaned();
        })
        .map(drop)
}

/// End the process with `code` after `grace`, whatever it is doing then.
///
/// For after a stop is asked: if the clean way out hangs (a thread that never returns, a
/// destructor waiting on a lock), the process still ends, and its ROS domain is free.
/// `_exit` runs no destructors and no `atexit` handlers, which is what may hang.
///
/// # Errors
///
/// The thread could not be started.
#[cfg(unix)]
pub fn exit_after(grace: Duration, code: i32) -> io::Result<()> {
    thread::Builder::new()
        .name("exit after".into())
        .spawn(move || {
            thread::sleep(grace);
            eprintln!(
                "still running {:.1} s after the stop: exiting now",
                grace.as_secs_f64()
            );
            // SAFETY: _exit is async-signal-safe and only ends the process; nothing after
            // it runs, so no Rust invariant can be observed broken.
            unsafe { libc::_exit(code) }
        })
        .map(drop)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_parent_means_the_old_one_died() {
        assert!(!orphaned(4242, 4242));
        assert!(orphaned(4242, 1));
        // A subreaper (Linux, systemd --user) adopts it instead of init.
        assert!(orphaned(4242, 777));
    }

    #[test]
    fn started_by_init_there_is_no_parent_to_lose() {
        assert!(!orphaned(1, 1));
    }

    /// In a child run of this test binary: a process whose way out hangs forever.
    const HANG: &str = "AAV_LIFELINE_HANG";

    #[test]
    #[cfg(unix)]
    fn a_stop_that_hangs_still_ends_the_process() {
        if std::env::var_os(HANG).is_some() {
            exit_after(Duration::from_millis(100), 7).expect("the timer");
            loop {
                thread::sleep(Duration::from_secs(1));
            }
        }
        let start = std::time::Instant::now();
        let status = std::process::Command::new(std::env::current_exe().expect("this test"))
            .args([
                "--exact",
                "lifeline::tests::a_stop_that_hangs_still_ends_the_process",
            ])
            .env(HANG, "1")
            .stdout(std::process::Stdio::null())
            .stderr(std::process::Stdio::null())
            .status()
            .expect("the child runs");
        assert_eq!(status.code(), Some(7));
        assert!(start.elapsed() < Duration::from_secs(5));
    }
}
