//! The output mux's latch kept in a file (the audit's 1.15, 24 Dec): a STOP latched before
//! a restart is still latched after it, until a person clears it. No ROS, no files: the
//! node reads and writes; this says what the file holds.
//!
//! The file holds one reason a line. No file, or an empty one: nothing latched.

/// The words put before each reason read back after a restart.
pub const BEFORE_RESTART: &str = "latched before a restart: ";

/// The file's text for these reasons; `None` when nothing is latched (remove the file).
#[must_use]
pub fn saved(latched: &[String]) -> Option<String> {
    (!latched.is_empty()).then(|| {
        latched
            .iter()
            .map(|reason| format!("{}\n", reason.replace('\n', " ")))
            .collect()
    })
}

/// The reasons a file's text holds, each marked as from before a restart (once, however
/// many restarts it has seen).
#[must_use]
pub fn restored(text: &str) -> Vec<String> {
    text.lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .map(|line| {
            if line.starts_with(BEFORE_RESTART) {
                line.to_string()
            } else {
                format!("{BEFORE_RESTART}{line}")
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nothing_latched_is_no_file() {
        assert_eq!(saved(&[]), None);
        assert!(restored("").is_empty());
        assert!(restored("\n  \n").is_empty());
    }

    #[test]
    fn a_latch_comes_back_marked_once() {
        let reasons = vec!["NOT REAL: /sensors/gps/fix is SIM".to_string()];
        let text = saved(&reasons).unwrap_or_default();
        let back = restored(&text);
        assert_eq!(
            back,
            vec!["latched before a restart: NOT REAL: /sensors/gps/fix is SIM".to_string()]
        );
        // A second restart: still marked once.
        let again = restored(&saved(&back).unwrap_or_default());
        assert_eq!(again, back);
    }

    #[test]
    fn a_reason_stays_one_line() {
        let text = saved(&["two\nlines".to_string(), "b".to_string()]).unwrap_or_default();
        assert_eq!(text, "two lines\nb\n");
        assert_eq!(restored(&text).len(), 2);
    }
}
