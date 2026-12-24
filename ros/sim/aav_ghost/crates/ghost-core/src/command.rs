//! The `ghost` command's words: which `ghost_obstacle` parameters a command line sets.
//! No ROS here; the `ghost` binary (ghost-node) sends them, all at once, through
//! `set_parameters_atomically`.
//!
//! ```text
//! ghost ahead 10      -> ahead 10, enabled true
//! ghost at 20 -1.5    -> ahead -1, x 20, y -1.5, enabled true   (negative ahead: at x, y)
//! ghost size 0.3 1.2  -> width 0.3, height 1.2                  (on or off as it was)
//! ghost on | off      -> enabled true | false
//! ```

use std::fmt;

/// What `ghost` with no words, or wrong ones, prints.
pub const USAGE: &str = "\
ghost ahead <m>               a ghost <m> in front of the car's front bumper, where it is now
ghost at <x> <y>              a ghost at map x, y (m)
ghost size <width> <height>   m: a person 0.5 1.7 (the default), a post 0.3 1.2
ghost on                      the last ghost again (ahead: in front of the car now)
ghost off                     take it away";

/// One parameter's new value, as `ghost_obstacle` declares it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Value {
    /// `enabled`.
    Bool(bool),
    /// `ahead`, `x`, `y`, `width`, `height`: m.
    Number(f64),
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Value::Bool(b) => write!(f, "{b}"),
            Value::Number(n) => write!(f, "{n}"),
        }
    }
}

/// A parameter's name and its new value.
pub type Setting = (&'static str, Value);

/// The words weren't a ghost command; its `Display` is [`USAGE`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Usage;

impl fmt::Display for Usage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(USAGE)
    }
}

impl std::error::Error for Usage {}

/// The `ghost_obstacle` parameters a command line sets, in order.
///
/// A size alone leaves the ghost on or off as it was. `at` sets `ahead` to -1: a
/// negative `ahead` means "at x, y".
///
/// # Errors
///
/// [`Usage`] for anything that isn't one of the commands in [`USAGE`].
pub fn command<S: AsRef<str>>(words: &[S]) -> Result<Vec<Setting>, Usage> {
    let (verb, rest) = words.split_first().ok_or(Usage)?;
    let numbers = rest
        .iter()
        .map(|w| w.as_ref().trim().parse::<f64>())
        .collect::<Result<Vec<_>, _>>()
        .map_err(|_| Usage)?;
    let n = Value::Number;
    match (verb.as_ref(), numbers.as_slice()) {
        ("ahead", &[m]) if m >= 0.0 => Ok(vec![("ahead", n(m)), ("enabled", Value::Bool(true))]),
        ("at", &[x, y]) => Ok(vec![
            ("ahead", n(-1.0)),
            ("x", n(x)),
            ("y", n(y)),
            ("enabled", Value::Bool(true)),
        ]),
        ("size", &[w, h]) if w.min(h) > 0.0 => Ok(vec![("width", n(w)), ("height", n(h))]),
        ("on", []) => Ok(vec![("enabled", Value::Bool(true))]),
        ("off", []) => Ok(vec![("enabled", Value::Bool(false))]),
        _ => Err(Usage),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // aav_ghost_py's test_ghost.py cases (the Python command, removed 22 Dec).
    #[test]
    fn the_command_line() {
        let b = Value::Bool;
        let n = Value::Number;
        let cases: [(&[&str], Vec<Setting>); 5] = [
            (
                &["ahead", "10"],
                vec![("ahead", n(10.0)), ("enabled", b(true))],
            ),
            (
                &["at", "20", "-1.5"],
                vec![
                    ("ahead", n(-1.0)),
                    ("x", n(20.0)),
                    ("y", n(-1.5)),
                    ("enabled", b(true)),
                ],
            ),
            (
                &["size", "0.3", "1.2"],
                vec![("width", n(0.3)), ("height", n(1.2))],
            ),
            (&["off"], vec![("enabled", b(false))]),
            (&["on"], vec![("enabled", b(true))]),
        ];
        for (words, values) in cases {
            assert_eq!(command(words), Ok(values), "{words:?}");
        }
    }

    #[test]
    fn a_bad_command_line_gives_the_usage() {
        let cases: [&[&str]; 9] = [
            &[],
            &["ahead"],
            &["ahead", "-3"],
            &["ahead", "ten"],
            &["ahead", "NaN"],
            &["at", "1"],
            &["size", "0", "1"],
            &["off", "1"],
            &["boo"],
        ];
        for words in cases {
            let err = command(words).expect_err(&format!("{words:?}"));
            assert!(err.to_string().contains("ghost ahead"), "{words:?}");
        }
    }

    #[test]
    fn values_print_plainly() {
        assert_eq!(Value::Number(10.0).to_string(), "10");
        assert_eq!(Value::Number(-1.5).to_string(), "-1.5");
        assert_eq!(Value::Bool(true).to_string(), "true");
    }
}
