//! `GET /api/about`: where this page runs and what it was started with, for the top bar
//! and the Views tab (Ben, 20 Dec). No ROS.
//!
//! | Field | What |
//! |---|---|
//! | `host` | this computer's name (`bens-macbook`, `aav-orin`) |
//! | `os` | `macos`, `linux`... |
//! | `views` | started with `--views` (the Views tab has its windows) |
//! | `showcase` | the showcase's caption, while `pixi run showcase` runs this page's car: the file `AAV_SHOWCASE` names, its first line; else null |
//!
//! The page says "Ravensim on this Mac" or "the Orin" from these and the source, and a
//! planned restart between the showcase's scenes is a calm note, not the red alarm.

use std::path::{Path, PathBuf};

use serde::Serialize;

/// The environment variable `tools/showcase.py` sets: its caption file.
pub const SHOWCASE_ENV: &str = "AAV_SHOWCASE";

/// The longest caption passed on.
const CAPTION_MAX: usize = 200;

/// What `/api/about` answers.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct About {
    /// This computer's name.
    pub host: String,
    /// Its system (Rust's `std::env::consts::OS`).
    pub os: &'static str,
    /// The Views tab's windows are served (`--views`).
    pub views: bool,
    /// The showcase's caption now, while one runs.
    pub showcase: Option<String>,
}

/// Where to read the showcase's caption: the file `AAV_SHOWCASE` names, if set.
#[derive(Debug, Clone, Default)]
pub struct Showcase(Option<PathBuf>);

impl Showcase {
    /// From the environment (`AAV_SHOWCASE`).
    #[must_use]
    pub fn from_env() -> Self {
        Self(
            std::env::var_os(SHOWCASE_ENV)
                .filter(|v| !v.is_empty())
                .map(PathBuf::from),
        )
    }

    /// The caption now: the file's first line, trimmed and cut short; None without one.
    #[must_use]
    pub fn caption(&self) -> Option<String> {
        self.0.as_deref().and_then(read_caption)
    }
}

/// A caption file's first line, at most [`CAPTION_MAX`] characters; None if empty or gone.
fn read_caption(path: &Path) -> Option<String> {
    let text = std::fs::read_to_string(path).ok()?;
    let line = text.lines().next()?.trim();
    (!line.is_empty()).then(|| line.chars().take(CAPTION_MAX).collect())
}

impl About {
    /// This computer, with `views` and the showcase's caption now.
    #[must_use]
    pub fn here(views: bool, showcase: &Showcase) -> Self {
        Self {
            host: gethostname::gethostname()
                .to_string_lossy()
                .trim_end_matches(".local")
                .to_owned(),
            os: std::env::consts::OS,
            views,
            showcase: showcase.caption(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_caption_is_the_files_first_line() {
        let dir = std::env::temp_dir().join(format!("aav-about-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a folder");
        let file = dir.join("caption");
        let showcase = Showcase(Some(file.clone()));
        assert_eq!(showcase.caption(), None, "no file yet");
        std::fs::write(&file, "  Scene 2 of 9: a box in the lane \nmore\n").expect("written");
        assert_eq!(
            showcase.caption().as_deref(),
            Some("Scene 2 of 9: a box in the lane")
        );
        std::fs::write(&file, "x".repeat(500)).expect("written");
        assert_eq!(showcase.caption().map(|c| c.len()), Some(CAPTION_MAX));
        std::fs::write(&file, "\n").expect("written");
        assert_eq!(showcase.caption(), None);
        assert_eq!(Showcase::default().caption(), None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn about_names_this_computer() {
        let a = About::here(true, &Showcase::default());
        assert!(!a.host.is_empty() && !a.host.ends_with(".local"));
        assert_eq!(
            (a.os, a.views, a.showcase),
            (std::env::consts::OS, true, None)
        );
    }
}
