//! A window's report, in words and numbers: what `/system/<node>/health` carries.

/// How a part of the node is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// Nothing to say.
    Ok,
    /// A callback overran, or a message was lost, in this window.
    Warn,
}

/// One part of the node: a topic, a callback or the process.
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    /// `topic <name>`, `callback <name>`, `sent <name>` or `process`.
    pub name: String,
    /// The worst thing in this window.
    pub level: Level,
    /// One short line.
    pub message: String,
    /// The numbers, each as a key and its value in words.
    pub values: Vec<(String, String)>,
}

/// A whole window.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    /// Every part, topics first, then callbacks, what was sent, the process.
    pub items: Vec<Item>,
}

impl Report {
    /// The worst level in the report.
    #[must_use]
    pub fn level(&self) -> Level {
        self.items
            .iter()
            .map(|i| i.level)
            .max()
            .unwrap_or(Level::Ok)
    }
}
