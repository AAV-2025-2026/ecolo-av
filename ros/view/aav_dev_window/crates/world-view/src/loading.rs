//! The campus's first load in the browser (feature `web`): which shapes come first, and how
//! far the load has got, for the page's loading screen (`aav_web_views`' `index.html`).
//! No Bevy: the views only read it.
//!
//! The order (Ben, 5 Dec: "never a black canvas"; the ground and the roads first):
//!
//! | Rank | Group | Shapes (by their name in `campus.sdf`) |
//! |---|---|---|
//! | 0 | the roads | the ground plane, roads, kerbs, paths, lots, paint, edges |
//! | 1 | the water | water, its banks |
//! | 2 | the buildings | walls (brick, stone, concrete, precast, metal, glass, fabric) and roofs |
//! | 3 | the lawns | grass, green (the biggest meshes) |
//! | 4 | the fences | fences, rails |
//! | 5 | the trees | bark, leaves |
//!
//! Each shape's files are asked for in that order, its mesh beside its picture, so the
//! browser (six requests at once a host) brings them about in that order, and each shape is
//! drawn as soon as its own files are in, not in the world file's order.
//!
//! The sizes come from `aav_web`'s `/views/assets/sizes.json` ([`SIZES_FILE`]): each file's
//! bytes on the wire (its `.gz` when `tools/views_assets.py` made one). Without it the
//! count is in files, with the bytes so far.

use std::collections::BTreeMap;

use serde::Deserialize;

/// `aav_web`'s list of the campus files' sizes on the wire.
pub const SIZES_FILE: &str = "sizes.json";

/// A part of the campus, in the order it loads.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Group {
    Roads,
    Water,
    Buildings,
    Lawns,
    Fences,
    Trees,
}

impl Group {
    /// The group a shape belongs to, by its name in `campus.sdf`.
    #[must_use]
    pub fn of(name: &str) -> Self {
        let has = |words: &[&str]| words.iter().any(|w| name.contains(w));
        if has(&["bark", "leaves", "tree"]) {
            Self::Trees
        } else if has(&["fence", "rail"]) {
            Self::Fences
        } else if has(&["grass", "green", "lawn"]) {
            Self::Lawns
        } else if has(&["water", "bank", "river", "canal"]) {
            Self::Water
        } else if has(&[
            "ground", "road", "kerb", "curb", "path", "lot", "paint", "edge",
        ]) {
            Self::Roads
        } else {
            // Walls and roofs: every other shape of the campus is a building's.
            Self::Buildings
        }
    }

    /// For people: "the roads".
    #[must_use]
    pub fn words(self) -> &'static str {
        match self {
            Self::Roads => "the roads",
            Self::Water => "the water",
            Self::Buildings => "the buildings",
            Self::Lawns => "the lawns",
            Self::Fences => "the fences",
            Self::Trees => "the trees",
        }
    }
}

/// The shapes' indices in the order they load: by [`Group`], then as the world file has them.
#[must_use]
pub fn load_order<'a>(names: impl IntoIterator<Item = &'a str>) -> Vec<usize> {
    let mut order: Vec<(Group, usize)> = names
        .into_iter()
        .enumerate()
        .map(|(i, name)| (Group::of(name), i))
        .collect();
    order.sort();
    order.into_iter().map(|(_, i)| i).collect()
}

#[derive(Deserialize)]
struct SizesFile {
    files: BTreeMap<String, u64>,
}

/// Each file's size on the wire, from [`SIZES_FILE`] (JSON, read as YAML: the same reader as
/// the other files).
///
/// # Errors
///
/// Why, in words, when the text is not the sizes file.
pub fn read_sizes(text: &str) -> Result<BTreeMap<String, u64>, String> {
    serde_saphyr::from_str::<SizesFile>(text)
        .map(|s| s.files)
        .map_err(|e| e.to_string())
}

/// How far the campus has loaded: what the loading screen shows.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Progress {
    /// The campus's files come (or that won't), and all of them.
    pub files: (usize, usize),
    /// Their bytes on the wire so far, and all of them when the sizes are known.
    pub bytes: (u64, Option<u64>),
    /// The shapes drawn (or left out), and all of them.
    pub shapes: (usize, usize),
    /// What is loading now and what comes after it.
    pub now: Option<Group>,
    pub next: Option<Group>,
    /// The ground and the roads are drawn: the view is worth showing.
    pub ground: bool,
    /// Every shape drawn, the lawn and the lights too.
    pub done: bool,
    /// The campus world (`campus.sdf`) isn't served: nothing to load.
    pub no_campus: Option<String>,
    /// The sun is down over Carleton (the views' clock, or `#sun=`): the world is dark.
    pub night: bool,
}

impl Progress {
    /// The groups still to draw, in order: `now` and `next` from them.
    pub fn set_groups(&mut self, waiting: impl IntoIterator<Item = Group>) {
        let mut left: Vec<Group> = waiting.into_iter().collect();
        left.sort();
        left.dedup();
        self.now = left.first().copied();
        self.next = left.get(1).copied();
    }

    /// As JSON for the page's `aavProgress` (no serde_json in the browser build: a few fields).
    #[must_use]
    pub fn to_json(&self) -> String {
        let group =
            |g: Option<Group>| g.map_or("null".to_owned(), |g| format!("\"{}\"", g.words()));
        let total = self.bytes.1.map_or("null".to_owned(), |t| t.to_string());
        let no_campus = self.no_campus.as_ref().map_or("null".to_owned(), |why| {
            format!("\"{}\"", why.replace(['"', '\\'], "'"))
        });
        format!(
            "{{\"files\":[{},{}],\"bytes\":[{},{total}],\"shapes\":[{},{}],\"now\":{},\
             \"next\":{},\"ground\":{},\"done\":{},\"night\":{},\"no_campus\":{no_campus}}}",
            self.files.0,
            self.files.1,
            self.bytes.0,
            self.shapes.0,
            self.shapes.1,
            group(self.now),
            group(self.next),
            self.ground,
            self.done,
            self.night,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_roads_come_first_and_the_trees_last() {
        let names = [
            "ground_plane",
            "grass",
            "green",
            "water",
            "road",
            "brick",
            "roof",
            "fence",
            "bark",
            "leaves",
            "kerb",
        ];
        let order: Vec<&str> = load_order(names).into_iter().map(|i| names[i]).collect();
        assert_eq!(
            order,
            [
                "ground_plane",
                "road",
                "kerb",
                "water",
                "brick",
                "roof",
                "grass",
                "green",
                "fence",
                "bark",
                "leaves"
            ]
        );
        assert_eq!(Group::of("brick_punched"), Group::Buildings);
        assert_eq!(Group::of("roof_metal"), Group::Buildings);
        assert_eq!(Group::of("rail"), Group::Fences);
        assert_eq!(Group::of("bank"), Group::Water);
    }

    #[test]
    fn the_sizes_read_and_a_bad_list_says_why() {
        let sizes =
            read_sizes(r#"{"version": 1, "files": {"meshes/road.obj": 690123}}"#).expect("reads");
        assert_eq!(sizes["meshes/road.obj"], 690_123);
        assert!(read_sizes("not a list").is_err());
    }

    #[test]
    fn the_progress_says_what_now_and_what_next() {
        let mut p = Progress {
            files: (3, 10),
            bytes: (1_000, Some(25_000_000)),
            shapes: (2, 30),
            ..Progress::default()
        };
        p.set_groups([
            Group::Trees,
            Group::Buildings,
            Group::Buildings,
            Group::Lawns,
        ]);
        assert_eq!(
            (p.now, p.next),
            (Some(Group::Buildings), Some(Group::Lawns))
        );
        let json = p.to_json();
        assert!(json.contains("\"files\":[3,10]"), "{json}");
        assert!(json.contains("\"bytes\":[1000,25000000]"), "{json}");
        assert!(json.contains("\"now\":\"the buildings\""), "{json}");
        assert!(json.contains("\"no_campus\":null"), "{json}");
        p.bytes.1 = None;
        p.no_campus = Some("404 \"Not Found\"".into());
        let json = p.to_json();
        assert!(json.contains("\"bytes\":[1000,null]"), "{json}");
        assert!(json.contains("\"no_campus\":\"404 'Not Found'\""), "{json}");
    }
}
