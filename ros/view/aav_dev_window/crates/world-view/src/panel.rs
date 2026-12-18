//! Which window a views instance draws (the screens in the browser, step 5: Ben, 6 Dec,
//! "3 web assembly components"): the page runs one wasm file several times, each told its
//! job by `?panel=`, and each fetches only the files its own window draws. No Bevy, tested.
//!
//! | Panel | Draws | Streamed layers | Whole files |
//! |---|---|---|---|
//! | [`Panel::World`] | the campus, the cars, the plan, the sky, the things | `scene`; `cells` (never drawn: the things' test, as DEBUG's, 6 Dec) | `campus.sdf` and what it names, `lanes.yaml` (the paint) |
//! | [`Panel::Debug`] | the map's cells (blue cubes), the road, the lanes, what moves | `cells`, `lanes` | `lanes.yaml` (the paint, the lane centres) |
//! | [`Panel::Map`] | the campus map (`campus_map`), the cars | none; without a street map `coarse`, `objects`, `lanes` | `/api/streets`'s, `lanes.yaml`, `place.yaml` |
//! | [`Panel::All`] | the three on one canvas (today's) | every one the views draw | every one |

use std::{collections::BTreeSet, fmt};

use crate::stream::Layer;

/// One views instance's job.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Panel {
    /// The three views on one canvas, three viewports (before step 5; the default).
    #[default]
    All,
    /// The 3D world as it looks.
    World,
    /// The debug view: the map's cubes, the road's lines, what moves.
    Debug,
    /// The map from above.
    Map,
}

impl Panel {
    /// Every panel.
    pub const ALL: [Self; 4] = [Self::All, Self::World, Self::Debug, Self::Map];

    /// Its word in the address (`?panel=world`).
    #[must_use]
    pub fn word(self) -> &'static str {
        match self {
            Self::All => "all",
            Self::World => "world",
            Self::Debug => "debug",
            Self::Map => "map",
        }
    }

    /// The panel a word names; `None` for any other word.
    #[must_use]
    pub fn named(word: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.word() == word)
    }

    /// The panel a page's query (`?panel=debug&car=61`, with or without the `?`) asks
    /// for; [`Panel::All`] when it names none, or one this doesn't know.
    #[must_use]
    pub fn from_query(query: &str) -> Self {
        query
            .trim_start_matches('?')
            .split('&')
            .find_map(|pair| pair.strip_prefix("panel="))
            .and_then(Self::named)
            .unwrap_or_default()
    }

    /// Whether it draws the 3D world (the campus and its sky).
    #[must_use]
    pub fn draws_world(self) -> bool {
        matches!(self, Self::All | Self::World)
    }

    /// Whether it draws the debug view (the cubes, the road).
    #[must_use]
    pub fn draws_debug(self) -> bool {
        matches!(self, Self::All | Self::Debug)
    }

    /// Whether this panel, alone, attaches to a car of `kind` (`real` or `virtual`) by
    /// itself: the debug view to a virtual car (Ben, 15 Dec, couldn't find the folded
    /// ATTACH panel); a real car's attach costs its WiFi, so a person asks for it.
    #[must_use]
    pub fn attaches_by_itself(self, kind: &str) -> bool {
        self == Self::Debug && kind == "virtual"
    }

    /// Whether the ATTACH panel opens unfolded: on the three views, and on the debug view
    /// alone (with a hint when not attached); folded on the world and the map.
    #[must_use]
    pub fn attach_panel_open(self) -> bool {
        matches!(self, Self::All | Self::Debug)
    }

    /// Whether it draws the map.
    #[must_use]
    pub fn draws_map(self) -> bool {
        matches!(self, Self::All | Self::Map)
    }

    /// The streamed layers it draws (of those the map has).
    #[must_use]
    pub fn layers(self) -> BTreeSet<Layer> {
        let mut layers = BTreeSet::new();
        if self.draws_world() {
            // The cells too, never drawn here: a thing the map explains (a wall's
            // cluster) isn't drawn as a thing, as in DEBUG.
            layers.extend([Layer::Scene, Layer::Cells, Layer::Lamps]);
        }
        if self.draws_debug() {
            layers.extend([Layer::Cells, Layer::Lanemap]);
        }
        if self.draws_map() {
            layers.extend([Layer::Coarse, Layer::Objects, Layer::Lanemap]);
        }
        layers
    }

    /// Whether it wants the campus world (`campus.sdf`, its meshes and pictures).
    #[must_use]
    pub fn wants_scene(self) -> bool {
        self.draws_world()
    }

    /// Whether it wants the road paint (`lanes.yaml`): the world paints it, the debug
    /// view draws its lines and the lanes' centres.
    #[must_use]
    pub fn wants_paint(self) -> bool {
        self.draws_world() || self.draws_debug()
    }

    /// Whether it wants the lane layer whole (`lanemap.yaml`, from `/views/assets/`).
    #[must_use]
    pub fn wants_lanes(self) -> bool {
        self.draws_debug() || self.draws_map()
    }

    /// Whether it wants the static cells: the debug view's blue cubes; the world's test
    /// of which things are the map's.
    #[must_use]
    pub fn wants_cells(self) -> bool {
        self.draws_debug() || self.draws_world()
    }

    /// Whether it wants the street lamps (the world draws them after dark).
    #[must_use]
    pub fn wants_lamps(self) -> bool {
        self.draws_world()
    }

    /// Whether it wants the coarse chunks and their buildings near the car (the map).
    #[must_use]
    pub fn wants_coarse(self) -> bool {
        self.draws_map()
    }

    /// Its frames a second at most, if held down: the map (a picture from above) needs no
    /// more than 30, and the instances of one page share the page's one main thread
    /// (measured 6 Dec: three at 60 left the debug view at 41-45).
    #[must_use]
    pub fn frame_cap(self) -> Option<f64> {
        match self {
            Self::Map => Some(30.0),
            Self::All | Self::World | Self::Debug => None,
        }
    }

    /// The layer whose chunks round the focus decide when its loading screen is done.
    #[must_use]
    pub fn loads(self) -> Layer {
        match self {
            Self::All | Self::World => Layer::Scene,
            Self::Debug => Layer::Cells,
            Self::Map => Layer::Coarse,
        }
    }
}

impl fmt::Display for Panel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.word())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_debug_view_attaches_by_itself_to_a_virtual_car_only() {
        assert!(Panel::Debug.attaches_by_itself("virtual"));
        assert!(
            !Panel::Debug.attaches_by_itself("real"),
            "a real car's WiFi: asked for"
        );
        assert!(!Panel::Debug.attaches_by_itself(""));
        for p in [Panel::All, Panel::World, Panel::Map] {
            assert!(!p.attaches_by_itself("virtual"), "{p:?}");
        }
        assert!(Panel::Debug.attach_panel_open() && Panel::All.attach_panel_open());
        assert!(!Panel::World.attach_panel_open() && !Panel::Map.attach_panel_open());
    }

    #[test]
    fn the_address_names_the_panel() {
        assert_eq!(Panel::from_query("?panel=world&car=61"), Panel::World);
        assert_eq!(Panel::from_query("car=61&panel=debug"), Panel::Debug);
        assert_eq!(Panel::from_query("?panel=map"), Panel::Map);
        assert_eq!(Panel::from_query("?panel=all"), Panel::All);
        assert_eq!(Panel::from_query("?car=61"), Panel::All, "none named");
        assert_eq!(
            Panel::from_query("?panel=sky"),
            Panel::All,
            "an unknown one"
        );
        for p in Panel::ALL {
            assert_eq!(Panel::named(p.word()), Some(p));
            assert_eq!(p.to_string(), p.word());
        }
    }

    #[test]
    fn each_panel_streams_only_what_it_draws() {
        assert_eq!(
            Panel::World.layers(),
            BTreeSet::from([Layer::Scene, Layer::Cells, Layer::Lamps]),
            "the world: the scene, the lamps, and the cells for the things"
        );
        assert_eq!(
            Panel::Debug.layers(),
            BTreeSet::from([Layer::Cells, Layer::Lanemap])
        );
        assert_eq!(
            Panel::Map.layers(),
            BTreeSet::from([Layer::Coarse, Layer::Objects, Layer::Lanemap])
        );
        let all = Panel::All.layers();
        for p in [Panel::World, Panel::Debug, Panel::Map] {
            assert!(p.layers().is_subset(&all), "{p}");
        }
        assert!(!all.contains(&Layer::Ndt) && !all.contains(&Layer::Fine));
    }

    #[test]
    fn only_the_map_is_held_to_30_frames() {
        assert_eq!(Panel::Map.frame_cap(), Some(30.0));
        assert!(Panel::World.frame_cap().is_none() && Panel::All.frame_cap().is_none());
    }

    #[test]
    fn only_the_world_wants_the_campus_model() {
        assert!(Panel::World.wants_scene() && Panel::All.wants_scene());
        assert!(!Panel::Debug.wants_scene() && !Panel::Map.wants_scene());
        assert!(!Panel::Map.wants_paint());
        assert!(Panel::Debug.wants_cells() && Panel::World.wants_cells());
        assert!(!Panel::Map.wants_cells());
        assert!(Panel::Map.wants_coarse() && !Panel::Debug.wants_coarse());
        assert!(!Panel::World.wants_lanes());
    }
}
