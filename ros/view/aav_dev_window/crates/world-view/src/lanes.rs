//! The lane map (`--lanes`, a Lanelet2 .osm: `tools/campus_lanelet.py` writes the campus's)
//! as lines to draw. The reading is lanelet-map's; this only picks each line's look.
//! [`drawn`] reads text, so the views in a browser use it too (feature `web`).

use lanelet_map::{LaneletMap, LineKind, Origin};

/// How a lane map's line is drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LaneLook {
    Solid,
    Dashed,
    Stop,
    Curb,
}

/// One line to draw: its points `[x, y]` on the map, and its look.
pub type Drawn = (Vec<[f64; 2]>, LaneLook);

/// A Lanelet2 map's painted lines and stop lines, on the map frame, from its text: each
/// line's points `[x, y]` and its look.
///
/// # Errors
///
/// The map's own error, in words, if the text isn't a Lanelet2 map.
pub fn drawn(text: &str) -> Result<Vec<Drawn>, String> {
    let map = LaneletMap::from_osm(text, Origin::default()).map_err(|e| e.to_string())?;
    Ok(map
        .drawn_lines()
        .into_iter()
        .map(|line| {
            let look = match line.kind {
                LineKind::Paint { dashed: true } => LaneLook::Dashed,
                LineKind::StopLine => LaneLook::Stop,
                LineKind::Curb => LaneLook::Curb,
                _ => LaneLook::Solid,
            };
            (line.points.iter().map(|p| [p.x, p.y]).collect(), look)
        })
        .collect())
}

/// Read a Lanelet2 map's painted lines and stop lines, on the map frame.
///
/// # Errors
///
/// The file can't be read, or isn't a Lanelet2 map.
#[cfg(feature = "desktop")]
pub fn read(path: &str) -> Result<Vec<crate::panels::LaneLine>, String> {
    use map_core::geom::Point;
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    Ok(drawn(&text)?
        .into_iter()
        .map(|(points, look)| crate::panels::LaneLine {
            points: points.into_iter().map(|[x, y]| Point::new(x, y)).collect(),
            look,
        })
        .collect())
}
