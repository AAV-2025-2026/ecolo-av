//! The lane layer as lines to draw: one tile (`lanemap/i_j.yaml`) or the whole layer in one
//! file (`lanemap-import`'s `lanemap.yaml`), [`drawn_lanemap`]; a tiles folder, [`drawn_layer`].
//! The reading is lanelet-map's; this only picks each line's look. [`drawn_lanemap`] reads
//! text, so the views in a browser use it too (feature `web`). Lanelet2's `.osm` was read
//! here until 18 Dec (the lane layer plan's step 10): `lanemap-import` reads it now.

use lanelet_map::{LaneLayer, Paint};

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

/// One tile of the lane layer (`lanemap/i_j.yaml`, the lane layer plan) as lines to draw:
/// its painted lines and kerbs, and its stop lines (`none`, a junction's join, is not
/// drawn). Each item is whole in its home tile, so a tile's lines are whole lines.
///
/// # Errors
///
/// The layer's own error, in words, if the text isn't a lane layer tile.
pub fn drawn_lanemap(text: &str) -> Result<Vec<Drawn>, String> {
    let layer =
        LaneLayer::from_yaml(text, std::path::Path::new("lanemap")).map_err(|e| e.to_string())?;
    Ok(drawn_layer(&layer))
}

/// A lane layer's painted lines and kerbs, and its stop lines (`none` not drawn).
#[must_use]
pub fn drawn_layer(layer: &LaneLayer) -> Vec<Drawn> {
    let lines = layer.lines.iter().filter_map(|line| {
        let look = match line.paint {
            Paint::Solid => LaneLook::Solid,
            Paint::Dashed => LaneLook::Dashed,
            Paint::Kerb => LaneLook::Curb,
            Paint::None => return None,
        };
        Some((line.points.clone(), look))
    });
    let stops = layer
        .stops
        .iter()
        .map(|stop| (stop.points.clone(), LaneLook::Stop));
    lines.chain(stops).collect()
}

/// Read a lane layer's lines, on the map frame: a tiles folder's `lanemap/` (loaded whole),
/// or one `lanemap.yaml`.
///
/// # Errors
///
/// The file or folder can't be read, or isn't a lane layer.
#[cfg(feature = "desktop")]
pub fn read(path: &str) -> Result<Vec<crate::panels::LaneLine>, String> {
    use map_core::geom::Point;
    let dir = std::path::Path::new(path);
    let drawn = if dir.is_dir() {
        let (layer, _) = LaneLayer::load(dir).map_err(|e| e.to_string())?;
        drawn_layer(&layer)
    } else {
        drawn_lanemap(&std::fs::read_to_string(path).map_err(|e| e.to_string())?)?
    };
    Ok(drawn
        .into_iter()
        .map(|(points, look)| crate::panels::LaneLine {
            points: points.into_iter().map(|[x, y]| Point::new(x, y)).collect(),
            look,
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lane_layer_tile_draws_its_lines_kerbs_and_stop_lines_not_its_joins() {
        let tile = "version: 1\nlines:\n\
            - {id: 1, paint: kerb, points: [[0.0, -3.5], [50.0, -3.5]]}\n\
            - {id: 2, paint: dashed, points: [[0.0, 0.0], [50.0, 0.0]]}\n\
            - {id: 3, paint: none, points: [[50.0, 0.0], [60.0, 5.0]]}\n\
            lanes: []\n\
            stops:\n- {id: 9, lanes: [4], points: [[50.0, -3.5], [50.0, 0.0]]}\n";
        let drawn = drawn_lanemap(tile).expect("a tile");
        let looks: Vec<LaneLook> = drawn.iter().map(|(_, look)| *look).collect();
        assert_eq!(looks, [LaneLook::Curb, LaneLook::Dashed, LaneLook::Stop]);
        assert_eq!(drawn[2].0, [[50.0, -3.5], [50.0, 0.0]]);
        assert!(drawn_lanemap("lines: [[").is_err());
    }
}
