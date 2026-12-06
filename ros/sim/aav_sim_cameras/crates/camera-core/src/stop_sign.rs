//! The campus's stop signs, where Ravensim puts their bodies: each `<include>` of
//! `model://stop_sign` in a world file, and the model's measures (`aav_sim_models`
//! `models/stop_sign/model.sdf`: a post, and a 0.75 m octagon centred 2 m up, facing the
//! model's +x). The views draw a sign at each, the same size as the body the lidar hits
//! (Ben, 5 Dec: "The cubes seem to be floating like maybe a stop sign"); the tests read
//! the model's own files, so the two can't drift apart.

/// The post's radius, m.
pub const POST_RADIUS: f32 = 0.03;
/// The post's height, m (from the ground).
pub const POST_HEIGHT: f32 = 2.0;
/// The post stands this far along the model's x from its origin, m (behind the plate).
pub const POST_X: f32 = -0.03;
/// The plate's middle, m above the ground.
pub const PLATE_HEIGHT: f32 = 2.0;
/// The plate across its flats, m.
pub const PLATE_ACROSS: f32 = 0.75;
/// The plate's thickness, m.
pub const PLATE_THICKNESS: f32 = 0.004;

/// A sign in the world: the foot of its post (m, map frame) and the way its face looks
/// (rad from east, left positive): towards the traffic that stops.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    /// East, m.
    pub x: f64,
    /// North, m.
    pub y: f64,
    /// Up, m.
    pub z: f64,
    /// The face's way, rad.
    pub yaw: f64,
}

/// Every `model://stop_sign` a world file includes, where its `<pose>` puts it.
#[must_use]
pub fn placed(sdf: &str) -> Vec<Placed> {
    let mut out = Vec::new();
    let mut rest = sdf;
    while let Some(start) = rest.find("<include>") {
        let after = &rest[start + "<include>".len()..];
        let Some(end) = after.find("</include>") else {
            break;
        };
        let block = &after[..end];
        rest = &after[end..];
        if !block.contains("model://stop_sign<") {
            continue;
        }
        let pose = between(block, "<pose>", "</pose>").unwrap_or_default();
        let n: Vec<f64> = pose
            .split_whitespace()
            .filter_map(|v| v.parse().ok())
            .collect();
        let at = |k: usize| n.get(k).copied().unwrap_or(0.0);
        out.push(Placed {
            x: at(0),
            y: at(1),
            z: at(2),
            yaw: at(5),
        });
    }
    out
}

fn between<'a>(text: &'a str, open: &str, close: &str) -> Option<&'a str> {
    let from = text.find(open)? + open.len();
    let to = text[from..].find(close)? + from;
    Some(&text[from..to])
}

/// The plate's eight corners in the model's frame (x out of the face, y left, z up): the
/// flats at the top and bottom, as the model's mesh.
#[must_use]
pub fn plate_corners() -> [[f32; 3]; 8] {
    let r = PLATE_ACROSS / 2.0;
    // A regular octagon's half side across its flats: r tan(22.5 degrees).
    let s = r * (std::f32::consts::PI / 8.0).tan();
    let ring = [
        [s, r],
        [r, s],
        [r, -s],
        [s, -r],
        [-s, -r],
        [-r, -s],
        [-r, s],
        [-s, r],
    ];
    ring.map(|[y, z]| [0.0, y, PLATE_HEIGHT + z])
}

#[cfg(test)]
mod tests {
    use super::*;

    const MODEL: &str = include_str!("../../../../aav_sim_models/models/stop_sign/model.sdf");
    const MESH: &str =
        include_str!("../../../../aav_sim_models/models/stop_sign/meshes/stop_sign.obj");

    #[test]
    fn the_signs_are_read_from_the_includes() {
        let sdf = "<include><uri>model://stop_sign</uri><name>s0</name>\
                   <pose>600.14 694.68 0 0 0 2.1139</pose></include>\
                   <include><uri>model://stop_sign_big</uri><pose>1 1 0 0 0 0</pose></include>\
                   <include><uri>model://stop_sign</uri><name>s1</name></include>";
        let signs = placed(sdf);
        assert_eq!(signs.len(), 2);
        assert_eq!(
            signs[0],
            Placed {
                x: 600.14,
                y: 694.68,
                z: 0.0,
                yaw: 2.1139
            }
        );
        assert_eq!(signs[1].x, 0.0, "no pose: at the origin");
    }

    #[test]
    fn the_measures_are_the_models() {
        // The post: its pose and its cylinder.
        let post = MODEL.split("<visual name=\"post\">").nth(1).unwrap();
        assert!(post.contains(&format!(
            "<pose>{POST_X} 0 {:.1} 0 0 0</pose>",
            POST_HEIGHT / 2.0
        )));
        assert!(post.contains(&format!(
            "<radius>{POST_RADIUS}</radius><length>{POST_HEIGHT:.1}</length>"
        )));
        let plate = MODEL.split("<visual name=\"plate\">").nth(1).unwrap();
        assert!(plate.contains(&format!("<pose>0 0 {PLATE_HEIGHT:.1} 0 0 0</pose>")));
        // The mesh: 0.75 m across, 4 mm thick, its corners where ours are.
        let v: Vec<[f32; 3]> = MESH
            .lines()
            .filter_map(|l| l.strip_prefix("v "))
            .map(|l| {
                let n: Vec<f32> = l.split_whitespace().map(|x| x.parse().unwrap()).collect();
                [n[0], n[1], n[2]]
            })
            .collect();
        let span = |k: usize| {
            let (lo, hi) = v
                .iter()
                .fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p[k]), b.max(p[k])));
            hi - lo
        };
        assert!((span(0) - PLATE_THICKNESS).abs() < 1e-4);
        assert!((span(1) - PLATE_ACROSS).abs() < 1e-4 && (span(2) - PLATE_ACROSS).abs() < 1e-4);
        for c in plate_corners() {
            let found = v
                .iter()
                .any(|p| (p[1] - c[1]).abs() < 1e-3 && (p[2] + PLATE_HEIGHT - c[2]).abs() < 1e-3);
            assert!(found, "{c:?} is not one of the mesh's corners");
        }
    }
}
