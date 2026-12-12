//! Which street names to write, and where: few of them, along their streets, never on
//! top of each other and never upside down.
//!
//! The big streets choose first. A name goes in the middle of the part of its street
//! that shows, so it stays on the screen however close the view is. When the route, the
//! car or a building is in the way there, it tries beside the street, then nearer its
//! ends. It is left out when the street is too short for it, when nowhere is free, or
//! when the same name is already nearby.

use crate::{
    geom::Point,
    streets::{Label, RoadClass},
    view::{View, Viewport},
};

/// How the names are laid out, in pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rules {
    /// The text's height.
    pub size: f32,
    /// Kept clear round each name.
    pub gap: f32,
    /// The same name not again within this.
    pub repeat: f32,
    /// At most this many.
    pub most: usize,
    /// How far from its street's middle a name beside it goes, from the edge of what is
    /// drawn there: the route's half width.
    pub beside: f32,
}

/// A square to keep free of names: the car, the goal. Pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Clear {
    /// Its middle.
    pub at: [f32; 2],
    /// Half its side.
    pub half: f32,
}

/// A name's place on the screen: a turned box.
#[derive(Debug, Clone, PartialEq)]
pub struct Placed<'a> {
    /// The name.
    pub text: &'a str,
    /// Its street's class.
    pub class: RoadClass,
    /// Its middle, pixels.
    pub at: [f32; 2],
    /// Its width, pixels.
    pub width: f32,
    /// Turned this much clockwise on the screen, degrees: -90 to 90, so it never reads
    /// upside down.
    pub turn: f32,
}

/// From this scale (pixels a metre) a class's names show.
#[must_use]
pub fn shows_from(class: RoadClass) -> f64 {
    match class {
        RoadClass::Highway => 0.12,
        RoadClass::Major => 0.3,
        RoadClass::Medium => 0.7,
        RoadClass::Minor => 1.2,
        RoadClass::Service | RoadClass::Rail | RoadClass::Path => f64::INFINITY,
    }
}

/// A turned box: its middle, and half of it along and across.
#[derive(Debug, Clone, Copy)]
struct Slab {
    at: [f32; 2],
    along: [f32; 2],
    across: [f32; 2],
}

impl Slab {
    fn new(at: [f32; 2], turn: f32, width: f32, height: f32) -> Self {
        let (s, c) = turn.to_radians().sin_cos();
        let (w, h) = (width / 2.0, height / 2.0);
        Self {
            at,
            along: [c * w, s * w],
            across: [-s * h, c * h],
        }
    }

    /// Whether two boxes touch: they don't if some side of one separates them.
    fn touches(&self, other: &Self) -> bool {
        let dot = |a: [f32; 2], b: [f32; 2]| a[0] * b[0] + a[1] * b[1];
        let d = [other.at[0] - self.at[0], other.at[1] - self.at[1]];
        let halves = [self.along, self.across, other.along, other.across];
        halves.into_iter().all(|axis| {
            let reach: f32 = halves.into_iter().map(|half| dot(half, axis).abs()).sum();
            dot(d, axis).abs() < reach
        })
    }
}

/// How far along the part of the street that shows, in the order tried.
const SPOTS: [f32; 5] = [0.5, 0.35, 0.65, 0.2, 0.8];
/// Where along a name a building is looked for: its ends, its quarters, its middle.
const FEELERS: [f32; 5] = [-1.0, -0.5, 0.0, 0.5, 1.0];

/// Where on the screen the names go: the map's view, where it is drawn, and the part of
/// that the names may use.
#[derive(Debug, Clone, Copy)]
pub struct OnScreen<'a> {
    /// How the map is turned, tilted and zoomed.
    pub view: &'a View,
    /// Where the map is drawn: it places the names' points.
    pub vp: &'a Viewport,
    /// The part of `vp` the names may use: it only bounds them.
    pub room: &'a Viewport,
}

/// The names to write, `on` the screen. `clear`: what to keep free of them, `measure` a
/// name's width in pixels, `covered` whether a building covers a point of the screen.
pub fn place<'a>(
    labels: impl IntoIterator<Item = &'a Label>,
    on: &OnScreen<'_>,
    rules: &Rules,
    clear: &[Clear],
    measure: impl Fn(&str) -> f32,
    covered: impl Fn([f32; 2]) -> bool,
) -> Vec<Placed<'a>> {
    let &OnScreen { view, vp, room } = on;
    let k = view.scale.0;
    let mut all: Vec<&Label> = labels
        .into_iter()
        .filter(|l| k >= shows_from(l.class))
        .collect();
    all.sort_by(|a, b| {
        b.class
            .cmp(&a.class)
            .then(b.length_m.total_cmp(&a.length_m))
            .then(a.text.cmp(&b.text))
    });
    let mut taken: Vec<Slab> = clear
        .iter()
        .map(|c| Slab::new(c.at, 0.0, 2.0 * c.half, 2.0 * c.half))
        .collect();
    let mut out: Vec<Placed<'a>> = Vec::new();
    let on_screen = |p: [f32; 2]| {
        let s = view.to_screen(Point::new(f64::from(p[0]), f64::from(p[1])), vp);
        [s.x as f32, s.y as f32]
    };
    for l in all {
        if out.len() >= rules.most {
            break;
        }
        let Some((a, b)) = clip(on_screen(l.run[0]), on_screen(l.run[1]), room) else {
            continue;
        };
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = dx.hypot(dy) * 0.9;
        // Cheap first: no name is narrower than its height.
        if length < rules.size {
            continue;
        }
        let width = measure(&l.text);
        if width > length {
            continue;
        }
        let turn = upright(dy.atan2(dx).to_degrees());
        let (sin, cos) = turn.to_radians().sin_cos();
        // Half of what is drawn of the street, or of the route on it.
        let street = (l.class.width_m() * k / 2.0) as f32 * 0.6;
        let aside = street.max(rules.beside) + rules.size / 2.0 + rules.gap;
        let spots = SPOTS.iter().flat_map(|&t| {
            let on = [a[0] + dx * t, a[1] + dy * t];
            // On it, then under it, then over it.
            [0.0, aside, -aside].map(|by| (t, [on[0] - sin * by, on[1] + cos * by]))
        });
        let found = spots
            .filter(|(t, _)| t.min(1.0 - t) * dx.hypot(dy) >= width / 2.0)
            .find_map(|(_, at)| {
                let again = out.iter().any(|p| {
                    p.text == l.text && (p.at[0] - at[0]).hypot(p.at[1] - at[1]) < rules.repeat
                });
                let slab = Slab::new(at, turn, width + 2.0 * rules.gap, rules.size + rules.gap);
                let free = !again
                    && !taken.iter().any(|t| t.touches(&slab))
                    && !FEELERS.iter().any(|f| {
                        let half = f * width / 2.0;
                        covered([at[0] + cos * half, at[1] + sin * half])
                    });
                free.then_some((at, slab))
            });
        let Some((at, slab)) = found else {
            continue;
        };
        taken.push(slab);
        out.push(Placed {
            text: &l.text,
            class: l.class,
            at,
            width,
            turn,
        });
    }
    out
}

/// The same line, turned half way round if its text would read upside down (degrees).
fn upright(turn: f32) -> f32 {
    if turn > 90.0 {
        turn - 180.0
    } else if turn < -90.0 {
        turn + 180.0
    } else {
        turn
    }
}

/// The part of a line inside the viewport (Liang-Barsky); None when none is.
fn clip(a: [f32; 2], b: [f32; 2], vp: &Viewport) -> Option<([f32; 2], [f32; 2])> {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let (left, top) = (vp.x as f32, vp.y as f32);
    let (right, bottom) = (left + vp.width as f32, top + vp.height as f32);
    let (mut from, mut to) = (0.0f32, 1.0f32);
    for (step, room) in [
        (-dx, a[0] - left),
        (dx, right - a[0]),
        (-dy, a[1] - top),
        (dy, bottom - a[1]),
    ] {
        if step == 0.0 {
            if room < 0.0 {
                return None;
            }
        } else if step < 0.0 {
            from = from.max(room / step);
        } else {
            to = to.min(room / step);
        }
    }
    let at = |t: f32| [a[0] + dx * t, a[1] + dy * t];
    (from < to).then(|| (at(from), at(to)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::view::{Mode, PixelsPerMetre};

    const VP: Viewport = Viewport {
        x: 0.0,
        y: 0.0,
        width: 1000.0,
        height: 1000.0,
    };
    const RULES: Rules = Rules {
        size: 15.0,
        gap: 10.0,
        repeat: 300.0,
        most: 20,
        beside: 0.0,
    };

    /// Map (0, 0) in the middle, 2 pixels a metre.
    /// The whole of `VP`, for the names to use.
    fn whole(view: &View) -> OnScreen<'_> {
        OnScreen {
            view,
            vp: &VP,
            room: &VP,
        }
    }

    fn view() -> View {
        let mut v = View::default();
        v.set_scale(PixelsPerMetre(2.0));
        v.mode = Mode::Free;
        v
    }

    fn street(text: &str, class: RoadClass, a: [f32; 2], b: [f32; 2]) -> Label {
        Label {
            text: text.into(),
            class,
            run: [a, b],
            length_m: (b[0] - a[0]).hypot(b[1] - a[1]),
        }
    }

    fn names(labels: &[Label], clear: &[Clear]) -> Vec<(String, [f32; 2], f32)> {
        let wide = |t: &str| t.chars().count() as f32 * 10.0;
        place(labels, &whole(&view()), &RULES, clear, wide, |_| false)
            .into_iter()
            .map(|p| (p.text.to_owned(), p.at, p.turn))
            .collect()
    }

    #[test]
    fn a_name_sits_in_the_middle_of_what_shows() {
        // From the middle to far off the right edge: the middle of the visible half.
        let long = street("Bronson", RoadClass::Major, [0.0, 0.0], [9000.0, 0.0]);
        assert_eq!(
            names(&[long], &[]),
            [("Bronson".to_owned(), [750.0, 500.0], 0.0)]
        );
        let away = street("Away", RoadClass::Major, [600.0, 600.0], [900.0, 600.0]);
        assert!(names(&[away], &[]).is_empty());
    }

    #[test]
    fn never_upside_down() {
        for degrees in (0..360).step_by(7) {
            let (s, c) = (degrees as f32).to_radians().sin_cos();
            let end = [200.0 * c, 200.0 * s];
            let l = [street("Street", RoadClass::Minor, [0.0, 0.0], end)];
            let placed = names(&l, &[]);
            assert_eq!(placed.len(), 1, "{degrees}");
            assert!(placed[0].2.abs() <= 90.0, "{degrees}: {placed:?}");
        }
    }

    #[test]
    fn the_bigger_street_wins_and_names_never_touch() {
        let l = [
            street("Small", RoadClass::Minor, [-100.0, 1.0], [100.0, 1.0]),
            street("Big", RoadClass::Major, [-90.0, 0.0], [90.0, 0.0]),
            // Crosses them at a slant, its middle elsewhere: both fit.
            street("Cross", RoadClass::Minor, [60.0, -20.0], [160.0, 100.0]),
        ];
        let placed = names(&l, &[]);
        let who: Vec<&str> = placed.iter().map(|p| p.0.as_str()).collect();
        assert_eq!(who, ["Big", "Small", "Cross"]);
        // Nearly the same street: the smaller one's name goes beside it, or farther along.
        let (big, small) = (placed[0].1, placed[1].1);
        let apart = [big[0] - small[0], big[1] - small[1]].map(f32::abs);
        assert!(apart[0] >= 30.0 || apart[1] >= RULES.size, "{placed:?}");
    }

    #[test]
    fn short_streets_repeats_and_the_car_get_no_name() {
        let short = street("Too long", RoadClass::Major, [0.0, 0.0], [20.0, 0.0]);
        assert!(names(&[short], &[]).is_empty());
        let twice = [
            street("Same", RoadClass::Major, [-60.0, 0.0], [0.0, 0.0]),
            street("Same", RoadClass::Major, [0.0, 30.0], [60.0, 30.0]),
        ];
        assert_eq!(names(&twice, &[]).len(), 1);
        let here = street("Here", RoadClass::Major, [-60.0, 0.0], [60.0, 0.0]);
        let car = |half| Clear {
            at: [500.0, 500.0],
            half,
        };
        // A small thing in the way: the name goes beside the street. A big one: nowhere.
        let beside = names(std::slice::from_ref(&here), &[car(10.0)]);
        assert_eq!(beside.len(), 1);
        assert!((beside[0].1[1] - 500.0).abs() > 20.0, "{beside:?}");
        assert!(names(&[here], &[car(130.0)]).is_empty());
    }

    #[test]
    fn a_name_stays_off_the_buildings() {
        let l = [street(
            "Library",
            RoadClass::Major,
            [-100.0, 0.0],
            [100.0, 0.0],
        )];
        let v = view();
        let at = |covered: &dyn Fn([f32; 2]) -> bool| {
            place(&l, &whole(&v), &RULES, &[], |_| 70.0, covered)
                .first()
                .map(|p| p.at)
        };
        // A building over the street and below it: the name goes above.
        let above = at(&|p| p[1] > 490.0).expect("room above");
        assert!(above[1] < 490.0);
        assert!(at(&|_| true).is_none());
    }

    #[test]
    fn small_streets_wait_until_the_view_is_close() {
        let l = [street(
            "Lane",
            RoadClass::Minor,
            [-900.0, 0.0],
            [900.0, 0.0],
        )];
        let mut v = view();
        v.set_scale(PixelsPerMetre(0.5));
        assert!(place(&l, &whole(&v), &RULES, &[], |_| 40.0, |_| false).is_empty());
        assert!(shows_from(RoadClass::Highway) < shows_from(RoadClass::Major));
        assert!(shows_from(RoadClass::Major) < shows_from(RoadClass::Minor));
    }

    #[test]
    fn at_most_so_many() {
        let l: Vec<Label> = (0..30)
            .map(|i| {
                let y = -230.0 + 15.0 * i as f32;
                street(&format!("S{i}"), RoadClass::Minor, [-60.0, y], [60.0, y])
            })
            .collect();
        let few = Rules { most: 5, ..RULES };
        assert_eq!(
            place(&l, &whole(&view()), &few, &[], |_| 30.0, |_| false).len(),
            5
        );
    }
}
