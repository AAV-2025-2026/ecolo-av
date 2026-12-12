//! From the map to the screen and back: flat with north up (2D), or tilted (2.5D).
//!
//! Tilted ([`Tilt::RAISED`]), the ground is turned, then squashed up the screen, and
//! heights go straight up it. That is one affine map: the ground stays to scale along
//! each direction, straight lines stay straight, and a tap still gives one exact point
//! on the ground ([`View::to_map`]).
//!
//! Three ways to look:
//!
//! | Mode | Centre | Scale |
//! |---|---|---|
//! | [`Mode::FollowCar`] (the start) | the car | yours: zoom with the wheel or + / - |
//! | [`Mode::WholeMap`] | the map's middle | the whole map fits |
//! | [`Mode::Free`] | where you dragged it | yours |
//!
//! F switches between following the car and the whole map. Dragging, or zooming the
//! whole map, lets go of both (Free).

use crate::{geom::Point, grid::Bounds};

/// How the ground is seen: from straight above, or from a slant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tilt {
    /// The ground is turned this much first, counter-clockwise (rad): 0 is north up.
    pub turn: f64,
    /// Then everything up the screen is this much shorter: 1 is straight from above.
    pub squash: f64,
    /// How long a metre of height is up the screen, against a metre across it.
    pub rise: f64,
}

impl Tilt {
    /// 2D: from straight above, north up.
    pub const FLAT: Self = Self {
        turn: 0.0,
        squash: 1.0,
        rise: 0.0,
    };
    /// 2.5D: turned and seen as Carleton's own campus map is drawn, the canal along the
    /// top and Bronson Avenue at the bottom right. The heights are a little taller than
    /// true (0.95, not 0.78), so a low building still has walls.
    pub const RAISED: Self = Self {
        turn: -0.994_837_7, // 57 degrees
        squash: 0.62,
        rise: 0.95,
    };

    /// How far from the eye a point is, against others: a step on the ground (m) and its
    /// height (m). What lies in front, for the graphics card: less is nearer.
    #[must_use]
    pub fn farness(self) -> [f64; 3] {
        let (s, c) = self.turn.sin_cos();
        [self.rise * s, self.rise * c, -self.squash]
    }

    /// Whether heights show.
    #[must_use]
    pub fn is_raised(self) -> bool {
        self.rise > 0.0
    }

    /// A step on the ground (m east, north) as a step on the screen at 1 pixel a metre
    /// (right, down).
    #[must_use]
    pub fn project(self, d: Point) -> ScreenPoint {
        let r = d.rotated(self.turn);
        ScreenPoint::new(r.x, -r.y * self.squash)
    }

    /// The opposite: a step on the screen (right, down, at 1 pixel a metre) as a step on
    /// the ground.
    #[must_use]
    pub fn unproject(self, d: ScreenPoint) -> Point {
        Point::new(d.x, -d.y / self.squash).rotated(-self.turn)
    }
}

/// The scale: screen pixels per metre.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd)]
pub struct PixelsPerMetre(pub f64);

impl PixelsPerMetre {
    /// The most zoomed out: 1 px = 50 m (60 km across a big screen: the street map).
    pub const MIN: Self = Self(0.02);
    /// The most zoomed in: 1 m = 400 px.
    pub const MAX: Self = Self(400.0);

    fn clamped(self) -> Self {
        Self(self.0.clamp(Self::MIN.0, Self::MAX.0))
    }
}

/// A point on the screen, in pixels from the window's top left.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ScreenPoint {
    /// px, right.
    pub x: f64,
    /// px, down.
    pub y: f64,
}

impl ScreenPoint {
    /// A point from x and y (px).
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
}

/// The part of the window the map is drawn in, in pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Viewport {
    /// The left edge (px).
    pub x: f64,
    /// The top edge (px).
    pub y: f64,
    /// px.
    pub width: f64,
    /// px.
    pub height: f64,
}

impl Viewport {
    /// The middle.
    #[must_use]
    pub fn centre(&self) -> ScreenPoint {
        ScreenPoint::new(self.x + self.width / 2.0, self.y + self.height / 2.0)
    }

    /// True if `p` is inside.
    #[must_use]
    pub fn contains(&self, p: ScreenPoint) -> bool {
        (self.x..self.x + self.width).contains(&p.x)
            && (self.y..self.y + self.height).contains(&p.y)
    }
}

/// What the view keeps in sight.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    /// Keeps the car in the middle.
    #[default]
    FollowCar,
    /// Fits the whole map.
    WholeMap,
    /// Stays where the person moved it.
    Free,
}

impl Mode {
    /// The words on the screen.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::FollowCar => "FOLLOWING THE CAR",
            Self::WholeMap => "WHOLE MAP",
            Self::Free => "FREE VIEW",
        }
    }
}

/// How many metres across the window shows when it starts following the car.
pub const FOLLOW_SPAN_M: f64 = 280.0;
/// Space kept around the whole map, as a share of the window.
const FIT_MARGIN: f64 = 0.04;

/// Where the view looks, and how close.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    /// The map point at the viewport's middle.
    pub centre: Point,
    /// Pixels per metre: the zoom.
    pub scale: PixelsPerMetre,
    /// What it keeps in sight.
    pub mode: Mode,
    /// From above (2D), or from a slant (2.5D).
    pub tilt: Tilt,
    /// The scale to go back to when following the car again; None until first set.
    follow_scale: Option<PixelsPerMetre>,
}

impl Default for View {
    fn default() -> Self {
        Self {
            centre: Point::default(),
            scale: PixelsPerMetre(10.0),
            mode: Mode::FollowCar,
            tilt: Tilt::FLAT,
            follow_scale: None,
        }
    }
}

impl View {
    /// A point on the ground, on the screen. Flat, north (+y) is up.
    #[must_use]
    pub fn to_screen(&self, p: Point, vp: &Viewport) -> ScreenPoint {
        let c = vp.centre();
        let k = self.scale.0;
        let d = self.tilt.project(p - self.centre);
        ScreenPoint::new(c.x + d.x * k, c.y + d.y * k)
    }

    /// A screen point on the ground: the opposite of [`View::to_screen`], at any tilt.
    #[must_use]
    pub fn to_map(&self, s: ScreenPoint, vp: &Viewport) -> Point {
        let c = vp.centre();
        let k = self.scale.0;
        let d = ScreenPoint::new((s.x - c.x) / k, (s.y - c.y) / k);
        self.centre + self.tilt.unproject(d)
    }

    /// The box on the map's axes that holds all the ground the viewport shows.
    #[must_use]
    pub fn visible(&self, vp: &Viewport) -> Bounds {
        let (right, bottom) = (vp.x + vp.width, vp.y + vp.height);
        let corners = [(vp.x, vp.y), (right, vp.y), (right, bottom), (vp.x, bottom)]
            .map(|(x, y)| self.to_map(ScreenPoint::new(x, y), vp));
        Bounds::around(corners).unwrap_or_default()
    }

    /// The screen's axes for a map drawn by the graphics card: what one metre east, one
    /// metre north and one metre up each move a point, in pixels (right, down); and
    /// where the map's (0, 0) falls.
    #[must_use]
    pub fn axes(&self, vp: &Viewport) -> [ScreenPoint; 4] {
        let k = self.scale.0;
        let axis = |d: Point| {
            let s = self.tilt.project(d);
            ScreenPoint::new(s.x * k, s.y * k)
        };
        [
            axis(Point::new(1.0, 0.0)),
            axis(Point::new(0.0, 1.0)),
            ScreenPoint::new(0.0, -self.tilt.rise * k),
            self.to_screen(Point::default(), vp),
        ]
    }

    /// 2D to 2.5D and back, about the same middle.
    pub fn toggle_tilt(&mut self) {
        self.tilt = if self.tilt.is_raised() {
            Tilt::FLAT
        } else {
            Tilt::RAISED
        };
    }

    /// Each frame: follow the car, or fit the map, as the mode says. Following with no
    /// car yet shows the whole map until it comes.
    pub fn update(&mut self, car: Option<Point>, map: Option<Bounds>, vp: &Viewport) {
        match (self.mode, car, map) {
            (Mode::FollowCar, Some(car), _) => {
                self.scale = *self
                    .follow_scale
                    .get_or_insert(PixelsPerMetre(vp.width / FOLLOW_SPAN_M).clamped());
                self.centre = car;
            }
            (Mode::FollowCar | Mode::WholeMap, _, Some(map)) => self.fit(map, vp),
            _ => {}
        }
    }

    /// Fits a box in the viewport, centred.
    pub fn fit(&mut self, b: Bounds, vp: &Viewport) {
        let (w, h) = b.size();
        // The box as it lies on the screen.
        let (s, c) = self.tilt.turn.sin_cos();
        let (s, c) = (s.abs(), c.abs());
        let (w, h) = (w * c + h * s, (w * s + h * c) * self.tilt.squash);
        let k = (vp.width / w.max(1e-3)).min(vp.height / h.max(1e-3)) * (1.0 - 2.0 * FIT_MARGIN);
        self.scale = PixelsPerMetre(k).clamped();
        self.centre = b.centre();
    }

    /// Sets the scale (clamped), and keeps it for following the car too.
    pub fn set_scale(&mut self, scale: PixelsPerMetre) {
        self.scale = scale.clamped();
        self.follow_scale = Some(self.scale);
    }

    /// F: following the car <-> the whole map. From a free view, back to the car.
    pub fn toggle_follow(&mut self) {
        self.mode = match self.mode {
            Mode::FollowCar => Mode::WholeMap,
            Mode::WholeMap | Mode::Free => Mode::FollowCar,
        };
    }

    /// Zooms by `factor` (2 = twice as close). Following the car, it stays on the car.
    /// Otherwise the map point under `about` (the mouse) stays where it is, and the view
    /// becomes free.
    pub fn zoom(&mut self, factor: f64, about: Option<ScreenPoint>, vp: &Viewport) {
        if !(factor.is_finite() && factor > 0.0) {
            return;
        }
        let new_scale = PixelsPerMetre(self.scale.0 * factor).clamped();
        if self.mode == Mode::FollowCar {
            self.scale = new_scale;
            self.follow_scale = Some(new_scale);
            return;
        }
        let about = about.unwrap_or_else(|| vp.centre());
        let fixed = self.to_map(about, vp);
        self.scale = new_scale;
        // Move the centre so `fixed` is under `about` again.
        let moved = self.to_map(about, vp);
        self.centre = self.centre + (fixed - moved);
        self.mode = Mode::Free;
    }

    /// Centres the view on a map point (a place picked in the search), at the same
    /// scale: the view becomes free; F goes back to the car.
    pub fn look_at(&mut self, p: Point) {
        if p.is_finite() {
            self.centre = p;
            self.mode = Mode::Free;
        }
    }

    /// Drags the map by (dx, dy) screen pixels: the view becomes free.
    pub fn pan(&mut self, dx: f64, dy: f64) {
        if dx == 0.0 && dy == 0.0 {
            return;
        }
        let k = self.scale.0;
        let step = ScreenPoint::new(-dx / k, -dy / k);
        self.centre = self.centre + self.tilt.unproject(step);
        self.mode = Mode::Free;
    }
}

/// The largest of 1, 2, 5, 10, 20, 50... that is at most `limit`; None below 0.01.
#[must_use]
pub fn nice_at_most(limit: f64) -> Option<f64> {
    if !(limit.is_finite() && limit >= 0.01) {
        return None;
    }
    let decade = 10f64.powf(limit.log10().floor());
    [5.0, 2.0, 1.0]
        .into_iter()
        .map(|m| m * decade)
        .find(|v| *v <= limit * (1.0 + 1e-9))
}

/// The scale bar: a round number of metres, and its length in pixels, no longer than
/// `max_px`.
#[must_use]
pub fn scale_bar(scale: PixelsPerMetre, max_px: f64) -> Option<(f64, f64)> {
    let metres = nice_at_most(max_px / scale.0)?;
    Some((metres, metres * scale.0))
}

/// The grid lines' spacing in metres: a round number, at least `min_px` apart.
#[must_use]
pub fn grid_step(scale: PixelsPerMetre, min_px: f64) -> f64 {
    let at_least = min_px / scale.0;
    // The smallest 1-2-5 number at or above `at_least`.
    let decade = 10f64.powf(at_least.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|m| m * decade)
        .find(|v| *v >= at_least * (1.0 - 1e-9))
        .unwrap_or(10.0 * decade)
}

/// The grid lines' positions from `from` to `to`, `step` apart, on multiples of `step`.
pub fn grid_lines(from: f64, to: f64, step: f64) -> impl Iterator<Item = f64> {
    let first = (from / step).ceil() as i64;
    let last = (to / step).floor() as i64;
    (first..=last).map(move |i| i as f64 * step)
}

#[cfg(test)]
mod tests {
    use super::*;

    const VP: Viewport = Viewport {
        x: 0.0,
        y: 0.0,
        width: 800.0,
        height: 600.0,
    };

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    /// Flat, raised, and a few odd ones.
    fn tilts() -> [Tilt; 4] {
        [
            Tilt::FLAT,
            Tilt::RAISED,
            Tilt {
                turn: 2.5,
                squash: 0.3,
                rise: 0.9,
            },
            Tilt {
                turn: -0.4,
                squash: 0.9,
                rise: 0.4,
            },
        ]
    }

    #[test]
    fn there_and_back_at_any_tilt() {
        for tilt in tilts() {
            let v = View {
                centre: Point::new(120.0, -45.0),
                scale: PixelsPerMetre(3.7),
                tilt,
                ..View::default()
            };
            for (x, y) in [(0.0, 0.0), (800.0, 600.0), (13.5, 571.0), (400.0, 300.0)] {
                let tap = ScreenPoint::new(x, y);
                let there = v.to_map(tap, &VP);
                let back = v.to_screen(there, &VP);
                assert!(close(back.x, x) && close(back.y, y), "{tilt:?}: {back:?}");
            }
            // The axes say the same as to_screen: (10 m east, 20 m north).
            let [east, north, up, zero] = v.axes(&VP);
            let p = v.to_screen(Point::new(10.0, 20.0), &VP);
            assert!((zero.x + 10.0 * east.x + 20.0 * north.x - p.x).abs() < 1e-9);
            assert!((zero.y + 10.0 * east.y + 20.0 * north.y - p.y).abs() < 1e-9);
            assert!(up.x == 0.0 && up.y <= 0.0, "up is up the screen");
        }
    }

    /// A tap on a thing gives the same map point flat and raised.
    #[test]
    fn a_tap_finds_the_same_place_at_any_tilt() {
        let door = Point::new(-31.25, 88.5);
        for tilt in tilts() {
            let v = View {
                centre: Point::new(-20.0, 70.0),
                scale: PixelsPerMetre(6.0),
                tilt,
                ..View::default()
            };
            let found = v.to_map(v.to_screen(door, &VP), &VP);
            assert!(found.distance(door).0 < 1e-9, "{tilt:?}: {found:?}");
        }
    }

    #[test]
    fn raised_the_ground_stays_to_scale_along_the_screen() {
        // 10 m across the screen is 10 m of pixels; up it, squashed.
        let t = Tilt::RAISED;
        let across = t.unproject(ScreenPoint::new(10.0, 0.0));
        assert!(close(across.length(), 10.0));
        let up = t.unproject(ScreenPoint::new(0.0, -10.0));
        assert!(close(up.length(), 10.0 / t.squash));
    }

    #[test]
    fn what_hides_what() {
        // Two points at the same place on the screen: one on a roof, one on the ground
        // behind it. The roof is nearer.
        for tilt in tilts().into_iter().filter(|t| t.is_raised()) {
            let up = 12.0;
            let behind = tilt.unproject(ScreenPoint::new(0.0, -up * tilt.rise));
            let [e, n, h] = tilt.farness();
            assert!(up * h < behind.x * e + behind.y * n, "{tilt:?}");
        }
        // From above, the higher one.
        let [e, n, h] = Tilt::FLAT.farness();
        assert!(e == 0.0 && n == 0.0 && h < 0.0);
    }

    #[test]
    fn fitting_dragging_and_zooming_work_raised() {
        let mut v = View::default();
        v.toggle_tilt();
        assert!(v.tilt.is_raised());
        let b = Bounds {
            min: Point::new(-50.0, -20.0),
            max: Point::new(90.0, 160.0),
        };
        v.fit(b, &VP);
        for p in [
            b.min,
            b.max,
            Point::new(b.min.x, b.max.y),
            Point::new(b.max.x, b.min.y),
        ] {
            assert!(VP.contains(v.to_screen(p, &VP)), "{p:?} is off the screen");
        }
        // The ground under the finger stays under it.
        let finger = ScreenPoint::new(200.0, 400.0);
        let held = v.to_map(finger, &VP);
        v.pan(30.0, -55.0);
        let now = v.to_screen(held, &VP);
        assert!(close(now.x, 230.0) && close(now.y, 345.0), "{now:?}");
        let held = v.to_map(finger, &VP);
        v.zoom(1.7, Some(finger), &VP);
        assert!(v.to_map(finger, &VP).distance(held).0 < 1e-9);
        // What the window shows holds its corners.
        let seen = v.visible(&VP);
        let corner = v.to_map(ScreenPoint::new(800.0, 0.0), &VP);
        assert!(corner.x <= seen.max.x + 1e-9 && corner.y <= seen.max.y + 1e-9);
    }

    #[test]
    fn north_is_up_and_back_again() {
        let v = View {
            centre: Point::new(10.0, 20.0),
            scale: PixelsPerMetre(10.0),
            ..View::default()
        };
        assert_eq!(
            v.to_screen(Point::new(10.0, 20.0), &VP),
            ScreenPoint::new(400.0, 300.0)
        );
        // 1 m north is 10 px up; 1 m east is 10 px right.
        assert_eq!(
            v.to_screen(Point::new(11.0, 21.0), &VP),
            ScreenPoint::new(410.0, 290.0)
        );
        let p = Point::new(-3.5, 7.25);
        let back = v.to_map(v.to_screen(p, &VP), &VP);
        assert!(close(back.x, p.x) && close(back.y, p.y));
    }

    #[test]
    fn following_keeps_the_car_in_the_middle() {
        let mut v = View::default();
        v.update(Some(Point::new(5.0, 6.0)), None, &VP);
        assert_eq!(v.centre, Point::new(5.0, 6.0));
        assert!(close(v.scale.0, 800.0 / FOLLOW_SPAN_M));
        // Zooming keeps following, and the new scale stays.
        v.zoom(2.0, Some(ScreenPoint::new(0.0, 0.0)), &VP);
        v.update(Some(Point::new(7.0, 6.0)), None, &VP);
        assert_eq!(v.mode, Mode::FollowCar);
        assert_eq!(v.centre, Point::new(7.0, 6.0));
        assert!(close(v.scale.0, 2.0 * 800.0 / FOLLOW_SPAN_M));
    }

    #[test]
    fn the_whole_map_fits() {
        let mut v = View::default();
        v.toggle_follow();
        assert_eq!(v.mode, Mode::WholeMap);
        let map = Bounds {
            min: Point::new(-10.0, -10.0),
            max: Point::new(70.0, 50.0),
        };
        v.update(Some(Point::new(0.0, 0.0)), Some(map), &VP);
        assert_eq!(v.centre, Point::new(30.0, 20.0));
        // 80 m x 60 m in 800 x 600 px: 10 px/m, less the margin.
        assert!(close(v.scale.0, 10.0 * (1.0 - 2.0 * FIT_MARGIN)));
        let seen = v.visible(&VP);
        assert!(seen.min.x < -10.0 && seen.max.y > 50.0);
        v.toggle_follow();
        assert_eq!(v.mode, Mode::FollowCar);
    }

    #[test]
    fn following_with_no_car_shows_the_map() {
        let mut v = View::default();
        let map = Bounds {
            min: Point::new(0.0, 0.0),
            max: Point::new(10.0, 10.0),
        };
        v.update(None, Some(map), &VP);
        assert_eq!(v.centre, Point::new(5.0, 5.0));
        assert_eq!(v.mode, Mode::FollowCar);
    }

    #[test]
    fn zooming_a_free_view_keeps_the_point_under_the_mouse() {
        let mut v = View {
            mode: Mode::WholeMap,
            ..View::default()
        };
        let mouse = ScreenPoint::new(100.0, 500.0);
        let under = v.to_map(mouse, &VP);
        v.zoom(1.5, Some(mouse), &VP);
        assert_eq!(v.mode, Mode::Free);
        let after = v.to_map(mouse, &VP);
        assert!(close(after.x, under.x) && close(after.y, under.y));
        // It never goes past its limits, and refuses nonsense.
        v.zoom(1e9, None, &VP);
        assert_eq!(v.scale, PixelsPerMetre::MAX);
        v.zoom(f64::NAN, None, &VP);
        assert_eq!(v.scale, PixelsPerMetre::MAX);
    }

    #[test]
    fn dragging_moves_the_map_with_the_mouse() {
        let mut v = View::default();
        let p = Point::new(1.0, 1.0);
        let before = v.to_screen(p, &VP);
        v.pan(30.0, -20.0);
        let after = v.to_screen(p, &VP);
        assert!(close(after.x - before.x, 30.0) && close(after.y - before.y, -20.0));
        assert_eq!(v.mode, Mode::Free);
    }

    #[test]
    fn round_numbers() {
        assert_eq!(nice_at_most(7.3), Some(5.0));
        assert_eq!(nice_at_most(2.0), Some(2.0));
        assert_eq!(nice_at_most(19.9), Some(10.0));
        assert_eq!(nice_at_most(0.3), Some(0.2));
        assert_eq!(nice_at_most(0.0), None);
        // 10 px/m, at most 160 px: 10 m, 100 px.
        assert_eq!(scale_bar(PixelsPerMetre(10.0), 160.0), Some((10.0, 100.0)));
        // Lines at least 50 px apart at 10 px/m: every 5 m.
        assert_eq!(grid_step(PixelsPerMetre(10.0), 50.0), 5.0);
        assert_eq!(grid_step(PixelsPerMetre(10.0), 51.0), 10.0);
        assert_eq!(grid_step(PixelsPerMetre(100.0), 50.0), 0.5);
        let lines: Vec<f64> = grid_lines(-7.0, 12.0, 5.0).collect();
        assert_eq!(lines, [-5.0, 0.0, 5.0, 10.0]);
    }

    #[test]
    fn looking_at_a_place_frees_the_view() {
        let mut v = View::default();
        v.look_at(Point::new(120.0, -40.0));
        assert_eq!(v.centre, Point::new(120.0, -40.0));
        assert_eq!(v.mode, Mode::Free);
        v.look_at(Point::new(f64::NAN, 0.0));
        assert_eq!(v.centre, Point::new(120.0, -40.0));
    }
}
