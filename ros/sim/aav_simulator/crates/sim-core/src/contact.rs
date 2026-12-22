//! Contacts: what a vehicle touches, and what a touch does, with no ROS (RavenBody, 0.8).
//!
//! Our own simple physics, no engine (Ben, 18 Dec: "do the work ourselves"):
//!
//! | Thing touched | Kind | What happens |
//! |---|---|---|
//! | the world (a wall, a kerb), a fixed model | [`ContactKind::Wall`] | the vehicle stops at it, its speed into it gone (the loop's `hold`) |
//! | a person ([`PEOPLE`]) | [`ContactKind::Person`] | the vehicle stops; the person stops where they were touched: a hit |
//! | a light model (`<static>false</static>`, `<inertial><mass>` up to [`PUSH_MASS_MAX`]) | [`ContactKind::Pushed`] | it slides: an impulse from the vehicle, then friction ([`Slider`]); the vehicle drives on |
//!
//! Pushed things are discs on the ground (a cone's foot); the vehicle is its outline, a
//! rectangle ([`Outline`]). A touch is one [`Contact`]; the same pair touching again within
//! [`SAME_CONTACT_NS`] is the same contact ([`Memory`]).
//!
//! A sliding thing stops at a wall it meets ([`Slider::slide_until`], the loop casting
//! ahead of it: [`Ahead`]) and knocks another it meets ([`knock`]); those are no contacts of
//! the vehicle's, only where the things end up.
//!
//! Units: m, m/s, kg, N·s, rad. The world = the map frame (x east, y north).

use std::collections::BTreeMap;

use crate::math::Vec3;

/// The other body's name when the vehicle touches the fixed world (a wall, a kerb).
pub const WORLD: &str = "world";

/// ns: the same pair touching again within this is the same contact, not a new one.
pub const SAME_CONTACT_NS: u64 = 1_000_000_000;

/// kg: a model this light or lighter (and not static) is pushed, not a wall. Heavier
/// things stop the vehicle (physics and sensor parts, section 1: `blocked_mass`).
pub const PUSH_MASS_MAX: f64 = 50.0;

/// The models that are people: the course's walker (`person_walking`), the standing
/// `person`, and the crowd's and `sim_check`'s stand-in person (`post`). By the SDF's
/// `<model name>`.
pub const PEOPLE: [&str; 3] = ["person", "person_walking", "post"];

/// Sliding friction of a pushed thing on the road (a plastic cone on asphalt). GUESS.
pub const FRICTION: f64 = 0.5;

/// How much of the closing speed a pushed thing bounces back with (0: none, 1: all). GUESS.
pub const RESTITUTION: f64 = 0.2;

/// m over its foot where a sliding thing feels what it meets (or half its height, if lower):
/// a kerb this high or higher stops it. GUESS.
pub const FEEL_HEIGHT: f64 = 0.1;

/// What a placed model is, for touching (read from its SDF: [`ModelKind::from_sdf`]).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum ModelKind {
    /// Stops whatever touches it, as the world does: a box, a parked car, a wall.
    #[default]
    Fixed,
    /// A person: stops the vehicle, and stops walking when touched.
    Person,
    /// Light and free: slides when touched.
    Pushed {
        /// kg.
        mass: f64,
    },
}

impl ModelKind {
    /// The kind of a model from its SDF: its `<model name>`, whether it is `<static>`,
    /// and its mass (`<inertial><mass>`, kg), if given.
    #[must_use]
    pub fn from_sdf(name: &str, is_static: bool, mass: Option<f64>) -> ModelKind {
        if PEOPLE.contains(&name) {
            return ModelKind::Person;
        }
        match mass {
            Some(mass) if !is_static && mass > 0.0 && mass <= PUSH_MASS_MAX => {
                ModelKind::Pushed { mass }
            }
            _ => ModelKind::Fixed,
        }
    }

    /// What touching it is.
    #[must_use]
    pub fn contact(self) -> ContactKind {
        match self {
            ModelKind::Fixed => ContactKind::Wall,
            ModelKind::Person => ContactKind::Person,
            ModelKind::Pushed { .. } => ContactKind::Pushed,
        }
    }
}

/// What a contact was with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContactKind {
    /// The world or a fixed model: the vehicle stopped at it.
    Wall,
    /// A person: a hit.
    Person,
    /// A light thing, pushed away (a cone).
    Pushed,
}

/// One contact, when it starts (`/vehicle/sim/contacts`).
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    /// The other body: a placed model's name, or [`WORLD`].
    pub other: String,
    /// What it was.
    pub kind: ContactKind,
    /// m, in the map: where they touched.
    pub x: f64,
    /// m, north.
    pub y: f64,
    /// m/s: how fast the vehicle was going at the touch.
    pub speed: f64,
    /// N·s given to the other body (a pushed thing); 0 for a wall or a person.
    pub impulse: f64,
}

/// Which pairs touched lately: a new contact is one after [`SAME_CONTACT_NS`] clear of it,
/// not each step the vehicle keeps pushing.
#[derive(Debug, Clone, Default)]
pub struct Memory {
    last: BTreeMap<String, u64>,
}

impl Memory {
    /// The vehicle touches `other` at `now_ns`; true if that is a new contact.
    pub fn touch(&mut self, other: &str, now_ns: u64) -> bool {
        let new = self
            .last
            .get(other)
            .is_none_or(|&t| now_ns.saturating_sub(t) > SAME_CONTACT_NS);
        self.last.insert(other.to_string(), now_ns);
        new
    }

    /// Forget a model taken away.
    pub fn forget(&mut self, other: &str) {
        self.last.remove(other);
    }
}

/// The vehicle's outline on the ground: a rectangle around `base_link`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outline {
    /// m, in the map: `base_link`.
    pub x: f64,
    /// m.
    pub y: f64,
    /// rad, from east.
    pub yaw: f64,
    /// m from `base_link` to the rear bumper, backwards (negative).
    pub back: f64,
    /// m from `base_link` to the front bumper.
    pub front: f64,
    /// m from the middle to each side.
    pub half_width: f64,
}

/// Where a disc touches the outline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Touch {
    /// The unit normal, in the map, from the outline out towards the disc.
    pub normal: Vec3,
    /// m the disc reaches into the outline.
    pub depth: f64,
    /// m, in the map: the outline's point nearest the disc.
    pub point: Vec3,
}

impl Outline {
    /// From the map into the outline's own frame (x forward, y left).
    fn body_of(self, p: Vec3) -> Vec3 {
        let (sin, cos) = self.yaw.sin_cos();
        let (dx, dy) = (p.x - self.x, p.y - self.y);
        Vec3::new(cos * dx + sin * dy, -sin * dx + cos * dy, 0.0)
    }

    /// From the outline's own frame into the map (a direction if `point` is false).
    fn map_of(self, v: Vec3, point: bool) -> Vec3 {
        let (sin, cos) = self.yaw.sin_cos();
        let (x, y) = (cos * v.x - sin * v.y, sin * v.x + cos * v.y);
        if point {
            Vec3::new(self.x + x, self.y + y, 0.0)
        } else {
            Vec3::new(x, y, 0.0)
        }
    }

    /// Whether a disc (`centre`, `radius`, on the ground) touches the outline, and how.
    #[must_use]
    pub fn touch(&self, centre: Vec3, radius: f64) -> Option<Touch> {
        let p = self.body_of(centre);
        let near = Vec3::new(
            p.x.clamp(self.back, self.front),
            p.y.clamp(-self.half_width, self.half_width),
            0.0,
        );
        let out = p - near;
        let gap = out.length();
        if gap > 0.0 {
            if gap >= radius {
                return None;
            }
            return Some(Touch {
                normal: self.map_of(out * (1.0 / gap), false),
                depth: radius - gap,
                point: self.map_of(near, true),
            });
        }
        // The centre is inside: out through the nearest side.
        let sides = [
            (self.front - p.x, Vec3::new(1.0, 0.0, 0.0)),
            (p.x - self.back, Vec3::new(-1.0, 0.0, 0.0)),
            (self.half_width - p.y, Vec3::new(0.0, 1.0, 0.0)),
            (p.y + self.half_width, Vec3::new(0.0, -1.0, 0.0)),
        ];
        let (inside, normal) = sides
            .into_iter()
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap_or((0.0, Vec3::new(1.0, 0.0, 0.0)));
        Some(Touch {
            normal: self.map_of(normal, false),
            depth: radius + inside,
            point: self.map_of(p + normal * inside, true),
        })
    }

    /// m/s, in the map: how a point of the outline moves, the vehicle going at `speed`
    /// (forward) and turning at `yaw_rate` about `base_link`.
    #[must_use]
    pub fn velocity_at(&self, point: Vec3, speed: f64, yaw_rate: f64) -> Vec3 {
        let p = self.body_of(point);
        self.map_of(
            Vec3::new(speed - yaw_rate * p.y, yaw_rate * p.x, 0.0),
            false,
        )
    }
}

/// A pushed thing on the ground: a disc that slides when touched, and stops by friction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Slider {
    /// m, in the map: its centre.
    pub x: f64,
    /// m.
    pub y: f64,
    /// m/s, in the map.
    pub vx: f64,
    /// m/s.
    pub vy: f64,
    /// kg.
    pub mass: f64,
    /// m: its foot's half width.
    pub radius: f64,
}

impl Slider {
    /// A thing standing still at (x, y).
    #[must_use]
    pub fn at(x: f64, y: f64, mass: f64, radius: f64) -> Slider {
        Slider {
            x,
            y,
            vx: 0.0,
            vy: 0.0,
            mass,
            radius,
        }
    }

    /// m/s over the ground.
    #[must_use]
    pub fn speed(&self) -> f64 {
        self.vx.hypot(self.vy)
    }

    /// Slide on for `dt`, slowed by friction (`g` m/s² down); true if it moved.
    pub fn slide(&mut self, dt: f64, g: f64) -> bool {
        self.slide_until(dt, g, None)
    }

    /// As [`Slider::slide`], meeting what is `ahead` along its way: it goes no further than
    /// the gap, and bounces off the surface ([`RESTITUTION`]). True if it moved.
    pub fn slide_until(&mut self, dt: f64, g: f64, ahead: Option<Ahead>) -> bool {
        let v = self.speed();
        if v == 0.0 {
            return false;
        }
        let travel = v * dt;
        let (vx, vy) = (self.vx / v, self.vy / v);
        match ahead.filter(|a| a.gap < travel) {
            Some(a) => {
                let gap = a.gap.max(0.0);
                self.x += vx * gap;
                self.y += vy * gap;
                self.bounce(a.normal);
            }
            None => {
                self.x += vx * travel;
                self.y += vy * travel;
            }
        }
        let v = self.speed();
        if v == 0.0 {
            return true;
        }
        let slower = (v - FRICTION * g * dt).max(0.0);
        let k = slower / v;
        self.vx *= k;
        self.vy *= k;
        true
    }

    /// It meets a fixed surface whose normal is `normal` (either side, in the map): its
    /// speed into the surface turns back, [`RESTITUTION`] of it; along the surface it slides on.
    pub fn bounce(&mut self, normal: Vec3) {
        let flat = Vec3::new(normal.x, normal.y, 0.0);
        let length = flat.length();
        if length == 0.0 {
            return; // a floor or a ceiling: nothing to slide into
        }
        let mut n = flat * (1.0 / length);
        let mut into = self.vx * n.x + self.vy * n.y;
        if into > 0.0 {
            // The normal faced along the way: turn it to face the thing.
            n = n * -1.0;
            into = -into;
        }
        if into >= 0.0 {
            return; // moving away already
        }
        let dv = -(1.0 + RESTITUTION) * into;
        self.vx += dv * n.x;
        self.vy += dv * n.y;
    }

    /// The vehicle touches it (`touch`), its outline moving at `pushing` (m/s, in the map)
    /// there: the thing is put just outside the outline and, if they close, given the
    /// vehicle's speed along the normal and a little bounce. The vehicle is so much heavier
    /// that it feels nothing. Returns the impulse given (N·s).
    pub fn push(&mut self, touch: &Touch, pushing: Vec3) -> f64 {
        let n = touch.normal;
        self.x += n.x * touch.depth;
        self.y += n.y * touch.depth;
        let closing = (pushing.x - self.vx) * n.x + (pushing.y - self.vy) * n.y;
        if closing <= 0.0 {
            return 0.0;
        }
        let dv = (1.0 + RESTITUTION) * closing;
        self.vx += dv * n.x;
        self.vy += dv * n.y;
        self.mass * dv
    }
}

/// What a sliding thing meets on its way this step (the loop casts for it).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ahead {
    /// m it can still go before its foot's edge touches.
    pub gap: f64,
    /// The surface's unit normal, in the map (either side).
    pub normal: Vec3,
}

/// Two sliding things whose feet overlap: put apart, each by the other's share of the mass,
/// and if they close, the impulse between them ([`RESTITUTION`]). Returns it (N·s; 0 if they
/// are already parting), or `None` if they don't touch.
pub fn knock(a: &mut Slider, b: &mut Slider) -> Option<f64> {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let apart = dx.hypot(dy);
    let reach = a.radius + b.radius;
    if apart >= reach || a.mass <= 0.0 || b.mass <= 0.0 {
        return None;
    }
    // In line (one on the other): along x, any way will do.
    let (nx, ny) = if apart > 0.0 {
        (dx / apart, dy / apart)
    } else {
        (1.0, 0.0)
    };
    let (wa, wb) = (1.0 / a.mass, 1.0 / b.mass);
    let depth = reach - apart;
    a.x -= nx * depth * wa / (wa + wb);
    a.y -= ny * depth * wa / (wa + wb);
    b.x += nx * depth * wb / (wa + wb);
    b.y += ny * depth * wb / (wa + wb);
    let closing = (a.vx - b.vx) * nx + (a.vy - b.vy) * ny;
    if closing <= 0.0 {
        return Some(0.0);
    }
    let impulse = (1.0 + RESTITUTION) * closing / (wa + wb);
    a.vx -= impulse * wa * nx;
    a.vy -= impulse * wa * ny;
    b.vx += impulse * wb * nx;
    b.vy += impulse * wb * ny;
    Some(impulse)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car() -> Outline {
        // Our car's outline: 2.0 m long, 1.2 m wide, base_link 0.2 m from the rear.
        Outline {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            back: -0.2,
            front: 1.8,
            half_width: 0.6,
        }
    }

    #[test]
    fn a_cone_clear_of_the_car_is_not_touched() {
        assert!(car().touch(Vec3::new(2.0, 0.0, 0.0), 0.15).is_none());
        assert!(car().touch(Vec3::new(1.96, 0.0, 0.0), 0.15).is_none());
        assert!(car().touch(Vec3::new(0.0, 0.76, 0.0), 0.15).is_none());
    }

    #[test]
    fn a_cone_at_the_bumper_is_pushed_forward() {
        let t = car()
            .touch(Vec3::new(1.9, 0.0, 0.0), 0.15)
            .expect("touched");
        assert!((t.normal.x - 1.0).abs() < 1e-12 && t.normal.y.abs() < 1e-12);
        assert!((t.depth - 0.05).abs() < 1e-12);
        assert!((t.point.x - 1.8).abs() < 1e-12);
    }

    #[test]
    fn a_turned_car_touches_in_its_own_frame() {
        let mut c = car();
        c.yaw = std::f64::consts::FRAC_PI_2; // facing north
        let t = c.touch(Vec3::new(0.0, 1.9, 0.0), 0.15).expect("touched");
        assert!(t.normal.x.abs() < 1e-12 && (t.normal.y - 1.0).abs() < 1e-12);
        assert!(c.touch(Vec3::new(1.9, 0.0, 0.0), 0.15).is_none());
    }

    #[test]
    fn a_cone_inside_goes_out_the_nearest_side() {
        let t = car()
            .touch(Vec3::new(1.0, 0.5, 0.0), 0.15)
            .expect("touched");
        assert!((t.normal.y - 1.0).abs() < 1e-12, "{t:?}");
        assert!((t.depth - 0.25).abs() < 1e-12, "{t:?}");
    }

    #[test]
    fn a_pushed_cone_slides_and_stops_by_friction() {
        let mut cone = Slider::at(1.9, 0.0, 1.0, 0.15);
        let c = car();
        let t = c
            .touch(Vec3::new(cone.x, cone.y, 0.0), cone.radius)
            .expect("touched");
        let pushing = c.velocity_at(t.point, 2.0, 0.0);
        let impulse = cone.push(&t, pushing);
        // Out of the car, then away at the car's speed and a little more.
        assert!((cone.x - 1.95).abs() < 1e-12);
        assert!((cone.vx - 2.4).abs() < 1e-12 && cone.vy.abs() < 1e-12);
        assert!((impulse - 2.4).abs() < 1e-12);
        let mut moved = 0;
        while cone.slide(0.001, 9.81) {
            moved += 1;
            assert!(moved < 10_000, "it stops");
        }
        // v² / (2 µ g) = 2.4² / (2 · 0.5 · 9.81) = 0.587 m.
        assert!((cone.x - 1.95 - 0.587).abs() < 0.01, "slid to {}", cone.x);
        assert_eq!(cone.speed(), 0.0);
    }

    #[test]
    fn a_cone_moving_away_faster_is_not_pushed_again() {
        let mut cone = Slider::at(1.9, 0.0, 1.0, 0.15);
        cone.vx = 3.0;
        let t = car()
            .touch(Vec3::new(cone.x, cone.y, 0.0), cone.radius)
            .expect("touched");
        assert_eq!(cone.push(&t, Vec3::new(2.0, 0.0, 0.0)), 0.0);
        assert_eq!(cone.vx, 3.0);
    }

    #[test]
    fn a_sliding_cone_stops_at_a_wall_and_never_passes_it() {
        let mut cone = Slider::at(0.0, 0.0, 1.0, 0.15);
        cone.vx = 3.0;
        // A wall 0.5 m on: its face, 0.35 m from the cone's edge.
        let wall_x = 0.5;
        let mut furthest = f64::MIN;
        for _ in 0..5000 {
            let gap = wall_x - cone.x - cone.radius;
            let ahead = (cone.vx > 0.0).then_some(Ahead {
                gap,
                normal: Vec3::new(-1.0, 0.0, 0.0),
            });
            cone.slide_until(0.001, 9.81, ahead);
            furthest = furthest.max(cone.x + cone.radius);
        }
        assert!(furthest <= wall_x + 1e-12, "through to {furthest}");
        assert_eq!(cone.speed(), 0.0, "it rests");
        assert!(cone.x < 0.35, "it bounced back off: x = {}", cone.x);
    }

    #[test]
    fn a_cone_glancing_a_wall_keeps_sliding_along_it() {
        let mut cone = Slider::at(0.0, 0.0, 1.0, 0.15);
        cone.vx = 2.0;
        cone.vy = 2.0;
        // The normal given the wrong way round still bounces it off.
        cone.slide_until(
            0.01,
            9.81,
            Some(Ahead {
                gap: 0.0,
                normal: Vec3::new(0.0, 1.0, 0.0),
            }),
        );
        assert!(cone.vx > 1.9, "along the wall it goes on: {cone:?}");
        assert!(cone.vy < 0.0, "into the wall it turned back: {cone:?}");
        assert_eq!((cone.x, cone.y), (0.0, 0.0), "no further than the gap");
    }

    #[test]
    fn a_floor_ahead_bounces_nothing() {
        let mut cone = Slider::at(0.0, 0.0, 1.0, 0.15);
        cone.vx = 1.0;
        cone.bounce(Vec3::new(0.0, 0.0, 1.0));
        assert_eq!((cone.vx, cone.vy), (1.0, 0.0));
    }

    #[test]
    fn a_cone_knocks_a_cone_standing_in_its_way() {
        let mut a = Slider::at(0.0, 0.0, 1.0, 0.15);
        let mut b = Slider::at(0.25, 0.0, 1.0, 0.15);
        a.vx = 2.0;
        let impulse = knock(&mut a, &mut b).expect("they touch");
        // Put apart, half each.
        assert!((b.x - a.x - 0.3).abs() < 1e-12, "{a:?} {b:?}");
        assert!((a.x + 0.025).abs() < 1e-12);
        // Equal masses: the momentum kept, the bounce shared.
        assert!((a.vx + b.vx - 2.0).abs() < 1e-12);
        assert!((b.vx - 1.2).abs() < 1e-12 && (a.vx - 0.8).abs() < 1e-12);
        assert!((impulse - 1.2).abs() < 1e-12);
        // Parting now: a second knock gives nothing.
        assert_eq!(knock(&mut a, &mut b).unwrap_or_default(), 0.0);
    }

    #[test]
    fn cones_apart_are_not_knocked() {
        let mut a = Slider::at(0.0, 0.0, 1.0, 0.15);
        let mut b = Slider::at(0.31, 0.0, 1.0, 0.15);
        a.vx = 2.0;
        assert_eq!(knock(&mut a, &mut b), None);
        assert_eq!((a.x, b.x, a.vx, b.vx), (0.0, 0.31, 2.0, 0.0));
    }

    #[test]
    fn a_heavy_thing_barely_moves_for_a_light_one() {
        let mut light = Slider::at(0.0, 0.0, 1.0, 0.15);
        let mut heavy = Slider::at(0.29, 0.0, 49.0, 0.15);
        light.vx = 2.0;
        knock(&mut light, &mut heavy);
        assert!(heavy.vx < 0.1, "{heavy:?}");
        assert!(light.vx < 0.0, "the light one bounces back: {light:?}");
    }

    #[test]
    fn a_turning_car_sweeps_its_nose_sideways() {
        let v = car().velocity_at(Vec3::new(1.8, 0.0, 0.0), 0.0, 1.0);
        assert!(v.x.abs() < 1e-12 && (v.y - 1.8).abs() < 1e-12);
    }

    #[test]
    fn the_same_pair_within_a_second_is_one_contact() {
        let mut m = Memory::default();
        assert!(m.touch("cone-1", 0));
        assert!(!m.touch("cone-1", 500_000_000));
        assert!(m.touch("walker-1", 600_000_000), "another pair is new");
        assert!(!m.touch("cone-1", 1_400_000_000), "still pushing: the same");
        assert!(m.touch("cone-1", 2_500_000_000), "clear for a second: new");
        m.forget("cone-1");
        assert!(m.touch("cone-1", 2_600_000_000));
    }

    #[test]
    fn kinds_from_the_sdf() {
        assert_eq!(
            ModelKind::from_sdf("person_walking", true, None),
            ModelKind::Person
        );
        assert_eq!(ModelKind::from_sdf("post", true, None), ModelKind::Person);
        assert_eq!(
            ModelKind::from_sdf("cone", false, Some(1.0)),
            ModelKind::Pushed { mass: 1.0 }
        );
        assert_eq!(
            ModelKind::from_sdf("cone", true, Some(1.0)),
            ModelKind::Fixed
        );
        assert_eq!(
            ModelKind::from_sdf("car", false, Some(300.0)),
            ModelKind::Fixed
        );
        assert_eq!(
            ModelKind::from_sdf("obstacle", false, None),
            ModelKind::Fixed
        );
        assert_eq!(ModelKind::Person.contact(), ContactKind::Person);
    }
}
