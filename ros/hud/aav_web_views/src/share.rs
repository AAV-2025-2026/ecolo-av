//! The world's eye, shared between the views' instances (the screens in the browser,
//! step 5: each window is its own instance of this app). Ben, 5 Dec: the cubes view looks
//! "the same camera angle" as the world. The world instance says where its eye is, each
//! frame, on a `BroadcastChannel` (`aav-views-eye`: this page's origin only, every tab and
//! frame of it); the debug and map instances follow it while it is fresh ([`FRESH_S`]) and
//! names their car, else they follow the car themselves.
//!
//! The words on the channel (one line, so no JSON reader is needed):
//! `eye <sender> <car> <from x,y,z> <to x,y,z> <ground x,y> <yaw>`, metres and radians in the
//! map frame (ROS's axes).

use std::{cell::RefCell, rc::Rc};

use bevy::prelude::*;

/// The channel's name.
pub const CHANNEL: &str = "aav-views-eye";

/// How old a heard eye may be and still be followed, seconds.
pub const FRESH_S: f64 = 0.5;

/// One instance's eye, as said on the channel.
#[derive(Clone, Debug, PartialEq)]
pub struct SharedEye {
    /// Which instance said it (a number it picked at start).
    pub sender: u32,
    /// The car it rides with (`61`), or `-` for none.
    pub car: String,
    /// The eye and the point it looks at (m, map, z up).
    pub from: Vec3,
    pub to: Vec3,
    /// The ground point the views are about (m, map).
    pub ground: Vec2,
    /// The way it faces (rad, from east).
    pub yaw: f32,
}

impl SharedEye {
    /// As said on the channel.
    #[must_use]
    pub fn to_text(&self) -> String {
        format!(
            "eye {} {} {:.3},{:.3},{:.3} {:.3},{:.3},{:.3} {:.3},{:.3} {:.4}",
            self.sender,
            self.car,
            self.from.x,
            self.from.y,
            self.from.z,
            self.to.x,
            self.to.y,
            self.to.z,
            self.ground.x,
            self.ground.y,
            self.yaw
        )
    }

    /// One line heard; `None` for anything else.
    #[must_use]
    pub fn from_text(text: &str) -> Option<Self> {
        let mut words = text.split(' ');
        if words.next()? != "eye" {
            return None;
        }
        let sender = words.next()?.parse().ok()?;
        let car = crate::ws_feed::car_id(words.next()?).unwrap_or_else(|| "-".to_owned());
        let numbers = |word: Option<&str>| -> Option<Vec<f32>> {
            word?
                .split(',')
                .map(|n| n.parse::<f32>().ok().filter(|v| v.is_finite()))
                .collect()
        };
        let from = numbers(words.next())?;
        let to = numbers(words.next())?;
        let ground = numbers(words.next())?;
        let yaw = words
            .next()?
            .parse::<f32>()
            .ok()
            .filter(|v| v.is_finite())?;
        if from.len() != 3 || to.len() != 3 || ground.len() != 2 || words.next().is_some() {
            return None;
        }
        Some(Self {
            sender,
            car,
            from: Vec3::new(from[0], from[1], from[2]),
            to: Vec3::new(to[0], to[1], to[2]),
            ground: Vec2::new(ground[0], ground[1]),
            yaw,
        })
    }
}

/// The last eye heard, and when (seconds, the page's clock).
#[derive(Debug, Default)]
pub struct Heard {
    eye: Option<(SharedEye, f64)>,
}

impl Heard {
    /// An eye heard at `now`: kept if it is from the sender followed, or that one has gone
    /// quiet (two world views on one page: the first keeps the lead).
    pub fn hear(&mut self, eye: SharedEye, now: f64) {
        let keep = self
            .eye
            .as_ref()
            .is_none_or(|(e, at)| e.sender == eye.sender || now - at > 2.0 * FRESH_S);
        if keep {
            self.eye = Some((eye, now));
        }
    }

    /// The eye to follow at `now`, for the car `car`: fresh, and the same car.
    #[must_use]
    pub fn fresh(&self, car: Option<&str>, now: f64) -> Option<&SharedEye> {
        let (eye, at) = self.eye.as_ref()?;
        let same = car.unwrap_or("-") == eye.car;
        (same && now - at <= FRESH_S).then_some(eye)
    }
}

/// The channel: says this instance's eye, and keeps the last one heard.
pub struct Share {
    me: u32,
    heard: Rc<RefCell<Heard>>,
    #[cfg(target_arch = "wasm32")]
    channel: Option<web_sys::BroadcastChannel>,
}

/// The page's clock, seconds (the same for every instance on one computer).
#[must_use]
pub fn now() -> f64 {
    #[cfg(target_arch = "wasm32")]
    {
        js_sys::Date::now() / 1000.0
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0.0, |d| d.as_secs_f64())
    }
}

impl Share {
    /// Opens the channel; `listen`: keep what is heard (the debug and map instances).
    #[must_use]
    pub fn open(listen: bool) -> Self {
        let me = (now() * 1000.0) as u64 as u32 ^ 0x5a5a_1234;
        let heard = Rc::new(RefCell::new(Heard::default()));
        #[cfg(target_arch = "wasm32")]
        {
            use wasm_bindgen::{closure::Closure, JsCast as _};
            let channel = web_sys::BroadcastChannel::new(CHANNEL).ok();
            if let (Some(channel), true) = (&channel, listen) {
                let kept = Rc::clone(&heard);
                let on_message = Closure::<dyn FnMut(web_sys::MessageEvent)>::new(
                    move |event: web_sys::MessageEvent| {
                        if let Some(eye) = event
                            .data()
                            .as_string()
                            .and_then(|t| SharedEye::from_text(&t))
                        {
                            kept.borrow_mut().hear(eye, now());
                        }
                    },
                );
                channel.set_onmessage(Some(on_message.as_ref().unchecked_ref()));
                on_message.forget();
            }
            Self { me, heard, channel }
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let _ = listen;
            Self { me, heard }
        }
    }

    /// Says this instance's eye.
    pub fn tell(&self, mut eye: SharedEye) {
        eye.sender = self.me;
        #[cfg(target_arch = "wasm32")]
        if let Some(channel) = &self.channel {
            let _ = channel.post_message(&eye.to_text().into());
        }
        #[cfg(not(target_arch = "wasm32"))]
        let _ = eye;
    }

    /// The eye to follow now for `car`, if one is fresh.
    #[must_use]
    pub fn fresh(&self, car: Option<&str>) -> Option<SharedEye> {
        self.heard.borrow().fresh(car, now()).cloned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn eye(sender: u32, car: &str) -> SharedEye {
        SharedEye {
            sender,
            car: car.to_owned(),
            from: Vec3::new(1.5, -2.25, 7.0),
            to: Vec3::new(10.0, 0.5, 0.0),
            ground: Vec2::new(3.0, -4.0),
            yaw: 0.75,
        }
    }

    #[test]
    fn an_eye_goes_through_the_channel_as_it_was() {
        let e = eye(7, "61");
        assert_eq!(SharedEye::from_text(&e.to_text()), Some(e));
        let none = eye(8, "-");
        assert_eq!(SharedEye::from_text(&none.to_text()), Some(none));
        for bad in [
            "",
            "eye",
            "ear 1 61 0,0,0 0,0,0 0,0 0",
            "eye 1 61 0,0 0,0,0 0,0 0",
            "eye 1 61 0,0,0 0,0,0 0,0 NaN",
            "eye 1 61 0,0,0 0,0,0 0,0 0 extra",
        ] {
            assert_eq!(SharedEye::from_text(bad), None, "{bad}");
        }
    }

    #[test]
    fn only_a_fresh_eye_on_the_same_car_is_followed() {
        let mut heard = Heard::default();
        assert!(heard.fresh(Some("61"), 0.0).is_none());
        heard.hear(eye(1, "61"), 10.0);
        assert!(heard.fresh(Some("61"), 10.2).is_some());
        assert!(heard.fresh(Some("62"), 10.2).is_none(), "another car");
        assert!(
            heard.fresh(Some("61"), 10.0 + FRESH_S + 0.1).is_none(),
            "stale"
        );
        // A second world view: the first keeps the lead while it speaks.
        heard.hear(eye(2, "62"), 10.3);
        assert_eq!(heard.fresh(Some("61"), 10.3).map(|e| e.sender), Some(1));
        heard.hear(eye(2, "62"), 12.0);
        assert_eq!(heard.fresh(Some("62"), 12.0).map(|e| e.sender), Some(2));
    }
}
