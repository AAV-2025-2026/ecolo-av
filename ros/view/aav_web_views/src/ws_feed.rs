//! The views' feed in the browser: one car's frames (`ewebsock`) and `/views/assets/`
//! (files, [`crate::assets`]), as a [`ViewFeed`]. A closed link is tried again every
//! [`RETRY_FRAMES`] frames. The views only watch: what they send on the socket (views-wire's
//! `Ask`: `attach`, `detach`, `cameras`) changes only what `aav_web` subscribes to.
//!
//! Which car (the screens in the browser, step 2): the page's `?car=<id>` names it, and the
//! socket is `/ws/car/<id>` (the loader puts the server's default car in the address when
//! it has none; `/ws/views` went in step 4). The page that holds this one in its Views tab
//! sends `{"car":"62"}` by `postMessage` when its car picker changes (same origin only):
//! the socket closes and opens again on the new car, with no reload. While the browser's
//! tab is hidden the socket stays closed (R2: a hidden tab costs nothing), after a `detach`;
//! shown again, it opens and gets the latest of each frame first, and attaches again if it was.
//!
//! **Attach** (step 4): the views' ATTACH button, or `#attach` in the address, asks for the
//! car's lidar, its voxels, the cameras ticked (`#cameras=front_left,front_right`) and the
//! info pages' rows. Each new socket says it again: `cameras`, then `attach`.

use std::{cell::RefCell, rc::Rc};

use ewebsock::{WsEvent, WsMessage, WsReceiver, WsSender};
use views_wire::{Ask, Frame};
use world_view::view::{Link, ViewFeed, ViewNews};

use crate::assets::Files;

/// Frames drawn between tries while the link is down (about 2 s at 60 frames a second).
pub const RETRY_FRAMES: u32 = 120;

/// The socket, shared with the page's listeners (they close it).
type Socket = Rc<RefCell<Option<(WsSender, WsReceiver)>>>;

/// What the page's listeners and the ATTACH panel change: the car asked for, whether the
/// tab is hidden, and whether to attach and to which cameras.
#[derive(Debug, Default)]
pub struct Wanted {
    /// The car's id (`61`); `None`: no socket (no car picked).
    car: Option<String>,
    /// The car changed since the last frame: say so, then connect to it.
    switched: bool,
    /// The browser's tab is hidden: no socket.
    hidden: bool,
    /// Attach: the lidar, the voxels, the cameras, the info pages' rows.
    pub attach: bool,
    /// The cameras to send while attached.
    pub cameras: Vec<String>,
    /// What this socket was last told: (attached, cameras); `None`: nothing yet.
    told: Option<(bool, Vec<String>)>,
    /// The socket is open (its `Opened` came): messages may go.
    open: bool,
    /// A car was picked: the camera rides with it (taken by `camera::fly`).
    pub ride: bool,
}

impl Wanted {
    /// Another car (the views' own camera panel, or the page's picker): the socket closes
    /// and opens again on it. Whether it was another.
    pub fn pick(&mut self, car: &str) -> bool {
        let Some(car) = car_id(car) else {
            return false;
        };
        if self.car.as_deref() == Some(car.as_str()) {
            return false;
        }
        self.car = Some(car);
        self.switched = true;
        self.ride = true;
        true
    }

    /// The car the socket is for.
    #[must_use]
    pub fn car(&self) -> Option<&str> {
        self.car.as_deref()
    }
}

/// The attach switches, shared with the views' panel (`main.rs`).
pub type Attach = Rc<RefCell<Wanted>>;

/// What to say on the socket so it knows what is wanted now, given what it was told.
#[must_use]
pub fn to_say(told: Option<&(bool, Vec<String>)>, attach: bool, cameras: &[String]) -> Vec<Ask> {
    let mut out = Vec::new();
    let (was_attached, was_cameras) = told.map_or((false, None), |(a, c)| (*a, Some(c)));
    if was_cameras.is_none_or(|c| c.as_slice() != cameras) && (attach || was_cameras.is_some()) {
        out.push(Ask::Cameras {
            list: cameras.to_vec(),
        });
    }
    match (was_attached, attach) {
        (false, true) => out.push(Ask::Attach),
        (true, false) => out.push(Ask::Detach),
        _ => {}
    }
    out
}

/// One car's frames and `/views/assets/`.
pub struct WsFeed {
    /// `ws://HOST` (or `wss://`).
    base: String,
    origin: String,
    socket: Socket,
    wanted: Rc<RefCell<Wanted>>,
    files: Files,
    wait: u32,
}

/// The socket's address for a car: `/ws/car/<id>`.
#[must_use]
pub fn socket_url(base: &str, car: &str) -> String {
    format!("{base}/ws/car/{}", car.replace('@', "%40"))
}

/// A car id as the page may give it: digits, then `@` and a computer's name at most
/// (`61`, `61@bens-mbp`); anything else is ignored.
#[must_use]
pub fn car_id(text: &str) -> Option<String> {
    let (domain, from) = match text.split_once('@') {
        Some((d, f)) => (d, Some(f)),
        None => (text, None),
    };
    let fine_domain =
        !domain.is_empty() && domain.len() <= 3 && domain.bytes().all(|b| b.is_ascii_digit());
    let fine_from = from.is_none_or(|f| {
        !f.is_empty()
            && f.len() <= 64
            && f.bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'.')
    });
    (fine_domain && fine_from).then(|| text.to_owned())
}

impl WsFeed {
    /// The feed for `base` (`ws://HOST`) and the car `car` (`?car=`); `origin`
    /// (`http://HOST`) is sent on a laptop, where no browser adds it; files from `assets`
    /// (`assets/` in the browser).
    pub fn new(
        base: String,
        origin: String,
        assets: String,
        car: Option<String>,
        attach: bool,
        cameras: Vec<String>,
    ) -> Self {
        let files = Files::new(assets, origin.as_str());
        let feed = Self {
            base,
            origin,
            socket: Rc::default(),
            wanted: Rc::new(RefCell::new(Wanted {
                car,
                attach,
                cameras,
                ..Wanted::default()
            })),
            files,
            wait: 0,
        };
        #[cfg(target_arch = "wasm32")]
        listen(&feed.wanted, &feed.socket);
        feed
    }

    /// The attach switches, for the views' panel.
    #[must_use]
    pub fn attach(&self) -> Attach {
        Rc::clone(&self.wanted)
    }

    fn connect(&mut self) -> Option<ViewNews> {
        let options = ewebsock::Options {
            additional_headers: vec![("Origin".to_owned(), self.origin.clone())],
            ..ewebsock::Options::default()
        };
        let Some(car) = self.wanted.borrow().car.clone() else {
            self.wait = RETRY_FRAMES;
            return Some(ViewNews::Link(Link::Closed("no car picked".to_owned())));
        };
        let url = socket_url(&self.base, &car);
        match ewebsock::connect(&url, options) {
            Ok(socket) => {
                *self.socket.borrow_mut() = Some(socket);
                let mut w = self.wanted.borrow_mut();
                w.told = None;
                w.open = false;
                None
            }
            Err(why) => {
                self.wait = RETRY_FRAMES;
                Some(ViewNews::Link(Link::Closed(why)))
            }
        }
    }
}

/// The page's two listeners: its car picker's message, and the tab hidden or shown. Each
/// closes the socket; the next frame opens the one wanted.
#[cfg(target_arch = "wasm32")]
fn listen(wanted: &Rc<RefCell<Wanted>>, socket: &Socket) {
    use wasm_bindgen::{closure::Closure, JsCast as _};
    let Some(window) = web_sys::window() else {
        return;
    };
    let own_origin = window.location().origin().ok();
    {
        let (wanted, socket) = (Rc::clone(wanted), Rc::clone(socket));
        let on_message = Closure::<dyn FnMut(web_sys::MessageEvent)>::new(
            move |event: web_sys::MessageEvent| {
                if own_origin.as_deref() != Some(event.origin().as_str()) {
                    return;
                }
                // {"attach": true|false}: the page around (or a check) attaches or detaches.
                let attach = js_sys::Reflect::get(&event.data(), &"attach".into())
                    .ok()
                    .and_then(|v| v.as_bool());
                if let Some(attach) = attach {
                    wanted.borrow_mut().attach = attach;
                }
                let text = |key: &str| {
                    js_sys::Reflect::get(&event.data(), &key.into())
                        .ok()
                        .and_then(|v| v.as_string())
                        .and_then(|id| car_id(&id))
                };
                // {"car": "62"}: the page's picker. {"ride": "62"}: the views' own pick (the
                // camera panel's way, for the checks): the page around is told too.
                let (car, ours) = match (text("car"), text("ride")) {
                    (Some(car), _) => (car, false),
                    (None, Some(car)) => (car, true),
                    (None, None) => return,
                };
                if wanted.borrow_mut().pick(&car) {
                    socket.borrow_mut().take();
                    if ours {
                        crate::camera::tell_page(&car);
                    }
                }
            },
        );
        let _ =
            window.add_event_listener_with_callback("message", on_message.as_ref().unchecked_ref());
        on_message.forget();
    }
    let Some(document) = window.document() else {
        return;
    };
    wanted.borrow_mut().hidden = document.hidden();
    let (wanted, socket) = (Rc::clone(wanted), Rc::clone(socket));
    let page = document.clone();
    let on_visibility = Closure::<dyn FnMut()>::new(move || {
        let hidden = page.hidden();
        wanted.borrow_mut().hidden = hidden;
        if hidden {
            // Detach first (closing does the same on the server; this says it at once).
            if let Some((tx, _)) = socket.borrow_mut().as_mut() {
                tx.send(WsMessage::Text(Ask::Detach.to_text()));
            }
            socket.borrow_mut().take();
        }
    });
    let _ = document.add_event_listener_with_callback(
        "visibilitychange",
        on_visibility.as_ref().unchecked_ref(),
    );
    on_visibility.forget();
}

impl ViewFeed for WsFeed {
    fn label(&self) -> &'static str {
        "LIVE"
    }

    fn drain(&mut self) -> Vec<ViewNews> {
        let mut news: Vec<ViewNews> = self.files.drain().collect();
        let (switched, hidden) = {
            let mut w = self.wanted.borrow_mut();
            let switched = std::mem::take(&mut w.switched).then(|| w.car.clone());
            (switched, w.hidden)
        };
        if let Some(car) = switched {
            // The last car's socket goes (the page's listener closed it already).
            self.socket.borrow_mut().take();
            self.wait = 0;
            news.push(ViewNews::Link(Link::Closed(format!(
                "switching to car {}",
                car.unwrap_or_default()
            ))));
        }
        if hidden {
            return news;
        }
        if self.socket.borrow().is_none() {
            if self.wait > 0 {
                self.wait -= 1;
                return news;
            }
            news.extend(self.connect());
        }
        let mut closed = None;
        if let Some((_, rx)) = self.socket.borrow().as_ref() {
            while let Some(event) = rx.try_recv() {
                match event {
                    WsEvent::Opened => {
                        self.wanted.borrow_mut().open = true;
                        news.push(ViewNews::Link(Link::Open));
                    }
                    WsEvent::Message(WsMessage::Text(text)) => match Frame::from_text(&text) {
                        Ok(frame) => news.push(ViewNews::Frame(frame)),
                        Err(why) => bevy::log::warn!("the views' socket: {why}"),
                    },
                    WsEvent::Message(WsMessage::Binary(bytes)) => {
                        match Frame::from_binary(&bytes) {
                            Ok(frame) => news.push(ViewNews::Frame(frame)),
                            Err(why) => bevy::log::warn!("the views' socket: {why}"),
                        }
                    }
                    WsEvent::Message(_) => {}
                    WsEvent::Error(why) => closed = Some(why),
                    WsEvent::Closed => closed = Some("closed by aav_web".to_owned()),
                }
            }
        }
        // Say what is wanted, once the socket is open and when it changes.
        {
            let mut w = self.wanted.borrow_mut();
            if w.open {
                let say = to_say(w.told.as_ref(), w.attach, &w.cameras);
                if !say.is_empty() {
                    if let Some((tx, _)) = self.socket.borrow_mut().as_mut() {
                        for ask in say {
                            tx.send(WsMessage::Text(ask.to_text()));
                        }
                    }
                    w.told = Some((w.attach, w.cameras.clone()));
                }
            }
        }
        if let Some(why) = closed {
            self.wanted.borrow_mut().open = false;
            self.socket.borrow_mut().take();
            self.wait = RETRY_FRAMES;
            news.push(ViewNews::Link(Link::Closed(why)));
        }
        news
    }

    fn fetch(&mut self, path: &str) {
        self.files.fetch(path);
    }

    fn cancel(&mut self, path: &str) {
        self.files.cancel(path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_car_has_its_own_socket() {
        assert_eq!(socket_url("ws://h:8780", "61"), "ws://h:8780/ws/car/61");
        assert_eq!(
            socket_url("wss://h", "61@bens-mbp"),
            "wss://h/ws/car/61%40bens-mbp"
        );
    }

    #[test]
    fn a_socket_is_told_cameras_then_attach_and_only_changes() {
        let cams = vec!["front_left".to_owned()];
        // A new socket, not attached: nothing to say.
        assert!(to_say(None, false, &cams).is_empty());
        // Attach: the cameras first, then attach.
        assert_eq!(
            to_say(None, true, &cams),
            vec![Ask::Cameras { list: cams.clone() }, Ask::Attach]
        );
        let told = (true, cams.clone());
        assert!(to_say(Some(&told), true, &cams).is_empty(), "no change");
        assert_eq!(
            to_say(Some(&told), true, &[]),
            vec![Ask::Cameras { list: Vec::new() }]
        );
        assert_eq!(to_say(Some(&told), false, &cams), vec![Ask::Detach]);
    }

    #[test]
    fn another_car_is_picked_once() {
        let mut w = Wanted {
            car: Some("61".to_owned()),
            ..Wanted::default()
        };
        assert!(!w.pick("61"), "the same car");
        assert!(!w.pick("<script>"), "not a car id");
        assert!(w.pick("62"));
        assert_eq!((w.car(), w.switched, w.ride), (Some("62"), true, true));
    }

    #[test]
    fn only_a_car_id_is_taken() {
        for good in ["42", "61", "140", "61@bens-mbp", "61@aav-orin.local"] {
            assert_eq!(car_id(good).as_deref(), Some(good));
        }
        for bad in [
            "", "x", "1234", "61@", "61/../x", "61@a b", "@x", "<script>",
        ] {
            assert_eq!(car_id(bad), None, "{bad}");
        }
    }
}
