//! The views' feed in the browser: one car's frames (`ewebsock`) and `/views/assets/`
//! (files, [`crate::assets`]), as a [`ViewFeed`]. A closed link is tried again every
//! [`RETRY_FRAMES`] frames; the views only listen, they send nothing.
//!
//! Which car (the screens in the browser, step 2): the page's `?car=<id>` names it, and the
//! socket is `/ws/car/<id>`; without one, `/ws/views` (the server's own car, as before). The
//! page that holds this one in its Views tab sends `{"car":"62"}` by `postMessage` when its
//! car picker changes (same origin only): the socket closes and opens again on the new car,
//! with no reload. While the browser's tab is hidden the socket stays closed (R2: a hidden
//! tab costs nothing); shown again, it opens and gets the latest of each frame first.

use std::{cell::RefCell, rc::Rc};

use ewebsock::{WsEvent, WsMessage, WsReceiver, WsSender};
use views_wire::Frame;
use world_view::view::{Link, ViewFeed, ViewNews};

use crate::assets::Files;

/// Frames drawn between tries while the link is down (about 2 s at 60 frames a second).
pub const RETRY_FRAMES: u32 = 120;

/// The socket, shared with the page's listeners (they close it).
type Socket = Rc<RefCell<Option<(WsSender, WsReceiver)>>>;

/// What the page's listeners change: the car asked for, and whether the tab is hidden.
#[derive(Debug, Default)]
struct Wanted {
    /// The car's id (`61`); `None`: `/ws/views`.
    car: Option<String>,
    /// The car changed since the last frame: say so, then connect to it.
    switched: bool,
    /// The browser's tab is hidden: no socket.
    hidden: bool,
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

/// The socket's address for a car: `/ws/car/<id>`, or `/ws/views` without one.
#[must_use]
pub fn socket_url(base: &str, car: Option<&str>) -> String {
    match car {
        Some(id) => format!("{base}/ws/car/{}", id.replace('@', "%40")),
        None => format!("{base}/ws/views"),
    }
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
    pub fn new(base: String, origin: String, assets: String, car: Option<String>) -> Self {
        let files = Files::new(assets, origin.as_str());
        let feed = Self {
            base,
            origin,
            socket: Rc::default(),
            wanted: Rc::new(RefCell::new(Wanted {
                car,
                ..Wanted::default()
            })),
            files,
            wait: 0,
        };
        #[cfg(target_arch = "wasm32")]
        listen(&feed.wanted, &feed.socket);
        feed
    }

    fn connect(&mut self) -> Option<ViewNews> {
        let options = ewebsock::Options {
            additional_headers: vec![("Origin".to_owned(), self.origin.clone())],
            ..ewebsock::Options::default()
        };
        let url = socket_url(&self.base, self.wanted.borrow().car.as_deref());
        match ewebsock::connect(&url, options) {
            Ok(socket) => {
                *self.socket.borrow_mut() = Some(socket);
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
                let car = js_sys::Reflect::get(&event.data(), &"car".into())
                    .ok()
                    .and_then(|v| v.as_string())
                    .and_then(|id| car_id(&id));
                let Some(car) = car else {
                    return;
                };
                let mut w = wanted.borrow_mut();
                if w.car.as_deref() != Some(car.as_str()) {
                    w.car = Some(car);
                    w.switched = true;
                    socket.borrow_mut().take();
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
                    WsEvent::Opened => news.push(ViewNews::Link(Link::Open)),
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
        if let Some(why) = closed {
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
        assert_eq!(socket_url("ws://h:8780", None), "ws://h:8780/ws/views");
        assert_eq!(
            socket_url("ws://h:8780", Some("61")),
            "ws://h:8780/ws/car/61"
        );
        assert_eq!(
            socket_url("wss://h", Some("61@bens-mbp")),
            "wss://h/ws/car/61%40bens-mbp"
        );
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
