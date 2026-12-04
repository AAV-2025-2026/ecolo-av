//! The views' feed in the browser: `/ws/views` (frames, `ewebsock`) and `/views/assets/`
//! (files, [`crate::assets`]), as a [`ViewFeed`]. A closed link is tried again every
//! [`RETRY_FRAMES`] frames; the views only listen, they send nothing.

use ewebsock::{WsEvent, WsMessage, WsReceiver, WsSender};
use views_wire::Frame;
use world_view::view::{Link, ViewFeed, ViewNews};

use crate::assets::Files;

/// Frames drawn between tries while the link is down (about 2 s at 60 frames a second).
pub const RETRY_FRAMES: u32 = 120;

/// `/ws/views` and `/views/assets/`.
pub struct WsFeed {
    url: String,
    origin: String,
    // Kept only so the socket stays open: the views never send.
    socket: Option<(WsSender, WsReceiver)>,
    files: Files,
    wait: u32,
}

impl WsFeed {
    /// The feed for `url` (`ws://HOST/ws/views`); `origin` (`http://HOST`) is sent on a
    /// laptop, where no browser adds it; files from `assets` (`assets/` in the browser).
    pub fn new(url: String, origin: String, assets: String) -> Self {
        Self {
            url,
            origin,
            socket: None,
            files: Files::new(assets),
            wait: 0,
        }
    }

    fn connect(&mut self) -> Option<ViewNews> {
        let options = ewebsock::Options {
            additional_headers: vec![("Origin".to_owned(), self.origin.clone())],
            ..ewebsock::Options::default()
        };
        match ewebsock::connect(&self.url, options) {
            Ok(socket) => {
                self.socket = Some(socket);
                None
            }
            Err(why) => {
                self.wait = RETRY_FRAMES;
                Some(ViewNews::Link(Link::Closed(why)))
            }
        }
    }
}

impl ViewFeed for WsFeed {
    fn label(&self) -> &'static str {
        "LIVE"
    }

    fn drain(&mut self) -> Vec<ViewNews> {
        let mut news: Vec<ViewNews> = self.files.drain().collect();
        if self.socket.is_none() {
            if self.wait > 0 {
                self.wait -= 1;
                return news;
            }
            news.extend(self.connect());
        }
        let mut closed = None;
        if let Some((_, rx)) = &self.socket {
            while let Some(event) = rx.try_recv() {
                match event {
                    WsEvent::Opened => news.push(ViewNews::Link(Link::Open)),
                    WsEvent::Message(WsMessage::Text(text)) => match Frame::from_text(&text) {
                        Ok(frame) => news.push(ViewNews::Frame(frame)),
                        Err(why) => bevy::log::warn!("/ws/views: {why}"),
                    },
                    WsEvent::Message(WsMessage::Binary(bytes)) => {
                        match Frame::from_binary(&bytes) {
                            Ok(frame) => news.push(ViewNews::Frame(frame)),
                            Err(why) => bevy::log::warn!("/ws/views: {why}"),
                        }
                    }
                    WsEvent::Message(_) => {}
                    WsEvent::Error(why) => closed = Some(why),
                    WsEvent::Closed => closed = Some("closed by aav_web".to_owned()),
                }
            }
        }
        if let Some(why) = closed {
            self.socket = None;
            self.wait = RETRY_FRAMES;
            news.push(ViewNews::Link(Link::Closed(why)));
        }
        news
    }

    fn fetch(&mut self, path: &str) {
        self.files.fetch(path);
    }
}
