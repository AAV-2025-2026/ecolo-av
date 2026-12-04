//! The campus model's files, over HTTP (`/views/assets/`, `aav_web --views-assets`): each
//! file asked for once, its bytes handed back as a [`ViewNews::File`]. In the browser a
//! `fetch` (relative to the page, so `assets/<path>` is `/views/assets/<path>`); on a laptop
//! a thread per request (`ehttp`).

use std::sync::mpsc::{self, Receiver, Sender};

use world_view::view::ViewNews;

/// The files asked for, and their answers as they come.
pub struct Files {
    base: String,
    tx: Sender<ViewNews>,
    rx: Receiver<ViewNews>,
}

impl Files {
    /// Files under `base`: `assets/` in the browser (the page's own `/views/`).
    pub fn new(base: impl Into<String>) -> Self {
        let (tx, rx) = mpsc::channel();
        Self {
            base: base.into(),
            tx,
            rx,
        }
    }

    /// Ask for one file; its answer comes through [`Self::drain`].
    pub fn fetch(&self, path: &str) {
        let tx = self.tx.clone();
        let path = path.to_owned();
        let request = ehttp::Request::get(format!("{}{path}", self.base));
        ehttp::fetch(request, move |answer| {
            let bytes = match answer {
                Ok(r) if r.ok => Ok(r.bytes),
                Ok(r) => Err(format!("{} {}", r.status, r.status_text)),
                Err(why) => Err(why),
            };
            // The views closed: nobody to tell.
            let _ = tx.send(ViewNews::File { path, bytes });
        });
    }

    /// The answers since the last call.
    pub fn drain(&self) -> impl Iterator<Item = ViewNews> + '_ {
        self.rx.try_iter()
    }
}
