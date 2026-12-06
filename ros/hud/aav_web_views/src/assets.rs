//! The views' files over HTTP: `/views/assets/` (`aav_web --views-assets`), and from the
//! server's root a path starting with `/` (`/api/maps`, `/maps/...`: `aav_web --maps`, the
//! screens in the browser, step 3). Each file asked for once, its bytes handed back as a
//! [`ViewNews::File`].
//!
//! | Where | How | Cancel (a chunk that left every ring) |
//! |---|---|---|
//! | the browser | its own `fetch` (`web-sys`), each with an `AbortController` (R13: `ehttp` can't abort) | `abort()`: the request stops, its bytes never come |
//! | a laptop | `ehttp`, a thread per request | the answer is dropped when it comes |

use std::sync::mpsc::{self, Receiver, Sender};

use world_view::view::ViewNews;

/// The files asked for, and their answers as they come.
pub struct Files {
    /// For a path under `/views/assets/`: `assets/` in the browser (relative to the page).
    base: String,
    /// For a path from the server's root: empty in the browser (the page's own origin).
    root: String,
    tx: Sender<ViewNews>,
    rx: Receiver<ViewNews>,
    /// The requests out, each with its controller (the browser).
    #[cfg(target_arch = "wasm32")]
    out: std::rc::Rc<
        std::cell::RefCell<std::collections::HashMap<String, Option<web_sys::AbortController>>>,
    >,
    /// The requests cancelled whose answers haven't come (a laptop).
    #[cfg(not(target_arch = "wasm32"))]
    cancelled: std::sync::Arc<std::sync::Mutex<std::collections::HashSet<String>>>,
}

impl Files {
    /// Files under `base` (`assets/` in the browser) and from `root` (`""` in the browser,
    /// `http://HOST` on a laptop).
    pub fn new(base: impl Into<String>, root: impl Into<String>) -> Self {
        let (tx, rx) = mpsc::channel();
        Self {
            base: base.into(),
            root: root.into(),
            tx,
            rx,
            #[cfg(target_arch = "wasm32")]
            out: std::rc::Rc::default(),
            #[cfg(not(target_arch = "wasm32"))]
            cancelled: std::sync::Arc::default(),
        }
    }

    /// A path's address.
    fn url(&self, path: &str) -> String {
        if path.starts_with('/') {
            format!("{}{path}", self.root)
        } else {
            format!("{}{path}", self.base)
        }
    }

    /// Ask for one file; its answer comes through [`Self::drain`], unless cancelled.
    #[cfg(target_arch = "wasm32")]
    pub fn fetch(&self, path: &str) {
        use wasm_bindgen::JsCast as _;
        use wasm_bindgen_futures::JsFuture;
        let Some(window) = web_sys::window() else {
            let _ = self.tx.send(ViewNews::File {
                path: path.to_owned(),
                bytes: Err("no window".to_owned()),
            });
            return;
        };
        let controller = web_sys::AbortController::new().ok();
        let init = web_sys::RequestInit::new();
        if let Some(c) = &controller {
            init.set_signal(Some(&c.signal()));
        }
        let promise = window.fetch_with_str_and_init(&self.url(path), &init);
        self.out.borrow_mut().insert(path.to_owned(), controller);
        let (tx, out, path) = (
            self.tx.clone(),
            std::rc::Rc::clone(&self.out),
            path.to_owned(),
        );
        let said = |e: wasm_bindgen::JsValue| {
            e.as_string()
                .or_else(|| {
                    js_sys::Reflect::get(&e, &"message".into())
                        .ok()
                        .and_then(|m| m.as_string())
                })
                .unwrap_or_else(|| "the request failed".to_owned())
        };
        wasm_bindgen_futures::spawn_local(async move {
            let answer = async {
                let response: web_sys::Response = JsFuture::from(promise)
                    .await
                    .map_err(said)?
                    .dyn_into()
                    .map_err(said)?;
                if !response.ok() {
                    return Err(format!("{} {}", response.status(), response.status_text()));
                }
                let buffer = JsFuture::from(response.array_buffer().map_err(said)?)
                    .await
                    .map_err(said)?;
                Ok(js_sys::Uint8Array::new(&buffer).to_vec())
            }
            .await;
            // Cancelled meanwhile: nobody wants it.
            if out.borrow_mut().remove(&path).is_none() {
                return;
            }
            let _ = tx.send(ViewNews::File {
                path,
                bytes: answer,
            });
        });
    }

    /// Ask for one file; its answer comes through [`Self::drain`], unless cancelled.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn fetch(&self, path: &str) {
        let tx = self.tx.clone();
        let cancelled = std::sync::Arc::clone(&self.cancelled);
        let path = path.to_owned();
        let request = ehttp::Request::get(self.url(&path));
        ehttp::fetch(request, move |answer| {
            if cancelled
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .remove(&path)
            {
                return;
            }
            let bytes = match answer {
                Ok(r) if r.ok => Ok(r.bytes),
                Ok(r) => Err(format!("{} {}", r.status, r.status_text)),
                Err(why) => Err(why),
            };
            // The views closed: nobody to tell.
            let _ = tx.send(ViewNews::File { path, bytes });
        });
    }

    /// Stop a request: the browser aborts it; its answer is never handed back.
    #[cfg(target_arch = "wasm32")]
    pub fn cancel(&self, path: &str) {
        if let Some(Some(controller)) = self.out.borrow_mut().remove(path) {
            controller.abort();
        }
    }

    /// Stop a request: its answer is dropped when it comes.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn cancel(&self, path: &str) {
        self.cancelled
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .insert(path.to_owned());
    }

    /// The answers since the last call.
    pub fn drain(&self) -> impl Iterator<Item = ViewNews> + '_ {
        self.rx.try_iter()
    }
}
