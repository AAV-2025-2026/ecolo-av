//! The views' files over HTTP: `/views/assets/` (`aav_web --views-assets`), and from the
//! server's root a path starting with `/` (`/api/maps`, `/maps/...`: `aav_web --maps`, the
//! screens in the browser, step 3). Each file asked for once, its bytes handed back as a
//! [`ViewNews::File`].
//!
//! A path may end in `#bytes=A-B`: only that part of the file (an HTTP `Range`; the MAP
//! view reads a 41 MB street map so). Any other `#...` only tells two askers apart.
//!
//! | Where | How | Cancel (a chunk that left every ring) |
//! |---|---|---|
//! | the browser | its own `fetch` (`web-sys`), each with an `AbortController` (R13: `ehttp` can't abort) | `abort()`: the request stops, its bytes never come |
//! | a laptop | `ehttp`, a thread per request | the answer is dropped when it comes |

use std::sync::mpsc::{self, Receiver, Sender};

use world_view::{campus_map::part_of, view::ViewNews};

/// What to ask the server for a path: its address with no fragment, and the `Range`.
fn asked(path: &str) -> (&str, Option<String>) {
    let (file, part) = part_of(path);
    let range = part.map(|(from, to)| format!("bytes={from}-{}", to.saturating_sub(1)));
    (file, range)
}

/// The part asked for, when a server sent the whole file instead (status 200).
fn cut(path: &str, partial: bool, bytes: Vec<u8>) -> Vec<u8> {
    match part_of(path).1 {
        Some((from, to)) if !partial => {
            let end = (to as usize).min(bytes.len());
            bytes.get(from as usize..end).unwrap_or_default().to_vec()
        }
        _ => bytes,
    }
}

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
        let (address, range) = asked(path);
        if let Some(range) = range {
            let headers = js_sys::Object::new();
            let _ = js_sys::Reflect::set(&headers, &"Range".into(), &range.into());
            init.set_headers(&headers);
        }
        let promise = window.fetch_with_str_and_init(&self.url(address), &init);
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
                let bytes = js_sys::Uint8Array::new(&buffer).to_vec();
                Ok(cut(&path, response.status() == 206, bytes))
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
        let (address, range) = asked(&path);
        let mut request = ehttp::Request::get(self.url(address));
        if let Some(range) = range {
            request.headers.insert("Range", range);
        }
        ehttp::fetch(request, move |answer| {
            if cancelled
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner)
                .remove(&path)
            {
                return;
            }
            let bytes = match answer {
                Ok(r) if r.ok => Ok(cut(&path, r.status == 206, r.bytes)),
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_part_is_asked_for_and_cut_from_a_whole_answer() {
        let path = "/maps/streets/ottawa.pmtiles?rev=1#bytes=2-4";
        let range = Some("bytes=2-4".to_owned());
        assert_eq!(asked(path), ("/maps/streets/ottawa.pmtiles?rev=1", range));
        assert_eq!(asked("/a.yaml#map"), ("/a.yaml", None));
        assert_eq!(asked("campus.sdf"), ("campus.sdf", None));
        // A server with no ranges sends it all.
        assert_eq!(cut(path, false, (0..9).collect()), [2, 3, 4]);
        assert_eq!(cut(path, true, vec![2, 3, 4]), [2, 3, 4]);
        assert_eq!(cut(path, false, vec![0, 1, 2]), [2], "a short file");
        assert!(cut(path, false, vec![0]).is_empty());
        assert_eq!(cut("campus.sdf", false, vec![5]), [5]);
    }
}
