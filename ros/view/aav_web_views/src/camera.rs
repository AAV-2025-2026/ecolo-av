//! The views' camera and time (Ben, 5 Dec: "I would like to be able to set the time of day
//! in the web view and have the ability to attach to any vehicle or fly around"; "The
//! camera needs to be kind of second order with a little lag").
//!
//! | Piece | What |
//! |---|---|
//! | [`CameraChoice`] | ride with a car (the one the socket follows) or fly free; the follow's spring (`camera_core::follow`, 0.5 s; `#follow=raw`: none, to compare); the cubes view's old top-down look (key L) |
//! | [`panel`] (egui, top left) | **Ride with**: every car `aav_web` lists (`/api/cars`, virtual or real; a real one only watched) and Free fly. A car picked here switches the socket and tells the page around (its top bar's picker follows); a car picked there switches this. **Time of day**: a slider (Ottawa, today) and Now; it writes `#sun=HH:MM` to the address, so a reload keeps it |
//! | [`fly`] | the free camera: W A S D or the arrows move, E and Q up and down, a drag looks round, the wheel sets the speed; any of them while riding starts flying from where the eye is. C rides with the car again |
//!
//! The car is drawn where its pose says; only the camera is smoothed.

use bevy::{
    input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll},
    prelude::*,
};
use bevy_egui::{egui, EguiContexts};
use camera_core::follow::{FlyInput, Follow, FreeFly};

use crate::{overlay, AttachSwitch, Model};

/// Ride with the car, or fly free.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Eye {
    /// Behind the car the socket follows, smoothed.
    Car,
    /// Flown by hand.
    Free,
}

/// The camera's choice and state.
#[derive(Resource)]
pub struct CameraChoice {
    pub eye: Eye,
    pub fly: FreeFly,
    pub follow: Follow,
    /// The spring on (off with `#follow=raw`: the camera on the raw pose, to compare).
    pub smooth: bool,
    /// The cubes view from above the car, its way up (the old LIDAR view; key L).
    pub from_above: bool,
    /// Where the world camera's eye was last frame (m, map frame), its heading and pitch:
    /// the free camera starts there.
    pub eye_was: ([f64; 3], f64, f64),
}

impl Default for CameraChoice {
    fn default() -> Self {
        Self {
            eye: Eye::Car,
            fly: FreeFly::at_eye([0.0, 0.0, 40.0], 0.0, -0.3),
            follow: Follow::new(),
            smooth: overlay::page_value("follow").as_deref() != Some("raw"),
            from_above: false,
            eye_was: ([0.0, 0.0, 40.0], 0.0, -0.3),
        }
    }
}

impl CameraChoice {
    /// Fly free from where the eye is now.
    fn fly_from_eye(&mut self) {
        if self.eye != Eye::Free {
            let (at, yaw, pitch) = self.eye_was;
            self.fly = FreeFly::at_eye(at, yaw, pitch);
            self.eye = Eye::Free;
        }
    }
}

/// The free camera's keys, drag and wheel; C rides with the car again, L the cubes view's
/// look.
#[expect(
    clippy::too_many_arguments,
    reason = "a Bevy system: Bevy hands it each resource it asks for"
)]
pub fn fly(
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    time: Res<Time<Real>>,
    mut contexts: EguiContexts,
    mut choice: ResMut<CameraChoice>,
    switch: NonSend<AttachSwitch>,
) {
    // A car picked (here, the page's picker, or a check): ride with it.
    if std::mem::take(&mut switch.0.borrow_mut().ride) {
        choice.eye = Eye::Car;
    }
    let busy = contexts
        .ctx_mut()
        .is_ok_and(|ctx| ctx.egui_wants_pointer_input() || ctx.egui_wants_keyboard_input());
    if busy {
        return;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        choice.eye = Eye::Car;
    }
    if keys.just_pressed(KeyCode::KeyL) {
        choice.from_above = !choice.from_above;
    }
    let axis = |plus: &[KeyCode], minus: &[KeyCode]| {
        f64::from(u8::from(keys.any_pressed(plus.iter().copied())))
            - f64::from(u8::from(keys.any_pressed(minus.iter().copied())))
    };
    let dragging = buttons.pressed(MouseButton::Left) || buttons.pressed(MouseButton::Right);
    let input = FlyInput {
        forward: axis(
            &[KeyCode::KeyW, KeyCode::ArrowUp],
            &[KeyCode::KeyS, KeyCode::ArrowDown],
        ),
        left: axis(
            &[KeyCode::KeyA, KeyCode::ArrowLeft],
            &[KeyCode::KeyD, KeyCode::ArrowRight],
        ),
        up: axis(&[KeyCode::KeyE], &[KeyCode::KeyQ]),
        turn: if dragging {
            -f64::from(motion.delta.x) * 0.004
        } else {
            0.0
        },
        tilt: if dragging {
            -f64::from(motion.delta.y) * 0.004
        } else {
            0.0
        },
        faster: f64::from(scroll.delta.y.signum()) * f64::from(u8::from(scroll.delta.y != 0.0)),
    };
    let asked = input != FlyInput::default();
    if asked {
        choice.fly_from_eye();
    }
    if choice.eye == Eye::Free {
        choice.fly.step(input, time.delta_secs_f64().min(0.1));
    }
}

/// A window narrower than this (logical px) opens with the view panel folded: in the
/// Views tab's small WORLD it covered a quarter of the scene (6 Dec).
const FOLDED_BELOW: f32 = 900.0;

/// The panel: ride with a car or fly; the time of day. Open in a wide window, folded to
/// its title in a narrow one (a click opens it).
pub fn panel(
    mut contexts: EguiContexts,
    windows: Query<&Window, With<bevy::window::PrimaryWindow>>,
    model: Res<Model>,
    switch: NonSend<AttachSwitch>,
    mut choice: ResMut<CameraChoice>,
    mut sun: ResMut<overlay::SunChoice>,
) -> Result {
    let wide = windows.single().map_or(true, |w| w.width() >= FOLDED_BELOW);
    let ctx = contexts.ctx_mut()?;
    egui::Window::new("view")
        .anchor(egui::Align2::LEFT_TOP, [8.0, 36.0])
        .resizable(false)
        .default_open(wide)
        .show(ctx, |ui| {
            // Ride with: the cars aav_web lists, and Free fly.
            let picked = switch.0.borrow().car().map(str::to_owned);
            let name_of = |id: &str| {
                model
                    .0
                    .cars
                    .iter()
                    .find(|c| c.id == id)
                    .map_or_else(|| format!("car {id}"), |c| c.name.clone())
            };
            let now_words = match (choice.eye, &picked) {
                (Eye::Free, _) => "Free fly".to_owned(),
                (Eye::Car, Some(id)) => name_of(id),
                (Eye::Car, None) => "no car yet".to_owned(),
            };
            ui.horizontal(|ui| {
                ui.label("Ride with");
                egui::ComboBox::from_id_salt("ride")
                    .selected_text(now_words)
                    .show_ui(ui, |ui| {
                        for car in &model.0.cars {
                            let words = format!(
                                "{} ({}, {}{})",
                                car.name,
                                car.domain,
                                car.kind,
                                if car.kind == "real" {
                                    ", watch only"
                                } else {
                                    ""
                                }
                            );
                            let on = choice.eye == Eye::Car && picked.as_deref() == Some(&car.id);
                            if ui.selectable_label(on, words).clicked() {
                                choice.eye = Eye::Car;
                                if switch.0.borrow_mut().pick(&car.id) {
                                    tell_page(&car.id);
                                }
                            }
                        }
                        if ui
                            .selectable_label(choice.eye == Eye::Free, "Free fly")
                            .clicked()
                        {
                            choice.fly_from_eye();
                        }
                    });
            });
            if choice.eye == Eye::Free {
                ui.label("W A S D, E Q: fly · drag: look · wheel: speed · C: back to the car");
                ui.label(format!("{:.0} m/s", choice.fly.speed));
            }
            ui.separator();
            // The time of day: the sun over Carleton today at that time, or now.
            let mut hours = sun.hours.unwrap_or_else(overlay::ottawa_hours_now);
            ui.horizontal(|ui| {
                ui.label("Time of day");
                let slider = egui::Slider::new(&mut hours, 0.0..=24.0)
                    .step_by(0.25)
                    .custom_formatter(|h, _| clock_words(h))
                    .custom_parser(parse_clock);
                if ui.add(slider).changed() {
                    sun.set(Some(hours));
                }
                let now = sun.hours.is_none();
                if ui.selectable_label(now, "Now").clicked() {
                    sun.set(None);
                }
            });
        });
    Ok(())
}

/// Hours after midnight as a clock, `07:45`.
#[must_use]
pub fn clock_words(hours: f64) -> String {
    let minutes = (hours.clamp(0.0, 24.0) * 60.0).round() as u32;
    let minutes = minutes.min(23 * 60 + 59);
    format!("{:02}:{:02}", minutes / 60, minutes % 60)
}

/// A clock (`07:45`, or `7.75` hours) as hours after midnight.
#[must_use]
pub fn parse_clock(text: &str) -> Option<f64> {
    match text.trim().split_once(':') {
        Some((h, m)) => {
            let (h, m) = (h.parse::<u32>().ok()?, m.parse::<u32>().ok()?);
            (h < 24 && m < 60).then(|| f64::from(h) + f64::from(m) / 60.0)
        }
        None => text
            .trim()
            .parse::<f64>()
            .ok()
            .filter(|h| (0.0..=24.0).contains(h)),
    }
}

/// Tells the page around the views (`aav_web`'s, with the car picker) which car is
/// picked here: its picker and every tab follow (same origin only).
#[cfg(target_arch = "wasm32")]
pub fn tell_page(car: &str) {
    let Some(window) = web_sys::window() else {
        return;
    };
    let Ok(Some(parent)) = window.parent() else {
        return;
    };
    let message = js_sys::Object::new();
    let _ = js_sys::Reflect::set(&message, &"pickedCar".into(), &car.into());
    if let Ok(origin) = window.location().origin() {
        let _ = parent.post_message(&message, &origin);
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub fn tell_page(_car: &str) {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_clock_reads_both_ways() {
        assert_eq!(clock_words(7.75), "07:45");
        assert_eq!(clock_words(0.0), "00:00");
        assert_eq!(clock_words(24.0), "23:59");
        assert_eq!(parse_clock("12:30"), Some(12.5));
        assert_eq!(parse_clock("7.75"), Some(7.75));
        assert_eq!(parse_clock("25:00"), None);
        assert_eq!(parse_clock("noon"), None);
    }
}
