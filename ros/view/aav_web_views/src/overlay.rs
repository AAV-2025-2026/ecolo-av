//! What sits over the three views, and what the page's loader needs (the design's
//! sections 1 and 3, step 1):
//!
//! | Piece | Why |
//! |---|---|
//! | the sky, chosen once the GPU is known | WebGPU: Bevy's `Atmosphere`, the sun over Carleton now (or `#sun=2026-06-21T17:30`); WebGL2: the skybox and fog (`camera-core::sky`, `sky-look`) |
//! | `aavStarted(gl)` after the second frame | the loader's 10 s timer stops: this build draws |
//! | `aavFailed(why)` from a panic, or from a GPU error (Bevy's own answer is to quit quietly: a black canvas) | the loader falls back to WebGL2, or says what went wrong |
//! | a frame counter | the status line's fps; `#measure` (JSON) for the browser check (`tools/web_views_check.py`) |
//! | a label (Bevy's text) and a small egui panel | which build and sky; the screens' panels are egui. Hidden unless [`Info`] is on (`#debug`, or key I; Ben, 5 Dec: "maybe the debugging info in the main screen") |

use bevy::{
    camera::{visibility::RenderLayers, CameraOutputMode},
    diagnostic::FrameCount,
    prelude::*,
    render::{
        error_handler::{RenderError, RenderErrorHandler, RenderErrorPolicy},
        render_resource::BlendState,
        renderer::{RenderAdapter, RenderDevice},
    },
    ui::IsDefaultUiCamera,
};
use bevy_egui::{
    egui, EguiContexts, EguiGlobalSettings, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext,
};
use camera_core::{
    sun::{sun_position, SunPosition, SunTime, CARLETON},
    Sky,
};

/// Which GPU API this build was compiled for, as the loader and the manifest name it.
pub const GL: &str = if cfg!(feature = "webgl2") {
    "webgl2"
} else {
    "webgpu"
};

/// The same, for people.
pub const GPU: &str = if cfg!(feature = "webgl2") {
    "WebGL2"
} else {
    "WebGPU"
};

#[cfg(all(target_arch = "wasm32", feature = "webgl2", feature = "webgpu"))]
compile_error!("one GPU API a build: --no-default-features --features webgl2 for WebGL2");

/// The frame counter waits this long (the meshes load, the shaders compile), then counts
/// for [`COUNT_FOR`].
const WARM_UP: f64 = 8.0;
const COUNT_FOR: f64 = 30.0;

/// The sky drawn, once the GPU is known.
#[derive(Resource, Default)]
pub struct SkyNow(pub Option<Sky>);

/// The frame counter.
#[derive(Resource, Default)]
pub struct Frames {
    /// Frame times inside the count, seconds.
    counted: Vec<f64>,
    /// Frames in the last half second, and when it began.
    recent: (u32, f64),
    /// Frames per second over the last half second.
    pub now: f64,
}

impl Frames {
    fn mean_fps(&self) -> f64 {
        let total: f64 = self.counted.iter().sum();
        if total > 0.0 {
            self.counted.len() as f64 / total
        } else {
            0.0
        }
    }

    /// The 95th-percentile frame time, milliseconds.
    fn p95_ms(&self) -> f64 {
        let mut sorted = self.counted.clone();
        sorted.sort_by(f64::total_cmp);
        sorted
            .get(sorted.len() * 95 / 100)
            .map_or(0.0, |s| s * 1000.0)
    }

    fn worst_ms(&self) -> f64 {
        self.counted.iter().copied().fold(0.0, f64::max) * 1000.0
    }
}

/// The label drawn with Bevy's own text.
#[derive(Component)]
struct Label;

/// The debugging words over the world view (the label, the panel) and the lidar's raw
/// points in it: off unless the address has `#debug`; key I turns them on and off.
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info(pub bool);

impl Default for Info {
    fn default() -> Self {
        Self(page_value("debug").is_some())
    }
}

/// Key I: the debugging words on or off.
fn toggle_info(keys: Res<ButtonInput<KeyCode>>, mut info: ResMut<Info>) {
    if keys.just_pressed(KeyCode::KeyI) {
        info.0 = !info.0;
    }
}

/// The world camera, which gets the sky.
#[derive(Component)]
pub struct WorldCamera;

pub struct OverlayPlugin;

impl Plugin for OverlayPlugin {
    fn build(&self, app: &mut App) {
        hand_panics_to_the_loader();
        app.insert_resource(RenderErrorHandler(hand_gpu_errors_to_the_loader))
            .add_plugins(EguiPlugin::default())
            .init_resource::<Frames>()
            .init_resource::<SkyNow>()
            .init_resource::<Info>()
            .init_resource::<SunChoice>()
            .add_systems(Startup, setup)
            .add_systems(Update, (choose_sky, started, count, toggle_info, label))
            .add_systems(EguiPrimaryContextPass, panel);
    }
}

/// Bevy's own panic hook (it logs to the console) and then the loader's `aavFailed`: on
/// WebGPU the loader then starts the WebGL2 build.
fn hand_panics_to_the_loader() {
    let before = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        before(info);
        call_page("aavFailed", &info.to_string());
    }));
}

/// A GPU error (a shader the browser won't compile, the device lost): Bevy's own handler
/// quits the app without a word, which leaves a black canvas (Safari's WebGPU, 5 Dec: "a
/// 'let' of a texture" in Bevy's PBR shader). This one stops drawing and tells the loader
/// once (`aavFailed`): on WebGPU it starts the WebGL2 build, else it says what went wrong.
fn hand_gpu_errors_to_the_loader(
    error: &RenderError,
    _main: &mut World,
    _render: &mut World,
) -> RenderErrorPolicy {
    use std::sync::atomic::{AtomicBool, Ordering};
    static TOLD: AtomicBool = AtomicBool::new(false);
    if !TOLD.swap(true, Ordering::Relaxed) {
        let what = match error.ty {
            bevy::render::error_handler::ErrorType::DeviceLost => "the GPU was lost",
            bevy::render::error_handler::ErrorType::OutOfMemory => "the GPU ran out of memory",
            _ => "the GPU refused a shader or a pipeline",
        };
        let detail = error.description.lines().next().unwrap_or_default();
        call_page("aavFailed", &format!("{GPU}: {what} ({detail})"));
    }
    RenderErrorPolicy::StopRendering
}

fn setup(mut commands: Commands, mut global: ResMut<EguiGlobalSettings>) {
    global.auto_create_primary_context = false;
    // egui's own camera, over the three views, adding nothing else (world-view's way); Bevy's
    // text draws through it too.
    commands.spawn((
        PrimaryEguiContext,
        IsDefaultUiCamera,
        Camera2d,
        RenderLayers::none(),
        Camera {
            order: 10,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));
    commands.spawn((
        Label,
        Visibility::Hidden,
        Text::new(GPU),
        TextFont {
            font_size: bevy::text::FontSize::Px(16.0),
            ..default()
        },
        TextColor(Color::WHITE),
        Node {
            position_type: PositionType::Absolute,
            left: Val::Px(8.0),
            top: Val::Px(34.0),
            ..default()
        },
    ));
}

/// The sky, once: on wasm the GPU is known only after the app has started. WebGPU gets
/// Bevy's Atmosphere, WebGL2 the skybox and fog (`camera_core::Sky::choose`). The scene
/// (`scene.rs`) then lights the world and draws it (`world-look`'s `spawn_light`).
fn choose_sky(world: &mut World) {
    if world.resource::<SkyNow>().0.is_some() {
        return;
    }
    let caps = match (
        world.get_resource::<RenderAdapter>(),
        world.get_resource::<RenderDevice>(),
    ) {
        (Some(adapter), Some(device)) => sky_look::gpu_caps(adapter, device),
        _ => return,
    };
    let sky = Sky::choose(true, true, caps);
    world.resource_mut::<SkyNow>().0 = Some(sky);
}

/// The loader's `aavStarted(gl)`, once, after the second frame: the first has been shown.
fn started(frames: Res<FrameCount>, sky: Res<SkyNow>, mut done: Local<bool>) {
    if !*done && frames.0 >= 2 && sky.0.is_some() {
        *done = true;
        call_page("aavStarted", GL);
    }
}

/// Counts frames; the numbers into `#measure`.
fn count(mut frames: ResMut<Frames>, sky: Res<SkyNow>, time: Res<Time<Real>>) {
    let now = time.elapsed_secs_f64();
    let dt = time.delta_secs_f64();
    if (WARM_UP..WARM_UP + COUNT_FOR).contains(&now) && dt > 0.0 {
        frames.counted.push(dt);
    }
    frames.recent.0 += 1;
    if now - frames.recent.1 >= 0.5 {
        frames.now = f64::from(frames.recent.0) / (now - frames.recent.1);
        frames.recent = (0, now);
        let done = now >= WARM_UP + COUNT_FOR;
        let json = format!(
            "{{\"gl\":\"{GL}\",\"sky\":\"{}\",\"t\":{now:.1},\"fps_now\":{:.1},\"frames\":{},\
             \"mean_fps\":{:.1},\"p95_ms\":{:.1},\"worst_ms\":{:.1},\"memory_mb\":{},\"done\":{done}}}",
            sky_word(sky.0),
            frames.now,
            frames.counted.len(),
            frames.mean_fps(),
            frames.p95_ms(),
            frames.worst_ms(),
            memory_mb(),
        );
        crate::show_in("measure", &json);
    }
}

/// The app's own memory, MB: the wasm heap (it only grows), for `#measure`; 0 on a laptop.
fn memory_mb() -> usize {
    #[cfg(target_arch = "wasm32")]
    {
        core::arch::wasm32::memory_size(0) * 65_536 / 1_000_000
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        0
    }
}

fn sky_word(sky: Option<Sky>) -> String {
    sky.map_or_else(|| "not yet".to_owned(), |s| s.to_string())
}

/// The status line's start: the GPU API, its sky and the frame rate; on WebGL2, why.
pub fn status_head(sky: Option<Sky>, fps: f64) -> String {
    let look = match sky {
        Some(Sky::Atmosphere) => "Atmosphere".to_owned(),
        Some(_) if cfg!(feature = "webgl2") => match page_why() {
            Some(why) => format!("plain sky ({why})"),
            None => "plain sky".to_owned(),
        },
        Some(_) => "plain sky (this GPU can't run the Atmosphere)".to_owned(),
        None => "starting".to_owned(),
    };
    format!("{GPU}: {look} · {fps:.0} fps")
}

fn label(
    frames: Res<Frames>,
    sky: Res<SkyNow>,
    info: Res<Info>,
    mut label: Single<(&mut Text, &mut Visibility), With<Label>>,
) {
    let (text, seen) = &mut *label;
    let wanted = if info.0 {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    if **seen != wanted {
        **seen = wanted;
    }
    if frames.is_changed() {
        // Bevy's default font has no middle dot: plain dashes.
        text.0 = format!("{GPU} - {} - {:.0} fps", sky_word(sky.0), frames.now);
    }
}

fn panel(
    mut contexts: EguiContexts,
    frames: Res<Frames>,
    sky: Res<SkyNow>,
    time: Res<Time<Real>>,
    info: Res<Info>,
) -> Result {
    if !info.0 {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let now = time.elapsed_secs_f64();
    egui::Window::new("view")
        .anchor(egui::Align2::RIGHT_TOP, [-8.0, 8.0])
        .resizable(false)
        .default_open(false)
        .show(ctx, |ui| {
            ui.label(format!("{GPU} · sky: {}", sky_word(sky.0)));
            ui.label(format!("now: {:.0} fps", frames.now));
            if now >= WARM_UP + COUNT_FOR {
                ui.label(format!(
                    "first 30 s: mean {:.1} fps · p95 {:.1} ms · worst {:.1} ms",
                    frames.mean_fps(),
                    frames.p95_ms(),
                    frames.worst_ms()
                ));
            }
        });
    Ok(())
}

/// The sun's time: `#sun=` from the address (`2026-06-21T17:30`, or a time alone,
/// `12:00`: today in Ottawa), or the time-of-day slider (`camera::panel`); none: now.
/// `version` counts the changes: the scene lights the world again on each.
#[derive(Resource, Debug, Clone, PartialEq)]
pub struct SunChoice {
    /// The address's text, as given or as the slider wrote it.
    pub text: Option<String>,
    /// The slider's hours (Ottawa, today); `None`: now (or a full date's own time).
    pub hours: Option<f64>,
    pub version: u64,
}

impl Default for SunChoice {
    fn default() -> Self {
        let text = page_value("sun").filter(|t| !t.is_empty());
        let hours = text.as_deref().and_then(|t| {
            let clock = t.rsplit_once('T').map_or(t, |(_, c)| c);
            crate::camera::parse_clock(clock.get(..5).unwrap_or(clock))
        });
        Self {
            text,
            hours,
            version: 0,
        }
    }
}

impl SunChoice {
    /// The slider moved (`Some(hours)`), or Now (`None`): the sun moves, the address says.
    pub fn set(&mut self, hours: Option<f64>) {
        self.hours = hours;
        self.text = hours.map(crate::camera::clock_words);
        self.version += 1;
        set_page_hash("sun", self.text.as_deref());
    }

    /// Ottawa's clock for this choice, hours after midnight (the windows lit).
    #[must_use]
    pub fn clock_hours(&self) -> f64 {
        let unix = self
            .text
            .as_deref()
            .and_then(|t| SunTime::parse_at(t, unix_now()).ok())
            .map_or_else(unix_now, |t| t.unix_seconds());
        camera_core::sun::ottawa_hours(unix)
    }

    /// Where the sun is over Carleton for this choice.
    #[must_use]
    pub fn position(&self) -> SunPosition {
        self.text
            .as_deref()
            .and_then(|t| SunTime::parse_at(t, unix_now()).ok())
            .map_or_else(
                || sun_position(CARLETON, unix_now()),
                |t| t.position(CARLETON),
            )
    }
}

/// Ottawa's clock now, hours after midnight.
#[must_use]
pub fn ottawa_hours_now() -> f64 {
    camera_core::sun::ottawa_hours(unix_now())
}

/// One `key=value` of the page's address after `#` set (`None`: taken out), the others
/// kept, with no reload and no new history entry.
#[cfg(target_arch = "wasm32")]
fn set_page_hash(key: &str, value: Option<&str>) {
    let Some(window) = web_sys::window() else {
        return;
    };
    let hash = page_hash();
    let next = with_hash_value(&hash, key, value);
    let url = format!(
        "{}{}{}",
        window.location().pathname().unwrap_or_default(),
        window.location().search().unwrap_or_default(),
        if next.is_empty() {
            String::new()
        } else {
            format!("#{next}")
        }
    );
    if let Ok(history) = window.history() {
        let _ =
            history.replace_state_with_url(&js_sys::wasm_bindgen::JsValue::NULL, "", Some(&url));
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn set_page_hash(_key: &str, _value: Option<&str>) {}

#[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
/// A hash (`#a=1&b=2`) with `key` set to `value` (or taken out), its other parts kept.
fn with_hash_value(hash: &str, key: &str, value: Option<&str>) -> String {
    let mut parts: Vec<String> = hash
        .trim_start_matches('#')
        .split('&')
        .filter(|p| !p.is_empty() && p.split_once('=').map_or(*p, |(k, _)| k) != key)
        .map(str::to_owned)
        .collect();
    if let Some(v) = value {
        parts.push(format!("{key}={v}"));
    }
    parts.join("&")
}

/// One `key=value` from the page's address after `#` (`#sun=2026-06-21T12:00&orbit=30`).
pub fn page_value(key: &str) -> Option<String> {
    hash_value(&page_hash(), key)
}

/// One `key=value` of a hash (`#a=1&b=2`): its value, or `""` for a bare `key`.
fn hash_value(hash: &str, key: &str) -> Option<String> {
    hash.trim_start_matches('#').split('&').find_map(|part| {
        let (k, v) = part.split_once('=').unwrap_or((part, ""));
        (k == key).then(|| v.to_owned())
    })
}

/// The page's address after `#`; on a laptop, `AAV_VIEWS_HASH` (or `AAV_SUN`: `sun=` it).
#[cfg(target_arch = "wasm32")]
fn page_hash() -> String {
    web_sys::window()
        .and_then(|w| w.location().hash().ok())
        .unwrap_or_default()
}

#[cfg(not(target_arch = "wasm32"))]
fn page_hash() -> String {
    std::env::var("AAV_VIEWS_HASH")
        .or_else(|_| std::env::var("AAV_SUN").map(|s| format!("sun={s}")))
        .unwrap_or_default()
}

/// Today's month and day (UTC), for the season.
#[cfg(target_arch = "wasm32")]
pub fn month_day() -> (u32, u32) {
    let d = js_sys::Date::new_0();
    (d.get_utc_month() + 1, d.get_utc_date())
}

#[cfg(not(target_arch = "wasm32"))]
pub fn month_day() -> (u32, u32) {
    camera_core::season::utc_month_day(std::time::SystemTime::now())
}

#[cfg(target_arch = "wasm32")]
fn unix_now() -> i64 {
    (js_sys::Date::now() / 1000.0) as i64
}

#[cfg(not(target_arch = "wasm32"))]
fn unix_now() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64)
}

/// Why the loader picked WebGL2 (`window.aavWhy`), when it says.
#[cfg(target_arch = "wasm32")]
fn page_why() -> Option<String> {
    let window = web_sys::window()?;
    js_sys::Reflect::get(&window, &"aavWhy".into())
        .ok()?
        .as_string()
        .filter(|w| !w.is_empty())
}

#[cfg(not(target_arch = "wasm32"))]
fn page_why() -> Option<String> {
    None
}

/// Calls the page's `window.<name>(arg)`, if the loader made it (opened without the loader,
/// nothing happens).
#[cfg(target_arch = "wasm32")]
pub fn call_page(name: &str, arg: &str) {
    let Some(window) = web_sys::window() else {
        return;
    };
    use js_sys::wasm_bindgen::JsCast as _;
    if let Ok(f) = js_sys::Reflect::get(&window, &name.into()) {
        if let Some(f) = f.dyn_ref::<js_sys::Function>() {
            let _ = f.call1(&window, &arg.into());
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub fn call_page(name: &str, arg: &str) {
    bevy::log::info!("{name}({arg})");
}

#[cfg(test)]
mod tests {
    use super::hash_value;

    #[test]
    fn the_hash_gives_each_value() {
        let hash = "#sun=2026-06-21T12:00&orbit=30&bumps";
        assert_eq!(hash_value(hash, "sun").as_deref(), Some("2026-06-21T12:00"));
        assert_eq!(hash_value(hash, "orbit").as_deref(), Some("30"));
        assert_eq!(hash_value(hash, "bumps").as_deref(), Some(""));
        assert_eq!(hash_value(hash, "season"), None);
        assert_eq!(hash_value("", "sun"), None);
    }

    #[test]
    fn the_hash_keeps_its_other_values() {
        use super::with_hash_value;
        assert_eq!(
            with_hash_value("#orbit=30&sun=09:00", "sun", Some("12:00")),
            "orbit=30&sun=12:00"
        );
        assert_eq!(with_hash_value("#sun=09:00&bumps", "sun", None), "bumps");
        assert_eq!(with_hash_value("", "sun", Some("06:15")), "sun=06:15");
    }
}
