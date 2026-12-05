//! What sits over the three views, and what the page's loader needs (the design's
//! sections 1 and 3, step 1):
//!
//! | Piece | Why |
//! |---|---|
//! | the sky, chosen once the GPU is known | WebGPU: Bevy's `Atmosphere`, the sun over Carleton now (or `#sun=2026-06-21T17:30`); WebGL2: the skybox and fog (`camera-core::sky`, `sky-look`) |
//! | `aavStarted(gl)` after the second frame | the loader's 10 s timer stops: this build draws |
//! | `aavFailed(why)` from a panic | the loader falls back to WebGL2 |
//! | a frame counter | the status line's fps; `#measure` (JSON) for the browser check (`tools/web_views_check.py`) |
//! | a label (Bevy's text) and a small egui panel | which build and sky; the screens' panels are egui |

use bevy::{
    camera::{visibility::RenderLayers, CameraOutputMode},
    diagnostic::FrameCount,
    prelude::*,
    render::{
        render_resource::BlendState,
        renderer::{RenderAdapter, RenderDevice},
    },
    ui::IsDefaultUiCamera,
};
use bevy_egui::{
    egui, EguiContexts, EguiGlobalSettings, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext,
};
use camera_core::{
    sun::{sun_position, SunTime, CARLETON},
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

/// The sun's light under the Atmosphere, lux (the camera opens up `SKY_GAIN` times there).
const ATMOSPHERE_LUX: f32 = 3_000.0;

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

/// The world camera, which gets the sky.
#[derive(Component)]
pub struct WorldCamera;

/// The sun's light.
#[derive(Component)]
pub struct SunLight;

pub struct OverlayPlugin;

impl Plugin for OverlayPlugin {
    fn build(&self, app: &mut App) {
        hand_panics_to_the_loader();
        app.add_plugins(EguiPlugin::default())
            .init_resource::<Frames>()
            .init_resource::<SkyNow>()
            .add_systems(Startup, setup)
            .add_systems(Update, (choose_sky, started, count, label))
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
/// Bevy's Atmosphere, WebGL2 the skybox and fog (`camera_core::Sky::choose`).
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
    let cameras: Vec<Entity> = world
        .query_filtered::<Entity, With<WorldCamera>>()
        .iter(world)
        .collect();
    let sun = sun_direction();
    sky_look::set_sky(
        world,
        sky,
        camera_core::world::looks::SKY,
        Some(camera_core::Vec3::new(
            f64::from(sun.x),
            f64::from(sun.y),
            f64::from(sun.z),
        )),
        crate::TURN,
        &cameras,
    );
    if sky == Sky::Atmosphere {
        // The atmosphere is laid over what is behind it, as space is: black. The other
        // two views keep their own colour. The camera opens up SKY_GAIN times, so the sun
        // comes down (step 0's look, measured 5 Dec).
        world.insert_resource(ClearColor(Color::BLACK));
        let mut lights = world.query_filtered::<&mut DirectionalLight, With<SunLight>>();
        for mut light in lights.iter_mut(world) {
            light.illuminance = ATMOSPHERE_LUX;
        }
    }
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
             \"mean_fps\":{:.1},\"p95_ms\":{:.1},\"worst_ms\":{:.1},\"done\":{done}}}",
            sky_word(sky.0),
            frames.now,
            frames.counted.len(),
            frames.mean_fps(),
            frames.p95_ms(),
            frames.worst_ms(),
        );
        crate::show_in("measure", &json);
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

fn label(frames: Res<Frames>, sky: Res<SkyNow>, mut text: Single<&mut Text, With<Label>>) {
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
) -> Result {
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

/// The sun's light, which way it travels in ROS's axes (east, north, up): from `#sun=` in
/// the page's address, else Ottawa now.
pub fn sun_direction() -> Vec3 {
    let position = page_sun()
        .map(|t| t.position(CARLETON))
        .unwrap_or_else(|| sun_position(CARLETON, unix_now()));
    let d = position.light_direction();
    Vec3::new(d.x as f32, d.y as f32, d.z as f32)
}

#[cfg(target_arch = "wasm32")]
fn page_sun() -> Option<SunTime> {
    let hash = web_sys::window()?.location().hash().ok()?;
    hash.strip_prefix("#sun=")?.parse().ok()
}

#[cfg(not(target_arch = "wasm32"))]
fn page_sun() -> Option<SunTime> {
    std::env::var("AAV_SUN").ok()?.parse().ok()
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
fn call_page(name: &str, arg: &str) {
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
fn call_page(name: &str, arg: &str) {
    bevy::log::info!("{name}({arg})");
}
