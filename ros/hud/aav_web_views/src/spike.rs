//! Step 0 of `docs/designs/2026-12-05_screens-in-the-browser.md`: a measurement spike, built
//! only with the `spike` feature (`tools/web_views_spike.sh`). It adds what the real screens
//! will carry, to measure its size and its frame time in a browser:
//!
//! | Piece | Why |
//! |---|---|
//! | egui (a small panel) and its fonts | every debug screen's panels are egui |
//! | Bevy's text and its default font (a label) | the screens' labels |
//! | the tone-mapping tables | the desktop look's tone curves |
//! | Bevy's `Atmosphere` (with `webgpu`) | the desktop look's sky (`sim_cameras sun_time:=`), the sun over Carleton now, or `#sun=2026-06-21T17:30` |
//! | a demo orbit while no car is heard | something to draw, the same each run |
//! | a frame counter | the pass rule: at least 30 fps at 1440 x 900 |
//!
//! The counter's numbers also go into the page's `#measure` element as JSON, for the
//! headless check (`tools/web_views_spike.sh --measure`).

use bevy::{
    camera::{visibility::RenderLayers, CameraOutputMode},
    prelude::*,
    render::render_resource::BlendState,
    ui::IsDefaultUiCamera,
};
use bevy_egui::{
    egui, EguiContexts, EguiGlobalSettings, EguiPlugin, EguiPrimaryContextPass, PrimaryEguiContext,
};
use camera_core::sun::{sun_position, SunTime, CARLETON};

/// Which GPU API this build was compiled for.
pub const GPU: &str = if cfg!(feature = "webgpu") {
    "WebGPU"
} else {
    "WebGL2"
};

/// Which sky this build draws.
pub const SKY: &str = if cfg!(feature = "webgpu") {
    "Atmosphere"
} else {
    "flat (WebGL2 has no compute)"
};

/// The frame counter waits this long (the meshes load, the shaders compile), then counts
/// for [`COUNT_FOR`]: the pass rule's 30 s.
const WARM_UP: f64 = 8.0;
const COUNT_FOR: f64 = 30.0;

/// Under the atmosphere, how many times brighter the camera sees (`sim_cameras`'
/// `SKY_GAIN`): a clear day's light blue.
#[cfg(feature = "webgpu")]
const SKY_GAIN: f32 = 3.0;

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

pub struct SpikePlugin;

impl Plugin for SpikePlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(EguiPlugin::default())
            .init_resource::<Frames>()
            .add_systems(Startup, setup)
            .add_systems(Update, (count, label))
            .add_systems(EguiPrimaryContextPass, panel);
    }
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
        Text::new(format!("{GPU} - {SKY}")),
        TextFont {
            font_size: bevy::text::FontSize::Px(18.0),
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

/// Counts frames; the numbers into `#measure`.
fn count(mut frames: ResMut<Frames>, time: Res<Time<Real>>) {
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
        let json =
            format!(
            "{{\"gpu\":\"{GPU}\",\"sky\":\"{}\",\"t\":{now:.1},\"fps_now\":{:.1},\"frames\":{},\
             \"mean_fps\":{:.1},\"p95_ms\":{:.1},\"worst_ms\":{:.1},\"done\":{done}}}",
            if cfg!(feature = "webgpu") { "atmosphere" } else { "flat" },
            frames.now,
            frames.counted.len(),
            frames.mean_fps(),
            frames.p95_ms(),
            frames.worst_ms(),
        );
        crate::show_in("measure", &json);
    }
}

fn label(frames: Res<Frames>, mut text: Single<&mut Text, With<Label>>) {
    if frames.is_changed() {
        text.0 = format!("{GPU} - {SKY} - {:.0} fps", frames.now);
    }
}

fn panel(mut contexts: EguiContexts, frames: Res<Frames>, time: Res<Time<Real>>) -> Result {
    let ctx = contexts.ctx_mut()?;
    let now = time.elapsed_secs_f64();
    egui::Window::new("step 0")
        .anchor(egui::Align2::RIGHT_TOP, [-8.0, 8.0])
        .resizable(false)
        .show(ctx, |ui| {
            ui.label(format!("{GPU} · sky: {SKY}"));
            ui.label(format!("now: {:.0} fps", frames.now));
            let state = if now < WARM_UP {
                format!("warming up ({:.0} s)", WARM_UP - now)
            } else if now < WARM_UP + COUNT_FOR {
                format!("counting ({:.0} s left)", WARM_UP + COUNT_FOR - now)
            } else {
                "done".to_owned()
            };
            ui.label(format!("30 s count: {state}"));
            ui.label(format!(
                "mean {:.1} fps · p95 {:.1} ms · worst {:.1} ms",
                frames.mean_fps(),
                frames.p95_ms(),
                frames.worst_ms()
            ));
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

/// The world camera's look under the atmosphere (`sim_cameras`' `atmosphere`): Bevy's
/// Earth, the camera opened up [`SKY_GAIN`] times, a gentle tone curve.
#[cfg(feature = "webgpu")]
pub fn atmosphere(
    commands: &mut Commands,
    media: &mut Assets<bevy::light::atmosphere::ScatteringMedium>,
    camera: Entity,
) {
    use bevy::{
        camera::Exposure,
        core_pipeline::tonemapping::Tonemapping,
        light::{atmosphere::ScatteringMedium, Atmosphere},
        pbr::AtmosphereSettings,
    };
    let medium = media.add(ScatteringMedium::default());
    commands.spawn(Atmosphere::earth(medium));
    commands.entity(camera).insert((
        Tonemapping::SomewhatBoringDisplayTransform,
        Exposure {
            ev100: Exposure::EV100_BLENDER - SKY_GAIN.log2(),
        },
        AtmosphereSettings {
            aerial_view_lut_max_distance: 2_000.0,
            ..default()
        },
    ));
}
