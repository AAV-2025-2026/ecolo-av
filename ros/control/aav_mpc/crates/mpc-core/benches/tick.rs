//! One MPC tick, measured properly (0.7, P4): `cargo bench -p mpc-core`.
//!
//! The pretend car of `tests/closed_loop.rs` (the shared car model, the spine's speed loop)
//! drives an 8 m bend at 2 m/s, the tracker at 20 Hz; only `MpcLag::step` is timed, the
//! car's physics in between is not. Twice: no barriers, and a post 2 m inside the bend's
//! middle (its keep-out circle's rows in the QP: the README's "3 to 13 ms with a barrier near").

use std::f64::consts::FRAC_PI_2;
use std::hint::black_box;
use std::time::{Duration, Instant};

use car_model::{ActuatorConfig, CarState, Command as CarCommand, SpeedLoop, SpeedLoopProfile};
use criterion::{criterion_group, criterion_main, Criterion};
use ego_core::stop_law::StopCurve;
use mpc_core::{Circle, Limits, MpcLag, Observed, Path, Rules, Settings};

const LIMITS: Limits = Limits {
    wheelbase: 1.57,
    max_steer: 0.5,
    max_steer_rate: 0.6,
};
const PERIOD: f64 = 0.05;
const PHYSICS: f64 = 0.01;

/// Straight 5 m, a left bend of 8 m through 90 degrees, straight 10 m.
fn bend() -> Vec<(f64, f64, f64)> {
    let (radius, step) = (8.0, 0.1);
    let mut pts: Vec<_> = (0..50).map(|i| (f64::from(i) * step, 0.0, 0.0)).collect();
    let turn = (radius * FRAC_PI_2 / step) as u32;
    for i in 0..=turn {
        let a = f64::from(i) * step / radius;
        pts.push((5.0 + radius * a.sin(), radius - radius * a.cos(), a));
    }
    let (ex, ey, h) = pts[pts.len() - 1];
    pts.extend((1..=100).map(|i| {
        let d = f64::from(i) * step;
        (ex + d * h.cos(), ey + d * h.sin(), h)
    }));
    pts
}

/// The car on its path: the tracker, the pretend car, its speed loop.
struct Drive {
    mpc: MpcLag,
    path: Path,
    circles: Vec<Circle>,
    car: ActuatorConfig,
    state: CarState,
    speed_loop: SpeedLoop,
    steer: f64,
    t: f64,
}

impl Drive {
    fn new(circles: Vec<Circle>) -> Self {
        let settings = Settings {
            cruise: 2.0,
            ..Settings::default()
        };
        let mpc = MpcLag::new(LIMITS, ActuatorConfig::default(), settings).expect("a tracker");
        let car = ActuatorConfig {
            wheelbase: LIMITS.wheelbase,
            ..ActuatorConfig::default()
        };
        let mut drive = Drive {
            mpc,
            path: Path::new(&bend()).expect("a path"),
            circles,
            car,
            state: CarState::default(),
            speed_loop: SpeedLoop::new(SpeedLoopProfile::Default.config()),
            steer: 0.0,
            t: 0.0,
        };
        drive.restart();
        drive
    }

    /// Back to the start: a new path, the car standing.
    fn restart(&mut self) {
        self.mpc.reset(self.path.clone());
        let rules = Rules::new(StopCurve::from_numbers(3.0, 2.0, 2.0).expect("a law"));
        self.mpc
            .set_barriers(rules, &self.circles)
            .expect("barriers");
        self.state = CarState::default();
        self.speed_loop = SpeedLoop::new(SpeedLoopProfile::Default.config());
        self.steer = 0.0;
        self.t = 0.0;
    }

    /// One tick: the tracker (timed), then the car for a period (not). Past 15 s, or
    /// with no command, the drive starts again.
    fn tick(&mut self) -> Duration {
        let seen = Observed {
            x: self.state.x,
            y: self.state.y,
            yaw: self.state.yaw,
            v: self.state.v,
            steer: self.steer,
        };
        let start = Instant::now();
        let cmd = black_box(self.mpc.step(&seen, PERIOD));
        let took = start.elapsed();
        let Ok(cmd) = cmd else {
            self.restart();
            return took;
        };
        self.steer = cmd.steer;
        for _ in 0..(PERIOD / PHYSICS).round() as u32 {
            match self.car.step(
                &self.state,
                CarCommand::speed(cmd.speed, cmd.steer),
                PHYSICS,
                Some(&mut self.speed_loop),
            ) {
                Ok(next) => self.state = next,
                Err(_) => break,
            }
        }
        self.t += PERIOD;
        if self.t > 15.0 {
            self.restart();
        }
        took
    }
}

fn tick(c: &mut Criterion) {
    let path = Path::new(&bend()).expect("a path");
    // Half way round the bend, 2 m inside it (the bend's centre is (5, 8)); 1.6 m: a
    // 0.3 m post, the car's own 1.12 m and the 0.2 m margin.
    let a = FRAC_PI_2 / 2.0;
    let post = Circle::from_world(&path, 5.0 + 6.0 * a.sin(), 8.0 - 6.0 * a.cos(), 1.6);
    for (name, circles) in [
        ("mpc tick, 8 m bend at 2 m/s", vec![]),
        ("mpc tick, 8 m bend at 2 m/s, a post beside it", vec![post]),
    ] {
        let mut drive = Drive::new(circles);
        c.bench_function(name, |b| {
            b.iter_custom(|iters| (0..iters).map(|_| drive.tick()).sum())
        });
    }
}

criterion_group!(benches, tick);
criterion_main!(benches);
