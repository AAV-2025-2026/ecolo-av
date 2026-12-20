//! Fit the car from its own data, with no ROS.
//!
//! | Module | Does | Ported from |
//! |---|---|---|
//! | [`allan`] | the IMU's noise from a still recording: the overlapping Allan deviation, white noise, bias instability and walk off its curve, the recording's health, a steady tone | `tools/allan_core.py` (method and first tool: Betsi, T6.5, 17 Dec) |
//! | [`springs`] | the body's springs from a drive: each step in the push, least squares, then Nelder-Mead on the step responses | `tools/fit_springs.py` |
//! | [`steps`] | the steps in a signal | `tools/step_response.py` `steps` |
//! | [`signals`] | seeded test signals: noise streams, sines, a synthetic drive |
//! | [`bag`] | a recorded drive's MCAP files and their CDR messages, read with no ROS (Places as the home, step 5) | |
//! | [`checks`] | the data's checks before numbers are taken: repeats, agreement, the residual, a held-out run closer than the old numbers, the stop check | |
//! | [`drive`] | a bag's series for the fits, and the jobs its data allows (still stretches, hard stops, steering steps) | |
//! | [`report`] | one still recording's whole report: `report.json`, `imu_yahboom.yaml`'s lines, the Allan picture as SVG | `tools/allan.py` (Betsi's tool) |
//! | [`npz`] | NumPy's `.npz` still recordings (`allan.py --save-npz`), read with no Python | |
//! | [`lag`] | an actuator's first-order lag and dead time from what was asked and what it did | |
//! | [`verdict`] | plain verdicts for the Lab: the IMU's noise against `imu_yahboom.yaml` (same, noisier, quieter); the steering's lag against RUN ALL's turn-arounds | |
//! | [`gauss`] | a small seeded generator both the Python and these tests use, so the shared vectors need no stored samples | |
//!
//! The Python tools went on 19 Dec, once `car-fit allan` wrote `allan.py`'s report on the
//! same inputs (`docs/designs/2026-12-18_level-body.md`, D21); they are at the git tag
//! `save/allan-python-2026-12-19`. `tests/vectors.json` keeps their answers and the Rust
//! must still give the same, to 1e-9.
// The Rust API Guidelines, kept: every public item documented, its errors too.
#![warn(missing_docs, clippy::missing_errors_doc)]

pub mod allan;
pub mod bag;
pub mod checks;
pub mod drive;
pub mod gauss;
pub mod lag;
pub mod npz;
pub mod report;
pub mod signals;
pub mod springs;
mod stats;
pub mod steps;
pub mod verdict;
