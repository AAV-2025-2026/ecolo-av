# IMU noise (T6.5)

The Yahboom IMU measured parked for hours, by Allan deviation (Betsi, 17 Dec).
🚗 Every number on this page is from the real car, parked in the lab, motors off.

## The answer

The sensor's own noise, with the module's still filter off (run `nofilter-2h`, 2 h):

| | Noise density (white) | Bias instability | Bias random walk |
|---|---|---|---|
| Gyro x, y, z | 6.3-6.6 × 10⁻⁵ rad/s/√Hz (0.22 °/√h) | 1.5-2.7 × 10⁻⁵ rad/s (3-5.5 °/h) | 1.1-2.0 × 10⁻⁶ rad/s²/√Hz (z: under 7.7 × 10⁻⁷) |
| Accel x, y, z | 4.6-5.0 × 10⁻⁴ m/s²/√Hz (about 50 µg/√Hz) | 2.1-2.8 × 10⁻⁴ m/s² | 6.3-6.4 × 10⁻⁵ m/s³/√Hz (z: under 8.6 × 10⁻⁶) |

- Each axis's own numbers: [Results](#results).
- They are in `config/sensors/imu_yahboom.yaml` (`aav_description`): the simulator's IMU.
- The EKFs' `imu.yaml` keeps its larger, operational numbers ([why](#the-two-kinds-of-noise)).

## What T6.5 asks

The proposal: "Record two hours stationary, run the Allan variance, set the noise
parameters; calibrate the magnetometer by an ellipsoid fit if we use it."
**Done when:** "noise density and bias instability in the IMU's parameter file".

| Part | Status |
|---|---|
| Two hours stationary | ✅ twice: the module as found (`still-2h`), and its still filter off (`nofilter-2h`) |
| The Allan variance | ✅ `pixi run allan <bag>`, all six axes: Betsi's `allan.py` until 19 Dec, then her tool in Rust ([below](#the-tool-moved-to-rust)) |
| Noise density and bias instability in the parameter file | ✅ `imu_yahboom.yaml`: each axis under `measured:`; the simulator's keys from them |
| The noise parameters set | ✅ the simulator's (Kalibr's terms); the EKFs' kept, on purpose ([below](#the-two-kinds-of-noise)) |
| The magnetometer | not needed: the stack doesn't use it (`use_mag: false`) |
| The EKF with the new numbers | 🖥️ simulated only: no worse on any of 3 seeds ([EKF replay](#the-ekf-replay-simulated)) |
| The IMU put back as it was | ✅ every register read back equal to the backup; 5 min of ROS data like the first |

**Checked after:** the full build and `pixi run test` (2533 tests, 0 failed), and an
EKF replay in Ravensim ([EKF replay](#the-ekf-replay-simulated)). **Left:** the team's yes on
which file is "the IMU's parameter file" ([Pending](#pending-validation)).

## The module, as it really is

Found on the car (raw serial captures, and the maker's guide):

| Fact | Evidence |
|---|---|
| The board: MRA01-V1.0, WitMotion JY901B firmware | the maker's calibration guide (Yahboom's repo) |
| **New values about 50 a second**, each sent 4 times in the 200 Hz stream | the raw serial stream itself (0 bad checksums), and the ROS topic the same: **the module, not our driver** |
| Its low-pass filter: 20 Hz (register 0x1F = 4) | read from the module |
| **Gyro z reads exactly 0 when still** (100 % of readings) | its automatic gyro calibration: below 0.3 °/s for 500 ms (registers 0x6F = 300, 0x6E = 500) it reports 0 |
| **Gyro x and y read about 0 on average when still** (0.0002 rad/s; filter off: 0.0041 and 0.0087) | seen in both runs: as found, the module takes their bias out too |
| Its clock runs 0.4 % fast (200.8 Hz, not 200) | the stamps over 2 hours |
| It sends its temperature (26 °C); our driver drops it | the raw frames |

**Repeats are kept.** A reading the same as the last is counted, never removed: a real
reading may repeat by quantization (one gyro step is 0.061 °/s).

## How it was measured

| Step | What |
|---|---|
| Place | the car parked in the lab, motors off, nobody touching it |
| Recorder | `ros2 bag record` on the localization Pi beside the running stack: `/sensors/imu/data_raw`, `/sensors/imu/mag`, `/tf_static` |
| Run 1 | `still-2h`: 2 h 0 min 55 s, the module as found (11:08-13:10) |
| Run 2 | `nofilter-2h`: 2 h 0 min 55 s, its still filter off (13:25-15:26) |
| Checks | every recording: its SHA-256, sample count, rate, stamp steps, gaps, repeats, exact zeros, NaN |
| Analysis | overlapping Allan deviation (IEEE Std 952, annex C): white noise off the −½ slope, bias instability at the curve's floor ÷ 0.664, bias walk off the +½ slope |

**The still filter, off for run 2 only** (approved by Betsi, 17 Dec):
- the registers read first and saved as the backup (`regs-before.txt`, its checksum kept);
- 0x6F (Z-axis static threshold) 300 → 0 and 0x61 (gyro static threshold) 0 → 1, as the
  maker's guide says; read back at 13:18;
- **never saved to the module's flash**: a power cycle restores it;
- written back from the backup at 15:26, the moment run 2 ended.

**When no walk shows** in 2 hours, the number is an upper bound: the smallest
σ(τ)·√(3/τ) on the curve. That +½ line touches the curve and never rises above it.

## Results

### The sensor alone: filter off (`nofilter-2h`)

1,456,945 readings over 7,254.9 s at 200.82 Hz; 0 gaps, 0 stamps out of order, 0 NaN;
50.3 new values a second. Intrinsic (whole periods of the 10 Hz line):

| Axis | Noise density | Bias instability (at τ) | Bias random walk |
|---|---|---|---|
| gx | 6.46e-5 rad/s/√Hz | 1.63e-5 rad/s (151 s) | 1.11e-6 rad/s²/√Hz |
| gy | 6.59e-5 | 2.65e-5 (60 s) | 2.02e-6 |
| gz | 6.27e-5 | 1.54e-5 (151 s) | < 7.66e-7 (bound) |
| ax | 4.55e-4 m/s²/√Hz | 2.29e-4 m/s² (15 s) | 6.43e-5 m/s³/√Hz |
| ay | 4.99e-4 | 2.82e-4 (13 s) | 6.34e-5 |
| az | 4.72e-4 | < 2.12e-4 (still falling at 806 s) | < 8.6e-6 (bound) |

Operational (the plain curve, the 10 Hz line in it): the gyro's white noise is 5-8 %
higher, the accelerometer's x and y 13-26 % higher. Each axis: `measured.operational` in
`imu_yahboom.yaml`.

![Allan deviation, filter off](img/imu-allan-nofilter-2h.png)

### Filter on against filter off

The same sensor, two hours each, intrinsic:

| | As found (`still-2h`) | Filter off (`nofilter-2h`) | Agree? |
|---|---|---|---|
| gx white | no clean stretch (a hump, 1-100 s) | 6.46e-5 | the filter changes gx |
| gy white | 6.94e-5 | 6.59e-5 | within 5 % |
| gz | exactly 0 (100 %) | 6.27e-5 | only seen with it off |
| ax, ay, az white | 4.53, 4.93, 4.60 e-4 | 4.55, 4.99, 4.72 e-4 | within 3 % |
| ax, ay instability | 2.13, 2.27 e-4 | 2.29, 2.82 e-4 | within 25 % |
| ax, ay walk | 4.66, 3.84 e-5 | 6.43, 6.34 e-5 | within a factor of 1.7 |

- **The accelerometer doesn't care about the filter**: its white noise is the same twice.
- **The gyro must be measured with the filter off**: z is hidden, x is reshaped.
- A walk from 2 hours is rough: the longest τ has few independent stretches.

![Allan deviation, as found: gz is held at 0, so only gx and gy are drawn](img/imu-allan-still-2h.png)

### The gyro's bias over 2 hours (filter off)

| Axis | Mean | First 10 min to last 10 min | Spread of the 10-minute means |
|---|---|---|---|
| gx | 0.0041 rad/s (0.24 °/s) | −0.00014 rad/s | 0.00014 rad/s |
| gy | 0.0087 rad/s (0.50 °/s) | −0.00015 | 0.00020 |
| gz | 0.0056 rad/s (0.32 °/s) | −0.00012 | 0.00014 |

Steady to 0.011 °/s for 2 hours, at one power-up. The Pi read 55-69 °C; the module about 26 °C.

### The IMU put back

| Check | Result |
|---|---|
| Registers read back after writing 0x6F = 300, 0x61 = 0 | **all 16 equal to the backup**: `regs-restored.txt` has the backup's own SHA-256 (`91529636…`) |
| 30 s of raw serial (15:26) | 0 bad checksums; gz 0 in 96.3 %: the 222 others all in its first 1.4 s, then 0 to the end |
| 5 min of ROS data (`restored-5min`, 15:27) | 60,212 readings at 200.79 Hz, 0 gaps, 50.4 new a second; **gz 0 in 100 %**; the spreads equal to the morning's `prelim-5min` |
| The stack | `aav-car` running again (15:27) |

## A 10 Hz disturbance (source unknown)

A steady **10.000 Hz** line is on every axis, the magnetometer included.

| | Size, filter on | Size, filter off | Share of the axis's spread |
|---|---|---|---|
| ax | 0.055 m/s² | 0.054 m/s² | 86-87 % |
| ay | 0.048 m/s² | 0.047 m/s² | 84-86 % |
| az | 0.006 m/s² | 0.006 m/s² | 46-48 % |
| gx, gy | 0.0018, 0.0022 rad/s | 0.0025, 0.0031 rad/s | 67-84 % |
| gz | hidden (0) | 0.0003 rad/s | small |
| magnetometer | 2-3 % of Earth's field | | |

**What we know:**

| Test | Result |
|---|---|
| Steady? | yes: the same size for 2 hours; the accelerometer's the same with the filter on or off |
| Our software? | no: it is in the raw serial stream with our stack stopped |
| The IMU's own timing? | no: its clock is 3,900 ppm off; the line is 2.5 ppm off real time |
| The GPS receiver? | no: in the same 20 minutes the GPS ran at −0.01 ppm, the line +2.49 |
| The ESP32, or the other computers' timers? | no: −3.1 ppm and 0.0 ppm in the same 10 minutes |
| The lidar? | no: it was not spinning (seen by Betsi) |
| Shaking? | unlikely: the magnetometer's line is ~1,000 times what the measured motion could make |

**Not known:** its source. Something with its own good clock (about 2.5 ppm fast), close
enough to reach the IMU electrically or magnetically. **Treated as unresolved.**

**What it does to the numbers:**
- The Allan curve shows it as a hump near 40 ms and ripples to about 10 s.
- So each axis is reported twice ([next section](#the-two-kinds-of-noise)). Nothing is
  subtracted.

## The two kinds of noise

| Kind | What it is | How it is read | Where it goes |
|---|---|---|---|
| **Intrinsic** | the sensor alone | the Allan curve at whole periods of the 10 Hz line (0.1 s, 0.2 s...), where a steady line adds nothing | `imu_yahboom.yaml`: the simulator's IMU model |
| **Operational** | what the car's filters really get: the sensor, the line, the module's filter | the plain Allan curve; the spread a reading | `measured.operational`; the EKFs' `imu.yaml` (kept) |

**Why `imu.yaml` is kept** (gyro 0.0025 rad/s, accel 0.061 m/s² a reading):
- parked, the spread was smaller (gyro x/y up to 0.0024 rad/s, accel up to 0.042 m/s²);
- but driving it was 0.027 rad/s (4 Dec, [the real gyro's bias](learn-localization.md#the-real-gyros-bias-t63));
- a parked recording can't lower what the EKF is told while driving.

## The recordings

**All on the team's Google Drive:**
[T6.5_IMU_Calibration_2026-12-17](https://drive.google.com/drive/folders/1JEUQAJYJ1eRuTDUAdPg0RS53nAJTHYJx)
(inside the team's "Computer Backups" folder). The originals stay on the localization
Pi, `~/aav-lab-2026-12-17/`. Nothing raw is in git.

| Recording | Start | Length | Filter | Readings | On Drive |
|---|---|---|---|---|---|
| `still-1.bin` (raw serial) | 10:59:44 | 30.0 s | as found | 6,024 sets | top folder |
| `prelim-5min` | 11:01:08 | 293.5 s | as found | 58,935 | `prelim-5min/` |
| `still-2h` | 11:08:59 | 7,254.8 s | as found | 1,456,924 | `still-2h/` |
| `gps-timing-20min` (GPS only) | 11:46:03 | 1,194.6 s | | 23,893 messages | `gps-timing-20min/` |
| `fingerprint-10min` (every topic) | 12:07:36 | 594.6 s | as found | 222,127 messages | `fingerprint-10min/` |
| `nofilter-raw-30s.bin` (raw serial) | 13:18 | 30.0 s | off | 6,025 sets | top folder |
| `nofilter-5min` | 13:19:47 | 304.9 s | off | 61,225 | `nofilter-5min/` |
| `nofilter-2h` | 13:25:48 | 7,254.9 s | off | 1,456,945 | `nofilter-2h/` |
| `restored-raw-30s.bin` (raw serial) | 15:26 | 30.0 s | restored | 6,024 sets | top folder |
| `restored-5min` | 15:27:59 | 299.9 s | restored | 60,212 | `restored-5min/` |

**How they are stored on Drive:**
- each bag as `<name>_0.mcap.zst` (zstd -19), with its `metadata.yaml`;
- Drive's connector takes about 5 MB a file, so the two 2-hour bags and their `.npz`
  extracts are in 5 MB parts (`.part-aaa`, `-aab`...), each with `<file>.parts.sha256`;
- `analysis/`: every run's `report.json`, `imu_yahboom.yaml`, `allan.png`, the tool's
  text, the short runs' `.npz`, and `SHA256SUMS`;
- the top folder: the raw captures, the register files (`regs-before.txt`, `regs-set.txt`,
  `regs-after.txt`, `regs-restored.txt`...) and the scripts' logs (`phase2.log`,
  `phase3.log`, `phase4.log`).

**To rebuild a split file:**

```sh
cat still-2h_0.mcap.zst.part-* > still-2h_0.mcap.zst
shasum -a 256 -c still-2h_0.mcap.zst.sha256
zstd -d still-2h_0.mcap.zst          # then compare with its SHA-256 below
```

Checked on 17 Dec: both 2-hour bags and both 2-hour extracts were downloaded back from
Drive, rebuilt, and matched these checksums byte for byte.

### Checksums (SHA-256)

The recordings as made on the Pi:

| File | SHA-256 |
|---|---|
| `still-2h_0.mcap` | `975b43b7bc3c97a2d10f4fdd9b58c425a1ff0b2193c4bd5534c49990c75c04b1` |
| `nofilter-2h_0.mcap` | `d1ecf432e2bb4c6bbc49485f1c2d541891ef53b0ae84db94d0a7e23ea3097790` |
| `prelim-5min_0.mcap` | `6b791de10ac505fd47ba4a33e24cc00505430524eaf8d28ea03e14bbc91b8309` |
| `nofilter-5min_0.mcap` | `bff850ae9b74adfb9643d8e459db19a71b228c2db4c2f21426f242a1fa170833` |
| `restored-5min_0.mcap` | `3e200e5f41c19c95779ac3aab4ece1f59e70d0ec3c837af24cd694ce658b36d5` |
| `gps-timing-20min_0.mcap` | `fe10380bca4572cd8886a4e0bfef823eb1737213c33e9c09a83ddab3b720c643` |
| `fingerprint-10min_0.mcap` | `3232beb779ba1173336efa0e376e4d2f6659586f3d2f9cfa01eb36e2754824ac` |
| `still-1.bin` | `bcb42ec48dfa242c80e7e20983d4bd83974af6a356d82b1c2623ab2bc75465ed` |
| `nofilter-raw-30s.bin` | `c1198d4c3c3a7f8633d5ad587610409edf216742525e257b03ba85068c1c27e9` |
| `restored-raw-30s.bin` | `212e9272c7086638b30183020e6a4c0daa66d7c0f36789a480379f098a7967d4` |
| `regs-before.txt` (the backup), and `regs-restored.txt` the same | `91529636bb361cdc767577f2f27e59ef7c921a534ffb3e7ff81e06d60f4f53f4` |

What is on Drive (compressed and extracted):

| File | SHA-256 |
|---|---|
| `still-2h_0.mcap.zst` | `ce4a7c2a5631ba8b84fc89e26aff4aebf159f48158b2a586686f36eb6f1d7e4f` |
| `nofilter-2h_0.mcap.zst` | `52230f2a1e6a94842f409fa21b33819043b687d5be19042bb3e338c07ca43a18` |
| `prelim-5min_0.mcap.zst` | `97b8a639e2ea0cf881d88a54811a76e9202fe26b706ea5a1d7d6aaa9b1c2c183` |
| `nofilter-5min_0.mcap.zst` | `257d580db76774dd657c4a1556d104ef4a1df943f49306ca1b589080bacf6a90` |
| `restored-5min_0.mcap.zst` | `0ee3484f98d1938db89b4f86d8fbcde996d7e316db14cec55d4d581028db6305` |
| `gps-timing-20min_0.mcap.zst` | `2f0cad4b935946e394ee1416f6bde821a8128f435b1278c6bc727cdcc757b541` |
| `fingerprint-10min_0.mcap.zst` | `f0bd9d1915c3608d69e856c9da804d6b1191b4386fe4b4743fd041f423178051` |
| `still-2h.npz` | `26a7db62f9f7d76a5fc86a687da22ee72a581308c4af0199765f61d0249a200a` |
| `nofilter-2h.npz` | `3637cba5f6dbf5ef899a51e0766bf6bfc6f4ead9561c8a76c9aeab1f5c274302` |
| `restored-5min.npz` | `19d07bef8a23cb5bfcd72d0cb825dc98b425d3c54b9735fb29507668024ed09f` |

## The EKF replay (simulated)

🖥️ **Ravensim, not the car.** T6.3's 258 s drive (`tools/heading_check.py`, unchanged), seeds
1-3, `sensor_noise:=measured`. Two IMUs: the old guessed numbers typed by hand, against the
measured ones from `imu_yahboom.yaml`. Score: the global EKF against the simulator's truth
(T6.3's RMSE).

| GPS model | Seed | Old guessed IMU | Measured IMU |
|---|---|---|---|
| `gps_ublox.yaml` as it is (GUESS: 1 m drift over 300 s) | 1 / 2 / 3 | 1.286 / 1.557 / 1.201 m | 1.283 / 1.545 / 1.194 m |
| the same, drift off (`gps_model.drift_sigma:=0.0`) | 1 / 2 / 3 | 0.105 / 0.100 / 0.107 m | **0.105 / 0.099 / 0.105 m** |

- **The measured IMU never made it worse**: the same or up to 0.012 m better on every seed,
  in both GPS models. The IMU's noise is small beside the GPS's, so it moves the answer little.
- **Why not T6.3's numbers:** T6.3 ran `sensor_noise:=plain`, today's simple noise (a 0.5 m
  white GPS, the old IMU path). `measured` switches on both sensor models, the GPS's too.
- **With the guessed GPS drift, 1.2-1.6 m:** the drift is a guess too (`gps_ublox.yaml`, until
  an RTK drive). It swamps the IMU, so those runs compare the IMUs, not T6.3's 0.15 m test.
- **With the drift off**, the GPS is white noise only, like T6.3's (0.3 m here, 0.5 m
  there): worst run 0.105 m, the same size as T6.3's 0.108-0.113 m, under the 0.15 m test.
- **Run to run:** the same seed twice gave 0.105 and 0.107 m (seed 3, old IMU): differences
  under 0.002 m are noise.
- **Not used:** a first try at seeds 2 and 3 (17 Dec) ran while the laptop left the lab's
  network; one hung for 14 h. Both were run again on 18 Dec (above).
- **This proves nothing about the real car.** It shows that the measured numbers don't
  break the simulated EKF. The car's EKF still needs a drive with ground truth (T6.8, T6.9).
- The EKFs' own `imu.yaml` is the same in both: only the simulated IMU changed.

## Pending validation

| What | Status | Then |
|---|---|---|
| `pixi run build` and the full `pixi run test` | ✅ 17 Dec: 81 packages built; 2533 tests, 0 errors, 0 failures, 8 skipped | |
| The EKF replay (T6.3's drive, the guessed IMU against the measured) | ✅ simulated ([above](#the-ekf-replay-simulated)) | a real-car replay needs a drive with ground truth (RTK) |
| The team's yes | "the IMU's parameter file" could mean `imu.yaml`: the numbers are in `imu_yahboom.yaml` and `imu.yaml` is kept | T6.5 ✅ after this |

### Still needs the car

| What | Why | How long |
|---|---|---|
| The bias from one power-up to the next | one power-up per filter setting so far | 3 × (power up, 10 min still) |
| A temperature sweep | one temperature (module about 26 °C) | a cold start to warm, 1 h |
| The 10 Hz line's source | unconfirmed: never subtracted | lidar, fans and Pi load off one at a time, 10 min each |
| Noise while driving | parked only | a drive recording (4 Dec had 0.027 rad/s a reading) |

Run so far: `test_allan.py` (12; Python until 19 Dec, now `car-fit/tests/allan.rs`), `aav_description`'s tests (273),
`aav_sim_models`' `test_imu.py` (7), the docs' and features' tests, and `ament_flake8` and
`ament_pep257` on the tool.

## Limits

- **One power-up per filter setting.** The bias from one power-up to the next is not
  measured (the proposal doesn't ask for it; T6.3 wanted it).
- **One temperature:** the Pi read 55-69 °C, the module about 26 °C; no sweep.
- **Parked only.** Driving adds vibration (4 Dec: 0.027 rad/s a reading).
- **Two hours** give the walk roughly: the longest τ (806 s) has only 9 stretches.
- **The 10 Hz line's source is unknown**, so a car without it might read quieter.
- **Gyro z as the car runs it:** the module zeroes slow yaw rates below 0.3 °/s, so its
  noise and bias are only seen with the filter off.

## The tool moved to Rust

Betsi's method and tool, in Rust since 19 Dec (Rust first, Ben, 16 Nov). Her
Python is kept at the git tag `save/allan-python-2026-12-19`.

| Then (Python) | Now (Rust, `car-fit`, no ROS) |
|---|---|
| `allan.py` | `car-fit allan`: the same `report.json`, `imu_yahboom.yaml` and the picture (`allan.svg`, was `allan.png`) |
| `allan_core.py` | `src/allan.rs`, `src/report.rs` |
| `tests/test_allan.py` (12) | `tests/allan.rs` (the same 12, the same pass marks) |
| `.npz` read by NumPy | `src/npz.rs` |
| a bag read by `rosbag2_py` | `src/bag.rs` (no ROS) |

**Checked before the Python went** (19 Dec): both tools on the same input, every number of
`report.json` compared (to 1e-9) and `imu_yahboom.yaml` line by line:

| Input | Numbers equal | Differences | YAML |
|---|---|---|---|
| synthetic, 10 min, gz zeroed (`.npz`) | 84 | 0 | same |
| synthetic, a 10 Hz tone, values held 4 times | 93 | 0 | same |
| synthetic, a strong 10 Hz tone (the intrinsic path) | 124 | 0 | same |
| Ravensim still, `sensor_noise:=measured`, 200 Hz, 11 min (a bag) | 93 | 0 | same |

## Rerun it

| What | Where |
|---|---|
| The tool | `pixi run allan <bag or .npz>` (`car-fit allan`, Rust); its maths `car-fit/src/allan.rs`, Betsi's 12 tests in `car-fit/tests/allan.rs` |
| One run's numbers again | `pixi run allan nofilter-2h.npz --out out/` (the `.npz` from Drive holds the stamps and readings) |
| The recordings, checks, register files | Drive (above); the Pi's `~/aav-lab-2026-12-17/`; Betsi's `aav-t6.5-results/lab-2026-12-17/` |
