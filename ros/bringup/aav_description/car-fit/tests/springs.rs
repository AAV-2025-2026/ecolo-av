//! The body on springs fitted from a drive: `tools/tests/test_fit_springs.py`'s five tests,
//! ported, on the same synthetic drives (the noise from car-fit's generator).

use car_fit::signals::drive;
use car_fit::springs::{self, Spring, MAST_SMOOTH};

const H: f64 = 0.55;
const BODY: [(f64, f64, f64); 2] = [(1.8, 0.4, 0.6), (2.2, 0.3, 0.4)];
const MAST: (f64, f64, f64) = (8.0, 0.08, 0.3);

fn close(got: f64, want: f64, share: f64) -> bool {
    (got - want).abs() <= share * want.abs()
}

fn body(found: &springs::Fit) -> [Spring; 2] {
    [found.pitch.expect("pitch"), found.roll.expect("roll")]
}

#[test]
fn a_body_without_a_mast_fits_exactly() {
    let [t, gx, gy, v, r] = drive(40.0, 0.0, false, 3);
    let found = springs::fit(&t, &gx, &gy, &v, &r, 0.0);
    for (s, (f, z, g)) in body(&found).iter().zip(BODY) {
        assert!(s.steps >= 2);
        assert!(close(s.frequency, f, 0.02), "{s:?}");
        assert!((s.damping - z).abs() < 0.02, "{s:?}");
        assert!(close(s.gyration(H).unwrap_or(0.0), g, 0.03), "{s:?}");
    }
    let mast = found.mast_pitch.expect("mast");
    assert_eq!(mast.frequency, 0.0);
    assert!(mast
        .doubt
        .is_some_and(|d| d.to_string().contains("no mast")));
}

#[test]
fn the_body_and_its_mast_from_a_noisy_imu() {
    let [t, gx, gy, v, r] = drive(40.0, 0.002, true, 3);
    let found = springs::fit(&t, &gx, &gy, &v, &r, MAST_SMOOTH);
    for (s, (f, z, g)) in body(&found).iter().zip(BODY) {
        assert!(close(s.frequency, f, 0.03), "{s:?}");
        assert!((s.damping - z).abs() < 0.03, "{s:?}");
        assert!(close(s.gyration(H).unwrap_or(0.0), g, 0.05), "{s:?}");
    }
    for mast in [found.mast_pitch, found.mast_roll] {
        let m = mast.expect("mast");
        assert!(close(m.frequency, MAST.0, 0.05), "{m:?}");
        assert!((m.damping - MAST.1).abs() < 0.03, "{m:?}");
        assert!(close(1.0 / m.gain, MAST.2, 0.1), "{m:?}");
    }
    let lines = springs::yaml_lines(&found, H).join("\n");
    assert!(lines.contains("imu_link:") && lines.contains("length: 0."));
}

#[test]
fn no_steps_no_fit() {
    let t: Vec<f64> = (0..400).map(|i| f64::from(i) * 0.005).collect();
    let flat = vec![0.0; 400];
    let found = springs::fit(&t, &flat, &flat, &flat, &flat, MAST_SMOOTH);
    assert!(found.pitch.is_none() && found.roll.is_none());
    assert!(springs::yaml_lines(&found, H)
        .join("\n")
        .contains("not fitted"));
}

#[test]
fn vehicle_yaml_lines_from_a_csv() {
    let [t, gx, gy, v, r] = drive(40.0, 0.0, false, 3);
    let mut text = String::from("t,gyro_x,gyro_y,gyro_z,speed\n");
    for i in 0..t.len() {
        text += &format!("{:e},{:e},{:e},{:e},{:e}\n", t[i], gx[i], gy[i], r[i], v[i]);
    }
    let d = springs::read_csv(&text, 1.561).expect("csv");
    let found = springs::fit(&d.t, &d.gyro_x, &d.gyro_y, &d.speed, &d.yaw_rate, 0.0);
    let lines = springs::yaml_lines(&found, H);
    assert_eq!(lines[0], "body_springs:");
    assert!(lines.iter().any(|l| l.trim().starts_with("frequency: 1.8")));
}

#[test]
fn a_csv_without_its_columns_is_refused() {
    assert_eq!(
        springs::read_csv("t,speed\n0,0\n", 1.5),
        Err(springs::CsvError::Columns)
    );
    assert_eq!(
        springs::read_csv("t,gyro_x,gyro_y,speed,steer\n0,x,0,0,0\n", 1.5),
        Err(springs::CsvError::Number(2))
    );
}
