//! Where the sun is over Carleton at a given time (`sun_time:=`), with no engine.
//!
//! | `sun_time:=` | The sun |
//! |---|---|
//! | empty (the default) | the world file's own sun, as before: the same light every run |
//! | `2026-06-21T17:30` | where it really is then, Ottawa's local time (EST or EDT by the date) |
//! | `2026-06-21T21:30Z`, `...T17:30-04:00` | the same moment, with its UTC offset said |
//!
//! The maths is NOAA's solar calculator (Meeus's *Astronomical Algorithms*, simplified):
//! good to a minute of sunrise and a tenth of a degree, for any year near ours. The map
//! frame is east-north-up (REP-103), as the campus world is laid out.
//!
//! What it changes, with `graphics:=pretty` only: which way the sun shines (so the sky,
//! the shadows and the haze follow) and the ambient light, which fades as the sun sets.
//! Night is not drawn: below the horizon the sky goes dark, but nothing lights the lamps.

use std::fmt;
use std::str::FromStr;

use crate::{SimWorld, Vec3};

/// A place on the Earth, in degrees: north and east positive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Site {
    /// Latitude, degrees north.
    pub latitude: f64,
    /// Longitude, degrees east (west is negative).
    pub longitude: f64,
}

/// Carleton University, Ottawa.
pub const CARLETON: Site = Site {
    latitude: 45.385,
    longitude: -75.696,
};

/// A moment, as the `sun_time:=` text gave it: its local date and time and its UTC offset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SunTime {
    year: i64,
    month: u32,
    day: u32,
    /// Seconds after local midnight.
    seconds: u32,
    /// Local time minus UTC, minutes (Ottawa: -300 in winter, -240 in summer).
    offset_minutes: i32,
}

/// The sun seen from a place: its height above the horizon and its compass bearing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SunPosition {
    /// Above the horizon, radians (geometric: no bending by the air).
    pub elevation: f64,
    /// Compass bearing, radians clockwise from north (east is pi/2).
    pub azimuth: f64,
}

/// `sun_time:=` text that isn't a time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BadSunTime(pub String);

impl fmt::Display for BadSunTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "sun_time {:?}: say a local time such as 2026-06-21T17:30 (or empty)",
            self.0
        )
    }
}

impl std::error::Error for BadSunTime {}

impl SunTime {
    /// A local time in Ottawa: EDT (UTC-4) from the second Sunday in March at 02:00 to
    /// the first Sunday in November at 02:00, EST (UTC-5) otherwise.
    ///
    /// # Errors
    ///
    /// [`BadSunTime`] if the date or time doesn't exist.
    pub fn ottawa(
        year: i64,
        month: u32,
        day: u32,
        hour: u32,
        minute: u32,
    ) -> Result<Self, BadSunTime> {
        let bad = || BadSunTime(format!("{year}-{month:02}-{day:02}T{hour:02}:{minute:02}"));
        if !valid_date(year, month, day) || hour > 23 || minute > 59 {
            return Err(bad());
        }
        let seconds = hour * 3600 + minute * 60;
        Ok(Self {
            year,
            month,
            day,
            seconds,
            offset_minutes: ottawa_offset(year, month, day, seconds),
        })
    }

    /// Seconds since 1970-01-01T00:00Z.
    #[must_use]
    pub fn unix_seconds(&self) -> i64 {
        days_from_civil(self.year, self.month, self.day) * 86_400 + i64::from(self.seconds)
            - i64::from(self.offset_minutes) * 60
    }

    /// Where the sun is from `site` at this moment.
    #[must_use]
    pub fn position(&self, site: Site) -> SunPosition {
        sun_position(site, self.unix_seconds())
    }

    /// `world` with its sun where it really is over Carleton now, and its ambient light
    /// faded with the sun's height ([`SunPosition::daylight`]). A world with no sun keeps
    /// none.
    #[must_use]
    pub fn light(&self, world: &SimWorld) -> SimWorld {
        self.position(CARLETON).light(world)
    }
}

impl fmt::Display for SunTime {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (h, m, s) = (
            self.seconds / 3600,
            self.seconds / 60 % 60,
            self.seconds % 60,
        );
        let sign = if self.offset_minutes < 0 { '-' } else { '+' };
        let off = self.offset_minutes.unsigned_abs();
        write!(
            f,
            "{:04}-{:02}-{:02}T{h:02}:{m:02}:{s:02}{sign}{:02}:{:02}",
            self.year,
            self.month,
            self.day,
            off / 60,
            off % 60
        )
    }
}

impl FromStr for SunTime {
    type Err = BadSunTime;

    /// `YYYY-MM-DDTHH:MM[:SS]`, Ottawa's local time; or with `Z` or `±HH:MM` after it.
    fn from_str(text: &str) -> Result<Self, Self::Err> {
        let bad = || BadSunTime(text.to_owned());
        let (date, time) = text.trim().split_once(['T', ' ']).ok_or_else(bad)?;
        let mut d = date.split('-');
        let (Some(y), Some(mo), Some(dd), None) = (d.next(), d.next(), d.next(), d.next()) else {
            return Err(bad());
        };
        let (year, month, day) = (
            y.parse::<i64>().map_err(|_| bad())?,
            mo.parse::<u32>().map_err(|_| bad())?,
            dd.parse::<u32>().map_err(|_| bad())?,
        );
        // The offset, if one is said: Z, +HH:MM or -HH:MM after the clock time.
        let (clock, offset) = if let Some(clock) = time.strip_suffix('Z') {
            (clock, Some(0))
        } else if let Some(at) = time.rfind(['+', '-']) {
            let (clock, off) = time.split_at(at);
            let sign = if off.starts_with('-') { -1 } else { 1 };
            let (oh, om) = off[1..].split_once(':').ok_or_else(bad)?;
            let (oh, om) = (
                oh.parse::<i32>().map_err(|_| bad())?,
                om.parse::<i32>().map_err(|_| bad())?,
            );
            if oh > 14 || om > 59 {
                return Err(bad());
            }
            (clock, Some(sign * (oh * 60 + om)))
        } else {
            (time, None)
        };
        let parts = clock
            .split(':')
            .map(|p| p.parse::<u32>().map_err(|_| bad()))
            .collect::<Result<Vec<_>, _>>()?;
        let (hour, minute, second) = match parts[..] {
            [h, m] => (h, m, 0),
            [h, m, s] => (h, m, s),
            _ => return Err(bad()),
        };
        if second > 59 {
            return Err(bad());
        }
        let mut t = Self::ottawa(year, month, day, hour, minute).map_err(|_| bad())?;
        t.seconds += second;
        if let Some(off) = offset {
            t.offset_minutes = off;
        }
        Ok(t)
    }
}

impl SunPosition {
    /// Which way its light travels, in the map frame (east, north, up): the opposite of
    /// the way to the sun. As SDF's `<direction>` and [`crate::Sun::direction`].
    #[must_use]
    pub fn light_direction(&self) -> Vec3 {
        let (se, ce) = self.elevation.sin_cos();
        let (sa, ca) = self.azimuth.sin_cos();
        Vec3::new(-sa * ce, -ca * ce, -se)
    }

    /// `world` with its sun here, and its ambient light faded with the sun's height
    /// ([`Self::daylight`]). A world with no sun keeps none.
    #[must_use]
    pub fn light(&self, world: &SimWorld) -> SimWorld {
        let mut lit = world.clone();
        if let Some(s) = lit.sun.as_mut() {
            s.direction = self.light_direction();
        }
        lit.ambient *= self.daylight();
        lit
    }

    /// How much of the day's ambient (sky) light is left, 0.05 to 1: all of it with the
    /// sun 15 degrees up or more, a fifth at sunset, a twentieth from the end of civil
    /// twilight (6 degrees below).
    #[must_use]
    pub fn daylight(&self) -> f32 {
        let t = ((self.elevation.to_degrees() + 6.0) / 21.0).clamp(0.0, 1.0);
        let s = t * t * (3.0 - 2.0 * t);
        (0.05 + 0.95 * s) as f32
    }
}

/// The sun from `site` at `unix` seconds (UTC): NOAA's solar position.
#[must_use]
pub fn sun_position(site: Site, unix: i64) -> SunPosition {
    let julian_day = unix as f64 / 86_400.0 + 2_440_587.5;
    let t = (julian_day - 2_451_545.0) / 36_525.0;
    let rad = f64::to_radians;
    // The sun's mean longitude and anomaly, the orbit's eccentricity.
    let l0 = (280.466_46 + t * (36_000.769_83 + t * 0.000_303_2)).rem_euclid(360.0);
    let m = 357.529_11 + t * (35_999.050_29 - 0.000_153_7 * t);
    let e = 0.016_708_634 - t * (0.000_042_037 + 0.000_000_126_7 * t);
    let centre = rad(m).sin() * (1.914_602 - t * (0.004_817 + 0.000_014 * t))
        + rad(2.0 * m).sin() * (0.019_993 - 0.000_101 * t)
        + rad(3.0 * m).sin() * 0.000_289;
    let omega = 125.04 - 1_934.136 * t;
    let lambda = l0 + centre - 0.005_69 - 0.004_78 * rad(omega).sin();
    let eps0 =
        23.0 + (26.0 + (21.448 - t * (46.815 + t * (0.000_59 - t * 0.001_813))) / 60.0) / 60.0;
    let eps = rad(eps0 + 0.002_56 * rad(omega).cos());
    let declination = (eps.sin() * rad(lambda).sin()).asin();
    // The equation of time, minutes: the true sun against the clock's.
    let y = (eps / 2.0).tan().powi(2);
    let (l0r, mr) = (rad(l0), rad(m));
    let eq_time = 4.0
        * (y * (2.0 * l0r).sin() - 2.0 * e * mr.sin() + 4.0 * e * y * mr.sin() * (2.0 * l0r).cos()
            - 0.5 * y * y * (4.0 * l0r).sin()
            - 1.25 * e * e * (2.0 * mr).sin())
        .to_degrees();
    let utc_minutes = (unix.rem_euclid(86_400)) as f64 / 60.0;
    let solar_minutes = utc_minutes + eq_time + 4.0 * site.longitude;
    let hour_angle = rad(solar_minutes / 4.0 - 180.0);
    let lat = rad(site.latitude);
    let cos_zenith = (lat.sin() * declination.sin()
        + lat.cos() * declination.cos() * hour_angle.cos())
    .clamp(-1.0, 1.0);
    let elevation = std::f64::consts::FRAC_PI_2 - cos_zenith.acos();
    // From the south, westward; turned to a compass bearing.
    let from_south = hour_angle
        .sin()
        .atan2(hour_angle.cos() * lat.sin() - declination.tan() * lat.cos());
    let azimuth = (from_south + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU);
    SunPosition { elevation, azimuth }
}

/// Minutes Ottawa's clocks run from UTC on that local date and time: -240 (EDT) from the
/// second Sunday in March at 02:00 to the first Sunday in November at 02:00, else -300.
fn ottawa_offset(year: i64, month: u32, day: u32, seconds: u32) -> i32 {
    let starts = nth_sunday(year, 3, 2);
    let ends = nth_sunday(year, 11, 1);
    let at = days_from_civil(year, month, day) * 86_400 + i64::from(seconds);
    let summer = at >= days_from_civil(year, 3, starts) * 86_400 + 7_200
        && at < days_from_civil(year, 11, ends) * 86_400 + 7_200;
    if summer {
        -240
    } else {
        -300
    }
}

/// The day of the month of the `n`th Sunday.
fn nth_sunday(year: i64, month: u32, n: u32) -> u32 {
    // 1970-01-01 was a Thursday: day 0 is weekday 4, with Sunday 0.
    let first = (days_from_civil(year, month, 1) + 4).rem_euclid(7) as u32;
    1 + (7 - first) % 7 + 7 * (n - 1)
}

fn valid_date(year: i64, month: u32, day: u32) -> bool {
    let leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
    let days = match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 if leap => 29,
        2 => 28,
        _ => return false,
    };
    (1..=days).contains(&day)
}

/// Days from 1970-01-01 (Howard Hinnant's days-from-civil, proleptic Gregorian).
fn days_from_civil(year: i64, month: u32, day: u32) -> i64 {
    let y = if month <= 2 { year - 1 } else { year };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let m = i64::from(month);
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + i64::from(day) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sun's centre this far below the horizon is sunrise or sunset as published:
    /// its radius and the air's bending, 0.833 degrees.
    const RISE: f64 = -0.833;

    fn elevation_at(year: i64, month: u32, day: u32, minute_of_day: f64) -> f64 {
        let t = SunTime::ottawa(year, month, day, 0, 0).unwrap();
        let unix = t.unix_seconds() + (minute_of_day * 60.0) as i64;
        sun_position(CARLETON, unix).elevation.to_degrees()
    }

    /// The local minute the sun's centre crosses [`RISE`] between `lo` and `hi`.
    fn crossing(date: (i64, u32, u32), mut lo: f64, mut hi: f64) -> f64 {
        let f = |m: f64| elevation_at(date.0, date.1, date.2, m) - RISE;
        let rising = f(lo) < 0.0;
        for _ in 0..40 {
            let mid = (lo + hi) / 2.0;
            if (f(mid) < 0.0) == rising {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    fn minutes(h: f64, m: f64) -> f64 {
        h * 60.0 + m
    }

    /// Noon's height and bearing: the highest the sun gets that day, due south.
    fn noon(year: i64, month: u32, day: u32) -> SunPosition {
        let t = SunTime::ottawa(year, month, day, 0, 0).unwrap();
        (0..24 * 60)
            .map(|m| sun_position(CARLETON, t.unix_seconds() + m * 60))
            .max_by(|a, b| a.elevation.total_cmp(&b.elevation))
            .unwrap()
    }

    #[test]
    fn noon_height_and_bearing_on_the_solstices() {
        // 90 - 45.385 +/- 23.44 degrees.
        let june = noon(2026, 6, 21);
        assert!(
            (june.elevation.to_degrees() - 68.05).abs() < 0.1,
            "{june:?}"
        );
        assert!((june.azimuth.to_degrees() - 180.0).abs() < 1.0, "{june:?}");
        let december = noon(2026, 12, 21);
        assert!(
            (december.elevation.to_degrees() - 21.18).abs() < 0.1,
            "{december:?}"
        );
        assert!(
            (december.azimuth.to_degrees() - 180.0).abs() < 1.0,
            "{december:?}"
        );
    }

    #[test]
    fn sunrise_and_sunset_match_the_almanac() {
        // Ottawa's published times (NRC, timeanddate.com), local clock time.
        let cases = [
            ((2026, 6, 21), minutes(5.0, 15.0), minutes(20.0, 52.0)),
            ((2026, 12, 21), minutes(7.0, 41.0), minutes(16.0, 22.0)),
        ];
        for (date, rise, set) in cases {
            let got_rise = crossing(date, minutes(3.0, 0.0), minutes(12.0, 0.0));
            let got_set = crossing(date, minutes(13.0, 0.0), minutes(23.0, 0.0));
            assert!(
                (got_rise - rise).abs() < 5.0,
                "{date:?} rise {got_rise} want {rise}"
            );
            assert!(
                (got_set - set).abs() < 5.0,
                "{date:?} set {got_set} want {set}"
            );
        }
    }

    #[test]
    fn the_light_comes_from_the_sun() {
        // Mid-morning in June: the sun in the south-east, so its light goes north-west
        // and down.
        let p = "2026-06-21T10:00"
            .parse::<SunTime>()
            .unwrap()
            .position(CARLETON);
        let d = p.light_direction();
        assert!(d.x < 0.0 && d.y > 0.0 && d.z < 0.0, "{d:?}");
        assert!((d.length() - 1.0).abs() < 1e-9);
        // Late afternoon: from the west.
        let p = "2026-06-21T18:00"
            .parse::<SunTime>()
            .unwrap()
            .position(CARLETON);
        assert!(p.light_direction().x > 0.0);
    }

    #[test]
    fn the_sky_light_fades_at_dusk() {
        let at = |deg: f64| {
            SunPosition {
                elevation: deg.to_radians(),
                azimuth: 0.0,
            }
            .daylight()
        };
        assert!((at(60.0) - 1.0).abs() < 1e-6);
        assert!((at(15.0) - 1.0).abs() < 1e-6);
        assert!(at(0.0) > 0.1 && at(0.0) < 0.3);
        assert!((at(-10.0) - 0.05).abs() < 1e-6);
    }

    #[test]
    fn ottawa_keeps_summer_time() {
        // 2026: from Sunday 8 March to Sunday 1 November.
        assert_eq!(nth_sunday(2026, 3, 2), 8);
        assert_eq!(nth_sunday(2026, 11, 1), 1);
        let winter: SunTime = "2026-01-15T12:00".parse().unwrap();
        let summer: SunTime = "2026-07-15T12:00".parse().unwrap();
        assert_eq!(winter.offset_minutes, -300);
        assert_eq!(summer.offset_minutes, -240);
        assert_eq!(
            "2026-03-08T01:59"
                .parse::<SunTime>()
                .unwrap()
                .offset_minutes,
            -300
        );
        assert_eq!(
            "2026-03-08T03:00"
                .parse::<SunTime>()
                .unwrap()
                .offset_minutes,
            -240
        );
    }

    #[test]
    fn reads_the_iso_forms() {
        let local: SunTime = "2026-06-21T17:30".parse().unwrap();
        let utc: SunTime = "2026-06-21T21:30Z".parse().unwrap();
        let offset: SunTime = "2026-06-21T17:30:00-04:00".parse().unwrap();
        assert_eq!(local.unix_seconds(), utc.unix_seconds());
        assert_eq!(local.unix_seconds(), offset.unix_seconds());
        assert_eq!(local.to_string(), "2026-06-21T17:30:00-04:00");
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        for bad in [
            "",
            "noon",
            "2026-02-30T12:00",
            "2026-06-21T25:00",
            "2026-06-21",
        ] {
            assert!(bad.parse::<SunTime>().is_err(), "{bad}");
        }
    }

    #[test]
    fn lights_the_world_and_keeps_the_rest() {
        let world = SimWorld::test_world();
        let t: SunTime = "2026-12-21T15:30".parse().unwrap();
        let lit = t.light(&world);
        assert_eq!(lit.shapes, world.shapes);
        let sun = lit.sun.unwrap();
        // Low in the south-west: its light goes north-east and only a little down.
        assert!(sun.direction.x > 0.0 && sun.direction.y > 0.0);
        assert!(sun.direction.z > -0.3 && sun.direction.z < 0.0);
        assert!(lit.ambient < world.ambient);
    }
}
