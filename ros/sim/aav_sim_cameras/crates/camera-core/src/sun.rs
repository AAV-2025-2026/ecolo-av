//! Where the sun is over Carleton at a given time (`sun_time:=`), with no engine.
//!
//! | `sun_time:=` | The sun |
//! |---|---|
//! | empty (the default) | the world file's own sun, as before: the same light every run |
//! | `2026-06-21T17:30` | where it really is then, Ottawa's local time (EST or EDT by the date) |
//! | `2026-06-21T21:30Z`, `...T17:30-04:00` | the same moment, with its UTC offset said |
//! | `12:00`, `21:30:15` (a time alone; [`SunTime::parse_at`]) | today in Ottawa at that time (the views' `#sun=12:00`, `AAV_SUN`) |
//!
//! The maths is NOAA's solar calculator (Meeus's *Astronomical Algorithms*, simplified):
//! good to a minute of sunrise and a tenth of a degree, for any year near ours. The map
//! frame is east-north-up (REP-103), as the campus world is laid out.
//!
//! What it changes, with `graphics:=pretty` only: which way the sun shines (so the sky,
//! the shadows and the haze follow) and the ambient light, which fades as the sun sets.
//! Round sunset the pretty sky turns to a dusk ([`dusk`]); after dark the views light the
//! street lamps (`crate::lamps`): Ravensim's cameras draw none.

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

impl SunTime {
    /// `text` as [`FromStr`] reads it, or a time alone (`HH:MM`, `HH:MM:SS`): that time
    /// on the day it is in Ottawa at `unix_now` (seconds since 1970, UTC).
    ///
    /// # Errors
    ///
    /// [`BadSunTime`] if it is neither.
    pub fn parse_at(text: &str, unix_now: i64) -> Result<Self, BadSunTime> {
        let text = text.trim();
        if text.contains(['T', ' ', '-']) {
            return text.parse();
        }
        let (year, month, day) = ottawa_date(unix_now);
        format!("{year:04}-{month:02}-{day:02}T{text}")
            .parse()
            .map_err(|_| BadSunTime(text.to_owned()))
    }
}

/// The date in Ottawa at `unix` seconds (UTC): (year, month, day).
#[must_use]
pub fn ottawa_date(unix: i64) -> (i64, u32, u32) {
    civil_from_days((unix + ottawa_offset_at(unix)).div_euclid(86_400))
}

/// Ottawa's clock at `unix` seconds (UTC), in hours after its midnight.
#[must_use]
pub fn ottawa_hours(unix: i64) -> f64 {
    (unix + ottawa_offset_at(unix)).rem_euclid(86_400) as f64 / 3600.0
}

/// Ottawa's offset from UTC at `unix`, seconds.
fn ottawa_offset_at(unix: i64) -> i64 {
    // EST first, then the offset that date and time really has (EDT in summer).
    let (y, m, d) = civil_from_days((unix - 5 * 3600).div_euclid(86_400));
    let seconds = (unix - 5 * 3600).rem_euclid(86_400) as u32;
    i64::from(ottawa_offset(y, m, d, seconds)) * 60
}

/// The date of a day number from 1970-01-01 (Howard Hinnant's civil-from-days).
fn civil_from_days(days: i64) -> (i64, u32, u32) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let year = yoe + era * 400 + i64::from(month <= 2);
    (year, month, day)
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

    /// How much of the day's ambient (sky) light is left, [`NIGHT_FLOOR`] to 1: all of
    /// it with the sun 15 degrees up or more, about two fifths at sunset, the night's floor
    /// from the end of civil twilight (6 degrees below). Ben, 5 Dec, of the views at 21:00:
    /// "too dark. Needs some ambient light": the floor is the moon and the city's glow, so
    /// the roads, the buildings and the trees still read at night (a twentieth before).
    #[must_use]
    pub fn daylight(&self) -> f32 {
        let t = ((self.elevation.to_degrees() + 6.0) / 21.0).clamp(0.0, 1.0);
        let s = t * t * (3.0 - 2.0 * t);
        (NIGHT_FLOOR + (1.0 - NIGHT_FLOOR) * s as f32).min(1.0)
    }
}

/// The ambient light left at night, as a share of the day's: moonlight and the city's
/// glow off the clouds (Ottawa's sky is never black).
pub const NIGHT_FLOOR: f32 = 0.3;

/// How much it is night, 0 (the sun 2 degrees up or more) to 1 (6 degrees below, the end
/// of civil twilight), from the way the sun's light travels (map frame, east-north-up):
/// the ambient turns moonlight blue-grey and the sun's own light goes out as it rises.
#[must_use]
pub fn night_share(light_direction: Vec3) -> f32 {
    smooth_step((2.0 - elevation_degrees(light_direction)) / 8.0) as f32
}

/// The sun's height above the horizon, degrees, from the way its light travels.
#[must_use]
pub fn elevation_degrees(light_direction: Vec3) -> f64 {
    let len = (light_direction.x.powi(2) + light_direction.y.powi(2) + light_direction.z.powi(2))
        .sqrt()
        .max(1e-9);
    (-light_direction.z / len)
        .clamp(-1.0, 1.0)
        .asin()
        .to_degrees()
}

/// 0 below 0, 1 above 1, smooth between.
fn smooth_step(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// How the pretty sky (Bevy's atmosphere) is drawn round sunset ([`dusk`]): nothing
/// changes with the sun 2 degrees up or more.
///
/// Why: with the sun just under the horizon its light reaches the sky overhead along a
/// path hundreds of km long, low in the air, which takes its blue out. Bevy's Earth air
/// then drew the top of the sky a dark red-brown (6 Dec, 16:30), and from 6 degrees down
/// black, where a real December sky over Ottawa is deep blue overhead and warm at the
/// horizon under the sun. What makes it blue is the ozone on that long path, which takes
/// the orange and the red out (the Chappuis band, Hulburt 1953), and an eye (or a camera)
/// opening up as the light goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dusk {
    /// The air's ozone, times Earth's (1 by day): the light from overhead loses more of
    /// its green and red. A sky lit from high up barely feels it.
    pub ozone: f32,
    /// The ozone's red absorption, times more again (1 by day): Bevy's ozone takes three
    /// times more green than red, which alone turned the sky violet, not blue.
    pub ozone_red: f32,
    /// How many times brighter the sun shines into the air (1 by day): the sky brightens
    /// as an eye adapts. The ground doesn't: the atmosphere already puts the sun out for
    /// everything under the horizon's line (measured 6 Dec: the same ground at 1 and 10
    /// times). Past the end of nautical twilight it goes to 0: the night's sky is the
    /// city's glow, not the sun's.
    pub sun_gain: f32,
}

impl Dusk {
    /// The day's: Bevy's Earth, the sun as it is.
    pub const DAY: Self = Self {
        ozone: 1.0,
        ozone_red: 1.0,
        sun_gain: 1.0,
    };
}

/// The most ozone the dusk sky gets, times Earth's (from the sun 4 degrees under).
pub const DUSK_OZONE: f32 = 8.0;
/// The ozone's red, times more again, at the most.
pub const DUSK_OZONE_RED: f32 = 2.5;
/// The most the sun shines into the air, times its day's (7 degrees under): the sky at
/// 17:00 in December a deep blue, not black.
pub const DUSK_SUN_GAIN: f32 = 100.0;

/// The dusk sky for the sun's light travelling this way (map frame, east-north-up):
/// [`Dusk::DAY`] with the sun 2 degrees up or more; the ozone grows to [`DUSK_OZONE`]
/// by 4 degrees under, the sun's gain to [`DUSK_SUN_GAIN`] by 7 under (in even steps of
/// brightness), and the sun goes out between 8 and 12 under.
#[must_use]
pub fn dusk(light_direction: Vec3) -> Dusk {
    let below = 2.0 - elevation_degrees(light_direction);
    let ozone = smooth_step(below / 6.0) as f32;
    let gain = smooth_step(below / 9.0) as f32;
    let out = 1.0 - smooth_step((below - 10.0) / 4.0) as f32;
    Dusk {
        ozone: 1.0 + (DUSK_OZONE - 1.0) * ozone,
        ozone_red: 1.0 + (DUSK_OZONE_RED - 1.0) * ozone,
        sun_gain: DUSK_SUN_GAIN.powf(gain) * out,
    }
}

/// The night sky's own glow, linear RGB, as a share of [`NIGHT_GLOW`]: the city's light off
/// the air and the clouds, with the moon's. Under Bevy's atmosphere it is what is behind
/// the air (by day: black, space).
#[must_use]
pub fn night_glow(light_direction: Vec3) -> [f32; 3] {
    let night = night_share(light_direction);
    NIGHT_GLOW.map(|c| c * night)
}

/// The glow at full night, linear RGB: a dark slate blue.
pub const NIGHT_GLOW: [f32; 3] = [0.016, 0.026, 0.07];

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

    #[test]
    fn a_time_alone_is_today_in_ottawa() {
        // 2026-12-05T21:00 in Ottawa is 2026-12-06T02:00Z: still the 5th there.
        let now = SunTime::ottawa(2026, 12, 5, 21, 0).unwrap().unix_seconds();
        assert_eq!(ottawa_date(now), (2026, 12, 5));
        assert!((ottawa_hours(now) - 21.0).abs() < 1e-9);
        let noon = SunTime::parse_at("12:00", now).unwrap();
        assert_eq!(noon, SunTime::ottawa(2026, 12, 5, 12, 0).unwrap());
        assert_eq!(
            SunTime::parse_at("07:30:15", now).unwrap().to_string(),
            "2026-12-05T07:30:15-05:00"
        );
        // Summer: EDT, and the date in Ottawa, not in UTC.
        let june = SunTime::ottawa(2026, 6, 21, 23, 30).unwrap().unix_seconds();
        assert_eq!(ottawa_date(june), (2026, 6, 21));
        assert_eq!(
            SunTime::parse_at("17:30", june).unwrap().to_string(),
            "2026-06-21T17:30:00-04:00"
        );
        // The full form is kept; anything else is refused.
        assert_eq!(
            SunTime::parse_at("2026-06-21T17:30", now).unwrap(),
            "2026-06-21T17:30".parse().unwrap()
        );
        for bad in ["noon", "25:00", "12", "12:61", ""] {
            assert!(SunTime::parse_at(bad, now).is_err(), "{bad}");
        }
    }

    #[test]
    fn days_go_both_ways() {
        for (y, m, d) in [(1970, 1, 1), (2000, 2, 29), (2026, 12, 31), (2027, 3, 1)] {
            assert_eq!(civil_from_days(days_from_civil(y, m, d)), (y, m, d));
        }
    }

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
        assert!(at(0.0) > 0.35 && at(0.0) < 0.5);
        assert!((at(-10.0) - NIGHT_FLOOR).abs() < 1e-6);
    }

    #[test]
    fn night_comes_after_sunset() {
        let share = |deg: f64| {
            night_share(
                SunPosition {
                    elevation: deg.to_radians(),
                    azimuth: 1.0,
                }
                .light_direction(),
            )
        };
        assert_eq!(share(30.0), 0.0);
        assert_eq!(share(2.0), 0.0);
        assert!(share(-2.0) > 0.3 && share(-2.0) < 0.7);
        assert_eq!(share(-6.0), 1.0);
        assert_eq!(share(-40.0), 1.0);
    }

    #[test]
    fn the_dusk_sky_changes_nothing_by_day() {
        let at = |deg: f64| {
            dusk(
                SunPosition {
                    elevation: deg.to_radians(),
                    azimuth: 3.0,
                }
                .light_direction(),
            )
        };
        assert_eq!(at(21.0), Dusk::DAY);
        assert_eq!(at(2.0), Dusk::DAY);
        // Sunset: some of each.
        let sunset = at(-0.8);
        assert!(
            sunset.ozone > 1.0 && sunset.ozone < DUSK_OZONE,
            "{sunset:?}"
        );
        assert!(
            sunset.sun_gain > 1.0 && sunset.sun_gain < DUSK_SUN_GAIN,
            "{sunset:?}"
        );
        // The ozone whole from 4 under, the sun's gain from 7 under, and out by 12 under.
        let deep = at(-7.0);
        assert!((deep.ozone - DUSK_OZONE).abs() < 1e-6, "{deep:?}");
        assert!((deep.ozone_red - DUSK_OZONE_RED).abs() < 1e-6, "{deep:?}");
        assert!((deep.sun_gain - DUSK_SUN_GAIN).abs() < 1e-3, "{deep:?}");
        assert!(at(-10.0).sun_gain < DUSK_SUN_GAIN && at(-10.0).sun_gain > 0.0);
        assert_eq!(at(-12.0).sun_gain, 0.0);
        assert_eq!(at(-40.0).sun_gain, 0.0);
        // The night's glow: none by day, whole at night.
        let up = SunPosition {
            elevation: 0.5,
            azimuth: 3.0,
        };
        let down = SunPosition {
            elevation: -0.3,
            azimuth: 3.0,
        };
        assert_eq!(night_glow(up.light_direction()), [0.0; 3]);
        assert_eq!(night_glow(down.light_direction()), NIGHT_GLOW);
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
