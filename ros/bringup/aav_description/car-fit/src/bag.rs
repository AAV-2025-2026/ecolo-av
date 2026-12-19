//! A recorded drive read straight from its MCAP files, with no ROS (Places as the home,
//! step 5: ⑤ Process runs `car-fit` on the Orin while parked, or on a laptop's copy).
//!
//! | Part | Reads |
//! |---|---|
//! | MCAP | the records (the spec: <https://mcap.dev/spec>): Channel and Message, inside Chunks too: uncompressed (`tools/record.sh`, the record strip) or zstd (a mapping drive, `--mapping`: rosbag2's `zstd_fast`), unpacked by `ruzstd` (pure Rust). Another compression (lz4) is counted and skipped |
//! | CDR | ROS 2's little-endian XCDR1: `sensor_msgs/Imu`, `nav_msgs/Odometry`, `ackermann_msgs/AckermannDriveStamped`, `aav_interfaces/ActuatorState`, `geometry_msgs/TwistStamped` |
//!
//! Every reader returns `Result`, never panics on a short or odd message.

use std::{
    collections::HashMap,
    fmt,
    path::{Path, PathBuf},
};

/// The MCAP magic, at both ends of a file.
const MAGIC: &[u8; 8] = b"\x89MCAP0\r\n";

/// Why a bag can't be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BagError {
    /// A file or folder could not be read.
    Io(String),
    /// Not an MCAP file, or cut short.
    Format(String),
    /// A message shorter than its type.
    Short(&'static str),
}

impl fmt::Display for BagError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Format(e) => write!(f, "not a readable MCAP file: {e}"),
            Self::Short(t) => write!(f, "a {t} message is cut short"),
        }
    }
}

impl std::error::Error for BagError {}

/// One message: its topic's index in [`Bag::topics`], its log time (s) and its CDR bytes.
#[derive(Debug, Clone, PartialEq)]
pub struct Message {
    /// Its topic's index in [`Bag::topics`].
    pub topic: usize,
    /// s: when it was recorded.
    pub log_time: f64,
    /// Its CDR bytes.
    pub data: Vec<u8>,
}

/// The messages of the topics asked for, in log-time order.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Bag {
    /// The topics found, of those asked for.
    pub topics: Vec<String>,
    /// Their messages, by log time.
    pub messages: Vec<Message>,
    /// Compressed chunks skipped (their compression's name).
    pub skipped: Vec<String>,
    /// The files read.
    pub files: Vec<PathBuf>,
}

fn u16_at(b: &[u8], i: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(i..i + 2)?.try_into().ok()?))
}
fn u32_at(b: &[u8], i: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(i..i + 4)?.try_into().ok()?))
}
fn u64_at(b: &[u8], i: usize) -> Option<u64> {
    Some(u64::from_le_bytes(b.get(i..i + 8)?.try_into().ok()?))
}
fn usize_of(v: u64) -> Option<usize> {
    usize::try_from(v).ok()
}
/// An MCAP string (u32 length, then bytes) at `i`: it, and the index after.
fn string_at(b: &[u8], i: usize) -> Option<(String, usize)> {
    let n = usize_of(u64::from(u32_at(b, i)?))?;
    let s = b.get(i + 4..i + 4 + n)?;
    Some((String::from_utf8_lossy(s).into_owned(), i + 4 + n))
}

/// Nanoseconds to seconds: whole seconds and the rest, each exact in an f64.
fn seconds(ns: u64) -> f64 {
    let whole = u32::try_from(ns / 1_000_000_000).unwrap_or(u32::MAX);
    let rest = u32::try_from(ns % 1_000_000_000).unwrap_or(0);
    f64::from(whole) + f64::from(rest) * 1e-9
}

/// The records in `b` (opcode, body), read until the end or the footer.
fn records(b: &[u8]) -> Result<Vec<(u8, &[u8])>, BagError> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let op = b[i];
        let len = u64_at(b, i + 1)
            .and_then(usize_of)
            .ok_or_else(|| BagError::Format("a record's length".into()))?;
        let body = b
            .get(i + 9..i + 9 + len)
            .ok_or_else(|| BagError::Format("a record runs past the end".into()))?;
        out.push((op, body));
        i += 9 + len;
        // The footer (0x02): the end.
        if op == 0x02 {
            break;
        }
    }
    Ok(out)
}

/// One file's records into the bag: its channels (topic names), its messages on `wanted`.
fn read_records(
    recs: &[(u8, &[u8])],
    wanted: &[&str],
    channels: &mut HashMap<u16, Option<usize>>,
    bag: &mut Bag,
) -> Result<(), BagError> {
    for &(op, body) in recs {
        match op {
            // Channel: id, schema id, topic, encoding, metadata.
            0x04 => {
                let id = u16_at(body, 0).ok_or(BagError::Short("channel"))?;
                let (topic, _) = string_at(body, 4).ok_or(BagError::Short("channel"))?;
                let index = wanted.iter().position(|w| *w == topic).map(|_| {
                    bag.topics
                        .iter()
                        .position(|t| *t == topic)
                        .unwrap_or_else(|| {
                            bag.topics.push(topic.clone());
                            bag.topics.len() - 1
                        })
                });
                channels.insert(id, index);
            }
            // Message: channel id, sequence, log time, publish time, data.
            0x05 => {
                let id = u16_at(body, 0).ok_or(BagError::Short("message"))?;
                if let Some(Some(topic)) = channels.get(&id) {
                    let t = u64_at(body, 6).ok_or(BagError::Short("message"))?;
                    bag.messages.push(Message {
                        topic: *topic,
                        log_time: seconds(t),
                        data: body.get(22..).unwrap_or_default().to_vec(),
                    });
                }
            }
            // Chunk: start, end, size, crc, compression, records' length, records.
            0x06 => {
                let (compression, at) = string_at(body, 28).ok_or(BagError::Short("chunk"))?;
                let n = u64_at(body, at)
                    .and_then(usize_of)
                    .ok_or(BagError::Short("chunk"))?;
                let inner = body
                    .get(at + 8..at + 8 + n)
                    .ok_or(BagError::Short("chunk"))?;
                match compression.as_str() {
                    "" => read_records(&records(inner)?, wanted, channels, bag)?,
                    "zstd" => {
                        let size = u64_at(body, 16)
                            .and_then(usize_of)
                            .ok_or(BagError::Short("chunk"))?;
                        let plain = unzstd(inner, size)?;
                        read_records(&records(&plain)?, wanted, channels, bag)?;
                    }
                    _ => bag.skipped.push(compression),
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// Bytes: the most one chunk may hold once unpacked (rosbag2 writes 4 MB chunks by
/// default; a broken size field must not ask for the whole memory).
const MOST_CHUNK: usize = 1 << 30;

/// A zstd chunk's records, `size` bytes once unpacked (the chunk says so).
fn unzstd(packed: &[u8], size: usize) -> Result<Vec<u8>, BagError> {
    if size > MOST_CHUNK {
        return Err(BagError::Format(format!("a zstd chunk of {size} bytes")));
    }
    let mut out = Vec::with_capacity(size);
    ruzstd::decoding::FrameDecoder::new()
        .decode_all_to_vec(packed, &mut out)
        .map_err(|e| BagError::Format(format!("a zstd chunk: {e}")))?;
    if out.len() == size {
        Ok(out)
    } else {
        Err(BagError::Format(format!(
            "a zstd chunk gave {} bytes, not {size}",
            out.len()
        )))
    }
}

/// The `.mcap` files of a bag folder (and its `before/` pre-roll), or one file.
///
/// # Errors
/// When the folder can't be read.
pub fn files_of(path: &Path) -> Result<Vec<PathBuf>, BagError> {
    if path.is_file() {
        return Ok(vec![path.to_path_buf()]);
    }
    let mut out = Vec::new();
    let mut dirs = vec![path.to_path_buf()];
    while let Some(d) = dirs.pop() {
        let entries =
            std::fs::read_dir(&d).map_err(|e| BagError::Io(format!("{}: {e}", d.display())))?;
        for e in entries.filter_map(Result::ok) {
            let p = e.path();
            if p.is_dir() {
                dirs.push(p);
            } else if p.extension().is_some_and(|x| x == "mcap") {
                out.push(p);
            }
        }
    }
    out.sort();
    Ok(out)
}

/// Read the messages on `wanted` from the bag at `path` (a folder or a file), sorted by
/// log time.
///
/// # Errors
/// A file that can't be read or isn't MCAP.
pub fn read(path: &Path, wanted: &[&str]) -> Result<Bag, BagError> {
    let mut bag = Bag::default();
    for f in files_of(path)? {
        let b = std::fs::read(&f).map_err(|e| BagError::Io(format!("{}: {e}", f.display())))?;
        if b.get(..8) != Some(MAGIC.as_slice()) {
            return Err(BagError::Format(format!("{}: no magic", f.display())));
        }
        let mut channels = HashMap::new();
        read_records(&records(&b[8..])?, wanted, &mut channels, &mut bag)?;
        bag.files.push(f);
    }
    bag.messages
        .sort_by(|a, b| a.log_time.total_cmp(&b.log_time));
    Ok(bag)
}

/// A CDR message being read: XCDR1, little endian, aligned from after the 4-byte header.
#[derive(Debug)]
pub struct Cdr<'a> {
    b: &'a [u8],
    i: usize,
    what: &'static str,
}

impl<'a> Cdr<'a> {
    /// # Errors
    /// Shorter than its header, or big endian.
    pub fn new(b: &'a [u8], what: &'static str) -> Result<Self, BagError> {
        // 0x00 0x01: CDR little endian.
        match b.get(..2) {
            Some([0, 1]) => Ok(Self {
                b: b.get(4..).ok_or(BagError::Short(what))?,
                i: 0,
                what,
            }),
            Some(_) => Err(BagError::Format(format!("{what}: not little-endian CDR"))),
            None => Err(BagError::Short(what)),
        }
    }

    fn align(&mut self, n: usize) {
        self.i = self.i.div_ceil(n) * n;
    }

    fn take<const N: usize>(&mut self) -> Result<[u8; N], BagError> {
        self.align(N);
        let s = self
            .b
            .get(self.i..self.i + N)
            .ok_or(BagError::Short(self.what))?;
        self.i += N;
        s.try_into().map_err(|_| BagError::Short(self.what))
    }

    /// # Errors
    /// Cut short.
    pub fn f64(&mut self) -> Result<f64, BagError> {
        Ok(f64::from_le_bytes(self.take()?))
    }
    /// # Errors
    /// Cut short.
    pub fn f32(&mut self) -> Result<f64, BagError> {
        Ok(f64::from(f32::from_le_bytes(self.take()?)))
    }
    /// # Errors
    /// Cut short.
    pub fn u32(&mut self) -> Result<u32, BagError> {
        Ok(u32::from_le_bytes(self.take()?))
    }
    /// # Errors
    /// Cut short.
    pub fn i32(&mut self) -> Result<i32, BagError> {
        Ok(i32::from_le_bytes(self.take()?))
    }
    /// # Errors
    /// Cut short.
    pub fn string(&mut self) -> Result<String, BagError> {
        let n = usize_of(u64::from(self.u32()?)).ok_or(BagError::Short(self.what))?;
        let s = self
            .b
            .get(self.i..self.i + n)
            .ok_or(BagError::Short(self.what))?;
        self.i += n;
        Ok(String::from_utf8_lossy(s.strip_suffix(&[0]).unwrap_or(s)).into_owned())
    }
    /// `std_msgs/Header`: its stamp (s); the frame skipped.
    ///
    /// # Errors
    /// Cut short.
    pub fn header(&mut self) -> Result<f64, BagError> {
        let sec = self.i32()?;
        let nsec = self.u32()?;
        self.string()?;
        Ok(f64::from(sec) + f64::from(nsec) * 1e-9)
    }
    /// # Errors
    /// Cut short.
    pub fn skip_f64(&mut self, n: usize) -> Result<(), BagError> {
        for _ in 0..n {
            self.f64()?;
        }
        Ok(())
    }
}

/// `sensor_msgs/Imu`: its stamp, the gyro (x, y, z) and the accelerometer (x, y, z).
///
/// # Errors
/// Cut short or not CDR.
pub fn imu(b: &[u8]) -> Result<(f64, [f64; 6]), BagError> {
    let mut c = Cdr::new(b, "Imu")?;
    let t = c.header()?;
    c.skip_f64(4 + 9)?;
    let g = [c.f64()?, c.f64()?, c.f64()?];
    c.skip_f64(9)?;
    let a = [c.f64()?, c.f64()?, c.f64()?];
    Ok((t, [g[0], g[1], g[2], a[0], a[1], a[2]]))
}

/// `nav_msgs/Odometry`: its stamp, the forward speed and the turn rate (the twist's).
///
/// # Errors
/// Cut short or not CDR.
pub fn odometry(b: &[u8]) -> Result<(f64, f64, f64), BagError> {
    let mut c = Cdr::new(b, "Odometry")?;
    let t = c.header()?;
    c.string()?;
    c.skip_f64(7 + 36)?;
    let vx = c.f64()?;
    c.skip_f64(4)?;
    let wz = c.f64()?;
    Ok((t, vx, wz))
}

/// `nav_msgs/Odometry`'s pose too: x, y, yaw.
///
/// # Errors
/// Cut short or not CDR.
pub fn odometry_pose(b: &[u8]) -> Result<(f64, f64, f64, f64), BagError> {
    let mut c = Cdr::new(b, "Odometry")?;
    let t = c.header()?;
    c.string()?;
    let (x, y) = (c.f64()?, c.f64()?);
    c.f64()?;
    let (qx, qy, qz, qw) = (c.f64()?, c.f64()?, c.f64()?, c.f64()?);
    let yaw = (2.0 * (qw * qz + qx * qy)).atan2(1.0 - 2.0 * (qy * qy + qz * qz));
    Ok((t, x, y, yaw))
}

/// `ackermann_msgs/AckermannDriveStamped`: stamp, steering angle, speed, acceleration.
///
/// # Errors
/// Cut short or not CDR.
pub fn ackermann(b: &[u8]) -> Result<(f64, f64, f64, f64), BagError> {
    let mut c = Cdr::new(b, "AckermannDriveStamped")?;
    let t = c.header()?;
    let steer = c.f32()?;
    c.f32()?;
    let speed = c.f32()?;
    let accel = c.f32()?;
    Ok((t, steer, speed, accel))
}

/// `aav_interfaces/ActuatorState`: stamp, command, measured.
///
/// # Errors
/// Cut short or not CDR.
pub fn actuator(b: &[u8]) -> Result<(f64, f64, f64), BagError> {
    let mut c = Cdr::new(b, "ActuatorState")?;
    let t = c.header()?;
    Ok((t, c.f32()?, c.f32()?))
}

/// `geometry_msgs/TwistStamped`: stamp, forward speed, turn rate.
///
/// # Errors
/// Cut short or not CDR.
pub fn twist(b: &[u8]) -> Result<(f64, f64, f64), BagError> {
    let mut c = Cdr::new(b, "TwistStamped")?;
    let t = c.header()?;
    let vx = c.f64()?;
    c.skip_f64(4)?;
    Ok((t, vx, c.f64()?))
}

/// Helpers to write CDR and MCAP, for tests (here and in the crate's `tests/`).
pub mod write {
    /// A CDR message being written.
    #[derive(Debug, Default)]
    pub struct CdrOut {
        b: Vec<u8>,
    }

    impl CdrOut {
        /// An empty message.
        #[must_use]
        pub fn new() -> Self {
            Self::default()
        }
        fn align(&mut self, n: usize) {
            while !self.b.len().is_multiple_of(n) {
                self.b.push(0);
            }
        }
        /// A float64.
        pub fn f64(&mut self, v: f64) -> &mut Self {
            self.align(8);
            self.b.extend(v.to_le_bytes());
            self
        }
        /// A float32 (rounded through its text: a test helper, no cast).
        pub fn f32(&mut self, v: f64) -> &mut Self {
            self.align(4);
            let v: f32 = v.to_string().parse().unwrap_or(f32::NAN);
            self.b.extend(v.to_le_bytes());
            self
        }
        /// A uint32.
        pub fn u32(&mut self, v: u32) -> &mut Self {
            self.align(4);
            self.b.extend(v.to_le_bytes());
            self
        }
        /// A string.
        pub fn string(&mut self, s: &str) -> &mut Self {
            let n = u32::try_from(s.len() + 1).unwrap_or(u32::MAX);
            self.u32(n);
            self.b.extend(s.as_bytes());
            self.b.push(0);
            self
        }
        /// A header at `t` s (whole seconds and nanoseconds, through their text).
        pub fn header(&mut self, t: f64) -> &mut Self {
            let sec = t.floor();
            let whole: u32 = format!("{sec:.0}").parse().unwrap_or(0);
            let nanos: u32 = format!("{:.0}", (t - sec) * 1e9).parse().unwrap_or(0);
            self.u32(whole);
            self.u32(nanos);
            self.string("base_link")
        }
        /// `n` float64 zeros.
        pub fn zeros(&mut self, n: usize) -> &mut Self {
            for _ in 0..n {
                self.f64(0.0);
            }
            self
        }
        /// The message with its CDR header.
        #[must_use]
        pub fn done(&self) -> Vec<u8> {
            let mut out = vec![0, 1, 0, 0];
            out.extend(&self.b);
            out
        }
    }

    /// An `Imu` at `t`: gyro and accelerometer.
    #[must_use]
    pub fn imu(t: f64, g: [f64; 3], a: [f64; 3]) -> Vec<u8> {
        let mut c = CdrOut::new();
        c.header(t).zeros(13);
        c.f64(g[0]).f64(g[1]).f64(g[2]).zeros(9);
        c.f64(a[0]).f64(a[1]).f64(a[2]).zeros(9);
        c.done()
    }

    /// An `Odometry` at `t`: x, y, yaw; forward speed, turn rate.
    #[must_use]
    pub fn odometry(t: f64, pose: (f64, f64, f64), vx: f64, wz: f64) -> Vec<u8> {
        let mut c = CdrOut::new();
        c.header(t).string("base_link");
        c.f64(pose.0).f64(pose.1).f64(0.0);
        c.f64(0.0)
            .f64(0.0)
            .f64((pose.2 / 2.0).sin())
            .f64((pose.2 / 2.0).cos());
        c.zeros(36);
        c.f64(vx).zeros(4).f64(wz).zeros(36);
        c.done()
    }

    /// An `AckermannDriveStamped` at `t`.
    #[must_use]
    pub fn ackermann(t: f64, steer: f64, speed: f64, accel: f64) -> Vec<u8> {
        let mut c = CdrOut::new();
        c.header(t)
            .f32(steer)
            .f32(0.0)
            .f32(speed)
            .f32(accel)
            .f32(0.0);
        c.done()
    }

    /// An `ActuatorState` at `t`.
    #[must_use]
    pub fn actuator(t: f64, command: f64, measured: f64) -> Vec<u8> {
        let mut c = CdrOut::new();
        c.header(t).f32(command).f32(measured);
        c.done()
    }

    fn record(out: &mut Vec<u8>, op: u8, body: &[u8]) {
        out.push(op);
        out.extend((body.len() as u64).to_le_bytes());
        out.extend(body);
    }

    fn string(out: &mut Vec<u8>, s: &str) {
        out.extend(u32::try_from(s.len()).unwrap_or(u32::MAX).to_le_bytes());
        out.extend(s.as_bytes());
    }

    /// A small MCAP file: each topic a channel, each message (topic, log time s, data), in
    /// one uncompressed chunk when `chunked`.
    #[must_use]
    pub fn mcap(topics: &[&str], messages: &[(usize, f64, Vec<u8>)], chunked: bool) -> Vec<u8> {
        mcap_packed(
            topics,
            messages,
            if chunked { Chunks::Plain } else { Chunks::None },
        )
    }

    /// How [`mcap_packed`] writes its records.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum Chunks {
        /// Loose, no chunk.
        None,
        /// One uncompressed chunk.
        Plain,
        /// One zstd chunk (ruzstd's fastest level), as a mapping drive's.
        Zstd,
    }

    /// The same as [`mcap`], its chunk written as `chunks` says.
    #[must_use]
    pub fn mcap_packed(
        topics: &[&str],
        messages: &[(usize, f64, Vec<u8>)],
        chunks: Chunks,
    ) -> Vec<u8> {
        let mut recs = Vec::new();
        for (k, t) in topics.iter().enumerate() {
            let mut b = Vec::new();
            b.extend(u16::try_from(k + 1).unwrap_or(0).to_le_bytes());
            b.extend(0u16.to_le_bytes());
            string(&mut b, t);
            string(&mut b, "cdr");
            b.extend(0u32.to_le_bytes());
            record(&mut recs, 0x04, &b);
        }
        for (k, (topic, t, data)) in messages.iter().enumerate() {
            let mut b = Vec::new();
            b.extend(u16::try_from(topic + 1).unwrap_or(0).to_le_bytes());
            b.extend(u32::try_from(k).unwrap_or(0).to_le_bytes());
            let ns: u64 = format!("{:.0}", t * 1e9).parse().unwrap_or(0);
            b.extend(ns.to_le_bytes());
            b.extend(ns.to_le_bytes());
            b.extend(data);
            record(&mut recs, 0x05, &b);
        }
        let mut out = super::MAGIC.to_vec();
        record(&mut out, 0x01, &[0, 0, 0, 0, 0, 0, 0, 0]);
        let packed = match chunks {
            Chunks::None => None,
            Chunks::Plain => Some(("", recs.clone())),
            Chunks::Zstd => Some((
                "zstd",
                ruzstd::encoding::compress_to_vec(
                    recs.as_slice(),
                    ruzstd::encoding::CompressionLevel::Fastest,
                ),
            )),
        };
        match packed {
            Some((compression, inner)) => {
                let mut b = Vec::new();
                b.extend(0u64.to_le_bytes());
                b.extend(0u64.to_le_bytes());
                b.extend((recs.len() as u64).to_le_bytes());
                b.extend(0u32.to_le_bytes());
                string(&mut b, compression);
                b.extend((inner.len() as u64).to_le_bytes());
                b.extend(&inner);
                record(&mut out, 0x06, &b);
            }
            None => out.extend(&recs),
        }
        record(&mut out, 0x02, &[0; 20]);
        out.extend(super::MAGIC);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn imu_and_odometry_read_back() {
        let (t, v) = imu(&write::imu(12.5, [0.1, 0.2, 0.3], [1.0, 2.0, 9.8])).expect("imu");
        assert!((t - 12.5).abs() < 1e-9);
        assert_eq!(v, [0.1, 0.2, 0.3, 1.0, 2.0, 9.8]);
        let o = write::odometry(3.0, (1.0, 2.0, 0.5), 1.5, -0.2);
        assert_eq!(odometry(&o).expect("odom"), (3.0, 1.5, -0.2));
        let (_, x, y, yaw) = odometry_pose(&o).expect("pose");
        assert!((x - 1.0).abs() < 1e-12 && (y - 2.0).abs() < 1e-12 && (yaw - 0.5).abs() < 1e-12);
        let (_, s, v, a) = ackermann(&write::ackermann(1.0, 0.25, 2.0, -1.5)).expect("ack");
        assert!((s - 0.25).abs() < 1e-6 && (v - 2.0).abs() < 1e-6 && (a + 1.5).abs() < 1e-6);
        assert_eq!(
            actuator(&write::actuator(1.0, 0.5, 0.25)).expect("act").2,
            0.25
        );
    }

    #[test]
    fn a_short_message_is_an_error_not_a_panic() {
        let b = write::imu(1.0, [0.0; 3], [0.0; 3]);
        for n in [0, 3, 10, 200] {
            assert!(imu(&b[..n]).is_err(), "{n}");
        }
        assert!(Cdr::new(&[1, 0, 0, 0], "x").is_err());
    }

    #[test]
    fn mcap_messages_come_back_by_topic_chunked_or_not() {
        let msgs = vec![
            (0, 2.0, write::imu(2.0, [0.0; 3], [0.0; 3])),
            (1, 1.0, write::odometry(1.0, (0.0, 0.0, 0.0), 1.0, 0.0)),
            (0, 1.5, write::imu(1.5, [0.0; 3], [0.0; 3])),
        ];
        for chunked in [false, true] {
            let file = write::mcap(&["/imu", "/odom"], &msgs, chunked);
            let dir =
                std::env::temp_dir().join(format!("car-fit-bag-{}-{chunked}", std::process::id()));
            let _ = std::fs::remove_dir_all(&dir);
            std::fs::create_dir_all(dir.join("before/small")).expect("dir");
            std::fs::write(dir.join("a_0.mcap"), &file).expect("write");
            let bag = read(&dir, &["/imu"]).expect("bag");
            assert_eq!(bag.topics, vec!["/imu"]);
            let times: Vec<f64> = bag.messages.iter().map(|m| m.log_time).collect();
            assert_eq!(times, vec![1.5, 2.0]);
            let _ = std::fs::remove_dir_all(&dir);
        }
        let mut bad = write::mcap(&["/imu"], &[], false);
        bad[0] = 0;
        let f = std::env::temp_dir().join(format!("car-fit-bad-{}.mcap", std::process::id()));
        std::fs::write(&f, bad).expect("write");
        assert!(read(&f, &["/imu"]).is_err());
        let _ = std::fs::remove_file(&f);
    }

    #[test]
    fn a_zstd_chunk_reads_as_a_plain_one() {
        // A mapping drive's bag (rosbag2's zstd_fast): made here, small, compressed.
        let msgs: Vec<(usize, f64, Vec<u8>)> = (0..400)
            .map(|k| {
                let t = 1.0 + f64::from(k) * 0.005;
                if k % 4 == 0 {
                    (1, t, write::odometry(t, (t, 0.0, 0.0), 1.0, 0.1))
                } else {
                    (0, t, write::imu(t, [0.01, -0.02, 0.1], [0.3, 0.0, 9.81]))
                }
            })
            .collect();
        let topics = ["/sensors/imu/data_raw", "/vehicle/odom"];
        let plain = write::mcap_packed(&topics, &msgs, write::Chunks::Plain);
        let packed = write::mcap_packed(&topics, &msgs, write::Chunks::Zstd);
        assert!(
            packed.len() < plain.len() / 2,
            "{} {}",
            packed.len(),
            plain.len()
        );
        let dir = std::env::temp_dir().join(format!("car-fit-zstd-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("dir");
        std::fs::write(dir.join("plain.mcap"), &plain).expect("write");
        std::fs::write(dir.join("zstd.mcap"), &packed).expect("write");
        let a = read(&dir.join("plain.mcap"), &topics).expect("plain");
        let b = read(&dir.join("zstd.mcap"), &topics).expect("zstd");
        assert!(b.skipped.is_empty());
        assert_eq!(b.messages.len(), 400);
        assert_eq!(a.topics, b.topics);
        assert!(a.messages == b.messages, "the messages differ");
        // A chunk whose bytes were spoilt is an error, not a panic.
        let mut broken = packed.clone();
        let at = broken.len() - 60;
        broken[at..at + 8].copy_from_slice(&[0xff; 8]);
        std::fs::write(dir.join("zstd.mcap"), &broken).expect("write");
        assert!(read(&dir.join("zstd.mcap"), &topics).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn another_compression_is_skipped_and_said() {
        let msgs = vec![(0, 1.0, write::imu(1.0, [0.0; 3], [0.0; 3]))];
        let mut file = write::mcap_packed(&["/imu"], &msgs, write::Chunks::Zstd);
        // The same length of name, one we don't read (lz4 and the like).
        let at = file
            .windows(4)
            .position(|w| w == b"zstd")
            .expect("the chunk's compression");
        file[at..at + 4].copy_from_slice(b"lz4x");
        let f = std::env::temp_dir().join(format!("car-fit-lz4-{}.mcap", std::process::id()));
        std::fs::write(&f, file).expect("write");
        let bag = read(&f, &["/imu"]).expect("bag");
        assert_eq!(bag.skipped, vec!["lz4x".to_owned()]);
        assert!(bag.messages.is_empty());
        let _ = std::fs::remove_file(&f);
    }
}
