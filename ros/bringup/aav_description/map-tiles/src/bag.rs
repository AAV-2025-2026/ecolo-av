//! A recorded drive's lidar clouds, read from its MCAP files without ROS (feature `bag`).
//!
//! ```text
//!  <drive>/bag/*.mcap (or <drive>/*.mcap)  ──mcap's LinearReader──▶  each message on a topic
//!     ──CDR──▶  sensor_msgs/PointCloud2  ──cloud-view──▶  x, y, z in the lidar's frame
//! ```
//!
//! The files are read in their number order (`bag_0.mcap`, `bag_1.mcap`...), each streamed:
//! a drive is gigabytes. Chunks are unpacked here: plain (`tools/record.sh`) or zstd
//! (`record-drive`'s `zstd_fast`), by `ruzstd` in pure Rust as `car-fit`'s `bag.rs` does;
//! another compression (lz4) is an error, named. The CDR is ROS 2's (XCDR1, little- or
//! big-endian, aligned from after the 4-byte header).

use std::borrow::Cow;
use std::collections::HashMap;
use std::fmt;
use std::fs::File;
use std::io::{self, Read};
use std::path::{Path, PathBuf};

use mcap::records::Record;
use mcap::sans_io::linear_reader::{LinearReadEvent, LinearReader, LinearReaderOptions};

/// The roof lidar's topic (`docs/interfaces.yaml`).
pub const CLOUDS: &str = "/sensors/lidar/points";

/// Why a bag couldn't be read.
#[derive(Debug)]
pub enum BagError {
    /// A file couldn't be read.
    Io(PathBuf, io::Error),
    /// No `.mcap` files in the drive's folder.
    NoFiles(PathBuf),
    /// The MCAP itself is broken.
    Mcap(PathBuf, String),
    /// A message isn't a `PointCloud2` in CDR.
    Cdr(String),
}

impl fmt::Display for BagError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(path, e) => write!(f, "{}: {e}", path.display()),
            Self::NoFiles(path) => write!(
                f,
                "{}: no .mcap files (a mapping drive is MCAP: pixi run record-drive)",
                path.display()
            ),
            Self::Mcap(path, why) => write!(f, "{}: {why}", path.display()),
            Self::Cdr(why) => write!(f, "a cloud's CDR: {why}"),
        }
    }
}

impl std::error::Error for BagError {}

/// One `sensor_msgs/PointCloud2`, as decoded.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cloud {
    /// The header's stamp (s).
    pub stamp: f64,
    /// The header's frame.
    pub frame_id: String,
    /// Rows.
    pub height: u32,
    /// Points a row.
    pub width: u32,
    /// Each field: name, offset, datatype, count.
    pub fields: Vec<(String, u32, u8, u32)>,
    /// Big-endian data?
    pub is_bigendian: bool,
    /// Bytes a point.
    pub point_step: u32,
    /// Bytes a row.
    pub row_step: u32,
    /// The points' bytes.
    pub data: Vec<u8>,
}

impl Cloud {
    /// Its points' x, y and z, in its own frame (NaN kept: the caller drops them).
    ///
    /// # Errors
    ///
    /// [`cloud_view::CloudError`]: no float x, y, z, or too few bytes.
    pub fn xyz(&self) -> Result<Vec<[f64; 3]>, cloud_view::CloudError> {
        let view = cloud_view::CloudView {
            fields: self
                .fields
                .iter()
                .map(|(name, offset, datatype, count)| cloud_view::Field {
                    name,
                    offset: *offset,
                    datatype: *datatype,
                    count: *count,
                })
                .collect(),
            width: self.width,
            height: self.height,
            point_step: self.point_step,
            row_step: self.row_step,
            is_bigendian: self.is_bigendian,
            data: &self.data,
        };
        Ok(cloud_view::xyz(&view)?.collect())
    }
}

/// A drive's MCAP files in order: `path` is the drive's folder or its `bag/`.
///
/// # Errors
///
/// [`BagError`]: the folder unreadable, or no `.mcap` in it.
pub fn mcap_files(path: &Path) -> Result<Vec<PathBuf>, BagError> {
    let folder = if path.join("bag").is_dir() {
        path.join("bag")
    } else {
        path.to_path_buf()
    };
    let mut files: Vec<PathBuf> = std::fs::read_dir(&folder)
        .map_err(|e| BagError::Io(folder.clone(), e))?
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == "mcap"))
        .collect();
    // bag_10 after bag_9: by the number after the last underscore.
    let number = |p: &PathBuf| {
        p.file_stem()
            .and_then(|s| s.to_str())
            .and_then(|s| s.rsplit('_').next())
            .and_then(|n| n.parse::<u64>().ok())
            .unwrap_or(0)
    };
    files.sort_by_key(|p| (number(p), p.clone()));
    if files.is_empty() {
        return Err(BagError::NoFiles(folder));
    }
    Ok(files)
}

/// Call `each` with every message on `topic` in `files`, in order: (its log time in ns, its
/// bytes).
///
/// # Errors
///
/// [`BagError`]: a file unreadable or broken, or what `each` returns.
pub fn for_each_message(
    files: &[PathBuf],
    topic: &str,
    mut each: impl FnMut(u64, &[u8]) -> Result<(), BagError>,
) -> Result<(), BagError> {
    for path in files {
        let mut file = File::open(path).map_err(|e| BagError::Io(path.clone(), e))?;
        let mut reader = LinearReader::new_with_options(LinearReaderOptions {
            emit_chunks: true,
            ..LinearReaderOptions::default()
        });
        let mut wanted: HashMap<u16, bool> = HashMap::new();
        let bad = |e: mcap::McapError| BagError::Mcap(path.clone(), e.to_string());
        while let Some(event) = reader.next_event() {
            match event.map_err(bad)? {
                LinearReadEvent::ReadRequest(n) => {
                    let read = file
                        .read(reader.insert(n))
                        .map_err(|e| BagError::Io(path.clone(), e))?;
                    reader.notify_read(read);
                }
                LinearReadEvent::Record { data, opcode } => {
                    match mcap::parse_record(opcode, data).map_err(bad)? {
                        Record::Chunk { header, data } => {
                            let records = unpack(&header, data)
                                .map_err(|why| BagError::Mcap(path.clone(), why))?;
                            for (opcode, body) in
                                inner(&records).map_err(|why| BagError::Mcap(path.clone(), why))?
                            {
                                let record = mcap::parse_record(opcode, body).map_err(bad)?;
                                take(record, topic, &mut wanted, &mut each)?;
                            }
                        }
                        record => take(record, topic, &mut wanted, &mut each)?,
                    }
                }
            }
        }
    }
    Ok(())
}

/// A Channel noted (is it `topic`'s?); a Message on a wanted channel handed to `each`.
fn take(
    record: Record<'_>,
    topic: &str,
    wanted: &mut HashMap<u16, bool>,
    each: &mut impl FnMut(u64, &[u8]) -> Result<(), BagError>,
) -> Result<(), BagError> {
    match record {
        Record::Channel(c) => {
            wanted.insert(c.id, c.topic == topic);
            Ok(())
        }
        Record::Message { header, data } if wanted.get(&header.channel_id) == Some(&true) => {
            each(header.log_time, &data)
        }
        _ => Ok(()),
    }
}

/// A chunk's records, unpacked: plain as they are, zstd by ruzstd.
fn unpack<'a>(
    header: &mcap::records::ChunkHeader,
    data: Cow<'a, [u8]>,
) -> Result<Cow<'a, [u8]>, String> {
    let size = usize::try_from(header.uncompressed_size).map_err(|e| e.to_string())?;
    let out = match header.compression.as_str() {
        "" => data,
        "zstd" => {
            let mut out = Vec::with_capacity(size);
            ruzstd::decoding::FrameDecoder::new()
                .decode_all_to_vec(&data, &mut out)
                .map_err(|e| format!("a zstd chunk: {e}"))?;
            Cow::Owned(out)
        }
        other => {
            return Err(format!(
                "{other} chunks aren't read (record-drive writes zstd): record the drive again"
            ))
        }
    };
    if out.len() == size {
        Ok(out)
    } else {
        Err(format!("a chunk gave {} bytes, not {size}", out.len()))
    }
}

/// The records inside a chunk: an opcode, a u64 length, the body; each in turn.
fn inner(records: &[u8]) -> Result<Vec<(u8, &[u8])>, String> {
    let mut out = Vec::new();
    let mut at = 0;
    while at < records.len() {
        let head = records
            .get(at..at + 9)
            .ok_or_else(|| format!("a chunk's record cut short at byte {at}"))?;
        let len: [u8; 8] = head[1..9]
            .try_into()
            .map_err(|_| "a record's length".to_owned())?;
        let len = usize::try_from(u64::from_le_bytes(len)).map_err(|e| e.to_string())?;
        let body = records
            .get(at + 9..at + 9 + len)
            .ok_or_else(|| format!("a chunk's record of {len} bytes cut short at byte {at}"))?;
        out.push((head[0], body));
        at += 9 + len;
    }
    Ok(out)
}

/// ROS 2's CDR, read: aligned from after the 4-byte encapsulation header.
struct Cdr<'a> {
    bytes: &'a [u8],
    at: usize,
    little: bool,
}

impl<'a> Cdr<'a> {
    fn new(bytes: &'a [u8]) -> Result<Self, BagError> {
        let little = match bytes.get(..2) {
            Some([0, 1] | [0, 3]) => true,
            Some([0, 0] | [0, 2]) => false,
            _ => return Err(BagError::Cdr("not CDR (its header)".into())),
        };
        Ok(Self {
            bytes: bytes.get(4..).unwrap_or_default(),
            at: 0,
            little,
        })
    }

    fn take(&mut self, n: usize, align: usize) -> Result<&'a [u8], BagError> {
        self.at = self.at.next_multiple_of(align);
        let out = self
            .bytes
            .get(self.at..self.at + n)
            .ok_or_else(|| BagError::Cdr(format!("ends at byte {}", self.bytes.len())))?;
        self.at += n;
        Ok(out)
    }

    fn u8(&mut self) -> Result<u8, BagError> {
        Ok(self.take(1, 1)?[0])
    }

    fn u32(&mut self) -> Result<u32, BagError> {
        let b: [u8; 4] = self
            .take(4, 4)?
            .try_into()
            .map_err(|_| BagError::Cdr("4 bytes".into()))?;
        Ok(if self.little {
            u32::from_le_bytes(b)
        } else {
            u32::from_be_bytes(b)
        })
    }

    fn i32(&mut self) -> Result<i32, BagError> {
        Ok(self.u32()?.cast_signed())
    }

    fn string(&mut self) -> Result<String, BagError> {
        let n = self.u32()? as usize;
        let raw = self.take(n, 1)?;
        let raw = raw.strip_suffix(&[0]).unwrap_or(raw);
        String::from_utf8(raw.to_vec()).map_err(|e| BagError::Cdr(e.to_string()))
    }
}

/// A `sensor_msgs/PointCloud2` from its CDR bytes.
///
/// # Errors
///
/// [`BagError::Cdr`]: not CDR, or too short.
pub fn decode_cloud(bytes: &[u8]) -> Result<Cloud, BagError> {
    let mut c = Cdr::new(bytes)?;
    let sec = c.i32()?;
    let nanosec = c.u32()?;
    let frame_id = c.string()?;
    let height = c.u32()?;
    let width = c.u32()?;
    let n = c.u32()?;
    let fields = (0..n)
        .map(|_| Ok((c.string()?, c.u32()?, c.u8()?, c.u32()?)))
        .collect::<Result<Vec<_>, BagError>>()?;
    let is_bigendian = c.u8()? != 0;
    let point_step = c.u32()?;
    let row_step = c.u32()?;
    let len = c.u32()? as usize;
    let data = c.take(len, 1)?.to_vec();
    Ok(Cloud {
        stamp: f64::from(sec) + f64::from(nanosec) * 1e-9,
        frame_id,
        height,
        width,
        fields,
        is_bigendian,
        point_step,
        row_step,
        data,
    })
}

/// Call `each` with every cloud on [`CLOUDS`] in a drive's bag, in order.
///
/// # Errors
///
/// [`BagError`]: no bag, a broken file or cloud, or what `each` returns.
pub fn for_each_cloud(
    drive: &Path,
    mut each: impl FnMut(&Cloud) -> Result<(), BagError>,
) -> Result<(), BagError> {
    let files = mcap_files(drive)?;
    for_each_message(&files, CLOUDS, |_, bytes| each(&decode_cloud(bytes)?))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A cloud's CDR bytes, little-endian, as rclcpp writes them.
    pub(crate) fn encode_cloud(cloud: &Cloud) -> Vec<u8> {
        struct W(Vec<u8>);
        impl W {
            fn align(&mut self, n: usize) {
                while !(self.0.len() - 4).is_multiple_of(n) {
                    self.0.push(0);
                }
            }
            fn u32(&mut self, v: u32) {
                self.align(4);
                self.0.extend(v.to_le_bytes());
            }
            fn string(&mut self, s: &str) {
                self.u32(u32::try_from(s.len() + 1).expect("short"));
                self.0.extend(s.as_bytes());
                self.0.push(0);
            }
        }
        let mut w = W(vec![0, 1, 0, 0]);
        let sec = cloud.stamp.floor();
        w.u32((sec as i32).cast_unsigned());
        w.u32(((cloud.stamp - sec) * 1e9).round() as u32);
        w.string(&cloud.frame_id);
        w.u32(cloud.height);
        w.u32(cloud.width);
        w.u32(u32::try_from(cloud.fields.len()).expect("few"));
        for (name, offset, datatype, count) in &cloud.fields {
            w.string(name);
            w.u32(*offset);
            w.0.push(*datatype);
            w.u32(*count);
        }
        w.0.push(u8::from(cloud.is_bigendian));
        w.u32(cloud.point_step);
        w.u32(cloud.row_step);
        w.u32(u32::try_from(cloud.data.len()).expect("small"));
        w.0.extend(&cloud.data);
        w.0.push(1);
        w.0
    }

    /// An x y z float32 cloud.
    pub(crate) fn xyz_cloud(stamp: f64, points: &[[f64; 3]]) -> Cloud {
        let data: Vec<u8> = points
            .iter()
            .flat_map(|p| p.iter().flat_map(|v| (*v as f32).to_le_bytes()))
            .collect();
        Cloud {
            stamp,
            frame_id: "lidar_link".into(),
            height: 1,
            width: u32::try_from(points.len()).expect("few"),
            fields: ["x", "y", "z"]
                .iter()
                .zip([0, 4, 8])
                .map(|(n, o)| ((*n).to_owned(), o, 7, 1))
                .collect(),
            is_bigendian: false,
            point_step: 12,
            row_step: u32::try_from(points.len() * 12).expect("few"),
            data,
        }
    }

    /// An MCAP file of clouds on [`CLOUDS`] and one other topic, in one chunk: zstd
    /// (`packed`, as record-drive writes) or plain. Written from the spec, by hand.
    pub(crate) fn write_bag(path: &Path, clouds: &[Cloud], packed: bool) {
        fn record(out: &mut Vec<u8>, op: u8, body: &[u8]) {
            out.push(op);
            out.extend((body.len() as u64).to_le_bytes());
            out.extend(body);
        }
        fn string(out: &mut Vec<u8>, s: &str) {
            out.extend(u32::try_from(s.len()).expect("short").to_le_bytes());
            out.extend(s.as_bytes());
        }
        let mut records = Vec::new();
        for (id, topic) in [(1u16, "/sensors/other"), (2, CLOUDS)] {
            let mut body = Vec::new();
            body.extend(id.to_le_bytes());
            body.extend(0u16.to_le_bytes());
            string(&mut body, topic);
            string(&mut body, "cdr");
            body.extend(0u32.to_le_bytes());
            record(&mut records, 0x04, &body);
        }
        for (i, cloud) in clouds.iter().enumerate() {
            for channel in [1u16, 2] {
                let mut body = Vec::new();
                body.extend(channel.to_le_bytes());
                body.extend(u32::try_from(i).expect("few").to_le_bytes());
                body.extend(((cloud.stamp * 1e9) as u64).to_le_bytes());
                body.extend(((cloud.stamp * 1e9) as u64).to_le_bytes());
                body.extend(encode_cloud(cloud));
                record(&mut records, 0x05, &body);
            }
        }
        let (compression, inner) = if packed {
            (
                "zstd",
                ruzstd::encoding::compress_to_vec(
                    records.as_slice(),
                    ruzstd::encoding::CompressionLevel::Fastest,
                ),
            )
        } else {
            ("", records.clone())
        };
        let mut chunk = Vec::new();
        chunk.extend(0u64.to_le_bytes());
        chunk.extend(u64::MAX.to_le_bytes());
        chunk.extend((records.len() as u64).to_le_bytes());
        chunk.extend(0u32.to_le_bytes());
        string(&mut chunk, compression);
        chunk.extend((inner.len() as u64).to_le_bytes());
        chunk.extend(&inner);
        let magic = b"\x89MCAP0\r\n";
        let mut out = magic.to_vec();
        let mut header = Vec::new();
        string(&mut header, "ros2");
        string(&mut header, "kerbs test");
        record(&mut out, 0x01, &header);
        record(&mut out, 0x06, &chunk);
        record(&mut out, 0x0F, &0u32.to_le_bytes());
        record(&mut out, 0x02, &[0u8; 20]);
        out.extend(magic);
        std::fs::write(path, out).expect("bag");
    }

    #[test]
    fn a_cloud_round_trips_through_cdr() {
        let cloud = xyz_cloud(12.25, &[[1.0, 2.0, 3.0], [-4.0, 0.5, 0.0]]);
        let back = decode_cloud(&encode_cloud(&cloud)).expect("decodes");
        assert_eq!(back, cloud);
        assert_eq!(
            back.xyz().expect("xyz"),
            vec![[1.0, 2.0, 3.0], [-4.0, 0.5, 0.0]]
        );
    }

    #[test]
    fn a_short_message_is_an_error() {
        let bytes = encode_cloud(&xyz_cloud(1.0, &[[1.0, 2.0, 3.0]]));
        assert!(decode_cloud(&bytes[..20]).is_err());
        assert!(decode_cloud(b"xx").is_err());
    }

    #[test]
    fn another_compression_is_named() {
        let header = mcap::records::ChunkHeader {
            message_start_time: 0,
            message_end_time: 0,
            uncompressed_size: 3,
            uncompressed_crc: 0,
            compression: "lz4".into(),
            compressed_size: 3,
        };
        let e = unpack(&header, Cow::Borrowed(b"abc")).expect_err("lz4");
        assert!(e.contains("lz4"), "{e}");
        assert!(inner(&[5, 9, 0, 0, 0, 0, 0, 0, 0, 1]).is_err(), "cut short");
    }

    #[test]
    fn only_the_lidar_topic_is_read_in_file_order() {
        let dir = std::env::temp_dir().join(format!("kerbs-bag-{}", std::process::id()));
        let bag = dir.join("bag");
        std::fs::create_dir_all(&bag).expect("dir");
        write_bag(
            &bag.join("bag_10.mcap"),
            &[xyz_cloud(3.0, &[[3.0, 0.0, 0.0]])],
            false,
        );
        write_bag(
            &bag.join("bag_9.mcap"),
            &[
                xyz_cloud(1.0, &[[1.0, 0.0, 0.0]]),
                xyz_cloud(2.0, &[[2.0, 0.0, 0.0]]),
            ],
            true,
        );
        let mut stamps = Vec::new();
        for_each_cloud(&dir, |c| {
            stamps.push(c.stamp);
            Ok(())
        })
        .expect("reads");
        assert_eq!(stamps, [1.0, 2.0, 3.0]);
        std::fs::remove_dir_all(&dir).ok();
        assert!(matches!(mcap_files(&dir), Err(BagError::Io(..))));
    }
}
