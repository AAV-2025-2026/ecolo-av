//! NumPy's `.npz` files, read with no Python: the still recordings Betsi saved with
//! `tools/allan.py --save-npz` (T6.5: `t`, the stamps, and `rows`, N × 6), kept in Drive.
//!
//! An `.npz` is a zip of `.npy` files, stored or deflated (`np.savez_compressed`); a
//! `.npy` is a small header then the numbers. Only little-endian `float64` (`<f8`), C
//! order, is read: what `allan.py` saved. Deflate is `miniz_oxide`'s (pure Rust).

use std::collections::BTreeMap;
use std::fmt;

/// Why a file can't be read.
#[derive(Debug, Clone, PartialEq)]
pub enum NpzError {
    /// Not a zip, or cut short.
    NotZip(String),
    /// A member that is not a `.npy` of `<f8` numbers.
    NotNpy(String),
    /// A member is missing.
    Missing(&'static str),
}

impl fmt::Display for NpzError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            NpzError::NotZip(why) => write!(f, "not an .npz: {why}"),
            NpzError::NotNpy(why) => write!(f, "not a float64 .npy: {why}"),
            NpzError::Missing(name) => write!(f, "no {name} in it"),
        }
    }
}

impl std::error::Error for NpzError {}

/// One array: its shape and its numbers, in C order.
#[derive(Debug, Clone, PartialEq)]
pub struct Array {
    /// Each dimension's length.
    pub shape: Vec<usize>,
    /// The numbers, row after row.
    pub data: Vec<f64>,
}

fn u16_at(b: &[u8], at: usize) -> Result<u16, NpzError> {
    b.get(at..at + 2)
        .and_then(|s| s.try_into().ok())
        .map(u16::from_le_bytes)
        .ok_or_else(|| NpzError::NotZip("cut short".into()))
}

fn u32_at(b: &[u8], at: usize) -> Result<u32, NpzError> {
    b.get(at..at + 4)
        .and_then(|s| s.try_into().ok())
        .map(u32::from_le_bytes)
        .ok_or_else(|| NpzError::NotZip("cut short".into()))
}

fn u64_at(b: &[u8], at: usize) -> Result<u64, NpzError> {
    b.get(at..at + 8)
        .and_then(|s| s.try_into().ok())
        .map(u64::from_le_bytes)
        .ok_or_else(|| NpzError::NotZip("cut short".into()))
}

fn size(v: u64) -> Result<usize, NpzError> {
    usize::try_from(v).map_err(|_| NpzError::NotZip("too big".into()))
}

/// A `.npy` file's array.
///
/// # Errors
///
/// [`NpzError::NotNpy`]: not a `.npy`, not `<f8`, Fortran order, or the wrong length.
pub fn npy(b: &[u8]) -> Result<Array, NpzError> {
    let bad = |why: &str| NpzError::NotNpy(why.into());
    if b.get(..6) != Some(b"\x93NUMPY") {
        return Err(bad("no magic"));
    }
    let major = *b.get(6).ok_or_else(|| bad("cut short"))?;
    let (len, start) = if major == 1 {
        (usize::from(u16_at(b, 8).map_err(|_| bad("cut short"))?), 10)
    } else {
        (
            size(u64::from(u32_at(b, 8).map_err(|_| bad("cut short"))?))?,
            12,
        )
    };
    let header = b
        .get(start..start + len)
        .and_then(|h| std::str::from_utf8(h).ok())
        .ok_or_else(|| bad("header"))?;
    if !header.contains("'descr': '<f8'") {
        return Err(bad("not '<f8'"));
    }
    if header.contains("'fortran_order': True") {
        return Err(bad("Fortran order"));
    }
    let shape_text = header
        .split("'shape':")
        .nth(1)
        .and_then(|s| s.split('(').nth(1))
        .and_then(|s| s.split(')').next())
        .ok_or_else(|| bad("no shape"))?;
    let shape: Vec<usize> = shape_text
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::parse)
        .collect::<Result<_, _>>()
        .map_err(|_| bad("shape"))?;
    let count: usize = shape.iter().product();
    let body = &b[start + len..];
    if body.len() != count * 8 {
        return Err(bad("wrong length"));
    }
    let data = body
        .as_chunks::<8>()
        .0
        .iter()
        .map(|c| f64::from_le_bytes(*c))
        .collect();
    Ok(Array { shape, data })
}

/// Every member of an `.npz`, by its name without `.npy`.
///
/// # Errors
///
/// [`NpzError::NotZip`] for a broken zip or another compression; [`NpzError::NotNpy`]
/// for a member that is not a float64 array.
pub fn read(b: &[u8]) -> Result<BTreeMap<String, Array>, NpzError> {
    let zip = |why: &str| NpzError::NotZip(why.into());
    // The end of the central directory: its signature, searched from the end.
    let end = (0..b.len().saturating_sub(21))
        .rev()
        .find(|&i| b[i..].starts_with(b"PK\x05\x06"))
        .ok_or_else(|| zip("no central directory"))?;
    let entries = usize::from(u16_at(b, end + 10)?);
    let mut at = size(u64::from(u32_at(b, end + 16)?))?;
    if at == 0xFFFF_FFFF {
        return Err(zip("a zip64 archive"));
    }
    let mut out = BTreeMap::new();
    for _ in 0..entries {
        if u32_at(b, at)? != 0x0201_4b50 {
            return Err(zip("a broken directory"));
        }
        let method = u16_at(b, at + 10)?;
        let mut packed = u64::from(u32_at(b, at + 20)?);
        let mut plain = u64::from(u32_at(b, at + 24)?);
        let name_len = usize::from(u16_at(b, at + 28)?);
        let extra_len = usize::from(u16_at(b, at + 30)?);
        let comment_len = usize::from(u16_at(b, at + 32)?);
        let mut local = u64::from(u32_at(b, at + 42)?);
        let name = b
            .get(at + 46..at + 46 + name_len)
            .map(|n| String::from_utf8_lossy(n).into_owned())
            .ok_or_else(|| zip("cut short"))?;
        // Zip64's extra field holds, in order, only the sizes the record left at all ones.
        let mut e = at + 46 + name_len;
        let extra_end = e + extra_len;
        while e + 4 <= extra_end {
            let (id, len) = (u16_at(b, e)?, usize::from(u16_at(b, e + 2)?));
            if id == 1 {
                let mut k = e + 4;
                for field in [&mut plain, &mut packed, &mut local] {
                    if *field == 0xFFFF_FFFF {
                        *field = u64_at(b, k)?;
                        k += 8;
                    }
                }
            }
            e += 4 + len;
        }
        let local = size(local)?;
        if u32_at(b, local)? != 0x0403_4b50 {
            return Err(zip("a broken file header"));
        }
        let data_at =
            local + 30 + usize::from(u16_at(b, local + 26)?) + usize::from(u16_at(b, local + 28)?);
        let raw = b
            .get(data_at..data_at + size(packed)?)
            .ok_or_else(|| zip("cut short"))?;
        let bytes = match method {
            0 => raw.to_vec(),
            8 => miniz_oxide::inflate::decompress_to_vec_with_limit(raw, size(plain)?)
                .map_err(|_| zip("a broken deflate stream"))?,
            m => return Err(NpzError::NotZip(format!("compression {m}"))),
        };
        let key = name.strip_suffix(".npy").unwrap_or(&name).to_string();
        out.insert(key, npy(&bytes)?);
        at += 46 + name_len + extra_len + comment_len;
    }
    Ok(out)
}

/// `allan.py --save-npz`'s file: the stamps (s) and the rows (gx, gy, gz, ax, ay, az).
///
/// # Errors
///
/// As [`read`]; [`NpzError::Missing`] without `t` or `rows`, or rows not N × 6.
pub fn still(b: &[u8]) -> Result<(Vec<f64>, Vec<[f64; 6]>), NpzError> {
    let mut all = read(b)?;
    let t = all.remove("t").ok_or(NpzError::Missing("t"))?;
    let rows = all.remove("rows").ok_or(NpzError::Missing("rows"))?;
    if rows.shape.get(1) != Some(&6) || rows.shape.first() != Some(&t.data.len()) {
        return Err(NpzError::NotNpy("rows are not N x 6, one per stamp".into()));
    }
    let rows = rows.data.as_chunks::<6>().0.to_vec();
    Ok((t.data, rows))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn npy_bytes(shape: &str, data: &[f64]) -> Vec<u8> {
        let mut header = format!("{{'descr': '<f8', 'fortran_order': False, 'shape': {shape}, }}");
        while (10 + header.len() + 1) % 64 != 0 {
            header.push(' ');
        }
        header.push('\n');
        let mut b = b"\x93NUMPY\x01\x00".to_vec();
        b.extend_from_slice(&u16::try_from(header.len()).unwrap_or(0).to_le_bytes());
        b.extend_from_slice(header.as_bytes());
        for v in data {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b
    }

    /// A zip of stored or deflated members, as Python's zipfile writes one.
    fn zip_bytes(members: &[(&str, Vec<u8>)], deflate: bool) -> Vec<u8> {
        let (mut out, mut dir) = (Vec::new(), Vec::new());
        for (name, plain) in members {
            let packed = if deflate {
                miniz_oxide::deflate::compress_to_vec(plain, 6)
            } else {
                plain.clone()
            };
            let offset = u32::try_from(out.len()).unwrap_or(0);
            let method: u16 = if deflate { 8 } else { 0 };
            let (p, u) = (
                u32::try_from(packed.len()).unwrap_or(0),
                u32::try_from(plain.len()).unwrap_or(0),
            );
            let n = u16::try_from(name.len()).unwrap_or(0);
            out.extend_from_slice(b"PK\x03\x04\x14\x00\x00\x00");
            out.extend_from_slice(&method.to_le_bytes());
            out.extend_from_slice(&[0; 8]); // time, date, crc
            out.extend_from_slice(&p.to_le_bytes());
            out.extend_from_slice(&u.to_le_bytes());
            out.extend_from_slice(&n.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(name.as_bytes());
            out.extend_from_slice(&packed);
            dir.extend_from_slice(b"PK\x01\x02\x14\x00\x14\x00\x00\x00");
            dir.extend_from_slice(&method.to_le_bytes());
            dir.extend_from_slice(&[0; 8]);
            dir.extend_from_slice(&p.to_le_bytes());
            dir.extend_from_slice(&u.to_le_bytes());
            dir.extend_from_slice(&n.to_le_bytes());
            dir.extend_from_slice(&[0; 12]); // extra, comment, disk, attributes
            dir.extend_from_slice(&offset.to_le_bytes());
            dir.extend_from_slice(name.as_bytes());
        }
        let at = u32::try_from(out.len()).unwrap_or(0);
        let count = u16::try_from(members.len()).unwrap_or(0);
        let dir_len = u32::try_from(dir.len()).unwrap_or(0);
        out.extend_from_slice(&dir);
        out.extend_from_slice(b"PK\x05\x06\x00\x00\x00\x00");
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&dir_len.to_le_bytes());
        out.extend_from_slice(&at.to_le_bytes());
        out.extend_from_slice(&[0, 0]);
        out
    }

    #[test]
    fn a_still_recording_reads_stored_or_deflated() {
        let t = [0.0, 0.005, 0.01];
        let rows: Vec<f64> = (0..18).map(f64::from).collect();
        for deflate in [false, true] {
            let z = zip_bytes(
                &[
                    ("t.npy", npy_bytes("(3,)", &t)),
                    ("rows.npy", npy_bytes("(3, 6)", &rows)),
                ],
                deflate,
            );
            let (tt, rr) = still(&z).expect("reads");
            assert_eq!(tt, t);
            assert_eq!(rr[2], [12.0, 13.0, 14.0, 15.0, 16.0, 17.0]);
        }
    }

    #[test]
    fn a_wrong_file_is_an_error_never_a_panic() {
        assert!(read(b"not a zip").is_err());
        let z = zip_bytes(&[("t.npy", npy_bytes("(3,)", &[1.0, 2.0, 3.0]))], true);
        assert_eq!(still(&z), Err(NpzError::Missing("rows")));
        for cut in [10, z.len() / 2, z.len() - 5] {
            assert!(read(&z[..cut]).is_err());
        }
        let short = zip_bytes(
            &[
                ("t.npy", npy_bytes("(3,)", &[1.0, 2.0, 3.0])),
                ("rows.npy", npy_bytes("(2, 6)", &[0.0; 12])),
            ],
            false,
        );
        assert!(matches!(still(&short), Err(NpzError::NotNpy(_))));
    }
}
