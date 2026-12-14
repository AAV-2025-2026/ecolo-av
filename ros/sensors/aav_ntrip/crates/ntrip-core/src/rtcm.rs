//! RTCM 3 frames out of a byte stream (RTCM 10403.x, the transport layer).
//!
//! ```text
//! 0xD3 | 6 bits 0, 10 bits length | payload (length bytes) | CRC-24Q (3 bytes)
//! ```
//!
//! The message number is the payload's first 12 bits. A frame whose CRC doesn't match is
//! dropped one byte at a time until the next good one: noise never reaches a receiver.

/// The first byte of every RTCM 3 frame.
pub const PREAMBLE: u8 = 0xD3;
/// The largest payload the 10-bit length allows.
pub const MAX_PAYLOAD: usize = 1023;
/// Preamble and length.
const HEADER: usize = 3;
const CRC: usize = 3;

/// CRC-24Q (Qualcomm): polynomial 0x864CFB, starting at 0, no reflection, no final XOR.
pub fn crc24q(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0u32, |crc, &byte| {
        (0..8).fold(crc ^ (u32::from(byte) << 16), |c, _| {
            let c = c << 1;
            if c & 0x0100_0000 != 0 {
                c ^ 0x0186_4CFB
            } else {
                c
            }
        })
    }) & 0x00FF_FFFF
}

/// One whole RTCM 3 frame, as it goes to the receiver: preamble to CRC.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    bytes: Vec<u8>,
}

impl Frame {
    /// A frame around `payload`: the header and the CRC added. `None` if it is too long.
    pub fn wrap(payload: &[u8]) -> Option<Self> {
        if payload.len() > MAX_PAYLOAD {
            return None;
        }
        let len = u16::try_from(payload.len()).ok()?;
        let mut bytes = Vec::with_capacity(HEADER + payload.len() + CRC);
        bytes.push(PREAMBLE);
        bytes.extend_from_slice(&len.to_be_bytes());
        bytes.extend_from_slice(payload);
        let crc = crc24q(&bytes).to_be_bytes();
        bytes.extend_from_slice(&crc[1..]);
        Some(Self { bytes })
    }

    /// The whole frame, preamble to CRC.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// The payload, between the header and the CRC.
    pub fn payload(&self) -> &[u8] {
        &self.bytes[HEADER..self.bytes.len() - CRC]
    }

    /// The message number (1005 a base station's place, 1077 GPS MSM7...); 0 for an
    /// empty payload.
    pub fn message_number(&self) -> u16 {
        match self.payload() {
            [a, b, ..] => (u16::from(*a) << 4) | (u16::from(*b) >> 4),
            _ => 0,
        }
    }

    /// The frame as bytes.
    pub fn into_bytes(self) -> Vec<u8> {
        self.bytes
    }
}

/// Finds frames in bytes as they arrive, however the stream cuts them.
#[derive(Debug, Default)]
pub struct Framer {
    buffer: Vec<u8>,
    skipped: u64,
}

impl Framer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds bytes from the stream.
    pub fn push(&mut self, bytes: &[u8]) {
        self.buffer.extend_from_slice(bytes);
    }

    /// How many bytes were thrown away so far: noise, text, frames with a bad CRC.
    pub fn skipped(&self) -> u64 {
        self.skipped
    }

    fn skip(&mut self, n: usize) {
        self.buffer.drain(..n);
        self.skipped += n as u64;
    }

    /// The next whole, checked frame, or `None` until more bytes come.
    pub fn next_frame(&mut self) -> Option<Frame> {
        loop {
            match self.buffer.iter().position(|&b| b == PREAMBLE) {
                Some(start) => self.skip(start),
                None => {
                    let all = self.buffer.len();
                    self.skip(all);
                    return None;
                }
            }
            let [_, hi, lo, ..] = self.buffer[..] else {
                return None;
            };
            // The six bits above the length are reserved, always 0: if not, it isn't a
            // frame, only a byte that happened to be 0xD3.
            if hi & 0xFC != 0 {
                self.skip(1);
                continue;
            }
            let len = (usize::from(hi) << 8) | usize::from(lo);
            let total = HEADER + len + CRC;
            if self.buffer.len() < total {
                return None;
            }
            let body = &self.buffer[..HEADER + len];
            let sent = &self.buffer[HEADER + len..total];
            let want = crc24q(body).to_be_bytes();
            if sent == &want[1..] {
                let bytes: Vec<u8> = self.buffer.drain(..total).collect();
                return Some(Frame { bytes });
            }
            self.skip(1);
        }
    }
}

impl Iterator for Framer {
    type Item = Frame;

    fn next(&mut self) -> Option<Frame> {
        self.next_frame()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RTCM 10403's own example of message 1005 (a base station's place), as RTKLIB and
    /// u-blox quote it.
    const MSG_1005: [u8; 25] = [
        0xD3, 0x00, 0x13, 0x3E, 0xD7, 0xD3, 0x02, 0x02, 0x98, 0x0E, 0xDE, 0xEF, 0x34, 0xB4, 0xBD,
        0x62, 0xAC, 0x09, 0x41, 0x98, 0x6F, 0x33, 0x36, 0x0B, 0x98,
    ];

    #[test]
    fn crc24q_check_value() {
        // The CRC catalogue's check value for CRC-24/LTE-A, which is CRC-24Q.
        assert_eq!(crc24q(b"123456789"), 0x00CD_E703);
        assert_eq!(crc24q(b""), 0);
    }

    #[test]
    fn the_standards_example_frame_checks() {
        let mut f = Framer::new();
        f.push(&MSG_1005);
        let frame = f.next_frame().expect("the example frame");
        assert_eq!(frame.bytes(), &MSG_1005[..]);
        assert_eq!(frame.message_number(), 1005);
        assert_eq!(frame.payload().len(), 19);
        assert_eq!(f.skipped(), 0);
        assert!(f.next_frame().is_none());
    }

    #[test]
    fn wrap_makes_the_same_frame() {
        let frame = Frame::wrap(&MSG_1005[3..22]).expect("short enough");
        assert_eq!(frame.bytes(), &MSG_1005[..]);
        assert!(Frame::wrap(&[0; MAX_PAYLOAD + 1]).is_none());
        assert_eq!(Frame::wrap(&[]).map(|f| f.message_number()), Some(0));
    }

    #[test]
    fn frames_cut_anywhere_come_out_whole() {
        let a = Frame::wrap(&[0x43, 0x50, 1, 2, 3]).expect("frame"); // 1077
        let b = Frame::wrap(&[0x3E, 0xD0, 9, 9]).expect("frame"); // 1005
        let mut stream = a.bytes().to_vec();
        stream.extend_from_slice(b.bytes());
        for cut in 0..=stream.len() {
            let mut f = Framer::new();
            f.push(&stream[..cut]);
            let mut got: Vec<Frame> = f.by_ref().collect();
            f.push(&stream[cut..]);
            got.extend(f.by_ref());
            assert_eq!(got, vec![a.clone(), b.clone()], "cut at {cut}");
            assert_eq!(f.skipped(), 0);
        }
        assert_eq!(a.message_number(), 1077);
        assert_eq!(b.message_number(), 1005);
    }

    #[test]
    fn noise_and_bad_crcs_are_skipped() {
        let good = Frame::wrap(&[0x3E, 0xD0, 7]).expect("frame");
        let mut bad = good.bytes().to_vec();
        bad[4] ^= 0x01;
        let mut stream = b"Server: caster\r\n\r\n".to_vec();
        stream.push(0xD3); // a lone preamble, its reserved bits set
        stream.push(0xFF);
        stream.extend_from_slice(&bad);
        stream.extend_from_slice(good.bytes());
        let mut f = Framer::new();
        f.push(&stream);
        assert_eq!(f.by_ref().collect::<Vec<_>>(), vec![good.clone()]);
        assert_eq!(f.skipped() as usize, stream.len() - good.bytes().len());
    }

    #[test]
    fn a_long_frame_waits_for_its_bytes() {
        let big = Frame::wrap(&[0x5A; MAX_PAYLOAD]).expect("frame");
        let mut f = Framer::new();
        f.push(&big.bytes()[..500]);
        assert!(f.next_frame().is_none());
        f.push(&big.bytes()[500..]);
        assert_eq!(f.next_frame(), Some(big));
    }
}
