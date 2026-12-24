//! HTTP/1.1's chunked transfer encoding, undone as bytes arrive (NTRIP 2 casters use it).
//!
//! ```text
//! <size in hex>[;extension]\r\n <size bytes> \r\n ... 0\r\n\r\n
//! ```

/// A chunk that can't be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ChunkError {
    /// A size line that isn't hex, or is far too long.
    BadSize,
    /// The bytes after a chunk weren't `\r\n`.
    MissingEnd,
}

impl std::fmt::Display for ChunkError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::BadSize => write!(f, "a chunk's size line isn't hex"),
            Self::MissingEnd => write!(f, "a chunk didn't end with CR LF"),
        }
    }
}

impl std::error::Error for ChunkError {}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Size,
    Data(usize),
    DataEnd,
    Done,
}

/// The decoder: bytes in, the body's bytes out.
#[derive(Debug)]
pub struct Dechunker {
    state: State,
    line: Vec<u8>,
}

impl Default for Dechunker {
    fn default() -> Self {
        Self {
            state: State::Size,
            line: Vec::new(),
        }
    }
}

impl Dechunker {
    pub fn new() -> Self {
        Self::default()
    }

    /// The last chunk (size 0) came: the body is over.
    pub fn done(&self) -> bool {
        self.state == State::Done
    }

    /// Feeds `input`; the body's bytes are added to `out`.
    ///
    /// # Errors
    ///
    /// A [`ChunkError`] when a chunk's size is not hex, or a chunk does not end with CRLF.
    pub fn feed(&mut self, mut input: &[u8], out: &mut Vec<u8>) -> Result<(), ChunkError> {
        while let Some((&byte, rest)) = input.split_first() {
            match self.state {
                State::Done => return Ok(()),
                State::Size => {
                    input = rest;
                    self.line.push(byte);
                    if self.line.len() > 64 {
                        return Err(ChunkError::BadSize);
                    }
                    if self.line.ends_with(b"\r\n") {
                        let text =
                            String::from_utf8_lossy(&self.line[..self.line.len() - 2]).to_string();
                        self.line.clear();
                        let hex = text.split(';').next().unwrap_or("").trim();
                        let size =
                            usize::from_str_radix(hex, 16).map_err(|_| ChunkError::BadSize)?;
                        self.state = if size == 0 {
                            State::Done
                        } else {
                            State::Data(size)
                        };
                    }
                }
                State::Data(left) => {
                    let n = left.min(input.len());
                    out.extend_from_slice(&input[..n]);
                    input = &input[n..];
                    self.state = if n == left {
                        State::DataEnd
                    } else {
                        State::Data(left - n)
                    };
                }
                State::DataEnd => {
                    input = rest;
                    self.line.push(byte);
                    if self.line.len() == 2 {
                        if self.line != b"\r\n" {
                            return Err(ChunkError::MissingEnd);
                        }
                        self.line.clear();
                        self.state = State::Size;
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BODY: &[u8] = b"5\r\nhello\r\n7;ext=1\r\n, world\r\n0\r\n\r\n";

    #[test]
    fn whole_and_byte_by_byte() {
        let mut d = Dechunker::new();
        let mut out = Vec::new();
        d.feed(BODY, &mut out).expect("valid");
        assert_eq!(out, b"hello, world");
        assert!(d.done());

        let mut d = Dechunker::new();
        let mut out = Vec::new();
        for b in BODY {
            d.feed(std::slice::from_ref(b), &mut out).expect("valid");
        }
        assert_eq!(out, b"hello, world");
        assert!(d.done());
    }

    #[test]
    fn bad_chunks() {
        let mut out = Vec::new();
        assert_eq!(
            Dechunker::new().feed(b"zz\r\n", &mut out),
            Err(ChunkError::BadSize)
        );
        assert_eq!(
            Dechunker::new().feed(b"2\r\nabXY", &mut out),
            Err(ChunkError::MissingEnd)
        );
        assert_eq!(
            Dechunker::new().feed(&[b'1'; 70], &mut out),
            Err(ChunkError::BadSize)
        );
    }
}
