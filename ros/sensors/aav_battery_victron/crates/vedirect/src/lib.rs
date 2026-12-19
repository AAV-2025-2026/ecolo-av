//! The Victron VE.Direct text protocol, and what the battery monitor makes of it: no ROS.
//!
//! The Rust port of the Python `VEDirect.py` and `battery_monitor.py`'s rules (2024-25
//! team, `Battery-Monitor-ROS`; PROVENANCE.md), rule for rule.
//!
//! VE.Direct sends lines `\r\n KEY \t VALUE`, in blocks that end with a `Checksum` line.
//! A block's bytes sum to 0 (mod 256); a block that doesn't is dropped.
//!
//! | Item | Does |
//! |---|---|
//! | [`Parser::push`] | takes one byte; gives [`Event::Block`] or [`Event::BadChecksum`] when a block ends |
//! | [`Parser::reading`] | the newest [`Reading`], if this block brought one and V, I, SOC, VS are all known |
//! | [`Block`] | a block's fields, in order, a repeated key keeping its first place |

use std::collections::HashMap;

/// The fields that make a block a reading. A block of history alone (H1, H2...) is not one.
pub const READINGS: [&str; 4] = ["V", "I", "SOC", "VS"];

/// One block's fields, in the order they came. A key that comes twice keeps its first
/// place and its last value, as the Python's `dict` does.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Block {
    fields: Vec<(String, String)>,
}

impl Block {
    /// Sets a field: a new key goes at the end, a known one is replaced where it is.
    pub fn insert(&mut self, key: String, value: String) {
        match self.fields.iter_mut().find(|(k, _)| *k == key) {
            Some((_, v)) => *v = value,
            None => self.fields.push((key, value)),
        }
    }

    /// The field's value, if the block has it.
    pub fn get(&self, key: &str) -> Option<&str> {
        self.fields
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// The fields, in order.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str)> {
        self.fields.iter().map(|(k, v)| (k.as_str(), v.as_str()))
    }

    /// True when the block has no fields.
    pub fn is_empty(&self) -> bool {
        self.fields.is_empty()
    }

    fn remove(&mut self, key: &str) {
        self.fields.retain(|(k, _)| k != key);
    }

    /// True when the block sums to 0 (mod 256): each line's `\r\n` and `\t`, its key and
    /// its value. The checksum's own value is the byte that makes it so.
    pub fn checksum_ok(&self) -> bool {
        let sum = self.fields.iter().fold(0u8, |sum, (k, v)| {
            let line = sum
                .wrapping_add(b'\t')
                .wrapping_add(b'\r')
                .wrapping_add(b'\n');
            k.chars()
                .chain(v.chars())
                .fold(line, |s, c| s.wrapping_add(char_byte(c)))
        });
        sum == 0
    }
}

/// A character back to the byte it came from (each byte is read as one char, Latin-1).
fn char_byte(c: char) -> u8 {
    // Every char here came from one byte, so it fits; the low byte is the Python's ord % 256.
    (u32::from(c) & 0xFF) as u8
}

/// Where the parser is in a line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Bytes are the key, until a tab.
    Key,
    /// Bytes are the value, until a carriage return.
    Value,
    /// Waiting for the line feed.
    NewLine,
}

/// What a byte finished.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// A good block (its Checksum field taken out), now merged into the data.
    Block(Block),
    /// A block that failed its checksum, dropped.
    BadChecksum,
}

/// The parser, one byte at a time, with every good field seen so far.
#[derive(Debug, Clone)]
pub struct Parser {
    state: State,
    key: String,
    value: String,
    block: Block,
    data: HashMap<String, String>,
    last_block: Block,
}

impl Default for Parser {
    fn default() -> Self {
        Self {
            // The Python starts here too: nothing counts until the first line feed.
            state: State::NewLine,
            key: String::new(),
            value: String::new(),
            block: Block::default(),
            data: HashMap::new(),
            last_block: Block::default(),
        }
    }
}

impl Parser {
    /// Takes one byte. Gives an event when the byte ends a block.
    pub fn push(&mut self, byte: u8) -> Option<Event> {
        match self.state {
            State::Key if byte == b'\t' => self.state = State::Value,
            State::Key => self.key.push(char::from(byte)),
            State::Value if byte == b'\r' => {
                self.state = State::NewLine;
                let key = std::mem::take(&mut self.key);
                let value = std::mem::take(&mut self.value);
                let closes = key == "Checksum";
                self.block.insert(key, value);
                if closes {
                    return Some(self.close_block());
                }
            }
            State::Value => self.value.push(char::from(byte)),
            State::NewLine if byte == b'\n' => self.state = State::Key,
            State::NewLine => {}
        }
        None
    }

    fn close_block(&mut self) -> Event {
        let mut block = std::mem::take(&mut self.block);
        if !block.checksum_ok() {
            return Event::BadChecksum;
        }
        block.remove("Checksum");
        for (k, v) in block.iter() {
            self.data.insert(k.to_owned(), v.to_owned());
        }
        self.last_block = block.clone();
        Event::Block(block)
    }

    /// A field's newest good value, from any block.
    pub fn get(&self, key: &str) -> Option<&str> {
        self.data.get(key).map(String::as_str)
    }

    /// The newest good block alone, without the merged history.
    pub fn last_block(&self) -> &Block {
        &self.last_block
    }

    /// The reading to publish now: only when V, I, SOC and VS are all known and the
    /// newest block brought at least one of them (a history block re-sends nothing).
    ///
    /// # Errors
    ///
    /// [`ReadingError`] when a field isn't a whole number. The Python crashed there; this
    /// drops the reading.
    pub fn reading(&self) -> Option<Result<Reading, ReadingError>> {
        let [v, i, soc, vs] = READINGS.map(|k| self.get(k));
        let (v, i, soc, vs) = (v?, i?, soc?, vs?);
        if !READINGS.iter().any(|k| self.last_block.get(k).is_some()) {
            return None;
        }
        Some(Reading::from_fields(v, i, soc, vs))
    }
}

/// A field that isn't a whole number.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReadingError {
    /// The field's key.
    pub key: &'static str,
    /// What it held.
    pub value: String,
}

impl std::fmt::Display for ReadingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} is {:?}, not a whole number", self.key, self.value)
    }
}

impl std::error::Error for ReadingError {}

/// One reading, in SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reading {
    /// The pack's voltage, V (VE.Direct's `V`, mV).
    pub voltage: f32,
    /// The current, A, negative while discharging (`I`, mA).
    pub current: f32,
    /// The state of charge, 0 to 1 (`SOC`, tenths of a percent).
    pub percentage: f32,
    /// The 12 V regulator's voltage, V (`VS`, mV).
    pub regulator_voltage: f32,
}

impl Reading {
    /// Converts the four fields: each a whole number, over 1000.
    ///
    /// # Errors
    ///
    /// [`ReadingError`] for the first field that isn't a whole number.
    pub fn from_fields(v: &str, i: &str, soc: &str, vs: &str) -> Result<Self, ReadingError> {
        let thousandths = |key: &'static str, value: &str| {
            value
                .trim()
                .parse::<i64>()
                // A whole number from the monitor fits an f64 exactly; f32 is the message's.
                .map(|n| (n as f64 / 1000.0) as f32)
                .map_err(|_| ReadingError {
                    key,
                    value: value.to_owned(),
                })
        };
        Ok(Self {
            voltage: thousandths("V", v)?,
            current: thousandths("I", i)?,
            percentage: thousandths("SOC", soc)?,
            regulator_voltage: thousandths("VS", vs)?,
        })
    }
}

/// The heartbeat's text: the Python's `f'Current Time: {time.ctime()}'`, given the ctime.
pub fn heartbeat_text(ctime: &str) -> String {
    format!("Current Time: {ctime}")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// VE.Direct text for one block, with the checksum byte that makes it sum to 0: the
    /// Python test's `frame`.
    fn frame(fields: &[(&str, &str)]) -> Vec<u8> {
        let mut body: Vec<u8> = fields
            .iter()
            .flat_map(|(k, v)| [b"\r\n".as_slice(), k.as_bytes(), b"\t", v.as_bytes()].concat())
            .collect();
        body.extend_from_slice(b"\r\nChecksum\t");
        let total = body.iter().fold(0u8, |s, &b| s.wrapping_add(b));
        body.push(0u8.wrapping_sub(total));
        body.push(b'\r');
        body
    }

    fn feed(p: &mut Parser, bytes: &[u8]) -> Vec<Event> {
        bytes.iter().filter_map(|&b| p.push(b)).collect()
    }

    const READING: [(&str, &str); 4] = [
        ("V", "51200"),
        ("I", "-1500"),
        ("SOC", "987"),
        ("VS", "12100"),
    ];

    #[test]
    fn a_good_block_is_kept_and_a_bad_one_is_not() {
        let mut p = Parser::default();
        let events = feed(&mut p, &frame(&READING));
        assert!(matches!(events.as_slice(), [Event::Block(_)]));
        assert_eq!(p.get("V"), Some("51200"));
        assert_eq!(p.get("SOC"), Some("987"));
        // The Python test's case: byte 3 is the tab, so the block never closes at all.
        let mut bad = frame(&[("V", "1")]);
        bad[3] ^= 1;
        assert_eq!(feed(&mut p, &bad), vec![]);
        // A value's byte changed: the block closes, and fails its checksum.
        let mut bad = frame(&[("V", "1")]);
        bad[4] ^= 1;
        assert_eq!(feed(&mut p, &bad), vec![Event::BadChecksum]);
        assert_eq!(p.get("V"), Some("51200"));
    }

    #[test]
    fn last_block_is_only_the_newest_block() {
        // The history block keeps the readings in the data (merged), but last_block shows
        // it brought none: the monitor then publishes nothing for it.
        let mut p = Parser::default();
        feed(&mut p, &frame(&READING));
        assert!(matches!(p.reading(), Some(Ok(_))));
        let events = feed(&mut p, &frame(&[("H1", "-1000"), ("H2", "-500")]));
        let Some(Event::Block(block)) = events.into_iter().next() else {
            panic!("no block");
        };
        let fields: Vec<_> = block.iter().collect();
        assert_eq!(fields, vec![("H1", "-1000"), ("H2", "-500")]);
        assert_eq!(p.get("V"), Some("51200"));
        assert_eq!(p.last_block().get("V"), None);
        assert_eq!(p.reading(), None);
    }

    #[test]
    fn nothing_until_all_four_readings_are_known() {
        let mut p = Parser::default();
        feed(&mut p, &frame(&READING[..3]));
        assert_eq!(p.reading(), None);
        feed(&mut p, &frame(&[("VS", "12100")]));
        assert!(matches!(p.reading(), Some(Ok(_))));
    }

    #[test]
    fn the_units_are_the_pythons() {
        let r = Reading::from_fields("51200", "-1500", "987", "12100");
        let r = r
            .ok()
            .map(|r| (r.voltage, r.current, r.percentage, r.regulator_voltage));
        assert_eq!(r, Some((51.2, -1.5, 0.987, 12.1)));
    }

    #[test]
    fn a_reading_that_is_not_a_number_is_an_error() {
        let mut p = Parser::default();
        feed(
            &mut p,
            &frame(&[("V", "51.2"), ("I", "0"), ("SOC", "1"), ("VS", "1")]),
        );
        let err = p.reading().and_then(Result::err).map(|e| e.key);
        assert_eq!(err, Some("V"));
    }

    #[test]
    fn bytes_before_the_first_line_feed_are_ignored() {
        // Joining a stream half way: the half line is dropped, the next block counts.
        let mut p = Parser::default();
        let mut bytes = b"LF\t1234\r".to_vec();
        bytes.extend(frame(&READING));
        assert_eq!(feed(&mut p, &bytes).len(), 1);
        assert_eq!(p.get("LF"), None);
    }

    #[test]
    fn a_checksum_byte_above_127_works() {
        // The checksum is any byte; read as Latin-1 it must still add up.
        let high = (0..200)
            .map(|n| frame(&[("V", &n.to_string())]))
            .find(|block| block[block.len() - 2] > 127);
        let Some(block) = high else {
            panic!("no value gave a checksum byte above 127");
        };
        let mut p = Parser::default();
        assert!(matches!(feed(&mut p, &block).as_slice(), [Event::Block(_)]));
    }

    #[test]
    fn heartbeat_reads_as_the_pythons() {
        assert_eq!(
            heartbeat_text("Thu Dec 17 10:00:00 2026"),
            "Current Time: Thu Dec 17 10:00:00 2026"
        );
    }
}
