//! Hand-picked cases the shared vectors leave out (cargo-mutants found them, 11 Dec).

use legacy_bridge::{LinkReport, UplinkParser};

/// Bytes before a frame's 0xA5 are counted, one each, and give no frame.
#[test]
fn bytes_outside_a_frame_are_counted() {
    let mut parser = UplinkParser::new();
    assert!(parser.feed(&[0x00, 0x11, 0x22]).is_empty());
    assert_eq!(parser.skipped, 3);
}

/// A write that failed counts as an error, every time.
#[test]
fn failed_writes_are_counted() {
    let mut report = LinkReport::new(10.0).expect("a good rate");
    report.failed();
    report.failed();
    assert_eq!(report.write_errors(), 2);
}
