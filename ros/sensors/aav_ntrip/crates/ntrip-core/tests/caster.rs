//! The whole client against a pretend caster on this computer (127.0.0.1, a free port):
//! a real TCP socket, a dropped connection, the reconnect, the position uploads.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpListener;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::thread;
use std::time::Duration;

use ntrip_core::{run, Caster, ClientEvent, ClientSettings, Credentials, Frame, SessionEnd};
use ntrip_core::{SessionSettings, Version};

fn frame(n: u8) -> Frame {
    Frame::wrap(&[0x43, 0x50, n]).expect("frame")
}

/// Reads the request's head; returns it and what came after it on the same line.
fn read_head(r: &mut BufReader<std::net::TcpStream>) -> String {
    let mut head = String::new();
    loop {
        let mut line = String::new();
        if r.read_line(&mut line).unwrap_or(0) == 0 || line == "\r\n" {
            return head;
        }
        head.push_str(&line);
    }
}

#[test]
fn drops_reconnects_and_uploads_the_position() {
    let listener = TcpListener::bind("127.0.0.1:0").expect("a free port");
    let port = listener.local_addr().expect("address").port();
    let (heads, seen_heads) = mpsc::channel();
    let (ggas, seen_ggas) = mpsc::channel();

    let caster = thread::spawn(move || {
        // First connection: one frame, then the caster hangs up.
        let (s, _) = listener.accept().expect("first connection");
        let mut r = BufReader::new(s.try_clone().expect("clone"));
        heads.send(read_head(&mut r)).expect("send");
        let mut w = s;
        w.write_all(b"ICY 200 OK\r\n").expect("reply");
        w.write_all(frame(1).bytes()).expect("frame");
        let mut line = String::new();
        r.read_line(&mut line).expect("the position");
        ggas.send(line).expect("send");
        drop(w);
        drop(r);
        // Second: two frames, then it keeps the line open and listens for positions.
        let (s, _) = listener.accept().expect("second connection");
        let mut r = BufReader::new(s.try_clone().expect("clone"));
        heads.send(read_head(&mut r)).expect("send");
        let mut w = s;
        w.write_all(b"ICY 200 OK\r\n").expect("reply");
        for n in [2, 3] {
            w.write_all(frame(n).bytes()).expect("frame");
        }
        for _ in 0..2 {
            let mut line = String::new();
            if r.read_line(&mut line).unwrap_or(0) > 0 {
                ggas.send(line).expect("send");
            }
        }
        // Hold the connection until the client goes.
        let mut rest = Vec::new();
        let _ = r.read_to_end(&mut rest);
    });

    let stop = Arc::new(AtomicBool::new(false));
    let settings = ClientSettings {
        session: SessionSettings {
            gga_interval: Some(Duration::from_millis(100)),
            stall_timeout: Duration::from_secs(5),
        },
        min_wait: Duration::from_millis(50),
        max_wait: Duration::from_millis(200),
        connect_timeout: Duration::from_secs(2),
        poll: Duration::from_millis(20),
    };
    let target = Caster {
        host: "127.0.0.1".into(),
        port,
        mountpoint: "NEAR".into(),
        version: Version::V1,
    };
    let (frames_tx, frames_rx) = mpsc::channel();
    let (events_tx, events_rx) = mpsc::channel();
    let client_stop = Arc::clone(&stop);
    let client = thread::spawn(move || {
        let login = Credentials::new("u", "p");
        run(
            &target,
            Some(&login),
            &settings,
            &client_stop,
            || Some("$GPGGA,pos*00\r\n".to_string()),
            |f| frames_tx.send(f).expect("send"),
            |e| events_tx.send(e).expect("send"),
        );
    });

    let got: Vec<Frame> = (0..3)
        .map(|_| {
            frames_rx
                .recv_timeout(Duration::from_secs(10))
                .expect("a frame")
        })
        .collect();
    assert_eq!(got, vec![frame(1), frame(2), frame(3)]);
    let positions: Vec<String> = (0..3)
        .map(|_| {
            seen_ggas
                .recv_timeout(Duration::from_secs(10))
                .expect("a position")
        })
        .collect();
    assert!(
        positions.iter().all(|p| p == "$GPGGA,pos*00\r\n"),
        "{positions:?}"
    );
    stop.store(true, Ordering::Relaxed);
    client.join().expect("the client stops");
    caster.join().expect("the caster ends");

    for head in seen_heads.try_iter() {
        assert!(head.starts_with("GET /NEAR HTTP/1.0\r\n"), "{head}");
        assert!(head.contains("Authorization: Basic dTpw\r\n"), "{head}");
    }
    let events: Vec<ClientEvent> = events_rx.try_iter().collect();
    assert_eq!(events[0], ClientEvent::Connected);
    assert_eq!(
        events[1],
        ClientEvent::Ended(SessionEnd::Closed { frames: 1 })
    );
    // A session that passed frames on resets the wait to the shortest.
    assert_eq!(events[2], ClientEvent::Waiting(Duration::from_millis(50)));
    assert_eq!(events[3], ClientEvent::Connected);
    assert_eq!(
        events.last(),
        Some(&ClientEvent::Ended(SessionEnd::Stopped))
    );
}

#[test]
fn nobody_listening_backs_off() {
    // A port nothing listens on: bind one, then let it go.
    let port = TcpListener::bind("127.0.0.1:0")
        .and_then(|l| l.local_addr())
        .expect("a free port")
        .port();
    let stop = AtomicBool::new(false);
    let settings = ClientSettings {
        min_wait: Duration::from_millis(10),
        max_wait: Duration::from_millis(40),
        poll: Duration::from_millis(10),
        ..ClientSettings::default()
    };
    let target = Caster {
        host: "127.0.0.1".into(),
        port,
        mountpoint: "X".into(),
        version: Version::V2,
    };
    let mut waits = Vec::new();
    run(
        &target,
        None,
        &settings,
        &stop,
        || None,
        |_| {},
        |e| {
            if let ClientEvent::Waiting(w) = e {
                waits.push(w.as_millis());
                if waits.len() == 4 {
                    stop.store(true, Ordering::Relaxed);
                }
            }
        },
    );
    assert_eq!(waits, [10, 20, 40, 40]);
}
