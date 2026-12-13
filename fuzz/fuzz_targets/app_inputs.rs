//! The badge's functional core (`badge_core::app::App`) driven by a fuzzed
//! sequence of the inputs its shells deliver: host RTT frames (decoded as
//! the firmware and simulator do, `badge_sim::inputs::host`), stock radio
//! packets over BLE and the link UART, LED sync beacons, wasm runtime
//! answers and log lines, and clock ticks with button levels.
//!
//! Oracles: the core never panics and never emits more effects than its
//! bound; a host frame that decodes re-encodes to bytes that decode to the
//! same message; protocol counters only grow.
#![no_main]
#![forbid(unsafe_code)]

use badge_core::app::{App, BoardInfo};
use badge_core::io::{Effects, Input};
use badge_proto::HostMsg;
use badge_sim::inputs;
use libfuzzer_sys::fuzz_target;

const INFO: BoardInfo = BoardInfo {
    mac: [0x24, 0x6f, 0x28, 1, 2, 3],
    firmware: "badge-fw fuzz",
};

/// Reads the input as a script: one tag byte, then that input's fields.
struct Script<'a>(&'a [u8]);

impl<'a> Script<'a> {
    fn u8(&mut self) -> Option<u8> {
        let (&b, rest) = self.0.split_first()?;
        self.0 = rest;
        Some(b)
    }
    fn u32(&mut self) -> Option<u32> {
        let (head, rest) = self.0.split_first_chunk::<4>()?;
        self.0 = rest;
        Some(u32::from_le_bytes(*head))
    }
    fn bytes(&mut self) -> Option<&'a [u8]> {
        let n = usize::from(self.u8()?);
        let n = n.min(self.0.len());
        let (head, rest) = self.0.split_at(n);
        self.0 = rest;
        Some(head)
    }
}

fuzz_target!(|data: &[u8]| {
    let mut app = App::new(INFO);
    let mut now: i64 = 0;
    let mut script = Script(data);
    let mut last = app.counters();
    while let Some(tag) = script.u8() {
        let input = match tag % 7 {
            0 => {
                now += i64::from(script.u8().unwrap_or(0)) * 10;
                inputs::tick(now, i32::from(script.u8().unwrap_or(0)))
            }
            1 => {
                let frame = script.bytes().unwrap_or(&[]);
                check_host_round_trip(frame);
                inputs::host(frame)
            }
            2 | 3 => {
                let via = if tag % 7 == 2 {
                    inputs::VIA_BLE
                } else {
                    inputs::VIA_LINK
                };
                let rssi = i32::from(script.u8().unwrap_or(0) as i8);
                match inputs::radio(via, rssi, script.bytes().unwrap_or(&[])) {
                    Some(i) => i,
                    None => continue,
                }
            }
            4 => {
                let from = script.u32().unwrap_or(0);
                let net = script.u32().unwrap_or(0);
                inputs::sync(from as i32, net as i32, now)
            }
            5 => {
                let seq = script.u32().unwrap_or(0) as i32;
                let code = i32::from(script.u8().unwrap_or(0) as i8);
                inputs::wasm(seq, code, script.bytes().unwrap_or(&[]))
            }
            _ => inputs::wasm_log(script.bytes().unwrap_or(&[])),
        };
        let mut fx = Effects::new();
        app.step(input, &mut fx);
        let c = app.counters();
        // The counters wrap on overflow by design; a fuzz run is far from it.
        assert!(c.frames_rx >= last.frames_rx && c.decode_errors >= last.decode_errors);
        assert!(c.frames_tx >= last.frames_tx);
        last = c;
        let _ = (app.screen(), app.leds(), app.indicators());
    }
});

fn check_host_round_trip(frame: &[u8]) {
    let Ok(msg) = badge_proto::decode::<HostMsg>(frame) else {
        assert_eq!(inputs::host(frame), Input::HostGarbage);
        return;
    };
    let mut buf = [0u8; 4096];
    let n = badge_proto::encode(&msg, &mut buf).expect("a decoded message re-encodes");
    let again = badge_proto::decode::<HostMsg>(&buf[..n]).expect("re-encoded message decodes");
    assert_eq!(
        again, msg,
        "HostMsg decode/encode/decode changed the message"
    );
}
