//! The two byte-stream framings: COBS frames on the RTT host link
//! (`badge_core::frame`) and the stock `"OZ"`+len+sum8 frames on the link
//! UART (`badge_core::oz::link`).
//!
//! Oracles: each streaming decoder, fed the input one byte at a time, emits
//! exactly what a whole-stream reference scan written from its documented
//! rules emits; and every payload encodes to a frame that decodes back to
//! it (also when the frame follows arbitrary garbage and a delimiter).
#![no_main]
#![forbid(unsafe_code)]

use badge_core::frame::{self, FrameError, max_encoded_len};
use badge_core::oz::link;
use libfuzzer_sys::fuzz_target;

const CAP: usize = 64;

type Frames = Vec<Result<Vec<u8>, FrameError>>;

fuzz_target!(|data: &[u8]| {
    cobs_stream(data);
    cobs_round_trip(data);
    link_stream(data);
    link_round_trip(data);
});

fn cobs_stream(data: &[u8]) {
    let mut dec = frame::Decoder::<CAP>::new();
    let got: Frames = data
        .iter()
        .filter_map(|&b| dec.push(b).map(|r| r.map(<[u8]>::to_vec)))
        .collect();
    assert_eq!(got, cobs_reference(data));
}

/// Every segment ended by a `0x00`: longer than the buffer is `Overflow`,
/// empty is skipped, anything else is decoded as COBS.
fn cobs_reference(data: &[u8]) -> Frames {
    let mut out = Vec::new();
    let mut segments: Vec<&[u8]> = data.split(|&b| b == 0).collect();
    segments.pop(); // the tail after the last delimiter is not a frame yet
    for seg in segments {
        if seg.len() > CAP {
            out.push(Err(FrameError::Overflow));
        } else if !seg.is_empty() {
            out.push(cobs_decode(seg));
        }
    }
    out
}

fn cobs_decode(seg: &[u8]) -> Result<Vec<u8>, FrameError> {
    let mut out = Vec::new();
    let mut rest = seg;
    while let Some((&code, tail)) = rest.split_first() {
        let run = usize::from(code)
            .checked_sub(1)
            .ok_or(FrameError::Corrupt)?;
        let block = tail.get(..run).ok_or(FrameError::Corrupt)?;
        out.extend_from_slice(block);
        rest = &tail[run..];
        if code != 0xFF && !rest.is_empty() {
            out.push(0);
        }
    }
    Ok(out)
}

fn cobs_round_trip(data: &[u8]) {
    let payload = &data[..data.len().min(1024)];
    let mut wire = vec![0u8; max_encoded_len(payload.len())];
    assert_eq!(
        frame::encode(payload, &mut wire[..max_encoded_len(payload.len()) - 1]),
        Err(FrameError::BufferTooSmall)
    );
    let n = frame::encode(payload, &mut wire).expect("worst-case buffer is enough");
    assert_eq!(wire[n - 1], 0);
    assert!(!wire[..n - 1].contains(&0));
    let mut dec = frame::Decoder::<{ max_encoded_len(1024) }>::new();
    // Garbage then a delimiter resynchronises the decoder.
    for &b in &data[..data.len().min(7)] {
        let _ = dec.push(b);
    }
    let _ = dec.push(0);
    let mut got = None;
    for &b in &wire[..n] {
        if let Some(r) = dec.push(b) {
            got = Some(r.map(<[u8]>::to_vec));
        }
    }
    // Even an empty payload is a one-byte frame ([0x01, 0x00]), so it is
    // reported rather than skipped.
    assert_eq!(got, Some(Ok(payload.to_vec())));
}

fn link_stream(data: &[u8]) {
    let mut dec = link::Decoder::default();
    let got = link_feed(&mut dec, data);
    assert_eq!(got, link_reference(data));
    assert_eq!(dec.poll(), None, "a frame was left waiting for more bytes");
}

/// Feeds bytes the documented way: after each payload, poll until `None`.
fn link_feed(dec: &mut link::Decoder, data: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    for &b in data {
        let mut next = dec.push(b);
        while let Some(p) = next {
            out.push(p.to_vec());
            next = dec.poll();
        }
    }
    out
}

/// The documented resync rule over the whole stream: at each position, a
/// byte that cannot start a frame, a length over 48 or a bad checksum skips
/// one byte; a good frame is emitted and skipped whole; an incomplete frame
/// at the end waits.
fn link_reference(data: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < data.len() {
        let rest = &data[i..];
        match rest {
            [b'O'] | [b'O', b'Z'] => break,
            [b'O', b'Z', len, ..] if usize::from(*len) <= link::MAX_LINK_PAYLOAD => {
                let n = usize::from(*len) + 4;
                let Some(frame) = rest.get(..n) else { break };
                let (body, sum) = frame.split_at(n - 1);
                if sum[0] == link::checksum(body) {
                    out.push(body[3..].to_vec());
                    i += n;
                } else {
                    i += 1;
                }
            }
            _ => i += 1,
        }
    }
    out
}

fn link_round_trip(data: &[u8]) {
    let payload = &data[..data.len().min(link::MAX_LINK_PAYLOAD + 1)];
    let Ok(wire) = link::encode(payload) else {
        assert!(payload.len() > link::MAX_LINK_PAYLOAD);
        return;
    };
    let got = link_feed(&mut link::Decoder::default(), &wire);
    assert_eq!(got, [payload.to_vec()]);
}
