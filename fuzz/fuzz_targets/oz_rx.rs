//! Everything a stock-protocol packet heard over the air goes through:
//! the advertising-data walk (`oz_payload`), the adv body codec, HMAC tag
//! verification, the lobby packet grammar, BLAT profile packets, peer ids,
//! and the trade session that consumes lobby packets.
//!
//! Oracles:
//! - `adv::decode(ad) == adv::decode_body(oz_payload(ad))`, and the adv
//!   encode/decode pair is idempotent on anything it decodes;
//! - `verify(None, p) == p`; `verify(key, sign(key, m)) == m`;
//! - a lobby packet that parses, when it can be re-packed, re-parses equal;
//! - profiles keep their documented bounds; peer ids round-trip through
//!   their text and their 24-bit number;
//! - the trade session never panics on any parsed packet stream.
#![no_main]
#![forbid(unsafe_code)]

use badge_core::io::{Millis, Via};
use badge_core::oz::sign::{RadioKey, TAG_LEN, sign, verify};
use badge_core::oz::{NAME_MAX, PeerId, adv, lobby, oz_payload, parse_profile, trade};
use badge_proto::Chi;
use libfuzzer_sys::fuzz_target;

/// A fake key: never a real one.
const FAKE: RadioKey = RadioKey([0x11; 32]);

fuzz_target!(|data: &[u8]| {
    advertising(data);
    signing(data);
    packets(data);
    trade_session(data);
});

fn advertising(data: &[u8]) {
    let whole = adv::decode(data);
    assert_eq!(whole, oz_payload(data).and_then(adv::decode_body));
    for text in [adv::decode_body(data), whole].into_iter().flatten() {
        // Raw `OZC1:` text re-encodes as a char body, so the first pass may
        // normalise; after that the pair must be a fixed point.
        let Some(t1) = adv::encode(&text).ok().and_then(|a| adv::decode(&a)) else {
            continue;
        };
        let t2 = adv::encode(&t1).ok().and_then(|a| adv::decode(&a));
        assert_eq!(
            t2.as_ref(),
            Some(&t1),
            "adv encode/decode is not idempotent"
        );
    }
}

fn signing(data: &[u8]) {
    assert_eq!(verify(None, data), Ok(data));
    // An empty message signs to a bare tag, which `verify` refuses as
    // having no body (documented: `SignError::TooShort`).
    if !data.is_empty()
        && let Ok(signed) = sign::<96>(Some(&FAKE), data)
    {
        assert_eq!(signed.len(), data.len() + TAG_LEN);
        assert_eq!(verify(Some(&FAKE), &signed), Ok(data));
    }
    // A tag that verifies must be the one `sign` produces for the body.
    if let Ok(body) = verify(Some(&FAKE), data)
        && let Ok(again) = sign::<96>(Some(&FAKE), body)
    {
        assert_eq!(again.as_slice(), data);
    }
}

fn packets(data: &[u8]) {
    if let Ok(id) = PeerId::parse(data) {
        assert!(data.eq_ignore_ascii_case(id.as_bytes()));
        assert_eq!(PeerId::parse(id.as_bytes()), Ok(id));
        assert_eq!(PeerId::from_u32(id.to_u32()), id);
    }
    if let Some(p) = parse_profile(data) {
        assert!(p.level <= 99);
        assert!(p.name.len() <= NAME_MAX);
        assert_eq!(PeerId::parse(p.sender.as_bytes()), Ok(p.sender));
    }
    if let Some(p) = lobby::parse(data) {
        assert_eq!(PeerId::parse(p.sender.as_bytes()), Ok(p.sender));
        if let Some(note) = p.note() {
            assert!(note.chars().count() <= lobby::NOTE_MAX);
        }
        if let Ok(packed) = lobby::pack(p.game, p.sender, p.to, p.payload.as_bytes()) {
            assert_eq!(
                lobby::parse(&packed),
                Some(p),
                "lobby pack/parse changed the packet"
            );
        }
    }
}

/// Splits the input into packets at `\n` and feeds the ones that parse to a
/// trade session, with time advancing by the packet length.
fn trade_session(data: &[u8]) {
    let me = PeerId::from_u32(0x0A_C8F6);
    let mut session = trade::Session::new(me, Chi::Vib);
    let mut now = 0u64;
    for (i, line) in data.split(|&b| b == b'\n').enumerate() {
        now += line.len() as u64 * 97;
        let via = if i % 2 == 0 { Via::Ble } else { Via::Link };
        if let Some(p) = lobby::parse(line) {
            if line.ends_with(b"!") {
                (session, _) = session.invite(Millis(now), p.sender);
            }
            (session, _) = session.on_packet(Millis(now), via, -40, &p);
        }
        (session, _) = session.tick(Millis(now));
        if session.beacon_due(Millis(now)) {
            let packet;
            (session, packet) = session.beacon(Millis(now));
            assert!(lobby::parse(&packet).is_some(), "our own beacon must parse");
        }
    }
}
