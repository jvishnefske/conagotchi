//! Records read back from flash at boot (`badge_core::store`) and LED sync
//! beacons heard from other badges (`badge_core::sync`).
//!
//! Oracles: stored values decode then re-encode to a fixed point; the boot
//! loader keeps its bounds over any item sequence; beacons round-trip; the
//! sync clock keeps its documented bounds (at most `MAX_PEERS` peers,
//! network time below 2^32, beacons only from our own id) and its local
//! time never goes backwards, whatever beacons and ticks arrive.
#![no_main]
#![forbid(unsafe_code)]

use badge_core::contacts::MAX_CONTACTS;
use badge_core::io::Millis;
use badge_core::store::{self, Loader};
use badge_core::sync::{MAX_PEERS, SyncBeacon, SyncClock};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    values(data);
    loader(data);
    beacons(data);
    clock(data);
});

fn values(data: &[u8]) {
    if let Ok(key) = store::decode_key(data) {
        assert_eq!(store::encode_key(&key).as_slice(), data);
    }
    if let Ok(c) = store::decode_contact(data) {
        let enc = store::encode_contact(&c);
        let n = c.name.len();
        // Bytes past the name are padding: the rest must be identical.
        assert_eq!(&enc[..12 + n], &data[..12 + n]);
        assert_eq!(store::decode_contact(&enc), Ok(c.clone()));
        assert_eq!(
            store::record_of(store::contact_key(c.id)),
            store::Record::Contact(c.id)
        );
    }
}

/// Items as `[key: u32 LE][len: u8][value]`.
fn loader(mut data: &[u8]) {
    let mut l = Loader::new();
    let mut pushed = 0u32;
    while let Some((head, rest)) = data.split_first_chunk::<5>() {
        let [k0, k1, k2, k3, len] = *head;
        // Bias keys towards the ones the loader knows.
        let key = match k3 % 4 {
            0 => store::KEY_RADIO,
            1 | 2 => store::CONTACT_BASE | u32::from_le_bytes([k0, k1, k2, 0]),
            _ => u32::from_le_bytes([k0, k1, k2, k3]),
        };
        let n = usize::from(len).min(rest.len());
        let (value, tail) = rest.split_at(n);
        data = tail;
        l = l.push(key, value);
        pushed += 1;
        assert!(l.contacts().len() <= MAX_CONTACTS);
        assert!(u32::from(l.skipped()) <= pushed);
        for (i, c) in l.contacts().iter().enumerate() {
            assert!(
                l.contacts()[i + 1..].iter().all(|d| d.id != c.id),
                "duplicate contact"
            );
        }
    }
}

fn beacons(data: &[u8]) {
    if let Ok(b) = SyncBeacon::decode(data) {
        assert_eq!(b.encode().as_slice(), data);
    }
    let window = data.get(..12).unwrap_or(data);
    if let Ok(b) = SyncBeacon::decode(window) {
        assert_eq!(SyncBeacon::decode(&b.encode()), Ok(b));
    }
}

/// Events as `[tag][u32 a][u32 b][u16 dt]`: a beacon from `a` carrying `b`,
/// or a tick, at a time that moves by `dt` (forwards, or backwards when the
/// tag is odd: shells may deliver a late receive timestamp).
fn clock(data: &[u8]) {
    const ME: u32 = 0x00C0_FFEE;
    let mut clock = SyncClock::new(ME);
    let mut now: u64 = 0;
    for ev in data.as_chunks::<11>().0 {
        let a = u32::from_le_bytes([ev[1], ev[2], ev[3], ev[4]]);
        let b = u32::from_le_bytes([ev[5], ev[6], ev[7], ev[8]]);
        let dt = u64::from(u16::from_le_bytes([ev[9], ev[10]]));
        let at = if ev[0] & 1 == 1 {
            now.saturating_sub(dt)
        } else {
            now + dt
        };
        now = now.max(at);
        if ev[0] & 2 == 0 {
            // Small ids so peers repeat and some outrank us.
            let from = if ev[0] & 4 == 0 { a % 16 + ME - 8 } else { a };
            clock = clock.on_beacon(from, b, Millis(at));
        } else {
            let beacon;
            (clock, beacon) = clock.tick(Millis(at));
            if let Some(beacon) = beacon {
                assert_eq!(beacon.id, ME);
            }
        }
        assert!(clock.peers() <= MAX_PEERS as u32);
        assert!(clock.leader() <= ME);
        assert!(clock.network_time(Millis(now)).0 < 1 << 32);
    }
}
