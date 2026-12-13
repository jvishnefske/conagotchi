//! The read-only littlefs walker that imports the stock radio key from the
//! badge's `vfs` partition (`badge_core::lfs`), on arbitrary images.
//!
//! The first input byte picks the block size (128 << (b % 6) bytes, the
//! sizes littlefs accepts here); the rest is the image, and the geometry
//! claims as many whole blocks as it holds.
//!
//! Oracles: no panic and no hang on any image; a read never reports more
//! bytes than the buffer holds; the walk is deterministic; the key import
//! agrees with reading the file and parsing it; and `parse_radio_key`
//! agrees with `RadioKey::from_hex` on text without inner whitespace (the
//! one difference the docs name).
#![no_main]
#![forbid(unsafe_code)]

use badge_core::lfs::{
    Geometry, ImportError, MAX_KEY_FILE, RADIO_KEY_FILE, SliceDevice, import_radio_key,
    parse_radio_key, read_root_file,
};
use badge_core::oz::sign::RadioKey;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Some((&sel, image)) = data.split_first() else {
        return;
    };
    let block_size = 128u32 << (sel % 6);
    let geo = Geometry {
        block_size,
        block_count: u32::try_from(image.len() / block_size as usize).unwrap_or(u32::MAX),
    };
    let mut dev = SliceDevice::new(image, block_size);

    let mut out = [0u8; MAX_KEY_FILE];
    let first = read_root_file(&mut dev, geo, RADIO_KEY_FILE, &mut out);
    let text = first.map(|n| out[..n].to_vec());
    if let Ok(ref t) = text {
        assert!(t.len() <= MAX_KEY_FILE);
    }
    let mut again = [0u8; MAX_KEY_FILE];
    let second = read_root_file(&mut dev, geo, RADIO_KEY_FILE, &mut again);
    assert_eq!(
        second.map(|n| again[..n].to_vec()),
        text,
        "the walk is not deterministic"
    );

    match (import_radio_key(&mut dev, geo), &text) {
        (Ok(key), Ok(t)) => assert_eq!(parse_radio_key(t), Ok(key)),
        (Err(ImportError::Key(e)), Ok(t)) => assert_eq!(parse_radio_key(t), Err(e)),
        (Err(ImportError::Fs(e)), Err(f)) => assert_eq!(&e, f),
        (got, t) => panic!("import {got:?} disagrees with the read {t:?}"),
    }

    // Another name in the same image, so the lookup is not only one path.
    let _ = read_root_file(&mut dev, geo, b"boot.py", &mut out);

    key_text(image.get(..MAX_KEY_FILE).unwrap_or(image));
});

fn key_text(text: &[u8]) {
    let parsed = parse_radio_key(text);
    if !text.trim_ascii().iter().any(u8::is_ascii_whitespace) {
        assert_eq!(
            parsed.as_ref().ok(),
            RadioKey::from_hex(text).ok().as_ref(),
            "parse_radio_key and from_hex disagree"
        );
    }
    if let Ok(key) = parsed {
        // A parsed key formats back to hex that parses to the same key.
        let hex: String = key.0.iter().map(|b| format!("{b:02x}")).collect();
        assert_eq!(parse_radio_key(hex.as_bytes()), Ok(key));
    }
}
