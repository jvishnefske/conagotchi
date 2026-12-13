# Fuzzing

Coverage-guided fuzz targets ([cargo-fuzz](https://github.com/rust-fuzz/cargo-fuzz),
libFuzzer) for everything the badge reads from outside: host RTT frames,
stock radio packets, link UART bytes, the stock `vfs` littlefs image and
records read back from flash. The crate in this directory is its own
workspace and depends on `badge-core`, `badge-proto` and `badge-sim`.

| Target | Entry points | Oracles beyond "no panic" |
|---|---|---|
| `app_inputs` | `badge_core::app::App::step` fed a script of host frames (decoded by `badge_sim::inputs::host`), BLE and link packets, sync beacons, wasm answers and log lines, and ticks | a host frame that decodes re-encodes to the same message; the frame counters only grow |
| `oz_rx` | `oz_payload`, `oz::adv::{decode, decode_body, encode}`, `oz::sign::{sign, verify}`, `oz::lobby::{parse, pack}`, `oz::parse_profile`, `PeerId`, `oz::trade::Session` | `decode == decode_body ∘ oz_payload`; adv encode/decode is idempotent; sign/verify round-trip; lobby parse/pack/parse is the identity; profile bounds; our own beacon parses |
| `streams` | `frame::{Decoder, encode}` (COBS, RTT) and `oz::link::{Decoder, encode}` (link UART) | each streaming decoder emits exactly what a whole-stream reference scan of its documented rules emits; encode/decode round trip, also after garbage |
| `lfs_image` | `lfs::{read_root_file, import_radio_key, parse_radio_key}` on arbitrary images (first byte picks the block size) | reads stay within the buffer and are deterministic; the import agrees with read + parse; `parse_radio_key` agrees with `RadioKey::from_hex` where the docs say they should |
| `records` | `store::{decode_key, decode_contact, Loader}`, `sync::{SyncBeacon, SyncClock}` | decode/encode fixed points; the loader keeps ≤ 64 unique contacts; the clock keeps its peer and leader bounds |

Seeds are in `corpus/<target>/seed-*`: hand-built packets and frames, and for
`lfs_image` the fixture images of `crates/badge-core/src/lfs/fixtures` plus
small-block images made with littlefs-python (all with fake keys). Inputs
libFuzzer adds locally are ignored by git. `oz_rx.dict` holds the protocol's
literal tokens.

## Running locally

```sh
rustup toolchain install nightly --profile minimal
cargo install cargo-fuzz --locked
cd fuzz
cargo +nightly fuzz list
cargo +nightly fuzz run oz_rx -- -max_total_time=60 -dict=oz_rx.dict
```

A crash is written to `fuzz/artifacts/<target>/`; replay it with
`cargo +nightly fuzz run <target> artifacts/<target>/<file>`, and add the
minimized input as a unit test next to the fix.

## CI

`.github/workflows/fuzz.yml` runs every target for 60 s on pull requests and
pushes to `main`, for 10 minutes each in a daily scheduled run, and for a
chosen time from `workflow_dispatch`. The corpus is kept in the Actions
cache between runs, and crash inputs are uploaded as an artifact.
