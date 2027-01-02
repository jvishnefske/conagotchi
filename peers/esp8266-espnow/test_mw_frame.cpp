// Host test for mw_frame.h: the C++ MW v1 frame must be byte-identical to
// middleware's Rust `espnow::Frame`. The golden frames below were produced
// by middleware 6b1720e (`Frame::encode`), so a mismatch means the ESP8266
// peer and the badge would not understand each other.
//
// Build and run: g++ -std=c++20 -Wall -Wextra -Werror test_mw_frame.cpp && ./a.out
// (scripts/test-peers.sh does this).
#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <source_location>
#include <span>
#include <string_view>

#include "mw_frame.h"

namespace {

int& failures() {
  static int count = 0;
  return count;
}

// Records a failed expectation, with the line of the check that failed.
void check(bool ok, std::string_view what,
           const std::source_location& where = std::source_location::current()) {
  if (!ok) {
    std::cout << "FAIL " << where.file_name() << ':' << where.line() << ": " << what << '\n';
    ++failures();
  }
}

using Bytes = std::span<const uint8_t>;

bool same_bytes(Bytes a, Bytes b) { return std::ranges::equal(a, b); }

struct Golden {
  uint8_t seq;
  std::string_view key;
  uint16_t short_id;
  Bytes payload;
  Bytes frame;
};

constexpr auto kSyncPayload = std::to_array<uint8_t>({'O', 'Z', 'L', '1', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'});
constexpr auto kSyncFrame = std::to_array<uint8_t>({
    0x4d, 0x57, 0x01, 0xa2, 0xe5, 0x07, 0x0f, 0x63, 0x6f, 0x6e, 0x61, 0x67,
    0x6f, 0x74, 0x63, 0x68, 0x69, 0x2f, 0x73, 0x79, 0x6e, 0x63, 0x4f, 0x5a,
    0x4c, 0x31, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68});
constexpr auto kHelloPayload = std::to_array<uint8_t>({0x3d, 0x00, 0x00, 0x00});
constexpr auto kHelloFrame = std::to_array<uint8_t>({
    0x4d, 0x57, 0x01, 0xec, 0x7f, 0x00, 0x09, 0x61, 0x70, 0x70,
    0x2f, 0x68, 0x65, 0x6c, 0x6c, 0x6f, 0x3d, 0x00, 0x00, 0x00});
constexpr auto kEchoFrame = std::to_array<uint8_t>({
    0x4d, 0x57, 0x01, 0x1d, 0x51, 0xff, 0x10, 0x61, 0x70, 0x70, 0x2f, 0x65,
    0x73, 0x70, 0x38, 0x32, 0x36, 0x36, 0x2f, 0x65, 0x63, 0x68, 0x6f});

constexpr auto kGolden = std::to_array<Golden>({
    {7, "conagotchi/sync", 0xe5a2, kSyncPayload, kSyncFrame},
    {0, "app/hello", 0x7fec, kHelloPayload, kHelloFrame},
    {255, "app/esp8266/echo", 0x511d, {}, kEchoFrame},
});

void golden_frames_match_rust() {
  for (const Golden& g : kGolden) {
    const size_t key_len = g.key.size();
    check(mw::short_id(g.key.data(), key_len) == g.short_id, "short id");
    std::array<uint8_t, mw::kMaxFrame> out{};
    const int n = mw::encode(g.seq, g.key.data(), key_len, g.payload.data(), g.payload.size(), out.data(),
                             out.size());
    check(n == static_cast<int>(g.frame.size()), "encoded length");
    check(n > 0 && same_bytes(Bytes(out.data(), static_cast<size_t>(n)), g.frame), "encoded bytes");
    mw::Frame f{};
    const bool decoded = mw::decode(g.frame.data(), g.frame.size(), &f) == mw::kOk;
    check(decoded, "golden frame decodes");
    if (!decoded) {
      continue;  // f.key and f.payload are only set on success
    }
    check(f.seq == g.seq, "decoded seq");
    check(std::string_view(f.key, f.key_len) == g.key, "decoded key");
    check(same_bytes(Bytes(f.payload, f.payload_len), g.payload), "decoded payload");
  }
}

int decode(Bytes frame, size_t len) {
  mw::Frame f{};
  return mw::decode(frame.data(), len, &f);
}

void malformed_frames_are_rejected() {
  auto buf = kHelloFrame;
  check(decode(buf, 3) == mw::kTooShort, "3 bytes are too short");
  buf[0] = 'X';
  check(decode(buf, buf.size()) == mw::kBadMagic, "bad magic");
  buf = kHelloFrame;
  buf[2] = 2;
  check(decode(buf, buf.size()) == mw::kBadVersion, "bad version");
  buf = kHelloFrame;
  buf[3] = 0xed;  // kHelloFrame has 0xec: the short id no longer matches the key
  check(decode(buf, buf.size()) == mw::kIdMismatch, "short id mismatch");
  buf = kHelloFrame;
  buf[6] = 40;  // key runs past the end
  check(decode(buf, buf.size()) == mw::kTooShort, "key past the end");
  buf[6] = 0;
  check(decode(buf, buf.size()) == mw::kBadKeyLength, "empty key");
  buf = kHelloFrame;
  buf[10] = ' ';  // "app hello"
  check(decode(buf, buf.size()) == mw::kBadKey, "key with a space");
}

void keys_and_limits_follow_middleware() {
  for (std::string_view good : {"a", "app/hello", "app/x_y-1.z"}) {
    check(mw::key_is_valid(good.data(), good.size()), good);
  }
  for (std::string_view bad : {"", "/a", "a/", "a//b", "a b", "a/*"}) {
    check(!mw::key_is_valid(bad.data(), bad.size()), bad);
  }
  std::array<char, mw::kMaxKey + 1> long_key{};
  long_key.fill('k');
  check(mw::key_is_valid(long_key.data(), mw::kMaxKey), "longest key");
  check(!mw::key_is_valid(long_key.data(), mw::kMaxKey + 1), "key one too long");
  const std::array<uint8_t, mw::kMaxFrame> payload{};
  std::array<uint8_t, mw::kMaxFrame> out{};
  // Key and payload share kMaxFrame - kHeaderLen = 243 bytes.
  check(mw::encode(0, long_key.data(), mw::kMaxKey, payload.data(), 179, out.data(), out.size()) ==
            static_cast<int>(mw::kMaxFrame),
        "longest key with the largest payload fills a frame");
  check(mw::encode(0, long_key.data(), mw::kMaxKey, payload.data(), 180, out.data(), out.size()) == mw::kTooLong,
        "one payload byte more is too long");
  check(mw::encode(0, "a", 1, payload.data(), 242, out.data(), out.size()) == static_cast<int>(mw::kMaxFrame),
        "shortest key with the largest payload fills a frame");
  check(mw::encode(0, "app/hello", 9, payload.data(), 4, out.data(), 10) == mw::kBufferTooSmall,
        "output buffer too small");
}

void dedup_is_per_sender_and_key() {
  mw::SeenTable<2> t;
  constexpr std::array<uint8_t, 6> a{1, 1, 1, 1, 1, 1};
  constexpr std::array<uint8_t, 6> b{2, 2, 2, 2, 2, 2};
  check(t.observe(a.data(), "app/x", 5, 0), "first message");
  check(!t.observe(a.data(), "app/x", 5, 0), "repeat");
  check(t.observe(b.data(), "app/x", 5, 0), "other sender, same seq");
  check(t.observe(a.data(), "app/x", 5, 1), "next seq");
  check(t.observe(a.data(), "app/y", 5, 1), "evicts the least recent (b)");
  check(t.observe(b.data(), "app/x", 5, 0), "b forgotten: looks fresh again");
}

}  // namespace

int main() {
  golden_frames_match_rust();
  malformed_frames_are_rejected();
  keys_and_limits_follow_middleware();
  dedup_is_per_sender_and_key();
  if (failures() != 0) {
    std::cout << failures() << " check(s) failed\n";
    return 1;
  }
  std::cout << "mw_frame: all checks passed\n";
  return 0;
}
