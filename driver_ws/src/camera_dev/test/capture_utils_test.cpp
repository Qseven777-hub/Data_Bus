#include "capture_utils.h"

#include <chrono>
#include <cstdint>
#include <iostream>
#include <vector>
#include <limits>
#include <stdexcept>

namespace
{

void require(bool valid, const char * message)
{
  if (!valid) {
    throw std::runtime_error(message);
  }
}

int countConverted(
  camera_dev::detail::CaptureRateLimiter & limiter, int frames)
{
  int converted = 0;
  for (int i = 0; i < frames; ++i) {
    converted += limiter.shouldConvert({}) ? 1 : 0;
  }
  return converted;
}

void testNegotiatedRates()
{
  camera_dev::detail::CaptureRateLimiter limiter;
  limiter.configure(30, 1, 5);
  require(countConverted(limiter, 30) == 5, "30 negotiated fps must produce 5 conversions");
  limiter.configure(25, 1, 5);
  require(countConverted(limiter, 25) == 5, "25 negotiated fps must produce 5 conversions");
  limiter.configure(30, 1, 7);
  require(countConverted(limiter, 30) == 7, "non-divisible 30-to-7 rate is incorrect");
  limiter.configure(30000, 1001, 5);
  require(countConverted(limiter, 30000) == 5005, "fractional capture rate is incorrect");
  limiter.configure(5, 1, 20);
  require(countConverted(limiter, 5) == 5, "target above capture rate must retain all frames");
  limiter.configure(25, 1, 5);
  require(countConverted(limiter, 2) == 0, "initial drop phase is incorrect");
  limiter.reset();
  require(countConverted(limiter, 4) == 0 && countConverted(limiter, 1) == 1,
    "reset must discard the previous drop phase");
  limiter.configure(
    std::numeric_limits<uint32_t>::max(), std::numeric_limits<uint32_t>::max(),
    std::numeric_limits<int>::max());
  require(countConverted(limiter, 10) == 10, "large rate values overflowed");
}

void testUnknownRateFallback()
{
  using namespace std::chrono_literals;
  camera_dev::detail::CaptureRateLimiter limiter;
  limiter.configure(0, 0, 5);
  require(!limiter.hasNegotiatedRate(), "unknown rate incorrectly reported as negotiated");
  const auto start = camera_dev::detail::CaptureRateLimiter::Clock::time_point{};
  require(limiter.shouldConvert(start), "fallback must allow the first frame");
  require(!limiter.shouldConvert(start + 30ms), "fallback converted before deadline");
  require(!limiter.shouldConvert(start + 199ms), "fallback converted before 200 ms");
  require(limiter.shouldConvert(start + 200ms), "fallback missed conversion deadline");
  require(!limiter.shouldConvert(start + 200ms), "burst frames exceeded fallback rate limit");
  require(limiter.shouldConvert(start + 1s), "fallback did not resume after a frame gap");
  require(!limiter.shouldConvert(start + 1s), "fallback tried to catch up after a frame gap");
  limiter.reset();
  require(limiter.shouldConvert(start), "fallback reset retained its old deadline");
  limiter.configure(30, 0, 5);
  require(!limiter.hasNegotiatedRate(), "zero denominator must use fallback");
}

void testLayoutsAndPayloads()
{
  using camera_dev::detail::CaptureLayout;
  const CaptureLayout packed{32, 24, 64, 1536};
  require(packed.isValidFormat() && packed.matchesSurface(64, 1536), "valid packed layout rejected");
  require(!packed.matchesSurface(128, 3072), "mismatched pitch accepted");
  require(!packed.matchesSurface(64, 1535), "undersized DMABUF accepted");
  require(!packed.isValidPayload(0), "empty frame accepted");
  require(!packed.isValidPayload(1535), "incomplete frame accepted");
  require(packed.isValidPayload(1536), "complete frame rejected");
  require(!packed.isValidPayload(1537), "oversized payload accepted");

  const CaptureLayout padded{32, 3, 80, 240};
  require(padded.minimumPayloadBytes() == 224, "padded minimum payload is incorrect");
  require(padded.matchesSurface(80, 256), "valid padded allocation rejected");
  require(padded.isValidPayload(224) && padded.isValidPayload(240), "valid padded payload rejected");
  require(!padded.isValidPayload(223), "truncated final row accepted");
  require(!CaptureLayout{0, 24, 64, 1536}.isValidFormat(), "zero width accepted");
  require(!CaptureLayout{32, 0, 64, 1536}.isValidFormat(), "zero height accepted");
  require(!CaptureLayout{31, 24, 64, 1536}.isValidFormat(), "odd YUV422 width accepted");
  require(!CaptureLayout{32, 24, 63, 1536}.isValidFormat(), "short row stride accepted");
  require(!CaptureLayout{32, 24, 64, 1535}.isValidFormat(), "short sizeimage accepted");
  const auto maximum = std::numeric_limits<uint32_t>::max();
  require(!CaptureLayout{32, maximum, 64, maximum}.isValidFormat(), "large height overflowed");
}

void testMiiviiSyncPacketAndMatcher()
{
  using camera_dev::detail::ParseMiiviiSyncOutAPacket;
  using camera_dev::detail::ResolveV4l2FrameRealtimeNs;
  using camera_dev::detail::SyncPulseMatcher;

  // Real packet captured from /dev/miivii-sync-out-a on APEX AD10
  uint8_t pkt[16] = {
    0xfe, 0x02, 0xff, 0x00, 0x00, 0x00,
    0x7b, 0x95, 0x34, 0x15, 0xc8, 0x15, 0xf1, 0x18,
    0xf8, 0x00
  };
  uint8_t mask = 0;
  uint64_t ts = 0;
  require(ParseMiiviiSyncOutAPacket(pkt, sizeof(pkt), &mask, &ts), "valid sync_out_a packet rejected");
  require(mask == 0xff, "unexpected camera bitmask");
  require(ts == 1797241675390948731ULL, "decoded timestamp mismatch");

  // Bad checksum / header / length must fail
  pkt[14] ^= 0x01;
  require(!ParseMiiviiSyncOutAPacket(pkt, sizeof(pkt), &mask, &ts), "corrupted checksum accepted");
  pkt[14] ^= 0x01;
  require(!ParseMiiviiSyncOutAPacket(pkt, 14, &mask, &ts), "truncated packet accepted");
  pkt[0] = 0x00;
  require(!ParseMiiviiSyncOutAPacket(pkt, sizeof(pkt), &mask, &ts), "wrong STX accepted");

  // Tegra VI CLOCK_MONOTONIC_RAW + offset_ns conversion
  const int64_t offset_ns = 14896604576LL;
  const int64_t mono_raw = 8095857416000LL;
  const int64_t mono = 8095805919000LL;
  const int64_t real = 1797241495196858000LL;
  const int64_t v4l2_tegra = (mono_raw - 170000LL) + offset_ns;  // 0.17 ms before DQBUF
  require(
    ResolveV4l2FrameRealtimeNs(v4l2_tegra, offset_ns, mono_raw, mono, real) == real - 170000LL,
    "Tegra VI timestamp conversion incorrect");
  // Standard CLOCK_MONOTONIC V4L2 fallback when offset_ns == 0
  const int64_t v4l2_mono = mono - 5000000LL;
  require(
    ResolveV4l2FrameRealtimeNs(v4l2_mono, 0, mono_raw, mono, real) == real - 5000000LL,
    "standard MONOTONIC V4L2 conversion incorrect");
  // Wildly invalid timestamp falls back to DQBUF real_ns
  require(
    ResolveV4l2FrameRealtimeNs(12345LL, offset_ns, mono_raw, mono, real) == real,
    "invalid V4L2 timestamp did not fall back to real_ns");

  // SyncPulseMatcher: 30Hz pulses where EOF arrives 35ms after trigger k (1.67ms after trigger k+1)
  SyncPulseMatcher matcher;
  const int64_t base = 1797241675000000000LL;
  const int64_t period = 33333333LL;
  for (int i = 0; i < 80; ++i) {  // also tests wraparound (> 64)
    matcher.push(0x0A, base + i * period);  // cameras 1 and 3 only (bits 1 and 3)
  }
  const int64_t trig_78 = base + 78 * period;
  const int64_t eof_78 = trig_78 + 35000000LL;  // 1.67 ms after trig_79
  int64_t matched = 0;
  require(
    matcher.match(1, eof_78, 15000000LL, 120000000LL, &matched) && matched == trig_78,
    "failed to skip next-frame pulse and match exact trigger k for cam 1");
  require(
    matcher.match(3, eof_78 + 400000LL, 15000000LL, 120000000LL, &matched) && matched == trig_78,
    "cam 3 did not match identical trigger k timestamp");
  // Camera 0 bit is NOT set in mask 0x0A
  require(
    !matcher.match(0, eof_78, 15000000LL, 120000000LL, &matched),
    "matched masked-out camera");
  // Simulate shared-FIFO pulse stealing (e.g., GmslServer stealing pulse 78 & 79, or every odd pulse)
  SyncPulseMatcher sparse;
  for (int i = 0; i < 40; ++i) {
    if (i % 2 == 0 && i < 34) {  // only even pulses up to 32; 33..39 stolen!
      sparse.push(0xFF, base + i * period);
    }
  }
  bool reconstructed = false;
  const int64_t trig_37 = base + 37 * period;
  const int64_t eof_37 = trig_37 + 35150000LL;
  require(
    sparse.match(1, eof_37, 15000000LL, 120000000LL, &matched, 30, &reconstructed) &&
    reconstructed && std::llabs(matched - trig_37) < 5000LL,
    "failed to reconstruct exact stolen pulse from hardware grid");
  // Multi-camera agreement on reconstructed pulse
  int64_t matched_cam3 = 0;
  require(
    sparse.match(3, eof_37 + 300000LL, 15000000LL, 120000000LL, &matched_cam3, 30) &&
    matched_cam3 == matched,
    "multi-camera reconstructed timestamps diverged");

  // Truly silent trigger (> 2s since last pulse) must NOT extrapolate
  require(
    !sparse.match(1, base + 32 * period + 2500000000LL, 15000000LL, 120000000LL, &matched, 30),
    "extrapolated stale anchor past 2s silence");
}

}  // namespace


void testAlignedSlotSelection()
{
  using camera_dev::detail::CaptureRateLimiter;
  constexpr int64_t kSec = 1000000000LL;
  constexpr int64_t kPeriod30 = 33333333LL;
  constexpr int64_t kTrigOffset = 173000LL;  // +0.173 ms typical MiiVii phase

  for (int start_k : {0, 1, 2, 4}) {
    CaptureRateLimiter limiter;
    limiter.configure(30, 1, 5);
    std::vector<int64_t> selected;
    const int64_t base = 1798100000LL * kSec;
    for (int k = start_k; k < 60; ++k) {
      const int64_t ts = base + k * kPeriod30 + kTrigOffset;
      if (limiter.shouldConvertAligned(ts, 30)) {
        selected.push_back((ts - base) / 1000000LL);
      }
    }
    require(selected.size() >= 3, "aligned 5Hz selected too few frames");
    const size_t lock_start = (start_k == 0 || start_k == 4) ? 0 : 1;
    for (size_t i = lock_start; i < selected.size(); ++i) {
      require(selected[i] % 200 == 0, "aligned 5Hz drifted off 0/200ms slot");
      if (i > lock_start) {
        require(selected[i] - selected[i - 1] == 200, "aligned 5Hz spacing is not strictly 200ms");
      }
    }
  }

  {
    CaptureRateLimiter limiter;
    limiter.configure(30, 1, 10);
    const int64_t base = 1798100000LL * kSec;
    int kept = 0;
    for (int k = 0; k < 30; ++k) {
      const int64_t ts = base + k * kPeriod30 + kTrigOffset;
      if (limiter.shouldConvertAligned(ts, 30)) {
        require(((ts - base) / 1000000LL) % 100 == 0, "aligned 10Hz drifted off 100ms slot");
        ++kept;
      }
    }
    require(kept == 10, "aligned 10Hz expected 10 frames per second");
  }

  {
    CaptureRateLimiter limiter;
    limiter.configure(30, 1, 5);
    const int64_t base = 1798100000LL * kSec;
    std::vector<int64_t> selected;
    for (int k = 0; k < 24; ++k) {
      if (k == 6) {
        continue;
      }
      const int64_t ts = base + k * kPeriod30 + kTrigOffset;
      if (limiter.shouldConvertAligned(ts, 30)) {
        selected.push_back((ts - base) / 1000000LL);
      }
    }
    require(
      selected.size() == 4 && selected[0] == 0 && selected[1] == 233 &&
      selected[2] == 400 && selected[3] == 600,
      "aligned 5Hz did not fall back cleanly and re-lock after dropped 0ms frame");
  }

  {
    CaptureRateLimiter limiter;
    limiter.configure(0, 0, 5);
    const int64_t base = 1798100000LL * kSec;
    int kept = 0;
    for (int k = 0; k < 30; ++k) {
      const int64_t ts = base + k * kPeriod30 + kTrigOffset;
      if (limiter.shouldConvertAligned(ts, 30)) {
        require(((ts - base) / 1000000LL) % 200 == 0, "nominal fallback drifted off 200ms slot");
        ++kept;
      }
    }
    require(kept == 5, "nominal fallback expected 5 frames per second");
  }

  {
    CaptureRateLimiter limiter;
    limiter.configure(30, 1, 5);
    const int64_t base = 1798100000LL * kSec;
    require(limiter.shouldConvertAligned(base + kTrigOffset, 30), "initial slot rejected");
    require(limiter.shouldConvertAligned(base - 5 * kSec + kTrigOffset, 30), "clock jump backwards did not reset");
  }
}

int main()
{
  try {
    testNegotiatedRates();
    testUnknownRateFallback();
    testLayoutsAndPayloads();
    testMiiviiSyncPacketAndMatcher();
    testAlignedSlotSelection();
    std::cout << "PASS: negotiated/fallback rate limits, capture layouts, and MiiVii sync timestamp matching\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
