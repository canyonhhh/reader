#include <gtest/gtest.h>

#include <algorithm>
#include <climits>
#include <cstdint>
#include <cstring>
#include <vector>

#include "TrmnlCoverCodec.h"

namespace {

std::vector<uint8_t> makeTestFrame() {
  std::vector<uint8_t> frame(trmnl::FRAME_BYTES, 0xFF);
  for (uint16_t y = 0; y < trmnl::FRAME_HEIGHT; ++y) {
    for (uint16_t x = 0; x < trmnl::FRAME_ROW_BYTES; ++x) {
      const uint8_t v =
          (y % 16 == 0 || x == 0 || x == trmnl::FRAME_ROW_BYTES - 1) ? 0x00 : ((y + x) % 7 == 0 ? 0xAA : 0xFF);
      frame[static_cast<size_t>(y) * trmnl::FRAME_ROW_BYTES + x] = v;
    }
  }
  return frame;
}

bool decodeInChunks(const std::vector<uint8_t>& wire, size_t chunkSize, bool invert, std::vector<uint8_t>& out) {
  trmnl::CoverStreamDecoder dec;
  dec.begin(out.data(), out.size(), invert);
  for (size_t off = 0; off < wire.size(); off += chunkSize) {
    const size_t take = std::min(chunkSize, wire.size() - off);
    if (!dec.feed(wire.data() + off, take)) {
      return false;
    }
  }
  return dec.finish();
}

void writeLe16(uint8_t* p, uint16_t v) { std::memcpy(p, &v, sizeof(v)); }
void writeLe32(uint8_t* p, uint32_t v) { std::memcpy(p, &v, sizeof(v)); }
void writeLeS32(uint8_t* p, int32_t v) { std::memcpy(p, &v, sizeof(v)); }

std::vector<uint8_t> makeBmp1Bit(const std::vector<uint8_t>& frame, bool topDown, bool bitOneIsBlack,
                                 size_t extraGapBeforePixels = 0) {
  constexpr size_t baseHeaderBytes = 14 + 40 + 8;  // file header + BITMAPINFOHEADER + 2-entry BGRA palette
  const size_t dataOffset = baseHeaderBytes + extraGapBeforePixels;
  std::vector<uint8_t> bmp(dataOffset + trmnl::FRAME_BYTES, 0);

  bmp[0] = 'B';
  bmp[1] = 'M';
  writeLe32(bmp.data() + 2, static_cast<uint32_t>(bmp.size()));
  writeLe32(bmp.data() + 10, static_cast<uint32_t>(dataOffset));

  writeLe32(bmp.data() + 14, 40);
  writeLeS32(bmp.data() + 18, trmnl::FRAME_WIDTH);
  writeLeS32(bmp.data() + 22, topDown ? -static_cast<int32_t>(trmnl::FRAME_HEIGHT) : trmnl::FRAME_HEIGHT);
  writeLe16(bmp.data() + 26, 1);
  writeLe16(bmp.data() + 28, 1);
  writeLe32(bmp.data() + 30, 0);
  writeLe32(bmp.data() + 34, static_cast<uint32_t>(trmnl::FRAME_BYTES));
  writeLe32(bmp.data() + 46, 2);

  // Palette entry 0 and entry 1 (BGRA).
  uint8_t* pal = bmp.data() + 54;
  if (bitOneIsBlack) {
    pal[0] = 0xFF;
    pal[1] = 0xFF;
    pal[2] = 0xFF;
  } else {
    pal[4] = 0xFF;
    pal[5] = 0xFF;
    pal[6] = 0xFF;
  }

  uint8_t* pixels = bmp.data() + dataOffset;
  for (uint16_t y = 0; y < trmnl::FRAME_HEIGHT; ++y) {
    const uint16_t dstRow = topDown ? y : static_cast<uint16_t>(trmnl::FRAME_HEIGHT - 1u - y);
    const uint8_t* src = frame.data() + static_cast<size_t>(y) * trmnl::FRAME_ROW_BYTES;
    uint8_t* dst = pixels + static_cast<size_t>(dstRow) * trmnl::FRAME_ROW_BYTES;
    for (uint16_t x = 0; x < trmnl::FRAME_ROW_BYTES; ++x) {
      dst[x] = bitOneIsBlack ? static_cast<uint8_t>(~src[x]) : src[x];
    }
  }
  return bmp;
}

}  // namespace

TEST(TrmnlCoverCodecTest, DecodesPatinaAndTerminus1BitBmpAcrossChunkSizesAndInvert) {
  const auto expected = makeTestFrame();
  // Patina / Terminus default: 800x480 bottom-up, 62-byte header, index 0 = black, index 1 = white.
  const auto patinaBmp = makeBmp1Bit(expected, /*topDown=*/false, /*bitOneIsBlack=*/false);
  ASSERT_EQ(patinaBmp.size(), 62u + trmnl::FRAME_BYTES);

  std::vector<uint8_t> out(trmnl::FRAME_BYTES, 0);
  for (const size_t chunkSize : {size_t{1}, size_t{7}, size_t{73}, size_t{513}, patinaBmp.size()}) {
    std::fill(out.begin(), out.end(), 0);
    ASSERT_TRUE(decodeInChunks(patinaBmp, chunkSize, false, out)) << "chunkSize=" << chunkSize;
    EXPECT_EQ(out, expected) << "chunkSize=" << chunkSize;
  }

  // Verify invertOutput flips every output bit.
  std::fill(out.begin(), out.end(), 0);
  ASSERT_TRUE(decodeInChunks(patinaBmp, 256, true, out));
  for (size_t i = 0; i < out.size(); ++i) {
    EXPECT_EQ(out[i], static_cast<uint8_t>(~expected[i]));
  }

  // Verify extra padding between palette and pixel array.
  const auto paddedBmp = makeBmp1Bit(expected, /*topDown=*/false, /*bitOneIsBlack=*/false, /*extraGap=*/16);
  std::fill(out.begin(), out.end(), 0);
  ASSERT_TRUE(decodeInChunks(paddedBmp, 19, false, out));
  EXPECT_EQ(out, expected);
}

TEST(TrmnlCoverCodecTest, RejectsInvalidOrTruncatedBmpStreams) {
  const auto expected = makeTestFrame();
  std::vector<uint8_t> out(trmnl::FRAME_BYTES, 0);

  // Non-BMP magic fails fast.
  const std::vector<uint8_t> pngMagic = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  EXPECT_FALSE(decodeInChunks(pngMagic, 4, false, out));

  // Truncated mid-stream fails finish().
  auto trunc = makeBmp1Bit(expected, false, false);
  trunc.resize(trunc.size() - 10);
  EXPECT_FALSE(decodeInChunks(trunc, 128, false, out));

  // INT32_MIN height is rejected safely without signed overflow.
  auto badHeight = makeBmp1Bit(expected, false, false);
  writeLeS32(badHeight.data() + 22, INT32_MIN);
  EXPECT_FALSE(decodeInChunks(badHeight, 128, false, out));
}

TEST(TrmnlCoverCodecTest, Decodes1BitBmpStreamingTopDownBottomUpAndBothPalettes) {
  const auto expected = makeTestFrame();
  std::vector<uint8_t> out(trmnl::FRAME_BYTES, 0);

  for (const bool topDown : {false, true}) {
    for (const bool bitOneIsBlack : {false, true}) {
      const auto bmp = makeBmp1Bit(expected, topDown, bitOneIsBlack);
      std::fill(out.begin(), out.end(), 0);
      ASSERT_TRUE(decodeInChunks(bmp, 73, false, out)) << "topDown=" << topDown << " bitOneIsBlack=" << bitOneIsBlack;
      EXPECT_EQ(out, expected);
    }
  }
}

TEST(TrmnlCoverCodecTest, RotatesPortraitBmpLikeRendererPortrait) {
  // 480x800 bottom-up BMP, palette 0=black 1=white, all black except logical (lx=0, ly=0) and (lx=479, ly=799).
  constexpr size_t headerBytes = 62;
  constexpr size_t rowStride = 60;
  std::vector<uint8_t> bmp(headerBytes + rowStride * 800, 0);
  bmp[0] = 'B';
  bmp[1] = 'M';
  writeLe32(bmp.data() + 10, headerBytes);
  writeLe32(bmp.data() + 14, 40);
  writeLeS32(bmp.data() + 18, 480);
  writeLeS32(bmp.data() + 22, 800);
  writeLe16(bmp.data() + 26, 1);
  writeLe16(bmp.data() + 28, 1);
  bmp[58] = bmp[59] = bmp[60] = 0xFF;  // entry 1 = white
  uint8_t* px = bmp.data() + headerBytes;
  px[799 * rowStride + 0] = 0x80;  // logical top-left (ly=0 is the last bottom-up row)
  px[0 * rowStride + 59] = 0x01;   // logical bottom-right

  std::vector<uint8_t> out(trmnl::FRAME_BYTES, 0xAA);
  ASSERT_TRUE(decodeInChunks(bmp, 257, false, out));
  // (lx=0, ly=0) -> panel (px=0, py=479); (lx=479, ly=799) -> panel (px=799, py=0).
  EXPECT_EQ(out[479 * trmnl::FRAME_ROW_BYTES + 0], 0x80);
  EXPECT_EQ(out[0 * trmnl::FRAME_ROW_BYTES + 99], 0x01);
  size_t whiteBits = 0;
  for (const uint8_t b : out) whiteBits += static_cast<size_t>(__builtin_popcount(b));
  EXPECT_EQ(whiteBits, 2u);
}

TEST(TrmnlCoverCodecTest, RejectsInvalidBmpGeometryOrDepth) {
  const auto expected = makeTestFrame();
  auto bmp = makeBmp1Bit(expected, false, false);
  writeLe16(bmp.data() + 28, 4);  // 4-bit instead of 1-bit

  std::vector<uint8_t> out(trmnl::FRAME_BYTES, 0);
  EXPECT_FALSE(decodeInChunks(bmp, 512, false, out));
}

TEST(TrmnlCoverCodecTest, BuildsEndpointUrls) {
  char buf[64];
  EXPECT_GT(trmnl::buildEndpointUrl(buf, sizeof(buf), "https://trmnl.lisas.lt", "/api/display"), 0u);
  EXPECT_STREQ(buf, "https://trmnl.lisas.lt/api/display");

  EXPECT_GT(trmnl::buildEndpointUrl(buf, sizeof(buf), "https://trmnl.lisas.lt///", "/api/setup"), 0u);
  EXPECT_STREQ(buf, "https://trmnl.lisas.lt/api/setup");

  EXPECT_EQ(trmnl::buildEndpointUrl(buf, sizeof(buf), "", "/api/display"), 0u);
  EXPECT_EQ(trmnl::buildEndpointUrl(buf, sizeof(buf), "/", "/api/display"), 0u);

  char tiny[12];
  EXPECT_EQ(trmnl::buildEndpointUrl(tiny, sizeof(tiny), "https://trmnl.lisas.lt", "/api/display"), 0u);
}

TEST(TrmnlCoverCodecTest, SleepClampingAndBackoff) {
  EXPECT_EQ(trmnl::clampSleepSeconds(5, 60, 3600), 60u);
  EXPECT_EQ(trmnl::clampSleepSeconds(999999, 60, 43200), 43200u);
  EXPECT_EQ(trmnl::clampSleepSeconds(10, 5, 100000), trmnl::ABS_MIN_SLEEP_SEC);

  EXPECT_EQ(trmnl::computeBackoffSleepSeconds(900, 60, 14400, 1), 900u);
  EXPECT_EQ(trmnl::computeBackoffSleepSeconds(900, 60, 14400, 2), 1800u);
  EXPECT_EQ(trmnl::computeBackoffSleepSeconds(900, 60, 14400, 3), 3600u);
  EXPECT_EQ(trmnl::computeBackoffSleepSeconds(900, 60, 14400, 6), 14400u);
}

TEST(TrmnlCoverCodecTest, AdaptiveTxPowerAndTelemetryUrl) {
  EXPECT_EQ(trmnl::txPowerQuarterDbmForRssi(-48, 0), 44);
  EXPECT_EQ(trmnl::txPowerQuarterDbmForRssi(-62, 0), 56);
  EXPECT_EQ(trmnl::txPowerQuarterDbmForRssi(-75, 0), 0);
  EXPECT_EQ(trmnl::txPowerQuarterDbmForRssi(-45, 1), 0);  // full power on retry
  EXPECT_EQ(trmnl::txPowerQuarterDbmForRssi(0, 0), 0);    // unknown RSSI

  trmnl::TelemetrySample s{};
  s.batteryMv = 3942;
  s.batteryPercent = 78;
  s.rssi = -58;
  s.lastWakeMs = 912;
  s.lastWifiMs = 240;
  s.lastHttpMs = 115;
  s.lastDispMs = 1040;
  s.wakeCount = 14;
  s.consecutiveFailures = 0;
  s.authMode = 3;
  s.wifiFast = 1;
  s.usedPsk = 1;
  s.lightSleepSlices = 4;
  s.totalAwakeMs = 12840;
  s.totalSleepSec = 25200;

  char buf[384];
  const size_t n1 = trmnl::buildTelemetryUrl(buf, sizeof(buf), "https://trmnl.example/api/x4", s);
  ASSERT_GT(n1, 0u);
  EXPECT_STREQ(buf,
               "https://trmnl.example/api/x4?mv=3942&pct=78&rssi=-58&wake_ms=912&wifi_ms=240&http_ms=115&disp_ms=1040"
               "&wakes=14&fail=0&auth=3&fast=1&psk=1&ls=4&awake_ms=12840&sleep_s=25200");

  const size_t n2 = trmnl::buildTelemetryUrl(buf, sizeof(buf), "https://trmnl.example/api/x4?slot=1", s);
  ASSERT_GT(n2, 0u);
  EXPECT_STREQ(buf,
               "https://trmnl.example/api/x4?slot=1&mv=3942&pct=78&rssi=-58&wake_ms=912&wifi_ms=240&http_ms=115"
               "&disp_ms=1040&wakes=14&fail=0&auth=3&fast=1&psk=1&ls=4&awake_ms=12840&sleep_s=25200");

  char tiny[16];
  EXPECT_EQ(trmnl::buildTelemetryUrl(tiny, sizeof(tiny), "https://trmnl.example/api/x4", s), 0u);
}

TEST(TrmnlCoverCodecTest, HexEncodingPskGuardAndRefreshCadence) {
  const uint8_t bytes[4] = {0x00, 0x0A, 0x9F, 0xFF};
  char hex[9] = {};
  ASSERT_TRUE(trmnl::bytesToLowerHex(bytes, sizeof(bytes), hex, sizeof(hex)));
  EXPECT_STREQ(hex, "000a9fff");
  EXPECT_FALSE(trmnl::bytesToLowerHex(bytes, sizeof(bytes), hex, 8));

  EXPECT_FALSE(trmnl::canUsePrecomputedPsk(0));  // OPEN
  EXPECT_TRUE(trmnl::canUsePrecomputedPsk(2));   // WPA_PSK
  EXPECT_TRUE(trmnl::canUsePrecomputedPsk(3));   // WPA2_PSK
  EXPECT_TRUE(trmnl::canUsePrecomputedPsk(4));   // WPA_WPA2_PSK
  EXPECT_FALSE(trmnl::canUsePrecomputedPsk(6));  // WPA3_PSK (SAE requires passphrase)
  EXPECT_FALSE(trmnl::canUsePrecomputedPsk(7));  // WPA2_WPA3_PSK (SAE requires passphrase)

  EXPECT_TRUE(trmnl::shouldUseFullRefresh(0, 10));
  EXPECT_FALSE(trmnl::shouldUseFullRefresh(1, 10));
  EXPECT_FALSE(trmnl::shouldUseFullRefresh(9, 10));
  EXPECT_TRUE(trmnl::shouldUseFullRefresh(10, 10));
  EXPECT_TRUE(trmnl::shouldUseFullRefresh(3, 1));
  EXPECT_FALSE(trmnl::shouldUseFullRefresh(0, 0));
}

TEST(TrmnlCoverCodecTest, Crc32MatchesStandardVector) {
  const char* msg = "123456789";
  EXPECT_EQ(trmnl::computeCrc32(msg, 9), 0xCBF43926u);
}
