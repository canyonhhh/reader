#include "TrmnlCoverCodec.h"

#include <algorithm>
#include <climits>
#include <cstdio>
#include <cstring>

namespace trmnl {
namespace {

constexpr uint32_t MAX_BMP_DATA_OFFSET = 4096;

uint16_t readLe16(const uint8_t* p) {
  uint16_t v = 0;
  std::memcpy(&v, p, sizeof(v));
  return v;
}

uint32_t readLe32(const uint8_t* p) {
  uint32_t v = 0;
  std::memcpy(&v, p, sizeof(v));
  return v;
}

int32_t readLeS32(const uint8_t* p) {
  int32_t v = 0;
  std::memcpy(&v, p, sizeof(v));
  return v;
}

}  // namespace

void CoverStreamDecoder::reset() {
  frameBuffer_ = nullptr;
  invertOutput_ = false;
  state_ = State::Idle;
  pos_ = 0;
  streamOffset_ = 0;
  dataOffset_ = 0;
  paletteOffset_ = 0;
  height_ = 0;
  rowStride_ = 0;
  rowIdx_ = 0;
  topDown_ = false;
  portrait_ = false;
  flipBits_ = false;
}

bool CoverStreamDecoder::fail() {
  state_ = State::Error;
  return false;
}

bool CoverStreamDecoder::begin(uint8_t* frameBuffer, size_t frameBufferSize, bool invertOutput) {
  reset();
  if (!frameBuffer || frameBufferSize < FRAME_BYTES) {
    state_ = State::Error;
    return false;
  }
  frameBuffer_ = frameBuffer;
  invertOutput_ = invertOutput;
  state_ = State::Header;
  return true;
}

bool CoverStreamDecoder::parseHeader() {
  if (buf_[0] != 'B' || buf_[1] != 'M') return false;

  const uint32_t dataOffset = readLe32(buf_ + 10u);
  const uint32_t dibSize = readLe32(buf_ + 14u);
  if (dibSize < 40u || dibSize > MAX_BMP_DATA_OFFSET || dataOffset < 14u + dibSize ||
      dataOffset > MAX_BMP_DATA_OFFSET) {
    return false;
  }

  const int32_t width = readLeS32(buf_ + 18u);
  const int32_t rawHeight = readLeS32(buf_ + 22u);
  const uint16_t planes = readLe16(buf_ + 26u);
  const uint16_t bpp = readLe16(buf_ + 28u);
  const uint32_t compression = readLe32(buf_ + 30u);

  if (rawHeight == 0 || rawHeight == INT32_MIN) return false;
  const bool topDown = rawHeight < 0;
  const int32_t height = topDown ? -rawHeight : rawHeight;
  const bool portrait = (width == FRAME_HEIGHT && height == FRAME_WIDTH);
  const bool landscape = (width == FRAME_WIDTH && height == FRAME_HEIGHT);
  if ((!portrait && !landscape) || planes != 1u || bpp != 1u || compression != 0u) {
    return false;
  }

  const size_t rowBytes = static_cast<size_t>(width) / 8u;
  const size_t rowStride = ((rowBytes + 3u) / 4u) * 4u;
  if (rowStride > sizeof(buf_)) return false;

  height_ = static_cast<uint16_t>(height);
  rowStride_ = static_cast<uint16_t>(rowStride);
  topDown_ = topDown;
  portrait_ = portrait;
  dataOffset_ = dataOffset;
  paletteOffset_ = 14u + dibSize;
  flipBits_ = invertOutput_;
  rowIdx_ = 0;

  if (portrait_) {
    std::memset(frameBuffer_, 0x00, FRAME_BYTES);
  }
  return true;
}

void CoverStreamDecoder::emitRow() {
  if (!portrait_) {
    const uint16_t dstRow = topDown_ ? rowIdx_ : static_cast<uint16_t>(FRAME_HEIGHT - 1u - rowIdx_);
    uint8_t* dst = frameBuffer_ + static_cast<size_t>(dstRow) * FRAME_ROW_BYTES;
    if (flipBits_) {
      for (uint16_t x = 0; x < FRAME_ROW_BYTES; ++x) {
        dst[x] = static_cast<uint8_t>(~buf_[x]);
      }
    } else {
      std::memcpy(dst, buf_, FRAME_ROW_BYTES);
    }
    return;
  }

  // Portrait logical (lx, ly) lands on panel pixel (px = ly, py = FRAME_HEIGHT - 1 - lx).
  const uint16_t ly = topDown_ ? rowIdx_ : static_cast<uint16_t>(FRAME_WIDTH - 1u - rowIdx_);
  const uint16_t dstCol = ly >> 3;
  const uint8_t dstMask = static_cast<uint8_t>(0x80u >> (ly & 7u));
  for (uint16_t lx = 0; lx < FRAME_HEIGHT; ++lx) {
    const bool bitSet = (buf_[lx >> 3] & static_cast<uint8_t>(0x80u >> (lx & 7u))) != 0u;
    if (bitSet != flipBits_) {
      const uint16_t py = static_cast<uint16_t>(FRAME_HEIGHT - 1u - lx);
      frameBuffer_[static_cast<size_t>(py) * FRAME_ROW_BYTES + dstCol] |= dstMask;
    }
  }
}

bool CoverStreamDecoder::feed(const uint8_t* data, size_t len) {
  if (len == 0) return state_ != State::Error && state_ != State::Idle;
  if (!data) return fail();

  size_t pos = 0;
  while (pos < len) {
    switch (state_) {
      case State::Idle:
      case State::Error:
        return false;

      case State::Header: {
        const size_t take = std::min<size_t>(len - pos, 54u - pos_);
        std::memcpy(buf_ + pos_, data + pos, take);
        pos_ += take;
        streamOffset_ += static_cast<uint32_t>(take);
        pos += take;
        if (pos_ >= 2u && (buf_[0] != 'B' || buf_[1] != 'M')) return fail();
        if (pos_ == 54u) {
          if (!parseHeader()) return fail();
          pos_ = 0;
          if (streamOffset_ < paletteOffset_) {
            state_ = State::SkipToPalette;
          } else if (dataOffset_ >= paletteOffset_ + 8u) {
            state_ = State::Palette;
          } else if (streamOffset_ < dataOffset_) {
            state_ = State::SkipToPixels;
          } else {
            state_ = State::Rows;
          }
        }
        break;
      }

      case State::SkipToPalette: {
        const size_t skip = std::min<size_t>(len - pos, paletteOffset_ - streamOffset_);
        streamOffset_ += static_cast<uint32_t>(skip);
        pos += skip;
        if (streamOffset_ == paletteOffset_) {
          pos_ = 0;
          state_ = (dataOffset_ >= paletteOffset_ + 8u)
                       ? State::Palette
                       : (streamOffset_ < dataOffset_ ? State::SkipToPixels : State::Rows);
        }
        break;
      }

      case State::Palette: {
        const size_t take = std::min<size_t>(len - pos, 8u - pos_);
        std::memcpy(buf_ + pos_, data + pos, take);
        pos_ += take;
        streamOffset_ += static_cast<uint32_t>(take);
        pos += take;
        if (pos_ == 8u) {
          const uint32_t luma0 = static_cast<uint32_t>(buf_[0]) + buf_[1] + buf_[2];
          const uint32_t luma1 = static_cast<uint32_t>(buf_[4]) + buf_[5] + buf_[6];
          const bool bitOneIsBlack = luma0 > luma1;
          flipBits_ = (bitOneIsBlack != invertOutput_);
          pos_ = 0;
          state_ = streamOffset_ < dataOffset_ ? State::SkipToPixels : State::Rows;
        }
        break;
      }

      case State::SkipToPixels: {
        const size_t skip = std::min<size_t>(len - pos, dataOffset_ - streamOffset_);
        streamOffset_ += static_cast<uint32_t>(skip);
        pos += skip;
        if (streamOffset_ == dataOffset_) {
          pos_ = 0;
          state_ = State::Rows;
        }
        break;
      }

      case State::Rows: {
        const size_t take = std::min<size_t>(len - pos, static_cast<size_t>(rowStride_) - pos_);
        std::memcpy(buf_ + pos_, data + pos, take);
        pos_ += take;
        pos += take;
        if (pos_ == rowStride_) {
          emitRow();
          pos_ = 0;
          ++rowIdx_;
          if (rowIdx_ == height_) {
            state_ = State::Done;
            return true;
          }
        }
        break;
      }

      case State::Done:
        return true;
    }
  }
  return true;
}

bool CoverStreamDecoder::finish() const { return state_ == State::Done; }

size_t buildEndpointUrl(char* out, size_t outSize, const char* baseUrl, const char* endpoint) {
  if (!out || outSize == 0 || !baseUrl || baseUrl[0] == '\0' || !endpoint) return 0;

  size_t baseLen = std::strlen(baseUrl);
  while (baseLen > 0 && baseUrl[baseLen - 1u] == '/') {
    --baseLen;
  }
  const size_t epLen = std::strlen(endpoint);
  if (baseLen == 0 || baseLen + epLen + 1u > outSize) {
    out[0] = '\0';
    return 0;
  }

  std::memcpy(out, baseUrl, baseLen);
  std::memcpy(out + baseLen, endpoint, epLen);
  out[baseLen + epLen] = '\0';
  return baseLen + epLen;
}

uint32_t clampSleepSeconds(uint32_t requested, uint32_t minSec, uint32_t maxSec) {
  const uint32_t lo = std::clamp(minSec, ABS_MIN_SLEEP_SEC, ABS_MAX_SLEEP_SEC);
  const uint32_t hi = std::clamp(std::max(maxSec, lo), lo, ABS_MAX_SLEEP_SEC);
  return std::clamp(requested, lo, hi);
}

uint32_t computeBackoffSleepSeconds(uint32_t baseSec, uint32_t minSec, uint32_t maxSec, uint8_t consecutiveFailures) {
  const uint32_t clampedBase = clampSleepSeconds(baseSec, minSec, maxSec);
  if (consecutiveFailures <= 1) return clampedBase;

  const uint8_t shift = static_cast<uint8_t>(std::min<uint8_t>(consecutiveFailures - 1u, 5u));
  const uint64_t scaled = static_cast<uint64_t>(clampedBase) << shift;
  const uint32_t bounded = scaled > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(scaled);
  return clampSleepSeconds(bounded, minSec, maxSec);
}

int8_t txPowerQuarterDbmForRssi(int8_t lastRssi, uint8_t consecutiveFailures) {
  if (consecutiveFailures > 0 || lastRssi >= 0) return 0;
  if (lastRssi >= -55) return 44;  // 11 dBm
  if (lastRssi >= -67) return 56;  // 14 dBm
  return 0;                        // default maximum TX power
}

bool bytesToLowerHex(const uint8_t* bytes, size_t len, char* out, size_t outSize) {
  if (!out || outSize < len * 2u + 1u || (len > 0 && !bytes)) return false;
  static constexpr char HEX[] = "0123456789abcdef";
  for (size_t i = 0; i < len; ++i) {
    out[i * 2u] = HEX[bytes[i] >> 4];
    out[i * 2u + 1u] = HEX[bytes[i] & 0x0Fu];
  }
  out[len * 2u] = '\0';
  return true;
}

bool canUsePrecomputedPsk(uint8_t espAuthMode) {
  // Matches ESP-IDF wifi_auth_mode_t: WPA_PSK (2), WPA2_PSK (3), WPA_WPA2_PSK (4).
  // Excludes WPA3_PSK (6) and WPA2_WPA3_PSK (7), where SAE expects an ASCII passphrase.
  return espAuthMode == 2u || espAuthMode == 3u || espAuthMode == 4u;
}

bool shouldUseFullRefresh(uint16_t displayUpdateCount, uint8_t fullRefreshEvery) {
  if (fullRefreshEvery == 0) return false;
  if (fullRefreshEvery == 1) return true;
  return (displayUpdateCount % fullRefreshEvery) == 0;
}

size_t buildTelemetryUrl(char* out, size_t outSize, const char* baseUrl, const TelemetrySample& sample) {
  if (!out || outSize == 0 || !baseUrl || baseUrl[0] == '\0') return 0;
  const char sep = std::strchr(baseUrl, '?') ? '&' : '?';
  const int written = std::snprintf(
      out, outSize,
      "%s%cmv=%u&pct=%u&rssi=%d&wake_ms=%u&wifi_ms=%u&http_ms=%u&disp_ms=%u"
      "&wakes=%lu&fail=%u&auth=%u&fast=%u&psk=%u&ls=%u&awake_ms=%lu&sleep_s=%lu",
      baseUrl, sep, static_cast<unsigned>(sample.batteryMv), static_cast<unsigned>(sample.batteryPercent),
      static_cast<int>(sample.rssi), static_cast<unsigned>(sample.lastWakeMs), static_cast<unsigned>(sample.lastWifiMs),
      static_cast<unsigned>(sample.lastHttpMs), static_cast<unsigned>(sample.lastDispMs),
      static_cast<unsigned long>(sample.wakeCount), static_cast<unsigned>(sample.consecutiveFailures),
      static_cast<unsigned>(sample.authMode), static_cast<unsigned>(sample.wifiFast),
      static_cast<unsigned>(sample.usedPsk), static_cast<unsigned>(sample.lightSleepSlices),
      static_cast<unsigned long>(sample.totalAwakeMs), static_cast<unsigned long>(sample.totalSleepSec));
  if (written < 0 || static_cast<size_t>(written) >= outSize) {
    out[0] = '\0';
    return 0;
  }
  return static_cast<size_t>(written);
}

uint32_t computeCrc32(const void* data, size_t len) {
  const auto* bytes = static_cast<const uint8_t*>(data);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

}  // namespace trmnl
