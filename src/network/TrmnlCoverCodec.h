#pragma once

#include <cstddef>
#include <cstdint>

namespace trmnl {

constexpr uint16_t FRAME_WIDTH = 800;
constexpr uint16_t FRAME_HEIGHT = 480;
constexpr uint16_t FRAME_ROW_BYTES = FRAME_WIDTH / 8;  // 100 bytes/row
constexpr size_t FRAME_BYTES = static_cast<size_t>(FRAME_ROW_BYTES) * FRAME_HEIGHT;

constexpr uint32_t ABS_MIN_SLEEP_SEC = 30;
constexpr uint32_t ABS_MAX_SLEEP_SEC = 86400;
constexpr uint8_t DEFAULT_FULL_REFRESH_EVERY = 10;

struct TelemetrySample {
  uint16_t batteryMv = 0;
  uint8_t batteryPercent = 0;
  int8_t rssi = 0;
  uint16_t lastWakeMs = 0;
  uint16_t lastWifiMs = 0;
  uint16_t lastHttpMs = 0;
  uint16_t lastDispMs = 0;
  uint32_t wakeCount = 0;
  uint8_t consecutiveFailures = 0;
  uint8_t authMode = 0;
  uint8_t wifiFast = 0;
  uint8_t usedPsk = 0;
  uint8_t lightSleepSlices = 0;
  uint32_t totalAwakeMs = 0;
  uint32_t totalSleepSec = 0;
};

// Zero-heap push-based streaming decoder for 1-bit uncompressed BMP images
// (landscape 800x480 or portrait 480x800, bottom-up or top-down, either 2-color
// palette polarity), writing directly into an 800x480 EInkDisplay framebuffer
// (MSB-first, 1=white, 0=black).
class CoverStreamDecoder {
 public:
  CoverStreamDecoder() = default;
  CoverStreamDecoder(const CoverStreamDecoder&) = delete;
  CoverStreamDecoder& operator=(const CoverStreamDecoder&) = delete;

  // Bind an output framebuffer (>= FRAME_BYTES) and reset decoder state.
  bool begin(uint8_t* frameBuffer, size_t frameBufferSize, bool invertOutput);

  // Feed the next slice of HTTP response bytes. Returns false on format/header error.
  bool feed(const uint8_t* data, size_t len);

  // True when all image rows have been decoded into frameBuffer.
  bool finish() const;

  void reset();

 private:
  enum class State : uint8_t {
    Idle,
    Header,
    SkipToPalette,
    Palette,
    SkipToPixels,
    Rows,
    Done,
    Error,
  };

  bool fail();
  bool parseHeader();
  void emitRow();

  uint8_t* frameBuffer_ = nullptr;
  bool invertOutput_ = false;
  State state_ = State::Idle;

  uint8_t buf_[104] = {};  // holds 54-byte header, 8-byte palette, or 100-byte scanline
  size_t pos_ = 0;
  uint32_t streamOffset_ = 0;
  uint32_t dataOffset_ = 0;
  uint32_t paletteOffset_ = 0;
  uint16_t height_ = 0;
  uint16_t rowStride_ = 0;
  uint16_t rowIdx_ = 0;
  bool topDown_ = false;
  bool portrait_ = false;
  bool flipBits_ = false;
};

// Join a server base URL with a relative API endpoint (e.g. "/api/display"),
// trimming any trailing slash on baseUrl. Returns written length or 0 on overflow.
size_t buildEndpointUrl(char* out, size_t outSize, const char* baseUrl, const char* endpoint);

// Clamp a requested sleep duration within [minSec, maxSec] and absolute safety bounds.
uint32_t clampSleepSeconds(uint32_t requested, uint32_t minSec, uint32_t maxSec);

// Exponential backoff for consecutive poll failures (1x, 2x, 4x, ...), clamped to [minSec, maxSec].
uint32_t computeBackoffSleepSeconds(uint32_t baseSec, uint32_t minSec, uint32_t maxSec, uint8_t consecutiveFailures);

// Select Wi-Fi TX power cap in 0.25 dBm units based on the previous wake's RSSI.
// Returns 0 to keep the SoC default maximum TX power (weak/unknown RSSI or retry).
int8_t txPowerQuarterDbmForRssi(int8_t lastRssi, uint8_t consecutiveFailures);

// Encode raw bytes (e.g. 32-byte WPA2 PMK) into a lowercase NUL-terminated hex string.
// Returns false when outSize < len * 2 + 1.
bool bytesToLowerHex(const uint8_t* bytes, size_t len, char* out, size_t outSize);

// True when ESP-IDF wifi_auth_mode_t is a WPA/WPA2-PSK mode that accepts a 64-hex
// precomputed PMK directly without invoking WPA3-SAE passphrase derivation.
bool canUsePrecomputedPsk(uint8_t espAuthMode);

// True when this display update should use a full multi-flash clear rather than
// the faster single-pass HALF_REFRESH clean.
bool shouldUseFullRefresh(uint16_t displayUpdateCount, uint8_t fullRefreshEvery);

// Append battery and timing telemetry query parameters to baseUrl into out.
// Returns written length (excluding null terminator), or 0 if out cannot fit the URL.
size_t buildTelemetryUrl(char* out, size_t outSize, const char* baseUrl, const TelemetrySample& sample);

// Standard IEEE 802.3 CRC-32 for validating RTC_NOINIT state across wakes.
uint32_t computeCrc32(const void* data, size_t len);

}  // namespace trmnl
