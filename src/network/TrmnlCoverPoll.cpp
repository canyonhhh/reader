#include "TrmnlCoverPoll.h"

#if FREEINK_DEVICE_X4

#include <Arduino.h>
#include <ArduinoJson.h>
#include <BatteryMonitor.h>
#include <BoardConfig.h>
#include <HalDisplay.h>
#include <HalGPIO.h>
#include <HalPowerManager.h>
#include <HalStorage.h>
#include <Logging.h>
#include <Memory.h>
#include <SPI.h>
#include <SecureHttpClient.h>
#include <WiFi.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <mbedtls/pkcs5.h>

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <string>

#include "TrmnlCoverCodec.h"
#include "WifiCredentialStore.h"

namespace trmnl {
namespace {

static_assert(WIFI_AUTH_WPA_PSK == 2 && WIFI_AUTH_WPA2_PSK == 3 && WIFI_AUTH_WPA_WPA2_PSK == 4,
              "canUsePrecomputedPsk() assumes ESP-IDF wifi_auth_mode_t enum numbering");

constexpr uint32_t RTC_STATE_MAGIC = 0x54524D4Eu;  // "TRMN"
constexpr uint16_t RTC_STATE_VERSION = 3;

constexpr uint16_t FLAG_INVERT_OUTPUT = 1u << 0;
constexpr uint16_t FLAG_INSECURE_TLS = 1u << 1;

constexpr uint8_t WIFI_FLAG_FAST_HIT = 1u << 0;
constexpr uint8_t WIFI_FLAG_USED_PSK = 1u << 1;

constexpr char DEVICE_MODEL[] = "xteink_x4";
constexpr size_t MAX_CONFIG_FILE_BYTES = 2048;
constexpr size_t MAX_JSON_RESPONSE_BYTES = 4096;
constexpr size_t ENDPOINT_URL_BYTES = 256;
constexpr size_t REQUEST_URL_BYTES = 448;
constexpr uint32_t DEFAULT_SLEEP_SEC = 1800;
constexpr uint32_t DEFAULT_MIN_SLEEP_SEC = 60;
constexpr uint32_t DEFAULT_MAX_SLEEP_SEC = 43200;
constexpr uint8_t DEFAULT_MIN_BATTERY_PERCENT = 15;
constexpr uint8_t DEFAULT_MAX_FAILURES = 6;
constexpr unsigned long WIFI_FAST_TIMEOUT_MS = 3500;
constexpr unsigned long WIFI_FULL_TIMEOUT_MS = 6000;
constexpr uint32_t HTTP_TIMEOUT_MS = 8000;
constexpr uint32_t LOG_POST_TIMEOUT_MS = 2500;
constexpr uint64_t EPD_LIGHT_SLEEP_SLICE_US = 250ULL * 1000ULL;

struct TrmnlRtcState {
  uint32_t magic;
  uint16_t version;
  uint16_t flags;

  char url[192];
  char apiKey[64];
  char ssid[33];
  char password[65];
  char lastFilename[96];

  uint8_t pmk[32];
  uint8_t bssid[6];
  uint8_t channel;
  uint8_t wifiCacheValid;

  uint8_t pmkValid;
  uint8_t authMode;
  uint8_t lastWifiFlags;
  uint8_t lastLightSleepSlices;

  uint8_t localIp[4];
  uint8_t gateway[4];
  uint8_t subnet[4];
  uint8_t dnsIp[4];

  uint8_t displayController;
  uint8_t displayControllerVariant;
  int8_t lastRssi;
  uint8_t consecutiveFailures;

  uint8_t minBatteryPercent;
  uint8_t maxFailures;
  uint8_t fullRefreshEvery;
  uint8_t reserved;

  uint16_t lastWakeMs;
  uint16_t lastWifiMs;
  uint16_t lastHttpMs;
  uint16_t lastDispMs;

  uint16_t displayUpdateCount;
  uint16_t startBatteryMv;
  uint16_t lastBatteryMv;
  uint16_t reserved2;

  uint32_t defaultSleepSec;
  uint32_t minSleepSec;
  uint32_t maxSleepSec;
  uint32_t lastSleepSec;

  uint32_t wakeCount;
  uint32_t totalAwakeMs;
  uint32_t totalSleepSec;

  uint32_t crc32;
};

static_assert(sizeof(TrmnlRtcState) <= 640, "Keep TRMNL RTC state compact within ESP32-C3 8 KB RTC SRAM");

// Survives deep sleep while X4 GPIO13 stays latched HIGH; guarded by magic + CRC32.
RTC_NOINIT_ATTR TrmnlRtcState rtcState;

// Active only during a single battery-powered e-ink refresh in runTimerWake().
uint8_t gRefreshLightSleepSlices = 0;

uint32_t computeStateCrc(const TrmnlRtcState& state) { return computeCrc32(&state, offsetof(TrmnlRtcState, crc32)); }

bool isRtcStateValid() {
  return rtcState.magic == RTC_STATE_MAGIC && rtcState.version == RTC_STATE_VERSION &&
         rtcState.crc32 == computeStateCrc(rtcState);
}

void commitRtcState() {
  rtcState.magic = RTC_STATE_MAGIC;
  rtcState.version = RTC_STATE_VERSION;
  rtcState.crc32 = computeStateCrc(rtcState);
}

void clearRtcState() {
  rtcState.magic = 0;
  rtcState.crc32 = 0;
}

void copyTruncated(char* dst, size_t dstSize, const char* src) {
  if (!dst || dstSize == 0) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  const size_t n = std::min(std::strlen(src), dstSize - 1u);
  std::memcpy(dst, src, n);
  dst[n] = '\0';
}

void saveIpBytes(uint8_t dst[4], const IPAddress& ip) {
  dst[0] = ip[0];
  dst[1] = ip[1];
  dst[2] = ip[2];
  dst[3] = ip[3];
}

IPAddress loadIpBytes(const uint8_t src[4]) { return IPAddress(src[0], src[1], src[2], src[3]); }

bool isNonZeroIp(const uint8_t ip[4]) { return (ip[0] | ip[1] | ip[2] | ip[3]) != 0; }

// Take a 3-sample median ADC reading before radio/display load to reject isolated spikes.
uint16_t readCleanBatteryMv(const BatteryMonitor& battery) {
  uint16_t a = battery.readMillivolts();
  uint16_t b = battery.readMillivolts();
  uint16_t c = battery.readMillivolts();
  if (a > b) std::swap(a, b);
  return c < a ? a : (c > b ? b : c);
}

bool isPowerButtonPressedNow() {
  const int8_t pin = BoardConfig::ACTIVE.input.power;
  if (pin < 0) return false;
  const bool activeHigh = BoardConfig::ACTIVE.input.powerActiveHigh;
  pinMode(pin, activeHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
  return digitalRead(pin) == (activeHigh ? HIGH : LOW);
}

const char* authModeName(uint8_t authMode) {
  switch (static_cast<wifi_auth_mode_t>(authMode)) {
    case WIFI_AUTH_OPEN:
      return "OPEN";
    case WIFI_AUTH_WEP:
      return "WEP";
    case WIFI_AUTH_WPA_PSK:
      return "WPA_PSK";
    case WIFI_AUTH_WPA2_PSK:
      return "WPA2_PSK";
    case WIFI_AUTH_WPA_WPA2_PSK:
      return "WPA_WPA2_PSK";
    case WIFI_AUTH_WPA3_PSK:
      return "WPA3_PSK";
    case WIFI_AUTH_WPA2_WPA3_PSK:
      return "WPA2_WPA3_PSK";
    default:
      return "OTHER";
  }
}

uint16_t clampMs16(unsigned long ms) { return static_cast<uint16_t>(std::min<unsigned long>(ms, UINT16_MAX)); }

bool deriveWifiPmk(const char* ssid, const char* passphrase, uint8_t outPmk[32]) {
  const size_t ssidLen = std::strlen(ssid);
  const size_t passLen = std::strlen(passphrase);
  if (ssidLen == 0 || passLen < 8 || passLen > 63) return false;
  return mbedtls_pkcs5_pbkdf2_hmac_ext(MBEDTLS_MD_SHA1, reinterpret_cast<const unsigned char*>(passphrase), passLen,
                                       reinterpret_cast<const unsigned char*>(ssid), ssidLen, 4096, 32, outPmk) == 0;
}

bool lightSleepWhileEpdBusy(int8_t busyPin, uint8_t busyLevel) {
  bool slept = false;
  const bool handled =
      HalPowerManager::lightSleepUntilPinInactive(busyPin, busyLevel, EPD_LIGHT_SLEEP_SLICE_US, &slept);
  if (slept && gRefreshLightSleepSlices < 255) {
    ++gRefreshLightSleepSlices;
  }
  return handled;
}

void snapshotActiveWifi(TrmnlRtcState& state) {
  if (WiFi.status() != WL_CONNECTED) return;
  const uint8_t* bssid = WiFi.BSSID();
  const int32_t ch = WiFi.channel();
  const IPAddress ip = WiFi.localIP();
  const IPAddress gw = WiFi.gatewayIP();
  const IPAddress sn = WiFi.subnetMask();
  const IPAddress dns = WiFi.dnsIP();
  if (!bssid || ch <= 0 || ch > 14 || ip == IPAddress(0, 0, 0, 0)) return;

  std::memcpy(state.bssid, bssid, sizeof(state.bssid));
  state.channel = static_cast<uint8_t>(ch);
  saveIpBytes(state.localIp, ip);
  saveIpBytes(state.gateway, gw);
  saveIpBytes(state.subnet, sn);
  saveIpBytes(state.dnsIp, dns);
  state.lastRssi = static_cast<int8_t>(std::clamp<int>(WiFi.RSSI(), -127, 0));

  wifi_ap_record_t apInfo{};
  if (esp_wifi_sta_get_ap_info(&apInfo) == ESP_OK) {
    state.authMode = static_cast<uint8_t>(apInfo.authmode);
  }
  state.wifiCacheValid = 1;
}

bool waitForWifiConnect(unsigned long timeoutMs) {
  const unsigned long deadline = millis() + timeoutMs;
  while (WiFi.status() != WL_CONNECTED && millis() < deadline) {
    if (isPowerButtonPressedNow()) return false;
    delay(5);
  }
  return WiFi.status() == WL_CONNECTED;
}

bool connectWifiFast(TrmnlRtcState& state, uint8_t& outFlags) {
  outFlags = 0;
  if (state.ssid[0] == '\0') {
    LOG_ERR("TRMNL", "No WiFi SSID configured");
    return false;
  }

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);

  const int8_t txPower = txPowerQuarterDbmForRssi(state.lastRssi, state.consecutiveFailures);
  if (txPower > 0) {
    esp_wifi_set_max_tx_power(txPower);
  }

  const char* pass = state.password[0] != '\0' ? state.password : nullptr;

  // Fast path: skip channel scan, DHCP, and (on WPA/WPA2-PSK) 4096-iter PBKDF2
  // using the RTC-cached BSSID, channel, IP lease, and precomputed 64-hex PMK.
  if (state.wifiCacheValid && state.channel >= 1 && state.channel <= 14 && isNonZeroIp(state.localIp)) {
    char pskHex[65];
    const char* fastPass = pass;
    bool usingPsk = false;
    if (state.pmkValid && canUsePrecomputedPsk(state.authMode) &&
        bytesToLowerHex(state.pmk, sizeof(state.pmk), pskHex, sizeof(pskHex))) {
      fastPass = pskHex;
      usingPsk = true;
    }

    WiFi.config(loadIpBytes(state.localIp), loadIpBytes(state.gateway), loadIpBytes(state.subnet),
                isNonZeroIp(state.dnsIp) ? loadIpBytes(state.dnsIp) : loadIpBytes(state.gateway));
    WiFi.begin(state.ssid, fastPass, state.channel, state.bssid);
    if (waitForWifiConnect(WIFI_FAST_TIMEOUT_MS)) {
      WiFi.setSleep(false);
      snapshotActiveWifi(state);
      outFlags = static_cast<uint8_t>(WIFI_FLAG_FAST_HIT | (usingPsk ? WIFI_FLAG_USED_PSK : 0u));
      return true;
    }
    if (isPowerButtonPressedNow()) return false;
    LOG_INF("TRMNL", "Fast WiFi connect missed (ch=%u, psk=%d); falling back to scan + DHCP",
            static_cast<unsigned>(state.channel), usingPsk ? 1 : 0);
    WiFi.disconnect(false);
  }

  // Fallback path: restore full TX power, ASCII passphrase, and DHCP, then refresh RTC cache.
  if (txPower > 0) {
    esp_wifi_set_max_tx_power(78);  // 19.5 dBm default ceiling
  }
  WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  WiFi.setScanMethod(WIFI_FAST_SCAN);
  WiFi.begin(state.ssid, pass);
  if (!waitForWifiConnect(WIFI_FULL_TIMEOUT_MS)) {
    return false;
  }
  WiFi.setSleep(false);
  snapshotActiveWifi(state);
  return true;
}

void stopWifiNow() {
  if (WiFi.getMode() != WIFI_MODE_NULL) {
    WiFi.disconnect(false);
    WiFi.mode(WIFI_OFF);
  }
}

enum class PollOutcome : uint8_t {
  Unchanged,
  ImageReady,
  Failed,
  Aborted,
};

struct WakeMetrics {
  uint16_t wifiMs = 0;
  uint16_t httpMs = 0;
  uint16_t dispMs = 0;
  uint8_t wifiFlags = 0;
  uint8_t lightSleepSlices = 0;
  int httpStatus = 0;
};

void addDeviceIdentityHeaders(freeink::SecureHttpClient& http, const char* mac) {
  http.addHeader("ID", mac);
  http.addHeader("Model", DEVICE_MODEL);
  http.addHeader("FW-Version", CROSSPOINT_VERSION);
}

bool fetchBoundedJson(freeink::SecureHttpClient& http, JsonDocument& outDoc, int& outStatus, const char*& outErr) {
  std::string body;
  body.reserve(512);
  bool overflow = false;

  outStatus = http.GET(
      [&](const uint8_t* data, const size_t len) -> bool {
        if (body.size() + len > MAX_JSON_RESPONSE_BYTES) {
          overflow = true;
          return false;
        }
        body.append(reinterpret_cast<const char*>(data), len);
        return true;
      },
      []() -> bool { return isPowerButtonPressedNow(); });

  if (http.aborted() || isPowerButtonPressedNow()) {
    outErr = "aborted";
    return false;
  }
  if (outStatus != 200) {
    outErr = "http_status";
    return false;
  }
  if (!http.responseComplete() || overflow) {
    outStatus = -2;
    outErr = overflow ? "json_overflow" : "json_truncated";
    return false;
  }

  outDoc.clear();
  const DeserializationError err = deserializeJson(outDoc, body);
  if (err) {
    outStatus = -3;
    outErr = "json_parse";
    LOG_ERR("TRMNL", "JSON parse failed: %s", err.c_str());
    return false;
  }
  return true;
}

bool runDeviceSetup(freeink::SecureHttpClient& http, const char* mac, int& outStatus, const char*& outErr) {
  auto setupUrl = makeUniqueNoThrow<char[]>(ENDPOINT_URL_BYTES);
  if (!setupUrl) {
    outStatus = -5;
    outErr = "url_oom";
    return false;
  }
  if (buildEndpointUrl(setupUrl.get(), ENDPOINT_URL_BYTES, rtcState.url, "/api/setup") == 0) {
    outErr = "setup_url";
    return false;
  }

  const bool began = http.begin(setupUrl.get());
  setupUrl.reset();
  if (!began) {
    outErr = "setup_begin";
    return false;
  }
  addDeviceIdentityHeaders(http, mac);
  http.addHeader("Accept", "application/json");

  JsonDocument doc;
  if (!fetchBoundedJson(http, doc, outStatus, outErr)) {
    LOG_ERR("TRMNL", "/api/setup failed (http=%d, err=%s)", outStatus, outErr);
    return false;
  }

  const int apiStatus = doc["status"] | 0;
  if (apiStatus >= 400) {
    outStatus = apiStatus;
    outErr = "setup_api_status";
    LOG_ERR("TRMNL", "/api/setup returned status=%d", apiStatus);
    return false;
  }

  const char* key = doc["api_key"] | "";
  const size_t keyLen = std::strlen(key);
  if (keyLen == 0) {
    LOG_INF("TRMNL", "/api/setup returned empty api_key (device may already be registered)");
    return true;
  }
  if (keyLen >= sizeof(rtcState.apiKey)) {
    outStatus = -4;
    outErr = "api_key_too_long";
    LOG_ERR("TRMNL", "/api/setup api_key too long (%u bytes)", static_cast<unsigned>(keyLen));
    return false;
  }

  copyTruncated(rtcState.apiKey, sizeof(rtcState.apiKey), key);
  LOG_INF("TRMNL", "/api/setup provisioned api_key (friendly_id=%s)", doc["friendly_id"] | "");
  return true;
}

struct DisplayPlan {
  uint32_t nextSleepSec = DEFAULT_SLEEP_SEC;
  uint32_t imageTimeoutSec = 0;
  bool resetFirmware = false;
  char filename[sizeof(rtcState.lastFilename)] = {};
  std::string resolvedImageUrl;
};

PollOutcome fetchDisplayPlan(freeink::SecureHttpClient& http, const char* mac, const uint16_t batteryMv,
                             const uint16_t batteryPct, DisplayPlan& outPlan, int& outStatus, const char*& outErr) {
  outPlan = DisplayPlan{};
  outPlan.nextSleepSec = rtcState.defaultSleepSec;

  auto displayEndpoint = makeUniqueNoThrow<char[]>(ENDPOINT_URL_BYTES);
  auto requestUrl = makeUniqueNoThrow<char[]>(REQUEST_URL_BYTES);
  if (!displayEndpoint || !requestUrl) {
    outStatus = -5;
    outErr = "url_oom";
    return PollOutcome::Failed;
  }
  if (buildEndpointUrl(displayEndpoint.get(), ENDPOINT_URL_BYTES, rtcState.url, "/api/display") == 0) {
    outErr = "display_url";
    return PollOutcome::Failed;
  }

  const TelemetrySample sample{
      batteryMv,
      static_cast<uint8_t>(std::min<uint16_t>(batteryPct, 100u)),
      rtcState.lastRssi,
      rtcState.lastWakeMs,
      rtcState.lastWifiMs,
      rtcState.lastHttpMs,
      rtcState.lastDispMs,
      rtcState.wakeCount,
      rtcState.consecutiveFailures,
      rtcState.authMode,
      static_cast<uint8_t>((rtcState.lastWifiFlags & WIFI_FLAG_FAST_HIT) != 0 ? 1u : 0u),
      static_cast<uint8_t>((rtcState.lastWifiFlags & WIFI_FLAG_USED_PSK) != 0 ? 1u : 0u),
      rtcState.lastLightSleepSlices,
      rtcState.totalAwakeMs,
      rtcState.totalSleepSec,
  };
  if (buildTelemetryUrl(requestUrl.get(), REQUEST_URL_BYTES, displayEndpoint.get(), sample) == 0) {
    outErr = "display_url";
    return PollOutcome::Failed;
  }

  const bool began = http.begin(requestUrl.get());
  requestUrl.reset();
  if (!began) {
    outErr = "display_begin";
    return PollOutcome::Failed;
  }

  char voltHeader[16];
  std::snprintf(voltHeader, sizeof(voltHeader), "%.2f", static_cast<double>(batteryMv) / 1000.0);
  char pctHeader[8];
  std::snprintf(pctHeader, sizeof(pctHeader), "%u", static_cast<unsigned>(std::min<uint16_t>(batteryPct, 100u)));
  char rssiHeader[12];
  std::snprintf(rssiHeader, sizeof(rssiHeader), "%d", static_cast<int>(rtcState.lastRssi));
  char refreshHeader[16];
  std::snprintf(refreshHeader, sizeof(refreshHeader), "%lu", static_cast<unsigned long>(rtcState.lastSleepSec));

  addDeviceIdentityHeaders(http, mac);
  if (rtcState.apiKey[0] != '\0') {
    http.addHeader("Access-Token", rtcState.apiKey);
  }
  http.addHeader("Battery-Voltage", voltHeader);
  http.addHeader("Percent-Charged", pctHeader);
  http.addHeader("RSSI", rssiHeader);
  http.addHeader("Refresh-Rate", refreshHeader);
  http.addHeader("Width", "800");
  http.addHeader("Height", "480");
  http.addHeader("Update-Source", "timer");
  http.addHeader("Accept", "application/json");

  JsonDocument displayDoc;
  if (!fetchBoundedJson(http, displayDoc, outStatus, outErr)) {
    if (isPowerButtonPressedNow()) {
      return PollOutcome::Aborted;
    }
    LOG_ERR("TRMNL", "/api/display failed (http=%d, err=%s)", outStatus, outErr);
    return PollOutcome::Failed;
  }

  // Handle reset_firmware before apiStatus >= 400 so revoked-key error payloads still clear RTC state.
  outPlan.resetFirmware = displayDoc["reset_firmware"] | false;
  if (outPlan.resetFirmware) {
    LOG_INF("TRMNL", "Server requested reset_firmware; clearing RTC api_key and filename");
    rtcState.apiKey[0] = '\0';
    rtcState.lastFilename[0] = '\0';
  }

  const int apiStatus = displayDoc["status"] | 0;
  if (apiStatus >= 400) {
    outStatus = apiStatus;
    outErr = "display_api_status";
    LOG_ERR("TRMNL", "/api/display returned status=%d", apiStatus);
    return PollOutcome::Failed;
  }

  const uint32_t serverRefresh = displayDoc["refresh_rate"] | 0u;
  if (serverRefresh > 0) {
    outPlan.nextSleepSec = clampSleepSeconds(serverRefresh, rtcState.minSleepSec, rtcState.maxSleepSec);
  }

  if (displayDoc["update_firmware"] | false) {
    LOG_INF("TRMNL", "Server requested firmware update (%s); OTA skipped on timer wake",
            displayDoc["firmware_url"] | "");
  }

  const char* filename = displayDoc["filename"] | "";
  const size_t filenameLen = std::strlen(filename);
  const bool filenameCacheable = filenameLen > 0 && filenameLen < sizeof(outPlan.filename);
  if (filenameCacheable) {
    copyTruncated(outPlan.filename, sizeof(outPlan.filename), filename);
  }

  if (!outPlan.resetFirmware && filenameCacheable && std::strcmp(outPlan.filename, rtcState.lastFilename) == 0) {
    return PollOutcome::Unchanged;
  }

  const char* rawImageUrl = displayDoc["image_url"] | "";
  outPlan.imageTimeoutSec = displayDoc["image_url_timeout"] | 0u;
  if (rawImageUrl[0] == '\0') {
    if (outPlan.resetFirmware) {
      return PollOutcome::Unchanged;
    }
    outStatus = -4;
    outErr = "missing_image_url";
    LOG_ERR("TRMNL", "/api/display omitted image_url");
    return PollOutcome::Failed;
  }

  if (!freeink::SecureHttpClient::resolveUrl(displayEndpoint.get(), rawImageUrl, outPlan.resolvedImageUrl)) {
    outStatus = -4;
    outErr = "image_url_resolve";
    LOG_ERR("TRMNL", "Could not resolve image_url: %s", rawImageUrl);
    return PollOutcome::Failed;
  }
  return PollOutcome::ImageReady;
}

PollOutcome downloadCoverImage(freeink::SecureHttpClient& http, const std::string& imageUrl,
                               const uint32_t imageTimeoutSec, std::unique_ptr<uint8_t[]>& outFrameBuf,
                               size_t& outDownloadedBytes, int& outStatus, const char*& outErr) {
  const uint32_t imgTimeoutMs =
      imageTimeoutSec > 0 ? std::clamp<uint32_t>(imageTimeoutSec, 2u, 30u) * 1000u : HTTP_TIMEOUT_MS;
  http.setTimeout(imgTimeoutMs);

  if (!http.begin(imageUrl)) {
    outStatus = -4;
    outErr = "image_begin";
    return PollOutcome::Failed;
  }

  CoverStreamDecoder decoder;
  http.addHeader("Accept", "image/bmp");

  bool decoderStarted = false;
  bool frameOom = false;
  bool decodeOk = true;
  outStatus = http.GET(
      [&](const uint8_t* data, const size_t len) -> bool {
        if (http.getStatus() != 200) {
          return false;
        }
        // Defer the 48 KB framebuffer allocation until headers and any cross-origin TLS handshake succeed.
        if (!decoderStarted) {
          outFrameBuf = makeUniqueNoThrow<uint8_t[]>(FRAME_BYTES);
          if (!outFrameBuf) {
            frameOom = true;
            return false;
          }
          decoder.begin(outFrameBuf.get(), FRAME_BYTES, (rtcState.flags & FLAG_INVERT_OUTPUT) != 0);
          decoderStarted = true;
        }
        outDownloadedBytes += len;
        if (!decoder.feed(data, len)) {
          decodeOk = false;
          return false;
        }
        return true;
      },
      []() -> bool { return isPowerButtonPressedNow(); });

  if (http.aborted() || isPowerButtonPressedNow()) {
    outFrameBuf.reset();
    return PollOutcome::Aborted;
  }
  if (outStatus != 200) {
    outErr = "image_http_status";
    LOG_ERR("TRMNL", "Image fetch failed (http=%d)", outStatus);
    outFrameBuf.reset();
    return PollOutcome::Failed;
  }
  if (frameOom) {
    outStatus = -5;
    outErr = "frame_oom";
    LOG_ERR("TRMNL", "OOM allocating %u-byte frame buffer", static_cast<unsigned>(FRAME_BYTES));
    outFrameBuf.reset();
    return PollOutcome::Failed;
  }
  if (!decodeOk || !http.responseComplete() || !decoderStarted || !decoder.finish()) {
    outStatus = -6;
    // Check decodeOk first: returning false from onData also leaves responseComplete() false.
    outErr = !decodeOk ? "image_decode" : (!http.responseComplete() ? "image_truncated" : "image_decode");
    LOG_ERR("TRMNL", "Image decode failed (%s, %u bytes)", outErr, static_cast<unsigned>(outDownloadedBytes));
    outFrameBuf.reset();
    return PollOutcome::Failed;
  }
  return PollOutcome::ImageReady;
}

void sendFailureLog(freeink::SecureHttpClient& http, const char* mac, const char* reason, const int failedStatus,
                    const uint16_t batteryMv) {
  if (rtcState.apiKey[0] == '\0' || rtcState.url[0] == '\0' || isPowerButtonPressedNow()) {
    return;
  }

  auto logUrl = makeUniqueNoThrow<char[]>(ENDPOINT_URL_BYTES);
  if (!logUrl || buildEndpointUrl(logUrl.get(), ENDPOINT_URL_BYTES, rtcState.url, "/api/log") == 0) {
    return;
  }

  http.setTimeout(LOG_POST_TIMEOUT_MS);
  const bool began = http.begin(logUrl.get());
  logUrl.reset();
  if (!began) {
    return;
  }

  JsonDocument doc;
  JsonObject entry = doc["logs"].to<JsonArray>().add<JsonObject>();
  entry["message"] = reason;
  entry["http_status"] = failedStatus;
  entry["wake_count"] = rtcState.wakeCount;
  entry["consecutive_failures"] = static_cast<uint32_t>(rtcState.consecutiveFailures) + 1u;
  entry["battery_mv"] = batteryMv;
  entry["rssi"] = static_cast<int>(rtcState.lastRssi);

  std::string payload;
  payload.reserve(192);
  serializeJson(doc, payload);
  doc.clear();

  addDeviceIdentityHeaders(http, mac);
  http.addHeader("Access-Token", rtcState.apiKey);
  http.addHeader("Content-Type", "application/json");
  const int postStatus = http.sendRequest(
      "POST", reinterpret_cast<const uint8_t*>(payload.data()), payload.size(),
      [](const uint8_t*, size_t) -> bool { return true; }, []() -> bool { return isPowerButtonPressedNow(); });
  LOG_INF("TRMNL", "POST /api/log (%s) -> %d", reason, postStatus);
}

void finishWakeAndSleep(HalGPIO& gpio, HalPowerManager& powerManager, const unsigned long wakeStartMs,
                        const uint32_t nextSleepSec, const bool hardPowerOff, const WakeMetrics& metrics) {
  const unsigned long elapsed = millis() - wakeStartMs;
  rtcState.lastWakeMs = clampMs16(elapsed);
  rtcState.lastWifiMs = metrics.wifiMs;
  rtcState.lastHttpMs = metrics.httpMs;
  rtcState.lastDispMs = metrics.dispMs;
  rtcState.lastWifiFlags = metrics.wifiFlags;
  rtcState.lastLightSleepSlices = metrics.lightSleepSlices;
  rtcState.totalAwakeMs += static_cast<uint32_t>(elapsed);

  if (isPowerButtonPressedNow()) {
    LOG_INF("TRMNL", "Power button pressed during timer wake; booting normally");
    commitRtcState();
    return;
  }

  if (hardPowerOff) {
    LOG_INF("TRMNL", "Cutting battery latch (hard power-off)");
    clearRtcState();
    powerManager.startDeepSleep(gpio);
    return;
  }

  rtcState.lastSleepSec = nextSleepSec;
  rtcState.totalSleepSec += nextSleepSec;
  commitRtcState();
  LOG_INF("TRMNL",
          "Wake #%lu done in %u ms (wifi=%u http=%u disp=%u ls=%u fast=%u psk=%u auth=%s http=%d); sleeping %lu s "
          "(mv=%u start=%u awake=%lu ms sleep=%lu s)",
          static_cast<unsigned long>(rtcState.wakeCount), static_cast<unsigned>(rtcState.lastWakeMs),
          static_cast<unsigned>(metrics.wifiMs), static_cast<unsigned>(metrics.httpMs),
          static_cast<unsigned>(metrics.dispMs), static_cast<unsigned>(metrics.lightSleepSlices),
          static_cast<unsigned>((metrics.wifiFlags & WIFI_FLAG_FAST_HIT) != 0),
          static_cast<unsigned>((metrics.wifiFlags & WIFI_FLAG_USED_PSK) != 0), authModeName(rtcState.authMode),
          metrics.httpStatus, static_cast<unsigned long>(nextSleepSec), static_cast<unsigned>(rtcState.lastBatteryMv),
          static_cast<unsigned>(rtcState.startBatteryMv), static_cast<unsigned long>(rtcState.totalAwakeMs),
          static_cast<unsigned long>(rtcState.totalSleepSec));
  powerManager.startTimerDeepSleep(gpio, nextSleepSec, /*parkSdBus=*/false);
}

}  // namespace

bool hasPendingTimerWake() {
  return esp_reset_reason() == ESP_RST_DEEPSLEEP && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER &&
         isRtcStateValid();
}

uint32_t prepareForSleep(HalGPIO& gpio) {
  if (!gpio.deviceIsX4()) {
    clearRtcState();
    return 0;
  }

  std::string raw;
  if (!Storage.exists(CONFIG_PATH) || !Storage.readFileToString("TRMNL", CONFIG_PATH, MAX_CONFIG_FILE_BYTES, raw)) {
    clearRtcState();
    return 0;
  }

  JsonDocument doc;
  const DeserializationError err = deserializeJson(doc, raw);
  if (err) {
    LOG_ERR("TRMNL", "Invalid %s: %s", CONFIG_PATH, err.c_str());
    clearRtcState();
    return 0;
  }

  if (!(doc["enabled"] | false)) {
    clearRtcState();
    return 0;
  }

  const bool hadValidState = isRtcStateValid();
  auto next = makeUniqueNoThrow<TrmnlRtcState>();
  if (!next) {
    LOG_ERR("TRMNL", "OOM preparing RTC state");
    clearRtcState();
    return 0;
  }
  if (hadValidState) {
    *next = rtcState;
  }

  const char* cfgUrl = doc["url"] | "";
  const char* cfgApiKey = doc["api_key"] | "";
  const char* cfgSsid = doc["ssid"] | "";
  const char* cfgPass = doc["password"] | "";

  // Fall back to CrossPoint's saved WiFi credentials when ssid is omitted from trmnl.json.
  std::string resolvedSsid = cfgSsid;
  std::string resolvedPass = cfgPass;
  if (resolvedSsid.empty()) {
    WIFI_STORE.loadFromFile();
    const std::string lastSsid = WIFI_STORE.getLastConnectedSsid();
    if (!lastSsid.empty()) {
      if (const auto cred = WIFI_STORE.findCredential(lastSsid)) {
        resolvedSsid = cred->ssid;
        resolvedPass = cred->password;
      }
    }
    if (resolvedSsid.empty() && WIFI_STORE.getCredentialCount() > 0) {
      if (const auto cred = WIFI_STORE.getCredentialAt(0)) {
        resolvedSsid = cred->ssid;
        resolvedPass = cred->password;
      }
    }
  }

  // Empty URL is allowed for zero-WiFi ADC quiescent-drain soak testing.
  if (cfgUrl[0] != '\0' && resolvedSsid.empty()) {
    LOG_ERR("TRMNL", "No WiFi SSID in %s or WIFI_STORE; falling back to normal power-off", CONFIG_PATH);
    clearRtcState();
    return 0;
  }

  const bool urlChanged = !hadValidState || std::strcmp(next->url, cfgUrl) != 0;
  const bool ssidChanged = !hadValidState || std::strcmp(next->ssid, resolvedSsid.c_str()) != 0 ||
                           std::strcmp(next->password, resolvedPass.c_str()) != 0;

  copyTruncated(next->url, sizeof(next->url), cfgUrl);
  if (cfgApiKey[0] != '\0') {
    copyTruncated(next->apiKey, sizeof(next->apiKey), cfgApiKey);
  } else if (urlChanged) {
    // Keep an api_key provisioned by /api/setup across sleep cycles for the same server URL.
    next->apiKey[0] = '\0';
  }
  copyTruncated(next->ssid, sizeof(next->ssid), resolvedSsid.c_str());
  copyTruncated(next->password, sizeof(next->password), resolvedPass.c_str());

  // CrossPoint paints its own sleep screen right before prepareForSleep(), so the next timer wake
  // must re-draw the TRMNL cover even if the server's filename has not changed since before waking.
  next->lastFilename[0] = '\0';
  if (ssidChanged) {
    next->wifiCacheValid = 0;
    next->pmkValid = 0;
    next->authMode = 0;
    next->lastRssi = 0;
  }

  // Derive the 32-byte WPA2 PMK once before sleeping so timer wakes skip 4096-iter PBKDF2-SHA1.
  if (!next->pmkValid && next->ssid[0] != '\0' && next->password[0] != '\0') {
    next->pmkValid = deriveWifiPmk(next->ssid, next->password, next->pmk) ? 1 : 0;
  }

  uint16_t flags = 0;
  if (doc["invert"] | false) flags |= FLAG_INVERT_OUTPUT;
  if (doc["insecure_tls"] | true) flags |= FLAG_INSECURE_TLS;
  next->flags = flags;

  next->minSleepSec =
      clampSleepSeconds(doc["min_sleep_sec"] | DEFAULT_MIN_SLEEP_SEC, ABS_MIN_SLEEP_SEC, ABS_MAX_SLEEP_SEC);
  next->maxSleepSec =
      clampSleepSeconds(doc["max_sleep_sec"] | DEFAULT_MAX_SLEEP_SEC, next->minSleepSec, ABS_MAX_SLEEP_SEC);
  next->defaultSleepSec =
      clampSleepSeconds(doc["default_sleep_sec"] | DEFAULT_SLEEP_SEC, next->minSleepSec, next->maxSleepSec);
  const uint32_t initialSleepSec =
      clampSleepSeconds(doc["initial_sleep_sec"] | next->defaultSleepSec, next->minSleepSec, next->maxSleepSec);

  const uint32_t minBat = doc["min_battery_percent"] | DEFAULT_MIN_BATTERY_PERCENT;
  next->minBatteryPercent = static_cast<uint8_t>(std::min<uint32_t>(minBat, 95u));
  const uint32_t maxFail = doc["max_failures"] | DEFAULT_MAX_FAILURES;
  next->maxFailures = static_cast<uint8_t>(std::clamp<uint32_t>(maxFail, 1u, 30u));
  const uint32_t fullEvery = doc["full_refresh_every"] | DEFAULT_FULL_REFRESH_EVERY;
  next->fullRefreshEvery = static_cast<uint8_t>(std::min<uint32_t>(fullEvery, 255u));

  next->displayController = static_cast<uint8_t>(BoardConfig::ACTIVE.displayController);
  next->displayControllerVariant = BoardConfig::ACTIVE.displayControllerVariant;
  next->consecutiveFailures = 0;

  snapshotActiveWifi(*next);

  const BatteryMonitor battery;
  const uint16_t mv = readCleanBatteryMv(battery);
  if (!hadValidState || next->startBatteryMv == 0) {
    next->startBatteryMv = mv;
  }
  next->lastBatteryMv = mv;
  next->lastSleepSec = initialSleepSec;

  rtcState = *next;
  commitRtcState();

  LOG_INF("TRMNL", "Armed timer deep sleep for %lu s (url=%s, mv=%u, pmk=%u, auth=%s, full_every=%u)",
          static_cast<unsigned long>(initialSleepSec), next->url[0] != '\0' ? next->url : "<soak-test>",
          static_cast<unsigned>(mv), static_cast<unsigned>(next->pmkValid), authModeName(next->authMode),
          static_cast<unsigned>(next->fullRefreshEvery));
  return initialSleepSec;
}

void runTimerWake(HalGPIO& gpio, HalPowerManager& powerManager, HalDisplay& display) {
  const unsigned long wakeStartMs = millis();

  // Keep BoardConfig pointed at X4 with the cached panel controller so 304 wakes never probe SPI.
  BoardConfig::selectDevice(BoardConfig::Board::XteinkX4);
  BoardConfig::ACTIVE.displayController = static_cast<BoardConfig::DisplayController>(rtcState.displayController);
  BoardConfig::ACTIVE.displayControllerVariant = rtcState.displayControllerVariant;
  pinMode(BAT_GPIO0, INPUT);
  pinMode(UART0_RXD, INPUT);

#ifdef ENABLE_SERIAL_LOG
  Serial.begin(115200);
#if LOG_SERIAL_HAS_TX_TIMEOUT
  logSerial.setTxTimeoutMs(1);
#endif
#endif

  ++rtcState.wakeCount;
  WakeMetrics metrics{};

  // Sample open-circuit battery voltage before enabling Wi-Fi or the display booster.
  const BatteryMonitor battery;
  const uint16_t batteryMv = readCleanBatteryMv(battery);
  uint16_t batteryPct = 0;
  const bool pctKnown = battery.readPercentageChecked(batteryPct);
  const bool usbConnected = gpio.isUsbConnected();
  rtcState.lastBatteryMv = batteryMv;

  if (pctKnown && batteryPct < rtcState.minBatteryPercent && !usbConnected) {
    LOG_INF("TRMNL", "Battery %u%% (%u mV) below %u%% floor; powering off", static_cast<unsigned>(batteryPct),
            static_cast<unsigned>(batteryMv), static_cast<unsigned>(rtcState.minBatteryPercent));
    finishWakeAndSleep(gpio, powerManager, wakeStartMs, 0, /*hardPowerOff=*/true, metrics);
    return;
  }

  // Soak-test mode (empty URL): zero Wi-Fi, zero SPI, pure quiescent drain measurement.
  if (rtcState.url[0] == '\0') {
    LOG_INF("TRMNL", "Soak wake #%lu: %u mV (%u%%), start=%u mV, total_sleep=%lu s",
            static_cast<unsigned long>(rtcState.wakeCount), static_cast<unsigned>(batteryMv),
            static_cast<unsigned>(batteryPct), static_cast<unsigned>(rtcState.startBatteryMv),
            static_cast<unsigned long>(rtcState.totalSleepSec));
    finishWakeAndSleep(gpio, powerManager, wakeStartMs, rtcState.defaultSleepSec, /*hardPowerOff=*/false, metrics);
    return;
  }

  // --- Phase 1: Fast Wi-Fi + standard TRMNL protocol (/api/setup, /api/display, image_url) ---
  int httpStatus = -1;
  PollOutcome outcome = PollOutcome::Failed;
  const char* failureReason = "wifi_connect";
  DisplayPlan plan{};
  plan.nextSleepSec = rtcState.defaultSleepSec;
  size_t downloadedBytes = 0;
  std::unique_ptr<uint8_t[]> frameBuf;

  const unsigned long wifiStartMs = millis();
  const bool wifiConnected = connectWifiFast(rtcState, metrics.wifiFlags);
  metrics.wifiMs = clampMs16(millis() - wifiStartMs);

  if (isPowerButtonPressedNow()) {
    outcome = PollOutcome::Aborted;
  } else if (wifiConnected) {
    const unsigned long httpStartMs = millis();
    const std::string macStr = WiFi.macAddress().c_str();
    const char* mac = macStr.c_str();

    auto http = makeUniqueNoThrow<freeink::SecureHttpClient>();
    if (!http) {
      httpStatus = -5;
      failureReason = "http_oom";
      LOG_ERR("TRMNL", "OOM allocating HTTP client");
    } else {
      if ((rtcState.flags & FLAG_INSECURE_TLS) != 0) {
        http->setInsecure();
      }
      http->setTimeout(HTTP_TIMEOUT_MS);
      http->setFollowRedirects(2);
      // Keep-alive avoids a second TCP+TLS handshake between /api/setup, /api/display,
      // and a same-origin image_url (or /api/log). Different origins reconnect automatically.
      http->setReuse(true);
      http->setUserAgent("CrossPoint-X4-TRMNL/" CROSSPOINT_VERSION);

      bool setupOk = true;
      if (rtcState.apiKey[0] == '\0') {
        setupOk = runDeviceSetup(*http, mac, httpStatus, failureReason);
        if (isPowerButtonPressedNow()) {
          outcome = PollOutcome::Aborted;
        }
      }

      if (setupOk && outcome != PollOutcome::Aborted) {
        outcome = fetchDisplayPlan(*http, mac, batteryMv, batteryPct, plan, httpStatus, failureReason);
        if (outcome == PollOutcome::ImageReady) {
          outcome = downloadCoverImage(*http, plan.resolvedImageUrl, plan.imageTimeoutSec, frameBuf, downloadedBytes,
                                       httpStatus, failureReason);
        }
      }

      if (outcome == PollOutcome::Failed) {
        sendFailureLog(*http, mac, failureReason, httpStatus, batteryMv);
      }
      http->end();
    }
    metrics.httpMs = clampMs16(millis() - httpStartMs);
  } else {
    LOG_ERR("TRMNL", "WiFi connection failed");
  }
  metrics.httpStatus = httpStatus;

  // Tear down Wi-Fi BEFORE initializing SPI or refreshing the e-ink display.
  stopWifiNow();

  if (isPowerButtonPressedNow()) {
    outcome = PollOutcome::Aborted;
  }

  // --- Phase 2: Act on response (radio is OFF) ---
  switch (outcome) {
    case PollOutcome::Aborted:
      frameBuf.reset();
      commitRtcState();
      return;

    case PollOutcome::Unchanged:
      rtcState.consecutiveFailures = 0;
      LOG_INF("TRMNL", "Filename unchanged (%s); skipping image download and display refresh",
              rtcState.lastFilename[0] != '\0' ? rtcState.lastFilename : "<reset>");
      finishWakeAndSleep(gpio, powerManager, wakeStartMs, plan.nextSleepSec, /*hardPowerOff=*/false, metrics);
      return;

    case PollOutcome::ImageReady: {
      const unsigned long dispStartMs = millis();
      // Wi-Fi is already OFF; drop CPU to 80 MHz and light-sleep through the e-ink busy wait on battery.
      HalPowerManager::TemporaryCpuFreq cpu80(80);
      struct BusyHookGuard {
        HalDisplay& disp;
        ~BusyHookGuard() { disp.setBusyWaitSliceHook(nullptr); }
      } hookGuard{display};

      gRefreshLightSleepSlices = 0;
      if (!usbConnected) {
        display.setBusyWaitSliceHook(lightSleepWhileEpdBusy);
      }

      // SD_CS (GPIO12) remains held HIGH from sleep, so SPI display traffic never selects the SD card.
      SPI.begin(EPD_SCLK, SPI_MISO, EPD_MOSI, EPD_CS);
      display.begin(/*seamless=*/true);

      uint8_t* fb = display.getFrameBuffer();
      if (fb != nullptr && frameBuf != nullptr) {
        std::memcpy(fb, frameBuf.get(), FRAME_BYTES);
        frameBuf.reset();

        const bool useFull = shouldUseFullRefresh(rtcState.displayUpdateCount, rtcState.fullRefreshEvery);
        const HalDisplay::RefreshMode refreshMode = useFull ? HalDisplay::FULL_REFRESH : HalDisplay::HALF_REFRESH;
        // Async refresh skips the redundant 96 KB post-refresh RAM rewrite before Deep Sleep Mode 2,
        // while waitRefreshComplete() uses lightSleepWhileEpdBusy() through the panel waveform.
        display.displayBufferAsync(refreshMode);
        display.waitRefreshComplete();
        display.deepSleep();
        // Close Arduino SPI before returning (especially if power-button abort continues into normal
        // setup(), where HalGPIO::begin() re-runs display detection and expects SPI.begin() to attach pins).
        SPI.end();
        metrics.dispMs = clampMs16(millis() - dispStartMs);
        metrics.lightSleepSlices = gRefreshLightSleepSlices;

        ++rtcState.displayUpdateCount;
        rtcState.consecutiveFailures = 0;
        if (!plan.resetFirmware) {
          copyTruncated(rtcState.lastFilename, sizeof(rtcState.lastFilename), plan.filename);
        }
        LOG_INF("TRMNL", "Updated cover (%u bytes, file=%s, %s refresh, %u ms, ls=%u)",
                static_cast<unsigned>(downloadedBytes), plan.filename[0] != '\0' ? plan.filename : "<none>",
                useFull ? "FULL" : "HALF", static_cast<unsigned>(metrics.dispMs),
                static_cast<unsigned>(metrics.lightSleepSlices));
        finishWakeAndSleep(gpio, powerManager, wakeStartMs, plan.nextSleepSec, /*hardPowerOff=*/false, metrics);
        return;
      }

      frameBuf.reset();
      display.deepSleep();
      SPI.end();
      metrics.dispMs = clampMs16(millis() - dispStartMs);
      LOG_ERR("TRMNL", "Display framebuffer unavailable");
      break;
    }

    case PollOutcome::Failed:
      frameBuf.reset();
      LOG_ERR("TRMNL", "Poll failed (%s, http=%d)", failureReason, httpStatus);
      break;
  }

  // --- Phase 3: Backoff and away-from-home hard cutoff ---
  if (rtcState.consecutiveFailures < 255) {
    ++rtcState.consecutiveFailures;
  }
  if (rtcState.consecutiveFailures >= 2) {
    // Drop cached BSSID/IP so the next attempt rescans and runs DHCP cleanly.
    rtcState.wifiCacheValid = 0;
  }

  const bool cutPower = !usbConnected && rtcState.consecutiveFailures >= rtcState.maxFailures;
  const uint32_t backoffSec = computeBackoffSleepSeconds(rtcState.defaultSleepSec, rtcState.minSleepSec,
                                                         rtcState.maxSleepSec, rtcState.consecutiveFailures);
  finishWakeAndSleep(gpio, powerManager, wakeStartMs, backoffSec, cutPower, metrics);
}

}  // namespace trmnl

#endif  // FREEINK_DEVICE_X4
