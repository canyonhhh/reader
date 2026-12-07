# Xteink X4 TRMNL Cover-Poll Prototype

Self-contained prototype that wakes the Xteink X4 on an RTC timer, speaks the
standard TRMNL device protocol (`/api/setup`, `/api/display`, image fetch, and
optional `/api/log`) directly to compatible servers such as `patina` or
`terminus`, refreshes the panel only when `filename` changes, and returns to
deep sleep for the server-specified `refresh_rate`.

## How It Minimizes Energy

1. **Zero-SD early-boot path (`src/main.cpp`, `src/network/TrmnlCoverPoll.cpp`)**:
   Timer wakeups branch at the top of `setup()` before `gpio.begin()`,
   `Storage.begin()`, fonts, themes, or plugins. All polling state (<= 640 bytes)
   lives in ESP32-C3 `RTC_NOINIT_ATTR` RAM guarded by magic + CRC-32.
2. **Glitch-free deep-sleep pad holds (`lib/hal/HalPowerManager.cpp`, `src/main.cpp`)**:
   Because ESP32-C3 resets `GPIO_OUT` to `0` on deep-sleep wake, re-arming holds
   without pre-loading output levels first would pulse `EPD_RST` (GPIO5), `SD_CS`
   (GPIO12), and `GPIO13` LOW on every unchanged/soak wake, waking the e-ink
   controller out of Deep Sleep Mode. `HalPowerManager::startTimerDeepSleep()` and
   `preloadPowerLatch()` pre-load `GPIO_OUT` + `OUTPUT` before releasing each hold,
   keeping `EPD_RST` HIGH (panel stays in deep sleep), `SD_CS` HIGH (SD stays in
   SPI standby), and `GPIO13` HIGH (battery MOSFET stays latched).
3. **Sub-second Wi-Fi with cached PMK**:
   Caches AP `BSSID`, `channel`, DHCP IPv4 lease, AP auth mode, and a
   pre-derived 32-byte WPA2 PMK in RTC RAM (skipping 4096-iteration software
   PBKDF2-SHA1 on WPA/WPA2-PSK wakes), polls Wi-Fi connect at 5 ms intervals,
   and lowers TX power when the previous wake's RSSI was strong.
4. **HTTP/TLS keep-alive + `filename` change skipping**:
   Reuses the TCP/TLS connection (`SecureHttpClient::setReuse(true)`) across
   `/api/setup`, `/api/display`, and same-origin `image_url` (or `/api/log`) so
   same-origin wakes pay one TLS handshake. When `/api/display` returns the same
   `filename` cached in RTC RAM, the X4 skips `GET image_url`, SPI init, and the
   e-ink refresh completely.
5. **Zero-heap streaming 1-bit BMP decode (`src/network/TrmnlCoverCodec.cpp`)**:
   When `filename` changes, `CoverStreamDecoder` decodes 1-bit uncompressed BMP
   images row by row directly into the 48,000-byte 1-bit framebuffer with zero
   extra heap allocation (compatible with `patina` and `terminus`, supporting
   bottom-up or top-down rows, either 2-color palette polarity, landscape
   `800x480`, and portrait `480x800` rotated to panel coordinates).
6. **Radio off + 80 MHz CPU + light-sleep e-ink refresh**:
   Closes wolfSSL and powers off Wi-Fi (`WiFi.mode(WIFI_OFF)`) *before*
   initializing SPI. During display updates, CPU drops to 80 MHz,
   `displayBufferAsync()` + `waitRefreshComplete()` skips the redundant 96 KB
   post-refresh RAM sync before Deep Sleep Mode 2, and updates use
   `HALF_REFRESH` by default with a periodic `FULL_REFRESH` every
   `full_refresh_every` updates (default 10). When running on battery (USB
   unplugged), `HalPowerManager::lightSleepUntilPinInactive()` puts ESP32-C3
   into light sleep on `EPD_BUSY` while keeping active power-latch and display
   pins driven.
7. **Self-protecting cutoffs**:
   - Below `min_battery_percent` (default 15%, on battery): cuts `GPIO13 = LOW`
     (true hardware power-off).
   - After `max_failures` consecutive failures (default 6, on battery, with
     exponential backoff): cuts `GPIO13 = LOW` so traveling away from home Wi-Fi
     cannot drain the battery.

## Device Configuration (`/.crosspoint/trmnl.json`)

Create `/.crosspoint/trmnl.json` on the X4's SD card. When absent or
`"enabled": false`, CrossPoint sleeps with its normal `GPIO13 = LOW` power-off.

```json
{
  "enabled": true,
  "url": "http://159.195.213.177:2300",
  "api_key": "optional-trmnl-access-token",
  "default_sleep_sec": 1800,
  "initial_sleep_sec": 60,
  "min_sleep_sec": 60,
  "max_sleep_sec": 43200,
  "min_battery_percent": 15,
  "max_failures": 6,
  "full_refresh_every": 10,
  "invert": false,
  "insecure_tls": true
}
```

- `url` is the server base URL (no trailing `/api/display` needed; trailing `/`
  is stripped automatically).
- `api_key` is sent as `Access-Token`. When omitted or empty, the X4 calls
  `GET {url}/api/setup` once and caches any returned `api_key` in RTC RAM across
  sleep cycles for the same `url`. Servers like `patina` return an empty
  `api_key` for an already-registered MAC unless a reset is requested, so
  configured keys are always preserved.
- `ssid` and `password` are optional; if omitted, CrossPoint uses the last
  connected network from `/.crosspoint/wifi.json`.
- `full_refresh_every` (default `10`, `1` = always full refresh, `0` = always
  half refresh) controls how often an image update performs a full ghost-clear
  refresh instead of a faster single-pass `HALF_REFRESH`.
- Setting `"url": ""` enables **zero-Wi-Fi soak mode** (timer wakes sample the
  battery ADC and log `mV` over serial without starting Wi-Fi or SPI).

## TRMNL Device Protocol

1. **Provisioning (only when no `api_key` is set)**:

```text
GET {url}/api/setup
ID: AA:BB:CC:DD:EE:FF
Model: xteink_x4
FW-Version: <version>
```

Reads `{api_key, friendly_id, status}`, caches any non-empty `api_key` in RTC
RAM, and proceeds to `/api/display`.

2. **Display poll (every timer wake)**:

```text
GET {url}/api/display?mv=3942&pct=78&rssi=-58&wake_ms=1380&wifi_ms=210&http_ms=95&disp_ms=1040&wakes=14&fail=0&auth=3&fast=1&psk=1&ls=4&awake_ms=12840&sleep_s=25200
Access-Token: <api_key>
ID: AA:BB:CC:DD:EE:FF
Model: xteink_x4
FW-Version: <version>
Battery-Voltage: 3.94
Percent-Charged: 78
RSSI: -58
Refresh-Rate: 1800
Width: 800
Height: 480
Update-Source: timer
```

Query parameters carry timing telemetry from the previous wake (harmlessly
ignored by servers that do not log them):
- `mv`, `pct`, `rssi`: current wake open-circuit battery voltage/percent and Wi-Fi RSSI.
- `wake_ms`, `wifi_ms`, `http_ms`, `disp_ms`: previous wake total and per-phase durations (ms).
- `wakes`, `fail`: total wake counter and consecutive failure counter.
- `auth`: ESP-IDF `wifi_auth_mode_t` code (`3` = WPA2_PSK, `6` = WPA3_PSK, `7` = WPA2_WPA3_PSK).
- `fast`, `psk`: `1` if the previous wake hit the cached BSSID/IP fast path and used the precomputed WPA2 PMK.
- `ls`: number of ESP32-C3 light-sleep slices entered during the previous display refresh.
- `awake_ms`, `sleep_s`: cumulative awake milliseconds and cumulative deep-sleep seconds since arming.

Response fields handled from `/api/display`:
- `refresh_rate`: next deep-sleep duration in seconds, clamped to `[min_sleep_sec, max_sleep_sec]`.
- `filename`: compared against the last displayed filename in RTC RAM; if unchanged, image fetch and panel refresh are skipped.
- `image_url` (and optional `image_url_timeout`): resolved against `{url}/api/display` and streamed as a 1-bit BMP into `CoverStreamDecoder`.
- `reset_firmware`: clears the RTC-cached `api_key` and `lastFilename` so the next wake runs `/api/setup`.
- `update_firmware` / `firmware_url`: logged (OTA is not performed during timer wakes).

3. **Failure reporting (best-effort)**:
   When a poll or decode fails while Wi-Fi is up and an `api_key` is available,
   the X4 sends `POST {url}/api/log` with `Access-Token` and
   `{"logs":[{"message":...,"http_status":...,"wake_count":...,"consecutive_failures":...,"battery_mv":...,"rssi":...}]}`.

## Hardware Verification Without an Ammeter

1. **Build & flash** (`pio run -e default -t upload`).
2. **Verify normal wake & sleep**:
   - Put `/.crosspoint/trmnl.json` with `url` set to your `patina` or `terminus`
     base URL, `"min_sleep_sec": 30`, and `"initial_sleep_sec": 30`, then press
     Sleep.
   - Confirm the X4 wakes after ~30 s, fetches `/api/display`, downloads and
     renders the 1-bit BMP cover, and returns to deep sleep.
   - Confirm a second wake with an unchanged `filename` skips `GET image_url`
     and skips refreshing the screen.
   - Press the power button during sleep and confirm CrossPoint boots normally
     and mounts the SD card (`GPIO12` hold released cleanly).
3. **Measure real battery impact remotely**:
   - Charge to ~80% (~3.95-4.05 V), let it run 48 hours, and inspect server logs
     for `mv` and `wake_ms`:
     - Unchanged wake: target ~700-1,500 ms.
     - Changed wake (1-bit BMP download + refresh): target ~2.5-3.5 s.
     - `mv` drop over 48 h: <= 10-15 mV indicates low SD standby (~150-300 uA,
       multi-month life); >= 50-100 mV indicates a high-idle SD card (try swapping
       cards or testing `"url": ""` with the SD card removed).
4. **Verify safety cutoffs**:
   - Unplug USB, temporarily set an unreachable SSID or stop the server with
     `"max_failures": 2`, and confirm the X4 backs off and then performs a hard
     `GPIO13 = LOW` power-off after 2 failures.
