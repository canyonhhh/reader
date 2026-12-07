#include "HalPowerManager.h"

#include <BoardConfig.h>
#include <Logging.h>
#include <PowerManager.h>
#include <SPI.h>
#include <WiFi.h>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <soc/soc_caps.h>

#include <cassert>

#include "HalGPIO.h"

#if FREEINK_DEVICE_EEGO_A4 || FREEINK_DEVICE_PICCO
#include <HalFrontlight.h>
#endif

#if FREEINK_DEVICE_PAPERMONO
#include <M5Pm1.h>
#endif

HalPowerManager powerManager;  // Singleton instance

// GPIO13 controls the X4 battery latch and the X3 SD power rail on the C3
// Xteink boards. Other boards use it for unrelated signals, including the
// X4 Pro display chip select.
static constexpr gpio_num_t XTEINK_C3_GPIO13 = GPIO_NUM_13;

#if FREEINK_DEVICE_X4
namespace {

// Drive a pin to `level` and latch its deep-sleep hold without ever releasing an
// existing hold onto ESP32-C3's post-sleep reset GPIO_OUT=0 state (which would
// pulse active-low pins like EPD_RST, SD_CS, or the battery latch LOW).
void holdPinGlitchFree(const int8_t pin, const uint8_t level) {
  if (pin < 0) return;
  const auto g = static_cast<gpio_num_t>(pin);
  gpio_set_level(g, level);
  gpio_set_direction(g, GPIO_MODE_OUTPUT);
  gpio_hold_dis(g);
  gpio_set_level(g, level);
  gpio_hold_en(g);
}

}  // namespace

void HalPowerManager::preloadPowerLatch() {
  for (const int8_t pin : {BoardConfig::ACTIVE.power.latch0, BoardConfig::ACTIVE.power.latch1}) {
    if (pin < 0 || BoardConfig::latchConflictsWithBus(pin)) continue;
    const auto g = static_cast<gpio_num_t>(pin);
    gpio_set_level(g, 1);
    gpio_set_direction(g, GPIO_MODE_OUTPUT);
  }
}

HalPowerManager::TemporaryCpuFreq::TemporaryCpuFreq(const uint32_t targetMhz) {
  origMhz = getCpuFrequencyMhz();
  if (targetMhz > 0 && origMhz > targetMhz && setCpuFrequencyMhz(targetMhz)) {
    changed = true;
  }
}

HalPowerManager::TemporaryCpuFreq::~TemporaryCpuFreq() {
  if (changed && origMhz > 0) {
    setCpuFrequencyMhz(origMhz);
  }
}

bool HalPowerManager::lightSleepUntilPinInactive(const int8_t busyPin, const uint8_t busyLevel,
                                                 const uint64_t timeoutUs, bool* slept) {
  if (slept != nullptr) {
    *slept = false;
  }
  if (busyPin < 0) {
    return false;
  }

  const auto& board = BoardConfig::ACTIVE;
  const int8_t pwrPin = board.input.power;
  const int pwrActiveLevel = board.input.powerActiveHigh ? HIGH : LOW;
  if (pwrPin >= 0) {
    pinMode(pwrPin, board.input.powerActiveHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
    if (digitalRead(pwrPin) == pwrActiveLevel) {
      return false;
    }
  }
  if (digitalRead(busyPin) != busyLevel) {
    return true;
  }

  // ESP32-C3 startup enables hardware GPIO sleep-switching (SLP_SEL=1, floating) on
  // all pins. Keep power latches and active display outputs driven across light sleep
  // so the battery MOSFET latch (e.g. X4 GPIO13) and EPD_RST never float mid-refresh.
  const int8_t keepPins[] = {
      board.power.latch0, board.power.latch1,        board.display.rst,  board.display.cs,
      board.display.dc,   board.display.powerEnable, board.display.sclk, board.display.mosi,
  };
  bool kept[sizeof(keepPins)] = {};
  for (size_t i = 0; i < sizeof(keepPins); ++i) {
    const int8_t pin = keepPins[i];
    if (pin < 0 || pin == busyPin || pin == pwrPin) continue;
    if ((i == 0 || i == 1) && BoardConfig::latchConflictsWithBus(pin)) continue;
    bool duplicate = false;
    for (size_t j = 0; j < i; ++j) {
      if (kept[j] && keepPins[j] == pin) {
        duplicate = true;
        break;
      }
    }
    if (duplicate) continue;
    gpio_sleep_sel_dis(static_cast<gpio_num_t>(pin));
    kept[i] = true;
  }

  const auto busyGpio = static_cast<gpio_num_t>(busyPin);
  gpio_wakeup_enable(busyGpio, busyLevel == HIGH ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
  if (pwrPin >= 0) {
    gpio_wakeup_enable(static_cast<gpio_num_t>(pwrPin),
                       board.input.powerActiveHigh ? GPIO_INTR_HIGH_LEVEL : GPIO_INTR_LOW_LEVEL);
  }
  esp_sleep_enable_gpio_wakeup();
  esp_sleep_enable_timer_wakeup(timeoutUs);

  const esp_err_t sleepErr = esp_light_sleep_start();

  gpio_wakeup_disable(busyGpio);
  gpio_set_intr_type(busyGpio, GPIO_INTR_DISABLE);
  if (pwrPin >= 0) {
    const auto pwrGpio = static_cast<gpio_num_t>(pwrPin);
    gpio_wakeup_disable(pwrGpio);
    gpio_set_intr_type(pwrGpio, GPIO_INTR_DISABLE);
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);

  for (size_t i = 0; i < sizeof(keepPins); ++i) {
    if (kept[i]) {
      gpio_sleep_sel_en(static_cast<gpio_num_t>(keepPins[i]));
    }
  }

  if (sleepErr == ESP_OK) {
    if (slept != nullptr) {
      *slept = true;
    }
    return true;
  }
  return false;
}
#endif  // FREEINK_DEVICE_X4

void HalPowerManager::begin() {
  if (BoardConfig::ACTIVE.batteryAdc >= 0) {
    pinMode(BoardConfig::ACTIVE.batteryAdc, INPUT);
  }
  // Board charger setup (Picco SGM41562: stock charge voltage and limits); a
  // no-op on boards without a configurable charger.
  if (BatteryMonitor::configureCharger()) LOG_INF("PWR", "Charger configured");
  normalFreq = getCpuFrequencyMhz();
  modeMutex = xSemaphoreCreateMutex();
  assert(modeMutex != nullptr);
}

void HalPowerManager::setPowerSaving(bool enabled) {
  if (normalFreq <= 0) {
    return;  // invalid state
  }

  auto wifiMode = WiFi.getMode();
  if (wifiMode != WIFI_MODE_NULL) {
    // Wifi is active, force disabling power saving
    enabled = false;
  }

  // Held across the check and the switch: a Lock taken in between would find full speed, do
  // nothing, and then run at LOW_POWER_FREQ until the next key press.
  xSemaphoreTake(modeMutex, portMAX_DELAY);
  const LockMode mode = currentLockMode;

  if (mode == None && enabled && !isLowPower) {
    LOG_DBG("PWR", "Going to low-power mode");
    if (!setCpuFrequencyMhz(LOW_POWER_FREQ)) {
      LOG_DBG("PWR", "Failed to set CPU frequency = %d MHz", LOW_POWER_FREQ);
      xSemaphoreGive(modeMutex);
      return;
    }
    isLowPower = true;

  } else if ((!enabled || mode != None) && isLowPower) {
    LOG_DBG("PWR", "Restoring normal CPU frequency");
    if (!setCpuFrequencyMhz(normalFreq)) {
      LOG_DBG("PWR", "Failed to set CPU frequency = %d MHz", normalFreq);
      xSemaphoreGive(modeMutex);
      return;
    }
    isLowPower = false;
  }

  // Otherwise, no change needed
  xSemaphoreGive(modeMutex);
}

void HalPowerManager::startDeepSleep(HalGPIO& gpio, const bool wakeOnHeldButton) const {
#if FREEINK_DEVICE_EEGO_A4 || FREEINK_DEVICE_PICCO
  // The frontlight driver and touch share I2C; turn the light off before touch
  // releases the bus. On Picco this also puts the TMA525C to sleep.
  Frontlight.setOn(false);
  gpio.prepareForDeepSleep();
#endif
#ifdef ENABLE_SERIAL_LOG
  // Tear down HWCDC so the host sees a clean disconnect and the peripheral
  // doesn't hold power domains that interfere with USB-powered GPIO wake.
  // logSerial is the raw HWCDC reference; Serial is the MySerialImpl proxy
  // (which doesn't expose end()).
  logSerial.end();
#endif

#if !SOC_PM_SUPPORT_EXT1_WAKEUP
  if (gpio.isXteinkDevice()) {
    // GPIO13 gates the battery MOSFET on both Xteink C3 boards; driving it low
    // is the battery power-off (the SDK wake source still handles USB power).
    // Release any surviving pad hold first: hold_en survives deep sleep via
    // the SDK's deepSleep() (esp_sleep_config_gpio_isolate +
    // gpio_deep_sleep_hold_en), and a held pad silently ignores the drive.
    gpio_hold_dis(XTEINK_C3_GPIO13);
    gpio_set_direction(XTEINK_C3_GPIO13, GPIO_MODE_OUTPUT);
    gpio_set_level(XTEINK_C3_GPIO13, 0);
    gpio_hold_en(XTEINK_C3_GPIO13);
  }
#endif

  // Hold every configured power-latch pin HIGH through deep sleep. These are
  // keep-alive enables (the X4 Pro's master peripheral rail on GPIO1, the
  // Sticky's PWR_HOLD/PWR_LOCK): deepSleep() isolates all pads
  // (esp_sleep_config_gpio_isolate), so a latch without an armed hold loses its
  // output driver and floats — on the X4 Pro the latch drops as soon as
  // external power leaves (serial/pogo adapter unplugged), and the next power-
  // button press cold-boots instead of fast-waking. holdPowerRails() asserted
  // the latches at boot but arms no sleep hold; arm it here instead. Skips
  // XTEINK_C3_GPIO13: it IS power.latch0 on the C3 Xteink boards, where the
  // block above drives it LOW on purpose (battery power-off).
  for (const int8_t pin : {BoardConfig::ACTIVE.power.latch0, BoardConfig::ACTIVE.power.latch1}) {
    if (pin < 0 || static_cast<gpio_num_t>(pin) == XTEINK_C3_GPIO13) continue;
    const auto g = static_cast<gpio_num_t>(pin);
    // Release any surviving pad hold first: a held pad silently ignores the
    // drive below (same trap as the GPIO13 block above).
    gpio_hold_dis(g);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
    gpio_hold_en(g);
  }

  // Cut the gated peripheral rails (touch/SD/EPD on boards like the Sticky) and
  // hold the enables off through deep sleep — otherwise the GT911 and SD card
  // stay powered all through "off" and drain the battery. No-op on boards with
  // no switched rails (X4/X3). Trade-off: no touch-to-wake; wake is the power
  // button. Must run after display.deepSleep() so the panel controller gets its
  // deep-sleep command while its rail is still up (enterDeepSleep() in main.cpp
  // guarantees that ordering).
  freeink::PowerManager::powerDownRailsForSleep();

#if FREEINK_DEVICE_PAPERMONO
  // Its power button is behind the M5PM1 PMIC rather than an ESP GPIO, so
  // normal GPIO deep sleep would have no wake source. Ask the PMIC to shut the
  // device down; a button click then restarts it through a cold boot.
  if (freeink::m5pm1::requestShutdown()) {
    delay(1000);  // allow the PMIC firmware time to drop power
  }
#endif
#if FREEINK_DEVICE_METALIO_EINK4
  // Deep sleep leaves the board, 4G modem and audio module powered, so cut
  // power instead; the button cold-boots it. Returns only on USB power.
  freeink::metalio::powerOff();
#endif

  if (wakeOnHeldButton) {
    freeink::PowerManager::armPowerButtonWakeup();
    freeink::PowerManager::deepSleep();
  }
  // Waits for the power button to be physically released (so holding it doesn't
  // immediately wake the device again), then arms the wake source and sleeps.
  freeink::PowerManager::deepSleepUntilPowerButton();
}

#if FREEINK_DEVICE_X4
void HalPowerManager::startTimerDeepSleep(HalGPIO& gpio, const uint32_t sleepSeconds, const bool parkSdBus) const {
#ifdef ENABLE_SERIAL_LOG
  logSerial.end();
#endif

  // Wait for release before latching rails and arming GPIO wake.
  freeink::PowerManager::waitForPowerButtonRelease();

  // Park an un-gated SPI SD card cleanly into standby after an active SD session.
  // Pre-load HIGH before releasing the hold so SD_CS never glitches LOW on SD-less wakes.
  const int8_t sdCsPin = BoardConfig::ACTIVE.sd.cs;
  if (BoardConfig::ACTIVE.sd.powerEnable < 0 && sdCsPin >= 0) {
    const auto sdCs = static_cast<gpio_num_t>(sdCsPin);
    gpio_set_level(sdCs, 1);
    gpio_set_direction(sdCs, GPIO_MODE_OUTPUT);
    gpio_hold_dis(sdCs);
    gpio_set_level(sdCs, 1);
    if (parkSdBus) {
      SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
      for (int i = 0; i < 8; ++i) {
        SPI.transfer(0xFF);
      }
      SPI.endTransaction();
    }
    gpio_hold_en(sdCs);
  }

#if !SOC_PM_SUPPORT_EXT1_WAKEUP
  if (gpio.deviceIsX4()) {
    // Keep the X4 battery MOSFET latched ON so the ESP32-C3 RTC timer remains powered.
    holdPinGlitchFree(static_cast<int8_t>(XTEINK_C3_GPIO13), HIGH);
  }
#endif

  for (const int8_t pin : {BoardConfig::ACTIVE.power.latch0, BoardConfig::ACTIVE.power.latch1}) {
    if (pin < 0 || static_cast<gpio_num_t>(pin) == XTEINK_C3_GPIO13) continue;
    holdPinGlitchFree(pin, HIGH);
  }

  // Work around the pinned SDK's PowerManager::holdRailOff() release order on ungated
  // display rails: pre-load EPD_RST HIGH before releasing its hold so unchanged/soak/failed
  // wakes (where GPIO_OUT[rst] reset to 0) never pulse EPD_RST LOW and wake the panel.
  const auto& board = BoardConfig::ACTIVE;
  if (board.display.powerEnable < 0) {
    holdPinGlitchFree(board.display.rst, HIGH);
  }

  freeink::PowerManager::powerDownRailsForSleep();
  freeink::PowerManager::armPowerButtonWakeup();
  esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(sleepSeconds) * 1000000ULL);
  freeink::PowerManager::deepSleep();
}
#endif  // FREEINK_DEVICE_X4

#if FREEINK_DEVICE_PICCO
// ponytail: 30 s poll; the SGM41562 status is I2C-only, so USB unplug and
// charge progress are only seen when the timer fires.
static constexpr uint64_t USB_HOLD_POLL_US = 30ULL * 1000 * 1000;

bool HalPowerManager::holdWhileUsbPowered(HalGPIO& gpio, void (*onStatus)(bool charging, uint16_t percent)) const {
  if (!gpio.isUsbConnected()) return false;
  LOG_DBG("PWR", "USB power present, holding in light sleep");
  const auto powerPin = static_cast<gpio_num_t>(BoardConfig::ACTIVE.input.power);
  // The press that requested sleep may still be down; it must not end the hold.
  while (digitalRead(powerPin) == LOW) delay(10);  // Picco power button is active-low
  const BatteryMonitor battery;
  int lastCharging = -1;
  int lastPercent = -1;
  while (gpio.isUsbConnected()) {
    const bool charging = battery.isCharging();
    const uint16_t percent = getBatteryPercentage();
    if (static_cast<int>(charging) != lastCharging || percent != lastPercent) {
      lastCharging = charging;
      lastPercent = percent;
      onStatus(charging, percent);
    }
    esp_sleep_enable_timer_wakeup(USB_HOLD_POLL_US);
    gpio_wakeup_enable(powerPin, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    esp_light_sleep_start();
    gpio_wakeup_disable(powerPin);
    // gpio_wakeup_disable() keeps the LOW_LEVEL type, and a later pinMode() would
    // enable it as an interrupt that storms while the button is held.
    gpio_set_intr_type(powerPin, GPIO_INTR_DISABLE);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    if (digitalRead(powerPin) == LOW) return true;
  }
  return false;
}
#endif

bool HalPowerManager::readBatteryPercentage(uint16_t& percent) const {
  static const BatteryMonitor battery;
  return battery.readPercentageChecked(percent);
}

uint16_t HalPowerManager::getBatteryPercentage() const {
  static const BatteryMonitor battery;
  if (BoardConfig::ACTIVE.batteryGauge.gaugeAddr != 0) {
    const unsigned long now = millis();
    if (_batteryLastPollMs != 0 && (now - _batteryLastPollMs) < BATTERY_POLL_MS) {
      return _batteryCachedPercent;
    }

    _batteryLastPollMs = now;
    uint16_t percent = 0;
    if (!battery.readPercentageChecked(percent)) {
      return _batteryCachedPercent;
    }
    _batteryCachedPercent = percent;
    return _batteryCachedPercent;
  }

  // smooth the battery %.
  if (_batteryCachedPercent == 0) {
    _batteryCachedPercent = 10 * battery.readPercentage();
  } else {
    _batteryCachedPercent = (_batteryCachedPercent * 9 + battery.readPercentage() * 10) / 10;
  }
  return _batteryCachedPercent / 10;
}

HalPowerManager::Lock::Lock() {
  xSemaphoreTake(powerManager.modeMutex, portMAX_DELAY);
  // Current limitation: only one lock at a time
  if (powerManager.currentLockMode != None) {
    LOG_ERR("PWR", "Lock already held, ignore");
    valid = false;
  } else {
    powerManager.currentLockMode = NormalSpeed;
    valid = true;
  }
  xSemaphoreGive(powerManager.modeMutex);
  if (valid) {
    // Immediately restore normal CPU frequency if currently in low-power mode
    powerManager.setPowerSaving(false);
  }
}

HalPowerManager::Lock::~Lock() {
  xSemaphoreTake(powerManager.modeMutex, portMAX_DELAY);
  if (valid) {
    powerManager.currentLockMode = None;
  }
  xSemaphoreGive(powerManager.modeMutex);
}
