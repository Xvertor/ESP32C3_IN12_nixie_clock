#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_sntp.h>
#include <esp_timer.h>
#include <sys/time.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include <stddef.h>
#include <stdarg.h>
#include "soc/gpio_reg.h"
#include "soc/soc.h"

// Requires arduino-esp32 core 3.x (timerBegin(freq), ledcAttach, rmtInit/rmtWriteAsync)

// ================ WI-FI / NTP / WEB ================

const char* ssid     = "your SSID";
const char* password = "your password";

const char* HOSTNAME = "in12-clock";     // http://in12-clock.local
const char* WEB_USER = "admin";
const char* WEB_PASS = "";               // empty = no authentication

const char* ntpServer1 = "pool.ntp.org";
const char* ntpServer2 = "time.nist.gov";
const char* time_zone  = "CET-1CEST,M3.5.0,M10.5.0/3";

const uint32_t SYNC_INTERVAL_MS = 600000;  // SNTP every 10 minutes
const uint32_t SYNC_WATCHDOG_MS = SYNC_INTERVAL_MS * 3;
const uint32_t WIFI_RETRY_MS    = 15000;

#define PERSIST_SETTINGS 1                 // 0 = never write to flash
const uint32_t SAVE_DELAY_MS = 10000;

#define WIFI_NO_SLEEP 1

// ================ TIME CORRECTION ================
//
// Model: UTC(mono) = baseUtc + dm + dm * ratePpb / 1e9 + slew(mono),
// where dm = mono - baseMono, mono = esp_timer_get_time() (crystal).
// ratePpb is the measured crystal drift (>0: crystal runs slow, the clock must be sped up).

// The clock displays time this many microseconds AHEAD of the exact time.
// 1000000 = always 1 second ahead. 0 = exact time.
// Applied to the display only; the internal model stays at exact UTC.
const int64_t CLOCK_AHEAD_US      = 500000LL;

const int64_t JUMP_THRESHOLD_US   = 2000000LL;     // >2 s: just step the time
const int64_t SLEW_MIN_US         = 2000LL;        // <2 ms: ignore (NTP noise)
const int64_t SLEW_MIN_DUR_US     = 60000000LL;    // slew takes at least 60 s
const int64_t SLEW_MAX_DUR_US     = 3600000000LL;  // and at most 1 h
const int64_t SLEW_DUR_PER_ERR    = 2000LL;        // duration = error*2000 (max 500 ppm)

const int64_t RATE_BASE_FIRST_US  = 7200000000LL;    // 2 h: first drift estimate (less NTP noise)
const int64_t RATE_BASE_LOADED_US = 21600000000LL;   // 6 h: threshold if the drift was loaded from flash
const int64_t RATE_REANCHOR_US    = 86400000000LL;   // re-anchor the baseline once a day
const int32_t RATE_LIMIT_PPB      = 300000;          // ±300 ppm: physical limit of the crystal
const int32_t RATE_SAVE_DELTA_PPB = 1000;            // write to flash when the change is >1 ppm

const time_t  MIN_VALID_EPOCH   = 1767225600;  // 2026-01-01

volatile bool gotIpFlag = false;
bool sntpStarted = false;

bool wifiLightingReady = false;
bool wsBlackoutSent = false;

#define WIFI_STATUS_LED_PIN 8
#define WIFI_STATUS_LED_ACTIVE_LOW 1
uint32_t lastWifiBeginMs = 0;

// ================ LEDS (MOSFET, GPIO1) ================

#define LED_PIN 1
const int PWM_FREQ = 5000;
const int PWM_RESOLUTION = 10;             // 0..1023

// ================ WS2812 (GPIO3) ================

#define WS_PIN   3
#define WS_COUNT 6
const uint8_t WS_ACCENT_MASK = 0;
const uint8_t WS_DIM_PERCENT = 100;

// ================ BOOST CONVERTER ================

#define BOOST_PIN 4

// ================ 74HC595 ================

#define SHCP_PIN 21
#define STCP_PIN 20
#define DS_PIN   0

// ================ K155ID1 ================

#define PIN_A 10
#define PIN_B 6
#define PIN_C 5
#define PIN_D 7

#define SHCP_MASK (1UL << SHCP_PIN)
#define STCP_MASK (1UL << STCP_PIN)
#define DS_MASK   (1UL << DS_PIN)
#define DEC_MASK  ((1UL << PIN_A) | (1UL << PIN_B) | (1UL << PIN_C) | (1UL << PIN_D))

// ================ ANODES ================

DRAM_ATTR const uint8_t lampMask[6] = {
  0b00000010, // H10
  0b00000100, // H1
  0b00001000, // M10
  0b00010000, // M1
  0b00100000, // S10
  0b01000000  // S1
};

// ================ DIGIT CALIBRATION ================

DRAM_ATTR const uint8_t digitCode[10] = {
  5, 4, 6, 7, 3, 2, 8, 9, 0, 1
};

// ================ DISPLAY SETTINGS ================

#define TICK_US         100
#define TICKS_PER_LAMP  20
#define SR_NOP_GROUPS   2

hw_timer_t* displayTimer = nullptr;

volatile uint32_t framePending = 0;
volatile uint32_t frameLatched = 0;
volatile uint8_t  isrTick = 0;
volatile uint8_t  isrLamp = 0;
volatile bool     displayPaused = false;
portMUX_TYPE      dispMux = portMUX_INITIALIZER_UNLOCKED;

// ================ CLOCK STATE ================

uint8_t hours = 0;
uint8_t minutes = 0;
uint8_t seconds = 0;

bool timeValid = false;
int64_t lastClockSec = -1;

// Time model (exact UTC)
int64_t baseUtcUs  = 0;
int64_t baseMonoUs = 0;
int32_t ratePpb    = 0;

// Smooth slewing
bool    slewActive = false;
int64_t slewStartMono = 0;
int64_t slewErrUs = 0;
int64_t slewDurUs = SLEW_MIN_DUR_US;

// Anchor for measuring crystal drift (raw difference true - mono)
bool    anchorValid = false;
int64_t anchorRawOff = 0;
int64_t anchorMono = 0;
int64_t rateBaselineUs = RATE_BASE_FIRST_US;   // baseline of the last accepted estimate

int32_t savedRatePpb = 0;
volatile bool rateSaveNeeded = false;

// Statistics (32-bit, read from the web task without locks)
volatile int32_t  statLastErrUs = 0;
volatile int32_t  statRatePpb = 0;
volatile uint32_t statLastSyncMs = 0;   // 0 = no sync yet

// The SNTP sample is captured directly in the callback
portMUX_TYPE ntpMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool ntpSyncReceived = false;
int64_t ntpTrueUs = 0;
int64_t ntpMonoUs = 0;

uint32_t lastSerialMs = 0;
uint32_t lastWatchdogMs = 0;

// ================ BACKLIGHT SETTINGS ================

enum { WM_OFF = 0, WM_STATIC = 1, WM_RAINBOW = 2, WM_BREATH = 3 };
enum { LM_OFF = 0, LM_ON = 1, LM_BREATH = 2 };

struct Settings {
  uint8_t wsMode;
  uint8_t r, g, b;
  uint8_t wsBright;
  uint8_t wsSpeed;
  uint8_t ledMode;
  uint8_t ledBright;
  uint8_t ledSpeed;
  // Night mode (turns off WS2812 only)
  uint8_t nightMode;    // 0 = off, 1 = on
  uint8_t nightStart;   // start hour (0..23)
  uint8_t nightEnd;     // end hour (0..23)
};

Settings cfg = { WM_STATIC, 255, 140, 40, 80, 5, LM_BREATH, 100, 4, 1, 23, 6 };
portMUX_TYPE cfgMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool     wsDirty = true;
volatile bool     saveNeeded = false;
volatile uint32_t lastChangeMs = 0;

uint8_t gammaLut[256];
static rmt_data_t rmtBuf[WS_COUNT * 24];

WebServer server(80);

static Settings snapshotCfg() {
  Settings c;
  portENTER_CRITICAL(&cfgMux);
  c = cfg;
  portEXIT_CRITICAL(&cfgMux);
  return c;
}

static uint8_t clampU8(uint8_t v, uint8_t lo, uint8_t hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static void sanitize(Settings& s) {
  s.wsMode    = clampU8(s.wsMode, 0, 3);
  s.wsSpeed   = clampU8(s.wsSpeed, 1, 10);
  s.ledMode   = clampU8(s.ledMode, 0, 2);
  s.ledSpeed  = clampU8(s.ledSpeed, 1, 15);
  s.nightMode  = clampU8(s.nightMode, 0, 1);
  s.nightStart = clampU8(s.nightStart, 0, 23);
  s.nightEnd   = clampU8(s.nightEnd, 0, 23);
}

// Is it night now? (based on the displayed clock time)
static bool isNight(const Settings& c) {
  if (!c.nightMode || !timeValid) return false;
  const uint8_t h = hours;
  const uint8_t s = c.nightStart;
  const uint8_t e = c.nightEnd;
  if (s == e) return false;
  if (s < e) return (h >= s && h < e);
  return (h >= s || h < e);               // period spans midnight, e.g. 23..6
}

// ================ SAFE SERIAL ================

void logMsg(const char* fmt, ...) {
  if (!Serial) return;
  if (Serial.availableForWrite() < 128) return;

  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  Serial.print(buf);
}

// ================ FAST 74HC595 (for ISR) ================

#define NOP4() __asm__ __volatile__("nop; nop; nop; nop")

static inline __attribute__((always_inline)) void IRAM_ATTR srDelay() {
  for (uint8_t i = 0; i < SR_NOP_GROUPS; i++) NOP4();
}

void IRAM_ATTR fastWrite595(uint8_t value) {
  for (int8_t i = 7; i >= 0; i--) {
    if (value & (1 << i)) {
      REG_WRITE(GPIO_OUT_W1TS_REG, DS_MASK);
    } else {
      REG_WRITE(GPIO_OUT_W1TC_REG, DS_MASK);
    }
    srDelay();
    REG_WRITE(GPIO_OUT_W1TS_REG, SHCP_MASK);
    srDelay();
    REG_WRITE(GPIO_OUT_W1TC_REG, SHCP_MASK);
    srDelay();
  }
  REG_WRITE(GPIO_OUT_W1TS_REG, STCP_MASK);
  srDelay();
  REG_WRITE(GPIO_OUT_W1TC_REG, STCP_MASK);
}

// ================ DISPLAY MULTIPLEXING INTERRUPT ================

void IRAM_ATTR onDisplayTimer() {
  if (displayPaused) {
    fastWrite595(0x00);
    return;
  }

  uint8_t tick = isrTick;
  uint8_t lamp = isrLamp;

  if (tick == 0) {
    fastWrite595(0x00);
    if (lamp == 0) frameLatched = framePending;
  } else {
    uint32_t c = (frameLatched >> (lamp * 4)) & 0xF;
    uint32_t setBits =
      ((c >> 0) & 1UL) << PIN_A |
      ((c >> 1) & 1UL) << PIN_B |
      ((c >> 2) & 1UL) << PIN_C |
      ((c >> 3) & 1UL) << PIN_D;

    REG_WRITE(GPIO_OUT_W1TS_REG, setBits);
    REG_WRITE(GPIO_OUT_W1TC_REG, DEC_MASK & ~setBits);
    fastWrite595(lampMask[lamp]);
  }

  tick++;
  if (tick >= TICKS_PER_LAMP) {
    tick = 0;
    lamp++;
    if (lamp >= 6) lamp = 0;
    isrLamp = lamp;
  }
  isrTick = tick;
}

static void displayPause() {
  displayPaused = true;
  portENTER_CRITICAL(&dispMux);
  fastWrite595(0x00);
  portEXIT_CRITICAL(&dispMux);
}

static void displayResume() {
  isrTick = 0;
  displayPaused = false;
}

void updateDisplayFrame() {
  uint8_t d[6] = {0, 0, 0, 0, 0, 0};

  if (timeValid) {
    d[0] = hours / 10;   d[1] = hours % 10;
    d[2] = minutes / 10; d[3] = minutes % 10;
    d[4] = seconds / 10; d[5] = seconds % 10;
  }

  uint32_t w = 0;
  for (uint8_t i = 0; i < 6; i++) {
    w |= (uint32_t)(digitCode[d[i]] & 0xF) << (i * 4);
  }
  framePending = w;
}

// ================ INTERNAL CLOCK ================

// Exact UTC in microseconds for the given esp_timer value.
static int64_t utcAt(int64_t monoUs) {
  int64_t dm = monoUs - baseMonoUs;
  int64_t u = baseUtcUs + dm + (dm * (int64_t)ratePpb) / 1000000000LL;

  if (slewActive) {
    int64_t el = monoUs - slewStartMono;
    if (el >= slewDurUs)      u += slewErrUs;
    else if (el > 0)          u += slewErrUs * el / slewDurUs;
  }
  return u;
}

// Folds the current slew into the model base (slewActive = false afterwards).
static void foldModel(int64_t monoUs) {
  int64_t u = utcAt(monoUs);
  baseUtcUs = u;
  baseMonoUs = monoUs;
  slewActive = false;
}

bool applyNtpSync(int64_t trueUs, int64_t monoUs) {
  if (trueUs / 1000000LL < (int64_t)MIN_VALID_EPOCH) {
    return false;
  }

  const int64_t rawOff = trueUs - monoUs;

  if (!timeValid) {
    baseUtcUs = trueUs;
    baseMonoUs = monoUs;
    slewActive = false;
    anchorValid = true;
    anchorRawOff = rawOff;
    anchorMono = monoUs;
    timeValid = true;
    statLastErrUs = 0;
    logMsg("First sync done (drift %ld ppb).\n", (long)ratePpb);
    return true;
  }

  // 1. The current model time (including any unfinished slew) becomes the base.
  foldModel(monoUs);
  int64_t err = trueUs - baseUtcUs;
  int64_t absErr = err < 0 ? -err : err;

  // 2. Large offset: step the time and reset the anchor.
  if (absErr >= JUMP_THRESHOLD_US) {
    baseUtcUs = trueUs;
    baseMonoUs = monoUs;
    anchorRawOff = rawOff;
    anchorMono = monoUs;
    anchorValid = true;
    statLastErrUs = (int32_t)(err > 2000000000LL ? 2000000000LL : (err < -2000000000LL ? -2000000000LL : err));
    logMsg("Large offset (%ld ms), time stepped.\n", (long)(err / 1000));
    return true;
  }

  statLastErrUs = (int32_t)err;

  // 3. Estimate crystal drift over a long baseline.
  if (!anchorValid) {
    anchorRawOff = rawOff;
    anchorMono = monoUs;
    anchorValid = true;
  } else {
    int64_t baseline = monoUs - anchorMono;
    if (baseline >= rateBaselineUs) {
      int64_t est = (rawOff - anchorRawOff) * 1000000000LL / baseline;
      if (est >  RATE_LIMIT_PPB) est =  RATE_LIMIT_PPB;
      if (est < -RATE_LIMIT_PPB) est = -RATE_LIMIT_PPB;
      ratePpb = (int32_t)est;               // the base is already folded, so the new rate only applies going forward
      rateBaselineUs = baseline;
      statRatePpb = ratePpb;
      logMsg("Crystal drift: %ld ppb (baseline %ld min).\n", (long)ratePpb, (long)(baseline / 60000000LL));

      if (baseline >= RATE_BASE_LOADED_US) {
        int32_t d = ratePpb - savedRatePpb;
        if (d < 0) d = -d;
        if (d > RATE_SAVE_DELTA_PPB) rateSaveNeeded = true;
      }
    }
    if (baseline >= RATE_REANCHOR_US) {
      anchorRawOff = rawOff;
      anchorMono = monoUs;
      rateBaselineUs = RATE_BASE_LOADED_US;
    }
  }

  // 4. Smoothly slew out the remaining error.
  if (absErr >= SLEW_MIN_US) {
    int64_t dur = absErr * SLEW_DUR_PER_ERR;
    if (dur < SLEW_MIN_DUR_US) dur = SLEW_MIN_DUR_US;
    if (dur > SLEW_MAX_DUR_US) dur = SLEW_MAX_DUR_US;
    slewErrUs = err;
    slewStartMono = monoUs;
    slewDurUs = dur;
    slewActive = true;
    logMsg("Offset %ld ms, slewing over %ld s.\n", (long)(err / 1000), (long)(dur / 1000000LL));
  } else {
    logMsg("Offset %ld us, within tolerance.\n", (long)err);
  }

  return true;
}

// Returns true only when the second has changed.
bool updateClock() {
  if (!timeValid) return false;

  int64_t monoUs = esp_timer_get_time();

  if (slewActive && (monoUs - slewStartMono) >= slewDurUs) foldModel(monoUs);

  // Displayed time = exact UTC + configured lead (+1 s by default).
  int64_t utcUs = utcAt(monoUs) + CLOCK_AHEAD_US;
  int64_t sec64 = utcUs / 1000000LL;

  if (sec64 == lastClockSec) return false;

  time_t sec = (time_t)sec64;
  struct tm timeinfo;
  if (localtime_r(&sec, &timeinfo) == nullptr) return false;

  lastClockSec = sec64;
  hours = timeinfo.tm_hour;
  minutes = timeinfo.tm_min;
  seconds = timeinfo.tm_sec;
  return true;
}

// ================ NETWORK ================

void onTimeSync(struct timeval* tv) {
  int64_t mono = esp_timer_get_time();
  struct timeval t;
  if (tv) t = *tv; else gettimeofday(&t, nullptr);

  portENTER_CRITICAL(&ntpMux);
  ntpTrueUs = (int64_t)t.tv_sec * 1000000LL + t.tv_usec;
  ntpMonoUs = mono;
  ntpSyncReceived = true;
  portEXIT_CRITICAL(&ntpMux);
}

static void setWifiStatusLed(bool on) {
  const uint8_t level = WIFI_STATUS_LED_ACTIVE_LOW ? (on ? LOW : HIGH)
                                                   : (on ? HIGH : LOW);
  digitalWrite(WIFI_STATUS_LED_PIN, level);
}

void onWiFiEvent(WiFiEvent_t event) {
  if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) gotIpFlag = true;
}

void startWiFi() {
  pinMode(WIFI_STATUS_LED_PIN, OUTPUT);
  setWifiStatusLed(true);

  WiFi.persistent(false);
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_FAST_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
#if WIFI_NO_SLEEP
  WiFi.setSleep(false);
#endif
  WiFi.begin(ssid, password);
  esp_wifi_set_max_tx_power(WIFI_POWER_8_5dBm);
  lastWifiBeginMs = millis();
}

static void startSntp() {
  configTzTime(time_zone, ntpServer1, ntpServer2);
  sntp_set_sync_interval(SYNC_INTERVAL_MS);
}

void serviceNet(uint32_t now) {
  if (gotIpFlag) {
    gotIpFlag = false;
    wifiLightingReady = true;
    wsBlackoutSent = false;
    wsDirty = true;
    setWifiStatusLed(false);
    logMsg("Wi-Fi connected: backlight enabled.\n");

    if (!sntpStarted) {
      sntpStarted = true;
      lastWatchdogMs = now;
      startSntp();
    }

    MDNS.end();
    if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);

    logMsg("Wi-Fi: http://%s/ (%s.local)\n",
           WiFi.localIP().toString().c_str(), HOSTNAME);
  }

  const bool connected = (WiFi.status() == WL_CONNECTED);

  if (!connected && wifiLightingReady) {
    wifiLightingReady = false;
    wsBlackoutSent = false;
    setWifiStatusLed(true);
    logMsg("Wi-Fi lost: backlight off until reconnected.\n");
  }

  if (ntpSyncReceived) {
    int64_t t, m;
    portENTER_CRITICAL(&ntpMux);
    t = ntpTrueUs;
    m = ntpMonoUs;
    ntpSyncReceived = false;
    portEXIT_CRITICAL(&ntpMux);
    if (applyNtpSync(t, m)) {
      statLastSyncMs = now ? now : 1;
      lastWatchdogMs = now;
    } else {
      logMsg("NTP returned an invalid time.\n");
    }
  }

  // Watchdog: SNTP has been silent for too long, restart the client.
  if (connected && sntpStarted && (uint32_t)(now - lastWatchdogMs) >= SYNC_WATCHDOG_MS) {
    lastWatchdogMs = now;
    logMsg("SNTP is silent, restarting the client.\n");
    startSntp();
  }

  if (!connected && (uint32_t)(now - lastWifiBeginMs) >= WIFI_RETRY_MS) {
    lastWifiBeginMs = now;
    WiFi.disconnect(false, false);
    WiFi.begin(ssid, password);
  }
}

// ================ WS2812 VIA RMT ================

static void hsv255(uint8_t h, uint8_t& r, uint8_t& g, uint8_t& b) {
  uint8_t region = h / 43;
  uint8_t rem = (h - region * 43) * 6;
  uint8_t q = 255 - rem;
  switch (region) {
    case 0:  r = 255; g = rem; b = 0;   break;
    case 1:  r = q;   g = 255; b = 0;   break;
    case 2:  r = 0;   g = 255; b = rem; break;
    case 3:  r = 0;   g = q;   b = 255; break;
    case 4:  r = rem; g = 0;   b = 255; break;
    default: r = 255; g = 0;   b = q;   break;
  }
}

static inline void setSym(rmt_data_t& s, bool bit) {
  s.level0 = 1;
  s.duration0 = bit ? 8 : 4;
  s.level1 = 0;
  s.duration1 = bit ? 4 : 8;
}

void serviceWs(uint32_t now) {
  static uint32_t lastFrame = 0;

  Settings c = snapshotCfg();

  // The backlight is off without Wi-Fi and during the night period.
  if (!wifiLightingReady || isNight(c)) {
    if (!wsBlackoutSent && rmtTransmitCompleted(WS_PIN)) {
      for (uint32_t i = 0; i < WS_COUNT * 24; i++) setSym(rmtBuf[i], false);
      rmtWriteAsync(WS_PIN, rmtBuf, WS_COUNT * 24);
      wsBlackoutSent = true;
    }
    return;
  }
  if (wsBlackoutSent) {
    wsBlackoutSent = false;
    wsDirty = true;                          // redraw immediately after the night period
  }

  bool animated = (c.wsMode == WM_RAINBOW || c.wsMode == WM_BREATH);
  uint32_t interval = animated ? 33 : 1000;

  if (!wsDirty && (uint32_t)(now - lastFrame) < interval) return;
  if (!rmtTransmitCompleted(WS_PIN)) return;

  lastFrame = now;
  wsDirty = false;

  uint16_t breathF = 255;
  if (c.wsMode == WM_BREATH) {
    uint32_t per = 12000UL / c.wsSpeed;
    float ph = (float)(now % per) * 6.2831853f / (float)per;
    breathF = 20 + (uint16_t)(235.0f * (1.0f - cosf(ph)) * 0.5f);
  }

  uint32_t idx = 0;
  for (uint8_t i = 0; i < WS_COUNT; i++) {
    uint8_t r = 0, g = 0, b = 0;

    switch (c.wsMode) {
      case WM_STATIC: r = c.r; g = c.g; b = c.b; break;
      case WM_BREATH:
        r = (c.r * breathF) / 255;
        g = (c.g * breathF) / 255;
        b = (c.b * breathF) / 255;
        break;
      case WM_RAINBOW: {
        uint8_t hue = (uint8_t)((now * c.wsSpeed) >> 6) + i * 43;
        hsv255(hue, r, g, b);
        break;
      }
      default: break;
    }

    uint32_t pct = ((WS_ACCENT_MASK >> i) & 1) ? 100 : WS_DIM_PERCENT;
    uint32_t lvl = (c.wsBright * pct) / 100;

    uint8_t out[3] = {                       // GRB order
      (uint8_t)(((uint16_t)gammaLut[g] * lvl) / 255),
      (uint8_t)(((uint16_t)gammaLut[r] * lvl) / 255),
      (uint8_t)(((uint16_t)gammaLut[b] * lvl) / 255)
    };

    for (uint8_t k = 0; k < 3; k++)
      for (int8_t bit = 7; bit >= 0; bit--)
        setSym(rmtBuf[idx++], (out[k] >> bit) & 1);
  }

  rmtWriteAsync(WS_PIN, rmtBuf, WS_COUNT * 24);
}

// ================ MOSFET-DRIVEN LEDS ================

void serviceLed(uint32_t now) {
  static uint32_t last = 0;
  static int lastDuty = -1;

  if (!wifiLightingReady) {
    if (lastDuty != 0) {
      ledcWrite(LED_PIN, 0);
      lastDuty = 0;
    }
    last = now;
    return;
  }

  if ((uint32_t)(now - last) < 20) return;
  last = now;

  Settings c = snapshotCfg();
  uint32_t v = 0;

  if (c.ledMode == LM_ON) {
    v = c.ledBright;
  } else if (c.ledMode == LM_BREATH) {
    uint32_t per = (uint32_t)c.ledSpeed * 1000UL;
    float ph = (float)(now % per) * 6.2831853f / (float)per;
    v = (uint32_t)(c.ledBright * (1.0f - cosf(ph)) * 0.5f);
  }

  int duty = (int)((v * v * 1023UL) / 65025UL);
  if (duty != lastDuty) {
    lastDuty = duty;
    ledcWrite(LED_PIN, duty);
  }
}

// ================ SETTINGS STORAGE ================

#if PERSIST_SETTINGS
Preferences prefs;
static Settings savedCfg;

void loadSettings() {
  prefs.begin("in12", true);
  size_t len = prefs.getBytesLength("cfg");
  if (len == sizeof(Settings)) {
    prefs.getBytes("cfg", &cfg, sizeof(cfg));
  } else if (len == offsetof(Settings, nightMode)) {
    // old format without night mode: night fields keep their defaults
    prefs.getBytes("cfg", &cfg, len);
  }
  if (prefs.isKey("ppb")) {
    int32_t p = prefs.getInt("ppb", 0);
    if (p > RATE_LIMIT_PPB)  p = RATE_LIMIT_PPB;
    if (p < -RATE_LIMIT_PPB) p = -RATE_LIMIT_PPB;
    ratePpb = p;
    savedRatePpb = p;
    rateBaselineUs = RATE_BASE_LOADED_US;   // the loaded value is more reliable than a 2 h estimate
    statRatePpb = p;
  }
  prefs.end();
  sanitize(cfg);
  savedCfg = cfg;
}

void serviceSave(uint32_t now) {
  if (rateSaveNeeded) {
    rateSaveNeeded = false;
    if (ratePpb != savedRatePpb) {
      int32_t p = ratePpb;
      displayPause();
      prefs.begin("in12", false);
      prefs.putInt("ppb", p);
      prefs.end();
      displayResume();
      savedRatePpb = p;
      logMsg("Crystal drift saved: %ld ppb.\n", (long)p);
    }
  }

  if (!saveNeeded) return;
  if ((uint32_t)(now - lastChangeMs) < SAVE_DELAY_MS) return;
  saveNeeded = false;

  Settings c = snapshotCfg();
  if (memcmp(&c, &savedCfg, sizeof(c)) == 0) return;

  displayPause();
  prefs.begin("in12", false);
  prefs.putBytes("cfg", &c, sizeof(c));
  prefs.end();
  displayResume();

  savedCfg = c;
}
#else
void loadSettings() { sanitize(cfg); }
void serviceSave(uint32_t) { rateSaveNeeded = false; }
#endif

// ================ WEB INTERFACE ================

const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>IN-12 Clock</title>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0 auto;padding:16px;max-width:480px}
h1{font-size:1.3em}
h2{font-size:1.05em;margin:22px 0 8px;color:#ffb347}
.card{background:#1d1d1d;border-radius:12px;padding:6px 14px 14px}
label{display:block;margin:12px 0 4px;font-size:.9em;color:#aaa}
input[type=range]{width:100%}
input[type=color]{width:100%;height:44px;border:0;background:none;padding:0}
.seg{display:flex;gap:6px;margin-top:10px}
.seg button{flex:1;padding:11px 4px;border:0;border-radius:8px;background:#333;color:#eee;font-size:.9em}
.seg button.on{background:#ff9800;color:#000}
#st{font-size:.85em;color:#aaa;padding:10px 14px;line-height:1.5}
.hint{font-size:.8em;color:#777;margin-top:10px}
</style></head><body>
<h1>IN-12 Clock</h1>

<h2>WS2812 backlight</h2><div class="card">
<div class="seg" id="wm"></div>
<label>Color</label><input type="color" id="col">
<label>Brightness</label><input type="range" id="wb" min="0" max="255">
<label>Effect speed</label><input type="range" id="ws" min="1" max="10">
</div>

<h2>LEDs (MOSFET)</h2><div class="card">
<div class="seg" id="lm"></div>
<label>Brightness</label><input type="range" id="lb" min="0" max="255">
<label>Breathing period, s</label><input type="range" id="ls" min="1" max="15">
</div>

<h2>Night mode</h2><div class="card">
<div class="seg" id="nm"></div>
<label>Start: <span id="n1v">23:00</span></label><input type="range" id="n1" min="0" max="23">
<label>End: <span id="n2v">06:00</span></label><input type="range" id="n2" min="0" max="23">
<div class="hint">The WS2812 backlight is off during this period. The LEDs (MOSFET) are not affected.</div>
</div>

<h2>Time synchronization</h2><div class="card" id="st">…</div>

<script>
const $=id=>document.getElementById(id);
let t,pend={};
function send(o){
  pend=Object.assign(pend,o);clearTimeout(t);
  t=setTimeout(()=>{fetch('/api/set?'+new URLSearchParams(pend)).catch(()=>{});pend={};},80);
}
function mark(id,i){[...$(id).children].forEach((b,j)=>b.classList.toggle('on',i==j));}
function seg(id,names,key){
  const d=$(id);
  names.forEach((n,i)=>{
    const b=document.createElement('button');
    b.textContent=n;
    b.onclick=()=>{send({[key]:i});mark(id,i);};
    d.appendChild(b);
  });
}
function hh(v){return String(v).padStart(2,'0')+':00';}
seg('wm',['Off','Color','Rainbow','Breathing'],'wm');
seg('lm',['Off','On','Breathing'],'lm');
seg('nm',['Off','On'],'nm');
$('col').oninput=e=>send({c:e.target.value.slice(1)});
[['wb','wb'],['ws','ws'],['lb','lb'],['ls','ls']].forEach(([id,k])=>{
  $(id).oninput=e=>send({[k]:e.target.value});
});
$('n1').oninput=e=>{$('n1v').textContent=hh(e.target.value);send({n1:e.target.value});};
$('n2').oninput=e=>{$('n2v').textContent=hh(e.target.value);send({n2:e.target.value});};
fetch('/api/get').then(r=>r.json()).then(s=>{
  mark('wm',s.wm);mark('lm',s.lm);mark('nm',s.nm);
  $('col').value='#'+s.c;
  $('wb').value=s.wb;$('ws').value=s.ws;$('lb').value=s.lb;$('ls').value=s.ls;
  $('n1').value=s.n1;$('n2').value=s.n2;
  $('n1v').textContent=hh(s.n1);$('n2v').textContent=hh(s.n2);
});
function st(){
  fetch('/api/status').then(r=>r.json()).then(s=>{
    $('st').innerHTML='Time: '+s.t+'<br>'+
      (s.age<0?'Not synchronized yet':'Last sync: '+s.age+' s ago')+
      '<br>Last correction: '+(s.err/1000).toFixed(1)+' ms'+
      '<br>Crystal drift: '+(s.ppb/1000).toFixed(2)+' ppm';
  }).catch(()=>{});
}
st();setInterval(st,5000);
</script></body></html>)HTML";

static bool checkAuth() {
  if (WEB_PASS[0] == 0) return true;
  if (server.authenticate(WEB_USER, WEB_PASS)) return true;
  server.requestAuthentication();
  return false;
}

static bool argU8(const char* name, uint8_t lo, uint8_t hi, uint8_t& dst) {
  if (!server.hasArg(name)) return false;
  long v = server.arg(name).toInt();
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  dst = (uint8_t)v;
  return true;
}

static void sendState() {
  char buf[200];
  Settings c = snapshotCfg();
  snprintf(buf, sizeof(buf),
           "{\"wm\":%u,\"c\":\"%02x%02x%02x\",\"wb\":%u,\"ws\":%u,\"lm\":%u,\"lb\":%u,\"ls\":%u,"
           "\"nm\":%u,\"n1\":%u,\"n2\":%u}",
           c.wsMode, c.r, c.g, c.b, c.wsBright, c.wsSpeed,
           c.ledMode, c.ledBright, c.ledSpeed,
           c.nightMode, c.nightStart, c.nightEnd);
  server.send(200, "application/json", buf);
}

void handleRoot() {
  if (!checkAuth()) return;
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

void handleGet() {
  if (!checkAuth()) return;
  sendState();
}

void handleStatus() {
  if (!checkAuth()) return;
  char buf[128];
  uint32_t last = statLastSyncMs;
  long age = last ? (long)((uint32_t)(millis() - last) / 1000UL) : -1;
  snprintf(buf, sizeof(buf),
           "{\"t\":\"%02u:%02u:%02u\",\"age\":%ld,\"err\":%ld,\"ppb\":%ld}",
           hours, minutes, seconds, age,
           (long)statLastErrUs, (long)statRatePpb);
  server.send(200, "application/json", buf);
}

void handleSet() {
  if (!checkAuth()) return;

  Settings n = snapshotCfg();
  bool changed = false;

  changed |= argU8("wm", 0, 3, n.wsMode);
  changed |= argU8("wb", 0, 255, n.wsBright);
  changed |= argU8("ws", 1, 10, n.wsSpeed);
  changed |= argU8("lm", 0, 2, n.ledMode);
  changed |= argU8("lb", 0, 255, n.ledBright);
  changed |= argU8("ls", 1, 15, n.ledSpeed);
  changed |= argU8("nm", 0, 1, n.nightMode);
  changed |= argU8("n1", 0, 23, n.nightStart);
  changed |= argU8("n2", 0, 23, n.nightEnd);

  if (server.hasArg("c")) {
    String s = server.arg("c");
    if (s.length() == 6) {
      uint32_t v = strtoul(s.c_str(), nullptr, 16);
      n.r = (v >> 16) & 0xFF;
      n.g = (v >> 8) & 0xFF;
      n.b = v & 0xFF;
      changed = true;
    }
  }

  if (changed) {
    portENTER_CRITICAL(&cfgMux);
    cfg = n;
    portEXIT_CRITICAL(&cfgMux);
    wsDirty = true;
    lastChangeMs = millis();
    saveNeeded = true;
  }
  sendState();
}

void webTask(void*) {
  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ================ DIAGNOSTICS ================

void printStatus() {
  uint32_t now = millis();

  if ((uint32_t)(now - lastSerialMs) < 5000) return;
  lastSerialMs = now;

  if (!timeValid) {
    logMsg("Waiting for the first NTP sync...\n");
    return;
  }

  logMsg("Time: %02d:%02d:%02d | Wi-Fi: %s | drift %ld ppb%s\n",
         hours, minutes, seconds,
         WiFi.status() == WL_CONNECTED ? "connected" : "disconnected",
         (long)ratePpb,
         slewActive ? " | slewing" : "");
}

// ================ SETUP ================

void setup() {
  Serial.begin(115200);

#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#else
#warning "Enable USB CDC On Boot: UART0 uses GPIO20/21, which are taken by the 74HC595!"
#endif

  setenv("TZ", time_zone, 1);
  tzset();

  pinMode(SHCP_PIN, OUTPUT);
  pinMode(STCP_PIN, OUTPUT);
  pinMode(DS_PIN, OUTPUT);

  pinMode(PIN_A, OUTPUT);
  pinMode(PIN_B, OUTPUT);
  pinMode(PIN_C, OUTPUT);
  pinMode(PIN_D, OUTPUT);

  digitalWrite(SHCP_PIN, LOW);
  digitalWrite(STCP_PIN, LOW);

  fastWrite595(0x00);

  // High-voltage generator
  ledcAttach(BOOST_PIN, 30000, 10); //original 20000
  ledcWrite(BOOST_PIN, 200); // original 70 

  // LED PWM (MOSFET)
  ledcAttach(LED_PIN, PWM_FREQ, PWM_RESOLUTION);
  ledcWrite(LED_PIN, 0);

  // WS2812 via RMT, 100 ns tick
  if (!rmtInit(WS_PIN, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000)) {
    logMsg("ERROR: failed to initialize RMT for WS2812 on GPIO%d\n", WS_PIN);
  }
  for (int i = 0; i < 256; i++) {
    gammaLut[i] = (uint8_t)(powf(i / 255.0f, 2.2f) * 255.0f + 0.5f);
  }

  loadSettings();
  updateDisplayFrame();
  frameLatched = framePending;

  // The display multiplexing timer starts BEFORE Wi-Fi
  displayTimer = timerBegin(1000000);
  timerAttachInterrupt(displayTimer, &onDisplayTimer);
  timerAlarm(displayTimer, TICK_US, true, 0);

  sntp_set_time_sync_notification_cb(onTimeSync);

  startWiFi();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/get", HTTP_GET, handleGet);
  server.on("/api/set", HTTP_GET, handleSet);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.onNotFound([]() { server.send(404, "text/plain", "404"); });
  server.begin();
  xTaskCreate(webTask, "web", 8192, nullptr, 1, nullptr);

  logMsg("IN-12 clock started\n");
}

// ================ LOOP ================

void loop() {
  uint32_t now = millis();

  serviceNet(now);
  if (updateClock()) updateDisplayFrame();
  serviceWs(now);
  serviceLed(now);
  serviceSave(now);
  printStatus();
  delay(1);
}