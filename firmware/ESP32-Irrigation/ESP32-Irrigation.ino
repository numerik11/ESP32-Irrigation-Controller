//-- If using Arduino IDE, select Minimal SPIFFS (Large APPS with OTA).
//-- It provides two application slots for OTA plus a SPIFFS/LittleFS partition.

#ifndef ENABLE_DEBUG_ROUTES
  #define ENABLE_DEBUG_ROUTES 0   // set to 1 when you need them
#endif
#ifndef ENABLE_OTA
  #define ENABLE_OTA 1
#endif
#ifndef ENABLE_WIFI_LONG_RANGE
  #define ENABLE_WIFI_LONG_RANGE 0   // long-range mode improves weak links but slows HTTP browsing
#endif
#ifndef TFT_MISO
  #define TFT_MISO -1   // ST7789 typically doesn't use MISO
#endif
#ifndef ENABLE_TFT
  #define ENABLE_TFT 1
#endif
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <ArduinoJson.h>
#include <ArduinoOTA.h>
#if ENABLE_OTA
  #include <Update.h>
  #include <esp_app_desc.h>
#endif
#include <WiFiManager.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <LittleFS.h>
#include <Ticker.h>
#include <PCF8574.h> // (Must use Library from Github)
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <SPI.h>
#include <Adafruit_ST7789.h> // (Adafruit ST7735 and ST7789 Library)
#include <Adafruit_NeoPixel.h>
#include <Adafruit_AHTX0.h>
#include <DHT.h>
#include <new>
#include <math.h>
#include "driver/gpio.h"
#include "esp_heap_caps.h"
extern "C" {
  #include "esp_log.h"
  #include "esp_system.h"
  #include "esp_wifi.h"
}
#include <time.h>
#include <ESPmDNS.h> 
#include <PubSubClient.h>   // MQTT

// ---------- Hardware ----------
static const char kFirmwareSignature[] __attribute__((used)) =
  "Original author: Beau Kaczmarek - https://github.com/numerik11/ESP32-Irrigation-Controller";
static const char kFirmwareVersion[] = "3.3.8";
static const char kFirmwareBuildDate[] = __DATE__ " " __TIME__;
static const char kUpdateReportUrl[] =
  "https://irrigation-update-counter.beaukacz86.workers.dev/v1/report";
static const char kUpdateReportStatePath[] = "/update_report.txt";
static const uint32_t UPDATE_REPORT_BOOT_DELAY_MS = 30000UL;
static const uint32_t UPDATE_REPORT_RETRY_MS = 15UL * 60UL * 1000UL;
static String updateReportEventId;
static bool updateReportPending = false;
static uint32_t updateReportNextAttemptMs = 0;
static const uint8_t MAX_ZONES = 16;
#if defined(CONFIG_IDF_TARGET_ESP32)
// KC868-A6 onboard input and relay expanders share this bus.
static const int I2C_SDA_DEFAULT = 4;
static const int I2C_SCL_DEFAULT = 15;
#else
static const int I2C_SDA_DEFAULT = 8;
static const int I2C_SCL_DEFAULT = 9;
#endif
static int i2cSdaPin = I2C_SDA_DEFAULT;
static int i2cSclPin = I2C_SCL_DEFAULT;
#ifndef STATUS_PIXEL_PIN
  // WS2812 has no readback. Use the board's actual GPIO, not the virtual RGB_BUILTIN pin.
  #if defined(CONFIG_IDF_TARGET_ESP32S3) && defined(PIN_RGB_LED)
    #define STATUS_PIXEL_PIN PIN_RGB_LED
  #else
    #define STATUS_PIXEL_PIN -1   // override explicitly on boards without a declared pixel
  #endif
#endif
static const uint8_t STATUS_PIXEL_COUNT = 1;

TwoWire I2Cbus = TwoWire(0);
PCF8574 pcfIn (&I2Cbus, 0x22, I2C_SDA_DEFAULT, I2C_SCL_DEFAULT);
PCF8574 pcfOut(&I2Cbus, 0x24, I2C_SDA_DEFAULT, I2C_SCL_DEFAULT);
Adafruit_NeoPixel statusPixel(STATUS_PIXEL_COUNT, STATUS_PIXEL_PIN, NEO_GRB + NEO_KHZ800);
Adafruit_AHTX0 localAht;
DHT* localDht = nullptr;
bool statusPixelReady = false;
uint32_t statusPixelLastColor = 0;
extern uint32_t bootMillis;

// ---------- ST7789 (1.9") TFT ----------
// Common ST7789 sizes are 170x320 and 240x320.
// Kept runtime-configurable so the Setup page can persist the panel geometry.
static constexpr int16_t TFT_W_DEFAULT = 170;
static constexpr int16_t TFT_H_DEFAULT = 320;

// Choose pins that do NOT clash with your I2C (4/15) or other IO.
// Defaults (editable from Setup -> SPI (TFT)):
#if defined(CONFIG_IDF_TARGET_ESP32)
static const int TFT_SCLK_DEFAULT = 18;
static const int TFT_MOSI_DEFAULT = 23;
static const int TFT_CS_DEFAULT   = 5;
static const int TFT_DC_DEFAULT   = 2;
static const int TFT_RST_DEFAULT  = 4;
#else
static const int TFT_SCLK_DEFAULT = 41;  // SCL
static const int TFT_MOSI_DEFAULT = 42;  // SDA
static const int TFT_CS_DEFAULT   = 1;   // CS (avoid GPIO1 tank ADC)
static const int TFT_DC_DEFAULT   = 2;   // DC (avoid GPIO2 LED)
static const int TFT_RST_DEFAULT  = 21;  // RST (-1 allowed)
#endif
static const int TFT_BL_DEFAULT   = -1;  // or -1 if tied to 3V3

static int tftSclkPin = TFT_SCLK_DEFAULT;
static int tftMosiPin = TFT_MOSI_DEFAULT;
static int tftCsPin   = TFT_CS_DEFAULT;
static int tftDcPin   = TFT_DC_DEFAULT;
static int tftRstPin  = TFT_RST_DEFAULT;
static int tftBlPin   = TFT_BL_DEFAULT;
static int16_t tftPanelWidth  = TFT_W_DEFAULT;
static int16_t tftPanelHeight = TFT_H_DEFAULT;
static uint8_t tftRotation = 0; // ST7789 rotation: 0..3

Adafruit_ST7789 tft = Adafruit_ST7789(&SPI, -1, -1, -1);

// Reassert panel registers before a full-screen repaint. Electrical noise from
// the flyback can change them while the ESP32's cached rotation stays intact.
static inline void tftRefreshAndFillScreen(uint16_t color) {
  tft.invertDisplay(true);
  tft.setRotation(tftRotation);
  tft.fillScreen(color);
}

// ---------- OLED ----------
#define SCREEN_ADDRESS 0x3C
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &I2Cbus, OLED_RESET);
bool displayEnabled = true;
bool tempUseFahrenheit = false;
bool displayUseTft = (ENABLE_TFT != 0); // default mode; can be changed in Setup
bool clockUse24Hour = true;

// ===================== UI helpers + palette (MUST be before RainScreen/HomeScreen) =====================
static inline uint16_t RGB(uint8_t r, uint8_t g, uint8_t b){
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

// Palette (RGB565)
static const uint16_t C_BG       = RGB(7, 10, 16);
static const uint16_t C_PANEL    = RGB(17, 23, 33);
static const uint16_t C_PANEL_2  = RGB(23, 32, 45);
static const uint16_t C_EDGE     = RGB(58, 73, 92);
static const uint16_t C_SHADOW   = RGB(3, 5, 8);
static const uint16_t C_HILITE   = RGB(83, 101, 124);
static const uint16_t C_TEXT     = RGB(235, 242, 250);
static const uint16_t C_MUTED    = RGB(150, 165, 182);
static const uint16_t C_ACCENT   = RGB(249, 196, 65);
static const uint16_t C_GOOD     = RGB(69, 196, 138);
static const uint16_t C_WARN     = RGB(246, 166, 67);
static const uint16_t C_BAD      = RGB(238, 96, 86);
static const uint16_t C_BLUE     = RGB(77, 164, 222);

static int cardRadiusFor(int w, int h) {
  int r = min(5, min(w, h) / 6);
  return max(1, r);
}

static void drawCard(int x,int y,int w,int h,uint16_t fill,uint16_t edge){
  if (w <= 2 || h <= 2) return;
  const int r = cardRadiusFor(w, h);
  tft.fillRoundRect(x, y, w, h, r, fill);
  tft.drawRoundRect(x, y, w, h, r, edge);
  tft.drawFastHLine(x + r, y + 1, max(0, w - 2 * r), C_HILITE);
  tft.drawFastHLine(x + r, y + h - 2, max(0, w - 2 * r), C_SHADOW);
}

static void drawMetricBox(int x, int y, int w, int h) {
  if (w <= 2 || h <= 2) return;
  const int r = cardRadiusFor(w, h);
  tft.fillRoundRect(x, y, w, h, r, C_PANEL_2);
  tft.drawRoundRect(x, y, w, h, r, C_EDGE);
  tft.drawFastHLine(x + r, y + 1, max(0, w - 2 * r), C_HILITE);
}

static void drawPressureTrendArrow(int x, int y, int trend, uint16_t bg) {
  tft.fillRect(x, y, 13, 13, bg);
  if (trend > 0) {
    tft.fillTriangle(x + 6, y, x + 1, y + 6, x + 11, y + 6, C_BAD);
    tft.fillRect(x + 5, y + 6, 3, 7, C_BAD);
  } else if (trend < 0) {
    tft.fillRect(x + 5, y, 3, 7, C_BLUE);
    tft.fillTriangle(x + 1, y + 6, x + 11, y + 6, x + 6, y + 12, C_BLUE);
  }
}

static void drawTopBar(const char* title, const char* pill, uint16_t pillColor){
  const int W = tft.width();
  tft.setTextWrap(false);
  tft.fillRect(0, 0, W, 34, C_PANEL_2);
  tft.fillRect(0, 0, 4, 34, C_ACCENT);
  tft.drawFastHLine(0, 34, W, C_EDGE);
  tft.drawFastHLine(4, 1, max(0, W - 4), C_HILITE);

  tft.setTextSize(2);
  tft.setTextColor(C_TEXT, C_PANEL_2);
  tft.setCursor(10, 8);
  tft.print(title);

  int pillW = 8 + (int)strlen(pill) * 12; // rough for textSize(2)
  int x = W - pillW - 8;
  tft.fillRoundRect(x, 7, pillW, 20, 5, pillColor);
  tft.drawRoundRect(x, 7, pillW, 20, 5, C_EDGE);
  tft.setTextColor(ST77XX_BLACK, pillColor);
  tft.setCursor(x + 6, 9);
  tft.print(pill);
}

static void fmtMMSS(char* out, size_t n, unsigned long sec){
  unsigned long m = sec / 60;
  unsigned long s = sec % 60;
  snprintf(out, n, "%02lum%02lus", m, s);
}

static void formatClockTime(const struct tm& t, char* out, size_t n) {
  if (clockUse24Hour) {
    snprintf(out, n, "%02d:%02d", t.tm_hour, t.tm_min);
    return;
  }

  int hour = t.tm_hour % 12;
  if (hour == 0) hour = 12;
  snprintf(out, n, "%d:%02d%c", hour, t.tm_min, (t.tm_hour < 12) ? 'a' : 'p');
}

static String formatRuntimeClock(unsigned long totalSec) {
  unsigned long hours = totalSec / 3600UL;
  unsigned long minutes = (totalSec / 60UL) % 60UL;
  unsigned long seconds = totalSec % 60UL;

  char buf[16];
  if (hours > 0) snprintf(buf, sizeof(buf), "%lu:%02lu:%02lu", hours, minutes, seconds);
  else snprintf(buf, sizeof(buf), "%lu:%02lu", minutes, seconds);
  return String(buf);
}

static const char* wifiSignalQuality(int rssi) {
  if (WiFi.status() != WL_CONNECTED) return "Disconnected";
  if (rssi >= -50) return "Excellent";
  if (rssi >= -60) return "Strong";
  if (rssi >= -67) return "Good";
  if (rssi >= -75) return "Fair";
  if (rssi >= -82) return "Weak";
  return "Very weak";
}

WiFiManager wifiManager;
WebServer server(80);

// PCF mapping
const uint8_t ALL_P = 6;
const uint8_t PCH[ALL_P] = { P0, P1, P2, P3, P4, P5 };
uint8_t mainsChannel = P4; // reserved for mains relay
uint8_t tankChannel  = P5; // reserved for tank relay
#if defined(SIX_ZONE_CARRIER)
uint8_t zonesCount   = 6;  // six direct GPIO solenoid channels
#else
uint8_t zonesCount   = 4;  // 1..MAX_ZONES
#endif

// GPIO fallback (configurable polarity)
bool useGpioFallback = false;
bool gpioActiveLow   = false;
bool relayActiveHigh = true;
bool zoneGpioActiveLow[MAX_ZONES] = {false};
bool mainsGpioActiveLow = false;
bool tankGpioActiveLow  = false;
bool tankEnabled     = true;
#if defined(SIX_ZONE_CARRIER)
int powerSupplyPin = 10;          // 3.3 V logic pump-enable output on carrier J5
#else
int powerSupplyPin = -1;          // optional switched supply enable output (-1 = disabled)
#endif
bool powerSupplyActiveLow = false;

#if defined(CONFIG_IDF_TARGET_ESP32)
int zonePins[MAX_ZONES] = {
  15, 16, 17, 18, 4, 5,
  25, 26, -1, -1, -1, -1, -1, -1, -1, -1
};
int mainsPin = 32;
int tankPin  = 33;
int tankLevelPin = 34; // ADC1 input on classic ESP32 (works while Wi-Fi is active)
#else
int zonePins[MAX_ZONES] = {
  15, 16, 17, 18, 6, 7,
  10, 11, -1, -1, -1, -1, -1, -1, -1, -1
};
#if defined(SIX_ZONE_CARRIER)
int mainsPin = -1;               // no source relays on the six-zone carrier
int tankPin  = -1;
int tankLevelPin = 4;            // carrier J4, ADC1 input
#else
int mainsPin = 39;
int tankPin  = 40;
int tankLevelPin = 19;           // ADC input (ESP32-S3: GPIO1..20 are ADC)
#endif
#endif

#ifndef STATUS_LED_PIN
  #define STATUS_LED_PIN -1
#endif
#ifndef STATUS_LED_ACTIVE_LOW
  #define STATUS_LED_ACTIVE_LOW 0
#endif
const int LED_PIN = STATUS_LED_PIN;
static const bool STATUS_LED_IS_ACTIVE_LOW = (STATUS_LED_ACTIVE_LOW != 0);

// Physical rain sensor
bool rainSensorEnabled = false;
bool rainSensorInvert  = false;
#if defined(SIX_ZONE_CARRIER)
int  rainSensorPin     = 5;      // carrier J3, dry contact to GND
#else
int  rainSensorPin     = 16;
#endif

// Physical manual control buttons (disabled by default)
int manualSelectPin = -1;   // cycles the target zone (INPUT_PULLUP, -1 = disabled)
int manualStartPin  = -1;   // toggles start/stop for the selected zone (INPUT_PULLUP, -1 = disabled)
uint8_t manualSelectedZone = 0;
uint32_t manualScreenUntilMs = 0;
const unsigned long MANUAL_BTN_DEBOUNCE_MS = 60;
const unsigned long MANUAL_BTN_REPEAT_GUARD_MS = 180;

struct ManualButtonState {
  int stableState = HIGH;
  int lastRawState = HIGH;
  uint32_t lastRawChangeMs = 0;
  uint32_t lastPressMs = 0;
};

static void resetManualButtonState(ManualButtonState& state, int pin);
static bool consumeManualButtonPress(int pin, ManualButtonState& state, uint32_t nowMs);

static ManualButtonState g_manualSelectBtn;
static ManualButtonState g_manualStartBtn;

// ---------- Config / State ----------
static unsigned long totalScheduledRuntimeSec = 0;
static unsigned long totalManualRuntimeSec = 0;

float  meteoLat = -35.1076f;
float  meteoLon = 138.5573f;
String meteoLocation = "Adelaide"; // Open-Meteo display label (optional)
String meteoModel = "best_match"; // Open-Meteo forecast model slug
enum LocalClimateSource : uint8_t {
  CLIMATE_OPEN_METEO = 0,
  CLIMATE_AHT20_I2C = 2,
  CLIMATE_DHT22_GPIO = 3
};
static LocalClimateSource parseClimateSource(const String& raw);
LocalClimateSource climateSource = CLIMATE_OPEN_METEO;
int dhtSensorPin = -1;
int localDhtActivePin = -1;
bool localAhtReady = false;
uint32_t localAhtLastAttemptMs = 0;
uint32_t localClimateLastReadMs = 0;
bool localClimateValid = false;
float localTempC = NAN;
float localHumidityPct = NAN;
String cachedWeatherData;
String lastWeatherError;
String lastForecastError;
int    lastWeatherHttpCode  = 0;
int    lastForecastHttpCode = 0;

// Weather cache / metrics
unsigned long lastWeatherUpdate = 0;
const unsigned long weatherUpdateInterval = 15UL * 60UL * 1000UL; // 15m

// Forecast cache / metrics
bool forecastAvailable = false;
unsigned long lastForecastUpdate = 0;
const unsigned long forecastUpdateInterval = 60UL * 60UL * 1000UL; // 60m
float rainNext12h_mm = NAN;
float rainNext24h_mm = NAN;
int   popNext12h_pct = -1;
int   nextRainIn_h   = -1;
float maxGust24h_ms  = NAN;
float todayMin_C     = NAN, todayMax_C = NAN;
time_t todaySunrise  = 0,   todaySunset = 0;
float daylightSeconds = NAN, daylightChangeSeconds = NAN;
char daylightDate[11] = "";
int32_t daylightUtcOffsetSec = 0;

// Delay controls
bool  rainDelayEnabled = true;
bool  windDelayEnabled = false;
bool  justUseTank = false;
bool  justUseMains = false;

// New saved features
bool     systemPaused = false;
uint32_t pauseUntilEpoch = 0;
bool     rainDelayFromForecastEnabled = true;  // gate for forecast-based rain

// Master/Cooldown/Threshold
bool     systemMasterEnabled = true;     // Master On/Off
uint32_t rainCooldownUntilEpoch = 0;     // when > now => block starts
int      rainCooldownMin = 60;           // minutes to wait after rain clears
int      rainThreshold24h_mm = 5;        // forecast/actual 24h total triggers delay
bool     smartWateringEnabled = false;   // adjust scheduled/manual runtimes from temp/rain
bool     smartRunTime2TempEnabled = false;
float    smartRunTime2AboveTempC = 30.0f;
float    smartCoolTempC = 18.0f;
int      smartCoolAdjustPct = -20;
float    smartHotTempC = 28.0f;
int      smartHotAdjustPct = 20;
float    smartVeryHotTempC = 34.0f;
int      smartVeryHotAdjustPct = 40;
float    smartActualRainSkipMm = 5.0f;
int      smartLightRainAdjustPct = -30;
float    smartForecastRainSkipMm = 5.0f;
// Basis: 0=current (legacy forecast fallback), 1=forecast max, 2=forecast min/max midpoint.
int      smartTempBasis = 1;
int      smartMinimumMin = 0;
int      smartMaximumIncreasePct = 100;
float    smartHysteresisC = 1.0f;
int      smartSeasonalPct = 100;  // 100% leaves runtimes unchanged
int      smartRuleState = -1;    // -1=unavailable, 0=cool, 1=normal, 2=hot, 3=very hot
int      smartZoneMode[MAX_ZONES] = {0}; // 0=global, 1=no adjustment, 2=custom
int      smartZoneCoolPct[MAX_ZONES] = {0};
int      smartZoneHotPct[MAX_ZONES] = {0};
int      smartZoneVeryHotPct[MAX_ZONES] = {0};
bool     moistureProbeEnabled = false;
bool     moistureUseMeteo = false;
int      meteoMoisturePct = -1; // Open-Meteo water volume percentage
static const int METEO_DRY_VOLUME_PCT = 1;
static const int METEO_WET_VOLUME_PCT = 36;
unsigned long meteoMoistureFetchedMs = 0;
unsigned long meteoMoistureAttemptMs = 0;
bool     meteoMoistureAttempted = false;
int      moisturePin = -1;
int      moistureDryRaw = 3000;
int      moistureWetRaw = 1200;
int      moistureSkipThresholdPct = 70;
int      smartDryMoistureBonusPct = 30;

// NEW Run mode: sequential (false) or concurrent (true)
bool runZonesConcurrent = false;

// Scheduling
bool enableStartTime2[MAX_ZONES] = {false};
// Preserve wind protection when loading older schedules.
bool zoneWindDelayEnabled[MAX_ZONES] = {
  true, true, true, true, true, true, true, true,
  true, true, true, true, true, true, true, true
};
bool days[MAX_ZONES][7] = {{false}};
bool zoneActive[MAX_ZONES] = {false};
bool zoneStartedManual[MAX_ZONES] = {false};
bool pendingStart[MAX_ZONES] = {false};
uint8_t lastStartSlot[MAX_ZONES] = {1}; // 1=primary, 2=secondary

bool     windActive = false;
bool     rainActive             = false;
bool     rainByWeatherActive    = false;
bool     rainBySensorActive     = false;
uint8_t  rainCooldownHours      = 24;      // or loaded from config

// Photoresistor (auto backlight)
bool photoAutoEnabled = false;
bool photoInvert = false;
int  photoPin = -1;
int  photoThreshold = 1500; // ADC raw (0-4095)


// legacy (kept for file compat; not used in logic)
float tzOffsetHours = 9.5f;

float windSpeedThreshold = 5.0f;
float lastRainAmount = 0.0f;
uint8_t tankLowThresholdPct = 10;

int startHour [MAX_ZONES] = {0};
int startMin  [MAX_ZONES] = {0};
int startHour2[MAX_ZONES] = {0};
int startMin2 [MAX_ZONES] = {0};
int durationMin[MAX_ZONES] = {0};
int durationSec[MAX_ZONES] = {0};
int duration2Min[MAX_ZONES] = {0};
int duration2Sec[MAX_ZONES] = {0};
// Track both slots independently through repeated local hours and missed midnight ticks.
uint32_t lastScheduleMinute[MAX_ZONES][2] = {};
time_t stoppedMinute[MAX_ZONES] = {};

int tankEmptyRaw = 100;
int tankFullRaw  = 900;
String zoneNames[MAX_ZONES] = {
  "Zone 1","Zone 2","Zone 3","Zone 4","Zone 5","Zone 6",
  "Zone 7","Zone 8","Zone 9","Zone 10","Zone 11","Zone 12",
  "Zone 13","Zone 14","Zone 15","Zone 16"
};
static const int NO_WATER_PERIODS = 3;
bool noWaterEnabled[NO_WATER_PERIODS] = {false};
int noWaterDays[NO_WATER_PERIODS] = {65, 65, 65};
int noWaterStart[NO_WATER_PERIODS] = {660, 660, 660};
int noWaterEnd[NO_WATER_PERIODS] = {1020, 1020, 1020};
String scheduleHtmlCustomCss;
static const size_t SCHEDULE_HTML_CSS_MAX_LENGTH = 4096;

unsigned long zoneStartMs[MAX_ZONES] = {0};
unsigned long zoneRunTotalSec[MAX_ZONES] = {0}; // actual duration for current run
unsigned long lastScreenRefresh = 0;

const uint8_t expanderAddrs[] = { 0x22, 0x24 };
const uint8_t I2C_HEALTH_DEBOUNCE = 10;
uint8_t i2cFailCount = 0;

// Timing
static const uint32_t LOOP_SLEEP_MS    = 5;
static const uint32_t WIFI_CHECK_MS    = 10000;
static const uint32_t I2C_CHECK_MS     = 1000;
static const uint32_t TIME_QUERY_MS    = 1000;
static const uint32_t SCHEDULE_TICK_MS = 1000;
static const uint32_t TFT_CONNECTED_SCREEN_MS = 1200;
static uint32_t lastI2cCheck     = 0;
static uint32_t lastTimeQuery    = 0;
static uint32_t lastScheduleTick = 0;
static bool midnightDone = false;
static tm cachedTm = {};

// Uptime
uint32_t bootMillis = 0;
uint32_t bootCount = 0;

// ---------- NEW: Actual rainfall history (rolling 24h) + globals for 1h ----------
static float rainHist[24] = {0};   // last 24 hourly buckets (mm/hour)
static int   rainIdx = 0;          // points to most recent bucket
static time_t lastRainHistHour = 0;
static const char* RAIN_HISTORY_STATE_PATH = "/rain_state.txt";
static float last24hActualRain(); // forward
float rain1hNow = 0.0f;  // mm from current precipitation (Open-Meteo)
float rain3hNow = 0.0f;  // kept for compatibility

// Decoded current-weather snapshot (avoids repeated JSON parsing in hot paths)
float curTempC = NAN;
float curFeelsC = NAN;
float curPressureHpa = NAN;
float prevPressureHpa = NAN;
int   curPressureTrend = 0; // -1 falling, 0 steady/unknown, 1 rising
float curWindMs = NAN;
float curGustMs = NAN;
float curWindDirDeg = NAN;
int   curHumidityPct = -1;
int   curWeatherCode = -1;
int   curUtcOffsetSec = 0;
bool  curWeatherValid = false;
bool  g_configLoadedFromFs = false;

// ---------- NEW: guard to avoid fetching while serving HTTP ----------
volatile bool g_inHttp = false;
struct HttpScope {
  HttpScope()  { g_inHttp = true; }
  ~HttpScope() { g_inHttp = false; }
};

static void configureWifiForHttp() {
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
#if ENABLE_WIFI_LONG_RANGE
  WiFi.enableLongRange(true);
  const uint8_t protocols = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR;
#else
  WiFi.enableLongRange(false);
  const uint8_t protocols = WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N;
#endif
  esp_err_t err = esp_wifi_set_protocol(WIFI_IF_STA, protocols);
  if (err != ESP_OK) {
    Serial.printf("[WiFi] set_protocol failed: %d\n", (int)err);
  }
}

#if defined(BOARD_HAS_PSRAM)
static constexpr size_t PSRAM_LARGE_ALLOC_THRESHOLD = 2048;

static void configurePsramForLargeBuffers() {
  if (!psramFound()) {
    Serial.println("[BOOT] PSRAM board selected, but no PSRAM was detected.");
    return;
  }
  heap_caps_malloc_extmem_enable(PSRAM_LARGE_ALLOC_THRESHOLD);
  Serial.printf("[BOOT] PSRAM ready: total=%u free=%u threshold=%u\n",
                (unsigned)ESP.getPsramSize(),
                (unsigned)ESP.getFreePsram(),
                (unsigned)PSRAM_LARGE_ALLOC_THRESHOLD);
}
#else
static void configurePsramForLargeBuffers() {}
#endif

// ---------- Prototypes ----------
void wifiCheck();
void loadConfig();
void saveConfig();
void loadSchedule();
void saveSchedule();
void updateCachedWeather();
void tickWeather();                 // NEW
static void loadRainHistoryState();
static void saveRainHistoryState();
static void clearRainHistoryState();
void HomeScreen();
void RainScreen();
void updateLCDForZone(int zone);
bool shouldStartZone(int zone);
bool hasDurationCompleted(int zone);
void turnOnZone(int zone);
void turnOffZone(int zone);
bool turnOnValveManual(int z, String* error = nullptr);
void turnOffValveManual(int z);

static void cancelQueuedStart(int z) {
  pendingStart[z] = false;
  // OFF can arrive before the first scheduler tick of the minute.
  stoppedMinute[z] = time(nullptr) / 60;
}

static void stopAllWatering() {
  for (int z = 0; z < (int)MAX_ZONES; ++z) {
    cancelQueuedStart(z);
    if (zoneActive[z]) turnOffZone(z);
  }
}
static void updateBootCount();
static bool saveBootCount(uint32_t count);
static void initUpdateReportState();
static void tickUpdateReport();
void handleRoot();
void handleScheduleHtml();
void handleSubmit();
void handleSetupPage();
void handleConfigure();
void handleLogPage();
void handleClearEvents();
void handleDiagnosticsPage();
void handleDiagnosticsJson();
void handleTankCalibration();
static String htmlEscape(const String& s);
// One job is owned by either loop() or the worker; queues transfer ownership.
struct WeatherJob {
  float lat, lon;
  String model;
  uint32_t generation;
  bool current = false, forecast = false, moisture = false, report = false;
  int moisturePct = -1, reportCode = 0;
  String reportPayload;
  String weatherPayload, forecastPayload, weatherError, forecastError;
  int weatherCode = 0, forecastCode = 0;
};
static WeatherJob weatherJob;
static void releaseWeatherJobPayloads() {
  weatherJob.weatherPayload = static_cast<const char*>(nullptr);
  weatherJob.forecastPayload = static_cast<const char*>(nullptr);
  weatherJob.reportPayload = static_cast<const char*>(nullptr);
  weatherJob.weatherError = static_cast<const char*>(nullptr);
  weatherJob.forecastError = static_cast<const char*>(nullptr);
}
static QueueHandle_t weatherRequests = nullptr, weatherResults = nullptr;
static bool weatherBusy = false;
static uint32_t weatherGeneration = 0;
struct WeatherRetry {
  uint32_t completedAt = 0, waitMs = 0;
  bool ready(uint32_t now) const { return !waitMs || now - completedAt >= waitMs; }
  void finish(bool success, uint32_t now) {
    completedAt = now;
    waitMs = success ? 0 : (waitMs ? min(waitMs * 2, (uint32_t)300000) : 30000);
  }
};
static WeatherRetry currentRetry, forecastRetry;
static void sendUpdateReport(WeatherJob& job);
void fetchMeteoMoisture(WeatherJob& job);

String fetchWeather(WeatherJob& job);
String fetchWeatherHourlyForCurrent(const String& model, float lat, float lon, bool useForecastEndpoint);
bool buildCurrentFromHourlyPayload(const String& hourlyPayload, String& outPayload);
String fetchForecast(WeatherJob& job);
bool checkWindRain();
void checkI2CHealth();
void initGpioFallback();
void initGpioPinsForZones();
bool initExpanders();
void toggleBacklight();
void logEvent(int zone, const char* eventType, const char* source, bool rainDelayed);
void printCurrentTime();
int    tankPercent();
bool   isTankLow();
int    moistureRaw();
int    moisturePercent();
int    meteoMoistureVolumePercent();
bool   isSoilWetForSmartSkip();
String sourceModeText();
bool refreshCurrentWeatherSnapshotFromCache();
void initManualButtons();
void tickManualButtons();
void showManualSelection();
void drawManualSelection();
bool isValidAdcPin(int pin);
bool isValidGpioPin(int pin);
bool isValidPhotoPin(int pin);
static bool anyZoneActive();
void updateStatusPixel();
void initStatusLedPwm();
void updateStatusLedPwm();
static inline unsigned long durationForSlot(int z, int slot);
static float smartWateringFactor();
static unsigned long smartWateringDurationForSlot(int z, int slot);
time_t parseEventTimestamp(const String& ts);
void rebuildRuntimeCountersFromEvents();
void statusPixelSet(uint8_t r,uint8_t g,uint8_t b);
uint8_t statusPixelPulseLevel(uint16_t periodMs, uint8_t low, uint8_t high);
bool statusPixelWindowOn(uint16_t periodMs, uint16_t startMs, uint16_t widthMs);
uint8_t statusLedDutyLevel();
bool physicalRainNowRaw();
String rainDelayCauseText();
static inline bool isRainDelayBlockingNow();


// ===================== Timezone config =====================
enum TZMode : uint8_t { TZ_POSIX = 0, TZ_IANA = 1, TZ_FIXED = 2 };
TZMode tzMode = TZ_POSIX;
String tzPosix = "ACST-9:30ACDT,M10.1.0,M4.1.0/3"; // default
String tzIANA  = "Australia/Adelaide";
int16_t tzFixedOffsetMin = 570;

static const char* posixForIanaZone(const String& iana) {
  if (iana == "UTC" || iana == "Etc/UTC") return "UTC0";
  if (iana == "Australia/Adelaide") return "ACST-9:30ACDT,M10.1.0,M4.1.0/3";
  if (iana == "Australia/Brisbane") return "AEST-10";
  if (iana == "Australia/Broken_Hill") return "ACST-9:30ACDT,M10.1.0,M4.1.0/3";
  if (iana == "Australia/Darwin") return "ACST-9:30";
  if (iana == "Australia/Hobart") return "AEST-10AEDT,M10.1.0,M4.1.0/3";
  if (iana == "Australia/Lord_Howe") return "<+1030>-10:30<+11>-11,M10.1.0,M4.1.0";
  if (iana == "Australia/Melbourne") return "AEST-10AEDT,M10.1.0,M4.1.0/3";
  if (iana == "Australia/Perth") return "AWST-8";
  if (iana == "Australia/Sydney") return "AEST-10AEDT,M10.1.0,M4.1.0/3";
  if (iana == "Pacific/Auckland") return "NZST-12NZDT,M9.5.0,M4.1.0/3";
  if (iana == "Pacific/Chatham") return "<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45";
  if (iana == "Pacific/Fiji") return "<+12>-12";
  if (iana == "Pacific/Guam") return "ChST-10";
  if (iana == "Pacific/Honolulu") return "HST10";
  if (iana == "Pacific/Noumea") return "<+11>-11";
  if (iana == "Pacific/Port_Moresby") return "<+10>-10";
  if (iana == "Asia/Bangkok") return "<+07>-7";
  if (iana == "Asia/Dubai") return "<+04>-4";
  if (iana == "Asia/Hong_Kong") return "HKT-8";
  if (iana == "Asia/Jakarta") return "WIB-7";
  if (iana == "Asia/Kolkata") return "IST-5:30";
  if (iana == "Asia/Manila") return "PST-8";
  if (iana == "Asia/Seoul") return "KST-9";
  if (iana == "Asia/Shanghai") return "CST-8";
  if (iana == "Asia/Singapore") return "<+08>-8";
  if (iana == "Asia/Tokyo") return "JST-9";
  if (iana == "Europe/Amsterdam") return "CET-1CEST,M3.5.0,M10.5.0/3";
  if (iana == "Europe/Berlin") return "CET-1CEST,M3.5.0,M10.5.0/3";
  if (iana == "Europe/London") return "GMT0BST,M3.5.0/1,M10.5.0";
  if (iana == "Europe/Madrid") return "CET-1CEST,M3.5.0,M10.5.0/3";
  if (iana == "Europe/Paris") return "CET-1CEST,M3.5.0,M10.5.0/3";
  if (iana == "Europe/Rome") return "CET-1CEST,M3.5.0,M10.5.0/3";
  if (iana == "America/Anchorage") return "AKST9AKDT,M3.2.0,M11.1.0";
  if (iana == "America/Chicago") return "CST6CDT,M3.2.0,M11.1.0";
  if (iana == "America/Denver") return "MST7MDT,M3.2.0,M11.1.0";
  if (iana == "America/Los_Angeles") return "PST8PDT,M3.2.0,M11.1.0";
  if (iana == "America/New_York") return "EST5EDT,M3.2.0,M11.1.0";
  if (iana == "America/Phoenix") return "MST7";
  if (iana == "America/Toronto") return "EST5EDT,M3.2.0,M11.1.0";
  if (iana == "America/Vancouver") return "PST8PDT,M3.2.0,M11.1.0";
  if (iana == "Africa/Johannesburg") return "SAST-2";
  return nullptr;
}

static void applyTimezoneAndSNTP(bool waitForSync = true) {
  const char* ntp1 = "pool.ntp.org";
  const char* ntp2 = "time.google.com";
  const char* ntp3 = "time.cloudflare.com";

  switch (tzMode) {
    case TZ_IANA: {
      const char* mapped = posixForIanaZone(tzIANA);
      configTzTime(mapped ? mapped : tzPosix.c_str(), ntp1, ntp2, ntp3);
      break;
    }
    case TZ_POSIX: configTzTime(tzPosix.c_str(), ntp1, ntp2, ntp3); break;
    case TZ_FIXED: {
      long offSec = (long)tzFixedOffsetMin * 60L;
      configTime(offSec, 0, ntp1, ntp2, ntp3);
      int m = tzFixedOffsetMin; int sign = (m >= 0) ? -1 : 1; m = abs(m);
      int hh = m/60, mm = m%60; char buf[32];
      snprintf(buf, sizeof(buf), "GMT%+d:%02d", sign*hh, sign*mm);
      setenv("TZ", buf, 1); tzset(); break;
    }
  }
  if (!waitForSync) return; // HTTP saves must not wait for an NTP reply.
  time_t now = time(nullptr);
  for (int i=0; i<50 && now < 1000000000; ++i) { delay(200); now = time(nullptr); }
}

// ---------- MQTT ----------
bool   mqttEnabled = false;
String mqttBroker  = "";
uint16_t mqttPort  = 1883;
String mqttUser    = "";
String mqttPass    = "";
String mqttBase    = "espirrigation";
String otaPassword = "";

static bool mqttConnected = false;
static int mqttState = -1;
static bool mqttQueuePublish(const char* topic, const char* payload, bool retained);
WiFiClient   _mqttNetCli;
PubSubClient _mqtt(_mqttNetCli);
uint32_t     _lastMqttPub = 0;
uint32_t     _lastMqttAttempt = 0;
uint32_t     _mqttReconnectDelayMs = 15000;
uint8_t      _mqttReconnectFailures = 0;
bool         _mqttDiscoveryPublished = false;
uint32_t     _lastMqttDiscoveryAttempt = 0;

static const uint32_t MQTT_RECONNECT_DELAY_MIN_MS = 15000;
static const uint32_t MQTT_RECONNECT_DELAY_MAX_MS = 300000;
static const uint32_t MQTT_DISCOVERY_RETRY_MS = 30000;
static const char MQTT_DISCOVERY_PREFIX[] = "homeassistant";

static void mqttAddHomeAssistantDevice(JsonDocument& d) {
  JsonObject device = d["device"].to<JsonObject>();
  JsonArray identifiers = device["identifiers"].to<JsonArray>();
  identifiers.add("espirrigation");
  device["name"] = "ESP Irrigation";
  device["manufacturer"] = "ESP32 Irrigation Controller";
  device["model"] = "ESP32 Irrigation Controller";
}

static void mqttBeginHomeAssistantEntity(JsonDocument& d,
                                         const String& name,
                                         const String& uniqueId,
                                         const String& stateTopic) {
  d.clear();
  d["name"] = name;
  d["unique_id"] = uniqueId;
  d["state_topic"] = stateTopic;
  mqttAddHomeAssistantDevice(d);
}

static bool mqttPublishHomeAssistantConfig(const char* component,
                                           const String& objectId,
                                           JsonDocument& d) {
  String topic = String(MQTT_DISCOVERY_PREFIX) + "/" + component + "/" + objectId + "/config";
  String payload;
  payload.reserve(640);
  serializeJson(d, payload);
  return mqttQueuePublish(topic.c_str(), payload.c_str(), true);
}

static bool mqttPublishHomeAssistantDiscovery() {
  if (!mqttEnabled || !mqttConnected) return false;

  const String stateTopic = mqttBase + "/status";
  bool allPublished = true;
  JsonDocument d;

  mqttBeginHomeAssistantEntity(d, "24h Rainfall", "espirrigation_rainfall_24h", stateTopic);
  d["value_template"] = "{{ value_json.rain24hActual }}";
  d["unit_of_measurement"] = "mm";
  d["device_class"] = "precipitation";
  d["state_class"] = "measurement";
  if (!mqttPublishHomeAssistantConfig("sensor", "espirrigation_rainfall_24h", d)) allPublished = false;

  mqttBeginHomeAssistantEntity(d, "Irrigation Cooldown", "espirrigation_cooldown", stateTopic);
  d["value_template"] = "{{ value_json.cooldownRemaining }}";
  d["unit_of_measurement"] = "s";
  d["device_class"] = "duration";
  d["state_class"] = "measurement";
  if (!mqttPublishHomeAssistantConfig("sensor", "espirrigation_cooldown", d)) allPublished = false;

  mqttBeginHomeAssistantEntity(d, "Irrigation Master", "espirrigation_master", stateTopic);
  d["value_template"] = "{{ 'ON' if value_json.masterOn else 'OFF' }}";
  d["payload_on"] = "ON";
  d["payload_off"] = "OFF";
  if (!mqttPublishHomeAssistantConfig("binary_sensor", "espirrigation_master", d)) allPublished = false;

  mqttBeginHomeAssistantEntity(d, "Irrigation Paused", "espirrigation_paused", stateTopic);
  d["value_template"] = "{{ 'ON' if value_json.paused else 'OFF' }}";
  d["payload_on"] = "ON";
  d["payload_off"] = "OFF";
  if (!mqttPublishHomeAssistantConfig("binary_sensor", "espirrigation_paused", d)) allPublished = false;

  mqttBeginHomeAssistantEntity(d, "Rain Active", "espirrigation_rain_active", stateTopic);
  d["value_template"] = "{{ 'ON' if value_json.rainActive else 'OFF' }}";
  d["payload_on"] = "ON";
  d["payload_off"] = "OFF";
  if (!mqttPublishHomeAssistantConfig("binary_sensor", "espirrigation_rain_active", d)) allPublished = false;

  mqttBeginHomeAssistantEntity(d, "Wind Active", "espirrigation_wind_active", stateTopic);
  d["value_template"] = "{{ 'ON' if value_json.windActive else 'OFF' }}";
  d["payload_on"] = "ON";
  d["payload_off"] = "OFF";
  if (!mqttPublishHomeAssistantConfig("binary_sensor", "espirrigation_wind_active", d)) allPublished = false;

  for (int i = 0; i < (int)zonesCount; ++i) {
    const String zoneNumber = String(i + 1);
    const String objectId = "espirrigation_zone_" + zoneNumber;
    String zoneLabel = zoneNames[i];
    zoneLabel.trim();
    if (!zoneLabel.length()) zoneLabel = "Zone " + zoneNumber;

    mqttBeginHomeAssistantEntity(d, "Irrigation " + zoneLabel, objectId, stateTopic);
    d["value_template"] = "{{ 'ON' if value_json.zones[" + String(i) + "].active else 'OFF' }}";
    d["command_topic"] = mqttBase + "/cmd/zone/" + String(i);
    d["payload_on"] = "on";
    d["payload_off"] = "off";
    d["state_on"] = "ON";
    d["state_off"] = "OFF";
    d["icon"] = "mdi:sprinkler";
    if (!mqttPublishHomeAssistantConfig("switch", objectId, d)) allPublished = false;
  }

  // Remove retained discovery entries for zones that are no longer configured.
  for (int i = (int)zonesCount; i < (int)MAX_ZONES; ++i) {
    const String objectId = "espirrigation_zone_" + String(i + 1);
    const String topic = String(MQTT_DISCOVERY_PREFIX) + "/switch/" + objectId + "/config";
    if (!mqttQueuePublish(topic.c_str(), "", true)) allPublished = false;
  }

  Serial.printf("[MQTT] Home Assistant discovery %s (%u zones)\n",
                allPublished ? "published" : "incomplete", (unsigned)zonesCount);
  return allPublished;
}

static void mqttTryPublishHomeAssistantDiscovery(uint32_t now) {
  if (_mqttDiscoveryPublished) return;
  if (_lastMqttDiscoveryAttempt != 0 &&
      now - _lastMqttDiscoveryAttempt < MQTT_DISCOVERY_RETRY_MS) return;
  _lastMqttDiscoveryAttempt = now;
  _mqttDiscoveryPublished = mqttPublishHomeAssistantDiscovery();
}

// The MQTT task exclusively owns the client and socket. Controller commands
// cross a queue and execute on loop(), never on the network task.
struct MqttMessage {
  bool configure = false, enabled = false, retained = false;
  uint32_t generation = 0;
  uint16_t port = 1883;
  String host, user, pass, base, clientId, topic, payload;
};
struct MqttCommand {
  uint32_t generation;
  char topic[256];
  byte payload[256];
  unsigned int length;
};
struct MqttSnapshot {
  bool connected;
  int state;
  uint32_t generation, retryMs, connectionId;
  uint8_t failures;
};
static QueueHandle_t mqttRequests = nullptr, mqttCommands = nullptr, mqttSnapshots = nullptr;
static uint32_t mqttGeneration = 0;
static bool mqttConfigPending = false;

static void mqttWorker(void*) {
  MqttMessage config;
  uint32_t connectionId = 0;
  uint32_t nextAttempt = 0, retryMs = MQTT_RECONNECT_DELAY_MIN_MS;
  uint8_t failures = 0;
  _mqtt.setBufferSize(2048);
  _mqtt.setKeepAlive(30);
  _mqtt.setSocketTimeout(1);
  _mqtt.setCallback([&](char* topic, byte* payload, unsigned int length) {
    MqttCommand cmd{};
    if (strlen(topic) >= sizeof(cmd.topic) || length >= sizeof(cmd.payload)) return;
    cmd.generation = config.generation;
    strcpy(cmd.topic, topic);
    memcpy(cmd.payload, payload, length);
    cmd.length = length;
    xQueueSend(mqttCommands, &cmd, 0);
  });
  for (;;) {
    MqttMessage* message = nullptr;
    // Bound each batch so incoming commands and reconnects keep progressing.
    for (int i = 0; i < 8 && xQueueReceive(mqttRequests, &message, 0) == pdTRUE; ++i) {
      if (message->configure) {
        _mqtt.disconnect();
        config = *message;
        _mqtt.setServer(config.host.c_str(), config.port);
        failures = 0;
        retryMs = MQTT_RECONNECT_DELAY_MIN_MS;
        nextAttempt = millis();
      } else if (message->generation == config.generation && _mqtt.connected()) {
        if (!_mqtt.publish(message->topic.c_str(), message->payload.c_str(), message->retained)) _mqtt.disconnect();
      }
      delete message;
    }
    if (config.enabled && WiFi.status() == WL_CONNECTED) {
      if (!_mqtt.connected() && (int32_t)(millis() - nextAttempt) >= 0) {
        bool ok = config.user.length()
          ? _mqtt.connect(config.clientId.c_str(), config.user.c_str(), config.pass.c_str())
          : _mqtt.connect(config.clientId.c_str());
        if (ok) {
          ++connectionId;
          failures = 0;
          retryMs = MQTT_RECONNECT_DELAY_MIN_MS;
          _mqtt.subscribe((config.base + "/cmd/#").c_str());
        } else {
          if (failures < 8) ++failures;
          retryMs = min(retryMs * 2, MQTT_RECONNECT_DELAY_MAX_MS);
        }
        nextAttempt = millis() + retryMs;
      }
      _mqtt.loop();
    } else if (_mqtt.connected()) {
      _mqtt.disconnect();
    }
    MqttSnapshot snapshot{_mqtt.connected(), _mqtt.state(), config.generation, retryMs, connectionId, failures};
    xQueueOverwrite(mqttSnapshots, &snapshot);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

static bool startMqttWorker() {
  if (mqttRequests) return true;
  mqttRequests = xQueueCreate(32, sizeof(MqttMessage*));
  mqttCommands = xQueueCreate(8, sizeof(MqttCommand));
  mqttSnapshots = xQueueCreate(1, sizeof(MqttSnapshot));
  if (mqttRequests && mqttCommands && mqttSnapshots &&
      xTaskCreate(mqttWorker, "mqtt", 6144, nullptr, 1, nullptr) == pdPASS) return true;
  if (mqttRequests) vQueueDelete(mqttRequests);
  if (mqttCommands) vQueueDelete(mqttCommands);
  if (mqttSnapshots) vQueueDelete(mqttSnapshots);
  mqttRequests = mqttCommands = mqttSnapshots = nullptr;
  return false;
}

static bool mqttQueuePublish(const char* topic, const char* payload, bool retained) {
  if (!mqttConnected || mqttConfigPending || !mqttRequests) return false;
  if (strlen(topic) + strlen(payload) + 7 > 2048) return false;
  MqttMessage* message = new (std::nothrow) MqttMessage;
  if (!message) return false;
  message->generation = mqttGeneration;
  message->topic = topic;
  message->payload = payload;
  message->retained = retained;
  if (xQueueSend(mqttRequests, &message, 0) == pdTRUE) return true;
  delete message;
  return false;
}

void mqttSetup() {
  ++mqttGeneration;
  mqttConnected = false;
  mqttConfigPending = true;
  _mqttDiscoveryPublished = false;
  _lastMqttDiscoveryAttempt = 0;
}

static void mqttApplyCommand(char* topic, byte* payload, unsigned int len) {
    String t(topic), msg; msg.reserve(len);
    for (unsigned i=0;i<len;i++) msg += (char)payload[i];

    if (t.endsWith("/cmd/master")) {
      systemMasterEnabled = (msg=="on"||msg=="ON"||msg=="1");
      saveConfig();
    } else if (t.endsWith("/cmd/pause")) {
      uint32_t sec = msg.toInt();
      systemPaused = true; pauseUntilEpoch = sec ? (time(nullptr)+sec) : 0; saveConfig();
    } else if (t.endsWith("/cmd/resume")) {
      systemPaused=false; pauseUntilEpoch=0; saveConfig();
    } else if (t.endsWith("/cmd/stop_all")) {
      stopAllWatering();
    } else if (t.indexOf("/cmd/zone/")!=-1) {
      int p=t.lastIndexOf('/'); int z=(p>=0)? t.substring(p+1).toInt():-1;
      if (z>=0 && z<(int)zonesCount){
        if (msg=="on"||msg=="ON"||msg=="1") turnOnValveManual(z);
        else                                turnOffValveManual(z);
      }
    }
}

void mqttEnsureConnected() {
  if (mqttConfigPending) {
    if (!mqttEnabled && !mqttRequests) { mqttConfigPending = false; return; }
    static uint32_t lastAllocationAttempt = 0;
    if (!mqttRequests) {
      if (lastAllocationAttempt && millis() - lastAllocationAttempt < 30000UL) return;
      lastAllocationAttempt = millis();
      if (!startMqttWorker()) return;
    }
    MqttMessage* config = new (std::nothrow) MqttMessage;
    if (!config) return;
    config->configure = true;
    config->enabled = mqttEnabled && mqttBroker.length() > 0;
    config->generation = mqttGeneration;
    config->host = mqttBroker;
    config->port = mqttPort;
    config->user = mqttUser;
    config->pass = mqttPass;
    config->base = mqttBase;
    config->clientId = "espirrigation-" + WiFi.macAddress();
    if (xQueueSend(mqttRequests, &config, 0) == pdTRUE) mqttConfigPending = false;
    else delete config;
  }
  if (!mqttRequests) return;
  MqttSnapshot snapshot;
  static uint32_t lastConnectionId = 0;
  if (xQueueReceive(mqttSnapshots, &snapshot, 0) == pdTRUE && snapshot.generation == mqttGeneration) {
    if (snapshot.connected && (!mqttConnected || snapshot.connectionId != lastConnectionId)) {
      _mqttDiscoveryPublished = false;
      _lastMqttDiscoveryAttempt = 0;
    }
    mqttConnected = snapshot.connected;
    lastConnectionId = snapshot.connectionId;
    mqttState = snapshot.state;
    _mqttReconnectDelayMs = snapshot.retryMs;
    _mqttReconnectFailures = snapshot.failures;
  }
  MqttCommand cmd;
  for (int i = 0; i < 8 && xQueueReceive(mqttCommands, &cmd, 0) == pdTRUE; ++i) {
    if (mqttEnabled && cmd.generation == mqttGeneration) mqttApplyCommand(cmd.topic, cmd.payload, cmd.length);
  }
  if (mqttConnected && !mqttConfigPending) mqttTryPublishHomeAssistantDiscovery(millis());
}

void mqttPublishStatus(){
  if (!mqttEnabled || !mqttConnected) return;
  if (millis() - _lastMqttPub < 3000) return;
  _lastMqttPub = millis();

  JsonDocument d;
  d["masterOn"] = systemMasterEnabled;
  d["paused"]   = (systemPaused && (pauseUntilEpoch==0 || time(nullptr)<(time_t)pauseUntilEpoch));
  d["cooldownRemaining"] = (rainCooldownUntilEpoch>time(nullptr)? (rainCooldownUntilEpoch - time(nullptr)) : 0);
  d["rainActive"] = rainActive;
  d["rainDelayActive"] = isRainDelayBlockingNow();
  d["rainDelayCause"] = rainDelayCauseText();
  d["windActive"] = windActive;
  d["tankPct"]    = tankPercent();
  d["sourceMode"] = sourceModeText();
  d["rain24hActual"] = last24hActualRain();  // NEW
  d["runConcurrent"] = runZonesConcurrent;   // NEW
  d["smartWatering"] = smartWateringEnabled;
  d["smartFactor"] = smartWateringFactor();
  d["moistureEnabled"] = moistureProbeEnabled;
  d["moistureSource"] = moistureUseMeteo ? "meteo" : "probe";
  d["moisturePct"] = moisturePercent();
  d["moistureVolumePct"] = meteoMoistureVolumePercent();
  d["moistureRaw"] = moistureRaw();
  d["moistureSkip"] = isSoilWetForSmartSkip();
  JsonArray arr = d["zones"].to<JsonArray>();
  for (int i=0;i<zonesCount;i++){
    JsonObject z = arr.add<JsonObject>();
    z["name"] = zoneNames[i];
    z["active"] = zoneActive[i];
  }
  String out;
  out.reserve(900);
  serializeJson(d, out);
  mqttQueuePublish( (mqttBase + "/status").c_str(), out.c_str(), true);
}

static inline int i_min(int a, int b) { return (a < b) ? a : b; }

static inline bool isPausedNow() {
  time_t now = time(nullptr);
  return systemPaused && (pauseUntilEpoch == 0 || now < (time_t)pauseUntilEpoch);
}

static inline bool isCooldownActiveNow() {
  time_t now = time(nullptr);
  return (rainCooldownUntilEpoch && now < (time_t)rainCooldownUntilEpoch);
}

static inline bool isRainDelayBlockingNow() {
  return rainActive || isCooldownActiveNow();
}

static inline bool isBlockedNow(){
  if (!systemMasterEnabled) return true;
  if (isPausedNow()) return true;
  if (isCooldownActiveNow()) return true;
  return false;
}

static bool hasActiveManualZone() {
  for (int z = 0; z < (int)zonesCount; ++z) {
    if (zoneActive[z] && zoneStartedManual[z]) return true;
  }
  return false;
}

// A nonzero ID is the START record's byte offset plus one in the append-only log.
static uint32_t runStartId[MAX_ZONES] = {};

// The suffix stays in the existing final CSV field. Older files have no suffix.
static bool readRunTiming(const String& line, uint32_t& id, unsigned long& seconds, bool& manual) {
  int at = line.lastIndexOf("; Run=");
  if (at < 0) return false;
  unsigned long start, duration;
  unsigned mode;
  char extra;
  if (sscanf(line.c_str()+at+6, "%lu:%lu:%u %c", &start, &duration, &mode, &extra) != 3 || mode > 1) return false;
  id = start;
  seconds = duration;
  manual = mode != 0;
  return true;
}

time_t parseEventTimestamp(const String& ts) {
  int year = 0, mon = 0, day = 0, hour = 0, min = 0, sec = 0;
  if (sscanf(ts.c_str(), "%d-%d-%d %d:%d:%d", &year, &mon, &day, &hour, &min, &sec) != 6) {
    return (time_t)-1;
  }

  struct tm t = {};
  t.tm_year = year - 1900;
  t.tm_mon  = mon - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min  = min;
  t.tm_sec  = sec;
  t.tm_isdst = -1;
  return mktime(&t);
}

void rebuildRuntimeCountersFromEvents() {
  totalScheduledRuntimeSec = 0;
  totalManualRuntimeSec = 0;

  File f = LittleFS.open("/events.csv", "r");
  if (!f) return;

  String activeZone[MAX_ZONES];
  time_t activeStart[MAX_ZONES] = {};
  bool activeManual[MAX_ZONES] = {};
  bool activeUsed[MAX_ZONES] = {};

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() < 5) continue;

    int i1 = line.indexOf(',');
    int i2 = line.indexOf(',', i1 + 1);
    int i3 = line.indexOf(',', i2 + 1);
    int i4 = line.indexOf(',', i3 + 1);
    if (i1 < 0 || i2 < 0 || i3 < 0 || i4 < 0) continue;

    String ts   = line.substring(0, i1);
    String zone = line.substring(i1 + 1, i2);
    String ev   = line.substring(i2 + 1, i3);
    String src  = line.substring(i3 + 1, i4);
    uint32_t id;
    unsigned long measured;
    bool manual;
    if (ev == "STOPPED" && readRunTiming(line, id, measured, manual)) {
      (manual ? totalManualRuntimeSec : totalScheduledRuntimeSec) += measured;
      for (int i=0; i<MAX_ZONES; ++i)
        if (activeUsed[i] && activeZone[i] == zone) activeUsed[i] = false;
      continue;
    }
    time_t epoch = parseEventTimestamp(ts);
    if (epoch == (time_t)-1) continue;

    int slot = -1;
    for (int i = 0; i < (int)MAX_ZONES; ++i) {
      if (activeUsed[i] && activeZone[i] == zone) {
        slot = i;
        break;
      }
    }

    if (ev == "START") {
      if (slot < 0) {
        for (int i = 0; i < (int)MAX_ZONES; ++i) {
          if (!activeUsed[i]) {
            slot = i;
            break;
          }
        }
      }
      if (slot < 0) continue;

      activeUsed[slot] = true;
      activeZone[slot] = zone;
      activeManual[slot] = (src == "MANUAL");
      activeStart[slot] = epoch;
      continue;
    }

    if (ev != "STOPPED" || slot < 0 || !activeUsed[slot]) continue;

    if (epoch >= activeStart[slot]) {
      unsigned long dur = (unsigned long)(epoch - activeStart[slot]);
      if (activeManual[slot]) totalManualRuntimeSec += dur;
      else totalScheduledRuntimeSec += dur;
    }

    activeUsed[slot] = false;
    activeZone[slot] = "";
    activeManual[slot] = false;
    activeStart[slot] = 0;
  }

  f.close();
}

// Selected days are the days on which a period starts. End is exclusive.
static bool noWaterPeriodMatches(int mask, int start, int end, int weekday, int minute) {
  if (weekday < 0 || weekday > 6 || minute < 0 || minute >= 1440) return false;
  if (start < 0 || start >= 1440 || end < 0 || end >= 1440) return false;
  if (start == end) return (mask & (1 << weekday)) != 0;
  if (start < end) return (mask & (1 << weekday)) != 0 && minute >= start && minute < end;
  return ((mask & (1 << weekday)) != 0 && minute >= start) ||
         ((mask & (1 << ((weekday + 6) % 7))) != 0 && minute < end);
}

static bool noWaterPeriodActiveNow() {
  const time_t epoch = time(nullptr);
  struct tm local;
  if (epoch < 1609459200 || !localtime_r(&epoch, &local)) return false;
  for (int i = 0; i < NO_WATER_PERIODS; ++i) {
    if (noWaterEnabled[i] && noWaterPeriodMatches(noWaterDays[i], noWaterStart[i], noWaterEnd[i], local.tm_wday, local.tm_hour * 60 + local.tm_min)) return true;
  }
  return false;
}

static void enforceNoWaterPeriod() {
  if (!noWaterPeriodActiveNow()) return;
  for (int z = 0; z < (int)zonesCount; ++z) {
    if (pendingStart[z]) {
      pendingStart[z] = false;
      logEvent(z, "CANCELLED", "NO WATERING", false);
    }
    if (zoneActive[z] && !zoneStartedManual[z]) turnOffZone(z);
  }
}

static bool windBlocksZone(int z) {
  return z >= 0 && z < (int)MAX_ZONES && windActive && zoneWindDelayEnabled[z];
}

static void stopAutoZonesForBlock() {
  for (int z = 0; z < (int)zonesCount; ++z) {
    if (zoneActive[z] && !zoneStartedManual[z] &&
        (!systemMasterEnabled || isBlockedNow() || rainActive || windBlocksZone(z))) turnOffZone(z);
  }
}

void updateStatusPixel() {
  if (!statusPixelReady) return;

  // Manual watering can run during a delay. Show actual watering first.
  if (anyZoneActive()) {
    statusPixelSet(0, 0, statusPixelPulseLevel(1600, 2, 30));
  } else if (rainActive || windActive || isBlockedNow()) {
    statusPixelSet(statusPixelPulseLevel(2200, 2, 26), 0, 0);
  } else {
    statusPixelSet(0, statusPixelWindowOn(3000, 0, 450) ? 18 : 0, 0);
  }
}

// --- Cancel helper: cancel a (would-be) start instead of queueing ---
static inline void cancelStart(int z, const char* reason, bool dueToRain) {
  if (z >= 0 && z < (int)MAX_ZONES) pendingStart[z] = false; // ensure not queued
  logEvent(z, "CANCELLED", reason, dueToRain);               // record why it was cancelled
}

static bool i2cPing(uint8_t addr) {
  I2Cbus.beginTransmission(addr);
  return (I2Cbus.endTransmission() == 0);
}

static String cleanName(String s) {
  s.trim(); s.replace("\r",""); s.replace("\n","");
  if (s.length() > 32) s = s.substring(0,32);
  return s;
}

static String cleanMeteoModel(String s) {
  s.trim();
  s.toLowerCase();
  String out; out.reserve(s.length());
  for (size_t i = 0; i < s.length(); ++i) {
    char c = s[i];
    if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
      out += c;
    }
  }
  if (!out.length() || out == "auto" || out == "forecast" || out == "best") out = "best_match";
  // Compatibility for older configs that stored provider/endpoint names.
  if (out == "gfs" || out == "noaa") out = "gfs_seamless";
  else if (out == "icon" || out == "dwd-icon" || out == "dwd_icon") out = "icon_seamless";
  else if (out == "ecmwf") out = "ecmwf_ifs025";
  else if (out == "meteofrance" || out == "meteo-france" || out == "meteo_france") out = "meteofrance_seamless";
  else if (out == "jma") out = "jma_seamless";
  else if (out == "cma") out = "cma_grapes_global";
  else if (out == "gem") out = "gem_seamless";
  else if (out == "bom") out = "bom_access_global";
  else if (out == "ukmo") out = "ukmo_seamless";
  return out;
}

static bool isKnownMeteoModel(const String& s) {
  return (s == "best_match" ||
          s == "gfs_seamless" ||
          s == "icon_seamless" || s == "icon_global" || s == "icon_eu" ||
          s == "ecmwf_ifs025" ||
          s == "meteofrance_seamless" ||
          s == "jma_seamless" ||
          s == "cma_grapes_global" ||
          s == "gem_seamless" ||
          s == "bom_access_global" || s == "ukmo_seamless");
}

static bool isMeteoErrorPayload(const String& payload) {
  if (payload.indexOf("\"error\"") == -1) return false;
  JsonDocument js;
  if (deserializeJson(js, payload) != DeserializationError::Ok) return false;
  return (js["error"] | false) == true;
}

static String meteoErrorReason(const String& payload) {
  JsonDocument js;
  if (deserializeJson(js, payload) != DeserializationError::Ok) return "";
  if ((js["error"] | false) != true) return "";
  return js["reason"] | "";
}

static String meteoBaseUrl(const String& model, bool useForecastEndpoint) {
  (void)model;
  (void)useForecastEndpoint;
  return "https://api.open-meteo.com/v1/forecast";
}

static String httpGetMeteo(const String& url, int& code, uint16_t timeoutMs) {
  WiFiClientSecure secure;   // <-- This one should be created first
  HTTPClient http;           // <-- This one second
  secure.setInsecure();
  secure.setHandshakeTimeout(5);
  http.setConnectTimeout(3000);
  http.setTimeout(timeoutMs);
  http.begin(secure, url);
  code = http.GET();
  String payload = (code > 0) ? http.getString() : "";
  http.end();
  return payload;
}

static uint16_t meteoHttpTimeoutMs() {
  const int rssi = WiFi.RSSI();
  return (WiFi.status() == WL_CONNECTED && rssi >= -75) ? 6000 : 3000;
}

static inline bool isValidLatLon(float lat, float lon) {
  return isfinite(lat) && isfinite(lon) && lat >= -90.0f && lat <= 90.0f && lon >= -180.0f && lon <= 180.0f;
}

static bool parseLatLon(const String& s, float& lat, float& lon) {
  String t = s; t.trim();
  if (!t.length()) return false;
  int sep = t.indexOf(',');
  if (sep < 0) sep = t.indexOf(' ');
  if (sep < 0) return false;
  String a = t.substring(0, sep);
  String b = t.substring(sep + 1);
  a.trim(); b.trim();
  if (!a.length() || !b.length()) return false;
  float la = a.toFloat();
  float lo = b.toFloat();
  if (!isValidLatLon(la, lo)) return false;
  lat = la; lon = lo;
  return true;
}

static String meteoLocationLabel() {
  if (meteoLocation.length()) return meteoLocation;
  if (isValidLatLon(meteoLat, meteoLon)) {
    return String(meteoLat, 4) + "," + String(meteoLon, 4);
  }
  return String("-");
}

static const char* meteoCodeToMain(int code) {
  if (code == 0) return "Clear";
  if (code >= 1 && code <= 3) return "Cloudy";
  if (code == 45 || code == 48) return "Fog";
  if (code >= 51 && code <= 57) return "Drizzle";
  if (code >= 61 && code <= 67) return "Rain";
  if (code >= 71 && code <= 77) return "Snow";
  if (code >= 80 && code <= 82) return "Showers";
  if (code >= 85 && code <= 86) return "Snow";
  if (code >= 95) return "Thunder";
  return "Unknown";
}

static const char* meteoCodeToDesc(int code) {
  switch (code) {
    case 0:  return "Clear sky";
    case 1:  return "Mainly clear";
    case 2:  return "Partly cloudy";
    case 3:  return "Overcast";
    case 45: return "Fog";
    case 48: return "Rime fog";
    case 51: return "Light drizzle";
    case 53: return "Moderate drizzle";
    case 55: return "Dense drizzle";
    case 56: return "Freezing drizzle";
    case 57: return "Dense freezing drizzle";
    case 61: return "Slight rain";
    case 63: return "Moderate rain";
    case 65: return "Heavy rain";
    case 66: return "Freezing rain";
    case 67: return "Heavy freezing rain";
    case 71: return "Slight snow";
    case 73: return "Moderate snow";
    case 75: return "Heavy snow";
    case 77: return "Snow grains";
    case 80: return "Rain showers";
    case 81: return "Heavy showers";
    case 82: return "Violent showers";
    case 85: return "Snow showers";
    case 86: return "Heavy snow showers";
    case 95: return "Thunderstorm";
    case 96: return "Thunderstorm hail";
    case 99: return "Thunderstorm heavy hail";
    default: return "Unknown";
  }
}

static inline bool meteoCodeIsWet(int code) {
  return (code >= 51 && code <= 67) || (code >= 71 && code <= 77) ||
         (code >= 80 && code <= 86) || (code >= 95);
}

static float normalizeDegrees360(float deg) {
  if (!isfinite(deg)) return NAN;
  while (deg < 0.0f) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

static const char* meteoWindDirectionToCompass(float deg) {
  static const char* DIRS[16] = {
    "N", "NNE", "NE", "ENE",
    "E", "ESE", "SE", "SSE",
    "S", "SSW", "SW", "WSW",
    "W", "WNW", "NW", "NNW"
  };
  float norm = normalizeDegrees360(deg);
  if (!isfinite(norm)) return "";
  int idx = (int)floor((norm + 11.25f) / 22.5f) & 15;
  return DIRS[idx];
}

static String formatWindDirection(float deg) {
  float norm = normalizeDegrees360(deg);
  if (!isfinite(norm)) return String("--");
  char buf[24];
  snprintf(buf, sizeof(buf), "%s (%d deg)", meteoWindDirectionToCompass(norm), (int)lroundf(norm));
  return String(buf);
}

static void drawWindCompass(int cx, int cy, int r, float deg, uint16_t bg) {
  tft.fillRect(cx - r - 3, cy - r - 8, r * 2 + 7, r * 2 + 14, bg);
  tft.drawCircle(cx, cy, r, C_EDGE);
  tft.drawFastVLine(cx, cy - r + 2, r * 2 - 3, C_EDGE);
  tft.drawFastHLine(cx - r + 2, cy, r * 2 - 3, C_EDGE);

  tft.setTextSize(1);
  tft.setTextColor(C_MUTED);
  tft.setCursor(cx - 3, cy - r - 7);
  tft.print("N");

  float norm = normalizeDegrees360(deg);
  if (!isfinite(norm)) {
    tft.setTextColor(C_MUTED);
    tft.setCursor(cx - 3, cy - 3);
    tft.print("-");
    return;
  }

  float rad = norm * PI / 180.0f;
  int tipX = cx + (int)lroundf(sinf(rad) * (r - 2));
  int tipY = cy - (int)lroundf(cosf(rad) * (r - 2));
  int tailX = cx - (int)lroundf(sinf(rad) * 4.0f);
  int tailY = cy + (int)lroundf(cosf(rad) * 4.0f);
  tft.drawLine(tailX, tailY, tipX, tipY, C_ACCENT);
  tft.fillCircle(tipX, tipY, 2, C_ACCENT);

  const char* dir = meteoWindDirectionToCompass(norm);
  tft.setTextColor(C_TEXT);
  int16_t bx, by; uint16_t bw, bh;
  tft.getTextBounds(dir, 0, 0, &bx, &by, &bw, &bh);
  tft.setCursor(cx - (int)bw / 2, cy + r + 2);
  tft.print(dir);
}

static void drawWeatherCloud(int x, int y, int s, uint16_t color) {
  const int cy = y + s * 3 / 5;
  tft.fillCircle(x + s * 3 / 10, cy, max(2, s / 5), color);
  tft.fillCircle(x + s / 2, y + s * 9 / 20, max(3, s / 4), color);
  tft.fillCircle(x + s * 7 / 10, cy, max(2, s / 5), color);
  tft.fillRoundRect(x + s / 5, cy - s / 7, s * 3 / 5, s / 3, max(2, s / 8), color);
}

static void drawWeatherRain(int x, int y, int s, uint16_t color, bool heavy) {
  const int top = y + s * 7 / 10;
  const int len = max(4, s / 5);
  for (int i = 0; i < (heavy ? 4 : 3); ++i) {
    int dx = x + s / 5 + i * s / 5;
    tft.drawLine(dx, top + (i & 1), dx - s / 12, top + len + (i & 1), color);
  }
}

static void drawWeatherSnow(int x, int y, int s, uint16_t color) {
  const int top = y + s * 7 / 10;
  for (int i = 0; i < 3; ++i) {
    int cx = x + s / 4 + i * s / 4;
    int cy = top + ((i & 1) ? s / 8 : 0);
    tft.drawFastHLine(cx - 2, cy, 5, color);
    tft.drawFastVLine(cx, cy - 2, 5, color);
  }
}

static void drawWeatherIcon(int x, int y, int s, int code, uint16_t bg) {
  if (s < 18) s = 18;
  tft.fillRect(x, y, s, s, bg);

  const uint16_t sun = C_ACCENT;
  const uint16_t cloud = RGB(178, 194, 220);
  const uint16_t rain = RGB(72, 170, 255);
  const uint16_t snow = RGB(225, 245, 255);
  const uint16_t fog = RGB(150, 165, 190);
  const uint16_t storm = RGB(255, 215, 80);

  if (code < 0) {
    tft.drawCircle(x + s / 2, y + s / 2, s / 3, C_EDGE);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED);
    tft.setCursor(x + s / 2 - 3, y + s / 2 - 3);
    tft.print("?");
    return;
  }

  if (code == 0) {
    int cx = x + s / 2, cy = y + s / 2, r = s / 5;
    tft.fillCircle(cx, cy, r, sun);
    tft.drawFastHLine(x + 2, cy, s - 4, sun);
    tft.drawFastVLine(cx, y + 2, s - 4, sun);
    tft.drawLine(x + s / 5, y + s / 5, x + s * 4 / 5, y + s * 4 / 5, sun);
    tft.drawLine(x + s * 4 / 5, y + s / 5, x + s / 5, y + s * 4 / 5, sun);
  } else if (code == 1 || code == 2) {
    tft.fillCircle(x + s / 3, y + s / 3, s / 5, sun);
    drawWeatherCloud(x + s / 8, y + s / 5, s * 4 / 5, cloud);
  } else if (code == 3) {
    drawWeatherCloud(x + s / 10, y + s / 5, s * 4 / 5, cloud);
    drawWeatherCloud(x + s / 5, y + s / 8, s * 7 / 10, RGB(135, 152, 180));
  } else if (code == 45 || code == 48) {
    drawWeatherCloud(x + s / 10, y + s / 8, s * 4 / 5, cloud);
    for (int i = 0; i < 3; ++i) {
      int yy = y + s * 13 / 20 + i * s / 8;
      tft.drawFastHLine(x + s / 8, yy, s * 3 / 4, fog);
    }
  } else if ((code >= 51 && code <= 67) || (code >= 80 && code <= 82)) {
    drawWeatherCloud(x + s / 10, y + s / 8, s * 4 / 5, cloud);
    drawWeatherRain(x + s / 10, y + s / 8, s * 4 / 5, rain, code >= 63 || code >= 81);
  } else if ((code >= 71 && code <= 77) || (code >= 85 && code <= 86)) {
    drawWeatherCloud(x + s / 10, y + s / 8, s * 4 / 5, cloud);
    drawWeatherSnow(x + s / 10, y + s / 8, s * 4 / 5, snow);
  } else if (code >= 95) {
    drawWeatherCloud(x + s / 10, y + s / 8, s * 4 / 5, cloud);
    tft.fillTriangle(x + s / 2, y + s * 11 / 20,
                     x + s * 2 / 5, y + s * 7 / 10,
                     x + s * 3 / 5, y + s * 7 / 10, storm);
    tft.fillTriangle(x + s * 3 / 5, y + s * 7 / 10,
                     x + s * 9 / 20, y + s * 19 / 20,
                     x + s * 7 / 10, y + s * 7 / 10, storm);
  } else {
    tft.drawCircle(x + s / 2, y + s / 2, s / 3, C_EDGE);
    tft.drawFastHLine(x + s / 3, y + s / 2, s / 3, C_MUTED);
  }
}

// Daily forecasts can include yesterday; select today using the current hourly date.
static int forecastDayIndex(JsonArray dates, const char* currentHour) {
  if (!currentHour || strlen(currentHour) < 10) return -1;
  for (size_t i = 0; i < dates.size(); ++i) {
    const char* date = dates[i].as<const char*>();
    if (date && strlen(date) == 10 && strncmp(date, currentHour, 10) == 0) return (int)i;
  }
  return -1;
}

static bool daylightIsCurrent() {
  time_t now = time(nullptr);
  if (now < 1609459200 || !daylightDate[0]) return false;
  now += daylightUtcOffsetSec;
  struct tm local;
  if (!gmtime_r(&now, &local)) return false;
  char date[11];
  strftime(date, sizeof(date), "%Y-%m-%d", &local);
  return strcmp(date, daylightDate) == 0;
}

static time_t parseLocalIsoTime(const char* s) {
  if (!s) return 0;
  if (strlen(s) < 16) return 0;
  struct tm tmv = {};
  tmv.tm_year = atoi(s) - 1900;
  tmv.tm_mon  = atoi(s + 5) - 1;
  tmv.tm_mday = atoi(s + 8);
  tmv.tm_hour = atoi(s + 11);
  tmv.tm_min  = atoi(s + 14);
  tmv.tm_sec  = 0;
  tmv.tm_isdst = -1;
  time_t t = mktime(&tmv);
  return (t < 0) ? 0 : t;
}

static int readTankRaw() {
  if (!isValidAdcPin(tankLevelPin)) return -1;
  const int samples = 16;
  uint32_t total = 0;
  for (int i = 0; i < samples; ++i) {
    total += analogRead(tankLevelPin);
    delayMicroseconds(200);
  }
  return (int)(total / samples);
}

int tankPercent() {
  if (tankLevelPin == -1) return 0;
  if (!isValidAdcPin(tankLevelPin)) {
    static bool warned = false;
    if (!warned) {
      #if defined(CONFIG_IDF_TARGET_ESP32)
      Serial.printf("[TANK] Invalid ADC pin %d. Set tankLevelPin to GPIO32-39 for ESP32.\n", tankLevelPin);
      #else
      Serial.printf("[TANK] Invalid ADC pin %d. Set tankLevelPin to GPIO1-20 for ESP32-S3.\n", tankLevelPin);
      #endif
      warned = true;
    }
    return 0;
  }
  int raw = readTankRaw();
  if (raw < 0) return 0;
  int pct = map(raw, tankEmptyRaw, tankFullRaw, 0, 100);
  return constrain(pct, 0, 100);
}

bool isTankLow() {
  if (!tankEnabled) return true; // tank disabled => treat as low to force mains
  return tankPercent() <= tankLowThresholdPct;
}

int moistureRaw() {
  if (!moistureProbeEnabled || moistureUseMeteo) return -1;
  if (!isValidAdcPin(moisturePin)) return -1;
  const int N = 8;
  uint32_t acc = 0;
  for (int i = 0; i < N; i++) { acc += analogRead(moisturePin); delayMicroseconds(200); }
  return (int)(acc / N);
}

int meteoMoistureVolumePercent() {
  if (!moistureProbeEnabled || !moistureUseMeteo || meteoMoisturePct < 0) return -1;
  if (millis() - meteoMoistureFetchedMs >= 2UL * 60UL * 60UL * 1000UL) return -1;
  return meteoMoisturePct;
}

int moisturePercent() {
  if (!moistureProbeEnabled) return -1;
  if (moistureUseMeteo) {
    const int volumePct = meteoMoistureVolumePercent();
    if (volumePct < 0) return -1;
    if (volumePct <= METEO_DRY_VOLUME_PCT) return 0;
    if (volumePct <= 8) return map(volumePct, METEO_DRY_VOLUME_PCT, 8, 0, 5);
    if (volumePct <= 18) return map(volumePct, 8, 18, 5, 25);
    if (volumePct <= 23) return map(volumePct, 18, 23, 25, 50);
    if (volumePct <= METEO_WET_VOLUME_PCT) return map(volumePct, 23, METEO_WET_VOLUME_PCT, 50, 100);
    return 100;
  }
  const int raw = moistureRaw();
  if (raw < 0) return -1;
  if (moistureDryRaw == moistureWetRaw) return -1;
  int pct = map(raw, moistureDryRaw, moistureWetRaw, 0, 100);
  return constrain(pct, 0, 100);
}

bool isSoilWetForSmartSkip() {
  if (!moistureProbeEnabled) return false;
  const int pct = moisturePercent();
  return (pct >= 0 && pct >= moistureSkipThresholdPct);
}

String sourceModeText() {
  if (!tankEnabled) return "Tank Disabled";
  if (justUseTank)  return "Force: Tank";
  if (justUseMains) return "Force: Mains";
  return isTankLow() ? "Auto: Mains" : "Auto: Tank";
}

static inline void chooseWaterSource(const char*& src, bool& mainsOn, bool& tankOn) {
  mainsOn = false; tankOn = false;
  if (!tankEnabled) { src = "Tank Disabled"; mainsOn = true; return; }
  if (justUseTank)  { src = "Tank";  tankOn  = true; return; }
  if (justUseMains) { src = "Mains"; mainsOn = true; return; }
  if (isTankLow())  { src = "Mains"; mainsOn = true; return; }
  src = "Tank"; tankOn = true;
}

bool physicalRainNowRaw() {
  if (!rainSensorEnabled) return false;
  if (rainSensorPin < 0 || rainSensorPin > 39) {
    static bool warned = false;
    if (!warned) {
      Serial.printf("[RAIN] Invalid rainSensorPin=%d; ignoring sensor.\n", rainSensorPin);
      warned = true;
    }
    return false;
  }
  pinMode(rainSensorPin, INPUT_PULLUP);
  int v = digitalRead(rainSensorPin); // LOW=dry, HIGH=wet (NC default)
  bool wet = (v == HIGH);
  if (rainSensorInvert) wet = !wet;
  return wet;
}

String rainDelayCauseText() {
  if (!rainDelayEnabled) return "Disabled";

  time_t now = time(nullptr);

  // Not currently raining, check for active cooldown with countdown
  if (!rainActive) {
    if (rainCooldownUntilEpoch && now < (time_t)rainCooldownUntilEpoch) {
      uint32_t rem = (uint32_t)(rainCooldownUntilEpoch - now); // seconds left
      // Round up to minutes so "59s" still shows as "1m"
      uint32_t mins = (rem + 59U) / 60U;

      char buf[40];

      if (mins >= 60U) {
        uint32_t h = mins / 60U;
        uint32_t m = mins % 60U;
        if (m > 0U) {
          // Example: "After-Rain Delay 1h 05m"
          snprintf(buf, sizeof(buf), "After-Rain Delay %luh %lum",
                   (unsigned long)h, (unsigned long)m);
        } else {
          // Example: "After-Rain Delay 2h"
          snprintf(buf, sizeof(buf), "After-Rain Delay %luh",
                   (unsigned long)h);
        }
      } else {
        // Under 1 hour: "After-Rain Delay 23m"
        snprintf(buf, sizeof(buf), "After-Rain Delay %lum",
                 (unsigned long)mins);
      }

      return String(buf);
    }

    if (!systemMasterEnabled) return "Master Off";
    if (isPausedNow())        return "Paused";
    if (windActive)           return "Windy";
    return "None";
  }

  // Currently in a rain-delay state
  if (rainByWeatherActive && rainBySensorActive) return "Both";
  if (rainByWeatherActive) return "Raining";
  if (rainBySensorActive)  return "Sensor Wet";
  return "Active";
}

static const char* kHost = "espirrigation";

static void mdnsStart() {
  MDNS.end(); // in case it was running
  if (MDNS.begin(kHost)) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("arduino", "tcp", 3232); // keep OTA discoverable after restart
    Serial.println("[mDNS] started: http://espirrigation.local/");
  } else {
    Serial.println("[mDNS] begin() failed");
  }
}

// ---------- GPIO fallback helpers ----------
inline bool isValidOutputPin(int pin);

inline int gpioLevelForPolarity(bool on, bool activeLow) {
  if (activeLow) {
    // Active-LOW: LOW = ON, HIGH = OFF
    return on ? LOW : HIGH;
  } else {
    // Active-HIGH: HIGH = ON, LOW = OFF
    return on ? HIGH : LOW;
  }
}

inline int gpioLevel(bool on) {
  return gpioLevelForPolarity(on, gpioActiveLow);
}

inline void gpioInitOutput(int pin, bool activeLow) {
  if (!isValidOutputPin(pin)) return;
  pinMode(pin, OUTPUT);
  digitalWrite(pin, gpioLevelForPolarity(false, activeLow));  // ensure OFF
}

inline void gpioZoneWrite(int z, bool on) {
  if (z < 0 || z >= (int)MAX_ZONES) return;
  int pin = zonePins[z];
  if (!isValidOutputPin(pin)) return;
  digitalWrite(pin, gpioLevelForPolarity(on, zoneGpioActiveLow[z]));
}

inline void gpioSourceWrite(bool mainsOn, bool tankOn) {
  bool mainsOk = isValidOutputPin(mainsPin);
  bool tankOk  = isValidOutputPin(tankPin);
  if (mainsOk) digitalWrite(mainsPin, gpioLevelForPolarity(mainsOn, mainsGpioActiveLow));
  if (tankOk)  digitalWrite(tankPin,  gpioLevelForPolarity(tankOn, tankGpioActiveLow));
}

inline void gpioPowerSupplyWrite(bool on) {
  if (!isValidOutputPin(powerSupplyPin)) return;
  digitalWrite(powerSupplyPin, gpioLevelForPolarity(on, powerSupplyActiveLow));
}

inline void setWaterSourceRelays(bool mainsOn, bool tankOn) {
  // -1 disables the source output on both GPIO and onboard PCF relays.
  mainsOn = mainsOn && mainsPin != -1;
  tankOn = tankOn && tankPin != -1;
  if (mainsOn || tankOn) gpioPowerSupplyWrite(true);

  // Prefer PCF outputs for the classic wiring; otherwise drive the configured GPIO pins.
  if (!useGpioFallback) {
    // Disabled source outputs are available to zones 5 and 6.
    // Preserve those zone states when another zone changes the water source.
    if (mainsPin == -1) mainsOn = zonesCount > 4 && zoneActive[4];
    if (tankPin == -1) tankOn = zonesCount > 5 && zoneActive[5];
    // PCF8574: active-LOW
    pcfOut.digitalWrite(mainsChannel, mainsOn ? LOW : HIGH);
    pcfOut.digitalWrite(tankChannel,  tankOn  ? LOW : HIGH);
  } else {
    gpioSourceWrite(mainsOn, tankOn);
  }

  if (!mainsOn && !tankOn && !anyZoneActive()) gpioPowerSupplyWrite(false);
}

inline bool useExpanderForZone(int z) {
  if (useGpioFallback) return false;
  // P4/P5 become zone outputs independently when their source relay is disabled.
  if (z < 0 || z >= ALL_P) return false;
  if (z == 4) return mainsPin == -1;
  if (z == 5) return tankPin == -1;
  return true;
}

// Duration helper: slot=1 (primary) or 2 (secondary) with fallback to primary
static inline unsigned long durationForSlot(int z, int slot) {
  if (z < 0 || z >= (int)MAX_ZONES) return 0;
  if (slot == 2 && enableStartTime2[z]) {
    unsigned long m = (duration2Min[z] >= 0) ? (unsigned long)duration2Min[z] : 0;
    unsigned long s = (duration2Sec[z] >= 0) ? (unsigned long)duration2Sec[z] : 0;
    unsigned long tot = m * 60UL + s;
    if (tot > 0) return tot;
  }
  unsigned long m = (durationMin[z] >= 0) ? (unsigned long)durationMin[z] : 0;
  unsigned long s = (durationSec[z] >= 0) ? (unsigned long)durationSec[z] : 0;
  return m * 60UL + s;
}

static float smartWateringReferenceTempC() {
  if (smartTempBasis == 1) return todayMax_C;
  if (smartTempBasis == 2) {
    return (isfinite(todayMin_C) && isfinite(todayMax_C)) ? (todayMin_C + todayMax_C) / 2.0f : NAN;
  }
  if (isfinite(curTempC)) return curTempC;
  if (isfinite(todayMax_C)) return todayMax_C;
  return NAN;
}

static bool smartRunTime2Allowed(int slot) {
  if (slot != 2 || !smartWateringEnabled || !smartRunTime2TempEnabled) return true;
  const float tempC = smartWateringReferenceTempC();
  return isfinite(tempC) && tempC > smartRunTime2AboveTempC;
}

static float temperatureForDisplay(float tempC) {
  if (!isfinite(tempC) || !tempUseFahrenheit) return tempC;
  return tempC * 9.0f / 5.0f + 32.0f;
}

static char temperatureUnitChar() {
  return tempUseFahrenheit ? 'F' : 'C';
}

// Hysteresis applies only when leaving a band. Direct jumps still select the correct band.
static int smartRuleForTemperature(float t, int previous, float cool, float hot, float veryHot, float h) {
  if (!isfinite(t)) return -1;
  if (t >= veryHot) return 3;
  if (previous == 3 && t >= veryHot - h) return 3;
  if (t >= hot) return 2;
  if (previous >= 2 && t >= hot - h) return 2;
  if (t < cool) return 0;
  if (previous == 0 && t < cool + h) return 0;
  return 1;
}

static int smartCurrentRule() {
  smartRuleState = smartRuleForTemperature(smartWateringReferenceTempC(), smartRuleState,
                                          smartCoolTempC, smartHotTempC, smartVeryHotTempC, smartHysteresisC);
  return smartRuleState;
}

static int smartRuleAdjustment(int rule, int cool, int hot, int veryHot) {
  if (rule == 0) return cool;
  if (rule == 2) return hot;
  if (rule == 3) return veryHot;
  return 0;
}

static float smartMoistureRuntimeFactor(int wetPct, int skipPct, int dryBonusPct) {
  if (wetPct < 0) return 1.0f;
  if (skipPct <= 0) return 0.0f;
  if (wetPct >= skipPct) return 0.0f;
  const int dryCutoffPct = min(25, max(1, skipPct / 2));
  if (wetPct < dryCutoffPct) {
    const float dryShare = 1.0f - (float)wetPct / (float)dryCutoffPct;
    return 1.0f + (float)dryBonusPct / 100.0f * dryShare;
  }
  const float wetShare = (float)(wetPct - dryCutoffPct) / (float)(skipPct - dryCutoffPct);
  return 1.0f - wetShare * wetShare;
}

static float smartFactorForZone(int z, String* reason = nullptr) {
  if (!smartWateringEnabled) return 1.0f;

  const float actualRain24h = last24hActualRain();
  const float forecastRain24h = isfinite(rainNext24h_mm) ? rainNext24h_mm : 0.0f;
  const int wetPct = moisturePercent();

  if (actualRain24h > smartActualRainSkipMm) {
    if (reason) *reason = "Rain recorded " + String(actualRain24h, 1) + " mm / limit " + String(smartActualRainSkipMm, 1) + " mm";
    return 0.0f;
  }
  if (forecastRain24h > smartForecastRainSkipMm) {
    if (reason) *reason = "Forecast " + String(forecastRain24h, 1) + " mm / limit " + String(smartForecastRainSkipMm, 1) + " mm";
    return 0.0f;
  }
  if (wetPct >= 0 && wetPct >= moistureSkipThresholdPct) {
    if (reason) *reason = "Moisture " + String(wetPct) + "% / limit " + String(moistureSkipThresholdPct) + "%";
    return 0.0f;
  }


  // Opt-out bypasses runtime adjustments, but keeps rain and wet-soil skip protection.
  if (z >= 0 && z < MAX_ZONES && smartZoneMode[z] == 1) return 1.0f;
  const int rule = smartCurrentRule();
  const bool custom = z >= 0 && z < MAX_ZONES && smartZoneMode[z] == 2;
  const int pct = smartRuleAdjustment(rule, custom ? smartZoneCoolPct[z] : smartCoolAdjustPct,
                                     custom ? smartZoneHotPct[z] : smartHotAdjustPct,
                                     custom ? smartZoneVeryHotPct[z] : smartVeryHotAdjustPct);
  float factor = (100.0f + pct) / 100.0f * smartSeasonalPct / 100.0f;

  if (actualRain24h > 0.0f && actualRain24h <= smartActualRainSkipMm) {
    factor *= (100.0f + smartLightRainAdjustPct) / 100.0f;
  }
  factor *= smartMoistureRuntimeFactor(wetPct, moistureSkipThresholdPct, smartDryMoistureBonusPct);
  if (reason && factor <= 0.0f) {
    if (!smartSeasonalPct) *reason = "Seasonal setting is 0%";
    else if (pct <= -100) *reason = "Temperature adjustment is -100%";
    else *reason = "Light rain adjustment is -100%";
  }
  return constrain(factor, 0.0f, 1.0f + min(smartMaximumIncreasePct, 100) / 100.0f);
}

static float smartWateringFactor() {
  return smartFactorForZone(-1);
}

static unsigned long smartLimitRuntime(unsigned long base, float factor, int minimumMin, int maximumIncreasePct) {
  if (base == 0 || factor <= 0.0f) return 0;
  const unsigned long cap = (unsigned long)lroundf(base * (1.0f + maximumIncreasePct / 100.0f));
  // A minimum prevents shortening; it never lengthens a schedule already shorter than the minimum.
  const unsigned long floorSec = min(base, (unsigned long)minimumMin * 60UL);
  const unsigned long adjusted = (unsigned long)lroundf(base * factor);
  return max(1UL, min(cap, max(floorSec, adjusted)));
}

static unsigned long smartWateringDurationForSlot(int z, int slot) {
  if (!smartRunTime2Allowed(slot)) return 0;
  unsigned long base = durationForSlot(z, slot);
  if (!smartWateringEnabled || base == 0) return base;

  const float factor = smartFactorForZone(z);
  // The temperature-triggered second run uses its saved time. Smart skip rules still apply.
  if (slot == 2 && smartRunTime2TempEnabled) return factor <= 0.0f ? 0 : base;
  return smartLimitRuntime(base, factor, smartMinimumMin, min(smartMaximumIncreasePct, 100));
}

inline bool isValidAdcPin(int pin) {
  #if defined(CONFIG_IDF_TARGET_ESP32)
  // Classic ESP32: use ADC1 only so readings still work while Wi-Fi is active.
  return (pin >= 32 && pin <= 39);
  #else
  // ESP32-S3 ADC pins: GPIO1..20 (ADC1: 1-10, ADC2: 11-20)
  return (pin >= 1 && pin <= 20);
  #endif
}

inline bool isValidPhotoPin(int pin) {
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
  return (pin >= 1 && pin <= 40) && isValidGpioPin(pin);
  #else
  return isValidAdcPin(pin);
  #endif
}

inline bool isValidGpioPin(int pin) {
  if (pin < 0) return false;
  if (!GPIO_IS_VALID_GPIO((gpio_num_t)pin)) return false;
  #if defined(CONFIG_IDF_TARGET_ESP32)
  if (pin >= 6 && pin <= 11) return false; // SPI flash/PSRAM pins on classic ESP32
  #endif
  return true;
}

inline bool isValidOutputPin(int pin) {
  if (pin < 0) return false;
  if (!GPIO_IS_VALID_OUTPUT_GPIO((gpio_num_t)pin)) return false;
  #if defined(CONFIG_IDF_TARGET_ESP32)
  if (pin >= 6 && pin <= 11) return false; // SPI flash/PSRAM pins on classic ESP32
  #endif
  return true;
}

inline bool isUnsafeTftPin(int pin) {
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
  // ESP32-S3:
  // - 0/3/45/46 are strapping pins
  // - 26..32 are typically used for flash/PSRAM
  // - 33..37 are also reserved on octal PSRAM modules
  // GPIO19/20 are USB by default, but still usable as GPIO if USB is not needed.
  return (pin == 0 || pin == 3 || pin == 45 || pin == 46 ||
          (pin >= 26 && pin <= 32) || (pin >= 33 && pin <= 37));
  #else
  return (pin == 0 || pin == 19 || pin == 20 || pin == 45 || pin == 46 ||
          (pin >= 9 && pin <= 14) || (pin >= 35 && pin <= 38));
  #endif
}

inline bool isValidTftSignalPin(int pin) {
  return isValidOutputPin(pin) && !isUnsafeTftPin(pin);
}

inline bool isValidOptionalTftPin(int pin) {
  return (pin == -1) || isValidTftSignalPin(pin);
}

inline bool isValidTftDimension(int v) {
  return (v >= 120 && v <= 400);
}

static bool tryParseStrictInt(const String& raw, int &out) {
  String s = raw;
  s.trim();
  if (!s.length()) return false;
  char* end = nullptr;
  long v = strtol(s.c_str(), &end, 10);
  if (end == s.c_str() || *end != '\0') return false;
  out = (int)v;
  return true;
}

static bool parseRequiredIntArg(const String& raw, int &out, String &err, const __FlashStringHelper* label) {
  String s = raw;
  s.trim();
  if (!s.length()) {
    err += String(label) + " is blank\n";
    return false;
  }
  if (!tryParseStrictInt(s, out)) {
    err += String(label) + " is not a valid integer: " + s + "\n";
    return false;
  }
  return true;
}

static void warnPinConflict(const char* aName, int aPin, const char* bName, int bPin) {
  if (aPin < 0 || bPin < 0) return;
  if (aPin != bPin) return;
  Serial.printf("[PIN] Conflict: %s and %s both on GPIO%d\n", aName, bName, aPin);
}

static void sanitizePinConfig() {
  auto clampGpio = [](int &p) {
    if (p != -1 && !isValidGpioPin(p)) p = -1;
  };
  auto clampOutputGpio = [](int &p) {
    if (p != -1 && !isValidOutputPin(p)) p = -1;
  };

  // Zone + source GPIOs
  for (uint8_t i = 0; i < MAX_ZONES; i++) {
    clampOutputGpio(zonePins[i]);
  }
  clampOutputGpio(mainsPin);
  clampOutputGpio(tankPin);
  clampOutputGpio(powerSupplyPin);

  // Optional inputs
  clampGpio(rainSensorPin);
  clampGpio(manualSelectPin);
  clampGpio(manualStartPin);
  clampOutputGpio(dhtSensorPin);

  // ADC-only pins
  #if defined(CONFIG_IDF_TARGET_ESP32)
  if (tankLevelPin != -1 && !isValidAdcPin(tankLevelPin)) tankLevelPin = 34; // safe default on classic ESP32
  #else
  if (tankLevelPin != -1 && !isValidAdcPin(tankLevelPin)) tankLevelPin = 1;  // safe default on ESP32-S3
  #endif
  if (moisturePin != -1 && !isValidAdcPin(moisturePin)) moisturePin = -1;
  if (!isValidPhotoPin(photoPin)) photoPin = -1;

  // TFT pins: fall back to safe defaults if invalid/unsafe
  if (!isValidTftSignalPin(tftSclkPin)) tftSclkPin = TFT_SCLK_DEFAULT;
  if (!isValidTftSignalPin(tftMosiPin)) tftMosiPin = TFT_MOSI_DEFAULT;
  if (!isValidTftSignalPin(tftCsPin))   tftCsPin   = TFT_CS_DEFAULT;
  if (!isValidTftSignalPin(tftDcPin))   tftDcPin   = TFT_DC_DEFAULT;

  // Optional TFT pins
  if (!isValidOptionalTftPin(tftRstPin)) tftRstPin = TFT_RST_DEFAULT;
  if (!isValidOptionalTftPin(tftBlPin))  tftBlPin  = TFT_BL_DEFAULT;

  if (!isValidTftDimension(tftPanelWidth))  tftPanelWidth  = TFT_W_DEFAULT;
  if (!isValidTftDimension(tftPanelHeight)) tftPanelHeight = TFT_H_DEFAULT;

  // I2C pins
  if (!isValidGpioPin(i2cSdaPin)) i2cSdaPin = I2C_SDA_DEFAULT;
  if (!isValidGpioPin(i2cSclPin)) i2cSclPin = I2C_SCL_DEFAULT;
}

static void validatePinMap() {
  warnPinConflict("DHT22", dhtSensorPin, "I2C_SDA", i2cSdaPin);
  warnPinConflict("DHT22", dhtSensorPin, "I2C_SCL", i2cSclPin);
  warnPinConflict("DHT22", dhtSensorPin, "RainSensor", rainSensorPin);
  warnPinConflict("DHT22", dhtSensorPin, "TankLevel", tankLevelPin);
  warnPinConflict("DHT22", dhtSensorPin, "Moisture", moisturePin);
  warnPinConflict("DHT22", dhtSensorPin, "ManualSelect", manualSelectPin);
  warnPinConflict("DHT22", dhtSensorPin, "ManualStart", manualStartPin);
  warnPinConflict("DHT22", dhtSensorPin, "StatusPixel", STATUS_PIXEL_PIN);

  // I2C vs sensors
  warnPinConflict("I2C_SDA", i2cSdaPin, "RainSensor", rainSensorPin);
  warnPinConflict("I2C_SCL", i2cSclPin, "RainSensor", rainSensorPin);
  warnPinConflict("I2C_SDA", i2cSdaPin, "TankLevel", tankLevelPin);
  warnPinConflict("I2C_SCL", i2cSclPin, "TankLevel", tankLevelPin);

  // TFT vs board IO
  if (displayEnabled && displayUseTft) {
    warnPinConflict("DHT22", dhtSensorPin, "TFT_SCLK", tftSclkPin);
    warnPinConflict("DHT22", dhtSensorPin, "TFT_MOSI", tftMosiPin);
    warnPinConflict("DHT22", dhtSensorPin, "TFT_CS", tftCsPin);
    warnPinConflict("DHT22", dhtSensorPin, "TFT_DC", tftDcPin);
    warnPinConflict("DHT22", dhtSensorPin, "TFT_RST", tftRstPin);
    warnPinConflict("DHT22", dhtSensorPin, "TFT_BL", tftBlPin);
    warnPinConflict("TFT_CS",  tftCsPin,  "TankLevel", tankLevelPin);
    warnPinConflict("TFT_DC",  tftDcPin,  "LED",       LED_PIN);
    warnPinConflict("TFT_CS",  tftCsPin,  "LED",       LED_PIN);
    warnPinConflict("TFT_DC",  tftDcPin,  "TankLevel", tankLevelPin);
    warnPinConflict("TFT_SCLK",tftSclkPin,"RainSensor",rainSensorPin);
    warnPinConflict("TFT_MOSI",tftMosiPin,"RainSensor",rainSensorPin);
  }
  warnPinConflict("PowerSupply", powerSupplyPin, "I2C_SDA", i2cSdaPin);
  warnPinConflict("PowerSupply", powerSupplyPin, "I2C_SCL", i2cSclPin);
  warnPinConflict("PowerSupply", powerSupplyPin, "RainSensor", rainSensorPin);
  warnPinConflict("PowerSupply", powerSupplyPin, "TankLevel", tankLevelPin);
  if (displayEnabled && displayUseTft) {
    warnPinConflict("PowerSupply", powerSupplyPin, "TFT_SCLK", tftSclkPin);
    warnPinConflict("PowerSupply", powerSupplyPin, "TFT_MOSI", tftMosiPin);
    warnPinConflict("PowerSupply", powerSupplyPin, "TFT_CS", tftCsPin);
    warnPinConflict("PowerSupply", powerSupplyPin, "TFT_DC", tftDcPin);
    warnPinConflict("PowerSupply", powerSupplyPin, "TFT_RST", tftRstPin);
    warnPinConflict("PowerSupply", powerSupplyPin, "TFT_BL", tftBlPin);
  }
  warnPinConflict("PowerSupply", powerSupplyPin, "CityRelay", mainsPin);
  warnPinConflict("PowerSupply", powerSupplyPin, "TankRelay", tankPin);
  warnPinConflict("DHT22", dhtSensorPin, "PowerSupply", powerSupplyPin);
  warnPinConflict("DHT22", dhtSensorPin, "CityRelay", mainsPin);
  warnPinConflict("DHT22", dhtSensorPin, "TankRelay", tankPin);
  for (uint8_t i = 0; i < zonesCount && i < MAX_ZONES; ++i) {
    if (dhtSensorPin >= 0 && dhtSensorPin == zonePins[i]) {
      Serial.printf("[PIN] Conflict: DHT22 and Zone%u both on GPIO%d\n", i + 1, dhtSensorPin);
    }
    char zoneName[8];
    snprintf(zoneName, sizeof(zoneName), "Zone%u", (unsigned)(i + 1));
    warnPinConflict("PowerSupply", powerSupplyPin, zoneName, zonePins[i]);
  }

  // TFT self-collisions
  if (displayEnabled && displayUseTft) {
    warnPinConflict("TFT_SCLK",tftSclkPin,"TFT_MOSI", tftMosiPin);
    warnPinConflict("TFT_CS",  tftCsPin,  "TFT_DC",   tftDcPin);
    warnPinConflict("TFT_CS",  tftCsPin,  "TFT_RST",  tftRstPin);
    warnPinConflict("TFT_CS",  tftCsPin,  "TFT_BL",   tftBlPin);
  }
}

static bool statusPixelPinAvailable(int pin) {
  if (pin < 0 || pin >= SOC_GPIO_PIN_COUNT || !isValidOutputPin(pin)) return false;
  const int assigned[] = {LED_PIN, mainsPin, tankPin, powerSupplyPin, tankLevelPin,
                          rainSensorPin, moisturePin, photoPin, manualSelectPin,
                          manualStartPin, i2cSdaPin, i2cSclPin, dhtSensorPin};
  for (int used : assigned) if (pin == used) return false;
  for (int z = 0; z < zonesCount && z < MAX_ZONES; ++z)
    if (pin == zonePins[z]) return false;
  if (displayEnabled && displayUseTft &&
      (pin == tftSclkPin || pin == tftMosiPin || pin == tftCsPin ||
       pin == tftDcPin || pin == tftRstPin || pin == tftBlPin)) return false;
  return true;
}

static void configureStatusPixel() {
  if (!statusPixelPinAvailable(STATUS_PIXEL_PIN)) {
    if (statusPixelReady) statusPixelSet(0, 0, 0);
    statusPixelReady = false;
    return;
  }
  if (statusPixelReady || !statusPixel.numPixels()) return;
  statusPixel.begin();
  // The pulse levels already limit brightness. Scaling again reduces fade resolution.
  statusPixelReady = true;
  statusPixelLastColor = UINT32_MAX;
}

void statusPixelSet(uint8_t r,uint8_t g,uint8_t b) {
  if (!statusPixelReady) return;
  uint32_t color = statusPixel.Color(r,g,b);
  if (color == statusPixelLastColor) return;
  statusPixelLastColor = color;
  statusPixel.setPixelColor(0, color);
  statusPixel.show();
}

uint8_t statusPixelPulseLevel(uint16_t periodMs, uint8_t low, uint8_t high) {
  if (high <= low || periodMs < 2) return high;
  const uint32_t halfPeriod = periodMs / 2U;
  const uint32_t phase = millis() % periodMs;
  const uint32_t ramp = (phase < halfPeriod) ? phase : (periodMs - phase);
  // Smoothstep eases into both endpoints without pausing the control loop.
  const float t = 1.0f * ramp / halfPeriod;
  const float fade = t * t * (3.0f - 2.0f * t);
  return low + lroundf((high - low) * fade);
}

bool statusPixelWindowOn(uint16_t periodMs, uint16_t startMs, uint16_t widthMs) {
  if (periodMs == 0 || widthMs == 0 || startMs >= periodMs) return false;
  const uint32_t phase = millis() % periodMs;
  const uint32_t endMs = (uint32_t)startMs + (uint32_t)widthMs;
  if (endMs <= periodMs) return phase >= startMs && phase < endMs;
  return phase >= startMs || phase < (endMs - periodMs);
}

uint8_t statusLedDutyLevel() {
  uint8_t duty = statusPixelPulseLevel(1800, 10, 42);

  bool anyZoneOn = false;
  for (int i = 0; i < (int)zonesCount; i++) {
    if (zoneActive[i]) { anyZoneOn = true; break; }
  }

  const uint32_t sinceBootMs = millis() - bootMillis;
  if (sinceBootMs < 3000U) {
    duty = statusPixelPulseLevel(1200, 14, 80);
  } else if (WiFi.status() != WL_CONNECTED) {
    const bool on = statusPixelWindowOn(1100, 0, 120) || statusPixelWindowOn(1100, 180, 120);
    duty = on ? 220 : 0;
  } else if (anyZoneOn) {
    duty = 255;
  } else if (!systemMasterEnabled || isPausedNow()) {
    duty = statusPixelPulseLevel(1400, 6, 170);
  } else if (rainActive || windActive || isBlockedNow()) {
    const bool on = statusPixelWindowOn(1300, 0, 110) || statusPixelWindowOn(1300, 170, 110);
    duty = on ? 230 : 8;
  } else if (useGpioFallback) {
    duty = statusPixelPulseLevel(1500, 12, 95);
  }

  return duty;
}

#if __has_include("soc/soc_caps.h")
  #include "soc/soc_caps.h"
#endif

static const char* climateSourceValue() {
  switch (climateSource) {
    case CLIMATE_AHT20_I2C: return "aht20";
    case CLIMATE_DHT22_GPIO: return "dht22";
    case CLIMATE_OPEN_METEO:
    default: return "meteo";
  }
}

static const char* climateSourceLabel() {
  switch (climateSource) {
    case CLIMATE_AHT20_I2C: return "AHT20/AHT21 I2C";
    case CLIMATE_DHT22_GPIO: return "DHT22/AM2302 GPIO";
    case CLIMATE_OPEN_METEO:
    default: return "Open-Meteo";
  }
}

static LocalClimateSource parseClimateSource(const String& raw) {
  String s = raw;
  s.trim();
  s.toLowerCase();
  if (s == "2" || s == "aht" || s == "aht20" || s == "aht21") return CLIMATE_AHT20_I2C;
  if (s == "3" || s == "dht" || s == "dht22" || s == "am2302") return CLIMATE_DHT22_GPIO;
  return CLIMATE_OPEN_METEO;
}

static bool initLocalAhtSensor() {
  if (localAhtReady) return true;
  const uint32_t nowMs = millis();
  if (localAhtLastAttemptMs && nowMs - localAhtLastAttemptMs < 30000UL) return false;
  localAhtLastAttemptMs = nowMs;
  localAhtReady = localAht.begin(&I2Cbus);
  return localAhtReady;
}

static void resetLocalDhtSensor() {
  delete localDht;
  localDht = nullptr;
  localDhtActivePin = -1;
}

static bool initLocalDhtSensor() {
  if (!isValidOutputPin(dhtSensorPin)) return false;
  if (localDht && localDhtActivePin == dhtSensorPin) return true;

  resetLocalDhtSensor();
  localDht = new DHT((uint8_t)dhtSensorPin, DHT22);
  if (!localDht) return false;
  localDhtActivePin = dhtSensorPin;
  localDht->begin();
  return true;
}

static bool readLocalClimate(float& outTempC, float& outHumidityPct) {
  outTempC = NAN;
  outHumidityPct = NAN;

  if (climateSource == CLIMATE_AHT20_I2C) {
    if (!initLocalAhtSensor()) return false;
    sensors_event_t humidity;
    sensors_event_t temp;
    if (!localAht.getEvent(&humidity, &temp)) return false;
    outTempC = temp.temperature;
    outHumidityPct = humidity.relative_humidity;
    return isfinite(outTempC) || isfinite(outHumidityPct);
  }

  if (climateSource == CLIMATE_DHT22_GPIO) {
    if (!initLocalDhtSensor()) return false;
    outHumidityPct = localDht->readHumidity();
    outTempC = localDht->readTemperature(false);
    return isfinite(outTempC) || isfinite(outHumidityPct);
  }

  return false;
}

static void applyLocalClimateOverride(bool force = false) {
  if (climateSource == CLIMATE_OPEN_METEO) {
    localClimateValid = false;
    localTempC = NAN;
    localHumidityPct = NAN;
    return;
  }

  const uint32_t nowMs = millis();
  if (!force && localClimateLastReadMs && nowMs - localClimateLastReadMs < 5000UL) {
    return;
  }
  localClimateLastReadMs = nowMs;

  float t = NAN;
  float h = NAN;
  localClimateValid = readLocalClimate(t, h);
  localTempC = t;
  localHumidityPct = h;

  if (localClimateValid && isfinite(t)) {
    curTempC = t;
    curFeelsC = t;
    curWeatherValid = true;
  }
  if (localClimateValid && isfinite(h)) {
    curHumidityPct = constrain((int)lroundf(h), 0, 100);
    curWeatherValid = true;
  }
}

// ---------- Next Water type + forward decl ----------
struct NextWaterInfo {
  time_t   epoch;    // local epoch for the next start
  int      zone;     // zone index
  uint32_t durSec;   // duration in seconds
};
static NextWaterInfo computeNextWatering();

// ---------- I2C init ----------
bool initExpanders() {
  // Match the saved bus pins when the expander library calls begin().
  pcfIn = PCF8574(&I2Cbus, 0x22, i2cSdaPin, i2cSclPin);
  pcfOut = PCF8574(&I2Cbus, 0x24, i2cSdaPin, i2cSclPin);
  bool haveIn  = i2cPing(0x22);
  bool haveOut = i2cPing(0x24);
  Serial.printf("[I2C] ping 0x22=%d 0x24=%d\n", haveIn, haveOut);
  if (!haveOut) return false;

  // begin() writes the initial pin state; configure active-low relays OFF first.
  for (uint8_t ch=P0; ch<=P5; ch++) pcfOut.pinMode(ch, OUTPUT, HIGH);
  for (uint8_t ch=P0; ch<=P5; ch++) pcfIn.pinMode(ch, INPUT);
  bool outputReady = false;
  for (int i=0; i<3 && !outputReady; ++i) {
    outputReady = pcfOut.begin();
    if (!outputReady) delay(5);
  }
  if (!outputReady) return false;
  if (haveIn) {
    for (int i=0;i<3 && !pcfIn.begin(); ++i) delay(5);
  }
  return true;
}

static bool g_tftInvert = false;
static bool g_tftBlOn   = true;
static bool g_tftDisplayOn = true;
static bool g_tftPwmReady = false;
static uint8_t g_tftBrightness = 125; // 0-255 duty when ON
static const int TFT_PWM_CH = 7;      // LEDC channel for TFT BL
static bool g_statusLedPwmReady = false;
static uint8_t g_statusLedLastDuty = 255;
static const int STATUS_LED_PWM_CH = 6;
static bool g_forceHomeReset = false; // force full HomeScreen repaint
static bool g_forceRainReset = false; // force full RainScreen repaint
static bool g_forceManualReset = false; // force full Manual screen repaint
static bool g_forceRunReset = false; // force full Running screen repaint
static const uint32_t DELAY_SCREEN_SCROLL_MS = 7000;

static bool anyZoneActive() {
  for (int i = 0; i < (int)zonesCount && i < (int)MAX_ZONES; ++i) {
    if (zoneActive[i]) return true;
  }
  return false;
}

// ---------- LEDC PWM compatibility (ESP32 Arduino core 2.x vs 3.x) ----------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static bool ledcAttachCompat(int pin, uint32_t freq, uint8_t resBits, int /*channel*/) {
  return ledcAttach(pin, freq, resBits);
}
static void ledcWriteCompat(int pin, uint32_t duty, int /*channel*/) {
  ledcWrite(pin, duty);
}
#else
static bool ledcAttachCompat(int pin, uint32_t freq, uint8_t resBits, int channel) {
  double actual = ledcSetup(channel, freq, resBits);
  if (actual <= 0) return false;
  ledcAttachPin(pin, channel);
  return true;
}
static void ledcWriteCompat(int /*pin*/, uint32_t duty, int channel) {
  ledcWrite(channel, duty);
}
#endif

static inline uint8_t statusLedPhysicalDuty(uint8_t logicalDuty) {
  return STATUS_LED_IS_ACTIVE_LOW ? (uint8_t)(255U - logicalDuty) : logicalDuty;
}

void initStatusLedPwm() {
  g_statusLedPwmReady = false;
  g_statusLedLastDuty = 255;
  if (LED_PIN < 0) return;
  if (!isValidGpioPin(LED_PIN)) {
    Serial.printf("[LED] Invalid LED_PIN=%d; PWM status LED disabled.\n", LED_PIN);
    return;
  }
  const uint32_t freq = 5000;
  const uint8_t resBits = 8;
  if (!ledcAttachCompat(LED_PIN, freq, resBits, STATUS_LED_PWM_CH)) {
    Serial.println("[LED] LEDC setup failed; PWM status LED disabled.");
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, STATUS_LED_IS_ACTIVE_LOW ? HIGH : LOW);
    return;
  }
  g_statusLedPwmReady = true;
  ledcWriteCompat(LED_PIN, statusLedPhysicalDuty(0), STATUS_LED_PWM_CH);
}

void updateStatusLedPwm() {
  if (!g_statusLedPwmReady) return;
  const uint8_t logicalDuty = statusLedDutyLevel();
  if (logicalDuty == g_statusLedLastDuty) return;
  g_statusLedLastDuty = logicalDuty;
  ledcWriteCompat(LED_PIN, statusLedPhysicalDuty(logicalDuty), STATUS_LED_PWM_CH);
}

static void tftInitBacklightPwm() {
  if (!displayEnabled) return;
  if (!displayUseTft) return;
  g_tftPwmReady = false;
  if (tftBlPin < 0) return;
  if (!isValidGpioPin(tftBlPin)) {
    Serial.printf("[TFT] Invalid tftBlPin=%d; disabling backlight pin.\n", tftBlPin);
    tftBlPin = -1;
    return;
  }
  const uint32_t freq = 5000;
  const uint8_t resBits = 8;
  if (!ledcAttachCompat(tftBlPin, freq, resBits, TFT_PWM_CH)) {
    Serial.println("[TFT] LEDC setup failed; PWM backlight disabled.");
    return;
  }
  g_tftPwmReady = true;
  ledcWriteCompat(tftBlPin, g_tftBlOn ? g_tftBrightness : 0, TFT_PWM_CH);
}

static inline void tftDisplay(bool on){
  if (!displayEnabled) return;
  if (!displayUseTft) return;
  if (g_tftDisplayOn == on) return;
  if (on) {
    // Sleep OUT then Display ON (common ST7789/ILI9341 sequence).
    tft.sendCommand(0x11);
    delay(120);
    tft.sendCommand(0x29);
    delay(20);
  } else {
    // Display OFF before Sleep IN to reduce panel power.
    tft.sendCommand(0x28);
    delay(10);
    tft.sendCommand(0x10);
    delay(120);
  }
  g_tftDisplayOn = on;
}

static inline void tftBacklight(bool on){
  if (!displayEnabled) return;
  if (!displayUseTft) return;
  if (tftBlPin >= 0) {
    if (!isValidGpioPin(tftBlPin)) {
      static bool warned = false;
      if (!warned) {
        Serial.printf("[TFT] Invalid tftBlPin=%d; disabling backlight pin.\n", tftBlPin);
        warned = true;
      }
      tftBlPin = -1;
      // Continue and use panel sleep/wake commands.
    }
    if (tftBlPin >= 0) {
      if (g_tftPwmReady) {
        ledcWriteCompat(tftBlPin, on ? g_tftBrightness : 0, TFT_PWM_CH);
      } else {
        pinMode(tftBlPin, OUTPUT);
        digitalWrite(tftBlPin, on ? HIGH : LOW);   // most modules: HIGH = on
      }
      g_tftBlOn = on;
    }
  }
  tftDisplay(on);
}

static void tftSetBrightness(uint8_t pct){ // pct: 0-100
  if (!displayEnabled) return;
  if (!displayUseTft) return;
  if (pct > 100) pct = 100;
  uint8_t duty = map(pct, 0, 100, 0, 255);
  g_tftBrightness = duty;
  if (tftBlPin >= 0) {
    if (g_tftPwmReady) {
      ledcWriteCompat(tftBlPin, g_tftBlOn ? duty : 0, TFT_PWM_CH);
    } else {
      // if no PWM, fall back to on/off at threshold
      digitalWrite(tftBlPin, (pct > 0) ? HIGH : LOW);
    }
  }
}

static void markTftScreensDirty() {
  g_forceHomeReset = true;
  g_forceRainReset = true;
  g_forceManualReset = true;
  g_forceRunReset = true;
  lastScreenRefresh = 0;
}

static void tftTextMode(uint8_t size, uint16_t fg, uint16_t bg = C_BG) {
  tft.setTextWrap(false);
  tft.setTextSize(size);
  tft.setTextColor(fg, bg);
}

static void tftPrintCentered(const String& text, int y, uint8_t size, uint16_t color) {
  int16_t x1, y1;
  uint16_t w, h;
  tftTextMode(size, color);
  tft.getTextBounds(text.c_str(), 0, 0, &x1, &y1, &w, &h);
  int x = (tft.width() - (int)w) / 2;
  if (x < 0) x = 0;
  tft.setCursor(x, y);
  tft.print(text);
}

static bool initTftDisplay() {
  if (!displayEnabled || !displayUseTft) return false;

  if (!isValidTftSignalPin(tftSclkPin) ||
      !isValidTftSignalPin(tftMosiPin) ||
      !isValidTftSignalPin(tftCsPin) ||
      !isValidTftSignalPin(tftDcPin) ||
      !isValidOptionalTftPin(tftRstPin) ||
      !isValidOptionalTftPin(tftBlPin) ||
      !isValidTftDimension(tftPanelWidth) ||
      !isValidTftDimension(tftPanelHeight)) {
    Serial.println("[TFT] Invalid TFT configuration; display disabled.");
    displayEnabled = false;
    displayUseTft = false;
    return false;
  }

  tft = Adafruit_ST7789(&SPI, tftCsPin, tftDcPin, tftRstPin);
  SPI.begin(tftSclkPin, -1, tftMosiPin, tftCsPin);
  tftInitBacklightPwm();
  tft.init(tftPanelWidth, tftPanelHeight);
  tft.setTextWrap(false);
  tftRefreshAndFillScreen(C_BG);
  tftBacklight(true);
  markTftScreensDirty();
  return true;
}

static void showTftBootSplash() {
  if (!displayEnabled || !displayUseTft) return;
  const int H = tft.height();
  const int titleSize = (tft.width() >= 300) ? 3 : 2;
  tftRefreshAndFillScreen(C_BG);
  tftPrintCentered("Irrigation", max(8, H / 8), titleSize, C_ACCENT);
  tftPrintCentered("AP: ESPIrrigationAP", max(44, H / 3), 1, C_TEXT);
  tftPrintCentered("http://192.168.4.1", max(62, H / 3 + 18), 1, C_MUTED);
}

static void showTftConnectedScreen() {
  if (!displayEnabled || !displayUseTft) return;
  const int H = tft.height();
  tftRefreshAndFillScreen(C_BG);
  tftPrintCentered("Connected", max(8, H / 10), (tft.width() >= 300) ? 3 : 2, C_ACCENT);
  tftPrintCentered("IP " + WiFi.localIP().toString(), max(42, H / 3), 1, C_TEXT);
  tftPrintCentered("espirrigation.local", max(60, H / 3 + 18), 1, C_MUTED);
  String signal = "RSSI " + String(WiFi.RSSI()) + " dBm";
  tftPrintCentered(signal, max(78, H / 3 + 36), 1, C_MUTED);
  markTftScreensDirty();
}

static void tickAutoBacklight(){
  if (!displayEnabled) return;
  if (!displayUseTft) return;
  if (!photoAutoEnabled) return;
  if (!isValidPhotoPin(photoPin)) return;

  static uint32_t lastMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastMs < 1000) return;
  lastMs = nowMs;

  const int N = 4;
  uint32_t acc = 0;
  for (int i = 0; i < N; i++) { acc += analogRead(photoPin); delayMicroseconds(200); }
  int raw = (int)(acc / N);

  const int hysteresis = 50;
  int low = photoThreshold - hysteresis;
  int high = photoThreshold + hysteresis;
  if (low < 0) low = 0;
  if (high > 4095) high = 4095;

  static bool autoOn = true;
  static uint32_t darkSinceMs = 0;
  const uint32_t DARK_HOLD_MS = 2000; // keep screen on for 10s after it goes dark

  if (!photoInvert) {
    if (raw < low) {
      if (darkSinceMs == 0) darkSinceMs = nowMs;
      if ((nowMs - darkSinceMs) >= DARK_HOLD_MS) autoOn = false;
    } else {
      darkSinceMs = 0;
      if (raw > high) autoOn = true;
    }
  } else {
    if (raw > high) {
      if (darkSinceMs == 0) darkSinceMs = nowMs;
      if ((nowMs - darkSinceMs) >= DARK_HOLD_MS) autoOn = false;
    } else {
      darkSinceMs = 0;
      if (raw < low) autoOn = true;
    }
  }

  bool curOn = (tftBlPin >= 0) ? g_tftBlOn : g_tftDisplayOn;
  if (autoOn != curOn) {
    tftBacklight(autoOn);
  }
}

static const char* resetReasonText(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "interrupt_watchdog";
    case ESP_RST_TASK_WDT:  return "task_watchdog";
    case ESP_RST_WDT:       return "other_watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

// Bound every HTML response, including scripts and dynamic zone cards.
// ESP32 flash strings are memory-mapped, so they can be copied in small slices.
#include "ui_styles.h"

// Fingerprinted URLs allow browsers to reuse styles until the CSS changes.
static void registerUiStyle(const char* url, const uint8_t* data, size_t length) {
  server.on(url, HTTP_GET, [data, length]() {
    HttpScope scope;
    server.sendHeader("Cache-Control", "public, max-age=31536000, immutable");
    server.sendHeader("Content-Encoding", "gzip");
    server.send_P(200, "text/css; charset=utf-8", reinterpret_cast<const char*>(data), length);
  });
}

class HttpHtmlBuffer {
 public:
  static constexpr size_t kCapacity = 2048;
  explicit HttpHtmlBuffer(WebServer& server) : server_(server), buffer_(static_cast<char*>(malloc(kCapacity))) {}
  ~HttpHtmlBuffer() { free(buffer_); }
  HttpHtmlBuffer(const HttpHtmlBuffer&) = delete;
  HttpHtmlBuffer& operator=(const HttpHtmlBuffer&) = delete;
  bool ready() const { return buffer_ != nullptr; }
  HttpHtmlBuffer& operator+=(const String& value) { append(value.c_str(), value.length()); return *this; }
  HttpHtmlBuffer& operator+=(const char* value) { if (value) append(value, strlen(value)); return *this; }
  HttpHtmlBuffer& operator+=(const __FlashStringHelper* value) { return *this += reinterpret_cast<const char*>(value); }
  HttpHtmlBuffer& operator+=(char value) { append(&value, 1); return *this; }
  void flush() {
    if (!used_ || failed_) return;
    if (!server_.client().connected()) { failed_ = true; used_ = 0; return; }
    server_.sendContent(buffer_, used_);
    used_ = 0;
    delay(0);
  }

 private:
  void append(const char* data, size_t length) {
    if (!buffer_ || failed_) return;
    size_t offset = 0;
    while (offset < length && !failed_) {
      const size_t count = min(length - offset, kCapacity - used_);
      memcpy(buffer_ + used_, data + offset, count);
      used_ += count;
      offset += count;
      if (used_ == kCapacity) flush();
    }
  }
  WebServer& server_;
  char* buffer_;
  size_t used_ = 0;
  bool failed_ = false;
};

void handleDiagnosticsJson() {
  HttpScope _scope;

  JsonDocument doc;
  const uint32_t nowMs = millis();
  const uint32_t uptimeSec = (nowMs - bootMillis) / 1000UL;
  const time_t nowEpoch = time(nullptr);

  doc["device"] = kHost;
  doc["signature"] = kFirmwareSignature;
  doc["firmwareVersion"] = kFirmwareVersion;
  doc["firmwareBuild"] = kFirmwareBuildDate;
  doc["uptimeSec"] = uptimeSec;
  doc["uptime"] = formatRuntimeClock(uptimeSec);
  doc["epoch"] = (uint32_t)nowEpoch;
  doc["sdk"] = ESP.getSdkVersion();
  doc["chipModel"] = ESP.getChipModel();
  doc["chipRevision"] = ESP.getChipRevision();
  doc["cpuMHz"] = ESP.getCpuFreqMHz();
  doc["flashSize"] = ESP.getFlashChipSize();
  doc["sketchSize"] = ESP.getSketchSize();
  doc["freeSketchSpace"] = ESP.getFreeSketchSpace();
  doc["resetReason"] = resetReasonText(esp_reset_reason());
  doc["resetReasonCode"] = (int)esp_reset_reason();
  doc["bootCount"] = bootCount;

  JsonObject heap = doc["heap"].to<JsonObject>();
  heap["free"] = ESP.getFreeHeap();
  heap["minFree"] = ESP.getMinFreeHeap();
  heap["maxAlloc"] = ESP.getMaxAllocHeap();
  heap["psramSize"] = ESP.getPsramSize();
  heap["psramFree"] = ESP.getFreePsram();

  JsonObject fs = doc["littleFs"].to<JsonObject>();
  fs["total"] = LittleFS.totalBytes();
  fs["used"] = LittleFS.usedBytes();
  fs["configExists"] = LittleFS.exists("/config.txt");
  fs["configLoaded"] = g_configLoadedFromFs;
  fs["scheduleExists"] = LittleFS.exists("/schedule.txt");
  fs["eventsExists"] = LittleFS.exists("/events.csv");

  JsonObject wifi = doc["wifi"].to<JsonObject>();
  wifi["connected"] = (WiFi.status() == WL_CONNECTED);
  wifi["ssid"] = WiFi.SSID();
  wifi["ip"] = WiFi.localIP().toString();
  wifi["rssi"] = WiFi.RSSI();
  wifi["mac"] = WiFi.macAddress();
  wifi["hostname"] = WiFi.getHostname();

  JsonObject mqtt = doc["mqtt"].to<JsonObject>();
  mqtt["enabled"] = mqttEnabled;
  mqtt["connected"] = mqttConnected;
  mqtt["broker"] = mqttBroker;
  mqtt["port"] = mqttPort;
  mqtt["baseTopic"] = mqttBase;
  mqtt["lastState"] = mqttState;
  mqtt["reconnectDelaySec"] = _mqttReconnectDelayMs / 1000UL;
  mqtt["reconnectFailures"] = _mqttReconnectFailures;

  JsonObject io = doc["io"].to<JsonObject>();
  io["i2cSda"] = i2cSdaPin;
  io["i2cScl"] = i2cSclPin;
  io["dht22Pin"] = dhtSensorPin;
  io["gpioFallback"] = useGpioFallback;
  io["i2cFailCount"] = i2cFailCount;
  JsonArray devices = io["i2cDevices"].to<JsonArray>();
  for (uint8_t addr = 1; addr < 127; ++addr) {
    I2Cbus.beginTransmission(addr);
    if (I2Cbus.endTransmission() == 0) {
      char buf[6];
      snprintf(buf, sizeof(buf), "0x%02X", addr);
      devices.add(buf);
    }
  }

  JsonObject display = doc["display"].to<JsonObject>();
  display["type"] = !displayEnabled ? "none" : (displayUseTft ? "tft" : "oled");
  display["tftWidth"] = tftPanelWidth;
  display["tftHeight"] = tftPanelHeight;
  display["tftRotation"] = tftRotation;
  display["backlightPin"] = tftBlPin;
  display["backlightOn"] = g_tftBlOn;
  display["displayOn"] = g_tftDisplayOn;
  display["pwm"] = g_tftPwmReady;
  display["brightnessPct"] = (int)lroundf((float)g_tftBrightness * 100.0f / 255.0f);

  JsonObject pins = doc["pins"].to<JsonObject>();
  JsonObject busPins = pins["buses"].to<JsonObject>();
  busPins["i2cSda"] = i2cSdaPin;
  busPins["i2cScl"] = i2cSclPin;
  busPins["tftSclk"] = tftSclkPin;
  busPins["tftMosi"] = tftMosiPin;
  busPins["tftCs"] = tftCsPin;
  busPins["tftDc"] = tftDcPin;
  busPins["tftRst"] = tftRstPin;
  busPins["tftBacklight"] = tftBlPin;
  busPins["statusPixel"] = STATUS_PIXEL_PIN;
  JsonObject relayPins = pins["relays"].to<JsonObject>();
  relayPins["gpioFallback"] = useGpioFallback;
  relayPins["powerSupply"] = powerSupplyPin;
  relayPins["powerSupplyActiveLow"] = powerSupplyActiveLow;
  relayPins["mainsGpio"] = mainsPin;
  relayPins["mainsActiveLow"] = mainsGpioActiveLow;
  relayPins["mainsPcfChannel"] = mainsChannel;
  relayPins["tankGpio"] = tankPin;
  relayPins["tankActiveLow"] = tankGpioActiveLow;
  relayPins["tankPcfChannel"] = tankChannel;
  JsonArray zonePinArray = pins["zones"].to<JsonArray>();
  for (int i = 0; i < MAX_ZONES; ++i) {
    JsonObject z = zonePinArray.add<JsonObject>();
    z["zone"] = i + 1;
    z["name"] = zoneNames[i];
    z["enabled"] = i < (int)zonesCount;
    z["gpio"] = zonePins[i];
    z["activeLow"] = zoneGpioActiveLow[i];
    if (useExpanderForZone(i)) z["pcfChannel"] = PCH[i];
    else z["pcfChannel"] = nullptr;
  }
  JsonObject sensorPins = pins["sensors"].to<JsonObject>();
  sensorPins["tankLevel"] = tankLevelPin;
  sensorPins["rainSensor"] = rainSensorPin;
  sensorPins["rainSensorEnabled"] = rainSensorEnabled;
  sensorPins["rainSensorInvert"] = rainSensorInvert;
  sensorPins["moisture"] = moisturePin;
  sensorPins["moistureEnabled"] = moistureProbeEnabled;
  sensorPins["photo"] = photoPin;
  sensorPins["photoAutoEnabled"] = photoAutoEnabled;
  sensorPins["photoInvert"] = photoInvert;
  JsonObject buttonPins = pins["buttons"].to<JsonObject>();
  buttonPins["manualSelect"] = manualSelectPin;
  buttonPins["manualStart"] = manualStartPin;

  JsonObject water = doc["water"].to<JsonObject>();
  water["zonesCount"] = zonesCount;
  water["sourceMode"] = sourceModeText();
  water["tankEnabled"] = tankEnabled;
  water["tankPct"] = tankPercent();
  water["tankLow"] = isTankLow();
  water["moistureEnabled"] = moistureProbeEnabled;
  water["moistureSource"] = moistureUseMeteo ? "meteo" : "probe";
  water["moisturePct"] = moisturePercent();
  water["moistureVolumePct"] = meteoMoistureVolumePercent();
  water["moistureRaw"] = moistureRaw();
  water["moistureSkip"] = isSoilWetForSmartSkip();
  water["masterOn"] = systemMasterEnabled;
  water["paused"] = isPausedNow();
  water["rainDelayActive"] = isRainDelayBlockingNow();
  water["rainActive"] = rainActive;
  water["rainCooldownActive"] = isCooldownActiveNow();
  water["windDelayActive"] = windActive;
  water["rainDelayCause"] = rainDelayCauseText();

  JsonObject weather = doc["weather"].to<JsonObject>();
  weather["location"] = meteoLocationLabel();
  weather["model"] = meteoModel;
  weather["climateSource"] = climateSourceValue();
  weather["climateSourceLabel"] = climateSourceLabel();
  weather["dht22Pin"] = dhtSensorPin;
  weather["localClimateValid"] = localClimateValid;
  if (isfinite(localTempC)) weather["localTempC"] = localTempC;
  else                      weather["localTempC"] = nullptr;
  if (isfinite(localHumidityPct)) weather["localHumidity"] = localHumidityPct;
  else                            weather["localHumidity"] = nullptr;
  weather["currentValid"] = curWeatherValid;
  weather["lastCurrentHttp"] = lastWeatherHttpCode;
  weather["lastForecastHttp"] = lastForecastHttpCode;
  weather["lastCurrentAgeSec"] = lastWeatherUpdate ? (nowMs - lastWeatherUpdate) / 1000UL : 0;
  weather["lastForecastAgeSec"] = lastForecastUpdate ? (nowMs - lastForecastUpdate) / 1000UL : 0;
  weather["httpTimeoutMs"] = meteoHttpTimeoutMs();
  if (lastWeatherError.length()) weather["lastCurrentError"] = lastWeatherError;
  if (lastForecastError.length()) weather["lastForecastError"] = lastForecastError;

  String out;
  out.reserve(5200);
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleDiagnosticsPage() {
  HttpScope _scope;

  const uint32_t nowMs = millis();
  const uint32_t uptimeSec = (nowMs - bootMillis) / 1000UL;
  const uint32_t fsTotal = LittleFS.totalBytes();
  const uint32_t fsUsed = LittleFS.usedBytes();
  const int rssi = WiFi.RSSI();
  const String rssiLabel = wifiSignalQuality(rssi);
  const int activeZones = []() {
    int n = 0;
    for (int i = 0; i < (int)zonesCount; ++i) if (zoneActive[i]) ++n;
    return n;
  }();


  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open page. Please retry.");
    return;
  }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  auto pinText = [](int pin) -> String {
    return pin < 0 ? String("disabled") : String("GPIO") + String(pin);
  };
  auto activeText = [](bool activeLow) -> const char* {
    return activeLow ? "active LOW" : "active HIGH";
  };
  auto appendPinRow = [&](const String& assignment, const String& pin, const String& notes) {
    html += F("<tr><td>");
    html += assignment;
    html += F("</td><td><code>");
    html += pin;
    html += F("</code></td><td>");
    html += notes;
    html += F("</td></tr>");
  };
  html += F("<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>");
  html += F("<!-- ");
  html += kFirmwareSignature;
  html += F(" -->");
  html += F("<title>ESP32 Diagnostics</title><link rel='stylesheet' href='" UI_DIAGNOSTICS_URL "' ></head><body><main class='wrap'>");


  html += F("<div class='nav'><div><div class='k'>Controller Health</div><h1>Diagnostics</h1></div><div class='links'><a href='/'>Home</a><a href='/setup'>Setup</a><a href='/events'>Events</a><a href='/diagnostics'>Refresh</a><a href='/diagnostics.json'>JSON</a></div></div>");


  html += F("<section class='grid metric-grid'>");
  html += F("<div class='card metric-card'><div class='k'>Uptime</div><div class='v'>"); html += formatRuntimeClock(uptimeSec); html += F("</div></div>");
  html += F("<div class='card metric-card'><div class='k'>Boot Count</div><div class='metric-value-row'><div id='diagBootCount' class='v'>"); html += String(bootCount); html += F("</div><button id='resetBootCount' class='btn btn-small' type='button' title='Set boot count to zero'>Reset</button></div><div class='k'>Reset: "); html += resetReasonText(esp_reset_reason()); html += F("</div></div>");
  html += F("<div class='card metric-card'><div class='k'>WiFi</div><div id='diagWifiIp' class='v status ");
  html += (WiFi.status() == WL_CONNECTED ? "ok" : "bad"); html += F("'>");
  html += (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("Disconnected")); html += F("</div><div class='k' id='diagWifiRssi'>RSSI ");
  html += String(rssi); html += F(" dBm - "); html += rssiLabel; html += F("</div></div>");
  html += F("<div class='card metric-card'><div class='k'>Heap Free</div><div class='v'>"); html += String(ESP.getFreeHeap()); html += F(" B</div><div class='k'>Min ");
  html += String(ESP.getMinFreeHeap()); html += F(" B</div></div>");
  html += F("<div class='card metric-card'><div class='k'>LittleFS</div><div class='v'>"); html += String(fsUsed); html += F(" / "); html += String(fsTotal); html += F(" B</div></div>");
  html += F("</section>");

  html += F("<section class='grid diag-grid'>");
  html += F("<div class='section-title'>System Status</div>");
  html += F("<div class='card status-card'><div class='card-head'><h2>Runtime</h2><span class='card-tag'>Controller</span></div><table>");
  html += F("<tr><td>Device</td><td>"); html += kHost; html += F("</td></tr>");
  html += F("<tr><td>Firmware</td><td>v"); html += kFirmwareVersion; html += F("</td></tr>");
  html += F("<tr><td>Build</td><td>"); html += kFirmwareBuildDate; html += F("</td></tr>");
  html += F("<tr><td>Reset reason</td><td>"); html += resetReasonText(esp_reset_reason()); html += F("</td></tr>");
  html += F("<tr><td>Reset code</td><td>"); html += String((int)esp_reset_reason()); html += F("</td></tr>");
  html += F("<tr><td>Boot count</td><td id='diagBootCountTable'>"); html += String(bootCount); html += F("</td></tr>");
  html += F("<tr><td>SDK</td><td>"); html += ESP.getSdkVersion(); html += F("</td></tr>");
  html += F("<tr><td>CPU</td><td>"); html += String(ESP.getCpuFreqMHz()); html += F(" MHz</td></tr>");
  html += F("<tr><td>Sketch</td><td>"); html += String(ESP.getSketchSize()); html += F(" B</td></tr>");
  html += F("</table></div>");

  html += F("<div class='card status-card'><div class='card-head'><h2>Network</h2><span class='card-tag'>Connectivity</span></div><table>");
  html += F("<tr><td>SSID</td><td>"); html += WiFi.SSID(); html += F("</td></tr>");
  html += F("<tr><td>Hostname</td><td>"); html += WiFi.getHostname(); html += F("</td></tr>");
  html += F("<tr><td>WiFi signal</td><td id='diagNetworkWifi'>"); html += String(rssi); html += F(" dBm - "); html += rssiLabel; html += F("</td></tr>");
  html += F("<tr><td>MQTT</td><td class='"); html += (mqttConnected ? "ok" : (mqttEnabled ? "warn" : "")); html += F("'>");
  html += (mqttEnabled ? (mqttConnected ? "connected" : "offline") : "disabled"); html += F("</td></tr>");
  html += F("<tr><td>Base topic</td><td>"); html += mqttBase; html += F("</td></tr>");
  html += F("</table></div>");

  html += F("<div class='card status-card hardware-card'><div class='card-head'><h2>Hardware</h2><span class='card-tag'>Devices</span></div><table>");
  html += F("<tr><td>I2C pins</td><td>"); html += String(i2cSdaPin); html += F(" / "); html += String(i2cSclPin); html += F("</td></tr>");
  html += F(R"UI(<tr><td>I2C devices</td><td><button type="button" id="scanBus">Scan bus</button> <output id="busList"></output></td></tr>)UI");
  html += F("<tr><td>GPIO fallback</td><td>"); html += (useGpioFallback ? "yes" : "no"); html += F("</td></tr>");
  html += F("<tr><td>Display</td><td>"); html += (!displayEnabled ? "Disabled" : (displayUseTft ? "TFT" : "OLED")); html += F("</td></tr>");
  html += F("</table></div>");

  html += F("<div class='card status-card irrigation-card'><div class='card-head'><h2>Irrigation</h2><span class='card-tag'>Live state</span></div><table>");
  html += F("<tr><td>Zones</td><td>"); html += String(activeZones); html += F(" active / "); html += String(zonesCount); html += F("</td></tr>");
  html += F("<tr><td>Source</td><td>"); html += sourceModeText(); html += F("</td></tr>");
  html += F("<tr><td>Tank</td><td>"); html += String(tankPercent()); html += F("%</td></tr>");
  html += F("<tr><td>Rain delay</td><td>"); html += rainDelayCauseText(); html += F("</td></tr>");
  String diagReason;
  float diagFactor = smartFactorForZone(-1, &diagReason);
  html += F("<tr><td>Global runtime</td><td>");
  html += String(lroundf(diagFactor * 100)) + "%";
  if (diagReason.length()) { html += F("<br>"); html += diagReason; }
  html += F("</td></tr>");
  html += F("</table></div>");

  html += F("<div class='card weather-card'><div class='card-head'><h2>Weather</h2><span class='card-tag'>Service</span></div><table>");
  html += F("<tr><td>Temp/Humidity Source</td><td>"); html += climateSourceLabel(); html += F("</td></tr>");
  html += F("<tr><td>DHT22 GPIO</td><td>"); html += pinText(dhtSensorPin); html += F("</td></tr>");
  html += F("<tr><td>Local Sensor</td><td>");
  if (climateSource == CLIMATE_OPEN_METEO) html += F("not selected");
  else html += (localClimateValid ? "ready" : "unavailable");
  html += F("</td></tr>");
  html += F("<tr><td>Location</td><td>"); html += meteoLocationLabel(); html += F("</td></tr>");
  html += F("<tr><td>Model</td><td>"); html += meteoModel; html += F("</td></tr>");
  html += F("<tr><td>Current HTTP</td><td>"); html += String(lastWeatherHttpCode); html += F("</td></tr>");
  html += F("<tr><td>Forecast HTTP</td><td>"); html += String(lastForecastHttpCode); html += F("</td></tr>");
  html += F("<tr><td>HTTP timeout</td><td>"); html += String(meteoHttpTimeoutMs()); html += F(" ms</td></tr>");
  html += F("</table></div>");

  html += F("<div class='section-title'>Pin Assignments</div>");

  html += F("<div class='card pin-card'><div class='card-head'><h2>Display & Buses</h2><span class='card-tag'>9 assignments</span></div><table class='pin-table'><thead><tr><th>Assignment</th><th>Pin</th><th>Notes</th></tr></thead><tbody>");
  appendPinRow(F("I2C SDA"), pinText(i2cSdaPin), F("OLED and PCF8574 bus"));
  appendPinRow(F("I2C SCL"), pinText(i2cSclPin), F("OLED and PCF8574 bus"));
  appendPinRow(F("TFT SCLK"), pinText(tftSclkPin), displayUseTft ? F("ST7789 SPI clock") : F("Configured, TFT not selected"));
  appendPinRow(F("TFT MOSI"), pinText(tftMosiPin), displayUseTft ? F("ST7789 SPI data") : F("Configured, TFT not selected"));
  appendPinRow(F("TFT CS"), pinText(tftCsPin), F("ST7789 chip select"));
  appendPinRow(F("TFT DC"), pinText(tftDcPin), F("ST7789 data/command"));
  appendPinRow(F("TFT RST"), pinText(tftRstPin), F("-1 means tied to reset or unused"));
  appendPinRow(F("TFT Backlight"), pinText(tftBlPin), g_tftPwmReady ? F("PWM brightness control") : F("-1 means tied on or disabled"));
  appendPinRow(F("Status Pixel"), pinText(STATUS_PIXEL_PIN), statusPixelReady ? F("WS2812 output configured") : F("Not initialized"));
  html += F("</tbody></table></div>");

  html += F("<div class='card pin-card'><div class='card-head'><h2>Sensors & Inputs</h2><span class='card-tag'>7 assignments</span></div><table class='pin-table'><thead><tr><th>Assignment</th><th>Pin</th><th>Notes</th></tr></thead><tbody>");
  appendPinRow(F("DHT22 / AM2302"), pinText(dhtSensorPin), climateSource == CLIMATE_DHT22_GPIO ? F("selected climate source") : F("not selected"));
  appendPinRow(F("Tank Level ADC"), pinText(tankLevelPin), F("Tank percentage sensor"));
  appendPinRow(F("Rain Sensor"), pinText(rainSensorPin), String(rainSensorEnabled ? "enabled" : "disabled") + (rainSensorInvert ? F(", inverted") : F(", normal polarity")));
  appendPinRow(F("Moisture Probe ADC"), pinText(moisturePin), String(moistureProbeEnabled ? "enabled" : "disabled"));
  appendPinRow(F("Photoresistor ADC"), pinText(photoPin), String(photoAutoEnabled ? "auto backlight enabled" : "auto backlight disabled") + (photoInvert ? F(", inverted") : F(", normal polarity")));
  appendPinRow(F("Manual Select Button"), pinText(manualSelectPin), F("INPUT_PULLUP, -1 disabled"));
  appendPinRow(F("Manual Start Button"), pinText(manualStartPin), F("INPUT_PULLUP, -1 disabled"));
  html += F("</tbody></table></div>");

  html += F("<div class='card card-wide pin-card'><div class='card-head'><h2>Relays & Zones</h2><span class='card-tag'>Outputs</span></div><table class='pin-table'><thead><tr><th>Assignment</th><th>Pin</th><th>Notes</th></tr></thead><tbody>");
  appendPinRow(F("Power Supply Enable"), pinText(powerSupplyPin), String(activeText(powerSupplyActiveLow)));
  appendPinRow(F("City Water Relay"), pinText(mainsPin), String(activeText(mainsGpioActiveLow)) + F(", PCF P") + String(mainsChannel));
  appendPinRow(F("Tank Relay"), pinText(tankPin), String(activeText(tankGpioActiveLow)) + F(", PCF P") + String(tankChannel));
  for (int z = 0; z < MAX_ZONES; ++z) {
    String name = String("Zone ") + String(z + 1);
    if (zoneNames[z].length()) {
      name += F(" - ");
      name += zoneNames[z];
    }
    String notes = (z < (int)zonesCount) ? F("enabled") : F("not in active zone count");
    notes += F(", ");
    notes += activeText(zoneGpioActiveLow[z]);
    if (z < ALL_P) {
      notes += F(", PCF P");
      notes += String(PCH[z]);
    } else {
      notes += F(", GPIO only");
    }
    appendPinRow(name, pinText(zonePins[z]), notes);
  }
  html += F("</tbody></table></div>");
  html += F("</section></main><script>");
  html += F("function wifiQuality(v,c){if(!c)return'Disconnected';if(typeof v!=='number')return'Connected';if(v>=-50)return'Excellent';if(v>=-60)return'Strong';if(v>=-67)return'Good';if(v>=-75)return'Fair';if(v>=-82)return'Weak';return'Very weak';}");
  html += F("async function refreshWifiStatus(){try{const r=await fetch('/status',{cache:'no-store'});const s=await r.json();const connected=!!s.wifiConnected;const rssi=(typeof s.rssi==='number')?s.rssi:null;const quality=wifiQuality(rssi,connected);const signal=(rssi===null?'--':rssi)+' dBm - '+quality;const ip=document.getElementById('diagWifiIp');const rr=document.getElementById('diagWifiRssi');const nw=document.getElementById('diagNetworkWifi');if(ip){ip.textContent=connected?(s.wifiIp||'Connected'):'Disconnected';ip.className='v status '+(connected?'ok':'bad');}if(rr)rr.textContent='RSSI '+signal;if(nw)nw.textContent=signal;}catch(e){}}");
  html += F("document.getElementById('resetBootCount')?.addEventListener('click',async function(){this.disabled=true;try{const r=await fetch('/reset_boot_count',{method:'POST'});if(!r.ok)throw new Error(await r.text());document.getElementById('diagBootCount').textContent='0';document.getElementById('diagBootCountTable').textContent='0';}catch(e){alert('Unable to reset boot count');}finally{this.disabled=false;}});");
  html += F(R"UI(
setInterval(()=>{if(!document.hidden)refreshWifiStatus()},60000);
document.getElementById('scanBus').onclick=async function(){
  const list=document.getElementById('busList');
  this.disabled=true;list.textContent='Scanning…';
  try{
    const r=await fetch('/diagnostics.json',{cache:'no-store'});
    if(!r.ok)throw Error();
    list.textContent=(await r.json()).io.i2cDevices.join(', ')||'No devices found';
  }catch(e){list.textContent='Scan failed. Retry.'}
  finally{this.disabled=false}
};
)UI");
  html += F("</script></body></html>");

  html.flush();
  server.sendContent("");
}

#if ENABLE_OTA
static bool otaUploadAuthorized = false;
static bool otaUploadStarted = false;
static bool otaUploadComplete = false;
static bool otaUploadFailed = false;
static String otaUploadError;
// Distinguish two builds with the same release number, and a reinstall of the same image.
static uint32_t otaBootId;
static char otaImageId[33];

static void initOtaIdentity() {
  otaBootId = esp_random();
  const auto* desc = esp_app_get_description();
  for (size_t i = 0; i < 16; ++i)
    snprintf(otaImageId + 2*i, 3, "%02x", desc->app_elf_sha256[i]);
}

// ESP image header + first segment header + application descriptor magic.
static const char* otaHeaderError(const uint8_t* data, size_t size) {
  if (size < 36 || data[0] != 0xe9 || data[1] == 0 || data[1] > 16 ||
      memcmp(data + 32, "\x32\x54\xcd\xab", 4) != 0)
    return "Expected an ESP application image. Check the .bin file.";
  const uint16_t chip = data[12] | (uint16_t(data[13]) << 8);
  if (chip != CONFIG_IDF_FIRMWARE_CHIP_ID) return "Firmware targets another ESP chip family.";
  return nullptr;
}

static bool otaHttpAuthenticate() {
  if (!otaPassword.length()) {
    server.send(503, "text/plain", "Browser OTA is disabled. Set an OTA password in Setup first.");
    return false;
  }
  if (!server.authenticate("admin", otaPassword.c_str())) {
    server.requestAuthentication();
    return false;
  }
  return true;
}

static void handleOtaUpdatePage() {
  HttpScope _scope;
  if (!otaHttpAuthenticate()) return;

  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open page. Please retry.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  html += F(R"OTA(<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Firmware update</title>
<style>
:root{color-scheme:light dark;--bg:#f2f6ff;--panel:#fff;--ink:#000;--muted:#000;--banner:#cfe4ff;--action:#81b8ff;--edge:#d6e1e6;--accent:#1d4ed8;--tint:#dcecff;--warn:#854910;--amber:#fff2dc;--bad:#b82139}
@media(prefers-color-scheme:dark){:root{--bg:#081326;--panel:#101e35;--ink:#fff;--muted:#fff;--banner:#123b7c;--action:#1d55bd;--edge:#2d4857;--accent:#93c5fd;--tint:#183963;--warn:#ffd594;--amber:#3b301f;--bad:#ff9caa}}
*{box-sizing:border-box}body{margin:0;font:15px/1.5 system-ui,sans-serif;color:var(--ink);background:var(--bg)}
main{width:min(940px,100%);margin:auto;padding:24px}nav,nav strong,.row,.mark{display:flex;align-items:center;gap:12px}
nav{flex-wrap:wrap;margin-bottom:20px;gap:18px}nav strong{margin-right:auto;font-size:17px;letter-spacing:-.4px;gap:8px}
nav svg{color:var(--accent)}a{color:var(--ink);font-weight:650;text-decoration:underline;text-decoration-color:var(--accent);text-underline-offset:4px}a:hover{text-decoration:underline}
header{background:var(--banner);color:var(--ink);border-radius:18px;padding:26px 28px;position:relative;isolation:isolate;overflow:hidden}
header:before{content:'';position:absolute;inset:0;z-index:-1;background:repeating-radial-gradient(ellipse 310px 240px at 98% -42%,transparent 0 13px,#5295f738 14px,transparent 15px 21px);mask-image:linear-gradient(135deg,transparent 50%,black)}
h1,h2,p{margin:0}h1{font-size:clamp(25px,4vw,34px);letter-spacing:-1px;line-height:1.25}h2{font-size:20px;line-height:1.25;letter-spacing:-.5px}
.kicker,header small{display:block;font-size:11px;font-weight:700;text-transform:uppercase;letter-spacing:1.4px;color:var(--ink);margin-bottom:5px}
.metrics{border-top:1px solid #5087c960;display:grid;grid-template-columns:1.2fr 1fr 1.6fr 1fr;gap:16px;padding-top:16px;margin-top:20px;font-variant-numeric:tabular-nums}
.metrics small{color:var(--ink);letter-spacing:.7px}.metrics b{font-size:16px}
.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px;margin-top:18px}
.panel{display:flex;flex-flow:column;gap:14px;background:var(--panel);border:1px solid var(--edge);box-shadow:0 3px 8px #0e324407;border-radius:16px;min-width:0;padding:22px}
.mark{color:var(--accent);background:var(--tint);width:42px;height:42px;border-radius:13px;justify-content:center;flex:none}
p,small,details,.update-count{color:var(--muted)}p{font-size:14px}label,summary{font-weight:650;font-size:14px}summary{cursor:pointer;color:var(--ink)}
input,select,button,.btn{font:inherit;width:100%;border-radius:10px;padding:12px;min-width:0;min-height:46px}
input,select{background:var(--bg);color:var(--ink);border:1px solid var(--edge);font-size:15px}
input::placeholder{color:var(--ink);opacity:.7}input[type=file]{font-size:13px;padding:8px}input::file-selector-button{border:0;border-radius:7px;background:var(--panel);color:var(--ink);padding:8px;cursor:pointer;font-weight:650;margin-right:10px}
button,.btn{background:var(--action);color:var(--ink);border:0;font-weight:650;cursor:pointer;text-align:center;display:block}
button:hover,.btn:hover{filter:brightness(1.1)}:focus-visible{outline:3px solid #de9426;outline-offset:3px}button:disabled{opacity:.6;cursor:wait}
.secondary{border:1px solid var(--edge);background:var(--panel);color:var(--ink)}
.panel>button:last-child,.panel>.bottom{margin-top:auto}
.warn{padding:12px 16px;background:var(--amber);color:var(--ink);border-left:4px solid #e1992e;border-radius:10px;margin-top:16px}
#status{font-weight:650;color:var(--ink);overflow-wrap:anywhere}#status[data-error],.error{color:var(--bad)}
progress{width:100%;accent-color:var(--accent);margin-bottom:8px}footer{margin:16px 0}footer:has(#status:empty){margin:0}
details{font-size:14px;border-top:1px solid var(--edge);padding:14px 0;margin-top:18px}details p{margin-top:10px}
[hidden]{display:none!important}
@media(max-width:680px){main{padding:16px}nav{gap:12px;font-size:14px;margin-bottom:14px}nav strong{width:100%}header,.panel{padding:17px}.metrics{grid-template-columns:1fr 1fr;gap:12px}.metrics b{font-size:14px}.grid{grid-template-columns:1fr;gap:12px;margin-top:12px}.panel{gap:12px}input,select{font-size:16px}.warn{font-size:13px;margin-top:12px}}
</style></head><body><main>
<nav><strong><svg width="26" height="30" viewBox="0 0 26 30" fill="none" aria-hidden="true"><path fill="currentColor" d="M13 1C10 6 2 13 2 19a11 11 0 0 0 22 0C24 13 16 6 13 1Z"/><path d="M7 19q0 5 6 6" stroke="white" stroke-width="2" stroke-linecap="round"/></svg>ESP32 Irrigation</strong><a href="/">Dashboard</a><a href="/setup">Setup</a><a href="/diagnostics">Diagnostics</a></nav>
<header><span class="kicker">Controller · Wi-Fi</span><h1>Firmware update</h1>
<div class="metrics"><div><small>Board</small><b>)OTA");
  html += ESP.getChipModel();
  html += F("</b></div><div><small>Installed</small><b>v"); html += kFirmwareVersion;
  html += F("</b></div><div><small>Built</small><b>"); html += kFirmwareBuildDate;
  html += F("</b></div><div><small>OTA capacity</small><b>"); html += String(ESP.getFreeSketchSpace()/1024);
  html += F(R"OTA( KiB</b></div></div></header>
<p class="warn"><b>Before installing</b> &nbsp; Keep power connected. Updating stops watering, clears queued runs and restarts the controller.</p>
<div class="grid">
<form class="panel" id="uploadForm" method="post" action="/update" enctype="multipart/form-data">
<div class="row"><span class="mark"><svg width="23" height="23" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round" aria-hidden="true"><path d="M12 16V3m-5 5 5-5 5 5M4 15v5h16v-5"/></svg></span><h2>Upload a file</h2></div>
<p>Choose a trusted application .bin built for your board and its existing partition layout.</p>
<input id="firmware" type="file" name="firmware" aria-label="Application file" accept=".bin,application/octet-stream" required>
<button type="submit">Review file</button></form>
<form class="panel" id="urlForm">
<div class="row"><span class="mark"><svg width="23" height="23" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round" stroke-linecap="round" aria-hidden="true"><path d="M10 13a4 4 0 0 0 6 0l4-4a4 4 0 0 0-6-6l-2 2M14 11a4 4 0 0 0-6 0l-4 4a4 4 0 0 0 6 6l2-2"/></svg></span><h2>Install from GitHub</h2></div>
<p>Keep this page open while the browser downloads, checks and installs the firmware.</p>
<select id="firmwareUrl" aria-label="GitHub firmware for your board" required>
<option data-chip="0" value="https://raw.githubusercontent.com/numerik11/ESP32-Irrigation-Controller/main/web-flasher/esp32-dev/firmware.bin">ESP32 Dev Module</option>
<option data-chip="9" value="https://raw.githubusercontent.com/numerik11/ESP32-Irrigation-Controller/main/web-flasher/esp32-s3-devkitc-1/firmware.bin">ESP32-S3 DevKitC-1 (16 MB, DIO)</option>
</select>
<button type="submit">Download and install</button></form></div>
<section id="review" hidden class="panel" style="margin-top:16px;overflow-wrap:anywhere"><h2>Review installation</h2>
<p id="selection"></p><p id="impact"></p><div class="row"><button type="button" class="secondary" id="back">Cancel</button><button type="button" id="install">Install and restart</button></div></section>
<footer aria-live="polite"><progress id="progress" max="100" hidden></progress><p id="status" role="status"></p></footer>
<details><summary>Which file should I use?</summary>
<p>Use the application image for your board. For GitHub releases, download the file first. Board and size checks cannot confirm the file's origin or wiring.</p>
<p>Only use Minimal SPIFFS (Large APPS with OTA) if it matches your installed layout. Bootloader or partition changes, including the S3 DIO fix, require USB.</p></details>
</main><script>)OTA");
  html += F("const OTA_MAX_BYTES="); html += String(ESP.getFreeSketchSpace());
  html += F(",CHIP="); html += String(CONFIG_IDF_FIRMWARE_CHIP_ID);
  html += F(",BOARD='"); html += ESP.getChipModel(); html += F("',BOOT="); html += String(otaBootId); html += F(";");

  html += F("function githubFirmwareUrl(value){const u=new URL(value);if(u.protocol!=='https:'||u.username||u.password||u.port)throw Error('Use a public HTTPS GitHub file URL.');if(u.hostname==='github.com'){const parts=u.pathname.split('/');if(parts[3]!=='blob'&&parts[3]!=='raw')throw Error('Use a GitHub file or raw link. Download release assets and use file upload.');parts.splice(3,1);u.hostname='raw.githubusercontent.com';u.pathname=parts.join('/');}if(u.hostname!=='raw.githubusercontent.com')throw Error('Use a github.com file link or raw.githubusercontent.com URL.');if(!u.pathname.toLowerCase().endsWith('.bin'))throw Error('The URL must point to an application .bin file.');u.search='';u.hash='';return u.href;}");
  html += F(R"OTA(
const el=id=>document.getElementById(id),bar=el('progress'),message=el('status');
const firmwareSelect=el('firmwareUrl');
for(const option of firmwareSelect.options){
  option.disabled=Number(option.dataset.chip)!==CHIP;
  option.selected=!option.disabled;
}
if(!firmwareSelect.selectedOptions.length || firmwareSelect.selectedOptions[0].disabled)el('urlForm').hidden=true;
const controls=document.querySelectorAll('form input,form select,form button');
let running=false;
function busy(on){running=on;controls.forEach(c=>c.disabled=on)}
function show(text,error=false){
  message.textContent=text;
  message.toggleAttribute('data-error',error);
  if(error)bar.hidden=true;
}
function resetReview(){el('review').hidden=true;el('install').onclick=null;document.querySelector('.grid').hidden=false}
el('back').onclick=()=>{resetReview();bar.hidden=true;show('');busy(false)};
function fail(text){resetReview();show(text,true);busy(false)}
function waiting(text){bar.hidden=false;bar.removeAttribute('value');show(text)}
async function inspectImage(blob){
  if(!OTA_MAX_BYTES)throw Error('No OTA slot is available. Use USB.');
  if(blob.size>OTA_MAX_BYTES)throw Error('Image exceeds the available OTA slot.');
  if(blob.size<288)throw Error('File is empty or incomplete.');
  const bytes=new Uint8Array(await blob.arrayBuffer()),v=new DataView(bytes.buffer);
  if(bytes[0]!==0xe9||v.getUint32(32,true)!==0xabcd5432)
    throw Error('Select an application .bin, not a bootloader, partition table or merged image.');
  if(v.getUint16(12,true)!==CHIP)throw Error('Wrong chip family. Select firmware for '+BOARD+'.');
  let offset=24;
  if(!bytes[1]||bytes[1]>16)throw Error('Invalid ESP image.');
  for(let i=0;i<bytes[1];i++){
    if(offset+8>bytes.length)throw Error('Incomplete firmware file.');
    offset+=8+v.getUint32(offset+4,true);
  }
  if(Math.ceil((offset+1)/16)*16+(bytes[23]?32:0)>bytes.length)throw Error('Incomplete firmware file.');
  return [...bytes.slice(176,192)].map(b=>b.toString(16).padStart(2,'0')).join('');
}
async function get(url,timeout){
  const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),timeout);
  try{
    const r=await fetch(url,{cache:'no-store',credentials:'omit',signal:controller.signal});
    if(!r.ok)throw Error('Request failed (HTTP '+r.status+').');
    if(url==='/status')return await r.json();
    if(Number(r.headers.get('content-length'))>OTA_MAX_BYTES)throw Error('Download exceeds the OTA slot.');
    return await r.blob();
  }finally{clearTimeout(timer)}
}
async function verify(id){
  waiting('Upload accepted. Waiting for the controller to restart…');
  const until=Date.now()+90000;
  while(Date.now()<until){
    await new Promise(resolve=>setTimeout(resolve,2500));
    let st;
    try{st=await get('/status',3500)}catch{continue}
    if(st.bootId===BOOT)continue;
    if(!st.imageId||typeof st.bootId!=='number'){bar.hidden=true;show('Controller is online. Open Diagnostics to check the installed build.');return;}
    if(st.imageId!==id)return fail('Controller is online with a different build. Check Diagnostics before retrying.');
    bar.value=100;show('Verified after restart · v'+st.firmwareVersion+' · '+st.firmwareBuild);
    el('uploadForm').hidden=el('urlForm').hidden=true;
    return;
  }
  fail('Restart not confirmed. Check power and the controller address before retrying.');
}
function send(blob,id){
  const data=new FormData();data.append('firmware',blob,'firmware.bin');
  const xhr=new XMLHttpRequest();xhr.open('POST','/update');xhr.timeout=180000;
  waiting('Starting upload…');
  xhr.upload.onprogress=e=>{
    if(!e.lengthComputable)return;
    const pct=Math.floor(100*e.loaded/e.total);
    if(pct===100)waiting('Transfer complete. Waiting for flash validation…');
    else{bar.value=pct;show('Uploading '+pct+'%')}
  };
  xhr.onload=()=>{
    if(xhr.status===200)verify(id);
    else fail(xhr.status===401?'Sign in again and retry.':xhr.responseText||'Update rejected (HTTP '+xhr.status+').');
  };
  xhr.onerror=xhr.onabort=xhr.ontimeout=()=>fail('Upload not confirmed. Check the controller before retrying.');
  xhr.send(data);
}
async function install(e){
  e.preventDefault();if(running)return;
  const remote=e.currentTarget===el('urlForm');
  busy(true);
  try{
    waiting(remote?'Downloading from GitHub…':'Checking application…');
    const blob=remote?await get(githubFirmwareUrl(firmwareSelect.value),120000):el('firmware').files[0];
    const id=await inspectImage(blob);
    const st=await get('/status',6000);
    if(st.bootId!==BOOT)throw Error('The controller restarted. Reload this page before installing.');
    const active=st.zones.filter(z=>z.active).map(z=>z.name);
    if(remote){
      if(active.length && !confirm('Stop watering and install now? Active zones: '+active.join(', '))){
        bar.hidden=true;
        show('Update cancelled. Watering continues.');
        busy(false);
        return;
      }
      document.querySelector('.grid').hidden=true;
      send(blob,id);
      return;
    }
    bar.hidden=true;
    show('');
    document.querySelector('.grid').hidden=true;
    el('selection').textContent=BOARD+' · '+blob.name+' · '+Math.ceil(blob.size/1024)+' KiB';
    el('impact').textContent=(st.imageId===id?'This build is already installed. ':'')+(active.length?'Active zones that will stop: '+active.join(', '):'No zones currently running.');
    el('review').hidden=false;
    el('install').focus();
    el('install').onclick=()=>{
      el('review').hidden=true;
      el('install').onclick=null;
      try{send(blob,id)}catch(err){fail(err.message)}
    };
  }catch(err){fail(err.name==='AbortError'?'Request timed out. Check the connection.':err.message)}
}
el('uploadForm').onsubmit=el('urlForm').onsubmit=install;
)OTA");

  html += F("</script></body></html>");
  html.flush();
  server.sendContent("");
}

static void handleOtaUploadData() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    otaUploadAuthorized = otaHttpAuthenticate();
    otaUploadStarted = false;
    otaUploadComplete = false;
    otaUploadFailed = false;
    otaUploadError = "";
    if (!otaUploadAuthorized) return;

    String filename = upload.filename;
    filename.toLowerCase();
    if (!filename.endsWith(".bin")) {
      otaUploadFailed = true;
      otaUploadError = "Only an application .bin file can be installed.";
      return;
    }

    g_inHttp = true;
  } else if (!otaUploadAuthorized || otaUploadFailed) {
    return;
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    // WebServer sends full HTTP_UPLOAD_BUFLEN blocks until the final block.
    if (!otaUploadStarted) {
      const char* error = otaHeaderError(upload.buf, upload.currentSize);
      if (error || !ESP.getFreeSketchSpace()) {
        otaUploadFailed = true;
        otaUploadError = error ? error : "No OTA slot available. Use USB.";
        g_inHttp = false;
        return;
      }
      for (int z = 0; z < (int)zonesCount; ++z) {
        pendingStart[z] = false;
        if (zoneActive[z]) turnOffZone(z);
      }
      if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
        Update.printError(Serial);
        otaUploadFailed = true;
        otaUploadError = "Could not start flash update. Check the OTA partition.";
        g_inHttp = false;
        return;
      }
      otaUploadStarted = true;
    }
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
      otaUploadFailed = true;
      otaUploadError = "Flash write failed. The existing firmware is still selected.";
      Update.abort();
      g_inHttp = false;
    } else {
      yield();
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (!otaUploadStarted || !Update.end(true)) {
      Update.printError(Serial);
      otaUploadFailed = true;
      otaUploadError = "Firmware validation failed. The existing firmware is still selected.";
    } else {
      otaUploadComplete = true;
      Serial.printf("[OTA HTTP] Installed %u bytes\n", (unsigned)upload.totalSize);
    }
    g_inHttp = false;
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    otaUploadFailed = true;
    otaUploadError = "Upload was aborted. The existing firmware is still selected.";
    g_inHttp = false;
  }
}

static void handleOtaUploadResult() {
  if (!otaHttpAuthenticate()) {
    g_inHttp = false;
    return;
  }

  const bool success = otaUploadAuthorized && otaUploadStarted &&
                       otaUploadComplete && !otaUploadFailed && !Update.hasError();
  server.sendHeader("Connection", "close");
  if (!success) {
    const String message = otaUploadError.length()
      ? otaUploadError
      : String("No valid firmware file was received.");
    server.send(400, "text/plain", message);
    otaUploadAuthorized = false;
    otaUploadStarted = false;
    otaUploadComplete = false;
    g_inHttp = false;
    return;
  }

  server.send(200, "text/plain", "Update installed successfully. Controller restarting...");
  delay(750);
  ESP.restart();
}
#endif

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  Serial.printf("[BOOT] %s %s\n", __DATE__, __TIME__);

  // Clamp noisy logs (IDF)
  esp_log_level_set("*", ESP_LOG_WARN);
  esp_log_level_set("i2c", ESP_LOG_NONE);
  esp_log_level_set("i2c.master", ESP_LOG_NONE);
  esp_log_level_set("i2c_master", ESP_LOG_NONE);

  // Route larger heap allocations to PSRAM before long-lived page/cache buffers reserve.
  configurePsramForLargeBuffers();

  bootMillis = millis();

  // Pre-size hot Strings to reduce heap churn over long runtimes.
  meteoLocation.reserve(64);
  meteoModel.reserve(24);
  lastWeatherError.reserve(96);
  lastForecastError.reserve(96);

  // LittleFS
  if (!LittleFS.begin()) {
    Serial.println("LittleFS mount failed; formatting...");
    if (!(LittleFS.format() && LittleFS.begin())) {
      Serial.println("LittleFS unavailable; halt.");
      while (true) delay(1000);
    }
  }
  updateBootCount();
  initUpdateReportState();
  Serial.printf("[BOOT] count=%lu reset=%s (%d)\n",
                (unsigned long)bootCount,
                resetReasonText(esp_reset_reason()),
                (int)esp_reset_reason());

  // Config + schedule
  loadConfig();
  loadRainHistoryState();
  sanitizePinConfig();
  validatePinMap();
  // Start the bus only after loading the persisted pin configuration.
  bool i2cStarted = I2Cbus.begin(i2cSdaPin, i2cSclPin, 100000);
  I2Cbus.setTimeOut(20);
  Serial.printf("[I2C] SDA=%d SCL=%d start=%s\n",
                i2cSdaPin, i2cSclPin, i2cStarted ? "OK" : "FAILED");
  if (!LittleFS.exists("/schedule.txt")) saveSchedule();
  loadSchedule();
  initManualButtons();

  mainsChannel = P4; 
  tankChannel  = P5;

  // PCF8574 expanders (or GPIO fallback)
  bool expandersOk = initExpanders();
  if (!expandersOk) {
    Serial.println("PCF8574 relays not found; GPIO fallback.");
    initGpioFallback();
    useGpioFallback = true;
  } else {
    useGpioFallback = false;
    checkI2CHealth();
  }
  initGpioPinsForZones();

  initStatusLedPwm();

  configureStatusPixel();
  statusPixelSet(0, 0, 0); // Leave the pixel off until the first status update.

  applyLocalClimateOverride(true);

  // ---------- Display init ----------
  if (!displayEnabled) {
    Serial.println("[DISPLAY] disabled");
  } else if (displayUseTft) {
    if (initTftDisplay()) {
      showTftBootSplash();
    }
  } else {
    if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS, true, false)) {
      Serial.println("SSD1306 init failed");
      while (true) delay(100);
    }
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2); display.setCursor(0, 8);  display.print("Irrigation");
    display.setTextSize(1); display.setCursor(0, 36); display.print("AP: ESPIrrigationAP");
    display.setCursor(0, 50); display.print("http://192.168.4.1");
    display.display();
  }

  // Hostname + WiFi events
  WiFi.setHostname(kHost);
  WiFi.persistent(true);            // keep credentials in NVS across resets
  WiFi.setAutoReconnect(true);      // let core retry silently after power cycles

  // WiFiManager connect
  wifiManager.setWiFiAutoReconnect(true); // ESP32S3 sometimes drops without this
  wifiManager.setConnectRetries(6);       // more chances before giving up
  wifiManager.setConnectTimeout(20);      // seconds per connect attempt
  wifiManager.setSaveConnect(true);       // reconnect immediately after saving
  wifiManager.setTimeout(180);
  wifiManager.setConfigPortalTimeout(0);      // keep portal open until user configures
  wifiManager.setBreakAfterConfig(true);      // exit once credentials are saved
  WiFi.mode(WIFI_STA);                        // ensure STA mode for S2/S3
  if (!wifiManager.autoConnect("ESPIrrigationAP")) {
    Serial.println("WiFi connect failed -> opening config portal (ESPIrrigationAP).");
    wifiManager.startConfigPortal("ESPIrrigationAP");  // block here until configured
  }

  // Improve HTTP responsiveness
  configureWifiForHttp();

  if (!displayEnabled) {
    // Headless mode: web UI and controller logic stay active.
  } else if (displayUseTft) {
    showTftConnectedScreen();
    delay(TFT_CONNECTED_SCREEN_MS);
  } else {
    display.clearDisplay();
    display.setTextSize(2); display.setCursor(0, 0);  display.print("Connected!");
    display.setTextSize(1); display.setCursor(0, 20); display.print(WiFi.localIP().toString());
    display.setCursor(0, 32); display.print("espirrigation.local");
    display.display();
    delay(2500);
  }

  // Timezone + SNTP
  delay(250);
  applyTimezoneAndSNTP();
  {
    time_t now = time(nullptr);
    struct tm tcheck; localtime_r(&now, &tcheck);
    Serial.printf("[TIME] NTP ok: %04d-%02d-%02d %02d:%02d:%02d tz=%s mode=%d\n",
      tcheck.tm_year+1900, tcheck.tm_mon+1, tcheck.tm_mday,
      tcheck.tm_hour, tcheck.tm_min, tcheck.tm_sec,
      (tcheck.tm_isdst>0) ? "DST" : "STD", (int)tzMode);
  }
  rebuildRuntimeCountersFromEvents();

  // OTA
  #if ENABLE_OTA
    initOtaIdentity();
    ArduinoOTA.setHostname(kHost);
    if (otaPassword.length()) ArduinoOTA.setPassword(otaPassword.c_str());
    ArduinoOTA.begin();
  #endif

  mdnsStart();

  // -------- Routes --------
  Serial.println("[BOOT] registering routes");
  server.on("/", HTTP_GET, handleRoot);
  server.on("/schedule-html", HTTP_GET, handleScheduleHtml);
  server.on("/submit", HTTP_POST, handleSubmit);

  registerUiStyle(UI_HOME_URL, homeCss, sizeof(homeCss));
  registerUiStyle(UI_SETUP_URL, setupCss, sizeof(setupCss));
  registerUiStyle(UI_EVENTS_URL, eventsCss, sizeof(eventsCss));
  registerUiStyle(UI_DIAGNOSTICS_URL, diagnosticsCss, sizeof(diagnosticsCss));
  server.on("/setup", HTTP_GET, handleSetupPage);
  server.on("/configure", HTTP_POST, handleConfigure);

  server.on("/events", HTTP_GET, handleLogPage);
  server.on("/clearevents", HTTP_POST, handleClearEvents);

  server.on("/tank", HTTP_GET, handleTankCalibration);
  server.on("/diagnostics", HTTP_GET, handleDiagnosticsPage);
  server.on("/diagnostics.json", HTTP_GET, handleDiagnosticsJson);
  #if ENABLE_OTA
    server.on("/update", HTTP_GET, handleOtaUpdatePage);
    server.on("/update", HTTP_POST, handleOtaUploadResult, handleOtaUploadData);
  #endif
  server.on("/reset_boot_count", HTTP_POST, [](){
    HttpScope _scope;
    if (!saveBootCount(0)) {
      server.send(500, "text/plain", "Unable to save boot count");
      return;
    }
    bootCount = 0;
    server.send(200, "text/plain", "OK");
  });

  // /status JSON
  server.on("/status", HTTP_GET, [](){
    HttpScope _scope; // NEW: avoid heavy work while serving
    JsonDocument doc;

  const bool cooldownActiveNow = isCooldownActiveNow();
  const bool rainDelayBlockingNow = (rainActive || cooldownActiveNow);

  doc["rainDelayActive"] = rainDelayBlockingNow;
  doc["rainActive"]      = rainActive;
  doc["rainCooldownActive"] = cooldownActiveNow;
  doc["windDelayActive"] = windActive;
  doc["rainDelayCause"]  = rainDelayCauseText();
  doc["zonesCount"]      = zonesCount;
  doc["tankPct"]         = tankPercent();
  doc["tankRaw"]         = readTankRaw();
  doc["tankEmptyRaw"]    = tankEmptyRaw;
  doc["tankFullRaw"]     = tankFullRaw;
  doc["sourceMode"]      = sourceModeText();
  doc["wifiConnected"]   = (WiFi.status() == WL_CONNECTED);
  doc["wifiIp"]          = WiFi.localIP().toString();
  doc["rssi"]            = WiFi.RSSI();
  doc["firmwareVersion"] = kFirmwareVersion;
  doc["firmwareBuild"]   = kFirmwareBuildDate;
#if ENABLE_OTA
  doc["bootId"] = otaBootId;
  doc["imageId"] = otaImageId;
#endif
  doc["uptimeSec"]       = (millis() - bootMillis) / 1000;
  doc["totalScheduledRuntimeSec"] = totalScheduledRuntimeSec;
  doc["totalManualRuntimeSec"]    = totalManualRuntimeSec;
  doc["heapFree"]        = ESP.getFreeHeap();
  doc["heapMin"]         = ESP.getMinFreeHeap();
  doc["heapMaxAlloc"]    = ESP.getMaxAllocHeap();
  const int tftPct = (int)lroundf((float)g_tftBrightness * 100.0f / 255.0f);
  doc["tftBlPin"]         = tftBlPin;
  doc["tftPwm"]           = g_tftPwmReady;
  doc["tftBlOn"]          = g_tftBlOn;
  doc["tftDisplayOn"]     = g_tftDisplayOn;
  doc["tftBrightnessPct"] = tftPct;
  doc["tftWidth"]         = tftPanelWidth;
  doc["tftHeight"]        = tftPanelHeight;
    doc["displayType"]      = !displayEnabled ? "none" : (displayUseTft ? "tft" : "oled");
    doc["tempUnit"]         = tempUseFahrenheit ? "F" : "C";
    doc["climateSource"]    = climateSourceValue();
    doc["climateSourceLabel"] = climateSourceLabel();
    doc["dht22Pin"]          = dhtSensorPin;
    doc["localClimateValid"] = localClimateValid;
    if (isfinite(localTempC)) doc["localTempC"] = localTempC;
    else                      doc["localTempC"] = nullptr;
    if (isfinite(localHumidityPct)) doc["localHumidity"] = localHumidityPct;
    else                           doc["localHumidity"] = nullptr;

    // Current rain (actuals)
    doc["rain1hNow"] = rain1hNow;
    doc["rain3hNow"] = rain3hNow;

    // Forecast fields
    doc["rain12h"]     = isnan(rainNext12h_mm) ? 0.0f : rainNext12h_mm;
    doc["rain24h"]     = isnan(rainNext24h_mm) ? 0.0f : rainNext24h_mm;
    if (lastForecastUpdate && isfinite(rainNext24h_mm)) doc["forecastRain24h"] = rainNext24h_mm;
    else doc["forecastRain24h"] = nullptr;
    doc["pop12h"]      = (popNext12h_pct < 0 ? 0 : popNext12h_pct);
    doc["nextRainInH"] = (nextRainIn_h < 0 ? 255 : nextRainIn_h);
    doc["gust24h"]     = isnan(maxGust24h_ms) ? 0.0f : maxGust24h_ms;
    doc["tmin"]        = isnan(todayMin_C) ? 0.0f : todayMin_C;
    doc["tmax"]        = isnan(todayMax_C) ? 0.0f : todayMax_C;
    doc["sunrise"]     = (uint32_t)todaySunrise;
    doc["sunset"]      = (uint32_t)todaySunset;
    const bool daylightCurrent = daylightIsCurrent();
    if (daylightCurrent && isfinite(daylightSeconds)) doc["daylightSeconds"] = daylightSeconds;
    else doc["daylightSeconds"] = nullptr;
    if (daylightCurrent && isfinite(daylightChangeSeconds)) doc["daylightChangeSeconds"] = daylightChangeSeconds;
    else doc["daylightChangeSeconds"] = nullptr;

    // local vs UTC offset
    time_t nowEpoch = time(nullptr);
    struct tm ltm; localtime_r(&nowEpoch, &ltm);
    struct tm gtm; gmtime_r(&nowEpoch,  &gtm);
    int localMin = ltm.tm_hour*60 + ltm.tm_min;
    int utcMin   = gtm.tm_hour*60 + gtm.tm_min;
    int deltaMin = localMin - utcMin;
    if (deltaMin >  12*60) deltaMin -= 24*60;
    if (deltaMin < -12*60) deltaMin += 24*60;

    char sunriseLocal[6] = "--:--";
    char sunsetLocal[6] = "--:--";
    if (todaySunrise > 0) {
      struct tm tsr;
      localtime_r(&todaySunrise, &tsr);
      strftime(sunriseLocal, sizeof(sunriseLocal), "%H:%M", &tsr);
    }
    if (todaySunset > 0) {
      struct tm tss;
      localtime_r(&todaySunset, &tss);
      strftime(sunsetLocal, sizeof(sunsetLocal), "%H:%M", &tss);
    }

    doc["deviceEpoch"]  = (uint32_t)nowEpoch;
    doc["utcOffsetMin"] = deltaMin;
    doc["isDST"]        = (ltm.tm_isdst > 0);
    doc["tzAbbrev"]     = (ltm.tm_isdst>0) ? "DST" : "STD";
    doc["sunriseLocal"] = sunriseLocal;
    doc["sunsetLocal"]  = sunsetLocal;
    doc["weatherHttp"]  = lastWeatherHttpCode;
    doc["forecastHttp"] = lastForecastHttpCode;
    if (lastWeatherError.length())  doc["weatherError"]  = lastWeatherError;
    if (lastForecastError.length()) doc["forecastError"] = lastForecastError;

    // Feature gates
    doc["masterOn"]          = systemMasterEnabled;
    doc["cooldownUntil"]     = rainCooldownUntilEpoch;
    doc["cooldownRemaining"] = (rainCooldownUntilEpoch>nowEpoch) ? (rainCooldownUntilEpoch - nowEpoch) : 0;
    doc["rainThresh24h"]     = rainThreshold24h_mm;
    doc["rainCooldownMin"]   = rainCooldownMin;
    doc["rainCooldownHours"] = rainCooldownMin / 60;
    doc["runConcurrent"] = runZonesConcurrent;
    doc["smartWatering"] = smartWateringEnabled;
    String skipReason;
    doc["smartFactor"] = smartFactorForZone(-1, &skipReason);
    doc["smartSkipReason"] = skipReason;
    doc["moistureEnabled"] = moistureProbeEnabled;
    doc["moistureSource"] = moistureUseMeteo ? "meteo" : "probe";
    doc["moisturePct"] = moisturePercent();
    doc["moistureVolumePct"] = meteoMoistureVolumePercent();
    doc["moistureRaw"] = moistureRaw();
    doc["moistureSkip"] = isSoilWetForSmartSkip();

    // Zones snapshot
    JsonArray zones = doc["zones"].to<JsonArray>();
    for (int i=0; i<zonesCount; i++){
      JsonObject z = zones.add<JsonObject>();
      z["active"] = zoneActive[i];
      z["name"]   = zoneNames[i];
      unsigned long rem = 0;
      if (zoneActive[i]) {
        unsigned long elapsed = (millis() - zoneStartMs[i]) / 1000;
        unsigned long total   = zoneRunTotalSec[i];
        if (total == 0) total = durationForSlot(i,1);
        rem = (elapsed < total ? total - elapsed : 0);
      }
      z["remaining"] = rem;
      unsigned long total = zoneRunTotalSec[i];
      if (total == 0) total = durationForSlot(i,1);
      z["totalSec"]  = total;
    }

    // Current weather pass-through from decoded snapshot.
    doc["temp"]       = isfinite(curTempC) ? curTempC : 0.0f;
    doc["feels_like"] = isfinite(curFeelsC) ? curFeelsC : 0.0f;
    doc["humidity"]   = (curHumidityPct >= 0) ? curHumidityPct : 0;
    doc["pressure"]   = isfinite(curPressureHpa) ? curPressureHpa : 0.0f;
    doc["pressureTrend"] = curPressureTrend;
    doc["wind"]       = isfinite(curWindMs) ? curWindMs : 0.0f;
    doc["gustNow"]    = isfinite(curGustMs) ? curGustMs : 0.0f;
    doc["windDirText"]= formatWindDirection(curWindDirDeg);
    if (isfinite(curWindDirDeg)) doc["windDirDeg"] = normalizeDegrees360(curWindDirDeg);
    else                         doc["windDirDeg"] = nullptr;
    doc["condMain"]   = (curWeatherCode >= 0) ? meteoCodeToMain(curWeatherCode) : "";
    doc["condDesc"]   = (curWeatherCode >= 0) ? meteoCodeToDesc(curWeatherCode) : "";
    doc["icon"]       = "";
    doc["owmTzSec"]   = curUtcOffsetSec;
    // Always expose location for UI
    doc["cityName"] = meteoLocationLabel();
    doc["meteoModel"] = meteoModel;
    if (isValidLatLon(meteoLat, meteoLon)) {
      doc["lat"] = meteoLat;
      doc["lon"] = meteoLon;
    }

    // Next Water (queue-first)
    {
      NextWaterInfo nw = computeNextWatering();
      if (nw.zone >= 0) {
        doc["nextWaterEpoch"]  = (uint32_t)nw.epoch;
        doc["nextWaterZone"]   = nw.zone;
        doc["nextWaterName"]   = zoneNames[nw.zone];
        doc["nextWaterDurSec"] = nw.durSec;
      } else {
        doc["nextWaterEpoch"]  = 0;
        doc["nextWaterZone"]   = 255;
        doc["nextWaterName"]   = "";
        doc["nextWaterDurSec"] = 0;
      }
    }

    // Pause / delay toggles
    doc["systemPaused"]          = isPausedNow();
    doc["pauseUntil"]            = pauseUntilEpoch;
    doc["rainForecastEnabled"]   = rainDelayFromForecastEnabled;
    doc["rainSensorEnabled"]     = rainSensorEnabled;

    // NEW: actual rolling 24h rainfall
    doc["rain24hActual"] = last24hActualRain();

    String out;
    out.reserve(2200);
    serializeJson(doc, out);
    server.send(200, "application/json", out);
  });

  // Time API
  server.on("/api/time", HTTP_GET, [](){
    HttpScope _scope;
    time_t nowEpoch = time(nullptr);
    struct tm lt; localtime_r(&nowEpoch, &lt);
    struct tm gt; gmtime_r(&nowEpoch,  &gt);
    JsonDocument d;
    d["epoch"] = (uint32_t)nowEpoch;
    char buf[32];
    strftime(buf,sizeof(buf),"%Y-%m-%d %H:%M:%S",&lt); d["local"] = buf;
    strftime(buf,sizeof(buf),"%Y-%m-%d %H:%M:%S",&gt); d["utc"]   = buf;
    d["isDST"] = (lt.tm_isdst>0);
    d["tz"]    = (lt.tm_isdst>0) ? "DST" : "STD";
    String out;
    out.reserve(180);
    serializeJson(d, out);
    server.send(200,"application/json",out);
  });

  // Tank calibration endpoints
  server.on("/setTankEmpty", HTTP_POST, []() {
    HttpScope _scope;
    if (isValidAdcPin(tankLevelPin)) {
      tankEmptyRaw = readTankRaw();
      saveConfig();
      server.sendHeader("Location", "/tank", true);
      server.send(302, "text/plain", "");
    } else {
      server.send(400, "text/plain", "Invalid ADC pin for tank sensor");
    }
  });
  server.on("/setTankFull", HTTP_POST, []() {
    HttpScope _scope;
    if (isValidAdcPin(tankLevelPin)) {
      tankFullRaw = readTankRaw();
      saveConfig();
      server.sendHeader("Location", "/tank", true);
      server.send(302, "text/plain", "");
    } else {
      server.send(400, "text/plain", "Invalid ADC pin for tank sensor");
    }
  });

  // Manual control per zone
  for (int i=0; i<MAX_ZONES; i++){
    server.on(String("/valve/on/")+i,  HTTP_POST, [i](){
      HttpScope _s;
      String error;
      if (turnOnValveManual(i, &error)) server.send(200, "text/plain", "OK");
      else server.send(409, "text/plain", error.length() ? error : "Manual start failed");
    });
    server.on(String("/valve/off/")+i, HTTP_POST, [i](){ HttpScope _s; turnOffValveManual(i); server.send(200,"text/plain","OK"); });
  }
  server.on("/stopall", HTTP_POST, [](){
    HttpScope _scope;
    stopAllWatering();
    server.send(200,"text/plain","OK");
  });
  server.on("/toggleBacklight", HTTP_POST, [](){
    HttpScope _scope;
    toggleBacklight();
    server.send(200,"text/plain","Display toggled");
  });

  // I2C tools
#if ENABLE_DEBUG_ROUTES
  server.on("/i2c-test", HTTP_GET, [](){
    HttpScope _scope;
    if (useGpioFallback) { server.send(500,"text/plain","Fallback active"); return; }
    for (uint8_t ch : PCH) { pcfOut.digitalWrite(ch, LOW); delay(100); pcfOut.digitalWrite(ch, HIGH); delay(60); }
    server.send(200,"text/plain","PCF8574 pulse OK");
  });
  server.on("/whereami", HTTP_GET, [](){
    HttpScope _scope;
    String out;
    out.reserve(96);
    out += "ip=";   out += WiFi.localIP().toString(); out += "\n";
    out += "ssid="; out += WiFi.SSID();               out += "\n";
    out += "mac=";  out += WiFi.macAddress();
    server.send(200,"text/plain",out);
  });
#endif
  
  // Downloads / Admin
  server.on("/download/config.txt", HTTP_GET, [](){
    HttpScope _scope;
#if ENABLE_OTA
    // config.txt contains the MQTT and OTA credentials. Once an OTA password
    // exists, require it before allowing the file to leave the controller.
    if (otaPassword.length() && !otaHttpAuthenticate()) return;
#endif
    if (LittleFS.exists("/config.txt")){ File f=LittleFS.open("/config.txt","r"); server.streamFile(f,"text/plain"); f.close(); }
    else server.send(404,"text/plain","missing");
  });
  server.on("/download/schedule.txt", HTTP_GET, [](){
    HttpScope _scope;
    if (LittleFS.exists("/schedule.txt")){ File f=LittleFS.open("/schedule.txt","r"); server.streamFile(f,"text/plain"); f.close(); }
    else server.send(404,"text/plain","missing");
  });
  server.on("/download/events.csv", HTTP_GET, [](){
    HttpScope _scope;
    if (LittleFS.exists("/events.csv")){ File f=LittleFS.open("/events.csv","r"); server.streamFile(f,"text/csv"); f.close(); }
    else server.send(404,"text/plain","No event log");
  });
  server.on("/tft_selftest", HTTP_GET, [](){
    HttpScope _scope;
    if (!displayEnabled || !displayUseTft) {
      server.send(400, "text/plain", displayEnabled ? "Display mode is OLED" : "Display is disabled");
      return;
    }
    String msg;
    bool pinsOk = true;
    auto chk = [&](const char* name, int pin, bool allowNeg){
      if (pin == -1 && allowNeg) return;
      if ((allowNeg && !isValidOptionalTftPin(pin)) || (!allowNeg && !isValidTftSignalPin(pin))) {
        pinsOk = false;
        msg += String(name) + " invalid/unsafe: " + String(pin) + "\n";
      }
    };
    chk("TFT_SCLK", tftSclkPin, false);
    chk("TFT_MOSI", tftMosiPin, false);
    chk("TFT_CS",   tftCsPin,   false);
    chk("TFT_DC",   tftDcPin,   false);
    chk("TFT_RST",  tftRstPin,  true);
    chk("TFT_BL",   tftBlPin,   true);

    if (!pinsOk) {
      server.send(500, "text/plain", msg.length() ? msg : "Invalid TFT pins");
      return;
    }

    const bool oldBlOn = g_tftBlOn;
    const bool oldDisp = g_tftDisplayOn;
    const uint8_t oldDuty = g_tftBrightness;

    tftInitBacklightPwm();

    tftRefreshAndFillScreen(ST77XX_RED);   delay(120);
    tftRefreshAndFillScreen(ST77XX_GREEN); delay(120);
    tftRefreshAndFillScreen(ST77XX_BLUE);  delay(120);
    tftRefreshAndFillScreen(ST77XX_BLACK);
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.setCursor(10, 10);
    tft.print("TFT SELF-TEST");
    tft.setTextSize(1);
    tft.setCursor(10, 36);
    tft.print("SCLK "); tft.print(tftSclkPin);
    tft.print(" MOSI "); tft.print(tftMosiPin);
    tft.print(" CS "); tft.print(tftCsPin);
    tft.setCursor(10, 52);
    tft.print("DC "); tft.print(tftDcPin);
    tft.print(" RST "); tft.print(tftRstPin);
    tft.print(" BL "); tft.print(tftBlPin);

    if (tftBlPin >= 0) {
      if (g_tftPwmReady) {
        tftSetBrightness(100); delay(120);
        tftSetBrightness(20);  delay(120);
        tftSetBrightness(80);  delay(120);
      } else {
        tftBacklight(false); delay(150);
        tftBacklight(true);  delay(150);
      }
    }

    if (tftBlPin >= 0) {
      const int oldPct = (int)lroundf((float)oldDuty * 100.0f / 255.0f);
      tftSetBrightness((uint8_t)oldPct);
      tftBacklight(oldBlOn);
    } else {
      tftDisplay(oldDisp);
    }
    markTftScreensDirty();

    msg = "TFT self-test OK\n";
    msg += "PWM: "; msg += (g_tftPwmReady ? "yes" : "no");
    msg += "\nBacklight: ";
    msg += (tftBlPin >= 0 ? (g_tftBlOn ? "on" : "off") : (g_tftDisplayOn ? "display-on" : "display-off"));
    server.send(200, "text/plain", msg);
  });
  server.on("/tft_brightness", HTTP_POST, [](){
    HttpScope _scope;
    if (!displayEnabled || !displayUseTft) { server.send(400, "text/plain", displayEnabled ? "Display mode is OLED" : "Display is disabled"); return; }
    if (tftBlPin < 0) { server.send(500,"text/plain","No backlight pin"); return; }
    int lvl = server.hasArg("level") ? server.arg("level").toInt() : 100;
    if (lvl < 0) lvl = 0; if (lvl > 100) lvl = 100;
    tftSetBrightness((uint8_t)lvl);
    server.send(200,"text/plain","OK");
  });
  server.on("/reboot", HTTP_POST, [](){
    HttpScope _scope;
    server.send(200,"text/plain","restarting"); delay(200); ESP.restart();
  }); 
  // Pause/Resume/Delays/Forecast toggle
  server.on("/clear_delays", HTTP_POST, [](){
    HttpScope _scope;
    stopAllWatering();
    server.send(200,"text/plain","OK");
  });
  server.on("/pause", HTTP_POST, [](){
    HttpScope _scope;
    time_t nowEp = time(nullptr);
    String secStr = server.arg("sec");
    uint32_t sec = secStr.length()? secStr.toInt() : (24u*3600u);
    systemPaused = true;
    pauseUntilEpoch = sec ? (nowEp + sec) : 0;
    saveConfig();
    server.send(200,"text/plain","OK");
  });
  server.on("/resume", HTTP_POST, [](){
    HttpScope _scope;
    systemPaused = false; pauseUntilEpoch = 0; saveConfig();
    server.send(200,"text/plain","OK");
  });
  server.on("/set_rain_forecast", HTTP_POST, [](){
    HttpScope _scope;
    rainDelayFromForecastEnabled = server.hasArg("on");
    saveConfig();
    server.send(200,"text/plain", rainDelayFromForecastEnabled ? "on" : "off");
  });

  // Master and cooldown
  server.on("/master", HTTP_POST, [](){
    HttpScope _scope;
    systemMasterEnabled = server.hasArg("on");  // Dashboard only (not in Setup)
    saveConfig();
    server.send(200,"text/plain", systemMasterEnabled ? "on" : "off");
  });
  server.on("/clear_cooldown", HTTP_POST, [](){
    HttpScope _scope;
    rainCooldownUntilEpoch = 0;
    server.send(200,"text/plain","OK");
  });

  Serial.println("[BOOT] starting web server");
  server.begin();
  Serial.println("[BOOT] web server started");

  // MQTT
  Serial.println("[BOOT] mqtt setup");
  mqttSetup();
  _lastMqttAttempt = millis();
  Serial.println("[BOOT] setup complete");
}

// ---------- Loop ----------
// Run control checks independently of display refresh and web request duration.
static void tickIrrigationControl() {
  const uint32_t now = millis();
  if (now - lastTimeQuery >= TIME_QUERY_MS) {
    lastTimeQuery = now;
    time_t nowTime = time(nullptr);
    localtime_r(&nowTime, &cachedTm);
  }

  if (cachedTm.tm_hour == 0 && cachedTm.tm_min == 0) {
    if (!midnightDone) {
      todayMin_C = NAN;
      todayMax_C = NAN;
      midnightDone = true;
    }
  } else midnightDone = false;

  enforceNoWaterPeriod();
  checkWindRain();
  stopAutoZonesForBlock();
  // Expiry is checked on every control pass, not only on the 1-second start tick.
  for (int z = 0; z < (int)zonesCount; ++z) {
    if (zoneActive[z] && hasDurationCompleted(z)) turnOffZone(z);
  }
  // -------- SCHEDULER (supports sequential or concurrent) --------
  if (now - lastScheduleTick >= SCHEDULE_TICK_MS) {
    lastScheduleTick = now;

    bool anyActive = false;
    for (int z=0; z<(int)zonesCount; z++) {
      if (zoneActive[z]) { anyActive = true; break; }
    }

    if (!isBlockedNow()) {
      for (int z=0; z<(int)zonesCount; z++) {
        if (shouldStartZone(z)) {
          // Cancel when blocked/rain; queue during wind so it can run later.
          if (isBlockedNow()) { cancelStart(z, "BLOCKED", false); continue; }
          if (rainActive)     { cancelStart(z, "RAIN",    true ); continue; }
          if (windBlocksZone(z)) { pendingStart[z] = true; logEvent(z,"QUEUED","WIND",false); continue; }

          if (!runZonesConcurrent) {
            // sequential: only start if nothing is running; else queue (still allowed)
            if (anyActive) { pendingStart[z] = true; logEvent(z,"QUEUED","ACTIVE RUN",false); }
            else { turnOnZone(z); anyActive = true; }
          } else {
            // concurrent: start regardless of other active zones
            turnOnZone(z); anyActive = true;
          }
        }
      }

      if (!runZonesConcurrent) {
        // sequential: drain one queued zone if nothing currently running
        if (!anyActive && !rainActive) {
          for (int z=0; z<(int)zonesCount; z++) if (pendingStart[z] && !windBlocksZone(z)) { pendingStart[z]=false; turnOnZone(z); break; }
        }
      } else if (!rainActive) {
        // concurrent: start any queued zones once delays clear
        for (int z=0; z<(int)zonesCount; z++) {
          if (pendingStart[z] && !windBlocksZone(z)) { pendingStart[z]=false; turnOnZone(z); anyActive = true; }
        }
      }
    }
  }

}

void loop() {
  static bool firstLoopLogged = false;
  static uint32_t lastWifiCheck = 0;

  if (!firstLoopLogged) {
    firstLoopLogged = true;
    Serial.println("[BOOT] first loop");
  }

  tickIrrigationControl();
  uint32_t now = millis();
  #if ENABLE_OTA
  ArduinoOTA.handle();
  #endif

  server.handleClient();
  now = millis(); // A page load/save may have taken time.

  if (WiFi.status() != WL_CONNECTED && now - lastWifiCheck >= WIFI_CHECK_MS) {
    lastWifiCheck = now;
    wifiCheck();
    now = millis();
  }

  static bool wifiWasConnected = false;
  const bool wifiConnected = WiFi.status() == WL_CONNECTED;
  if (wifiConnected && !wifiWasConnected) configureWifiForHttp();
  wifiWasConnected = wifiConnected;

  tickUpdateReport();

  mqttEnsureConnected();
  tickManualButtons();
  tickIrrigationControl(); // Apply HTTP/MQTT/manual commands before background work.
  tickWeather();
  mqttPublishStatus();
  tickAutoBacklight();
  tickIrrigationControl(); // Recheck expiry after sensor reads and weather parsing.
  server.handleClient(); // Progress queued requests before the display refresh.
  tickIrrigationControl();
  now = millis();

  // Track transitions to clear/refresh screens
  static bool lastWasDelayScreen = false;
  static bool delayScreenShowingHome = false;
  static uint32_t delayScreenPageSince = 0;

  bool manualActive = (manualScreenUntilMs != 0 && (int32_t)(manualScreenUntilMs - now) > 0);
  if (!manualActive && manualScreenUntilMs != 0) {
    manualScreenUntilMs = 0;
    g_forceHomeReset = true;
    lastScreenRefresh = 0;
  }

  const bool hardBlock = (!systemMasterEnabled || isPausedNow());
  const bool cooldownActive = isCooldownActiveNow();
  const bool manualDelayBypassActive = hasActiveManualZone();
  bool windBypassRunning = false;
  for (int z = 0; z < (int)zonesCount; ++z) {
    if (zoneActive[z] && !zoneWindDelayEnabled[z]) windBypassRunning = true;
  }
  const bool delayScreenActive = !manualActive &&
                                 !manualDelayBypassActive &&
                                 (hardBlock || cooldownActive || rainActive || (windActive && !windBypassRunning));

  if (delayScreenActive) {
    if (!lastWasDelayScreen) {
      g_forceRainReset = true;
      g_forceHomeReset = true;
      delayScreenShowingHome = false;
      delayScreenPageSince = now;
      lastScreenRefresh = 0;
    }

    const bool scrollRainWindScreens = (rainActive || windActive || !systemMasterEnabled);
    if (scrollRainWindScreens) {
      if (now - delayScreenPageSince >= DELAY_SCREEN_SCROLL_MS) {
        delayScreenPageSince = now;
        delayScreenShowingHome = !delayScreenShowingHome;
        if (delayScreenShowingHome) g_forceHomeReset = true;
        else                        g_forceRainReset = true;
        lastScreenRefresh = 0;
      }
    } else if (delayScreenShowingHome) {
      delayScreenShowingHome = false;
      delayScreenPageSince = now;
      g_forceRainReset = true;
      lastScreenRefresh = 0;
    }

    if (now - lastScreenRefresh >= 1000) {
      lastScreenRefresh = now;
      if (delayScreenShowingHome) HomeScreen();
      else                        RainScreen();
      lastWasDelayScreen = true;
    }
  } else if (lastWasDelayScreen) {
    // Only clear once delay has actually ended
    lastWasDelayScreen = false;
    if (!displayEnabled) {
      // No display to clear.
    } else if (displayUseTft) {
      tftRefreshAndFillScreen(C_BG);
    } else {
      display.clearDisplay();
      display.display();
    }
    lastScreenRefresh = 0; // force immediate HomeScreen paint
    g_forceHomeReset = true;
  }

  if (!useGpioFallback && (now - lastI2cCheck >= I2C_CHECK_MS)) {
    lastI2cCheck = now; checkI2CHealth();
  }

  // Skip missed frames during web/display work. Both drivers skip unchanged values.
  static uint32_t lastLedFrame = 0;
  if ((statusPixelReady || g_statusLedPwmReady) && now - lastLedFrame >= 16U) {
    lastLedFrame = now;
    if (statusPixelReady) updateStatusPixel();
    if (g_statusLedPwmReady) updateStatusLedPwm();
  }

  if (!delayScreenActive && now - lastScreenRefresh >= 1000) {
    lastScreenRefresh = now;
    if (manualActive) {
      drawManualSelection();
    } else {
      int activeZone = -1;
      for (int z = 0; z < (int)zonesCount; ++z) {
        if (zoneActive[z]) { activeZone = z; break; }
      }
      if (activeZone >= 0) updateLCDForZone(activeZone);
      else HomeScreen();
    }
  }
  delay(LOOP_SLEEP_MS);
}

// ---------- Connectivity / I2C health ----------
void wifiCheck() {
  if (WiFi.status()!=WL_CONNECTED) {
    Serial.println("Reconnecting WiFi...");
    WiFi.disconnect(false, false);   // do NOT clear saved credentials
    WiFi.reconnect();

    // The Wi-Fi stack reconnects asynchronously; keep servicing controls.
  }
}

void checkI2CHealth() {
  bool anyErr=false;
  for (uint8_t addr : expanderAddrs) {
    I2Cbus.beginTransmission(addr);
    if (I2Cbus.endTransmission()!=0) { anyErr=true; break; }
  }
  if (anyErr) {
    i2cFailCount++;
    if (i2cFailCount >= I2C_HEALTH_DEBOUNCE) {
      Serial.println("I2C unstable ? GPIO fallback");
      useGpioFallback = true; initGpioFallback();
    }
  } else i2cFailCount = 0;
}

void initGpioFallback() {
  useGpioFallback = true;

  for (uint8_t i = 0; i < MAX_ZONES; i++) {
    gpioInitOutput(zonePins[i], zoneGpioActiveLow[i]);
  }

  gpioInitOutput(mainsPin, mainsGpioActiveLow);
  gpioInitOutput(tankPin, tankGpioActiveLow);
  gpioInitOutput(powerSupplyPin, powerSupplyActiveLow);
}

void initGpioPinsForZones() {
  // Initialise GPIO outputs for any zones not handled by the PCF expanders.
  for (uint8_t i = 0; i < zonesCount && i < MAX_ZONES; i++) {
    if (useExpanderForZone(i)) continue;
    gpioInitOutput(zonePins[i], zoneGpioActiveLow[i]);
  }

  // Prepare mains/tank GPIO pins when using fallback or when running more than 4 zones
  // (so PCF pins remain dedicated to zone control).
  if (useGpioFallback || zonesCount > 4) {
    gpioInitOutput(mainsPin, mainsGpioActiveLow);
    gpioInitOutput(tankPin, tankGpioActiveLow);
  }

  gpioInitOutput(powerSupplyPin, powerSupplyActiveLow);
}

// ---------- Manual hardware buttons (select + start/stop) ----------
static void resetManualButtonState(ManualButtonState& state, int pin) {
  int level = HIGH;
  if (pin >= 0) level = digitalRead(pin);
  state.stableState = level;
  state.lastRawState = level;
  state.lastRawChangeMs = millis();
  state.lastPressMs = 0;
}

static bool consumeManualButtonPress(int pin, ManualButtonState& state, uint32_t nowMs) {
  if (pin < 0) return false;

  const int raw = digitalRead(pin);
  if (raw != state.lastRawState) {
    state.lastRawState = raw;
    state.lastRawChangeMs = nowMs;
  }
  if ((uint32_t)(nowMs - state.lastRawChangeMs) < MANUAL_BTN_DEBOUNCE_MS) return false;
  if (raw == state.stableState) return false;

  state.stableState = raw;
  if (raw != LOW) return false;
  if ((uint32_t)(nowMs - state.lastPressMs) < MANUAL_BTN_REPEAT_GUARD_MS) return false;

  state.lastPressMs = nowMs;
  return true;
}

static int firstActiveZoneIndex() {
  for (int i = 0; i < (int)zonesCount; ++i) {
    if (zoneActive[i]) return i;
  }
  return -1;
}

void showManualSelection() {
  manualScreenUntilMs = millis() + 15000UL;
  g_forceManualReset = true;
  drawManualSelection();
}

void drawManualSelection() {
  if (!displayEnabled) return;
  const int selectedZone = manualSelectedZone % zonesCount;
  const bool selectedActive = zoneActive[selectedZone];
  const char* selectedZoneName = zoneNames[selectedZone].c_str();

  if (!displayUseTft) {
    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(0, 0);
    display.print("Manual");
    display.setCursor(0, 24);
    display.print(selectedZoneName);
    display.setTextSize(1);
    display.setCursor(0, 50);
    display.print("State: ");
    display.print(selectedActive ? "ON" : "OFF");
    display.display();
    return;
  }

  const int W = tft.width();
  const int H = tft.height();
  static bool init = false;
  static int lastW = -1;
  static int lastH = -1;
  static int lastZone = -1;
  static int lastStatusId = -1;
  static int lastActiveZone = -2;
  static bool lastQueued = false;
  static bool lastPinReady = false;
  static bool lastSelectedActive = false;

  const bool layoutChanged = g_forceManualReset || !init || lastW != W || lastH != H;
  const int activeZone = firstActiveZoneIndex();
  const bool selectedQueued = pendingStart[selectedZone];
  const bool pinReady = useExpanderForZone(selectedZone) ||
                        isValidOutputPin(zonePins[selectedZone]);

  int statusId = 0;
  const char* statusText = "READY";
  uint16_t statusColor = C_GOOD;
  char detailLine[64] = "Press Start to toggle";

  if (!pinReady) {
    statusId = 1;
    statusText = "NO PIN";
    statusColor = C_BAD;
    snprintf(detailLine, sizeof(detailLine), "Assign an output pin for %s", selectedZoneName);
  } else if (selectedActive) {
    statusId = 2;
    statusText = "ACTIVE";
    statusColor = C_GOOD;
    snprintf(detailLine, sizeof(detailLine), "Running now");
  } else if (selectedQueued) {
    statusId = 3;
    statusText = "QUEUED";
    statusColor = C_WARN;
    snprintf(detailLine, sizeof(detailLine), "Waiting for wind or active run");
  } else if (!systemMasterEnabled) {
    statusId = 4;
    statusText = "MANUAL";
    statusColor = C_ACCENT;
    snprintf(detailLine, sizeof(detailLine), "Master off: manual control ready");
  } else if (isBlockedNow()) {
    statusId = 4;
    statusText = "BLOCKED";
    statusColor = C_BAD;
    if (isPausedNow()) snprintf(detailLine, sizeof(detailLine), "System pause is active");
    else snprintf(detailLine, sizeof(detailLine), "After-Rain Delay is active");
  } else if (rainActive) {
    statusId = 5;
    statusText = "RAIN";
    statusColor = C_BAD;
    snprintf(detailLine, sizeof(detailLine), "Rain delay is active");
  } else if (windBlocksZone(selectedZone)) {
    statusId = 7;
    statusText = "WIND";
    statusColor = C_WARN;
    snprintf(detailLine, sizeof(detailLine), "Start will queue until wind clears");
  } else if (!runZonesConcurrent && activeZone >= 0 && activeZone != selectedZone) {
    statusId = 6;
    statusText = "BUSY";
    statusColor = C_WARN;
    snprintf(detailLine, sizeof(detailLine), "%s is already running", zoneNames[activeZone].c_str());
  }

  if (layoutChanged) {
    tftRefreshAndFillScreen(C_BG);
    drawTopBar("Manual", "BTN", C_ACCENT);

    int cardW = W - 24;
    int cardH = 108;
    int cardX = 12;
    int cardY = (H - cardH) / 2 - 10;
    if (cardY < 44) cardY = 44;
    drawCard(cardX, cardY, cardW, cardH, C_PANEL, C_EDGE);
    tft.drawFastHLine(cardX + 1, cardY + 58, cardW - 2, C_EDGE);
    tft.drawFastHLine(cardX + 1, cardY + 84, cardW - 2, C_EDGE);

    init = true;
    lastW = W;
    lastH = H;
    lastZone = -1;
    lastStatusId = -1;
    lastActiveZone = -2;
    lastQueued = false;
    lastPinReady = false;
    lastSelectedActive = false;
    g_forceManualReset = false;
  }

  if (layoutChanged || lastZone != selectedZone || lastStatusId != statusId ||
      lastActiveZone != activeZone || lastQueued != selectedQueued || lastPinReady != pinReady ||
      lastSelectedActive != selectedActive) {
    int cardW = W - 24;
    int cardH = 108;
    int cardX = 12;
    int cardY = (H - cardH) / 2 - 10;
    if (cardY < 44) cardY = 44;

    int pillW = 10 + (int)strlen(statusText) * 6;
    int pillX = cardX + cardW - pillW - 12;
    int titleX = cardX + 12;
    int maxTitleW = pillX - titleX - 8;
    int16_t titleX1 = 0, titleY1 = 0;
    uint16_t titleW = 0, titleH = 0;
    uint8_t titleSize = 2;
    tft.setTextSize(titleSize);
    tft.getTextBounds(selectedZoneName, 0, 0, &titleX1, &titleY1, &titleW, &titleH);
    if ((int)titleW > maxTitleW) {
      titleSize = 1;
      tft.setTextSize(titleSize);
      tft.getTextBounds(selectedZoneName, 0, 0, &titleX1, &titleY1, &titleW, &titleH);
    }

    tft.fillRect(cardX + 10, cardY + 10, cardW - 20, cardH - 20, C_PANEL);
    tft.setTextColor(C_TEXT);
    tft.setTextSize(titleSize);
    tft.setCursor(titleX, cardY + (titleSize == 2 ? 18 : 22));
    tft.print(selectedZoneName);

    tft.fillRect(pillX, cardY + 16, pillW, 18, statusColor);
    tft.drawRect(pillX, cardY + 16, pillW, 18, C_EDGE);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_BLACK);
    tft.setCursor(pillX + 5, cardY + 21);
    tft.print(statusText);

    tft.setTextColor(C_MUTED);
    tft.setCursor(cardX + 12, cardY + 66);
    tft.print(detailLine);

    const char* stateText = selectedActive ? "ON" : "OFF";
    uint16_t stateColor = selectedActive ? C_GOOD : C_BAD;
    int statePillW = 24;
    int statePillX = cardX + 12;
    int statePillY = cardY + 88;
    tft.fillRect(statePillX, statePillY, statePillW, 14, stateColor);
    tft.drawRect(statePillX, statePillY, statePillW, 14, C_EDGE);
    tft.setTextColor(ST77XX_BLACK);
    tft.setTextSize(1);
    tft.setCursor(statePillX + 5, statePillY + 4);
    tft.print(stateText);
    tft.setTextColor(C_TEXT);
    tft.setCursor(cardX + 42, cardY + 92);
    tft.print("Selected zone is ");
    tft.print(stateText);
    tft.setTextColor(C_MUTED);
    tft.setCursor(cardX + 168, cardY + 92);
    tft.print("| Start toggles");

    lastZone = selectedZone;
    lastStatusId = statusId;
    lastActiveZone = activeZone;
    lastQueued = selectedQueued;
    lastPinReady = pinReady;
    lastSelectedActive = selectedActive;
  }
}

void initManualButtons() {
  if (manualSelectedZone >= zonesCount) manualSelectedZone = 0;

  if (manualSelectPin >= 0 && manualSelectPin <= 39) {
    pinMode(manualSelectPin, INPUT_PULLUP);
    resetManualButtonState(g_manualSelectBtn, manualSelectPin);
  } else {
    manualSelectPin = -1;
    resetManualButtonState(g_manualSelectBtn, -1);
  }

  if (manualStartPin >= 0 && manualStartPin <= 39) {
    pinMode(manualStartPin, INPUT_PULLUP);
    resetManualButtonState(g_manualStartBtn, manualStartPin);
  } else {
    manualStartPin = -1;
    resetManualButtonState(g_manualStartBtn, -1);
  }
}

void tickManualButtons() {
  const uint32_t nowMs = millis();
  if (zonesCount == 0) return;
  manualSelectedZone = manualSelectedZone % zonesCount;

  if (consumeManualButtonPress(manualSelectPin, g_manualSelectBtn, nowMs)) {
    manualSelectedZone = (manualSelectedZone + 1) % zonesCount;
    Serial.printf("[BTN] Manual select -> Z%d\n", manualSelectedZone + 1);
    showManualSelection();
  }

  if (consumeManualButtonPress(manualStartPin, g_manualStartBtn, nowMs)) {
    uint8_t z = manualSelectedZone % zonesCount;
    if (zoneActive[z]) {
      turnOffValveManual(z);
    } else {
      turnOnValveManual(z);
    }
  }
}

// ---------- Weather / Forecast ----------
int meteoSoilPercent(float fraction) {
  if (!isfinite(fraction) || fraction < 0.0f || fraction > 1.0f) return -1;
  return (int)lroundf(fraction * 100.0f);
}

// Use automatic model selection independently of the weather model: not all
// weather models provide the 0-1 cm layer. The first hour is the current hour.
void fetchMeteoMoisture(WeatherJob& job) {
  String url = "https://api.open-meteo.com/v1/forecast?latitude=" + String(job.lat, 6) +
    "&longitude=" + String(job.lon, 6) +
    "&hourly=soil_moisture_0_to_1cm&forecast_hours=1&timeformat=unixtime&timezone=GMT";
  int code = 0;
  String payload = httpGetMeteo(url, code, meteoHttpTimeoutMs());
  if (code != 200) return;
  JsonDocument data;
  if (deserializeJson(data, payload) != DeserializationError::Ok) return;
  JsonVariant value = data["hourly"]["soil_moisture_0_to_1cm"][0];
  if (!value.is<float>()) return;
  const float fraction = value.as<float>();
  job.moisturePct = meteoSoilPercent(fraction);
}

String fetchWeather(WeatherJob& job) {
  if (!isValidLatLon(job.lat, job.lon)) return "";
  String model = cleanMeteoModel(job.model);
  job.weatherError = "";
  job.weatherCode = 0;

  auto buildUrl = [&](bool useSelectedModel) -> String {
    String url = meteoBaseUrl(model, useSelectedModel);
    url += "?latitude=" + String(job.lat,6) + "&longitude=" + String(job.lon,6);
    url += "&current=temperature_2m,relative_humidity_2m,apparent_temperature,pressure_msl,surface_pressure,"
           "wind_speed_10m,wind_gusts_10m,wind_direction_10m,precipitation,weather_code";
    if (useSelectedModel && model != "best_match") url += "&models=" + model;
    url += "&temperature_unit=celsius&wind_speed_unit=ms&precipitation_unit=mm&pressure_unit=hPa&timezone=auto";
    return url;
  };

  for (int pass = 0; pass < 2; ++pass) {
    bool useSelectedModel = (pass == 0);
    String url = buildUrl(useSelectedModel);
    int code = 0;
    String payload = httpGetMeteo(url, code, meteoHttpTimeoutMs());
    job.weatherCode = code;

    if (code == 200 && payload.length() && !isMeteoErrorPayload(payload)) {
      if (payload.indexOf("\"current\"") != -1) return payload;
      job.weatherError = "No current in response";
    } else {
      String reason = meteoErrorReason(payload);
      if (reason.length()) job.weatherError = reason;
      else if (code != 200) job.weatherError = "HTTP " + String(code);
      else job.weatherError = "Empty payload";
    }
  }

  // Fallback: derive current from hourly
  String hourlyPayload = fetchWeatherHourlyForCurrent(model, job.lat, job.lon, true);
  if (hourlyPayload.length()) {
    String out;
    if (buildCurrentFromHourlyPayload(hourlyPayload, out)) return out;
  }
  String hourlyPayloadForecast = fetchWeatherHourlyForCurrent(model, job.lat, job.lon, false);
  if (hourlyPayloadForecast.length()) {
    String out;
    if (buildCurrentFromHourlyPayload(hourlyPayloadForecast, out)) return out;
  }
  return "";
}

String fetchWeatherHourlyForCurrent(const String& model, float lat, float lon, bool useSelectedModel) {
  if (!isValidLatLon(lat, lon)) return "";
  String url = meteoBaseUrl(model, useSelectedModel);
  url += "?latitude=" + String(lat,6) + "&longitude=" + String(lon,6);
  url += "&hourly=temperature_2m,relative_humidity_2m,apparent_temperature,pressure_msl,surface_pressure,"
         "wind_speed_10m,wind_gusts_10m,wind_direction_10m,precipitation,weather_code";
  if (useSelectedModel && model != "best_match") url += "&models=" + model;
  url += "&forecast_hours=48&timeformat=unixtime&temperature_unit=celsius&wind_speed_unit=ms"
         "&precipitation_unit=mm&pressure_unit=hPa&timezone=auto";
  int code = 0;
  String payload = httpGetMeteo(url, code, meteoHttpTimeoutMs());
  if (code != 200 || isMeteoErrorPayload(payload)) return "";
  return payload;
}

bool buildCurrentFromHourlyPayload(const String& hourlyPayload, String& outPayload) {
  if (isMeteoErrorPayload(hourlyPayload)) return false;
  JsonDocument js;
  if (deserializeJson(js, hourlyPayload) != DeserializationError::Ok) {
    return false;
  }
  JsonObject hourly = js["hourly"].as<JsonObject>();
  JsonArray timeArr = hourly["time"].as<JsonArray>();
  if (!timeArr.size()) return false;

  time_t now = time(nullptr);
  int bestIdx = 0;
  long bestDiff = LONG_MAX;
  for (int i = 0; i < (int)timeArr.size(); ++i) {
    long t = timeArr[i].as<long>();
    long d = labs(t - (long)now);
    if (d < bestDiff) {
      bestDiff = d;
      bestIdx = i;
    }
  }

  auto pick = [&](const char* key) -> float {
    JsonArray arr = hourly[key].as<JsonArray>();
    if (!arr.size() || bestIdx >= (int)arr.size()) return NAN;
    return arr[bestIdx].as<float>();
  };

  JsonDocument out;
  out["utc_offset_seconds"] = js["utc_offset_seconds"] | 0;
  JsonObject cur = out["current"].to<JsonObject>();
  cur["time"] = timeArr[bestIdx] | 0;
  cur["temperature_2m"]       = pick("temperature_2m");
  cur["relative_humidity_2m"] = pick("relative_humidity_2m");
  cur["apparent_temperature"] = pick("apparent_temperature");
  cur["pressure_msl"]         = pick("pressure_msl");
  cur["surface_pressure"]     = pick("surface_pressure");
  cur["wind_speed_10m"]       = pick("wind_speed_10m");
  cur["wind_gusts_10m"]       = pick("wind_gusts_10m");
  cur["wind_direction_10m"]   = pick("wind_direction_10m");
  cur["precipitation"]        = pick("precipitation");
  float wcode = pick("weather_code");
  cur["weather_code"]         = isfinite(wcode) ? (int)wcode : -1;

  outPayload = "";
  serializeJson(out, outPayload);
  return outPayload.length() > 0;
}

String fetchForecast(WeatherJob& job) {
  const float lat = job.lat, lon = job.lon;
  if (!isValidLatLon(lat, lon)) return "";
  String model = cleanMeteoModel(job.model);
  job.forecastError = "";
  job.forecastCode = 0;

  auto buildUrl = [&](bool useSelectedModel) -> String {
    String url = meteoBaseUrl(model, useSelectedModel);
    url += "?latitude=" + String(lat,6) + "&longitude=" + String(lon,6);
    url += "&hourly=precipitation,precipitation_probability,wind_gusts_10m"
           "&daily=temperature_2m_min,temperature_2m_max,sunrise,sunset,daylight_duration"
           "&forecast_hours=24&past_hours=0&past_days=1&forecast_days=2";
    if (useSelectedModel && model != "best_match") url += "&models=" + model;
    url += "&temperature_unit=celsius&wind_speed_unit=ms&precipitation_unit=mm&pressure_unit=hPa&timezone=auto";
    return url;
  };

  for (int pass = 0; pass < 2; ++pass) {
    bool useSelectedModel = (pass == 0);
    String url = buildUrl(useSelectedModel);
    int code = 0;
    String payload = httpGetMeteo(url, code, meteoHttpTimeoutMs());
    job.forecastCode = code;
    if (code == 200 && payload.length() && !isMeteoErrorPayload(payload)) {
      return payload;
    }
    String reason = meteoErrorReason(payload);
    if (reason.length()) job.forecastError = reason;
    else if (code != 200) job.forecastError = "HTTP " + String(code);
    else job.forecastError = "Empty payload";
  }
  return "";
}

// Network calls run only here. No UI, valve, cache, or configuration writes.
static void weatherWorker(void*) {
  uint8_t token;
  for (;;) {
    if (xQueueReceive(weatherRequests, &token, portMAX_DELAY) != pdTRUE) continue;
    if (weatherJob.report) sendUpdateReport(weatherJob);
    if (weatherJob.moisture) fetchMeteoMoisture(weatherJob);
    if (weatherJob.current) weatherJob.weatherPayload = fetchWeather(weatherJob);
    if (weatherJob.forecast) weatherJob.forecastPayload = fetchForecast(weatherJob);
    xQueueSend(weatherResults, &token, portMAX_DELAY);
  }
}

static bool startWeatherWorker() {
  if (weatherRequests) return true;
  weatherRequests = xQueueCreate(1, sizeof(uint8_t));
  weatherResults = xQueueCreate(1, sizeof(uint8_t));
  if (weatherRequests && weatherResults &&
      xTaskCreate(weatherWorker, "weather", 12288, nullptr, 1, nullptr) == pdPASS) return true;
  if (weatherRequests) vQueueDelete(weatherRequests);
  if (weatherResults) vQueueDelete(weatherResults);
  weatherRequests = weatherResults = nullptr;
  Serial.println("[Weather] worker allocation failed; retry later");
  return false;
}

// ---------- NEW helpers for rain history ----------
// Rolling 24h rain history (ACTUAL ONLY, no forecast).
// Record once per elapsed hour instead of relying on a narrow HH:00 window.
static void loadRainHistoryState() {
  if (!LittleFS.exists(RAIN_HISTORY_STATE_PATH)) return;

  File f = LittleFS.open(RAIN_HISTORY_STATE_PATH, "r");
  if (!f) return;

  String magic = f.readStringUntil('\n');
  magic.trim();
  if (magic != "RAINHIST1") {
    f.close();
    clearRainHistoryState();
    return;
  }

  int idx = f.readStringUntil('\n').toInt();
  time_t hour = (time_t)strtoull(f.readStringUntil('\n').c_str(), nullptr, 10);
  if (idx < 0 || idx >= 24 || hour < 0) {
    f.close();
    clearRainHistoryState();
    return;
  }

  float loaded[24] = {0};
  for (int i = 0; i < 24 && f.available(); ++i) {
    loaded[i] = f.readStringUntil('\n').toFloat();
    if (!isfinite(loaded[i]) || loaded[i] < 0.0f) loaded[i] = 0.0f;
  }
  f.close();

  rainIdx = idx;
  lastRainHistHour = hour;
  for (int i = 0; i < 24; ++i) rainHist[i] = loaded[i];
  lastRainAmount = last24hActualRain();
}

static void saveRainHistoryState() {
  File f = LittleFS.open(RAIN_HISTORY_STATE_PATH, "w");
  if (!f) {
    Serial.println("[RAIN] Unable to persist rain history");
    return;
  }

  f.println("RAINHIST1");
  f.println(rainIdx);
  char hourBuf[24];
  snprintf(hourBuf, sizeof(hourBuf), "%llu", (unsigned long long)lastRainHistHour);
  f.println(hourBuf);
  for (int i = 0; i < 24; ++i) {
    float v = rainHist[i];
    if (!isfinite(v) || v < 0.0f) v = 0.0f;
    f.println(v, 3);
  }
  f.close();
}

static void clearRainHistoryState() {
  for (int i = 0; i < 24; ++i) rainHist[i] = 0.0f;
  rainIdx = 0;
  lastRainHistHour = 0;
  lastRainAmount = 0.0f;
  if (LittleFS.exists(RAIN_HISTORY_STATE_PATH)) {
    LittleFS.remove(RAIN_HISTORY_STATE_PATH);
  }
}

static void tickActualRainHistory() {
  time_t now = time(nullptr);
  if (now <= 0) return;

  const time_t thisHour = now - (now % 3600);
  float v = rain1hNow;

  // Sanity: NaN / negative => 0
  if (!isfinite(v) || v < 0.0f) {
    v = 0.0f;
  }

  // Seed the current hour immediately so reboots or loop jitter do not
  // require hitting a tiny HH:00 window before history starts moving again.
  if (lastRainHistHour == 0) {
    rainIdx = (rainIdx + 1) % 24;
    rainHist[rainIdx] = v;
    lastRainHistHour = thisHour;
    saveRainHistoryState();
    return;
  }

  if (thisHour <= lastRainHistHour) {
    if (fabsf(rainHist[rainIdx] - v) >= 0.01f) {
      rainHist[rainIdx] = v;
      saveRainHistoryState();
    }
    return;
  }

  int hoursElapsed = (int)((thisHour - lastRainHistHour) / 3600);
  if (hoursElapsed > 24) hoursElapsed = 24;

  // Advance one slot per elapsed hour to preserve a true rolling 24h window.
  // If several hours were skipped, fill the gap with zeros and store the
  // latest observed rain value in the newest hour slot.
  for (int h = 1; h <= hoursElapsed; ++h) {
    rainIdx = (rainIdx + 1) % 24;
    rainHist[rainIdx] = (h == hoursElapsed) ? v : 0.0f;
  }

  lastRainHistHour = thisHour;
  saveRainHistoryState();
}

// Sum rolling 24h actual rainfall from the ring buffer
static float last24hActualRain() {
  float total = 0.0f;
  for (int i = 0; i < 24; ++i) {
    float v = rainHist[i];
    if (!isfinite(v) || v < 0.0f) {
      v = 0.0f;
    }
    total += v;
  }
  return total;
}

bool refreshCurrentWeatherSnapshotFromCache() {
  const float oldPressure = curPressureHpa;
  curTempC = NAN;
  curFeelsC = NAN;
  curPressureHpa = NAN;
  curPressureTrend = 0;
  curWindMs = NAN;
  curGustMs = NAN;
  curWindDirDeg = NAN;
  curHumidityPct = -1;
  curWeatherCode = -1;
  curUtcOffsetSec = 0;
  curWeatherValid = false;
  rain1hNow = 0.0f;
  rain3hNow = 0.0f;

  if (!cachedWeatherData.length()) return false;

  JsonDocument js;
  if (deserializeJson(js, cachedWeatherData) != DeserializationError::Ok) {
    return false;
  }

  JsonObject cur = js["current"].as<JsonObject>();
  curTempC = cur["temperature_2m"] | NAN;
  curFeelsC = cur["apparent_temperature"] | NAN;
  curHumidityPct = cur["relative_humidity_2m"] | -1;
  float pmsl = cur["pressure_msl"] | NAN;
  float psfc = cur["surface_pressure"] | NAN;
  curPressureHpa = isfinite(pmsl) ? pmsl : psfc;
  if (isfinite(curPressureHpa) && isfinite(oldPressure)) {
    const float delta = curPressureHpa - oldPressure;
    curPressureTrend = (delta > 0.2f) ? 1 : ((delta < -0.2f) ? -1 : 0);
    prevPressureHpa = oldPressure;
  } else {
    curPressureTrend = 0;
    prevPressureHpa = NAN;
  }
  curWindMs = cur["wind_speed_10m"] | NAN;
  curGustMs = cur["wind_gusts_10m"] | NAN;
  curWindDirDeg = cur["wind_direction_10m"] | NAN;
  curWeatherCode = cur["weather_code"] | -1;
  curUtcOffsetSec = js["utc_offset_seconds"] | 0;

  float r1 = cur["precipitation"] | 0.0f;
  if (!isfinite(r1) || r1 < 0.0f) r1 = 0.0f;
  rain1hNow = r1;
  rain3hNow = 0.0f;

  curWeatherValid = true;
  return true;
}


void updateCachedWeather() {
  // NEW: never start fetches while handling HTTP requests
  if (g_inHttp) return;
  // On erased flash, do not make HTTPS weather requests before the user has
  // saved setup once. This keeps first WiFi provisioning focused on bringing
  // up the local UI and avoids early heap-heavy TLS work after WiFiManager.
  if (!g_configLoadedFromFs) return;

  if (weatherBusy && weatherJob.report) return;

  unsigned long nowms = millis();
  bool weatherChanged = false;
  bool completed = false;
  bool resultReceived = false;
  uint8_t token = 1;
  if (weatherBusy && xQueueReceive(weatherResults, &token, 0) == pdTRUE) {
    weatherBusy = false;
    resultReceived = true;
    completed = weatherJob.generation == weatherGeneration;
    if (completed && weatherJob.moisture && moistureProbeEnabled && moistureUseMeteo) {
      meteoMoisturePct = weatherJob.moisturePct;
      if (meteoMoisturePct >= 0) meteoMoistureFetchedMs = nowms;
    }
    if (completed && weatherJob.current) {
      const bool success = weatherJob.weatherPayload.length() > 0;
      currentRetry.finish(success, nowms);
      lastWeatherHttpCode = weatherJob.weatherCode;
      lastWeatherError = success ? "" : weatherJob.weatherError;
      if (success) {
        weatherChanged = weatherJob.weatherPayload != cachedWeatherData;
        cachedWeatherData = weatherJob.weatherPayload;
        lastWeatherUpdate = nowms;
      }
    }
    if (completed && weatherJob.forecast) {
      const bool success = weatherJob.forecastPayload.length() > 0;
      forecastRetry.finish(success, nowms);
      lastForecastHttpCode = weatherJob.forecastCode;
      lastForecastError = success ? "" : weatherJob.forecastError;
    }
  }

  // Decode once when weather payload changes (or first run).
  static bool snapshotReady = false;
  if (!snapshotReady || weatherChanged || !curWeatherValid) {
    refreshCurrentWeatherSnapshotFromCache();
    snapshotReady = true;
  }
  applyLocalClimateOverride();

  // ---- Forecast fetch / parse ----
  if (completed && weatherJob.forecast) {
    String& freshFc = weatherJob.forecastPayload;
    if (freshFc.length() > 0) {
      forecastAvailable = true;
      lastForecastUpdate = nowms;

      rainNext12h_mm = 0; 
      rainNext24h_mm = 0; 
      popNext12h_pct = 0; 
      nextRainIn_h   = -1;
      maxGust24h_ms  = 0; 
      todaySunrise   = 0;   
      todaySunset    = 0;
      daylightSeconds = NAN;
      daylightChangeSeconds = NAN;
      daylightDate[0] = '\0';

      JsonDocument fc;
      if (deserializeJson(fc, freshFc) == DeserializationError::Ok) {
        JsonObject daily = fc["daily"].as<JsonObject>();
        JsonArray sunr = daily["sunrise"].as<JsonArray>();
        JsonArray suns = daily["sunset"].as<JsonArray>();
        JsonArray tmin = daily["temperature_2m_min"].as<JsonArray>();
        JsonArray tmax = daily["temperature_2m_max"].as<JsonArray>();

        const int day = forecastDayIndex(daily["time"].as<JsonArray>(), fc["hourly"]["time"][0] | "");
        if (day >= 0) {
          if (sunr.size() > (size_t)day) todaySunrise = parseLocalIsoTime(sunr[day] | "");
          if (suns.size() > (size_t)day) todaySunset = parseLocalIsoTime(suns[day] | "");
          if (tmin.size() > (size_t)day) todayMin_C = tmin[day] | todayMin_C;
          if (tmax.size() > (size_t)day) todayMax_C = tmax[day] | todayMax_C;
          JsonArray lengths = daily["daylight_duration"].as<JsonArray>();
          const float current = lengths[day] | NAN;
          const float previous = day > 0 ? (lengths[day - 1] | NAN) : NAN;
          if (isfinite(current) && current >= 0 && current <= 86400) {
            daylightSeconds = current;
            if (isfinite(previous) && previous >= 0 && previous <= 86400) daylightChangeSeconds = current - previous;
            snprintf(daylightDate, sizeof(daylightDate), "%.10s", daily["time"][day].as<const char*>());
            daylightUtcOffsetSec = fc["utc_offset_seconds"] | 0;
          }
        }

        JsonObject hourly = fc["hourly"].as<JsonObject>();
        JsonArray prec = hourly["precipitation"].as<JsonArray>();
        JsonArray pop  = hourly["precipitation_probability"].as<JsonArray>();
        JsonArray gust = hourly["wind_gusts_10m"].as<JsonArray>();

        int hrs = max((int)prec.size(), max((int)pop.size(), (int)gust.size()));
        int L24 = min(24, hrs);
        int L12 = min(12, L24);
        for (int i = 0; i < L24; i++) {
          float r = (prec.size() > i) ? prec[i].as<float>() : 0.0f;
          if (!isfinite(r) || r < 0.0f) r = 0.0f;
          if (i < L12) {
            rainNext12h_mm += r;
            int p = (pop.size() > i) ? pop[i].as<int>() : 0;
            if (p > popNext12h_pct) popNext12h_pct = p;
          }
          rainNext24h_mm += r;
          if (nextRainIn_h < 0) {
            int p = (pop.size() > i) ? pop[i].as<int>() : 0;
            if (r > 0.1f || p >= 50) nextRainIn_h = i;
          }
          float g = (gust.size() > i) ? gust[i].as<float>() : 0.0f;
          if (g > maxGust24h_ms) maxGust24h_ms = g;
        }
      }
      if (isnan(rainNext12h_mm) || rainNext12h_mm < 0) rainNext12h_mm = 0.0f;
      if (isnan(rainNext24h_mm) || rainNext24h_mm < 0) rainNext24h_mm = 0.0f;
      if (isnan(maxGust24h_ms)  || maxGust24h_ms  < 0) maxGust24h_ms  = 0.0f;
    }
  }

  // Only loop() owns the job after consuming the result token. Free payload
  // capacity even for stale results; assigning "" would retain the allocation.
  if (resultReceived) releaseWeatherJobPayloads();

  // Apply results before transferring the job back to the network task.
  if (!weatherBusy && WiFi.status() == WL_CONNECTED && isValidLatLon(meteoLat, meteoLon)) {
    const bool needCur = (cachedWeatherData == "" || nowms - lastWeatherUpdate >= weatherUpdateInterval) && currentRetry.ready(nowms);
    const bool needFc = (!forecastAvailable || nowms - lastForecastUpdate >= forecastUpdateInterval) && forecastRetry.ready(nowms);
    const bool needMoisture = moistureProbeEnabled && moistureUseMeteo &&
      (!meteoMoistureAttempted || nowms - meteoMoistureAttemptMs >= 15UL * 60UL * 1000UL);
    if (needCur || needFc || needMoisture) {
      if (startWeatherWorker()) {
        weatherJob = WeatherJob{};
        weatherJob.lat = meteoLat;
        weatherJob.lon = meteoLon;
        weatherJob.model = meteoModel;
        weatherJob.generation = weatherGeneration;
        weatherJob.current = needCur;
        weatherJob.forecast = needFc;
        weatherJob.moisture = needMoisture;
        weatherBusy = xQueueSend(weatherRequests, &token, 0) == pdTRUE;
        if (weatherBusy && needMoisture) {
          meteoMoistureAttempted = true;
          meteoMoistureAttemptMs = nowms;
        }
      }
      if (!weatherBusy) {
        if (needCur) currentRetry.finish(false, nowms);
        if (needFc) forecastRetry.finish(false, nowms);
      }
    }
  }

  // Fallback min/max from current weather snapshot
  if (isfinite(curTempC)) {
    if (!isfinite(todayMin_C) || curTempC < todayMin_C) todayMin_C = curTempC;
    if (!isfinite(todayMax_C) || curTempC > todayMax_C) todayMax_C = curTempC;
  }

  // Roll hourly history
  tickActualRainHistory();
}

// NEW: called only from loop()
void tickWeather(){
  static uint32_t lastTick = 0;
  uint32_t nowMs = millis();
  const uint32_t WEATHER_TICK_MS = 10000UL; // every 10s is plenty

  const bool resultReady = weatherBusy && uxQueueMessagesWaiting(weatherResults) > 0;
  if (!resultReady && nowMs - lastTick < WEATHER_TICK_MS) {
    return;
  }
  lastTick = nowMs;

  updateCachedWeather();
}

// ---------- Rain/Wind logic with cooldown & threshold ----------
bool checkWindRain() {
  // Throttle to at most once per second
  static uint32_t lastCheckMs = 0;
  static bool     lastResult  = false;
  // Track only the kind of "rain" that is allowed to start cooldown
  static bool     prevCoolRain = false;

  uint32_t nowMs = millis();
  if (nowMs - lastCheckMs < 1000UL) {
    // Reuse last computed state (rainActive/windActive already set)
    return lastResult;
  }
  lastCheckMs = nowMs;

  bool newWeatherRainActual = false;   // raw "is it raining now" from Open-Meteo
  bool newSensorRainActual  = false;   // raw sensor state
  bool newWindActual        = false;   // raw wind above threshold

  // --- 1) Use decoded current-weather snapshot (no JSON parse in fast loop) ---
  if (curWeatherValid) {
    float rainNow = rain1hNow;
    if (!isfinite(rainNow) || rainNow < 0.0f) rainNow = 0.0f;
    const float MAX_RAIN1H_FOR_LOGIC = 20.0f;  // mm
    if (rainNow > MAX_RAIN1H_FOR_LOGIC) rainNow = MAX_RAIN1H_FOR_LOGIC;

    if (rainNow > 0.0f) {
      newWeatherRainActual = true;
    } else if (curWeatherCode >= 0 && meteoCodeIsWet(curWeatherCode)) {
      newWeatherRainActual = true;
    }

    if (windSpeedThreshold > 0.0f && isfinite(curWindMs)) {
      newWindActual = (curWindMs >= windSpeedThreshold);
    }
  }

  // --- 2) Physical rain sensor (raw state) ---
  newSensorRainActual = physicalRainNowRaw();

  // --- 3) Accumulated rainfall (24h ACTUAL ONLY) ---
  float actual24 = last24hActualRain();
  bool aboveThreshold = false;
  if (rainThreshold24h_mm > 0) {
    if (actual24 >= rainThreshold24h_mm) {
      aboveThreshold = true;
    }
  }

  // --- 4) Apply feature gates and build "effective" flags ---
  bool effectiveInstantRain =
      rainDelayEnabled &&
      rainDelayFromForecastEnabled &&
      newWeatherRainActual;

  // 24h threshold rain: only when actual 24h rainfall >= user threshold.
  bool effectiveThresholdRain =
      rainDelayEnabled &&
      rainDelayFromForecastEnabled &&
      (rainThreshold24h_mm > 0) &&
      aboveThreshold;

  // Physical sensor rain: used for both blocking + cooldown.
  bool effectiveSensorRain =
      rainDelayEnabled &&
      rainSensorEnabled &&
      newSensorRainActual;

  // Public flags / state
  rainByWeatherActive = effectiveInstantRain || effectiveThresholdRain;
  rainBySensorActive  = effectiveSensorRain;
  rainActive          = (rainByWeatherActive || rainBySensorActive);

  windActive = (windDelayEnabled && newWindActual);

  // --- 5) Cooldown logic (ONLY threshold/sensor-based rain) ---
  // Define which rain sources are allowed to start cooldown when they clear:
  //  - 24h threshold actual rainfall
  //  - Physical rain sensor
  bool coolRainNow = (effectiveThresholdRain || effectiveSensorRain);

  time_t now = time(nullptr);

  // (a) If we *previously* had threshold/sensor rain, and now it's clear,
  //     start cooldown window.
  if (prevCoolRain && !coolRainNow) {
    if (rainDelayEnabled && rainCooldownHours > 0) {
      rainCooldownUntilEpoch =
          (uint32_t)now + (uint32_t)rainCooldownHours * 3600UL;
    } else {
      rainCooldownUntilEpoch = 0;
    }
  }

  // (b) While threshold/sensor rain is active, there is no cooldown.
  if (coolRainNow) {
    rainCooldownUntilEpoch = 0;
  }

  // (c) When cooldown expires, clear it.
  if (!coolRainNow &&
      rainCooldownUntilEpoch > 0 &&
      (uint32_t)now >= rainCooldownUntilEpoch) {
    rainCooldownUntilEpoch = 0;
  }

  // Track last 24h amount for UI (RainScreen "Last: x.xx mm")
  lastRainAmount = actual24;

  // Remember for next edge detection
  prevCoolRain = coolRainNow;

  // Final combined state that the rest of the code cares about
  lastResult = (rainActive || windActive);
  return lastResult;
}

// ---------- Event log ----------
static bool isRunLogEvent(const char* eventType) {
  return eventType && (strcmp(eventType, "START") == 0 || strcmp(eventType, "STOPPED") == 0);
}

void logEvent(int zone, const char* eventType, const char* source, bool rainDelayed) {
  if (!isRunLogEvent(eventType)) return;

  if (zone < 0 || zone >= MAX_ZONES) return;
  const bool start = strcmp(eventType, "START") == 0;
  const bool manual = zoneStartedManual[zone];
  const uint32_t startId = runStartId[zone];
  runStartId[zone] = 0;
  // Capture actual valve time before flash I/O, independent of schedule or clock changes.
  const unsigned long seconds = (millis() - zoneStartMs[zone]) / 1000UL;
  if (!start) (manual ? totalManualRuntimeSec : totalScheduledRuntimeSec) += seconds;

  // Event logging uses cached weather; never starts a network request.
  float temp = curTempC;
  float wind = curWindMs;
  int hum = (curHumidityPct >= 0) ? curHumidityPct : 0;
  String cond = (curWeatherCode >= 0) ? meteoCodeToMain(curWeatherCode) : "?";
  String cname = meteoLocationLabel();

  File f = LittleFS.open("/events.csv","a");
  if (!f) return;

  time_t now = time(nullptr);
  struct tm* t = localtime(&now);
  char ts[32];
  sprintf(ts,"%04d-%02d-%02d %02d:%02d:%02d", t->tm_year+1900,t->tm_mon+1,t->tm_mday,t->tm_hour,t->tm_min,t->tm_sec);

  String line; line.reserve(280);
  String name = zoneNames[zone];
  name.replace(',', ' ');
  line += ts; line += ","; line += name; line += ",";
  line += eventType; line += ","; line += source; line += ",";
  line += (rainDelayed?"Active":"Off"); line += ",";
  line += String(temp,1); line += ","; line += String(hum); line += ",";
  line += String(wind,1); line += ","; line += cond; line += ","; line += cname;
  if (smartWateringEnabled) {
    const int smartPct = (int)lroundf(smartWateringFactor() * 100.0f);
    line += F("; Factor ");
    line += String(smartPct);
    line += F("%");
    line += F("; Moisture ");
    if (!moistureProbeEnabled) {
      line += F("Disabled");
    } else {
      const int moisturePct = moisturePercent();
      if (moisturePct < 0) line += F("No valid reading");
      else {
        line += String(moisturePct);
        line += F("% wet");
      }
    }
  }
  if (!start) {
    line += F("; Run="); line += String(startId); line += ':';
    line += String(seconds); line += manual ? ":1" : ":0";
  }
  line += "\n";
  const uint32_t id = f.size() + 1;
  if (f.print(line) == line.length() && start) runStartId[zone] = id;
  f.close();
}

// ---------- OLED UI ----------
void toggleBacklight(){
  if (!displayEnabled) return;
  if (displayEnabled && !displayUseTft) {
    static bool inverted=false;
    inverted=!inverted;
    display.invertDisplay(inverted);
    return;
  }
  static bool on = true;
  on = !on;
  tftBacklight(on);
}

void updateLCDForZone(int zone) {
  if (!displayEnabled) return;
  static unsigned long lastUpdate = 0; unsigned long now = millis();
  const unsigned long minUiInterval = displayUseTft ? 180UL : 1000UL;
  if (!g_forceRunReset && (now - lastUpdate < minUiInterval)) return;
  lastUpdate = now;

  unsigned long elapsed = (now - zoneStartMs[zone]) / 1000;
  unsigned long total = zoneRunTotalSec[zone];
  if (total == 0) total = durationForSlot(zone, 1);
  unsigned long rem = (elapsed < total ? total - elapsed : 0);
  int pct = (total > 0) ? (int)((elapsed * 100UL) / total) : 0;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;

  char remBuf[12];
  char totalBuf[12];
  char elapsedBuf[12];
  unsigned long rm = rem / 60;
  unsigned long rs = rem % 60;
  unsigned long em = elapsed / 60;
  unsigned long es = elapsed % 60;
  unsigned long tm = total / 60;
  unsigned long ts = total % 60;
  snprintf(remBuf, sizeof(remBuf), "%02lu:%02lu", rm, rs);
  snprintf(elapsedBuf, sizeof(elapsedBuf), "%02lu:%02lu", em, es);
  snprintf(totalBuf, sizeof(totalBuf), "%02lu:%02lu", tm, ts);

  const char* src = "None";
  bool mainsOn = false, tankOn = false;
  chooseWaterSource(src, mainsOn, tankOn);
  int activeCount = 0;
  for (int i = 0; i < (int)zonesCount; ++i) if (zoneActive[i]) activeCount++;
  int tankPct = constrain(tankPercent(), 0, 100);

  static bool runInit = false;
  static bool lastModeTft = false;
  static int lastRunZone = -1;
  static int lastRunW = -1;
  static int lastRunH = -1;
  static unsigned long lastRunTotal = 0;
  static int lastRunTank = -1;
  static int lastRunActiveCount = -1;
  static char lastRunSource[12] = "";
  static char lastRunRemBuf[12] = "";
  static char lastRunElapsedBuf[12] = "";
  static char lastRunTotalBuf[12] = "";
  static int lastRunPct = -1;
  static int lastRunBarFill = -1;
  const int dispW = displayUseTft ? tft.width() : SCREEN_WIDTH;
  const int dispH = displayUseTft ? tft.height() : SCREEN_HEIGHT;
  const bool layoutChanged = g_forceRunReset || !runInit || lastModeTft != displayUseTft ||
                             lastRunZone != zone || lastRunW != dispW || lastRunH != dispH ||
                             lastRunTotal != total;
  const bool metaChanged = layoutChanged || lastRunTank != tankPct ||
                           lastRunActiveCount != activeCount || strcmp(lastRunSource, src) != 0;

  if (!displayUseTft) {
    if (layoutChanged) {
      display.clearDisplay();
      display.setTextColor(SSD1306_WHITE);
      display.fillRect(0, 0, SCREEN_WIDTH, 11, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
      display.setTextSize(1);
      display.setCursor(2, 2);
      display.print("RUNNING");
      display.setCursor(88, 2);
      display.print("Z");
      display.print(zone + 1);

      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(1);
      String zoneLabel = zoneNames[zone];
      if (zoneLabel.length() > 18) zoneLabel = zoneLabel.substring(0, 18);
      display.setCursor(0, 36);
      display.print(zoneLabel);

      int barX = 0;
      int barY = 47;
      int barW = SCREEN_WIDTH;
      int barH = 8;
      display.drawRect(barX, barY, barW, barH, SSD1306_WHITE);
    }

    display.fillRect(0, 14, SCREEN_WIDTH, 18, SSD1306_BLACK);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    int timerX = 18;
    display.setCursor(timerX, 16);
    display.print(remBuf);

    int barX = 0;
    int barY = 47;
    int barW = SCREEN_WIDTH;
    int barH = 8;
    display.fillRect(barX + 1, barY + 1, barW - 2, barH - 2, SSD1306_BLACK);
    int fillW = ((barW - 2) * pct) / 100;
    if (fillW > 0) display.fillRect(barX + 1, barY + 1, fillW, barH - 2, SSD1306_WHITE);

    display.fillRect(0, 56, SCREEN_WIDTH, 8, SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(0, 57);
    display.print(elapsedBuf);
    display.print("/");
    display.print(totalBuf);
    display.setCursor(78, 57);
    display.print(src);
    display.display();
    runInit = true;
    lastModeTft = false;
    lastRunZone = zone;
    lastRunW = dispW;
    lastRunH = dispH;
    lastRunTotal = total;
    lastRunTank = tankPct;
    lastRunActiveCount = activeCount;
    strncpy(lastRunSource, src, sizeof(lastRunSource));
    lastRunSource[sizeof(lastRunSource) - 1] = '\0';
    g_forceRunReset = false;
    return;
  }

  const int W = tft.width();
  const int H = tft.height();

  const int pad = 10;
  const int headerH = 32;

  int16_t bx, by;
  uint16_t bw, bh;
  int cardX = pad;
  int cardY = headerH + 8;
  int cardW = W - pad * 2;
  int cardH = H - cardY - 10;

  tft.setTextSize((W >= 300 && H >= 220) ? 5 : 4);
  tft.setTextColor(C_ACCENT);
  int16_t remX1, remY1;
  uint16_t remW, remH;
  tft.getTextBounds(remBuf, 0, 0, &remX1, &remY1, &remW, &remH);
  int timerY = cardY + 42;
  int timerX = cardX + (cardW - (int)remW) / 2;

  int barX = cardX + 12;
  int barY = timerY + (int)remH + 12;
  int barW = cardW - 24;
  int barH = 16;

  if (layoutChanged) {
    tftRefreshAndFillScreen(C_BG);
    lastRunRemBuf[0] = '\0';
    lastRunElapsedBuf[0] = '\0';
    lastRunTotalBuf[0] = '\0';
    lastRunPct = -1;
    lastRunBarFill = -1;

    tft.fillRect(0, 0, W, headerH, C_PANEL_2);
    tft.fillRect(0, 0, 4, headerH, C_ACCENT);
    tft.drawFastHLine(0, headerH, W, C_EDGE);
    tft.drawFastHLine(4, 1, max(0, W - 4), C_HILITE);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED, C_PANEL_2);
    tft.setCursor(pad + 2, 6);
    tft.print("IRRIGATION");
    tft.setTextColor(C_GOOD);
    tft.setCursor(pad + 2, 18);
    tft.print("RUNNING");

    char zonePill[10];
    snprintf(zonePill, sizeof(zonePill), "ZONE %d", zone + 1);
    tft.getTextBounds(zonePill, 0, 0, &bx, &by, &bw, &bh);
    int pillW = (int)bw + 14;
    int pillX = W - pillW - pad;
    tft.fillRoundRect(pillX, 8, pillW, 18, 5, C_GOOD);
    tft.drawRoundRect(pillX, 8, pillW, 18, 5, C_EDGE);
    tft.setTextColor(ST77XX_BLACK, C_GOOD);
    tft.setCursor(pillX + 7, 13);
    tft.print(zonePill);

    drawCard(cardX, cardY, cardW, cardH, C_PANEL, C_EDGE);

    String zoneLabel = zoneNames[zone];
    uint8_t nameSize = 2;
    int16_t x1, y1;
    uint16_t w, h;
    tft.setTextSize(nameSize);
    tft.getTextBounds(zoneLabel.c_str(), 0, 0, &x1, &y1, &w, &h);
    if ((int)w > cardW - 24) {
      nameSize = 1;
      tft.setTextSize(nameSize);
      tft.getTextBounds(zoneLabel.c_str(), 0, 0, &x1, &y1, &w, &h);
    }
    tft.fillRect(cardX + 8, cardY + 8, cardW - 16, 24, C_PANEL);
    tft.setTextColor(C_TEXT);
    int nameX = cardX + (cardW - (int)w) / 2;
    if (nameX < cardX + 8) nameX = cardX + 8;
    tft.setCursor(nameX, cardY + 12);
    tft.print(zoneLabel);

    tft.drawRoundRect(barX, barY, barW, barH, 5, C_EDGE);
  }

  int fillW = ((barW - 4) * pct) / 100;

  char pctBuf[8];
  snprintf(pctBuf, sizeof(pctBuf), "%d%%", pct);

  if (layoutChanged || strcmp(remBuf, lastRunRemBuf) != 0) {
    tft.fillRect(cardX + 8, timerY - 2, cardW - 16, (int)remH + 6, C_PANEL);
    tft.setTextSize((W >= 300 && H >= 220) ? 5 : 4);
    tft.setTextColor(C_ACCENT);
    tft.getTextBounds(remBuf, 0, 0, &remX1, &remY1, &remW, &remH);
    timerX = cardX + (cardW - (int)remW) / 2;
    tft.setCursor(timerX, timerY);
    tft.print(remBuf);
  }

  if (layoutChanged || lastRunBarFill < 0) {
    tft.fillRect(barX + 2, barY + 2, barW - 4, barH - 4, C_PANEL);
    if (fillW > 0) tft.fillRoundRect(barX + 2, barY + 2, fillW, barH - 4, 4, C_GOOD);
  } else if (fillW > lastRunBarFill) {
    tft.fillRect(barX + 2 + lastRunBarFill, barY + 2, fillW - lastRunBarFill, barH - 4, C_GOOD);
  } else if (fillW < lastRunBarFill) {
    tft.fillRect(barX + 2 + fillW, barY + 2, lastRunBarFill - fillW, barH - 4, C_PANEL);
  }

  if (layoutChanged || strcmp(elapsedBuf, lastRunElapsedBuf) != 0 ||
      strcmp(totalBuf, lastRunTotalBuf) != 0 || pct != lastRunPct) {
    tft.fillRect(barX, barY + barH + 4, barW, 12, C_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED);
    tft.setCursor(barX, barY + barH + 6);
    tft.print(elapsedBuf);
    tft.print(" / ");
    tft.print(totalBuf);
    tft.getTextBounds(pctBuf, 0, 0, &bx, &by, &bw, &bh);
    tft.setCursor(barX + barW - (int)bw, barY + barH + 6);
    tft.setTextColor(C_TEXT);
    tft.print(pctBuf);
  }

  int metaY = barY + barH + 24;
  int metaH = cardY + cardH - metaY - 10;
  if (metaChanged && metaH >= 30) {
    int boxGap = 6;
    int boxW = (cardW - 24 - boxGap * 2) / 3;
    int boxH = min(42, metaH);
    int boxX = cardX + 12;
    auto drawMini = [&](int x, const char* label, const char* value, uint16_t valueColor) {
      drawMetricBox(x, metaY, boxW, boxH);
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED, C_PANEL_2);
      tft.setCursor(x + 5, metaY + 5);
      tft.print(label);
      tft.setTextColor(valueColor, C_PANEL_2);
      tft.setCursor(x + 5, metaY + 20);
      tft.print(value);
    };

    char tankBuf[12];
    snprintf(tankBuf, sizeof(tankBuf), "%d%%", tankPct);
    char activeBuf[12];
    snprintf(activeBuf, sizeof(activeBuf), "%d/%d", activeCount, (int)zonesCount);
    drawMini(boxX, "SOURCE", src, C_TEXT);
    drawMini(boxX + boxW + boxGap, "TANK", tankBuf, tankPct <= (int)tankLowThresholdPct ? C_BAD : C_GOOD);
    drawMini(boxX + (boxW + boxGap) * 2, "ACTIVE", activeBuf, C_GOOD);
  }

  tft.setTextWrap(false);
  runInit = true;
  lastModeTft = true;
  lastRunZone = zone;
  lastRunW = dispW;
  lastRunH = dispH;
  lastRunTotal = total;
  lastRunTank = tankPct;
  lastRunActiveCount = activeCount;
  strncpy(lastRunSource, src, sizeof(lastRunSource));
  lastRunSource[sizeof(lastRunSource) - 1] = '\0';
  strncpy(lastRunRemBuf, remBuf, sizeof(lastRunRemBuf));
  lastRunRemBuf[sizeof(lastRunRemBuf) - 1] = '\0';
  strncpy(lastRunElapsedBuf, elapsedBuf, sizeof(lastRunElapsedBuf));
  lastRunElapsedBuf[sizeof(lastRunElapsedBuf) - 1] = '\0';
  strncpy(lastRunTotalBuf, totalBuf, sizeof(lastRunTotalBuf));
  lastRunTotalBuf[sizeof(lastRunTotalBuf) - 1] = '\0';
  lastRunPct = pct;
  lastRunBarFill = fillW;
  g_forceRunReset = false;
}

void RainScreen(){
  if (!displayEnabled) return;
  if (displayEnabled && !displayUseTft) {
    display.clearDisplay();
    display.setTextSize(2); display.setCursor(0,0); display.print(isPausedNow()? "System Pause" : "Rain/Wind");
    display.setTextSize(1);
    display.setCursor(0,20); display.printf("Last: %.2f mm", lastRainAmount);
    display.setCursor(0,32); display.print("Cause: "); display.print(rainDelayCauseText());
    int delayed=0; for (int i=0;i<(int)zonesCount;i++) if (pendingStart[i]) delayed++;
    display.setCursor(0,46); display.printf("Queued: %d", delayed);
    display.display();
    return;
  }

  const int W = tft.width();
  const int H = tft.height();
  const int pad = 8;
  const int topY = 38;
  const int rainH = 42;
  const int rainY = topY;
  const int statusY = rainY + rainH + 6;
  int causeH = H - statusY - 8;
  if (causeH < 96) causeH = 96;

  static bool init = false;
  static int lastW = -1;
  static int lastH = -1;
  static int lastStatusId = -1;
  static char lastR1[12] = "";
  static char lastR24[12] = "";
  static char lastWind[16] = "";
  static char lastCause[40] = "";
  static char lastCooldown[24] = "";
  static char lastPauseMaster[32] = "";
  static int lastQueued = -1;
  static int lastRunning = -1;
  static int lastRssi = 9999;
  static bool lastMqtt = false;

  if (g_forceRainReset) {
    init = false;
    g_forceRainReset = false;
  }

  const bool paused = isPausedNow();
  const bool masterOff = !systemMasterEnabled;
  const bool cooldownActive = isCooldownActiveNow();
  const bool delay = (rainActive || windActive || cooldownActive);
  const int statusId = masterOff ? 3 : (paused ? 2 : (delay ? 1 : 0));

  bool layoutChanged = (!init || lastW != W || lastH != H);
  if (layoutChanged) {
    tftRefreshAndFillScreen(C_BG);
    lastW = W;
    lastH = H;
    init = true;
  }

  if (layoutChanged || statusId != lastStatusId) {
    const char* pill = "READY";
    uint16_t pillColor = C_GOOD;
    if (masterOff) { pill = "MASTER OFF"; pillColor = C_BAD; }
    else if (paused) { pill = "PAUSED"; pillColor = C_WARN; }
    else if (delay) { pill = "DELAY"; pillColor = C_WARN; }
    drawTopBar("RAIN / WIND", pill, pillColor);
    lastStatusId = statusId;
  }

  int y = topY;
  if (layoutChanged) {
    drawCard(pad, y, W - 2*pad, rainH, C_PANEL, C_EDGE);
    const int colW = (W - 2 * pad) / 3;
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED);
    tft.setCursor(pad + 4, y + 4); tft.print("1h");
    tft.setCursor(pad + colW + 4, y + 4); tft.print("24h");
    tft.setCursor(pad + 2 * colW + 4, y + 4); tft.print("Wind");

    y += rainH + 6;
    drawCard(pad, y, W - 2*pad, causeH, C_PANEL, C_EDGE);
    tft.setTextSize(2);
    tft.setTextColor(C_MUTED);
    tft.setCursor(pad + 6, y + 4);
    tft.print("Status");
  }

  const int colW = (W - 2 * pad) / 3;
  const int text2H = 18;
  const int text1H = 10;

  float windNow = curWindMs;

  char r1buf[12];
  char r24buf[12];
  char windbuf[16];

  if (isfinite(rain1hNow)) snprintf(r1buf, sizeof(r1buf), "%.1fmm", rain1hNow);
  else strncpy(r1buf, "--", sizeof(r1buf));

  if (isfinite(lastRainAmount)) snprintf(r24buf, sizeof(r24buf), "%.1fmm", lastRainAmount);
  else strncpy(r24buf, "--", sizeof(r24buf));

  if (isfinite(windNow)) snprintf(windbuf, sizeof(windbuf), "%.1f/%.1f", windNow, windSpeedThreshold);
  else snprintf(windbuf, sizeof(windbuf), "--/%.1f", windSpeedThreshold);

  r1buf[sizeof(r1buf) - 1] = '\0';
  r24buf[sizeof(r24buf) - 1] = '\0';
  windbuf[sizeof(windbuf) - 1] = '\0';

  auto updateColValue = [&](int idx, const char* val, char* last, size_t lastLen) {
    if (!layoutChanged && strcmp(val, last) == 0) return;
    int x = pad + idx * colW + 4;
    int yv = rainY + 18;
    int w = colW - 8;
    tft.fillRect(x, yv, w, text2H, C_PANEL);
    tft.setTextSize(2);
    tft.setTextColor(C_TEXT);
    tft.setCursor(x, yv);
    tft.print(val);
    strncpy(last, val, lastLen);
    last[lastLen - 1] = '\0';
  };

  updateColValue(0, r1buf, lastR1, sizeof(lastR1));
  updateColValue(1, r24buf, lastR24, sizeof(lastR24));
  updateColValue(2, windbuf, lastWind, sizeof(lastWind));

  String causeS = rainDelayCauseText();
  const time_t now = time(nullptr);
  char causeBuf[40];
  if (causeS.length()) {
    strncpy(causeBuf, causeS.c_str(), sizeof(causeBuf));
  } else {
    strncpy(causeBuf, "--", sizeof(causeBuf));
  }
  causeBuf[sizeof(causeBuf) - 1] = '\0';

  if (layoutChanged || strcmp(causeBuf, lastCause) != 0) {
    int x = pad + 6;
    int yv = statusY + 20;
    int w = W - 2 * pad - 12;
    tft.fillRect(x, yv, w, text2H, C_PANEL);
    uint16_t causeColor = C_TEXT;
    if (masterOff) causeColor = C_BAD;
    else if (paused || delay || cooldownActive) causeColor = C_WARN;
    else causeColor = C_GOOD;
    tft.setTextSize(strlen(causeBuf) > 14 ? 1 : 2);
    tft.setTextColor(causeColor);
    tft.setCursor(x, yv);
    tft.print(causeBuf);
    strncpy(lastCause, causeBuf, sizeof(lastCause));
    lastCause[sizeof(lastCause) - 1] = '\0';
  }

  char cooldownBuf[24];
  if (cooldownActive) {
    uint32_t rem = (uint32_t)(rainCooldownUntilEpoch - now);
    uint32_t mins = (rem + 59U) / 60U;
    if (mins >= 60U) {
      uint32_t h = mins / 60U;
      uint32_t m = mins % 60U;
      if (m > 0U) snprintf(cooldownBuf, sizeof(cooldownBuf), "%luh %lum", (unsigned long)h, (unsigned long)m);
      else snprintf(cooldownBuf, sizeof(cooldownBuf), "%luh", (unsigned long)h);
    } else {
      snprintf(cooldownBuf, sizeof(cooldownBuf), "%lum", (unsigned long)mins);
    }
  } else {
    strncpy(cooldownBuf, "None", sizeof(cooldownBuf));
  }
  cooldownBuf[sizeof(cooldownBuf) - 1] = '\0';

  if (layoutChanged || strcmp(cooldownBuf, lastCooldown) != 0) {
    int x = pad + 6;
    int yv = statusY + 38;
    int w = W - 2 * pad - 12;
    tft.fillRect(x, yv, w, text1H, C_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED);
    tft.setCursor(x, yv);
    tft.print("After-Rain Delay: ");
    tft.setTextColor(C_TEXT);
    tft.print(cooldownBuf);
    strncpy(lastCooldown, cooldownBuf, sizeof(lastCooldown));
    lastCooldown[sizeof(lastCooldown) - 1] = '\0';
  }

  char pmBuf[32];
  snprintf(pmBuf, sizeof(pmBuf), "Pause %s | Master %s", paused ? "Yes" : "No", systemMasterEnabled ? "On" : "Off");
  if (layoutChanged || strcmp(pmBuf, lastPauseMaster) != 0) {
    int x = pad + 6;
    int yv = statusY + 50;
    int w = W - 2 * pad - 12;
    tft.fillRect(x, yv, w, text1H, C_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED);
    tft.setCursor(x, yv);
    tft.print("Pause ");
    tft.setTextColor(C_TEXT);
    tft.print(paused ? "Yes" : "No");
    tft.setTextColor(C_MUTED);
    tft.print(" | Master ");
    tft.setTextColor(C_TEXT);
    tft.print(systemMasterEnabled ? "On" : "Off");
    strncpy(lastPauseMaster, pmBuf, sizeof(lastPauseMaster));
    lastPauseMaster[sizeof(lastPauseMaster) - 1] = '\0';
  }

  int queued = 0;
  int running = 0;
  for (int i = 0; i < (int)zonesCount; i++) {
    if (pendingStart[i]) queued++;
    if (zoneActive[i]) running++;
  }

  if (layoutChanged || running != lastRunning || queued != lastQueued) {
    int x = pad + 6;
    int yv = statusY + 62;
    int w = W - 2 * pad - 12;
    tft.fillRect(x, yv, w, text1H, C_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(C_MUTED);
    tft.setCursor(x, yv);
    tft.print("Run ");
    tft.setTextColor(C_TEXT);
    tft.print(running);
    tft.setTextColor(C_MUTED);
    tft.print(" | Q ");
    tft.setTextColor(C_TEXT);
    tft.print(queued);
    lastRunning = running;
    lastQueued = queued;
  }

  int rssi = WiFi.RSSI();
  bool mqttOk = mqttConnected;
  bool rssiChanged = (abs(rssi - lastRssi) >= 4);
  if (layoutChanged || rssiChanged || mqttOk != lastMqtt) {
    int x = pad + 6;
    int yv = statusY + 74;
    int w = W - 2 * pad - 12;
    tft.fillRect(x, yv, w, text1H, C_PANEL);
    tft.setTextSize(1);
    uint16_t rssiColor = (rssi > -60) ? C_GOOD : (rssi > -75 ? C_WARN : C_BAD);
    tft.setTextColor(C_MUTED);
    tft.setCursor(x, yv);
    tft.print("WiFi ");
    tft.setTextColor(rssiColor);
    tft.print(rssi);
    tft.setTextColor(C_MUTED);
    tft.print("dBm | MQTT ");
    tft.setTextColor(mqttOk ? C_GOOD : C_BAD);
    tft.print(mqttOk ? "up" : "down");
    lastRssi = rssi;
    lastMqtt = mqttOk;
  }

}

void HomeScreen() {
  if (!displayEnabled) return;
  if (displayEnabled && !displayUseTft) {
    const int OW = display.width();
    const int pctOled = constrain(tankPercent(), 0, 100);
    const bool masterOff = !systemMasterEnabled;
    const bool paused = isPausedNow();
    const bool delayed = (isRainDelayBlockingNow() || windActive);
    const char* statusStr = masterOff ? "MASTER OFF" : (paused ? "PAUSED" : (delayed ? "DELAY" : "READY"));

    int running = 0;
    int queued = 0;
    for (int i = 0; i < (int)zonesCount; ++i) {
      if (zoneActive[i]) running++;
      if (pendingStart[i]) queued++;
    }

    char timeBuf[8] = "--:--";
    char dateBuf[8] = "--/--";
    time_t nowOled = time(nullptr);
    struct tm tOled;
    if (localtime_r(&nowOled, &tOled)) {
      formatClockTime(tOled, timeBuf, sizeof(timeBuf));
      snprintf(dateBuf, sizeof(dateBuf), "%02d/%02d", tOled.tm_mday, tOled.tm_mon + 1);
    }

    char envBuf[32];
    const float displayTemp = temperatureForDisplay(curTempC);
    const char tempUnit = temperatureUnitChar();
    const char* condOled = (curWeatherCode >= 0) ? meteoCodeToMain(curWeatherCode) : "--";
    if (isnan(curTempC) && curHumidityPct < 0) {
      snprintf(envBuf, sizeof(envBuf), "--%c --%% %s", tempUnit, condOled);
    } else if (curHumidityPct < 0) {
      snprintf(envBuf, sizeof(envBuf), "%.0f%c --%% %s", displayTemp, tempUnit, condOled);
    } else if (isnan(curTempC)) {
      snprintf(envBuf, sizeof(envBuf), "--%c %d%% %s", tempUnit, curHumidityPct, condOled);
    } else {
      snprintf(envBuf, sizeof(envBuf), "%.0f%c %d%% %s", displayTemp, tempUnit, curHumidityPct, condOled);
    }

    char nextBuf[28] = "Next none";
    NextWaterInfo nwOled = computeNextWatering();
    if (nwOled.zone >= 0) {
      struct tm tnw;
      localtime_r(&nwOled.epoch, &tnw);
      long diff = (long)difftime(nwOled.epoch, nowOled);
      if (diff < 0) diff = 0;
      int mins = (int)(diff / 60L);
      if (mins >= 60) {
        char nextTime[8];
        formatClockTime(tnw, nextTime, sizeof(nextTime));
        snprintf(nextBuf, sizeof(nextBuf), "Next Z%d %s %dh%02d",
                 nwOled.zone + 1, nextTime, mins / 60, mins % 60);
      } else {
        char nextTime[8];
        formatClockTime(tnw, nextTime, sizeof(nextTime));
        snprintf(nextBuf, sizeof(nextBuf), "Next Z%d %s %dm",
                 nwOled.zone + 1, nextTime, mins);
      }
    }

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.fillRect(0, 0, OW, 12, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    display.setCursor(3, 2);
    display.print(statusStr);
    display.setCursor(OW - (clockUse24Hour ? 66 : 78), 2);
    display.print(timeBuf);
    display.print(" ");
    display.print(dateBuf);

    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 16);
    display.print(envBuf);
    display.setCursor(0, 28);
    display.print("Tank ");
    display.print(pctOled);
    display.print("%");
    display.drawRect(62, 29, OW - 64, 7, SSD1306_WHITE);
    int barFill = ((OW - 66) * pctOled) / 100;
    if (barFill > 0) display.fillRect(63, 30, barFill, 5, SSD1306_WHITE);

    display.drawFastHLine(0, 40, OW, SSD1306_WHITE);
    display.setCursor(0, 44);
    display.print(nextBuf);
    display.setCursor(0, 56);
    display.print("Run ");
    display.print(running);
    display.print(" Q ");
    display.print(queued);
    display.print(" MQTT ");
    display.print(mqttConnected ? "up" : "down");

    display.display();
    return;
  }

  float temp = temperatureForDisplay(curTempC);
  int   hum  = curHumidityPct;
  float windNow = curWindMs;
  int   pct  = tankPercent();
  const int moisturePctHome = moisturePercent();
  const bool moistureSkipHome = isSoilWetForSmartSkip();

  time_t now = time(nullptr);
  struct tm* tmv = localtime(&now);
  uint32_t nowMs = millis();

  const bool delayed = (isRainDelayBlockingNow() || windActive || isPausedNow() || !systemMasterEnabled);

  const int W = tft.width();
  const int H = tft.height();

  const bool landscape = (H < W);

  const int curMinute = tmv ? tmv->tm_min : -1;

  // Legacy fallback metrics retained for the older branch below.
  const int pad = 6;
  const int gap = 6;
  const int topY = 44;

  if (landscape) {
    static bool modernInit = false;
    static int lastW = -1;
    static int lastH = -1;
    static int lastMinute = -1;
    static int lastStatus = -1;
    static int lastTemp = -1000;
    static int lastHum = -2;
    static int lastPct = -1;
    static int lastCondCode = -999;
    static int lastNextZone = -2;
    static time_t lastNextEpoch = 0;
    static int lastRain1h = -1;
    static int lastRain24h = -1;
    static int lastGust = -1;
    static int lastFeels = -1000;
    static int lastPressure = -1;
    static int lastPressureTrend = 99;
    static int lastCompassWindDir = -1;
    static int lastCompassWindTenths = 10000;
    static int lastCompassGust = -1;
    NextWaterInfo nw = computeNextWatering();
    int tempRounded = isnan(temp) ? -1000 : (int)lroundf(temp);
    float feels = temperatureForDisplay(curFeelsC);
    int feelsRounded = isnan(feels) ? -1000 : (int)lroundf(feels);
    int pressureRounded = isfinite(curPressureHpa) ? (int)lroundf(curPressureHpa) : -1;
    int pctClamped = constrain(pct, 0, 100);
    int windTenths = isfinite(windNow) ? (int)lroundf(windNow * 10.0f) : 10000;
    int windDirRounded = isfinite(curWindDirDeg) ? (int)lroundf(normalizeDegrees360(curWindDirDeg)) : -1;
    bool fullRedraw = g_forceHomeReset || !modernInit || lastW != W || lastH != H;

    // Additional weather data
    int rain1hVal = isfinite(rain1hNow) ? (int)lroundf(rain1hNow * 10.0f) : -1;
    int rain24hVal = isfinite(rainNext24h_mm) ? (int)lroundf(rainNext24h_mm * 10.0f) : -1;
    int gustVal = isfinite(curGustMs) ? (int)lroundf(curGustMs * 10) : -1;

    // Header height for layout calculations (declared here for broader scope)
    int headerH = 24;

    if (fullRedraw) {
      tftRefreshAndFillScreen(C_BG);
      modernInit = true;
      lastW = W;
      lastH = H;
      lastMinute = -1;
      lastStatus = -1;
      lastTemp = -1000;
      lastHum = -2;
      lastPct = -1;
      lastCondCode = -999;
      lastNextZone = -2;
      lastNextEpoch = 0;
      lastRain1h = -1;
      lastRain24h = -1;
      lastGust = -1;
      lastFeels = -1000;
      lastPressure = -1;
      lastPressureTrend = 99;
      lastCompassWindDir = -1;
      lastCompassWindTenths = 10000;
      lastCompassGust = -1;
      g_forceHomeReset = false;

      // ========== MODERN HEADER ==========
      tft.fillRect(0, 0, W, headerH + 1, C_PANEL_2);
      tft.fillRect(0, 0, 4, headerH, C_ACCENT);
      tft.drawFastHLine(0, headerH, W, C_EDGE);
      tft.drawFastHLine(4, 1, max(0, W - 4), C_HILITE);

      // ========== MODERN CARD LAYOUT ==========
      int cardY = headerH + 6;
      int cardH = H - cardY - 6;
      
      // Left column - Time & Next Water
      int leftW = 96;
      drawCard(6, cardY, leftW, cardH, C_PANEL, C_EDGE);
      
      // Center - Weather & Tank
      int centerX = leftW + 12;
      int centerW = 88;
      int centerGap = 6;
      int weatherH = (cardH * 2) / 5;
      int minTankH = 64;
      if (cardH - centerGap - weatherH < minTankH) weatherH = cardH - centerGap - minTankH;
      if (weatherH < 44) weatherH = max(24, cardH / 2 - 3);
      int tankCardY = cardY + weatherH + centerGap;
      int tankCardH = cardY + cardH - tankCardY;
      drawCard(centerX, cardY, centerW, weatherH, C_PANEL, C_EDGE);
      drawCard(centerX, tankCardY, centerW, tankCardH, C_PANEL, C_EDGE);
      
      // Right - detailed weather
      int rightX = centerX + centerW + 10;
      int rightW = W - rightX - 6;
      drawCard(rightX, cardY, rightW, cardH, C_PANEL, C_EDGE);

      // Labels
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(12, cardY + 6);
      tft.print("CLOCK");
      tft.drawFastHLine(12, cardY + 54, leftW - 12, C_EDGE);
      tft.setCursor(12, cardY + 58);
      tft.print("NEXT WATER");
      
      tft.setCursor(centerX + 6, cardY + 6);
      tft.print("WEATHER");
      tft.setCursor(centerX + 6, tankCardY + 6);
      tft.print("TANK LEVEL");
      
      tft.setCursor(rightX + 6, cardY + 6);
      tft.print("WEATHER DETAILS");
    }

    int cardY = headerH + 6;
    int cardH = H - cardY - 6;
    int leftW = 96;
    int centerX = leftW + 12;
    int centerW = 88;
    int centerGap = 6;
    int weatherH = (cardH * 2) / 5;
    int minTankH = 64;
    if (cardH - centerGap - weatherH < minTankH) weatherH = cardH - centerGap - minTankH;
    if (weatherH < 44) weatherH = max(24, cardH / 2 - 3);
    int tankCardY = cardY + weatherH + centerGap;
    int tankCardH = cardY + cardH - tankCardY;
    int rightX = centerX + centerW + 10;
    int rightW = W - rightX - 6;
    int status = !systemMasterEnabled ? 3 : (isPausedNow() ? 2 : ((isRainDelayBlockingNow() || windActive) ? 1 : 0));

    // ========== STATUS PILL (top right) ==========
    if (fullRedraw || curMinute != lastMinute || status != lastStatus) {
      tft.fillRect(0, 0, W, headerH, C_PANEL_2);
      tft.fillRect(0, 0, 4, headerH, C_ACCENT);
      tft.drawFastHLine(0, headerH, W, C_EDGE);
      tft.drawFastHLine(4, 1, max(0, W - 4), C_HILITE);

      tft.setTextSize(1);
      tft.setTextColor(C_TEXT, C_PANEL_2);
      tft.setCursor(8, 8);
      tft.print("IRRIGATION");
      tft.setTextColor(C_MUTED, C_PANEL_2);
      tft.print(" ");
      tft.print(zonesCount);
      tft.print(" Zone");

      const char* statusText = "READY";
      uint16_t statusColor = C_GOOD;
      if (!systemMasterEnabled) { statusText = "MASTER OFF"; statusColor = C_BAD; }
      else if (isPausedNow()) { statusText = "PAUSED"; statusColor = C_WARN; }
      else if (isRainDelayBlockingNow() || windActive) { statusText = "DELAY"; statusColor = C_WARN; }
      int16_t bx, by; uint16_t bw, bh;
      tft.setTextSize(1);
      tft.getTextBounds(statusText, 0, 0, &bx, &by, &bw, &bh);
      int pillW = (int)bw + 14;
      int pillX = W - pillW - 8;
      tft.fillRoundRect(pillX, 3, pillW, 18, 5, statusColor);
      tft.drawRoundRect(pillX, 3, pillW, 18, 5, C_EDGE);
      tft.setTextColor(ST77XX_BLACK, statusColor);
      tft.setCursor(pillX + 7, 8);
      tft.print(statusText);
      lastStatus = status;
    }

    // ========== TIME DISPLAY ==========
    char tbuf[8] = "--:--";
    char dbuf[16] = "--/--";
    char dayBuf[6] = "---";
    if (tmv) {
      formatClockTime(*tmv, tbuf, sizeof(tbuf));
      snprintf(dbuf, sizeof(dbuf), "%02d/%02d", tmv->tm_mday, tmv->tm_mon + 1);
      static const char* days[] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
      if (tmv->tm_wday >= 0 && tmv->tm_wday <= 6) strncpy(dayBuf, days[tmv->tm_wday], 5);
    }
    if (fullRedraw || curMinute != lastMinute) {
      tft.fillRect(12, cardY + 16, leftW - 12, 34, C_PANEL);
      tft.setTextSize(2);
      tft.setTextColor(C_ACCENT);
      tft.setCursor(14, cardY + 22);
      tft.print(tbuf);
      tft.setTextSize(1);
      tft.setTextColor(C_TEXT);
      tft.setCursor(12, cardY + 42);
      tft.print(dayBuf);
      tft.print(" ");
      tft.print(dbuf);
      lastMinute = curMinute;
    }

    // ========== NEXT WATER ==========
    if (fullRedraw || nw.zone != lastNextZone || nw.epoch != lastNextEpoch) {
      tft.fillRect(12, cardY + 70, leftW - 12, 34, C_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(C_TEXT);
      if (nw.zone >= 0) {
        struct tm tnw;
        localtime_r(&nw.epoch, &tnw);
        tft.setCursor(16, cardY + 72);
        tft.print("Z");
        tft.print(nw.zone + 1);
        char nbuf[8];
        formatClockTime(tnw, nbuf, sizeof(nbuf));
        tft.print(" ");
        tft.print(nbuf);
        long diff = (long)difftime(nw.epoch, now);
        if (diff < 0) diff = 0;
        int mins = (int)(diff / 60L);
        tft.setTextSize(1);
        tft.setTextColor(C_MUTED);
        tft.setCursor(16, cardY + 88);
        if (mins >= 60) { tft.print(mins / 60); tft.print("h "); tft.print(mins % 60); tft.print("m"); }
        else { tft.print("in "); tft.print(mins); tft.print("m"); }
      } else {
        tft.setCursor(16, cardY + 72);
        tft.print("None");
        tft.setTextSize(1);
        tft.setTextColor(C_MUTED);
        tft.setCursor(16, cardY + 88);
        tft.print("No schedule");
      }
      lastNextZone = nw.zone;
      lastNextEpoch = nw.epoch;
    }

    // ========== WEATHER CARD ==========
    if (fullRedraw || tempRounded != lastTemp || hum != lastHum || curWeatherCode != lastCondCode) {
      tft.fillRect(centerX + 4, cardY + 20, centerW - 8, max(20, weatherH - 24), C_PANEL);
      
      // Temperature and humidity
      tft.setTextSize(2);
      tft.setTextColor(C_TEXT);
      tft.setCursor(centerX + 8, cardY + 22);
      if (isnan(temp)) tft.print("--");
      else { tft.print(temp, 0); tft.print(temperatureUnitChar()); }
      
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(centerX + 58, cardY + 11);
      if (hum >= 0) { tft.print(hum); tft.print("%"); }
      else tft.print("--%");
      
      const int iconSize = min(28, max(20, weatherH - 28));
      const int iconX = centerX + centerW - iconSize - 8;
      const int iconY = cardY + max(22, weatherH - iconSize - 19);
      drawWeatherIcon(iconX, iconY, iconSize, curWeatherCode, C_PANEL);

      // Condition
      tft.setCursor(centerX + 8, cardY + 42);
      const char* cond = (curWeatherCode >= 0) ? meteoCodeToMain(curWeatherCode) : "--";
      tft.setTextColor(C_TEXT);
      tft.print(cond);
      
      lastTemp = tempRounded;
      lastHum = hum;
      lastCondCode = curWeatherCode;
    }

    // ========== TANK CARD ==========
    if (fullRedraw || pctClamped != lastPct) {
      int tankY = tankCardY + 20;
      tft.fillRect(centerX + 4, tankY, centerW - 8, max(20, tankCardH - 24), C_PANEL);
      
      // Tank percentage
      tft.setTextSize(2);
      tft.setTextColor(pctClamped <= (int)tankLowThresholdPct ? C_BAD : C_GOOD);
      tft.setCursor(centerX + 8, tankY + 6);
      tft.print(pctClamped);
      tft.setTextSize(1);
      tft.print("%");
      
      // Tank bar
      int barX = centerX + 8;
      int barY = tankY + 28;
      int barW = centerW - 16;
      tft.drawRect(barX, barY, barW, 8, C_EDGE);
      tft.fillRect(barX + 1, barY + 1, barW - 2, 6, C_PANEL);
      int fillW = (barW - 2) * pctClamped / 100;
      if (fillW > 0) tft.fillRect(barX + 1, barY + 1, fillW, 6, pctClamped <= (int)tankLowThresholdPct ? C_BAD : C_GOOD);
      
      // Tank status text
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      if (tankCardH >= 72) {
        tft.setCursor(centerX + 8, tankY + 44);
        if (pctClamped <= (int)tankLowThresholdPct) tft.print("LOW!");
        else if (pctClamped >= 80) tft.print("Full");
        else tft.print("Normal");
      }
      
      lastPct = pctClamped;
    }

    // ========== WEATHER DETAILS CARD ==========
    if (fullRedraw || feelsRounded != lastFeels || pressureRounded != lastPressure ||
        curPressureTrend != lastPressureTrend ||
        rain1hVal != lastRain1h || rain24hVal != lastRain24h ||
        windDirRounded != lastCompassWindDir || windTenths != lastCompassWindTenths ||
        gustVal != lastCompassGust) {
      tft.fillRect(rightX + 4, cardY + 20, rightW - 8, max(94, cardH - 24), C_PANEL);

      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(rightX + 8, cardY + 26);
      tft.print("Feels ");
      tft.setTextColor(C_TEXT);
      if (feelsRounded == -1000) tft.print("--");
      else tft.print(feelsRounded);
      tft.print(temperatureUnitChar());

      tft.setTextColor(C_MUTED);
      tft.setCursor(rightX + 8, cardY + 42);
      tft.print("Press ");
      tft.setTextColor(C_TEXT);
      if (pressureRounded < 0) tft.print("--");
      else tft.print(pressureRounded);
      tft.print("hPa");
      drawPressureTrendArrow(min(rightX + rightW - 16, rightX + 92), cardY + 40,
                             pressureRounded < 0 ? 0 : curPressureTrend, C_PANEL);

      tft.setTextColor(C_MUTED);
      tft.setCursor(rightX + 8, cardY + 58);
      tft.print("Rain 1h ");
      tft.setTextColor(rain1hVal > 0 ? C_WARN : C_TEXT);
      if (rain1hVal < 0) tft.print("--");
      else tft.print(rain1hVal / 10.0f, 1);
      tft.print(" mm");

      tft.setTextColor(C_MUTED);
      tft.setCursor(rightX + 8, cardY + 74);
      tft.print("Next 24h ");
      tft.setTextColor(rain24hVal > 0 ? C_WARN : C_TEXT);
      if (rain24hVal < 0) tft.print("--");
      else tft.print(rain24hVal / 10.0f, 1);
      tft.print(" mm");

      int compassX = rightX + rightW - 24;
      int compassY = cardY + cardH - 28;
      drawWindCompass(compassX, compassY, 14, curWindDirDeg, C_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(rightX + 8, compassY - 8);
      tft.print("Wind ");
      if (isfinite(windNow)) tft.print(windNow, 1);
      else tft.print("--");
      if (gustVal >= 0) {
        tft.setCursor(rightX + 8, compassY + 5);
        tft.print("Gust ");
        tft.print(gustVal / 10.0f, 1);
      }

      lastFeels = feelsRounded;
      lastPressure = pressureRounded;
      lastPressureTrend = curPressureTrend;
      lastRain1h = rain1hVal;
      lastRain24h = rain24hVal;
      lastCompassWindDir = windDirRounded;
      lastCompassWindTenths = windTenths;
      lastCompassGust = gustVal;
    }

    return;
  }

  if (!landscape) {
    static bool portraitInit = false;
    static int lastW = -1;
    static int lastH = -1;
    static int lastMinute = -1;
    static int lastStatus = -1;
    static int lastTemp = -1000;
    static int lastHum = -2;
    static int lastPct = -1;
    static int lastWindTenths = 10000;
    static int lastWindDir = -1;
    static int lastCondCode = -999;
    static int lastNextZone = -2;
    static time_t lastNextEpoch = 0;
    static int lastSystemStatus = -1;
    static int lastMoisturePct = -999;
    static int lastMoistureSkip = -1;
    static int lastFeels = -1000;
    static int lastPressure = -1;
    static int lastPressureTrend = 99;
    static int lastRain1h = -1;
    static int lastRain24h = -1;
    static int lastGust = -1;

    NextWaterInfo nw = computeNextWatering();
    int tempRounded = isnan(temp) ? -1000 : (int)lroundf(temp);
    float feels = temperatureForDisplay(curFeelsC);
    int feelsRounded = isnan(feels) ? -1000 : (int)lroundf(feels);
    int pressureRounded = isfinite(curPressureHpa) ? (int)lroundf(curPressureHpa) : -1;
    int rain1hVal = isfinite(rain1hNow) ? (int)lroundf(rain1hNow * 10.0f) : -1;
    int rain24hVal = isfinite(rainNext24h_mm) ? (int)lroundf(rainNext24h_mm * 10.0f) : -1;
    int gustVal = isfinite(curGustMs) ? (int)lroundf(curGustMs * 10.0f) : -1;
    int pctClamped = constrain(pct, 0, 100);
    int windTenths = isfinite(windNow) ? (int)lroundf(windNow * 10.0f) : 10000;
    int windDirRounded = isfinite(curWindDirDeg) ? (int)lroundf(normalizeDegrees360(curWindDirDeg)) : -1;
    int status = !systemMasterEnabled ? 3 : (isPausedNow() ? 2 : ((isRainDelayBlockingNow() || windActive) ? 1 : 0));
    bool fullRedraw = g_forceHomeReset || !portraitInit || lastW != W || lastH != H;
    const bool roomyPortrait = W >= 240;
    const bool nextMinuteChanged = curMinute != lastMinute;
    const bool nextWaterChanged = fullRedraw || nextMinuteChanged ||
                                  nw.zone != lastNextZone || nw.epoch != lastNextEpoch;
    const int side = 8;
    const int cardW = W - 2 * side;
    const int clockY = 8;
    const int clockH = 70;
    const int tankY = 86;
    const int tankH = 74;
    const int nextY = 168;
    const int nextH = 42;
    const int envY = 218;
    const int envH = max(48, H - envY - 8);

    if (fullRedraw) {
      tftRefreshAndFillScreen(C_BG);
      portraitInit = true;
      lastW = W;
      lastH = H;
      lastMinute = -1;
      lastStatus = -1;
      lastTemp = -1000;
      lastHum = -2;
      lastPct = -1;
      lastWindTenths = 10000;
      lastWindDir = -1;
      lastCondCode = -999;
      lastNextZone = -2;
      lastNextEpoch = 0;
      lastSystemStatus = -1;
      lastMoisturePct = -999;
      lastMoistureSkip = -1;
      lastFeels = -1000;
      lastPressure = -1;
      lastPressureTrend = 99;
      lastRain1h = -1;
      lastRain24h = -1;
      lastGust = -1;
      g_forceHomeReset = false;

      drawCard(side, clockY, cardW, clockH, C_PANEL, C_EDGE);
      drawCard(side, tankY, cardW, tankH, C_PANEL, C_EDGE);
      drawCard(side, nextY, cardW, nextH, C_PANEL, C_EDGE);
      drawCard(side, envY, cardW, envH, C_PANEL, C_EDGE);
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(16, nextY + 6);
      tft.print("NEXT WATER");
      tft.setCursor(16, envY + 6);
      tft.print("LOCAL WEATHER");
    }

    char tbuf[8] = "--:--";
    char dbuf[16] = "--/--";
    if (tmv) {
      formatClockTime(*tmv, tbuf, sizeof(tbuf));
      snprintf(dbuf, sizeof(dbuf), "%02d/%02d/%02d", tmv->tm_mday, tmv->tm_mon + 1, (tmv->tm_year + 1900) % 100);
    }
    if (fullRedraw || curMinute != lastMinute || status != lastStatus) {
      tft.fillRect(16, clockY + 10, W - 32, clockH - 16, C_PANEL);
      tft.setTextSize(roomyPortrait ? 4 : 3);
      tft.setTextColor(C_ACCENT);
      int16_t tx1, ty1; uint16_t tw, th;
      tft.getTextBounds(tbuf, 0, 0, &tx1, &ty1, &tw, &th);
      tft.setCursor((W - (int)tw) / 2, clockY + (roomyPortrait ? 14 : 18));
      tft.print(tbuf);
      tft.setTextSize(1);
      tft.setTextColor(C_TEXT);
      tft.setCursor(18, clockY + 52);
      tft.print(dbuf);
      const char* statusText = (status == 3) ? "MASTER OFF" : (status == 2 ? "PAUSED" : (status == 1 ? "DELAY" : "READY"));
      uint16_t statusColor = (status == 0) ? C_GOOD : (status == 3 ? C_BAD : C_WARN);
      tft.setTextSize(1);
      int16_t bx, by; uint16_t bw, bh;
      tft.getTextBounds(statusText, 0, 0, &bx, &by, &bw, &bh);
      int pillW = (int)bw + 14;
      int pillX = W - pillW - 16;
      tft.fillRoundRect(pillX, clockY + 47, pillW, 18, 5, statusColor);
      tft.setTextColor(ST77XX_BLACK);
      tft.setCursor(pillX + 7, clockY + 52);
      tft.print(statusText);
      lastMinute = curMinute;
      lastStatus = status;
    }

    if (!roomyPortrait && (fullRedraw || nw.zone != lastNextZone || nw.epoch != lastNextEpoch)) {
      tft.fillRect(16, nextY + 17, W - 32, nextH - 20, C_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(C_TEXT);
      tft.setCursor(16, nextY + 21);
      if (nw.zone >= 0) {
        struct tm tnw;
        localtime_r(&nw.epoch, &tnw);
        char nbuf[8];
        formatClockTime(tnw, nbuf, sizeof(nbuf));
        tft.print("Z");
        tft.print(nw.zone + 1);
        tft.print(" ");
        tft.print(nbuf);
      } else {
        tft.print("None");
      }
      lastNextZone = nw.zone;
      lastNextEpoch = nw.epoch;
    }

    if (roomyPortrait && nextWaterChanged) {
      // Keep the zone name beside the label and use the row below for time.
      tft.fillRect(84, nextY + 5, W - 100, 10, C_PANEL);
      tft.fillRect(16, nextY + 17, W - 32, nextH - 20, C_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      if (nw.zone >= 0) {
        String name = zoneNames[nw.zone];
        const int maxChars = (W - 106) / 6;
        if ((int)name.length() > maxChars) name = name.substring(0, maxChars - 3) + "...";
        tft.setCursor(90, nextY + 6);
        tft.print(name);
      }
      tft.setTextSize(2);
      tft.setTextColor(C_ACCENT);
      tft.setCursor(16, nextY + 21);
      if (nw.zone >= 0) {
        struct tm nextTime;
        localtime_r(&nw.epoch, &nextTime);
        char nextClock[8];
        formatClockTime(nextTime, nextClock, sizeof(nextClock));
        tft.print(nextClock);
        const long minutes = max(0L, (long)difftime(nw.epoch, now) / 60L);
        char countdown[24];
        if (minutes >= 1440) snprintf(countdown, sizeof(countdown), "in %ldd %ldh", minutes / 1440, (minutes % 1440) / 60);
        else if (minutes >= 60) snprintf(countdown, sizeof(countdown), "in %ldh %ldm", minutes / 60, minutes % 60);
        else snprintf(countdown, sizeof(countdown), "in %ldm", minutes);
        tft.setTextSize(1);
        tft.setTextColor(C_TEXT);
        tft.setCursor(W - 16 - strlen(countdown) * 6, nextY + 25);
        tft.print(countdown);
      } else {
        tft.print("None");
        tft.setTextSize(1);
        tft.setTextColor(C_MUTED);
        tft.setCursor(W - 82, nextY + 25);
        tft.print("No schedule");
      }
      lastNextZone = nw.zone;
      lastNextEpoch = nw.epoch;
    }

    if (fullRedraw || pctClamped != lastPct || status != lastSystemStatus ||
        moisturePctHome != lastMoisturePct || (moistureSkipHome ? 1 : 0) != lastMoistureSkip) {
      const char* waterSrc = "";
      bool mainsOn = false;
      bool tankOn = false;
      chooseWaterSource(waterSrc, mainsOn, tankOn);
      const bool lowTank = pctClamped <= (int)tankLowThresholdPct;
      const uint16_t tankColor = lowTank ? C_BAD : (pctClamped < 35 ? C_WARN : C_GOOD);
      tft.fillRect(16, tankY + 5, W - 32, tankH - 11, C_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(C_TEXT);
      tft.setCursor(16, tankY + 7);
      tft.print("TANK LEVEL");
      if (moistureProbeEnabled) {
        tft.setTextColor(moistureSkipHome ? C_WARN : C_MUTED);
        tft.setCursor(roomyPortrait ? W - 70 : 91, tankY + 7);
        tft.print("Soil ");
        if (moisturePctHome >= 0) {
          tft.print(moisturePctHome);
          tft.print("%");
        } else {
          tft.print("--");
        }
      }
      const int barX = 18;
      const int barY = tankY + 25;
      const int barW = W - 36;
      tft.drawRoundRect(barX, barY, barW, 12, 4, C_EDGE);
      tft.fillRect(barX + 2, barY + 2, barW - 4, 8, RGB(8, 12, 20));
      const int fillW = ((barW - 4) * pctClamped) / 100;
      if (fillW > 0) tft.fillRect(barX + 2, barY + 2, fillW, 8, tankColor);

      char pctBuf[8];
      snprintf(pctBuf, sizeof(pctBuf), "%d", pctClamped);
      tft.setTextSize(2);
      tft.setTextColor(tankColor);
      tft.setCursor(18, tankY + 44);
      tft.print(pctBuf);
      tft.setTextSize(1);
      tft.print("%");

      tft.setTextSize(1);
      tft.setTextColor(lowTank ? C_BAD : C_MUTED);
      tft.setCursor(roomyPortrait ? 94 : 62, tankY + 47);
      if (!tankEnabled) tft.print("DISABLED");
      else if (lowTank) tft.print("LOW - MAINS");
      else if (pctClamped >= 80) tft.print("FULL");
      else tft.print("NORMAL");

      tft.setTextColor(C_MUTED);
      tft.setCursor(roomyPortrait ? 94 : 62, tankY + 59);
      tft.print("Source ");
      tft.setTextColor(tankOn ? C_GOOD : (mainsOn ? C_WARN : C_TEXT));
      tft.print(waterSrc && waterSrc[0] ? waterSrc : "--");
      lastPct = pctClamped;
      lastSystemStatus = status;
      lastMoisturePct = moisturePctHome;
      lastMoistureSkip = moistureSkipHome ? 1 : 0;
    }

    if (fullRedraw || tempRounded != lastTemp || hum != lastHum ||
        windTenths != lastWindTenths || windDirRounded != lastWindDir || curWeatherCode != lastCondCode ||
        feelsRounded != lastFeels || pressureRounded != lastPressure || curPressureTrend != lastPressureTrend ||
        rain1hVal != lastRain1h ||
        rain24hVal != lastRain24h || gustVal != lastGust) {
      tft.fillRect(16, envY + 18, W - 32, envH - 24, C_PANEL);
      const int iconSize = min(38, max(26, envH - 66));
      drawWeatherIcon(W - iconSize - 18, envY + 8, iconSize, curWeatherCode, C_PANEL);

      tft.setTextSize(2);
      tft.setTextColor(C_TEXT);
      tft.setCursor(16, envY + 20);
      if (isnan(temp)) { tft.print("--"); tft.print(temperatureUnitChar()); }
      else { tft.print(temp, 0); tft.print(temperatureUnitChar()); }
      tft.setTextColor(C_MUTED);
      tft.print("  ");
      if (hum < 0) tft.print("--%");
      else { tft.print(hum); tft.print("%"); }
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(16, envY + 42);
      tft.print((curWeatherCode >= 0) ? meteoCodeToMain(curWeatherCode) : "--");
      tft.setTextSize(1);
      tft.setTextColor(C_MUTED);
      tft.setCursor(16, envY + 56);
      tft.print("Wind ");
      tft.setTextColor(C_TEXT);
      tft.print(isfinite(curWindDirDeg) ? meteoWindDirectionToCompass(curWindDirDeg) : "--");
      tft.print(" ");
      if (isfinite(windNow)) tft.print(windNow, 1);
      else tft.print("--");
      if (gustVal >= 0) { tft.setTextColor(C_MUTED); tft.print(" G"); tft.print(gustVal / 10.0f, 1); }

      tft.setTextColor(C_MUTED);
      tft.setCursor(16, envY + 68);
      tft.print("Feels ");
      tft.setTextColor(C_TEXT);
      if (feelsRounded == -1000) tft.print("--"); else tft.print(feelsRounded);
      tft.print(temperatureUnitChar());
      tft.setTextColor(C_MUTED);
      tft.print("  ");
      if (pressureRounded < 0) tft.print("-- hPa");
      else { tft.print(pressureRounded); tft.print(" hPa"); }
      drawPressureTrendArrow(W - 28, envY + 66, pressureRounded < 0 ? 0 : curPressureTrend, C_PANEL);

      tft.setTextColor(C_MUTED);
      tft.setCursor(16, envY + 80);
      tft.print("Rain ");
      if (rain1hVal < 0) tft.print("--"); else tft.print(rain1hVal / 10.0f, 1);
      tft.print(" | 24h ");
      if (rain24hVal < 0) tft.print("--"); else tft.print(rain24hVal / 10.0f, 1);
      tft.print("mm");
      lastTemp = tempRounded;
      lastHum = hum;
      lastWindTenths = windTenths;
      lastWindDir = windDirRounded;
      lastCondCode = curWeatherCode;
      lastFeels = feelsRounded;
      lastPressure = pressureRounded;
      lastPressureTrend = curPressureTrend;
      lastRain1h = rain1hVal;
      lastRain24h = rain24hVal;
      lastGust = gustVal;
    }

    return;
  }

}


bool shouldStartZone(int zone) {
  if (zone < 0 || zone >= (int)MAX_ZONES) return false;

  time_t now = time(nullptr);
  if (now < 1609459200 || stoppedMinute[zone] == now / 60) return false;
  struct tm local;
  if (!localtime_r(&now, &local)) return false;
  const int wd = local.tm_wday;
  const int hr = local.tm_hour;
  const int mn = local.tm_min;

  if (!days[zone][wd]) return false;                    // day not enabled

  const bool match1 = (hr == startHour[zone]  && mn == startMin[zone]);
  const bool match2 = (enableStartTime2[zone] && hr == startHour2[zone] && mn == startMin2[zone]);

  if (match1 || match2) {
    const int slot = match1 ? 1 : 2;
    const uint32_t minuteKey = (local.tm_year * 366UL + local.tm_yday) * 1440UL + hr * 60 + mn;
    uint32_t& lastMinute = lastScheduleMinute[zone][slot - 1];
    if (lastMinute == minuteKey) return false;
    lastMinute = minuteKey;
    // Preserve an earlier queued slot and never reset a running valve's timer.
    if (pendingStart[zone] || zoneActive[zone]) return false;
    lastStartSlot[zone] = slot;
    if (noWaterPeriodActiveNow()) {
      cancelStart(zone, "NO WATERING", false);
      return false;
    }
    unsigned long base = durationForSlot(zone, lastStartSlot[zone]);
    if (base == 0) return false;
    if (!smartRunTime2Allowed(lastStartSlot[zone])) {
      logEvent(zone, "CANCELLED", "TEMP", true);
      return false;
    }
    unsigned long adjusted = smartWateringDurationForSlot(zone, lastStartSlot[zone]);
    if (adjusted == 0) {
      logEvent(zone, "CANCELLED", "SMART", true);
      return false;
    }
    return true;
  }
  return false;
}

bool hasDurationCompleted(int zone) {
  unsigned long elapsed=(millis()-zoneStartMs[zone])/1000;
  unsigned long total = zoneRunTotalSec[zone];
  if (total == 0) total = durationForSlot(zone, 1);
  return (elapsed >= total);
}

void turnOnZone(int z) {
  if (z < 0 || z >= (int)zonesCount || z >= (int)MAX_ZONES) return;

  checkWindRain();
  Serial.printf("[VALVE] Request ON Z%d rain=%d wind=%d blocked=%d\n",
                z+1, rainActive?1:0, windActive?1:0, isBlockedNow()?1:0);

  if (noWaterPeriodActiveNow()) { cancelStart(z, "NO WATERING", false); return; }
  if (isBlockedNow())  { cancelStart(z, "BLOCKED", false); return; }
  if (rainActive)      { cancelStart(z, "RAIN",    true ); return; }
  if (!smartRunTime2Allowed(lastStartSlot[z])) { cancelStart(z, "TEMP", true); return; }
  if (windBlocksZone(z)) { pendingStart[z] = true; logEvent(z, "QUEUED", "WIND", false); return; }

  const bool usePcf = useExpanderForZone(z);
  if (!usePcf) {
    int pin = zonePins[z];
    if (!isValidOutputPin(pin)) {
      Serial.printf("[VALVE] Z%d has no GPIO pin assigned; skipping\n", z+1);
      cancelStart(z, "NO_PIN", false);
      return;
    }
  }

  bool anyOn = false;
  for (int i = 0; i < (int)zonesCount; i++) {
    if (zoneActive[i]) { anyOn = true; break; }
  }
  if (!runZonesConcurrent && anyOn) {
    pendingStart[z] = true;
    logEvent(z, "QUEUED", "ACTIVE RUN", false);
    return;
  }

  unsigned long total = smartWateringDurationForSlot(z, lastStartSlot[z]);
  if (total == 0 && lastStartSlot[z] != 2) total = smartWateringDurationForSlot(z, 1);
  if (total == 0) { cancelStart(z, "SMART", true); return; }
  zoneStartMs[z] = millis();
  zoneActive[z] = true;
  zoneStartedManual[z] = false;
  zoneRunTotalSec[z] = total;
  const char* src = "None";
  bool mainsOn=false, tankOn=false;
  chooseWaterSource(src, mainsOn, tankOn);
  gpioPowerSupplyWrite(true);

  if (!usePcf) {
  // Use config for active level
  gpioZoneWrite(z, true);   // ON

  setWaterSourceRelays(mainsOn, tankOn);
} else {
    // PCF8574 path unchanged (still active-LOW via expander)
    pcfOut.digitalWrite(PCH[z], LOW); // active-LOW
    setWaterSourceRelays(mainsOn, tankOn);
  }

  logEvent(z, "START", src, false);

  g_forceHomeReset = true;
  g_forceRunReset = true;
  lastScreenRefresh = 0; // loop() renders the new state after control work.
}

void turnOffZone(int z) {
  if (z < 0 || z >= (int)zonesCount || z >= (int)MAX_ZONES) return;
  Serial.printf("[VALVE] Request OFF Z%d\n", z+1);
  const char* src = "None";
  bool mainsOn=false, tankOn=false;
  chooseWaterSource(src, mainsOn, tankOn);

  bool wasDelayed = rainActive || windBlocksZone(z) || isPausedNow() ||
                    !systemMasterEnabled ||
                    (rainCooldownUntilEpoch > time(nullptr));

  const bool usePcf = useExpanderForZone(z);

  if (!usePcf) {
  // OFF everything in fallback according to config
  gpioZoneWrite(z, false);       // OFF
} else {
    // PCF8574 path unchanged
    pcfOut.digitalWrite(PCH[z], HIGH);
  }

  logEvent(z, "STOPPED", zoneStartedManual[z] ? "MANUAL" : (noWaterPeriodActiveNow() ? "NO WATERING" : src), wasDelayed);
  zoneActive[z] = false;
  zoneStartedManual[z] = false;
  zoneRunTotalSec[z] = 0;

  bool anyStillOn = anyZoneActive();
  if (anyStillOn) {
    setWaterSourceRelays(mainsOn, tankOn);
  } else {
    setWaterSourceRelays(false, false);
  }

  g_forceHomeReset = true;
  g_forceRunReset = true;
  lastScreenRefresh = 0; // loop() renders the new state after control work.
}

bool turnOnValveManual(int z, String* error) {
  if (z < 0 || z >= (int)zonesCount || z >= (int)MAX_ZONES) {
    if (error) *error = "Invalid zone";
    return false;
  }
  if (zoneActive[z]) return true;

  const bool usePcf = useExpanderForZone(z);
  if (!usePcf) {
    int pin = zonePins[z];
    if (!isValidOutputPin(pin)) {
      Serial.printf("[VALVE] Z%d has no GPIO pin assigned; skipping manual start\n", z+1);
      cancelStart(z, "NO_PIN", false);
      showManualSelection();
      if (error) *error = "Zone has no valid output GPIO";
      return false;
    }
  }

  // Respect run mode overlap rules
  for (int i = 0; i < (int)zonesCount; i++) {
    if (zoneActive[i]) {
      if (!runZonesConcurrent) {
        manualSelectedZone = i;
        Serial.printf("[VALVE] Manual start blocked: Z%d is already running\n", i + 1);
        showManualSelection();
        if (error) *error = "Another zone is already running";
        return false;
      }
      break; // concurrent: allow additional zone
    }
  }

  const unsigned long baseDuration = durationForSlot(z, 1);
  if (baseDuration == 0) {
    Serial.printf("[VALVE] Manual start blocked: Z%d duration is 0\n", z + 1);
    cancelStart(z, "NO_DURATION", false);
    showManualSelection();
    if (error) *error = "Zone duration is 0. Save a non-zero duration before manual start.";
    return false;
  }
  unsigned long total = smartWateringDurationForSlot(z, 1);
  if (total == 0) {
    cancelStart(z, "SMART", true);
    showManualSelection();
    if (error) *error = "Smart Watering reduced the zone duration to 0 seconds";
    return false;
  }
  pendingStart[z] = false;
  lastStartSlot[z] = 1;
  zoneStartMs[z] = millis();
  zoneActive[z] = true;
  zoneStartedManual[z] = true;
  zoneRunTotalSec[z] = total;
  const char* src = "None";
  bool mainsOn=false, tankOn=false;
  chooseWaterSource(src, mainsOn, tankOn);
  gpioPowerSupplyWrite(true);

  if (!usePcf) {
  gpioZoneWrite(z, true);   // ON

  setWaterSourceRelays(mainsOn, tankOn);
} else {
    // PCF8574 path unchanged
    pcfOut.digitalWrite(PCH[z], LOW);
    setWaterSourceRelays(mainsOn, tankOn);
  }

  logEvent(z, "START", "MANUAL", false);
  manualScreenUntilMs = 0;  // leave zone-select overlay immediately
  g_forceManualReset = true;
  g_forceRunReset = true;
  lastScreenRefresh = 0;
  if (displayEnabled && displayUseTft) {
    tftRefreshAndFillScreen(C_BG);
    updateLCDForZone(z);
  } else {
    HomeScreen();
  }
  return true;
}

void turnOffValveManual(int z) {
  if (z < 0 || z >= (int)zonesCount || z >= (int)MAX_ZONES) return;
  cancelQueuedStart(z);
  if (!zoneActive[z]) return;

  const bool usePcf = useExpanderForZone(z);
  const char* src="None";
  bool mainsOn=false, tankOn=false;
  chooseWaterSource(src, mainsOn, tankOn);

  // Turn this zone OFF
  if (!usePcf) {
    // Use configured polarity for GPIO fallback
    gpioZoneWrite(z, false);          // OFF
  } else {
    // PCF8574 path: keep active-LOW semantics (HIGH = OFF)
    pcfOut.digitalWrite(PCH[z], HIGH);
  }

  logEvent(z, "STOPPED", "MANUAL", false);

  zoneActive[z] = false;
  zoneStartedManual[z] = false;
  zoneRunTotalSec[z] = 0;

  bool anyStillOn = false;
  for (int i = 0; i < (int)zonesCount; i++) {
    if (zoneActive[i]) {
      anyStillOn = true;
      break;
    }
  }

  if (anyStillOn) {
    setWaterSourceRelays(mainsOn, tankOn);
  } else {
    setWaterSourceRelays(false, false);   // mains OFF, tank OFF
  }

  // Manual OFF path should also force a clean visual transition.
  const bool manualOverlayActive =
    (manualScreenUntilMs != 0 && (int32_t)(manualScreenUntilMs - millis()) > 0);

  if (displayEnabled && displayUseTft) {
    tftRefreshAndFillScreen(C_BG);
    g_forceRunReset = true;
    if (!manualOverlayActive) g_forceHomeReset = true;
  } else if (displayEnabled) {
    display.clearDisplay();
    display.display();
  }

  lastScreenRefresh = 0; // repaint immediately on next loop cycle
  if (manualOverlayActive) drawManualSelection();
  else HomeScreen();
}

// ---------- Next Water (queue-first) ----------
static NextWaterInfo computeNextWatering() {
  NextWaterInfo best{0, -1, 0};

  for (int z=0; z<(int)zonesCount; ++z) {
    if (pendingStart[z]) {
      best.epoch = time(nullptr);
      best.zone  = z;
      best.durSec = (uint32_t)smartWateringDurationForSlot(z, lastStartSlot[z]);
      return best;
    }
  }

  time_t now = time(nullptr);
  struct tm base; localtime_r(&now, &base);

  auto consider = [&](int z, int hr, int mn, bool enabled, int slot) {
    if (!enabled) return;
    unsigned long tot = smartWateringDurationForSlot(z, slot);
    if (tot == 0) return;

    struct tm cand = base;
    cand.tm_sec  = 0;
    cand.tm_hour = hr;
    cand.tm_min  = mn;

    time_t t = mktime(&cand);
    if (t <= now) t += 24*60*60;

    for (int k = 0; k < 8; ++k) {
      struct tm tmp; localtime_r(&t, &tmp);
      int wd = tmp.tm_wday;
      if (days[z][wd]) {
        if (best.zone < 0 || t < best.epoch) {
          best.epoch = t;
          best.zone  = z;
          best.durSec = (uint32_t)tot;
        }
        return;
      }
      t += 24*60*60;
    }
  };

  for (int z=0; z<(int)zonesCount; ++z) {
    consider(z, startHour[z],  startMin[z],  true, 1);
    consider(z, startHour2[z], startMin2[z], enableStartTime2[z], 2);
  }
  return best;
}

// Main Page
void handleRoot() {
  HttpScope _scope;  // NEW: mark that we're in an HTTP handler so no blocking fetches

  // --- Precompute state / snapshots ---
  checkWindRain();

  time_t now = time(nullptr);
  struct tm* ti = localtime(&now);
  char timeStr[9], dateStr[11], heroDateStr[40];
  if (ti) {
    strftime(timeStr, sizeof(timeStr), "%H:%M:%S", ti);
    strftime(dateStr, sizeof(dateStr), "%d/%m/%Y", ti);
    strftime(heroDateStr, sizeof(heroDateStr), "%A, %d %B %Y", ti);
  } else {
    snprintf(timeStr, sizeof(timeStr), "--:--:--");
    snprintf(dateStr, sizeof(dateStr), "--/--/----");
    snprintf(heroDateStr, sizeof(heroDateStr), "Date unavailable");
  }

  // Page rendering uses the last completed weather snapshot.

  // Safe reads from decoded snapshot
  float temp = temperatureForDisplay(curTempC);
  float hum = (curHumidityPct >= 0) ? (float)curHumidityPct : NAN;
  float ws = curWindMs;
  float feels = temperatureForDisplay(curFeelsC);
  String windDir = formatWindDirection(curWindDirDeg);
  float windDirDeg = normalizeDegrees360(curWindDirDeg);
  int wcode = curWeatherCode;
  String cond = (wcode >= 0) ? String(meteoCodeToDesc(wcode)) : String("-");
  if (cond == "") cond = "-";
  String cityName = meteoLocationLabel();
  if (cityName == "") cityName = "-";

  const int    tankPct   = tankPercent();
  String skipReason;
  const float globalSmartFactor = smartFactorForZone(-1, &skipReason);
  const int    globalRuntimePct = smartWateringEnabled ? (int)lroundf(globalSmartFactor * 100.0f) : 100;
  const int    rssi      = WiFi.RSSI();
  const String rssiLabel = wifiSignalQuality(rssi);
  const String causeText = rainDelayCauseText();
  const bool   pausedNow = isPausedNow();
  int activeZoneCount = 0;
  for (int i = 0; i < (int)zonesCount; ++i) {
    if (zoneActive[i]) activeZoneCount++;
  }
  NextWaterInfo nextWater = computeNextWatering();
  char nextWaterTime[6] = "--:--";
  char nextWaterDay[20] = "--";
  String nextWaterLabel = String("--");
  const bool rainDelayBlockingNow = isRainDelayBlockingNow();
  String nextWaterSub = rainDelayBlockingNow ? String("Waiting for rain delay to clear") : String("No queued run");
  if (nextWater.epoch > 0 && nextWater.zone >= 0 && nextWater.zone < (int)zonesCount) {
    struct tm nextTm;
    localtime_r(&nextWater.epoch, &nextTm);
    strftime(nextWaterTime, sizeof(nextWaterTime), "%H:%M", &nextTm);
    if (ti) {
      struct tm todayTm = *ti;
      todayTm.tm_hour = 0; todayTm.tm_min = 0; todayTm.tm_sec = 0;
      struct tm nextDayTm = nextTm;
      nextDayTm.tm_hour = 0; nextDayTm.tm_min = 0; nextDayTm.tm_sec = 0;
      time_t todayEpoch = mktime(&todayTm);
      time_t targetEpoch = mktime(&nextDayTm);
      long dayDiff = (todayEpoch > 0 && targetEpoch > 0) ? (long)((targetEpoch - todayEpoch) / 86400L) : 9999L;
      if (dayDiff == 0) {
        strncpy(nextWaterDay, "Today", sizeof(nextWaterDay));
        nextWaterDay[sizeof(nextWaterDay) - 1] = '\0';
      } else if (dayDiff == 1) {
        strncpy(nextWaterDay, "Tomorrow", sizeof(nextWaterDay));
        nextWaterDay[sizeof(nextWaterDay) - 1] = '\0';
      } else {
        strftime(nextWaterDay, sizeof(nextWaterDay), "%a %d %b", &nextTm);
      }
    } else {
      strftime(nextWaterDay, sizeof(nextWaterDay), "%a %d %b", &nextTm);
    }
    nextWaterLabel = String(nextWaterDay) + String(" ") + String(nextWaterTime);
    nextWaterSub = zoneNames[nextWater.zone];
    if (nextWater.durSec > 0) {
      char durBuf[16];
      fmtMMSS(durBuf, sizeof(durBuf), nextWater.durSec);
      nextWaterSub += " - ";
      nextWaterSub += durBuf;
    }
  }
  if (!systemMasterEnabled) {
    nextWaterLabel = String("Master off");
    nextWaterSub = String("Automation blocked");
  }
  String heroSystemValue = pausedNow ? String("Paused")
                          : (systemMasterEnabled ? String("Master On") : String("Master Off"));
  String heroSystemSub = pausedNow ? String("Schedules are temporarily suspended")
                        : (systemMasterEnabled
                           ? (activeZoneCount > 0
                              ? String(activeZoneCount) + String(activeZoneCount == 1 ? " zone running" : " zones running")
                              : String("Automation ready"))
                           : String("Automation blocked"));
  String heroWeatherValue = isnan(temp) ? String("--") : String(temp, 1) + " " + temperatureUnitChar();

  // --- HTML ---
  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open Home. Please retry.");
    return;
  }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  auto flush = [&](){ html.flush(); };
  html += F("<!doctype html><html lang='en' data-theme='light'><head>");
  html += F("<meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>");
  html += F("<meta name='theme-color' content='#1e40af'><meta name='color-scheme' content='light dark'>");
  html += F("<title>ESP32 Irrigation</title>");
  html += F("<link rel='stylesheet' href='" UI_HOME_URL "' ></head><body>");


  flush();

  // --- Nav ---
  html += F("<div class='nav'><div class='in'>");
  html += F("<div class='brand'><span class='dot'></span><div class='brand-copy'><span class='brand-title'>ESP32 Irrigation</span><span class='brand-sub'>Weather-aware watering control</span></div></div>");
  html += F("<div class='meta'>");
  html += F("<span class='pill' id='clock'>"); html += timeStr; html += F("</span>");
  html += F("<span class='pill'>"); html += dateStr; html += F("</span>");
  html += F("<span class='pill'>"); html += ((ti && ti->tm_isdst>0) ? "DST" : "STD"); html += F("</span>");
  html += F("<span class='pill' title='Firmware version'>FW v"); html += kFirmwareVersion; html += F("</span>");
  html += F("<span class='pill' title='IP ");
  html += WiFi.localIP().toString();
  html += F("'>espirrigation.local</span>");
  html += F("<button id='btn-master' class='pill' style='cursor:pointer;border:none' aria-pressed='");
  html += (systemMasterEnabled ? "true" : "false");
  html += F("' title='Toggle master enable/disable'>Master: <b id='master-state'>");
  html += (systemMasterEnabled ? "On" : "Off");
  html += F("</b></button>");
  html += F("<button id='themeBtn' class='btn-ghost' title='Toggle theme'>Theme</button>");
  html += F("</div></div></div>");

  html += F(R"WEB(<div id="staleStatus" hidden role="status" style="background:#fff1d6;color:#713b08;padding:10px;text-align:center">Controller unavailable. Readings may be out of date. Retrying…</div>
<div id="actionError" hidden role="alert" style="position:fixed;bottom:14px;left:5%;width:90%;z-index:9999;padding:12px;border-radius:10px;background:#8b2133;color:white"><button type="button" onclick="this.parentElement.hidden=true" style="float:right">Dismiss</button><span></span></div>)WEB");
  // --- Compact dashboard header ---
  html += F("<div class='wrap'><section class='card dash-head'><div class='dash-head-top'><div class='dash-head-copy'><div class='section-kicker'>Dashboard</div><h1 class='dash-head-title'>ESP32 Irrigation</h1><div class='dash-head-context'><span id='heroDate'>");
  html += heroDateStr;
  html += F("</span><span>Local time <strong id='upChip'>");
  html += timeStr;
  html += F("</strong></span><a id='meteoLink' href='https://open-meteo.com/en/docs?latitude=-35.1076&longitude=138.5573' target='_blank' rel='noopener'>Location <strong id='cityName'>");
  html += cityName;
  html += F("</strong></a></div></div><div class='dash-head-actions'><a class='btn' href='/setup'>Setup</a><a class='btn btn-secondary' href='/events'>Events</a><a class='btn btn-secondary' href='/diagnostics'>Diagnostics</a></div></div><div class='dash-metrics'>");
  html += F("<div class='dash-metric'><span class='dash-metric-k'>System</span><span class='dash-metric-v' id='heroMasterState'>");
  html += heroSystemValue;
  html += F("</span><span class='dash-metric-sub' id='heroMasterSub'>");
  html += heroSystemSub;
  html += F("</span></div>");
  html += F("<div class='dash-metric'><span class='dash-metric-k'>Tank Reserve</span><span class='dash-metric-v' id='heroTankValue'>");
  html += String(tankPct);
  html += F("%</span><span class='dash-metric-sub' id='heroTankSub'>");
  html += sourceModeText();
  html += F("</span></div>");
  html += F("<div class='dash-metric'><span class='dash-metric-k'>Global runtime</span><span class='dash-metric-v' id='heroSmartFactorValue'>");
  html += String(globalRuntimePct);
  html += F("%</span><span class='dash-metric-sub' id='heroSmartFactorSub'>");
  if (skipReason.length()) html += skipReason;
  else html += smartWateringEnabled ? F("Smart Watering on") : F("Smart Watering off");
  html += F("</span></div>");
  html += F("<div class='dash-metric'><span class='dash-metric-k'>Next Start</span><span class='dash-metric-v' id='heroNextValue'>");
  html += nextWaterLabel;
  html += F("</span><span class='dash-metric-sub' id='heroNextSub'>");
  html += nextWaterSub;
  html += F("</span></div>");
  html += F("<div class='dash-metric'><span class='dash-metric-k'>Weather</span><span class='dash-metric-v dash-metric-weather'><span id='heroWeatherValue'>");
  html += heroWeatherValue;
  html += F("</span><span id='heroWeatherTrend' style='font-weight:900;'>&rarr;</span></span><span class='dash-metric-sub' id='heroWeatherSub'>");
  html += cond;
  html += F("</span></div>");
  html += F("</div></section></div>");

  // --- Summary cards ---
  html += F("<div class='wrap section-block' id='summary-section'><div class='section-head collapsible-section-head'><div class='section-head-copy'><div class='section-kicker'>Conditions</div><p class='section-summary'>Weather, delays and upcoming watering.</p></div>");
  html += F("<button class='btn btn-secondary collapse-toggle' type='button' id='summaryToggle' aria-controls='summaryBody' aria-expanded='false'>Show details</button></div>");
  html += F("<div id='summaryBody' class='glass section summary-shell' style='display:none'><div class='grid summary-grid'>");

  html += F("<div class='card summary-card weather-card'><h3><span class='summary-heading-icon' aria-hidden='true'>&#9728;</span><span class='summary-heading-copy'><span class='summary-heading-k'>Live conditions</span>Current Weather</span></h3><div class='summary-metric-grid'>");
  html += F("<div class='metric-tile'><span class='metric-k'>Temperature</span><div class='metric-v big-metric'><span id='tempChip'>");
  html += (isnan(temp) ? String("--") : String(temp,1)+" "+temperatureUnitChar());
  html += F("</span> <span id='tempTrend' style='font-weight:900;'>&rarr;</span></div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Feels Like</span><div class='metric-v' id='feelsChip'>");
  html += (isnan(feels) ? String("--") : String(feels,1)+" "+temperatureUnitChar());
  html += F("</div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Humidity</span><div class='metric-v' id='humChip'>");
  html += (isnan(hum) ? String("--") : String((int)hum)+" %");
  html += F("</div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Wind</span><div class='metric-v' id='windChip'>");
  html += (isnan(ws) ? String("--") : String(ws,1)+" m/s");
  html += F("</div></div>");
  html += F("</div><div class='summary-metric-grid metric-pair weather-outlook'>");
  html += F("<div class='metric-tile condition-tile'><span class='metric-k'>Condition</span><div class='condition-wrap'><div id='condIcon' class='weather-icon wi-unknown' aria-hidden='true'><span class='wi-main'></span><span class='wi-extra'></span></div><div class='metric-v' id='cond'>");
  html += cond.length() ? cond : String("--");
  html += F("</div></div></div>");
  html += F("<div class='metric-tile forecast-rain-tile'><span class='metric-k'>Forecasted Rain</span><div class='metric-v' id='forecastRainChip'>");
  html += (lastForecastUpdate && isfinite(rainNext24h_mm)) ? String(rainNext24h_mm, 1) + " mm" : String("--");
  html += F("</div><span class='metric-k'>Next 24 hours</span></div>");
  html += F("<div class='metric-tile wind-dir-tile'><span class='metric-k'>Wind Direction</span><div class='wind-compass-wrap'><div id='windCompass' class='wind-compass ");
  html += isfinite(windDirDeg) ? "" : "is-empty";
  html += F("' style='--dir:");
  html += isfinite(windDirDeg) ? String(windDirDeg, 0) : String(0);
  html += F("deg'><span class='cardinal n'>N</span><span class='cardinal e'>E</span><span class='cardinal s'>S</span><span class='cardinal w'>W</span><span class='wind-needle'></span><span class='wind-center'></span></div><div class='metric-v wind-dir-text' id='windDirChip'>");
  html += windDir;
  html += F("</div></div></div></div>");
  html += F("<div class='summary-subhead'>Today</div><div class='summary-metric-grid'>");
  html += F("<div class='metric-tile'><span class='metric-k'>Low / High</span><div class='metric-split'>");
  html += F("<div class='metric-split-item'><div class='metric-v'><span id='tmin'>---</span><span class='metric-unit'>"); html += temperatureUnitChar(); html += F("</span></div></div>");
  html += F("<div class='metric-split-item'><div class='metric-v'><span id='tmax'>---</span><span class='metric-unit'>"); html += temperatureUnitChar(); html += F("</span></div></div>");
  html += F("</div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Pressure</span><div class='metric-v pressure-value'><span><span id='press'>--</span><span class='metric-unit'>hPa</span></span><span id='pressTrend' class='pressure-trend' aria-label='Pressure trend'></span></div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Day Length</span><div class='metric-v' id='dayLength'>--</div><span class='metric-k'>Today</span></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Daily Change</span><div class='metric-v' id='daylightChange'>--</div><span class='metric-k' id='daylightChangeHint'>Compared with yesterday</span></div></div></div>");

  // Delays + Next Water
  html += F("<div class='card summary-card next-card'><h3><span class='summary-heading-icon' aria-hidden='true'>&#9201;</span><span class='summary-heading-copy'><span class='summary-heading-k'>Automation outlook</span>Delays & Next Water</span></h3><div class='summary-meta status-pills'>");
  html += F("<div id='rainBadge' class='badge "); html += (rainDelayBlockingNow ? "b-bad" : "b-ok"); html += F("'>Rain: <b>");
  html += (rainDelayBlockingNow ? causeText : String("Off")); html += F("</b></div>");
  html += F("<div id='windBadge' class='badge "); html += (windActive ? "b-warn" : "b-ok"); html += F("'>Wind: <b>");
  html += (windActive?"Active":"Off"); html += F("</b></div></div>");
  html += F("<div class='summary-metric-grid'>");
  html += F("<div class='metric-tile metric-wide delay-cause-tile'><span class='metric-k'>Rain delay</span><div class='metric-v' id='rainCauseBadge'>"); html += causeText; html += F("</div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Rain 1h</span><div class='metric-v'><span id='acc1h'>--</span><span class='metric-unit'>mm</span></div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Rain 24h</span><div class='metric-v'><span id='acc24'>--</span><span class='metric-unit'>mm</span></div></div>");
  html += F("<div class='metric-tile metric-wide'><span class='metric-k'>Zone & Start</span><div class='metric-v' id='nwTime'>");
  html += nextWaterLabel;
  html += F("</div><div class='summary-support'>Zone <span id='nwZone'>--</span></div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>ETA</span><div class='metric-v' id='nwETA'>--</div></div>");
  html += F("<div class='metric-tile'><span class='metric-k'>Duration</span><div class='metric-v' id='nwDur'>--</div></div>");
  {
    const float smartFactorNow = globalSmartFactor;
    const int smartPctNow = smartWateringEnabled ? (int)lroundf(smartFactorNow * 100.0f) : 100;
    const int moisturePctNow = moisturePercent();
    html += F("</div><div class='summary-note");
    if (!smartWateringEnabled) html += F(" is-disabled");
    html += F("' id='smartNote'><strong>Smart Watering Status:</strong> <span id='smartStatusText'>");
    html += smartWateringEnabled ? F("Enabled") : F("Disabled");
    html += F("</span><br><strong>Global Runtime Factor:</strong> <span id='smartFactorText'>");
    html += String(smartPctNow);
    html += F("%</span><span id='smartSkipText'>");
    if (smartWateringEnabled && smartFactorNow <= 0.0f) {
      html += F(" &middot; Skipped by global rules &middot; ");
      html += skipReason;
    }
    html += F("</span><br><strong>Ground Moisture:</strong> <span id='smartMoistureText'>");
    if (!moistureProbeEnabled) {
      html += F("Disabled");
    } else if (moisturePctNow < 0) {
      html += F("No valid reading");
    } else {
      html += String(moisturePctNow);
      if (moistureUseMeteo) {
        html += F("% (Moisture from last rain)");
      } else {
        html += F("% wet, skip at ");
        html += String(moistureSkipThresholdPct);
        html += F("%");
      }
    }
    html += F("</span><span class='smart-extra'><br><strong>Applies To:</strong> Scheduled and manual runs.</span></div></div>");
  }
  html += F("</div></div></div>"); // end grid / summary shell / wrap
  flush();

  // ---------- Schedules (collapsible) ----------
  static const char* DLBL[7] = {"Sun","Mon","Tue","Wed","Thu","Fri","Sat"};
  auto pad2 = [](int v) -> String {
    if (v < 0) v = 0;
    if (v < 10) {
      char b[3];
      snprintf(b, sizeof(b), "0%d", v);
      return String(b);
    }
    return String(v);
  };
  html += F("<div class='wrap section-block' id='schedules-section'><div class='section-head'><div><div class='section-kicker'>Scheduling</div></div>");
  html += F("<p class='section-note'></p></div>");
  html += F("<div class='card sched sched-shell'><div class='sched-top'><div class='sched-top-copy'><div class='section-kicker'>Planner</div><h3>Schedules</h3><p>Set watering days, start times and run duration for each zone.</p></div>");
  html += F("<div class='sched-tools'><button class='btn btn-secondary collapse-toggle' type='button' id='schedToggle' aria-controls='schedBody' aria-expanded='false'>Edit schedules</button><button class='btn' id='btn-save-all' title='Save all zone schedules'>Save All</button></div></div>");
  html += F("<div id='schedBody' class='sched-ctr sched-body' style='display:none'>");
  html += F("<div class='sched-grid'>");

  for (int z=0; z<(int)zonesCount; ++z) {
    html += F("<div class='sched-card'><h4><span class='sched-badge'>Z");
    html += String(z + 1);
    html += F("</span> ");
    html += zoneNames[z];
    html += F("</h4><form method='POST' action='/submit'>");
    html += F("<input type='hidden' name='onlyZone' value='"); html += String(z); html += F("'>");

    // Name
    html += F("<div class='rowx'><label>Name</label><div class='field'>");
    html += F("<input class='in' type='text' name='zoneName"); html += String(z);
    html += F("' value='"); html += zoneNames[z]; html += F("' maxlength='32' style='flex:1;min-width:200px'>");
    html += F("</div></div>");

    // Start 1
    html += F("<div class='rowx'><label>Start Time 1 -</label><div class='field inline'>");
    html += F("<div class='time-spin' data-time-spin>");
    html += F("<input type='hidden' name='startHour"); html += String(z);
    html += F("' value='"); html += pad2(startHour[z]); html += F("'>");
    html += F("<input type='hidden' name='startMin"); html += String(z);
    html += F("' value='"); html += pad2(startMin[z]); html += F("'>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='hour' title='Hour'>12</button><button class='time-btn time-arrow' type='button' data-part='hour' data-dir='1' title='Hour up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='hour' data-dir='-1' title='Hour down'>&#9660;</button></div>");
    html += F("<span class='time-colon'>:</span>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='min' title='Minute'>00</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='1' title='Minute up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='-1' title='Minute down'>&#9660;</button></div>");
    html += F("<button class='time-btn time-ampm' type='button' data-role='ampm' title='Toggle AM/PM'>AM</button></div>");
    html += F("</div></div>");

    // Start 2 (hide inputs unless enabled)
    html += F("<div class='rowx'><label>Start Time 2 -</label><div class='field inline'>");
    html += F("<span id='start2fields"); html += String(z); html += F("' style='display:");
    html += (enableStartTime2[z] ? "inline-flex" : "none");
    html += F(";align-items:center;gap:8px'>");
    html += F("<div class='time-spin' data-time-spin>");
    html += F("<input type='hidden' name='startHour2"); html += String(z);
    html += F("' value='"); html += pad2(startHour2[z]); html += F("'>");
    html += F("<input type='hidden' name='startMin2"); html += String(z);
    html += F("' value='"); html += pad2(startMin2[z]); html += F("'>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='hour' title='Hour'>12</button><button class='time-btn time-arrow' type='button' data-part='hour' data-dir='1' title='Hour up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='hour' data-dir='-1' title='Hour down'>&#9660;</button></div>");
    html += F("<span class='time-colon'>:</span>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='min' title='Minute'>00</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='1' title='Minute up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='-1' title='Minute down'>&#9660;</button></div>");
    html += F("<button class='time-btn time-ampm' type='button' data-role='ampm' title='Toggle AM/PM'>AM</button></div>");
    html += F("</span>");
    html += F("<label class='toggle-inline'><input type='checkbox' name='enableStartTime2");
    html += String(z); html += F("' "); html += (enableStartTime2[z] ? "checked" : "");
    html += F("> Enable</label></div></div>");

    // Duration
    html += F("<div class='rowx'><label>Run Time 1 -</label><div class='field inline'>");
    html += F("<div class='time-spin duration-spin' data-duration-spin>");
    html += F("<input type='hidden' name='durationMin"); html += String(z);
    html += F("' value='"); html += String(durationMin[z]); html += F("'>");
    html += F("<input type='hidden' name='durationSec"); html += String(z);
    html += F("' value='"); html += pad2(durationSec[z]); html += F("'>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='dmin' title='Minutes'>0</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='1' title='Minutes up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='-1' title='Minutes down'>&#9660;</button></div><span class='duration-unit'>min</span>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='dsec' title='Seconds'>00</button><button class='time-btn time-arrow' type='button' data-part='sec' data-dir='1' title='Seconds up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='sec' data-dir='-1' title='Seconds down'>&#9660;</button></div><span class='duration-unit'>sec</span></div>");
    html += F("</div></div>");

    // Duration 2 (used when Start 2 fires)
    html += F("<div class='rowx dur2row' id='dur2row"); html += String(z); html += F("' style='display:");
    html += (enableStartTime2[z] ? "grid" : "none");
    html += F("'><label>Run Time 2 -</label><div class='field inline'>");
    html += F("<div class='time-spin duration-spin' data-duration-spin>");
    html += F("<input type='hidden' name='duration2Min"); html += String(z);
    html += F("' value='"); html += String(duration2Min[z]); html += F("'>");
    html += F("<input type='hidden' name='duration2Sec"); html += String(z);
    html += F("' value='"); html += pad2(duration2Sec[z]); html += F("'>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='dmin' title='Minutes'>0</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='1' title='Minutes up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='min' data-dir='-1' title='Minutes down'>&#9660;</button></div><span class='duration-unit'>min</span>");
    html += F("<div class='time-part'><button class='time-btn time-val' type='button' data-role='dsec' title='Seconds'>00</button><button class='time-btn time-arrow' type='button' data-part='sec' data-dir='1' title='Seconds up'>&#9650;</button><button class='time-btn time-arrow' type='button' data-part='sec' data-dir='-1' title='Seconds down'>&#9660;</button></div><span class='duration-unit'>sec</span></div>");
    html += F("</div></div>");

    // Days
    html += F("<div class='rowx'><label>Days</label><div class='days-grid'>");
    for (int d=0; d<7; ++d) {
      html += F("<label class='day'><input type='checkbox' name='day"); html += String(z); html += "_"; html += String(d);
      html += F("' "); html += (days[z][d] ? "checked" : ""); html += F("><span>"); html += DLBL[d]; html += F("</span></label>");
    }
    html += F("</div></div>");

    // Actions
    html += F("<div class='toolbar' style='align-items:flex-start;justify-content:space-between;gap:10px'><div style='flex:1;min-width:150px'><label class='toggle-inline'><input type='checkbox' name='zoneWindDelay");
    html += String(z); html += F("' "); html += (zoneWindDelayEnabled[z] ? "checked" : "");
    html += F("> Wind Delay</label><small style='display:block;margin-top:6px'>Pauses watering until windspeed is below threshold set in <strong>Setup</strong>.</small></div><button class='btn' style='flex-shrink:0;margin-left:auto' type='submit'>Save Zone</button></div>");
    html += F("</form></div>");
    flush();
  }

  html += F("</div>"); // .sched-grid
  html += F("<div class='sched-tools' style='justify-content:flex-end;margin-top:14px'><button class='btn' id='btn-save-all-bottom' type='button' title='Save all zone schedules'>Save All</button></div>");
  html += F("</div></div></div>"); // #schedBody, .card.sched, .wrap
  flush();

  // --- Live Zones ---
  html += F("<div class='wrap section-block' id='zones-section'><div class='section-head'><div><div class='section-kicker'>Live Control</div></div>");
  html += F("<p class='section-note'></p></div>");
  html += F("<div class='card zones-shell'>");

  html += F("<div class='zone-list-head'><h3>Zone controls</h3></div>");
  html += F("<div class='zone-list'>");

  for (int z = 0; z < (int)zonesCount; z++) {
    unsigned long total = zoneRunTotalSec[z];
    if (total == 0) total = durationForSlot(z, 1);
    unsigned long rem = total;
    if (zoneActive[z]) {
      unsigned long elapsed = (millis() - zoneStartMs[z]) / 1000UL;
      rem = (elapsed < total ? total - elapsed : 0);
    }

    char valueBuf[16];
    fmtMMSS(valueBuf, sizeof(valueBuf), zoneActive[z] ? rem : total);

    html += F("<div class='zone-row ");
    html += (zoneActive[z] ? "is-active" : "");
    html += F("' id='zone-");
    html += String(z);
    html += F("-row'>");

    html += F("<div class='zone-row-main'><span class='zone-index'>Z");
    html += String(z + 1);
    html += F("</span><span id='zone-");
    html += String(z);
    html += F("-dot' class='zone-dot ");
    html += (zoneActive[z] ? "on" : "");
    html += F("'></span><div class='zone-row-copy'><div class='zone-row-name'>");
    html += zoneNames[z];
    html += F("</div><div class='zone-row-sub' id='zone-");
    html += String(z);
    html += F("-meta'>");
    html += (zoneActive[z] ? "Remaining" : "Run time");
    html += F("</div></div></div>");

    html += F("<div class='zone-row-status'><div id='zone-");
    html += String(z);
    html += F("-state' class='badge ");
    html += (zoneActive[z] ? "b-ok" : "");
    html += F("'>");
    html += (zoneActive[z] ? "Running" : "Ready");
    html += F("</div><div class='zone-row-rem' id='zone-");
    html += String(z);
    html += F("-rem'>");
    html += valueBuf;
    html += F("</div></div>");

    html += F("<div class='zone-row-actions'>");
    html += F("<button type='button' class='btn' id='zone-");
    html += String(z);
    html += F("-on' onclick='toggleZone(");
    html += String(z);
    html += F(",1)'");
    if (zoneActive[z]) html += F(" disabled");
    html += F(">On</button>");
    html += F("<button type='button' class='btn btn-danger' id='zone-");
    html += String(z);
    html += F("-off' onclick='toggleZone(");
    html += String(z);
    html += F(",0)'");
    if (!zoneActive[z]) html += F(" disabled");
    html += F(">Off</button>");
    html += F("</div>");

    html += F("</div>");
    flush();
  }

  html += F("</div></div></div>");
  flush();

  // --- System Controls ---
  html += F("<div class='wrap section-block controls-shell' id='controls-section'><div class='section-head'><div><div class='section-kicker'>Actions</div></div>");
  html += F("<p class='section-note'></p></div>");
  html += F("<div class='action-grid'>");
  html += F("<div class='card action-card'><div class='action-copy'><h3>Quick Actions</h3><p>Resume paused watering or restart the controller.</p></div><div class='toolbar'><button class='btn btn-secondary' id='btn-resume'>Resume</button><button class='btn btn-danger' id='rebootBtn'>Reboot</button></div></div>");
  html += F("<div class='card action-card'><div class='action-copy'><h3>Controller settings</h3><p>Change watering rules or review recent runs.</p></div><div class='toolbar'><a class='btn' href='/setup'>Open Setup</a><a class='btn btn-secondary' href='/events'>View Events</a></div></div>");
  html += F("</div></div>");
  flush();

  // --- JS ---
  html += F("<script>");
  html += F("function pad(n){return n<10?'0'+n:n;}");
  html += F("let _devEpoch=null; let _tickTimer=null; let _lastTemp=null; let _lastTempTrend='\\u2192'; let _wifiSeeded=false;");
  html += F("function startDeviceClock(seedSec){_devEpoch=seedSec;if(_tickTimer)clearInterval(_tickTimer);");
  html += F("const draw=()=>{if(_devEpoch==null)return; const d=new Date(_devEpoch*1000);");
  html += F("const h=pad(d.getHours()),m=pad(d.getMinutes()),s=pad(d.getSeconds());");
  html += F("const el=document.getElementById('clock'); if(el) el.textContent=h+':'+m+':'+s; _devEpoch++;};");
  html += F("draw(); _tickTimer=setInterval(draw,1000);} ");
  html += F("function fmtClock12(epoch, offsetMin){");
  html += F(" if(typeof epoch!=='number' || epoch<=0) return '--:--';");
  html += F(" const t=new Date((epoch + (offsetMin||0)*60)*1000);");
  html += F(" let h=t.getUTCHours(); const m=t.getUTCMinutes(); const s=t.getUTCSeconds();");
  html += F(" const am=(h>=12)?'PM':'AM'; h=h%12; if(h===0) h=12;");
  html += F(" return pad(h)+':'+pad(m)+':'+pad(s)+' '+am;");
  html += F("} ");
  html += F("function fmtDeviceDate(epoch,offsetMin){if(typeof epoch!=='number'||epoch<=0)return'Date unavailable';const t=new Date((epoch+(offsetMin||0)*60)*1000);const days=['Sunday','Monday','Tuesday','Wednesday','Thursday','Friday','Saturday'];const months=['January','February','March','April','May','June','July','August','September','October','November','December'];return days[t.getUTCDay()]+', '+pad(t.getUTCDate())+' '+months[t.getUTCMonth()]+' '+t.getUTCFullYear();}");
  html += F(R"WEB(
async function runCommand(url,body,element){
  const notice=document.getElementById('actionError');
  const timeout=new AbortController(),timer=setTimeout(()=>timeout.abort(),12000);
  if(element)element.disabled=true;
  try{
    const r=await fetch(url,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body,signal:timeout.signal});
    if(!r.ok)throw Error((await r.text()).slice(0,180)||'HTTP '+r.status);
    notice.hidden=true;
    if(url!='/submit')setTimeout(refreshStatus,200);
    return true;
  }catch(e){
    const action=url==='/submit'?'Schedule save':'Command';
    notice.querySelector('span').textContent=action+' not confirmed. '+(e.name==='AbortError'?'Request timed out. Check the controller.':e.message);
    notice.hidden=false;
    return false;
  }finally{clearTimeout(timer);if(element)element.disabled=false}
}
)WEB");
  html += F("function addRipple(e){const t=e.currentTarget; if(t.disabled) return; const rect=t.getBoundingClientRect();");
  html += F("const size=Math.max(rect.width,rect.height); const x=(e.clientX|| (rect.left+rect.width/2)) - rect.left - size/2;");
  html += F("const y=(e.clientY|| (rect.top+rect.height/2)) - rect.top - size/2;");
  html += F("const r=document.createElement('span'); r.className='ripple'; r.style.width=size+'px'; r.style.height=size+'px';");
  html += F("r.style.left=x+'px'; r.style.top=y+'px'; const old=t.querySelector('.ripple'); if(old) old.remove(); t.appendChild(r);");
  html += F("setTimeout(()=>{r.remove();},520);}");
  html += F("document.querySelectorAll('.btn,.btn-ghost,.pill').forEach(el=>{el.addEventListener('pointerdown',addRipple);});");
  html += F(R"WEB(
const pendingCommands=new Set();
async function toggleZone(z,on){
  const path='/valve/'+(on?'on/':'off/')+z;
  if(pendingCommands.has(path))return;
  pendingCommands.add(path);
  try{await runCommand(path,'')}finally{pendingCommands.delete(path)}
}
function bindAction(id,url,body){
  const button=document.getElementById(id);
  button?.addEventListener('click',()=>runCommand(url,body,button));
}
bindAction('btn-pause-24','/pause','sec=86400');
bindAction('btn-pause-7d','/pause','sec=604800');
bindAction('btn-resume','/resume','x=1');
const btnReboot=document.getElementById('rebootBtn');
btnReboot?.addEventListener('click',()=>{if(confirm('Reboot controller now?'))runCommand('/reboot','',btnReboot)});
const btnMaster=document.getElementById('btn-master');
btnMaster?.addEventListener('click',async()=>{
  const on=btnMaster.getAttribute('aria-pressed')!=='true';
  if(await runCommand('/master',on?'on=1':'',btnMaster)){
    btnMaster.setAttribute('aria-pressed',String(on));
    document.getElementById('master-state').textContent=on?'On':'Off';
  }
});
)WEB");

  // Theme
  html += F("function applyTheme(t){document.documentElement.setAttribute('data-theme',t==='dark'?'dark':'light');}");
  html += F("(function(){let saved=localStorage.getItem('theme');");
  html += F("if(saved!=='light'&&saved!=='dark'){saved=(window.matchMedia&&window.matchMedia('(prefers-color-scheme: dark)').matches)?'dark':'light';");
  html += F("localStorage.setItem('theme',saved);}applyTheme(saved);})();");
  html += F("document.getElementById('themeBtn')?.addEventListener('click',()=>{const cur=(document.documentElement.getAttribute('data-theme')==='dark')?'dark':'light';");
  html += F("const nxt=(cur==='dark')?'light':'dark';applyTheme(nxt);localStorage.setItem('theme',nxt);});");

  html += F("function toLocalHHMM(epoch){if(!epoch||epoch===0)return'--:--'; const d=new Date(epoch*1000); return pad(d.getHours())+':'+pad(d.getMinutes());}");
  html += F("function nextWaterDayLabel(epoch){if(!epoch||epoch===0)return'--'; const d=new Date(epoch*1000); const now=new Date();");
  html += F("const start=new Date(now.getFullYear(),now.getMonth(),now.getDate()); const target=new Date(d.getFullYear(),d.getMonth(),d.getDate());");
  html += F("const diff=Math.round((target-start)/86400000); if(diff===0) return 'Today'; if(diff===1) return 'Tomorrow';");
  html += F("return d.toLocaleDateString(undefined,{weekday:'short', day:'2-digit', month:'short'});}"); 
  html += F("function nextWaterStartLabel(epoch){if(!epoch||epoch===0)return'--'; return nextWaterDayLabel(epoch)+' '+toLocalHHMM(epoch);}");
  html += F("function fmtDurCompact(s){ if(!(s>0)) return '--'; const m=Math.floor(s/60), sec=s%60; return pad(m)+'m '+pad(sec)+'s'; }");
  html += F("function setWindCompass(deg){const c=document.getElementById('windCompass');if(!c)return;const n=Number(deg);const ok=Number.isFinite(n);c.classList.toggle('is-empty',!ok);if(ok)c.style.setProperty('--dir',(((n%360)+360)%360)+'deg');}");
  html += F("function weatherIconClass(text){const t=String(text||'').toLowerCase();if(!t||t==='--')return'wi-unknown';if(t.includes('thunder'))return'wi-storm';if(t.includes('freez')||t.includes('ice')||t.includes('rime'))return'wi-freezing';if(t.includes('snow'))return'wi-snow';if(t.includes('shower'))return'wi-showers';if(t.includes('drizzle'))return'wi-drizzle';if(t.includes('rain'))return'wi-rain';if(t.includes('fog')||t.includes('mist')||t.includes('haze'))return'wi-fog';if(t.includes('overcast'))return'wi-overcast';if(t.includes('partly')||t.includes('mainly'))return'wi-partly';if(t.includes('cloud'))return'wi-cloud';if(t.includes('clear')||t.includes('sun'))return'wi-clear';return'wi-unknown';}");
  html += F("function setWeatherIcon(text){const el=document.getElementById('condIcon');if(!el)return;el.className='weather-icon '+weatherIconClass(text);el.title=text||'Unknown';}");
  html += F("function wifiQuality(v,c){if(c===false)return'Disconnected';if(typeof v!=='number')return'Connected';if(v>=-50)return'Excellent';if(v>=-60)return'Strong';if(v>=-67)return'Good';if(v>=-75)return'Fair';if(v>=-82)return'Weak';return'Very weak';}");
  html += F("function updateWifiSummary(st){const rssi=document.getElementById('rssiChip');const rq=document.getElementById('rssiQuality');const connected=(typeof st.wifiConnected==='boolean')?st.wifiConnected:undefined;const v=(typeof st.rssi==='number')?st.rssi:null;if(rssi)rssi.textContent=(v===null?'--':v)+' dBm';if(rq)rq.textContent=wifiQuality(v,connected);}");

  html += F(R"DAYLIGHTJS(
function updateDaylightCards(st){
  const length=document.getElementById('dayLength');
  const change=document.getElementById('daylightChange');
  const hint=document.getElementById('daylightChangeHint');
  const valid=typeof st.daylightSeconds==='number'&&Number.isFinite(st.daylightSeconds)&&st.daylightSeconds>=0;
  const minutes=valid?Math.round(st.daylightSeconds/60):0;
  if(length)length.textContent=valid?Math.floor(minutes/60)+'h '+String(minutes%60).padStart(2,'0')+'m':'--';
  const delta=st.daylightChangeSeconds;
  const known=valid&&typeof delta==='number'&&Number.isFinite(delta);
  const seconds=known?Math.round(Math.abs(delta)):0;
  if(change)change.textContent=known?(seconds===0?'No change':(delta>0?'+':'-')+Math.floor(seconds/60)+'m '+String(seconds%60).padStart(2,'0')+'s'):'--';
  if(hint)hint.textContent=known?(seconds===0?'Same as yesterday':(delta>0?'Longer':'Shorter')+' than yesterday'):'Compared with yesterday';
}
)DAYLIGHTJS");
  html += F("const HOME_STATUS_REFRESH_MS=5000,HOME_STATUS_ACTIVE_REFRESH_MS=1000;function homeStatusRefreshInterval(st){return Array.isArray(st.zones)&&st.zones.some(z=>z&&z.active)?HOME_STATUS_ACTIVE_REFRESH_MS:HOME_STATUS_REFRESH_MS;}let homeStatusRefreshMs=HOME_STATUS_REFRESH_MS,homeStatusBusy=false,homeStatusTimer=null,homeStatusController=null,homeStatusPaused=false;");
  html += F("async function refreshStatus(){if(homeStatusPaused||homeStatusBusy)return;clearTimeout(homeStatusTimer);if(document.hidden)return;homeStatusBusy=true;homeStatusController=new AbortController();const timeout=setTimeout(()=>homeStatusController?.abort(),8000);try{const r=await fetch('/status',{cache:'no-store',signal:homeStatusController.signal});if(!r.ok)throw Error('Status unavailable');const st=await r.json();homeStatusRefreshMs=homeStatusRefreshInterval(st);const stale=document.getElementById?.('staleStatus');if(stale)stale.hidden=true;");
  html += F("updateWifiSummary(st);");
  html += F("if(typeof st.deviceEpoch==='number' && st.deviceEpoch>0 && _devEpoch===null){ startDeviceClock(st.deviceEpoch); }");
  html += F("const rb=document.getElementById('rainBadge');const wb=document.getElementById('windBadge');");
  html += F("if(rb){const rc=st.rainDelayCause||'Active';rb.className='badge '+(st.rainDelayActive?'b-bad':'b-ok');rb.innerHTML='Rain: <b>'+(st.rainDelayActive?rc:'Off')+'</b>';}");
  html += F("if(wb){wb.className='badge '+(st.windDelayActive?'b-warn':'b-ok');wb.innerHTML='Wind: <b>'+(st.windDelayActive?'Active':'Off')+'</b>';}");
  html += F("const cause=document.getElementById('rainCauseBadge'); if(cause) cause.textContent=st.rainDelayCause||'Off';");
  html += F("const pct=st.tankPct||0; const tf=document.getElementById('tankFill'); const tl=document.getElementById('tankPctLabel');");
  html += F("if(tf) tf.style.width=Math.max(0,Math.min(100,pct))+'%'; if(tl) tl.textContent=pct+'%';");
  html += F("const src=document.getElementById('srcChip'); if(src) src.textContent=st.sourceMode||'';");
  html += F("const heroTank=document.getElementById('heroTankValue'); const heroTankSub=document.getElementById('heroTankSub');");
  html += F("if(heroTank) heroTank.textContent=pct+'%'; if(heroTankSub) heroTankSub.textContent=st.sourceMode||'';");
  html += F("const up=document.getElementById('upChip'); if(up) up.textContent=fmtClock12(st.deviceEpoch, st.utcOffsetMin);");
  html += F("const heroDate=document.getElementById('heroDate');if(heroDate)heroDate.textContent=fmtDeviceDate(st.deviceEpoch,st.utcOffsetMin);");
  // Location chip + Open-Meteo link
  html += F("const cityEl=document.getElementById('cityName'); const cityLink=document.getElementById('meteoLink');");
  html += F("if(typeof st.cityName==='string' && st.cityName.length){");
  html += F("  if(cityEl) cityEl.textContent=st.cityName;");
  html += F("}");
  html += F("if(cityLink){");
  html += F("  const lat=Number.isFinite(st.lat)?st.lat:null;");
  html += F("  const lon=Number.isFinite(st.lon)?st.lon:null;");
  html += F("  if(lat!==null && lon!==null){ cityLink.href='https://open-meteo.com/en/docs?latitude='+lat+'&longitude='+lon; }");
  html += F("  else { cityLink.href='https://open-meteo.com/en/docs?latitude=-35.1076&longitude=138.5573'; }");
  html += F("}");


  // 1h & 24h
  html += F("var acc1h=document.getElementById('acc1h');");
  html += F("if(acc1h){var v=(typeof st.rain1hNow==='number')?st.rain1hNow:NaN;acc1h.textContent=isNaN(v)?'--':v.toFixed(1);}");
  html += F("const forecastRain=document.getElementById('forecastRainChip');if(forecastRain){const v=st.forecastRain24h;forecastRain.textContent=(typeof v==='number'&&Number.isFinite(v))?v.toFixed(1)+' mm':'--';}");
  html += F("const acc24=document.getElementById('acc24'); if(acc24){ const v=(typeof st.rain24hActual==='number')?st.rain24hActual:(typeof st.rain24h==='number'?st.rain24h:NaN); acc24.textContent=isNaN(v)?'--':v.toFixed(1);} ");

  html += F("let activeCount=0; if(Array.isArray(st.zones)){ st.zones.forEach((z,idx)=>{");
  html += F("if(z.active){ activeCount++; }");
  html += F("const stateEl=document.getElementById('zone-'+idx+'-state'); const remEl=document.getElementById('zone-'+idx+'-rem'); const dotEl=document.getElementById('zone-'+idx+'-dot'); const rowEl=document.getElementById('zone-'+idx+'-row'); const metaEl=document.getElementById('zone-'+idx+'-meta');");
  html += F("if(stateEl){stateEl.className='badge '+(z.active?'b-ok':'');stateEl.textContent=z.active?'Running':'Ready';}");
  html += F("if(dotEl){dotEl.className='zone-dot'+(z.active?' on':'');} if(rowEl){rowEl.classList.toggle('is-active',!!z.active);}");
  html += F("if(metaEl) metaEl.textContent=z.active?'Remaining':'Run time';");
  html += F("if(remEl){ remEl.textContent=z.active?fmtDurCompact(z.remaining||0):fmtDurCompact(z.totalSec||0); }");
  html += F("const onBtn=document.getElementById('zone-'+idx+'-on'); const offBtn=document.getElementById('zone-'+idx+'-off');");
  html += F("if(onBtn) onBtn.disabled=!!z.active; if(offBtn) offBtn.disabled=!z.active;");
  html += F("}); }");


  // Weather stats
  html += F("const tempUnit=(st.tempUnit==='F')?'F':'C'; const showTemp=v=>(tempUnit==='F'?(v*9/5+32):v);");
  html += F("const tmin=document.getElementById('tmin'); const tmax=document.getElementById('tmax'); const press=document.getElementById('press'); const pressTrend=document.getElementById('pressTrend');");
  html += F("if(tmin) tmin.textContent=showTemp(st.tmin??0).toFixed(0);");
  html += F("if(tmax) tmax.textContent=showTemp(st.tmax??0).toFixed(0);");
  html += F("updateDaylightCards(st);");
  html += F("if(press){ const p=st.pressure; press.textContent=(typeof p==='number' && p>0)?p.toFixed(0):'--'; }");
  html += F("if(pressTrend){ const pt=(typeof st.pressureTrend==='number')?st.pressureTrend:0; pressTrend.textContent=pt>0?'\\u2191':(pt<0?'\\u2193':''); pressTrend.className='pressure-trend '+(pt>0?'up':(pt<0?'down':'')); pressTrend.title=pt>0?'Pressure rising':(pt<0?'Pressure falling':''); }");
  html += F("const tempEl=document.getElementById('tempChip'); const trendEl=document.getElementById('tempTrend');");
  html += F("const heroWeather=document.getElementById('heroWeatherValue'); const heroWeatherTrend=document.getElementById('heroWeatherTrend'); const heroWeatherSub=document.getElementById('heroWeatherSub');");
  html += F("if(tempEl){ const v=st.temp;");
  html += F("  if(typeof v==='number'){");
  html += F("    tempEl.textContent=showTemp(v).toFixed(1)+' '+tempUnit;");
  html += F("    if(_lastTemp!==null){ const d=v-_lastTemp; if(d>0.1) _lastTempTrend='\\u2191'; else if(d<-0.1) _lastTempTrend='\\u2193'; }");
  html += F("    _lastTemp=v;");
  html += F("  } else { tempEl.textContent='--'; _lastTemp=null; _lastTempTrend='\\u2192'; }");
  html += F("  if(trendEl){ trendEl.textContent=_lastTempTrend; trendEl.style.color=(_lastTempTrend==='\\u2191')?'#dc2626':(_lastTempTrend==='\\u2193')?'#2563eb':'inherit'; }");
  html += F("  if(heroWeatherTrend){ heroWeatherTrend.textContent=_lastTempTrend; heroWeatherTrend.style.color=(_lastTempTrend==='\\u2191')?'#dc2626':(_lastTempTrend==='\\u2193')?'#2563eb':'inherit'; }");
  html += F("}");
  html += F("const feelsEl=document.getElementById('feelsChip'); if(feelsEl){ const v=st.feels_like; feelsEl.textContent=(typeof v==='number')?showTemp(v).toFixed(1)+' '+tempUnit:'--'; }");
  html += F("const humEl=document.getElementById('humChip'); if(humEl){ const v=st.humidity; humEl.textContent=(typeof v==='number')?Math.round(v)+' %':'--'; }");
  html += F("const windEl=document.getElementById('windChip'); if(windEl){ const v=st.wind; windEl.textContent=(typeof v==='number')?v.toFixed(1)+' m/s':'--'; }");
  html += F("const windDirEl=document.getElementById('windDirChip'); if(windDirEl){ const v=(typeof st.windDirText==='string'&&st.windDirText.length)?st.windDirText:'--'; windDirEl.textContent=v; const m=/\\(([-0-9.]+) deg\\)/.exec(v); setWindCompass((typeof st.windDirDeg==='number')?st.windDirDeg:(m?Number(m[1]):NaN)); }");
  html += F("const condEl=document.getElementById('cond');");
  html += F("const cd=(typeof st.condDesc==='string' && st.condDesc.length)?st.condDesc:'';");
  html += F("const cm=(typeof st.condMain==='string' && st.condMain.length)?st.condMain:'';");
  html += F("const condText=cd||cm||'--'; if(condEl){ condEl.textContent=condText; } setWeatherIcon(condText);");
  html += F("if(heroWeather){ const v=st.temp; heroWeather.textContent=(typeof v==='number')?showTemp(v).toFixed(1)+' '+tempUnit:'--'; }");
  html += F("if(heroWeatherSub) heroWeatherSub.textContent=(condText!=='--')?condText:'Weather data syncing';");

  // keep master pill synced
  html += F("const bm=document.getElementById('btn-master'); const ms=document.getElementById('master-state');");
  html += F("if(bm && ms && typeof st.masterOn==='boolean'){ bm.setAttribute('aria-pressed', st.masterOn?'true':'false'); ms.textContent = st.masterOn?'On':'Off'; }");
  html += F("const hm=document.getElementById('heroMasterState'); const hms=document.getElementById('heroMasterSub');");
  html += F("if(hm){ if(st.systemPaused){ hm.textContent='Paused'; if(hms) hms.textContent='Schedules are temporarily suspended'; }");
  html += F("else if(st.masterOn){ hm.textContent='Master On'; if(hms) hms.textContent=activeCount?(activeCount+' zone'+(activeCount===1?'':'s')+' running'):'Automation ready'; }");
  html += F("else { hm.textContent='Master Off'; if(hms) hms.textContent='Automation blocked'; } }");

  // Smart watering status
  html += F("(function(){ const note=document.getElementById('smartNote'); const status=document.getElementById('smartStatusText'); const factor=document.getElementById('smartFactorText'); const skip=document.getElementById('smartSkipText'); const moisture=document.getElementById('smartMoistureText');");
  html += F("const enabled=!!st.smartWatering; const pct=(typeof st.smartFactor==='number')?Math.round(st.smartFactor*100):100;");
  html += F("if(note) note.classList.toggle('is-disabled',!enabled); if(status) status.textContent=enabled?'Enabled':'Disabled'; if(factor) factor.textContent=(enabled?pct:100)+'%';");
  html += F("const heroFactor=document.getElementById('heroSmartFactorValue'); const heroFactorSub=document.getElementById('heroSmartFactorSub'); if(heroFactor) heroFactor.textContent=(enabled?pct:100)+'%'; heroFactor?.toggleAttribute('data-skip',!!st.smartSkipReason); if(heroFactorSub) heroFactorSub.textContent=st.smartSkipReason||(enabled?'Smart Watering on':'Smart Watering off');");
  html += F(R"UI(if(skip) skip.textContent=st.smartSkipReason?' · Skipped by global rules · '+st.smartSkipReason:'';)UI");
  html += F("if(moisture){ if(!st.moistureEnabled) moisture.textContent='Disabled'; else if(typeof st.moisturePct!=='number'||st.moisturePct<0) moisture.textContent='No valid reading'; else moisture.textContent=Math.round(st.moisturePct)+(st.moistureSource==='meteo'?'% (Moisture from last rain)':'% wet')+(st.moistureSkip?' - skip active':''); }");
  html += F("})();");

  // Next Water
  html += F("(function(){ const zEl=document.getElementById('nwZone'); const tEl=document.getElementById('nwTime'); const eEl=document.getElementById('nwETA'); const dEl=document.getElementById('nwDur');");
  html += F("const hv=document.getElementById('heroNextValue'); const hs=document.getElementById('heroNextSub');");
  html += F("const epoch=st.nextWaterEpoch|0; const zone=st.nextWaterZone; const name=st.nextWaterName||(Number.isInteger(zone)?('Z'+(zone+1)):'--'); const dur=st.nextWaterDurSec|0;");
  html += F("function fmtDur(s){ if(s<=0) return '--'; const m=Math.floor(s/60), sec=s%60; return pad(m)+'m '+pad(sec)+'s'; }");
  html += F("function fmtETA(delta){ if(delta<=0) return 'now'; const h=Math.floor(delta/3600), m=Math.floor((delta%3600)/60); if(h>0) return h+'h '+m+'m'; return m+'m'; }");
  html += F("const masterOff=(st.masterOn===false);");
  html += F("if(zEl) zEl.textContent=masterOff?'--':((zone>=0&&zone<255)?name:'--'); if(tEl) tEl.textContent=masterOff?'Master off':nextWaterStartLabel(epoch); if(dEl) dEl.textContent=masterOff?'--':fmtDur(dur);");
  html += F("let nowEpoch=(typeof st.deviceEpoch==='number'&&st.deviceEpoch>0&&_devEpoch!=null)?_devEpoch:Math.floor(Date.now()/1000);");
  html += F("if(eEl) eEl.textContent=(masterOff||!epoch)?'--':fmtETA(epoch-nowEpoch);");
  html += F("if(hv) hv.textContent=masterOff?'Master off':nextWaterStartLabel(epoch);");
  html += F("if(hs) hs.textContent=masterOff?'Automation blocked':(epoch?(name+(dur>0?(' - '+fmtDur(dur)):'')):(st.rainDelayActive?'Waiting for rain delay to clear':'No queued run'));");
  html += F("})();");

  html += F("}catch(e){const stale=document.getElementById?.('staleStatus');if(stale&&!homeStatusPaused)stale.hidden=false;}finally{clearTimeout(timeout);homeStatusBusy=false;homeStatusController=null;if(!homeStatusPaused&&!document.hidden)homeStatusTimer=setTimeout(refreshStatus,homeStatusRefreshMs);} } document.addEventListener('visibilitychange',()=>{if(document.hidden){clearTimeout(homeStatusTimer);}else if(!homeStatusPaused){refreshStatus();}});window.addEventListener('pagehide',()=>{homeStatusPaused=true;clearTimeout(homeStatusTimer);homeStatusController?.abort();});window.addEventListener('pageshow',e=>{if(e.persisted){homeStatusPaused=false;refreshStatus();}});refreshStatus();");

  // expose zonesCount & Save All
  html += F("const ZC="); html += String(zonesCount); html += F(";");
  html += F("function attachRepeat(btn,fn){let t=0,i=0,ptr=false;const stop=()=>{clearTimeout(t);clearInterval(i);t=i=0;};btn.addEventListener('pointerdown',e=>{if(e.button&&e.button!==0)return;ptr=true;e.preventDefault();btn.setPointerCapture?.(e.pointerId);fn(e);t=setTimeout(()=>{i=setInterval(()=>fn(e),90);},360);});btn.addEventListener('click',e=>{if(ptr){ptr=false;return;}fn(e);});['pointerup','pointercancel','pointerleave','blur'].forEach(ev=>btn.addEventListener(ev,stop));}");
  html += F("function editDigits(btn,limit,apply){let buf='',timer=0;const clear=()=>{buf='';btn.classList.remove('is-editing');};btn.addEventListener('keydown',e=>{if(/^\\d$/.test(e.key)){e.preventDefault();clearTimeout(timer);buf=(buf+e.key).slice(-limit);btn.classList.add('is-editing');apply(parseInt(buf,10));timer=setTimeout(clear,1100);}else if(e.key==='Backspace'||e.key==='Delete'){e.preventDefault();clear();apply(0);}else if(e.key==='Enter'||e.key==='Escape'){clear();btn.blur();}});btn.addEventListener('blur',clear);}");
  html += F("function initTimeSpin(el){");
  html += F("  const hEl=el.querySelector('input[name^=\"startHour\"]'); const mEl=el.querySelector('input[name^=\"startMin\"]'); if(!hEl||!mEl)return;");
  html += F("  const hv=el.querySelector('[data-role=\"hour\"]'); const mv=el.querySelector('[data-role=\"min\"]'); const ap=el.querySelector('[data-role=\"ampm\"]');");
  html += F("  const pad=n=>String(n).padStart(2,'0'); const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));");
  html += F("  function total(){return clamp(parseInt(hEl.value||'0',10)||0,0,23)*60+clamp(parseInt(mEl.value||'0',10)||0,0,59);}");
  html += F("  function setTotal(t){t=((t%1440)+1440)%1440; const h=Math.floor(t/60), m=t%60; hEl.value=pad(h); mEl.value=pad(m); sync();}");
  html += F("  function setPart(part,v){const h=clamp(parseInt(hEl.value||'0',10)||0,0,23),m=clamp(parseInt(mEl.value||'0',10)||0,0,59); if(part==='hour'){const pm=h>=12; let hh=clamp(v,1,12)%12; hEl.value=pad(hh+(pm?12:0));} else {mEl.value=pad(clamp(v,0,59));} sync();}");
  html += F("  function sync(){const h=clamp(parseInt(hEl.value||'0',10)||0,0,23), m=clamp(parseInt(mEl.value||'0',10)||0,0,59); hEl.value=pad(h); mEl.value=pad(m); if(hv)hv.textContent=pad((h%12)||12); if(mv)mv.textContent=pad(m); if(ap)ap.textContent=h>=12?'PM':'AM';}");
  html += F("  el.querySelectorAll('[data-part]').forEach(btn=>attachRepeat(btn,()=>{const dir=parseInt(btn.dataset.dir||'0',10)||0; setTotal(total()+dir*(btn.dataset.part==='hour'?60:1));}));");
  html += F("  const keyStep=(part,dir,e)=>setTotal(total()+dir*(part==='hour'?60:(e.shiftKey?10:1)));");
  html += F("  [[hv,'hour'],[mv,'min']].forEach(([b,p])=>{if(!b)return;b.title+=' - type digits or use arrow keys';editDigits(b,p==='hour'?2:2,v=>setPart(p,v));b.addEventListener('keydown',e=>{if(e.key==='ArrowUp'){e.preventDefault();keyStep(p,1,e);}else if(e.key==='ArrowDown'){e.preventDefault();keyStep(p,-1,e);}else if(e.key==='PageUp'){e.preventDefault();setTotal(total()+(p==='hour'?180:10));}else if(e.key==='PageDown'){e.preventDefault();setTotal(total()-(p==='hour'?180:10));}else if(e.key==='Home'){e.preventDefault();setPart(p,p==='hour'?12:0);}else if(e.key==='End'){e.preventDefault();setPart(p,p==='hour'?11:59);}});});");
  html += F("  if(ap)ap.addEventListener('click',()=>setTotal(total()+720)); sync();");
  html += F("  if(ap)ap.addEventListener('keydown',e=>{if(['ArrowUp','ArrowDown',' ','Enter'].includes(e.key)){e.preventDefault();setTotal(total()+720);}});");
  html += F("}");
  html += F("document.querySelectorAll('[data-time-spin]').forEach(initTimeSpin);");
  html += F("function initDurationSpin(el){");
  html += F("  const mEl=el.querySelector('input[name*=\"duration\"][name$=\"Min\"],input[name^=\"durationMin\"],input[name^=\"duration2Min\"]'); const sEl=el.querySelector('input[name*=\"duration\"][name$=\"Sec\"],input[name^=\"durationSec\"],input[name^=\"duration2Sec\"]'); if(!mEl||!sEl)return;");
  html += F("  const mv=el.querySelector('[data-role=\"dmin\"]'); const sv=el.querySelector('[data-role=\"dsec\"]'); const pad=n=>String(n).padStart(2,'0'); const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));");
  html += F("  function total(){return clamp(parseInt(mEl.value||'0',10)||0,0,600)*60+clamp(parseInt(sEl.value||'0',10)||0,0,59);}");
  html += F("  function setTotal(t){t=clamp(t,0,600*60+59); const m=Math.floor(t/60), s=t%60; mEl.value=String(m); sEl.value=pad(s); sync();}");
  html += F("  function setPart(part,v){if(part==='min')mEl.value=String(clamp(v,0,600));else sEl.value=pad(clamp(v,0,59));sync();}");
  html += F("  function sync(){const m=clamp(parseInt(mEl.value||'0',10)||0,0,600), s=clamp(parseInt(sEl.value||'0',10)||0,0,59); mEl.value=String(m); sEl.value=pad(s); if(mv)mv.textContent=String(m); if(sv)sv.textContent=pad(s);}");
  html += F("  el.querySelectorAll('[data-part]').forEach(btn=>attachRepeat(btn,()=>{const dir=parseInt(btn.dataset.dir||'0',10)||0; setTotal(total()+dir*(btn.dataset.part==='min'?60:1));}));");
  html += F("  [[mv,'min',3],[sv,'sec',2]].forEach(([b,p,l])=>{if(!b)return;b.title+=' - type digits or use arrow keys';editDigits(b,l,v=>setPart(p,v));b.addEventListener('keydown',e=>{const big=p==='min'?300:10,small=p==='min'?60:1;if(e.key==='ArrowUp'){e.preventDefault();setTotal(total()+(e.shiftKey?big:small));}else if(e.key==='ArrowDown'){e.preventDefault();setTotal(total()-(e.shiftKey?big:small));}else if(e.key==='PageUp'){e.preventDefault();setTotal(total()+big);}else if(e.key==='PageDown'){e.preventDefault();setTotal(total()-big);}else if(e.key==='Home'){e.preventDefault();setPart(p,0);}else if(e.key==='End'){e.preventDefault();setPart(p,p==='min'?600:59);}});}); sync();");
  html += F("}");
  html += F("document.querySelectorAll('[data-duration-spin]').forEach(initDurationSpin);");
  html += F("async function saveAll(){");
  html += F("  const fd=new URLSearchParams();");
  html += F("  for(let z=0; z<ZC; z++){");
  html += F("    const q=n=>document.querySelector(`[name='${n}']`);");
  html += F("    const add=(k)=>{const el=q(k); if(el){ if((el.type||'').toLowerCase()==='checkbox'){ if(el.checked) fd.append(k,'on'); } else { fd.append(k,el.value); } } };");
  html += F("    add('zoneName'+z); add('startHour'+z); add('startMin'+z); add('startHour2'+z); add('startMin2'+z); add('durationMin'+z); add('durationSec'+z); add('duration2Min'+z); add('duration2Sec'+z);");
  html += F("    add('enableStartTime2'+z); add('zoneWindDelay'+z);");
  html += F("    for(let d=0; d<7; d++) add('day'+z+'_'+d);");
  html += F("  }");
  html += F(R"WEB(
  const buttons=document.querySelectorAll('#btn-save-all,#btn-save-all-bottom');
  buttons.forEach(b=>b.disabled=true);
  if(await runCommand('/submit',fd.toString()+'&ajax=1'))location.reload();
  else buttons.forEach(b=>b.disabled=false);
)WEB");
  html += F("} ");
  html += F("document.getElementById('btn-save-all')?.addEventListener('click', saveAll);document.getElementById('btn-save-all-bottom')?.addEventListener('click', saveAll);");
  html += F("const summaryBody=document.getElementById('summaryBody'); const summaryToggle=document.getElementById('summaryToggle');");
  html += F("if(summaryBody && summaryToggle){ const syncSummary=()=>{ const open=summaryBody.style.display!=='none'; summaryToggle.textContent=open?'Hide details':'Show details'; summaryToggle.setAttribute('aria-expanded',open?'true':'false'); summaryToggle.closest('.collapsible-section-head')?.classList.toggle('is-open',open); };");
  html += F("summaryToggle.addEventListener('click',()=>{ const open=summaryBody.style.display!=='none'; summaryBody.style.display=open?'none':'block'; syncSummary(); }); syncSummary(); }");
  html += F("const schedBody=document.getElementById('schedBody'); const schedToggle=document.getElementById('schedToggle');");
  html += F("if(schedBody && schedToggle){ const syncSched=()=>{ const open=schedBody.style.display!=='none'; schedToggle.textContent=open?'Close editor':'Edit schedules'; schedToggle.setAttribute('aria-expanded',open?'true':'false'); };");
  html += F("schedToggle.addEventListener('click',()=>{ const open=schedBody.style.display!=='none'; schedBody.style.display=open?'none':'block'; syncSched(); }); syncSched(); }");
  // Toggle Duration 2 rows when Start 2 is enabled
  html += F("for(let z=0; z<ZC; z++){");
  html += F("  const cb=document.querySelector(`[name='enableStartTime2${z}']`);");
  html += F("  const row=document.getElementById('dur2row'+z);");
  html += F("  const s2=document.getElementById('start2fields'+z);");
  html += F("  if(!cb||!row) continue;");
  html += F("  const sync=()=>{row.style.display=cb.checked?'grid':'none'; if(s2) s2.style.display=cb.checked?'inline-flex':'none';};");
  html += F("  cb.addEventListener('change', sync); sync();");
  html += F("}");

  // Weather model: toggle custom input
  html += F("const modelSel=document.getElementById('meteoModelSelect'); const customRow=document.getElementById('meteoModelCustomRow');");
  html += F("if(modelSel && customRow){ const syncModel=()=>{ customRow.style.display=(modelSel.value==='custom')?'flex':'none'; };");
  html += F("modelSel.addEventListener('change', syncModel); syncModel(); }");

  html += F("</script></body></html>");
  flush();
  server.sendContent("");
}

// Setup Page 
void handleSetupPage() {
  HttpScope _scope;
  // Settings are loaded at boot and updated in RAM by the save handlers.
  // Stream this large page in sections. A classic ESP32 cannot reliably grow
  // one contiguous String large enough for the complete setup form.
  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open Setup. Please retry.");
    return;
  }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  auto flush = [&](){ html.flush(); };
  const int uiMaxGpio = 
  #if defined(CONFIG_IDF_TARGET_ESP32)
    39;
  #else
    48;
  #endif
  String latStr = isfinite(meteoLat) ? String(meteoLat, 6) : String("");
  String lonStr = isfinite(meteoLon) ? String(meteoLon, 6) : String("");
  String setupTzLabel;
  if (tzMode == TZ_FIXED) {
    const int minutes = abs((int)tzFixedOffsetMin);
    char offset[16];
    snprintf(offset, sizeof(offset), "UTC%c%02d:%02d", tzFixedOffsetMin < 0 ? '-' : '+', minutes / 60, minutes % 60);
    setupTzLabel = offset;
  } else {
    const char* mapped = posixForIanaZone(tzIANA);
    setupTzLabel = (mapped && (tzMode == TZ_IANA || tzPosix == mapped)) ? htmlEscape(tzIANA) : String("Custom POSIX");
    setupTzLabel.replace('_', ' ');
    setupTzLabel.replace("/", "/<wbr>");
  }
  int setupMoistureRaw = moistureRaw();
  int setupMoisturePct = moisturePercent();
  int setupMeteoVolumePct = meteoMoistureVolumePercent();
  if (setupMoistureRaw >= 0 && moistureDryRaw != moistureWetRaw) {
    setupMoisturePct = constrain(map(setupMoistureRaw, moistureDryRaw, moistureWetRaw, 0, 100), 0, 100);
  }
  auto addTzOption = [&](const char* name, const char* posix) {
    html += F("<option value='");
    html += name;
    html += F("' data-posix='");
    html += posix;
    html += F("'");
    if (tzIANA == name) html += F(" selected");
    html += F(">");
    html += name;
    html += F("</option>");
  };

  html += F("<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>");
  html += F("<meta name='theme-color' content='#1e40af'><meta name='color-scheme' content='light dark'>");
  html += F("<title>Setup - ESP32 Irrigation</title>");
  html += F("<link rel='stylesheet' href='" UI_SETUP_URL "' ></head><body>");


  // Setup-only compact styling uses the dashboard typography, palette and spacing.
  flush();


  flush();

  html += F("<div class='wrap'><div class='page-head'><div class='page-head-copy'><div class='page-kicker'>Controller configuration</div><h1>System Setup</h1><div class='page-sub'>Firmware v");
  html += kFirmwareVersion;
  html += F(" - Start with zones and water source, then set weather, time, display, and hardware pins.</div></div>");
  html += F("<div class='theme-switch'><span>Light</span><label class='switch'><input type='checkbox' id='themeToggle'><span class='slider'></span></label><span>Dark</span></div>");
  html += F("</div>");
  html += F("<section class='setup-hero badges-only'><h2 class='setup-overview-title'>Current Configuration</h2><div class='setup-badges'>");
  auto configLink = [&](const char* target, const char* label, const String& value) {
    html += F("<a class='setup-badge' href='#"); html += target;
    html += F("'><span class='setup-badge-k'>"); html += label;
    html += F("</span><span class='setup-badge-v'>"); html += value;
    html += F("</span></a>");
  };
  configLink("pins-card", "Zones", String(zonesCount));
  configLink("smart-card", "Smart watering", smartWateringEnabled ? "Enabled" : "Disabled");
  configLink("tank-card", "Water source", !tankEnabled ? "City water" : justUseTank ? "Tank only" : justUseMains ? "City water" : "Auto (tank + city)");
  configLink("display-card", "Display", !displayEnabled ? "Off" : displayUseTft ? "TFT" : "OLED");
  configLink("timezone-card", "Timezone", setupTzLabel);
  html += F("</div></section>");
  html += F(R"UI(<div class="find-bar"><input type="search" id="findSetting" aria-label="Find a setting" placeholder="Find a setting, e.g. rain or GPIO"><button type="button" id="findNext">Next match</button><output id="foundSettings" aria-live="polite"></output></div>)UI");

  html += F("<form id='setupForm' action='/configure' method='POST' novalidate>");
  html += F("<div class='setup-nav'><a href='#smart-card'>Smart Watering &amp; Delays</a><a href='#delays-card'>Delays &amp; Pause</a><a href='#no-water-card'>No-Watering Periods</a><a href='#weather-card'>Forecast</a><a href='#tank-card'>Water &amp; Tank</a><a href='#rain-card'>Rain Inputs</a><a href='#timezone-card'>Timezone</a><a href='#pins-card'>GPIO</a><a href='#i2c-card'>I2C</a><a href='#buttons-card'>Buttons</a><a href='#display-card'>Display</a><a href='#advanced-card'>TFT Pins</a><a href='#schedule-html-card'>Schedule CSS</a><a href='#mqtt-card'>MQTT</a><a href='#ota-card'>Firmware</a></div>");
  html += F("<div class='setup-actions-top'><button class='btn setup-save' type='submit' id='btn-save-setup'>Save Changes</button><a class='btn-alt' href='/'>Home</a><a class='btn-alt' href='https://numerik11.github.io/ESP32-Irrigation-Controller/web-flasher/?current=");
  html += kFirmwareVersion;
  html += F("' target='_blank' rel='noopener'>Web Flasher</a>");
#if ENABLE_OTA
  html += otaPassword.length() ? F("<a class='btn-alt' href='/update'>Browser OTA</a>") : F("<a class='btn-alt' href='#ota-card'>Set OTA password</a>");
#endif
  html += F("<button class='btn-alt' type='button' id='btn-clear-cooldown'>Clear After-Rain Delay</button><button class='btn btn-danger' type='button' onclick=\"if(confirm('Reboot controller now?'))fetch('/reboot',{method:'POST'})\">Reboot</button><span class='save-confirm' id='save-confirm'>Saved</span></div>");

  // Tank (available for all modes; water source switching works with any zone count)
  html += F("<div class='card narrow' id='tank-card'><details class='collapse'><summary>Water Source & Tank</summary><div class='collapse-body'><p class='card-intro'>Control how the controller chooses between tank and mains and where the tank sensor is connected.</p>");
  html += F("<div class='row switchline'><label>Enable Tank</label><input type='checkbox' name='tankEnabled' ");
  html += (tankEnabled ? "checked" : "");
  html += F("><small>Unchecked = ignore tank level and force mains</small></div>");
  html += F("<div id='tankCard'>");
  html += F("<div class='row switchline'><label>Water Source</label>");

  // Auto
  html += F("<label><input type='radio' name='waterMode' value='auto' ");
  if (!justUseTank && !justUseMains) html += F("checked");
  html += F("> Auto (Tank + City Water)</label>");

  // Only Tank
  html += F("<label><input type='radio' name='waterMode' value='tank' ");
  if (justUseTank) html += F("checked");
  html += F("> Only Tank</label>");

  // Only Mains
  html += F("<label><input type='radio' name='waterMode' value='mains' ");
  if (justUseMains) html += F("checked");
  html += F("> Only City Water</label>");
  html += F("<small>");
  html += "Tank/City Water switching (USE BACKFLOW PREVENTION!)";
  html += F("</small></div>");
  html += F("<div class='row'><label>Tank Low Threshold (%)</label>"
            "<input class='in-xs' type='number' min='0' max='100' name='tankThresh' value='");
  html += String(tankLowThresholdPct);
  html += F("'><small>Switch to city water if tank drops below this level</small></div>");

  #if defined(CONFIG_IDF_TARGET_ESP32)
    html += F("<div class='row'><label>Tank Level Sensor GPIO</label><input class='in-xs' type='number' min='-1' max='39' name='tankLevelPin' value='");
    html += String(tankLevelPin); html += F("'><small>-1 disables. ADC1 pin (ESP32: GPIO32-39)</small></div>");

  #else
    html += F("<div class='row'><label>Tank Level Sensor GPIO</label><input class='in-xs' type='number' min='-1' max='20' name='tankLevelPin' value='");
    html += String(tankLevelPin); html += F("'><small>-1 disables. ADC pin (ESP32-S3: GPIO1-20)</small></div>");

  #endif
  html += F("<div class='row'><label></label><a class='btn-alt' href='/tank'>Calibrate Tank</a></div>");
  html += F("</div>"); // end tankCard
  html += F("</div></details></div>");

  flush();
  // Delays & Pause + thresholds
  html += F("<div class='card narrow' id='delays-card'><details class='collapse'><summary>Weather Delays & Pause</summary><div class='collapse-body'><p class='card-intro'>Weather locks and pause controls live here, including After-Rain Delay timing and wind thresholds.</p>");
  html += F("<div class='cols2 panel-split'>");

  // Left column: toggles
  html += F("<div>");
  html += F("<div class='subhead'>Delay Toggles</div><hr class='hr'>");
  html += F("<div class='row switchline'><label>Rain Delay</label><input type='checkbox' name='rainDelay' ");
  html += (rainDelayEnabled ? "checked" : ""); html += F("></div>");
  html += F("<div class='row switchline'><label>Wind Delay</label><input type='checkbox' name='windCancelEnabled' ");
  html += (windDelayEnabled ? "checked" : ""); html += F("></div>");
  html += F("<div class='row switchline'><label>System Pause</label><input type='checkbox' name='pauseEnable' ");
  html += (systemPaused ? "checked" : ""); html += F("><small>Enable System Pause</small></div>");
  html += F("<div class='row' style='gap:8px;flex-wrap:wrap'>");
  html += F("<button class='btn' type='button' id='btn-pause-24'>Pause 24h</button>");
  html += F("<button class='btn' type='button' id='btn-pause-7d'>Pause 7d</button>");
  html += F("<button class='btn' type='button' id='btn-resume'>Unpause</button>");
  html += F("<div class='row'><label>Pause for (hours)</label><input class='in-sm' type='number' min='0' max='720' name='pauseHours' value='");
  time_t nowEp = time(nullptr);
    {
    uint32_t remain = (pauseUntilEpoch > nowEp && systemPaused) ? (pauseUntilEpoch - nowEp) : 0;
    html += String(remain/3600);

  }
  html += F("'></div>");
  html += F("</div>");
  html += F("</div>");

  // Right column: numeric thresholds / timers
  html += F("<div>");
  html += F("<div class='subhead'>Thresholds & Timers</div><hr class='hr'>");
  html += F("<div class='row'><label>Wind Threshold (m/s)</label><input class='in-sm' type='number' step='0.1' min='0' max='50' name='windSpeedThreshold' value='");
  html += String(windSpeedThreshold,1); html += F("'></div>");
  html += F("<div class='row'><label>After-Rain Delay (hours)</label><input class='in-sm' type='number' min='0' max='720' name='rainCooldownHours' value='");
  html += String(rainCooldownMin / 60);
  html += F("'><small>Delay period after rain stops</small></div>");
  html += F("<div class='row'><label>Rain Threshold 24h (mm)</label><input class='in-sm' type='number' min='0' max='200' name='rainThreshold24h' value='");
  html += String(rainThreshold24h_mm);
  html += F("'><small>After-Rain Delay if above threshold</small></div>");
  html += F("</div>");
  html += F("</div>"); // end cols2
  html += F("</div></details></div>"); // end Delays card

  flush();
  // Smart Watering
  html += F("<div class='card narrow' id='smart-card'><details class='collapse'><summary>Smart Watering</summary><div class='collapse-body'><p class='card-intro'>Adjust scheduled and manual runtimes from weather and ground-moisture rules. Combined increases are capped at twice the programmed runtime.</p>");
  html += F("<div class='cols2 panel-split'>");
  html += F("<div>");
  html += F("<div class='subhead'>Runtime Rules</div><hr class='hr'>");
  html += F("<div class='row switchline'><label>Smart Watering</label><input type='checkbox' name='smartWatering' ");
  html += (smartWateringEnabled ? "checked" : "");
  html += F("><small>Adjust scheduled and manual runtimes using these rules</small></div>");
  html += F("<div class='row'><label for='smartTempBasis'>Temperature Basis</label><select id='smartTempBasis' name='smartTempBasis'>");
  const char* basisLabels[]={"Current temperature (forecast max fallback)","Forecast maximum today","Forecast average (daily min/max midpoint)"};
  for (int i=0;i<3;++i) {
    html += F("<option value='"); html += String(i); html += F("'");

    if (smartTempBasis==i) html += F(" selected");
    html += F(">"); html += basisLabels[i]; html += F("</option>");

  }
  html += F("</select><small>Forecast maximum is recommended for early-morning watering. If the selected forecast is unavailable, no temperature adjustment is applied.</small></div>");
  html += F("<div class='row switchline'><label for='smartRunTime2TempEnabled'>Run Time 2 temperature rule</label><input id='smartRunTime2TempEnabled' type='checkbox' name='smartRunTime2TempEnabled' ");
  html += (smartRunTime2TempEnabled ? "checked" : "");
  html += F("><small>Only start the second scheduled run when the selected Temperature Basis is above the threshold. It uses the saved Run Time 2 without Smart Watering duration adjustments; rain and wet-soil skips still apply. A missing temperature skips Run Time 2.</small></div>");
  html += F("<div class='row'><label for='smartRunTime2AboveTemp'>Run Time 2 above (<span data-temp-unit>");
  html += temperatureUnitChar();
  html += F("</span>)</label><input id='smartRunTime2AboveTemp' class='in-sm' required data-smart-temp type='number' step='0.1' name='smartRunTime2AboveTemp' value='");
  html += String(temperatureForDisplay(smartRunTime2AboveTempC), 1);
  html += F("'><small>Applies to all zones with Start 2 enabled when Smart Watering is on. The first run and manual watering are unaffected.</small></div>");

  html += F("<div class='smart-scroll'><table class='smart-table'><thead><tr><th>Condition</th><th>Temperature (<span data-temp-unit>");
  html += temperatureUnitChar();
  html += F("</span>)</th><th>Runtime Adjustment (%)</th></tr></thead><tbody>");
  const char* ruleNames[]={"Cool","Hot","Very Hot"};
  const char* tempNames[]={"smartCoolTemp","smartHotTemp","smartVeryHotTemp"};
  const char* pctNames[]={"smartCoolPct","smartHotPct","smartVeryHotPct"};
  const float ruleTemps[]={smartCoolTempC,smartHotTempC,smartVeryHotTempC};
  const int rulePcts[]={smartCoolAdjustPct,smartHotAdjustPct,smartVeryHotAdjustPct};
  for (int i=0;i<3;++i) {
    if (i==1) html += F("<tr><th>Normal</th><td id='smartNormalRange'></td><td>0%</td></tr>");
    html += F("<tr><th>"); html += ruleNames[i]; html += F("</th><td>");
    html += i==0 ? F("Below ") : F("At/above ");
    html += F("<input required data-smart-temp type='number' step='0.1' name='"); html += tempNames[i];
    html += F("' aria-label='"); html += ruleNames[i]; html += F(" temperature' value='");
    html += String(temperatureForDisplay(ruleTemps[i]),1);
    html += F("'></td><td><input required type='number' min='-100' max='300' name='"); html += pctNames[i];
    html += F("' aria-label='"); html += ruleNames[i]; html += F(" runtime adjustment percent' value='");
    html += String(rulePcts[i]); html += F("'></td></tr>");

  }
  html += F("</tbody></table></div>");
  html += F("<div class='row'><label>Minimum Adjusted Runtime (minutes)</label><input class='in-sm' type='number' min='0' max='1440' name='smartMinimumMin' value='");
  html += String(smartMinimumMin);
  html += F("'><small>Use 0 to apply the full runtime reduction. A minimum of 5 keeps a five-minute schedule at five minutes even when the Global Runtime Factor is lower.</small></div>");
  html += F("<div class='row'><label>Actual Rain Skip Above (mm)</label><input class='in-sm' type='number' step='0.1' min='0' max='200' name='smartActualRainMm' value='");
  html += String(smartActualRainSkipMm, 1); html += F("'><small>Light-rain adjustment up to this amount (%)</small><input class='in-sm' type='number' min='-100' max='300' name='smartLightRainPct' value='");
  html += String(smartLightRainAdjustPct); html += F("'></div>");
  html += F("<div class='row'><label>Forecast Rain Skip Above (mm)</label><input class='in-sm' type='number' step='0.1' min='0' max='200' name='smartForecastRainMm' value='");
  html += String(smartForecastRainSkipMm, 1); html += F("'><small>Forecast total for the next 24 hours</small></div>");
  html += F("</div>");
  html += F("<div>");
  html += F("<div class='subhead'>Ground Moisture</div><hr class='hr'>");
  html += F("<div class='row switchline'><label>Enable Ground Moisture</label><input type='checkbox' name='moistureProbeEnabled' ");
  html += (moistureProbeEnabled ? "checked" : "");
  html += F("><small>Dry soil can add runtime; wet soil can shorten or skip scheduled and manual runs</small></div>");
  html += F("<div class='row'><label>Moisture Source</label><select name='moistureSource'>");
  html += F("<option value='probe'"); html += (!moistureUseMeteo ? " selected" : ""); html += F(">Physical soil moisture probe</option>");
  html += F("<option value='meteo'"); html += (moistureUseMeteo ? " selected" : ""); html += F(">Open-Meteo Soil Moisture (0-1 cm)</option>");
  html += F("</select><small>Open-Meteo uses your forecast coordinates. Its 0-1 cm water volume is scaled to wetness: 1% volume = 0% wet, 8% = 5%, 18% = 25%, 23% = 50%, 36% = 100%. The skip threshold uses wetness. GPIO and raw calibration apply only to the physical probe.</small></div>");
  #if defined(CONFIG_IDF_TARGET_ESP32)
    html += F("<div class='row'><label>Moisture Probe GPIO</label><input class='in-xs' type='number' min='-1' max='39' name='moisturePin' value='");
    html += String(moisturePin); html += F("'><small>ADC1 pin, ESP32 GPIO32-39, or -1 disabled</small></div>");

  #else
    html += F("<div class='row'><label>Moisture Probe GPIO</label><input class='in-xs' type='number' min='-1' max='20' name='moisturePin' value='");
    html += String(moisturePin); html += F("'><small>ADC pin, ESP32-S3 GPIO1-20, or -1 disabled</small></div>");

  #endif
  html += F("<div class='row'><label>Current Moisture</label><div class='chip' id='moistureLiveRaw'>");
  html += moistureUseMeteo ? F("Water volume: ") : F("Raw: ");
  if (moistureUseMeteo) {
    if (setupMeteoVolumePct < 0) html += F("--");
    else { html += String(setupMeteoVolumePct); html += F("%"); }
  } else if (setupMoistureRaw < 0) html += F("--");
  else html += String(setupMoistureRaw);
  html += F("</div><div class='chip' id='moistureLivePct'>Wet: ");

  if (setupMoisturePct < 0) html += F("--");
  else { html += String(setupMoisturePct); html += F("%"); }
  html += F("</div><small id='moistureLiveHint'>");
  if (!moistureProbeEnabled) html += F("Enable ground moisture and save to start readings.");
  else if (moistureUseMeteo) html += F("Open-Meteo 0-1 cm volume: 8% = 5% wet, 18% = 25%, 23% = 50%, 36% = 100%. Unavailable readings do not trigger a skip.");
  else if (setupMoistureRaw < 0) html += F("No valid ADC reading. Check the GPIO and wiring.");
  else html += F("Use the raw value to set Dry and Wet calibration points.");
  html += F("</small></div>");
  html += F("<div class='row'><label>Moisture Raw Dry</label><input class='in-sm' type='number' min='0' max='4095' name='moistureDryRaw' value='");
  html += String(moistureDryRaw);
  html += F("'><small>Raw ADC value measured in dry soil</small></div>");
  html += F("<div class='row'><label>Moisture Raw Wet</label><input class='in-sm' type='number' min='0' max='4095' name='moistureWetRaw' value='");
  html += String(moistureWetRaw);
  html += F("'><small>Raw ADC value measured in wet soil</small></div>");
  html += F("<div class='row'><label>Wet Soil Skip At (% wet)</label><input class='in-sm' type='number' min='0' max='100' name='moistureSkipPct' value='");
  html += String(moistureSkipThresholdPct);
  html += F("'><small>At or above this wetness, Smart Watering skips the run. Open-Meteo's previous 70% default skip point is 60% on the new scale (about 26% water volume).</small></div>");
  html += F("<div class='row'><label>Dry Soil Extra Runtime (%)</label><input class='in-sm' type='number' min='0' max='100' name='smartDryMoistureBonusPct' value='");
  html += String(smartDryMoistureBonusPct);
  html += F("'><small>At 0% wet, add up to this much time. The bonus fades to zero by 25% wet (or half the skip level when lower). Wetter soil then reduces runtime toward zero at the skip level. Dry and hot increases together cannot exceed twice the programmed runtime. Unavailable moisture leaves runtime unchanged.</small></div>");
  html += F("</div>");
  html += F("</div></div></details></div>");

  flush();
  // Physical rain & forecast
  html += F("<div class='card narrow' id='rain-card'><details class='collapse'><summary>Rain Inputs</summary><div class='collapse-body'><p class='card-intro'>Choose which rain sources can stop or delay irrigation. Open-Meteo uses the forecast location below; the physical sensor uses the GPIO here.</p>");
  html += F("<div class='row switchline'><label>Disable Open-Meteo Rain</label><input type='checkbox' name='rainForecastDisabled' ");
  html += (!rainDelayFromForecastEnabled ? "checked" : ""); html += F("><small>Checked = forecast rain will not block starts</small></div>");
  html += F("<div class='row switchline'><label>Use Physical Rain Sensor</label><input type='checkbox' name='rainSensorEnabled' "); html += (rainSensorEnabled?"checked":""); html += F("></div>");
  html += F("<div class='row'><label>Rain Sensor GPIO</label><input class='in-xs' type='number' min='0' max='"); html += String(uiMaxGpio); html += F("' name='rainSensorPin' value='"); html += String(rainSensorPin); html += F("'><small>e.g. 27</small></div>");
  html += F("<div class='row switchline'><label>Invert Sensor</label><input type='checkbox' name='rainSensorInvert' "); html += (rainSensorInvert?"checked":""); html += F("><small>Use if board is NO</small></div>");
  html += F("</div></details></div>");

  flush();
  // Weather
  html += F("<div class='card narrow' id='weather-card'><details class='collapse'><summary>Forecast Location & Model</summary><div class='collapse-body'><p class='card-intro'>Enter the irrigation site coordinates and choose the Open-Meteo forecast model used for dashboard weather, rain delay, wind delay, and Smart Watering.</p>");
  html += F("<div class='row'><label>Open-Meteo</label><a class='btn-alt' id='setupMeteoLink' href='https://open-meteo.com/en/docs?latitude=");
  html += (isfinite(meteoLat) ? String(meteoLat, 6) : String("-35.107600"));
  html += F("&longitude=");
  html += (isfinite(meteoLon) ? String(meteoLon, 6) : String("138.557300"));
  html += F("' target='_blank' rel='noopener'>Open forecast page</a><small>Click to open Open-Meteo using the current coordinates.</small></div>");
  String modelSel = cleanMeteoModel(meteoModel);
  bool modelIsKnown = isKnownMeteoModel(modelSel);
  html += F("<div class='row'><label>Location Name</label><input class='in-wide' type='text' name='meteoLocation' value='"); html += meteoLocation; html += F("'><small>Optional label for UI/logs</small></div>");
  html += F("<div class='row'><label>Latitude</label><input class='in-med' type='text' name='meteoLat' value='"); html += latStr; html += F("'><small>e.g. -35.1076</small></div>");
  html += F("<div class='row'><label>Longitude</label><input class='in-med' type='text' name='meteoLon' value='"); html += lonStr; html += F("'><small>e.g. 138.5573</small></div>");
  html += F("<div class='row'><label>Model</label><select class='in-med' name='meteoModelSelect' id='meteoModelSelect'>");
  html += F("<option value='best_match'");    html += (modelSel == "best_match" ? " selected" : ""); html += F(">Best match</option>");
  html += F("<option value='gfs_seamless'");  html += (modelSel == "gfs_seamless" ? " selected" : ""); html += F(">GFS seamless</option>");
  html += F("<option value='icon_seamless'"); html += (modelSel == "icon_seamless" ? " selected" : ""); html += F(">ICON seamless</option>");
  html += F("<option value='ecmwf_ifs025'");  html += (modelSel == "ecmwf_ifs025" ? " selected" : ""); html += F(">ECMWF IFS 0.25</option>");
  html += F("<option value='meteofrance_seamless'"); html += (modelSel == "meteofrance_seamless" ? " selected" : ""); html += F(">Meteo-France seamless</option>");
  html += F("<option value='jma_seamless'");  html += (modelSel == "jma_seamless" ? " selected" : ""); html += F(">JMA seamless</option>");
  html += F("<option value='cma_grapes_global'"); html += (modelSel == "cma_grapes_global" ? " selected" : ""); html += F(">CMA GRAPES global</option>");
  html += F("<option value='gem_seamless'");  html += (modelSel == "gem_seamless" ? " selected" : ""); html += F(">GEM seamless</option>");
  html += F("<option value='bom_access_global'"); html += (modelSel == "bom_access_global" ? " selected" : ""); html += F(">bom_access_global</option>");
  html += F("<option value='ukmo_seamless'"); html += (modelSel == "ukmo_seamless" ? " selected" : ""); html += F(">UKMO seamless</option>");
  html += F("<option value='icon_global'");   html += (modelSel == "icon_global" ? " selected" : ""); html += F(">ICON global</option>");
  html += F("<option value='icon_eu'");       html += (modelSel == "icon_eu" ? " selected" : ""); html += F(">ICON EU</option>");
  html += F("<option value='custom'");        html += (!modelIsKnown ? " selected" : ""); html += F(">custom</option>");
  html += F("</select><small>Open-Meteo forecast model</small></div>");
  html += F("<div class='row'><label>Temp/Humidity Source</label><select class='in-med' name='climateSource'>");
  html += F("<option value='meteo'"); html += (climateSource == CLIMATE_OPEN_METEO ? " selected" : ""); html += F(">Open-Meteo</option>");
  html += F("<option value='aht20'"); html += (climateSource == CLIMATE_AHT20_I2C ? " selected" : ""); html += F(">AHT20/AHT21 on I2C</option>");
  html += F("<option value='dht22'"); html += (climateSource == CLIMATE_DHT22_GPIO ? " selected" : ""); html += F(">DHT22/AM2302 on GPIO</option>");
  html += F("</select><small>Local sensors supply current temperature/humidity. Smart Watering uses the selected Temperature Basis; forecast sources still use Open-Meteo.</small></div>");
  html += F("<div class='row'><label>Temperature Unit</label><select class='in-sm' name='tempUnit' id='tempUnitSelect'>");
  html += F("<option value='C'"); html += (!tempUseFahrenheit ? " selected" : ""); html += F(">Celsius (C)</option>");
  html += F("<option value='F'"); html += (tempUseFahrenheit ? " selected" : ""); html += F(">Fahrenheit (F)</option></select><small>Dashboard, screen, and Smart Watering thresholds</small></div>");
  html += F("<div class='row'><label>DHT22 GPIO</label><input class='in-xs' type='number' min='-1' max='");
  html += String(uiMaxGpio); html += F("' name='dhtSensorPin' value='"); html += String(dhtSensorPin);
  html += F("'><small>Use -1 when disconnected. AM2302 uses the same DHT22 setting.</small></div>");
  html += F("<div class='row' id='meteoModelCustomRow' style='display:");
  html += (modelIsKnown ? "none" : "flex");
  html += F("'><label>Custom Model</label><input class='in-med' type='text' name='meteoModelCustom' value='");
  html += (modelIsKnown ? "" : modelSel);
  html += F("'><small>Use an Open-Meteo models value, e.g. gfs_seamless</small></div>");
  html += F("<div class='row helptext'><label></label><small>No API key required. Enter your coordinates for Open-Meteo.</small></div>");
  html += F("</div></details></div>");

  flush();
  // Timezone
  html += F("<div class='card narrow' id='timezone-card'><details class='collapse'><summary>Timezone</summary><div class='collapse-body'><p class='card-intro'>Use a POSIX timezone string or a fixed UTC offset so schedules and weather line up with local time.</p>");

  // Mode selector - cleaner row, better labels
  html += F("<div class='row switchline'>");
  html += F("<label>Mode</label>");
  html += F("<div class='inline-options'>");
  html += F("<label class='chip'>");
  html += F("<input type='radio' name='tzMode' value='0' ");
  html += (tzMode==TZ_POSIX ? "checked" : "");
  html += F(" id='tzModePosix'>");
  html += F("<span>POSIX string</span>");
  html += F("</label>");
  html += F("<label class='chip'>");
  html += F("<input type='radio' name='tzMode' value='2' ");
  html += (tzMode==TZ_FIXED ? "checked" : "");
  html += F(">");
  html += F("<span>Fixed offset</span>");
  html += F("</label>");
  html += F("</div></div>"); // end row + inline-options

  // POSIX string input
  html += F("<div class='row'>");
  html += F("<label>Timezone</label>");
  html += F("<input class='in-wide' type='text' name='tzPosix' value='");
  html += tzPosix;
  html += F("' placeholder='ACST-9:30ACDT,M10.1.0,M4.1.0/3'>");
  html += F("</div>");

  // Help text on its own row so it wraps nicely on mobile
  html += F("<div class='row helptext'>");
  html += F("<label></label>");
  html += F("<small>Example POSIX string with DST: ACST-9:30ACDT,M10.1.0,M4.1.0/3</small>");
  html += F("</div>");

  // IANA input + themed select
  html += F("<div class='row'><label>Select Timezone</label>");
  html += F("<div style='flex:1;display:grid;gap:6px'>");
  html += F("<select class='in-med' id='tzIANASelect' name='tzIANA'><option value=''>Select from list</option>");
  addTzOption("UTC", "UTC0");
  addTzOption("Etc/UTC", "UTC0");
  addTzOption("Australia/Adelaide", "ACST-9:30ACDT,M10.1.0,M4.1.0/3");
  addTzOption("Australia/Brisbane", "AEST-10");
  addTzOption("Australia/Broken_Hill", "ACST-9:30ACDT,M10.1.0,M4.1.0/3");
  addTzOption("Australia/Darwin", "ACST-9:30");
  addTzOption("Australia/Hobart", "AEST-10AEDT,M10.1.0,M4.1.0/3");
  addTzOption("Australia/Lord_Howe", "<+1030>-10:30<+11>-11,M10.1.0,M4.1.0");
  addTzOption("Australia/Melbourne", "AEST-10AEDT,M10.1.0,M4.1.0/3");
  addTzOption("Australia/Perth", "AWST-8");
  addTzOption("Australia/Sydney", "AEST-10AEDT,M10.1.0,M4.1.0/3");
  addTzOption("Pacific/Auckland", "NZST-12NZDT,M9.5.0,M4.1.0/3");
  addTzOption("Pacific/Chatham", "<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45");
  addTzOption("Pacific/Fiji", "<+12>-12");
  addTzOption("Pacific/Guam", "ChST-10");
  addTzOption("Pacific/Honolulu", "HST10");
  addTzOption("Pacific/Noumea", "<+11>-11");
  addTzOption("Pacific/Port_Moresby", "<+10>-10");
  addTzOption("Asia/Bangkok", "<+07>-7");
  addTzOption("Asia/Dubai", "<+04>-4");
  addTzOption("Asia/Hong_Kong", "HKT-8");
  addTzOption("Asia/Jakarta", "WIB-7");
  addTzOption("Asia/Kolkata", "IST-5:30");
  addTzOption("Asia/Manila", "PST-8");
  addTzOption("Asia/Seoul", "KST-9");
  addTzOption("Asia/Shanghai", "CST-8");
  addTzOption("Asia/Singapore", "<+08>-8");
  addTzOption("Asia/Tokyo", "JST-9");
  addTzOption("Europe/Amsterdam", "CET-1CEST,M3.5.0,M10.5.0/3");
  addTzOption("Europe/Berlin", "CET-1CEST,M3.5.0,M10.5.0/3");
  addTzOption("Europe/London", "GMT0BST,M3.5.0/1,M10.5.0");
  addTzOption("Europe/Madrid", "CET-1CEST,M3.5.0,M10.5.0/3");
  addTzOption("Europe/Paris", "CET-1CEST,M3.5.0,M10.5.0/3");
  addTzOption("Europe/Rome", "CET-1CEST,M3.5.0,M10.5.0/3");
  addTzOption("America/Anchorage", "AKST9AKDT,M3.2.0,M11.1.0");
  addTzOption("America/Chicago", "CST6CDT,M3.2.0,M11.1.0");
  addTzOption("America/Denver", "MST7MDT,M3.2.0,M11.1.0");
  addTzOption("America/Los_Angeles", "PST8PDT,M3.2.0,M11.1.0");
  addTzOption("America/New_York", "EST5EDT,M3.2.0,M11.1.0");
  addTzOption("America/Phoenix", "MST7");
  addTzOption("America/Toronto", "EST5EDT,M3.2.0,M11.1.0");
  addTzOption("America/Vancouver", "PST8PDT,M3.2.0,M11.1.0");
  addTzOption("Africa/Johannesburg", "SAST-2");
  html += F("</select>");
  html += F("</div>");
  html += F("</div>");
  html += F("<div class='row'><label>Fixed Offset (min)</label><input class='in-sm' type='number' name='tzFixed' value='");
  html += String(tzFixedOffsetMin);
  html += F("'><small>Minutes from UTC</small></div>");
  html += F("</div></details></div>"); // end Timezone card

  flush();
  // Display / Auto backlight
  html += F("<div class='card narrow' id='display-card'><details class='collapse'><summary>Display & Backlight</summary><div class='collapse-body'><p class='card-intro'>Choose the screen type, rotation, and light-sensor backlight behavior.</p>");
  html += F("<div class='row'><label>Display</label><select class='in-med' name='displayType' id='displayTypeSelect'>");
  html += F("<option value='none'");
  html += (!displayEnabled ? " selected" : "");
  html += F(">Disabled</option>");
  html += F("<option value='tft'");
  html += (displayEnabled && displayUseTft ? " selected" : "");
  html += F(">TFT (ST7789)</option>");
  html += F("<option value='oled'");
  html += (displayEnabled && !displayUseTft ? " selected" : "");
  html += F(">OLED (SSD1306)</option></select><small>Applied after reboot</small></div>");
  html += F("<div class='row'><label>Clock Format</label><select class='in-sm' name='clockFormat'>");
  html += F("<option value='24'");
  html += (clockUse24Hour ? " selected" : "");
  html += F(">24 hour</option>");
  html += F("<option value='12'");
  html += (!clockUse24Hour ? " selected" : "");
  html += F(">12 hour</option></select><small>Controls the clock shown on the screen</small></div>");
  html += F("<div class='row' data-tft-only><label>TFT Rotation</label><select class='in-sm' name='tftRotation'>");
  html += F("<option value='0'"); html += (tftRotation == 0 ? " selected" : ""); html += F(">0</option>");
  html += F("<option value='1'"); html += (tftRotation == 1 ? " selected" : ""); html += F(">1</option>");
  html += F("<option value='2'"); html += (tftRotation == 2 ? " selected" : ""); html += F(">2</option>");
  html += F("<option value='3'"); html += (tftRotation == 3 ? " selected" : ""); html += F(">3</option>");
  html += F("</select><small>ST7789 screen orientation (0-3)</small></div>");
  html += F("<div class='row' data-tft-only><label>TFT Size</label><div class='field'><input class='in-xs' type='number' min='120' max='400' name='tftWidth' value='");
  html += String(tftPanelWidth);
  html += F("'><span>x</span><input class='in-xs' type='number' min='120' max='400' name='tftHeight' value='");
  html += String(tftPanelHeight);
  html += F("'></div><small>Saved panel size. Common ST7789 sizes: 170x320, 240x320, 240x240. Applied after reboot.</small></div>");
  html += F("<div class='row switchline' data-tft-only><label>Auto Backlight (LDR)</label><input type='checkbox' name='photoAuto' ");
  html += (photoAutoEnabled ? "checked" : "");
  html += F("><small>Turn off TFT when it is dark</small></div>");
  if (tftBlPin < 0) {
    html += F("<div class='row helptext' data-tft-only><label></label><small>No BL pin set; will use display sleep (backlight stays on).</small></div>");
  }
  int photoRaw = isValidPhotoPin(photoPin) ? analogRead(photoPin) : -1;
  html += F("<div class='row' data-tft-only><label>Photo Raw</label><div class='chip'>");
  if (photoRaw < 0) html += F("--");
  else html += String(photoRaw);
  html += F("</div><small>0-4095 ADC</small></div>");
  #if defined(CONFIG_IDF_TARGET_ESP32)
    html += F("<div class='row' data-tft-only><label>Photo GPIO</label><input class='in-xs' type='number' min='32' max='39' name='photoPin' value='");
    html += String(photoPin);
    html += F("'><small>ADC1 pin (ESP32: GPIO32-39)</small></div>");
  #else
    html += F("<div class='row' data-tft-only><label>Photo-Resistor GPIO</label><input class='in-xs' type='number' min='1' max='40' name='photoPin' value='");
    html += String(photoPin);
    html += F("'><small>ESP32-S3 photo input range: GPIO1-40</small></div>");
  #endif
  html += F("<div class='row' data-tft-only><label>Dark Threshold</label><input class='in-sm' type='number' min='0' max='4095' name='photoThreshold' value='");
  html += String(photoThreshold);
  html += F("'><small>ADC raw value where screen turns off</small></div>");
  html += F("<div class='row switchline' data-tft-only><label>Invert Sensor</label><input type='checkbox' name='photoInvert' ");
  html += (photoInvert ? "checked" : "");
  html += F("><small>Enable if your LDR reads higher when dark</small></div>");
  html += F("</div></details></div>");

  flush();
  // SPI (TFT) config
  html += F("<div class='card narrow' id='advanced-card' data-tft-only><details class='collapse'><summary>TFT Display Pins</summary><div class='collapse-body'><p class='card-intro'>Advanced TFT SPI and backlight pin mapping. These pins are only used when Display is set to TFT.</p>");
  html += F("<div class='row'><label>TFT Size</label><div class='chip'>");
  html += String(tftPanelWidth); html += "x"; html += String(tftPanelHeight);
  html += F("</div><small>Saved display geometry</small></div>");
  html += F("<datalist id='tftPins'>");
  for (int p = 1; p <= uiMaxGpio; ++p) {
    if (!isUnsafeTftPin(p)) { html += F("<option value='"); html += String(p); html += F("'>"); }
  }
  html += F("</datalist>");
  html += F("<datalist id='tftPinsOrNone'><option value='-1'>");
  for (int p = 1; p <= uiMaxGpio; ++p) {
    if (!isUnsafeTftPin(p)) { html += F("<option value='"); html += String(p); html += F("'>"); }
  }
  html += F("</datalist>");
  html += F("<div class='row'><label>SCK</label><input class='in-xs' type='number' min='1' max='");
  html += String(uiMaxGpio);
  html += F("' list='tftPins' name='tftSclk' value='");
  html += String(tftSclkPin); html += F("'></div>");
  html += F("<div class='row'><label>MOSI</label><input class='in-xs' type='number' min='1' max='");
  html += String(uiMaxGpio);
  html += F("' list='tftPins' name='tftMosi' value='");
  html += String(tftMosiPin); html += F("'></div>");
  html += F("<div class='row'><label>CS</label><input class='in-xs' type='number' min='1' max='");
  html += String(uiMaxGpio);
  html += F("' list='tftPins' name='tftCs' value='");
  html += String(tftCsPin); html += F("'></div>");
  html += F("<div class='row'><label>DC</label><input class='in-xs' type='number' min='1' max='");
  html += String(uiMaxGpio);
  html += F("' list='tftPins' name='tftDc' value='");
  html += String(tftDcPin); html += F("'></div>");
  html += F("<div class='row'><label>RST</label><input class='in-xs' type='number' min='-1' max='");
  html += String(uiMaxGpio);
  html += F("' list='tftPinsOrNone' name='tftRst' value='");
  html += String(tftRstPin); html += F("'><small>-1 = not used</small></div>");
  html += F("<div class='row'><label>BL</label><input class='in-xs' type='number' min='-1' max='");
  html += String(uiMaxGpio);
  html += F("' list='tftPinsOrNone' name='tftBl' value='");
  html += String(tftBlPin); html += F("'><small>-1 = not used</small></div>");
  html += F("<div class='row'><label>LCD Brightness (%)</label><input class='in-xs' type='number' id='tftLevel' min='0' max='100' value='100'><button class='btn' type='button' id='btn-tft-bright'>Set</button></div>");
  html += F("<div class='row'><label>Self-Test</label><div class='field'>");
  html += F("<button class='btn-alt' type='button' id='tftSelfTestBtn'>TFT Self-Test</button>");
  html += F("</div></div>");
  html += F("<div class='row helptext'><label></label><small id='tftStatusLine'>Backlight: --</small></div>");
  html += F("<div class='row helptext'><label></label><small>Changing TFT pins requires reboot. ");
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
    html += F("ESP32-S3: avoid 0/3/45/46 (strapping) and 26-37 (flash/PSRAM, module-dependent). GPIO19/20 are allowed but will take over the USB pins.");
  #else
    html += F("Use output-capable GPIO 1-");
    html += String(uiMaxGpio);
    html += F(" excluding 19/20 (USB), 0/45/46 (strapping), 9-14 & 35-38 (flash/PSRAM).");
  #endif
  html += F("</small></div>");
  html += F("</div></details></div>");

  flush();
  // I2C config
  html += F("<div class='card narrow' id='i2c-card'><details class='collapse'><summary>I2C Relay Expander Pins</summary><div class='collapse-body'><p class='card-intro'>SDA and SCL for the PCF8574 relay expanders. Leave these alone unless your expander wiring is different.</p>");
  html += F("<div class='row'><label>SDA</label><input class='in-xs' type='number' min='0' max='48' name='i2cSda' value='");
  html += String(i2cSdaPin); html += F("'></div>");
  html += F("<div class='row'><label>SCL</label><input class='in-xs' type='number' min='0' max='48' name='i2cScl' value='");
  html += String(i2cSclPin); html += F("'></div>");
  html += F("<div class='row helptext'><label></label><small>Changing I2C pins requires reboot. Avoid strapping pins and SPI flash/PSRAM pins. KC868 boards commonly use SDA 4 and SCL 15.</small></div>");
  html += F("</div></details></div>");

  // Zones, run mode, and GPIO fallback pins
  html += F("<div class='card narrow' id='pins-card'><details class='collapse'><summary>Zones & Relay GPIO</summary><div class='collapse-body'><p class='card-intro'>Configure zone operation and assign direct ESP32 GPIO outputs for zone, city-water, tank, and power-supply relays.</p>");
  html += F("<div class='row'><label>Zone Count</label><input class='in-xs' type='number' min='1' max='");
  html += String(MAX_ZONES);
  html += F("' name='zonesMode' value='");
  html += String(zonesCount);
  html += F("'><small>Tank/Mains works with any zone count. Up to ");
  html += String(MAX_ZONES);
  html += F(" zones supported.</small></div>");
  html += F("<div class='row switchline'><label>Run Mode</label>");
#if defined(CARRIER_SINGLE_ZONE_ONLY) && CARRIER_SINGLE_ZONE_ONLY
  html += F("<span>One zone at a time</span><small>Fixed for the mains-powered carrier.</small></div>");
#else
  html += F("<label><input type='checkbox' name='runConcurrent' "); html += (runZonesConcurrent ? "checked" : "");
  html += F("> Run Zones Together</label><small>Unchecked = one at a time. Ensure the power supply can handle multiple valves before enabling concurrent operation.</small></div>");
#endif
  html += F("<div class='grid'>");
  for (uint8_t i=0;i<MAX_ZONES;i++){
    html += F("<div class='row switchline'><label>Zone "); html += String(i+1);
    html += F(" GPIO</label><input class='in-xs' type='number' min='-1' max='"); html += String(uiMaxGpio); html += F("' name='zonePin"); html += String(i);
    html += F("' value='"); html += String(zonePins[i]); html += F("'>");
    html += F("<label class='chip'><input type='checkbox' name='zonePinLow"); html += String(i); html += F("' ");
    html += (zoneGpioActiveLow[i] ? "checked" : "");
    html += F("><span>LOW = ON</span></label><small>-1 = unused</small></div>");
  }
  html += F("<div class='row helptext'><label></label><small>Use output-capable GPIOs only. Avoid boot strapping pins, flash pins, and any pins already used by display, I2C, sensors, or buttons.</small></div>");
  html += F("<div class='row switchline'><label>City Water Relay GPIO</label><input class='in-xs' type='number' min='-1' max='"); html += String(uiMaxGpio); html += F("' name='mainsPin' value='");
  html += String(mainsPin); html += F("'><label class='chip'><input type='checkbox' name='mainsPinLow' ");
  html += (mainsGpioActiveLow ? "checked" : "");
  html += F("><span>LOW = ON</span></label><small>-1 disables mains and frees onboard relay 5 for zone 5. City water relay. Use a check/backflow prevention device.</small></div>");
  html += F("<div class='row switchline'><label>Tank Relay GPIO</label><input class='in-xs' type='number' min='-1' max='"); html += String(uiMaxGpio); html += F("' name='tankPin' value='");
  html += String(tankPin); html += F("'><label class='chip'><input type='checkbox' name='tankPinLow' ");
  html += (tankGpioActiveLow ? "checked" : "");
  html += F("><span>LOW = ON</span></label><small>-1 disables tank output and frees onboard relay 6 for zone 6.</small></div>");
  html += F("<div class='row switchline'><label>Power Supply Relay GPIO</label><input class='in-xs' type='number' min='-1' max='"); html += String(uiMaxGpio); html += F("' name='powerSupplyPin' value='");
  html += String(powerSupplyPin); html += F("'><label class='chip'><input type='checkbox' name='powerSupplyPinLow' ");
  html += (powerSupplyActiveLow ? "checked" : "");
  html += F("><span>LOW = ON</span></label><small>-1 disables. Turns on while any zone or source relay is active.</small></div>");
  html += F("<div class='row'><label>Legacy Default</label><div class='chip'>");
  html += (gpioActiveLow ? "LOW = ON" : "HIGH = ON");
  html += F("</div><small>Used only when loading older saved configs that do not have per-pin polarity values yet.</small></div>");
  html += F("</div>");
  html += F("<div class='row' style='justify-content:flex-end;gap:8px'>");
  html += F("<button class='btn' type='submit'>Save</button>");
  html += F("</div>");
  html += F("</div></details></div>");

  flush();
  // Manual buttons
  html += F("<div class='card narrow' id='buttons-card'><details class='collapse'><summary>Physical Button Pins</summary><div class='collapse-body'><p class='card-intro'>Optional input pins for local controls. Buttons use INPUT_PULLUP, so wire the button to pull the pin LOW when pressed.</p>");
  html += F("<div class='row switchline'><label>Select Button GPIO</label><input class='in-xs' type='number' min='-1' max='"); html += String(uiMaxGpio); html += F("' name='manualSelectPin' value='");
  html += String(manualSelectPin);
  html += F("'><small>-1 to disable. Uses INPUT_PULLUP; press = LOW.</small></div>");
  html += F("<div class='row switchline'><label>Start/Stop Button GPIO</label><input class='in-xs' type='number' min='-1' max='"); html += String(uiMaxGpio); html += F("' name='manualStartPin' value='");
  html += String(manualStartPin);
  html += F("'><small>Toggles the selected zone on/off.</small></div>");
  html += F("<div class='row'><label>Selected Zone</label><div class='sub'>");
  html += zoneNames[manualSelectedZone % zonesCount];
  html += F(" (cycles with Select button)</div></div>");
  html += F("</div></details></div>");

  

  flush();
  html += F("<div class='card narrow' id='no-water-card'><details class='collapse'><summary>No-Watering Periods</summary><div class='collapse-body'><p class='card-intro'>Keep the garden free of automatic watering at chosen times. Scheduled and queued runs are skipped, and running automatic zones stop. Manual watering remains available. Times use the controller timezone. Overnight periods continue into the next day; equal start and end times block the entire selected day.</p><input type='hidden' name='noWaterPresent' value='1'>");
  const char* noWaterDayNames[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
  for (int i = 0; i < NO_WATER_PERIODS; ++i) {
    String key = String("noWater") + i;
    html += F("<fieldset><legend>Period "); html += i + 1; html += F("</legend><label><input type='checkbox' name='"); html += key + "Enabled";
    html += "'"; if (noWaterEnabled[i]) html += " checked"; html += F("> Enabled</label><div class='row'>");

    for (int d = 0; d < 7; ++d) {
      html += F("<label style='min-width:70px'><input type='checkbox' name='"); html += key + "Day" + d; html += "'";

      if (noWaterDays[i] & (1 << d)) html += " checked";
      html += "> "; html += noWaterDayNames[d]; html += "</label>";

    }
    char start[6], end[6];
    snprintf(start, sizeof(start), "%02d:%02d", noWaterStart[i] / 60, noWaterStart[i] % 60);
    snprintf(end, sizeof(end), "%02d:%02d", noWaterEnd[i] / 60, noWaterEnd[i] % 60);
    html += F("</div><div class='row'><label>Start <input type='time' required name='"); html += key + "Start"; html += "' value='"; html += start;
    html += F("'></label><label>End <input type='time' required name='"); html += key + "End"; html += "' value='"; html += end; html += F("'></label></div></fieldset>");

  }
  html += F("</div></details></div>");
  flush();
  // Custom styles for the embeddable schedule page
  html += F("<div class='card narrow' id='schedule-html-card'><details class='collapse'><summary>Schedule HTML Styles</summary><div class='collapse-body'><p class='card-intro'>Add CSS rules to customise the embeddable <code>/schedule-html</code> page. These rules are placed after the built-in styles in the page header.</p>");
  html += F("<div class='row'><label for='scheduleHtmlCss'>Custom CSS</label><textarea id='scheduleHtmlCss' name='scheduleHtmlCss' maxlength='4096' rows='10' spellcheck='false' placeholder='.schedule-heading { color: #2563eb; }'>");
  // Escaping a 4 KB custom stylesheet can expand it to 24 KB.
  for (size_t pos = 0; pos < scheduleHtmlCustomCss.length(); pos += 256) {
    html += htmlEscape(scheduleHtmlCustomCss.substring(pos, pos + 256));

  }

  html += F("</textarea><small>Up to 4096 characters. Leave blank to use only the built-in styles.</small></div></div></details></div>");

  flush();
  // MQTT
  html += F("<div class='card narrow' id='mqtt-card'><details class='collapse'><summary>MQTT Integration</summary><div class='collapse-body'><p class='card-intro'>Publish controller status and accept simple commands from Home Assistant or another MQTT client.</p>");
  html += F("<div class='row switchline'><label>Enable MQTT</label><input type='checkbox' name='mqttEnabled' "); html += (mqttEnabled ? "checked" : ""); html += F("></div>");
  html += F("<div class='row'><label>Broker Host</label><input class='in-wide' type='text' name='mqttBroker' value='"); html += mqttBroker; html += F("'></div>");
  html += F("<div class='row'><label>Port</label><input class='in-xs' type='number' name='mqttPort' value='"); html += String(mqttPort); html += F("'></div>");
  html += F("<div class='row'><label>User</label><input class='in-med' type='text' name='mqttUser' value='"); html += mqttUser; html += F("'></div>");
  html += F("<div class='row'><label>Password</label><input class='in-med' type='text' name='mqttPass' value='"); html += mqttPass; html += F("'></div>");
  html += F("<div class='row'><label>Base Topic</label><input class='in-med' type='text' name='mqttBase' value='"); html += mqttBase; html += F("'><small>e.g. espirrigation</small></div>");
  html += F("</div></details></div>");

#if ENABLE_OTA
  html += F("<div class='card narrow' id='ota-card'><details class='collapse'><summary>Firmware Updates</summary><div class='collapse-body'><p class='card-intro'>Install a compiled application image directly from a browser, with ArduinoOTA retained as a second network update method.</p>");
  html += F("<div class='row'><label>Browser OTA</label><div class='sub'>");
  html += otaPassword.length() ? F("Password configured") : F("Disabled until a password is set");
  html += F("</div></div><div class='row'><label>OTA Username</label><div class='sub'><code>admin</code></div></div>");
  html += F("<div class='row'><label>New OTA Password</label><input class='in-med' type='password' name='otaPassword' minlength='8' maxlength='64' autocomplete='new-password' placeholder='Leave blank to keep current password'><small>8-64 characters. Used by both Browser OTA and ArduinoOTA. The current password is never displayed.</small></div>");
  html += F("<div class='row'><label>Firmware build</label><div>");
  html += ESP.getChipModel(); html += F(" &middot; "); html += kFirmwareBuildDate;
  html += F("</div></div><div class='row'><label>Upload firmware</label><div>");
  if (otaPassword.length()) html += F("<a class='btn-alt' href='/update'>Open Browser OTA</a>");
  else html += F("<small>Save an OTA password to enable Browser OTA.</small>");
  html += F("</div></div>");
  html += F("</div></details></div>");
#endif

  html += F("</form>");

  // quick-actions + timezone JS
  html += F("<script>");
  // Merge related sections without changing control names, IDs or form ownership.
  html += F("[['smart-card','Smart Watering & Delays',['delays-card']],['tank-card','Water & Rain',['rain-card']],['weather-card','Forecast & Timezone',['timezone-card']],['pins-card','Hardware & Buttons',['i2c-card','buttons-card']],['display-card','Display & TFT Pins',['advanced-card']]].forEach(([id,title,children])=>{const parent=document.getElementById(id);if(!parent)return;parent.querySelector('summary').textContent=title;const body=parent.querySelector('.collapse-body');children.forEach(childId=>{const child=document.getElementById(childId);if(!child)return;const heading=document.createElement('h3');heading.textContent=child.querySelector('summary').textContent;const content=child.querySelector('.collapse-body');const section=document.createElement('section');section.id=childId;section.className='setup-merged';if(child.hasAttribute('data-tft-only'))section.setAttribute('data-tft-only','');section.append(heading);while(content.firstChild)section.append(content.firstChild);body.append(section);child.remove();document.querySelector('.setup-nav a[href=\\\"#'+childId+'\\\"]')?.remove();});const link=document.querySelector('.setup-nav a[href=\\\"#'+id+'\\\"]');if(link)link.textContent=title;});");
  html += F("document.querySelectorAll('#setupForm>.card.narrow').forEach(card=>{const body=card.querySelector('.collapse-body');if(!body)return;const actions=document.createElement('div');actions.className='setup-card-save';const button=document.createElement('button');button.className='btn setup-save';button.type='submit';button.textContent='Save Changes';actions.append(button);body.append(actions);});");
  html += F("function revealSetupSection(){const id=location.hash.slice(1);const target=document.getElementById(id);if(!target||!target.closest('#setupForm'))return;let node=target;while(node){if(node.tagName==='DETAILS')node.open=true;node=node.parentElement;}const details=target.querySelector('details');if(details)details.open=true;target.scrollIntoView({block:'start'});}document.querySelectorAll('.setup-nav,.setup-badges').forEach(nav=>nav.addEventListener('click',event=>{const link=event.target.closest('a');if(!link)return;event.preventDefault();history.replaceState(null,'',link.hash);revealSetupSection();}));window.addEventListener('hashchange',revealSetupSection);if(location.hash)revealSetupSection();");
  html += F(R"UI(
{
  const search=document.getElementById('findSetting'),count=document.getElementById('foundSettings');
  const items=[...document.querySelectorAll('#setupForm summary,#setupForm h3,#setupForm label,#setupForm th')];
  let hits=[],index=-1;
  function next(){
    if(!hits.length)return;
    hits[index]?.classList.remove('found');
    index=(index+1)%hits.length;
    const item=hits[index];
    item.closest('details')?.setAttribute('open','');
    item.classList.add('found');
    item.scrollIntoView({block:'center',behavior:'instant'});
    count.textContent=(index+1)+' of '+hits.length;
  }
  search.oninput=()=>{
    hits[index]?.classList.remove('found');index=-1;
    const q=search.value.trim().toLowerCase();
    hits=q?items.filter(el=>el.textContent.toLowerCase().includes(q)&&!el.closest('[hidden],[data-tft-only][style*="display: none"]')):[];
    count.textContent=q?(hits.length?hits.length+' matches':'No matches'):'';
  };
  search.onkeydown=e=>{if(e.key==='Enter'){e.preventDefault();next()}};
  document.getElementById('findNext').onclick=next;
}
)UI");
  html += F("async function post(path, body){try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body});if(!r.ok)throw Error();return true;}catch(e){alert('Command failed. Check the connection and retry.');return false;}}");
  html += F("const g=id=>document.getElementById(id);");
  html += F("let setupTempUnit='"); html += temperatureUnitChar(); html += F("';const tempUnitSel=g('tempUnitSelect');");
  html += F("tempUnitSel?.addEventListener('change',()=>{const next=tempUnitSel.value==='F'?'F':'C';if(next===setupTempUnit)return;document.querySelectorAll('[data-smart-temp]').forEach(el=>{const v=parseFloat(el.value);if(Number.isFinite(v))el.value=(next==='F'?(v*9/5+32):(v-32)*5/9).toFixed(1);});document.querySelectorAll('[data-temp-unit]').forEach(el=>el.textContent=next);setupTempUnit=next;});");
  html += F(R"SMARTJS(
(function(){
  const form=document.getElementById('setupForm');
  const field=name=>form.elements.namedItem(name);
  const thresholds=['smartCoolTemp','smartHotTemp','smartVeryHotTemp'];
  function update(){
    const fahrenheit=field('tempUnit').value==='F';
    const values=thresholds.map(name=>{
      const input=field(name);
      input.min=fahrenheit?'-22':'-30';
      input.max=fahrenheit?'140':'60';
      return input.value.trim()===''?NaN:Number(input.value);
    });
    const [cool,hot,veryHot]=values;
    field('smartHotTemp').setCustomValidity(cool<hot && hot<veryHot?'':'Use Cool < Hot < Very Hot.');
    const shown=value=>value.toFixed(1)+' '+(fahrenheit?'F':'C');
    document.getElementById('smartNormalRange').textContent=Number.isFinite(cool)&&Number.isFinite(hot)?shown(cool)+' to below '+shown(hot):'';
  }
  form.addEventListener('input',update);
  form.addEventListener('change',update);
  update();
})();
)SMARTJS");

  html += F("function addRipple(e){const t=e.currentTarget; if(t.disabled) return; const rect=t.getBoundingClientRect();");
  html += F("const size=Math.max(rect.width,rect.height); const x=(e.clientX|| (rect.left+rect.width/2)) - rect.left - size/2;");
  html += F("const y=(e.clientY|| (rect.top+rect.height/2)) - rect.top - size/2;");
  html += F("const r=document.createElement('span'); r.className='ripple'; r.style.width=size+'px'; r.style.height=size+'px';");
  html += F("r.style.left=x+'px'; r.style.top=y+'px'; const old=t.querySelector('.ripple'); if(old) old.remove(); t.appendChild(r);");
  html += F("setTimeout(()=>{r.remove();},520);}");
  html += F("document.querySelectorAll('.btn,.btn-alt').forEach(el=>{el.addEventListener('pointerdown',addRipple);});");
  html += F("const savedUrl=new URL(location.href);if(savedUrl.searchParams.get('saved')==='1'){savedUrl.searchParams.delete('saved');history.replaceState(null,'',savedUrl);const c=g('save-confirm');if(c){c.classList.add('show');setTimeout(()=>c.classList.remove('show'),3500);}}");
  html += F("g('setupForm')?.addEventListener('submit',()=>{setupSaving=true;clearTimeout(setupStatusTimer);if(setupStatusController)setupStatusController.abort();document.querySelectorAll('#setupForm .setup-save').forEach(b=>{b.textContent='Saving...';setTimeout(()=>{b.disabled=true;},0);});});");
  html += F("g('btn-toggle-backlight')?.addEventListener('click',()=>post('/toggleBacklight','x=1'));");
  html += F("g('btn-clear-cooldown')?.addEventListener('click',async()=>{const b=g('btn-clear-cooldown');const old=b?b.textContent:'';if(b){b.disabled=true;b.textContent='Clearing...';}try{if(!await post('/clear_cooldown','x=1')){if(b){b.disabled=false;b.textContent=old}return}if(b)b.textContent='After-Rain Delay Cleared';setTimeout(()=>location.reload(),350);}catch(e){console.error(e);if(b){b.disabled=false;b.textContent='Clear Failed';setTimeout(()=>{b.textContent=old;},1500);}}});");
  html += F("g('btn-pause-24')?.addEventListener('click',()=>post('/pause','sec=86400'));");
  html += F("g('btn-pause-7d')?.addEventListener('click',()=>post('/pause','sec='+(7*86400)));");
  html += F("g('btn-resume')?.addEventListener('click',()=>post('/resume','x=1'));");
  html += F("g('btn-tft-bright')?.addEventListener('click',async()=>{const v=g('tftLevel'); if(!v) return; let n=parseInt(v.value||'100'); if(isNaN(n)) n=100; n=Math.min(100,Math.max(0,n)); v.value=n; try{await post('/tft_brightness','level='+n);}catch(e){console.error(e)}});");
  html += F("g('tftSelfTestBtn')?.addEventListener('click',async()=>{");
  html += F("  if(!confirm('Run TFT self-test now?')) return;");
  html += F("  try{const r=await fetch('/tft_selftest'); const t=await r.text(); alert(t||'TFT self-test done');}catch(e){alert('TFT self-test failed');}");
  html += F("  loadTftStatus();");
  html += F("});");
  html += F("const displayTypeSel=g('displayTypeSelect');");
  html += F("function syncDisplaySetup(){const isTft=displayTypeSel&&displayTypeSel.value==='tft';document.querySelectorAll('[data-tft-only]').forEach(el=>{el.style.display=isTft?'':'none';});}");
  html += F("displayTypeSel?.addEventListener('change',syncDisplaySetup);syncDisplaySetup();");
  html += F(R"SETUPSTATUS(
let setupSaving=false, setupStatusTimer=null, setupStatusRequest=null, setupStatusController=null;
function fetchSetupStatus(){
  if(setupSaving || document.hidden) return Promise.resolve(null);
  if(setupStatusRequest) return setupStatusRequest;
  setupStatusController=new AbortController();
  const timeout=setTimeout(()=>setupStatusController?.abort(),8000);
  setupStatusRequest=fetch('/status',{cache:'no-store',signal:setupStatusController.signal})
    .then(r=>{if(!r.ok)throw Error('Status unavailable');return r.json();})
    .finally(()=>{clearTimeout(timeout);setupStatusRequest=null;setupStatusController=null;});
  return setupStatusRequest;
}
let refreshingSetup=false;
async function refreshSetupStatus(){
  clearTimeout(setupStatusTimer);
  if(setupSaving || document.hidden || refreshingSetup) return;
  const displayOpen=document.querySelector('#display-card details[open]');
  const smartOpen=document.querySelector('#smart-card details[open]');
  if(!displayOpen && !smartOpen) return;
  refreshingSetup=true;
  try {await Promise.all([displayOpen && loadTftStatus(),smartOpen && loadMoistureStatus()]);}
  finally {
    refreshingSetup=false;
    if(!setupSaving && !document.hidden) setupStatusTimer=setTimeout(refreshSetupStatus,5000);
  }
}
document.querySelectorAll('#smart-card details,#display-card details').forEach(d=>d.addEventListener('toggle',refreshSetupStatus));
document.addEventListener('visibilitychange',refreshSetupStatus);


window.addEventListener('pagehide',()=>{setupSaving=true;clearTimeout(setupStatusTimer);setupStatusController?.abort();});
window.addEventListener('pageshow',e=>{if(e.persisted){setupSaving=false;document.querySelectorAll('#setupForm .setup-save').forEach(b=>{b.disabled=false;b.textContent='Save Changes';});refreshSetupStatus();}});
)SETUPSTATUS");

  html += F("async function loadTftStatus(){");
  html += F("  const el=g('tftStatusLine'); if(!el) return;");
  html += F("  try{const st=await fetchSetupStatus(); if(!st)return;");
  html += F("    const pin=st.tftBlPin; const pwm=!!st.tftPwm; const on=!!st.tftBlOn; const disp=!!st.tftDisplayOn;");
  html += F("    const pct=(typeof st.tftBrightnessPct==='number')?st.tftBrightnessPct:0;");
  html += F("    if(typeof pin==='number' && pin>=0){");
  html += F("      const mode=pwm?'PWM':'ON/OFF'; el.textContent='Backlight: '+mode+' '+pct+'% (pin '+pin+') '+(on?'on':'off');");
  html += F("    } else {");
  html += F("      el.textContent='Backlight: display '+(disp?'on':'off');");
  html += F("    }");
  html += F("  }catch(e){ el.textContent='Backlight: --'; }");
  html += F("}");
  html += F("async function loadMoistureStatus(){");
  html += F("  const rawEl=g('moistureLiveRaw'); const pctEl=g('moistureLivePct'); const hint=g('moistureLiveHint');");
  html += F("  if(!rawEl&&!pctEl&&!hint) return;");
  html += F("  try{const st=await fetchSetupStatus(); if(!st)return;");
  html += F("    const en=!!st.moistureEnabled; const raw=(typeof st.moistureRaw==='number')?st.moistureRaw:-1; const pct=(typeof st.moisturePct==='number')?st.moisturePct:-1; const volume=(typeof st.moistureVolumePct==='number')?st.moistureVolumePct:-1; const meteo=st.moistureSource==='meteo';");
  html += F("    if(rawEl) rawEl.textContent=meteo?('Water volume: '+(en&&volume>=0?Math.round(volume)+'%':'--')):('Raw: '+(en&&raw>=0?raw:'--'));");
  html += F("    if(pctEl) pctEl.textContent='Wet: '+(en&&pct>=0?(Math.round(pct)+'%'):'--');");
  html += F("    if(hint){");
  html += F("      if(!en) hint.textContent='Enable ground moisture and save to start readings.';");
  html += F("      else if(meteo) hint.textContent=pct<0?'Open-Meteo soil moisture unavailable. Skip inactive.':'Open-Meteo 0-1 cm volume: 8% = 5% wet, 18% = 25%, 23% = 50%, 36% = 100%.'+(st.moistureSkip?' Skip is active.':'');");
  html += F("      else if(raw<0) hint.textContent='No valid ADC reading. Check the GPIO and wiring.';");
  html += F("      else hint.textContent='Use the raw value to set Dry and Wet calibration points.'+(st.moistureSkip?' Skip is active.':'');");
  html += F("    }");
  html += F("  }catch(e){ if(hint) hint.textContent='Moisture reading unavailable.'; }");
  html += F("}");

  // === Timezone loading from Nayarsystems posix_tz_db with fallback ===
  html += F("const TZ_DB_URL='https://raw.githubusercontent.com/nayarsystems/posix_tz_db/master/zones.json';");

  html += F("const tzInput=document.getElementsByName('tzIANA')[0]||null;");
  html += F("const tzPosixInput=document.getElementsByName('tzPosix')[0]||null;");
  html += F("const tzSel=g('tzIANASelect');");

  // Built-in zones are shown immediately; the remote database can add more.
  html += F("const BUILTIN_ZONES={");
  html += F("'UTC':'UTC0','Etc/UTC':'UTC0',");
  html += F("'Australia/Adelaide':'ACST-9:30ACDT,M10.1.0,M4.1.0/3',");
  html += F("'Australia/Brisbane':'AEST-10',");
  html += F("'Australia/Broken_Hill':'ACST-9:30ACDT,M10.1.0,M4.1.0/3',");
  html += F("'Australia/Darwin':'ACST-9:30',");
  html += F("'Australia/Hobart':'AEST-10AEDT,M10.1.0,M4.1.0/3',");
  html += F("'Australia/Lord_Howe':'<+1030>-10:30<+11>-11,M10.1.0,M4.1.0',");
  html += F("'Australia/Melbourne':'AEST-10AEDT,M10.1.0,M4.1.0/3',");
  html += F("'Australia/Perth':'AWST-8',");
  html += F("'Australia/Sydney':'AEST-10AEDT,M10.1.0,M4.1.0/3',");
  html += F("'Pacific/Auckland':'NZST-12NZDT,M9.5.0,M4.1.0/3',");
  html += F("'Pacific/Chatham':'<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45',");
  html += F("'Pacific/Fiji':'<+12>-12',");
  html += F("'Pacific/Guam':'ChST-10',");
  html += F("'Pacific/Honolulu':'HST10',");
  html += F("'Pacific/Noumea':'<+11>-11',");
  html += F("'Pacific/Port_Moresby':'<+10>-10',");
  html += F("'Asia/Bangkok':'<+07>-7',");
  html += F("'Asia/Dubai':'<+04>-4',");
  html += F("'Asia/Hong_Kong':'HKT-8',");
  html += F("'Asia/Jakarta':'WIB-7',");
  html += F("'Asia/Kolkata':'IST-5:30',");
  html += F("'Asia/Manila':'PST-8',");
  html += F("'Asia/Seoul':'KST-9',");
  html += F("'Asia/Shanghai':'CST-8',");
  html += F("'Asia/Singapore':'<+08>-8',");
  html += F("'Asia/Tokyo':'JST-9',");
  html += F("'Europe/Amsterdam':'CET-1CEST,M3.5.0,M10.5.0/3',");
  html += F("'Europe/Berlin':'CET-1CEST,M3.5.0,M10.5.0/3',");
  html += F("'Europe/London':'GMT0BST,M3.5.0/1,M10.5.0',");
  html += F("'Europe/Madrid':'CET-1CEST,M3.5.0,M10.5.0/3',");
  html += F("'Europe/Paris':'CET-1CEST,M3.5.0,M10.5.0/3',");
  html += F("'Europe/Rome':'CET-1CEST,M3.5.0,M10.5.0/3',");
  html += F("'America/Anchorage':'AKST9AKDT,M3.2.0,M11.1.0',");
  html += F("'America/Chicago':'CST6CDT,M3.2.0,M11.1.0',");
  html += F("'America/Denver':'MST7MDT,M3.2.0,M11.1.0',");
  html += F("'America/Los_Angeles':'PST8PDT,M3.2.0,M11.1.0',");
  html += F("'America/New_York':'EST5EDT,M3.2.0,M11.1.0',");
  html += F("'America/Phoenix':'MST7',");
  html += F("'America/Toronto':'EST5EDT,M3.2.0,M11.1.0',");
  html += F("'America/Vancouver':'PST8PDT,M3.2.0,M11.1.0',");
  html += F("'Africa/Johannesburg':'SAST-2'");
  html += F("};");

  // Helper to populate the select + sync inputs from a map of { IANA: POSIX }
  html += F("function buildTzOptions(zones){");
  html += F(" if(!tzSel||!tzInput) return;");

  html += F(" const current=tzInput.value||'';");
  html += F(" tzSel.innerHTML='<option value=\"\">Select from list</option>';");

  html += F(" const names=Object.keys(zones).sort();");
  html += F(" names.forEach(name=>{");
  html += F("   const opt=document.createElement('option');");
  html += F("   opt.value=name;");
  html += F("   opt.textContent=name;");
  html += F("   opt.dataset.posix=zones[name];");
  html += F("   if(current===name) opt.selected=true;");
  html += F("   tzSel.appendChild(opt);");
  html += F(" });");

  // If tzInput already has a valid value, sync POSIX
  html += F(" if(current && zones[current] && tzPosixInput){");
  html += F("   tzInput.value=current;");
  html += F("   tzPosixInput.value=zones[current];");
  html += F(" }");

  // Try to guess browser zone if empty and available
  html += F(" if(!current && window.Intl && Intl.DateTimeFormat){");
  html += F("   const guess=Intl.DateTimeFormat().resolvedOptions().timeZone;");
  html += F("   if(guess && zones[guess]){");
  html += F("     tzInput.value=guess;");
  html += F("     if(tzPosixInput) tzPosixInput.value=zones[guess];");
  html += F("     for(const opt of tzSel.options){");
  html += F("       if(opt.value===guess){opt.selected=true;break;}");
  html += F("     }");
  html += F("   }");
  html += F(" }");

  // When user picks a zone, update IANA + POSIX fields
  html += F(" tzSel.addEventListener('change',()=>{");
  html += F("   const val=tzSel.value;");
  html += F("   if(!val) return;");
  html += F("   tzInput.value=val;");
  html += F("   const posix=zones[val]||tzSel.options[tzSel.selectedIndex]?.dataset.posix||'';");
  html += F("   if(tzPosixInput && posix) tzPosixInput.value=posix;");
  html += F("   const mode=g('tzModePosix'); if(mode) mode.checked=true;");
  html += F(" });");
  html += F("}"); // end buildTzOptions

  // Tank card always shown now (no toggle)

  html += F("async function loadTimezones(){");
  html += F(" if(!tzSel||!tzInput) return;");

  html += F(" buildTzOptions(BUILTIN_ZONES);");
  html += F(" if(Intl.supportedValuesOf){try{const intlZones=Intl.supportedValuesOf('timeZone');intlZones.forEach(n=>{if(!BUILTIN_ZONES[n])BUILTIN_ZONES[n]='';});buildTzOptions(BUILTIN_ZONES);}catch(e){}}");

  html += F(" try{");
  html += F("   const res=await fetch(TZ_DB_URL);");
  html += F("   if(!res.ok) throw new Error('HTTP '+res.status);");
  html += F("   const zones=await res.json();");
  html += F("   buildTzOptions(Object.assign({},BUILTIN_ZONES,zones));");
  html += F(" }catch(e){");
  html += F("   console.error('tz load failed, using built-in zones',e);");
  html += F(" }");
  html += F("}");

  html += F("function initThemeToggle(){");
  html += F("  let saved=localStorage.getItem('theme');");
  html += F("  if(saved!=='light'&&saved!=='dark'){saved=(window.matchMedia&&window.matchMedia('(prefers-color-scheme: dark)').matches)?'dark':'light';}");

  html += F("  document.documentElement.setAttribute('data-theme', saved);");
  html += F("  const cb=document.getElementById('themeToggle');");
  html += F("  if(cb){cb.checked=(saved==='dark');cb.addEventListener('change',()=>{");
  html += F("    const next=cb.checked?'dark':'light';document.documentElement.setAttribute('data-theme', next);localStorage.setItem('theme', next);");
  html += F("  });}");
  html += F("}");
  html += F("initThemeToggle();");
  html += F(R"UI(const tzDetails=document.getElementById('timezone-card')?.closest('details');
if(!tzDetails||tzDetails.open)loadTimezones();
else tzDetails.addEventListener('toggle',()=>{if(tzDetails.open)loadTimezones()},{once:true});)UI");
  html += F("refreshSetupStatus();");
  // === END TZ CODE ===

  html += F("</script>");

  html += F("</div></body></html>");

  flush();
  server.sendContent("");
}

// ---------- Schedule POST (per-zone card or full form) ----------
void handleSubmit() {
  HttpScope _scope;
  auto clampInt = [](int v, int lo, int hi) -> int {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
  };

  // If onlyZone is present -> only update that zone from fields in this form
  if (server.hasArg("onlyZone")) {
    int z = server.arg("onlyZone").toInt();
    if (z >= 0 && z < (int)MAX_ZONES) {
      // Zone name
      if (server.hasArg("zoneName"+String(z))) {
        String nm=cleanName(server.arg("zoneName"+String(z)));
        if (nm.length()) zoneNames[z]=nm;
      }
      // Times / duration
      if (server.hasArg("startHour"+String(z)))  startHour[z]  = clampInt(server.arg("startHour"+String(z)).toInt(), 0, 23);
      if (server.hasArg("startMin"+String(z)))   startMin[z]   = clampInt(server.arg("startMin"+String(z)).toInt(), 0, 59);
      if (server.hasArg("startHour2"+String(z))) startHour2[z] = clampInt(server.arg("startHour2"+String(z)).toInt(), 0, 23);
      if (server.hasArg("startMin2"+String(z)))  startMin2[z]  = clampInt(server.arg("startMin2"+String(z)).toInt(), 0, 59);
      if (server.hasArg("durationMin"+String(z))) durationMin[z]=clampInt(server.arg("durationMin"+String(z)).toInt(), 0, 600);
      if (server.hasArg("durationSec"+String(z))) durationSec[z]=clampInt(server.arg("durationSec"+String(z)).toInt(), 0, 59);
      if (server.hasArg("duration2Min"+String(z))) duration2Min[z]=clampInt(server.arg("duration2Min"+String(z)).toInt(), 0, 600);
      if (server.hasArg("duration2Sec"+String(z))) duration2Sec[z]=clampInt(server.arg("duration2Sec"+String(z)).toInt(), 0, 59);
      enableStartTime2[z] = server.hasArg("enableStartTime2"+String(z));
      zoneWindDelayEnabled[z] = server.hasArg("zoneWindDelay"+String(z));
      // Days
      for (int d=0; d<7; d++) days[z][d] = server.hasArg("day"+String(z)+"_"+String(d));

      saveSchedule(); saveConfig();
      server.sendHeader("Location","/",true); server.send(302,"text/plain","");
      return;
    }
  }

  // Otherwise: legacy full update of all zones (expects all fields present)
  for (int z=0; z<(int)MAX_ZONES; z++) {
    for (int d=0; d<7; d++) days[z][d] = server.hasArg("day"+String(z)+"_"+String(d));
    if (server.hasArg("zoneName"+String(z))) {
      String nm=cleanName(server.arg("zoneName"+String(z)));
      if (nm.length()) zoneNames[z]=nm;
    }
    if (server.hasArg("startHour"+String(z)))  startHour[z]  = clampInt(server.arg("startHour"+String(z)).toInt(), 0, 23);
    if (server.hasArg("startMin"+String(z)))   startMin[z]   = clampInt(server.arg("startMin"+String(z)).toInt(), 0, 59);
    if (server.hasArg("startHour2"+String(z))) startHour2[z] = clampInt(server.arg("startHour2"+String(z)).toInt(), 0, 23);
    if (server.hasArg("startMin2"+String(z)))  startMin2[z]  = clampInt(server.arg("startMin2"+String(z)).toInt(), 0, 59);
    if (server.hasArg("durationMin"+String(z))) durationMin[z]=clampInt(server.arg("durationMin"+String(z)).toInt(), 0, 600);
    if (server.hasArg("durationSec"+String(z))) durationSec[z]=clampInt(server.arg("durationSec"+String(z)).toInt(), 0, 59);
    if (server.hasArg("duration2Min"+String(z))) duration2Min[z]=clampInt(server.arg("duration2Min"+String(z)).toInt(), 0, 600);
    if (server.hasArg("duration2Sec"+String(z))) duration2Sec[z]=clampInt(server.arg("duration2Sec"+String(z)).toInt(), 0, 59);
    enableStartTime2[z] = server.hasArg("enableStartTime2"+String(z));
    zoneWindDelayEnabled[z] = server.hasArg("zoneWindDelay"+String(z));
  }
  saveSchedule(); saveConfig();
  if (server.hasArg("ajax")) { server.send(200,"text/plain","OK"); return; }
  server.sendHeader("Location","/",true); server.send(302,"text/plain","");
}

static String htmlEscape(const String& s) {
  String out;
  out.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') out += F("&amp;");
    else if (c == '<') out += F("&lt;");
    else if (c == '>') out += F("&gt;");
    else if (c == '"') out += F("&quot;");
    else if (c == '\'') out += F("&#39;");
    else out += c;
  }
  return out;
}

// Full-day schedule for embedding in local dashboards. This endpoint does not operate valves.
static bool scheduleSlotToday(int zone, int weekday, int slot) {
  if (zone < 0 || zone >= (int)zonesCount || zone >= (int)MAX_ZONES) return false;
  if (weekday < 0 || weekday > 6 || !days[zone][weekday]) return false;
  if (slot != 1 && slot != 2) return false;
  if (slot == 2 && !enableStartTime2[zone]) return false;
  const int hour = slot == 1 ? startHour[zone] : startHour2[zone];
  const int minute = slot == 1 ? startMin[zone] : startMin2[zone];
  return hour >= 0 && hour < 24 && minute >= 0 && minute < 60 && durationForSlot(zone, slot) > 0;
}

static String scheduleTimeRange(int zone, int slot, const struct tm& today) {
  struct tm start = today;
  start.tm_hour = slot == 1 ? startHour[zone] : startHour2[zone];
  start.tm_min = slot == 1 ? startMin[zone] : startMin2[zone];
  start.tm_sec = 0;
  start.tm_isdst = -1;
  const time_t begin = mktime(&start);
  char clock[16];
  strftime(clock, sizeof(clock), "%H:%M", &start);
  String result(clock);
  if (!smartRunTime2Allowed(slot)) return result + F(" &mdash; skipped (temperature threshold)");
  const unsigned long duration = smartWateringDurationForSlot(zone, slot);
  if (duration == 0) return result + F(" &mdash; skipped (Smart Watering)");
  const time_t finish = begin + duration;
  struct tm end;
  if (!localtime_r(&finish, &end)) return result;
  strftime(clock, sizeof(clock), end.tm_sec ? "%H:%M:%S" : "%H:%M", &end);
  result += F(" &ndash; ");
  result += clock;
  if (end.tm_year != start.tm_year || end.tm_yday != start.tm_yday) {
    char date[16];
    strftime(date, sizeof(date), "%Y-%m-%d", &end);
    result += F(" ("); result += date; result += ')';
  }
  return result;
}

void handleScheduleHtml() {
  HttpScope _scope;
  const time_t now = time(nullptr);
  struct tm today;
  const bool clockReady = now >= 1609459200 && localtime_r(&now, &today);
  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open page. Please retry.");
    return;
  }
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html; charset=utf-8", "");
  html += F("<!doctype html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><meta http-equiv='refresh' content='60'><title>Today's Schedule</title><style>");
  html += F(":root{color-scheme:light dark}*{box-sizing:border-box}body{margin:0;padding:16px;font:15px/1.5 system-ui,sans-serif;background:#fff;color:#202b33}main{max-width:800px;margin:auto}h1{font-size:1.3rem;margin:0 0 4px}p{margin:4px 0 12px;color:#52616b}table{width:100%;border-collapse:collapse}th,td{text-align:left;vertical-align:top;padding:10px 8px;border-bottom:1px solid #dce2e6}th{overflow-wrap:anywhere}th:first-child{width:35%}.time{display:inline-block;margin-right:12px}@media(prefers-color-scheme:dark){body{background:#1c2228;color:#edf2f5}p{color:#b5c1ca}th,td{border-color:#394650}}</style>");
  if (scheduleHtmlCustomCss.length()) {
    html += F("<style id='schedule-custom-styles'>");
    html += scheduleHtmlCustomCss;
    html += F("</style>");
  }
  html += F("</head><body class='schedule-page'><main class='schedule-content'><h1 class='schedule-heading'>Today's Schedule</h1>");
  if (!clockReady) {
    html += F("<p class='schedule-status'>Waiting for the controller clock to synchronize.</p>");
  } else {
    char date[40];
    strftime(date, sizeof(date), "%A, %d %B %Y", &today);
    html += F("<p class='schedule-date'>"); html += date; html += F("</p>");
    html += F("<table class='schedule-table'><thead class='schedule-columns'><tr><th scope='col'>Zone</th><th scope='col'>Start &ndash; End</th></tr></thead><tbody>");
    bool any = false;
    for (int z = 0; z < (int)zonesCount && z < (int)MAX_ZONES; ++z) {
      const bool first = scheduleSlotToday(z, today.tm_wday, 1);
      const bool second = scheduleSlotToday(z, today.tm_wday, 2);
      if (!first && !second) continue;
      any = true;
      String name = zoneNames[z];
      name.trim();
      if (!name.length()) name = String("Zone ") + String(z + 1);
      html += F("<tr class='schedule-zone'><th class='schedule-zone-name' scope='row'>"); html += htmlEscape(name); html += F("</th><td class='schedule-times'>");
      const bool secondEarlier = second && (!first || startHour2[z] * 60 + startMin2[z] < startHour[z] * 60 + startMin[z]);
      for (int order = 0; order < 2; ++order) {
        const int slot = secondEarlier ? 2 - order : 1 + order;
        if ((slot == 1 && !first) || (slot == 2 && !second)) continue;
        html += F("<span class='time schedule-time'>"); html += scheduleTimeRange(z, slot, today); html += F("</span>");
      }
      html += F("</td></tr>");
    }
    html += F("</tbody></table>");
    if (!any) html += F("<p class='schedule-status'>No watering scheduled today.</p>");
  }
  html += F("</main></body></html>");
  html.flush();
  server.sendContent("");
}

static String compactRunDetailText(const String& temp, const String& hum, const String& wind, const String& cond, String city) {
  city.replace(F("; Current Runtime Factor: "), F("; Factor "));
  city.replace(F("; Ground Moisture: "), F("; Moisture "));
  city.replace(F("No valid reading"), F("No reading"));

  String details;
  details.reserve(96 + city.length());
  details += temp; details += F("C, ");
  details += hum; details += F("%, ");
  details += wind; details += F("m/s, ");
  details += cond;
  if (city.length()) {
    details += F(" @ ");
    details += city;
  }
  return details;
}

static String runDurationText(unsigned long seconds) {
  char buf[32];
  if (seconds >= 3600)
    snprintf(buf, sizeof(buf), "%luh %02lum %02lus", seconds / 3600, seconds / 60 % 60, seconds % 60);
  else if (seconds >= 60)
    snprintf(buf, sizeof(buf), "%lum %02lus", seconds / 60, seconds % 60);
  else
    snprintf(buf, sizeof(buf), "%lus", seconds);
  return String(buf);
}

// A row points to the latest record for a run. Keep only the last 64 rows.
// Matching by file position handles simultaneous runs and renamed or duplicate zones.
// Legacy CSV files have only the zone name available for pairing.
struct RunHistory {
  static constexpr size_t capacity = 64;
  struct Entry {
    uint32_t offset, startId;
    uint16_t length;
    bool manual, stopped;
  };
  Entry entries[capacity];
  size_t count = 0;
  bool truncated = false;
  struct Pending { String name; uint32_t id = 0; };
  Pending pending[MAX_ZONES];

  void append(const String& line, uint32_t offset, const String& zone, bool start, bool manual) {
    uint32_t id = start ? offset + 1 : 0;
    unsigned long ignored;
    const bool measured = !start && readRunTiming(line, id, ignored, manual);
    Pending* freeSlot = nullptr;
    for (auto& p : pending) {
      if (!p.id || (count && p.id <= entries[0].offset)) {
        if (!freeSlot) freeSlot = &p;
        continue;
      }
      if (measured ? p.id != id : p.name != zone) continue;
      if (start) { freeSlot = &p; break; }
      id = p.id;
      p.id = 0;
      break;
    }
    if (start) {
      if (!freeSlot) {
        // Old interrupted runs may fill all slots. Retain the newest starts.
        freeSlot = pending;
        for (auto& p : pending) if (p.id < freeSlot->id) freeSlot = &p;
      }
      freeSlot->id = id;
      freeSlot->name = zone;
    }
    if (!start && id) {
      for (size_t i=count; i-- > 0;) {
        if (entries[i].stopped || entries[i].startId != id) continue;
        manual = entries[i].manual;
        memmove(entries+i, entries+i+1, (count-i-1)*sizeof(Entry));
        --count;
        break;
      }
    }
    if (count == capacity) {
      memmove(entries, entries+1, (capacity-1)*sizeof(Entry));
      --count;
      truncated = true;
    }
    entries[count++] = {offset, id, uint16_t(line.length()), manual, !start};
  }
};

// ---------- Event Log Page ----------
void handleLogPage() {
    // Prepare runtime display strings
    String schedRuntime = formatRuntimeClock(totalScheduledRuntimeSec);
    String manualRuntime = formatRuntimeClock(totalManualRuntimeSec);
  HttpScope _scope;
  File f = LittleFS.open("/events.csv","r");
  const bool hasEventLog = (bool)f;

  // Stream bounded chunks instead of retaining the stylesheet and table in RAM.
  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open events. Please retry.");
    return;
  }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  auto flush = [&](){ html.flush(); };
  html += F("<!doctype html><html lang='en' data-theme='light'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>");
  html += F("<meta name='theme-color' content='#1e40af'><meta name='color-scheme' content='light dark'>");
  html += F("<title>ESP32 Irrigation Events</title>");
  html += F("<link rel='stylesheet' href='" UI_EVENTS_URL "' ></head><body>");


  RunHistory history;
  String latestTs = "-";
  bool logTruncatedForPage = false;
  size_t logBytesShown = 0;
  const size_t fileSize = f ? f.size() : 0;
  logBytesShown = min(fileSize, size_t(32768));
  logTruncatedForPage = fileSize > logBytesShown;

  // Read contiguous blocks once. Keep offsets and summary flags for the last 64 runs.
  // Include the preceding byte so a complete first line at the boundary survives.
  size_t pos = fileSize - logBytesShown;
  bool discard = pos != 0;
  if (discard) --pos;
  size_t lineStart = pos;
  String line;
  if (f && line.reserve(1024) && f.seek(pos)) {
    uint8_t chunk[512];
    while (pos < fileSize && server.client().connected()) {
      size_t count = f.read(chunk, min(sizeof(chunk), fileSize - pos));
      if (!count) break;
      for (size_t k = 0; k < count; ++k) {
        char ch = char(chunk[k]);
        ++pos;
        if (ch != '\n' && !discard) {
          if (line.length() < 1024) line += ch;
          else discard = true;
        }
        if (ch != '\n' && pos < fileSize) continue;
        if (!discard) {
          int a = line.indexOf(','), b = line.indexOf(',', a + 1);
          int c = line.indexOf(',', b + 1), d = line.indexOf(',', c + 1);
          if (a >= 0 && b >= 0 && c >= 0 && d >= 0 && line.indexOf(',', d + 1) >= 0) {
            String event = line.substring(b + 1, c);
            if (isRunLogEvent(event.c_str())) {
              history.append(line, lineStart, line.substring(a+1,b), event == "START",
                             line.substring(c+1,d) == "MANUAL");
              latestTs = line.substring(0, a);
            }
          }
        }
        line.remove(0);
        discard = false;
        lineStart = pos;
      }
      delay(0);
    }
  }
  logTruncatedForPage |= history.truncated;
  const size_t eventCount = history.count;
  size_t stopCount = 0, manualRunCount = 0;
  for (size_t n=0; n<eventCount; ++n) {
    stopCount += history.entries[n].stopped;
    manualRunCount += history.entries[n].manual;
  }
  const size_t scheduledRunCount = eventCount - manualRunCount;
  auto renderEvents = [&]() {
    for (size_t n = eventCount; n-- > 0;) {
      if (!server.client().connected()) break;
      const auto& entry = history.entries[n];
      if (!f.seek(entry.offset)) continue;
      line.remove(0);
      uint8_t data[256];
      while (line.length() < entry.length) {
        size_t bytes = f.read(data, min(sizeof(data), size_t(entry.length - line.length())));
        if (!bytes || !line.concat(reinterpret_cast<const char*>(data), bytes)) break;
      }
      if (line.length() != entry.length) continue;


      if (line.length()<5) continue;
      line.trim();

      int i1=line.indexOf(','), i2=line.indexOf(',',i1+1), i3=line.indexOf(',',i2+1), i4=line.indexOf(',',i3+1);
      int i5=line.indexOf(',',i4+1), i6=line.indexOf(',',i5+1), i7=line.indexOf(',',i6+1), i8=line.indexOf(',',i7+1), i9=line.indexOf(',',i8+1);
      if (i1 < 0 || i2 < 0 || i3 < 0 || i4 < 0 || i5 < 0) continue;

      String ts   = line.substring(0,i1);
      String zone = line.substring(i1+1,i2);
      String ev   = line.substring(i2+1,i3);
      String src  = line.substring(i3+1,i4);
      String rd   = line.substring(i4+1,i5);
      if (!isRunLogEvent(ev.c_str())) continue;
      const bool isManualRunEvent = entry.manual;


      String temp =(i6>i5)?line.substring(i5+1,i6):"";
      String hum  =(i7>i6)?line.substring(i6+1,i7):"";
      String wind =(i8>i7)?line.substring(i7+1,i8):"";
      String cond =(i9>i8)?line.substring(i8+1,i9):"";
      String city =(i9>=0)?line.substring(i9+1):"";

      String started = entry.stopped ? String() : ts;
      String duration = "Incomplete";
      String ended = entry.stopped ? ts : String("Unknown");
      if (entry.stopped) {
        uint32_t id;
        unsigned long seconds;
        bool manual;
        const bool measured = readRunTiming(line, id, seconds, manual);
        if (measured) {
          const int suffix = city.lastIndexOf("; Run=");
          if (suffix >= 0) city.remove(suffix);
        }
        if (entry.startId && entry.startId <= entry.offset && f.seek(entry.startId - 1)) {
          char stamp[21] = {};
          if (f.read((uint8_t*)stamp, 20) == 20 && stamp[19] == ',') {
            stamp[19] = 0;
            started = stamp;
          }
        }
        if (measured) duration = runDurationText(seconds);
        else if (started.length()) {
          time_t from = parseEventTimestamp(started), to = parseEventTimestamp(ts);
          if (from != (time_t)-1 && to >= from) duration = runDurationText(to - from);
        }
        if (started.length() && ts.substring(0,10) == started.substring(0,10)) ended = ts.substring(11);
      } else {
        for (int z=0; z<MAX_ZONES; ++z) {
          if (!zoneActive[z] || runStartId[z] != entry.startId) continue;
          ended = "Running";
          duration = runDurationText((millis() - zoneStartMs[z]) / 1000UL);
          break;
        }
      }
      String details = temp.length() ? compactRunDetailText(temp, hum, wind, cond, city) : "n/a";
      if (rd == "Active") details = String("Delay active · ") + details;
      html += F("<tr data-manual='"); html += (isManualRunEvent ? "1" : "0");
      html += F("' data-stopped='"); html += entry.stopped ? "1" : "0";
      html += F("' data-latest='"); html += htmlEscape(ts);
      html += F("'><td data-label='Start'>"); html += started.length() ? htmlEscape(started) : String("Unknown");
      html += F("</td><td data-label='Zone'>"); html += htmlEscape(zone);
      html += F("</td><td data-label='Duration'><strong>"); html += duration;
      html += F("</strong></td><td data-label='");
      html += entry.stopped ? "Stop" : "Status";
      html += F("'>"); html += htmlEscape(ended);
      html += F("</td><td data-label='Source'>"); html += isManualRunEvent ? "Manual" : "Scheduled";
      if (src != "MANUAL") { html += F(" · "); html += htmlEscape(src); }
      else if (!isManualRunEvent) html += F(" · Manual stop");
      html += F("</td><td data-label='Details'>"); html += htmlEscape(details); html += F("</td></tr>");
      delay(0);
    }
  };

  html += F("<nav class='nav'><div class='in'><div class='brand'><span class='dot'></span><div class='brand-copy'><span class='brand-title'>ESP32 Irrigation</span><span class='brand-sub'>Event History</span></div></div><div class='meta'><span id='eventCountBadge' class='pill'>");
  html += String(eventCount);
  html += F(" runs</span><button id='themeBtn' class='btn-ghost' title='Toggle theme'>Theme</button></div></div></nav>");
  html += F("<div class='wrap'>");
  html += F("<section class='card log-head'><div><div class='section-kicker'>System History</div><h1 class='log-title'>Irrigation run log</h1><p class='log-copy'>Each row shows one watering run. Download CSV includes the original start and stop records.</p><div class='log-actions'><a class='btn' href='/'>Home</a><a class='btn btn-secondary' href='/setup'>Setup</a><a class='btn btn-secondary' href='/diagnostics'>Diagnostics</a>");

  if (hasEventLog) html += F("<a class='btn btn-secondary' href='/download/events.csv'>Download CSV</a>");
  html += F("</div></div><div class='metric-strip'>");
  html += F("<div class='metric metric-latest'><div class='metric-k'>Latest</div><div id='latestEventValue' class='metric-v'>");
  html += htmlEscape(latestTs);
  html += F("</div><div class='metric-s'>Latest run entry</div></div>");
  html += F("<div class='metric'><div class='metric-k'>Runs</div><div id='startCountValue' class='metric-v'>");
  html += String(eventCount);
  html += F("</div><div class='metric-s'>In view</div></div>");
  html += F("<div class='metric'><div class='metric-k'>Finished</div><div id='stopCountValue' class='metric-v'>");
  html += String(stopCount);
  html += F("</div><div class='metric-s'>Stop recorded</div></div>");
  html += F("<div class='metric'><div class='metric-k'>Manual</div><div class='metric-v' id='manualEntries'>");
  html += String(manualRunCount);
  html += F("</div><div class='metric-s'>Runs</div></div>");
  html += F("<div class='metric'><div class='metric-k'>Scheduled</div><div class='metric-v' id='scheduledEntries'>");
  html += String(scheduledRunCount);
  html += F("</div><div class='metric-s'>Runs</div></div>");
  html += F("<div class='metric'><div class='metric-k'>Run Time</div><div class='metric-v'>");
  html += manualRuntime; html += F("</div><div class='metric-s'>Manual</div></div>");
  html += F("<div class='metric'><div class='metric-k'>Run Time</div><div class='metric-v'>");
  html += schedRuntime; html += F("</div><div class='metric-s'>Scheduled</div></div>");
  html += F("</div></section>");
  html += F("<div class='section-head'><div><div class='section-kicker'>Audit Trail</div><h2>Recent runs</h2></div><p class='section-note'>Newest first. Filters apply to runs only. Runtime totals stay unchanged.</p></div>");

  if (logTruncatedForPage) {
    html += F("<section class='card'><p class='section-note'>Showing up to 64 recent runs from the last ");
    html += String(logBytesShown / 1024);
    html += F(" KB of the event log to keep the page responsive. Use Download CSV for the complete log.</p></section>");

  }
  html += F("<section class='card'><div class='toolbar'><input type='search' id='findEvent' aria-label='Filter events' placeholder='Filter by zone, date or source'><form method='POST' action='/clearevents' id='clearLog'><button class='btn btn-danger' type='submit'>Clear Events</button></form><form method='POST' action='/stopall' id='stopRuns'><button class='btn btn-warn' type='submit'>Stop All</button></form><label class='filter-toggle'><input id='hideManualRuns' type='checkbox'><span>Hide manual runs</span></label></div><div class='table-wrap'><table><thead><tr>");
  html += F("<th>Start</th><th>Zone</th><th>Duration</th><th>Stop</th><th>Source</th><th>Details</th></tr></thead><tbody>");

  flush();
  renderEvents();
  if (f) f.close();
  html += F("<tr id='events-empty-row'"); html += (eventCount == 0 ? "" : " hidden");
  html += F("><td colspan='6' class='empty-state'>No runs recorded yet.</td></tr>");
  html += F("</tbody></table></div></section></div>");
  html += F("<script>");
  html += F("function applyTheme(t){document.documentElement.setAttribute('data-theme',t==='dark'?'dark':'light');}");
  html += F("(function(){let saved=localStorage.getItem('theme');if(saved!=='dark'&&saved!=='light'){saved=(window.matchMedia&&window.matchMedia('(prefers-color-scheme: dark)').matches)?'dark':'light';localStorage.setItem('theme',saved);}applyTheme(saved);})();");
  html += F("document.getElementById('themeBtn')?.addEventListener('click',()=>{const cur=(document.documentElement.getAttribute('data-theme')==='dark')?'dark':'light';const nxt=(cur==='dark')?'light':'dark';applyTheme(nxt);localStorage.setItem('theme',nxt);});");
  html += F(R"UI(
const query=document.getElementById('findEvent');
query.addEventListener('input',refreshEventView);
document.getElementById('clearLog').onsubmit=()=>confirm('Permanently clear all events, including entries outside this view?');
document.getElementById('stopRuns').onsubmit=async e=>{
  e.preventDefault();
  try{const r=await fetch('/stopall',{method:'POST'});if(!r.ok)throw Error();location.reload()}
  catch(err){alert('Stop All was not confirmed. Check the controller.')}
};
)UI");
  html += F("const manualFilterKey='eventsHideManualRuns';");
  html += F("const hideManualBox=document.getElementById('hideManualRuns');");
  html += F("const rows=[...document.querySelectorAll('tbody tr[data-manual]')];rows.forEach(row=>row.dataset.search=[...row.cells].map(c=>c.textContent).join(' ').toLowerCase());");
  html += F("function refreshEventView(){const hideManual=!!hideManualBox?.checked;const term=query.value.trim().toLowerCase();let manuals=0;let visible=0,stops=0;let latest='-';");
  html += F("rows.forEach(row=>{const isManual=row.dataset.manual==='1';const keep=!(hideManual&&isManual)&&row.dataset.search.includes(term);row.hidden=!keep;if(!keep)return;visible++;if(isManual)manuals++;if(visible===1)latest=row.dataset.latest;if(row.dataset.stopped==='1')stops++;});");
  html += F("const empty=document.getElementById('events-empty-row'); if(empty) empty.hidden=visible!==0;");
  html += F(R"UI(
document.getElementById('manualEntries').textContent=manuals;
document.getElementById('scheduledEntries').textContent=visible-manuals;
empty.cells[0].textContent=rows.length?'No matching runs. Try another filter.':'No runs recorded yet.';
)UI");
  html += F("const badge=document.getElementById('eventCountBadge'); if(badge) badge.textContent=visible+' of '+rows.length+' runs';");
  html += F("const latestEl=document.getElementById('latestEventValue'); if(latestEl) latestEl.textContent=latest;");
  html += F("const startEl=document.getElementById('startCountValue'); if(startEl) startEl.textContent=String(visible);");
  html += F("const stopEl=document.getElementById('stopCountValue'); if(stopEl) stopEl.textContent=String(stops);}");
  html += F("if(hideManualBox){hideManualBox.checked=localStorage.getItem(manualFilterKey)==='1';hideManualBox.addEventListener('change',()=>{localStorage.setItem(manualFilterKey,hideManualBox.checked?'1':'0');refreshEventView();});refreshEventView();}");
  html += F("function addRipple(e){const t=e.currentTarget; if(t.disabled) return; const rect=t.getBoundingClientRect();");
  html += F("const size=Math.max(rect.width,rect.height); const x=(e.clientX|| (rect.left+rect.width/2)) - rect.left - size/2;");
  html += F("const y=(e.clientY|| (rect.top+rect.height/2)) - rect.top - size/2;");
  html += F("const r=document.createElement('span'); r.className='ripple'; r.style.width=size+'px'; r.style.height=size+'px';");
  html += F("r.style.left=x+'px'; r.style.top=y+'px'; const old=t.querySelector('.ripple'); if(old) old.remove(); t.appendChild(r);");
  html += F("setTimeout(()=>{r.remove();},520);}");
  html += F("document.querySelectorAll('.btn,.btn-ghost').forEach(el=>{el.addEventListener('pointerdown',addRipple);});");
  html += F("</script></body></html>");

  flush();
  server.sendContent("");
}

// ---------- Tank Calibration Page ----------
void handleTankCalibration() {
  HttpScope _scope;
  int raw = readTankRaw();
  int pct = tankPercent();

  HttpHtmlBuffer html(server);
  if (!html.ready()) {
    server.send(503, "text/plain", "Not enough memory to open page. Please retry.");
    return;
  }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  html += F("<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>");
  html += F("<title>Tank Calibration</title>");
  html += F("<style>:root{color-scheme:light dark;--bg:#f3f7fc;--panel:#fff;--ink:#000;--muted:#000;--line:#dbe4ef;--blue:#2563eb;--blue-dark:#1e3a8a;--warn:#b45309}");
  html += F("@media(prefers-color-scheme:dark){:root{--bg:#0b1220;--panel:#111c2e;--ink:#fff;--muted:#fff;--line:#293a54;--blue:#60a5fa;--blue-dark:#1d4ed8}}");
  html += F("*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font-family:'Segoe UI',Arial,sans-serif;line-height:1.45}.wrap{max-width:760px;margin:0 auto;padding:20px}");
  html += F(".nav{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;margin:-20px -20px 24px;padding:16px 20px;background:var(--blue-dark);color:#fff}.nav h1{margin:0;font-size:1.35rem}.links{display:flex;gap:7px}.nav a,.links-bottom a{color:inherit;text-decoration:none;font-weight:700}.nav a{border:1px solid rgba(255,255,255,.3);padding:7px 10px;border-radius:7px;font-size:.9rem}");
  html += F(".card{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:18px;box-shadow:0 6px 18px rgba(15,23,42,.08);margin-bottom:14px}.k{color:var(--muted);font-size:.76rem;text-transform:uppercase;letter-spacing:.08em;font-weight:800}.reading{display:flex;align-items:end;justify-content:space-between;gap:16px;margin:5px 0 14px}.reading strong{font-size:2.7rem;line-height:1;font-variant-numeric:tabular-nums}.mono{font-family:Consolas,monospace;font-variant-numeric:tabular-nums}");
  html += F(".meter{height:16px;border-radius:99px;background:var(--line);overflow:hidden}.fill{height:100%;width:");
  html += String(constrain(pct, 0, 100));
  html += F("%;background:var(--blue);transition:width .25s ease}.stats,.steps{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin-top:14px}.stat,.step{border:1px solid var(--line);border-radius:8px;padding:12px}.stat strong{display:block;margin-top:3px;font-size:1.15rem}.steps{grid-template-columns:1fr 1fr;margin-top:0}.step h2{margin:0 0 6px;font-size:1rem}.step p,.note{margin:0 0 12px;color:var(--muted);font-size:.9rem}.btn{width:100%;border:0;border-radius:7px;padding:11px 14px;background:var(--blue);color:#fff;font-weight:800;cursor:pointer;font-size:.95rem}.btn:hover{filter:brightness(1.08)}.warning{color:var(--warn);font-weight:700}.links-bottom{display:flex;justify-content:space-between;gap:12px;margin-top:16px;color:var(--blue)}");
  html += F(".card{position:relative;overflow:hidden}.card:before{content:'';position:absolute;left:0;right:0;top:0;height:3px;background:var(--blue)}.reading strong{color:var(--blue)}.step{background:rgba(37,99,235,.04)}.step:nth-child(2){background:rgba(96,165,250,.06)}.step:nth-child(2) .btn{background:#2563eb}.live-dot{color:#2563eb;font-weight:800}");
  html += F("@media(max-width:600px){.wrap{padding:14px}.nav{margin:-14px -14px 18px;padding:14px}.links{width:100%}.links a{flex:1;text-align:center}.steps,.stats{grid-template-columns:1fr}.reading strong{font-size:2.2rem}}</style></head><body><main class='wrap'>");
  html += F("<header class='nav'><h1>Tank calibration</h1><div class='links'><a href='/'>Home</a><a href='/setup'>Setup</a><a href='/diagnostics'>Diagnostics</a></div></header><section class='card'>");

  html += F("<div class='k'>Live tank reading</div><div class='reading'><strong id='pct'>"); html += String(pct); html += F("%</strong><span class='mono' id='raw'>Raw "); html += String(raw); html += F("</span></div><div class='meter'><div class='fill' id='fill'></div></div><div class='stats'><div class='stat'><span class='k'>Empty point</span><strong class='mono' id='empty'>"); html += String(tankEmptyRaw); html += F("</strong></div><div class='stat'><span class='k'>Full point</span><strong class='mono' id='full'>"); html += String(tankFullRaw); html += F("</strong></div><div class='stat'><span class='k'>Sensor GPIO</span><strong class='mono'>"); html += String(tankLevelPin); html += F("</strong></div></div></section><section class='card'><div class='k'>Two-point calibration</div><p class='note'>Put the tank in the stated physical condition, wait for the reading to settle, then capture that point. The averaged value is saved to flash.</p><div class='steps'><div class='step'><h2>1. Empty tank</h2><p>Tank empty or at the chosen minimum level.</p>");
  if (!isValidAdcPin(tankLevelPin)) {
    #if defined(CONFIG_IDF_TARGET_ESP32)
      html += F("<p style='color:#f59e0b'>Invalid ADC pin. Set tank sensor GPIO to 32-39 (ESP32) in Setup.</p>");
    #else
      html += F("<p style='color:#f59e0b'>Invalid ADC pin. Set tank sensor GPIO to 1-20 (ESP32-S3) in Setup.</p>");
    #endif
  } else {
    html += F("<p>Level: <b>"); html += String(pct); html += F("%</b></p>");
  }
  html += F("<form method='POST' action='/setTankEmpty'><button class='btn' type='submit'>Capture empty point</button></form></div><div class='step'><h2>2. Full tank</h2><p>Tank full at the maximum level you want to measure.</p><form method='POST' action='/setTankFull'><button class='btn' type='submit'>Capture full point</button></form></div></div></section><div class='links-bottom'><a href='/'>Back to dashboard</a><a href='/diagnostics'>Open diagnostics</a></div></main>");
  html += F("<script>");
  html += F("async function update(){try{const r=await fetch('/status',{cache:'no-store'});const s=await r.json();const p=Math.max(0,Math.min(100,Number(s.tankPct)||0));document.getElementById('pct').textContent=p+'%';document.getElementById('fill').style.width=p+'%';document.getElementById('raw').textContent='Raw '+(s.tankRaw==null?'--':s.tankRaw);document.getElementById('empty').textContent=s.tankEmptyRaw==null?'--':s.tankEmptyRaw;document.getElementById('full').textContent=s.tankFullRaw==null?'--':s.tankFullRaw;}catch(e){}}update();setInterval(update,1000);");
  html += F("</script></body></html>");

  html.flush();
  server.sendContent("");
}

// ---------- Config & Schedule ----------

static String _safeReadLine(File& f) {
  if (!f.available()) return String("");
  String s = f.readStringUntil('\n');
  s.trim();
  return s;
}

static String encodeConfigLine(const String& value) {
  String encoded;
  encoded.reserve(value.length() + 8);
  for (size_t i = 0; i < value.length(); ++i) {
    const char c = value[i];
    if (c == '\\') encoded += F("\\\\");
    else if (c == '\n') encoded += F("\\n");
    else if (c != '\r') encoded += c;
  }
  return encoded;
}

static String decodeConfigLine(const String& value) {
  String decoded;
  decoded.reserve(value.length());
  for (size_t i = 0; i < value.length(); ++i) {
    const char c = value[i];
    if (c == '\\' && i + 1 < value.length()) {
      const char next = value[++i];
      decoded += next == 'n' ? '\n' : next;
    } else {
      decoded += c;
    }
  }
  return decoded;
}

static String sanitizeScheduleHtmlCss(String css) {
  css.replace("\r", "");
  if (css.length() > SCHEDULE_HTML_CSS_MAX_LENGTH) {
    css.remove(SCHEDULE_HTML_CSS_MAX_LENGTH);
  }
  String lower = css;
  lower.toLowerCase();
  int closingTag = lower.indexOf("</style");
  while (closingTag >= 0) {
    css.remove(closingTag, 1);
    lower.remove(closingTag, 1);
    closingTag = lower.indexOf("</style");
  }
  return css;
}

void loadConfig() {
  g_configLoadedFromFs = false;
  if (!LittleFS.exists("/config.txt")) return;
  File f = LittleFS.open("/config.txt", "r");
  if (!f) return;
  g_configLoadedFromFs = true;

  String s;
  meteoLat = -35.1076f;
  meteoLon = 138.5573f;
  meteoLocation = "Adelaide";

  // Legacy & core (now: Open-Meteo coords)
  if ((s = _safeReadLine(f)).length()) {
    float v = s.toFloat();
    if (v >= -90.0f && v <= 90.0f) meteoLat = v;
  }
  if ((s = _safeReadLine(f)).length()) {
    float v = s.toFloat();
    if (v >= -180.0f && v <= 180.0f) meteoLon = v;
  }
  if ((s = _safeReadLine(f)).length()) tzOffsetHours = s.toFloat(); // legacy

  if ((s = _safeReadLine(f)).length()) rainDelayEnabled     = (s.toInt() == 1);
  if ((s = _safeReadLine(f)).length()) windSpeedThreshold   = s.toFloat();
  if ((s = _safeReadLine(f)).length()) windDelayEnabled     = (s.toInt() == 1);
  if ((s = _safeReadLine(f)).length()) justUseTank          = (s.toInt() == 1);
  if ((s = _safeReadLine(f)).length()) justUseMains         = (s.toInt() == 1);
  if ((s = _safeReadLine(f)).length()) tankEmptyRaw         = s.toInt();
  if ((s = _safeReadLine(f)).length()) tankFullRaw          = s.toInt();
  if ((s = _safeReadLine(f)).length()) {
    int z = s.toInt();
    if (z < 1) z = 1;
    if (z > (int)MAX_ZONES) z = MAX_ZONES;
    zonesCount = (uint8_t)z;
  }
  if ((s = _safeReadLine(f)).length()) rainSensorEnabled = (s.toInt() == 1);
  if ((s = _safeReadLine(f)).length()) {
    int p = s.toInt();
    if (isValidGpioPin(p)) rainSensorPin = p;
  }
  if ((s = _safeReadLine(f)).length()) rainSensorInvert  = (s.toInt() == 1);
  if ((s = _safeReadLine(f)).length()) {
    int th = s.toInt();
    if (th >= 0 && th <= 100) tankLowThresholdPct = th;
  }
  if ((s = _safeReadLine(f)).length()) tankEnabled = (s.toInt() == 1);

  // GPIO fallback pins
  for (int i = 0; i < MAX_ZONES; i++) {
    if ((s = _safeReadLine(f)).length()) {
      int p = s.toInt();
      if (p == -1 || isValidOutputPin(p)) zonePins[i] = p;
    }
  }
  if ((s = _safeReadLine(f)).length()) {
    int p = s.toInt();
    if (p == -1 || isValidOutputPin(p)) mainsPin = p;
  }
  if ((s = _safeReadLine(f)).length()) {
    int p = s.toInt();
    if (p == -1 || isValidOutputPin(p)) tankPin  = p;
  }
  if (f.available()) {
    if ((s = _safeReadLine(f)).length()) {
      int p = s.toInt();
      manualSelectPin = (p == -1 || isValidGpioPin(p)) ? p : -1;
    }
  }
  if (f.available()) {
    if ((s = _safeReadLine(f)).length()) {
      int p = s.toInt();
      manualStartPin = (p == -1 || isValidGpioPin(p)) ? p : -1;
    }
  }

  // Zone names
  for (int i = 0; i < MAX_ZONES && f.available(); i++) {
    String nm = _safeReadLine(f);
    if (nm.length()) zoneNames[i] = nm;
  }

  // trailing (older "new" ones)
  if (f.available()) { if ((s = _safeReadLine(f)).length()) rainDelayFromForecastEnabled = (s.toInt() == 1); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) systemPaused                 = (s.toInt() == 1); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) pauseUntilEpoch             = (uint32_t)s.toInt(); }

  // Timezone block
  if (f.available()) { if ((s = _safeReadLine(f)).length()) tzMode            = (TZMode)s.toInt(); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) tzPosix          = s; }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) tzIANA           = s; }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) tzFixedOffsetMin = (int16_t)s.toInt(); }

  // NEW trailing: master / cooldown / threshold / run mode / MQTT
  if (f.available()) { if ((s = _safeReadLine(f)).length()) systemMasterEnabled = (s.toInt() == 1); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) rainCooldownMin     = s.toInt(); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) rainThreshold24h_mm = s.toInt(); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) runZonesConcurrent  = (s.toInt() == 1); }
#if defined(CARRIER_SINGLE_ZONE_ONLY) && CARRIER_SINGLE_ZONE_ONLY
  runZonesConcurrent = false;
#endif

  if (f.available()) { if ((s = _safeReadLine(f)).length()) mqttEnabled = (s.toInt() == 1); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) mqttBroker  = s; }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) mqttPort    = (uint16_t)s.toInt(); }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) mqttUser    = s; }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) mqttPass    = s; }
  if (f.available()) { if ((s = _safeReadLine(f)).length()) mqttBase    = s; }

  // ? NEW: relay polarity (optional trailing line, backwards compatible)
  if (f.available()) { 
    if ((s = _safeReadLine(f)).length()) 
      relayActiveHigh = (s.toInt() == 1);
  }

  // NEW: persisted GPIO polarity for fallback mode
  if (f.available()) {
    if ((s = _safeReadLine(f)).length())
      gpioActiveLow = (s.toInt() == 1);
  }

  // Default per-output polarity to the legacy global value, then override if present.
  for (int i = 0; i < MAX_ZONES; ++i) zoneGpioActiveLow[i] = gpioActiveLow;
  mainsGpioActiveLow = gpioActiveLow;
  tankGpioActiveLow  = gpioActiveLow;

  // Read the rest of the file so older configs can safely skip the new per-pin polarity block.
  String tail[68 + 7 + 4 * MAX_ZONES]; // legacy tail plus v2.9, Run Time 2, and moisture settings
  int tailCount = 0;
  while (f.available() && tailCount < (int)(sizeof(tail) / sizeof(tail[0]))) {
    tail[tailCount++] = _safeReadLine(f);
  }
  int tailIdx = 0;
  const int perOutputPolarityCount = MAX_ZONES + 2;

  auto nextTail = [&](String& out) -> bool {
    if (tailIdx >= tailCount) return false;
    out = tail[tailIdx++];
    return true;
  };

  bool hasPerOutputPolarityBlock = tailCount >= perOutputPolarityCount;
  for (int i = 0; hasPerOutputPolarityBlock && i < perOutputPolarityCount; ++i) {
    String v = tail[i];
    v.trim();
    hasPerOutputPolarityBlock = (v == "0" || v == "1");
  }

  if (hasPerOutputPolarityBlock) {
    for (int i = 0; i < MAX_ZONES; ++i) {
      if (nextTail(s) && s.length()) zoneGpioActiveLow[i] = (s.toInt() == 1);
    }
    if (nextTail(s) && s.length()) mainsGpioActiveLow = (s.toInt() == 1);
    if (nextTail(s) && s.length()) tankGpioActiveLow  = (s.toInt() == 1);
  }

  // NEW: tank level sensor pin (ADC)
  if (nextTail(s) && s.length()) {
    int p = s.toInt();
    if (p == -1 || isValidAdcPin(p)) tankLevelPin = p;
  }

  // NEW: photoresistor auto-backlight (optional trailing lines)
  if (nextTail(s) && s.length()) photoAutoEnabled = (s.toInt() == 1);
  if (nextTail(s) && s.length()) {
    int p = s.toInt();
    photoPin = isValidPhotoPin(p) ? p : -1;
  }
  if (nextTail(s) && s.length()) photoThreshold = s.toInt();
  if (nextTail(s) && s.length()) photoInvert = (s.toInt() == 1);

  // NEW: TFT SPI pins (optional trailing lines)
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidTftSignalPin(p))   tftSclkPin = p; }
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidTftSignalPin(p))   tftMosiPin = p; }
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidTftSignalPin(p))   tftCsPin   = p; }
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidTftSignalPin(p))   tftDcPin   = p; }
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidOptionalTftPin(p)) tftRstPin  = p; }
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidOptionalTftPin(p)) tftBlPin   = p; }

  // NEW: Open-Meteo location label (optional trailing line)
  if (nextTail(s) && s.length()) meteoLocation = cleanName(s);
  // NEW: Open-Meteo model (optional trailing line)
  if (nextTail(s) && s.length()) meteoModel = cleanMeteoModel(s);
  // NEW: I2C pins (optional trailing lines)
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidGpioPin(p)) i2cSdaPin = p; }
  if (nextTail(s) && s.length()) { int p=s.toInt(); if (isValidGpioPin(p)) i2cSclPin = p; }
  // NEW: display mode (optional trailing line)
  if (nextTail(s) && s.length()) displayUseTft = (s.toInt() == 1);
  // NEW: TFT rotation (optional trailing line)
  if (nextTail(s) && s.length()) {
      int r = s.toInt();
      if (r < 0) r = 0;
      if (r > 3) r = 3;
      tftRotation = (uint8_t)r;
  }
  // NEW: TFT panel width/height (optional trailing lines)
  if (nextTail(s) && s.length()) {
    int v = s.toInt();
    if (isValidTftDimension(v)) tftPanelWidth = (int16_t)v;
  }
  if (nextTail(s) && s.length()) {
    int v = s.toInt();
    if (isValidTftDimension(v)) tftPanelHeight = (int16_t)v;
  }
  // NEW: screen clock format (optional trailing line, 1=24-hour, 0=12-hour)
  if (nextTail(s) && s.length()) clockUse24Hour = (s.toInt() != 0);
  // NEW: switched power supply GPIO (optional trailing lines)
  if (nextTail(s) && s.length()) {
    int p = s.toInt();
    powerSupplyPin = (p == -1 || isValidOutputPin(p)) ? p : -1;
  }
  if (nextTail(s) && s.length()) powerSupplyActiveLow = (s.toInt() == 1);
  // NEW: display enabled flag (optional trailing line, 1=enabled, 0=disabled)
  if (nextTail(s) && s.length()) displayEnabled = (s.toInt() != 0);
  // NEW: smart watering runtime adjustment (optional trailing line)
  if (nextTail(s) && s.length()) smartWateringEnabled = (s.toInt() == 1);
  // Smart watering thresholds and percentage adjustments (optional trailing lines)
  if (nextTail(s) && s.length()) { float v=s.toFloat(); if (v >= -30.0f && v <= 60.0f) smartCoolTempC=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartCoolAdjustPct=v; }
  if (nextTail(s) && s.length()) { float v=s.toFloat(); if (v >= -30.0f && v <= 60.0f) smartHotTempC=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartHotAdjustPct=v; }
  if (nextTail(s) && s.length()) { float v=s.toFloat(); if (v >= -30.0f && v <= 60.0f) smartVeryHotTempC=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartVeryHotAdjustPct=v; }
  if (nextTail(s) && s.length()) { float v=s.toFloat(); if (v >= 0.0f && v <= 200.0f) smartActualRainSkipMm=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartLightRainAdjustPct=v; }
  if (nextTail(s) && s.length()) { float v=s.toFloat(); if (v >= 0.0f && v <= 200.0f) smartForecastRainSkipMm=v; }
  if (nextTail(s) && s.length()) tempUseFahrenheit = (s.toInt() == 1);
  // NEW: ground moisture probe for Smart Watering (optional trailing lines)
  if (nextTail(s) && s.length()) moistureProbeEnabled = (s.toInt() == 1);
  if (nextTail(s) && s.length()) {
    int p = s.toInt();
    moisturePin = (p == -1 || isValidAdcPin(p)) ? p : -1;
  }
  if (nextTail(s) && s.length()) {
    int v = s.toInt();
    if (v >= 0 && v <= 4095) moistureDryRaw = v;
  }
  if (nextTail(s) && s.length()) {
    int v = s.toInt();
    if (v >= 0 && v <= 4095) moistureWetRaw = v;
  }
  if (nextTail(s) && s.length()) {
    int v = s.toInt();
    if (v >= 0 && v <= 100) moistureSkipThresholdPct = v;
  }
  // NEW: local temperature/humidity source (optional trailing line)
  if (nextTail(s) && s.length()) climateSource = parseClimateSource(s);
  // DHT22/AM2302 data GPIO (optional trailing line)
  if (nextTail(s) && s.length()) {
    int p = s.toInt();
    dhtSensorPin = (p == -1 || isValidOutputPin(p)) ? p : -1;
  }
  // Password shared by Browser OTA and ArduinoOTA (optional trailing line).
  if (nextTail(s)) {
    s.trim();
    s.replace("\r", "");
    s.replace("\n", "");
    if (s.length() >= 8 && s.length() <= 64) otaPassword = s;
  }
  if (nextTail(s) && s.length()) moistureUseMeteo = (s == "meteo");
  // Optional v2.9 tail. Older configurations retain their previous runtime behaviour.
  smartTempBasis=0; smartMinimumMin=0; smartMaximumIncreasePct=1500; smartHysteresisC=0; smartSeasonalPct=100;
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= 0 && v <= 2) smartTempBasis=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= 0 && v <= 1440) smartMinimumMin=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= 0 && v <= 1500) smartMaximumIncreasePct=v; }
  if (nextTail(s) && s.length()) { float v=s.toFloat(); if (v >= 0 && v <= 10) smartHysteresisC=v; }
  if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= 0 && v <= 200) smartSeasonalPct=v; }
  for (int z=0; z<MAX_ZONES; ++z) {
    smartZoneMode[z]=0;
    if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= 0 && v <= 2) smartZoneMode[z]=v; }
    smartZoneCoolPct[z]=smartCoolAdjustPct;
    if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartZoneCoolPct[z]=v; }
    smartZoneHotPct[z]=smartHotAdjustPct;
    if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartZoneHotPct[z]=v; }
    smartZoneVeryHotPct[z]=smartVeryHotAdjustPct;
    if (nextTail(s) && s.length()) { int v=s.toInt(); if (v >= -100 && v <= 300) smartZoneVeryHotPct[z]=v; }
  }
  if (nextTail(s) && s.startsWith("css:")) {
    scheduleHtmlCustomCss = sanitizeScheduleHtmlCss(decodeConfigLine(s.substring(4)));
  }
  for (int i = 0; i < NO_WATER_PERIODS; ++i) {
    if (!nextTail(s)) break;
    int enabled, mask, start, end;
    if (sscanf(s.c_str(), "nw:%d,%d,%d,%d", &enabled, &mask, &start, &end) == 4 &&
        (enabled == 0 || enabled == 1) && mask >= 0 && mask <= 127 && start >= 0 && start < 1440 && end >= 0 && end < 1440) {
      noWaterEnabled[i] = enabled; noWaterDays[i] = mask; noWaterStart[i] = start; noWaterEnd[i] = end;
    }
  }
  if (nextTail(s) && s.length()) smartRunTime2TempEnabled = (s.toInt() == 1);
  if (nextTail(s) && s.length()) {
    float v = s.toFloat();
    if (v >= -30.0f && v <= 60.0f) smartRunTime2AboveTempC = v;
  }
  const bool meteoSkipScaleV2 = nextTail(s) && s == "meteoSkipScale:2";
  if (nextTail(s) && s.length()) {
    char* end = nullptr;
    long v = strtol(s.c_str(), &end, 10);
    if (end && *end == '\0' && v >= 0 && v <= 100) smartDryMoistureBonusPct = (int)v;
  }
  // 70% on the former linear scale first skipped at 26% water volume;
  // 60% on the current scale starts at the same water volume.
  const bool migrateMeteoSkip = !meteoSkipScaleV2 && moistureUseMeteo && moistureSkipThresholdPct == 70;
  if (migrateMeteoSkip) moistureSkipThresholdPct = 60;
  smartRuleState=-1;


  if (!(smartCoolTempC < smartHotTempC && smartHotTempC < smartVeryHotTempC)) {
    smartCoolTempC = 18.0f;
    smartHotTempC = 28.0f;
    smartVeryHotTempC = 34.0f;
  }

  f.close();

  // Derive hours from minutes (for UI & cooldown logic)
  if (rainCooldownMin < 0) rainCooldownMin = 0;
  rainCooldownHours = (uint8_t)(rainCooldownMin / 60);
  if (migrateMeteoSkip) saveConfig();
}

void saveConfig() {
  File f = LittleFS.open("/config.txt", "w");
  if (!f) return;
  g_configLoadedFromFs = true;

  if (zonesCount < 1) zonesCount = 1;
  if (zonesCount > MAX_ZONES) zonesCount = MAX_ZONES;

  // Core / legacy order (now: Open-Meteo coords)
  if (isValidLatLon(meteoLat, meteoLon)) {
    f.println(String(meteoLat, 6));
    f.println(String(meteoLon, 6));
  } else {
    f.println("");
    f.println("");
  }
  f.println(String(tzOffsetHours, 3));

  f.println(rainDelayEnabled ? 1 : 0);
  f.println(String(windSpeedThreshold, 3));
  f.println(windDelayEnabled ? 1 : 0);
  f.println(justUseTank ? 1 : 0);
  f.println(justUseMains ? 1 : 0);
  f.println(tankEmptyRaw);
  f.println(tankFullRaw);
  f.println(zonesCount);
  f.println(rainSensorEnabled ? 1 : 0);
  f.println(rainSensorPin);
  f.println(rainSensorInvert ? 1 : 0);
  f.println(tankLowThresholdPct);
  f.println(tankEnabled ? 1 : 0);

  // ? REMOVE this line from here (it breaks the alignment!)
  // f.println(relayActiveHigh ? 1 : 0);

  for (int i = 0; i < MAX_ZONES; i++) f.println(zonePins[i]);
  f.println(mainsPin);
  f.println(tankPin);
  f.println(manualSelectPin);
  f.println(manualStartPin);

  for (int i = 0; i < MAX_ZONES; i++) f.println(zoneNames[i]);

  // trailing
  f.println(rainDelayFromForecastEnabled ? 1 : 0);
  f.println(systemPaused ? 1 : 0);
  f.println(pauseUntilEpoch);

  // Timezone
  f.println((int)tzMode);
  f.println(tzPosix);
  f.println(tzIANA);
  f.println(tzFixedOffsetMin);

  // Master / cooldown / threshold / run mode / MQTT
  // keep minutes & hours in sync
  rainCooldownMin   = (int)rainCooldownHours * 60;
  if (rainCooldownMin < 0) rainCooldownMin = 0;

  f.println(systemMasterEnabled ? 1 : 0);
  f.println(rainCooldownMin);
  f.println(rainThreshold24h_mm);
  f.println(runZonesConcurrent ? 1 : 0);

  f.println(mqttEnabled ? 1 : 0);
  f.println(mqttBroker);
  f.println(mqttPort);
  f.println(mqttUser);
  f.println(mqttPass);
  f.println(mqttBase);

  // ? NEW: relay polarity written as trailing line to match loadConfig()
  f.println(relayActiveHigh ? 1 : 0);
  // NEW: persist GPIO polarity for fallback mode
  f.println(gpioActiveLow ? 1 : 0);
  // NEW: persist per-output GPIO polarity for fallback mode
  for (int i = 0; i < MAX_ZONES; ++i) f.println(zoneGpioActiveLow[i] ? 1 : 0);
  f.println(mainsGpioActiveLow ? 1 : 0);
  f.println(tankGpioActiveLow ? 1 : 0);
  // NEW: tank level sensor pin (ADC)
  f.println(tankLevelPin);
  // NEW: photoresistor auto-backlight
  f.println(photoAutoEnabled ? 1 : 0);
  f.println(photoPin);
  f.println(photoThreshold);
  f.println(photoInvert ? 1 : 0);
  // NEW: TFT SPI pins
  f.println(tftSclkPin);
  f.println(tftMosiPin);
  f.println(tftCsPin);
  f.println(tftDcPin);
  f.println(tftRstPin);
  f.println(tftBlPin);
  // NEW: Open-Meteo location label
  f.println(cleanName(meteoLocation));
  // NEW: Open-Meteo model
  f.println(cleanMeteoModel(meteoModel));
  // NEW: I2C pins
  f.println(i2cSdaPin);
  f.println(i2cSclPin);
  // NEW: display mode (1=TFT, 0=OLED)
  f.println(displayUseTft ? 1 : 0);
  // NEW: TFT rotation (0..3)
  f.println((int)tftRotation);
  // NEW: TFT panel width/height
  f.println((int)tftPanelWidth);
  f.println((int)tftPanelHeight);
  // NEW: screen clock format (1=24-hour, 0=12-hour)
  f.println(clockUse24Hour ? 1 : 0);
  // NEW: switched power supply GPIO
  f.println(powerSupplyPin);
  f.println(powerSupplyActiveLow ? 1 : 0);
  // NEW: display enabled flag (1=enabled, 0=disabled)
  f.println(displayEnabled ? 1 : 0);
  // NEW: smart watering runtime adjustment
  f.println(smartWateringEnabled ? 1 : 0);
  f.println(String(smartCoolTempC, 2));
  f.println(smartCoolAdjustPct);
  f.println(String(smartHotTempC, 2));
  f.println(smartHotAdjustPct);
  f.println(String(smartVeryHotTempC, 2));
  f.println(smartVeryHotAdjustPct);
  f.println(String(smartActualRainSkipMm, 2));
  f.println(smartLightRainAdjustPct);
  f.println(String(smartForecastRainSkipMm, 2));
  f.println(tempUseFahrenheit ? 1 : 0);
  // NEW: ground moisture probe for Smart Watering
  f.println(moistureProbeEnabled ? 1 : 0);
  f.println(moisturePin);
  f.println(moistureDryRaw);
  f.println(moistureWetRaw);
  f.println(moistureSkipThresholdPct);
  // NEW: local temperature/humidity source
  f.println(climateSourceValue());
  f.println(dhtSensorPin);
  f.println(otaPassword);
  f.println(moistureUseMeteo ? "meteo" : "probe");
  f.println(smartTempBasis);
  f.println(smartMinimumMin);
  f.println(smartMaximumIncreasePct);
  f.println(smartHysteresisC);
  f.println(smartSeasonalPct);
  for (int z=0; z<MAX_ZONES; ++z) {
    f.println(smartZoneMode[z]);
    f.println(smartZoneCoolPct[z]);
    f.println(smartZoneHotPct[z]);
    f.println(smartZoneVeryHotPct[z]);
  }
  f.println(String("css:") + encodeConfigLine(scheduleHtmlCustomCss));
  for (int i = 0; i < NO_WATER_PERIODS; ++i) {
    f.printf("nw:%d,%d,%d,%d\n", noWaterEnabled[i] ? 1 : 0, noWaterDays[i], noWaterStart[i], noWaterEnd[i]);
  }
  f.println(smartRunTime2TempEnabled ? 1 : 0);
  f.println(String(smartRunTime2AboveTempC, 2));
  f.println("meteoSkipScale:2");
  f.println(smartDryMoistureBonusPct);

  f.close();
}

void loadSchedule() {
  File f = LittleFS.open("/schedule.txt","r");
  if (!f) return;

  for (int i=0; i<MAX_ZONES; i++) {
    String line=f.readStringUntil('\n'); line.trim(); if (!line.length()) continue;

    int idx=0; int tcount=0; int tokens[32];
    while (idx < (int)line.length() && tcount < 32) {
      int nidx=line.indexOf(',', idx); if (nidx<0) nidx=line.length();
      String sv=line.substring(idx,nidx); sv.trim();
      tokens[tcount++] = sv.toInt();
      idx = (nidx<(int)line.length()) ? nidx+1 : nidx;
    }
    auto tok=[&](int k,int def)->int{ return (k < tcount) ? tokens[k] : def; };

    startHour[i]    = tok(0, startHour[i]);
    startMin[i]     = tok(1, startMin[i]);
    startHour2[i]   = tok(2, startHour2[i]);
    startMin2[i]    = tok(3, startMin2[i]);
    durationMin[i]  = tok(4, durationMin[i]);
    durationSec[i]  = tok(5, durationSec[i]);
    duration2Min[i] = tok(6, durationMin[i]);
    duration2Sec[i] = tok(7, durationSec[i]);

    int enIdx = (tcount >= 9) ? 8 : 6; // compatibility when duration2 fields absent
    enableStartTime2[i] = (tok(enIdx, enableStartTime2[i]) == 1);

    zoneWindDelayEnabled[i] = tok(16, 1) == 1;
    int dayStart = enIdx + 1;
    for (int d=0; d<7; d++) {
      days[i][d] = (tok(dayStart + d, days[i][d]) == 1);
    }
  }
  f.close();
}

void saveSchedule() {
  File f = LittleFS.open("/schedule.txt","w");
  if (!f) return;
  for (int i=0; i<MAX_ZONES; i++) {
    f.print(startHour[i]);  f.print(',');
    f.print(startMin[i]);   f.print(',');
    f.print(startHour2[i]); f.print(',');
    f.print(startMin2[i]);  f.print(',');
    f.print(durationMin[i]);f.print(',');
    f.print(durationSec[i]);f.print(',');
    f.print(duration2Min[i]);f.print(',');
    f.print(duration2Sec[i]);f.print(',');
    f.print(enableStartTime2[i] ? '1' : '0');
    for (int d=0; d<7; d++){ f.print(','); f.print(days[i][d] ? '1' : '0'); }
    f.print(','); f.print(zoneWindDelayEnabled[i] ? '1' : '0');
    f.println();
  }
  f.close();
}

void handleConfigure() {
  HttpScope _scope;
  // Setup can remap outputs or remove a zone from the expiry loop.
  if (anyZoneActive()) {
    server.send(409, "text/plain", "Stop watering before saving setup. No settings saved.");
    return;
  }
  // Validate before mutating any settings, including requests sent without browser validation.
  auto validSmartNumber = [&](const String& name, float low, float high, bool integer) -> bool {
    if (!server.hasArg(name)) return true;
    String raw=server.arg(name); raw.trim();
    char *end=nullptr;
    float value=strtof(raw.c_str(), &end);
    return raw.length() && end && *end == '\0' && isfinite(value) && value >= low && value <= high && (!integer || floorf(value)==value);
  };
  bool smartValid=true;
  const bool smartF=server.hasArg("tempUnit") ? server.arg("tempUnit")=="F" : tempUseFahrenheit;
  const char* pctFields[]={"smartCoolPct","smartHotPct","smartVeryHotPct","smartLightRainPct"};
  for (const char* name : pctFields) smartValid &= validSmartNumber(name,-100,300,true);
  smartValid &= validSmartNumber("smartTempBasis",0,2,true);
  smartValid &= validSmartNumber("smartRunTime2AboveTemp",smartF ? -22 : -30,smartF ? 140 : 60,false);
  smartValid &= validSmartNumber("smartMinimumMin",0,1440,true);
  smartValid &= validSmartNumber("smartMaximumIncreasePct",0,1500,true);
  smartValid &= validSmartNumber("smartSeasonalPct",0,200,true);
  smartValid &= validSmartNumber("smartDryMoistureBonusPct",0,100,true);
  smartValid &= validSmartNumber("smartHysteresis",0,smartF ? 18 : 10,false);
  smartValid &= validSmartNumber("smartActualRainMm",0,200,false);
  smartValid &= validSmartNumber("smartForecastRainMm",0,200,false);
  const char* tempFields[]={"smartCoolTemp","smartHotTemp","smartVeryHotTemp"};
  float thresholds[]={smartCoolTempC,smartHotTempC,smartVeryHotTempC};
  for (int i=0;i<3;++i) {
    smartValid &= validSmartNumber(tempFields[i],smartF ? -22 : -30,smartF ? 140 : 60,false);
    if (server.hasArg(tempFields[i])) {
      float v=server.arg(tempFields[i]).toFloat();
      thresholds[i]=smartF ? (v-32)*5/9 : v;
    }
  }
  smartValid &= thresholds[0]<thresholds[1] && thresholds[1]<thresholds[2];
  for (int z=0;z<MAX_ZONES;++z) {
    smartValid &= validSmartNumber("smartZoneMode"+String(z),0,2,true);
    smartValid &= validSmartNumber("smartZoneCool"+String(z),-100,300,true);
    smartValid &= validSmartNumber("smartZoneHot"+String(z),-100,300,true);
    smartValid &= validSmartNumber("smartZoneVeryHot"+String(z),-100,300,true);
  }
  if (!smartValid) {
    server.send(400,"text/plain","Smart Watering settings invalid. Use numbers within the displayed limits and Cool < Hot < Very Hot. No settings saved.");
    return;
  }

  String displayCfgErr;
  String requestedOtaPassword;
  bool changeOtaPassword = false;

#if ENABLE_OTA
  if (server.hasArg("otaPassword")) {
    requestedOtaPassword = server.arg("otaPassword");
    requestedOtaPassword.trim();
    requestedOtaPassword.replace("\r", "");
    requestedOtaPassword.replace("\n", "");
    if (requestedOtaPassword.length()) {
      if (requestedOtaPassword.length() < 8 || requestedOtaPassword.length() > 64) {
        displayCfgErr += "OTA password must contain 8 to 64 characters.\n";
      } else if (otaPassword.length() && !otaHttpAuthenticate()) {
        return;
      } else {
        changeOtaPassword = true;
      }
    }
  }
#endif

    // NEW: snapshot current values before applying POST changes
  const TZMode oldTzMode = tzMode;
  const String oldTzPosix = tzPosix;
  const String oldTzIana = tzIANA;
  const int16_t oldTzFixed = tzFixedOffsetMin;
  float  oldLat    = meteoLat;
  float  oldLon    = meteoLon;
  String oldLoc    = meteoLocation;
  String oldModel  = meteoModel;
  LocalClimateSource oldClimateSource = climateSource;
  int oldDhtSensorPin = dhtSensorPin;
  int oldTftSclk = tftSclkPin;
  int oldTftMosi = tftMosiPin;
  int oldTftCs   = tftCsPin;
  int oldTftDc   = tftDcPin;
  int oldTftRst  = tftRstPin;
  int oldTftBl   = tftBlPin;
  int oldTftWidth = tftPanelWidth;
  int oldTftHeight = tftPanelHeight;
  int oldTftRotation = tftRotation;
  int oldI2cSda  = i2cSdaPin;
  int oldI2cScl  = i2cSclPin;
  bool oldDisplayEnabled = displayEnabled;
  bool oldDisplayUseTft = displayUseTft;
  bool oldClockUse24Hour = clockUse24Hour;
  bool oldTempUseFahrenheit = tempUseFahrenheit;

  // Weather (Open-Meteo)
  if (server.hasArg("meteoLocation")) {
    meteoLocation = cleanName(server.arg("meteoLocation"));
  }
  if (server.hasArg("meteoModelSelect")) {
    String sel = cleanMeteoModel(server.arg("meteoModelSelect"));
    if (sel == "custom" && server.hasArg("meteoModelCustom")) {
      meteoModel = cleanMeteoModel(server.arg("meteoModelCustom"));
    } else {
      meteoModel = cleanMeteoModel(sel);
    }
  } else if (server.hasArg("meteoModel")) {
    meteoModel = cleanMeteoModel(server.arg("meteoModel"));
  }
  if (server.hasArg("meteoLat")) {
    String s = server.arg("meteoLat"); s.trim();
    if (!s.length()) {
      meteoLat = NAN;
    } else {
      float v = s.toFloat();
      if (v >= -90.0f && v <= 90.0f) meteoLat = v;
    }
  }
  if (server.hasArg("meteoLon")) {
    String s = server.arg("meteoLon"); s.trim();
    if (!s.length()) {
      meteoLon = NAN;
    } else {
      float v = s.toFloat();
      if (v >= -180.0f && v <= 180.0f) meteoLon = v;
    }
  }
  // Fallback: allow "lat,lon" in the latitude field
  if (!isValidLatLon(meteoLat, meteoLon) && server.hasArg("meteoLat")) {
    float la = NAN, lo = NAN;
    if (parseLatLon(server.arg("meteoLat"), la, lo)) {
      meteoLat = la;
      meteoLon = lo;
    }
  }
  if (server.hasArg("climateSource")) {
    climateSource = parseClimateSource(server.arg("climateSource"));
  }
  if (server.hasArg("dhtSensorPin")) {
    int p = -1;
    if (parseRequiredIntArg(server.arg("dhtSensorPin"), p, displayCfgErr, F("DHT22 GPIO"))) {
      if (p == -1 || isValidOutputPin(p)) dhtSensorPin = p;
      else displayCfgErr += "DHT22 GPIO invalid or not output-capable: " + String(p) + "\n";
    }
  }

  // Zones mode (1..MAX_ZONES, 4 keeps tank/mains behaviour)
  if (server.hasArg("zonesMode")) {
    int z = server.arg("zonesMode").toInt();
    if (z < 1) z = 1;
    if (z > (int)MAX_ZONES) z = MAX_ZONES;
    for (int i = z; i < (int)zonesCount; ++i) pendingStart[i] = false;
    zonesCount = (uint8_t)z;
  }

  // Run mode (sequential vs concurrent)
  runZonesConcurrent = server.hasArg("runConcurrent");
#if defined(CARRIER_SINGLE_ZONE_ONLY) && CARRIER_SINGLE_ZONE_ONLY
  runZonesConcurrent = false;
#endif
  smartWateringEnabled = server.hasArg("smartWatering");
  smartRunTime2TempEnabled = server.hasArg("smartRunTime2TempEnabled");
  if (server.hasArg("smartTempBasis")) smartTempBasis=server.arg("smartTempBasis").toInt();
  if (server.hasArg("smartMinimumMin")) smartMinimumMin=server.arg("smartMinimumMin").toInt();
  if (server.hasArg("smartMaximumIncreasePct")) smartMaximumIncreasePct=server.arg("smartMaximumIncreasePct").toInt();
  if (server.hasArg("smartHysteresis")) smartHysteresisC=server.arg("smartHysteresis").toFloat();
  if (server.hasArg("smartSeasonalPct")) smartSeasonalPct=server.arg("smartSeasonalPct").toInt();
  if (server.hasArg("smartDryMoistureBonusPct")) smartDryMoistureBonusPct=server.arg("smartDryMoistureBonusPct").toInt();
  if (server.hasArg("smartHysteresis") && (server.hasArg("tempUnit") ? server.arg("tempUnit")=="F" : tempUseFahrenheit)) smartHysteresisC *= 5.0f/9.0f;
  for (int z=0; z<MAX_ZONES; ++z) {
    if (server.hasArg("smartZoneMode"+String(z))) smartZoneMode[z]=server.arg("smartZoneMode"+String(z)).toInt();
    if (server.hasArg("smartZoneCool"+String(z))) smartZoneCoolPct[z]=server.arg("smartZoneCool"+String(z)).toInt();
    if (server.hasArg("smartZoneHot"+String(z))) smartZoneHotPct[z]=server.arg("smartZoneHot"+String(z)).toInt();
    if (server.hasArg("smartZoneVeryHot"+String(z))) smartZoneVeryHotPct[z]=server.arg("smartZoneVeryHot"+String(z)).toInt();
  }
  smartRuleState=-1;


  const bool submittedFahrenheit = server.hasArg("tempUnit")
                                    ? (server.arg("tempUnit") == "F")
                                    : tempUseFahrenheit;
  auto submittedTempToC = [&](float value) -> float {
    return submittedFahrenheit ? (value - 32.0f) * 5.0f / 9.0f : value;
  };
  if (server.hasArg("smartRunTime2AboveTemp"))
    smartRunTime2AboveTempC = submittedTempToC(server.arg("smartRunTime2AboveTemp").toFloat());
  float coolTemp = server.hasArg("smartCoolTemp") ? submittedTempToC(server.arg("smartCoolTemp").toFloat()) : smartCoolTempC;
  float hotTemp = server.hasArg("smartHotTemp") ? submittedTempToC(server.arg("smartHotTemp").toFloat()) : smartHotTempC;
  float veryHotTemp = server.hasArg("smartVeryHotTemp") ? submittedTempToC(server.arg("smartVeryHotTemp").toFloat()) : smartVeryHotTempC;
  if (coolTemp >= -30.0f && veryHotTemp <= 60.0f && coolTemp < hotTemp && hotTemp < veryHotTemp) {
    smartCoolTempC = coolTemp;
    smartHotTempC = hotTemp;
    smartVeryHotTempC = veryHotTemp;
  }
  if (server.hasArg("smartCoolPct")) {
    int v = server.arg("smartCoolPct").toInt();
    if (v >= -100 && v <= 300) smartCoolAdjustPct = v;
  }
  if (server.hasArg("smartHotPct")) {
    int v = server.arg("smartHotPct").toInt();
    if (v >= -100 && v <= 300) smartHotAdjustPct = v;
  }
  if (server.hasArg("smartVeryHotPct")) {
    int v = server.arg("smartVeryHotPct").toInt();
    if (v >= -100 && v <= 300) smartVeryHotAdjustPct = v;
  }
  if (server.hasArg("smartActualRainMm")) {
    float v = server.arg("smartActualRainMm").toFloat();
    if (v >= 0.0f && v <= 200.0f) smartActualRainSkipMm = v;
  }
  if (server.hasArg("smartLightRainPct")) {
    int v = server.arg("smartLightRainPct").toInt();
    if (v >= -100 && v <= 300) smartLightRainAdjustPct = v;
  }
  if (server.hasArg("smartForecastRainMm")) {
    float v = server.arg("smartForecastRainMm").toFloat();
    if (v >= 0.0f && v <= 200.0f) smartForecastRainSkipMm = v;
  }
  moistureProbeEnabled = server.hasArg("moistureProbeEnabled");
  if (server.hasArg("moistureSource")) moistureUseMeteo = (server.arg("moistureSource") == "meteo");
  // Settings may change coordinates or source; discard the old site reading.
  meteoMoisturePct = -1;
  meteoMoistureAttempted = false;
  if (server.hasArg("moisturePin")) {
    int p = server.arg("moisturePin").toInt();
    moisturePin = (p == -1 || isValidAdcPin(p)) ? p : -1;
  }
  if (server.hasArg("moistureDryRaw")) {
    int v = server.arg("moistureDryRaw").toInt();
    if (v >= 0 && v <= 4095) moistureDryRaw = v;
  }
  if (server.hasArg("moistureWetRaw")) {
    int v = server.arg("moistureWetRaw").toInt();
    if (v >= 0 && v <= 4095) moistureWetRaw = v;
  }
  if (server.hasArg("moistureSkipPct")) {
    int v = server.arg("moistureSkipPct").toInt();
    if (v >= 0 && v <= 100) moistureSkipThresholdPct = v;
  }

  // Rain forecast gate
  rainDelayFromForecastEnabled = !server.hasArg("rainForecastDisabled");

  // Delay toggles
  rainDelayEnabled = server.hasArg("rainDelay");
  windDelayEnabled = server.hasArg("windCancelEnabled");

  // Physical rain sensor
  rainSensorEnabled = server.hasArg("rainSensorEnabled");
  if (server.hasArg("rainSensorPin")) {
    int pin = server.arg("rainSensorPin").toInt();
    if (isValidGpioPin(pin)) rainSensorPin = pin;
  }
  rainSensorInvert = server.hasArg("rainSensorInvert");

  // Wind threshold
  if (server.hasArg("windSpeedThreshold")) {
    windSpeedThreshold = server.arg("windSpeedThreshold").toFloat();
    if (windSpeedThreshold < 0) windSpeedThreshold = 0;
  }

  // Rain cooldown (hours ? minutes + uint8)
  if (server.hasArg("rainCooldownHours")) {
    int h = server.arg("rainCooldownHours").toInt();
    if (h < 0) h = 0;
    rainCooldownHours = (uint8_t)h;
    rainCooldownMin   = h * 60;
  }

  // 24h rain threshold (mm)
  if (server.hasArg("rainThreshold24h")) {
    int mm = server.arg("rainThreshold24h").toInt();
    if (mm < 0) mm = 0;
    rainThreshold24h_mm = mm;
  }

  // Pause handling
  bool resumeNow = server.hasArg("resumeNow");
  int pauseHours = server.hasArg("pauseHours") ? server.arg("pauseHours").toInt() : 0;
  time_t nowEp   = time(nullptr);

  if (resumeNow) {
    systemPaused    = false;
    pauseUntilEpoch = 0;
  } else {
    if (server.hasArg("pauseEnable")) {
      if (pauseHours > 0) {
        systemPaused    = true;
        pauseUntilEpoch = nowEp + (time_t)pauseHours * 3600;
      } else {
        // 0 hours + checkbox = "until manual resume"
        systemPaused    = true;
        pauseUntilEpoch = 0;
      }
    } else {
      // Checkbox not ticked ? clear pause
      systemPaused    = false;
      pauseUntilEpoch = 0;
    }
  }

  // Water mode
  if (server.hasArg("waterMode")) {
    String wm = server.arg("waterMode");
    if (wm == "tank") {
      justUseTank  = true;
      justUseMains = false;
    } else if (wm == "mains") {
      justUseTank  = false;
      justUseMains = true;
    } else { // auto
      justUseTank  = false;
      justUseMains = false;
    }
  }

  // Tank low threshold
  if (server.hasArg("tankThresh")) {
    int th = server.arg("tankThresh").toInt();
    if (th < 0)   th = 0;
    if (th > 100) th = 100;
    tankLowThresholdPct = th;
  }
  tankEnabled = server.hasArg("tankEnabled");

  // GPIO fallback pins
  for (int i = 0; i < MAX_ZONES; i++) {
    String key = "zonePin" + String(i);
    if (server.hasArg(key)) {
      int p = server.arg(key).toInt();
      if (p == -1 || isValidOutputPin(p)) zonePins[i] = p;
    }
    String polarityKey = "zonePinLow" + String(i);
    zoneGpioActiveLow[i] = server.hasArg(polarityKey);
  }
  if (server.hasArg("mainsPin")) {
    int p = server.arg("mainsPin").toInt();
    if (p == -1 || isValidOutputPin(p)) mainsPin = p;
  }
  mainsGpioActiveLow = server.hasArg("mainsPinLow");
  if (server.hasArg("tankPin")) {
    int p = server.arg("tankPin").toInt();
    if (p == -1 || isValidOutputPin(p)) tankPin = p;
  }
  tankGpioActiveLow = server.hasArg("tankPinLow");
  if (server.hasArg("powerSupplyPin")) {
    int p = server.arg("powerSupplyPin").toInt();
    if (p == -1 || isValidOutputPin(p)) powerSupplyPin = p;
  }
  powerSupplyActiveLow = server.hasArg("powerSupplyPinLow");
  if (server.hasArg("tankLevelPin")) {
    int p = server.arg("tankLevelPin").toInt();
    if (p == -1 || isValidAdcPin(p)) tankLevelPin = p;
  }
  // Photoresistor auto-backlight
  photoAutoEnabled = server.hasArg("photoAuto");
  if (server.hasArg("photoPin")) {
    int p = server.arg("photoPin").toInt();
    if (isValidPhotoPin(p)) photoPin = p;
  }
  if (server.hasArg("photoThreshold")) {
    int th = server.arg("photoThreshold").toInt();
    if (th < 0) th = 0;
    if (th > 4095) th = 4095;
    photoThreshold = th;
  }
  photoInvert = server.hasArg("photoInvert");
  if (server.hasArg("displayType")) {
    String dm = server.arg("displayType");
    dm.toLowerCase();
    if (dm == "none") {
      displayEnabled = false;
    } else if (dm == "tft") {
      displayEnabled = true;
      displayUseTft = true;
    } else if (dm == "oled") {
      displayEnabled = true;
      displayUseTft = false;
    }
  }
  if (server.hasArg("clockFormat")) {
    clockUse24Hour = (server.arg("clockFormat") != "12");
  }
  if (server.hasArg("tempUnit")) {
    tempUseFahrenheit = (server.arg("tempUnit") == "F");
  }
  if (server.hasArg("tftRotation")) {
    int r = server.arg("tftRotation").toInt();
    if (r < 0) r = 0;
    if (r > 3) r = 3;
    tftRotation = (uint8_t)r;
  }
  if (server.hasArg("tftWidth")) {
    int v = 0;
    if (parseRequiredIntArg(server.arg("tftWidth"), v, displayCfgErr, F("TFT width"))) {
      if (isValidTftDimension(v)) tftPanelWidth = (int16_t)v;
      else displayCfgErr += "TFT width out of range: " + String(v) + " (allowed 120..400)\n";
    }
  }
  if (server.hasArg("tftHeight")) {
    int v = 0;
    if (parseRequiredIntArg(server.arg("tftHeight"), v, displayCfgErr, F("TFT height"))) {
      if (isValidTftDimension(v)) tftPanelHeight = (int16_t)v;
      else displayCfgErr += "TFT height out of range: " + String(v) + " (allowed 120..400)\n";
    }
  }
  // TFT SPI pins (apply on reboot)
  if (server.hasArg("tftSclk")) {
    int p = 0;
    if (parseRequiredIntArg(server.arg("tftSclk"), p, displayCfgErr, F("TFT SCK"))) {
      if (isValidTftSignalPin(p)) tftSclkPin = p;
      else displayCfgErr += "TFT SCK invalid/unsafe: GPIO" + String(p) + "\n";
    }
  }
  if (server.hasArg("tftMosi")) {
    int p = 0;
    if (parseRequiredIntArg(server.arg("tftMosi"), p, displayCfgErr, F("TFT MOSI"))) {
      if (isValidTftSignalPin(p)) tftMosiPin = p;
      else displayCfgErr += "TFT MOSI invalid/unsafe: GPIO" + String(p) + "\n";
    }
  }
  if (server.hasArg("tftCs")) {
    int p = 0;
    if (parseRequiredIntArg(server.arg("tftCs"), p, displayCfgErr, F("TFT CS"))) {
      if (isValidTftSignalPin(p)) tftCsPin = p;
      else displayCfgErr += "TFT CS invalid/unsafe: GPIO" + String(p) + "\n";
    }
  }
  if (server.hasArg("tftDc")) {
    int p = 0;
    if (parseRequiredIntArg(server.arg("tftDc"), p, displayCfgErr, F("TFT DC"))) {
      if (isValidTftSignalPin(p)) tftDcPin = p;
      else displayCfgErr += "TFT DC invalid/unsafe: GPIO" + String(p) + "\n";
    }
  }
  if (server.hasArg("tftRst")) {
    int p = 0;
    if (parseRequiredIntArg(server.arg("tftRst"), p, displayCfgErr, F("TFT RST"))) {
      if (isValidOptionalTftPin(p)) tftRstPin = p;
      else displayCfgErr += "TFT RST invalid/unsafe: GPIO" + String(p) + "\n";
    }
  }
  if (server.hasArg("tftBl")) {
    int p = 0;
    if (parseRequiredIntArg(server.arg("tftBl"), p, displayCfgErr, F("TFT BL"))) {
      if (isValidOptionalTftPin(p)) tftBlPin = p;
      else displayCfgErr += "TFT BL invalid/unsafe: GPIO" + String(p) + "\n";
    }
  }
  if (displayCfgErr.length()) {
    server.send(400, "text/plain", displayCfgErr);
    return;
  }
#if ENABLE_OTA
  if (changeOtaPassword) {
    otaPassword = requestedOtaPassword;
    ArduinoOTA.setPassword(otaPassword.c_str());
  }
#endif
  if (server.hasArg("manualSelectPin")) {
    int p = server.arg("manualSelectPin").toInt();
    if (p == -1 || isValidGpioPin(p)) manualSelectPin = p;
  }
  if (server.hasArg("manualStartPin")) {
    int p = server.arg("manualStartPin").toInt();
    if (p == -1 || isValidGpioPin(p)) manualStartPin = p;
  }

  // Keep the legacy global polarity aligned for backward-compatible saves.
  gpioActiveLow = false;
  for (int i = 0; i < MAX_ZONES; ++i) {
    if (zoneGpioActiveLow[i]) { gpioActiveLow = true; break; }
  }
  if (mainsGpioActiveLow || tankGpioActiveLow) gpioActiveLow = true;
  if (powerSupplyActiveLow) gpioActiveLow = true;

  // Timezone mode + values
  if (server.hasArg("tzMode")) {
    int m = server.arg("tzMode").toInt();
    if (m < 0) m = 0;
    if (m > 2) m = 2;
    tzMode = (TZMode)m;
  }
  if (server.hasArg("tzPosix")) {
    String v = server.arg("tzPosix");
    v.trim();
    if (v.length()) tzPosix = v;
  }
  if (server.hasArg("tzIANA")) {
    String v = server.arg("tzIANA");
    v.trim();
    if (v.length()) {
      tzIANA = v;
      const char* mapped = posixForIanaZone(tzIANA);
      if (mapped) {
        tzPosix = mapped;
        tzMode = TZ_POSIX;
      }
    }
  }
  if (server.hasArg("tzFixed")) {
    tzFixedOffsetMin = (int16_t)server.arg("tzFixed").toInt();
  }

  if (server.hasArg("noWaterPresent")) {
    for (int i = 0; i < NO_WATER_PERIODS; ++i) {
      String key = String("noWater") + i;
      int sh, sm, eh, em;
      if (sscanf(server.arg(key + "Start").c_str(), "%d:%d", &sh, &sm) != 2 ||
          sscanf(server.arg(key + "End").c_str(), "%d:%d", &eh, &em) != 2 ||
          sh < 0 || sh > 23 || eh < 0 || eh > 23 || sm < 0 || sm > 59 || em < 0 || em > 59) continue;
      int mask = 0;
      for (int d = 0; d < 7; ++d) if (server.hasArg(key + "Day" + d)) mask |= 1 << d;
      noWaterEnabled[i] = server.hasArg(key + "Enabled") && mask != 0;
      noWaterDays[i] = mask; noWaterStart[i] = sh * 60 + sm; noWaterEnd[i] = eh * 60 + em;
    }
    enforceNoWaterPeriod();
  }

  if (server.hasArg("scheduleHtmlCss")) {
    scheduleHtmlCustomCss = sanitizeScheduleHtmlCss(server.arg("scheduleHtmlCss"));
  }

  // MQTT
  mqttEnabled = server.hasArg("mqttEnabled");
  if (server.hasArg("mqttBroker")) mqttBroker = server.arg("mqttBroker");
  if (server.hasArg("mqttPort"))   mqttPort   = (uint16_t)server.arg("mqttPort").toInt();
  if (server.hasArg("mqttUser"))   mqttUser   = server.arg("mqttUser");
  if (server.hasArg("mqttPass"))   mqttPass   = server.arg("mqttPass");
  if (server.hasArg("mqttBase"))   mqttBase   = server.arg("mqttBase");

  bool tftPinsChanged = (oldTftSclk != tftSclkPin ||
                         oldTftMosi != tftMosiPin ||
                         oldTftCs   != tftCsPin   ||
                         oldTftDc   != tftDcPin   ||
                         oldTftRst  != tftRstPin  ||
                         oldTftBl   != tftBlPin);
  bool tftGeometryChanged = (oldTftWidth != tftPanelWidth ||
                             oldTftHeight != tftPanelHeight);

  if (server.hasArg("i2cSda")) {
    int p = server.arg("i2cSda").toInt();
    if (isValidGpioPin(p)) i2cSdaPin = p;
  }
  if (server.hasArg("i2cScl")) {
    int p = server.arg("i2cScl").toInt();
    if (isValidGpioPin(p)) i2cSclPin = p;
  }

  bool i2cPinsChanged = (oldI2cSda != i2cSdaPin || oldI2cScl != i2cSclPin);
  bool displayModeChanged = (oldDisplayEnabled != displayEnabled || oldDisplayUseTft != displayUseTft);
  bool clockFormatChanged = (oldClockUse24Hour != clockUse24Hour);
  bool tempUnitChanged = (oldTempUseFahrenheit != tempUseFahrenheit);
  bool climateSourceChanged = (oldClimateSource != climateSource);
  bool dhtPinChanged = (oldDhtSensorPin != dhtSensorPin);
  bool tftRotationChanged = (oldTftRotation != (int)tftRotation);

  // Persist and re-apply runtime things
  validatePinMap();
  configureStatusPixel();
  saveConfig();
  initManualButtons();
  initGpioPinsForZones();
  if (!displayModeChanged && !tftGeometryChanged && displayEnabled && displayUseTft && tftRotationChanged) {
    tft.setRotation(tftRotation);
  }
  if (i2cPinsChanged || climateSourceChanged || dhtPinChanged) {
    localAhtReady = false;
    localAhtLastAttemptMs = 0;
    resetLocalDhtSensor();
    localClimateLastReadMs = 0;
    localClimateValid = false;
    localTempC = NAN;
    localHumidityPct = NAN;
  }
  // The next loop iteration refreshes local climate without delaying the save.
  localClimateLastReadMs = 0;
  if (clockFormatChanged || tempUnitChanged || climateSourceChanged || dhtPinChanged) {
    g_forceHomeReset = true;
    lastScreenRefresh = 0;
  }

  // --- NEW: if location/coords changed, force a weather refresh ---
  auto coordChanged = [](float a, float b) -> bool {
    if (!isfinite(a) && !isfinite(b)) return false;
    if (!isfinite(a) || !isfinite(b)) return true;
    return fabsf(a - b) > 0.0001f;
  };
  if (coordChanged(oldLat, meteoLat) || coordChanged(oldLon, meteoLon) || (oldLoc != meteoLocation) || (oldModel != meteoModel) || climateSourceChanged || dhtPinChanged) {
    // Clear current / forecast caches and timers
    cachedWeatherData = static_cast<const char*>(nullptr); // Release capacity as well as the contents.
    forecastAvailable = false;
    lastWeatherUpdate   = 0;
    lastForecastUpdate  = 0;
    ++weatherGeneration; // Discard in-flight results from previous settings.
    currentRetry = WeatherRetry{};
    forecastRetry = WeatherRetry{};

    // Reset derived metrics so /status & UI show clean values until next fetch
    rain1hNow           = 0.0f;
    rain3hNow           = 0.0f;
    curTempC            = NAN;
    curFeelsC           = NAN;
    curPressureHpa      = NAN;
    prevPressureHpa     = NAN;
    curPressureTrend    = 0;
    curWindMs           = NAN;
    curGustMs           = NAN;
    curWindDirDeg       = NAN;
    curHumidityPct      = -1;
    curWeatherCode      = -1;
    curUtcOffsetSec     = 0;
    curWeatherValid     = false;
    rainNext12h_mm      = 0.0f;
    rainNext24h_mm      = 0.0f;
    popNext12h_pct      = -1;
    nextRainIn_h        = -1;
    maxGust24h_ms       = 0.0f;
    todayMin_C          = NAN;
    todayMax_C          = NAN;
    todaySunrise        = 0;
    todaySunset         = 0;
    daylightSeconds = NAN;
    daylightChangeSeconds = NAN;
    daylightDate[0] = '\0';
    clearRainHistoryState();
    // The next loop iteration refreshes local climate without delaying the save.
    localClimateLastReadMs = 0;
  }


  if (oldTzMode != tzMode || oldTzPosix != tzPosix || oldTzIana != tzIANA || oldTzFixed != tzFixedOffsetMin) {
    applyTimezoneAndSNTP(false);
  }
  mqttSetup();             // reconfigure client; loop() will reconnect

  if (tftPinsChanged || tftGeometryChanged || i2cPinsChanged || displayModeChanged) {
    // Do not redirect into a controller that is about to restart.
    server.send(200, "text/html", "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'><meta http-equiv='refresh' content='8;url=/setup?saved=1'><title>Settings saved</title></head><body><h1>Settings saved</h1><p>Restarting to apply display or pin changes. Setup will reopen shortly.</p><a href='/setup?saved=1'>Open Setup</a></body></html>");
    Serial.println("[CFG] Display/pin mapping changed, restarting to apply...");
    delay(200);
    ESP.restart();
    return;
  }
  server.sendHeader("Location", "/setup?saved=1", true);
  server.send(303, "text/plain", "");
}
void handleClearEvents() {
  HttpScope _scope;
  totalScheduledRuntimeSec = 0;
  totalManualRuntimeSec = 0;
  if (LittleFS.exists("/events.csv")) {
    if (LittleFS.remove("/events.csv")) memset(runStartId, 0, sizeof(runStartId));
  }
  server.sendHeader("Location", "/events", true);
  server.send(302, "text/plain", "");
}

static uint32_t readBootCount() {
  if (!LittleFS.exists("/boot_count.txt")) return 0;
  File f = LittleFS.open("/boot_count.txt", "r");
  if (!f) return 0;
  String value = f.readString();
  f.close();
  value.trim();
  if (!value.length()) return 0;
  return (uint32_t)strtoul(value.c_str(), nullptr, 10);
}

static bool saveBootCount(uint32_t count) {
  File f = LittleFS.open("/boot_count.txt", "w");
  if (!f) {
    Serial.println("[BOOT] Unable to persist boot count");
    return false;
  }
  const bool saved = f.print(count) > 0;
  f.close();
  return saved;
}

static void updateBootCount() {
  bootCount = readBootCount();
  if (bootCount != 0xFFFFFFFFUL) ++bootCount;
  saveBootCount(bootCount);
}

static bool isValidUpdateReportEventId(const String& value) {
  if (value.length() != 32) return false;
  for (size_t i = 0; i < value.length(); ++i) {
    const char c = value[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
  }
  return true;
}

static String makeUpdateReportEventId() {
  char value[33];
  snprintf(value, sizeof(value), "%08lx%08lx%08lx%08lx",
           (unsigned long)esp_random(), (unsigned long)esp_random(),
           (unsigned long)esp_random(), (unsigned long)esp_random());
  return String(value);
}

static bool saveUpdateReportState(bool reported) {
  File f = LittleFS.open(kUpdateReportStatePath, "w");
  if (!f) return false;
  f.println(F("UPDATE_REPORT1"));
  f.println(kFirmwareVersion);
  f.println(updateReportEventId);
  f.println(reported ? '1' : '0');
  f.close();
  return true;
}

static void initUpdateReportState() {
  String savedVersion;
  String savedEventId;
  bool reported = false;

  File f = LittleFS.open(kUpdateReportStatePath, "r");
  if (f) {
    String magic = f.readStringUntil('\n'); magic.trim();
    savedVersion = f.readStringUntil('\n'); savedVersion.trim();
    savedEventId = f.readStringUntil('\n'); savedEventId.trim();
    String savedReported = f.readStringUntil('\n'); savedReported.trim();
    reported = savedReported == "1";
    f.close();
    if (magic != "UPDATE_REPORT1") savedVersion = "";
  }

  if (savedVersion == kFirmwareVersion && isValidUpdateReportEventId(savedEventId)) {
    updateReportEventId = savedEventId;
    updateReportPending = !reported;
  } else {
    updateReportEventId = makeUpdateReportEventId();
    updateReportPending = true;
    saveUpdateReportState(false);
  }
  updateReportNextAttemptMs = millis() + UPDATE_REPORT_BOOT_DELAY_MS;
}

static void sendUpdateReport(WeatherJob& job) {
  WiFiClientSecure secure;
  secure.setInsecure();
  secure.setHandshakeTimeout(5);
  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(5000);
  if (!http.begin(secure, kUpdateReportUrl)) { job.reportCode = -1; return; }
  http.addHeader("Content-Type", "application/json");
  http.addHeader("User-Agent", String("ESP32-Irrigation/") + kFirmwareVersion);
  job.reportCode = http.POST(job.reportPayload);
  http.end();

}

static void tickUpdateReport() {
  const uint32_t now = millis();
  if (weatherBusy && weatherJob.report) {
    uint8_t token;
    if (xQueueReceive(weatherResults, &token, 0) != pdTRUE) return;
    weatherBusy = false;
    const int code = weatherJob.reportCode;
    releaseWeatherJobPayloads();
    updateReportNextAttemptMs = now + UPDATE_REPORT_RETRY_MS;
    if (code >= 200 && code < 300) {
      updateReportPending = false;
      saveUpdateReportState(true);
      Serial.printf("[UPDATE] Firmware %s success reported\n", kFirmwareVersion);
    } else {
      Serial.printf("[UPDATE] Success report retry scheduled (HTTP %d)\n", code);
    }
  }
  if (!updateReportPending || weatherBusy || WiFi.status() != WL_CONNECTED) return;
  if ((int32_t)(now - updateReportNextAttemptMs) < 0) return;
  updateReportNextAttemptMs = now + UPDATE_REPORT_RETRY_MS;
  if (!startWeatherWorker()) return;
  JsonDocument doc;
  doc["version"] = kFirmwareVersion;
  #if defined(CONFIG_IDF_TARGET_ESP32S3)
    doc["board"] = "esp32-s3-devkitc-1";
  #else
    doc["board"] = "esp32-dev";
  #endif
  doc["eventId"] = updateReportEventId;
  String payload;
  serializeJson(doc, payload);


  weatherJob = WeatherJob{};
  weatherJob.report = true;
  weatherJob.reportPayload = payload;
  uint8_t token = 1;
  weatherBusy = xQueueSend(weatherRequests, &token, 0) == pdTRUE;
}
