/*
 * SMD Hot-Air Blower Controller  --  ESP32-WROOM-32 (38-pin DevKit)
 * Hardware : 2x KY-040 encoder (Temp + Fan), ILI9341 2.8" 240x320 TFT, TTP223 touch,
 *            reed switch, MAX6675 + K-type, triac/SSR heater, PWM fan, buzzer
 * Libraries: Adafruit GFX Library (canvas + fonts only), TFT_eSPI (display driver)
 *
 * v7.0  (display rewrite, control/safety logic unchanged)
 *   - Panel orientation / colour order / inversion are now set from CODE (see DISPLAY_* below),
 *     so the User_Setup.h values for TFT_INVERSION_* and TFT_RGB_ORDER no longer matter.
 *     They can also be changed live over Serial:  inv 0/1 | bgr 0/1 | flip 0-3  (then "save")
 *   - Native 320x240 rendering with anti-aliased shapes (no more scaled-up pixels)
 *   - Strip renderer (2 x 320x30 buffers) + DMA: low RAM, fast, tear-free
 *   - Spring/critically-damped eye animation, timeline blinks, micro-saccades, fade between screens
 *   - Better logos: fan, thermometer, heat-waves, hearts, sparkles ...
 *
 *   - Display wiring (VSPI):  SCK -> GPIO18, MOSI(SDI) -> GPIO23, CS -> GPIO15,
 *                             DC -> GPIO2,  RST -> GPIO4,  MISO not connected.
 *   - GPIO4 is the TFT reset, so the backlight is NOT controlled by this code
 *     (PIN_TFT_BL = -1). Connect the LED/BL pin of the display to 3.3V (always on).
 *   - Required User_Setup.h (TFT_eSPI):
 *         #define ILI9341_DRIVER
 *         #define TFT_MISO -1
 *         #define TFT_MOSI 23
 *         #define TFT_SCLK 18
 *         #define TFT_CS   15
 *         #define TFT_DC    2
 *         #define TFT_RST   4
 *         #define SPI_FREQUENCY 40000000      (use 27000000 if you see glitches)
 *         (do not define TFT_BL; keep the LOAD_ font defines)
 *
 * Settings menu: hold both encoder buttons together for 2 seconds.
 *      Fan button (short press)  = next item, turn any encoder to change the value,
 *      Temp button (short press) = save and exit.
 *
 * Encoders: Temp button short press = next channel, Fan button short press = previous channel.
 */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>          // must come before TFT_eSPI (GFXcanvas16 + GFX fonts)
#include <TFT_eSPI.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Preferences.h>
#include <math.h>
#include "esp_task_wdt.h"

// =====================================================================
//  PIN MAP  (TFT SPI pins are configured in TFT_eSPI User_Setup.h)
// =====================================================================
#define PIN_TFT_BL     -1      // -1 = backlight not controlled (GPIO4 is TFT RST). Wire BL to 3.3V
#define PIN_TC_SCK     22
#define PIN_TC_CS      21
#define PIN_TC_SO      19
#define PIN_ENT_CLK    32
#define PIN_ENT_DT     33
#define PIN_ENT_SW     25
#define PIN_ENF_CLK    34
#define PIN_ENF_DT     35
#define PIN_ENF_SW     36
#define PIN_TOUCH      39
#define PIN_REED       14
#define PIN_HEATER     26
#define PIN_FAN        27
#define PIN_BUZZER     13

// =====================================================================
//  CONFIG
// =====================================================================
#define TFT_ROTATION     1      // landscape 320x240 (the real orientation is set by DISPLAY_FLIP)

// ---- panel fixes (can also be changed live from Serial and saved) ----
#define DISPLAY_INVERT   0      // 0 = normal, 1 = inverted.  Colours inverted (white<->black)? toggle this
#define DISPLAY_BGR      0      // 0 = RGB panel, 1 = BGR panel. Red and blue swapped? toggle this
#define DISPLAY_FLIP     1      // 0 = none (old, mirrored picture), 1 = mirror fix A,
                                // 2 = mirror fix B (= A rotated 180 deg), 3 = rotated 180 deg only
                                // Picture readable but upside-down? use 2 instead of 1.
#define USE_DMA          1      // 1 = DMA transfer (fast). Set 0 if your TFT_eSPI/core combo has DMA issues

// 0 = robot eyes only in SLEEP (default). 1 = eyes also while the gun is cooling down
#define EYES_DURING_COOL 0

#define HEATER_DRIVE_PWM 0
#define HEATER_PWM_HZ    490
#define HEATER_WINDOW_MS 500
#define FAN_PWM_HZ       25000
#define FAN_KICK_MS      300
#define FAN_KICK_BELOW   70.0f
#define REED_AUTO        1

#define ENC_TEMP_INVERT  false
#define ENC_FAN_INVERT   false

#define NUM_CH           4
#define AUTO_OFF_DEFAULT_MIN 20
#define AUTO_OFF_WARN_MS 30000
#define SHORT_PRESS_MS   700

const int SET_MIN_C = 100, SET_MAX_C = 500, SET_STEP_C = 5;
const int FAN_MIN_PCT = 10, FAN_MAX_PCT = 100, FAN_STEP_PCT = 5;
const int FAN_DISPLAY_MIN = 10;

const int CH_DEF_SET[NUM_CH] = {180, 250, 320, 380};
const int CH_DEF_FAN[NUM_CH] = { 40,  50,  60,  70};

const float PEAK_MAX_DUTY      = 100.0f;
const float NORMAL_MAX_DUTY    = 90.0f;
const float PEAK_ENTER_ERR_C   = 25.0f;
const float PEAK_EXIT_ERR_C    = 3.0f;
const float PEAK_TAPER_C       = 35.0f;
const uint32_t PEAK_MAX_RUN_MS = 150000;

const float COOL_DONE_C        = 45.0f;

const float SENSOR_CUTOFF_C    = 700.0f;
const float REAL_CUTOFF_C      = 540.0f;
const float OVERSHOOT_INHIBIT_C= 30.0f;
const float OVERSHOOT_FAULT_C  = 80.0f;
const uint32_t TC_READ_MS      = 230;
const uint32_t TC_FAIL_MS      = 1000;
const uint32_t CTRL_STALE_MS   = 600;
const uint32_t NO_RISE_WIN_MS  = 30000;
const float    NO_RISE_MIN_C   = 3.0f;
const float    NO_RISE_BELOW_C = 150.0f;
const float    HOT_FAN_ON_C    = 55.0f;
const float    HOT_FAN_OFF_C   = 48.0f;

// =====================================================================
//  Helpers
// =====================================================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_SETUP(pin, ch, freq, bits) ledcAttach(pin, freq, bits)
  #define PWM_WRITE(pin, ch, val)        ledcWrite(pin, val)
#else
  #define PWM_SETUP(pin, ch, freq, bits) do { ledcSetup(ch, freq, bits); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, val)        ledcWrite(ch, val)
#endif
#define CH_HEATER 0
#define CH_FAN    1
#define CH_BL     2

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int   clampi(int v, int lo, int hi)       { return v < lo ? lo : (v > hi ? hi : v); }
static constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

// =====================================================================
//  Shared data  (safetyTask  <->  loop)
// =====================================================================
enum Fault : uint8_t { F_NONE = 0, F_SENSOR, F_OVER_SENSOR, F_OVER_REAL, F_OVERSHOOT, F_NO_RISE };
static const char *faultName(uint8_t f) {
  switch (f) {
    case F_SENSOR:      return "SENSOR ERR";
    case F_OVER_SENSOR: return "OVER TEMP";
    case F_OVER_REAL:   return "OVER TEMP";
    case F_OVERSHOOT:   return "OVERSHOOT";
    case F_NO_RISE:     return "NO HEAT RISE";
    default:            return "";
  }
}

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile float    g_raw = NAN, g_sensor = NAN, g_real = NAN;
static volatile bool     g_valid = false;
static volatile uint32_t g_seq = 0, g_sampleMs = 0;
static volatile float    g_reqHeater = 0, g_reqFan = 0;
static volatile uint32_t g_reqMs = 0;
static volatile float    g_outHeater = 0, g_outFan = 0;
static volatile uint8_t  g_fault = F_NONE;
static volatile bool     g_clearFault = false;
static volatile int      g_setpoint = 200;
static volatile int      g_offset = 0;
static volatile bool     g_calOn = true;
static volatile int      g_fanMinPct = 30;

struct SensorSnap { bool valid; float raw, sensor, real; uint32_t seq, ms; };
static SensorSnap getSensor() {
  SensorSnap s;
  portENTER_CRITICAL(&g_mux);
  s.valid = g_valid; s.raw = g_raw; s.sensor = g_sensor; s.real = g_real;
  s.seq = g_seq; s.ms = g_sampleMs;
  portEXIT_CRITICAL(&g_mux);
  return s;
}

// =====================================================================
//  Airflow calibration
// =====================================================================
const int16_t calFanPts[]  = {30, 60, 90};
const int16_t calSensPts[] = {100, 150, 200, 250, 300, 350, 400, 450, 500};
const int16_t calRealDefault[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};
int16_t calRealTbl[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};

static float lerpf(float x, float x0, float x1, float y0, float y1) {
  if (x1 == x0) return y0;
  return y0 + (y1 - y0) * ((x - x0) / (x1 - x0));
}
static float interpSeries(float x, const int16_t *xs, const int16_t *ys, uint8_t n) {
  if (x <= xs[0]) return lerpf(x, xs[0], xs[1], ys[0], ys[1]);
  for (uint8_t i = 1; i < n; i++)
    if (x <= xs[i]) return lerpf(x, xs[i - 1], xs[i], ys[i - 1], ys[i]);
  return lerpf(x, xs[n - 2], xs[n - 1], ys[n - 2], ys[n - 1]);
}
static float airflowCal(float sensorC, float fanPct) {
  uint8_t lo = 0, hi = 1;
  if (fanPct <= calFanPts[0]) { lo = 0; hi = 1; }
  else if (fanPct >= calFanPts[2]) { lo = 1; hi = 2; }
  else for (uint8_t i = 1; i < 3; i++) if (fanPct <= calFanPts[i]) { lo = i - 1; hi = i; break; }
  float a = interpSeries(sensorC, calSensPts, calRealTbl[lo], 9);
  float b = interpSeries(sensorC, calSensPts, calRealTbl[hi], 9);
  return lerpf(fanPct, calFanPts[lo], calFanPts[hi], a, b);
}

static int mapFanDisplayToActual(int disp) {
  int fm = g_fanMinPct;
  if (disp <= FAN_DISPLAY_MIN) return fm;
  if (disp >= FAN_MAX_PCT) return FAN_MAX_PCT;
  return fm + (disp - FAN_DISPLAY_MIN) * (FAN_MAX_PCT - fm) / (FAN_MAX_PCT - FAN_DISPLAY_MIN);
}

// =====================================================================
//  SAFETY TASK  (core 0) : sensor + heater/fan output owner
// =====================================================================
static bool tcRead(float &c) {
  digitalWrite(PIN_TC_CS, LOW);
  delayMicroseconds(10);
  uint16_t v = 0;
  for (int i = 15; i >= 0; i--) {
    digitalWrite(PIN_TC_SCK, LOW);
    delayMicroseconds(2);
    if (digitalRead(PIN_TC_SO)) v |= (1u << i);
    digitalWrite(PIN_TC_SCK, HIGH);
    delayMicroseconds(2);
  }
  digitalWrite(PIN_TC_CS, HIGH);
  digitalWrite(PIN_TC_SCK, LOW);
  if ((v & 0x8000) || (v & 0x0004)) return false;
  if ((v >> 3) == 0) return false;
  c = (v >> 3) * 0.25f;
  return true;
}

static void safetyLatch(uint8_t f) {
  if (g_fault == F_NONE) g_fault = f;
}

static void safetyTask(void *) {
  esp_task_wdt_add(NULL);
  uint32_t startMs = millis(), lastRead = 0, lastValidMs = startMs, lastHeaterOnMs = 0;
  bool forceFan = false, riseActive = false;
  float riseRef = 0; uint32_t riseMs = 0;
  int prevSet = g_setpoint; uint32_t setChgMs = 0;
  float prevFanOut = 0; uint32_t kickUntil = 0;

  for (;;) {
    uint32_t now = millis();
    esp_task_wdt_reset();

    if (now - lastRead >= TC_READ_MS) {
      lastRead = now;
      float c;
      if (tcRead(c)) {
        lastValidMs = now;
        float sensor = c + (g_calOn ? (float)g_offset : 0.0f);
        float real = g_calOn ? airflowCal(sensor, g_outFan) : c;
        portENTER_CRITICAL(&g_mux);
        g_raw = c; g_sensor = sensor; g_real = real; g_valid = true;
        g_sampleMs = now; g_seq++;
        portEXIT_CRITICAL(&g_mux);
      }
    }
    if (now - lastValidMs > TC_FAIL_MS) {
      portENTER_CRITICAL(&g_mux);
      g_valid = false; g_raw = g_sensor = g_real = NAN;
      portEXIT_CRITICAL(&g_mux);
    }

    SensorSnap s = getSensor();

    if (g_setpoint != prevSet) { prevSet = g_setpoint; setChgMs = now; }

    if (g_fault == F_NONE) {
      if (!s.valid) {
        if (now - startMs > TC_FAIL_MS + 500) safetyLatch(F_SENSOR);
      } else {
        if (s.sensor >= SENSOR_CUTOFF_C) safetyLatch(F_OVER_SENSOR);
        else if (s.real >= REAL_CUTOFF_C) safetyLatch(F_OVER_REAL);
        else if (s.real > g_setpoint + OVERSHOOT_FAULT_C && (now - lastHeaterOnMs) < 3000 &&
                 (now - setChgMs) > 5000)
          safetyLatch(F_OVERSHOOT);
        bool cond = (g_outHeater >= 60.0f) && (g_outFan > 0) && s.sensor < NO_RISE_BELOW_C &&
                    (g_setpoint - s.real) > 30.0f;
        if (cond) {
          if (!riseActive) { riseActive = true; riseRef = s.sensor; riseMs = now; }
          else if (now - riseMs >= NO_RISE_WIN_MS) {
            if (s.sensor - riseRef < NO_RISE_MIN_C) safetyLatch(F_NO_RISE);
            riseRef = s.sensor; riseMs = now;
          }
        } else riseActive = false;
      }
    } else if (g_clearFault) {
      g_clearFault = false;
      if (s.valid && s.raw <= COOL_DONE_C) { g_fault = F_NONE; riseActive = false; }
    }

    float heater = clampf(g_reqHeater, 0, PEAK_MAX_DUTY);
    float fan = clampf(g_reqFan, 0, 100);
    if (now - g_reqMs > CTRL_STALE_MS) heater = 0;
    if (g_fault != F_NONE || !s.valid) { heater = 0; fan = 100; }
    else if (s.real > g_setpoint + OVERSHOOT_INHIBIT_C) heater = 0;

    if (s.valid) {
      if (s.raw >= HOT_FAN_ON_C) forceFan = true;
      else if (s.raw <= HOT_FAN_OFF_C) forceFan = false;
    } else forceFan = true;
    if (forceFan && fan < 100) fan = (fan > 0) ? fan : 100;
    if (heater > 0 && fan < g_fanMinPct) fan = g_fanMinPct;

    g_outHeater = heater; g_outFan = fan;
    if (heater > 0) lastHeaterOnMs = now;

#if HEATER_DRIVE_PWM
    PWM_WRITE(PIN_HEATER, CH_HEATER, (uint32_t)(heater * 1023.0f / 100.0f + 0.5f));
#else
    digitalWrite(PIN_HEATER, (now % HEATER_WINDOW_MS) < (uint32_t)(heater * HEATER_WINDOW_MS / 100.0f));
#endif
    float fanDrive = fan;
    if (fan > 0.5f && prevFanOut < 0.5f && fan < FAN_KICK_BELOW) kickUntil = now + FAN_KICK_MS;
    if (fan > 0.5f && (int32_t)(kickUntil - now) > 0) fanDrive = 100.0f;
    prevFanOut = fan;
    PWM_WRITE(PIN_FAN, CH_FAN, (uint32_t)(fanDrive * 1023.0f / 100.0f + 0.5f));

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// =====================================================================
//  Settings (NVS)
// =====================================================================
Preferences prefs;
int   setpointC = 200;
int   fanCmdPct = 50;
float Kp = 2.0f, Ki = 0.12f, Kd = 6.0f;
bool  settingsDirty = false;
uint32_t settingsDirtyMs = 0;

int      chSet[NUM_CH], chFan[NUM_CH];
int      curCh = 0;
int      autoOffMin = AUTO_OFF_DEFAULT_MIN;
bool     buzzMute = false;
uint32_t runMin = 0, runAccMs = 0;

// panel configuration (runtime, saved in NVS)
int dispInv = DISPLAY_INVERT, dispBgr = DISPLAY_BGR, dispFlip = DISPLAY_FLIP;

// color palette for eyes / effects (editable in Settings)
#define PAL_N 8
static const uint16_t PAL[PAL_N] = {0xFFFF, 0x7EFF, 0x5FF1, 0xFF08, 0xFC63, 0xFBD7, 0xABDF, 0xFA28};
static const char *PAL_NAME[PAL_N] = {"White", "Ice", "Green", "Yellow", "Orange", "Pink", "Purple", "Red"};
int eyeColIdx = 0;   // default: white eyes
int fxColIdx  = 0;   // default: white mouth / nose / Zzz / marks

static void markDirty(uint32_t now) { settingsDirty = true; settingsDirtyMs = now; }
static void saveSettings() {
  prefs.putInt("set", setpointC);   prefs.putInt("fan", fanCmdPct);
  prefs.putInt("off", g_offset);    prefs.putInt("fmin", g_fanMinPct);
  prefs.putBool("cal", g_calOn);
  prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
  prefs.putBytes("tbl", calRealTbl, sizeof(calRealTbl));
  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); prefs.putInt(k, chSet[i]);
    snprintf(k, sizeof k, "c%df", i); prefs.putInt(k, chFan[i]);
  }
  prefs.putInt("ch", curCh);
  prefs.putInt("aoff", autoOffMin);
  prefs.putBool("mute", buzzMute);
  prefs.putUInt("runm", runMin);
  prefs.putInt("eyec", eyeColIdx);
  prefs.putInt("fxc", fxColIdx);
  prefs.putInt("dinv", dispInv);
  prefs.putInt("dbgr", dispBgr);
  prefs.putInt("dflp", dispFlip);
  settingsDirty = false;
}
static void loadSettings() {
  prefs.begin("blower", false);
  setpointC = clampi(prefs.getInt("set", 200), SET_MIN_C, SET_MAX_C);
  fanCmdPct = clampi(prefs.getInt("fan", 50), FAN_MIN_PCT, FAN_MAX_PCT);
  g_offset = clampi(prefs.getInt("off", 0), -100, 100);
  g_fanMinPct = clampi(prefs.getInt("fmin", 30), 10, 100);
  g_calOn = prefs.getBool("cal", true);
  Kp = prefs.getFloat("kp", Kp); Ki = prefs.getFloat("ki", Ki); Kd = prefs.getFloat("kd", Kd);
  if (prefs.getBytesLength("tbl") == sizeof(calRealTbl)) {
    int16_t tmp[3][9];
    prefs.getBytes("tbl", tmp, sizeof(tmp));
    bool ok = true;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) if (tmp[i][j] < 0 || tmp[i][j] > 900) ok = false;
    if (ok) memcpy(calRealTbl, tmp, sizeof(tmp));
  }

  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); chSet[i] = clampi(prefs.getInt(k, CH_DEF_SET[i]), SET_MIN_C, SET_MAX_C);
    snprintf(k, sizeof k, "c%df", i); chFan[i] = clampi(prefs.getInt(k, CH_DEF_FAN[i]), FAN_MIN_PCT, FAN_MAX_PCT);
  }
  if (!prefs.isKey("ch")) {
    chSet[0] = setpointC; chFan[0] = fanCmdPct; curCh = 0;
  } else curCh = clampi(prefs.getInt("ch", 0), 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  autoOffMin = clampi(prefs.getInt("aoff", AUTO_OFF_DEFAULT_MIN), 0, 120);
  buzzMute = prefs.getBool("mute", false);
  runMin = prefs.getUInt("runm", 0);
  eyeColIdx = clampi(prefs.getInt("eyec", 0), 0, PAL_N - 1);
  fxColIdx  = clampi(prefs.getInt("fxc", 0), 0, PAL_N - 1);
  dispInv  = clampi(prefs.getInt("dinv", DISPLAY_INVERT), 0, 1);
  dispBgr  = clampi(prefs.getInt("dbgr", DISPLAY_BGR), 0, 1);
  dispFlip = clampi(prefs.getInt("dflp", DISPLAY_FLIP), 0, 3);
  g_setpoint = setpointC;
}

static void syncChannel() { chSet[curCh] = setpointC; chFan[curCh] = fanCmdPct; }

// =====================================================================
//  Rotary encoders (KY-040)
// =====================================================================
#define DIR_CW  0x10
#define DIR_CCW 0x20
enum { R_START, R_CW_FINAL, R_CW_BEGIN, R_CW_NEXT, R_CCW_BEGIN, R_CCW_FINAL, R_CCW_NEXT };
static const uint8_t DRAM_ATTR ttable[7][4] = {
  {R_START,    R_CW_BEGIN,  R_CCW_BEGIN, R_START},
  {R_CW_NEXT,  R_START,     R_CW_FINAL,  R_START | DIR_CW},
  {R_CW_NEXT,  R_CW_BEGIN,  R_START,     R_START},
  {R_CW_NEXT,  R_CW_BEGIN,  R_CW_FINAL,  R_START},
  {R_CCW_NEXT, R_START,     R_CCW_BEGIN, R_START},
  {R_CCW_NEXT, R_CCW_FINAL, R_START,     R_START | DIR_CCW},
  {R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START}};

struct Encoder {
  uint8_t pClk, pDt, pSw;
  bool invert;
  volatile uint8_t state;
  volatile int32_t delta;
  bool swStable, swLast;
  uint32_t swChangeMs, swPressMs;
  bool swPressedEvent;
  uint32_t lastDetentMs;
  bool swShortEvent;
};
static Encoder encT = {PIN_ENT_CLK, PIN_ENT_DT, PIN_ENT_SW, ENC_TEMP_INVERT, 0, 0, false, false, 0, 0, false, 0, false};
static Encoder encF = {PIN_ENF_CLK, PIN_ENF_DT, PIN_ENF_SW, ENC_FAN_INVERT, 0, 0, false, false, 0, 0, false, 0, false};

static void IRAM_ATTR encIsr(void *arg) {
  Encoder *e = (Encoder *)arg;
  uint8_t p = (digitalRead(e->pDt) << 1) | digitalRead(e->pClk);
  e->state = ttable[e->state & 0x0f][p];
  uint8_t d = e->state & 0x30;
  if (d == DIR_CW) e->delta = e->delta + 1;
  else if (d == DIR_CCW) e->delta = e->delta - 1;
}
static void encBegin(Encoder &e) {
  pinMode(e.pClk, INPUT_PULLUP); pinMode(e.pDt, INPUT_PULLUP); pinMode(e.pSw, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(e.pClk), encIsr, &e, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(e.pDt), encIsr, &e, CHANGE);
}
static int32_t encTake(Encoder &e) {
  portENTER_CRITICAL(&g_mux);
  int32_t d = e.delta; e.delta = 0;
  portEXIT_CRITICAL(&g_mux);
  return e.invert ? -d : d;
}
static int encSteps(Encoder &e, int32_t d, uint32_t now, int maxMul) {
  if (d == 0) return 0;
  uint32_t gap = now - e.lastDetentMs;
  e.lastDetentMs = now;
  int mul = 1;
  if (gap < 45 || abs(d) >= 3) mul = 4; else if (gap < 100 || abs(d) >= 2) mul = 2;
  if (mul > maxMul) mul = maxMul;
  return d * mul;
}
static void encPollSwitch(Encoder &e, uint32_t now) {
  bool pressed = (digitalRead(e.pSw) == LOW);
  if (pressed != e.swLast) { e.swLast = pressed; e.swChangeMs = now; }
  if ((now - e.swChangeMs) > 30 && pressed != e.swStable) {
    e.swStable = pressed;
    if (pressed) { e.swPressMs = now; e.swPressedEvent = true; }
    else if (now - e.swPressMs < SHORT_PRESS_MS) e.swShortEvent = true;
  }
}

// =====================================================================
//  ON/OFF inputs  (Touch + Magnetic switch)
// =====================================================================
static bool touchLast = false, touchStable = false, reedLast = false, reedStable = false;
static uint32_t touchChg = 0, reedChg = 0, lastToggleMs = 0;
static bool toggleReq = false;
static int8_t reedReq = 0;
static uint32_t lastReedMs = 0;

static void pollOnOff(uint32_t now) {
  bool t = digitalRead(PIN_TOUCH) == HIGH;
  if (t != touchLast) { touchLast = t; touchChg = now; }
  if (now - touchChg > 40 && t != touchStable) {
    touchStable = t;
    if (t && now - lastToggleMs > 600) { toggleReq = true; lastToggleMs = now; }
  }
  bool r = digitalRead(PIN_REED) == LOW;
  if (r != reedLast) { reedLast = r; reedChg = now; }
  if (now - reedChg > 60 && r != reedStable) {
    reedStable = r;
#if REED_AUTO
    if (now - lastReedMs > 300) { reedReq = r ? -1 : 1; lastReedMs = now; }
#else
    if (now - lastToggleMs > 600) { toggleReq = true; lastToggleMs = now; }
#endif
  }
}

// =====================================================================
//  Buzzer
// =====================================================================
static const uint16_t BP_ON[]      = {70};
static const uint16_t BP_OFF[]     = {55, 70, 55};
static const uint16_t BP_REACHED[] = {300};
static const uint16_t BP_DENIED[]  = {40, 60, 40};
static const uint16_t BP_FAULT[]   = {220, 140, 220, 140, 220};
static const uint16_t BP_TICK[]    = {25};
static struct { const uint16_t *p; uint8_t n, i; uint32_t t; } beepS = {nullptr, 0, 0, 0};
#define BEEP(arr) beepStart(arr, sizeof(arr) / sizeof(arr[0]))
static void beepStart(const uint16_t *p, uint8_t n) {
  if (buzzMute && p != BP_FAULT) return;
  beepS.p = p; beepS.n = n; beepS.i = 0; beepS.t = millis();
  digitalWrite(PIN_BUZZER, HIGH);
}
static void beepUpdate(uint32_t now) {
  if (!beepS.p) return;
  if (now - beepS.t >= beepS.p[beepS.i]) {
    beepS.i++; beepS.t = now;
    if (beepS.i >= beepS.n) { digitalWrite(PIN_BUZZER, LOW); beepS.p = nullptr; }
    else digitalWrite(PIN_BUZZER, (beepS.i % 2) == 0);
  }
}

// =====================================================================
//  Heating controller  (loop / core 1)
// =====================================================================
enum Mode : uint8_t { M_SLEEP, M_HEAT, M_COOL, M_FAULT };
static Mode mode = M_COOL;
static bool bootDecided = false;
static bool peakActive = false, peakLocked = false, reachedArmed = true, faultAck = false;
static uint32_t peakRunMs = 0, coolOkSince = 0, wakeUntil = 0, reachedUntil = 0;
static uint32_t lastSeq = 0, lastSampleMs = 0, adjustUntil = 0;
static float lastDuty = 0, holdEst = 30.0f;
static uint32_t chToastUntil = 0;
static uint8_t  autoWarnSec = 0;
static uint32_t lastWarnBeepMs = 0;

struct Pid {
  float integ = 0, lastMeas = NAN, dFilt = 0;
  void reset() { integ = 0; lastMeas = NAN; dFilt = 0; }
  float step(float sp, float meas, float dt, bool integrate, float outMax) {
    float e = sp - meas, d = 0;
    if (!isnan(lastMeas) && dt > 0) {
      float raw = -(meas - lastMeas) / dt;
      dFilt += 0.3f * (raw - dFilt);
      d = dFilt;
    }
    lastMeas = meas;
    float p = Kp * e;
    float u = p + integ + Kd * d;
    if (integrate && !(u >= outMax && e > 0) && !(u <= 0 && e < 0)) {
      integ += Ki * e * dt;
      integ = clampf(integ, 0, outMax);
    }
    return clampf(p + integ + Kd * d, 0, outMax);
  }
} pid;

static void setCpu(uint32_t mhz) { if (getCpuFrequencyMhz() != mhz) setCpuFrequencyMhz(mhz); }

static uint32_t lastActivityMs = 0;
static uint8_t blLevel = 255;
// Backlight is not controlled when PIN_TFT_BL < 0 (display BL wired to 3.3V)
static void setBacklight(uint8_t v) {
  blLevel = v;
  if (PIN_TFT_BL >= 0) PWM_WRITE(PIN_TFT_BL, CH_BL, v);
}
static void activity(uint32_t now) { lastActivityMs = now; }

static void applyChannel(int c, uint32_t now, bool toast) {
  curCh = clampi(c, 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  g_setpoint = setpointC;
  reachedArmed = true; peakLocked = false;
  markDirty(now); adjustUntil = now + 1300; activity(now);
  if (toast) { chToastUntil = now + 1500; BEEP(BP_TICK); }
}

static void startHeating(uint32_t now) {
  mode = M_HEAT;
  pid.reset(); peakActive = false; peakLocked = false; peakRunMs = 0;
  reachedArmed = true; lastDuty = 0;
  wakeUntil = now + 1200; reachedUntil = 0;
  lastSampleMs = 0;
  setCpu(240); activity(now);
  BEEP(BP_ON);
}
static void startCooling(uint32_t now) {
  mode = M_COOL; coolOkSince = 0; lastDuty = 0; peakActive = false;
  activity(now);
  prefs.putUInt("runm", runMin);
  BEEP(BP_OFF);
}

static void controlUpdate(uint32_t now) {
  SensorSnap s = getSensor();
  uint8_t fault = g_fault;

  if (!bootDecided) {
    if (s.valid) { bootDecided = true; mode = (s.raw > COOL_DONE_C) ? M_COOL : M_SLEEP; }
    else if (now > 3000) { bootDecided = true; mode = M_COOL; }
    toggleReq = false; reedReq = 0;
  }

  if (fault && mode != M_FAULT) {
    mode = M_FAULT; faultAck = false; peakActive = false; lastDuty = 0;
    setCpu(240); activity(now); BEEP(BP_FAULT);
  }

  if (toggleReq || reedReq) {
    const bool tq = toggleReq; const int8_t rq = reedReq;
    toggleReq = false; reedReq = 0;
    activity(now);
    if (mode == M_FAULT) { faultAck = true; BEEP(BP_DENIED); }
    else if (bootDecided) {
      const bool wantOn = tq ? (mode != M_HEAT) : (rq > 0);
      if (wantOn && mode != M_HEAT) startHeating(now);
      else if (!wantOn && mode == M_HEAT) startCooling(now);
    }
  }

  autoWarnSec = 0;
  if (mode == M_HEAT && autoOffMin > 0) {
    uint32_t lim = (uint32_t)autoOffMin * 60000UL, idle = now - lastActivityMs;
    if (idle >= lim) startCooling(now);
    else if (lim - idle <= AUTO_OFF_WARN_MS) {
      autoWarnSec = (uint8_t)((lim - idle) / 1000 + 1);
      if (now - lastWarnBeepMs >= 5000) { lastWarnBeepMs = now; BEEP(BP_DENIED); }
    }
  }

  float reqH = 0, reqF = 0;
  switch (mode) {
    case M_SLEEP:
      reqF = 0;
      break;
    case M_COOL:
      reqF = 100;
      if (s.valid && s.raw <= COOL_DONE_C) {
        if (!coolOkSince) coolOkSince = now;
        else if (now - coolOkSince >= 2000) { mode = M_SLEEP; activity(now); }
      } else coolOkSince = 0;
      break;
    case M_FAULT:
      reqF = 100;
      if (!fault) { mode = M_COOL; coolOkSince = 0; }
      else if (faultAck && s.valid && s.raw <= COOL_DONE_C) g_clearFault = true;
      break;
    case M_HEAT: {
      reqF = mapFanDisplayToActual(fanCmdPct);
      if (s.valid && s.seq != lastSeq) {
        float dt = clampf((lastSampleMs ? (s.ms - lastSampleMs) : 230) / 1000.0f, 0.05f, 1.0f);
        lastSeq = s.seq; lastSampleMs = s.ms;
        float err = setpointC - s.real;

        if (!peakActive && !peakLocked && err > PEAK_ENTER_ERR_C) peakActive = true;
        if (peakActive) {
          peakRunMs += (uint32_t)(dt * 1000);
          if (peakRunMs > PEAK_MAX_RUN_MS) { peakActive = false; peakLocked = true; }
        }
        if (err <= PEAK_EXIT_ERR_C) {
          if (peakActive) {
            pid.integ = clampf(holdEst - Kp * err, 0, NORMAL_MAX_DUTY);
          }
          peakActive = false; peakLocked = false; peakRunMs = 0;
        }

        if (peakActive) {
          float pd = pid.step(setpointC, s.real, dt, false, PEAK_MAX_DUTY);
          float taper = PEAK_MAX_DUTY * clampf(err / PEAK_TAPER_C, 0, 1);
          lastDuty = clampf(max(pd, taper), 0, PEAK_MAX_DUTY);
        } else {
          lastDuty = pid.step(setpointC, s.real, dt, fabsf(err) < 25.0f, NORMAL_MAX_DUTY);
          if (fabsf(err) < 4.0f) holdEst += 0.02f * (lastDuty - holdEst);
        }
        if (err < -2.0f) lastDuty = 0;

        if (reachedArmed && err <= 2.0f) {
          reachedArmed = false; reachedUntil = now + 2500; BEEP(BP_REACHED);
        } else if (!reachedArmed && err > 15.0f) reachedArmed = true;
      }
      reqH = s.valid ? lastDuty : 0;
      break;
    }
  }
  g_reqHeater = reqH; g_reqFan = reqF; g_reqMs = now;
}

static void runtimeTick(uint32_t now) {
  static uint32_t last = 0;
  if (mode == M_HEAT && g_outHeater > 0) { if (last) runAccMs += now - last; last = now; }
  else last = 0;
  if (runAccMs >= 60000) {
    runAccMs -= 60000; runMin++;
    if (runMin % 10 == 0) prefs.putUInt("runm", runMin);
  }
}

// =====================================================================
//  DISPLAY  : native 320x240, strip renderer (2 x 320x30 RAM buffers) + DMA
// =====================================================================
#define SCR_W    320
#define SCR_H    240
#define STRIP_H  30            // SCR_H must be a multiple of STRIP_H
#define LS       2.0f          // eye / decoration "logical 160x120" -> pixels

TFT_eSPI tft = TFT_eSPI();
static GFXcanvas16 *cvs[2] = {nullptr, nullptr};
static GFXcanvas16 *cv = nullptr;       // canvas of the strip being drawn
static uint16_t    *fb = nullptr;       // its pixel buffer (native RGB565)
static int          oy = 0;             // screen y of the first row of the current strip
static bool         dmaOk = false;

static const uint16_t WHITE = 0xFFFF;
static uint16_t eyeC = 0xFFFF, fxC = 0xFFFF;   // current eye / effect colors

static const uint16_t C_PANEL = rgb565(10, 17, 38);
static const uint16_t C_EDGE  = rgb565(28, 48, 98);
static const uint16_t C_GREY  = rgb565(150, 165, 200);

// panel orientation / colour order / inversion -> sent straight to the ILI9341
static void applyPanelCfg() {
  uint8_t flip = 0;
  switch (dispFlip) { case 1: flip = 0x80; break; case 2: flip = 0x40; break; case 3: flip = 0xC0; break; default: break; }
  uint8_t madctl = 0x20 | flip | (dispBgr ? 0x08 : 0x00);   // 0x20 = MV (landscape)
  tft.writecommand(0x36); tft.writedata(madctl);
  tft.writecommand(dispInv ? 0x21 : 0x20);                  // INVON / INVOFF
}

// ---------------------------------------------------------------------
//  Pixel primitives (all write into the current strip, anti-aliased)
// ---------------------------------------------------------------------
static inline uint16_t mix565(uint16_t bg, uint16_t fg, uint8_t a) {
  if (a == 255) return fg;
  if (a == 0) return bg;
  uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07E0F81FUL;
  uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07E0F81FUL;
  uint32_t al = (a + 4) >> 3;                        // 0..32
  uint32_t r = (((f - b) * al) >> 5) + b;
  r &= 0x07E0F81FUL;
  return (uint16_t)(r | (r >> 16));
}
static inline bool rowVis(int y0, int y1) { return y1 >= oy && y0 < oy + STRIP_H; }

static inline void putPx(int x, int y, uint16_t c, uint8_t a) {
  y -= oy;
  if ((unsigned)x >= SCR_W || (unsigned)y >= STRIP_H) return;
  uint16_t *p = fb + y * SCR_W + x;
  *p = (a == 255) ? c : mix565(*p, c, a);
}
static void hSpan(int x0, int x1, int y, uint16_t c, uint8_t a) {   // [x0, x1)
  y -= oy;
  if ((unsigned)y >= STRIP_H) return;
  if (x0 < 0) x0 = 0;
  if (x1 > SCR_W) x1 = SCR_W;
  if (x1 <= x0) return;
  uint16_t *p = fb + y * SCR_W + x0;
  if (a == 255) { for (int i = x0; i < x1; i++) *p++ = c; }
  else { for (int i = x0; i < x1; i++, p++) *p = mix565(*p, c, a); }
}
// horizontal span with fractional (anti-aliased) ends
static void spanAA(float xa, float xb, int y, uint16_t c, uint8_t a = 255) {
  if (xb <= xa || a == 0) return;
  if (y - oy < 0 || y - oy >= STRIP_H) return;
  int ia = (int)floorf(xa), ib = (int)floorf(xb);
  if (ia == ib) { putPx(ia, y, c, (uint8_t)(a * (xb - xa))); return; }
  putPx(ia, y, c, (uint8_t)(a * (1.0f - (xa - ia))));
  hSpan(ia + 1, ib, y, c, a);
  float fr = xb - ib;
  if (fr > 0.004f) putPx(ib, y, c, (uint8_t)(a * fr));
}

static void fillRRect(float x, float y, float w, float h, float r, uint16_t c, uint8_t a = 255) {
  if (w <= 0 || h <= 0) return;
  int ys = max((int)floorf(y), oy), ye = min((int)ceilf(y + h), oy + STRIP_H);
  r = min(r, min(w, h) * 0.5f);
  for (int py = ys; py < ye; py++) {
    float yc = py + 0.5f;
    float vc = clampf(min(py + 1.0f, y + h) - max((float)py, y), 0, 1);
    float dy = 0;
    if (yc < y + r) dy = y + r - yc; else if (yc > y + h - r) dy = yc - (y + h - r);
    float inset = dy > 0 ? r - sqrtf(max(0.0f, r * r - dy * dy)) : 0;
    spanAA(x + inset, x + w - inset, py, c, (uint8_t)(a * vc));
  }
}
static void fillCircleAA(float cx, float cy, float r, uint16_t c, uint8_t a = 255) {
  int ys = max((int)floorf(cy - r - 1), oy), ye = min((int)ceilf(cy + r + 1), oy + STRIP_H);
  for (int py = ys; py < ye; py++) {
    float dy = fabsf(py + 0.5f - cy);
    float vc = clampf(r + 0.5f - dy, 0, 1);
    if (vc <= 0) continue;
    float hw = max(sqrtf(max(0.0f, r * r - dy * dy)), 0.6f);
    spanAA(cx - hw, cx + hw, py, c, (uint8_t)(a * vc));
  }
}
static void ringAA(float cx, float cy, float r, float th, uint16_t c, uint8_t a = 255) {
  float ro = r + th * 0.5f, ri = max(0.0f, r - th * 0.5f);
  int ys = max((int)floorf(cy - ro - 1), oy), ye = min((int)ceilf(cy + ro + 1), oy + STRIP_H);
  for (int py = ys; py < ye; py++) {
    float dy = fabsf(py + 0.5f - cy);
    float vc = clampf(ro + 0.5f - dy, 0, 1);
    if (vc <= 0) continue;
    float ho = max(sqrtf(max(0.0f, ro * ro - dy * dy)), 0.6f);
    uint8_t aa = (uint8_t)(a * vc);
    if (dy < ri) {
      float hi = sqrtf(ri * ri - dy * dy);
      spanAA(cx - ho, cx - hi, py, c, aa);
      spanAA(cx + hi, cx + ho, py, c, aa);
    } else spanAA(cx - ho, cx + ho, py, c, aa);
  }
}
// thick line with round caps
static void lineAA(float x0, float y0, float x1, float y1, float th, uint16_t c, uint8_t a = 255) {
  float r = th * 0.5f;
  int xs = max(0, (int)floorf(min(x0, x1) - r - 1)), xe = min(SCR_W, (int)ceilf(max(x0, x1) + r + 1));
  int ys = max((int)floorf(min(y0, y1) - r - 1), oy), ye = min((int)ceilf(max(y0, y1) + r + 1), oy + STRIP_H);
  float dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy;
  for (int py = ys; py < ye; py++) {
    for (int px = xs; px < xe; px++) {
      float qx = px + 0.5f - x0, qy = py + 0.5f - y0;
      float t = l2 > 0 ? clampf((qx * dx + qy * dy) / l2, 0, 1) : 0;
      float ex = qx - t * dx, ey = qy - t * dy;
      float cov = clampf(r + 0.5f - sqrtf(ex * ex + ey * ey), 0, 1);
      if (cov > 0) putPx(px, py, c, (uint8_t)(a * cov));
    }
  }
}
static void heartAA(float cx, float cy, float s, uint16_t c, uint8_t a = 255) {
  float ext = s * 1.4f;
  int ys = max((int)floorf(cy - ext), oy), ye = min((int)ceilf(cy + ext), oy + STRIP_H);
  int xs = max(0, (int)floorf(cx - ext)), xe = min(SCR_W, (int)ceilf(cx + ext));
  float k = 1.0f / (s * 1.15f);
  for (int py = ys; py < ye; py++) {
    for (int px = xs; px < xe; px++) {
      int hit = 0;
      for (int sy = 0; sy < 2; sy++) for (int sx = 0; sx < 2; sx++) {
        float X = (px + 0.25f + 0.5f * sx - cx) * k;
        float Y = (cy - (py + 0.25f + 0.5f * sy)) * k + 0.1f;
        float q = X * X + Y * Y - 1.0f;
        if (q * q * q - X * X * Y * Y * Y <= 0) hit++;
      }
      if (hit) putPx(px, py, c, (uint8_t)(a * hit / 4));
    }
  }
}
static void sparkleAA(float x, float y, float s, uint16_t c, uint8_t a = 255) {
  if (s < 0.8f) return;
  lineAA(x - s, y, x + s, y, 2.0f, c, a);
  lineAA(x, y - s, x, y + s, 2.0f, c, a);
  lineAA(x - s * 0.45f, y - s * 0.45f, x + s * 0.45f, y + s * 0.45f, 1.4f, c, a);
  lineAA(x - s * 0.45f, y + s * 0.45f, x + s * 0.45f, y - s * 0.45f, 1.4f, c, a);
}
static void smileAA(float cx, float my, float hw, float depth, float th, uint16_t c) {
  const int N = 14;
  float px = cx - hw, py = my;
  for (int i = 1; i <= N; i++) {
    float x = -hw + 2.0f * hw * i / N;
    float y = my + depth * (1.0f - (x * x) / (hw * hw));
    lineAA(px, py, cx + x, y, th, c);
    px = cx + x; py = y;
  }
}
static void zAA(float x, float y, float s, uint16_t c, uint8_t a) {
  float th = max(2.0f, s * 0.2f);
  lineAA(x, y, x + s, y, th, c, a);
  lineAA(x + s, y, x, y + s, th, c, a);
  lineAA(x, y + s, x + s, y + s, th, c, a);
}

static void fillGradient(uint8_t r0, uint8_t g0, uint8_t b0, uint8_t r1, uint8_t g1, uint8_t b1) {
  for (int r = 0; r < STRIP_H; r++) {
    float t = (oy + r) / (float)(SCR_H - 1);
    uint16_t c = rgb565((uint8_t)(r0 + (r1 - r0) * t), (uint8_t)(g0 + (g1 - g0) * t), (uint8_t)(b0 + (b1 - b0) * t));
    uint16_t *p = fb + r * SCR_W;
    for (int x = 0; x < SCR_W; x++) *p++ = c;
  }
}

// ---------------------------------------------------------------------
//  Text helpers (Adafruit GFX fonts on the strip canvas)
// ---------------------------------------------------------------------
static int textW(const char *s, const GFXfont *f) {
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(f); cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w;
}
static void textL(const char *s, int x, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  cv->setFont(f); cv->setTextColor(col); cv->setCursor(x, baseline - oy); cv->print(s);
}
static void textC(const char *s, int cx, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(f); cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  cv->setTextColor(col); cv->setCursor(cx - w / 2 - x1, baseline - oy); cv->print(s);
}
static void textR(const char *s, int xr, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(f); cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  cv->setTextColor(col); cv->setCursor(xr - w - x1, baseline - oy); cv->print(s);
}

// "SET 250" + degree sign + "C"  (the GFX fonts have no degree glyph)
static void tempText(const char *pre, int val, int cx, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  char b[20]; snprintf(b, sizeof b, "%s%d", pre, val);
  int16_t x1, y1, cx1, cy1; uint16_t w, h, cw, ch;
  cv->setFont(f);
  cv->getTextBounds(b, 0, 0, &x1, &y1, &w, &h);
  cv->getTextBounds("C", 0, 0, &cx1, &cy1, &cw, &ch);
  int total = w + 3 + 5 + 2 + cw;
  int x = cx - total / 2;
  textL(b, x - x1, baseline, col, f);
  ringAA(x + w + 3 + 2.5f, baseline + cy1 + 3.0f, 2.0f, 1.4f, col);
  textL("C", x + w + 10 - cx1, baseline, col, f);
}

// big value: 24pt number + unit ("%" or degree-C), vertically centred on cyc
static void bigValue(int cx, int cyc, const char *num, bool temp, uint16_t col) {
  if (!rowVis(cyc - 30, cyc + 30)) return;
  int16_t x1, y1, ux1, uy1; uint16_t w, h, uw, uh;
  cv->setFont(&FreeSansBold24pt7b); cv->getTextBounds(num, 0, 0, &x1, &y1, &w, &h);
  const char *u = temp ? "C" : "%";
  cv->setFont(&FreeSansBold12pt7b); cv->getTextBounds(u, 0, 0, &ux1, &uy1, &uw, &uh);
  int deg = temp ? 9 : 0;
  int total = w + 5 + deg + uw;
  int x = cx - total / 2;
  int base = cyc - y1 - h / 2;
  int top = base + y1;
  textL(num, x - x1, base, col, &FreeSansBold24pt7b);
  int ux = x + w + 5;
  if (temp) { ringAA(ux + 3.5f, top + 5.5f, 3.2f, 2.3f, col); ux += 9; }
  int ubase = temp ? top - uy1 : base;
  textL(u, ux - ux1, ubase, col, &FreeSansBold12pt7b);
}

static uint16_t chColor(int i) {
  switch (i) {
    case 0:  return rgb565(80, 200, 255);
    case 1:  return rgb565(110, 230, 120);
    case 2:  return rgb565(255, 200, 60);
    default: return rgb565(255, 110, 90);
  }
}

// ---------------------------------------------------------------------
//  Logos / widgets
// ---------------------------------------------------------------------
static void drawBar(float x, float y, float w, float h, float frac, uint16_t fill, uint16_t track) {
  if (!rowVis((int)y - 1, (int)(y + h) + 1)) return;
  fillRRect(x, y, w, h, h * 0.5f, track);
  float f = w * clampf(frac, 0, 1);
  if (f > 1.0f) {
    float fw = max(f, h);
    fillRRect(x, y, fw, h, h * 0.5f, fill);
    fillRRect(x + h * 0.35f, y + h * 0.14f, max(0.0f, fw - h * 0.7f), h * 0.3f, h * 0.15f, WHITE, 70);
  }
}

// smooth swirling 3-blade fan, built from tapered circles
static void drawFanLogo(float cx, float cy, float r, float ang, uint16_t col, uint16_t hub) {
  if (!rowVis((int)(cy - r - 2), (int)(cy + r + 2))) return;
  for (int i = 0; i < 3; i++) {
    float base = ang + i * 2.0944f;
    for (int k = 0; k <= 9; k++) {
      float t = k / 9.0f;
      float a = base + t * 0.95f;
      float rad = r * (0.20f + 0.76f * t);
      float sz = r * (0.09f + 0.23f * sinf(3.14159f * (0.12f + 0.74f * t)));
      fillCircleAA(cx + rad * cosf(a), cy + rad * sinf(a), sz, col);
    }
  }
  fillCircleAA(cx, cy, r * 0.24f, col);
  fillCircleAA(cx, cy, r * 0.10f, hub);
}

static void drawThermo(float cx, float top, float frac, uint16_t merc) {
  if (!rowVis((int)top - 2, (int)top + 62)) return;
  uint16_t line = rgb565(225, 232, 255);
  fillRRect(cx - 7, top, 14, 42, 7, line);
  fillRRect(cx - 4.5f, top + 2.5f, 9, 37, 4.5f, C_PANEL);
  float mh = 5 + 30 * clampf(frac, 0, 1);
  fillRRect(cx - 2.8f, top + 43 - mh, 5.6f, mh + 4, 2.8f, merc);
  fillCircleAA(cx, top + 47, 10.5f, line);
  fillCircleAA(cx, top + 47, 8.0f, merc);
  fillCircleAA(cx - 2.5f, top + 44.5f, 2.2f, WHITE, 90);
  for (int i = 0; i < 4; i++)
    lineAA(cx + 12, top + 6 + i * 8, cx + 12 + ((i & 1) ? 4 : 8), top + 6 + i * 8, 1.8f, rgb565(120, 135, 175));
}

static void drawWaves(int x, int y, uint16_t col, bool anim, uint32_t now) {
  if (!rowVis(y - 4, y + 34)) return;
  float ph = anim ? now * 0.008f : 0.0f;
  for (int i = 0; i < 3; i++) {
    float px = 0, py = 0;
    for (int yy = 0; yy <= 28; yy += 4) {
      float xx = x + 5 + i * 9 + 3.0f * sinf(yy * 0.42f + ph + i * 0.8f);
      if (yy) lineAA(px, py, xx, y + yy, 2.6f, col);
      px = xx; py = y + yy;
    }
  }
}

static float fanAng = 0;
static float fanBarV = 0, fanBarVel = 0, tempBarV = 0, tempBarVel = 0;
static float uiSmooth(float cur, float tgt, float &vel, float st, float dt) {
  float om = 2.0f / st, x = om * dt;
  float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
  float ch = cur - tgt, tmp = (vel + om * ch) * dt;
  vel = (vel - om * tmp) * ex;
  return tgt + (ch + tmp) * ex;
}

// ---------------------------------------------------------------------
//  NORMAL UI
// ---------------------------------------------------------------------
static void renderMain(const SensorSnap &s, uint32_t now) {
  char b[24];
  fillGradient(4, 8, 20, 1, 3, 8);

  fillRRect(6, 6, 150, 172, 14, C_EDGE);   fillRRect(7.5f, 7.5f, 147, 169, 12.5f, C_PANEL);
  fillRRect(164, 6, 150, 172, 14, C_EDGE); fillRRect(165.5f, 7.5f, 147, 169, 12.5f, C_PANEL);

  // ---- left card : fan ----
  bool adjusting = now < adjustUntil;
  fillRRect(59, 16, 44, 44, 12, rgb565(35, 120, 255));
  fillRRect(61, 17.5f, 40, 16, 9, WHITE, 30);
  drawFanLogo(81, 38, 17, fanAng, WHITE, rgb565(35, 120, 255));
  snprintf(b, sizeof b, "%d", fanCmdPct);
  bigValue(81, 112, b, false, WHITE);
  textC("FAN SPEED", 81, 148, C_GREY, &FreeSans9pt7b);
  drawBar(18, 156, 126, 12, fanBarV, rgb565(50, 150, 255), rgb565(20, 45, 120));

  // ---- right card : temperature ----
  int live = s.valid ? (int)lroundf(s.real) : 0;
  float tf = s.valid ? clampf((s.real - 20.0f) / (float)(SET_MAX_C - 20), 0, 1) : 0;
  uint16_t merc = mix565(rgb565(70, 170, 255), rgb565(255, 60, 70), (uint8_t)(tf * 255));
  drawThermo(239, 16, tf, merc);
  snprintf(b, sizeof b, "CH%d", curCh + 1);
  fillRRect(266, 14, 42, 22, 8, chColor(curCh));
  textC(b, 287, 31, 0x0000, &FreeSansBold9pt7b);
  if (adjusting || !s.valid) snprintf(b, sizeof b, "%d", setpointC);
  else snprintf(b, sizeof b, "%d", live);
  bigValue(239, 112, b, true, s.valid ? WHITE : rgb565(255, 70, 70));
  if (s.valid) {
    if (adjusting) tempText("NOW ", live, 239, 148, C_GREY, &FreeSans9pt7b);
    else tempText("SET ", setpointC, 239, 148, C_GREY, &FreeSans9pt7b);
  }
  drawBar(176, 156, 126, 12, tempBarV, merc, rgb565(40, 30, 90));

  // ---- bottom: status ----
  const char *txt = ""; uint16_t col = rgb565(40, 230, 70); bool anim = false;
  static char stBuf[20];
  if (mode == M_FAULT) { txt = faultName(g_fault); col = rgb565(255, 70, 70); anim = true; }
  else if (autoWarnSec) {
    snprintf(stBuf, sizeof stBuf, "Auto-off in %ds", autoWarnSec); txt = stBuf;
    col = ((now / 500) & 1) ? rgb565(255, 200, 60) : WHITE;
  }
  else if (now < chToastUntil) { snprintf(stBuf, sizeof stBuf, "Channel %d", curCh + 1); txt = stBuf; col = chColor(curCh); }
  else if (mode == M_COOL) { txt = "Cooling"; col = rgb565(90, 180, 255); }
  else if (mode == M_SLEEP) { txt = "Standby"; col = rgb565(170, 150, 255); }
  else if (!s.valid) { txt = "Sensor Error"; col = rgb565(255, 70, 70); }
  else if (now < wakeUntil) { txt = "Starting..."; col = WHITE; anim = true; }
  else if (now < reachedUntil || fabsf(setpointC - s.real) <= 5.0f) { txt = "Hot Air Ready"; col = rgb565(40, 230, 70); anim = true; }
  else if (peakActive) { txt = "Peak Power"; col = rgb565(255, 130, 30); anim = true; }
  else { txt = "Heating..."; col = rgb565(255, 160, 40); anim = true; }

  fillRRect(6, 186, 308, 48, 14, col, 80);
  fillRRect(7.5f, 187.5f, 305, 45, 12.5f, C_PANEL);
  int tw = textW(txt, &FreeSansBold12pt7b);
  bool icon = tw < 220;
  int total = tw + (icon ? 36 : 0), x0 = 160 - total / 2;
  if (icon) drawWaves(x0, 196, col, anim, now);
  textL(txt, x0 + (icon ? 36 : 0), 218, col, &FreeSansBold12pt7b);
}

// ---------------------------------------------------------------------
//  SETTINGS MENU
// ---------------------------------------------------------------------
static bool calUi = false;
static int  calSel = 0;     // 0 Offset,1 Fan min,2 Airflow,3 Auto-off,4 Buzzer,5 Eye color,6 FX color
#define CAL_ITEMS 7

static void renderSettings(const SensorSnap &s) {
  fillGradient(6, 8, 18, 2, 3, 8);
  textC("SETTINGS", 160, 24, rgb565(255, 210, 60), &FreeSansBold12pt7b);
  lineAA(12, 32, 308, 32, 1.4f, 0x39E7);

  static const char *lab[CAL_ITEMS] = {"Offset", "Fan min", "Airflow cal", "Auto-off", "Buzzer", "Eye color", "FX color"};
  char val[CAL_ITEMS][16];
  snprintf(val[0], 16, "%+d C", (int)g_offset);
  snprintf(val[1], 16, "%d %%", (int)g_fanMinPct);
  snprintf(val[2], 16, "%s", g_calOn ? "ON" : "OFF");
  if (autoOffMin) snprintf(val[3], 16, "%d min", autoOffMin); else snprintf(val[3], 16, "OFF");
  snprintf(val[4], 16, "%s", buzzMute ? "MUTE" : "ON");
  snprintf(val[5], 16, "%s", PAL_NAME[eyeColIdx]);
  snprintf(val[6], 16, "%s", PAL_NAME[fxColIdx]);

  for (int i = 0; i < CAL_ITEMS; i++) {
    int y = 38 + i * 22;
    if (!rowVis(y - 2, y + 22)) continue;
    bool sel = (i == calSel);
    if (sel) fillRRect(8, y, 304, 20, 7, rgb565(40, 56, 110));
    textL(lab[i], 18, y + 15, sel ? WHITE : rgb565(170, 175, 200), &FreeSansBold9pt7b);
    if (i >= 5) {
      fillRRect(266, y + 4, 30, 12, 5, PAL[i == 5 ? eyeColIdx : fxColIdx]);
      textR(val[i], 258, y + 15, sel ? rgb565(255, 210, 60) : rgb565(200, 205, 225), &FreeSansBold9pt7b);
    } else textR(val[i], 300, y + 15, sel ? rgb565(255, 210, 60) : rgb565(200, 205, 225), &FreeSansBold9pt7b);
  }
  textC("FAN btn: next     TEMP btn: save", 160, 210, rgb565(120, 125, 150), &FreeSans9pt7b);
  char r[40];
  snprintf(r, sizeof r, "Raw %.1fC     Use %lu.%luh", isnan(s.raw) ? 0.0f : s.raw,
           (unsigned long)(runMin / 60), (unsigned long)((runMin % 60) / 6));
  textC(r, 160, 230, rgb565(120, 200, 255), &FreeSans9pt7b);
}

// ---------------------------------------------------------------------
//  SLEEP SCREEN: black background + robot eyes (only used in SLEEP)
// ---------------------------------------------------------------------
enum Mood : uint8_t {
  MOOD_SLEEP, MOOD_SLEEPY, MOOD_DEEP, MOOD_DREAM, MOOD_YAWN,
  MOOD_OPEN, MOOD_CURIOUS, MOOD_SURPRISE, MOOD_HAPPY, MOOD_CUTE,
  MOOD_LOOK, MOOD_THINK, MOOD_RELAX, MOOD_SNIFF,
  MOOD_COUNT };

// asym: -1..1, height difference between the left and right eye.  All values in logical units (x2 = px)
struct EyeP { float w, h, r, lidFlat, lidSlope, lidBot, happy, asym; };
static_assert(sizeof(EyeP) == 8 * sizeof(float), "EyeP must be 8 floats");

// order must match enum Mood
static const EyeP MD[MOOD_COUNT] = {
  /* SLEEP    */ {40,  5, 2.5f, 0,    0,     0, 0,    0},
  /* SLEEPY   */ {40, 30, 11,   0.45f,0,     0, 0,    0},
  /* DEEP     */ {40,  3, 1.5f, 0,    0,     0, 0,    0},
  /* DREAM    */ {40,  6, 3,    0,    0,     0, 0,    0},
  /* YAWN     */ {40,  5, 2.5f, 0,    0,     0, 0,    0},
  /* OPEN     */ {40, 46, 14,   0,    0,     0, 0,    0},
  /* CURIOUS  */ {40, 50, 15,   0,    0,     0, 0,    0.8f},
  /* SURPRISE */ {34, 62, 17,   0,    0,     0, 0,    0},
  /* HAPPY    */ {40, 38, 14,   0,    0,     0, 0.85f,0},
  /* CUTE     */ {40, 42, 15,   0,    0,     0, 0.90f,0},
  /* LOOK     */ {40, 48, 14,   0,    0,     0, 0,    0},
  /* THINK    */ {40, 36, 13,   0.20f,0.20f, 0, 0,   -0.6f},
  /* RELAX    */ {40, 30, 14,   0.10f,0,     0, 0.55f,0},
  /* SNIFF    */ {40, 44, 14,   0,    0,     0, 0,    0}
};

struct Eyes {
  EyeP cur{40, 5, 2.5f, 0, 0, 0, 0, 0};
  float vel[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  float lookX = 0, lookY = 0, tLookX = 0, tLookY = 0, vLX = 0, vLY = 0, blink = 0, bob = 0;
  uint32_t nextBlink = 1500, blinkStart = 0, nextLook = 800;
  bool blinking = false, slowBlink = false;
  Mood mood = MOOD_SLEEP;
  float gLook = 0, gCy = 56, gHm = 1;     // geometry computed once per frame
} eyes;

// critically damped spring: smooth, no overshoot, stable for any dt
static inline float smoothDamp(float cur, float tgt, float &vel, float st, float dt) {
  float om = 2.0f / st, x = om * dt;
  float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
  float ch = cur - tgt, tmp = (vel + om * ch) * dt;
  vel = (vel - om * tmp) * ex;
  return tgt + (ch + tmp) * ex;
}

static void eyesUpdate(float dt, uint32_t now, Mood m) {
  eyes.mood = m;

  float st = 0.09f;                                   // shape smoothing time (s)
  if (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_DREAM || m == MOOD_YAWN) st = 0.26f;
  else if (m == MOOD_SLEEPY) st = 0.22f;
  else if (m == MOOD_SURPRISE) st = 0.045f;
  else if (m == MOOD_CUTE || m == MOOD_HAPPY) st = 0.11f;
  const float *t = (const float *)&MD[m];
  float *c = (float *)&eyes.cur;
  for (int i = 0; i < 8; i++) c[i] = smoothDamp(c[i], t[i], eyes.vel[i], st, dt);

  // ---- looking around ----
  bool still = (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_YAWN);
  float klTau = 0.07f;
  if (still) { eyes.tLookX = 0; eyes.tLookY = 0; }
  else if (m == MOOD_DREAM) {
    klTau = 0.06f;
    if (now >= eyes.nextLook) {
      eyes.tLookX = random(-70, 71) / 100.0f; eyes.tLookY = random(-40, 41) / 100.0f;
      eyes.nextLook = now + 220 + random(0, 900);
    }
  }
  else if (m == MOOD_SLEEPY) { klTau = 0.2f; eyes.tLookX = 0; eyes.tLookY = 0.6f; }
  else if (m == MOOD_LOOK)   { eyes.tLookX = ((now / 1100) & 1) ? 1.0f : -1.0f; eyes.tLookY = 0; }
  else if (m == MOOD_THINK)  { eyes.tLookX = ((now / 2400) & 1) ? -0.8f : 0.8f; eyes.tLookY = -0.8f; }
  else if (m == MOOD_SNIFF)  { eyes.tLookX = 0.25f * sinf(now * 0.012f); eyes.tLookY = 0.3f; }
  else if (now >= eyes.nextLook) {
    eyes.tLookX = random(-100, 101) / 100.0f; eyes.tLookY = random(-70, 71) / 100.0f;
    eyes.nextLook = now + 1700 + random(0, 1700);
  }
  eyes.lookX = smoothDamp(eyes.lookX, eyes.tLookX, eyes.vLX, klTau, dt);
  eyes.lookY = smoothDamp(eyes.lookY, eyes.tLookY, eyes.vLY, klTau, dt);

  // ---- blinking: timeline with ease-in close / smoothstep open ----
  bool noBlink = still || (m == MOOD_DREAM);
  if (noBlink) { eyes.blink = 0; eyes.blinking = false; }
  else {
    bool slow = (m == MOOD_SLEEPY);
    if (!eyes.blinking && now >= eyes.nextBlink) {
      eyes.blinking = true; eyes.blinkStart = now; eyes.slowBlink = slow;
      eyes.nextBlink = now + (slow ? 1400 + random(0, 1800) : (random(0, 4) == 0 ? 420 : 2200 + random(0, 3500)));
    }
    if (eyes.blinking) {
      float cd = eyes.slowBlink ? 170.0f : 80.0f, od = eyes.slowBlink ? 280.0f : 150.0f;
      float tt = (float)(now - eyes.blinkStart);
      if (tt < cd) { float x = tt / cd; eyes.blink = x * x; }
      else if (tt < cd + od) { float x = 1.0f - (tt - cd) / od; eyes.blink = x * x * (3.0f - 2.0f * x); }
      else { eyes.blink = 0; eyes.blinking = false; }
    } else eyes.blink = 0;
  }

  // ---- breathing / bobbing ----
  float sp = 0.004f, amp = 1.0f;
  switch (m) {
    case MOOD_SLEEP:  sp = 0.0016f; amp = 1.6f; break;
    case MOOD_DEEP:   sp = 0.0012f; amp = 2.0f; break;
    case MOOD_SLEEPY: sp = 0.0022f; amp = 2.4f; break;
    case MOOD_DREAM:  sp = 0.0018f; amp = 1.4f; break;
    case MOOD_YAWN:   sp = 0.0015f; amp = 1.5f; break;
    case MOOD_CUTE:   sp = 0.008f;  amp = 1.6f; break;
    case MOOD_HAPPY:  sp = 0.006f;  amp = 1.3f; break;
    default: break;
  }
  eyes.bob = sinf(now * sp * 6.2832f) * amp;

  // ---- geometry used by the strip renderer (logical units) ----
  float micro = still ? 0.0f : 0.45f * sinf(now * 0.0013f) + 0.25f * sinf(now * 0.0029f + 1.0f);
  eyes.gLook = eyes.lookX * 8.0f + micro;
  float hm = 1.0f + eyes.cur.asym * 0.25f;
  float half = eyes.cur.h * max(hm, 2.0f - hm) * 0.5f;
  float cy = 56.0f + eyes.lookY * 6.0f + eyes.bob;
  eyes.gCy = clampf(cy, 4.0f + half, 86.0f - half);     // keep tall eyes clear of the mouth
  eyes.gHm = hm;
}

// one eye, anti-aliased on every edge.  cx/cy in pixels, u: +1 left eye, -1 right eye, hm: height multiplier
static void drawEyeP(float cx, float cy, float u, float hm) {
  const EyeP &p = eyes.cur;
  float w = p.w * LS * (1.0f + eyes.blink * 0.06f);          // slight squash while blinking
  float effH = max(5.0f, p.h * LS * hm * (1.0f - eyes.blink * 0.93f));
  float r = min(p.r * LS, min(effH * 0.5f, w * 0.5f));
  float top = cy - effH * 0.5f, bottom = top + effH, left = cx - w * 0.5f;
  if (!rowVis((int)top - 2, (int)bottom + 2)) return;

  float B = effH * p.lidSlope * u / (w * 0.5f);
  float A = top + effH * p.lidFlat - B * cx;
  float R = w * 0.62f;
  float ccy = bottom + R - p.happy * effH * 0.62f;
  bool lid = p.lidFlat > 0.001f || fabsf(p.lidSlope) > 0.001f;

  int ys = max((int)floorf(top), oy), ye = min((int)ceilf(bottom), oy + STRIP_H);
  for (int y = ys; y < ye; y++) {
    float vc = clampf(min(y + 1.0f, bottom) - max((float)y, top), 0, 1);
    float yc = clampf(y + 0.5f, top + 0.5f, bottom - 0.5f);
    float dT = yc - top, dB = bottom - yc, inset = 0;
    if (dT < r)      { float q = r - dT; inset = r - sqrtf(max(0.0f, r * r - q * q)); }
    else if (dB < r) { float q = r - dB; inset = r - sqrtf(max(0.0f, r * r - q * q)); }
    float x0 = left + inset, x1 = left + w - inset;

    if (lid) {
      if (fabsf(B) < 1e-4f) { vc *= clampf(y + 1.0f - A, 0, 1); if (vc <= 0) continue; }
      else {
        float xb = (yc - A) / B;
        if (B > 0) x1 = min(x1, xb); else x0 = max(x0, xb);
      }
    }
    if (p.lidBot > 0.001f && yc > bottom - effH * p.lidBot) continue;

    uint8_t a = (uint8_t)(255.0f * vc);
    if (p.happy > 0.01f) {
      float dy = yc - ccy;
      if (fabsf(dy) < R) {
        float hw = sqrtf(R * R - dy * dy);
        spanAA(x0, min(x1, cx - hw), y, eyeC, a);
        spanAA(max(x0, cx + hw), x1, y, eyeC, a);
        continue;
      }
    }
    spanAA(x0, x1, y, eyeC, a);
  }
  // glints on open eyes
  if (p.lidFlat < 0.05f && p.happy < 0.2f && effH > 44 && eyes.blink < 0.3f) {
    float gr = effH > 80 ? 6.0f : 4.0f;
    uint16_t gc = (eyeC == WHITE) ? rgb565(170, 205, 255) : WHITE;
    fillCircleAA(cx + w * 0.16f, top + effH * 0.30f, gr, gc);
    fillCircleAA(cx - w * 0.14f, bottom - effH * 0.22f, gr * 0.45f, gc, 170);
  }
}

// ---- mouths / decorations (logical 160x120 coordinates x LS) ----
static void drawMouth(Mood m, uint32_t now) {
  const float cx = 80 * LS, my = 96 * LS;
  switch (m) {
    case MOOD_HAPPY:    smileAA(cx, my - 4, 18, 10, 3.2f, fxC); break;
    case MOOD_RELAX:    smileAA(cx, my - 4, 16, 5, 3.0f, fxC); break;
    case MOOD_SURPRISE: ringAA(cx, my + 2, 6.5f, 3.0f, fxC); break;
    case MOOD_CUTE: {                                       // cat-style "w" mouth
      lineAA(cx - 13, my - 2, cx - 6.5f, my + 4, 2.8f, fxC); lineAA(cx - 6.5f, my + 4, cx, my - 2, 2.8f, fxC);
      lineAA(cx, my - 2, cx + 6.5f, my + 4, 2.8f, fxC);     lineAA(cx + 6.5f, my + 4, cx + 13, my - 2, 2.8f, fxC);
      break;
    }
    case MOOD_YAWN: {
      float ph = 0.5f + 0.5f * sinf(now * 0.004f);
      float rr = 4.0f + 12.0f * ph;
      fillCircleAA(cx, my + 4, rr, fxC);
      if (rr > 6.5f) fillCircleAA(cx, my + 4, rr - 3.5f, 0x0000);
      break;
    }
    case MOOD_SNIFF: {                                      // little nose twitching
      float tw = 3.0f * sinf(now * 0.03f);
      fillRRect(cx - 8 + tw, my - 6, 16, 12, 6, fxC);
      break;
    }
    default: break;
  }
}

static void zzzFx(uint32_t now, int n, float period) {
  for (int k = 0; k < n; k++) {
    float ph = fmodf(now / 1000.0f + k * (period / 3.0f), period) / period;
    float x = 224 + k * 20 + 6.0f * sinf(ph * 9);
    float y = 180 - ph * 140;
    float sz = 9.0f + 11.0f * ph;
    float fade = clampf(min(ph * 8.0f, (1.0f - ph) * 2.5f), 0, 1);
    zAA(x, y, sz, fxC, (uint8_t)(255 * fade));
  }
}

static void drawDecor(Mood m, uint32_t now) {
  switch (m) {
    case MOOD_SLEEP:  zzzFx(now, 3, 2.25f); break;
    case MOOD_DEEP:   zzzFx(now, 3, 3.2f);  break;
    case MOOD_SLEEPY: zzzFx(now, 1, 3.0f);  break;
    case MOOD_DREAM: {
      uint16_t c = rgb565(210, 215, 255);
      fillCircleAA(224, 168, 2.5f, c); fillCircleAA(236, 148, 4.5f, c); fillCircleAA(250, 124, 6.5f, c);
      ringAA(272, 72, 28, 2.6f, c);
      int kind = (now / 1600) % 3;                           // dream content: heart -> star -> fan
      float ph = (now % 1600) / 1600.0f;
      float fade = clampf(min(ph * 6.0f, (1.0f - ph) * 6.0f), 0, 1);
      if (kind == 0) heartAA(272, 70, 10, rgb565(255, 120, 160), (uint8_t)(255 * fade));
      else if (kind == 1) sparkleAA(272, 72, 12, rgb565(255, 230, 90), (uint8_t)(255 * fade));
      else if (fade > 0.5f) drawFanLogo(272, 72, 15, now * 0.012f, rgb565(120, 200, 255), 0x0000);
      break;
    }
    case MOOD_HAPPY: {
      static const int16_t sx[4] = {32, 288, 60, 260}, sy[4] = {40, 44, 92, 88};
      for (int i = 0; i < 4; i++) {
        float tw = 0.5f + 0.5f * sinf(now * 0.011f + i * 1.7f);      // twinkle
        sparkleAA(sx[i], sy[i], 3.0f + 7.0f * tw, rgb565(255, 230, 90), (uint8_t)(120 + 135 * tw));
      }
      break;
    }
    case MOOD_SURPRISE:
      fillRRect(268, 16, 10, 22, 5, fxC); fillCircleAA(273, 50, 5.2f, fxC);
      lineAA(32, 20, 48, 32, 2.8f, fxC); lineAA(20, 44, 40, 48, 2.8f, fxC); lineAA(24, 70, 42, 64, 2.8f, fxC);
      break;
    case MOOD_THINK:
      for (int i = 0; i < 3; i++) fillCircleAA(224 + i * 18, 24, ((now / 250) % 3 == (uint32_t)i) ? 6.0f : 4.0f, fxC);
      break;
    case MOOD_CURIOUS: {
      int base = 44 + (int)(2.0f * sinf(now * 0.02f));
      textC("?", 272, base, fxC, &FreeSansBold24pt7b);
      break;
    }
    case MOOD_RELAX:
      if ((now / 700) & 1) sparkleAA(268, 28, 7, fxC);
      break;
    case MOOD_CUTE: {
      uint16_t pink = rgb565(255, 90, 140);
      fillRRect(44, 164, 30, 14, 7, pink, 220);
      fillRRect(246, 164, 30, 14, 7, pink, 220);
      static const int16_t hx[3] = {272, 48, 256};
      for (int i = 0; i < 3; i++) {
        float ph = fmodf(now / 1000.0f + i * 0.6f, 1.8f) / 1.8f;
        float fade = clampf(min(ph * 6.0f, (1.0f - ph) * 3.0f), 0, 1);
        heartAA(hx[i], 220 - ph * 160, 5.0f + (i == 0 ? 2.0f : 0.0f), rgb565(255, 235, 245), (uint8_t)(255 * fade));
      }
      break;
    }
    default: break;
  }
}

// ---- scene director: random Sleep animation sequences ----
struct Phase { uint8_t m; uint16_t ms; };
struct Scene { const Phase *p; uint8_t n; };
#define SCN(a) {a, (uint8_t)(sizeof(a) / sizeof(a[0]))}

static const Phase SL0[]  = {{MOOD_SLEEPY,1400},{MOOD_SLEEP,1000},{MOOD_DEEP,6500}};                // slowly falling asleep
static const Phase SL1[]  = {{MOOD_SLEEP,2500},{MOOD_SLEEPY,600},{MOOD_SLEEP,2200}};                // light sleep
static const Phase SL2[]  = {{MOOD_SLEEP,900},{MOOD_DREAM,7000},{MOOD_SLEEP,1200}};                 // dreaming
static const Phase SL3[]  = {{MOOD_SLEEPY,500},{MOOD_CURIOUS,1700},{MOOD_SLEEPY,800},{MOOD_SLEEP,1200}}; // sudden peek
static const Phase SL4[]  = {{MOOD_SLEEPY,600},{MOOD_OPEN,800},{MOOD_LOOK,1800},{MOOD_SLEEPY,1000},{MOOD_SLEEP,1500}}; // wakes, looks around
static const Phase SL5[]  = {{MOOD_SLEEPY,700},{MOOD_SNIFF,2400},{MOOD_SLEEPY,800},{MOOD_SLEEP,1500}};  // sniffs the air
static const Phase SL6[]  = {{MOOD_SLEEP,1500},{MOOD_CUTE,1400},{MOOD_SLEEPY,800},{MOOD_SLEEP,2000}};   // cute reaction
static const Phase SL7[]  = {{MOOD_SLEEPY,900},{MOOD_YAWN,2200},{MOOD_SLEEP,1200},{MOOD_DEEP,3500}};   // yawn
static const Phase SL8[]  = {{MOOD_DEEP,9000}};                                                         // deep sleep
static const Phase SL9[]  = {{MOOD_DEEP,2500},{MOOD_SURPRISE,700},{MOOD_SLEEPY,900},{MOOD_SLEEP,1500}}; // startled
static const Phase SL10[] = {{MOOD_SLEEP,1200},{MOOD_HAPPY,1500},{MOOD_RELAX,1000},{MOOD_SLEEPY,700},{MOOD_SLEEP,1500}}; // giggles
static const Phase SL11[] = {{MOOD_SLEEPY,600},{MOOD_THINK,2200},{MOOD_SLEEPY,800},{MOOD_SLEEP,1500}}; // thinking
static const Scene SLEEP_SC[] = {SCN(SL0),SCN(SL1),SCN(SL2),SCN(SL3),SCN(SL4),SCN(SL5),SCN(SL6),SCN(SL7),SCN(SL8),SCN(SL9),SCN(SL10),SCN(SL11)};
static const uint8_t SLEEP_N = sizeof(SLEEP_SC) / sizeof(SLEEP_SC[0]);

struct Director { int8_t scene, last, forced; uint8_t ph; uint32_t phEnd, gapEnd; bool active, inGap; };
static Director dirSleep = {-1, -1, 0, 0, 0, 0, false, false};
static void dirReset(Director &d, int8_t forced) {
  d.scene = -1; d.forced = forced; d.ph = 0; d.phEnd = 0; d.gapEnd = 0; d.active = false; d.inGap = false;
}
static Mood runDirector(Director &d, const Scene *sc, uint8_t n, uint32_t now, Mood rest,
                        uint16_t gMin, uint16_t gMax) {
  if (!d.active) {
    if (d.inGap && (int32_t)(d.gapEnd - now) > 0) return rest;
    d.inGap = false;
    int8_t pick;
    if (d.forced >= 0) { pick = d.forced; d.forced = -1; }
    else { do { pick = (int8_t)random(0, n); } while (pick == d.last && n > 1); }
    d.scene = pick; d.last = pick; d.ph = 0; d.active = true;
    d.phEnd = now + (uint32_t)sc[pick].p[0].ms * random(80, 126) / 100;
  }
  if (now >= d.phEnd) {
    d.ph++;
    if (d.ph >= sc[d.scene].n) { d.active = false; d.inGap = true; d.gapEnd = now + random(gMin, gMax); return rest; }
    d.phEnd = now + (uint32_t)sc[d.scene].p[d.ph].ms * random(80, 126) / 100;
  }
  return (Mood)sc[d.scene].p[d.ph].m;
}

// once per frame: pick the mood and advance the eye state
static void sleepPrepare(uint32_t now, float dt) {
  uint32_t idle = now - lastActivityMs;
  static Mode prevMode = M_COOL;
  if (mode != prevMode) { prevMode = mode; dirReset(dirSleep, 0); }

  Mood mood;
  if (idle < 3000)       mood = MOOD_RELAX;        // just touched: awake and calm
  else if (idle < 10000) mood = MOOD_SLEEPY;       // drowsy
  else mood = runDirector(dirSleep, SLEEP_SC, SLEEP_N, now, MOOD_SLEEP, 600, 2000);
  if (idle < 10000) dirReset(dirSleep, 0);

  eyeC = PAL[eyeColIdx]; fxC = PAL[fxColIdx];
  eyesUpdate(dt, now, mood);
}

static void renderSleep(uint32_t now) {
  memset(fb, 0, SCR_W * STRIP_H * sizeof(uint16_t));       // pure black background
  float cy = eyes.gCy * LS, hm = eyes.gHm;
  drawEyeP((80 - 30) * LS + eyes.gLook * LS, cy, +1.0f, hm);
  drawEyeP((80 + 30) * LS + eyes.gLook * LS, cy, -1.0f, 2.0f - hm);
  drawMouth(eyes.mood, now);
  drawDecor(eyes.mood, now);
}

// ---------------------------------------------------------------------
//  Frame: render 8 strips, DMA each one while the next is being drawn
// ---------------------------------------------------------------------
static uint32_t lastFrameMs = 0;
enum { SC_MAIN = 0, SC_SLEEP, SC_SET };

static void uiFrame(uint32_t now) {
  float dt = clampf((now - lastFrameMs) / 1000.0f, 0.001f, 0.1f);
  lastFrameMs = now;
  SensorSnap s = getSensor();

  // smoothed display temperature (less jumping); control uses the unsmoothed value
  static float dispT = NAN; static uint32_t dispSeq = 0;
  if (s.valid) {
    if (s.seq != dispSeq) { dispSeq = s.seq; dispT = isnan(dispT) ? s.real : dispT * 0.7f + s.real * 0.3f; }
  } else dispT = NAN;
  SensorSnap sd = s; if (s.valid) sd.real = dispT;

  // which screen
  int scn;
  if (calUi) scn = SC_SET;
  else {
    bool eyesMode = (mode == M_SLEEP);
#if EYES_DURING_COOL
    eyesMode = eyesMode || (mode == M_COOL);
#endif
    // while the user turns an encoder / changes channel the normal UI is shown, even in sleep
    if (now < adjustUntil || now < chToastUntil) eyesMode = false;
    scn = eyesMode ? SC_SLEEP : SC_MAIN;
  }
  static int lastScn = -1; static uint32_t sceneMs = 0;
  if (scn != lastScn) { lastScn = scn; sceneMs = now; }
  uint32_t el = now - sceneMs;
  uint8_t fadeA = el >= 220 ? 255 : (uint8_t)(el * 255 / 220);

  // per-frame animation state
  if (scn == SC_SLEEP) sleepPrepare(now, dt);
  fanAng += (g_outFan > 1 ? 3.0f + 0.15f * g_outFan : 0.0f) * dt;
  if (fanAng > 6.2832f) fanAng -= 6.2832f;
  fanBarV  = uiSmooth(fanBarV,  fanCmdPct / 100.0f, fanBarVel, 0.10f, dt);
  float tgtBar = (sd.valid && setpointC > 0) ? clampf(sd.real / (float)setpointC, 0, 1) : 0;
  tempBarV = uiSmooth(tempBarV, tgtBar, tempBarVel, 0.12f, dt);

  tft.startWrite();
  for (int y0 = 0, i = 0; y0 < SCR_H; y0 += STRIP_H, i++) {
    cv = cvs[i & 1]; fb = cv->getBuffer(); oy = y0;
    switch (scn) {
      case SC_SET:   renderSettings(s); break;
      case SC_SLEEP: renderSleep(now);  break;
      default:       renderMain(sd, now); break;
    }
    if (fadeA < 255) { uint16_t *p = fb; for (int k = 0; k < SCR_W * STRIP_H; k++, p++) *p = mix565(0, *p, fadeA); }
    if (dmaOk) { tft.dmaWait(); tft.pushImageDMA(0, y0, SCR_W, STRIP_H, fb); }
    else tft.pushImage(0, y0, SCR_W, STRIP_H, fb);
  }
  if (dmaOk) tft.dmaWait();
  tft.endWrite();
}

// =====================================================================
//  User input handling (encoders, channels, settings menu)
// =====================================================================
static uint32_t comboStartMs = 0;
static bool comboSeen = false;
static void handleEncoders(uint32_t now) {
  encPollSwitch(encT, now); encPollSwitch(encF, now);
  int32_t dT = encTake(encT), dF = encTake(encF);

  if (encT.swStable && encF.swStable) {
    comboSeen = true;
    if (!comboStartMs) comboStartMs = now;
    if (!calUi && now - comboStartMs >= 2000) { calUi = true; calSel = 0; BEEP(BP_ON); activity(now); }
  } else comboStartMs = 0;

  bool tShort = encT.swShortEvent, fShort = encF.swShortEvent;
  encT.swShortEvent = encF.swShortEvent = false;
  encT.swPressedEvent = encF.swPressedEvent = false;
  if (comboSeen) {
    tShort = fShort = false;
    if (!encT.swStable && !encF.swStable) comboSeen = false;
  }

  if (calUi) {
    int d = (int)(dT + dF);
    if (d) {
      activity(now);
      switch (calSel) {
        case 0: g_offset = clampi((int)g_offset + d, -100, 100); break;
        case 1: g_fanMinPct = clampi((int)g_fanMinPct + d, 10, 100); break;
        case 2: g_calOn = (d > 0); break;
        case 3: autoOffMin = clampi(autoOffMin + d * 5, 0, 120); break;
        case 4: buzzMute = (d < 0); break;
        case 5: eyeColIdx = ((eyeColIdx + d) % PAL_N + PAL_N) % PAL_N; break;
        case 6: fxColIdx  = ((fxColIdx + d) % PAL_N + PAL_N) % PAL_N; break;
      }
      markDirty(now);
    }
    if (fShort) { calSel = (calSel + 1) % CAL_ITEMS; activity(now); }
    if (tShort) { calUi = false; saveSettings(); BEEP(BP_REACHED); activity(now); }
    return;
  }

  if (tShort) applyChannel((curCh + 1) % NUM_CH, now, true);
  else if (fShort) applyChannel((curCh + NUM_CH - 1) % NUM_CH, now, true);

  if (dT) {
    int st = encSteps(encT, dT, now, 4);
    setpointC = clampi(setpointC + st * SET_STEP_C, SET_MIN_C, SET_MAX_C);
    g_setpoint = setpointC; syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
  if (dF) {
    int st = encSteps(encF, dF, now, 2);
    fanCmdPct = clampi(fanCmdPct + st * FAN_STEP_PCT, FAN_MIN_PCT, FAN_MAX_PCT);
    syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
}

// =====================================================================
//  Serial console (debug / tuning)
// =====================================================================
static char sbuf[64]; static uint8_t sidx = 0;
static void serialCmd(char *l) {
  float a, b, c; int n, fi, ti, v, cn, ct, cf;
  if (!strcmp(l, "help")) {
    Serial.println(F("set N | fan N | offset N | fanmin N | cal 0/1 | calrow F T V | caltbl | calreset | pid kp ki kd | on | off | save"));
    Serial.println(F("ch N(1-4) | chset N T F | chlist | chreset | autooff MIN(0=off) | mute 0/1 | eyecol 0-7 | fxcol 0-7"));
    Serial.println(F("display: inv 0/1 (invert colours) | bgr 0/1 (swap red/blue) | flip 0-3 (mirror/rotate)  -> then 'save'"));
  }
  else if (sscanf(l, "inv %d", &n) == 1)  { dispInv = clampi(n, 0, 1);  applyPanelCfg(); markDirty(millis()); }
  else if (sscanf(l, "bgr %d", &n) == 1)  { dispBgr = clampi(n, 0, 1);  applyPanelCfg(); markDirty(millis()); }
  else if (sscanf(l, "flip %d", &n) == 1) { dispFlip = clampi(n, 0, 3); applyPanelCfg(); markDirty(millis()); }
  else if (sscanf(l, "set %d", &n) == 1)    { setpointC = clampi(n, SET_MIN_C, SET_MAX_C); g_setpoint = setpointC; syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "fan %d", &n) == 1)    { fanCmdPct = clampi(n, FAN_MIN_PCT, FAN_MAX_PCT); syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "offset %d", &n) == 1) { g_offset = clampi(n, -100, 100); markDirty(millis()); }
  else if (sscanf(l, "fanmin %d", &n) == 1) { g_fanMinPct = clampi(n, 10, 100); markDirty(millis()); }
  else if (sscanf(l, "calrow %d %d %d", &fi, &ti, &v) == 3) {
    if (fi >= 0 && fi < 3 && ti >= 0 && ti < 9 && v >= 0 && v <= 900) { calRealTbl[fi][ti] = (int16_t)v; markDirty(millis()); }
    else Serial.println(F("range: fan 0-2, temp 0-8, value 0-900"));
  }
  else if (!strcmp(l, "caltbl")) { for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) Serial.printf("%d%c", calRealTbl[i][j], j == 8 ? '\n' : ' '); }
  else if (!strcmp(l, "calreset")) { memcpy(calRealTbl, calRealDefault, sizeof(calRealTbl)); markDirty(millis()); }
  else if (sscanf(l, "cal %d", &n) == 1)    { g_calOn = n != 0; markDirty(millis()); }
  else if (sscanf(l, "pid %f %f %f", &a, &b, &c) == 3) { Kp = a; Ki = b; Kd = c; pid.reset(); markDirty(millis()); }
  else if (!strcmp(l, "chlist")) {
    for (int i = 0; i < NUM_CH; i++) Serial.printf("CH%d%s: %dC  fan %d%%\n", i + 1, i == curCh ? "*" : " ", chSet[i], chFan[i]);
  }
  else if (!strcmp(l, "chreset")) {
    for (int i = 0; i < NUM_CH; i++) { chSet[i] = CH_DEF_SET[i]; chFan[i] = CH_DEF_FAN[i]; }
    applyChannel(curCh, millis(), false);
  }
  else if (sscanf(l, "chset %d %d %d", &cn, &ct, &cf) == 3) {
    if (cn >= 1 && cn <= NUM_CH) {
      chSet[cn - 1] = clampi(ct, SET_MIN_C, SET_MAX_C);
      chFan[cn - 1] = clampi(cf, FAN_MIN_PCT, FAN_MAX_PCT);
      if (cn - 1 == curCh) applyChannel(curCh, millis(), false); else markDirty(millis());
    } else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "ch %d", &n) == 1) {
    if (n >= 1 && n <= NUM_CH) applyChannel(n - 1, millis(), true);
    else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "autooff %d", &n) == 1) { autoOffMin = clampi(n, 0, 120); markDirty(millis()); }
  else if (sscanf(l, "mute %d", &n) == 1)    { buzzMute = n != 0; markDirty(millis()); }
  else if (sscanf(l, "eyecol %d", &n) == 1)  { eyeColIdx = clampi(n, 0, PAL_N - 1); markDirty(millis()); }
  else if (sscanf(l, "fxcol %d", &n) == 1)   { fxColIdx = clampi(n, 0, PAL_N - 1); markDirty(millis()); }
  else if (!strcmp(l, "on"))  { if (mode != M_HEAT) toggleReq = true; }
  else if (!strcmp(l, "off")) { if (mode == M_HEAT) toggleReq = true; }
  else if (!strcmp(l, "save")) saveSettings();
  else Serial.println(F("? (type help)"));
}
static void serialPoll() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (sidx) { sbuf[sidx] = 0; serialCmd(sbuf); sidx = 0; } }
    else if (sidx < sizeof(sbuf) - 1) sbuf[sidx++] = ch;
  }
}
static uint32_t lastPrintMs = 0;
static void serialStatus(uint32_t now) {
  if (now - lastPrintMs < 1000) return;
  lastPrintMs = now;
  SensorSnap s = getSensor();
  static const char *mn[] = {"SLEEP", "HEAT", "COOL", "FAULT"};
  Serial.printf("mode=%s%s ch=%d raw=%.1f real=%.1f set=%d heater=%.0f%% fan=%.0f%% fault=%s cpu=%luMHz\n",
                mn[mode], (mode == M_HEAT && peakActive) ? "/PEAK" : "", curCh + 1, s.raw, s.real, setpointC,
                (float)g_outHeater, (float)g_outFan, faultName(g_fault)[0] ? faultName(g_fault) : "-",
                (unsigned long)getCpuFrequencyMhz());
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  pinMode(PIN_HEATER, OUTPUT); digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  Serial.begin(115200);
  Serial.println(F("boot..."));

  pinMode(PIN_TC_CS, OUTPUT); digitalWrite(PIN_TC_CS, HIGH);
  pinMode(PIN_TC_SCK, OUTPUT); digitalWrite(PIN_TC_SCK, LOW);
  pinMode(PIN_TC_SO, INPUT);
  pinMode(PIN_TOUCH, INPUT);
  pinMode(PIN_REED, INPUT_PULLUP);
  touchLast = touchStable = (digitalRead(PIN_TOUCH) == HIGH);
  reedLast = reedStable = (digitalRead(PIN_REED) == LOW);

  loadSettings();

#if HEATER_DRIVE_PWM
  PWM_SETUP(PIN_HEATER, CH_HEATER, HEATER_PWM_HZ, 10); PWM_WRITE(PIN_HEATER, CH_HEATER, 0);
#endif
  PWM_SETUP(PIN_FAN, CH_FAN, FAN_PWM_HZ, 10);          PWM_WRITE(PIN_FAN, CH_FAN, 0);
  // GPIO4 is the TFT reset now, so no backlight PWM unless PIN_TFT_BL is set to a free pin
  if (PIN_TFT_BL >= 0) { PWM_SETUP(PIN_TFT_BL, CH_BL, 5000, 8); PWM_WRITE(PIN_TFT_BL, CH_BL, 255); }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = {.timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wc) != ESP_OK) esp_task_wdt_init(&wc);
#else
  esp_task_wdt_init(3, true);
#endif
  esp_task_wdt_add(NULL);

  xTaskCreatePinnedToCore(safetyTask, "safety", 6144, NULL, 5, NULL, 0);

  // ---- display: ILI9341 via TFT_eSPI ----
  tft.init();
  tft.setRotation(TFT_ROTATION);
  tft.setSwapBytes(true);              // canvas holds native RGB565, the panel wants big-endian
  applyPanelCfg();                     // mirror fix + colour order + inversion (overrides User_Setup.h)
  tft.fillScreen(TFT_BLACK);
#if USE_DMA
  dmaOk = tft.initDMA();
#endif
  Serial.println(dmaOk ? F("TFT init done (DMA)") : F("TFT init done"));

  for (int i = 0; i < 2; i++) {
    cvs[i] = new GFXcanvas16(SCR_W, STRIP_H);
    if (!cvs[i] || !cvs[i]->getBuffer()) { Serial.println(F("canvas alloc failed")); delay(500); ESP.restart(); }
    cvs[i]->setTextWrap(false);
  }
  cv = cvs[0]; fb = cv->getBuffer();

  encBegin(encT); encBegin(encF);
  randomSeed(esp_random());
  activity(millis());
  Serial.println(F("SMD Blower ESP32 v7.0 (ILI9341 320x240) ready. type 'help'"));
}

void loop() {
  uint32_t now = millis();
  esp_task_wdt_reset();

  serialPoll();
  beepUpdate(now);
  pollOnOff(now);
  handleEncoders(now);
  controlUpdate(now);
  runtimeTick(now);

  if (settingsDirty && now - settingsDirtyMs > 2500 && !calUi) saveSettings();

  // ---- sleep: power saving (CPU 160 MHz, backlight dim -> off only if BL pin is controlled) ----
  bool sleeping = (mode == M_SLEEP);
  if (sleeping) {
    setCpu(160);                       // 160 keeps the 320x240 eye animation smooth
    if (PIN_TFT_BL >= 0) {
      uint32_t idle = now - lastActivityMs;
      if (idle > 60000) { if (blLevel) setBacklight(0); }
      else if (idle > 10000) { if (blLevel != 35) setBacklight(35); }
      else if (blLevel != 255) setBacklight(255);
    }
  } else {
    setCpu(240);
    if (PIN_TFT_BL >= 0 && blLevel != 255) setBacklight(255);
  }

  uint32_t period = (blLevel == 255) ? 33 : (blLevel ? 100 : 250);
  if (!(sleeping && blLevel == 0 && now - lastFrameMs < 1000) && now - lastFrameMs >= period) uiFrame(now);

  serialStatus(now);
  delay(1);
}
