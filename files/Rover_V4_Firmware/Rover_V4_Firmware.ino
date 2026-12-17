/*
 * =====================================================================
 *  ROVER V4  -  ESP32 HARDWARE CONTROLLER + SAFETY LAYER
 * =====================================================================
 *  Combines: your ESP32-Rover sketch (pins, AP, ultrasonic avoidance),
 *            WVI V3 (multi-key WASD control, now wireless), the
 *            whiteboard plan (manual / AI auto / return), and the
 *            hardware safety layer.
 *
 *  Board    : ESP32 Dev Module (classic ESP32 / WROOM-32 pin numbers)
 *             NOTE: GPIO 25/26/27/33 do not exist on an ESP32-S3.
 *  Core     : Arduino-ESP32 3.x (2.x also compiles)
 *  Libraries: "WebSockets" (Markus Sattler), "ArduinoJson" 7.x
 *
 *  THREE CONTROL MODES
 *    manual : a human drives (dashboard pad, WASD, collect_data.py)
 *    auto   : the AI server drives (ai_server.py). Ultrasonic reflex
 *             (stop -> back up -> turn right) is handled HERE.
 *    return : the rover turns around and retraces the recorded path
 *             back to where the recording started (open-loop, timed).
 *
 *  SAFETY (independent of phone / laptop / AI, active in every mode)
 *    - latched E-stop (message from any client, or physical button);
 *      the rover boots in E-stop
 *    - drive commands expire on their own (500-1000 ms)
 *    - no message from any client for 1 s -> stop, back to manual
 *    - forward blocked below STOP_CM, slowed below SLOW_CM
 *    - missing / invalid HC-SR04 reading -> forward blocked
 *    - low-battery cutoff (latched), task watchdog, speed caps
 *    - stale / out-of-order commands rejected
 * =====================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>

// =====================================================================
//  CONFIGURATION
// =====================================================================

// ---- Wi-Fi ----------------------------------------------------------
#define USE_STA_MODE 0                    // 1 = join a router instead of making an AP
const char* AP_SSID     = "ESP32-Rover";
const char* AP_PASSWORD = "rovertest"; //  THIS. link the rover to the internet
const char* STA_SSID    = "hotspot";
const char* STA_PASS    = "Hotspot pass of your router";

// ---- Pins: L298N (same as your working build) ----------------------
#define PIN_IN1 27     // left  motor pair
#define PIN_IN2 26
#define PIN_IN3 25     // right motor pair
#define PIN_IN4 33
// Speed control: remove the ENA/ENB jumper caps on the L298N and wire
// ENA -> PIN_ENA, ENB -> PIN_ENB.  With USE_PWM 0 (jumpers left on)
// the motors only run at FULL speed, so speed caps and the slow zone
// cannot work. Use PWM.
#define USE_PWM 1
#define PIN_ENA 14
#define PIN_ENB 32

// ---- HC-SR04 (same as your build) ----------------------------------
#define PIN_TRIG 5
#define PIN_ECHO 18    // ECHO is 5 V: use a divider (1k + 2k) or HC-SR04P

// ---- Battery sense (ADC1 pin) --------------------------------------
#define BATT_SENSE_ENABLED 1              // 0 ONLY for bench tests without the divider
#define PIN_BATT 34
const float BATT_R1_OHMS  = 30000.0;      // battery+ to pin
const float BATT_R2_OHMS  = 7500.0;       // pin to GND
const float BATT_CAL      = 1.00;         // calibrate against a multimeter
const float BATT_WARN_V   = 7.0;          // 2S 18650 pack defaults
const float BATT_CUTOFF_V = 6.6;
const float BATT_RESUME_V = 7.0;

// ---- Physical emergency stop (GPIO -> button -> GND) ---------------
#define PIN_ESTOP_BTN 4

// ---- Control modes --------------------------------------------------
#define MODE_MANUAL 0
#define MODE_AUTO   1
#define MODE_RETURN 2
const char* const MODE_NAMES[3]         = {"manual", "auto", "return"};
const int         MODE_SPEED_CAP_PCT[3] = {50, 35, 50};      // tune per mode
const uint32_t    MODE_CMD_MAX_MS[3]    = {1000, 500, 0};    // return takes no commands

// ---- Global motion limits ------------------------------------------
const int      MAX_SPEED_PCT_DEFAULT = 50;
const int      MAX_SPEED_PCT_HARD    = 80;
const int      SLOW_SPEED_PCT        = 25;    // forward cap inside the slow zone
const int      REVERSE_MAX_PCT       = 30;
const int      BLOCKED_TURN_MAX_PCT  = 40;
const int      MIN_PWM_DUTY          = 70;    // motor deadband, 0-255. Tune!
const uint32_t REVERSE_MAX_MS        = 600;
const int      RAMP_PCT_PER_TICK     = 10;    // per 20 ms
const bool     START_ESTOPPED        = true;

// ---- Ultrasonic safety (cm) ----------------------------------------
const float    STOP_CM         = 25.0;        // whiteboard says 20; 25 is more cautious
const float    SLOW_CM         = 60.0;
const uint32_t SENSOR_HOLD_MS  = 200;
const uint32_t US_PERIOD_MS    = 60;
const uint32_t US_TIMEOUT_US   = 25000;
const bool     NOECHO_IS_CLEAR = false;       // keep false: no echo may mean a dead sensor

// ---- AUTO-mode reflex: stop -> back up -> turn right ---------------
const bool     REFLEX_REVERSE_ENABLED = true; // backing up is BLIND (no rear sensor)
const uint32_t REFLEX_STOP_MS   = 300;
const uint32_t REFLEX_BACK_MS   = 400;
const uint32_t REFLEX_TURN_MS   = 600;
const int      REFLEX_BACK_PCT  = 30;
const int      REFLEX_TURN_PCT  = 40;
const uint8_t  REFLEX_MAX_TRIES = 3;          // then stop and ask for help
const int      CRUISE_PCT       = 30;         // standalone cruise (no AI), see README

// ---- RETURN mode ----------------------------------------------------
#define MAX_SEGS 300
const uint32_t RETURN_UTURN_MS         = 1400; // CALIBRATE: time for a 180 degree spin
const int      RETURN_TURN_PCT         = 40;
const uint32_t RETURN_BLOCK_TIMEOUT_MS = 5000; // blocked this long -> give up

// ---- Communications -------------------------------------------------
const uint32_t COMM_TIMEOUT_MS = 1000;
const int32_t  MAX_CMD_AGE_MS  = 500;
const uint32_t TELEMETRY_MS    = 100;
const uint16_t WS_PORT         = 81;

const uint32_t WDT_TIMEOUT_MS = 3000;
const uint32_t PWM_FREQ       = 5000;

// =====================================================================
//  GLOBALS
// =====================================================================
WebServer        http(80);
WebSocketsServer ws(WS_PORT);

struct Cmd {
  bool     active    = false;
  int      l         = 0;
  int      r         = 0;
  uint32_t expiresAt = 0;
};
Cmd cmd;

// --- link state (per client where it matters) ---
uint32_t lastRxMs = 0;
bool     commOk   = false;
uint32_t lastSeq[WEBSOCKETS_SERVER_CLIENT_MAX];
bool     haveSeq[WEBSOCKETS_SERVER_CLIENT_MAX];
bool     offsetSet[WEBSOCKETS_SERVER_CLIENT_MAX];
int32_t  clockOffset[WEBSOCKETS_SERVER_CLIENT_MAX];

// --- safety state ---
bool        estopLatched   = START_ESTOPPED;
const char* estopCause     = START_ESTOPPED ? "BOOT" : "";
bool        lowBattLatched = false;
int         lowBattCount   = 0;
int         maxSpeedPct    = MAX_SPEED_PCT_DEFAULT;
uint8_t     currentMode    = MODE_MANUAL;

// --- sensors ---
float    distCm      = -1;
bool     distOk      = false;
uint32_t lastValidMs = 0;
float    recent[3]   = {-1, -1, -1};
uint8_t  recentIdx   = 0;
float    battV       = 0;
bool     battOk      = true;

// --- motors ---
int         curL = 0, curR = 0;
int         tgtL = 0, tgtR = 0;
const char* hwState = "ESTOP";

// --- AUTO reflex ---
uint8_t  reflexState = 0;       // 0 none, 1 stop, 2 back, 3 turn
uint32_t reflexT     = 0;
uint8_t  reflexTries = 0;
bool     needHelp    = false;
bool     autoCruise  = false;
uint32_t fwdSince    = 0;

// --- path recorder / RETURN ---
struct Seg { int8_t l; int8_t r; uint16_t ms; };
Seg      path[MAX_SEGS];
uint16_t pathN    = 0;
bool     pathFull = false;
int8_t   recL = 0, recR = 0;
uint32_t recSince = 0;

uint8_t  retState = 0;          // 0 idle, 1 u-turn, 2 replay
int      retIdx   = 0;
uint32_t retT = 0, retLast = 0, retBlockedAt = 0;
bool     retBlocked = false;

uint32_t tUs = 0, tBatt = 0, tCtl = 0, tTel = 0;

// =====================================================================
//  PWM / MOTORS
// =====================================================================
void pwmBegin() {
#if USE_PWM
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, 8);
  ledcAttach(PIN_ENB, PWM_FREQ, 8);
#else
  ledcSetup(0, PWM_FREQ, 8); ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, 8); ledcAttachPin(PIN_ENB, 1);
#endif
#endif
}

void pwmWrite(int pin, int duty) {
#if USE_PWM
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pin == PIN_ENA ? 0 : 1, duty);
#endif
#endif
}

void driveMotor(int pwmPin, int inA, int inB, int pct) {
  if (pct == 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    pwmWrite(pwmPin, 0);
    return;
  }
  int mag  = constrain(abs(pct), 1, 100);
  int duty = map(mag, 1, 100, MIN_PWM_DUTY, 255);
  digitalWrite(inA, pct > 0 ? HIGH : LOW);
  digitalWrite(inB, pct > 0 ? LOW  : HIGH);
  pwmWrite(pwmPin, duty);
}

void applyMotors(int l, int r) {
  driveMotor(PIN_ENA, PIN_IN1, PIN_IN2, l);
  driveMotor(PIN_ENB, PIN_IN3, PIN_IN4, r);
}

void stopMotorsNow() {
  tgtL = tgtR = curL = curR = 0;
  cmd.active = false;
  applyMotors(0, 0);
}

int slew(int cur, int tgt) {
  if (tgt == 0) return 0;
  bool sameSign = (cur == 0) || ((cur > 0) == (tgt > 0));
  if (sameSign && abs(tgt) <= abs(cur)) return tgt;
  if (tgt > cur) return min(tgt, cur + RAMP_PCT_PER_TICK);
  return max(tgt, cur - RAMP_PCT_PER_TICK);
}

// =====================================================================
//  EVENTS
// =====================================================================
void sendEvent(const char* what, const char* detail) {
  char buf[160];
  snprintf(buf, sizeof(buf), "{\"t\":\"evt\",\"what\":\"%s\",\"detail\":\"%s\"}", what, detail);
  ws.broadcastTXT(buf);
}

// =====================================================================
//  PATH RECORDER  (feeds RETURN mode)
// =====================================================================
int8_t quant20(int v) {
  int q = ((v >= 0) ? (v + 10) : (v - 10)) / 20 * 20;
  return (int8_t)constrain(q, -100, 100);
}

void closeSeg(uint32_t now) {
  if (recL != 0 || recR != 0) {
    uint32_t d = now - recSince;
    if (d >= 60) {
      if (pathN < MAX_SEGS) {
        path[pathN].l  = recL;
        path[pathN].r  = recR;
        path[pathN].ms = (uint16_t)min(d, (uint32_t)65535);
        pathN++;
      } else {
        pathFull = true;
      }
    }
  }
  recL = recR = 0;
  recSince = now;
}

void recordPath(int l, int r) {
  if (currentMode == MODE_RETURN) return;
  int8_t ql = quant20(l), qr = quant20(r);
  if (ql != recL || qr != recR) {
    uint32_t now = millis();
    closeSeg(now);
    recL = ql; recR = qr; recSince = now;
  }
}

void flushPath() { closeSeg(millis()); }

void clearPath() { pathN = 0; pathFull = false; recL = recR = 0; recSince = millis(); }

// =====================================================================
//  MODE STATE
// =====================================================================
void resetModeState() {
  reflexState = 0; reflexTries = 0; needHelp = false; fwdSince = 0;
  retState = 0; retBlocked = false;
}

void triggerEstop(const char* cause) {
  stopMotorsNow();
  resetModeState();
  currentMode = MODE_MANUAL;
  if (!estopLatched) sendEvent("ESTOP", cause);
  estopLatched = true;
  estopCause = cause;
}

void startReturn() {
  retIdx = (int)pathN - 1;
  retState = 1;
  retT = retLast = millis();
  retBlocked = false;
}

void finishReturn(bool ok) {
  retState = 0;
  currentMode = MODE_MANUAL;
  if (ok) clearPath();
  sendEvent(ok ? "RETURN_DONE" : "RETURN_ABORT", ok ? "home" : "blocked");
}

// Returns "OK" or a reason the change was refused.
const char* trySetMode(int nm) {
  if (estopLatched)   return "ESTOP";
  if (lowBattLatched) return "LOW_BATT";
  if (nm == MODE_AUTO || nm == MODE_RETURN) {
    if (!distOk) return "SENSOR_REQUIRED";
    if (!battOk) return "BATT_LOW";
  }
  if (nm == MODE_RETURN) {
    flushPath();
    if (pathN == 0) return "NO_PATH";
  }
  stopMotorsNow();
  resetModeState();
  currentMode = (uint8_t)nm;
  if (nm == MODE_RETURN) startReturn();
  return "OK";
}

// =====================================================================
//  SAFETY: what is the rover actually allowed to do right now?
// =====================================================================
static void capScale(int &l, int &r, int cap) {
  int m = max(abs(l), abs(r));
  if (m > cap && m > 0) {
    l = l * cap / m;
    r = r * cap / m;
  }
}

bool cmdLive() {
  return cmd.active && (int32_t)(millis() - cmd.expiresAt) < 0;
}

// Applies proximity / speed rules to the current command (manual + auto).
const char* computeEffective(int &outL, int &outR) {
  outL = outR = 0;
  if (estopLatched)   return "ESTOP";
  if (lowBattLatched) return "LOW_BATT";
  if (!commOk)        return "COMM_FAIL";
  if (!cmdLive())     return "IDLE";

  int l = cmd.l, r = cmd.r;
  const char* why = "OK";
  bool forward  = (l + r) > 0;
  bool reverse  = (l + r) < 0;
  bool proxNear = distOk && distCm < STOP_CM;

  if (forward) {
    if (!distOk)  return "BLOCKED_SENSOR";
    if (proxNear) return "BLOCKED_PROX";
    if (distCm < SLOW_CM) { capScale(l, r, SLOW_SPEED_PCT); why = "LIMITED_PROX"; }
  } else if (reverse) {
    capScale(l, r, REVERSE_MAX_PCT);
  } else if (proxNear || !distOk) {
    capScale(l, r, BLOCKED_TURN_MAX_PCT);
    why = "TURN_LIMITED";
  }

  capScale(l, r, min(maxSpeedPct, MODE_SPEED_CAP_PCT[currentMode]));
  outL = l; outR = r;
  return why;
}

// =====================================================================
//  SENSORS
// =====================================================================
void updateBattery() {
#if BATT_SENSE_ENABLED
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_BATT);
  float pinV = (sum / 8.0f) / 1000.0f;
  float v = pinV * ((BATT_R1_OHMS + BATT_R2_OHMS) / BATT_R2_OHMS) * BATT_CAL;
  battV = (battV == 0) ? v : (0.8f * battV + 0.2f * v);

  if (battV < BATT_CUTOFF_V) {
    if (++lowBattCount >= 10 && !lowBattLatched) {
      lowBattLatched = true;
      stopMotorsNow();
      resetModeState();
      currentMode = MODE_MANUAL;
      sendEvent("LOW_BATT", "cutoff");
    }
  } else {
    lowBattCount = 0;
    if (lowBattLatched && battV > BATT_RESUME_V) lowBattLatched = false;
  }
  battOk = !lowBattLatched && battV >= BATT_WARN_V;
#else
  battV = 0; battOk = true;
#endif
}

void updateUltrasonic() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, US_TIMEOUT_US);

  bool valid = false;
  float cm = -1;
  if (dur == 0) {
    if (NOECHO_IS_CLEAR) { cm = 400.0f; valid = true; }
  } else {
    cm = dur * 0.01715f;
    valid = (cm >= 2.0f && cm <= 400.0f);
  }
  if (valid) {
    recent[recentIdx++ % 3] = cm;
    lastValidMs = millis();
  }

  // smallest of the last three valid samples (errors are usually "too far")
  float m = 1e9f; int n = 0;
  for (int i = 0; i < 3; i++) if (recent[i] > 0) { m = min(m, recent[i]); n++; }

  distOk = (n > 0) && (millis() - lastValidMs <= SENSOR_HOLD_MS);
  distCm = distOk ? m : -1;
}

// =====================================================================
//  AUTO REFLEX  (stop -> back up -> turn right)
// =====================================================================
void startReflex() {
  cmd.active = false;
  if (++reflexTries > REFLEX_MAX_TRIES) {
    needHelp = true;
    sendEvent("NEED_HELP", "obstacle not cleared");
    return;
  }
  reflexState = 1;
  reflexT = millis();
}

const char* reflexStep(int &l, int &r) {
  uint32_t now = millis();
  l = r = 0;
  if (reflexState == 1) {
    if (now - reflexT >= REFLEX_STOP_MS) {
      reflexState = REFLEX_REVERSE_ENABLED ? 2 : 3;
      reflexT = now;
    }
    return "REFLEX_STOP";
  }
  if (reflexState == 2) {
    l = r = -REFLEX_BACK_PCT;
    if (now - reflexT >= REFLEX_BACK_MS) { reflexState = 3; reflexT = now; }
    return "REFLEX_BACK";
  }
  if (reflexState == 3) {
    l = REFLEX_TURN_PCT; r = -REFLEX_TURN_PCT;
    if (now - reflexT >= REFLEX_TURN_MS) { reflexState = 0; l = r = 0; }
    return "REFLEX_TURN";
  }
  return "IDLE";
}

// =====================================================================
//  RETURN MODE  (U-turn, then replay the recorded path in reverse
//  order with left/right swapped, driving forward)
// =====================================================================
const char* returnStep(int &l, int &r) {
  uint32_t now = millis();
  uint32_t dt  = now - retLast;
  retLast = now;
  l = r = 0;

  if (retState == 1) {
    l = RETURN_TURN_PCT; r = -RETURN_TURN_PCT;
    if (now - retT >= RETURN_UTURN_MS) { retState = 2; retT = now; }
    return "RETURN_UTURN";
  }
  if (retState == 2) {
    int sl = path[retIdx].r;       // swapped for the way back
    int sr = path[retIdx].l;
    bool fwd = (sl + sr) > 0;
    if (fwd && (!distOk || distCm < STOP_CM)) {
      retT += dt;                  // pause the segment clock
      if (!retBlocked) { retBlocked = true; retBlockedAt = now; }
      if (now - retBlockedAt > RETURN_BLOCK_TIMEOUT_MS) { finishReturn(false); return "IDLE"; }
      return "RETURN_PAUSED";
    }
    retBlocked = false;
    l = sl; r = sr;
    if (now - retT >= path[retIdx].ms) {
      if (retIdx == 0) { finishReturn(true); l = r = 0; return "IDLE"; }
      retIdx--;
      retT = now;
    }
    return "RETURN_REPLAY";
  }
  return "IDLE";
}

// =====================================================================
//  CONTROL TICK (every 20 ms)
// =====================================================================
void controlTick() {
  uint32_t now = millis();

  bool linkNow = (ws.connectedClients() > 0) && ((now - lastRxMs) < COMM_TIMEOUT_MS);
  if (commOk && !linkNow) {
    stopMotorsNow();
    resetModeState();
    currentMode = MODE_MANUAL;
    sendEvent("COMM_FAIL", "timeout");
  }
  commOk = linkNow;

  if (digitalRead(PIN_ESTOP_BTN) == LOW) triggerEstop("BUTTON");

  int l = 0, r = 0;
  const char* why = "IDLE";

  if (estopLatched)                 why = "ESTOP";
  else if (lowBattLatched)          why = "LOW_BATT";
  else if (!commOk)                 why = "COMM_FAIL";
  else if (currentMode == MODE_RETURN) why = returnStep(l, r);
  else if (reflexState != 0)        why = reflexStep(l, r);
  else if (needHelp)                why = "NEED_HELP";
  else {
    if (currentMode == MODE_AUTO && autoCruise && !cmdLive()) {
      cmd.active = true; cmd.l = cmd.r = CRUISE_PCT; cmd.expiresAt = now + 100;
    }
    why = computeEffective(l, r);
    if (currentMode == MODE_AUTO && !strcmp(why, "BLOCKED_PROX")) startReflex();
  }

  // reset the "tries" counter after 1.5 s of genuine forward motion
  if (currentMode == MODE_AUTO && (l + r) > 0 && reflexState == 0) {
    if (fwdSince == 0) fwdSince = now;
    if (now - fwdSince > 1500) reflexTries = 0;
  } else {
    fwdSince = 0;
  }

  tgtL = l; tgtR = r;
  recordPath(l, r);
  curL = slew(curL, tgtL);
  curR = slew(curR, tgtR);
  applyMotors(curL, curR);

  if (!strcmp(why, "OK") || !strcmp(why, "LIMITED_PROX") || !strcmp(why, "TURN_LIMITED"))
    hwState = (curL != 0 || curR != 0) ? "MOVING" : "IDLE";
  else
    hwState = why;
}

// =====================================================================
//  WEBSOCKET PROTOCOL
// =====================================================================
void sendAck(uint8_t num, uint32_t seq, uint32_t ts, bool ok, const char* reason, int l, int r) {
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"ack\",\"seq\":%lu,\"ts\":%lu,\"ok\":%s,\"reason\":\"%s\",\"l\":%d,\"r\":%d}",
           (unsigned long)seq, (unsigned long)ts, ok ? "true" : "false", reason, l, r);
  ws.sendTXT(num, buf);
}

void updateClockOffset(uint8_t num, uint32_t phoneTs, uint32_t now) {
  int32_t d = (int32_t)(now - phoneTs);
  if (!offsetSet[num] || d < clockOffset[num]) { clockOffset[num] = d; offsetSet[num] = true; }
}

void handleMessage(uint8_t num, const char* payload, size_t len) {
  if (num >= WEBSOCKETS_SERVER_CLIENT_MAX) return;
  JsonDocument doc;
  if (deserializeJson(doc, payload, len)) return;
  const char* type = doc["t"] | "";
  uint32_t seq = doc["seq"] | 0;
  uint32_t ts  = doc["ts"]  | 0;
  uint32_t now = millis();
  lastRxMs = now;

  if (!strcmp(type, "estop")) {
    triggerEstop("CLIENT");
    sendAck(num, seq, ts, true, "ESTOP", 0, 0);
    return;
  }

  if (!strcmp(type, "ping")) {
    updateClockOffset(num, ts, now);
    char buf[80];
    snprintf(buf, sizeof(buf), "{\"t\":\"pong\",\"seq\":%lu,\"ts\":%lu}", (unsigned long)seq, (unsigned long)ts);
    ws.sendTXT(num, buf);
    return;
  }

  if (!strcmp(type, "clear_estop")) {
    if (digitalRead(PIN_ESTOP_BTN) == LOW) { sendAck(num, seq, ts, false, "BUTTON_PRESSED", 0, 0); return; }
    if (lowBattLatched)                    { sendAck(num, seq, ts, false, "LOW_BATT", 0, 0); return; }
    estopLatched = false; estopCause = "";
    stopMotorsNow();
    sendAck(num, seq, ts, true, "CLEARED", 0, 0);
    return;
  }

  if (!strcmp(type, "cfg")) {
    if (doc["maxSpeed"].is<int>()) maxSpeedPct = constrain((int)doc["maxSpeed"], 10, MAX_SPEED_PCT_HARD);
    if (doc["cruise"].is<bool>())  { autoCruise = doc["cruise"]; if (!autoCruise) cmd.active = false; }
    sendAck(num, seq, ts, true, "CFG", maxSpeedPct, autoCruise ? 1 : 0);
    return;
  }

  if (!strcmp(type, "path_clear")) {
    if (currentMode == MODE_RETURN) { sendAck(num, seq, ts, false, "MODE_BUSY", 0, 0); return; }
    clearPath();
    sendAck(num, seq, ts, true, "PATH_CLEARED", 0, 0);
    return;
  }

  if (!strcmp(type, "mode")) {
    const char* m = doc["mode"] | "";
    int nm = -1;
    for (int i = 0; i < 3; i++) if (!strcmp(m, MODE_NAMES[i])) nm = i;
    if (nm < 0) { sendAck(num, seq, ts, false, "BAD_MODE", 0, 0); return; }
    const char* res = trySetMode(nm);
    bool ok = !strcmp(res, "OK");
    sendAck(num, seq, ts, ok, ok ? MODE_NAMES[nm] : res, 0, 0);
    return;
  }

  if (!strcmp(type, "drive")) {
    if (currentMode == MODE_RETURN) { sendAck(num, seq, ts, false, "MODE_BUSY", 0, 0); return; }
    if (haveSeq[num] && (int32_t)(seq - lastSeq[num]) <= 0) {
      sendAck(num, seq, ts, false, "STALE_SEQ", 0, 0); return;
    }
    updateClockOffset(num, ts, now);
    int32_t age = (int32_t)(now - ts) - clockOffset[num];
    if (age > MAX_CMD_AGE_MS) { sendAck(num, seq, ts, false, "STALE_TS", 0, 0); return; }

    const char* dm = doc["mode"] | "";
    if (strcmp(dm, MODE_NAMES[currentMode]) != 0) {
      sendAck(num, seq, ts, false, "MODE_MISMATCH", 0, 0); return;
    }

    int l = constrain((int)(doc["l"] | 0), -100, 100);
    int r = constrain((int)(doc["r"] | 0), -100, 100);
    uint32_t dur = constrain((uint32_t)(doc["dur"] | 300), 50u, MODE_CMD_MAX_MS[currentMode]);
    bool manual    = (currentMode == MODE_MANUAL) && (doc["manual"] | false);
    bool rearClear = doc["rearClear"] | false;

    if ((l + r) < 0) {
      if (!manual && !rearClear) { sendAck(num, seq, ts, false, "REAR_UNVERIFIED", 0, 0); return; }
      dur = min(dur, REVERSE_MAX_MS);
    }

    haveSeq[num] = true; lastSeq[num] = seq;
    cmd.active = true; cmd.l = l; cmd.r = r; cmd.expiresAt = now + dur;

    int el, er;
    const char* why = computeEffective(el, er);
    bool ok = strncmp(why, "BLOCKED", 7) != 0 && strcmp(why, "ESTOP") != 0 &&
              strcmp(why, "LOW_BATT") != 0 && strcmp(why, "COMM_FAIL") != 0;
    sendAck(num, seq, ts, ok, why, el, er);
    return;
  }
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      lastRxMs = millis();
      if (num < WEBSOCKETS_SERVER_CLIENT_MAX) { haveSeq[num] = false; offsetSet[num] = false; }
      stopMotorsNow();
      if (ws.connectedClients() <= 1) { resetModeState(); currentMode = MODE_MANUAL; }
      break;
    case WStype_DISCONNECTED:
      stopMotorsNow();
      break;
    case WStype_TEXT:
      handleMessage(num, (const char*)payload, length);
      break;
    default: break;
  }
}

void sendTelemetry() {
  if (ws.connectedClients() == 0) return;
  JsonDocument d;
  d["t"]       = "tel";
  d["dist"]    = distOk ? roundf(distCm * 10) / 10.0f : -1;
  d["distOk"]  = distOk;
  d["batt"]    = roundf(battV * 100) / 100.0f;
  d["battOk"]  = battOk;
  d["l"]       = curL;
  d["r"]       = curR;
  d["hw"]      = hwState;
  d["mode"]    = MODE_NAMES[currentMode];
  d["estop"]   = estopLatched;
  d["cause"]   = estopCause;
  d["lowBatt"] = lowBattLatched;
  d["help"]    = needHelp;
  d["cruise"]  = autoCruise;
  d["path"]    = pathN;
  d["pathFull"] = pathFull;
  d["maxSpd"]  = maxSpeedPct;
  d["up"]      = millis();
  d["heap"]    = ESP.getFreeHeap();
  char buf[420];
  size_t n = serializeJson(d, buf, sizeof(buf));
  ws.broadcastTXT(buf, n);
}

// =====================================================================
//  DASHBOARD PAGE  (http://192.168.4.1/)
//  Camera = the phone's IP Webcam stream (no secure-context problems).
//  Drive with the pad or W A S D. Every key combo works like WVI V3.
// =====================================================================
const char PAGE[] PROGMEM = R"rawliteral(
<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rover V4</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;margin:0;padding:10px;text-align:center}
.card{max-width:440px;margin:auto;background:#1c1c1c;border:1px solid #333;border-radius:14px;padding:10px}
h1{font-size:18px;margin:4px 0 8px}
#cam{background:#000;border-radius:8px;min-height:150px;overflow:hidden}
#cam img{width:100%;display:block}
#st{background:#262626;border-radius:8px;padding:8px;margin:8px 0;font-size:14px;text-align:left;white-space:pre-line}
button{background:#333;color:#fff;border:1px solid #555;border-radius:10px;padding:12px;font-size:15px;margin:3px;min-width:64px}
button.on{background:#0a6;border-color:#0c8}
#estop{background:#c22;border-color:#e44;width:96%;font-size:20px;padding:16px}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;max-width:250px;margin:8px auto}
input[type=text]{width:70%;background:#222;color:#eee;border:1px solid #555;border-radius:6px;padding:6px}
small{color:#999}
#ban{display:none;background:#c22;border-radius:8px;padding:8px;margin-bottom:8px;font-weight:bold}
</style></head><body><div class="card">
<h1>ROVER V4</h1>
<div id="ban"></div>
<div id="cam"><img id="img" alt="camera"></div>
<small>Camera URL (IP Webcam app): </small>
<input type="text" id="camurl"><button id="camset">Set</button>
<div id="st">connecting...</div>
<div>
<button class="m" data-m="manual">Manual</button>
<button class="m" data-m="auto">Auto (AI)</button>
<button class="m" data-m="return">Return</button>
</div>
<div class="pad">
<span></span><button data-k="w">&#9650;</button><span></span>
<button data-k="a">&#9664;</button><button id="stopb">&#9632;</button><button data-k="d">&#9654;</button>
<span></span><button data-k="s">&#9660;</button><span></span>
</div>
<button id="estop">EMERGENCY STOP</button><br>
<button id="clr">Clear E-STOP</button>
<button id="home">Set start here</button><br>
<label><input type="checkbox" id="cruise"> Standalone cruise (no AI)</label>
<p><small>Keys: W A S D (combine for arcs). Touching a drive key during Auto or Return takes over.</small></p>
</div>
<script>
const $=id=>document.getElementById(id);
let ws,seq=1,mode='manual',tel={},keys=new Set(),moving=false,rtt=null,pend={};
const T=()=>Math.round(performance.now());
function send(o){if(ws&&ws.readyState==1){o.seq=seq++;o.ts=T();ws.send(JSON.stringify(o));return o.seq;}}
function conn(){
 ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=()=>{$('st').textContent='connected';};
 ws.onclose=()=>{$('st').textContent='disconnected - retrying';setTimeout(conn,1000);};
 ws.onmessage=e=>{let m;try{m=JSON.parse(e.data);}catch(x){return;}
  if(m.t=='tel'){tel=m;mode=m.mode;show();}
  else if(m.t=='pong'){if(pend[m.seq]){rtt=T()-pend[m.seq];delete pend[m.seq];}}
  else if(m.t=='ack'&&!m.ok){note('Refused: '+m.reason);}
  else if(m.t=='evt'){note(m.what+' '+m.detail);}};
}
let noteT=0;
function note(s){$('ban').style.display='block';$('ban').textContent=s;clearTimeout(noteT);noteT=setTimeout(()=>{if(!tel.estop)$('ban').style.display='none';},4000);}
function show(){
 document.querySelectorAll('.m').forEach(b=>b.classList.toggle('on',b.dataset.m==mode));
 $('cruise').checked=!!tel.cruise;
 if(tel.estop){$('ban').style.display='block';$('ban').textContent='E-STOP LATCHED ('+tel.cause+')';}
 else if(tel.help){$('ban').style.display='block';$('ban').textContent='NEEDS HELP: obstacle not cleared';}
 $('st').textContent='Mode: '+mode+'   State: '+tel.hw+
  '\nFront: '+(tel.distOk?tel.dist+' cm':'NO READING')+
  '\nBattery: '+tel.batt+' V'+(tel.battOk?'':'  LOW')+
  '\nWheels L/R: '+tel.l+' / '+tel.r+
  '\nPath segments: '+tel.path+(tel.pathFull?' (FULL)':'')+
  '\nLink: '+(rtt==null?'-':rtt+' ms');
}
setInterval(()=>{const s=send({t:'ping'});if(s)pend[s]=T();},250);
function wheels(){
 const f=keys.has('w')&&!keys.has('s'),b=keys.has('s')&&!keys.has('w'),
       r=keys.has('d')&&!keys.has('a'),l=keys.has('a')&&!keys.has('d');
 if(b)return[-30,-30,true];
 if(f&&l)return[12,40,false]; if(f&&r)return[40,12,false]; if(f)return[40,40,false];
 if(l)return[-35,35,false]; if(r)return[35,-35,false]; return[0,0,false];
}
setInterval(()=>{
 if(mode!='manual')return;
 const[l,r,m]=wheels();
 if(l||r){send({t:'drive',mode:'manual',l:l,r:r,dur:300,manual:m});moving=true;}
 else if(moving){send({t:'drive',mode:'manual',l:0,r:0,dur:50});moving=false;}
},150);
function press(k){
 if(mode!='manual')send({t:'mode',mode:'manual'});
 keys.add(k);
}
function release(k){keys.delete(k);}
document.querySelectorAll('button[data-k]').forEach(b=>{
 b.addEventListener('pointerdown',e=>{e.preventDefault();press(b.dataset.k);});
 ['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,()=>release(b.dataset.k)));
});
document.addEventListener('keydown',e=>{if(e.target.tagName=='INPUT')return;const k=e.key.toLowerCase();if('wasd'.includes(k)&&k.length==1&&!keys.has(k))press(k);});
document.addEventListener('keyup',e=>{release(e.key.toLowerCase());});
window.addEventListener('blur',()=>keys.clear());
document.querySelectorAll('.m').forEach(b=>b.onclick=()=>send({t:'mode',mode:b.dataset.m}));
$('stopb').onclick=()=>{keys.clear();send({t:'mode',mode:'manual'});send({t:'drive',mode:'manual',l:0,r:0,dur:50});};
$('estop').onclick=()=>{keys.clear();send({t:'estop'});};
$('clr').onclick=()=>send({t:'clear_estop'});
$('home').onclick=()=>send({t:'path_clear'});
$('cruise').onchange=e=>send({t:'cfg',cruise:e.target.checked});
function setCam(u){
 try{localStorage.setItem('camurl',u);}catch(x){}
 $('img').onerror=()=>setTimeout(()=>{$('img').src=u+(u.includes('?')?'&':'?')+'t='+Date.now();},2000);
 $('img').src=u;
}
let saved='';try{saved=localStorage.getItem('camurl')||'';}catch(x){}
$('camurl').value=saved||'http://192.168.4.2:8080/video';
$('camset').onclick=()=>setCam($('camurl').value);
setCam($('camurl').value);
conn();
</script></body></html>
)rawliteral";

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setupWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {
    .timeout_ms = WDT_TIMEOUT_MS,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_task_wdt_deinit();
  esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WDT_TIMEOUT_MS / 1000, true);
#endif
  esp_task_wdt_add(NULL);
}

void setupWifi() {
  WiFi.persistent(false);
#if USE_STA_MODE
  WiFi.mode(WIFI_STA);
  WiFi.begin(STA_SSID, STA_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); esp_task_wdt_reset(); }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("STA IP: "); Serial.println(WiFi.localIP());
    WiFi.setSleep(false);
    return;
  }
  Serial.println("STA failed, falling back to AP");
#endif
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD, 6, 0, 4);   // channel 6, visible, up to 4 devices
  WiFi.setSleep(false);
  Serial.print("AP '"); Serial.print(AP_SSID); Serial.print("' IP: ");
  Serial.println(WiFi.softAPIP());
}

void setup() {
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pwmBegin();
  stopMotorsNow();

  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_ESTOP_BTN, INPUT_PULLUP);
#if BATT_SENSE_ENABLED
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATT, ADC_11db);
#endif

  Serial.begin(115200);
  delay(200);
  Serial.println("\n[ROVER V4] starting");

  setupWatchdog();
  setupWifi();

  http.on("/", []() { http.send_P(200, "text/html", PAGE); });
  http.on("/status", []() {
    char b[200];
    snprintf(b, sizeof(b), "{\"mode\":\"%s\",\"hw\":\"%s\",\"estop\":%s,\"dist\":%.1f,\"batt\":%.2f,\"path\":%u}",
             MODE_NAMES[currentMode], hwState, estopLatched ? "true" : "false", distCm, battV, (unsigned)pathN);
    http.send(200, "application/json", b);
  });
  http.begin();

  ws.begin();
  ws.onEvent(onWsEvent);

  updateBattery();
  Serial.println("[ROVER V4] ready. Booted in E-STOP: press Clear E-STOP on the dashboard.");
}

void loop() {
  esp_task_wdt_reset();
  http.handleClient();
  ws.loop();

  uint32_t now = millis();
  if (now - tUs   >= US_PERIOD_MS)  { tUs   = now; updateUltrasonic(); }
  if (now - tBatt >= 100)           { tBatt = now; updateBattery(); }
  if (now - tCtl  >= 20)            { tCtl  = now; controlTick(); }
  if (now - tTel  >= TELEMETRY_MS)  { tTel  = now; sendTelemetry(); }
}
