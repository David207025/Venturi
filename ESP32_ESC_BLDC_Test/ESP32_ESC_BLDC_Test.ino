// ESP32 -> 3x BLHeli_S Multishot via LEDC (hardware PWM, no CPU load)
// Arduino-ESP32 core 3.x (ledcAttach / ledcWrite / ledcDetach)
//
//   ESC_BIDIRECTIONAL 1 = 3D mode: idle/arm pulse = neutral, ESC direction set to Bidirectional
//   ESC_BIDIRECTIONAL 0 = unidirectional: idle/arm pulse = 5 us
// Neutral must match each ESC's PPM center (center 1500 -> 15.0 us, 1340 -> 11.8 us).
#define ESC_BIDIRECTIONAL 1

#include <Arduino.h>
#include <string.h>
#include <strings.h>

// ---------------- Pin & ESC Config ----------------
constexpr int NUM_ESCS = 3;
constexpr int BTN_PIN  = 0;

struct EscPins {
  int sigPin;
  int gndPin; // -1 if wired to physical board GND
};

// ESC 1: Sig GPIO 12, physical GND
// ESC 2: Sig GPIO 26, GPIO 14 driven LOW as signal GND
// ESC 3: Sig GPIO 32, GPIO 25 driven LOW as signal GND
// NOTE: a GPIO is not a real ground. Prefer wiring all ESC grounds to a GND pin.
constexpr EscPins ESC_PINS[NUM_ESCS] = {
  { 12, -1 },
  { 26, 14 },
  { 32, 25 }
};

constexpr uint32_t FRAME_HZ      = 15000;
constexpr uint8_t  LEDC_RES_BITS = 12;          // FRAME_HZ * 2^bits must be <= 80 MHz

constexpr float MS_MIN_US = 5.0f;               // ESC 1000
constexpr float MS_MAX_US = 25.0f;              // ESC 2000

constexpr float DEFAULT_NEUTRAL_US = 15.0f;     // per ESC, tune with "n<us>" (e.g. "2:n14.9")

constexpr uint32_t ARM_HOLD_MS = 3000;          // idle pulse time while the ESCs arm

uint32_t on_time                  = 0;          // ms, 0 = hold forever ("t<ms>")
constexpr bool ON_TIME_AFTER_RAMP = true;

uint32_t brakeMs                  = 0;          // ms, 0 = off ("k<ms>"), 3D mode only
float    brakePct                 = 10.0f;      // % strength ("q<pct>")

constexpr float MAX_THROTTLE      = 1.0f;
float deadband                    = 0.04f;      // typed % below this = 0 ("b<percent>")
float deadUs                      = 0.0f;       // extra offset past the ESC dead band ("d<us>")
float rampPctPerS                 = 0.0f;       // S-curve average slope, 0 = instant ("r<value>")
constexpr uint32_t RAMP_UPDATE_US = 1000;
// --------------------------------------------------

constexpr uint32_t LEDC_MAX = (1UL << LEDC_RES_BITS) - 1;

enum State { IDLE, ARMING, RUNNING };
State state = IDLE;
uint32_t stateSince = 0;
bool verbose = true;

struct EscChannel {
  int      id;
  int      sigPin;
  int      gndPin;
  float    neutralUs;
  uint32_t lastDuty;
  bool     rawHold;

  float    xCur, xFrom, xTo;
  uint32_t segStartUs;
  float    segDurUs;
  bool     moving;
  uint32_t lastUpdateUs;
  uint32_t lastPrintMs;

  bool     holdTimer;
  uint32_t holdStartMs;
  bool     braking;
  uint32_t brakeStartMs;
};

EscChannel escs[NUM_ESCS];

// ---------- Pulse output via LEDC ----------
static uint32_t usToDuty(float pulse_us) {
  float duty = pulse_us * 1e-6f * FRAME_HZ * (1UL << LEDC_RES_BITS);
  if (duty < 0) duty = 0;
  if (duty > LEDC_MAX) duty = LEDC_MAX;
  return (uint32_t)(duty + 0.5f);
}

static void writePulse(EscChannel& e, float us) {
  uint32_t duty = usToDuty(constrain(us, MS_MIN_US, MS_MAX_US));
  ledcWrite(e.sigPin, duty);
  e.lastDuty = duty;
}

static float idlePulse(const EscChannel& e) {
#if ESC_BIDIRECTIONAL
  return e.neutralUs;
#else
  return MS_MIN_US;
#endif
}

// throttle -1..+1 (bidir) or 0..+1 (unidir) -> pulse width in us
static float throttleToPulse(const EscChannel& e, float t) {
  t = constrain(t, -MAX_THROTTLE, MAX_THROTTLE);
#if ESC_BIDIRECTIONAL
  if (t == 0.0f) return e.neutralUs;
  float half = min(MS_MAX_US - e.neutralUs, e.neutralUs - MS_MIN_US);   // same scale both ways
  float mag  = deadUs + fabsf(t) * (half - deadUs);
  return e.neutralUs + (t > 0.0f ? mag : -mag);
#else
  if (t <= 0.0f) return MS_MIN_US;
  return MS_MIN_US + t * (MS_MAX_US - MS_MIN_US);
#endif
}

static float clampTarget(float t) {
#if ESC_BIDIRECTIONAL
  return constrain(t, -1.0f, 1.0f);
#else
  return constrain(t, 0.0f, 1.0f);
#endif
}

// ---------- Dead zone mapping (typed % -> x space) ----------
static float fractionToX(float c) {
  c = clampTarget(c);
  float a = fabsf(c);
  if (a < deadband) return 0.0f;
  float x = min(a, MAX_THROTTLE) - deadband;
  return c < 0.0f ? -x : x;
}

static float xToThrottle(float x) {
  if (x == 0.0f) return 0.0f;
  float a = deadband + fabsf(x);
  return x < 0.0f ? -a : a;
}

static void applyX(EscChannel& e) {
  float us = throttleToPulse(e, xToThrottle(e.xCur));
  uint32_t duty = usToDuty(constrain(us, MS_MIN_US, MS_MAX_US));
  if (duty != e.lastDuty) writePulse(e, us);                 // only touch LEDC when the value changes
}

// ---------- on_time ----------
static void onTargetReached(EscChannel& e) {
  if (ON_TIME_AFTER_RAMP && e.xCur != 0.0f && on_time > 0) {
    e.holdStartMs = millis();
    e.holdTimer = true;
  }
}

// ---------- S-curve motion ----------
static void startMove(EscChannel& e, float xNew) {
  e.xFrom = e.xCur;
  e.xTo = xNew;
  e.holdTimer = false;
  if (e.xFrom == e.xTo) { e.moving = false; onTargetReached(e); return; }
  if (rampPctPerS <= 0.0f) {                                 // instant
    e.xCur = e.xTo;
    e.moving = false;
    applyX(e);
    onTargetReached(e);
    return;
  }
  e.segDurUs = fabsf(e.xTo - e.xFrom) / (rampPctPerS / 100.0f) * 1e6f;
  if (e.segDurUs < 1000.0f) e.segDurUs = 1000.0f;
  e.segStartUs = micros();
  e.moving = true;
}

static void updateMove(EscChannel& e) {
  if (!e.moving) return;
  uint32_t now = micros();
  if (now - e.lastUpdateUs < RAMP_UPDATE_US) return;
  e.lastUpdateUs = now;

  float u = (float)(now - e.segStartUs) / e.segDurUs;
  bool done = false;
  if (u >= 1.0f) {
    e.xCur = e.xTo;
    e.moving = false;
    done = true;
  } else {
    float s = u * u * (3.0f - 2.0f * u);                     // smoothstep
    e.xCur = e.xFrom + (e.xTo - e.xFrom) * s;
  }
  applyX(e);
  if (done) onTargetReached(e);

  if (verbose && (millis() - e.lastPrintMs >= 100 || done)) {
    e.lastPrintMs = millis();
    Serial.printf("[ESC %d] %+.1f %% -> %.3f us\n", e.id, xToThrottle(e.xCur) * 100.0f,
                  throttleToPulse(e, xToThrottle(e.xCur)));
  }
}

// ---------- stop after on_time (optionally with a reverse-pulse brake) ----------
static void beginStop(EscChannel& e) {
#if ESC_BIDIRECTIONAL
  if (brakeMs > 0 && e.xCur != 0.0f) {
    float sign = (e.xCur > 0.0f) ? 1.0f : -1.0f;
    float b = max(brakePct / 100.0f, deadband);
    e.moving = false;
    writePulse(e, throttleToPulse(e, -sign * b));
    e.braking = true;
    e.brakeStartMs = millis();
    Serial.printf("[ESC %d] Braking for %lu ms at %.0f %%\n", e.id, (unsigned long)brakeMs, b * 100.0f);
    return;
  }
#endif
  startMove(e, 0.0f);
}

static void serviceHold(EscChannel& e) {
  if (e.braking) {
    if (millis() - e.brakeStartMs >= brakeMs) {
      e.braking = false;
      e.xCur = e.xFrom = e.xTo = 0.0f;
      writePulse(e, idlePulse(e));
      Serial.printf("[ESC %d] Brake done, stopped.\n", e.id);
    }
    return;
  }
  if (e.holdTimer && millis() - e.holdStartMs >= on_time) {
    e.holdTimer = false;
    Serial.printf("[ESC %d] on_time expired, stopping.\n", e.id);
    beginStop(e);
  }
}

static bool buttonPressed() {
  static bool last = true;
  static uint32_t lastChange = 0;
  bool now = digitalRead(BTN_PIN);
  if (now != last && millis() - lastChange > 40) {
    lastChange = millis();
    last = now;
    if (now == LOW) return true;
  }
  return false;
}

static void stopToIdle(EscChannel& e) {
  e.moving = false;
  e.holdTimer = false;
  e.braking = false;
  e.xCur = e.xFrom = e.xTo = 0.0f;
  e.rawHold = false;
  writePulse(e, idlePulse(e));
}

static void releaseAllEscs() {
  for (int i = 0; i < NUM_ESCS; i++) stopToIdle(escs[i]);
  delay(5);
  for (int i = 0; i < NUM_ESCS; i++) {
    ledcDetach(escs[i].sigPin);
    pinMode(escs[i].sigPin, OUTPUT);
    digitalWrite(escs[i].sigPin, LOW);
  }
}

static bool initAllLedc() {
  for (int i = 0; i < NUM_ESCS; i++) {
    if (!ledcAttach(escs[i].sigPin, FRAME_HZ, LEDC_RES_BITS)) {
      Serial.printf("LEDC attach failed on ESC %d (GPIO %d)\n", escs[i].id, escs[i].sigPin);
      return false;
    }
    stopToIdle(escs[i]);                                     // idle pulse starts now
  }
  return true;
}

// ---------- Arming: idle pulse for ARM_HOLD_MS ----------
static void beginArming() {
  for (int i = 0; i < NUM_ESCS; i++) stopToIdle(escs[i]);
  state = ARMING;
  stateSince = millis();
#if ESC_BIDIRECTIONAL
  Serial.println("Arming: sending neutral pulse...");
#else
  Serial.println("Arming: sending 5 us minimum pulse...");
#endif
}

// ---------- Serial ----------
// Optional target prefix: "1:", "2:", "1,3:", "all:". No prefix = all ESCs.
static uint8_t parseTargetMask(char*& cmd) {
  char* colon = strchr(cmd, ':');
  if (!colon) return (1 << NUM_ESCS) - 1;

  *colon = '\0';
  uint8_t mask = 0;
  if (strcasecmp(cmd, "all") == 0 || strcmp(cmd, "*") == 0) {
    mask = (1 << NUM_ESCS) - 1;
  } else {
    for (char* p = cmd; *p; p++) {
      if (*p >= '1' && *p <= '0' + NUM_ESCS) mask |= (1 << (*p - '1'));
    }
  }
  cmd = colon + 1;
  return mask;
}

// Commands: <-100..100> throttle %, a = arm, r<%/s> ramp, b<%> typed dead zone, d<us> dead skip,
//           n<us> neutral (per ESC), t<ms> on_time, k<ms> brake time, q<%> brake strength,
//           p<us> raw pulse, v = readout, s = status
static void processCommand(char* raw) {
  uint8_t mask = parseTargetMask(raw);
  if (mask == 0 || raw[0] == '\0') {
    Serial.println("Invalid target. Use 1:<cmd>, 2:<cmd>, 3:<cmd>, 1,2:<cmd>, or <cmd> for all.");
    return;
  }

  char c0 = tolower(raw[0]);

  // Throttle and raw commands need armed ESCs (LEDC is only attached after arming starts).
  if (state != RUNNING && !strchr("arbdntkqvs", c0)) {
    Serial.println("Not armed. Press BOOT or send 'a'.");
    return;
  }

  if (c0 == 'a') {
    if (state == IDLE) {
      if (!initAllLedc()) { releaseAllEscs(); return; }
    }
    beginArming();
  } else if (c0 == 'r') {
    rampPctPerS = constrain(atof(raw + 1), 0.0f, 100000.0f);
    Serial.printf("Ramp = %.1f %%/s\n", rampPctPerS);
  } else if (c0 == 'b') {
    deadband = constrain(atof(raw + 1), 0.0f, 20.0f) / 100.0f;
    Serial.printf("Typed dead zone = %.1f %%\n", deadband * 100.0f);
  } else if (c0 == 'd') {
#if ESC_BIDIRECTIONAL
    deadUs = constrain(atof(raw + 1), 0.0f, 2.0f);
    Serial.printf("Dead skip = %.3f us (%.0f ESC units)\n", deadUs, deadUs * 50.0f);
#else
    Serial.println("d is only used in 3D mode.");
#endif
  } else if (c0 == 'n') {
#if ESC_BIDIRECTIONAL
    float n = constrain(atof(raw + 1), 8.0f, 20.0f);
    for (int i = 0; i < NUM_ESCS; i++) {
      if (!(mask & (1 << i))) continue;
      EscChannel& e = escs[i];
      e.neutralUs = n;
      Serial.printf("[ESC %d] Neutral = %.3f us (ESC equiv. %.0f)\n", e.id, n, 1000.0f + (n - 5.0f) * 50.0f);
      if (state != IDLE && e.xCur == 0.0f && !e.rawHold && !e.braking) writePulse(e, e.neutralUs);
    }
#else
    Serial.println("n is only used in 3D mode.");
#endif
  } else if (c0 == 't') {
    on_time = (uint32_t)constrain(atol(raw + 1), 0L, 3600000L);
    if (on_time == 0) Serial.println("on_time = forever.");
    else Serial.printf("on_time = %lu ms\n", (unsigned long)on_time);
  } else if (c0 == 'k') {
    brakeMs = (uint32_t)constrain(atol(raw + 1), 0L, 5000L);
    Serial.printf("Brake time = %lu ms%s\n", (unsigned long)brakeMs, brakeMs ? "" : " (off)");
  } else if (c0 == 'q') {
    brakePct = constrain(atof(raw + 1), 1.0f, 50.0f);
    Serial.printf("Brake strength = %.0f %%\n", brakePct);
  } else if (c0 == 'v') {
    verbose = !verbose;
    Serial.println(verbose ? "Readout on." : "Readout off.");
  } else if (c0 == 's') {
    for (int i = 0; i < NUM_ESCS; i++) {
      Serial.printf("ESC %d (GPIO %d): neutral %.3f us, now %+.1f %% (%.3f us)\n",
                    escs[i].id, escs[i].sigPin, escs[i].neutralUs,
                    xToThrottle(escs[i].xCur) * 100.0f,
                    throttleToPulse(escs[i], xToThrottle(escs[i].xCur)));
    }
  } else if (c0 == 'p') {
    float us = constrain(atof(raw + 1), MS_MIN_US, MS_MAX_US);
    for (int i = 0; i < NUM_ESCS; i++) {
      if (!(mask & (1 << i))) continue;
      EscChannel& e = escs[i];
      e.moving = false;
      e.holdTimer = false;
      e.braking = false;
      e.xCur = e.xFrom = e.xTo = 0.0f;
      e.rawHold = true;
      writePulse(e, us);
      Serial.printf("[ESC %d] Raw pulse = %.3f us (ESC equiv. %.0f)\n", e.id, us, 1000.0f + (us - 5.0f) * 50.0f);
    }
  } else {
    float pct = atof(raw);
    float c = clampTarget(pct / 100.0f);
    if (fabsf(c) < deadband && c != 0.0f) {
      Serial.printf("%.1f %% is inside dead zone (%.1f %%), treated as 0.\n", pct, deadband * 100.0f);
    }
    float xNew = fractionToX(c);

    for (int i = 0; i < NUM_ESCS; i++) {
      if (!(mask & (1 << i))) continue;
      EscChannel& e = escs[i];

      if (e.rawHold || e.braking) {                          // leave raw mode / cancel brake
        e.rawHold = false;
        e.braking = false;
        e.xCur = e.xFrom = e.xTo = 0.0f;
        writePulse(e, idlePulse(e));
      }

      if (xNew == 0.0f && on_time == 0) {
        beginStop(e);
      } else {
        startMove(e, xNew);
        if (!ON_TIME_AFTER_RAMP && xNew != 0.0f && on_time > 0) {
          e.holdStartMs = millis();
          e.holdTimer = true;
        }
      }
      Serial.printf("[ESC %d] Target: %.1f %% -> %.3f us (holds %s)\n", e.id,
                    xToThrottle(e.xTo) * 100.0f, throttleToPulse(e, xToThrottle(e.xTo)),
                    on_time ? String(on_time).c_str() : "forever");
    }
  }
}

static void handleSerial() {
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = '\0'; processCommand(buf); len = 0; }
    } else if (c != ' ' && len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(BTN_PIN, INPUT_PULLUP);

  for (int i = 0; i < NUM_ESCS; i++) {
    escs[i] = {};
    escs[i].id        = i + 1;
    escs[i].sigPin    = ESC_PINS[i].sigPin;
    escs[i].gndPin    = ESC_PINS[i].gndPin;
    escs[i].neutralUs = DEFAULT_NEUTRAL_US;
    escs[i].lastDuty  = 0xFFFFFFFF;

    if (escs[i].gndPin >= 0) {
      pinMode(escs[i].gndPin, OUTPUT);
      digitalWrite(escs[i].gndPin, LOW);
    }
    pinMode(escs[i].sigPin, OUTPUT);
    digitalWrite(escs[i].sigPin, LOW);               // no signal until armed
  }

#if ESC_BIDIRECTIONAL
  Serial.println("3-ESC Multishot via LEDC, 3D mode (ESCs must be Bidirectional).");
#else
  Serial.println("3-ESC Multishot via LEDC, unidirectional.");
#endif
  Serial.println("Pins: ESC1=GPIO12 (GND) | ESC2=GPIO26 (GND=14) | ESC3=GPIO32 (GND=25)");
  Serial.println("Power the ESCs, then press BOOT (or send 'a') to arm.");
  Serial.println("Then: <-100..100>, 1:<cmd>, n<us>, d<us>, b<%>, r, t, k, q, p<us>, v, s");
}

void loop() {
  bool pressed = buttonPressed();
  handleSerial();

  uint32_t nowMs = millis();

  switch (state) {
    case IDLE:
      if (pressed) {
        if (!initAllLedc()) {
          releaseAllEscs();
          return;
        }
        beginArming();
      }
      break;

    case ARMING:
      if (pressed) {
        releaseAllEscs();
        state = IDLE;
        Serial.println("Aborted.");
      } else if (nowMs - stateSince >= ARM_HOLD_MS) {
        state = RUNNING;
        uint32_t nowUs = micros();
        for (int i = 0; i < NUM_ESCS; i++) escs[i].lastUpdateUs = nowUs;
        Serial.println("Armed. Ready for commands.");
      }
      break;

    case RUNNING:
      if (pressed) {
        releaseAllEscs();
        state = IDLE;
        Serial.println("Emergency stop all ESCs. Back to IDLE.");
      } else {
        for (int i = 0; i < NUM_ESCS; i++) {
          if (!escs[i].rawHold) {
            updateMove(escs[i]);
            serviceHold(escs[i]);
          }
        }
      }
      break;
  }
}