/*
  FEF-AI 4SD ROBOT - Arduino UNO firmware v2.1
  ----------------------------------------------------------------------------------------------
  Role: hardware controller behind the Raspberry Pi. Drives four DC motors (HW-130 / L293D
  motor shield), samples the HC-SR04 ultrasonic sensor non-blockingly via PCINT9 (A1), filters
  the supply-sense ADC (A2), reads 5 inductive proximity sensors (4 table-edge + 1 column
  contact), and enforces independent safety limits and hardware watchdog protection.
  Arm servos are NOT on this board — they run from the Pi PCA9685 over I2C (0x40).

  Library:  "Adafruit Motor Shield library" (AFMotor.h) -> Arduino IDE: Sketch > Include Library
            > Manage Libraries > search "Adafruit Motor Shield V1".

  Protocol (ASCII lines, '\n' terminated, 115200 baud; JSON replies one per line):
     PING                  -> {"ack":"PING","ok":true}
     STATUS?               -> {"type":"status","fw":"robot 2.0",...}
     DRV <l> <r> <ms>      -> differential speed -255..255, duration 0..2000 ms (slew-ramped)
     MAP <a> <b> <c> <d>   -> side + polarity of M1..M4: L, L-, R or R- (default L L R R)
     TRIM <a b c d>        -> per-motor PWM trim scale 0.50..1.25 (or 50..125 %)
     MOT <n> <s> <ms>      -> raw single-motor wiring test (1..4, bypasses MAP/ramp)
     LIM <cm>              -> forward obstacle limit (clamped 5.0..60.0 cm)
     PRX <mask>            -> enable proximity sensors, bit0..4 = FL FR RL RR COL (0..31, default 0)
     STOP | ESTOP | CLEAR  -> halt / latch E-stop / clear latch

  Proximity sensors (v2.1, NPN NO inductive, each via a diode, pin INPUT_PULLUP):
     LOW = metal under/in front of the sensor, HIGH = no metal (edge) or broken wire (fail-safe).
     FL D2, FR D9, RL D10, RR A3 point down at the table; COL A4 points forward at the column.
     Front edge (FL|FR) or column contact -> no forward motion; rear edge (RL|RR) -> no reverse;
     any edge -> no pivot turn. A move that becomes unsafe stops at once (no ramp) and reports
     {"event":"EDGE","prox":<bits>} or {"event":"CONTACT","prox":<bits>}. MOT (wheels-lifted
     wiring test) ignores the sensors.
*/

#include <AFMotor.h>
#include <avr/wdt.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

// ---- wiring / configuration ------------------------------------------------------------------
const uint8_t TRIG_PIN = A0;
const uint8_t ECHO_PIN = A1;                 // PC1 / PCINT9
const uint8_t BATT_PIN = A2;              // 20 V bus via 47k/10k divider (supply sense)

// Proximity sensors: bit order FL, FR, RL, RR, COL
const uint8_t PROX_PINS[5] = {2, 9, 10, A3, A4};
const uint8_t PROX_FL = 0x01, PROX_FR = 0x02, PROX_RL = 0x04, PROX_RR = 0x08, PROX_COL = 0x10;
const uint8_t PROX_FRONT_EDGE = PROX_FL | PROX_FR;
const uint8_t PROX_REAR_EDGE  = PROX_RL | PROX_RR;
const unsigned long PROX_PERIOD_MS = 2UL;  // sample period
const uint8_t PROX_DEBOUNCE        = 3;    // consecutive equal samples (~6 ms)

AF_DCMotor motor1(1), motor2(2), motor3(3), motor4(4);
AF_DCMotor *motors[4] = {&motor1, &motor2, &motor3, &motor4};

// Wiring map (overridden at boot by Pi MAP) & per-motor PWM trim (%)
uint8_t motorSide[4]    = {0, 0, 1, 1};      // 0 = left, 1 = right
bool    motorInvert[4]  = {false, false, false, false};
uint8_t motorTrimPct[4] = {100, 100, 100, 100};  // 50..125 %

const float HARD_MIN_CM            = 5.0f;   // absolute obstacle floor
const float MAX_LIMIT_CM           = 60.0f;
const unsigned long MAX_MOVE_MS    = 2000UL;
const unsigned long COMM_TIMEOUT_MS = 3000UL;
const unsigned long DIST_PERIOD_MS = 30UL;   // ~90 ms 3-sample median latency
const unsigned long SONAR_TIMEOUT_MS = 15UL; // ~2.5 m max echo wait (non-blocking)
const unsigned long RAMP_STEP_MS   = 10UL;   // slew-rate update period
const int RAMP_DELTA               = 30;     // max PWM change per 10 ms (~70 ms 0->200)
const unsigned long BATT_PERIOD_MS = 50UL;
const char FW_NAME[]               = "robot 2.1";

// ---- PCINT9 (A1) non-blocking echo state -----------------------------------------------------
volatile bool          echoHigh      = false;
volatile bool          echoReady     = false;
volatile unsigned long echoStartUs   = 0;
volatile unsigned long echoDurUs     = 0;

ISR(PCINT1_vect) {
  bool level = (PINC & _BV(PC1)) != 0;
  unsigned long t = micros();
  if (level) {
    echoStartUs = t;
    echoHigh = true;
  } else if (echoHigh) {
    echoDurUs = t - echoStartUs;
    echoHigh = false;
    echoReady = true;
  }
}

// ---- controller state ------------------------------------------------------------------------
float limitCm        = 10.0f;
bool  estopLatched   = false;
bool  moving         = false;
bool  motorTestMode  = false;
int   targetLeft     = 0, targetRight = 0;
int   curLeft        = 0, curRight    = 0;
unsigned long moveEndMs = 0, lastRxMs = 0, lastRampMs = 0, lastBattMs = 0;

bool  sonarPending   = false;
unsigned long lastDistMs = 0, sonarTrigMs = 0;
float dist[3]        = {-1.0f, -1.0f, -1.0f};
float distFiltered   = -1.0f;
float distLatest     = -1.0f;

int   battAdcFiltered = 0;

uint8_t proxEnabled  = 0;                    // PRX mask, set by the Pi at start-up
uint8_t proxMetal    = 0;                    // debounced: bit set = metal detected
uint8_t proxRawPrev  = 0;
uint8_t proxStable   = 0;
unsigned long lastProxMs = 0;
char  lineBuf[64];
uint8_t lineLen      = 0;
bool  lineDrop       = false;

// ---- sonar helpers ---------------------------------------------------------------------------
float median3(float a, float b, float c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

void pushDistanceSample(float cm) {
  distLatest = cm;
  dist[0] = dist[1];
  dist[1] = dist[2];
  dist[2] = cm;
  // Treat -1 (no echo) as far (400 cm) so a single dropout is outvoted
  float a = dist[0] < 0 ? 400.0f : dist[0];
  float b = dist[1] < 0 ? 400.0f : dist[1];
  float c = dist[2] < 0 ? 400.0f : dist[2];
  float m = median3(a, b, c);
  distFiltered = (m >= 399.0f) ? -1.0f : m;
}

void triggerSonar(unsigned long now) {
  noInterrupts();
  echoHigh = false;
  echoReady = false;
  interrupts();
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  sonarPending = true;
  sonarTrigMs = now;
  lastDistMs = now;
}

void updateSonar(unsigned long now) {
  if (sonarPending) {
    bool ready = false;
    unsigned long dur = 0;
    noInterrupts();
    if (echoReady) {
      dur = echoDurUs;
      echoReady = false;
      ready = true;
    }
    interrupts();
    if (ready) {
      sonarPending = false;
      pushDistanceSample(dur > 0 ? (dur * 0.0343f) * 0.5f : -1.0f);
    } else if (now - sonarTrigMs >= SONAR_TIMEOUT_MS) {
      sonarPending = false;
      pushDistanceSample(-1.0f);
    }
  } else if (now - lastDistMs >= DIST_PERIOD_MS) {
    triggerSonar(now);
  }
}

// ---- motor & ramp helpers --------------------------------------------------------------------
void runMotorRaw(uint8_t i, int s) {
  long mag = (long)abs(s) * (long)motorTrimPct[i] / 100L;
  uint8_t sp = (uint8_t)constrain(mag, 0L, 255L);
  uint8_t dir = (s > 0) ? FORWARD : (s < 0 ? BACKWARD : RELEASE);
  if (sp == 0) dir = RELEASE;
  motors[i]->setSpeed(sp);
  motors[i]->run(dir);
}

void applyDrive(int left, int right) {
  for (uint8_t i = 0; i < 4; i++) {
    int s = (motorSide[i] == 0) ? left : right;
    runMotorRaw(i, motorInvert[i] ? -s : s);
  }
}

void stopMotors() {
  for (uint8_t i = 0; i < 4; i++) runMotorRaw(i, 0);
  moving = false;
  motorTestMode = false;
  targetLeft = targetRight = 0;
  curLeft = curRight = 0;
}

int slewToward(int cur, int target, int step) {
  if (cur < target) return min(cur + step, target);
  if (cur > target) return max(cur - step, target);
  return cur;
}

void updateRamp(unsigned long now) {
  if (!moving || motorTestMode) return;
  if (curLeft == targetLeft && curRight == targetRight) return;
  if (now - lastRampMs < RAMP_STEP_MS) return;
  lastRampMs = now;
  curLeft = slewToward(curLeft, targetLeft, RAMP_DELTA);
  curRight = slewToward(curRight, targetRight, RAMP_DELTA);
  applyDrive(curLeft, curRight);
}

float activeLimit() { return limitCm < HARD_MIN_CM ? HARD_MIN_CM : limitCm; }

bool obstacleAhead() {
  if (distLatest >= 0.0f && distLatest < HARD_MIN_CM) return true;
  return distFiltered >= 0.0f && distFiltered < activeLimit();
}

// ---- proximity helpers -----------------------------------------------------------------------
void updateProx(unsigned long now) {
  if (now - lastProxMs < PROX_PERIOD_MS) return;
  lastProxMs = now;
  uint8_t raw = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (digitalRead(PROX_PINS[i]) == LOW) raw |= (uint8_t)(1 << i);
  }
  if (raw == proxRawPrev) {
    if (proxStable < PROX_DEBOUNCE) proxStable++;
    if (proxStable >= PROX_DEBOUNCE) proxMetal = raw;
  } else {
    proxRawPrev = raw;
    proxStable = 1;
  }
}

// enabled corner sensors that see no metal (= table edge, or a broken wire)
uint8_t edgeBits() { return (uint8_t)(~proxMetal & proxEnabled & (PROX_FRONT_EDGE | PROX_REAR_EDGE)); }
bool columnContact() { return (proxEnabled & PROX_COL) && (proxMetal & PROX_COL); }

// 0 = allowed, 1 = blocked by an edge, 2 = blocked by column contact
uint8_t proxBlocks(int l, int r) {
  bool fwd = (l > 0 && r >= 0) || (r > 0 && l >= 0);
  bool back = (l < 0 && r <= 0) || (r < 0 && l <= 0);
  uint8_t edge = edgeBits();
  if (fwd) {
    if (edge & PROX_FRONT_EDGE) return 1;
    if (columnContact()) return 2;
    return 0;
  }
  if (back) return (edge & PROX_REAR_EDGE) ? 1 : 0;
  if (l != 0 || r != 0) return edge ? 1 : 0;   // pivot: every corner sweeps outward
  return 0;
}

void sendEventProx(uint8_t why) {
  Serial.print(why == 2 ? F("{\"event\":\"CONTACT\",\"prox\":") : F("{\"event\":\"EDGE\",\"prox\":"));
  Serial.print(proxMetal);
  Serial.println('}');
}

// ---- JSON telemetry --------------------------------------------------------------------------
void sendAck(const char *cmd, bool ok, const char *err = NULL) {
  Serial.print(F("{\"ack\":\""));
  Serial.print(cmd);
  Serial.print(F("\",\"ok\":"));
  Serial.print(ok ? F("true") : F("false"));
  if (err) {
    Serial.print(F(",\"err\":\""));
    Serial.print(err);
    Serial.print('"');
  }
  Serial.println('}');
}

void sendStatus() {
  Serial.print(F("{\"type\":\"status\",\"fw\":\""));
  Serial.print(FW_NAME);
  Serial.print(F("\",\"dist_cm\":"));
  if (distFiltered < 0) Serial.print(F("null"));
  else Serial.print(distFiltered, 1);
  Serial.print(F(",\"batt_adc\":"));
  Serial.print(battAdcFiltered);
  Serial.print(F(",\"estop\":"));
  Serial.print(estopLatched ? F("true") : F("false"));
  Serial.print(F(",\"moving\":"));
  Serial.print(moving ? F("true") : F("false"));
  Serial.print(F(",\"left\":"));
  Serial.print(curLeft);
  Serial.print(F(",\"right\":"));
  Serial.print(curRight);
  Serial.print(F(",\"limit_cm\":"));
  Serial.print(limitCm, 1);
  Serial.print(F(",\"prox\":"));
  Serial.print(proxMetal);
  Serial.print(F(",\"prox_en\":"));
  Serial.print(proxEnabled);
  Serial.print(F(",\"up_ms\":"));
  Serial.print(millis());
  Serial.println('}');
}

void sendEventMoveDone(const char *reason) {
  Serial.print(F("{\"event\":\"MOVE_DONE\",\"reason\":\""));
  Serial.print(reason);
  Serial.println(F("\"}"));
}

void sendEventObstacle() {
  float d = (distLatest >= 0.0f && distLatest < HARD_MIN_CM) ? distLatest : distFiltered;
  Serial.print(F("{\"event\":\"OBSTACLE\",\"dist_cm\":"));
  Serial.print(d, 1);
  Serial.println('}');
}

// ---- command handling ------------------------------------------------------------------------
void handleDrive(const char *args) {
  char *end;
  long l = strtol(args, &end, 10);
  if (end == args) { sendAck("DRV", false, "BAD_ARGS"); return; }
  const char *p = end;
  long r = strtol(p, &end, 10);
  if (end == p) { sendAck("DRV", false, "BAD_ARGS"); return; }
  p = end;
  long ms = strtol(p, &end, 10);
  if (end == p) { sendAck("DRV", false, "BAD_ARGS"); return; }
  if (estopLatched) { sendAck("DRV", false, "ESTOP"); return; }

  l = constrain(l, -255L, 255L);
  r = constrain(r, -255L, 255L);
  ms = constrain(ms, 0L, (long)MAX_MOVE_MS);
  bool forward = (l > 0 && r >= 0) || (r > 0 && l >= 0);
  if (forward && obstacleAhead()) { sendAck("DRV", false, "OBSTACLE"); return; }
  uint8_t pb = proxBlocks((int)l, (int)r);
  if (pb == 1) { sendAck("DRV", false, "EDGE"); return; }
  if (pb == 2) { sendAck("DRV", false, "CONTACT"); return; }

  targetLeft = (int)l;
  targetRight = (int)r;
  motorTestMode = false;
  moving = (l != 0 || r != 0) && ms > 0;
  if (!moving) {
    stopMotors();
  } else {
    lastRampMs = millis();
    curLeft = slewToward(curLeft, targetLeft, RAMP_DELTA);
    curRight = slewToward(curRight, targetRight, RAMP_DELTA);
    applyDrive(curLeft, curRight);
    moveEndMs = lastRampMs + (unsigned long)ms;
  }
  sendAck("DRV", true);
}

void handleMap(char *args) {
  uint8_t side[4];
  bool inv[4];
  char *tok = strtok(args, " ");
  for (uint8_t i = 0; i < 4; i++) {
    if (tok == NULL) { sendAck("MAP", false, "BAD_ARGS"); return; }
    char c = toupper(tok[0]);
    if (c != 'L' && c != 'R') { sendAck("MAP", false, "BAD_ARGS"); return; }
    side[i] = (c == 'L') ? 0 : 1;
    inv[i] = (tok[1] == '-');
    tok = strtok(NULL, " ");
  }
  stopMotors();
  for (uint8_t i = 0; i < 4; i++) { motorSide[i] = side[i]; motorInvert[i] = inv[i]; }
  sendAck("MAP", true);
}

void handleTrim(const char *args) {
  uint8_t tmp[4];
  const char *p = args;
  char *end;
  for (uint8_t i = 0; i < 4; i++) {
    double v = strtod(p, &end);
    if (end == p) { sendAck("TRIM", false, "BAD_ARGS"); return; }
    long pct = (v <= 2.5) ? (long)(v * 100.0 + 0.5) : (long)(v + 0.5);
    tmp[i] = (uint8_t)constrain(pct, 50L, 125L);
    p = end;
  }
  for (uint8_t i = 0; i < 4; i++) motorTrimPct[i] = tmp[i];
  sendAck("TRIM", true);
}

void handleLimit(const char *args) {
  char *end;
  double v = strtod(args, &end);
  if (end == args) { sendAck("LIM", false, "BAD_ARGS"); return; }
  float fv = (float)v;
  if (fv < HARD_MIN_CM) fv = HARD_MIN_CM;
  if (fv > MAX_LIMIT_CM) fv = MAX_LIMIT_CM;
  limitCm = fv;
  sendAck("LIM", true);
}

void handleProx(const char *args) {
  char *end;
  long m = strtol(args, &end, 10);
  if (end == args || m < 0 || m > 31) { sendAck("PRX", false, "BAD_ARGS"); return; }
  proxEnabled = (uint8_t)m;
  sendAck("PRX", true);
}

void handleMotorTest(const char *args) {
  char *end;
  long n = strtol(args, &end, 10);
  if (end == args || n < 1 || n > 4) { sendAck("MOT", false, "BAD_ARGS"); return; }
  const char *p = end;
  long sp = strtol(p, &end, 10);
  if (end == p) { sendAck("MOT", false, "BAD_ARGS"); return; }
  p = end;
  long ms = strtol(p, &end, 10);
  if (end == p) { sendAck("MOT", false, "BAD_ARGS"); return; }
  if (estopLatched) { sendAck("MOT", false, "ESTOP"); return; }

  stopMotors();
  int clamped = (int)constrain(sp, -255L, 255L);
  long dms = constrain(ms, 0L, (long)MAX_MOVE_MS);
  if (clamped != 0 && dms > 0) {
    runMotorRaw((uint8_t)(n - 1), clamped);
    motorTestMode = true;
    moving = true;
    moveEndMs = millis() + (unsigned long)dms;
  }
  sendAck("MOT", true);
}

void handleLine(char *line) {
  lastRxMs = millis();
  if (strcmp(line, "PING") == 0) {
    sendAck("PING", true);
  } else if (strcmp(line, "STATUS?") == 0) {
    sendStatus();
  } else if (strcmp(line, "STOP") == 0) {
    bool wasMoving = moving;
    stopMotors();
    sendAck("STOP", true);
    if (wasMoving) sendEventMoveDone("stopped");
  } else if (strcmp(line, "ESTOP") == 0) {
    bool wasMoving = moving;
    estopLatched = true;
    stopMotors();
    sendAck("ESTOP", true);
    if (wasMoving) sendEventMoveDone("estop");
  } else if (strcmp(line, "CLEAR") == 0) {
    estopLatched = false;
    sendAck("CLEAR", true);
  } else if (strncmp(line, "LIM ", 4) == 0) {
    handleLimit(line + 4);
  } else if (strncmp(line, "DRV ", 4) == 0) {
    handleDrive(line + 4);
  } else if (strncmp(line, "MAP ", 4) == 0) {
    handleMap(line + 4);
  } else if (strncmp(line, "TRIM ", 5) == 0) {
    handleTrim(line + 5);
  } else if (strncmp(line, "PRX ", 4) == 0) {
    handleProx(line + 4);
  } else if (strncmp(line, "MOT ", 4) == 0) {
    handleMotorTest(line + 4);
  } else {
    sendAck("UNKNOWN", false, "UNKNOWN_COMMAND");
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineDrop) {
        lineDrop = false;
        lineLen = 0;
      } else if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineDrop) {
      continue;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      lineDrop = true;
      sendAck("LINE", false, "TOO_LONG");
    }
  }
}

// ---- Arduino entry points --------------------------------------------------------------------
void setup() {
  wdt_disable();
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  for (uint8_t i = 0; i < 5; i++) pinMode(PROX_PINS[i], INPUT_PULLUP);

  // Enable Pin Change Interrupt on A1 (PCINT9 / PC1)
  PCICR  |= _BV(PCIE1);
  PCMSK1 |= _BV(PCINT9);

  Serial.begin(115200);
  stopMotors();
  battAdcFiltered = analogRead(BATT_PIN);
  lastRxMs = lastBattMs = lastDistMs = millis();

  Serial.print(F("{\"event\":\"BOOT\",\"fw\":\""));
  Serial.print(FW_NAME);
  Serial.println(F("\"}"));
  wdt_enable(WDTO_2S);
}

void loop() {
  wdt_reset();
  readSerial();
  unsigned long now = millis();

  updateSonar(now);
  updateProx(now);
  updateRamp(now);

  if (now - lastBattMs >= BATT_PERIOD_MS) {
    lastBattMs = now;
    int raw = analogRead(BATT_PIN);
    battAdcFiltered = (battAdcFiltered * 7 + raw + 4) / 8;
  }

  if (moving) {
    bool forward = !motorTestMode && ((targetLeft > 0 && targetRight >= 0) || (targetRight > 0 && targetLeft >= 0));
    uint8_t pb = motorTestMode ? 0 : proxBlocks(targetLeft, targetRight);
    if (pb) {
      stopMotors();                          // immediate: no slew ramp at a table edge
      sendEventProx(pb);
    } else if (forward && obstacleAhead()) {
      stopMotors();
      sendEventObstacle();
    } else if ((long)(now - moveEndMs) >= 0) {
      stopMotors();
      sendEventMoveDone("time");
    } else if (now - lastRxMs > COMM_TIMEOUT_MS) {
      stopMotors();
      sendEventMoveDone("comm_timeout");
    }
  }
}
