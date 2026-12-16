/*
  FEF-AI 4SD ROBOT - Arduino UNO firmware
  ----------------------------------------------------------------------------------------------
  Role: hardware controller behind the Raspberry Pi.  Drives the four DC motors (L293D motor
  driver shield), reads the HC-SR04 ultrasonic sensor and the battery voltage, and reports back.
  The arm servos are NOT on this board - they are driven by the PCA9685 from the Raspberry Pi.

  Library:  "Adafruit Motor Shield library" (AFMotor.h)  -> Arduino IDE: Sketch > Include Library >
            Manage Libraries > search "Adafruit Motor Shield V1" (the HW-130 / L293D shield).

  Wiring (the L293D shield uses D3,D4,D5,D6,D7,D8,D11,D12, so the sensors use analog pins):
     Ultrasonic TRIG -> A0     Ultrasonic ECHO -> A1
     Battery sense   -> A2 through a divider (e.g. 20k from battery +, 10k to GND => ratio 3.0).
                        Keep A2 <= 5 V: ratio * 5 V must be >= the full battery voltage.
     Motors: each of M1..M4 can be on either side and either polarity.  The Pi sends the real
             wiring with  MAP <m1> <m2> <m3> <m4>  (each L, L-, R or R-) from config.json "motors",
             so a wiring mistake is fixed in config.json - no re-flashing.  Find the right map with
             tools/wiring_test.py (it uses  MOT <n> <speed> <ms>  to spin one motor at a time).
     Pi USB -> Arduino USB (serial 115200 baud).

  Protocol (ASCII lines, '\n' terminated; replies are one JSON object per line):
     PING                -> {"ack":"PING","ok":true}
     STATUS?             -> {"type":"status",...}
     DRV <l> <r> <ms>    -> left/right speed -255..255, duration 0..2000 ms
     MAP <a> <b> <c> <d> -> side + polarity of M1..M4: L, L-, R or R-   (default L L R R)
     MOT <n> <s> <ms>    -> wiring test: spin motor n (1-4) alone at speed s for ms
     STOP | ESTOP | CLEAR | LIM <cm>
  Safety built into the firmware (independent of the Pi):
     * every move has a duration and ends by itself;
     * forward motion stops when an obstacle is closer than the limit (never below 5 cm);
     * motors stop if the Pi has been silent for 3 s while moving;
     * ESTOP latches: no movement is accepted until CLEAR.
*/
#include <AFMotor.h>

// ---- wiring / configuration ------------------------------------------------------------------
const uint8_t TRIG_PIN = A0;
const uint8_t ECHO_PIN = A1;
const uint8_t BATT_PIN = A2;

AF_DCMotor motor1(1), motor2(2), motor3(3), motor4(4);
AF_DCMotor *motors[4] = {&motor1, &motor2, &motor3, &motor4};
// Wiring map (default; the Pi overrides it at start-up with MAP from config.json):
//   motorSide: 0 = left side, 1 = right side      motorInvert: true = motor turns backwards for "forward"
uint8_t motorSide[4]   = {0, 0, 1, 1};
bool    motorInvert[4] = {false, false, false, false};

const float HARD_MIN_CM = 5.0;               // never closer than this, whatever the Pi asks
const float MAX_LIMIT_CM = 60.0;
const unsigned long MAX_MOVE_MS = 2000UL;
const unsigned long COMM_TIMEOUT_MS = 3000UL;
const unsigned long DIST_PERIOD_MS = 60UL;
const char FW_NAME[] = "fef4sd-robot 1.1";

// ---- state -----------------------------------------------------------------------------------
float limitCm = 10.0;
bool estopLatched = false;
bool moving = false;
int leftCmd = 0, rightCmd = 0;
unsigned long moveEndMs = 0, lastRxMs = 0, lastDistMs = 0;
float dist[3] = {-1, -1, -1};
float distFiltered = -1.0;                    // median of the last 3 readings, -1 = no echo
char lineBuf[48];
uint8_t lineLen = 0;

// ---- helpers ---------------------------------------------------------------------------------
float readDistanceOnceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 20000UL);   // ~3.4 m max
  if (duration == 0) return -1.0;
  return (duration * 0.0343f) / 2.0f;
}

float median3(float a, float b, float c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

void sampleDistance() {
  dist[0] = dist[1];
  dist[1] = dist[2];
  dist[2] = readDistanceOnceCm();
  // -1 (no echo) counts as "far" so that a single missing echo is outvoted
  float a = dist[0] < 0 ? 400.0 : dist[0];
  float b = dist[1] < 0 ? 400.0 : dist[1];
  float c = dist[2] < 0 ? 400.0 : dist[2];
  float m = median3(a, b, c);
  distFiltered = (m >= 399.0) ? -1.0 : m;
}

void runMotor(uint8_t i, int s) {
  uint8_t sp = (uint8_t)constrain(abs(s), 0, 255);
  uint8_t dir = (s > 0) ? FORWARD : (s < 0 ? BACKWARD : RELEASE);
  motors[i]->setSpeed(sp);
  motors[i]->run(dir);
}

void applyDrive(int left, int right) {
  for (uint8_t i = 0; i < 4; i++) {
    int s = motorSide[i] == 0 ? left : right;
    runMotor(i, motorInvert[i] ? -s : s);
  }
}

void stopMotors() {
  for (uint8_t i = 0; i < 4; i++) runMotor(i, 0);
  moving = false;
  leftCmd = rightCmd = 0;
}

float activeLimit() { return limitCm < HARD_MIN_CM ? HARD_MIN_CM : limitCm; }
bool obstacleAhead() { return distFiltered >= 0 && distFiltered < activeLimit(); }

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
  Serial.print(F("{\"type\":\"status\",\"dist_cm\":"));
  if (distFiltered < 0) Serial.print(F("null"));
  else Serial.print(distFiltered, 1);
  Serial.print(F(",\"batt_adc\":"));
  Serial.print(analogRead(BATT_PIN));
  Serial.print(F(",\"estop\":"));
  Serial.print(estopLatched ? F("true") : F("false"));
  Serial.print(F(",\"moving\":"));
  Serial.print(moving ? F("true") : F("false"));
  Serial.print(F(",\"left\":"));
  Serial.print(leftCmd);
  Serial.print(F(",\"right\":"));
  Serial.print(rightCmd);
  Serial.print(F(",\"limit_cm\":"));
  Serial.print(limitCm, 1);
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
  Serial.print(F("{\"event\":\"OBSTACLE\",\"dist_cm\":"));
  Serial.print(distFiltered, 1);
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
  if (l > 0 && r > 0) {                         // forward: refuse if something is already too close
    sampleDistance();
    if (obstacleAhead()) { sendAck("DRV", false, "OBSTACLE"); return; }
  }
  leftCmd = (int)l;
  rightCmd = (int)r;
  applyDrive(leftCmd, rightCmd);
  moving = (l != 0 || r != 0) && ms > 0;
  moveEndMs = millis() + (unsigned long)ms;
  if (!moving) stopMotors();
  sendAck("DRV", true);
}

// MAP L L R R  (each token: L, L-, R or R-)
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

// MOT <n 1-4> <speed> <ms>: spin ONE motor, raw (no map) - for tools/wiring_test.py
void handleMotorTest(const char *args) {
  char *end;
  long n = strtol(args, &end, 10);
  const char *p = end;
  long sp = strtol(p, &end, 10);
  if (end == p || n < 1 || n > 4) { sendAck("MOT", false, "BAD_ARGS"); return; }
  p = end;
  long ms = strtol(p, &end, 10);
  if (end == p) { sendAck("MOT", false, "BAD_ARGS"); return; }
  if (estopLatched) { sendAck("MOT", false, "ESTOP"); return; }
  stopMotors();
  runMotor((uint8_t)(n - 1), (int)constrain(sp, -255L, 255L));
  moving = true;                                // leftCmd/rightCmd stay 0: no forward-obstacle logic
  moveEndMs = millis() + (unsigned long)constrain(ms, 0L, (long)MAX_MOVE_MS);
  sendAck("MOT", true);
}

void handleLine(char *line) {
  lastRxMs = millis();
  if (strcmp(line, "PING") == 0) {
    sendAck("PING", true);
  } else if (strcmp(line, "STATUS?") == 0) {
    sendStatus();
  } else if (strcmp(line, "STOP") == 0) {
    stopMotors();
    sendAck("STOP", true);
  } else if (strcmp(line, "ESTOP") == 0) {
    estopLatched = true;
    stopMotors();
    sendAck("ESTOP", true);
  } else if (strcmp(line, "CLEAR") == 0) {
    estopLatched = false;
    sendAck("CLEAR", true);
  } else if (strncmp(line, "LIM ", 4) == 0) {
    float v = atof(line + 4);
    if (v < HARD_MIN_CM) v = HARD_MIN_CM;
    if (v > MAX_LIMIT_CM) v = MAX_LIMIT_CM;
    limitCm = v;
    sendAck("LIM", true);
  } else if (strncmp(line, "DRV ", 4) == 0) {
    handleDrive(line + 4);
  } else if (strncmp(line, "MAP ", 4) == 0) {
    handleMap(line + 4);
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
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;                              // overlong line: discard
      sendAck("LINE", false, "TOO_LONG");
    }
  }
}

// ---- Arduino entry points --------------------------------------------------------------------
void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  Serial.begin(115200);
  stopMotors();
  lastRxMs = millis();
  Serial.print(F("{\"event\":\"BOOT\",\"fw\":\""));
  Serial.print(FW_NAME);
  Serial.println(F("\"}"));
}

void loop() {
  readSerial();
  unsigned long now = millis();
  if (now - lastDistMs >= DIST_PERIOD_MS) {
    sampleDistance();
    lastDistMs = now;
  }
  if (moving) {
    bool forward = leftCmd > 0 && rightCmd > 0;
    if (forward && obstacleAhead()) {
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
