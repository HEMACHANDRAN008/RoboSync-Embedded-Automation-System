#include <Arduino.h>
#include <Servo.h>

// ===== PIN MAP (diagram-oda match aaganum) =====
#define C_STEP D2
#define C_DIR  D3
#define X_STEP D4
#define X_DIR  D5
#define Y_STEP D6
#define Y_DIR  D7
#define RESET_PIN D8
#define SERVO_PIN D9
#define OBJ_PIN   D10
#define STALL_PIN D11
#define JAM_PIN   D12
#define LED_PIN   LED_BUILTIN

// ===== Parameters =====
const float SPM = 5.0;                 // steps per mm
const uint32_t STEP_US = 600;          // step period
const float CONV_MM = 150, PICK_X = 100, PICK_Y = 50, DEST_X = 200, DEST_Y = 120;
const int OPEN = 20, CLOSED = 90;
#define AUTO_GEN 1                     // random object arrival (demo-ku)

// ===== Axis (non-blocking stepper) =====
struct Axis { uint8_t stepPin, dirPin; long pos, target; uint32_t nextUs; };
Axis conv = {C_STEP, C_DIR, 0, 0, 0};
Axis ax   = {X_STEP, X_DIR, 0, 0, 0};
Axis ay   = {Y_STEP, Y_DIR, 0, 0, 0};
Servo grip;

volatile bool fault = false;
const char* faultMsg = "";
uint32_t faultMaxUs = 0, lastFaultUs = 0, nextGenMs = 0;

bool axisBusy(Axis &a) { return a.pos != a.target; }
void axisSetTarget(Axis &a, long t) { a.target = t; digitalWrite(a.dirPin, t > a.pos); }
void axisService(Axis &a) {
  if (fault || a.pos == a.target) return;          // fault -> motion udane nikkum
  uint32_t now = micros();
  if ((int32_t)(now - a.nextUs) < 0) return;
  digitalWrite(a.stepPin, HIGH); delayMicroseconds(3); digitalWrite(a.stepPin, LOW);
  a.pos += (a.target > a.pos) ? 1 : -1;
  a.nextUs = now + STEP_US;
}
void stopAll() { conv.target = conv.pos; ax.target = ax.pos; ay.target = ay.pos; }
// X, Y commands sequencer-ku mattum sondham -> conflict illa
void setXY(float x, float y) { axisSetTarget(ax, (long)(x * SPM)); axisSetTarget(ay, (long)(y * SPM)); }
bool motionDone() { return !axisBusy(conv) && !axisBusy(ax) && !axisBusy(ay); }

// ===== Servo with timed confirmation =====
uint32_t servoReadyMs = 0;
void servoCmd(int deg) { grip.write(deg); servoReadyMs = millis() + 400; }
bool servoReady() { return (int32_t)(millis() - servoReadyMs) >= 0; }

// ===== Event queue (ring buffer, ISR safe) =====
#define QN 5
volatile uint32_t evBuf[QN];
volatile uint8_t evHead = 0, evTail = 0;
volatile uint32_t dropped = 0, lastIsr = 0;
void pushEvent(uint32_t t) {
  uint8_t n = (evHead + 1) % QN;
  if (n == evTail) { dropped++; return; }
  evBuf[evHead] = t; evHead = n;
}
bool popEvent(uint32_t &t) {
  if (evHead == evTail) return false;
  t = evBuf[evTail]; evTail = (evTail + 1) % QN; return true;
}
uint8_t evCount() { return (evHead + QN - evTail) % QN; }
void onObject() {                       // ISR: queue-la podum, motor touch pannaadhu
  uint32_t t = micros();
  if (t - lastIsr < 100000) return;     // debounce 100 ms
  lastIsr = t; pushEvent(t);
}

// ===== Fault monitor (every 2 ms) =====
void raiseFault(const char* m) { if (!fault) { faultMsg = m; fault = true; stopAll(); } }
void faultCheck() {
  if (digitalRead(STALL_PIN) == LOW) raiseFault("AXIS_STALL");
  else if (digitalRead(JAM_PIN) == LOW) raiseFault("CONVEYOR_JAM");
}

// ===== Sequencer =====
enum State { S_IDLE, S_CONVEY, S_PICK, S_GRIP, S_MOVE, S_RELEASE, S_HOME, S_FAULT, S_RECOVER };
State s = S_IDLE;
uint32_t tDetect = 0, tStart = 0, latSum = 0, latMax = 0, cycSum = 0;
int done = 0;

void sequencer() {
  if (fault && s != S_FAULT) {                       // safe state
    grip.write(OPEN); evTail = evHead; digitalWrite(LED_PIN, HIGH);
    Serial.print("[FAULT] "); Serial.print(faultMsg);
    Serial.println(" -> SAFE STATE. Clear switch + press RESET");
    s = S_FAULT;
  }
  if (s != S_IDLE && s != S_FAULT && s != S_RECOVER && (micros() - tStart) > 30000000UL)
    raiseFault("TRANSFER_TIMEOUT");

  switch (s) {
    case S_IDLE:
      if (popEvent(tDetect)) {
        tStart = micros();
        Serial.print("[EVT] object, queue waiting="); Serial.println(evCount());
        axisSetTarget(conv, conv.pos + (long)(CONV_MM * SPM)); s = S_CONVEY;
      } break;
    case S_CONVEY: if (motionDone()) { servoCmd(OPEN); setXY(PICK_X, PICK_Y); s = S_PICK; } break;
    case S_PICK:   if (motionDone() && servoReady()) { servoCmd(CLOSED); s = S_GRIP; } break;
    case S_GRIP:   if (servoReady()) { setXY(DEST_X, DEST_Y); s = S_MOVE; } break;
    case S_MOVE:   if (motionDone()) { servoCmd(OPEN); s = S_RELEASE; } break;
    case S_RELEASE:if (servoReady()) { setXY(0, 0); s = S_HOME; } break;
    case S_HOME:
      if (motionDone()) {
        uint32_t lat = tStart - tDetect, cyc = micros() - tStart; done++;
        latSum += lat; cycSum += cyc; if (lat > latMax) latMax = lat;
        Serial.print("CSV,"); Serial.print(done);
        Serial.print(",latency_ms,"); Serial.print(lat / 1000);
        Serial.print(",cycle_ms,"); Serial.println(cyc / 1000);
        if (done == 10) {
          Serial.print("=== 10/10 DONE | avgCycle_ms="); Serial.print(cycSum / 10000);
          Serial.print(" avgLat_ms="); Serial.print(latSum / 10000);
          Serial.print(" maxLat_ms="); Serial.print(latMax / 1000);
          Serial.print(" faultMaxPeriod_us="); Serial.print(faultMaxUs);
          Serial.print(" dropped="); Serial.print(dropped); Serial.println(" ===");
        }
        s = S_IDLE;
      } break;
    case S_FAULT:
      if (digitalRead(RESET_PIN) == LOW && digitalRead(STALL_PIN) == HIGH && digitalRead(JAM_PIN) == HIGH) {
        fault = false; digitalWrite(LED_PIN, LOW); setXY(0, 0); s = S_RECOVER;
      } break;
    case S_RECOVER:
      if (motionDone()) { Serial.println("[RECOVER] back to IDLE"); s = S_IDLE; } break;
  }
}

void setup() {
  Serial.begin(115200);
  uint8_t outs[] = {C_STEP, C_DIR, X_STEP, X_DIR, Y_STEP, Y_DIR, LED_PIN};
  for (uint8_t p : outs) pinMode(p, OUTPUT);
  pinMode(OBJ_PIN, INPUT_PULLUP); pinMode(STALL_PIN, INPUT_PULLUP);
  pinMode(JAM_PIN, INPUT_PULLUP); pinMode(RESET_PIN, INPUT_PULLUP);
  grip.attach(SERVO_PIN); grip.write(OPEN);
  attachInterrupt(digitalPinToInterrupt(OBJ_PIN), onObject, FALLING);
  lastFaultUs = micros();
  Serial.println("System ready");
}

void loop() {
  uint32_t now = micros();
  if (now - lastFaultUs >= 2000) {                 // 2 ms safety task
    uint32_t dt = now - lastFaultUs; if (dt > faultMaxUs) faultMaxUs = dt;
    lastFaultUs = now; faultCheck();
  }
  axisService(conv); axisService(ax); axisService(ay);   // step generation
#if AUTO_GEN
  if ((int32_t)(millis() - nextGenMs) >= 0) {      // random arrival simulator
    noInterrupts(); pushEvent(micros()); interrupts();
    nextGenMs = millis() + random(2000, 6000);
  }
#endif
  sequencer();
  // simulation speed-up venumna: delayMicroseconds illaama vidunga, loop fast-ah irukkum
}