/* ============================================================================
 *  ARDUINO UNO QUADRUPED "ROBOT DOG"  -  HC-05 Bluetooth version
 *  ----------------------------------------------------------------------------
 *  Uno / Nano (ATmega328P) + HC-05 + 4 servos + HC-SR04.
 *  (Uno and Nano share the same ATmega328P pinout, so this sketch runs
 *   unmodified on either board.)
 *
 *  BLUETOOTH: HC-05 on the Uno's HARDWARE SERIAL (pins 0=RX, 1=TX).
 *    -> HC-05 default data-mode baud is 9600. Serial.begin(9600) below.
 *    -> You MUST unplug the wire on pin 0 (RX) before every code upload,
 *       or the upload will fail.
 *    -> Wire: HC-05 TX -> Uno RX(D0)
 *             HC-05 RX -> Uno TX(D1) THROUGH A DIVIDER (1k + 2k) - the HC-05
 *             RX pin is 3.3V logic and not 5V tolerant.
 *    -> To free the USB port for uploads/debug instead, see the SoftwareSerial
 *       note at the top of the LINK section.
 *
 *  PINS:
 *    FL servo = D6    FR servo = D5
 *    BL servo = D10   BR servo = D9
 *    HC-SR04 TRIG = D4    ECHO = D2 (interrupt-capable -> non-blocking ranging)
 *
 *  POWER: servos need a SEPARATE 5-6V supply (>=3A) with COMMON GROUND, plus a
 *  1000uF cap across the servo rail. Do NOT power servos from the Uno 5V pin.
 *
 *  Library: Servo (built into the Arduino IDE)
 * ========================================================================== */

#include <Servo.h>

// ----------------------------------------------------- BLUETOOTH LINK SELECT
// Current wiring: HC-05 on hardware Serial (pins 0/1). 'BT' is an alias so the
// rest of the code doesn't care which UART it is.
#define BT Serial
#define BT_BAUD 9600
//
// To switch to SoftwareSerial (recommended - keeps USB free for uploads):
//   1) Move HC-05 to D7(RX)/D8(TX)
//   2) Replace the two lines above with:
//        #include <SoftwareSerial.h>
//        SoftwareSerial BT(7, 8);
//        #define BT_BAUD 9600
//   3) In setup(), keep BT.begin(BT_BAUD);

// ------------------------------------------------------------------ PIN MAP
#define PIN_FL     6
#define PIN_FR     5
#define PIN_BL     10
#define PIN_BR   9
#define PIN_TRIG  4
#define PIN_ECHO  2     // must be 2 or 3 on the Uno/Nano for attachInterrupt

#define FL 0
#define FR 1
#define BL 2
#define BR 3
#define NUM_LEGS 4

Servo     legServo[NUM_LEGS];
const int legPin[NUM_LEGS] = { PIN_FL, PIN_FR, PIN_BL, PIN_BR };

// ------------------------------------------------------- GEOMETRY / TUNING
#define NEUTRAL   90
#define SWING     25
#define LEG_MIN   45
#define LEG_MAX  135

// Per-leg mounting mirror (+1/-1). Flip a sign if a leg swings the wrong way.
const int legDir[NUM_LEGS] = { +1, -1, +1, -1 };   // FL, FR, BL, BR

#define SIT_FOLD   35
#define WAVE_AMP   40
#define DANCE_AMP  35

// ----------------------------------------------------------- MOTION TIMING
#define SERVO_UPDATE_MS  15
#define SERVO_STEP        4
#define GAIT_PHASE_MS   300
#define WAVE_PHASE_MS   250
#define DANCE_PHASE_MS  220
#define WAVE_CYCLES   6
#define DANCE_CYCLES  8

// -------------------------------------------------------------- ULTRASONIC
#define OBSTACLE_CM        15
#define OBSTACLE_CONFIRM    2
#define DIST_INTERVAL_MS   60
#define ECHO_TIMEOUT_US 25000
#define ECHO_WAIT_MS       40

// -------------------------------------------------------------------- STATE
enum Mode   { MANUAL, AUTONOMOUS };
enum Action { ACT_STAND, ACT_FORWARD, ACT_BACKWARD, ACT_LEFT, ACT_RIGHT,
              ACT_SIT, ACT_WAVE, ACT_DANCE };

Mode   mode   = MANUAL;
Action action = ACT_STAND;

float curAngle[NUM_LEGS];
int   tgtAngle[NUM_LEGS];

int           phase      = 0;
unsigned long phaseStart = 0;
int           cycleCount = 0;

unsigned long lastServoUpdate = 0;
long          distanceCm      = 999;
int           obstacleHits    = 0;

// ultrasonic (interrupt-driven)
volatile unsigned long echoStart = 0;
volatile unsigned long echoEnd   = 0;
volatile bool          echoReady = false;
unsigned long lastPing    = 0;
bool          waitingEcho = false;

// ----------------------------------------------------- forward declarations
void setupServos();
void updateServos();
void serviceUltrasonic();
void updateObstacleFilter();
void triggerPing();
void setLeg(int i, int angle);
int  clampAngle(int a);
int  fwdAngle(int i);
int  bwdAngle(int i);
void stand();
void gaitForward();
void gaitBackward();
void turnLeft();
void turnRight();
void doSit();
void doWave();
void doDance();
void runMotion();
void startAction(Action a);
void finishPreset();
void handleCommand(char c);
void notify(const char* msg);

// Echo edge interrupt (no IRAM_ATTR on AVR)
void echoISR() {
  if (digitalRead(PIN_ECHO)) echoStart = micros();
  else { echoEnd = micros(); echoReady = true; }
}

// ============================================================================
//  SETUP
// ============================================================================
void setup() {
  BT.begin(BT_BAUD);

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoISR, CHANGE);

  setupServos();

  notify("RobotDog (Uno) ready. MODE: MANUAL");
}

// ============================================================================
//  MAIN LOOP
// ============================================================================
void loop() {
  if (BT.available()) {
    char c = BT.read();
    if (c != '\n' && c != '\r') handleCommand(c);
  }

  serviceUltrasonic();

  if (mode == MANUAL && action == ACT_FORWARD && obstacleHits >= OBSTACLE_CONFIRM) {
    startAction(ACT_STAND);
    notify("OBSTACLE");
  }

  runMotion();
  updateServos();
}

// ============================================================================
//  SERVOS
// ============================================================================
void setupServos() {
  for (int i = 0; i < NUM_LEGS; i++) {
    legServo[i].attach(legPin[i], 500, 2400);
    curAngle[i] = NEUTRAL;
    tgtAngle[i] = NEUTRAL;
    legServo[i].write(NEUTRAL);
  }
  lastServoUpdate = millis();
}

int clampAngle(int a) {
  if (a < LEG_MIN) return LEG_MIN;
  if (a > LEG_MAX) return LEG_MAX;
  return a;
}

void setLeg(int i, int angle) { tgtAngle[i] = clampAngle(angle); }

int fwdAngle(int i) { return NEUTRAL + legDir[i] * SWING; }
int bwdAngle(int i) { return NEUTRAL - legDir[i] * SWING; }

void updateServos() {
  if (millis() - lastServoUpdate < SERVO_UPDATE_MS) return;
  lastServoUpdate = millis();

  for (int i = 0; i < NUM_LEGS; i++) {
    if (curAngle[i] < tgtAngle[i]) {
      curAngle[i] += SERVO_STEP;
      if (curAngle[i] > tgtAngle[i]) curAngle[i] = tgtAngle[i];
    } else if (curAngle[i] > tgtAngle[i]) {
      curAngle[i] -= SERVO_STEP;
      if (curAngle[i] < tgtAngle[i]) curAngle[i] = tgtAngle[i];
    }
    legServo[i].write((int)curAngle[i]);
  }
}

// ============================================================================
//  ULTRASONIC  (interrupt-driven, non-blocking)
// ============================================================================
void triggerPing() {
  echoReady = false;
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
}

void serviceUltrasonic() {
  unsigned long now = millis();

  if (!waitingEcho && now - lastPing >= DIST_INTERVAL_MS) {
    lastPing    = now;
    waitingEcho = true;
    triggerPing();
  }

  if (waitingEcho && echoReady) {
    waitingEcho = false;
    unsigned long dur = echoEnd - echoStart;
    if (dur == 0 || dur > ECHO_TIMEOUT_US) distanceCm = 999;
    else                                   distanceCm = (long)(dur / 58);
    updateObstacleFilter();
  }

  if (waitingEcho && now - lastPing > ECHO_WAIT_MS) {
    waitingEcho = false;
    distanceCm  = 999;
    updateObstacleFilter();
  }
}

void updateObstacleFilter() {
  if (distanceCm < OBSTACLE_CM) {
    if (obstacleHits < OBSTACLE_CONFIRM) obstacleHits++;
  } else {
    obstacleHits = 0;
  }
}

// ============================================================================
//  GAITS
// ============================================================================
void stand() {
  for (int i = 0; i < NUM_LEGS; i++) setLeg(i, NEUTRAL);
}

void gaitForward() {
  if (phase == 0) {
    setLeg(FL, fwdAngle(FL)); setLeg(BR, fwdAngle(BR));
    setLeg(FR, bwdAngle(FR)); setLeg(BL, bwdAngle(BL));
  } else {
    setLeg(FL, bwdAngle(FL)); setLeg(BR, bwdAngle(BR));
    setLeg(FR, fwdAngle(FR)); setLeg(BL, fwdAngle(BL));
  }
}

void gaitBackward() {
  if (phase == 0) {
    setLeg(FL, bwdAngle(FL)); setLeg(BR, bwdAngle(BR));
    setLeg(FR, fwdAngle(FR)); setLeg(BL, fwdAngle(BL));
  } else {
    setLeg(FL, fwdAngle(FL)); setLeg(BR, fwdAngle(BR));
    setLeg(FR, bwdAngle(FR)); setLeg(BL, bwdAngle(BL));
  }
}

void turnLeft() {
  if (phase == 0) {
    setLeg(FR, fwdAngle(FR)); setLeg(BR, fwdAngle(BR));
    setLeg(FL, bwdAngle(FL)); setLeg(BL, bwdAngle(BL));
  } else {
    setLeg(FR, bwdAngle(FR)); setLeg(BR, bwdAngle(BR));
    setLeg(FL, fwdAngle(FL)); setLeg(BL, fwdAngle(BL));
  }
}

void turnRight() {
  if (phase == 0) {
    setLeg(FL, fwdAngle(FL)); setLeg(BL, fwdAngle(BL));
    setLeg(FR, bwdAngle(FR)); setLeg(BR, bwdAngle(BR));
  } else {
    setLeg(FL, bwdAngle(FL)); setLeg(BL, bwdAngle(BL));
    setLeg(FR, fwdAngle(FR)); setLeg(BR, fwdAngle(BR));
  }
}

// ============================================================================
//  PRESETS
// ============================================================================
void doSit() {
  setLeg(FL, NEUTRAL);
  setLeg(FR, NEUTRAL);
  setLeg(BL, NEUTRAL - legDir[BL] * SIT_FOLD);
  setLeg(BR, NEUTRAL - legDir[BR] * SIT_FOLD);
}

void doWave() {
  setLeg(FL, NEUTRAL);
  setLeg(BL, NEUTRAL);
  setLeg(BR, NEUTRAL);
  if (phase == 0) setLeg(FR, NEUTRAL + WAVE_AMP);
  else            setLeg(FR, NEUTRAL - WAVE_AMP);
}

void doDance() {
  if (phase == 0) {
    setLeg(FL, NEUTRAL + DANCE_AMP); setLeg(BR, NEUTRAL + DANCE_AMP);
    setLeg(FR, NEUTRAL - DANCE_AMP); setLeg(BL, NEUTRAL - DANCE_AMP);
  } else {
    setLeg(FL, NEUTRAL - DANCE_AMP); setLeg(BR, NEUTRAL - DANCE_AMP);
    setLeg(FR, NEUTRAL + DANCE_AMP); setLeg(BL, NEUTRAL + DANCE_AMP);
  }
}

// ============================================================================
//  MOTION ENGINE
// ============================================================================
void runMotion() {
  if (action == ACT_STAND) { stand(); return; }
  if (action == ACT_SIT)   { doSit(); return; }

  unsigned long phaseLen;
  switch (action) {
    case ACT_WAVE:  phaseLen = WAVE_PHASE_MS;  break;
    case ACT_DANCE: phaseLen = DANCE_PHASE_MS; break;
    default:        phaseLen = GAIT_PHASE_MS;  break;
  }

  if (millis() - phaseStart >= phaseLen) {
    phaseStart = millis();
    phase ^= 1;
    if (phase == 0) cycleCount++;

    if (action == ACT_WAVE  && cycleCount >= WAVE_CYCLES)  { finishPreset(); return; }
    if (action == ACT_DANCE && cycleCount >= DANCE_CYCLES) { finishPreset(); return; }
  }

  switch (action) {
    case ACT_FORWARD:  gaitForward();  break;
    case ACT_BACKWARD: gaitBackward(); break;
    case ACT_LEFT:     turnLeft();     break;
    case ACT_RIGHT:    turnRight();    break;
    case ACT_WAVE:     doWave();       break;
    case ACT_DANCE:    doDance();      break;
    default: break;
  }
}

void startAction(Action a) {
  action     = a;
  phase      = 0;
  cycleCount = 0;
  phaseStart = millis();
}

void finishPreset() {
  startAction(ACT_STAND);
  stand();
  notify("PRESET DONE");
}

// ============================================================================
//  COMMANDS
// ============================================================================
void handleCommand(char c) {
  if (c >= 'a' && c <= 'z') c -= 32;

  if (c == 'M') {
    mode = (mode == MANUAL) ? AUTONOMOUS : MANUAL;
    startAction(ACT_STAND);
    notify(mode == MANUAL ? "MODE: MANUAL" : "MODE: AUTONOMOUS");
    return;
  }

  if (mode == MANUAL) {
    switch (c) {
      case 'F': startAction(ACT_FORWARD);  notify("FORWARD");  break;
      case 'B': startAction(ACT_BACKWARD); notify("BACKWARD"); break;
      case 'L': startAction(ACT_LEFT);     notify("LEFT");     break;
      case 'R': startAction(ACT_RIGHT);    notify("RIGHT");    break;
      case 'S': startAction(ACT_STAND);    notify("STOP");     break;
      default:  notify("? (manual: F B L R S, M)");            break;
    }
  } else {
    switch (c) {
      case '1': startAction(ACT_SIT);   notify("SIT");   break;
      case '2': startAction(ACT_WAVE);  notify("WAVE");  break;
      case '3': startAction(ACT_DANCE); notify("DANCE"); break;
      case 'S': startAction(ACT_STAND); notify("STAND"); break;
      default:  notify("? (auto: 1 sit, 2 wave, 3 dance, M)"); break;
    }
  }
}

void notify(const char* msg) {
  BT.println(msg);
}
