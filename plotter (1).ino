#include <AccelStepper.h>
#include <EEPROM.h>

// Pin order for 28BYJ-48 + ULN2003 is IN1, IN3, IN2, IN4
AccelStepper stepperX(AccelStepper::FULL4WIRE, 4, 6, 5, 7);
AccelStepper stepperY(AccelStepper::FULL4WIRE, 8, 10, 9, 11);
AccelStepper stepperPen(AccelStepper::FULL4WIRE, 2, 12, 3, 13);

// ---- Tuning ----------------------------------------------------------
// Make a value NEGATIVE to reverse that axis (fixes "wrong direction").
const float STEPS_PER_MM_X = 50.0;
const float STEPS_PER_MM_Y = 50.0;

const long  PEN_UP_STEPS     = -250;  // how far to LIFT from the drawing position (0). Flip sign if it lifts the wrong way, shrink if it lifts too far
const unsigned PEN_SETTLE_MS = 50;    // wait after pen lowers
const bool  RELEASE_PEN_WHEN_DOWN = false; // true = de-energize pen coils while drawing (less heat, pen just rests)

const float MAX_SPEED     = 300.0;    // steps/s hard cap
const float RAPID_SPEED   = 250.0;    // G0 speed, steps/s
const float DEFAULT_FEED  = 200.0;    // G1/jog speed until an F word is seen

const float HALF_TRAVEL_X_MM    = 27.0;   // safe distance from zero in X (measured: ~60 mm total)
const float HALF_TRAVEL_Y_MM    = 38.0;   // safe distance from zero in Y (measured: ~80 mm total)
const float BOOT_HALF_TRAVEL_MM = 200.0;  // limit before H (whole rack, be careful)
// ----------------------------------------------------------------------

float feedSteps = DEFAULT_FEED;
long limitX, limitY;   // +/- step limits around current zero
bool penIsDown = true;   // position 0 = pen resting in drawing position at boot
// Reads the Nano's own supply voltage (mV) with no extra parts.
long readVccmV() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(3);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  return 1125300L / ADC;
}

char buf[64];
byte n = 0;

void setLimits(float halfXmm, float halfYmm) {
  limitX = lround(halfXmm * fabs(STEPS_PER_MM_X));
  limitY = lround(halfYmm * fabs(STEPS_PER_MM_Y));
}

// Coordinated straight line at constant speed: both axes finish together,
// no acceleration ramps (ramps per tiny segment cause the stop-and-go blips).
void moveLine(long tx, long ty, float speed) {
  long cx = tx, cy = ty;
  tx = constrain(tx, -limitX, limitX);
  ty = constrain(ty, -limitY, limitY);
  if (tx != cx || ty != cy) Serial.println(F("warn: clamped to limit"));

  long dx = tx - stepperX.currentPosition();
  long dy = ty - stepperY.currentPosition();
  long m = max(labs(dx), labs(dy));
  if (m == 0) return;

  speed = constrain(speed, 20.0, MAX_SPEED);
  stepperX.setSpeed(speed * (float)dx / (float)m);
  stepperY.setSpeed(speed * (float)dy / (float)m);

  while (stepperX.currentPosition() != tx || stepperY.currentPosition() != ty) {
    if (stepperX.currentPosition() != tx) stepperX.runSpeed();
    if (stepperY.currentPosition() != ty) stepperY.runSpeed();
  }
}

void penMove(bool down) {
  if (down == penIsDown) return;
  stepperPen.moveTo(down ? 0 : PEN_UP_STEPS);
  while (stepperPen.distanceToGo() != 0) stepperPen.run();
  penIsDown = down;
  EEPROM.update(0, down ? 0 : 1);   // remember: 1 = pen is up
  if (down) {
    delay(PEN_SETTLE_MS);
    if (RELEASE_PEN_WHEN_DOWN) stepperPen.disableOutputs();
  }
}

bool getWord(const char *s, char letter, float &v) {
  const char *p = strchr(s, letter);
  if (!p) return false;
  v = atof(p + 1);
  return true;
}

void handle(char *s) {
  // uppercase + strip comments
  for (char *p = s; *p; p++) {
    if (*p == ';' || *p == '(') { *p = 0; break; }
    if (*p >= 'a' && *p <= 'z') *p -= 32;
  }
  while (*s == ' ') s++;
  if (!*s) return;

  long cx = stepperX.currentPosition();
  long cy = stepperY.currentPosition();

  // Pen state commands: PD = pen is touching the paper right now, PU = pen is lifted right now
  if (s[0] == 'P' && (s[1] == 'D' || s[1] == 'U')) {
    bool up = (s[1] == 'U');
    stepperPen.setCurrentPosition(up ? PEN_UP_STEPS : 0);
    penIsDown = !up;
    EEPROM.update(0, up ? 1 : 0);
    Serial.println(up ? F("Pen state: UP") : F("Pen state: DOWN"));
    return;
  }

  // Status: '?' prints position and supply voltage
  if (s[0] == '?' || s[0] == 'V') {
    Serial.print(F("X=")); Serial.print(cx / STEPS_PER_MM_X, 1);
    Serial.print(F(" Y=")); Serial.print(cy / STEPS_PER_MM_Y, 1);
    Serial.print(F(" mm  Vcc=")); Serial.print(readVccmV() / 1000.0, 2);
    Serial.println(F(" V"));
    return;
  }

  // Jog (relative, mm)
  if (s[0] == 'J' && (s[1] == 'X' || s[1] == 'Y')) {
    float d = atof(s + 2);
    if (s[1] == 'X') moveLine(cx + lround(d * STEPS_PER_MM_X), cy, DEFAULT_FEED);
    else             moveLine(cx, cy + lround(d * STEPS_PER_MM_Y), DEFAULT_FEED);
    return;
  }

  // Set zero here + enable safe limits
  if (s[0] == 'H' || (s[0] == 'G' && atoi(s + 1) == 92)) {
    stepperX.setCurrentPosition(0);
    stepperY.setCurrentPosition(0);
    setLimits(HALF_TRAVEL_X_MM, HALF_TRAVEL_Y_MM);
    Serial.println(F("Zero set. Limits active: X +/-27mm, Y +/-38mm."));
    return;
  }

  // Go to zero ("M" alone or G28)
  if ((s[0] == 'M' && s[1] == 0) || (s[0] == 'G' && atoi(s + 1) == 28)) {
    penMove(false);
    moveLine(0, 0, RAPID_SPEED);
    return;
  }

  // M codes
  if (s[0] == 'M') {
    int m = atoi(s + 1);
    if (m == 3) penMove(true);
    else if (m == 5 || m == 2 || m == 30) penMove(false);
    return;
  }

  // G0 / G1
  if (s[0] == 'G') {
    int g = atoi(s + 1);
    if (g != 0 && g != 1) return;   // G21, G90, G4... ignored

    float v;
    if (getWord(s, 'F', v)) feedSteps = constrain(v / 60.0 * fabs(STEPS_PER_MM_X), 20.0, MAX_SPEED);

    // Z handled FIRST, and the XY move is NOT skipped
    if (getWord(s, 'Z', v)) penMove(v <= 0);

    long tx = cx, ty = cy;
    if (getWord(s, 'X', v)) tx = lround(v * STEPS_PER_MM_X);
    if (getWord(s, 'Y', v)) ty = lround(v * STEPS_PER_MM_Y);
    moveLine(tx, ty, g == 0 ? RAPID_SPEED : feedSteps);
  }
}

void setup() {
  Serial.begin(115200);
  if (EEPROM.read(0) == 1) {            // pen was left lifted: remember that
    stepperPen.setCurrentPosition(PEN_UP_STEPS);
    penIsDown = false;
  }
  stepperPen.setMaxSpeed(300.0);
  stepperPen.setAcceleration(300.0);
  stepperX.setMaxSpeed(MAX_SPEED);
  stepperY.setMaxSpeed(MAX_SPEED);
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  setLimits(BOOT_HALF_TRAVEL_MM, BOOT_HALF_TRAVEL_MM);
  Serial.println(F("Plotter Ready"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) {
        buf[n] = 0;
        n = 0;
        handle(buf);
        long v = readVccmV();   // power sag check while coils are energized
        if (v < 3500) { Serial.print(F("warn: low voltage ")); Serial.print(v / 1000.0, 2); Serial.println(F(" V")); }
        Serial.println(F("ok"));
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
  }
}
