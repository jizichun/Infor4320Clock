#include <Arduino.h>

// Pico PHYSICAL pins 5, 6, 7
const uint8_t DATA_PIN  = 3;
const uint8_t LATCH_PIN = 4;
const uint8_t CLOCK_PIN = 5;

// Motor 1: QA-QD
// Motor 2: QE-QH
// Change signs if needed so both hands turn clockwise.
const int8_t DIRECTION[2] = {1, -1};

// The motor has 60 full steps per revolution. Half-stepping doubles that to 120,
// so one step is 3 degrees and 45 degrees is exactly 15 steps.
const uint16_t STEPS_PER_REV = 120;

// Motor 1: 20 seconds/revolution.
// Motor 2: 20 seconds/revolution.
const unsigned long REVOLUTION_US[2] = {
  20000000UL,
  20000000UL
};

// Which motor drives which hand. Swap 0 and 1 if the wrong hand does the 360.
const uint8_t HOUR_HAND   = 0;  // Motor 1
const uint8_t MINUTE_HAND = 1;  // Motor 2

const int SETUP_SECONDS = 15;  // Time to set both hands to 12 by hand at startup
const unsigned long HOLD_DURATION_MS = 3000;  // Pause while showing a time
const unsigned long HOME_PAUSE_MS    = 1000;  // Pause at 12 o'clock

// Half-step sequence: the in-between steps power only one coil.
const uint8_t SEQUENCE[8] = {
  0b0101,
  0b0100,  // in-between
  0b0110,
  0b0010,  // in-between
  0b1010,
  0b1000,  // in-between
  0b1001,
  0b0001   // in-between
};

uint8_t phase[2] = {0, 0};

// Clockwise steps from 12 o'clock (0 to 119).
// Both hands must point at 12 when the Pico powers on.
int position[2] = {0, 0};

void writeMotorOutputs() {
  uint8_t outputs = SEQUENCE[phase[0]]
                  | (SEQUENCE[phase[1]] << 4);

  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, outputs);
  digitalWrite(LATCH_PIN, HIGH);
}

// Turns the motor coils off so the hands can be moved by hand.
void releaseMotors() {
  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, 0);
  digitalWrite(LATCH_PIN, HIGH);
}

// Gives you time to point both hands at 12, then locks them in place.
void waitForManualZero() {
  releaseMotors();
  Serial.println("Point both hands at 12. Seconds left:");

  for (int seconds = SETUP_SECONDS; seconds > 0; seconds--) {
    Serial.println(seconds);
    delay(1000);
  }

  writeMotorOutputs();  // Turn the coils back on
  Serial.println("Hands locked. Let go.");
  delay(2000);
}

// Moves one hand a single step. clockwise: 1 = clockwise, -1 = counterclockwise.
void advanceMotor(uint8_t motor, int clockwise) {
  phase[motor] = (phase[motor] + DIRECTION[motor] * clockwise + 8) % 8;
  position[motor] =
      (position[motor] + clockwise + STEPS_PER_REV) % STEPS_PER_REV;
}

// Moves both hands at the same time, and returns when both have finished.
// Positive steps = clockwise, negative steps = counterclockwise.
void moveHands(int hourSteps, int minuteSteps) {
  int remaining[2];
  remaining[HOUR_HAND] = hourSteps;
  remaining[MINUTE_HAND] = minuteSteps;

  unsigned long now = micros();
  unsigned long lastStepAt[2] = {now, now};

  while (remaining[0] != 0 || remaining[1] != 0) {
    now = micros();

    for (uint8_t motor = 0; motor < 2; motor++) {
      unsigned long stepInterval = REVOLUTION_US[motor] / STEPS_PER_REV;

      if (remaining[motor] != 0 && now - lastStepAt[motor] >= stepInterval) {
        int clockwise = remaining[motor] > 0 ? 1 : -1;
        lastStepAt[motor] += stepInterval;
        advanceMotor(motor, clockwise);
        remaining[motor] -= clockwise;
        writeMotorOutputs();
      }
    }
  }
}

// Nudges the hands onto 12 one step (3 degrees) at a time, using letters typed
// in the Serial Monitor. Skipped if no Serial Monitor is open.
void fineTuneZero() {
  if (!Serial) return;

  while (Serial.available() > 0) Serial.read();  // Ignore anything typed earlier

  Serial.println("Nudge the hands onto 12, then type g to start:");
  Serial.println("  h = hour clockwise    j = hour counterclockwise");
  Serial.println("  m = minute clockwise  n = minute counterclockwise");

  bool done = false;
  while (!done) {
    if (!Serial) break;  // Serial Monitor was closed
    if (Serial.available() == 0) continue;

    switch (Serial.read()) {
      case 'h': moveHands(1, 0);  break;
      case 'j': moveHands(-1, 0); break;
      case 'm': moveHands(0, 1);  break;
      case 'n': moveHands(0, -1); break;
      case 'g': done = true;      break;
    }
  }

  // Wherever the hands are now counts as 12 o'clock.
  position[HOUR_HAND] = 0;
  position[MINUTE_HAND] = 0;
}

// Turns both hands one full clockwise revolution at the same time.
// Each hand should finish exactly where it started.
void oneRevolution() {
  moveHands(STEPS_PER_REV, STEPS_PER_REV);
}

// Steps needed to get a hand back to 12 o'clock by the shortest way.
int stepsToHome(uint8_t motor) {
  if (position[motor] >= STEPS_PER_REV / 2) {
    return STEPS_PER_REV - position[motor];  // Clockwise
  }
  return -position[motor];                   // Counterclockwise
}

void goHome() {
  moveHands(stepsToHome(HOUR_HAND), stepsToHome(MINUTE_HAND));
}

// Resets to 12, then points each hand at an angle, measured clockwise from 12
// (0 to 359). Angles should be multiples of 3, because one step is 3 degrees.
// Hour hand turns counterclockwise, minute hand turns clockwise.
void showAngles(int hourAngle, int minuteAngle) {
  int hourTarget = hourAngle * STEPS_PER_REV / 360;
  int minuteTarget = minuteAngle * STEPS_PER_REV / 360;

  // Minute hand: clockwise. Make a full turn if the target is 12.
  int minuteSteps = minuteTarget == 0 ? STEPS_PER_REV : minuteTarget;

  // Hour hand: counterclockwise (negative), around to the target.
  int hourSteps = hourTarget - STEPS_PER_REV;

  goHome();
  delay(HOME_PAUSE_MS);

  moveHands(hourSteps, minuteSteps);
  delay(HOLD_DURATION_MS);
}

// Shows a time such as "3:30". The hour hand points straight at the hour.
void showTime(const char* time) {
  int hour, minute;
  if (sscanf(time, "%d:%d", &hour, &minute) != 2 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59) {
    Serial.println("Invalid time. Use a format like 6:35");
    return;
  }

  // 8:40 is the diagonal position: both hands point to the lower left.
  if (hour == 8 && minute == 40) {
    showAngles(225, 225);
    return;
  }

  showAngles((hour % 12) * 30, minute * 6);
}

void setup() {
  Serial.begin(9600);
  while (!Serial && millis() < 5000) {}  // Wait up to 5 s for the Serial Monitor

  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  digitalWrite(DATA_PIN, LOW);
  digitalWrite(CLOCK_PIN, LOW);
  digitalWrite(LATCH_PIN, LOW);

  waitForManualZero();
  fineTuneZero();
}

const char* const TIMES[] = {
  "12:00", "3:00", "3:15", "3:30", "6:00",
  "6:30", "8:40", "9:00", "9:30", "9:45"
};

void loop() {
  Serial.println("START");

  for (const char* time : TIMES) {
    Serial.println(time);
    showTime(time);
  }
}
