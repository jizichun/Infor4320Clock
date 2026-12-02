#include <Arduino.h>

// Pico PHYSICAL pins 5, 6, 7
const uint8_t DATA_PIN  = 3;
const uint8_t LATCH_PIN = 4;
const uint8_t CLOCK_PIN = 5;

// Motor 1: QA-QD
// Motor 2: QE-QH
// Change signs if needed so both hands turn clockwise.
const int8_t DIRECTION[2] = {1, -1};

const uint16_t STEPS_PER_REV = 120;

// Motor 1: 30 seconds/revolution.
// Motor 2: 20 seconds/revolution.
const unsigned long REVOLUTION_US[2] = {
  30000000UL,
  20000000UL
};

const unsigned long RUN_DURATION_MS = 3000;
const unsigned long HOLD_DURATION_MS = 3000;

// Clockwise positions measured from 12 o'clock.
const uint16_t TARGETS[3] = {
  STEPS_PER_REV / 2,        // 6 o'clock: 60 steps
  STEPS_PER_REV * 3 / 4,    // 9 o'clock: 90 steps
  STEPS_PER_REV / 4         // 3 o'clock: 30 steps
};

const uint8_t SEQUENCE[4] = {
  0b0101,
  0b0110,
  0b1010,
  0b1001
};

enum DemoState {
  RUN_PATTERN,
  MOVE_TO_TARGET,
  HOLD_POSITION
};

DemoState state = RUN_PATTERN;

uint8_t phase[2] = {0, 0};
uint16_t position[2] = {0, 0};

uint8_t targetIndex = 0;
unsigned long stateStartedAt = 0;
unsigned long lastStepAt[2];
unsigned long stepInterval[2];

void writeMotorOutputs() {
  uint8_t outputs = SEQUENCE[phase[0]]
                  | (SEQUENCE[phase[1]] << 4);

  digitalWrite(LATCH_PIN, LOW);
  shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, outputs);
  digitalWrite(LATCH_PIN, HIGH);
}

void advanceMotor(uint8_t motor) {
  phase[motor] =
      (phase[motor] + DIRECTION[motor] + 4) % 4;

  // Counts clockwise hand movement.
  position[motor] = (position[motor] + 1) % STEPS_PER_REV;
}

void setup() {
  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  digitalWrite(DATA_PIN, LOW);
  digitalWrite(CLOCK_PIN, LOW);
  digitalWrite(LATCH_PIN, LOW);

  writeMotorOutputs();
  delay(1000);

  unsigned long now = micros();

  for (uint8_t motor = 0; motor < 2; motor++) {
    stepInterval[motor] = REVOLUTION_US[motor] / STEPS_PER_REV;
    lastStepAt[motor] = now;
  }

  stateStartedAt = millis();
}

void loop() {
  unsigned long nowMs = millis();
  unsigned long nowUs = micros();

  // Finish the clock-style movement segment.
  if (state == RUN_PATTERN &&
      nowMs - stateStartedAt >= RUN_DURATION_MS) {
    state = MOVE_TO_TARGET;
  }

  // Hold begins only after BOTH hands reach the target.
  if (state == MOVE_TO_TARGET &&
      position[0] == TARGETS[targetIndex] &&
      position[1] == TARGETS[targetIndex]) {
    state = HOLD_POSITION;
    stateStartedAt = nowMs;
  }

  if (state == HOLD_POSITION) {
    if (nowMs - stateStartedAt < HOLD_DURATION_MS) {
      return;
    }

    // Select the next target and resume the moving pattern.
    targetIndex = (targetIndex + 1) % 3;
    state = RUN_PATTERN;
    stateStartedAt = nowMs;

    // Restart timing so stopped motors do not rush to catch up.
    lastStepAt[0] = nowUs;
    lastStepAt[1] = nowUs;
  }

  bool outputsChanged = false;

  for (uint8_t motor = 0; motor < 2; motor++) {
    // A hand that reaches the target waits for the other hand.
    if (state == MOVE_TO_TARGET &&
        position[motor] == TARGETS[targetIndex]) {
      continue;
    }

    if (nowUs - lastStepAt[motor] >= stepInterval[motor]) {
      lastStepAt[motor] += stepInterval[motor];
      advanceMotor(motor);
      outputsChanged = true;
    }
  }

  if (outputsChanged) {
    writeMotorOutputs();
  }
}