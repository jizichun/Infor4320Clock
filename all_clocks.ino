#include <Arduino.h>

// Pico PHYSICAL pins 5, 6, 7
const uint8_t DATA_PIN  = 3;
const uint8_t LATCH_PIN = 4;
const uint8_t CLOCK_PIN = 5;

// WIRING: the 6 shift registers are daisy-chained.
//   LATCH and CLOCK: wired to all 6 boards.
//   DATA: Pico -> board 1 only. Then board 1's serial out (QH', pin 9 on a
//   74HC595) -> board 2's data in (SER, pin 14), board 2 -> board 3, and so on.
// If DATA goes straight to every board, all 6 clocks will make the same moves.

const uint8_t NUM_CLOCKS = 6;

// Clocks are numbered like this, looking at the front:
//   1 2
//   3 4
//   5 6
// For each clock, its place in the daisy chain (0 = board wired to the Pico).
// If the wrong clock moves during setup, change the numbers here.
const uint8_t CHAIN_PLACE[NUM_CLOCKS] = {
  0, 5,
  1, 4,
  2, 3
};

// Motor 1: QA-QD
// Motor 2: QE-QH
// Change signs if needed so both hands turn clockwise.
const int8_t DIRECTION[2] = {1, -1};

// Which motor drives which hand.
const uint8_t HOUR_HAND   = 0;  // Motor 1
const uint8_t MINUTE_HAND = 1;  // Motor 2

// The motor has 60 full steps per revolution. Half-stepping doubles that to 120,
// so one step is 3 degrees and 45 degrees is exactly 15 steps.
const int STEPS_PER_REV = 120;

// Speed: 20 seconds/revolution. Lower is faster.
const unsigned long REVOLUTION_US = 20000000UL;
// Hands move a full step (2 half-steps) at a time, so each move gets twice as long.
const unsigned long MOVE_INTERVAL_US = REVOLUTION_US / STEPS_PER_REV * 2;

const unsigned long HOLD_DURATION_MS = 3000;  // Pause on each number when counting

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

// Hand angles, in degrees clockwise from 12.
const int UP    = 0;
const int RIGHT = 90;
const int DOWN  = 180;
const int LEFT  = 270;
const int DIAG  = 225;  // Lower left: this clock is not part of the number

// {hour hand, minute hand} for each clock, laid out as on the wall.
const int DIGITS[10][NUM_CLOCKS][2] = {
  // 0
  { {RIGHT, DOWN},  {LEFT, DOWN},
    {UP, DOWN},     {UP, DOWN},
    {UP, RIGHT},    {UP, LEFT} },
  // 1
  { {DIAG, DIAG},   {DOWN, DOWN},
    {DIAG, DIAG},   {UP, DOWN},
    {DIAG, DIAG},   {UP, UP} },
  // 2
  { {RIGHT, RIGHT}, {LEFT, DOWN},
    {RIGHT, DOWN},  {UP, LEFT},
    {UP, RIGHT},    {LEFT, LEFT} },
  // 3
  { {RIGHT, RIGHT}, {LEFT, DOWN},
    {RIGHT, RIGHT}, {UP, LEFT},
    {RIGHT, RIGHT}, {UP, LEFT} },
  // 4
  { {DOWN, DOWN},   {DOWN, DOWN},
    {UP, RIGHT},    {UP, DOWN},
    {DIAG, DIAG},   {UP, UP} },
  // 5
  { {RIGHT, DOWN},  {LEFT, LEFT},
    {UP, RIGHT},    {LEFT, DOWN},
    {RIGHT, RIGHT}, {UP, LEFT} },
  // 6
  { {RIGHT, DOWN},  {LEFT, LEFT},
    {UP, DOWN},     {LEFT, DOWN},
    {UP, RIGHT},    {UP, LEFT} },
  // 7
  { {RIGHT, RIGHT}, {LEFT, DOWN},
    {DIAG, DIAG},   {UP, DOWN},
    {DIAG, DIAG},   {UP, UP} },
  // 8
  { {RIGHT, DOWN},  {LEFT, DOWN},
    {UP, RIGHT},    {UP, LEFT},
    {UP, RIGHT},    {UP, LEFT} },
  // 9
  { {RIGHT, DOWN},  {LEFT, DOWN},
    {UP, RIGHT},    {UP, DOWN},
    {DIAG, DIAG},   {UP, UP} }
};

// Both are indexed [clock][motor].
uint8_t phase[NUM_CLOCKS][2] = {};
int position[NUM_CLOCKS][2] = {};  // Clockwise steps from 12 o'clock (0 to 119)

// Counting: 1 = counting up, -1 = counting down, 0 = not counting.
int countDirection = 0;
int nextDigit = 0;
unsigned long lastShownAt = 0;

// Continuous movement: 1 = clockwise, -1 = counterclockwise.
const int HOUR_SPIN   = -1;
const int MINUTE_SPIN = 1;
bool spinning = false;
unsigned long lastSpinStepAt = 0;

// ---------------------------------------------------------------- Motor output

// Sends one byte to every board. The first byte sent ends up in the LAST board
// of the chain, so the boards are sent in reverse order.
void writeMotorOutputs() {
  uint8_t outputs[NUM_CLOCKS];
  for (uint8_t clock = 0; clock < NUM_CLOCKS; clock++) {
    outputs[CHAIN_PLACE[clock]] = SEQUENCE[phase[clock][0]]
                                | (SEQUENCE[phase[clock][1]] << 4);
  }

  digitalWrite(LATCH_PIN, LOW);
  for (int place = NUM_CLOCKS - 1; place >= 0; place--) {
    shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, outputs[place]);
  }
  digitalWrite(LATCH_PIN, HIGH);
}

// Turns all motor coils off so the hands can be moved by hand.
void releaseMotors() {
  digitalWrite(LATCH_PIN, LOW);
  for (uint8_t i = 0; i < NUM_CLOCKS; i++) {
    shiftOut(DATA_PIN, CLOCK_PIN, MSBFIRST, 0);
  }
  digitalWrite(LATCH_PIN, HIGH);
}

// -------------------------------------------------------------------- Movement

// Moves one hand by 1 or 2 half-steps. Positive = clockwise, negative = counterclockwise.
void advanceMotor(uint8_t clock, uint8_t motor, int steps) {
  phase[clock][motor] =
      (phase[clock][motor] + DIRECTION[motor] * steps + 8) % 8;
  position[clock][motor] =
      (position[clock][motor] + steps + STEPS_PER_REV) % STEPS_PER_REV;
}

// How far a hand should move next, so that it lands with BOTH coils powered.
// One coil alone is weaker and can make a motor skip. Half-steps are only used
// to get onto a two-coil position, or to finish on an in-between angle.
int nextMoveSize(uint8_t clock, uint8_t motor, int stepsLeft) {
  bool oneCoilOn = phase[clock][motor] % 2 == 1;
  return (oneCoilOn || stepsLeft == 1) ? 1 : 2;
}

// Moves all 12 hands at the same time, and returns when all have finished.
// Positive steps = clockwise, negative steps = counterclockwise.
void moveAllHands(int remaining[NUM_CLOCKS][2]) {
  unsigned long lastStepAt = micros();

  while (true) {
    bool moving = false;
    for (uint8_t clock = 0; clock < NUM_CLOCKS; clock++) {
      for (uint8_t motor = 0; motor < 2; motor++) {
        if (remaining[clock][motor] != 0) moving = true;
      }
    }
    if (!moving) return;

    while (micros() - lastStepAt < MOVE_INTERVAL_US) {}
    lastStepAt += MOVE_INTERVAL_US;

    for (uint8_t clock = 0; clock < NUM_CLOCKS; clock++) {
      for (uint8_t motor = 0; motor < 2; motor++) {
        if (remaining[clock][motor] == 0) continue;
        int clockwise = remaining[clock][motor] > 0 ? 1 : -1;
        int steps = clockwise * nextMoveSize(clock, motor, abs(remaining[clock][motor]));
        advanceMotor(clock, motor, steps);
        remaining[clock][motor] -= steps;
      }
    }
    writeMotorOutputs();
  }
}

// Moves one hand of one clock a single step.
void nudgeHand(uint8_t clock, uint8_t hand, int clockwise) {
  int steps[NUM_CLOCKS][2] = {};
  steps[clock][hand] = clockwise;
  moveAllHands(steps);
}

// Turns one motor a full clockwise turn by itself.
// The hand should stop exactly where it started. If it doesn't, it skipped.
void testMotor(uint8_t clock, uint8_t motor) {
  Serial.print("Testing clock ");
  Serial.print(clock + 1);
  Serial.println(motor == 0 ? " motor A" : " motor B");
  int steps[NUM_CLOCKS][2] = {};
  steps[clock][motor] = STEPS_PER_REV;
  moveAllHands(steps);
  Serial.println("Done. Is the hand back where it started?");
}

// Moves every clock straight from where it is now to the given angles.
// Hour hands turn counterclockwise, minute hands turn clockwise.
// Hands that are already in the right place stay still.
void moveToAngles(const int angles[NUM_CLOCKS][2]) {
  int steps[NUM_CLOCKS][2];

  for (uint8_t clock = 0; clock < NUM_CLOCKS; clock++) {
    int hourTarget = angles[clock][0] * STEPS_PER_REV / 360;
    int minuteTarget = angles[clock][1] * STEPS_PER_REV / 360;

    int hourSteps = hourTarget - position[clock][HOUR_HAND];
    if (hourSteps > 0) hourSteps -= STEPS_PER_REV;

    int minuteSteps = minuteTarget - position[clock][MINUTE_HAND];
    if (minuteSteps < 0) minuteSteps += STEPS_PER_REV;

    steps[clock][HOUR_HAND] = hourSteps;
    steps[clock][MINUTE_HAND] = minuteSteps;
  }

  moveAllHands(steps);
}

// Transitions from whatever is showing now to a digit (0 to 9).
void showDigit(int digit) {
  if (digit < 0 || digit > 9) return;
  Serial.print("Showing ");
  Serial.println(digit);
  moveToAngles(DIGITS[digit]);
}

// Points every hand at 12.
void goHome() {
  const int home[NUM_CLOCKS][2] = {};
  moveToAngles(home);
}

// ----------------------------------------------------------------------- Setup

// Gives you as long as you need to get all 12 hands onto 12.
// Nothing else happens until g is typed.
void fineTuneZero() {
  releaseMotors();
  while (Serial.available() > 0) Serial.read();  // Ignore anything typed earlier

  Serial.println("SETUP: point all the hands at 12.");
  Serial.println("The motors are off, so turn the hands by hand first.");
  Serial.println("Then type l to lock them (they may jump a little), and nudge:");
  Serial.println("  1-6 = choose a clock  (1 2 top, 3 4 middle, 5 6 bottom)");
  Serial.println("  h = hour clockwise    j = hour counterclockwise");
  Serial.println("  m = minute clockwise  n = minute counterclockwise");
  Serial.println("  l = lock all hands    r = release all hands");
  Serial.println("  a = test motor A (QA-QD)   b = test motor B (QE-QH), one full turn");
  Serial.println("  g = start");
  Serial.println("Clock 1 chosen");

  uint8_t clock = 0;
  bool done = false;

  while (!done) {
    if (Serial.available() == 0) continue;
    char key = Serial.read();

    if (key >= '1' && key <= '6') {
      clock = key - '1';
      Serial.print("Clock ");
      Serial.print(clock + 1);
      Serial.println(" chosen");
      continue;
    }

    switch (key) {
      case 'h': nudgeHand(clock, HOUR_HAND, 1);    break;
      case 'j': nudgeHand(clock, HOUR_HAND, -1);   break;
      case 'm': nudgeHand(clock, MINUTE_HAND, 1);  break;
      case 'n': nudgeHand(clock, MINUTE_HAND, -1); break;
      case 'a': testMotor(clock, 0); break;
      case 'b': testMotor(clock, 1); break;
      case 'l': writeMotorOutputs(); Serial.println("Locked");   break;
      case 'r': releaseMotors();     Serial.println("Released"); break;
      case 'g': done = true; break;
    }
  }

  // Wherever the hands are now counts as 12 o'clock.
  writeMotorOutputs();
  for (uint8_t i = 0; i < NUM_CLOCKS; i++) {
    position[i][HOUR_HAND] = 0;
    position[i][MINUTE_HAND] = 0;
  }
}

void printCommands() {
  Serial.println("Type a command:");
  Serial.println("  0-9 = show that number");
  Serial.println("  u = count up 0 to 9   d = count down 9 to 0");
  Serial.println("  c = move all clocks continuously");
  Serial.println("  s = stop              z = all hands to 12");
}

void setup() {
  pinMode(DATA_PIN, OUTPUT);
  pinMode(CLOCK_PIN, OUTPUT);
  pinMode(LATCH_PIN, OUTPUT);

  digitalWrite(DATA_PIN, LOW);
  digitalWrite(CLOCK_PIN, LOW);
  digitalWrite(LATCH_PIN, LOW);
  releaseMotors();

  Serial.begin(9600);
  while (!Serial) {}  // Wait for the Serial Monitor to be opened

  fineTuneZero();
  printCommands();
}

// ------------------------------------------------------------------- Main loop

// Keeps all 12 hands turning until another command is typed.
void startSpin() {
  countDirection = 0;
  spinning = true;
  lastSpinStepAt = micros();
  Serial.println("Moving continuously. Type s to stop.");
}

// Moves every hand whenever the next move is due.
void updateSpin() {
  if (!spinning) return;
  if (micros() - lastSpinStepAt < MOVE_INTERVAL_US) return;
  lastSpinStepAt += MOVE_INTERVAL_US;

  for (uint8_t clock = 0; clock < NUM_CLOCKS; clock++) {
    advanceMotor(clock, HOUR_HAND,
                 HOUR_SPIN * nextMoveSize(clock, HOUR_HAND, 2));
    advanceMotor(clock, MINUTE_HAND,
                 MINUTE_SPIN * nextMoveSize(clock, MINUTE_HAND, 2));
  }
  writeMotorOutputs();
}

void startCount(int firstDigit, int direction) {
  spinning = false;
  nextDigit = firstDigit;
  countDirection = direction;
  lastShownAt = millis() - HOLD_DURATION_MS;  // Show the first number right away
}

// Shows the next number of the count once the current one has been held.
void updateCount() {
  if (countDirection == 0) return;
  if (millis() - lastShownAt < HOLD_DURATION_MS) return;

  showDigit(nextDigit);
  lastShownAt = millis();

  nextDigit += countDirection;
  if (nextDigit < 0 || nextDigit > 9) {
    countDirection = 0;
    Serial.println("Count finished");
  }
}

void handleCommand(char key) {
  if (key >= '0' && key <= '9') {
    countDirection = 0;  // Typing a number stops any count or spin
    spinning = false;
    showDigit(key - '0');
    return;
  }

  switch (key) {
    case 'u': startCount(0, 1);  break;
    case 'd': startCount(9, -1); break;
    case 'c': startSpin(); break;
    case 's': countDirection = 0; spinning = false; Serial.println("Stopped"); break;
    case 'z': countDirection = 0; spinning = false; goHome(); break;
    case '\n':
    case '\r':
    case ' ': break;
    default: printCommands();
  }
}

// Anything typed while the hands are moving to a number is handled when the move
// finishes. Continuous movement responds right away.
void loop() {
  while (Serial.available() > 0) handleCommand(Serial.read());
  updateCount();
  updateSpin();
}
