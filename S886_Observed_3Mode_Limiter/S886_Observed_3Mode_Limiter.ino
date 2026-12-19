/*
  S886 3-mode experimental throttle-only limiter (ATmega328P).
  D0/D1 display, D8/D9 controller, 9600 baud, no USB-TTL during test.
  Based on captured 20/14-byte XOR frames, 10.0-inch wheel setting.
  Speed period interpretation is a FOCAN candidate; verify on a test rig.
  Actively forwards filtered frames. No brake, cruise or P08 edits. PI control with anti-windup and a hard cut.
  Bench test only. No independent torque-off; not a road-safe controller.
*/
#include <AltSoftSerial.h>
#include <string.h>

AltSoftSerial controller;

const uint8_t LED = 13;
const uint32_t TIMEOUT_MS = 350;
const float LIMIT[4] = {0, 5.0f, 15.0f, 20.0f};
// A modest margin keeps the controller away from the hard cutoff.
const float SETPOINT[4] = {0, 4.7f, 14.4f, 19.3f};
const uint16_t MAX_GAS[4] = {0, 300, 700, 1000};

// Raw throttle counts per km/h, per km/h-second, and per second.
// Initial bench tuning; not validated gains for the physical motor.
const float KP[4] = {0, 65.0f, 60.0f, 60.0f};
const float KI[4] = {0, 25.0f, 30.0f, 30.0f};
const float RISE_RATE[4] = {0, 60.0f, 110.0f, 150.0f};

uint8_t checksum(const uint8_t *p, uint8_t n) {
  uint8_t x = 0;
  for (uint8_t i = 0; i < n; i++) x ^= p[i];
  return x;
}

uint16_t be16(const uint8_t *p) {
  return (uint16_t(p[0]) << 8) | p[1];
}

struct Parser {
  uint8_t id, len, used = 0;
  uint8_t bytes[20] = {};
  uint32_t last = 0;
  bool bad = false;

  Parser(uint8_t i, uint8_t n) : id(i), len(n) {}

  bool push(uint8_t b, uint32_t now) {
    bad = false;
    if (used && uint32_t(now - last) > 40) {
      used = 0;
      bad = true;
    }
    last = now;
    bytes[used++] = b;

    while (used) {
      if (bytes[0] == id &&
          (used < 2 || bytes[1] == len) &&
          (used < 3 || bytes[2] == 1)) {

        if (used < len) return false;

        if (checksum(bytes, len - 1) == bytes[len - 1]) {
          used = 0;
          return true;
        }
      }

      --used;
      memmove(bytes, bytes + 1, used);
      bad = true;
    }

    return false;
  }
};

Parser displayRx(1, 20), motorRx(2, 14);

bool armed = false;
bool feedbackValid = false;
bool displaySeen = false;

uint8_t lastMode = 255;
uint16_t periodMs = 0;
uint32_t lastFeedback = 0, lastDisplay = 0;
uint32_t feedbackSeq = 0, piSeq = 0, piTime = 0;

float rawSpeed = 0, filteredSpeed = 0;
float integral = 0, previousOutput = 0;

float clampValue(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

bool fresh(uint32_t now) {
  return feedbackValid &&
         uint32_t(now - lastFeedback) <= TIMEOUT_MS;
}

void resetPI() {
  integral = 0;
  previousOutput = 0;
  piSeq = feedbackSeq;
  piTime = lastFeedback;
}

void disarm() {
  armed = false;
  resetPI();
}

void acceptFeedback(uint16_t period, uint32_t now) {
  bool wasFresh = fresh(now);
  uint32_t elapsed = now - lastFeedback;
  periodMs = period;

  feedbackValid = period > 0 && period <= 31456;

  if (!feedbackValid) {
    disarm();
    return;
  }

  // Candidate speed formula for the captured 10.0-inch wheel setting.
  rawSpeed = 2872.7f / period;

  if (!wasFresh) {
    filteredSpeed = rawSpeed;
  } else {
    float alpha = float(elapsed) / (120.0f + float(elapsed));
    filteredSpeed += alpha * (rawSpeed - filteredSpeed);
  }

  lastFeedback = now;
  ++feedbackSeq;
}

uint16_t speedPI(uint16_t input, uint8_t mode) {
  if (input == 0) {
    resetPI();
    return 0;
  }

  bool newFeedback = feedbackSeq != piSeq;
  float dt = 0;

  if (newFeedback) {
    uint32_t elapsed = lastFeedback - piTime;
    if (elapsed > 200) elapsed = 200;
    dt = float(elapsed) * 0.001f;
    piSeq = feedbackSeq;
    piTime = lastFeedback;
  }

  // Never sustain positive throttle above the hard speed limit.
  // Gradually discharge the integral during an overspeed episode.
  if (rawSpeed >= LIMIT[mode]) {
    integral *= clampValue(1.0f - 3.0f * dt, 0, 1);
    previousOutput = 0;
    return 0;
  }

  // Input is always the upper bound; release/reduction wins immediately.
  integral = clampValue(integral, 0, float(input));

  // Blend raw and filtered speed to reduce noise without excessive lag.
  float measured = 0.7f * rawSpeed + 0.3f * filteredSpeed;
  float error = SETPOINT[mode] - measured;
  float pTerm = KP[mode] * error;

  // Allow increases only with fresh new feedback.
  float upper = clampValue(previousOutput + RISE_RATE[mode] * dt,
                           0, float(input));

  // Conditional integration: no wind-up against rider input or slew limit.
  if (newFeedback) {
    if (error < 0) {
      integral += KI[mode] * error * dt;
    } else {
      float space = upper - (pTerm + integral);
      if (space > 0) {
        float inc = KI[mode] * error * dt;
        integral += inc < space ? inc : space;
      }
    }
  }

  integral = clampValue(integral, 0, float(input));
  float target = clampValue(pTerm + integral, 0, upper);
  previousOutput = target;
  return uint16_t(target);
}

uint8_t modeOf(uint8_t b) {
  switch (b & 15) {
    case 0x00: return 0;
    case 0x05: return 1;
    case 0x0A: return 2;
    case 0x0F: return 3;
    default: return 255;
  }
}

void filterFrame(uint8_t *p, uint32_t now) {
  uint8_t mode = modeOf(p[4]);
  uint16_t input = be16(p + 16);
  uint16_t output = 0;

  // Never authorize an unknown gear, wheel size or throttle encoding.
  bool layoutOK = mode <= 3 && be16(p + 7) == 100 &&
                  input <= 1000;

  if (layoutOK && input > MAX_GAS[mode]) layoutOK = false;

  if (!layoutOK || !fresh(now) || mode != lastMode ||
      !displaySeen || uint32_t(now - lastDisplay) > TIMEOUT_MS) {
    disarm();
  }

  lastMode = mode;
  displaySeen = true;
  lastDisplay = now;

  // Require neutral throttle after startup, a mode change or lost feedback.
  if (layoutOK && mode != 0 && fresh(now) && input == 0) {
    armed = true;
  }
  if (mode == 0) disarm();

  if (armed && layoutOK && fresh(now) && mode != 0) {
    output = speedPI(input, mode);
  } else {
    resetPI();
  }

  // Only throttle and its XOR checksum are modified.
  p[16] = uint8_t(output >> 8);
  p[17] = uint8_t(output);
  p[19] = checksum(p, 19);
}

void setup() {
  Serial.begin(9600);
  controller.begin(9600);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, HIGH);
}

void loop() {
  uint32_t now = millis();

  if (!fresh(now) || !displaySeen ||
      uint32_t(now - lastDisplay) > TIMEOUT_MS) disarm();

  if (controller.overflow()) {
    feedbackValid = false;
    disarm();
  }

  // Controller -> display: forward every raw byte, unchanged.
  if (controller.available() > 0 && Serial.availableForWrite() > 0) {
    int b = controller.read();
    if (b >= 0) {
      Serial.write(uint8_t(b));
      bool complete = motorRx.push(uint8_t(b), millis());

      if (motorRx.bad) {
        feedbackValid = false;
        disarm();
      }

      if (complete) {
        acceptFeedback(be16(motorRx.bytes + 8) & 0x7fff, millis());
      }
    }
  }

  // Display -> controller: buffer a complete, checksum-valid frame.
  if (Serial.available() > 0) {
    int b = Serial.read();
    if (b >= 0) {
      bool complete = displayRx.push(uint8_t(b), millis());
      if (displayRx.bad) disarm();

      if (complete) {
        filterFrame(displayRx.bytes, millis());
        controller.write(displayRx.bytes, 20);
      }
    }
  }

  // D13 is a status LED, not a physical motor interlock.
  digitalWrite(LED, armed ? LOW : HIGH);
}
