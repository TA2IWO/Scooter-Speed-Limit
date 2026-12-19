/*
  S886 UART bridge and per-mode diagnostic capture; ATmega328P.
  D0/D1 display, D8/D9 controller, 9600 baud.
  DUMP_ONLY=0: unchanged byte forwarding and 45-second capture.
  DUMP_ONLY=1: read saved data ONLY with scooter disconnected.
  Diagnostic bench only: disable propulsion. No speed limiting.
*/
#include <AltSoftSerial.h>
#include <EEPROM.h>
#include <avr/eeprom.h>
#include <string.h>

#define DUMP_ONLY 0

const uint8_t MAGIC = 0xA7;
const uint8_t VERSION = 3;
const uint8_t LED = 13;
const uint32_t RECORD_MS = 45000;

// For each mode: first, minimum candidate throttle,
// maximum candidate throttle, last. Slot 0 = other/unknown mode.
struct Capture {
  uint8_t seen[4];
  uint8_t display[4][4][20];
  uint8_t motorSeen;
  uint8_t motor[4][14]; // first, minimum period, maximum period, last
};

Capture cap = {};
static_assert(sizeof(Capture) + 2 <= 1024, "EEPROM capacity");

uint16_t wordBE(const uint8_t *p) {
  return (uint16_t(p[0]) << 8) | p[1];
}

#if DUMP_ONLY

void printFrame(const uint8_t *p, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    if (p[i] < 16) Serial.print('0');
    Serial.print(p[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

void setup() {
  Serial.begin(9600);
  delay(800);
}

void loop() {
  if (EEPROM.read(0) == MAGIC && EEPROM.read(1) == VERSION) {
    EEPROM.get(2, cap);

    Serial.println(F("=== CAPTURE V3 ==="));
    for (uint8_t m = 0; m < 4; m++) {
      Serial.print(F("MODE "));
      Serial.println(m);

      if (!cap.seen[m]) {
        Serial.println(F("No valid frames"));
        continue;
      }

      Serial.print(F("FIRST: "));
      printFrame(cap.display[m][0], 20);
      Serial.print(F("MIN THROTTLE: "));
      printFrame(cap.display[m][1], 20);
      Serial.print(F("MAX THROTTLE: "));
      printFrame(cap.display[m][2], 20);
      Serial.print(F("LAST: "));
      printFrame(cap.display[m][3], 20);
    }

    if (cap.motorSeen) {
      Serial.println(F("CONTROLLER: FIRST / MIN PERIOD / MAX PERIOD / LAST"));
      for (uint8_t i = 0; i < 4; i++) {
        printFrame(cap.motor[i], 14);
      }
    }

    Serial.println(F("=== END ==="));
  } else {
    Serial.println(F("No complete V3 capture found."));
  }
  delay(4000);
}

#else

AltSoftSerial controller;

struct Parser {
  uint8_t id, len, used = 0;
  uint8_t bytes[20] = {};

  Parser(uint8_t id_, uint8_t len_) : id(id_), len(len_) {}

  bool push(uint8_t b) {
    bytes[used++] = b;
    while (used) {
      if (bytes[0] == id &&
          (used < 2 || bytes[1] == len) &&
          (used < 3 || bytes[2] == 1)) {

        if (used < len) return false;

        uint8_t x = 0;
        for (uint8_t i = 0; i < len - 1; i++) x ^= bytes[i];

        if (x == bytes[len - 1]) {
          used = 0;
          return true;
        }
      }

      --used;
      memmove(bytes, bytes + 1, used);
    }
    return false;
  }
};

Parser displayParser(1, 20), motorParser(2, 14);

enum Phase : uint8_t { WAITING, CAPTURING, SAVING, DONE };
Phase phase = WAITING;
uint32_t started = 0, lastBlink = 0;
bool led = false;
uint16_t pos = 0;

// Preserve four representative original frames; never modify UART traffic.
void sample(const uint8_t *p, uint8_t *slots, uint8_t n,
            uint8_t &seen, uint8_t offset, uint16_t mask) {
  if (!seen) {
    for (uint8_t i = 0; i < 4; i++) memcpy(slots + i*n, p, n);
    seen = 1;
    return;
  }

  uint16_t v = wordBE(p + offset) & mask;
  if (v < (wordBE(slots + n + offset) & mask)) {
    memcpy(slots + n, p, n);
  }
  if (v > (wordBE(slots + 2*n + offset) & mask)) {
    memcpy(slots + 2*n, p, n);
  }
  memcpy(slots + 3*n, p, n);
}

void recordDisplay(const uint8_t *p) {
  uint8_t m = 0;
  switch (p[4] & 15) {
    case 5:  m = 1; break;
    case 10: m = 2; break;
    case 15: m = 3; break;
  }
  sample(p, reinterpret_cast<uint8_t *>(&cap.display[m]), 20, cap.seen[m], 16, 0xffff);
}

void recordMotor(const uint8_t *p) {
  sample(p, reinterpret_cast<uint8_t *>(&cap.motor), 14, cap.motorSeen, 8, 0x7fff);
}

void saveStep() {
  if (!eeprom_is_ready()) return;
  const uint16_t end = sizeof(Capture) + 2;

  if (pos > end) {
    phase = DONE;
    digitalWrite(LED, HIGH);
    return;
  }

  if (pos == 0) EEPROM.update(0, 0);
  else if (pos == 1) EEPROM.update(1, VERSION);
  else if (pos == end) EEPROM.update(0, MAGIC);
  else EEPROM.update(pos, ((const uint8_t *)&cap)[pos - 2]);

  ++pos;
}

void setup() {
  Serial.begin(9600);
  controller.begin(9600);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);
}

void loop() {
  uint32_t now = millis();

  if (phase == CAPTURING && now - started >= RECORD_MS) {
    phase = SAVING;
    digitalWrite(LED, LOW);
  }

  if (phase == CAPTURING && now - lastBlink >= 500) {
    lastBlink = now;
    led = !led;
    digitalWrite(LED, led ? HIGH : LOW);
  }

  // Every received byte is forwarded, independent of the logger.
  if (Serial.available() > 0) {
    int b = Serial.read();
    if (b >= 0) {
      controller.write(uint8_t(b));
      if (phase == CAPTURING && displayParser.push(uint8_t(b))) {
        recordDisplay(displayParser.bytes);
      }
    }
  }

  if (controller.available() > 0 && Serial.availableForWrite() > 0) {
    int b = controller.read();
    if (b >= 0) {
      Serial.write(uint8_t(b));
      if ((phase == WAITING || phase == CAPTURING) &&
          motorParser.push(uint8_t(b))) {

        if (phase == WAITING) {
          phase = CAPTURING;
          started = lastBlink = millis();
          led = true;
          digitalWrite(LED, HIGH);
        }

        recordMotor(motorParser.bytes);
      }
    }
  }

  if (phase == SAVING) saveStep();
}
#endif
