/*
  S886 / Arduino Pro Mini (ATmega328P) - 3-mode BENCH prototype
  Mode 1: 5 km/h, Mode 2: 15 km/h, Mode 3: 20 km/h
  9600 baud, 8N1; D0/D1 hardware UART, D8/D9 AltSoftSerial.
  D13 built-in fault/status LED (active HIGH on standard Pro Mini).
  No external LEDs. Board power LED cannot be controlled by software.
  Do NOT connect TX outputs to a live motor controller for this unvalidated build.
  Default: no command transmission. BENCH_SEND is ONLY for a dummy serial
  controller/display or a validated motor-disconnected test bench.
  Brake wiring is NOT modified; valid controller reply is preserved.
  Not a certified or fail-safe vehicle controller. UART timeout/zero command
  does not guarantee torque shutdown. Hardware and protocol must be verified.

  Protocol references:
    https://github.com/payalneg/s886-VESC/blob/main/s886.lisp
    https://github.com/jostsalathe/focan-uart/blob/main/protocolAnalysis/README.md
    https://github.com/valerii-fr/S866-Display-Protocol-Documentation-JN-Protocol-
    https://www.pjrc.com/teensy/td_libs_AltSoftSerial.html
  Candidate interpretation: gear nibble 0x5/0xA/0xF (Focan/JN);
  throttle word at 16/17 BE, wheel diameter tenths of inches, period ms/rev.
  Actual controller's speed conversion, gear encoding and idle throttle
  remain unverified. A period of zero is treated as unknown, not as standstill.
*/

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifndef HOST_TEST
#include <Arduino.h>
#include <AltSoftSerial.h>
#include <avr/wdt.h>
// Disable a previous watchdog early (the installed bootloader must also
// support watchdog resets; some older Pro Mini bootloaders do not).
uint8_t resetCause __attribute__((section(".noinit")));
void earlyWatchdogOff(void) __attribute__((naked, section(".init3"), used));
void earlyWatchdogOff(void) {
  resetCause = MCUSR;
  MCUSR = 0;
  wdt_disable();
}
#endif

constexpr bool BENCH_SEND = false;  // Never transmit to a live controller in this build.
constexpr uint32_t BAUD = 9600;
constexpr uint8_t FAULT_LED = 13;
constexpr uint32_t TIMEOUT_MS = 350;
constexpr uint32_t FRAME_GAP_MS = 35;
constexpr uint8_t MODE_LIMITS[4] = {0, 5, 15, 20};

static uint8_t checksum(const uint8_t *p, uint8_t n) {
  uint8_t s = 0;
  for (uint8_t i = 0; i < n; ++i) s ^= p[i];
  return s;
}
static uint16_t getBE(const uint8_t *p) {
  return uint16_t((uint16_t(p[0]) << 8) | p[1]);
}
static void putBE(uint8_t *p, uint16_t v) {
  p[0] = uint8_t(v >> 8);
  p[1] = uint8_t(v);
}
static bool valid(const uint8_t *p, uint8_t id, uint8_t n) {
  return p[0] == id && p[1] == n && p[2] == 1
      && checksum(p, n - 1) == p[n - 1];
}

// JN/GZ3: duplicated two-bit mode. Reject other encodings instead of
// guessing a mode; exact S886 variant must match this interpretation.
static uint8_t modeOf(uint8_t field) {
  uint8_t a = field & 3;
  uint8_t b = (field >> 2) & 3;
  return a == b ? a : 255;
}

struct Parser {
  uint8_t id, len, size = 0;
  uint8_t buf[20] = {};
  uint32_t last = 0;
  bool bad = false;

  Parser(uint8_t id_, uint8_t len_) : id(id_), len(len_) {}
  void drop() {
    if (size) { --size; memmove(buf, buf + 1, size); }
  }
  bool push(uint8_t b, uint32_t now, uint8_t *out) {
    bad = false;
    if (size && uint32_t(now - last) > FRAME_GAP_MS) {
      size = 0;
      bad = true;
    }
    last = now;
    buf[size++] = b;
    while (size) {
      if (buf[0] != id ||
          (size >= 2 && buf[1] != len) ||
          (size >= 3 && buf[2] != 1)) {
        drop();
        bad = true;
        continue;
      }
      if (size < len) return false;
      if (valid(buf, id, len)) {
        memcpy(out, buf, len);
        size = 0;
        return true;
      }
      drop();
      bad = true;
    }
    return false;
  }
};

struct Feedback {
  bool seen = false;
  uint16_t periodMs = 0;
  uint32_t lastMs = 0;
};

struct Result {
  bool accepted = false;
  bool speedKnown = false;
  bool armed = false;
  uint8_t mode = 255, limit = 0;
  uint16_t input = 0, output = 0;
  uint16_t speed10 = 0;
};

struct Limiter {
  Feedback feedback;
  bool armed = false;
  bool fault = true;
  uint8_t lastMode = 255;
  bool screenSeen = false;
  uint32_t lastScreen = 0;
  uint32_t lastFeedback = 0;

  void disarm() { armed = false; fault = true; }
  bool fresh(uint32_t now) const {
    return feedback.seen && feedback.periodMs != 0 &&
           uint32_t(now - lastFeedback) <= TIMEOUT_MS;
  }
  void tick(uint32_t now) {
    if (!fresh(now) || !screenSeen ||
        uint32_t(now - lastScreen) > TIMEOUT_MS) disarm();
  }
  bool receiveController(const uint8_t *p, uint32_t now) {
    if (!valid(p, 2, 14)) { disarm(); return false; }
    // GZ3 candidate: preserve high flag bit by masking only for interpretation.
    feedback.periodMs = getBE(p + 8) & 0x7fff;
    feedback.seen = true;
    feedback.lastMs = now;
    lastFeedback = now;
    if (!feedback.periodMs) disarm();  // some variants use zero for rest
    return true;                      // original reply itself is not altered
  }

  Result filter(const uint8_t *in, uint8_t *out, uint32_t now) {
    Result r;
    memcpy(out, in, 20);
    tick(now);
    if (!valid(in, 1, 20)) { disarm(); return r; }

    r.mode = modeOf(in[4]);
    uint16_t diameter10 = getBE(in + 7);
    r.input = getBE(in + 16);
    uint8_t originalLimit = in[12] & 0x7f;

    // 0 P08 has differing meanings. Reject unknown layout rather than
    // modifying packets with potentially unrelated meanings.
    if (r.mode > 3 || diameter10 < 25 || diameter10 > 500 ||
        r.input > 1000 || in[11] != 0 ||
        originalLimit == 0 || originalLimit > 100) {
      disarm();
      return r;
    }

    r.accepted = true;
    screenSeen = true;
    lastScreen = now;

    // Mode changes always require throttle release before driving again.
    if (lastMode != r.mode) disarm();
    lastMode = r.mode;

    // Never override a lower pre-existing limit upward.
    if (r.mode != 0) {
      r.limit = MODE_LIMITS[r.mode];
      if (originalLimit < r.limit) r.limit = originalLimit;
      out[12] = (in[12] & 0x80) | r.limit;
    } // mode 0: keep P08 unchanged, propose zero throttle.

    if (fresh(now)) {
      r.speedKnown = true;
      // v[km/h]*10 = 91.44*pi*D[in]*10 / period[ms]
      // D10 = diameter in tenths of an inch, factor 287.27.
      // Integer calculation avoids floating point on 8-bit AVR.
      uint32_t calc = (28727UL * diameter10 + 50UL * feedback.periodMs)
                       / (100UL * feedback.periodMs);
      r.speed10 = calc > 65535UL ? 65535 : uint16_t(calc);
    } else {
      disarm();
    }

    if (r.mode == 0) disarm();
    else if (r.speedKnown && r.input == 0) {
      armed = true;            // fresh feedback + explicit throttle idle
      fault = false;
    }

    if (armed && r.speedKnown && r.mode != 0) {
      uint16_t upper = uint16_t(r.limit) * 10U;
      // Gentle taper over 1 km/h in walking mode, 2 km/h in other modes.
      uint16_t width = r.mode == 1 ? 10 : 20;
      if (width > upper) width = upper;
      uint16_t start = upper - width;

      if (r.speed10 >= upper) r.output = 0;
      else if (r.speed10 <= start) r.output = r.input;
      else r.output = uint16_t((uint32_t(r.input) *
                       (upper - r.speed10)) / width);
    }
    // No brake commands synthesized. Other fields, including cruise/flags,
    // preserved; this cannot prevent a controller's independent cruise action.
    putBE(out + 16, r.output);
    out[19] = checksum(out, 19);
    r.armed = armed;
    return r;
  }
};

#ifndef HOST_TEST
AltSoftSerial motorPort;       // fixed RX D8, TX D9 on ATmega328P
Parser screenParser(1, 20), controllerParser(2, 14);
Limiter limiter;

static void leds() {
  digitalWrite(FAULT_LED, limiter.fault ? HIGH : LOW);
}

void setup() {
  pinMode(FAULT_LED, OUTPUT);
  digitalWrite(FAULT_LED, HIGH); // not ready at startup
  Serial.begin(BAUD);          // S886 link: D0/D1, not a debug console
  motorPort.begin(BAUD);
  // Physically keep D1 and D9 disconnected in the default receive-only build.
  // Don't attach the USB/FTDI adapter to UART0 while it is used for the S886.
  wdt_enable(WDTO_500MS);
}

void loop() {
  uint8_t data[20], proposed[20];
  limiter.tick(millis());
  if (motorPort.overflow()) limiter.disarm();

  for (uint8_t i = 0; i < 32 && motorPort.available(); ++i) {
    int b = motorPort.read();
    if (b < 0) break;
    bool complete = controllerParser.push(uint8_t(b), millis(), data);
    if (controllerParser.bad) limiter.disarm();
    if (complete && limiter.receiveController(data, millis())) {
      if (BENCH_SEND) Serial.write(data, 14);  // dummy display only
    }
  }

  for (uint8_t i = 0; i < 32 && Serial.available(); ++i) {
    int b = Serial.read();
    if (b < 0) break;
    bool complete = screenParser.push(uint8_t(b), millis(), data);
    if (screenParser.bad) limiter.disarm();
    if (!complete) continue;
    Result r = limiter.filter(data, proposed, millis());
    if (r.accepted && BENCH_SEND) {
      motorPort.write(proposed, 20);          // disconnected dummy controller only
    }
    // No retransmission of an old throttle command on timeout.
  }

  if (motorPort.overflow()) limiter.disarm();
  limiter.tick(millis());
  leds();
  wdt_reset();
}
#else
#include <assert.h>
#include <stdio.h>

static void frame(uint8_t *p, uint8_t mode, uint16_t gas, uint8_t limit=40) {
  const uint8_t data[20] = {1,20,1,1,0,0x80,30,0,100,3,3,0,0,12,1,0x86,0,0,5,0};
  memcpy(p,data,20);
  p[4] = uint8_t(mode | (mode<<2));
  p[12] = limit;
  putBE(p+16,gas);
  p[19]=checksum(p,19);
}
static void feedback(Limiter &l, uint16_t period, uint32_t now) {
  uint8_t p[14] = {2,14,1,0,0x80,0,0,0,0,0,0,0,0,0};
  putBE(p+8,period); p[13]=checksum(p,13);
  assert(l.receiveController(p,now));
}
int main() {
  uint8_t in[20],out[20];
  Limiter l;
  const uint8_t expected[4] = {0,5,15,20};
  for (uint8_t m=1;m<=3;++m) {
    uint32_t now=1000*m;
    feedback(l,2000,now);
    frame(in,m,300);
    auto r=l.filter(in,out,now);
    assert(r.accepted && r.limit==expected[m] && r.output==0 && !r.armed);
    frame(in,m,0); r=l.filter(in,out,now+1); assert(r.armed && !l.fault);
    frame(in,m,300); r=l.filter(in,out,now+2);
    assert(r.output==300 && valid(out,1,20));
    for (uint8_t i=0;i<19;++i)
      if(i!=12 && i!=16 && i!=17) assert(in[i]==out[i]);
    // Above this mode's speed limit: zero torque proposal, no brake flag modifications.
    feedback(l,uint16_t(2872/(expected[m]+1)),now+3);
    r=l.filter(in,out,now+4);
    assert(r.speed10>expected[m]*10 && r.output==0 && valid(out,1,20));
    assert(!l.fault);
    // Loss of feedback with held throttle must not resume.
    r=l.filter(in,out,now+500); assert(r.output==0 && l.fault);
    feedback(l,2000,now+501);
    r=l.filter(in,out,now+502); assert(!r.armed && r.output==0);
  }
  feedback(l,151,4000); frame(in,3,0); l.filter(in,out,4000);
  frame(in,3,300); auto r=l.filter(in,out,4001);
  assert(r.speed10>=180 && r.speed10<200 && r.output>0 && r.output<300);
  frame(in,3,300,10); r=l.filter(in,out,4002);
  assert(r.limit==10 && r.output==0);
  frame(in,0,300); r=l.filter(in,out,4003); assert(r.output==0 && !r.armed);
  frame(in,1,300); in[4]=1;in[19]=checksum(in,19);
  r=l.filter(in,out,4004); assert(!r.accepted);
  frame(in,1,0); in[19]^=1; assert(!l.filter(in,out,4005).accepted);
  feedback(l,0,4100); frame(in,1,0);
  assert(!l.filter(in,out,4100).armed);
  Parser p(1,20);
  frame(in,3,0); assert(!p.push(99,0,out) && p.bad);
  for(int i=0;i<20;i++) assert(p.push(in[i],uint32_t(i+1),out)==(i==19));
  assert(memcmp(out,in,20)==0);
  in[19]^=0x40; for(int i=0;i<20;i++) assert(!p.push(in[i],uint32_t(i+30),out));
  in[19]^=0x40; for(int i=0;i<20;i++) assert(p.push(in[i],uint32_t(i+60),out)==(i==19));
  puts("PASS: 3 modes, speed taper, no brake-field changes, zero torque above limit, checksum, corrupt frame resync, stale feedback, neutral rearm, mode change, lower original limit, unknown period/gear.");
}
#endif
