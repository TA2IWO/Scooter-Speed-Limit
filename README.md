# S886 UART Speed Limiter

An experimental Arduino Pro Mini (ATmega328P) prototype that interprets S886 display/controller UART traffic and proposes throttle limits based on the selected riding mode.

| Mode | Target speed |
| --- | ---: |
| 1 — Walking | 5 km/h |
| 2 — Eco | 15 km/h |
| 3 — Normal | 20 km/h |

The prototype reduces the throttle request near the selected limit and proposes zero throttle at or above it. It does not generate brake commands; downhill coasting may exceed the target speed. The built-in D13 LED indicates a detected fault or an unarmed state.

## Wiring concept

![Experimental UART bridge wiring concept](wiring.svg)

Hardware: 5 V / 16 MHz Arduino Pro Mini, a regulated 5 V supply and suitable UART level interfaces as required. Uses hardware UART (D0/D1) and [AltSoftSerial](https://www.pjrc.com/teensy/td_libs_AltSoftSerial.html) (D8/D9) at 9600 baud. The battery supply (36 V nominal, up to 42 V charged) must never be connected to the Arduino VCC or UART pins. If powered from the scooter battery, use a protected DC-DC converter rated for the battery voltage and transients (e.g. 60 V input rating or higher). Confirm the actual pinout and logic levels before connecting.

## Firmware and testing

- [Arduino sketch](S886_ProMini_3Modes/S886_ProMini_3Modes.ino)
- Validates candidate packet headers and checksums, rejects incompatible frames and stale feedback, and requires neutral throttle to rearm.
- Command transmission is disabled by default; keep TX outputs physically disconnected for receive-only measurements. The dashed TX paths in the diagram are for a motor-disconnected dummy serial bench only.
- Host-side logic tests passed with synthetic packets; physical hardware, actual S886/controller variants and timing have **not** been validated.

## Safety and limitations

**Experimental research only. Not a certified or fail-safe vehicle controller. Do not use for riding or on public roads.** Protocol variants, wiring errors, controller behavior and software/hardware faults may cause unintended acceleration, sudden loss of drive, inaccurate speed limiting or other serious riding problems. A zero-throttle command, watchdog or diagnostic LED does not guarantee torque shutdown. Do not rely on this prototype for braking, legal compliance or safe motor control. An independently verified torque-off mechanism and full system validation are required before any vehicle integration.

## Protocol references

- [S886 VESC example](https://github.com/payalneg/s886-VESC)
- [FOCAN UART protocol analysis](https://github.com/jostsalathe/focan-uart)
- [S866 / JN protocol documentation](https://github.com/valerii-fr/S866-Display-Protocol-Documentation-JN-Protocol-)
