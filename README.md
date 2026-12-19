# S886 UART Speed Limiter

Experimental Arduino Pro Mini (ATmega328P) UART bridge, protocol logger and throttle-only speed limiter based on traffic captured from one S886 display/controller pair.

## Latest PI-control prototype

| Mode | Cutoff (km/h) | PI setpoint (km/h) |
| --- | ---: | ---: |
| 1 — Walking | 5 | 4.7 |
| 2 — Eco | 15 | 14.4 |
| 3 — Normal | 20 | 19.3 |

The [latest sketch](S886_Observed_3Mode_Limiter/S886_Observed_3Mode_Limiter.ino) uses proportional-integral control, anti-windup and a gradual throttle increase. It never requests more throttle than the rider, leaves P08 and brake commands unchanged, and requires neutral throttle to rearm after a detected fault or mode change. D13 indicates the unarmed state.

## Hardware and diagnostics

![Experimental UART bridge wiring](wiring.svg)

- Arduino Pro Mini, 5 V / 16 MHz, and [AltSoftSerial](https://www.pjrc.com/teensy/td_libs_AltSoftSerial.html).
- [UART wiring, packet layout and capture procedure](docs/UART.md).
- [Transparent UART bridge](S886_UART_Passthrough/S886_UART_Passthrough.ino) — forwards bytes unchanged; useful for checking communication.
- [EEPROM capture sketch](S886_UART_Capture/S886_UART_Capture.ino) — saves representative frames from each mode and dumps them after the board is isolated from the scooter.
- [Real captured UART frames](examples/capture-v3.txt).

The original [bench-only sketch](S886_ProMini_3Modes/S886_ProMini_3Modes.ino) remains available for reference.

## Simulation

Reproduce the included host-side simulation and assertions from the repository root:

```sh
g++ -std=c++11 -Wall -Wextra -pedantic -I tests/host -I S886_Observed_3Mode_Limiter tests/host/test_pi.cpp -o /tmp/s886-pi-test
/tmp/s886-pi-test
```

All assertions passed. Final 10-second speed ranges across two illustrative first-order motor/load models:

| Mode | Simulated speed (km/h) |
| --- | ---: |
| 1 | 4.70 |
| 2 | 14.39–14.40 |
| 3 | 19.33–19.35 |

The tests use mocked UARTs and an assumed plant, not actual AVR timing or a measured scooter model. Communication and capture were reported working on one scooter; the latest PI revision has **not** been validated on physical hardware.

## Safety and limitations

**Experimental research only. Not a certified or fail-safe vehicle controller. Bench test with the motor disconnected; do not use for riding or on public roads.** UART levels, speed calibration, packet variants, timing and torque shutdown must be independently verified. Unexpected acceleration, sudden drive loss, oscillation and other serious riding problems are possible. Zero throttle is not braking; downhill speed can exceed the limit. The fault LED and software cannot guarantee torque shutdown if the MCU hangs, communication is lost or the controller retains a previous command. Do not rely on this prototype for legal compliance or safe motor control.

## Protocol references

- [FOCAN UART protocol analysis](https://github.com/jostsalathe/focan-uart/tree/main/protocolAnalysis)
- [S886 VESC example](https://github.com/payalneg/s886-VESC)
- [S866 / JN protocol documentation](https://github.com/valerii-fr/S866-Display-Protocol-Documentation-JN-Protocol-)
