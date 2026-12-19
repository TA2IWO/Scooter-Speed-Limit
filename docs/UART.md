# UART diagnostics and observed protocol

These notes describe traffic from one S886 display/controller pair, not a universal S886 specification. Use a motor-disconnected bench and verify the pinout and electrical levels independently before applying power.

## Wiring

The tested bridge configuration uses 9600 baud, 8N1, on two UARTs of a 5 V / 16 MHz ATmega328P Pro Mini. Signal names are relative to each device.

| Device signal | Arduino pin | Harness color on the illustrated setup* |
| --- | --- | --- |
| Display TX | D0 / hardware RX | Yellow |
| Display RX | D1 / hardware TX | Green |
| Controller TX | D8 / AltSoftSerial RX | Green |
| Controller RX | D9 / AltSoftSerial TX | Yellow |
| Common signal ground | GND | Black |

*Colors are not a pinout standard. The UART voltage has not been independently measured. Use appropriate level interfaces if required; do not assume 5 V compatibility.

The two original data lines are interrupted for active bridging with all four verified signal paths connected. Battery VCC, KEY and GND remain direct between the original components. Power the Pro Mini from a separate regulated 5 V supply. Never connect battery VCC to the Arduino VCC or UART. The illustrated 36 V battery can reach 42 V; a battery-powered converter must tolerate the actual pack voltage and transients.

![Wiring concept](../wiring.svg)

For passive recording instead, keep the original device-to-device links intact and observe with high-impedance, voltage-compatible receive inputs; do not attach a second driving output.

## First check: transparent communication

Install AltSoftSerial in Arduino IDE and use the Pro Mini ATmega328P 5 V / 16 MHz board configuration. Upload [S886_UART_Passthrough](../S886_UART_Passthrough/S886_UART_Passthrough.ino) to the isolated Arduino. It simply relays bytes in both directions. It does not limit speed or provide fault protection.

**Disconnect the USB-TTL programmer during communication tests.** D0/D1 carry actual display traffic. A connected programmer or serial monitor can interfere with communication; an E10 error was observed with the adapter attached. Do not print debug text onto this UART while bridging.

## Capture and export

Use [S886_UART_Capture](../S886_UART_Capture/S886_UART_Capture.ino) with propulsion disabled on the bench:

1. Upload with `DUMP_ONLY 0` while the Arduino is isolated from the scooter. Disconnect USB-TTL before powering the bridge.
2. On the first valid controller reply, the sketch begins a 45-second measurement window. D13 blinks while recording. Change the mode and throttle inputs on the motor-disconnected bench.
3. Wait until D13 is solid (EEPROM save complete). The recorder stores first/minimum/maximum/last frames for each mode and representative controller responses; it is not a continuous timestamped trace.
4. Power down, disconnect the Arduino completely from the scooter, reconnect the USB-TTL programmer and upload the same sketch with `DUMP_ONLY 1`. Standard bootloader uploads normally preserve EEPROM; chip erase or some programmer settings may erase it.
5. Open Serial Monitor at 9600 baud. The saved hex report repeats every four seconds. Copy the text into a file.

An example is in [capture-v3.txt](../examples/capture-v3.txt).

## Observed frames

Zero-based offsets; multibyte values below are big-endian.

### Display to controller — 20 bytes

| Offset | Observed value / interpretation |
| --- | --- |
| 0–2 | `01 14 01` header |
| 4, low nibble | `05` / `0A` / `0F`: modes 1 / 2 / 3 |
| 7–8 | `00 64`: candidate 10.0-inch wheel parameter |
| 12 | `64`: consistent with P08 = 100 in this capture; left unchanged |
| 16–17 | Observed throttle request: 0–300 / 0–700 / 0–1000 by mode |
| 19 | XOR checksum of bytes 0–18 |

### Controller to display — 14 bytes

| Offset | Observed value / interpretation |
| --- | --- |
| 0–2 | `02 0E 01` header |
| 8–9 | Candidate speed-period field, masked with `0x7FFF` |
| 13 | XOR checksum of bytes 0–12 |

The PI experiment uses a candidate conversion from a related [FOCAN protocol analysis](https://github.com/jostsalathe/focan-uart/tree/main/protocolAnalysis): `speed_kmh = 91.44 * pi * wheel_diameter_in / period_ms`. With a nominal 10-inch wheel, this is approximately `2872.7 / period_ms`. This interpretation, wheel circumference and stop behavior require independent calibration; a matching packet size or checksum is not proof of protocol compatibility.

The PI sketch forwards controller bytes unchanged, buffers valid display frames, edits only the candidate throttle field and recalculates the XOR checksum. Other accepted display fields are preserved. Bad frames and stale data can cause disarming, but a zero request can be sent only when another valid display frame arrives; this is not an independent hardware torque-off system.
