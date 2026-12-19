/*
  S886 UART transparent bridge - diagnostic bench only.
  Arduino Pro Mini ATmega328P, 5 V / 16 MHz.
  Install AltSoftSerial from Arduino Library Manager.
  Display: D0 RX, D1 TX. Controller: D8 RX, D9 TX.
  Assumes 9600 baud, 8N1 and verified compatible logic levels.
  No filtering, speed limiting, packet generation or fault lockout.
  Test only with the motor disconnected; not for riding.
*/
#include <AltSoftSerial.h>

AltSoftSerial controller;

void setup() {
  Serial.begin(9600);
  controller.begin(9600);
  pinMode(13, OUTPUT);
  digitalWrite(13, LOW);
}

void loop() {
  // Display -> controller
  if (Serial.available() > 0) {
    int b = Serial.read();
    if (b >= 0) controller.write((uint8_t)b);
  }

  // Controller -> display
  if (controller.available() > 0 && Serial.availableForWrite() > 0) {
    int b = controller.read();
    if (b >= 0) Serial.write((uint8_t)b);
  }
}
