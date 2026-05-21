/*
 * HC-05 Bluetooth Module
 * Serial communication in Wokwi happens via the Arduino's built-in
 * serial port. This chip appears in the circuit for visual accuracy.
 */
#include "wokwi-api.h"

void chip_init(void) {
  pin_init("VCC",   INPUT);
  pin_init("GND",   INPUT);
  pin_init("TXD",   OUTPUT);
  pin_init("RXD",   INPUT);
  pin_init("STATE", OUTPUT);
  pin_init("EN",    INPUT);
}
