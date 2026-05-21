/*
 * LM7805 +5V Voltage Regulator
 * Input: 11.1V from 3× 18650 battery bank
 * Output: regulated 5V for all digital components
 */
#include "wokwi-api.h"

void chip_init(void) {
  pin_init("IN",  INPUT);
  pin_init("GND", INPUT);
  pin_t out = pin_init("OUT", OUTPUT);
  pin_write(out, HIGH);
}
