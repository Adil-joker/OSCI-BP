/*
 * TP4056 Li-Ion Single-Cell Charger Module
 * Charges each 18650 cell individually via USB input.
 * Appears in circuit for visual accuracy.
 */
#include "wokwi-api.h"

void chip_init(void) {
  pin_init("IN+",  INPUT);
  pin_init("IN-",  INPUT);
  pin_init("BAT+", INPUT);
  pin_init("BAT-", INPUT);
}
