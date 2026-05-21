/*
 * Air Pump 12V — visual representation only
 * Appears in circuit as a labeled component with IN+ and IN- terminals.
 * No simulation behavior — pump is a physical load in real hardware.
 */
#include "wokwi-api.h"

void chip_init(void) {
  pin_init("IN+", INPUT);
  pin_init("IN-", INPUT);
}
