/*
 * Air Valve 12V — visual representation only
 * Appears in circuit as a labeled solenoid valve with IN+ and IN- terminals.
 */
#include "wokwi-api.h"

void chip_init(void) {
  pin_init("IN+", INPUT);
  pin_init("IN-", INPUT);
}
