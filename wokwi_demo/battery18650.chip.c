/*
 * 18650 Li-Ion Battery Cell 3.7V
 * Three cells in series give ~11.1V supply in real hardware.
 * Appears in circuit for visual accuracy.
 */
#include "wokwi-api.h"

void chip_init(void) {
  pin_t plus = pin_init("+", OUTPUT);
  pin_write(plus, HIGH);
  pin_init("-", INPUT);
}
