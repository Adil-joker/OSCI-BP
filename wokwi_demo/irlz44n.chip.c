/*
 * IRLZ44N N-Channel MOSFET – Wokwi Custom Chip
 *
 * Behaviour:
 *   Gate HIGH  → Drain pulled LOW (MOSFET conducting: current flows through load to GND)
 *   Gate LOW   → Drain floating  (MOSFET off: no current through load)
 *
 * Pins: G (Gate), D (Drain), S (Source/GND)
 */

#include "wokwi-api.h"
#include <stdlib.h>

typedef struct {
  pin_t gate;
  pin_t drain;
  pin_t source;
} chip_state_t;

static void on_gate_change(void *user_data) {
  chip_state_t *state = (chip_state_t *)user_data;
  if (pin_read(state->gate)) {
    /* MOSFET ON: drain conducts to source (GND) */
    pin_mode(state->drain, OUTPUT);
    pin_write(state->drain, LOW);
  } else {
    /* MOSFET OFF: drain is high impedance */
    pin_mode(state->drain, INPUT);
  }
}

void chip_init(void) {
  chip_state_t *state = (chip_state_t *)malloc(sizeof(chip_state_t));

  state->gate   = pin_init("G", INPUT);
  state->drain  = pin_init("D", INPUT);   /* start floating (MOSFET off) */
  state->source = pin_init("S", OUTPUT);
  pin_write(state->source, LOW);          /* source is always GND */

  const pin_watch_config_t cfg = {
    .edge       = BOTH,
    .pin_change = on_gate_change,
    .user_data  = state,
  };
  pin_watch(state->gate, &cfg);
}
