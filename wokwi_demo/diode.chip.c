/*
 * 1N4007 Diode — flyback protection
 * Anode HIGH → Cathode conducts (forward biased)
 * Anode LOW  → Cathode floating (reverse biased / blocking)
 */
#include "wokwi-api.h"
#include <stdlib.h>

typedef struct {
  pin_t anode;
  pin_t cathode;
} diode_state_t;

static void on_anode_change(void *user_data) {
  diode_state_t *d = (diode_state_t *)user_data;
  if (pin_read(d->anode)) {
    pin_mode(d->cathode, OUTPUT);
    pin_write(d->cathode, HIGH);
  } else {
    pin_mode(d->cathode, INPUT);
  }
}

void chip_init(void) {
  diode_state_t *d = (diode_state_t *)malloc(sizeof(diode_state_t));
  d->anode   = pin_init("A", INPUT);
  d->cathode = pin_init("K", INPUT);
  const pin_watch_config_t cfg = {
    .edge       = BOTH,
    .pin_change = on_anode_change,
    .user_data  = d,
  };
  pin_watch(d->anode, &cfg);
}
