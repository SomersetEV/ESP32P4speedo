// Bench test of the side lights: plays the part of the light ECU, so that every
// screen dims as it does in the car.
//
// Only while no real light ECU is heard. It stops as soon as one is.
//
// Plain C with no ESP-IDF, so it can be tested on a desktop (test_light_test.c).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "live.h"
#include "zombie.h"

typedef struct {
    const zombie_ops_t *can;
    volatile bool       on;
    // CAN task
    bool                sending;
    uint32_t            sent;
    // Written by the CAN task
    volatile uint32_t   real_ms;
    volatile bool       real_seen;
} light_test_t;

void light_test_heard(light_test_t *t, uint32_t id);            // CAN task: every frame received
zombie_result_t light_test_set(light_test_t *t, bool on);       // ZOMBIE_REFUSED if there is a real one
void light_test_send(light_test_t *t);                          // CAN task: at least five times a second
