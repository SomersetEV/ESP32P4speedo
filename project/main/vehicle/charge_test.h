// Bench test of charge mode: plays the part of the charge port (FOCCCI), the BMS
// and the current shunt, so that every screen shows what it does while the car charges.
//
// Only for a bench. It doesn't start, and stops at once, if a ZombieVerter
// answers or a real charge port is heard. It also stops by itself after a while.
//
// Plain C with no ESP-IDF, so it can be tested on a desktop (test_charge_test.c).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "zombie.h"

#define CHARGE_PORT_ID      0x357       // byte 3: PortState, 3 = charging on AC
#define CHARGE_SOC_ID       0x355       // bytes 0-1: state of charge, %
#define CHARGE_AMPS_ID      0x521       // bytes 2-5: mA, positive into the battery
#define CHARGE_POWER_ID     0x526       // bytes 2-5: W
#define CHARGE_TEST_LIMIT_MS (10 * 60 * 1000)

typedef struct {
    const zombie_ops_t *can;
    volatile bool       on;
    uint32_t            started, sent, asked;
    // Heard from others on the bus, written by the CAN task
    volatile uint32_t   port_ms, soc_ms, shunt_ms;
    volatile bool       port_seen, soc_seen, shunt_seen;
} charge_test_t;

void charge_test_heard(charge_test_t *t, uint32_t id);              // every frame received
zombie_result_t charge_test_start(charge_test_t *t);                // ZOMBIE_REFUSED if this is no bench
void charge_test_stop(charge_test_t *t);                            // at the user's request
void charge_test_asked(charge_test_t *t, zombie_result_t answer);   // the ZombieVerter was asked something
void charge_test_tick(charge_test_t *t);                            // vehicle task: now and then, may wait for an answer
void charge_test_send(charge_test_t *t);                            // CAN task: at least five times a second, never waits
