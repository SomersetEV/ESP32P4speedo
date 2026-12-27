// What the car is doing now, for the app's Status page: the ZombieVerter's mode
// and errors, and what the light ECU reports about its inputs and outputs.
//
// The light ECU sends its frames all the time. The ZombieVerter is asked only
// when the phone asks, which it does while that page is open.
//
// Plain C with no ESP-IDF, so it can be tested on a desktop (test_live.c).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "zombie.h"

// Light ECU (General-purpose-IO-CAN-board, Land Rover Light ECU, canproto.h)
#define LIGHT_STATUS_ID   0x310     // inputs (2), outputs (2), supply mV (2), opmode, CAN errors
#define LIGHT_THERMAL_ID  0x314     // battery thermal manager, only while that is on
#define LIGHT_TIMEOUT_MS  1000

// For the phone:
//   0  protocol = 1, result of asking the ZombieVerter (0 = not asked yet), opmode, flags
//   4  status bits (2), torque derate bits, last error
//   8  screen brightness %, 3 zero bytes
//   12 the last LIGHT_STATUS_ID frame (8)
//   20 the last LIGHT_THERMAL_ID frame (8)
//   28 its error memory (16), 0 = no more
#define LIVE_SIZE               (28 + ZOMBIE_ERROR_COUNT)
#define LIVE_FLAG_LIGHT_ECU     0x01    // that frame is recent
#define LIVE_FLAG_THERMAL       0x02    // and that one
#define LIVE_FLAG_OLD_ERRORS    0x04    // error numbers from before PWMCONFIGERROR took 10
#define LIVE_FLAG_CHARGE_TEST   0x08    // only pretending to charge (charge_test.h)
#define LIVE_FLAG_CAN_TEST      0x10    // this firmware can do that
#define LIVE_FLAG_LIGHT_TEST    0x20    // only pretending that the side lights are on (light_test.h)
#define LIVE_FLAG_CAN_LIGHTS    0x40    // this firmware can do that

typedef struct {
    uint8_t  data[8];
    uint32_t ms;
    bool     seen;
} live_frame_t;

typedef struct {
    uint8_t      result, opmode, derate, last_error;
    uint16_t     status;
    bool         old_errors;
    uint8_t      errors[ZOMBIE_ERROR_COUNT];
    live_frame_t light, thermal;
} live_t;

// True if it was one of the light ECU's. Ignores frames that are too short.
bool live_frame(live_t *live, uint32_t id, const uint8_t *data, uint8_t len, uint32_t now_ms);

// Asks the ZombieVerter. Changes only its part of *live, all at once at the end.
zombie_result_t live_ask(live_t *live, const zombie_ops_t *ops);

void live_pack(const live_t *live, uint8_t brightness, uint32_t now_ms, uint8_t out[LIVE_SIZE]);
