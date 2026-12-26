// Reads and writes ZombieVerter settings over CAN (CANopen SDO).
//
// Plain C with no ESP-IDF, so it can be tested on a desktop (test_zombie.c).
// The ZombieVerter is node 3 and answers on its CAN1. A setting is addressed
// by its unique id (the last number in its PARAM_ENTRY in param_prj.h), which
// doesn't change between firmware versions. Values are fixed point: 32 = 1.0.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ZOMBIE_NODE          3
#define ZOMBIE_REQUEST_ID    (0x600 + ZOMBIE_NODE)
#define ZOMBIE_REPLY_ID      (0x580 + ZOMBIE_NODE)
#define ZOMBIE_ONE           32

// The settings the phone may change, and no others: anyone in range can
// connect. Add to this list, and to the app's settings.dart, to offer more.
#define ZOMBIE_SETTINGS { \
    129,    /* MotActive  0=MG1 and MG2, 1=MG1, 2=MG2, 3=blending */ \
    27,     /* Gear       0=low, 1=high, 2=auto, 3=high fwd, low rev */ \
    8,      /* potmax     0..4095 */ \
    61,     /* regenmax   -35..0 % */ \
    122,    /* regenBrake -35..0 % */ \
}
#define ZOMBIE_SETTING_COUNT 5

typedef enum {                  // sent to the phone: only add at the end
    ZOMBIE_WORKING     = 0,
    ZOMBIE_OK          = 1,
    ZOMBIE_NOT_PARKED  = 2,     // moving, or not in neutral or park
    ZOMBIE_NO_ANSWER   = 3,
    ZOMBIE_OUT_OF_RANGE = 4,
    ZOMBIE_UNKNOWN     = 5,     // this ZombieVerter has no such setting
    ZOMBIE_REFUSED     = 6,
    ZOMBIE_UPDATING    = 7,     // not during a firmware update
    ZOMBIE_NOT_STORED  = 8,     // read back a different value
    ZOMBIE_POTMAX_LOW  = 9,     // not far enough above potmin
    ZOMBIE_LOCKED      = 10,    // the immobiliser is on: this phone has to give the PIN first
    ZOMBIE_WRONG_PIN   = 11,
    ZOMBIE_WRONG_CODE  = 12,    // not the code on the speedo's screen
    ZOMBIE_NO_THROTMAX = 13,    // throtmax is 0 already
} zombie_result_t;

typedef struct {
    bool (*send)(uint16_t id, const uint8_t data[8]);
    // The next frame with ZOMBIE_REPLY_ID, or false after timeout_ms.
    bool (*receive)(uint8_t data[8], uint32_t timeout_ms);
    uint32_t (*now_ms)(void);
} zombie_ops_t;

zombie_result_t zombie_read(const zombie_ops_t *ops, uint16_t id, int32_t *value);

// Checks with the ZombieVerter that the vehicle is stopped and out of gear,
// writes the setting, and reads it back into *value. Takes effect at once, but
// is lost when the ZombieVerter loses power unless zombie_save() follows.
zombie_result_t zombie_set(const zombie_ops_t *ops, uint16_t id, int32_t *value);

// Has the ZombieVerter store all its settings in flash. Same checks.
zombie_result_t zombie_save(const zombie_ops_t *ops);

bool zombie_is_setting(uint16_t id);

// For the immobiliser. Without any checks: writes, then reads back into *value.
zombie_result_t zombie_write(const zombie_ops_t *ops, uint16_t id, int32_t *value);

// Entry of its error memory, oldest first until it wraps round. 0 = no more.
#define ZOMBIE_ERROR_COUNT 16
zombie_result_t zombie_read_error(const zombie_ops_t *ops, uint8_t entry, uint8_t *error);

// ZOMBIE_OK if it is stopped, and in neutral or park.
zombie_result_t zombie_parked(const zombie_ops_t *ops);
