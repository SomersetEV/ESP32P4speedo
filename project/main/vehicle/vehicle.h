// The odometer, the ZombieVerter settings and the immobiliser, for the phone app.
// Requests come from BLE (ble_vehicle.c) and are carried out one at a time in
// a task of their own, because the ZombieVerter can take seconds to answer.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "charge_test.h"
#include "driver/twai.h"
#include "immobiliser.h"
#include "light_test.h"
#include "live.h"
#include "zombie.h"

typedef struct {
    bool (*moving)(void);           // the wheels or the motor are turning
    bool (*in_gear)(void);
    uint8_t (*brightness)(void);    // of this screen, %
    void (*notify_phone)(void);     // the status has changed; must not block
} vehicle_hooks_t;

void vehicle_start(const vehicle_hooks_t *hooks);    // call after CAN is running

// CAN task: every frame. True if it was an answer from the ZombieVerter.
bool vehicle_can_frame(const twai_message_t *msg);

// CAN task: for every other frame. Only looks at it.
void vehicle_watch_frame(const twai_message_t *msg);

// The bench test of charge mode is on: this screen has to act as if charging.
bool vehicle_charge_test(void);

// The same for the side lights: this screen has to dim.
bool vehicle_light_test(void);

// CAN task: at least five times a second.
void vehicle_can_tick(void);

// LVGL task: what to show over the gauge. False when there is nothing to show.
bool vehicle_view(char *text, size_t size);

// LVGL task: what the gauge itself is to show about the immobiliser.
typedef enum { VEHICLE_UNLOCKED, VEHICLE_LOCKED, VEHICLE_LOCKED_BENCH, VEHICLE_UNLOCKING,
               VEHICLE_HELD, VEHICLE_HELD_BENCH } vehicle_lock_t;
vehicle_lock_t vehicle_lock(void);

// BLE. A request, all numbers little-endian. `tag` comes back in the status.
//   [1, tag]                      read the settings
//   [2, tag, id (2), value (4)]   set one (32 = 1.0), until the next power-off
//   [3, tag]                      store the settings in the ZombieVerter
//   [4, tag, metres (4)]          set the odometer
//   [5, tag]                      show a code on the screen, for the next one
//   [6, tag, code (2), key (16)]  turn the immobiliser on, with this key
//   [7, tag, proof (16)]          unlock: the first half of
//                                 HMAC-SHA256(key, "unlock" + challenge)
//   [8, tag]                      turn the immobiliser off
//   [9, tag, code (2), key (16)]  as 6, for a bench test with no ZombieVerter
//   [10, tag]                     lock now, and stay locked until 11 or the next power-up
//   [13, tag, on (1)]             bench test of charge mode, until this phone goes away
//   [14, tag, on (1)]             the same for the side lights, also while driving
//   [12, tag]                     ask the ZombieVerter for vehicle_live(). From anyone, at any time
//   [11, tag]                     unlock after 10. 7 then only shows that the phone has the key
// While the immobiliser is on, 2-4, 8, 10, 11, 13 and 14 are taken only from a phone that has
// unlocked it over the present connection. The code shows that whoever turns
// it on is sitting in the car. The key itself is sent only that once.
enum { VEHICLE_READ = 1, VEHICLE_SET = 2, VEHICLE_SAVE = 3, VEHICLE_ODOMETER = 4,
       VEHICLE_CODE = 5, VEHICLE_ENABLE = 6, VEHICLE_UNLOCK = 7, VEHICLE_DISABLE = 8,
       VEHICLE_ENABLE_BENCH = 9, VEHICLE_LOCK = 10, VEHICLE_RELEASE = 11,
       VEHICLE_ASK_LIVE = 12, VEHICLE_CHARGE_TEST = 13, VEHICLE_LIGHT_TEST = 14 };
#define VEHICLE_REQUEST_MAX 20      // what fits in one packet on any link
bool vehicle_request(const uint8_t *data, size_t len);     // false if it makes no sense, or too many are waiting

// Status for the phone:
//   0  protocol = 1, flags, tag of the last request, its result (zombie_result_t)
//   4  odometer, metres (4)
//   8  number of settings, 3 zero bytes
//   12 per setting: id (2), result of reading it (0 = not read yet), zero, value (4)
//   then immobiliser_state_t, 1 if this phone has unlocked it, 1 if it is only a bench test,
//        flags: bit 0 = locked by 10, bit 7 = knows 10 and 11,
//        challenge (8), which is new for each connection and each attempt
#define VEHICLE_CHALLENGE_SIZE  8
#define VEHICLE_FLAG_NOT_PARKED 0x01
#define VEHICLE_FLAG_UNSAVED    0x02    // set from here since the last store
#define VEHICLE_STATUS_SIZE     (12 + 8 * ZOMBIE_SETTING_COUNT + 4 + VEHICLE_CHALLENGE_SIZE)
void vehicle_status(uint8_t out[VEHICLE_STATUS_SIZE]);
void vehicle_live(uint8_t out[LIVE_SIZE]);
void vehicle_phone_present(bool present);
