// Immobiliser: blocks drive in the ZombieVerter until a known phone connects.
//
// The lock is the ZombieVerter's own "throtmax" setting at 0. That is the last
// limit it applies to the torque request, in both directions, so nothing else
// can ask for power. Regen, brakes and steering are not affected.
//
// While the immobiliser is on, the ZombieVerter's flash holds throtmax = 0, so
// it starts locked even with the speedo unplugged. Unlocking only changes it in
// memory. If the ZombieVerter stays powered between drives it is still unlocked
// at the next start, so the speedo locks it again as its first act.
//
// It locks only once, when the speedo has just been powered up and the car is
// standing still. Losing the phone, or a restart of the speedo, never does.
//
// The phone can also ask for the lock, with the car parked. It is then held: a
// phone that connects doesn't open it, only a request to unlock does, or the
// next power-up, which is an ordinary start again.
//
// Bench test: on a bench with no ZombieVerter it can still be turned on, to try
// the phone and the screen. It then goes through the same states but locks
// nothing, and turns itself off as soon as a ZombieVerter answers.
//
// Plain C with no ESP-IDF, so it can be tested on a desktop (test_immobiliser.c).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "zombie.h"

#define IMMOBILISER_KEY_SIZE 16

typedef enum {              // sent to the phone: only add at the end
    IMMOBILISER_OFF       = 0,
    IMMOBILISER_STARTING  = 1,      // has not reached the ZombieVerter yet
    IMMOBILISER_LOCKED    = 2,
    IMMOBILISER_UNLOCKING = 3,      // waiting for neutral, or a released pedal
    IMMOBILISER_UNLOCKED  = 4,
} immobiliser_state_t;

typedef struct {
    bool    enabled;
    uint8_t key[IMMOBILISER_KEY_SIZE];
    int32_t limit;                  // throtmax when unlocked; 32 = 1 %. 0 means bench test
} immobiliser_config_t;

typedef struct {
    const zombie_ops_t *can;
    bool (*store)(const immobiliser_config_t *config);      // false if it could not
    bool (*moving)(void);
} immobiliser_ops_t;

typedef struct {
    const immobiliser_ops_t *ops;
    immobiliser_config_t     config;
    immobiliser_state_t      state;
    bool                     power_up;
    bool                     unlock_wanted;
    bool                     held;          // locked at the phone's request
    uint8_t                  ticks;
} immobiliser_t;

// power_up: the speedo has just been switched on, and not merely restarted.
void immobiliser_start(immobiliser_t *im, const immobiliser_ops_t *ops,
                       const immobiliser_config_t *config, bool power_up);

// Call about four times a second.
void immobiliser_tick(immobiliser_t *im);

// A phone has proved that it knows the key. Does nothing while the lock is held.
void immobiliser_unlock(immobiliser_t *im);

// The user has asked for it on the phone. Locking needs the car parked.
zombie_result_t immobiliser_lock(immobiliser_t *im);
void            immobiliser_release(immobiliser_t *im);

// Both need the car parked, and store the ZombieVerter's settings.
zombie_result_t immobiliser_enable(immobiliser_t *im, const uint8_t key[IMMOBILISER_KEY_SIZE]);
zombie_result_t immobiliser_disable(immobiliser_t *im);

// Only if no ZombieVerter answers: ZOMBIE_REFUSED if one does.
zombie_result_t immobiliser_enable_bench(immobiliser_t *im, const uint8_t key[IMMOBILISER_KEY_SIZE]);
bool immobiliser_is_bench(const immobiliser_t *im);

// Use this instead of zombie_save(): that would store the unlocked throtmax.
zombie_result_t immobiliser_save_settings(immobiliser_t *im);
