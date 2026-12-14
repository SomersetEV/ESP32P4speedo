// Firmware updates for all four screens, from one file sent by the phone.
//
// The phone uploads a signed file over BLE (ble_update.h) into PSRAM. Once
// its signature and hashes are good and the vehicle has been parked for a few
// seconds, the speedo starts by itself. It passes each gauge its image over CAN (gu_sender.h),
// has the gauges install together, and installs its own image last.
//
// New speedo firmware runs on trial: it must show the gauge screen, receive
// something on CAN and have BLE advertising within a minute, or the
// bootloader goes back to the old one. So does any restart before then.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/twai.h"
#include "gu_protocol.h"

enum {                         // sent to the phone: only add at the end
    UPDATE_IDLE       = 0,
    UPDATE_UPLOADING  = 1,
    UPDATE_CHECKING   = 2,
    UPDATE_CONFIRM    = 3,     // starts once the vehicle has been parked for 3 s
    UPDATE_SENDING    = 4,     // images going to the gauges; can still stop
    UPDATE_GAUGES     = 5,     // gauges installing and restarting
    UPDATE_SPEEDO     = 6,     // installing our own, then a restart
    UPDATE_DONE       = 7,
    UPDATE_FAILED     = 8,
};

enum {                         // why it failed: also sent to the phone
    UPDATE_OK            = 0,
    UPDATE_ERR_CANCELLED = 1,
    UPDATE_ERR_FILE      = 2,  // not an update file, or damaged
    UPDATE_ERR_SIGNATURE = 3,
    UPDATE_ERR_MEMORY    = 4,
    UPDATE_ERR_UNSAFE    = 5,  // moved, put in gear or charging during the transfer
    UPDATE_ERR_NOT_PARKED = 6, // not parked within 3 minutes
    UPDATE_ERR_SCREEN    = 7,  // see the screens' own errors
};

typedef struct {
    const char *marker;             // "SEVFW:SPEEDO:<version>", see gu_protocol.h
    bool (*unsafe)(void);           // moving, in gear or charging
    bool (*screen_running)(void);   // the gauge screen is up
    bool (*ble_running)(void);
    void (*notify_phone)(void);     // the status has changed; must not block
    void (*before_restart)(void);   // save anything that would be lost
} update_hooks_t;

void update_start(const update_hooks_t *hooks);      // call after CAN is running

// ── CAN task ─────────────────────────────────────────────────────────────
bool update_can_frame(const twai_message_t *msg);    // every frame; true if it was ours
bool update_sending(void);                           // the transmit queue is busy with an update

// ── LVGL task ────────────────────────────────────────────────────────────
// What to show over the gauge. False when there is nothing to show. An empty
// text means no news: leave it as it is. *percent is -1 without a progress bar.
bool update_view(char *text, size_t size, int *percent);

// ── BLE (ble_update.c) ───────────────────────────────────────────────────
// Starts an upload, or resumes the same one (same size and crc). With
// skip_missing, gauges that don't answer are left out instead of stopping the
// update. leave_out has bit n set for each screen n (GU_POWER...) to leave alone.
// Returns false if an update is under way or the size is impossible.
bool update_begin(uint32_t size, uint32_t crc, bool skip_missing, uint8_t leave_out);
void update_data(uint32_t offset, const uint8_t *data, uint32_t len);
bool update_cancel(void);                            // false if it is too late
void update_phone_present(bool present);

// Status for the phone:
//   0  protocol = 1, phase, error, 1 if it is waiting for the vehicle to be safe
//   4  bytes received (4)
//   8  for POWER, SOC, TEMPS, SPEEDO, 8 bytes each:
//      flags, percent, error (GU_ERR_*), zero, major, minor, patch (2)
#define UPDATE_STATUS_SIZE     40
#define UPDATE_FLAG_ONLINE     0x01    // answering; its version is known
#define UPDATE_FLAG_INCLUDED   0x02    // part of this update
#define UPDATE_FLAG_ON_TRIAL   0x04    // new firmware, not yet accepted
#define UPDATE_FLAG_FINISHED   0x08
#define UPDATE_FLAG_CAN_CHOOSE 0x10    // SPEEDO only: screens can be left out
void update_status(uint8_t out[UPDATE_STATUS_SIZE]);
