// BLE service for sending an update file (update.h) from the phone app.
// Registered and advertised together with the style service (ble_style.c).
//
//   service  a7250010-cdb1-4f0a-9045-3b413411711a
//   control  a7250011-...  write: [1, size (4), crc32 (4), flags] begin or
//                          resume; flags bit 0 = leave out missing gauges,
//                          bits 4-7 = leave out POWER, SOC, TEMPS, SPEEDO.
//                          [2] cancel. Refused with an ATT error if not possible.
//   data     a7250012-...  write without response: [offset (4), bytes...]
//   status   a7250013-...  read, notify: UPDATE_STATUS_SIZE bytes (update.h)
//
// Writes without response can be lost. The phone must not get more than
// 32 KB ahead of the count in the status, which is notified every 16 KB, and
// goes back to that count when it stops moving.
#pragma once

#include "host/ble_hs.h"

const struct ble_gatt_svc_def *ble_update_services(void);
void ble_update_notify(void);     // sends the status to a subscribed phone; may block
void ble_update_gap_event(const struct ble_gap_event *event);
