// BLE service for the odometer, the ZombieVerter settings and
// the immobiliser (vehicle.h).
// Registered and advertised together with the style service (ble_style.c).
//
//   service  a7250020-cdb1-4f0a-9045-3b413411711a
//   request  a7250021-...  write: see vehicle_request(). Refused with an ATT
//                          error if it makes no sense or too many are waiting.
//   status   a7250022-...  read, notify: VEHICLE_STATUS_SIZE bytes (vehicle.h).
//                          A notification may be cut short by the link's packet
//                          size: the phone then reads it.
//   live     a7250023-...  read: LIVE_SIZE bytes (live.h)
#pragma once

#include "host/ble_hs.h"

const struct ble_gatt_svc_def *ble_vehicle_services(void);
void ble_vehicle_gap_event(const struct ble_gap_event *event);
void ble_vehicle_notify(void);    // sends the status to a subscribed phone; may block
