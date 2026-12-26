// BLE service for choosing the display style from a phone.
//
// The ESP32-P4 has no radio. The board's ESP32-C6 provides it over SDIO
// (esp_hosted), with the NimBLE host running here on the P4.
//
// Advertised name: BLE_STYLE_DEVICE_NAME, service UUID in the scan response.
//   service      a7250001-cdb1-4f0a-9045-3b413411711a
//   style        a7250002-...  1 byte, style number; read, write, notify.
//                              Numbers out of range are rejected.
//   style names  a7250003-...  read; names separated by '\n', in number order
//
// The services for firmware updates (update/ble_update.h) and for the odometer
// and ZombieVerter settings (vehicle/ble_vehicle.h) are registered here too.
//
// None of the calls below wait for the radio, so they are safe with the LVGL
// lock held. If the C6 is missing or faulty the speedo runs on without BLE.
#pragma once

#include <stdint.h>
#include <stdbool.h>

#define BLE_STYLE_DEVICE_NAME "Defender interface"

// Start the service. `names` must stay valid (a string constant).
void ble_style_start(uint8_t count, const char *names, uint8_t current);

// The style a phone has asked for since the last call, if any. Always < count.
bool ble_style_take_request(uint8_t *style);

// Tell the service which style is on screen. A connected phone is notified
// when it changes.
void ble_style_set_current(uint8_t style);

// Have the update service's status sent to a connected phone.
void ble_style_notify_update(void);

// The same for the odometer and settings.
void ble_style_notify_vehicle(void);

// True once the speedo is advertising.
bool ble_style_running(void);
