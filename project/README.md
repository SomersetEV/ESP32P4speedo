Esp32 Round Display for a digital gauge cluster
https://youtu.be/t7H6pevep40

1. Install [visual studio code](https://code.visualstudio.com/Download)
2. Install the ESP-IDF extension(shown here: https://www.waveshare.com/wiki/ESP32-P4-WIFI6-Touch-LCD-3.4C#Introduction_to_ESP-IDF_and_Environment_Setup_.28VSCode_Column.29)
    * Open VSCode Package Manager
    * Search for the official ESP-IDF ide extension
3. Open this repo folder in VS code
4. Plug in Esp32-P4/screen via usb c
5. Set target device to esp32p4(see "Description of Bottom Toolbar of VSCode User Interface" in the waveshare link above)
6. Build with ESP-IDF 5.4.2 (the board package doesn't build on 6.0) 

7. Flash

## Display styles

The speedo has three looks, which show the same values (speed, RPM, gear and odometer):

| # | Style | Look |
|---|-------|------|
| 0 | Modern | Near-black face with a ring of chunky white RPM bars led by an orange one (red from 9000 rpm), large speed, R/N/D blocks, in the Saira font |
| 1 | Classic | Smiths / Series Land Rover: speed dial and needle with a digital mph window, rev counter sub-dial with a red zone, R/N/D lamps, drum odometer |
| 2 | LCARS | Segmented RPM band (orange, gold, red), large speed, R/N/D pills, ODO row, in the Antonio font |

The speedo is in charge of the style on all four screens. It takes it from a phone or from the style button, saves it in NVS when it changes (namespace `ui`, key `style`), and restores it at boot. Choices made during the boot splash are applied once the startup sweep begins.

**To the gauges (CAN):** the style number goes out in byte 0 of frame `0x7F3`, on each change and once a second. The speedo therefore runs TWAI in normal mode, not listen-only, and `can_task` recovers from bus-off.

**Style button:** a push button on the light ECU's IN3 input, read from its status frame `0x310` (byte 0, bit 2). Each press moves to the next style. A second press within 250 ms is ignored, and a button held at power-up does nothing.

**From a phone (BLE):** the speedo advertises as `Defender interface`. The phone app is in the `SomersetEV-Gauge-Styles` folder, and a generic app such as nRF Connect works too.

| | UUID | Access | Value |
|---|---|---|---|
| Service | `a7250001-cdb1-4f0a-9045-3b413411711a` | | |
| Style | `a7250002-cdb1-4f0a-9045-3b413411711a` | read, write, notify | 1 byte, style number from 0. Out-of-range numbers are rejected. |
| Style names | `a7250003-cdb1-4f0a-9045-3b413411711a` | read | Names separated by `\n`, in number order |

One phone can connect at a time. There is no pairing code, so anyone in range could change the style, which is all this service can do. The update service below accepts only signed files. The vehicle service takes changes from anyone in range too, unless the immobiliser is on.

**The radio** is the board's ESP32-C6, reached over SDIO through `esp_hosted` (GPIO 14–19, reset on 54), so don't use those pins for CAN. If the C6 is missing or stops responding, BLE is off until the next power-up and the rest of the speedo carries on. `main/ble_style.c` does this by replacing some `esp_hosted` functions that would restart the P4, so `esp_hosted` is pinned to 2.0.17: check those hooks before upgrading it.

**Not tried on hardware yet:** the CAN style frame, BLE and the C6 wiring above, which is taken from the 7-inch board.

## Updates from the phone

The speedo takes one signed file from the phone app over BLE, updates the three gauges over CAN, and then updates itself. How to make the file, and what happens during an update, is in the gauge repo's README (`Ultimate_Gauge_Screens`, "Updates from the phone").

**Before the first build,** make the signing key. The build stops until this is done:

```sh
~/.platformio/penv/Scripts/python tools/make_bundle.py keygen      # in the gauge repo
```

**The first flash with this firmware must be over USB,** because the partition table has changed to two app slots. The odometer is in the `nvs` partition, which hasn't moved and which a normal flash leaves alone. **Never use `erase-flash`.** To be safe, write down the mileage and save a copy first:

```sh
python -m esptool --chip esp32p4 read_flash 0x9000 0x6000 odometer_backup.bin
```

To put it back, use `write_flash 0x9000 odometer_backup.bin`.

**When it runs:** by itself, once the file has been checked and the vehicle has been still, out of gear and not charging for 3 s (`unsafe_to_update()` in `main.c`). It gives up if that takes over 3 minutes. **If ZombieVerter isn't sending those frames, as on a bench, nothing checks that the vehicle is parked,** so start an update from the phone only when it is.

**Choosing screens:** the app can leave any screen out, and by default leaves out those that already have the file's version. The speedo logs each gauge's progress and errors under the tag `UPDATE`.

**New speedo firmware is on trial** until the gauge screen is up, BLE is advertising and something has been received on CAN. If that takes over a minute, or it restarts first, the bootloader goes back to the old version. Firmware flashed over USB isn't on trial.

**BLE service** `a7250010-cdb1-4f0a-9045-3b413411711a`, beside the style service:

| | UUID | Access | Value |
|---|---|---|---|
| Control | `a7250011-...` | write | Begin or resume an upload, cancel |
| Data | `a7250012-...` | write without response | 4-byte offset, then part of the file |
| Status | `a7250013-...` | read, notify | Phase, bytes received, and each screen's version, progress and error |

The exact bytes are in `main/update/ble_update.h` and `update.h`.

**Code,** all in `main/update/`: `update.c` runs the update, `update_bundle.c` checks the file (desktop test in `test_bundle.c`), `ble_update.c` is the BLE service. `gu_protocol` and `gu_sender` are copies from the gauge repo's `shared/GaugeUpdate/src`: keep them identical. Raise the version in `FW_MARKER` in `main.c` for every release.

## Odometer, ZombieVerter settings and immobiliser

The phone app can set the odometer, change five ZombieVerter settings (`MotActive`, `Gear`, `potmax`, `regenmax`, `regenBrake`) and turn on an immobiliser. The speedo talks to the ZombieVerter by SDO: requests on `0x603`, answers on `0x583`. **The ZombieVerter answers only on its CAN1**, whatever its `CanMapCan` is set to, so the speedo has to be on that bus.

- **Changes need the car parked.** The speedo asks the ZombieVerter for the motor speed and direction first, and refuses unless it is stopped and in neutral or park. `potmax` must also be at least 100 above `potmin`, because at or below it a released pedal can read as throttle.
- **Set is not saved.** A setting works at once but is lost when the ZombieVerter loses power, until the app's **Save** has it store everything in its flash.
- **To offer another setting,** add its id to `ZOMBIE_SETTINGS` in `main/vehicle/zombie.h` and to the app's `vehicle_protocol.dart`.

**The immobiliser** needs no change to the ZombieVerter's firmware. It sets `throtmax` to 0, the last limit applied to the torque request in both directions. Regen, brakes and steering still work.

- While it is on, the ZombieVerter's flash holds `throtmax` = 0, so it starts locked even with the speedo unplugged. A phone that knows the PIN has the speedo set the real value, in memory only.
- The speedo has power only while HV is on. If the ZombieVerter stays powered between drives it is still unlocked at the next start, so the speedo locks it again as soon as it runs. Until then, a second or two, the car could drive.
- It locks only at power-up and only if the car is standing still. Losing the phone, or the speedo restarting, never locks it. Unlocking waits for neutral, park or a released pedal.
- **Saving settings in the ZombieVerter's web interface while unlocked** stores the unlocked `throtmax`. The speedo still locks at the next start, but the car would then drive with the speedo unplugged. Use the app's Save, or turn the immobiliser off and on again.
- **Lock** in the app locks a parked car at once. A phone connecting doesn't unlock it then: that takes **Unlock** in the app, or the next power-up, which is an ordinary start.
- **On the screen:** a locked car shows "LOCKED" in place of the speed, in the look of each style, once the start-up sweep has finished. It is locked well before that. It goes when the car is unlocked, or moves.
- **Way out without a phone or PIN:** set `throtmax` in the web interface. That lasts for the drive.
- **Turn it off before going back to speedo firmware older than 1.0.6,** which can't unlock the car.
- **Bench test:** with no ZombieVerter answering, the app offers to turn the immobiliser on anyway. The screen and phone then work as in the car, but nothing is locked. It turns itself off as soon as a ZombieVerter answers. Turn it off before going back to firmware older than 1.0.7.
- It deters, no more: anyone who can reach the ZombieVerter's web interface or CAN can undo it.

**The app's Status page** shows the ZombieVerter's mode, status and errors, asked for by SDO once a second while the page is open, and the light ECU's inputs and outputs from its frames `0x310` and `0x314`. Error numbers from 10 up depend on the ZombieVerter's version, because `PWMCONFIGERROR` was put in the middle of its list. Versions that have it also have the `uptime` value (2113), so the speedo looks for that.

**Bench test of charge mode:** started on the Status page when no ZombieVerter answers. The speedo then sends the charge port's frame `0x357` with PortState 3, a state of charge in `0x355` that climbs from 60%, and 20 A and 7.2 kW in the shunt's `0x521` and `0x526`. A real BMS or shunt is left to speak for itself. So the speedo and Temps go dark while SOC and Power stay lit, as in the car. It ends when the phone goes away, after ten minutes, or at once if a ZombieVerter answers or a real charge port is heard. While it runs, no update will start.

**Bench test of the side lights:** a switch on the Status page, there when no light ECU is heard. The speedo then sends the light ECU's frame `0x310` with only IN1 on, and dims itself, so all four screens dim as in the car. It ends when the phone goes away, or at once if a real light ECU is heard. It can run together with the test of charge mode.

**BLE service** `a7250020-cdb1-4f0a-9045-3b413411711a`: request `a7250021-...` (write) and status `a7250022-...` (read, notify). The bytes are in `main/vehicle/vehicle.h`. `a7250023-...` (read) is for the Status page, see `live.h`. The PIN never leaves the phone. A key made from it is sent once, when the immobiliser is turned on, and after that the phone only proves it has the key. Turning it on needs a code from the speedo's screen.

**Code,** all in `main/vehicle/`: `zombie.c` is the SDO client and its checks, `immobiliser.c` decides when to lock, `live.c` collects the Status page, `charge_test.c` and `light_test.c` do the bench tests, and all five have desktop tests (`test_*.c`). `vehicle.c` carries out the phone's requests in a task of its own.

## Bench testing and code

Set `DEBUG_STYLE_CYCLE` to 1 in `main/main.c` to cycle the styles every 5 s on the bench, with no button. Nothing is saved while that is on.

**Code:** `main.c` only calls the setters in `main/tach_ui/ui_style.h` (`ui_set_speed_mph`, `ui_set_rpm`, `ui_set_gear`, `ui_set_odo_tenths`). `ui_style.c` keeps the values and passes only the changed ones to the active style in `main/tach_ui/screens/style_*.c`. A style change deletes the old screen before building the new one. To add a style, add it to the enum and `UI_STYLE_NAMES` in `ui_style.h`, write a `style_*.c` with `build`, `update` and `reset`, list it in `s_styles[]` in `ui_style.c`, and add the file to `main/CMakeLists.txt`.

The Antonio font (`main/tach_ui/fonts/ui_font_antonio_*.c`) is by Vernon Adams, and Saira Semi Condensed (`ui_font_terrain_*.c`) is by The Saira Project Authors. Both are under the SIL Open Font License 1.1 (`fonts/OFL-Antonio.txt` and `fonts/OFL-Saira.txt`).

