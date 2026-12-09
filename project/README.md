Esp32 Round Display for a digital gauge cluster
https://youtu.be/t7H6pevep40

1. Install [visual studio code](https://code.visualstudio.com/Download)
2. Install the ESP-IDF extension(shown here: https://www.waveshare.com/wiki/ESP32-P4-WIFI6-Touch-LCD-3.4C#Introduction_to_ESP-IDF_and_Environment_Setup_.28VSCode_Column.29)
    * Open VSCode Package Manager
    * Search for the official ESP-IDF ide extension
3. Open this repo folder in VS code
4. Plug in Esp32-P4/screen via usb c
5. Set target device to esp32p4(see "Description of Bottom Toolbar of VSCode User Interface" in the waveshare link above)
6. Build 

7. Flash

## Display styles

The speedo has three looks, which show the same values (speed, RPM, gear and odometer):

| # | Style | Look |
|---|-------|------|
| 0 | Modern | The original screen |
| 1 | Classic | Smiths / Series Land Rover: speed dial and needle with a digital mph window, rev counter sub-dial with a red zone, R/N/D lamps, drum odometer |
| 2 | LCARS | Segmented RPM band (orange, gold, red), large speed, R/N/D pills, ODO row, in the Antonio font |

**Style button:** a push button on the light ECU's IN3 input, read from its status frame `0x310` (byte 0, bit 2). Each press moves to the next style. The Ultimate Gauge screens read the same bit, so all the screens switch together. A second press within 250 ms is ignored, and a button held at power-up does nothing. The style is saved in NVS (namespace `ui`, key `style`) when it changes, and restored at boot. Presses during the boot splash are applied once the startup sweep begins.

Set `DEBUG_STYLE_CYCLE` to 1 in `main/main.c` to cycle the styles every 5 s on the bench, with no button. Nothing is saved while that is on.

**Code:** `main.c` only calls the setters in `main/tach_ui/ui_style.h` (`ui_set_speed_mph`, `ui_set_rpm`, `ui_set_gear`, `ui_set_odo_tenths`). `ui_style.c` keeps the values and passes only the changed ones to the active style in `main/tach_ui/screens/style_*.c`. A style change deletes the old screen before building the new one. To add a style, add it to the enum in `ui_style.h`, write a `style_*.c` with `build`, `update` and `reset`, list it in `s_styles[]` in `ui_style.c`, and add the file to `main/CMakeLists.txt`.

The Antonio font (`main/tach_ui/fonts/ui_font_antonio_*.c`) is by Vernon Adams, under the SIL Open Font License 1.1 (`fonts/OFL-Antonio.txt`).

