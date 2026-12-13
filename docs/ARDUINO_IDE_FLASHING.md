# Manual Flashing (Arduino IDE / ESP Flasher)

Use this if you're on a board the [web flasher](https://vcdtool.is-a.software/#flash) doesn't support yet (e.g. YD-ESP32-S3-N16R8), or you prefer flashing from your computer.

## Option A: ESP Flasher app

1. Download the `.bin` file for your board from [Releases](https://github.com/Kukun7610/Vehicle_CAN_Diagnostic_tool/releases)
2. Connect your board via USB
3. Open the **ESP Flasher** application
4. Select the correct COM/Serial port
5. Select your board's `.bin` file and click **Flash**
6. Unplug and re-plug the board to restart it
7. Check your phone for a Wi-Fi network named `VCD-Tool` — if it appears, it worked ✅

## Option B: Arduino IDE

### Install the ESP32 board package
1. Install [Arduino IDE 2.x](https://www.arduino.cc/en/software)
2. Open **File → Preferences**, add this to *Additional boards manager URLs*:
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
3. Open **Tools → Board → Boards Manager**, search **esp32** (by Espressif Systems), click **Install**

No extra libraries needed — `WiFi`, `WebServer` and the CAN driver ship with the ESP32 core.

### Open and configure the sketch
1. Download the `.ino` source for your board from [Releases](https://github.com/Kukun7610/Vehicle_CAN_Diagnostic_tool/releases)
2. Open it in Arduino IDE
3. Set board options:

   | Setting | Value |
   |---|---|
   | Board | **ESP32C3 Dev Module** (C3) or **ESP32 Dev Module** (WROOM) |
   | USB CDC On Boot | **Enabled** |
   | Upload Speed | 921600 (use 115200 if uploads fail) |
   | Port | Your board's COM / /dev/tty port |

### Upload
1. Connect via a USB-C **data** cable (not charge-only)
2. Click **Upload**, wait for "Hard resetting via RTS pin…"
3. If upload won't start: hold **BOOT**, tap **RESET**, release **BOOT**, try again
4. Unplug and re-plug the board
5. Check for the `VCD-Tool` Wi-Fi network — if it appears, it worked ✅
