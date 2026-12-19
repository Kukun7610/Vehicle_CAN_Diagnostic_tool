# 🔧 Build Your Own VCD Tool

Everything you need to wire, flash, and connect your own VCD Tool.

**Contents**
1. [What you need](#1-what-you-need)
2. [Wire it up](#2-wire-it-up)
3. [Flash it](#3-flash-it)
4. [Connect to the vehicle](#4-connect-to-the-vehicle)
5. [First use](#5-first-use)
6. [Troubleshooting](#6-troubleshooting)

Don't want to build one? [Order a ready-to-use unit](https://vcdtool.is-a.software/#order) instead.

---

## 1. What you need

| Qty | Part | Notes |
|---|---|---|
| 1 | **ESP32-C3 Super Mini** [Buy Link](https://www.flyrobo.in/esp32-c3-supermini-development-board-wifi-bluetooth-usb-c-soldered?tracking=uD5akSMCnk2wrH3v8xUQ95xShNEslxQ1L4Dzx5UPEzlfhJZl9ZtyWTFAKcVb5GHd) or **ESP32-WROOM 32** dev board [Buy Link](https://www.flyrobo.in/esp32-38-pin-development-board-cp2102-type-c-wifi-and-bluetooth?tracking=uD5akSMCnk2wrH3v8xUQ95xShNEslxQ1L4Dzx5UPEzlfhJZl9ZtyWTFAKcVb5GHd) | Pick one — this guide covers both |
| 1 | **SN65HVD230** CAN transceiver module [Buy Link](https://www.flyrobo.in/wcmcu-230-can-bus-module-based-on-sn65hvd230?tracking=uD5akSMCnk2wrH3v8xUQ95xShNEslxQ1L4Dzx5UPEzlfhJZl9ZtyWTFAKcVb5GHd) | 3.3 V, matches ESP32 logic levels |
| 4 | Female-to-female jumper wires [Buy Link](https://www.flyrobo.in/40pcs_10cm_female_to_female_jumper_cable_wire_for_arduino?tracking=uD5akSMCnk2wrH3v8xUQ95xShNEslxQ1L4Dzx5UPEzlfhJZl9ZtyWTFAKcVb5GHd) | Board ⇄ transceiver |
| 2 | Female-to-male jumper wires [Buy Link](https://www.flyrobo.in/10cm_male_to_female_jumper_cable_wire_for_arduino?tracking=uD5akSMCnk2wrH3v8xUQ95xShNEslxQ1L4Dzx5UPEzlfhJZl9ZtyWTFAKcVb5GHd) | Transceiver ⇄ vehicle connector |
| 1 | USB-C cable + any 5V power source | Phone charger, power bank, or PC |

[Buy the parts](vcdtool.is-a.software) · [Watch the build video](https://youtu.be/7KZyOaOnmCU)

> ⚠️ Only ESP32-C3 Super Mini and ESP32-WROOM 32 are supported by the web flasher right now. Other ESP32 boards need manual Arduino IDE flashing (see note at the end of Step 3).

---

## 2. Wire it up

Connect your board to the transceiver, then the transceiver to the vehicle's diagnostic connector. Pin numbers differ by board:

### ESP32-C3 Super Mini

| C3 pin | → | SN65HVD230 pin |
|---|---|---|
| `3V3` | 🔴 | `3V3` |
| `GND` | ⚫ | `GND` |
| `GPIO 10` | 🟠 | `CTX` |
| `GPIO 20` | 🔵 | `CRX` |

![Finished wiring](images/wiring-photo.png)

### ESP32-WROOM 32

| WROOM pin | → | SN65HVD230 pin |
|---|---|---|
| `3V3` | 🔴 | `3V3` |
| `GND` | ⚫ | `GND` |
| `GPIO 23` | 🟠 | `CTX` |
| `GPIO 22` | 🔵 | `CRX` |

![Finished wiring](images/diagram-wroom-esp32.png)

### Both boards → Vehicle connector

| SN65HVD230 pin | → | Vehicle connector |
|---|---|---|
| `CANH` | 🟡 | CAN-H pin |
| `CANL` | 🟢 | CAN-L pin |

![Vehicle connector pinout](images/connector-pinout.png) (images/connector-location.png)

**Checklist before powering on:**
- [ ] Board is unplugged from USB while wiring
- [ ] `3V3` → transceiver `3V3` (not 5V)
- [ ] CAN-H and CAN-L aren't swapped
- [ ] No bare wires touching each other

---

## 3. Flash it

The easiest way — flash straight from your browser, no software to install:

1. Go to **[vcdtool.is-a.software](https://vcdtool.is-a.software/#flash)**
2. Plug your board into your PC via USB-C (Chrome or Edge, desktop only)
3. Pick your board (C3 or WROOM-32) from the dropdown
4. Click **Connect & Flash**, select your board's port in the popup, and wait

When it's done, your board will broadcast a Wi-Fi network called **`VCD-Tool`** — that's your confirmation it worked. ✅

> Using a different ESP32 board, or want to flash manually via Arduino IDE instead? See the [Arduino IDE flashing guide](ARDUINO_IDE_FLASHING.md).

---

## 4. Connect to the vehicle

> ⚠️ Switch the vehicle **off** and keep the board **unplugged** while connecting wires.

1. Open the vehicle's boot / under-seat storage
2. Find the diagnostic connector behind the small black cover
3. Connect your CAN-H / CAN-L wires to the matching pins
4. Power the board from a USB power bank, phone, or PC
5. Switch the vehicle on

![Connector location](images/connector-location.png)

---

## 5. First use

1. On your phone or laptop, join Wi-Fi **`VCD-Tool`** (password `123456789`)
2. Open a browser and go to **`http://192.168.4.1`**
3. Wait a moment — the status bar turns green (**ONLINE**) once data starts arriving

| Status | Meaning |
|---|---|
| 🟢 ONLINE | Data arriving normally |
| 🟡 INTERMITTENT | Data arriving with gaps |
| 🔴 OFFLINE | No data yet |

Your phone may warn "no internet" on this Wi-Fi — that's expected, stay connected anyway.

---

## 6. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `VCD-Tool` Wi-Fi not visible | Flash failed, or board not rebooted | Re-flash, then unplug and re-plug |
| Dashboard stays OFFLINE | No CAN data reaching the board | Vehicle must be on; check wiring; try swapping CAN-H/CAN-L |
| Intermittent / yellow status | Loose jumper wire | Reseat wires, avoid long/loose leads |
| Page won't load | Phone using mobile data | Turn on airplane mode, re-enable only Wi-Fi |
| Board feels warm | Normal under load | Unplug between sessions |

Still stuck? [Open an issue on GitHub](https://github.com/Kukun7610/Vehicle_CAN_Diagnostic_tool/issues/new/choose) with your board type and what you're seeing.
