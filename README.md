# Cozmo_ESP32_v1.0

**Control the original Anki / Digital Dream Labs Cozmo robot directly from a standard ESP32 (`ESP-WROOM-32`) — no phone app, no PC, and no cloud required.**

![Cozmo_ESP32_v1.0 Architecture](docs/images/cozmo/hero_architecture.png)

[![Platform](https://img.shields.io/badge/Platform-ESP32%20(Arduino%20IDE)-00979D?style=flat-square)](docs/ARDUINO_IDE_TUTORIAL.md)
[![Firmware](https://img.shields.io/badge/Cozmo%20Firmware-2381%20%E2%80%93%202457-22c55e?style=flat-square)](CHANGELOG.md)
[![Unit Tests](https://img.shields.io/badge/Protocol%20Tests-64%2F64%20Passing-38bdf8?style=flat-square)](CozmoESP32/test/test_protocol.cpp)
[![License: MIT](https://img.shields.io/badge/License-MIT-fbbf24?style=flat-square)](LICENSE)

---

## Two Ways to Use This Project

| Mode | Best For | How It Works |
|---|---|---|
| **Path A: Direct ESP32 Arduino Code** | Writing your own C++ robotics sketches, classroom labs, autonomous missions | Install `CozmoESP32-v1.0.zip`, include `#include <CozmoESP32.h>`, open any of the **10 ready-to-run Arduino IDE examples** (`01`–`09`), and upload directly to your ESP32! |
| **Path B: Built-in Webpage Demo (`CozmoHotspotController`)** | Instant control from any phone, tablet, or laptop browser | Flash `CozmoHotspotController.ino` to ESP32, connect to Wi-Fi **`Cozmo_ESP32`** (`12345678`), and open **`http://192.168.4.1`** for the 5-tab Web UI, Direct Drive HUD, 3-Cube LED controller, Volume slider, Cozmo Lab, and Web OTA! |

👉 **Follow the complete screenshot-by-screenshot guide:** **[Arduino IDE Step-by-Step Tutorial (Step 1 → Final Step)](docs/ARDUINO_IDE_TUTORIAL.md)**

---

## Supported Features on Standard ESP-WROOM-32

### Sensors (8 / 8)
- **Camera:** Live 320×240 grayscale JPEG stream (`0x4C`/`0x66`/`0xF2`) + `/api/cam` Web UI feed
- **Cliff Sensor:** All 4 raw IR cliff channels + hardware auto-stop (`0x60`)
- **Accelerometer & Gyroscope:** Live 3-axis IMU telemetry at 30 Hz (`0xF0`)
- **Robot Battery & Charger State:** Live voltage, `isOnCharger()`, `isCharging()`, `isPickedUp()`, `isFalling()`
- **Cube Battery Voltage:** Live voltage readout (`0xCE`, e.g., `1.47V`, `1.52V`) for all connected cubes
- **Cube Accelerometers & Events:** Live 3-axis accel stream (`0x08`/`0xF5`), moving/stopped (`0xB4`/`0xB5`), tap count (`0xB6`), and up-axis orientation (`0xD7`)
- **Backpack Button (v1.5+):** Live press state and press counter (`0xDB`)

### Actuators (9 / 9)
- **Wheel Motors:** Direct `driveWheels()`, arcade `driveArcade()`, pivot `turnInPlaceAtSpeed()`, `stopAll()`
- **Head & Lift Motors:** Velocity (`moveHead`, `moveLift`) and exact target position (`setHeadAngle`, `setLiftHeight`)
- **128×32 OLED Display:** Built-in faces (`FACE_HAPPY`, `FACE_HEARTS`, `FACE_WINK`, …), centered multi-line text, custom shapes, and auto-blinking Living Eyes
- **Speaker Audio + Volume Control:** `"Hello!"` voice (normalized 99% full scale), chirps, beeps, 4 built-in songs (Mario, Star Wars, Birthday, Ode to Joy), and 0–100% MAX volume control (includes automatic **STA MTU 576 → 1500 fix** so 762-byte `OutputAudio` frames never drop!)
- **Backpack RGB & Side LEDs:** Solid, Breathe, Blink, Wave, Police, Rainbow, independent 3-Zone RGB (`0x03`/`0x11`/`0x98`)
- **Front IR LED:** Headlight toggle (`0x0B`)
- **Light Cube BLE LEDs (All 3+ Cubes):** Multi-cube BLE discovery & 5-slot connection tracked by unique `factoryId` (`0x0A`/`0xF3`/`0x05`/`0xD0`/`0x10`/`0x04`) with Solid, Pulse, Blink, Spin, and current-budget color balancing
- **Charger Platform LEDs:** Supported on slot (`objectType == 13`) when BLE-capable platform hardware is present

### On-Board & Off-Board Capabilities
- **Dual-Mode Wi-Fi (`WIFI_AP_STA`):** Connects to Cozmo's AP (`Cozmo_XXXXXX`) while simultaneously hosting `Cozmo_ESP32` (`192.168.4.1`)
- **Localization & Hardware Path Tracking:** Live `(X, Y, heading)` odometry, `resetOrigin()`, `driveDistanceMm()`, `turnAngleDeg()` (`0x3C`–`0x41`, `0xC6`)
- **NV RAM Calibration Read:** Reads Cozmo's factory camera intrinsics (`fx, fy, cx, cy`) via `0x81`/`0xCD`
- **On-Board ESP32 Vision (`CozmoVision`):** Zero-allocation 160×120 motion detection + Light Cube marker detection & autonomous pickup
- **Webpage Demo Extras:** Visual **Cozmo Lab** block runner, **LLM Action-Tag** executor (`/api/llm`), autonomous sensor reactions, Serial CLI, and **ESP32 Web OTA** updates (`http://192.168.4.1/update`)

---

## Documentation & Guides

| Document | What You'll Find |
|---|---|
| **[Arduino IDE Step-by-Step Tutorial](docs/ARDUINO_IDE_TUTORIAL.md)** | Complete visual guide with screenshots from installing Arduino IDE & ESP32 boards → importing `CozmoESP32-v1.0.zip` → running **Direct Code (Path A)** and the **Webpage Demo (Path B)** |
| **[Visual Functions Guide](docs/FUNCTIONS_GUIDE.md)** | Illustrated explanation of every Cozmo function (Motors, Path Tracking, OLED, Speaker, Backpack & 3-Cube LEDs, Sensors, Camera Vision) with both C++ code and Webpage usage |
| **[Complete API Reference](docs/API_REFERENCE.md)** | Full C++ library API (`CozmoClient`, `CozmoDisplay`, `CozmoVision`), HTTP REST API (`/api/...`), and Serial Monitor CLI reference |
| **[Changelog](CHANGELOG.md)** | Release notes, protocol verification details, and hardware bug fixes |

---

## Repository Structure

```text
Cozmo_ESP32_v1.0/
├── README.md                          # Project overview (this file)
├── LICENSE                            # MIT License
├── CHANGELOG.md                       # Version history & key fixes
├── CozmoESP32/                        # Reusable Arduino Library (C++ / ESP32)
│   ├── library.properties
│   ├── keywords.txt                   # Arduino IDE syntax highlighting
│   ├── src/
│   │   ├── CozmoESP32.h               # Single umbrella include header
│   │   ├── CozmoClient.h / .cpp       # Wi-Fi, UDP ARQ, MTU fix, motors, LEDs, cubes, audio, sensors
│   │   ├── CozmoProtocol.h / .cpp     # Pure C++ Cozmo UDP packet encoders/decoders (zero Arduino deps)
│   │   ├── CozmoDisplay.h / .cpp      # 128x32 OLED framebuffer, faces, shapes, RLE encoder
│   │   ├── CozmoFont.h                # Built-in 5x7 bitmap font
│   │   ├── CozmoAudioData.h           # 99% normalized u-law "Hello!" voice waveform
│   │   └── CozmoVision.h / .cpp       # MiniGray->JPEG, half-IDCT decoder, cube & motion detection
│   ├── examples/                      # 10 compile-verified Arduino IDE examples
│   │   ├── 01_Connect_And_Status/
│   │   ├── 02_Drive_And_Motors/
│   │   ├── 03_Path_Tracking_And_Localization/
│   │   ├── 04_OLED_Face_And_Text/
│   │   ├── 05_Speaker_Voice_Songs_Volume/
│   │   ├── 06_Backpack_And_IR_LEDs/
│   │   ├── 07_Light_Cubes_BLE_LEDs_And_Sensors/
│   │   ├── 08_Robot_Sensors_And_Cliff_Safety/
│   │   ├── 09_Camera_And_Motion_Detection/
│   │   └── 10_Full_Web_Hotspot_Controller/
│   └── test/
│       └── test_protocol.cpp          # 64 golden byte-level C++ unit tests
├── CozmoHotspotController/            # All-in-one Webpage Demo + Hotspot + Web OTA sketch
│   └── CozmoHotspotController.ino
├── releases/
│   └── CozmoESP32-v1.0.zip            # 1-click Arduino IDE "Add .ZIP Library" package
└── docs/
    ├── ARDUINO_IDE_TUTORIAL.md
    ├── API_REFERENCE.md
    ├── FUNCTIONS_GUIDE.md
    └── images/
        ├── ide/                       # Step-by-step Arduino IDE + Webpage Demo screenshots
        └── cozmo/                     # Explanatory Cozmo diagrams & real hardware test photos
```

---

## Quick Start (30 Seconds)

1. Install **Arduino IDE 2.x** and add the **ESP32 by Espressif Systems** board package.
2. In Arduino IDE, click **`Sketch → Include Library → Add .ZIP Library...`** and select **`releases/CozmoESP32-v1.0.zip`**.
3. Under **`Tools`**, set:
   - **Board:** `ESP32 Dev Module`
   - **Partition Scheme:** `Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`
   - **Upload Speed:** `115200`
   - **Port:** your ESP32 USB-Serial port
4. Choose your path:
   - **Direct Code:** Open `File → Examples → CozmoESP32 → 05_Speaker_Voice_Songs_Volume`, enter your Cozmo SSID/Password, and click **Upload**.
   - **Webpage Demo:** Open `CozmoHotspotController/CozmoHotspotController.ino`, click **Upload**, join Wi-Fi **`Cozmo_ESP32`** (password `12345678`), and open **`http://192.168.4.1`**.

---

## Real Hardware Verification

Tested live on **Anki Cozmo (Firmware 2457)** + **ESP-WROOM-32** + **3 Light Cubes**:

| Backpack LED Modes (Real Hardware) | 3 Light Cubes Independent BLE LEDs (Real Hardware) |
|---|---|
| ![Real Backpack LEDs](docs/images/cozmo/real_backpack_leds.jpg) | ![Real 3 Cubes LEDs](docs/images/cozmo/real_three_cubes_leds.jpg) |

---

## Running the Host Unit Tests

`CozmoProtocol.cpp` has zero Arduino dependencies and includes **64 golden byte tests** matched against [PyCozmo](https://github.com/zayfod/pycozmo):

```bash
c++ -std=c++17 -ICozmoESP32/src CozmoESP32/src/CozmoProtocol.cpp CozmoESP32/test/test_protocol.cpp -o /tmp/test_protocol && /tmp/test_protocol
```

---

## Credits & License

- Protocol framing and packet layouts are based on the open-source [PyCozmo](https://github.com/zayfod/pycozmo) project.
- Released under the [MIT License](LICENSE).
