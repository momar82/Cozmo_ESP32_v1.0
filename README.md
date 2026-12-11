# Cozmo_ESP32_v1.0

**Control the original Anki / Digital Dream Labs Cozmo robot directly from a standard ESP32 (`ESP-WROOM-32`) — no phone app, no PC, and no cloud required.**

![Cozmo_ESP32_v1.0 Architecture](docs/images/cozmo/hero_architecture.png)

[![Platform](https://img.shields.io/badge/Platform-ESP32%20(Arduino%20IDE)-00979D?style=flat-square)](docs/ARDUINO_IDE_TUTORIAL.md)
[![Firmware](https://img.shields.io/badge/Cozmo%20Firmware-2381%20%E2%80%93%202457-22c55e?style=flat-square)](CHANGELOG.md)
[![STEM Curriculum](https://img.shields.io/badge/STEM%20Lessons-13%20%C3%97%2090%20min%20(G10%20%26%20G11)-a855f7?style=flat-square)](teaching/README.md)
[![Unit Tests](https://img.shields.io/badge/Protocol%20Tests-64%2F64%20Passing-38bdf8?style=flat-square)](CozmoESP32/test/test_protocol.cpp)
[![License: MIT](https://img.shields.io/badge/License-MIT-fbbf24?style=flat-square)](LICENSE)

---

## Two Main Pillars of This Repository

This repository is organized into **two core sections** for both **Arduino/ESP32 developers** and **STEM educators & students**:

| Pillar | Who It's For | Start Here |
| :--- | :--- | :--- |
| 🛠️ **[Part 1: Technical — Cozmo API for Arduino / ESP32 Development](#part-1-technical--cozmo-api-for-arduino--esp32-development)** | Makers, embedded developers & robotics engineers | **[Arduino IDE Tutorial](docs/ARDUINO_IDE_TUTORIAL.md)** · **[API Reference](docs/API_REFERENCE.md)** · **[Visual Functions Guide](docs/FUNCTIONS_GUIDE.md)** · [`CozmoESP32-v1.0.zip`](releases/CozmoESP32-v1.0.zip) |
| 🎓 **[Part 2: Teaching Materials — 13-Lesson STEM Curriculum (Grade 10 & 11)](#part-2-teaching-materials--complete-stem-curriculum-13--90-min-lessons)** | STEM teachers, high school labs & robotics competitions | **[Curriculum Hub & Teacher Guide](teaching/README.md)** · **[Start Lesson 01](teaching/lessons/Lesson_01_Arduino_IDE_Setup.md)** |

---

# Part 1: Technical — Cozmo API for Arduino / ESP32 Development

## Two Ways to Run `Cozmo_ESP32_v1.0`

| Mode | Best For | How It Works |
| :--- | :--- | :--- |
| **Path A: Direct ESP32 Arduino Code** | Writing custom C++ robotics sketches, autonomous missions, classroom labs | Install `CozmoESP32-v1.0.zip`, include `#include <CozmoESP32.h>`, open any of the **10 ready-to-run Arduino IDE examples** (`01`–`09`), and upload directly to your ESP32! |
| **Path B: Built-in Webpage Demo (`CozmoHotspotController`)** | Instant control from any phone, tablet, or laptop browser | Flash `CozmoHotspotController.ino` to ESP32, connect to Wi-Fi **`Cozmo_ESP32`** (`12345678`), and open **`http://192.168.4.1`** for the 5-tab Web UI, Direct Drive HUD, 3-Cube LED controller, Volume slider, Cozmo Lab, and Web OTA! |

👉 **Follow the complete screenshot-by-screenshot setup guide:** **[Arduino IDE Step-by-Step Tutorial](docs/ARDUINO_IDE_TUTORIAL.md)**

---

## Supported Features on Standard ESP-WROOM-32

### Sensors (8 / 8)
- **Camera:** Live 320×240 grayscale JPEG stream (`0x4C`/`0x66`/`0xF2`) + `/api/cam` Web UI feed
- **Cliff Sensor:** All 4 raw IR cliff channels + hardware auto-stop (`0x60`)
- **Accelerometer & Gyroscope:** Live 3-axis IMU telemetry at 30 Hz (`0xF0`)
- **Robot Battery & Charger State:** Live voltage, `isOnCharger()`, `isCharging()`, `isPickedUp()`, `isFalling()`
- **Cube Battery Voltage:** Live voltage readout (`0xCE`) for all connected cubes
- **Cube Accelerometers & Events:** Live 3-axis accel stream (`0x08`/`0xF5`), moving/stopped (`0xB4`/`0xB5`), tap count (`0xB6`), and up-axis orientation (`0xD7`)
- **Backpack Button (v1.5+):** Live press state and press counter (`0xDB`)

### Actuators (9 / 9)
- **Wheel Motors:** Direct `driveWheels()`, arcade `driveArcade()`, pivot `turnInPlaceAtSpeed()`, `stopAll()`
- **Head & Lift Motors:** Velocity (`moveHead`, `moveLift`) and exact target position (`setHeadAngle`, `setLiftHeight`)
- **128×32 OLED Display:** 13 built-in faces (`FACE_HAPPY`, `FACE_HEARTS`, `FACE_WINK`, …), centered multi-line text, custom shapes (`CozmoDisplay`), and RLE compression
- **Speaker Audio + Volume Control:** `"Hello!"` voice (normalized 99% full scale), chirps, beeps, tones, 4 built-in songs, and 0–100% MAX volume control (includes automatic **STA MTU 576 → 1500 fix** so 762-byte `OutputAudio` frames never drop!)
- **Backpack RGB & Side LEDs:** Solid, Pulse/Breathe, Blink, Wave, Police, independent 3-Zone RGB (`0x03`/`0x11`/`0x98`)
- **Front IR LED:** Headlight toggle (`0x0B`)
- **Light Cube BLE LEDs (All 3+ Cubes):** Multi-cube BLE discovery & 5-slot connection tracked by unique `factoryId` (`0x0A`/`0xF3`/`0x05`/`0xD0`/`0x10`/`0x04`) with Solid, Pulse, Blink, Spin, and current-budget color balancing
- **Charger Platform LEDs:** Supported on slot (`objectType == 13`) when BLE-capable platform hardware is present

### On-Board & Off-Board Capabilities
- **Dual-Mode Wi-Fi (`WIFI_AP_STA`):** Connects to Cozmo's AP (`Cozmo_XXXXXX`) while simultaneously hosting `Cozmo_ESP32` (`192.168.4.1`)
- **Localization & Hardware Path Tracking:** Live `(X, Y, heading)` odometry, `resetOrigin()`, `driveDistanceMm()`, `turnAngleDeg()` (`0x3C`–`0x41`, `0xC6`)
- **NV RAM Calibration Read:** Reads Cozmo's factory camera intrinsics (`fx, fy, cx, cy`) via `0x81`/`0xCD`
- **On-Board ESP32 Vision (`CozmoVision`):** Zero-allocation 160×120 motion detection + Light Cube marker detection & autonomous pickup
- **Webpage Demo Extras:** Visual **Cozmo Lab** block runner, **LLM Action-Tag** executor (`/api/llm`), autonomous sensor reactions, Serial CLI, and **ESP32 Web OTA** updates (`http://192.168.4.1/update`)

### Technical Documentation
| Document | What You'll Find |
| :--- | :--- |
| **[Arduino IDE Step-by-Step Tutorial](docs/ARDUINO_IDE_TUTORIAL.md)** | Screenshot-by-screenshot setup from Arduino IDE installation → `CozmoESP32-v1.0.zip` → Direct Code & Webpage Demo |
| **[Visual Functions Guide](docs/FUNCTIONS_GUIDE.md)** | Illustrated reference of every Cozmo subsystem with C++ snippets and Webpage Demo usage |
| **[Complete API Reference](docs/API_REFERENCE.md)** | Full C++ library API (`CozmoClient`, `CozmoDisplay`, `CozmoVision`), HTTP REST API (`/api/...`), and Serial CLI |
| **[Changelog](CHANGELOG.md)** | Release notes, protocol verification details, and hardware bug fixes |

### Quick Start (30 Seconds)
1. Install **Arduino IDE 2.x** and add the **ESP32 by Espressif Systems** board package.
2. Click **`Sketch → Include Library → Add .ZIP Library...`** and select **`releases/CozmoESP32-v1.0.zip`**.
3. Under **`Tools`**, set **Board:** `ESP32 Dev Module`, **Partition Scheme:** `Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`, **Upload Speed:** `115200`, and your **Port**.
4. Open any sketch in `File → Examples → CozmoESP32`, enter your Cozmo SSID/Password, and click **Upload**.

### Real Hardware Verification
Tested live on **Anki Cozmo (Firmware 2457)** + **ESP-WROOM-32** + **3 Light Cubes**:

| Backpack LED Modes (Real Hardware) | 3 Light Cubes Independent BLE LEDs (Real Hardware) |
| :---: | :---: |
| ![Real Backpack LEDs](docs/images/cozmo/real_backpack_leds.jpg) | ![Real 3 Cubes LEDs](docs/images/cozmo/real_three_cubes_leds.jpg) |

---

# Part 2: Teaching Materials — Complete STEM Curriculum (13 × 90-Min Lessons)

![Cozmo & ESP32 STEM Curriculum Banner](teaching/media/images/stem_course_banner.png)

A complete, classroom-ready **13-lesson STEM robotics course** designed for **90-minute class periods** with **two differentiated tracks in every lesson**:
- 🟢 **Level 1 — Basic (Grade 10):** Simple starter explanations, clear diagrams, animated GIF walkthroughs, and easy-to-copy guided Arduino code boxes.
- 🟣 **Level 2 — Advanced (Grade 11):** Non-blocking `millis()` state machines, 2D odometry math, HSV lighting, BLE games, proportional computer vision, and open-ended engineering challenges.

👉 **Open the full Teacher Guide, Pacing Map & Rubric:** **[`teaching/README.md`](teaching/README.md)**

| Lesson | Topic (90 Minutes Each) | Visuals & Animations |
| :-: | :--- | :--- |
| **01** | **[Setting Up Arduino IDE & Connecting to Cozmo](teaching/lessons/Lesson_01_Arduino_IDE_Setup.md)** | Setup Workflow GIF + IDE Screenshots |
| **02** | **[Introduction to the ESP32 Board (Parts & Pins)](teaching/lessons/Lesson_02_Intro_to_ESP32.md)** | ESP32 Parts GIF + Pinout Blueprint |
| **03** | **[Meet Cozmo — Anatomy & All Robot Functions](teaching/lessons/Lesson_03_Intro_to_Cozmo.md)** | Systems Tour GIF + Cozmo Anatomy Diagram |
| **04** | **["Hello World!" — Your First Cozmo Program](teaching/lessons/Lesson_04_Hello_World.md)** | UDP Handshake GIF + Code Walkthrough |
| **05** | **[Driving & Motors (Wheels, Lift Arm & Head Tilt)](teaching/lessons/Lesson_05_Drive_and_Motors.md)** | Motors/Lift/Head GIF + Joystick Lab |
| **06** | **[Path Tracking & Odometry (Exact Distance & Turns)](teaching/lessons/Lesson_06_Path_Tracking_and_Odometry.md)** | Odometry Square GIF + Waypoint Math |
| **07** | **[OLED Face Display (Expressions, Text & Graphics)](teaching/lessons/Lesson_07_OLED_Face_and_Text.md)** | OLED Faces GIF + Custom HUD Lab |
| **08** | **[Speaker, Voice, Sound Effects, Songs & Volume](teaching/lessons/Lesson_08_Speaker_Voice_and_Audio.md)** | Audio Waveforms GIF + Song Engine |
| **09** | **[Backpack RGB LEDs & Front IR Headlight](teaching/lessons/Lesson_09_Backpack_and_IR_LEDs.md)** | Backpack RGB GIF + Real Hardware Photo |
| **10** | **[Light Cubes via Bluetooth LE (LEDs & Sensors)](teaching/lessons/Lesson_10_Light_Cubes_BLE.md)** | 3-Cube BLE GIF + Real 3-Cube Photo |
| **11** | **[Robot Sensors & Hardware Cliff Auto-Stop](teaching/lessons/Lesson_11_Sensors_and_Cliff_Safety.md)** | Cliff Safety GIF + Autonomous Patrol FSM |
| **12** | **[Camera Stream, Motion Detection & Cube Vision](teaching/lessons/Lesson_12_Camera_and_Vision.md)** | Vision Tracking GIF + P-Controller Lab |
| **13** | **[Capstone — Dual-Mode Web Hotspot & Final Mission](teaching/lessons/Lesson_13_Capstone_Web_Hotspot.md)** | Hotspot Architecture GIF + Web UI Showcase |

---

## Repository Structure

```text
Cozmo_ESP32_v1.0/
├── README.md                          # Project overview: Technical API + STEM Curriculum
├── LICENSE                            # MIT License
├── CHANGELOG.md                       # Version history & key fixes
├── CozmoESP32/                        # [TECHNICAL] Reusable Arduino Library (C++ / ESP32)
│   ├── src/                           # CozmoESP32.h, Client, Protocol, Display, Font, Audio, Vision
│   ├── examples/                      # 10 compile-verified Arduino IDE examples (01–10)
│   └── test/test_protocol.cpp         # 64 golden byte-level C++ unit tests
├── CozmoHotspotController/            # [TECHNICAL] All-in-one Webpage Demo + Hotspot + Web OTA sketch
├── releases/CozmoESP32-v1.0.zip       # [TECHNICAL] 1-click Arduino IDE "Add .ZIP Library" package
├── docs/                              # [TECHNICAL] API Reference, Functions Guide, IDE Tutorial & Images
└── teaching/                          # [TEACHING] Complete 13-Lesson STEM Curriculum (G10 Basic & G11 Adv)
    ├── README.md                      # Curriculum Hub, Pacing Guide, Safety & Rubric
    ├── lessons/                       # Lesson_01 through Lesson_13 (90-min STEM lesson plans)
    └── media/
        ├── images/                    # High-res STEM Banner, ESP32 Pinout & Cozmo Anatomy diagrams
        └── gifs/                      # 13 custom animated GIFs (one tailored per lesson)
```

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
