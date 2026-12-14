# Cozmo_ESP32_v1.0

**Control the original Anki / Digital Dream Labs Cozmo robot directly from a standard ESP32 (`ESP-WROOM-32`) — no phone app, no PC, and no cloud required.**

![Cozmo_ESP32_v1.0 Architecture](docs/images/cozmo/hero_architecture.png)

[![Platform](https://img.shields.io/badge/Platforms-ESP32%20%7C%20Arduino%20MKR1000%20%7C%20WiFiNINA%20%7C%20UNO%20R4%20WiFi-00979D?style=flat-square)](docs/MKR1000_API_AND_BOARDS.md)
[![Version](https://img.shields.io/badge/Release-v1.1.0-0ea5e9?style=flat-square)](CHANGELOG.md)
[![Firmware](https://img.shields.io/badge/Cozmo%20Firmware-2381%20%E2%80%93%202457-22c55e?style=flat-square)](CHANGELOG.md)
[![STEM Curriculum](https://img.shields.io/badge/STEM%20Lessons-13%20%C3%97%2090%20min%20(G10%20%26%20G11)-a855f7?style=flat-square)](teaching/README.md)
[![Unit Tests](https://img.shields.io/badge/Protocol%20Tests-64%2F64%20Passing-38bdf8?style=flat-square)](CozmoESP32/test/test_protocol.cpp)
[![License: MIT](https://img.shields.io/badge/License-MIT-fbbf24?style=flat-square)](LICENSE)

---

## Two Main Pillars of This Repository

This repository is organized into **two core sections** for both **Arduino/ESP32 developers** and **STEM educators & students**:

| Pillar | Who It's For | Start Here |
| :--- | :--- | :--- |
| 🛠️ **[Part 1: Technical — ESP32 Cozmo API & Hotspot Demo](#part-1-technical--cozmo-api-for-arduino--esp32-development)** | ESP32 developers & makers wanting dual-mode Wi-Fi hotspot | **[Arduino IDE Tutorial](docs/ARDUINO_IDE_TUTORIAL.md)** · **[ESP32 API Reference](docs/API_REFERENCE.md)** · **[Visual Functions Guide](docs/FUNCTIONS_GUIDE.md)** · [`CozmoESP32-v1.0.zip`](releases/CozmoESP32-v1.0.zip) |
| ⚡ **[NEW v1.1: Arduino MKR1000 + Multi-Board API & USB-Serial AI Web Tester](#new-in-v110--arduino-mkr1000--multi-board-api-ai-vision--cube-carry)** | Arduino MKR1000, MKR WiFi 1010, Nano 33 IoT, UNO R4 WiFi, Pico W users | **[MKR1000 API & Compatible Boards](docs/MKR1000_API_AND_BOARDS.md)** · **[Illustrated USB-Serial Web Tester Guide](docs/MKR1000_WEB_TESTER_GUIDE.md)** · [`CozmoMKR1000-v1.1.zip`](releases/CozmoMKR1000-v1.1.zip) |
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
| **[MKR1000 API & Multi-Board Compatibility](docs/MKR1000_API_AND_BOARDS.md)** | **`CozmoMKRClient` C++ API**, USB-Serial & HTTP REST API, SAMD21 Flash Wi-Fi storage, and **10+ supported Arduino boards** (`MKR1000`, `MKR WiFi 1010`, `Nano 33 IoT`, `UNO R4 WiFi`, `Nano RP2040`, `ESP32`, `Pico W`) |
| **[Illustrated MKR1000 Web Tester Guide](docs/MKR1000_WEB_TESTER_GUIDE.md)** | Real live screenshots of all 6 webpage tabs over USB Serial, AI Cube QR & Charger recognition, Cube Carry detection, Charger Auto-Dock & Flash Wi-Fi setup |
| **[Arduino IDE Step-by-Step Tutorial](docs/ARDUINO_IDE_TUTORIAL.md)** | Screenshot-by-screenshot setup from Arduino IDE installation → `CozmoESP32-v1.0.zip` → Direct Code & Webpage Demo |
| **[Visual Functions Guide](docs/FUNCTIONS_GUIDE.md)** | Illustrated reference of every Cozmo subsystem with C++ snippets and Webpage Demo usage |
| **[Complete ESP32 API Reference](docs/API_REFERENCE.md)** | Full C++ library API (`CozmoClient`, `CozmoDisplay`, `CozmoVision`), HTTP REST API (`/api/...`), and Serial CLI |
| **[Changelog](CHANGELOG.md)** | Release notes (`v1.1.0` + `v1.0.0`), protocol verification details, and hardware bug fixes |

---

# NEW in v1.1.0 — Arduino MKR1000 + Multi-Board API, AI Vision & Cube Carry

![Arduino MKR1000 to Cozmo USB-Serial Architecture](docs/images/mkr1000/mkr1000_usb_serial_architecture.png)

Now you can run the full Cozmo robotics stack on an **Arduino MKR1000 WiFi** (and **10+ other Arduino Wi-Fi boards**) using the new **`CozmoMKR1000`** Arduino library (`releases/CozmoMKR1000-v1.1.zip`) and the companion **USB-Serial Web Tester (`MKR1000WebTester/`)**:

### Highlights of the v1.1.0 Update
- **Portable `CozmoMKR1000` C++ API & Multi-Board Support:** Works natively on **Arduino MKR1000** (`WiFi101` FW `19.6.1`), and switches with a **single `#define`** to **Arduino MKR WiFi 1010**, **Nano 33 IoT**, **Nano RP2040 Connect** (`COZMO_USE_WIFININA`), **Arduino UNO R4 WiFi** (`COZMO_USE_WIFIS3`), **ESP32 / Nano ESP32**, and **Raspberry Pi Pico W** (`COZMO_USE_WIFI_GENERIC`). 👉 **[Full Board Compatibility Matrix & API Reference](docs/MKR1000_API_AND_BOARDS.md)**
- **Stack-Safe SAMD21 Architecture (`18.3 KB` Free SRAM):** Bit-packed `512 B` OLED framebuffer (`8×` smaller stack) + `8 KB` single-frame camera buffer (`2.4 fps` 320×240 stream over USB Serial with zero crashes across 62,000+ UDP packets).
- **Permanent Flash Wi-Fi Configuration (`WIFI_SAVE`):** Save any new Cozmo's Wi-Fi Name & Password from the webpage (**📶 Wi-Fi Setup**) directly into SAMD21 internal Flash — **survives full MKR1000 power-off** and auto-connects directly to the new Cozmo on next boot!
- **Real-Time Cube QR & Charger Home AI Vision:** Live labeled bounding boxes, distance (`mm`), and bearing (`°`) for **Cube 1 (Paperclip)**, **Cube 2 (Anglepoise Lamp)**, **Cube 3 (Deli Slicer)**, and **Charger Home** on Cozmo's live camera stream.
- **Multi-Sensor Cube Carry Detection ("Which Cube is Carried?"):** Combines **BLE Light Cube accelerometer `moves` counters**, a **stationary lift-wiggle test**, and **camera ground-check** to verify carry success and report the **exact Cube ID + BLE Slot + Factory ID**.
- **Autonomous Charger Control & Full Delivery Demo:** **Force Leave Charger** (`CLIFF 0` over dark dock lip), **Search for Charger**, **Search & Go To Charger (Auto-Dock)**, **Pick Up / Verify / Put Down Cube**, and **1-Click Full Delivery Demo**.
- **Live-RX Connection Watchdog:** Requires both fresh telemetry and actively advancing Cozmo UDP `rx` packets so the UI never shows a stale/false connection.

![Autonomous Cube Carry Detection and Charger Auto-Dock Pipeline](docs/images/mkr1000/cube_carry_and_charger_flow.png)

### Live Hardware Screenshots (Webpage over USB Serial)

| Real-Time Cube 3 AI Vision & Cube Carry Detection | Dual Cube 1 AI Vision & Charger Ramp Auto-Docking |
| :---: | :---: |
| ![Cube 3 AI Vision and Carry UI](docs/images/mkr1000/web_vision_cube3_and_carry.png) | ![Cube 1 Vision and Charger Docking](docs/images/mkr1000/web_vision_dual_cube1_and_docking.png) |

| Full 8-Step Auto Test (4/4 BLE Cubes Verified) | Permanent MKR1000 Flash Wi-Fi & Live Serial Console |
| :---: | :---: |
| ![Full Auto Test Suite](docs/images/mkr1000/web_full_auto_test.png) | ![Flash Wi-Fi and Serial Console](docs/images/mkr1000/web_sensors_flash_wifi_serial.png) |

👉 **[Read the Complete Illustrated USB-Serial Web Tester Guide →](docs/MKR1000_WEB_TESTER_GUIDE.md)**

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
├── README.md                          # Project overview: ESP32 + MKR1000 API + STEM Curriculum
├── LICENSE                            # MIT License
├── CHANGELOG.md                       # Version history (v1.1.0 & v1.0.0) & key fixes
├── CozmoESP32/                        # [ESP32] Reusable Arduino Library (C++ / Dual-Mode Wi-Fi)
│   ├── src/                           # CozmoESP32.h, Client, Protocol, Display, Font, Audio, Vision
│   ├── examples/                      # 10 compile-verified Arduino IDE examples (01–10)
│   └── test/test_protocol.cpp         # 64 golden byte-level C++ unit tests
├── CozmoHotspotController/            # [ESP32] All-in-one Dual-Mode Webpage Demo + Hotspot + Web OTA
├── CozmoMKR1000/                      # [MKR1000 & MULTI-BOARD] Portable Arduino Library (WiFi101/NINA/S3/WiFi)
│   ├── src/                           # CozmoMKR1000.h, CozmoMKRClient, bit-packed CozmoDisplay, Protocol, Audio
│   └── examples/                      # 01_MKR1000_FullController (Flash Wi-Fi + Cam) & 02_QuickStart_HelloDrive
├── MKR1000WebTester/                  # [USB-SERIAL WEB UI] 6-Tab Web Tester + PyCozmo AI Vision & Missions
│   ├── cozmo_mkr_webapp.py            # Local HTTP/MJPEG server + USB-Serial bridge + Dual Cameras
│   ├── cozmo_vision_missions.py       # Cube 1/2/3 & Charger Home vision + Carry Detector + Auto-Dock
│   └── requirements.txt               # Python dependencies
├── releases/
│   ├── CozmoESP32-v1.0.zip            # 1-click Arduino IDE ZIP library for ESP32
│   └── CozmoMKR1000-v1.1.zip          # 1-click Arduino IDE ZIP library for MKR1000 & compatible boards
├── docs/                              # Technical Guides, API References, Board Matrix & Live Screenshots
│   ├── MKR1000_API_AND_BOARDS.md      # MKR1000 C++ / Serial / REST API + 10+ Compatible Boards Matrix
│   ├── MKR1000_WEB_TESTER_GUIDE.md    # Illustrated USB-Serial Web Tester & Autonomous Missions Guide
│   ├── API_REFERENCE.md               # ESP32 C++ & Hotspot REST API Reference
│   ├── FUNCTIONS_GUIDE.md             # Visual Cozmo Subsystems Guide
│   ├── ARDUINO_IDE_TUTORIAL.md        # Step-by-step Arduino IDE Setup Tutorial
│   └── images/                        # Architecture diagrams, mission flows & live hardware captures
└── teaching/                          # [TEACHING] Complete 13-Lesson STEM Curriculum (G10 Basic & G11 Adv)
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
