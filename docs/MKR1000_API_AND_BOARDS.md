# Arduino MKR1000 Cozmo API & Compatible Boards Guide

This document is the complete technical reference for **`CozmoMKR1000`** (`v1.1.0`), a lightweight, stack-safe C++ Arduino library and USB-Serial bridge API for controlling the original **Anki / Digital Dream Labs Cozmo** directly over Wi-Fi UDP (`172.31.1.1:5551`) — with **zero PC Wi-Fi bridge** and **18.3 KB free SRAM** on SAMD21.

![Arduino MKR1000 to Cozmo USB-Serial Architecture](images/mkr1000/mkr1000_usb_serial_architecture.png)

---

## 1. Supported Arduino & Microcontroller Boards

Because `CozmoMKRClient` isolates the Wi-Fi radio behind standard Arduino `WiFi` + `WiFiUDP` calls and a compile-time backend macro, **the exact same `CozmoMKR1000` C++ API runs across 10+ Arduino-compatible Wi-Fi boards**.

### Full Compatibility Matrix

| Board | MCU / Flash / SRAM | Wi-Fi Radio | Library Macro (`#define` before `#include <CozmoMKR1000.h>`) | Required Wi-Fi Library | Dual AP+STA Hotspot? | Persistent Wi-Fi Storage | Status |
| :--- | :--- | :--- | :--- | :--- | :---: | :--- | :--- |
| **Arduino MKR1000 WiFi** | SAMD21 (48 MHz) · 256 KB / 32 KB | ATWINC1500 | *(default — none needed)* | `WiFi101` (`>= 0.16.1`, FW **`19.6.1`**) | No (STA only → USB-Serial Web UI) | Built-in SAMD21 NVMCTRL Flash (`256 B` row) | ✅ **Hardware Verified Live** |
| **Arduino MKR WiFi 1010** | SAMD21 (48 MHz) · 256 KB / 32 KB | u-blox NINA-W102 (ESP32) | `#define COZMO_USE_WIFININA` | `WiFiNINA` | No (STA only → USB-Serial Web UI) | Built-in SAMD21 NVMCTRL Flash | ✅ **Supported (1-line macro)** |
| **Arduino Nano 33 IoT** | SAMD21 (48 MHz) · 256 KB / 32 KB | u-blox NINA-W102 (ESP32) | `#define COZMO_USE_WIFININA` | `WiFiNINA` | No (STA only → USB-Serial Web UI) | Built-in SAMD21 NVMCTRL Flash | ✅ **Supported (1-line macro)** |
| **Arduino UNO R4 WiFi** | Renesas RA4M1 (48 MHz) · 256 KB / 32 KB | ESP32-S3 coprocessor | `#define COZMO_USE_WIFIS3` | `WiFiS3` (built-in core) | No (STA only → USB-Serial Web UI) | Built-in RA4M1 `EEPROM` library (8 KB Data Flash) | ✅ **Supported (1-line macro)** |
| **Arduino Nano RP2040 Connect** | RP2040 (133 MHz) · 16 MB / 264 KB | u-blox NINA-W102 | `#define COZMO_USE_WIFININA` | `WiFiNINA` | No (STA only → USB-Serial Web UI) | `EEPROM` / LittleFS | ✅ **Supported (1-line macro)** |
| **Arduino MKR Zero + WiFi101 Shield** | SAMD21 · 256 KB / 32 KB | ATWINC1500 | *(default)* | `WiFi101` (FW **`19.6.1`**) | No | Built-in SAMD21 NVMCTRL Flash | ✅ **Drop-in Compatible** |
| **Arduino Zero / Due + WiFi101 Shield** | SAMD21 / SAM3X8E · 256–512 KB / 32–96 KB | ATWINC1500 | *(default)* | `WiFi101` (FW **`19.6.1`**) | No | SAMD21 Flash / `DueFlashStorage` | ✅ **Drop-in Compatible** |
| **Adafruit Feather M0 WiFi** | SAMD21 · 256 KB / 32 KB | ATWINC1500 | *(default + `WiFi.setPins(8,7,4,2)`)* | `WiFi101` (FW **`19.6.1`**) | No | Built-in SAMD21 NVMCTRL Flash | ✅ **Supported** |
| **Arduino UNO WiFi Rev2** | ATmega4809 · 48 KB / 6 KB | u-blox NINA-W102 | `#define COZMO_USE_WIFININA` | `WiFiNINA` | No | Built-in Hardware EEPROM (256 B) | ⚠️ **Partial** *(disable camera buffer & STL vectors; motors/LEDs/OLED only due to 6 KB SRAM)* |
| **ESP32 / ESP32-S3 / Arduino Nano ESP32** | Xtensa/RISC-V (240 MHz) · 4–16 MB / 320–520 KB | Integrated ESP32 Wi-Fi | `#define COZMO_USE_WIFI_GENERIC` *(or use `CozmoESP32`)* | `WiFi` (Espressif core) | ✅ **Yes (`WIFI_AP_STA`)** | `Preferences` (NVS) | ✅ **Hardware Verified (`CozmoESP32`)** |
| **Raspberry Pi Pico W / Pico 2 W** | RP2040 / RP2350 · 2–4 MB / 264–520 KB | Infineon CYW43439 | `#define COZMO_USE_WIFI_GENERIC` | `WiFi` (Earle Philhower core) | ⚠️ SoftAP+STA experimental | `EEPROM` / LittleFS | ✅ **Supported (1-line macro)** |
| **Arduino Uno R3 / Nano / Mega 2560** | AVR ATmega328P / 2560 · 2–8 KB SRAM | None built-in | — | — | No | — | ❌ **Not Supported** *(insufficient RAM & no native Wi-Fi UDP stack)* |

### Switching Boards in Your Sketch (1 Line)

```cpp
// Uncomment ONE line if NOT using Arduino MKR1000 / WiFi101:
// #define COZMO_USE_WIFININA      // MKR WiFi 1010, Nano 33 IoT, Nano RP2040 Connect
// #define COZMO_USE_WIFIS3        // Arduino UNO R4 WiFi
// #define COZMO_USE_WIFI_GENERIC  // ESP32, ESP32-S3, Arduino Nano ESP32, Pico W

#include <CozmoMKR1000.h>
```

> **Important for Arduino MKR1000 (Model B `ChipID = 0x1503A0`):**
> Older MKR1000 boards ship with ATWINC1500 radio firmware `19.4.4`, which hangs in `WL_IDLE_STATUS` when joining Cozmo's SoftAP. Update your MKR1000 radio firmware to official Arduino **`19.6.1`** (`m2m_aio_3a0.bin`) using Arduino IDE's **Tools → WiFi101 / WiFiNINA Firmware Updater** before running. With `19.6.1`, DHCP join to `Cozmo_XXXXXX` completes in **~520 ms**.

---

## 2. Installing `CozmoMKR1000` in Arduino IDE

1. Install **Arduino SAMD Boards (32-bits ARM Cortex-M0+)** (`arduino:samd`) via Boards Manager.
2. Install **`WiFi101`** (`>= 0.16.1`) via Library Manager (or `WiFiNINA` / `WiFiS3` for those boards).
3. Click **`Sketch → Include Library → Add .ZIP Library...`** and select **`releases/CozmoMKR1000-v1.1.zip`**.
4. Open **`File → Examples → CozmoMKR1000 → 01_MKR1000_FullController`** (full USB-Serial Web Tester + Flash Wi-Fi firmware) or **`02_QuickStart_HelloDrive`** (minimal C++ starter).
5. Select **Board:** `Arduino MKR1000` and your serial port, then click **Upload**.

---

## 3. `CozmoMKRClient` C++ API Reference

### 3.1 Session & Connection Watchdog
| Method | Description |
| :--- | :--- |
| `bool begin(const char* ssid, const char* pass, uint32_t timeoutMs = 15000)` | Joins Cozmo's Wi-Fi AP (DHCP first, automatic static IP `172.31.1.2` fallback), disables Wi-Fi power-save (`noLowPowerMode()`), and opens UDP socket `5551`. |
| `bool connect(uint32_t timeoutMs = 10000)` | Performs Cozmo Reset/Connect UDP handshake (`172.31.1.1:5551`) and runs robot initialization (`Enable`, `SetOrigin`, `SyncTime`, `EnableAnimationState`, `Volume`, `HeadLight`). |
| `bool startConnect()` | Non-blocking version of `connect()`. Poll `update()` until `isConnected()` is `true`. |
| `void update()` | **Call every `loop()`.** Drains up to 24 incoming UDP packets, dispatches camera chunks & BLE cube events, sends pings (`100 ms` cadence while camera is streaming, `500 ms` otherwise), retransmits unacked commands, and enforces a **3 s UDP silence / 4 s window-stall watchdog** that cleanly tears down Wi-Fi on disconnect. |
| `bool isConnected() const` | Returns `true` only when the UDP session is actively established and receiving robot frames. |
| `void stopAll()` | Stops wheels, head, and lift motors immediately (`CMD_STOP_ALL_MOTORS 0x3B`). |
| `void disconnect()` | Sends clean disconnect packet and closes session. |

### 3.2 Motors, Path Tracking & Cliff Safety
| Method | Description |
| :--- | :--- |
| `void driveWheels(float leftMmps, float rightMmps)` | Direct tank wheel speeds (`-200` to `+200 mm/s`). |
| `void driveArcade(float throttle, float steering)` | Arcade mix (`-1.0 .. +1.0`); supports zero-throttle in-place pivot turns. |
| `bool driveDistanceMm(float distMm, float speedMmps = 95.0f)` | Hardware closed-loop path drive (`ClearPath` + `AppendPathSegLine` + `ExecutePath`). Negative `distMm` drives in reverse. |
| `bool turnAngleDeg(float deg, float speedRadPerSec = 2.0f)` | Hardware closed-loop point turn (`+deg` = left/CCW, `-deg` = right/CW). |
| `void setLiftHeight(float heightMm, float maxSpeed = 3.0f, float accel = 20.0f, float duration = 0.0f)` | Moves lift arm to exact height (`32 .. 92 mm`). Pass `duration = 0.75f`–`0.80f` for Anki's smooth cube-pickup rise! |
| `void moveLift(float radPerSec)` | Continuous lift velocity control. |
| `void setHeadAngle(float angleRad, float maxSpeed = 10.0f, float accel = 10.0f, float duration = 0.0f)` | Moves head tilt (`-0.44 rad / -25°` to `+0.77 rad / +44°`). |
| `void moveHead(float radPerSec)` | Continuous head tilt velocity. |
| `void enableStopOnCliff(bool enable)` | Enables/disables Cozmo's hardware cliff auto-stop (`0x60`). **Tip:** Set `false` temporarily when driving off or reversing onto the black charger dock, then restore `true`. |
| `void resetOrigin()` | Resets Cozmo's `(X, Y, heading)` odometry origin (`0x45`). |

### 3.3 128×32 OLED Display (Bit-Packed 512 B Framebuffer)
> **RAM Optimization:** `CozmoDisplay` stores the 128×32 OLED screen bit-packed (`uint8_t pixels[32][16] = 512 bytes`, an **8× stack reduction** vs 4,096 B) so SAMD21 keeps **18.3 KB free SRAM** with zero stack overflows.

| Method | Description |
| :--- | :--- |
| `bool showFace(CozmoFace face)` | Displays any of 13 built-in expressions: `FACE_NEUTRAL`, `FACE_HAPPY`, `FACE_ANGRY`, `FACE_SAD`, `FACE_SURPRISED`, `FACE_HEARTS`, `FACE_BLINK`, `FACE_WINK`, `FACE_SLEEP`, `FACE_LOOK_LEFT`, `FACE_LOOK_RIGHT`, `FACE_LOOK_UP`, `FACE_QUESTION`. |
| `bool showText(const char* text, int x = -1, int y = -1, uint8_t scale = 2)` | Renders centered multi-line text (`\n` separates lines) onto Cozmo's OLED. |
| `bool clearScreen()` | Clears Cozmo's OLED screen. |
| `bool displayImage(const CozmoDisplay& display)` | RLE-encodes and sends any custom `CozmoDisplay` drawing (`drawLine`, `drawRect`, `drawCircle`, `drawText`, etc.). |

### 3.4 Speaker Audio, Backpack LEDs & Headlight
| Method | Description |
| :--- | :--- |
| `void setVolume(uint16_t level = 65535)` | Sets speaker volume (`0` = mute, `65535` = 100% MAX). |
| `void playHelloVoice()` | Plays normalized 99% full-scale `"Hello!"` voice sample (36 u-law frames). |
| `void playBeep(uint32_t durationMs = 150)` | Plays crisp 1000 Hz beep. |
| `void playChirp(float startFreq, float endFreq, uint32_t durationMs = 250)` | Plays frequency-swept chirp (e.g., `600 → 1550 Hz` success chime). |
| `void playTone(float freqHz, uint32_t durationMs = 200, float amplitude = 1.0f)` | Synthesizes real-time sine wave u-law frames. |
| `void setBackpackColor(uint8_t r, uint8_t g, uint8_t b, bool includeSides = false)` | Solid RGB on all 3 center backpack LEDs. |
| `void setBackpackRGB(fr,fg,fb, mr,mg,mb, rr,rg,rb)` | Independent RGB color for Front, Middle, and Rear zones. |
| `void setBackpackPulse(...)` / `setBackpackBlink(...)` / `setBackpackWave(...)` / `setBackpackPolice()` / `setBackpackLightsOff()` | Hardware-timed animated backpack lighting effects. |
| `void setHeadLight(bool enable)` | Toggles Cozmo's front IR headlight (`0x0B`). |

### 3.5 Multi-Cube BLE Control & Cube Carry Sensors
Up to **5 BLE accessories** are tracked independently by unique `factoryId` (`slot = 1..5`).

| Method / Field | Description |
| :--- | :--- |
| `void setAccessoryDiscovery(bool enable)` | Enables BLE scanning for nearby Light Cubes (`0x0A`). |
| `int connectAllCubes()` / `bool connectCube(int slot)` | Connects all discovered cubes (or one specific slot `1..5`). |
| `bool setCubeColor(slot, r, g, b)` / `setCubePulse(...)` / `setCubeBlink(...)` / `setCubeSpin(...)` / `setCubeLightsOff(slot)` | Controls all 4 corner LEDs on the selected Light Cube with RGB555 power-budget balancing. |
| `const CubeInfo& cubeInfo(int slot) const` | Returns live BLE cube metadata & sensors: `available`, `connected`, `factoryId`, `objectType` (`1`=Paperclip, `2`=Lamp, `3`=Deli Slicer, `13`=Charger), `batteryLevel`, `moving`, **`moveCount`** (monotonic counter incremented on every `ObjectMoved 0xB4` pulse — used for cube carry detection!), `lastMoveMs`, `tapCount`, `upAxis`, `accelX/Y/Z`. |

### 3.6 On-Board 320×240 Camera Streaming & Live Telemetry
| Method | Description |
| :--- | :--- |
| `void setImageChunkCallback(ImageChunkCallback cb)` | Registers a zero-copy callback invoked for every incoming UDP `ImageChunk (0xF2)` packet (`imageId`, `encoding`, `resolution`, `chunkCount`, `chunkId`, `data`, `len`). |
| `void enableCamera(bool enable, bool color = false, uint8_t resolution = 4)` | Enables Cozmo's camera (`resolution = 4` → 320×240 QVGA MiniGray, streaming at ~2.4–2.8 fps through MKR1000). |
| Telemetry Getters | `batteryVoltage()`, `isOnCharger()`, `isCharging()`, **`isCarryingBlock()`**, `isMoving()`, `isPickedUp()`, `isFalling()`, `isCliffDetected()`, `isPathing()`, `headAngleRad()`, `liftHeightMm()`, `poseX()`, `poseY()`, `poseAngleRad()`, `cliffRaw(0..3)`, `accelX/Y/Z()`, `gyroX/Y/Z()`, `backpackButtonPressed()`, `backpackButtonPressCount()`, `rxFrames()`, `inFlight()`, `retransmits()`. |

### 3.7 Permanent SAMD21 Flash Wi-Fi Storage (in `01_MKR1000_FullController.ino`)
Arduino MKR1000 has no hardware EEPROM, so `01_MKR1000_FullController.ino` reserves a 256-byte aligned SAMD21 internal Flash row (`WIFI_FLASH_ROW[256]`) programmed directly via `NVMCTRL` (`ER` row erase + `WP` 64-byte page writes) with magic header `0xC023051F` + FNV-1a checksum:
- **Survives full power-off and reset.**
- On boot, `loadSavedWifiOnBoot()` loads your saved SSID & password and connects directly to that Cozmo without overwriting it during Wi-Fi scans.
- Can be updated or reset at any time from the Webpage (**📶 Wi-Fi Setup**) or Serial Monitor (`WIFI_SAVE <ssid>|<pass>` / `CLEAR_WIFI`).

---

## 4. USB-Serial Command & Telemetry Protocol (`115200` baud)

Any PC, Raspberry Pi, Python script, or Arduino IDE Serial Monitor can control Cozmo through the MKR1000 using simple newline-terminated ASCII commands:

| Category | Commands |
| :--- | :--- |
| **Wi-Fi & Persistent Flash** | `WIFI_SAVE <ssid>|<pass>` (save permanently to MKR Flash & connect) · `SAVE_WIFI` · `CLEAR_WIFI` · `SSID <name>` · `PASS <pw>` · `SCAN` · `CONNECT` · `STATUS` · `JSON` |
| **Motors & Path** | `DRIVE <left> <right>` · `STOP` · `DIST <mm> [speed]` · `TURN <deg> [rad/s]` · `LIFT <32..92> [durSec]` · `HEAD <-25..44>` · `CLIFF <0|1>` · `ORIGIN` · `W`/`S`/`A`/`D` |
| **Camera** | `CAM 1` (start 320×240 stream) · `CAM 0` (stop) |
| **OLED & Audio** | `FACE <NEUTRAL|HAPPY|ANGRY|SAD|SURPRISED|HEARTS|BLINK|WINK|SLEEP|LOOK_LEFT|LOOK_RIGHT|LOOK_UP|QUESTION>` · `TEXT <line1|line2>` · `CLEAR` · `VOL <0..100>` · `HELLO` · `BEEP` · `CHIRP <f1> <f2> <ms>` · `TONE <hz> <ms>` |
| **LEDs & BLE Cubes** | `LED_RGB <r> <g> <b>` · `LED_MODE <PULSE|BLINK|WAVE|POLICE|OFF> [r g b]` · `HEADLIGHT <0|1>` · `CUBE_SCAN <0|1>` · `CUBE_CONNECT_ALL` · `CUBE_CONNECT <1..5>` · `CUBE_DISCONNECT_ALL` · `CUBE_COLOR <slot> <r> <g> <b>` · `CUBE_MODE <slot> <PULSE|BLINK|SPIN|OFF> [r g b]` |

### Outgoing Telemetry & Camera Stream Framing
- **`@JSON {...}`** (every 500 ms when connected, immediately on disconnect):
  ```json
  {"wifi":true,"connected":true,"ssid":"Cozmo_1054D8","wifiSaved":true,"ip":"172.31.1.160","rssi":-44,"fw":"19.6.1","batt":4.63,"charger":true,"charging":true,"moving":false,"carrying":false,"pickedUp":false,"falling":false,"cliff":false,"pathing":false,"headDeg":-6.9,"liftMm":34.4,"poseX":0.0,"poseY":0.0,"poseDeg":0.0,"cliffRaw":[865,870,860,868],"accel":[0,0,9800],"gyro":[0,0,0],"btn":false,"btnCount":0,"vol":100,"cam":true,"rx":38154,"inFlight":0,"retx":0,"cubes":[{"slot":1,"avail":true,"conn":true,"type":1,"id":"0x...","batt":2,"moving":false,"moves":3,"taps":0,"axis":4}]}
  ```
- **Camera Frame Protocol (`@F0` / `@FD` / `@F1`):** Complete 320×240 MiniGray frames buffered in an 8 KB single-frame RAM buffer (`CAM_BUF_MAX = 8192`) and flushed as paced 320-char Base64 `@FD` lines (`delay(2)` per line) so macOS/Windows USB-CDC buffers never drop bytes!

---

## 5. Web Tester HTTP REST & MJPEG API (`http://127.0.0.1:8765`)

| Endpoint | Method | Description |
| :--- | :---: | :--- |
| `/` | `GET` | Serves the 6-tab responsive Web Tester UI (auto light/dark theme). |
| `/api/state` | `GET` | Live JSON snapshot: `serialConnected`, `cozmoLive`, `telemetryAgeSec`, `rxStaleSec`, `cozmoCamFps`, `telemetry`, `vision` (`cubes[]`, `charger`), `carry` (`carrying`, `cubeId`, `cubeName`, `slot`, `factoryId`, `confidence`, `method`), `mission`, and `logs`. |
| `/api/cozmo_cam.mjpg` | `GET` | Live MJPEG stream of Cozmo's 320×240 camera (upscaled 640×480 with optional live Cube QR / Charger Home / Carrying HUD bounding boxes). |
| `/api/cam.mjpg` | `GET` | Live MJPEG stream of the optional overhead USB webcam. |
| `/api/cmd` | `POST` | Body `{"cmd": "FACE HAPPY"}` — forwards any raw command over USB Serial to the MKR1000. |
| `/api/mission/start` | `POST` | Body `{"name": "...", "params": {"cubeId": 0}}` — starts autonomous mission: `leave_charger`, `search_charger`, `go_to_charger`, `pickup_cube`, `verify_carry`, `putdown_cube`, or `full_cube_delivery`. |
| `/api/mission/abort` | `POST` | Immediately cancels active mission, sends `STOP`, and restores `CLIFF 1`. |
| `/api/vision/overlay` | `POST` | Body `{"enabled": true}` — toggles AI bounding-box overlay on `/api/cozmo_cam.mjpg`. |
| `/api/cam/config` | `POST` | Query `?index=0&enabled=1` — switches or pauses the overhead USB webcam. |
