# Cozmo_ESP32_v1.0 — Complete API Reference

This document covers all three control layers:
1. **[C++ Arduino Library API (`#include <CozmoESP32.h>`)](#1-c-arduino-library-api)** — for direct ESP32 programming (Path A).
2. **[HTTP REST API (`http://192.168.4.1/api/...`)](#2-http-rest-api-webpage-demo)** — for browser, mobile, Python, or LLM integrations (Path B).
3. **[Serial Monitor CLI (`115200 baud`)](#3-serial-monitor-cli-commands)** — for USB testing and debugging.

---

## 1. C++ Arduino Library API

Include the single umbrella header at the top of any ESP32 sketch:

```cpp
#include <CozmoESP32.h>
CozmoClient cozmo;
```

### 1.1 Connection & Lifecycle (`CozmoClient`)

| Method | Signature | Description |
|---|---|---|
| `begin` | `bool begin(const char* ssid, const char* password, uint32_t timeoutMs = 15000)` | Joins Cozmo's Wi-Fi AP (`WIFI_STA`), disables Wi-Fi sleep, restores STA MTU to `1500`, and opens UDP port `5551`. |
| `attachWiFi` | `bool attachWiFi()` | Attaches `CozmoClient` to an already-connected Wi-Fi session (use in `WIFI_AP_STA` hotspot sketches). Automatically enforces STA MTU = `1500`. |
| `connect` | `bool connect(uint32_t timeoutMs = 5000)` | Blocking Cozmo UDP handshake + robot initialization (`Enable`, `SetOrigin`, `SyncTime`, `EnableAnimationState`, `SetRobotVolume`). |
| `startConnect` | `bool startConnect()` | Non-blocking handshake start (poll `update()` until `isConnected()` is `true`). |
| `update` | `void update()` | **Must be called frequently in `loop()`**. Reads telemetry, sends 500 ms keep-alive pings, and handles selective-repeat ARQ retransmissions. |
| `isConnected` | `bool isConnected() const` | Returns `true` while the UDP session is active. |
| `disconnect` | `void disconnect()` | Stops all motors and sends `Disconnect` packet cleanly. |

### 1.2 Wheel, Head & Lift Motors

| Method | Signature | Description |
|---|---|---|
| `driveWheels` | `void driveWheels(float leftMmps, float rightMmps)` | Direct wheel speeds in mm/s (range `-200.0` to `+200.0`). |
| `driveArcade` | `void driveArcade(float throttle, float steering)` | Joystick mixing: `throttle` in `-1..+1` (forward/back), `steering` in `-1..+1` (`+1` = left, `-1` = right). |
| `turnInPlaceAtSpeed` | `void turnInPlaceAtSpeed(float wheelSpeedMmps, float wheelAccelMmps2, int16_t direction)` | Continuous spin (`direction`: `+1` left, `-1` right). |
| `moveLift` | `void moveLift(float radPerSec)` | Continuous lift velocity (`>0` up, `<0` down, `0` stop). |
| `setLiftHeight` | `void setLiftHeight(float heightMm, float maxSpeed = 3.0f, float accel = 20.0f, float duration = 0.0f)` | Move lift to exact height (`32.0` mm down to `92.0` mm up). |
| `moveHead` | `void moveHead(float radPerSec)` | Continuous head tilt velocity (`>0` up, `<0` down, `0` stop). |
| `setHeadAngle` | `void setHeadAngle(float angleRad, float maxSpeed = 10.0f, float accel = 10.0f, float duration = 0.0f)` | Move head to exact angle (`-0.43` rad down to `+0.77` rad up). |
| `stopAll` | `void stopAll()` | Emergency stop for wheels, head, and lift (bypasses flow-control window). |

### 1.3 Localization & Hardware Path Tracking

| Method | Signature | Description |
|---|---|---|
| `resetOrigin` | `void resetOrigin()` | Resets Cozmo's localization origin `(X, Y, heading)` to `(0, 0, 0)`. |
| `driveDistanceMm` | `bool driveDistanceMm(float distMm, float speedMmps = 95.0f)` | Drives an exact straight line using Cozmo's on-board path follower (`>0` forward, `<0` backward). |
| `turnAngleDeg` | `bool turnAngleDeg(float deg, float speedRadPerSec = 2.0f)` | Performs an exact point-turn (`+deg` left, `-deg` right). |
| `clearPath` | `void clearPath()` | Aborts and clears the currently executing hardware path. |
| `isPathing` | `bool isPathing() const` | Returns `true` while Cozmo is actively executing a path segment. |
| `poseX` / `poseY` / `poseZ` | `float poseX() const` | Current robot position in mm. |
| `poseAngleRad` / `posePitchRad` | `float poseAngleRad() const` | Current heading & pitch in radians (`× 57.2958` for degrees). |

### 1.4 OLED Display (`CozmoClient` & `CozmoDisplay`)

| Method | Signature | Description |
|---|---|---|
| `showFace` | `bool showFace(CozmoFace face)` | Displays built-in face: `FACE_NEUTRAL`, `FACE_HAPPY`, `FACE_SAD`, `FACE_ANGRY`, `FACE_SURPRISED`, `FACE_SLEEP`, `FACE_WINK`, `FACE_HEARTS`, `FACE_CONFUSED`, `FACE_QUESTION`. |
| `showText` | `bool showText(const char* text, int x = -1, int y = -1, uint8_t scale = 2)` | Renders text (`\n` for multiple lines; `-1, -1` auto-centers on 128×32 OLED). |
| `displayImage` | `bool displayImage(const CozmoDisplay& display)` | RLE-encodes and displays a custom 128×32 `CozmoDisplay` framebuffer (`drawPixel`, `drawLine`, `drawRect`, `drawRoundRect`, `drawCircle`, `drawText`). |
| `clearScreen` | `bool clearScreen()` | Clears Cozmo's OLED face to black. |

### 1.5 Speaker Audio, Voice, Songs & Volume

| Method | Signature | Description |
|---|---|---|
| `setVolume` | `void setVolume(uint16_t level = 65535)` | Sets & remembers speaker volume (`0` = mute, `32768` = 50%, `65535` = 100% MAX). |
| `volume` | `uint16_t volume() const` | Returns current speaker volume (`0..65535`). |
| `playHelloVoice` | `void playHelloVoice()` | Plays normalized 99% full-scale `"Hello!"` voice (32 frames @ 22,050 Hz μ-law). |
| `playTone` | `void playTone(float freqHz, uint32_t durationMs = 200, float amplitude = 1.0f)` | Plays a pure sine tone at `freqHz` for `durationMs`. |
| `playChirp` | `void playChirp(float startFreq, float endFreq, uint32_t durationMs = 250)` | Sweeps smoothly from `startFreq` to `endFreq` (classic Cozmo sound effect). |
| `playBeep` | `void playBeep(uint32_t durationMs = 150)` | Convenience 1100 Hz beep. |
| `playAudioFrame` | `bool playAudioFrame(const uint8_t* samples744)` | Sends one raw 744-byte uncomplemented 8-bit μ-law frame (33.7 ms @ 22,050 Hz). |

### 1.6 Backpack RGB LEDs & IR Headlight

| Method | Signature | Description |
|---|---|---|
| `setHeadLight` | `void setHeadLight(bool enable)` | Turns front infrared headlight ON/OFF (`0x0B`). |
| `setBackpackColor` | `void setBackpackColor(uint8_t r, uint8_t g, uint8_t b, bool includeSides = false)` | Solid RGB color on all 3 center LEDs (+ optional red side LEDs). |
| `setBackpackRGB` | `void setBackpackRGB(fr, fg, fb, mr, mg, mb, rr, rg, rb)` | Independent RGB colors for Front, Middle, and Rear LEDs. |
| `setBackpackPulse` | `void setBackpackPulse(uint8_t r, uint8_t g, uint8_t b, ...)` | Smooth hardware breathing animation (runs at 30 fps on Cozmo). |
| `setBackpackBlink` | `void setBackpackBlink(uint8_t r, uint8_t g, uint8_t b, ...)` | Hardware blinking animation. |
| `setBackpackWave` | `void setBackpackWave(uint8_t r, uint8_t g, uint8_t b)` | Staggered Front → Middle → Rear wave animation. |
| `setBackpackPolice` | `void setBackpackPolice()` | Red/Blue alternating emergency strobe. |
| `setBackpackLightsOff` | `void setBackpackLightsOff()` | Turns all 5 backpack LEDs off. |

### 1.7 Light Cubes & Charger Platform (BLE — Up to 5 Slots)

| Method | Signature | Description |
|---|---|---|
| `setAccessoryDiscovery` | `void setAccessoryDiscovery(bool enable)` | Enables/disables Cozmo's BLE scanner for nearby cubes & platforms (`0x0A`). |
| `availableCubeCount` / `connectedCubeCount` | `int availableCubeCount() const` | Number of discovered / connected accessories (`0..5`). |
| `connectCube` / `connectAllCubes` | `bool connectCube(int slotNum)` | Connects slot `1..5` (or all discovered accessories) via `0x05`. |
| `disconnectCube` / `disconnectAllCubes` | `bool disconnectCube(int slotNum)` | Disconnects BLE slot(s). |
| `setCubeColor` | `bool setCubeColor(int slotNum, uint8_t r, uint8_t g, uint8_t b)` | Sets solid RGB on all 4 corner LEDs (with automatic power-budget balancing). |
| `setCubePulse` / `setCubeBlink` | `bool setCubePulse(int slotNum, r, g, b)` | Hardware pulse or blink effect on cube `slotNum`. |
| `setCubeSpin` | `bool setCubeSpin(int slotNum, r, g, b, uint8_t rotationPeriodFrames = 32)` | Rotating chase animation around the 4 corner LEDs. |
| `setCubeLightsOff` | `bool setCubeLightsOff(int slotNum)` | Turns all 4 cube LEDs off. |
| `streamCubeAccel` | `bool streamCubeAccel(int slotNum, bool enable)` | Starts/stops live 3-axis accelerometer stream (`0x08`/`0xF5`). |
| `cubeInfo` | `const CubeInfo& cubeInfo(int slotNum) const` | Returns `factoryId`, `objectType` (1=Paperclip, 2=Lamp, 3=Deli Slicer, 13=Charger), `rssi`, `batteryLevel` (volts × 100), `tapCount`, `upAxis`, `moving`, `accelX/Y/Z`. |

### 1.8 Robot Sensors, Cliff Safety & NV RAM

| Method | Return | Description |
|---|---|---|
| `enableStopOnCliff(bool enable)` | `void` | Enables/disables hardware automatic cliff brake (`0x60`). |
| `cliffRaw(int idx)` / `cliffMin()` | `uint16_t` | Raw IR reflection value for cliff sensors `0..3`. |
| `isCliffDetected()` | `bool` | `true` when any cliff sensor detects a drop-off. |
| `accelX()` / `accelY()` / `accelZ()` | `float` | 3-axis accelerometer (mm/s²). |
| `gyroX()` / `gyroY()` / `gyroZ()` | `float` | 3-axis gyroscope (rad/s). |
| `batteryVoltage()` | `float` | Robot battery voltage (e.g. `4.66` V on charger, `3.8–4.2` V off charger). |
| `isOnCharger()` / `isCharging()` | `bool` | Charger dock & charging status flags. |
| `isPickedUp()` / `isFalling()` / `isCarryingBlock()` | `bool` | Physical state flags from `RobotState (0xF0)`. |
| `backpackButtonPressed()` / `backpackButtonPressCount()` | `bool` / `uint32_t` | Backpack button state and total press count (`0xDB`). |
| `requestCameraCalibration()` | `void` | Requests factory camera calibration from NV RAM (`0x81`/`0xCD`). |
| `hasCameraCalib()` / `camFocalX()` / `camFocalY()` / `camCenterX()` / `camCenterY()` | `bool` / `float` | Decoded factory focal lengths and optical center. |

### 1.9 Camera & On-Board Vision (`CozmoVision`)

| Method | Signature | Description |
|---|---|---|
| `cozmo.enableCamera` | `void enableCamera(bool enable, bool color = false)` | Enables Cozmo's camera stream (QVGA 320×240 grayscale recommended for ESP32). |
| `cozmo.hasNewFrame` / `latestMiniGray` / `consumeFrame` | — | Access latest raw `JPEGMinimizedGray` buffer. |
| `cozmovision::minigrayToJpeg` | `bool minigrayToJpeg(mini, len, w, h, outJpeg)` | Converts raw Cozmo frame into standard `.jpg` bytes for browsers. |
| `cozmovision::decodeMiniGrayHalf` | `bool decodeMiniGrayHalf(mini, len, outGray160x120, w, h)` | Decodes directly into a 19.2 KB 160×120 grayscale buffer (zero heap allocations). |
| `cozmovision::detectMotion` | `MotionResult detectMotion(prevGray, currGray, uint8_t diffThresh = 24)` | Returns `detected`, changed pixel `ratio`, centroid `cx/cy`, and `left/center/right` zones. |
| `cozmovision::detectCube` | `bool detectCube(gray160x120, CubeDetection& out, int targetCubeId = 3, bool strictTarget = false)` | Detects Light Cube markers (`cubeId`, `score`, `x/y/w/h`, `cx/cy`, `distMm`). |

---

## 2. HTTP REST API (Webpage Demo)

When running `CozmoHotspotController.ino` on **`http://192.168.4.1`**, every Web UI control is also callable via standard HTTP `GET` requests (from Python, curl, Home Assistant, or browser apps):

| Endpoint | Parameters | Example |
|---|---|---|
| `GET /api/status` | — | Full JSON telemetry (battery, pose, cliff, IMU, button, volumePct, cubes[], vision, link) |
| `GET /api/drive` | `t` (-1..1), `s` (-1..1), `hold` (0/1) | `/api/drive?t=0.8&s=0&hold=0` |
| `GET /api/stop` | — | Emergency stop all motors & cancel missions |
| `GET /api/lift` / `/api/head` | `v` (-1..1), `hold` (0/1) | `/api/lift?v=1&hold=0` |
| `GET /api/path` | `dist` (mm) OR `turn` (deg) | `/api/path?dist=150` or `/api/path?turn=90` |
| `GET /api/origin` | — | Reset localization origin `(0, 0, 0)` |
| `GET /api/cliff` | `on` (0/1) | `/api/cliff?on=1` |
| `GET /api/face` / `/api/mood` | `name` | `/api/face?name=HEARTS` or `/api/mood?name=HAPPY` |
| `GET /api/text` | `msg` (`\|` = newline) | `/api/text?msg=HELLO\|COZMO` |
| `GET /api/sound` | `name` (`HELLO`, `HAPPY`, `BEEP`, `SIREN`, `LASER`, `MARIO`, `STARWARS`, `BIRTHDAY`, `ODE`) | `/api/sound?name=HELLO` |
| `GET /api/volume` | `level` (0..100) | `/api/volume?level=100` |
| `GET /api/led` | `color` (hex), `mode`, `sides` (0/1), `f`/`m`/`r` | `/api/led?color=00d2ff&mode=wave` |
| `GET /api/light` | `on` (0/1) | `/api/light?on=1` |
| `GET /api/cube/connect` | `slot` (1..5 or `ALL`) | `/api/cube/connect?slot=ALL` |
| `GET /api/cube/led` | `slot` (1..5 or `ALL`), `color` (hex), `mode` (`solid`/`pulse`/`blink`/`spin`/`off`) | `/api/cube/led?slot=ALL&color=00ff00&mode=spin` |
| `GET /api/cube/accel` | `slot` (1..5), `on` (0/1) | `/api/cube/accel?slot=1&on=1` |
| `GET /api/cam` | — | Returns latest camera frame as `image/jpeg` |
| `GET /api/cam/toggle` | `on` (0/1) | `/api/cam/toggle?on=1` |
| `GET /api/lab/run` | `loop` (0/1), `p` (semicolon steps) | `/api/lab/run?loop=0&p=mood:HAPPY;turn:90;sound:MARIO` |
| `GET /api/llm` | `tags` | `/api/llm?tags=[mood:happy][led:cyan][action:turn_left:90]` |
| `GET /update` | Browser upload | Wireless ESP32 Web OTA `.bin` firmware updater |

---

## 3. Serial Monitor CLI Commands (`115200 baud`)

| Command | Action |
|---|---|
| `STATUS` | Print Wi-Fi, Cozmo link, battery, motors, UDP counters, and vision status |
| `HELLO` | Cozmo displays `HELLO!` and speaks `"Hello!"` |
| `VOL <0..100 \| MAX \| MUTE>` | Set Cozmo speaker volume |
| `SOUND <HAPPY \| BEEP \| SIREN \| LASER \| MUSIC>` | Play robot sound effect |
| `SONG <MARIO \| STARWARS \| BIRTHDAY \| ODE>` | Play built-in song |
| `FACE <HAPPY \| ANGRY \| SAD \| HEARTS \| WINK \| ...>` | Display built-in OLED face |
| `TEXT <Line1\|Line2>` | Show custom text on Cozmo's OLED |
| `W / S / A / D / X` | Step forward, back, left, right, or STOP |
| `DRIVE <mm>` / `TURN <deg>` / `ORIGIN` | Hardware path tracking & localization reset |
| `LED <COLOR \| #RRGGBB>` / `LED MODE <SOLID \| BREATHE \| BLINK \| WAVE \| POLICE \| RAINBOW \| OFF>` | Control backpack LEDs |
| `LIGHT ON` / `LIGHT OFF` | Toggle front IR headlight |
| `CUBES` / `CUBE CONNECT <1..3 \| ALL>` / `CUBE LED <1..3 \| ALL> <COLOR> [SOLID\|PULSE\|BLINK\|SPIN\|OFF]` | Manage all 3 Light Cubes via BLE |
| `CAM ON` / `CAM OFF` / `FINDCUBE` / `FINDANY` / `PUTDOWN` | Camera & autonomous cube pickup |
| `EYES ON/OFF` / `REACT ON/OFF` / `CLIFF ON/OFF` | Toggle living eyes, reactions, cliff safety |
| `LLM <[mood:happy][led:cyan]...>` | Execute LLM action tags |
| `HELP` | Print full command summary |
