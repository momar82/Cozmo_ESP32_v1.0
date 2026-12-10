# Visual Functions Guide — How Each Cozmo Feature Works

Every major capability of `Cozmo_ESP32_v1.0` is explained visually below, showing **both** how to run it from the **Webpage Demo (`http://192.168.4.1`)** and how to implement it in **Direct ESP32 Arduino Code**.

---

## 1. Motors, Lift Arm, Head Tilt & Hardware Path Tracking

![Motors and Path Tracking Diagram](images/cozmo/func_motors_path.jpg)

Cozmo has **3 independent motor systems** (differential wheel treads, articulated lift arm, and tilting head) plus an **on-board closed-loop path follower** that tracks `(X, Y, heading)` odometry automatically.

- **Webpage Demo:** Open the **Drive & HUD** tab for tap/hold driving, WASD/Arrow keys, speed slider, `+10cm` / `-10cm` / `Turn 90°` buttons, and Head/Lift controls.
- **Direct ESP32 Code:** See [`02_Drive_And_Motors.ino`](../CozmoESP32/examples/02_Drive_And_Motors/02_Drive_And_Motors.ino) and [`03_Path_Tracking_And_Localization.ino`](../CozmoESP32/examples/03_Path_Tracking_And_Localization/03_Path_Tracking_And_Localization.ino):
  ```cpp
  cozmo.resetOrigin();              // Zero pose (X=0, Y=0, Heading=0)
  cozmo.setHeadAngle(0.25f);        // Tilt head slightly up
  cozmo.setLiftHeight(85.0f);       // Raise lift arm to 85 mm
  cozmo.driveDistanceMm(150.0f);    // Exact 150 mm straight drive
  cozmo.turnAngleDeg(90.0f);        // Exact 90° left point-turn
  ```

---

## 2. OLED Face Display, Speaker Voice, Songs & Volume Control

![OLED Face and Speaker Audio Illustration](images/cozmo/func_oled_audio.jpg)

Cozmo's **128×32 monochrome OLED screen** and **22,050 Hz 8-bit μ-law speaker** share Cozmo's synchronized animation pipeline.

> **Why audio works reliably in `Cozmo_ESP32_v1.0`:** Cozmo's ESP8266 DHCP server advertises `MTU = 576`, which causes standard ESP32 lwIP stacks to IPv4-fragment 762-byte `OutputAudio (0x8E)` packets (and Cozmo silently drops fragmented packets). `CozmoClient` automatically restores the ESP32 STA `netif->mtu` to `1500` so every audio and display frame arrives cleanly with zero stalls!

- **Webpage Demo:** In the **Drive & HUD** tab, pick any built-in face, type custom multi-line text (`Line1|Line2`), drag the **Volume slider (`0%`–`100% MAX`)**, and click **Say Hello!**, **Chirp**, **Beep**, **Siren**, **Laser**, or any of the 4 built-in songs (**Star Wars**, **Mario**, **Birthday**, **Ode to Joy**).
- **Direct ESP32 Code:** See [`04_OLED_Face_And_Text.ino`](../CozmoESP32/examples/04_OLED_Face_And_Text/04_OLED_Face_And_Text.ino) and [`05_Speaker_Voice_Songs_Volume.ino`](../CozmoESP32/examples/05_Speaker_Voice_Songs_Volume/05_Speaker_Voice_Songs_Volume.ino):
  ```cpp
  cozmo.setVolume(65535);                 // 100% MAX volume
  cozmo.showFace(FACE_HEARTS);            // Built-in OLED expression
  cozmo.showText("HELLO!", -1, -1, 2);    // Centered large text
  cozmo.playHelloVoice();                 // Normalized 99% full-scale "Hello!"
  cozmo.playChirp(600.0f, 1800.0f, 180);  // Happy robot chirp
  ```

---

## 3. Backpack RGB LEDs, IR Headlight & 3-Cube BLE LED Control

![Backpack LEDs and 3 Light Cubes BLE Diagram](images/cozmo/func_leds_cubes.png)

Cozmo features **3 center RGB backpack LEDs**, **2 outer red side LEDs**, a **front IR headlight**, and a **Bluetooth LE radio** capable of controlling up to **5 accessories** (all 3 Light Cubes + BLE charger platform when available). Each cube is tracked by its unique hardware **`factoryId`**, so even two cubes with the same icon (e.g., two Paperclip cubes) are controlled independently.

- **Webpage Demo:** Open the **LEDs & Cubes** tab → click **Connect All Cubes** → pick colors & effects (`Solid`, `Pulse`, `Blink`, `Spin`, `Off`) per cube or for all 3 cubes together, plus `Solid`, `Breathe`, `Blink`, `Wave`, `Police`, `Rainbow`, or `3-Zone RGB` on Cozmo's backpack.
- **Direct ESP32 Code:** See [`06_Backpack_And_IR_LEDs.ino`](../CozmoESP32/examples/06_Backpack_And_IR_LEDs/06_Backpack_And_IR_LEDs.ino) and [`07_Light_Cubes_BLE_LEDs_And_Sensors.ino`](../CozmoESP32/examples/07_Light_Cubes_BLE_LEDs_And_Sensors/07_Light_Cubes_BLE_LEDs_And_Sensors.ino):
  ```cpp
  cozmo.setBackpackRGB(255,0,0, 0,255,0, 0,0,255); // Front=Red, Mid=Green, Rear=Blue
  cozmo.setAccessoryDiscovery(true);
  // After ~3 seconds:
  cozmo.connectAllCubes();
  cozmo.setCubeColor(1, 255, 0, 0);        // Cube 1 Solid Red
  cozmo.setCubePulse(2, 0, 255, 0);        // Cube 2 Pulse Green
  cozmo.setCubeSpin(3, 0, 180, 255, 32);   // Cube 3 Spin Cyan
  ```

### Real Hardware Verification Photos
| Backpack LED Modes on Real Cozmo | Independent LED Control Across 3 Physical Cubes |
|---|---|
| ![Real Backpack LEDs](images/cozmo/real_backpack_leds.jpg) | ![Real Three Cubes LEDs](images/cozmo/real_three_cubes_leds.jpg) |

---

## 4. Robot Sensors, Cliff Auto-Stop & NV RAM Calibration

![Robot Sensors and Cliff Safety Diagram](images/cozmo/func_sensors_cliff.png)

Cozmo streams full sensor telemetry at 30 Hz (`RobotState 0xF0`), plus instant event packets for his backpack button (`0xDB`) and factory NV RAM camera calibration (`0x81`/`0xCD`).

- **Webpage Demo:** Open the **Sensors** tab to inspect live Pose, 4-channel Cliff readings, Accel, Gyro, Backpack Button presses, Battery/Charger flags, NV RAM focal lengths, and toggle **Cliff Auto-Stop** on or off.
- **Direct ESP32 Code:** See [`08_Robot_Sensors_And_Cliff_Safety.ino`](../CozmoESP32/examples/08_Robot_Sensors_And_Cliff_Safety/08_Robot_Sensors_And_Cliff_Safety.ino):
  ```cpp
  cozmo.enableStopOnCliff(true);        // Hardware cliff drop-off brake
  cozmo.requestCameraCalibration();     // Read factory fx, fy, cx, cy from NV RAM
  if (cozmo.isPickedUp()) {
      cozmo.showFace(FACE_SURPRISED);
      cozmo.playBeep(120);
  }
  ```

---

## 5. Live Camera Streaming, Cube Vision & Motion Detection

![Camera Stream, Cube Vision and Motion Detection Diagram](images/cozmo/func_camera_vision.png)

`CozmoVision` runs **100% on-board your standard ESP-WROOM-32** using just two 19.2 KB static buffers (`160×120` half-scale IDCT decoded directly from Cozmo's `320×240` `JPEGMinimizedGray` stream):
- **Web Streaming:** `minigrayToJpeg()` wraps Cozmo's hardware JPEG frames into browser-compatible `.jpg` bytes served at `http://192.168.4.1/api/cam`.
- **Motion Detection:** `detectMotion()` computes pixel-change percentage and Left/Center/Right motion centroid between consecutive frames.
- **Cube Detection & Autonomous Pickup:** `detectCube()` locates Light Cube markers and estimates horizontal offset (`cx`) and distance (`distMm`) so Cozmo can approach and pick up cubes autonomously (`FINDCUBE` / `FINDANY`).

- **Webpage Demo:** In the **Drive & HUD** tab, toggle **Camera Live: ON**, or click **Find & Hold Cube 3** / **Any Cube** / **Put Down**.
- **Direct ESP32 Code:** See [`09_Camera_And_Motion_Detection.ino`](../CozmoESP32/examples/09_Camera_And_Motion_Detection/09_Camera_And_Motion_Detection.ino).
