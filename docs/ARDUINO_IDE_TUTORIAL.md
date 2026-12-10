# Arduino IDE Step-by-Step Tutorial (First Step → Final Step)

This tutorial walks you from a brand-new Arduino IDE installation all the way to controlling your Anki/DDL Cozmo robot with an **ESP32 (`ESP-WROOM-32`)**.

It covers **both ways** to use `Cozmo_ESP32_v1.0`:
- **Path A — Direct ESP32 Arduino Code:** Write and upload focused C++ sketches directly on the ESP32 (`01_Connect_And_Status` through `09_Camera_And_Motion_Detection`).
- **Path B — All-in-One Webpage Demo (`http://192.168.4.1`):** Flash `CozmoHotspotController.ino` to control every Cozmo feature from your phone or laptop browser over Wi-Fi.

---

## Prerequisites

- **Hardware:**
  - Anki or Digital Dream Labs **Cozmo** robot (charged, with Wi-Fi credentials visible on his OLED face when placed on the charger and his lift is raised & lowered).
  - Standard **ESP32 DevKit (`ESP-WROOM-32`)** + a **data-capable** USB cable connected to your Mac/Windows/Linux computer.
  - *(Optional)* 1 to 3 Anki Cozmo Light Cubes with fresh N/LR1 1.5V batteries.
- **Software:**
  - **Arduino IDE 2.x** downloaded from [arduino.cc/en/software](https://www.arduino.cc/en/software).
  - USB-to-Serial driver (CP210x or CH340, depending on your ESP32 board) if your serial port does not appear automatically.

---

## Step 1: Add the ESP32 Board Manager URL

1. Open **Arduino IDE 2.x**.
2. Open **Preferences / Settings**:
   - **macOS:** `Arduino IDE → Settings...` (`⌘ ,`)
   - **Windows/Linux:** `File → Preferences...` (`Ctrl ,`)
3. Paste the official Espressif ESP32 board index URL into **Additional boards manager URLs**:
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
4. Click **OK** to save.

![Step 1: Add ESP32 URL in Arduino IDE Preferences](images/ide/step1_preferences_esp32_url.png)

---

## Step 2: Install the ESP32 Board Package

1. Click the **Boards Manager** icon on the left sidebar (or go to `Tools → Board → Boards Manager...`).
2. Type **`esp32`** into the search box.
3. Locate **`esp32 by Espressif Systems`** (version **3.x** recommended) and click **INSTALL**.
4. Wait until the Output console prints `Platform esp32:esp32@... successfully installed!`.

![Step 2: Install esp32 by Espressif Systems in Boards Manager](images/ide/step2_boards_manager_esp32.png)

---

## Step 3: Install the `CozmoESP32` Library (`.ZIP`)

1. In Arduino IDE, click **`Sketch → Include Library → Add .ZIP Library...`**.
2. Browse to this repository and select **`releases/CozmoESP32-v1.0.zip`**.
3. Wait for `Library installed: CozmoESP32 (v1.0.0)` in the Output console.
4. Confirm installation by opening **`File → Examples → CozmoESP32`** — you will see all **10 ready-to-run examples**!

![Step 3: Import CozmoESP32-v1.0.zip and browse examples](images/ide/step3_install_library_zip.png)

---

## Step 4: Configure Board, Partition Scheme, Upload Speed & Port

Plug your ESP32 into USB, then open **`Tools`** and set these **4 critical options**:

| Setting | Required Value | Why It Matters |
|---|---|---|
| **Board** | `ESP32 Dev Module` | Standard ESP-WROOM-32 DevKit profile |
| **Upload Speed** | **`115200`** | Prevents serial write timeouts (`Only got 1 byte status response`) on USB hubs/cables |
| **Partition Scheme** | **`Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`** | Required for `CozmoHotspotController` (~1.15 MB) and enables wireless Web OTA updates! |
| **Port** | `/dev/cu.usbserial-xxxx` (macOS) or `COMx` (Windows) | Your ESP32's USB-Serial port |

![Step 4: Select ESP32 Dev Module, 115200 baud, Minimal SPIFFS, and Port](images/ide/step4_select_board_partition_speed.png)

---

## Choose Your Implementation Path

Now decide whether you want to **write direct C++ code on the ESP32 (Path A)** or launch the **all-in-one Webpage Demo (Path B)** — you can switch between them anytime!

---

## Path A: Implement Direct Code on ESP32 (Examples `01`–`09`)

Use Path A whenever you want to write custom Arduino C++ sketches that talk directly to Cozmo (for classroom projects, autonomous robots, custom sensor triggers, or minimal firmware).

### A.1 Open a Function Example
Click **`File → Examples → CozmoESP32`** and choose the function you want to test:

| Example Sketch | What It Teaches |
|---|---|
| `01_Connect_And_Status` | Wi-Fi join, UDP handshake, live battery & telemetry |
| `02_Drive_And_Motors` | Wheel drive, arcade steering, head angle, lift height |
| `03_Path_Tracking_And_Localization` | Hardware `driveDistanceMm()`, `turnAngleDeg()`, live `(X, Y, θ)` |
| `04_OLED_Face_And_Text` | Built-in faces, centered text, custom `CozmoDisplay` graphics |
| `05_Speaker_Voice_Songs_Volume` | `"Hello!"` voice, chirps, beeps, Mario song, volume control |
| `06_Backpack_And_IR_LEDs` | Solid, 3-Zone RGB, Breathe, Wave, Police, IR headlight |
| `07_Light_Cubes_BLE_LEDs_And_Sensors` | Connect all 3 cubes via BLE, LED spin/pulse, battery/taps/accel |
| `08_Robot_Sensors_And_Cliff_Safety` | 4-channel cliff auto-stop, IMU, backpack button, NV RAM calib |
| `09_Camera_And_Motion_Detection` | Live camera stream + on-board cube & motion detection |

### A.2 Enter Your Cozmo Wi-Fi Credentials & Upload
1. At the top of the sketch, replace `COZMO_SSID` and `COZMO_PASS` with the credentials shown on Cozmo's OLED face:
   ```cpp
   const char* COZMO_SSID = "Cozmo_1054D8";   // Your Cozmo's SSID
   const char* COZMO_PASS = "YOUR_PASSWORD";  // Shown on Cozmo's face
   ```
2. Click the **Upload (`→`)** button in the top-left toolbar.
3. Wait for **`Done uploading.`** in the Output console.

![Path A: Edit Cozmo Wi-Fi in direct code example and click Upload](images/ide/step5_direct_code_example.png)

### A.3 Writing Your Own Direct Sketch (Minimal Template)
Every direct ESP32 sketch follows this simple pattern — **always call `cozmo.update()` inside `loop()`** to keep Cozmo's 500 ms UDP heartbeat alive:

```cpp
#include <CozmoESP32.h>

CozmoClient cozmo;

void setup() {
    Serial.begin(115200);
    if (cozmo.begin("Cozmo_1054D8", "YOUR_PASSWORD") && cozmo.connect(5000)) {
        cozmo.setVolume(65535);          // 100% MAX volume
        cozmo.showFace(FACE_HAPPY);      // Happy OLED eyes
        cozmo.setBackpackWave(0,220,255);// Cyan hardware wave
        cozmo.playHelloVoice();          // Cozmo says "Hello!"
    }
}

void loop() {
    cozmo.update(); // Required! Keeps UDP session, pings, and telemetry running
}
```

---

## Path B: Flash the All-in-One Webpage Demo (`CozmoHotspotController`)

Use Path B for the complete 5-tab browser control center, Direct Drive HUD, 3-Cube LED controller, live sensors, visual Cozmo Lab, and wireless Web OTA updates.

### B.1 Open & Upload `CozmoHotspotController.ino`
1. Open **`CozmoHotspotController/CozmoHotspotController.ino`** (or `File → Examples → CozmoESP32 → 10_Full_Web_Hotspot_Controller`).
2. *(Optional)* Update `DEFAULT_COZMO_SSID` and `DEFAULT_COZMO_PASS` near line 57 — or leave them and change them later inside the **Wi-Fi & OTA** tab of the webpage!
3. Double-check `Tools → Partition Scheme` is **`Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`** and `Upload Speed` is **`115200`**.
4. Click **Upload (`→`)**. The full build uses ~**58% flash** and **15% RAM**.

![Path B: Upload CozmoHotspotController.ino with Minimal SPIFFS](images/ide/step6_hotspot_sketch_upload.png)

---

## Step 7: Verify Connection in Arduino IDE Serial Monitor

1. Open **`Tools → Serial Monitor`** (top-right magnifying glass icon).
2. Set the baud rate dropdown to **`115200 baud`** and line ending to **`Newline`**.
3. Press the **EN / RST** button on your ESP32 (if needed). Within ~6 seconds you will see:
   - `[Hotspot] ESP32 SoftAP ACTIVE | SSID: Cozmo_ESP32 | Web UI: http://192.168.4.1`
   - `>>> SUCCESS: ESP32 CONNECTED TO COZMO ROBOT! <<<`
4. You can also type commands straight into Serial Monitor:
   - `STATUS` — Print battery, link quality, and sensor telemetry
   - `HELLO` — Cozmo says `"Hello!"`
   - `VOL 100` / `VOL 50` / `VOL MUTE` — Adjust speaker volume
   - `SONG MARIO` / `SONG STARWARS` — Play built-in songs
   - `LED WAVE` / `LED CYAN` — Control backpack LEDs
   - `CUBES` / `CUBE LED ALL GREEN` — Control all 3 Light Cubes

![Step 7: Verify Cozmo connection and audio telemetry in Serial Monitor](images/ide/step7_serial_monitor_connected.png)

---

## Step 8 (Final Step): Open the Live Webpage Demo (`http://192.168.4.1`)

1. On your **phone, tablet, or laptop**, open Wi-Fi settings and join:
   - **Network (SSID):** `Cozmo_ESP32`
   - **Password:** `12345678`
2. Open any web browser and go to **`http://192.168.4.1`**.
3. Verify the green **`COZMO CONNECTED`** badge in the top-right corner!

### Tab 1: LEDs & 3 Light Cubes
Control Cozmo's 3 center RGB backpack LEDs, red side LEDs, front IR headlight, and connect/control **all 3 physical Light Cubes** independently (or together) via BLE:

![Step 8a: Webpage Demo — LEDs and 3 Light Cubes Control](images/ide/step8_webpage_demo_ui.png)

### Tab 2: Drive, Direct HUD, OLED Faces, Voice, Songs & Volume
Drive Cozmo with tap/hold buttons or WASD/Arrow keys, view live camera + cube vision, change OLED faces/text, adjust the **Speaker Volume slider (0%–100% MAX)**, and trigger `"Hello!"`, chirps, beeps, and songs:

![Step 8b: Webpage Demo — Drive, Face, Voice, Songs, and Volume Slider](images/ide/step8b_webpage_drive_audio.png)

### Tabs 3, 4 & 5: Sensors, Cozmo Lab & Wireless Web OTA
- **Sensors Tab:** Live Pose `(X, Y, θ)`, 4-channel Cliff sensor + Cliff Auto-Stop toggle, 3-axis Accel/Gyro, Backpack Button counter, NV RAM Camera Calibration, Motion Detection, and exact `Drive +150mm` / `Turn 90°` path controls.
- **Lab & AI Tab:** Drag-and-add visual Cozmo Lab block programs (loopable!) + LLM Action-Tag runner (`[mood:happy] [led:cyan] [action:turn_left:90] [sound:MARIO]`).
- **Wi-Fi & OTA Tab:** Scan/change Cozmo Wi-Fi credentials without reflashing, or upload a new compiled `.bin` firmware wirelessly via **`http://192.168.4.1/update`**!

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Failed to write target memory` / `Only got 1 byte status response` during upload | Set **`Tools → Upload Speed: 115200`** (avoid 921600 on USB hubs or long cables). Hold the ESP32 **BOOT** button if it stalls on `Connecting...`. |
| `Sketch too big` error when compiling `CozmoHotspotController` | Set **`Tools → Partition Scheme: Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`**. |
| ESP32 connects to Cozmo Wi-Fi but UDP handshake never finishes | Ensure no phone running the official Cozmo app is simultaneously connected to `Cozmo_XXXXXX` (Cozmo only accepts one UDP controller at a time). |
| Cube won't show up in BLE scan | Tap or shake the cube to wake it from deep sleep, and check its 1.5V N/LR1 battery voltage (replace if below ~1.25V). |
| No sound from Cozmo's speaker | Make sure you are using `CozmoESP32 v1.0.0` (which automatically restores STA MTU `576 → 1500` so 762-byte audio frames aren't fragmented) and that the Volume slider is above `0%`. |
