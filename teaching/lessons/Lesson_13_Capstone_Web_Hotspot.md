# Lesson 13 (Capstone): Dual-Mode Web Hotspot Controller & Autonomous Final Mission

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lessons 01–12](../README.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo, 1–3 Light Cubes, Smartphone or Laptop with browser |

![Dual-Mode Hotspot Web Controller and Capstone Architecture Animation](../media/gifs/L13_hotspot_capstone_mission.gif)

---

## Learning Objectives

By the end of this 90-minute Capstone lesson, students will be able to:
1. 🟢 **Deploy `CozmoHotspotController.ino` in Dual-Mode Wi-Fi (`WIFI_AP_STA`)** and control every Cozmo function (Drive, Camera, Audio, 3-Cube LEDs, Sensors, Cozmo Lab) wirelessly from a smartphone or laptop browser at `http://192.168.4.1`.
2. 🟢 **Use Cozmo Lab visual mission blocks** to sequence a complete multi-step demonstration combining movement, face expressions, voice/songs, and lights.
3. 🟣 *(Grade 11 Advanced)* **Design, code, and present an original Autonomous Multi-Sensor Capstone Sketch** that integrates **at least 5 Cozmo subsystems** (Path/Motors + OLED + Audio + Backpack/Cube LEDs + Cliff Safety or Camera Vision).

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How Dual-Mode Wi-Fi (`WIFI_AP_STA`) Works!
Usually a Wi-Fi device is **either** a client (joining a router) **or** a hotspot (hosting its own Wi-Fi). The ESP32 is powerful enough to do **BOTH AT THE SAME TIME (`WIFI_AP_STA`)**:
1. **Station (`STA`) side:** ESP32 connects to Cozmo's Wi-Fi (`Cozmo_XXXXXX`) at `172.31.1.1:5551`.
2. **Access Point (`AP`) side:** ESP32 creates its own hotspot **`Cozmo_ESP32`** (password `12345678`) and serves a full 5-tab Web App at **`http://192.168.4.1`**!
3. Any student phone, tablet, or laptop joins `Cozmo_ESP32`, opens `http://192.168.4.1`, and controls Cozmo in real time — even updating ESP32 firmware wirelessly via **Web OTA (`http://192.168.4.1/update`)**!

![Upload Hotspot Controller Sketch](../../docs/images/ide/step6_hotspot_sketch_upload.png)

---

## Part 2: 🟢 Grade 10 (Basic) Capstone Lab — Launch the Full Web Controller & Showcase (30 Minutes)

### Step-by-Step Launch
1. In Arduino IDE, open **`File → Examples → CozmoESP32 → 10_Full_Web_Hotspot_Controller`** *(or open `CozmoHotspotController/CozmoHotspotController.ino` directly from the repo)*.
2. Confirm **Tools → Partition Scheme** is set to **`Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`**.
3. Click **Upload (→)**.
4. On your phone or laptop, connect to Wi-Fi **`Cozmo_ESP32`** (password **`12345678`**).
5. Open a browser and go to **`http://192.168.4.1`**.
6. On the **Connect** tab, type your Cozmo's Wi-Fi SSID & password and click **Save & Connect**!

| Live Web App — Connect & Telemetry | Live Web App — Drive HUD, OLED & Audio |
| :---: | :---: |
| ![Webpage Demo UI](../../docs/images/ide/step8_webpage_demo_ui.png) | ![Webpage Drive and Audio](../../docs/images/ide/step8b_webpage_drive_audio.png) |

### Grade 10 Final Showcase Checklist (Perform Live for Your Teacher!)
Using the Web UI at `http://192.168.4.1`, demonstrate all 5 stations:
- [ ] **Station 1 (Drive & HUD):** Drive Cozmo around an obstacle, tilt head, and lift a cube.
- [ ] **Station 2 (OLED & Audio):** Display your team name on Cozmo's face, say `"Hello!"`, and play a built-in song at 100% volume.
- [ ] **Station 3 (LEDs & Cubes):** Connect all 3 Light Cubes and show 3 different effects (Solid / Pulse / Spin) + Police mode on Cozmo's backpack.
- [ ] **Station 4 (Sensors):** Enable **Cliff Auto-Stop** and demonstrate live Battery & Cliff telemetry.
- [ ] **Station 5 (Camera & Lab):** Turn **Camera Live: ON** and run a 4-block mission in **Cozmo Lab**!

---

## Part 3: 🟣 Grade 11 (Advanced) Capstone Lab — Full Autonomous "Smart Delivery Robot" (30 Minutes)

For the Grade 11 Capstone, build a **standalone autonomous mission** that runs 100% on the ESP32 with **no phone and no laptop**! This complete starter template combines **6 subsystems**: Path Odometry + Motors + OLED + Speaker + Backpack & Cube LEDs + Cliff Safety + Backpack Button trigger!

```cpp
// Lesson 13 (Grade 11 Advanced Capstone) - Autonomous "Smart Delivery" Robot
// Integrates: Motors/Path + OLED + Speaker + Backpack LEDs + Light Cubes + Cliff Safety + Button
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
uint32_t lastBtnCount = 0;

void waitSafe(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { cozmo.update(); delay(10); }
}

void waitPath(uint32_t timeoutMs = 6000) {
    uint32_t t0 = millis();
    while (millis() - t0 < 250) { cozmo.update(); delay(10); }
    while (cozmo.isPathing() && millis() - t0 < timeoutMs) {
        cozmo.update();
        if (cozmo.isCliffDetected() || cozmo.isPickedUp()) {
            cozmo.clearPath();
            cozmo.stopAll();
            return;
        }
        delay(15);
    }
}

void runDeliveryMission() {
    Serial.println("\n=== STARTING CAPSTONE DELIVERY MISSION ===");
    cozmo.resetOrigin();
    cozmo.enableStopOnCliff(true);

    // Phase 1: Mission Start Announcement
    cozmo.setBackpackWave(0, 200, 255);
    cozmo.setCubeSpin(1, 0, 255, 100, 24);
    cozmo.showText("MISSION\nSTART!", -1, -1, 2);
    cozmo.playHelloVoice();
    waitSafe(1200);

    // Phase 2: Drive Out to Delivery Zone (200 mm forward)
    cozmo.showFace(FACE_HAPPY);
    cozmo.setLiftHeight(40.0f);
    cozmo.driveDistanceMm(200.0f, 95.0f);
    waitPath();

    // Abort cleanly if cliff or pickup interrupted the run
    if (cozmo.isCliffDetected() || cozmo.isPickedUp()) {
        cozmo.showText("ABORTED!", -1, -1, 2);
        cozmo.setBackpackBlink(255, 0, 0);
        cozmo.playChirp(900.0f, 250.0f, 300);
        return;
    }

    // Phase 3: Salute & Signal Arrival at Drop Zone
    cozmo.setBackpackRGB(255, 200, 0,  0, 255, 100,  0, 180, 255);
    cozmo.setLiftHeight(88.0f);
    cozmo.playChirp(600.0f, 1800.0f, 200);
    waitSafe(900);
    cozmo.setLiftHeight(34.0f);
    waitSafe(700);

    // Phase 4: Turn 180 degrees and Return to Base
    cozmo.showText("RETURN\nHOME", -1, -1, 2);
    cozmo.turnAngleDeg(180.0f);
    waitPath();
    cozmo.driveDistanceMm(200.0f, 95.0f);
    waitPath();
    cozmo.turnAngleDeg(180.0f);
    waitPath();

    // Phase 5: Victory Celebration!
    cozmo.showFace(FACE_HEARTS);
    cozmo.setBackpackColor(0, 255, 100);
    cozmo.setCubePulse(1, 0, 255, 100);
    cozmo.playTone(523.25f, 160); waitSafe(40);
    cozmo.playTone(659.25f, 160); waitSafe(40);
    cozmo.playTone(783.99f, 320);
    Serial.printf("Mission Complete! Final Odometry Drift: (%.1f, %.1f) mm\n",
                  cozmo.poseX(), cozmo.poseY());
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.setVolume(65535);
    cozmo.enableStopOnCliff(true);

    // Connect available Light Cubes over BLE
    cozmo.setAccessoryDiscovery(true);
    waitSafe(2500);
    cozmo.connectAllCubes();
    waitSafe(1500);

    lastBtnCount = cozmo.backpackButtonPressCount();
    cozmo.showText("PRESS\nBUTTON", -1, -1, 2);
    cozmo.setBackpackPulse(0, 160, 255);
    Serial.println("Ready! Press Cozmo's backpack button to launch the Capstone Mission!");
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    if (cozmo.backpackButtonPressCount() != lastBtnCount) {
        lastBtnCount = cozmo.backpackButtonPressCount();
        runDeliveryMission();
        cozmo.showText("PRESS\nBUTTON", -1, -1, 2);
    }
}
```

### Final Capstone Engineering Challenge (Grade 11)
Upgrade `runDeliveryMission()` by integrating **Lesson 12's Camera Cube Vision (`detectCube`)** OR **Lesson 10's Cube Tap trigger** so Cozmo only returns to base *after* a teammate taps Cube #1 at the delivery zone!

---

## Part 4: Course Closing & Reflection (15 Minutes)

### Congratulations — You Completed All 13 STEM Robotics Lessons!
Look at everything you mastered across 13 × 90-minute labs:
- Hardware & Embedded C++ on **ESP32 (`ESP-WROOM-32`)**
- Direct Wi-Fi UDP & Dual-Mode `WIFI_AP_STA` networking
- Differential motor control, Lift/Head kinematics, and closed-loop `(X, Y, θ)` Odometry
- 128×32 OLED framebuffer graphics & 22 kHz audio synthesis
- RGB/IR LED control & Bluetooth LE multi-cube communication
- Hardware cliff safety, 3-axis IMU sensors, and on-board ESP32 computer vision!

### Final Course Reflection (Exit Ticket)
- **🟢 Grade 10:** Which Cozmo function was your favorite to program, and how would you use it in a school robotics competition?
- **🟣 Grade 11:** What was the hardest engineering bug you solved during this course (timing, odometry drift, Wi-Fi, lighting for vision, or state machines), and how did you fix it?

---

⬅ **[Previous: Lesson 12 — Camera & Vision](Lesson_12_Camera_and_Vision.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; 🏠 **[Main GitHub Repository README](../../README.md)**
