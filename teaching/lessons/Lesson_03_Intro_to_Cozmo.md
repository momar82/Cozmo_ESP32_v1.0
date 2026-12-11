# Lesson 03: Meet Cozmo — Main Parts, Sensors & Complete Function Tour

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 01](Lesson_01_Arduino_IDE_Setup.md) & [Lesson 02](Lesson_02_Intro_to_ESP32.md) |
| **Materials** | Anki Cozmo robot + charger, 3 Light Cubes, ESP32 Dev Module, USB data cable |

![Cozmo Robot Subsystems Animated Tour](../media/gifs/L03_cozmo_systems_tour.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Identify all 9 actuators and 8 sensors** built into Anki Cozmo and classify each as an **Input (Sensor)** or **Output (Actuator)**.
2. 🟢 **Run a live Robot Inspection Sketch** that prints Cozmo's real-time hardware status (battery, lift height, head angle, cliff sensors, IMU) to the Serial Monitor.
3. 🟣 *(Grade 11 Advanced)* **Analyze the Sense → Think → Act robotics loop** and map Cozmo's internal Wi-Fi UDP telemetry (`RobotState` at 30 Hz) to hardware behaviors.

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### Inside the Anki Cozmo Robot
Cozmo may fit in the palm of your hand, but it packs more sensors and actuators than many university robots! Every robot in STEM engineering works on three pillars:
1. **SENSE (Inputs):** Collect information about the world (camera, cliff sensors, IMU, cube taps, battery).
2. **THINK (ESP32 Code):** Your C++ code decides what to do next.
3. **ACT (Outputs):** Move motors, display expressions, play sounds, and flash LEDs.

![Anki Cozmo Anatomy Diagram](../media/images/cozmo_anatomy.png)

### Complete Inventory of Cozmo Functions in `CozmoESP32`

#### Outputs — 9 Actuators (Things Cozmo Can DO)
| # | Actuator | What It Does | Covered In |
| :-: | :--- | :--- | :---: |
| 1 | **Left & Right Wheel Treads** | Drive forward, reverse, curve, or spin up to `±200 mm/s` | Lesson 05 |
| 2 | **Hardware Path Follower** | Drives exact millimeter distances and exact degree turns | Lesson 06 |
| 3 | **Articulated Lift Arm** | Moves smoothly from `32 mm` (bottom) to `92 mm` (top) to pick up cubes | Lesson 05 |
| 4 | **Tilting Head Motor** | Tilts from `-0.43 rad` (-25° down) to `+0.77 rad` (+44° up) | Lesson 05 |
| 5 | **128×32 OLED Face Screen** | Shows 13 expressive faces, custom text, and pixel graphics | Lesson 07 |
| 6 | **22,050 Hz Built-in Speaker** | Speaks `"Hello!"`, plays chirps, beeps, tones, and songs with 0–100% volume | Lesson 08 |
| 7 | **Backpack RGB + Side LEDs** | 3 center RGB LEDs + 2 red side LEDs (Solid, Pulse, Wave, Police, 3-Zone) | Lesson 09 |
| 8 | **Front IR Headlight** | Illuminates dark areas for Cozmo's camera | Lesson 09 |
| 9 | **3 Interactive Light Cubes (BLE)** | 4 RGB corner LEDs per cube (Solid, Pulse, Blink, Spin) | Lesson 10 |

#### Inputs — 8 Sensors (Things Cozmo Can FEEL / SEE)
| # | Sensor | What It Measures | Covered In |
| :-: | :--- | :--- | :---: |
| 1 | **4× Cliff IR Sensors** | Floor drop-offs underneath Cozmo (`cliffRaw(0..3)`, `isCliffDetected()`) | Lesson 11 |
| 2 | **3-Axis Accelerometer** | Linear acceleration & tilt (`accelX/Y/Z()`) | Lesson 11 |
| 3 | **3-Axis Gyroscope** | Rotational turning speed (`gyroX/Y/Z()`) | Lesson 11 |
| 4 | **Odometry Encoders** | Live `(X, Y, heading)` pose on the table (`poseX/Y/AngleRad()`) | Lesson 06 |
| 5 | **Battery & Charger Flags** | Live volts (`batteryVoltage()`), `isOnCharger()`, `isCharging()`, `isPickedUp()` | Lesson 11 |
| 6 | **Backpack Button** | Press state & press count (`backpackButtonPressed()`) | Lesson 11 |
| 7 | **Cube Accelerometers & Battery** | Cube taps, tilt (`upAxis`), motion, and battery level | Lesson 10 |
| 8 | **320×240 Front Camera** | Live video stream, ESP32 motion detection, and Light Cube vision | Lesson 12 |

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Live Cozmo Hardware Inspector (30 Minutes)

Upload this sketch and watch Cozmo report his real-time status every second! Gently tilt Cozmo, lift him off the table, and move his lift arm by hand to watch the numbers change live.

```cpp
// Lesson 03 (Grade 10 Basic) - Live Cozmo Hardware Telemetry Inspector
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";    // <-- Your Cozmo Wi-Fi SSID
const char* COZMO_PASS = "YOUR_PASSWORD";   // <-- Your Cozmo Wi-Fi Password

CozmoClient cozmo;
uint32_t lastPrintMs = 0;

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== Lesson 03: Cozmo Hardware Inspector ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("ERROR: Could not connect to Cozmo!");
        return;
    }

    cozmo.showFace(FACE_NEUTRAL);
    cozmo.setBackpackColor(0, 180, 255);  // Cyan = inspecting
    Serial.println("Connected! Lift Cozmo or place him on his charger to watch sensors change:");
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    if (millis() - lastPrintMs >= 1000) {
        lastPrintMs = millis();
        Serial.println("--------------------------------------------------");
        Serial.printf("Battery   : %.2f V | OnCharger: %s | PickedUp: %s\n",
                      cozmo.batteryVoltage(),
                      cozmo.isOnCharger() ? "YES" : "NO",
                      cozmo.isPickedUp()  ? "YES" : "NO");
        Serial.printf("Head/Lift : Head = %.1f deg | Lift = %.1f mm\n",
                      cozmo.headAngleRad() * 57.2958f,
                      cozmo.liftHeightMm());
        Serial.printf("Cliff Min : %u | Cliff Detected: %s\n",
                      cozmo.cliffMin(),
                      cozmo.isCliffDetected() ? "DANGER!" : "Safe");
    }
}
```

### Hands-On Exploration Tasks (Grade 10)
1. Lift Cozmo off the desk — what happens to **`PickedUp`** and **`Cliff Min`**?
2. Place Cozmo back on his charging dock — what changes in **`OnCharger`** and **`Battery`**?
3. Gently raise Cozmo's lift arm with your fingers — record the **minimum** and **maximum** `Lift` value in millimeters!

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Full System Self-Test & Hardware IDs (30 Minutes)

Real aerospace and robotics systems run a **Power-On Self-Test (POST)** before starting a mission. This Grade 11 sketch reads Cozmo's factory serial numbers, NV RAM camera calibration, live 3-axis IMU vectors, and checks battery health!

```cpp
// Lesson 03 (Grade 11 Advanced) - Cozmo Power-On Self-Test (POST) & 30Hz Telemetry Audit
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
bool postDone = false;
uint32_t lastAuditMs = 0;

void runPowerOnSelfTest() {
    cozmo.requestCameraCalibration();
    uint32_t waitStart = millis();
    while (millis() - waitStart < 1000) {
        cozmo.update();
        delay(10);
    }

    Serial.println("\n========== COZMO POWER-ON SELF-TEST (POST) ==========");
    Serial.printf("Head Serial  : 0x%08lX\n", (unsigned long)cozmo.headSerial());
    Serial.printf("Body Serial  : 0x%08lX (HW Rev %lu)\n",
                  (unsigned long)cozmo.bodySerial(),
                  (unsigned long)cozmo.bodyHwVersion());
    Serial.printf("Battery      : %.2f V -> %s\n",
                  cozmo.batteryVoltage(),
                  cozmo.batteryVoltage() >= 3.70f ? "PASS" : "LOW BATTERY!");
    Serial.printf("Camera Calib : %s (fx=%.1f, fy=%.1f, cx=%.1f, cy=%.1f)\n",
                  cozmo.hasCameraCalib() ? "READ FROM NVRAM" : "DEFAULT",
                  cozmo.camFocalX(), cozmo.camFocalY(),
                  cozmo.camCenterX(), cozmo.camCenterY());
    Serial.println("=====================================================\n");

    // Visual & audio pass signal
    cozmo.setBackpackColor(0, 255, 100);
    cozmo.showText("POST\nPASS", -1, -1, 2);
    cozmo.playChirp(500.0f, 1400.0f, 180);
    postDone = true;
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected() || !cozmo.hasRobotState()) return;

    if (!postDone) {
        runPowerOnSelfTest();
    }

    // Stream live 3-axis IMU + Pose + Packet stats every 500 ms
    if (millis() - lastAuditMs >= 500) {
        lastAuditMs = millis();
        Serial.printf("Pose(%.0f,%.0f mm, %.0f deg) | Accel(%.0f,%.0f,%.0f) | Cliff[%u,%u,%u,%u] | RX:%lu\n",
                      cozmo.poseX(), cozmo.poseY(), cozmo.poseAngleRad() * 57.2958f,
                      cozmo.accelX(), cozmo.accelY(), cozmo.accelZ(),
                      cozmo.cliffRaw(0), cozmo.cliffRaw(1), cozmo.cliffRaw(2), cozmo.cliffRaw(3),
                      (unsigned long)cozmo.rxFrames());
    }
}
```

### Engineering Challenge (Grade 11)
Modify `runPowerOnSelfTest()` so that if `cozmo.batteryVoltage() < 3.65f`, Cozmo displays **`LOW BATT`**, turns his backpack **red**, and plays a warning beep instead of `POST PASS`!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10 Questions:**
  1. Name **3 actuators (outputs)** and **3 sensors (inputs)** on Cozmo.
  2. What unit does `cozmo.liftHeightMm()` return, and what is its range?
- **🟣 Grade 11 Questions:**
  1. Why is `while (millis() - waitStart < 1000) { cozmo.update(); }` better than `delay(1000)` while waiting for NV RAM calibration?
  2. What does the Sense → Think → Act loop look like when Cozmo stops before falling off a desk?

---

⬅ **[Previous: Lesson 02 — Intro to ESP32](Lesson_02_Intro_to_ESP32.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 04 — "Hello World!"](Lesson_04_Hello_World.md)**
