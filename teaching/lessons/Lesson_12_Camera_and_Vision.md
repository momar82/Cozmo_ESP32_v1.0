# Lesson 12: Camera Stream, Motion Detection & Cube Vision on ESP32

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 10](Lesson_10_Light_Cubes_BLE.md) & [Lesson 11](Lesson_11_Sensors_and_Cliff_Safety.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo, 1–3 Light Cubes, well-lit desk |

![On-Board ESP32 Camera Vision and Cube Tracking Animation](../media/gifs/L12_camera_vision_tracking.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Stream Cozmo's live camera directly into the ESP32** (`enableCamera(true, false)`) and decode frames into `160 × 120` grayscale with `cozmovision::decodeMiniGrayHalf()`.
2. 🟢 **Detect human hand motion (`detectMotion()`) and Light Cube markers (`detectCube()`)** completely on-board the ESP32 (no PC or cloud AI!).
3. 🟣 *(Grade 11 Advanced)* **Implement a Closed-Loop Proportional Visual Tracker** that turns Cozmo smoothly toward a Light Cube using `det.cx` (horizontal offset) and stops at an exact target distance using `det.distMm`!

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### Computer Vision on a $5 Microcontroller!
Most students think computer vision requires an expensive GPU or laptop. `CozmoVision` runs **100% inside your ESP32's 520 KB of RAM** using two clever tricks:
1. **Half-Scale IDCT Decoding:** Cozmo sends `320 × 240` compressed grayscale frames (`JPEGMinimizedGray`). The ESP32 decodes them directly into a **`160 × 120` grayscale image** (`19,200 bytes` — zero heap fragmentation!).
2. **Fast Frame Differencing & Marker Correlation:**
   - **`detectMotion(prevGray, currGray)`** compares the current frame with the previous frame to find **where** movement happened (**Left**, **Center**, or **Right**!).
   - **`detectCube(currGray, det)`** finds the black-and-white icon printed on Cozmo's Light Cubes and reports:
     - `det.cubeId` (`1` = Paperclip, `2` = Lamp, `3` = Deli Slicer)
     - `det.cx` (`-1.0` far left, `0.0` dead center, `+1.0` far right)
     - `det.distMm` (estimated distance in millimeters!)

![Camera Stream, Cube Vision and Motion Detection Diagram](../../docs/images/cozmo/func_camera_vision.png)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Motion Guard Dog & Cube Spotter (30 Minutes)

Upload this sketch, level Cozmo's head, and **wave your hand** or **hold up a Light Cube** in front of Cozmo! Watch him look toward the side where motion happened and announce whenever he spots a cube!

```cpp
// Lesson 12 (Grade 10 Basic) - On-Board ESP32 Motion Alarm & Cube Spotter
#include <CozmoESP32.h>
#include <string.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

// Two static 160x120 grayscale buffers (19.2 KB each — zero dynamic memory!)
static uint8_t currGray[cozmovision::HALF_PIXELS];
static uint8_t prevGray[cozmovision::HALF_PIXELS];
static bool hasPrev = false;

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.setVolume(65535);
    cozmo.setHeadAngle(0.05f);       // Look straight ahead
    cozmo.setLiftHeight(34.0f);      // Keep lift out of camera view!
    cozmo.setHeadLight(true);        // Front IR light helps camera see clearly
    cozmo.enableCamera(true, false); // Start 320x240 grayscale stream
    cozmo.showFace(FACE_NEUTRAL);

    Serial.println("Camera ON! Wave your hand or place a Light Cube 15-30 cm in front of Cozmo.");
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected() || !cozmo.hasNewFrame()) return;

    const auto& mini = cozmo.latestMiniGray();
    int w = cozmo.latestFrameWidth();
    int h = cozmo.latestFrameHeight();
    cozmo.consumeFrame();

    if (!cozmovision::decodeMiniGrayHalf(mini.data(), mini.size(), currGray, w, h)) {
        return;
    }

    // 1. Check for Light Cube marker first
    cozmovision::CubeDetection det;
    if (cozmovision::detectCube(currGray, det, 0, false)) {
        Serial.printf("[CUBE SPOTTED] Cube #%d | dist=%.0f mm | offsetX=%+.2f\n",
                      det.cubeId, det.distMm, det.cx);
        char msg[24];
        snprintf(msg, sizeof(msg), "CUBE #%d\n%.0f mm", det.cubeId, det.distMm);
        cozmo.showText(msg, -1, -1, 2);
        cozmo.setBackpackColor(0, 255, 100);
    }
    // 2. Otherwise check for hand motion (Left / Center / Right)
    else if (hasPrev) {
        cozmovision::MotionResult mr = cozmovision::detectMotion(prevGray, currGray, 24);
        if (mr.detected) {
            Serial.printf("[MOTION] %.1f%% changed | cx=%+.2f (L=%.1f%% C=%.1f%% R=%.1f%%)\n",
                          mr.ratio * 100.0f, mr.cx,
                          mr.left * 100.0f, mr.center * 100.0f, mr.right * 100.0f);
            if (mr.cx < -0.20f)      cozmo.showFace(FACE_LOOK_LEFT);
            else if (mr.cx > 0.20f)  cozmo.showFace(FACE_LOOK_RIGHT);
            else                     cozmo.showFace(FACE_SURPRISED);
            cozmo.setBackpackColor(255, 180, 0);
        }
    }

    memcpy(prevGray, currGray, sizeof(prevGray));
    hasPrev = true;
}
```

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Closed-Loop Proportional Visual Cube Follower (30 Minutes)

In robotics control theory, a **Proportional Controller ($P$-Controller)** computes motor speed proportionally to visual error:
- **Steering error:** $e_x = \text{det.cx}$ (if cube is to the right, `det.cx > 0`, turn right proportionally!)
- **Distance error:** $e_d = \text{det.distMm} - 110\text{ mm}$ (approach until exactly `110 mm` away, then stop!)

Upload this Grade 11 sketch, place a Light Cube `20–35 cm` in front of Cozmo, and watch Cozmo **lock onto the cube visually, center it, and drive smoothly right up to it**!

```cpp
// Lesson 12 (Grade 11 Advanced) - Proportional Visual Cube Tracker (P-Controller)
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
static uint8_t currGray[cozmovision::HALF_PIXELS];

const float TARGET_DIST_MM = 115.0f;  // Stop cleanly 11.5 cm from cube
const float KP_TURN        = 95.0f;   // Proportional gain for steering (mm/s per unit cx)
const float KP_DRIVE       = 0.70f;   // Proportional gain for forward approach
uint32_t lastSeenMs = 0;

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);
    cozmo.setHeadAngle(0.02f);       // Level camera
    cozmo.setLiftHeight(34.0f);      // Lower lift below camera view
    cozmo.setHeadLight(true);
    cozmo.enableCamera(true, false);
    cozmo.showText("TRACK\nCUBE", -1, -1, 2);
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    // Safety timeout: if cube disappears for > 450 ms, stop wheels!
    if (lastSeenMs > 0 && millis() - lastSeenMs > 450) {
        cozmo.driveWheels(0.0f, 0.0f);
        cozmo.setBackpackColor(0, 120, 255);
        lastSeenMs = 0;
    }

    if (!cozmo.hasNewFrame()) return;

    const auto& mini = cozmo.latestMiniGray();
    int w = cozmo.latestFrameWidth();
    int h = cozmo.latestFrameHeight();
    cozmo.consumeFrame();

    if (!cozmovision::decodeMiniGrayHalf(mini.data(), mini.size(), currGray, w, h)) return;

    cozmovision::CubeDetection det;
    if (cozmovision::detectCube(currGray, det, 0, false)) {
        lastSeenMs = millis();

        // Proportional steering & forward speed
        float turnCmd = constrain(det.cx * KP_TURN, -75.0f, 75.0f);
        float distErr = det.distMm - TARGET_DIST_MM;
        float fwdCmd  = (fabsf(det.cx) < 0.35f && distErr > 12.0f)
                        ? constrain(distErr * KP_DRIVE, 35.0f, 100.0f)
                        : 0.0f;

        if (fabsf(det.cx) < 0.12f && distErr <= 12.0f) {
            cozmo.driveWheels(0.0f, 0.0f);
            cozmo.showFace(FACE_HEARTS);
            cozmo.setBackpackColor(0, 255, 100);
            Serial.printf("[LOCKED!] Cube #%d reached at %.0f mm!\n", det.cubeId, det.distMm);
        } else {
            // Left wheel = fwd + turn, Right wheel = fwd - turn
            cozmo.driveWheels(fwdCmd + turnCmd, fwdCmd - turnCmd);
            cozmo.setBackpackColor(255, 200, 0);
            Serial.printf("[TRACK] Cube #%d | cx=%+.2f | dist=%.0fmm | L=%.0f R=%.0f\n",
                          det.cubeId, det.cx, det.distMm,
                          fwdCmd + turnCmd, fwdCmd - turnCmd);
        }
    }
}
```

### Engineering Challenge (Grade 11)
When `[LOCKED!]` triggers (cube centered within `115 mm`), make Cozmo **automatically pick up the cube**: drive forward `55 mm` (`driveDistanceMm(55)`), raise his lift to `90 mm` (`setLiftHeight(90.0f)`), play a victory chirp, and spin 180° holding the cube!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Camera & Vision API Cheat Sheet
| Function | Description |
| :--- | :--- |
| `cozmo.enableCamera(true, false)` | Starts 320×240 grayscale camera stream |
| `cozmo.hasNewFrame()` / `consumeFrame()` | Checks & acknowledges new camera frame |
| `cozmovision::decodeMiniGrayHalf(...)` | Decodes frame into `160×120` grayscale buffer |
| `cozmovision::detectMotion(prev, curr, 24)` | Returns `detected`, `ratio`, `cx`, `left/center/right` |
| `cozmovision::detectCube(gray, det, id)` | Returns `found`, `cubeId`, `cx`, `cy`, `distMm`, `score` |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** Why did we call `cozmo.setLiftHeight(34.0f)` before turning on the camera?
- **🟣 Grade 11:** What happens if you increase `KP_TURN` too much (e.g., from `95` to `350`) in a Proportional Controller?

---

⬅ **[Previous: Lesson 11 — Sensors & Cliff Safety](Lesson_11_Sensors_and_Cliff_Safety.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 13 — Capstone Hotspot & Mission](Lesson_13_Capstone_Web_Hotspot.md)**
