# Lesson 05: Driving & Motors — Wheels, Lift Arm & Head Tilt

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 04: "Hello World!"](Lesson_04_Hello_World.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo, clear 1 m × 1 m table/floor space *(optional for Grade 11: 2-axis joystick on GPIO34/35 + 2 buttons on GPIO25/26)* |

![Cozmo Motors, Lift Arm, and Head Tilt Animation](../media/gifs/L05_motors_drive_lift_head.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Control all 3 motor systems on Cozmo** — differential wheel treads (`driveWheels`, `driveArcade`), lift arm (`setLiftHeight`, `moveLift`), and head tilt (`setHeadAngle`, `moveHead`).
2. 🟢 **Explain differential steering** (how setting left and right wheel speeds differently makes a tank-tread robot curve or spin in place).
3. 🟣 *(Grade 11 Advanced)* **Combine an ESP32 hardware joystick + buttons (or Serial keyboard)** with smooth acceleration/clamping and cliff safety to drive Cozmo in real time.

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How Differential Tank Steering Works
Cozmo does not have a front steering wheel like a car. Instead, he has **two independent rubber tank treads** (Left and Right), each driven up to **`±200 mm/s`**:
- **Forward:** Both wheels positive → `driveWheels(120, 120)`
- **Reverse:** Both wheels negative → `driveWheels(-100, -100)`
- **Spin Left in Place:** Left backward, Right forward → `driveWheels(-90, +90)`
- **Smooth Right Curve:** Left faster than Right → `driveWheels(140, 60)` — or use `driveArcade(throttle, steering)`!

Cozmo also has two articulated joint motors:
- **Lift Arm:** `setLiftHeight(heightMm)` from **`32.0f mm`** (bottom) to **`92.0f mm`** (top).
- **Head Tilt:** `setHeadAngle(angleRad)` from **`-0.43f rad`** (~−25° down) to **`+0.77f rad`** (~+44° up).

![Motors and Path Tracking Diagram](../../docs/images/cozmo/func_motors_path.jpg)

> ⚠️ **Lab Safety:** Always call `cozmo.enableStopOnCliff(true);` and test with Cozmo in a clear space! Call `cozmo.stopAll();` whenever you want an emergency stop.

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Basic Motor Choreography (30 Minutes)

Upload this sketch to watch Cozmo drive forward, spin, wave his lift arm, tilt his head, and park safely!

```cpp
// Lesson 05 (Grade 10 Basic) - Wheels, Lift Arm & Head Tilt Demo
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

void waitSafe(uint32_t ms) {
    uint32_t start = millis();
    while (millis() - start < ms) {
        cozmo.update();
        delay(10);
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);       // Safety first!
    cozmo.showFace(FACE_HAPPY);

    // 1. Drive straight forward at 100 mm/s for 1.2 seconds
    Serial.println("1. Driving forward...");
    cozmo.driveWheels(100.0f, 100.0f);
    waitSafe(1200);
    cozmo.stopAll();
    waitSafe(400);

    // 2. Spin left in place
    Serial.println("2. Spinning left...");
    cozmo.driveWheels(-90.0f, 90.0f);
    waitSafe(800);
    cozmo.stopAll();
    waitSafe(400);

    // 3. Arcade curve forward-right (throttle=+0.6, steering=-0.4)
    Serial.println("3. Smooth arcade curve...");
    cozmo.driveArcade(0.6f, -0.4f);
    waitSafe(1000);
    cozmo.stopAll();

    // 4. Move Lift Arm & Head Tilt
    Serial.println("4. Raising lift & looking up...");
    cozmo.setLiftHeight(88.0f);          // Up (max ~92 mm)
    cozmo.setHeadAngle(0.55f);           // Look up (~31 deg)
    waitSafe(1000);

    Serial.println("5. Lowering lift & leveling head...");
    cozmo.setLiftHeight(34.0f);          // Down (min ~32 mm)
    cozmo.setHeadAngle(0.0f);            // Look straight ahead
    waitSafe(800);

    cozmo.stopAll();
    Serial.println("Motor demo complete!");
}

void loop() {
    cozmo.update();
}
```

### Guided Experiment (Grade 10)
Change `driveWheels(-90.0f, 90.0f)` so Cozmo spins **right** instead of left, and test how `waitSafe(...)` changes the turning angle!

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Real-Time Hardware Joystick + Lift Controller (30 Minutes)

Combine **Lesson 02's ESP32 ADC1 Joystick (`GPIO34/35`) + 2 Lift Buttons (`GPIO25/26`)** with **`CozmoClient`** to build a real wireless RC robot controller with smooth speed ramping and a live Serial telemetry loop!

```cpp
// Lesson 05 (Grade 11 Advanced) - Real-Time ESP32 Joystick + Button Robot Controller
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

const int JOY_X_PIN     = 34;  // ADC1: Steering (-1 right .. +1 left)
const int JOY_Y_PIN     = 35;  // ADC1: Throttle (-1 reverse .. +1 forward)
const int BTN_LIFT_UP   = 25;  // Active LOW (INPUT_PULLUP)
const int BTN_LIFT_DOWN = 26;  // Active LOW (INPUT_PULLUP)

CozmoClient cozmo;
float centerX = 2048.0f, centerY = 2048.0f;
float smoothThrottle = 0.0f, smoothSteering = 0.0f;
uint32_t lastControlMs = 0;

float readAxis(int pin, float center) {
    long sum = 0;
    for (int i = 0; i < 6; i++) sum += analogRead(pin);
    float norm = ((sum / 6.0f) - center) / 2048.0f;
    if (fabs(norm) < 0.14f) return 0.0f;
    return constrain(norm, -1.0f, 1.0f);
}

void setup() {
    Serial.begin(115200);
    delay(400);
    analogReadResolution(12);
    pinMode(BTN_LIFT_UP, INPUT_PULLUP);
    pinMode(BTN_LIFT_DOWN, INPUT_PULLUP);

    // Auto-calibrate joystick center at boot (do not touch stick!)
    long sx = 0, sy = 0;
    for (int i = 0; i < 40; i++) {
        sx += analogRead(JOY_X_PIN);
        sy += analogRead(JOY_Y_PIN);
        delay(5);
    }
    centerX = sx / 40.0f;
    centerY = sy / 40.0f;

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);
    cozmo.setHeadAngle(0.10f);
    cozmo.showText("RC\nREADY", -1, -1, 2);
    cozmo.setBackpackColor(0, 255, 120);
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    // 20 Hz control loop (every 50 ms)
    if (millis() - lastControlMs >= 50) {
        lastControlMs = millis();

        float targetThrottle = -readAxis(JOY_Y_PIN, centerY);
        float targetSteering = -readAxis(JOY_X_PIN, centerX);

        // Exponential low-pass filter for smooth, non-jerky driving
        smoothThrottle = smoothThrottle * 0.65f + targetThrottle * 0.35f;
        smoothSteering = smoothSteering * 0.65f + targetSteering * 0.35f;

        if (fabs(smoothThrottle) < 0.05f && fabs(smoothSteering) < 0.05f) {
            cozmo.driveWheels(0.0f, 0.0f);
        } else {
            cozmo.driveArcade(smoothThrottle * 0.85f, smoothSteering * 0.75f);
        }

        // Lift arm buttons
        bool up   = (digitalRead(BTN_LIFT_UP) == LOW);
        bool down = (digitalRead(BTN_LIFT_DOWN) == LOW);
        if (up && !down)        cozmo.moveLift(2.0f);
        else if (down && !up)   cozmo.moveLift(-2.0f);
        else                    cozmo.moveLift(0.0f);
    }
}
```

### Engineering Challenge (Grade 11)
Add a **Turbo / Precision Speed Toggle**: when BOTH lift buttons are pressed together, switch speed scaling between `40%` (precision cube docking) and `100%` (race mode), changing Cozmo's backpack color between **blue** and **red**!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Motor API Cheat Sheet
| Function | Parameters / Range |
| :--- | :--- |
| `cozmo.driveWheels(left, right)` | Speed in mm/s (`-200` to `+200`) |
| `cozmo.driveArcade(throttle, steer)` | `-1.0` to `+1.0` (`+steer` = left, `-steer` = right) |
| `cozmo.setLiftHeight(mm)` | `32.0f` (down) to `92.0f` (up) |
| `cozmo.moveLift(radPerSec)` | Velocity control (`> 0` up, `< 0` down, `0` stop) |
| `cozmo.setHeadAngle(rad)` | `-0.43f` (down) to `+0.77f` (up) |
| `cozmo.stopAll()` | Stops wheels and lift immediately |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** What wheel speeds make Cozmo spin clockwise (right) in place?
- **🟣 Grade 11:** Why did we smooth `smoothThrottle` with a low-pass filter (`0.65 * old + 0.35 * target`) instead of jumping directly to full speed?

---

⬅ **[Previous: Lesson 04 — Hello World](Lesson_04_Hello_World.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 06 — Path Tracking & Odometry](Lesson_06_Path_Tracking_and_Odometry.md)**
