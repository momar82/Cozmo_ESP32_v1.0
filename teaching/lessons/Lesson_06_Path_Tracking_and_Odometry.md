# Lesson 06: Path Tracking & Odometry — Driving Exact Distances & Shapes

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 05: Driving & Motors](Lesson_05_Drive_and_Motors.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo, flat desk/floor, ruler/tape measure (optional masking tape for start mark) |

![Path Tracking and Odometry Square Animation](../media/gifs/L06_path_odometry_square.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Explain why closed-loop path tracking is more accurate than timed driving**, and use `resetOrigin()`, `driveDistanceMm()`, and `turnAngleDeg()` to drive an exact geometric square.
2. 🟢 **Read live `(X, Y, heading)` odometry** from `poseX()`, `poseY()`, and `poseAngleRad()`.
3. 🟣 *(Grade 11 Advanced)* **Write a general regular-polygon & waypoint navigator** using `isPathing()`, Euclidean distance math, and `atan2()` heading calculations to return Cozmo to `(0, 0)`.

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### Timed Driving vs. Closed-Loop Odometry
In Lesson 05, we drove forward for `1200 ms`. What if the battery is slightly low or the desk is slippery? The robot stops at a different distance every time!

Cozmo solves this with **internal wheel encoders + gyroscope (Odometry)**:
- Cozmo constantly calculates his exact position: **`poseX()`** (mm forward), **`poseY()`** (mm left), and **`poseAngleRad()`** (heading angle).
- When you call `cozmo.driveDistanceMm(150.0f)`, Cozmo's on-board hardware path follower measures his wheels and stops **right at 150 mm**!
- When you call `cozmo.turnAngleDeg(90.0f)`, Cozmo rotates **precisely 90° left** (use `-90.0f` for 90° right)!

![Motors and Path Tracking Diagram](../../docs/images/cozmo/func_motors_path.jpg)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Drive an Exact 150 mm Square (30 Minutes)

Place a tiny piece of tape next to Cozmo's starting spot, upload this sketch, and watch Cozmo trace a **150 mm × 150 mm square** and return to the start!

```cpp
// Lesson 06 (Grade 10 Basic) - Exact 150 mm Square using Hardware Path Tracking
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

// Wait until Cozmo finishes the current drive/turn command
void waitUntilPathDone(uint32_t maxWaitMs = 6000) {
    uint32_t start = millis();
    // Brief grace delay so Cozmo sets isPathing() = true
    while (millis() - start < 250) {
        cozmo.update();
        delay(10);
    }
    while (cozmo.isPathing() && (millis() - start < maxWaitMs)) {
        cozmo.update();
        delay(15);
    }
    // Short settle pause
    uint32_t settle = millis();
    while (millis() - settle < 250) {
        cozmo.update();
        delay(10);
    }
}

void printPose(const char* label) {
    Serial.printf("%-18s -> X=%6.1f mm | Y=%6.1f mm | Heading=%6.1f deg\n",
                  label,
                  cozmo.poseX(),
                  cozmo.poseY(),
                  cozmo.poseAngleRad() * 57.2958f);
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);
    cozmo.resetOrigin();  // Set current spot as (0, 0, 0 deg)
    printPose("Start Origin");

    // Loop 4 times to drive a 150 mm square!
    for (int side = 1; side <= 4; side++) {
        char msg[24];
        snprintf(msg, sizeof(msg), "SIDE %d\n150mm", side);
        cozmo.showText(msg, -1, -1, 2);

        cozmo.driveDistanceMm(150.0f, 95.0f);  // Drive 150 mm at 95 mm/s
        waitUntilPathDone();
        printPose("After Straight");

        cozmo.turnAngleDeg(90.0f);             // Turn 90 degrees left
        waitUntilPathDone();
        printPose("After 90 Turn");
    }

    cozmo.showFace(FACE_HAPPY);
    cozmo.playChirp(600.0f, 1600.0f, 200);
    Serial.println("Square complete! Measure how close Cozmo returned to the start tape.");
}

void loop() {
    cozmo.update();
}
```

### Guided Experiment (Grade 10)
1. Measure Cozmo's actual side length with a ruler. How many millimeters off from `150 mm` was it?
2. Change the loop to drive an **equilateral triangle**! *(Hint: `side <= 3` and turn angle = `360 / 3 = 120.0f` degrees!)*

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Polygon Generator & Autonomous "Return Home" Math (30 Minutes)

In autonomous robotics, robots must navigate to arbitrary `(targetX, targetY)` coordinates using **2D trigonometry**:
- Distance to target: $d = \sqrt{(x_t - x)^2 + (y_t - y)^2}$
- Target bearing: $\theta_{\text{target}} = \operatorname{atan2}(y_t - y,\; x_t - x)$
- Shortest turn angle: $\Delta\theta = \text{wrapTo180}(\theta_{\text{target}} - \theta_{\text{current}})$

Copy and upload this Grade 11 navigator — it drives Cozmo through a list of `(X, Y)` waypoints and automatically computes the exact return-to-origin vector!

```cpp
// Lesson 06 (Grade 11 Advanced) - 2D Waypoint Navigator & Return-to-Home Odometry
#include <CozmoESP32.h>
#include <math.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

void waitPath(uint32_t timeoutMs = 7000) {
    uint32_t t0 = millis();
    while (millis() - t0 < 250) { cozmo.update(); delay(10); }
    while (cozmo.isPathing() && millis() - t0 < timeoutMs) { cozmo.update(); delay(15); }
    t0 = millis();
    while (millis() - t0 < 200) { cozmo.update(); delay(10); }
}

// Wrap any angle in degrees cleanly into (-180, +180]
float wrapDeg(float deg) {
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

// Navigate from current odometry pose to exact (targetX, targetY) in millimeters
void goToPoint(float targetX, float targetY, float speedMmps = 95.0f) {
    float dx = targetX - cozmo.poseX();
    float dy = targetY - cozmo.poseY();
    float dist = sqrtf(dx * dx + dy * dy);
    if (dist < 10.0f) return;  // Already within 10 mm

    float targetHeadingDeg = atan2f(dy, dx) * 57.2958f;
    float currentHeadingDeg = cozmo.poseAngleRad() * 57.2958f;
    float deltaDeg = wrapDeg(targetHeadingDeg - currentHeadingDeg);

    Serial.printf("[NAV] Target(%.0f, %.0f) | Turn %.1f deg | Drive %.1f mm\n",
                  targetX, targetY, deltaDeg, dist);

    if (fabsf(deltaDeg) > 3.0f) {
        cozmo.turnAngleDeg(deltaDeg);
        waitPath();
    }
    cozmo.driveDistanceMm(dist, speedMmps);
    waitPath();
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);
    cozmo.resetOrigin();
    cozmo.setBackpackColor(0, 180, 255);

    // Waypoint mission: visit 3 points, then return automatically to Home (0, 0)
    const float waypoints[][2] = {
        {160.0f,   0.0f},   // Point A
        {160.0f, 120.0f},   // Point B
        { 40.0f, 120.0f},   // Point C
        {  0.0f,   0.0f}    // Return Home!
    };

    for (int i = 0; i < 4; i++) {
        goToPoint(waypoints[i][0], waypoints[i][1]);
        Serial.printf("  Arrived at actual pose: (%.1f, %.1f) mm\n",
                      cozmo.poseX(), cozmo.poseY());
    }

    // Face original 0-degree heading
    float homeTurn = wrapDeg(0.0f - cozmo.poseAngleRad() * 57.2958f);
    cozmo.turnAngleDeg(homeTurn);
    waitPath();

    cozmo.setBackpackColor(0, 255, 100);
    cozmo.showText("HOME!", -1, -1, 2);
    cozmo.playHelloVoice();
}

void loop() {
    cozmo.update();
}
```

### Engineering Challenge (Grade 11)
Write a reusable function `void drivePolygon(int sides, float sideMm)` that can drive **any** regular polygon (Triangle `sides=3`, Square `sides=4`, Pentagon `sides=5`, Hexagon `sides=6`), and compute the final **position drift error** $\sqrt{x^2 + y^2}$ in millimeters!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Path Tracking API Cheat Sheet
| Function | Description |
| :--- | :--- |
| `cozmo.resetOrigin()` | Sets current position & angle as `(0, 0, 0)` |
| `cozmo.driveDistanceMm(mm, speed)` | Drives exact distance (negative mm = reverse) |
| `cozmo.turnAngleDeg(deg)` | Turns exact degrees (`+` = left, `-` = right) |
| `cozmo.isPathing()` | Returns `true` while Cozmo is executing a path |
| `cozmo.clearPath()` | Cancels any active path immediately |
| `cozmo.poseX()`, `poseY()`, `poseAngleRad()` | Live odometry position & heading |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** Why do we call `cozmo.resetOrigin()` before starting a path? What angle turns Cozmo 90° to the **right**?
- **🟣 Grade 11:** Why do we use `wrapDeg()` to keep turning angles between `-180°` and `+180°` instead of turning `+270°`?

---

⬅ **[Previous: Lesson 05 — Drive & Motors](Lesson_05_Drive_and_Motors.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 07 — OLED Face Display](Lesson_07_OLED_Face_and_Text.md)**
