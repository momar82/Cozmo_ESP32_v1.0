# Lesson 11: Robot Sensors & Hardware Cliff Auto-Stop Safety

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 05](Lesson_05_Drive_and_Motors.md) & [Lesson 09](Lesson_09_Backpack_and_IR_LEDs.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo, sturdy desk (keep hands ready to catch during cliff tests!) |

![Cliff Sensor Safety Auto-Stop Animation](../media/gifs/L11_sensors_cliff_safety.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Activate hardware cliff auto-stop (`enableStopOnCliff(true)`)** and read all 4 infrared cliff sensors (`cliffRaw(0..3)`, `cliffMin()`, `isCliffDetected()`).
2. 🟢 **React to robot state flags** (`isPickedUp()`, `isFalling()`, `isOnCharger()`, `backpackButtonPressed()`) using Cozmo's face, speaker, and LEDs.
3. 🟣 *(Grade 11 Advanced)* **Build a complete Autonomous "Tabletop Explorer" Robot** that patrols safely inside a desk boundary without ever falling off, while reacting to pickups and tilt via the 3-axis IMU!

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How Do Cliff Sensors Keep Cozmo From Falling Off a Table?
Underneath Cozmo's treads sit **4 tiny infrared (IR) sensors**:
- When Cozmo is on a **light desk**, infrared light bounces off the surface back to the sensor → **high number (`~180–500+`)**.
- When Cozmo's front wheels reach an **edge / drop-off** (or black tape!), the IR light disappears into empty space → **low number (`< 100`)** and `cozmo.isCliffDetected()` immediately becomes **`true`**!
- Calling **`cozmo.enableStopOnCliff(true)`** tells Cozmo's own internal motor controller to slam the brakes in **milliseconds** — faster than Wi-Fi!

![Robot Sensors and Cliff Safety Diagram](../../docs/images/cozmo/func_sensors_cliff.png)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Living Sensor Reactions (30 Minutes)

Upload this sketch and interact with Cozmo:
1. **Pick Cozmo up** → Surprised face + Orange backpack + Beep!
2. **Put him on his charger** → Sleepy face + Blue pulse!
3. **Press his backpack button** → Heart eyes + Happy chirp!
4. **Slide him near a table edge (holding him safely!)** → Red warning + `"CLIFF!"`

```cpp
// Lesson 11 (Grade 10 Basic) - Interactive Robot Sensor Reactions
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
uint32_t lastBtnCount = 0;
int lastMood = -1;  // Avoid re-sending same face every loop

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.setVolume(65535);
    cozmo.enableStopOnCliff(true);  // Always enable hardware cliff protection!
    lastBtnCount = cozmo.backpackButtonPressCount();
    Serial.println("Sensor lab active! Pick up Cozmo, press his button, or test the charger.");
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected() || !cozmo.hasRobotState()) return;

    // 1. Backpack button press event
    if (cozmo.backpackButtonPressCount() != lastBtnCount) {
        lastBtnCount = cozmo.backpackButtonPressCount();
        Serial.printf("[BUTTON] Pressed! Count = %lu\n", (unsigned long)lastBtnCount);
        cozmo.showFace(FACE_HEARTS);
        cozmo.setBackpackColor(255, 0, 160);
        cozmo.playChirp(600.0f, 1800.0f, 180);
        lastMood = 99;
        return;
    }

    // 2. Priority safety & state reactions
    if (cozmo.isPickedUp() || cozmo.isFalling()) {
        if (lastMood != 1) {
            lastMood = 1;
            Serial.println("[SENSOR] Picked up!");
            cozmo.showFace(FACE_SURPRISED);
            cozmo.setBackpackColor(255, 120, 0);
            cozmo.playBeep(140);
        }
    } else if (cozmo.isCliffDetected()) {
        if (lastMood != 2) {
            lastMood = 2;
            Serial.printf("[SENSOR] CLIFF DETECTED! cliffMin=%u\n", cozmo.cliffMin());
            cozmo.showText("CLIFF!", -1, -1, 2);
            cozmo.setBackpackBlink(255, 0, 0);
            cozmo.playChirp(900.0f, 300.0f, 200);
        }
    } else if (cozmo.isOnCharger()) {
        if (lastMood != 3) {
            lastMood = 3;
            Serial.println("[SENSOR] Resting on charger.");
            cozmo.showFace(FACE_SLEEP);
            cozmo.setBackpackPulse(0, 120, 255);
        }
    } else {
        if (lastMood != 0) {
            lastMood = 0;
            cozmo.showFace(FACE_HAPPY);
            cozmo.setBackpackColor(0, 255, 120);
        }
    }
}
```

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Autonomous Tabletop Explorer (30 Minutes)

Build an autonomous robot that explores an open desk **forever without falling off**!
When a cliff edge is detected:
1. Hardware `enableStopOnCliff(true)` halts Cozmo instantly.
2. Cozmo displays `FACE_SURPRISED`, flashes **Red**, backs up `-75 mm`, turns away by `115°`, and resumes patrolling!
3. Pressing Cozmo's **backpack button** pauses/resumes patrol cleanly.

```cpp
// Lesson 11 (Grade 11 Advanced) - Autonomous Cliff-Safe Tabletop Explorer FSM
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

enum PatrolState { PAUSED, CRUISING, AVOID_BACKUP, AVOID_TURN };
PatrolState pState = PAUSED;
uint32_t stateTimerMs = 0;
uint32_t lastBtnCount = 0;
bool turnLeftNext = true;

void setPatrolState(PatrolState next) {
    pState = next;
    stateTimerMs = millis();

    switch (pState) {
        case PAUSED:
            cozmo.stopAll();
            cozmo.showText("PAUSED\nBTN=GO", -1, -1, 2);
            cozmo.setBackpackColor(0, 120, 255);
            Serial.println("[PATROL] PAUSED (press backpack button to start)");
            break;

        case CRUISING:
            cozmo.showFace(FACE_HAPPY);
            cozmo.setBackpackColor(0, 255, 100);
            cozmo.driveWheels(85.0f, 85.0f);
            Serial.println("[PATROL] CRUISING forward...");
            break;

        case AVOID_BACKUP:
            cozmo.stopAll();
            cozmo.showFace(FACE_SURPRISED);
            cozmo.setBackpackBlink(255, 0, 0);
            cozmo.playChirp(1000.0f, 400.0f, 180);
            cozmo.driveDistanceMm(-75.0f, 90.0f);
            Serial.println("[PATROL] CLIFF! Backing up 75 mm...");
            break;

        case AVOID_TURN: {
            float angle = turnLeftNext ? 115.0f : -125.0f;
            turnLeftNext = !turnLeftNext;
            cozmo.turnAngleDeg(angle);
            Serial.printf("[PATROL] Turning %.0f deg away from edge...\n", angle);
            break;
        }
    }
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
    cozmo.setLiftHeight(34.0f);
    cozmo.setHeadAngle(0.0f);
    lastBtnCount = cozmo.backpackButtonPressCount();

    setPatrolState(PAUSED);  // Safe start: press Cozmo's backpack button to begin!
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected() || !cozmo.hasRobotState()) return;

    // Backpack button toggles PAUSED <-> CRUISING
    if (cozmo.backpackButtonPressCount() != lastBtnCount) {
        lastBtnCount = cozmo.backpackButtonPressCount();
        setPatrolState(pState == PAUSED ? CRUISING : PAUSED);
        return;
    }

    // Safety override: picking up Cozmo immediately pauses patrol
    if (cozmo.isPickedUp() && pState != PAUSED) {
        setPatrolState(PAUSED);
        return;
    }

    // Patrol Finite State Machine
    if (pState == CRUISING) {
        if (cozmo.isCliffDetected()) {
            setPatrolState(AVOID_BACKUP);
        } else {
            cozmo.driveWheels(85.0f, 85.0f);  // Refresh motor command
        }
    } else if (pState == AVOID_BACKUP) {
        if (millis() - stateTimerMs > 400 && !cozmo.isPathing()) {
            setPatrolState(AVOID_TURN);
        }
    } else if (pState == AVOID_TURN) {
        if (millis() - stateTimerMs > 400 && !cozmo.isPathing()) {
            setPatrolState(CRUISING);
        }
    }
}
```

### Engineering Challenge (Grade 11)
Use the **4 individual cliff channels (`cliffRaw(0..3)`)** to figure out whether the table edge is on Cozmo's **Left** or **Right** side, and always turn **away** from the side that saw the drop-off!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Sensors API Cheat Sheet
| Function | Description |
| :--- | :--- |
| `cozmo.enableStopOnCliff(true)` | Enables instant internal hardware cliff brake |
| `cozmo.isCliffDetected()` / `cliffMin()` / `cliffRaw(0..3)` | Cliff detection flag & 4 raw IR sensor readings |
| `cozmo.isPickedUp()` / `isFalling()` | Robot lifted or falling safety flags |
| `cozmo.isOnCharger()` / `isCharging()` / `batteryVoltage()` | Power & charging telemetry |
| `cozmo.accelX/Y/Z()` / `gyroX/Y/Z()` | 3-axis IMU telemetry at 30 Hz |
| `cozmo.backpackButtonPressed()` / `backpackButtonPressCount()` | Backpack button state & press counter |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** Why can dark black electrical tape on a white table trick Cozmo's cliff sensor into stopping?
- **🟣 Grade 11:** Why is hardware `enableStopOnCliff(true)` safer than checking `if (cozmo.isCliffDetected()) cozmo.stopAll();` over Wi-Fi alone?

---

⬅ **[Previous: Lesson 10 — Light Cubes (BLE)](Lesson_10_Light_Cubes_BLE.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 12 — Camera & Vision](Lesson_12_Camera_and_Vision.md)**
