# Lesson 04: "Hello World!" — Your First Cozmo Program

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lessons 01–03](Lesson_03_Intro_to_Cozmo.md) |
| **Materials** | ESP32 Dev Module, USB data cable, Anki Cozmo robot |

![Hello World UDP Handshake Animation](../media/gifs/L04_hello_world_handshake.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Write, upload, and run a complete "Hello World!" sketch** that makes Cozmo greet the class with his face screen, speaker, backpack LEDs, and a friendly head/lift wave.
2. 🟢 **Explain the 4 essential parts** of every `CozmoESP32` sketch: `#include`, `CozmoClient cozmo;`, `setup()` connection, and `loop()` heartbeat (`cozmo.update()`).
3. 🟣 *(Grade 11 Advanced)* **Build a non-blocking `millis()` animation sequence** (without freezing `cozmo.update()` using long `delay()` calls).

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### Why Every Programmer Starts with "Hello World!"
In computer science, **"Hello World!"** is the traditional first program that proves your code, compiler, and hardware all work together. For a robot, "Hello World!" is even cooler — Cozmo can actually **say "Hello!" out loud**, **show `"HELLO!"` on his face**, **flash his lights**, and **wave his arm**!

### The Golden Rule of `CozmoESP32`: Keep `cozmo.update()` Alive!
Cozmo expects a heartbeat **ping** from the ESP32 every **500 milliseconds**. If your code freezes with a long `delay(5000)`, Cozmo thinks the controller disappeared and disconnects!
- **Good habit:** Write a tiny helper function `waitWithUpdates(ms)` that keeps calling `cozmo.update()` during pauses!

![Arduino IDE Direct Code Example](../../docs/images/ide/step5_direct_code_example.png)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Cozmo Says "Hello World!" (30 Minutes)

Copy this complete sketch, fill in your Cozmo's `COZMO_SSID` and `COZMO_PASS`, upload it to your ESP32, and watch Cozmo come alive!

```cpp
// Lesson 04 (Grade 10 Basic) - "Hello World!" First Cozmo Program
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";    // <-- Put YOUR Cozmo SSID here
const char* COZMO_PASS = "YOUR_PASSWORD";   // <-- Put YOUR Cozmo Password here

CozmoClient cozmo;

// Safe wait helper: pauses while keeping Cozmo's heartbeat alive!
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
    Serial.println("\n=== Lesson 04: Cozmo Hello World! ===");

    // 1. Connect to Cozmo's Wi-Fi and start UDP session
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("ERROR: Could not connect to Cozmo!");
        return;
    }
    Serial.println("Connected! Running Hello World greeting...");

    // 2. Set volume to 100% and look up at the student
    cozmo.setVolume(65535);
    cozmo.setHeadAngle(0.45f);
    cozmo.setBackpackColor(0, 255, 120);   // Bright green

    // 3. Display "HELLO!" on Cozmo's OLED face and speak!
    cozmo.showText("HELLO\nWORLD!", -1, -1, 2);
    cozmo.playHelloVoice();
    waitSafe(1500);

    // 4. Wave his lift arm up and down with a happy smile!
    cozmo.showFace(FACE_HAPPY);
    cozmo.setLiftHeight(85.0f);            // Raise arm up
    waitSafe(800);
    cozmo.setLiftHeight(35.0f);            // Lower arm down
    waitSafe(800);

    // 5. Finish with heart eyes and a happy chirp
    cozmo.showFace(FACE_HEARTS);
    cozmo.playChirp(600.0f, 1800.0f, 200);
    Serial.println("Hello World greeting complete!");
}

void loop() {
    cozmo.update();  // Keep Cozmo connected!
}
```

### Line-by-Line Code Breakdown
| Line | What It Does |
| :--- | :--- |
| `cozmo.setVolume(65535);` | Sets speaker volume to maximum (`0` = mute, `65535` = 100%) |
| `cozmo.setHeadAngle(0.45f);` | Tilts Cozmo's head up (~26°) so he looks at you |
| `cozmo.showText("HELLO\nWORLD!", -1, -1, 2);` | Centers two lines of large text on his 128×32 OLED screen |
| `cozmo.playHelloVoice();` | Plays Cozmo's built-in `"Hello!"` voice audio |
| `cozmo.setLiftHeight(85.0f);` | Raises his lift arm to 85 mm to wave hello |
| `waitSafe(800);` | Waits 0.8 seconds **without** blocking `cozmo.update()` |

### Try Modifying It! (Grade 10)
Change `"HELLO\nWORLD!"` to your own name (e.g., `"HI\nAHMED!"`) and change the backpack color to blue `(0, 100, 255)`!

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Non-Blocking State Machine Greeting (30 Minutes)

In professional embedded C++, we avoid blocking `while` loops altogether and use a **Finite State Machine (FSM)** driven by `millis()`. This lets Cozmo perform a multi-step greeting **while simultaneously listening** for sensor events (like being picked up or having his backpack button pressed)!

```cpp
// Lesson 04 (Grade 11 Advanced) - Non-Blocking State Machine "Hello World!"
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

enum GreetingStep {
    STEP_IDLE,
    STEP_TEXT_VOICE,
    STEP_WAVE_UP,
    STEP_WAVE_DOWN,
    STEP_CELEBRATE,
    STEP_DONE
};

GreetingStep step = STEP_TEXT_VOICE;
uint32_t stepStartMs = 0;
uint32_t lastBtnCount = 0;

void enterStep(GreetingStep next) {
    step = next;
    stepStartMs = millis();

    switch (step) {
        case STEP_TEXT_VOICE:
            Serial.println("[FSM] Step 1: Text + Voice");
            cozmo.setVolume(65535);
            cozmo.setHeadAngle(0.45f);
            cozmo.setBackpackColor(0, 200, 255);
            cozmo.showText("HELLO\nSTEM 11", -1, -1, 2);
            cozmo.playHelloVoice();
            break;

        case STEP_WAVE_UP:
            Serial.println("[FSM] Step 2: Lift Wave Up");
            cozmo.showFace(FACE_HAPPY);
            cozmo.setLiftHeight(88.0f);
            break;

        case STEP_WAVE_DOWN:
            Serial.println("[FSM] Step 3: Lift Wave Down");
            cozmo.setLiftHeight(34.0f);
            break;

        case STEP_CELEBRATE:
            Serial.println("[FSM] Step 4: Celebrate!");
            cozmo.showFace(FACE_HEARTS);
            cozmo.setBackpackWave(0, 255, 120);
            cozmo.playChirp(600.0f, 1800.0f, 220);
            break;

        case STEP_DONE:
            Serial.println("[FSM] Done! Press Cozmo's backpack button to replay.");
            cozmo.showFace(FACE_NEUTRAL);
            cozmo.setBackpackColor(0, 120, 255);
            break;

        default:
            break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }
    lastBtnCount = cozmo.backpackButtonPressCount();
    enterStep(STEP_TEXT_VOICE);
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    // Instant interrupt reaction: works EVEN in the middle of the greeting!
    if (cozmo.isPickedUp()) {
        cozmo.showFace(FACE_SURPRISED);
        cozmo.setBackpackColor(255, 80, 0);
        return;
    }

    // Replay greeting whenever the backpack button is pressed
    if (cozmo.backpackButtonPressCount() != lastBtnCount) {
        lastBtnCount = cozmo.backpackButtonPressCount();
        enterStep(STEP_TEXT_VOICE);
        return;
    }

    // Non-blocking state transitions
    uint32_t elapsed = millis() - stepStartMs;
    if (step == STEP_TEXT_VOICE && elapsed >= 1600) enterStep(STEP_WAVE_UP);
    else if (step == STEP_WAVE_UP && elapsed >= 800) enterStep(STEP_WAVE_DOWN);
    else if (step == STEP_WAVE_DOWN && elapsed >= 800) enterStep(STEP_CELEBRATE);
    else if (step == STEP_CELEBRATE && elapsed >= 1500) enterStep(STEP_DONE);
}
```

### Engineering Challenge (Grade 11)
Add a **5th state** (`STEP_WINK`) before `STEP_DONE` where Cozmo shows `FACE_WINK`, tilts his head down slightly (`0.0f`), and plays a quick `playBeep(120)`!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10 Questions:**
  1. Why did we write `waitSafe(1500)` instead of `delay(1500)`?
  2. What does `\n` inside `"HELLO\nWORLD!"` do on Cozmo's OLED screen?
- **🟣 Grade 11 Questions:**
  1. Why can the Grade 11 state machine react instantly when Cozmo is picked up, even during a greeting?
  2. What happens to `millis() - stepStartMs` each time `enterStep()` is called?

---

⬅ **[Previous: Lesson 03 — Meet Cozmo](Lesson_03_Intro_to_Cozmo.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 05 — Drive & Motors](Lesson_05_Drive_and_Motors.md)**
