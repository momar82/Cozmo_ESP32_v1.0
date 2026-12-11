# Lesson 07: OLED Face Display — Expressions, Text & Custom Graphics

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 04: "Hello World!"](Lesson_04_Hello_World.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo robot |

![Cozmo 128x32 OLED Expressions and Graphics Animation](../media/gifs/L07_oled_faces_text.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Display all 13 built-in facial expressions** (`FACE_HAPPY`, `FACE_HEARTS`, `FACE_WINK`, etc.) and **centered multi-line text** on Cozmo's 128×32 OLED screen.
2. 🟢 **Understand screen coordinates `(x, y)`** on a `128 × 32` monochrome pixel display.
3. 🟣 *(Grade 11 Advanced)* **Use the `CozmoDisplay` framebuffer class** to draw custom shapes (`drawLine`, `drawRect`, `drawRoundRect`, `drawCircle`) and create a live animated dashboard or bouncing graphic!

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How Cozmo's Face Screen Works
Cozmo's expressive face is a **`128 × 32` pixel monochrome OLED screen**:
- **X goes from `0` (left) to `127` (right).**
- **Y goes from `0` (top) to `31` (bottom).**
- Every pixel is either **ON (`1`, glowing cyan)** or **OFF (`0`, black)**.
- To keep Wi-Fi packets fast, `CozmoDisplay` automatically compresses your 4,096 pixels using **Run-Length Encoding (RLE)** before sending them to Cozmo!

![OLED Face and Speaker Diagram](../../docs/images/cozmo/func_oled_audio.jpg)

### All 13 Built-In Faces (`CozmoFace`)
`FACE_NEUTRAL` · `FACE_HAPPY` · `FACE_ANGRY` · `FACE_SAD` · `FACE_SURPRISED` · `FACE_HEARTS` · `FACE_BLINK` · `FACE_WINK` · `FACE_SLEEP` · `FACE_LOOK_LEFT` · `FACE_LOOK_RIGHT` · `FACE_LOOK_UP` · `FACE_QUESTION`

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Expression & Text Storyboard (30 Minutes)

Upload this sketch to watch Cozmo cycle through his emotions and show custom centered messages!

```cpp
// Lesson 07 (Grade 10 Basic) - OLED Built-in Expressions & Centered Text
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

    cozmo.setHeadAngle(0.45f);  // Tilt face up so the class can see clearly

    // 1. Show custom multi-line text (scale = 2, auto-centered with -1, -1)
    cozmo.showText("GRADE 10\nSTEM LAB", -1, -1, 2);
    waitSafe(2000);

    // 2. Cycle through expressive faces
    const CozmoFace faces[] = {
        FACE_NEUTRAL, FACE_HAPPY, FACE_WINK,
        FACE_HEARTS, FACE_SURPRISED, FACE_ANGRY,
        FACE_SAD, FACE_SLEEP, FACE_QUESTION
    };
    const int count = sizeof(faces) / sizeof(faces[0]);

    for (int i = 0; i < count; i++) {
        cozmo.showFace(faces[i]);
        waitSafe(1200);
    }

    // 3. Small text (scale = 1) fits up to 3 lines!
    cozmo.showText("COZMO ESP32\n128 x 32 OLED\nREADY TO CODE!", -1, -1, 1);
}

void loop() {
    cozmo.update();
}
```

### Guided Experiment (Grade 10)
Build a **3-scene mini story** on Cozmo's screen:
1. Scene 1: `FACE_SLEEP` + `"Zzz..."`
2. Scene 2: `FACE_SURPRISED` + `"WAKE UP!"`
3. Scene 3: `FACE_HEARTS` + `"HI CLASS!"`

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Custom `CozmoDisplay` Live HUD & Animation (30 Minutes)

Instead of static images, you can draw directly into a `CozmoDisplay` framebuffer at ~10 FPS! This Grade 11 sketch draws a **live telemetry dashboard** on Cozmo's own face (a framed battery bar graph + real-time voltage + animated radar dot)!

```cpp
// Lesson 07 (Grade 11 Advanced) - Custom CozmoDisplay Live Battery HUD & Animation
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
CozmoDisplay disp;

int ballX = 16;
int ballDir = 3;
uint32_t lastFrameMs = 0;

void drawLiveHUD() {
    disp.clear();

    // Outer rounded frame around the entire 128x32 OLED
    disp.drawRoundRect(0, 0, 128, 32, 4, false, 1);

    // Top row: Live voltage readout
    float volts = cozmo.batteryVoltage();
    char line[24];
    snprintf(line, sizeof(line), "BATT %.2fV", volts);
    disp.drawText(line, 6, 4, 1, 1);

    // Battery percentage bar (3.50V = 0%, 4.20V = 100%)
    float pct = constrain((volts - 3.50f) / 0.70f, 0.0f, 1.0f);
    disp.drawRect(82, 4, 38, 9, false, 1);          // Battery outline
    disp.drawRect(120, 6, 3, 5, true, 1);           // Battery tip
    int fillW = (int)(pct * 34.0f);
    if (fillW > 0) {
        disp.drawRect(84, 6, fillW, 5, true, 1);    // Charge fill
    }

    // Bottom row: Animated bouncing scanner ball
    disp.drawLine(6, 22, 121, 22, 1);
    disp.drawCircle(ballX, 22, 4, true, 1);

    // Advance ball position
    ballX += ballDir;
    if (ballX >= 116 || ballX <= 12) {
        ballDir = -ballDir;
    }

    // Compress (RLE) and push framebuffer to Cozmo!
    cozmo.displayImage(disp);
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }
    cozmo.setHeadAngle(0.45f);
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    // Refresh custom OLED animation every 120 ms (~8 FPS)
    if (millis() - lastFrameMs >= 120) {
        lastFrameMs = millis();
        drawLiveHUD();
    }
}
```

### Engineering Challenge (Grade 11)
Design **Living Blinking Eyes** using `CozmoDisplay`: draw two large rounded rectangles (`drawRoundRect`) that smoothly look left, look right, and randomly blink every 3–5 seconds!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Display API Cheat Sheet
| Function | What It Does |
| :--- | :--- |
| `cozmo.showFace(FACE_HAPPY)` | Shows any of the 13 built-in faces |
| `cozmo.showText(txt, x, y, scale)` | Draws text (`x=-1, y=-1` auto-centers; `scale` 1 or 2) |
| `cozmo.clearScreen()` | Turns all pixels off |
| `disp.clear()` / `disp.drawLine/Rect/RoundRect/Circle(...)` | Draws custom graphics into `128×32` buffer |
| `cozmo.displayImage(disp)` | Sends `CozmoDisplay` buffer to Cozmo |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** What are the width and height of Cozmo's OLED screen in pixels? What do `x = -1, y = -1` mean in `showText()`?
- **🟣 Grade 11:** Why does `CozmoDisplay` use Run-Length Encoding (RLE) before transmitting frames over Wi-Fi?

---

⬅ **[Previous: Lesson 06 — Path Tracking](Lesson_06_Path_Tracking_and_Odometry.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 08 — Speaker & Audio](Lesson_08_Speaker_Voice_and_Audio.md)**
