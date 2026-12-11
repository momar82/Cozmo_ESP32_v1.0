# Lesson 09: Backpack RGB LEDs & Front IR Headlight

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 04: "Hello World!"](Lesson_04_Hello_World.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo robot |

![Backpack RGB LEDs and IR Headlight Animation](../media/gifs/L09_backpack_rgb_modes.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Mix custom RGB colors (`0`–`255`)** and control Cozmo's **3 center RGB backpack LEDs**, **2 red side LEDs**, and **front IR headlight**.
2. 🟢 **Trigger built-in lighting patterns**: Solid, 3-Zone RGB, Pulse/Breathe, Blink, Wave, and Police lights.
3. 🟣 *(Grade 11 Advanced)* **Use low-level `cozmoproto::LightState` animation frames** and HSV-to-RGB color wheel math to create smooth, real-time rainbow & telemetry-driven lighting!

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How RGB Light Mixing Works
Every center LED on Cozmo's back contains **3 tiny lights inside**: **R**ed, **G**reen, and **B**lue (`0` = off, `255` = full brightness):
- `(255, 0, 0)` = Red &nbsp;|&nbsp; `(0, 255, 0)` = Green &nbsp;|&nbsp; `(0, 0, 255)` = Blue
- `(255, 255, 0)` = **Yellow** (Red + Green)
- `(0, 255, 255)` = **Cyan** (Green + Blue)
- `(255, 0, 255)` = **Magenta** (Red + Blue)
- `(255, 255, 255)` = **White** (All 3 ON)

Cozmo also has:
- **2 outer side LEDs** (red-only, great for turn signals or brake lights!)
- **1 Front IR Headlight** (`cozmo.setHeadLight(true)`) that lights up dark rooms for his camera!

![Real Backpack LED Modes on Anki Cozmo](../../docs/images/cozmo/real_backpack_leds.jpg)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Backpack Light Show & IR Headlight (30 Minutes)

Upload this sketch to test every single backpack light mode and the front IR headlight!

```cpp
// Lesson 09 (Grade 10 Basic) - Backpack RGB Modes & Front IR Headlight
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

void waitSafe(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { cozmo.update(); delay(10); }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // 1. Solid Emerald Green
    Serial.println("1. Solid Green");
    cozmo.showText("SOLID", -1, -1, 2);
    cozmo.setBackpackColor(0, 255, 100, false);
    waitSafe(2000);

    // 2. Independent 3-Zone RGB (Front=Red, Middle=Green, Rear=Blue)
    Serial.println("2. 3-Zone RGB");
    cozmo.showText("3-ZONE\nRGB", -1, -1, 2);
    cozmo.setBackpackRGB(255, 0, 0,    0, 255, 0,    0, 0, 255);
    waitSafe(2500);

    // 3. Smooth Breathing Pulse (Purple)
    Serial.println("3. Pulse Purple");
    cozmo.showText("PULSE", -1, -1, 2);
    cozmo.setBackpackPulse(180, 0, 255);
    waitSafe(3000);

    // 4. Cyan Wave
    Serial.println("4. Cyan Wave");
    cozmo.showText("WAVE", -1, -1, 2);
    cozmo.setBackpackWave(0, 200, 255);
    waitSafe(3000);

    // 5. Police Emergency Flasher + Siren!
    Serial.println("5. Police Mode!");
    cozmo.showText("POLICE", -1, -1, 2);
    cozmo.setBackpackPolice();
    cozmo.playChirp(600.0f, 1500.0f, 250);
    waitSafe(3000);

    // 6. Front IR Headlight ON (dim red glow visible to human eye, bright to camera!)
    Serial.println("6. Front IR Headlight ON");
    cozmo.showText("IR LED\nON", -1, -1, 2);
    cozmo.setHeadLight(true);
    waitSafe(2500);
    cozmo.setHeadLight(false);

    cozmo.setBackpackColor(0, 180, 255);
    Serial.println("LED demo complete!");
}

void loop() {
    cozmo.update();
}
```

### Guided Experiment (Grade 10)
Use `setBackpackRGB(...)` to create your **school or national flag colors** across the 3 backpack zones (Front, Middle, Rear)!

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Smooth HSV Rainbow & Battery Fuel Gauge (30 Minutes)

Instead of picking fixed colors, we can convert a continuous **Hue angle (`0°`–`360°`)** into smooth `(R, G, B)` values to create a flowing 3-zone rainbow — AND press Cozmo's backpack button to switch to a **3-LED Live Battery Fuel Gauge** (1, 2, or 3 lit LEDs based on `cozmo.batteryVoltage()`)!

```cpp
// Lesson 09 (Grade 11 Advanced) - Smooth 3-Zone HSV Rainbow + Battery Fuel Gauge Toggle
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
float hue = 0.0f;
bool batteryGaugeMode = false;
uint32_t lastBtnCount = 0;
uint32_t lastTickMs = 0;

// Convert Hue (0..360 deg) at full saturation/brightness to RGB (0..255)
void hueToRGB(float h, uint8_t& r, uint8_t& g, uint8_t& b) {
    while (h >= 360.0f) h -= 360.0f;
    float x = (1.0f - fabsf(fmodf(h / 60.0f, 2.0f) - 1.0f)) * 255.0f;
    if      (h < 60)  { r = 255; g = x;   b = 0;   }
    else if (h < 120) { r = x;   g = 255; b = 0;   }
    else if (h < 180) { r = 0;   g = 255; b = x;   }
    else if (h < 240) { r = 0;   g = x;   b = 255; }
    else if (h < 300) { r = x;   g = 0;   b = 255; }
    else              { r = 255; g = 0;   b = x;   }
}

void showBatteryFuelGauge() {
    float v = cozmo.batteryVoltage();
    if (v >= 4.00f) {
        cozmo.setBackpackRGB(0, 255, 60,  0, 255, 60,  0, 255, 60);    // 3 green = Full
    } else if (v >= 3.78f) {
        cozmo.setBackpackRGB(0, 0, 0,     255, 200, 0, 255, 200, 0);   // 2 yellow = Medium
    } else {
        cozmo.setBackpackRGB(0, 0, 0,     0, 0, 0,     255, 20, 20);   // 1 red = Low!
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
    cozmo.showText("RAINBOW\nMODE", -1, -1, 2);
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    // Press Cozmo's backpack button to toggle Rainbow <-> Battery Gauge
    if (cozmo.backpackButtonPressCount() != lastBtnCount) {
        lastBtnCount = cozmo.backpackButtonPressCount();
        batteryGaugeMode = !batteryGaugeMode;
        cozmo.showText(batteryGaugeMode ? "BATTERY\nGAUGE" : "RAINBOW\nMODE", -1, -1, 2);
    }

    if (millis() - lastTickMs >= 80) {
        lastTickMs = millis();
        if (batteryGaugeMode) {
            showBatteryFuelGauge();
        } else {
            uint8_t r1, g1, b1, r2, g2, b2, r3, g3, b3;
            hueToRGB(hue,          r1, g1, b1);
            hueToRGB(hue + 50.0f,  r2, g2, b2);
            hueToRGB(hue + 100.0f, r3, g3, b3);
            cozmo.setBackpackRGB(r1, g1, b1, r2, g2, b2, r3, g3, b3);
            hue += 8.0f;
            if (hue >= 360.0f) hue -= 360.0f;
        }
    }
}
```

### Engineering Challenge (Grade 11)
Use `cozmo.setSideBackpackLights(left, right)` with `cozmoproto::LightState` so Cozmo blinks his **left red side LED** when turning left and his **right red side LED** when turning right — just like real car turn signals!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Backpack & IR LED Cheat Sheet
| Function | Description |
| :--- | :--- |
| `cozmo.setBackpackColor(r, g, b, sides)` | Solid color on all 3 center LEDs |
| `cozmo.setBackpackRGB(fr,fg,fb, mr,mg,mb, rr,rg,rb)` | Independent color for Front, Middle, Rear |
| `cozmo.setBackpackPulse(r, g, b)` | Smooth breathing fade |
| `cozmo.setBackpackBlink(r, g, b)` | Crisp flashing blink |
| `cozmo.setBackpackWave(r, g, b)` | Cascading wave across the 3 LEDs |
| `cozmo.setBackpackPolice()` | Alternating Red/Blue police flasher |
| `cozmo.setBackpackLightsOff()` | Turns all backpack LEDs off |
| `cozmo.setHeadLight(true/false)` | Turns front IR headlight ON/OFF |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** What `(R, G, B)` numbers create pure **Yellow**? Pure **Cyan**?
- **🟣 Grade 11:** Why is Hue-Saturation-Value (HSV) easier than RGB for coding a smooth rainbow transition?

---

⬅ **[Previous: Lesson 08 — Speaker & Audio](Lesson_08_Speaker_Voice_and_Audio.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 10 — Light Cubes (BLE)](Lesson_10_Light_Cubes_BLE.md)**
