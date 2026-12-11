# Lesson 10: Light Cubes via Bluetooth LE — LEDs, Taps & Tilt Sensors

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 09: Backpack & IR LEDs](Lesson_09_Backpack_and_IR_LEDs.md) |
| **Materials** | ESP32 Dev Module, USB cable, Anki Cozmo, 1 to 3 Light Cubes (with fresh N / LR1 1.5V batteries!) |

![3 Light Cubes BLE LEDs and Tap Sensors Animation](../media/gifs/L10_cubes_ble_modes.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Discover and connect all 3 Light Cubes over Bluetooth LE (BLE)** using `setAccessoryDiscovery(true)` and `connectAllCubes()`.
2. 🟢 **Control each cube independently** with Solid (`setCubeColor`), Pulse (`setCubePulse`), Blink (`setCubeBlink`), and Spin (`setCubeSpin`) LED animations.
3. 🟣 *(Grade 11 Advanced)* **Read cube accelerometer telemetry (`tapCount`, `moving`, `upAxis`, `accelX/Y/Z`)** and build an interactive **"Tap-to-Command" or Reaction Speed Game**!

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How Cozmo Talks to His 3 Light Cubes
Cozmo's ESP32 talks to Cozmo over **Wi-Fi**, and Cozmo talks to his Light Cubes over **Bluetooth Low Energy (BLE)**!
- Each cube has a **unique hardware ID (`factoryId`)**, so `CozmoESP32` controls every cube independently (even if two cubes have the same picture on top!).
- Each cube contains **4 corner RGB LEDs** AND a **3-axis accelerometer** that detects:
  - **Taps** (`tapCount`)
  - **Movement / Shaking** (`moving`)
  - **Which face is pointing UP** (`upAxis`: `0..5`)
  - **Battery health** (`batteryLevel`: `1 = low`, `2 = normal`)

![Backpack LEDs and 3 Light Cubes BLE Diagram](../../docs/images/cozmo/func_leds_cubes.png)

![Real 3 Light Cubes Independent LEDs](../../docs/images/cozmo/real_three_cubes_leds.jpg)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Connect All 3 Cubes & Light Show (30 Minutes)

Place your Light Cubes within 1 meter of Cozmo, upload this sketch, and watch all 3 cubes light up with different colors and animations!

```cpp
// Lesson 10 (Grade 10 Basic) - Discover & Control All 3 Light Cubes Independently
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

    // Step 1: Turn on BLE scanning for 3 seconds so Cozmo hears all nearby cubes
    Serial.println("Scanning for Light Cubes over BLE (3 seconds)...");
    cozmo.showText("SCAN\nCUBES", -1, -1, 2);
    cozmo.setAccessoryDiscovery(true);
    waitSafe(3000);

    // Step 2: Connect every discovered cube
    int found = cozmo.availableCubeCount();
    Serial.printf("Discovered %d cube(s). Connecting all...\n", found);
    cozmo.connectAllCubes();
    waitSafe(2000);

    // Step 3: Print info for each connected cube
    for (int slot = 1; slot <= CozmoClient::MAX_CUBES; slot++) {
        const auto& c = cozmo.cubeInfo(slot);
        if (c.available) {
            Serial.printf("  Slot %d | factoryId=0x%08lX | type=%u | connected=%s | batt=%u\n",
                          slot, (unsigned long)c.factoryId, c.objectType,
                          c.connected ? "YES" : "NO", c.batteryLevel);
        }
    }

    // Step 4: Set a different LED effect on each cube!
    cozmo.showText("CUBES\nONLINE!", -1, -1, 2);
    cozmo.setCubeColor(1, 255, 0, 0);          // Cube 1: Solid Red
    cozmo.setCubePulse(2, 0, 255, 0);          // Cube 2: Pulse Green
    cozmo.setCubeSpin(3, 0, 180, 255, 32);     // Cube 3: Spin Cyan
    cozmo.playChirp(600.0f, 1600.0f, 180);
}

void loop() {
    cozmo.update();
}
```

### Guided Experiment (Grade 10)
Tap each cube on the desk! Then modify Step 4 so Cube 1 uses `setCubeBlink(1, 255, 200, 0)` (blinking yellow) and Cube 2 uses `setCubeSpin(2, 180, 0, 255, 20)` (fast purple spin)!

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Interactive "Tap-the-Cube" Reaction Game (30 Minutes)

Turn Cozmo and his cubes into a **real-time STEM reaction game**! Cozmo picks a random connected cube, lights it bright **Green**, starts a millisecond stopwatch, and measures your exact **human reaction time (ms)** the moment you tap that cube!

```cpp
// Lesson 10 (Grade 11 Advanced) - Light Cube Tap Reaction Time Game
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

int activeSlot = -1;
uint32_t roundStartMs = 0;
uint32_t savedTaps[CozmoClient::MAX_CUBES + 1] = {0};
int score = 0;

void waitSafe(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { cozmo.update(); delay(10); }
}

void startNewRound() {
    // Turn all cubes dim blue first
    int connectedSlots[CozmoClient::MAX_CUBES];
    int count = 0;
    for (int s = 1; s <= CozmoClient::MAX_CUBES; s++) {
        const auto& c = cozmo.cubeInfo(s);
        if (c.connected) {
            connectedSlots[count++] = s;
            savedTaps[s] = c.tapCount;
            cozmo.setCubeColor(s, 0, 30, 120);
        }
    }
    if (count == 0) return;

    // Pick a random connected cube as the target!
    activeSlot = connectedSlots[random(count)];
    cozmo.setCubeSpin(activeSlot, 0, 255, 80, 20);  // Target spins bright green!
    roundStartMs = millis();

    char msg[24];
    snprintf(msg, sizeof(msg), "TAP C%d!\nPTS:%d", activeSlot, score);
    cozmo.showText(msg, -1, -1, 2);
    Serial.printf("[GAME] Round started! Tap Cube #%d as fast as you can!\n", activeSlot);
}

void setup() {
    Serial.begin(115200);
    delay(400);
    randomSeed(analogRead(34));

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.setVolume(65535);
    cozmo.setAccessoryDiscovery(true);
    waitSafe(3000);
    cozmo.connectAllCubes();
    waitSafe(2000);

    if (cozmo.connectedCubeCount() == 0) {
        Serial.println("No cubes connected! Check cube batteries.");
        cozmo.showText("NO\nCUBES", -1, -1, 2);
        return;
    }

    startNewRound();
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected() || activeSlot < 1) return;

    // Check every connected cube for a new tap
    for (int s = 1; s <= CozmoClient::MAX_CUBES; s++) {
        const auto& c = cozmo.cubeInfo(s);
        if (!c.connected) continue;

        if (c.tapCount != savedTaps[s]) {
            savedTaps[s] = c.tapCount;

            if (s == activeSlot) {
                uint32_t rtMs = millis() - roundStartMs;
                score++;
                Serial.printf("  >>> HIT! Cube #%d tapped in %lu ms! Score = %d\n",
                              s, (unsigned long)rtMs, score);
                cozmo.showFace(FACE_HEARTS);
                cozmo.setBackpackColor(0, 255, 100);
                cozmo.playChirp(700.0f, 1800.0f, 160);
                waitSafe(900);
                startNewRound();
                return;
            } else {
                Serial.printf("  xxx WRONG CUBE (#%d)! Target was #%d.\n", s, activeSlot);
                cozmo.showFace(FACE_ANGRY);
                cozmo.setCubeBlink(s, 255, 0, 0);
                cozmo.playChirp(600.0f, 200.0f, 200);
            }
        }
    }
}
```

### Engineering Challenge (Grade 11)
Enable live cube accelerometer streaming (`cozmo.streamCubeAccel(1, true)`) and use Cube 1 as a **wireless tilt steering wheel**: tilt Cube 1 forward/back/left/right (`accelX`, `accelY`) to drive Cozmo around the desk!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Light Cube API Cheat Sheet
| Function | Description |
| :--- | :--- |
| `cozmo.setAccessoryDiscovery(true)` | Starts BLE scanning for nearby cubes |
| `cozmo.connectAllCubes()` | Connects all discovered cubes |
| `cozmo.setCubeColor(slot, r, g, b)` | Solid color on all 4 corner LEDs |
| `cozmo.setCubePulse / Blink / Spin(...)` | Built-in cube LED animations |
| `cozmo.cubeInfo(slot)` | Returns `connected`, `factoryId`, `tapCount`, `moving`, `upAxis`, `accelX/Y/Z`, `batteryLevel` |
| `cozmo.streamCubeAccel(slot, true)` | Enables live 3-axis accelerometer stream |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10:** Why do we wait ~3 seconds after calling `setAccessoryDiscovery(true)` before calling `connectAllCubes()`?
- **🟣 Grade 11:** How does `CozmoESP32` tell two Paperclip cubes apart if both have the same `objectType`?

---

⬅ **[Previous: Lesson 09 — Backpack & IR LEDs](Lesson_09_Backpack_and_IR_LEDs.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 11 — Sensors & Cliff Safety](Lesson_11_Sensors_and_Cliff_Safety.md)**
