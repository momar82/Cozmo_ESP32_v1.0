# Lesson 02: Introduction to the ESP32 Board — Main Parts & Functions

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | [Lesson 01: Arduino IDE Setup](Lesson_01_Arduino_IDE_Setup.md) |
| **Materials** | ESP32 Dev Module (`ESP-WROOM-32`), USB data cable, breadboard, 1 push button, jumper wires *(optional: 2-axis joystick for Grade 11)* |

![ESP32 Interactive Parts Tour GIF](../media/gifs/L02_esp32_parts_pins.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Identify the main hardware components** on an ESP32 Dev Module (Wi-Fi/BLE antenna, ESP-WROOM-32 chip, USB-Serial bridge, voltage regulator, EN/BOOT buttons, and GPIO pins).
2. 🟢 **Explain the 3.3 V safety rule** and program digital input/output pins (built-in LED + push button) with Serial Monitor feedback.
3. 🟣 *(Grade 11 Advanced)* **Compare ADC1 vs. ADC2 pins** (why Wi-Fi blocks ADC2) and read smooth, deadzone-filtered analog values from `GPIO34` and `GPIO35`.

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### What Is an ESP32?
The **ESP32** is a tiny, affordable, dual-core microcontroller made by Espressif Systems. Think of it as the **electronic brain** of your robot controller:
- It runs at **240 MHz** (15× faster than a classic Arduino Uno!).
- It has **built-in Wi-Fi and Bluetooth** right on the chip — no extra shield needed.
- It has **30+ GPIO pins** (General-Purpose Input/Output) to connect buttons, joysticks, LEDs, and sensors.

![ESP32 Anatomy and Pinout Blueprint](../media/images/esp32_anatomy.png)

### Main Parts Every Student Should Know

| Part on the Board | What It Does |
| :--- | :--- |
| **PCB Zig-Zag Antenna** | Sends and receives 2.4 GHz Wi-Fi (to Cozmo) and Bluetooth signals. Never cover it with metal! |
| **ESP-WROOM-32 Metal Shield** | Protects the dual-core 240 MHz CPU, 520 KB RAM, and 4 MB Flash storage. |
| **Micro-USB Port** | Brings 5 V power from your laptop and carries your uploaded program. |
| **CP2102 / CH340 Chip** | Translates USB signals from your laptop into Serial (TX/RX) signals the ESP32 understands. |
| **3.3 V Voltage Regulator** | Safely steps 5 V USB power down to **3.3 V** for the ESP32 chip. |
| **EN (Reset) Button** | Restarts your program from the beginning (`setup()`). |
| **BOOT Button** | Puts the chip into firmware upload mode if Arduino IDE ever gets stuck. |
| **Built-in Blue LED (`GPIO2`)** | Programmable LED on the board — great for testing and status indicators! |

> ⚠️ **GOLDEN HARDWARE SAFETY RULE:** Every ESP32 GPIO pin operates at **3.3 V maximum**. Always power external joysticks and sensors from the **`3V3`** pin — **NEVER connect 5 V (`VIN`) to any GPIO pin**, or it can permanently damage the chip!

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — On-Board LED & Button Control (30 Minutes)

### Wiring (2 Wires Only — Unplug USB Before Wiring!)
| Component | ESP32 Pin |
| :--- | :--- |
| Push Button Leg 1 | **GPIO25** |
| Push Button Leg 2 | **GND** |

*(No external resistor needed! We use the ESP32's built-in `INPUT_PULLUP` resistor, which means the pin reads `HIGH` normally and `LOW` when pressed.)*

### Copy-Ready Code Box (Grade 10 Basic)
Upload this sketch and open **Serial Monitor (`115200` baud)**. Watch the blue LED on the ESP32 light up every time you press the button!

```cpp
// Lesson 02 (Grade 10 Basic) - ESP32 Built-in LED & Push Button
const int LED_PIN    = 2;   // Built-in blue LED on most ESP32 boards
const int BUTTON_PIN = 25;  // Push button connected between GPIO25 and GND

int pressCount = 0;
bool wasPressed = false;

void setup() {
    Serial.begin(115200);
    delay(300);

    pinMode(LED_PIN, OUTPUT);
    pinMode(BUTTON_PIN, INPUT_PULLUP);  // Internal pull-up: LOW = pressed

    Serial.println("\n=== Lesson 02: ESP32 Parts & GPIO Lab ===");
    Serial.println("Press the button on GPIO25 to toggle the blue LED!");
}

void loop() {
    bool isPressed = (digitalRead(BUTTON_PIN) == LOW);

    if (isPressed) {
        digitalWrite(LED_PIN, HIGH);   // Turn blue LED ON
    } else {
        digitalWrite(LED_PIN, LOW);    // Turn blue LED OFF
    }

    // Detect the exact moment the button is pressed (edge detection)
    if (isPressed && !wasPressed) {
        pressCount++;
        Serial.printf("Button pressed! Total count: %d\n", pressCount);
        delay(50);  // Simple debounce
    }
    wasPressed = isPressed;
}
```

### How the Code Works
- `pinMode(LED_PIN, OUTPUT);` tells the ESP32 that `GPIO2` will send electricity out to the LED.
- `pinMode(BUTTON_PIN, INPUT_PULLUP);` activates an internal resistor so `GPIO25` is cleanly `HIGH` until the button connects it to `GND` (`LOW`).
- `isPressed && !wasPressed` counts **one press per click** instead of printing hundreds of lines while you hold the button down.

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — ADC1 Analog Joystick & Wi-Fi Pin Rule (30 Minutes)

### Why ADC1 (`GPIO34`, `GPIO35`) Must Be Used With Cozmo
The ESP32 has two Analog-to-Digital Converters: **ADC1** and **ADC2**.
- **ADC2** is shared internally with the **Wi-Fi radio** — so ADC2 pins stop working as analog inputs the moment Wi-Fi turns on!
- **ADC1** (`GPIO32`, `GPIO33`, `GPIO34`, `GPIO35`, `GPIO36`, `GPIO39`) keeps working at full 12-bit resolution (`0` to `4095`) **even while Wi-Fi is streaming to Cozmo**!

### Wiring a 2-Axis Analog Joystick (Unplug USB First!)
| Joystick Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | **3V3** | MUST be 3.3 V, never 5 V! |
| **GND** | **GND** | Common ground |
| **VRX** (Left / Right) | **GPIO34** | Input-only ADC1 pin |
| **VRY** (Forward / Back) | **GPIO35** | Input-only ADC1 pin |

### Copy-Ready Code Box (Grade 11 Advanced)
This sketch reads both joystick axes, converts raw `0..4095` values into normalized `-1.0 .. +1.0` commands ready for `cozmo.driveArcade(throttle, steering)`, and applies a center deadzone so the robot never drifts when you let go:

```cpp
// Lesson 02 (Grade 11 Advanced) - ADC1 Joystick Normalization + Deadzone + System Info
#include <Arduino.h>

const int JOY_X_PIN = 34;  // ADC1 channel (Wi-Fi safe)
const int JOY_Y_PIN = 35;  // ADC1 channel (Wi-Fi safe)
const float DEADZONE = 0.12f;

// Convert 12-bit ADC (0..4095) into clean -1.0 .. +1.0 control signal
float readNormalizedAxis(int pin) {
    // Average 8 samples to reduce electrical noise
    long sum = 0;
    for (int i = 0; i < 8; i++) {
        sum += analogRead(pin);
    }
    float raw = sum / 8.0f;
    float norm = (raw - 2048.0f) / 2048.0f;  // Center around 0.0

    if (fabs(norm) < DEADZONE) return 0.0f;  // Ignore tiny center drift
    return constrain(norm, -1.0f, 1.0f);
}

void setup() {
    Serial.begin(115200);
    delay(300);
    analogReadResolution(12);  // 0..4095

    Serial.println("\n=== Lesson 02 (Advanced): ESP32 System & ADC1 Lab ===");
    Serial.printf("Chip Model : %s (Rev %d)\n", ESP.getChipModel(), ESP.getChipRevision());
    Serial.printf("CPU Speed  : %u MHz | Cores: %u\n", ESP.getCpuFreqMHz(), ESP.getChipCores());
    Serial.printf("Free Heap  : %u bytes | Flash: %u MB\n\n",
                  ESP.getFreeHeap(), ESP.getFlashChipSize() / (1024 * 1024));
}

void loop() {
    float steering = -readNormalizedAxis(JOY_X_PIN);  // +1 left, -1 right
    float throttle = -readNormalizedAxis(JOY_Y_PIN);  // +1 forward, -1 reverse

    Serial.printf("Throttle: %+.2f  |  Steering: %+.2f  |  Raw X=%4d Y=%4d\n",
                  throttle, steering, analogRead(JOY_X_PIN), analogRead(JOY_Y_PIN));
    delay(150);
}
```

### Engineering Challenge (Grade 11)
1. Measure your joystick's real resting center value (it is rarely exactly `2048` — often `1850`–`1980`).
2. Add an **auto-calibration routine** in `setup()` that samples `JOY_X_PIN` and `JOY_Y_PIN` 50 times at startup and stores `centerX` and `centerY` dynamically!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### ESP32 Pin Quick Reference
| Need | Recommended ESP32 Pins |
| :--- | :--- |
| **Analog Inputs (Wi-Fi Safe)** | `GPIO34`, `GPIO35`, `GPIO36`, `GPIO39`, `GPIO32`, `GPIO33` (ADC1) |
| **Push Buttons (`INPUT_PULLUP`)** | `GPIO25`, `GPIO26`, `GPIO27`, `GPIO14` |
| **On-Board Blue LED** | `GPIO2` |
| **I2C Bus (External Displays/Sensors)** | `GPIO21` (SDA), `GPIO22` (SCL) |
| **Power for External Sensors** | `3V3` and `GND` ONLY |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10 Questions:**
  1. What voltage do ESP32 GPIO pins use, and why must you avoid connecting 5 V to them?
  2. What does the **EN** button do on the ESP32?
  3. Why did our button read `LOW` when pressed?
- **🟣 Grade 11 Questions:**
  1. Why will a joystick wired to an **ADC2** pin break as soon as your ESP32 connects to Cozmo's Wi-Fi?
  2. Why is a **deadzone** important when turning joystick readings into robot motor commands?

---

⬅ **[Previous: Lesson 01 — Arduino IDE Setup](Lesson_01_Arduino_IDE_Setup.md)** &nbsp;|&nbsp; 📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 03 — Meet Cozmo](Lesson_03_Intro_to_Cozmo.md)**
