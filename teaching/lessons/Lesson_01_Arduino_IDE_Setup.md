# Lesson 01: Setting Up Arduino IDE & Connecting ESP32 to Cozmo

| Field | Details |
| :--- | :--- |
| **Duration** | 90 Minutes |
| **Levels** | 🟢 **Grade 10 (Basic)** &nbsp;|&nbsp; 🟣 **Grade 11 (Advanced)** |
| **Prerequisites** | None — start here! |
| **Materials** | Laptop (Windows / macOS / Linux), ESP32 Dev Module (`ESP-WROOM-32`), **Data** Micro-USB cable, Anki Cozmo robot + charger |

![Arduino IDE Setup Workflow Animation](../media/gifs/L01_ide_setup_flow.gif)

---

## Learning Objectives

By the end of this 90-minute lesson, students will be able to:
1. 🟢 **Install and configure** Arduino IDE 2.x with the **ESP32 board package** and the **`CozmoESP32-v1.0.zip`** library.
2. 🟢 **Find Cozmo's Wi-Fi name and password** and verify that the ESP32 uploads code cleanly over USB.
3. 🟣 *(Grade 11 Advanced)* **Diagnose USB-serial drivers, flash partition schemes (`Minimal SPIFFS`), and Wi-Fi connection states** using the Serial Monitor at `115200` baud.

---

## Part 1: Warm-Up & Simple Concept (15 Minutes)

### How Does an ESP32 Talk to Cozmo Without a Phone?
Normally, Cozmo is controlled by a smartphone app. In this STEM course, we replace the smartphone with a tiny **$5 programmable computer called an ESP32**!

- **Cozmo creates its own private Wi-Fi network** (for example, `Cozmo_1054D8`).
- **Your laptop** writes C++ code in **Arduino IDE** and uploads it to the **ESP32** through a USB cable.
- Once uploaded, the **ESP32 connects directly to Cozmo's Wi-Fi** and sends commands straight to the robot!

![Cozmo_ESP32 Architecture](../../docs/images/cozmo/hero_architecture.png)

---

## Part 2: 🟢 Grade 10 (Basic) Guided Lab — Full IDE Setup (30 Minutes)

Follow these 5 steps carefully in order.

### Step 1: Install Arduino IDE 2.x & Add ESP32 Board URL
1. Download and install **Arduino IDE 2.x** from [arduino.cc/en/software](https://www.arduino.cc/en/software).
2. Open Arduino IDE → click **File → Preferences** *(macOS: **Arduino IDE → Settings**)* .
3. Paste this URL into **Additional Boards Manager URLs** and click **OK**:
   ```text
   https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
   ```

![Step 1 Preferences ESP32 URL](../../docs/images/ide/step1_preferences_esp32_url.png)

### Step 2: Install the ESP32 Board Package
1. Open **Tools → Board → Boards Manager...** (left sidebar icon).
2. Search for **`esp32`**.
3. Click **Install** on **`esp32 by Espressif Systems`** and wait until installation finishes.

![Step 2 Boards Manager ESP32](../../docs/images/ide/step2_boards_manager_esp32.png)

### Step 3: Install the `CozmoESP32` Library
1. Download or locate **`releases/CozmoESP32-v1.0.zip`** from this repository.
2. In Arduino IDE, click **Sketch → Include Library → Add .ZIP Library...**
3. Select `CozmoESP32-v1.0.zip` and wait for **`Library installed`**.

![Step 3 Install Library ZIP](../../docs/images/ide/step3_install_library_zip.png)

### Step 4: Configure Board Settings & Plug In ESP32
Plug your ESP32 into your laptop using a **DATA** Micro-USB cable, then set these 4 options under **Tools**:
- **Board:** `ESP32 Dev Module`
- **Partition Scheme:** `Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)`
- **Upload Speed:** `115200`
- **Port:** Select your ESP32 port (Windows: `COM3`/`COM4`, macOS: `/dev/cu.usbserial-...` or `/dev/cu.SLAB_USBtoUART`, Linux: `/dev/ttyUSB0`)

![Step 4 Board Partition Speed](../../docs/images/ide/step4_select_board_partition_speed.png)

### Step 5: Get Your Cozmo's Wi-Fi Name & Password
1. Place Cozmo on his charger so he wakes up.
2. **Raise and lower his lift arm** slowly 1–2 times.
3. Cozmo's face screen will display his **Wi-Fi SSID** (e.g., `Cozmo_1054D8`) and **Password** (e.g., `70-0804776-360086`). Write both down in your notebook!

### Step 6: Upload Your Connection Verification Sketch
Copy this complete sketch into Arduino IDE, replace `COZMO_SSID` and `COZMO_PASS` with your robot's values, click **Upload (→)**, and open **Tools → Serial Monitor** at **`115200` baud**:

```cpp
// Lesson 01 (Grade 10 Basic) - Verify Arduino IDE + ESP32 + Cozmo Connection
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";    // <-- Put YOUR Cozmo Wi-Fi name here
const char* COZMO_PASS = "YOUR_PASSWORD";   // <-- Put YOUR Cozmo Wi-Fi password here

CozmoClient cozmo;

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== Lesson 01: Cozmo Connection Check ===");

    Serial.printf("Step 1: Joining Wi-Fi %s ...\n", COZMO_SSID);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS)) {
        Serial.println("FAILED: Could not join Wi-Fi. Check SSID & Password!");
        return;
    }

    Serial.println("Step 2: Starting UDP handshake with Cozmo...");
    if (!cozmo.connect(5000)) {
        Serial.println("FAILED: Cozmo did not reply. Wake Cozmo on charger!");
        return;
    }

    Serial.println("SUCCESS! ESP32 is connected to Cozmo!");
    cozmo.setBackpackColor(0, 255, 120);   // Turn backpack LEDs bright green
    cozmo.showText("READY!", -1, -1, 2);   // Show READY! on Cozmo's face
}

void loop() {
    cozmo.update();  // Keep connection alive with heartbeat pings
}
```

![Serial Monitor Connected](../../docs/images/ide/step7_serial_monitor_connected.png)

---

## Part 3: 🟣 Grade 11 (Advanced) Engineering Lab — Diagnostics & Auto-Reconnect (30 Minutes)

### Why Does `Partition Scheme: Minimal SPIFFS` Matter?
A standard ESP32 has **4 MB of Flash memory**. The default partition gives only ~1.3 MB for your program (`app0`). When we include Wi-Fi, Web Server, Camera Vision, and Audio tables in later lessons, our sketch grows past 1.3 MB. Selecting **`Minimal SPIFFS (1.9MB APP with OTA)`** expands the program slot to **1.9 MB** AND keeps room for wireless Over-The-Air (OTA) updates!

### Advanced Lab: Non-Blocking Connection Monitor with Auto-Reconnect
In real engineering systems, robots lose Wi-Fi range and must recover automatically without pressing the Reset button. Copy and test this Grade 11 sketch:

```cpp
// Lesson 01 (Grade 11 Advanced) - Connection State Monitor + Auto-Reconnect
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";    // <-- Your Cozmo SSID
const char* COZMO_PASS = "YOUR_PASSWORD";   // <-- Your Cozmo Password

CozmoClient cozmo;
uint32_t lastReportMs = 0;
uint32_t lastRetryMs  = 0;

const char* stateToText(CozmoClient::State s) {
    switch (s) {
        case CozmoClient::IDLE:       return "IDLE (No Wi-Fi)";
        case CozmoClient::WIFI_READY: return "WIFI_READY (Waiting for UDP)";
        case CozmoClient::CONNECTING: return "CONNECTING (Handshake...)";
        case CozmoClient::CONNECTED:  return "CONNECTED (Online)";
        default:                      return "UNKNOWN";
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== Lesson 01 (Advanced): Auto-Reconnect Monitor ===");

    if (cozmo.begin(COZMO_SSID, COZMO_PASS)) {
        cozmo.startConnect();  // Non-blocking handshake!
    }
}

void loop() {
    cozmo.update();

    // If disconnected, try reconnecting every 4 seconds automatically
    if (!cozmo.isConnected() && millis() - lastRetryMs >= 4000) {
        lastRetryMs = millis();
        Serial.println("[AUTO-RETRY] Re-attempting Cozmo connection...");
        if (WiFi.status() != WL_CONNECTED) {
            cozmo.begin(COZMO_SSID, COZMO_PASS, 8000);
        }
        cozmo.startConnect();
    }

    // Print live network & packet diagnostics every 1 second
    if (millis() - lastReportMs >= 1000) {
        lastReportMs = millis();
        Serial.printf("State: %-28s | Wi-Fi RSSI: %d dBm | RX Frames: %lu | Retransmits: %lu\n",
                      stateToText(cozmo.state()),
                      WiFi.RSSI(),
                      (unsigned long)cozmo.rxFrames(),
                      (unsigned long)cozmo.retransmits());
    }
}
```

### Engineering Challenge (Grade 11)
1. Walk Cozmo 3–5 meters away from the ESP32 and watch **`Wi-Fi RSSI`** (signal strength in dBm) drop in the Serial Monitor.
2. Add code so that if `WiFi.RSSI() < -70`, Cozmo's backpack turns **yellow** (`setBackpackColor(255, 200, 0)`), and when signal is strong (`>= -70`), it stays **green**!

---

## Part 4: Closing & Exit Ticket (15 Minutes)

### Key Takeaways
| Item | What You Configured |
| :--- | :--- |
| **Library Header** | `#include <CozmoESP32.h>` |
| **Board & Partition** | `ESP32 Dev Module` + `Minimal SPIFFS (1.9MB APP with OTA)` |
| **Serial Monitor Speed** | `115200` baud |
| **Heartbeat Rule** | Always call `cozmo.update();` inside `loop()` |

### Check Your Understanding (Exit Ticket)
- **🟢 Grade 10 Questions:**
  1. How do you make Cozmo display his Wi-Fi password on his face screen?
  2. Why must you use a **data** USB cable instead of a charging-only cable?
  3. What happens if you forget `cozmo.update();` inside `loop()`?
- **🟣 Grade 11 Questions:**
  1. Why do we select `Minimal SPIFFS` instead of the default ESP32 partition scheme?
  2. What is the difference between `cozmo.connect(5000)` and `cozmo.startConnect()`?

### Quick Troubleshooting
- **No Port appears in Tools → Port:** Swap to a known data USB cable or install the CP2102/CH340 driver.
- **Upload hangs at `Connecting........___`:** Hold the **BOOT** button on the ESP32 until writing starts, then release.
- **Garbage text in Serial Monitor:** Change the baud dropdown in the bottom-right of Serial Monitor to **`115200`**.

---

📚 **[Curriculum Hub](../README.md)** &nbsp;|&nbsp; ▶ **[Next: Lesson 02 — Introduction to the ESP32 Board](Lesson_02_Intro_to_ESP32.md)**
