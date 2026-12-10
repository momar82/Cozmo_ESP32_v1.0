/*
 * Example 01: Connect & Status Telemetry
 *
 * Connects your ESP32 directly to Cozmo's Wi-Fi network, performs the UDP
 * handshake, and prints live battery, pose, and connection telemetry to the
 * Arduino IDE Serial Monitor (115200 baud).
 *
 * Setup:
 *   1. Wake Cozmo on his charger and raise/lower his lift to show the Wi-Fi
 *      SSID & Password on his face screen.
 *   2. Put your Cozmo SSID and Password below.
 *   3. Upload to ESP32 and open Tools -> Serial Monitor at 115200 baud.
 */
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";   // <-- Change to your Cozmo's SSID
const char* COZMO_PASS = "YOUR_PASSWORD";  // <-- Change to your Cozmo's Wi-Fi password

CozmoClient cozmo;
uint32_t lastPrintMs = 0;

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== CozmoESP32 Example 01: Connect & Status ===");

    Serial.printf("Connecting to Cozmo Wi-Fi '%s'...\n", COZMO_SSID);
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS)) {
        Serial.println("ERROR: Could not join Cozmo Wi-Fi! Check SSID/Password.");
        return;
    }

    Serial.println("Wi-Fi connected! Starting Cozmo UDP handshake...");
    if (!cozmo.connect(5000)) {
        Serial.println("ERROR: Cozmo UDP handshake timed out.");
        return;
    }

    Serial.println("SUCCESS: Connected to Cozmo!");
    cozmo.showText("ESP32\nONLINE", -1, -1, 2);
    cozmo.setBackpackColor(0, 255, 120);  // Green = connected
}

void loop() {
    // Always call cozmo.update() frequently to send pings & receive telemetry
    cozmo.update();

    if (!cozmo.isConnected()) {
        return;
    }

    if (millis() - lastPrintMs >= 1000) {
        lastPrintMs = millis();
        Serial.printf("Batt: %.2fV | Charger:%d | Head:%.1f deg | Lift:%.1f mm | RX:%lu | InFlight:%u\n",
                      cozmo.batteryVoltage(),
                      cozmo.isOnCharger() ? 1 : 0,
                      cozmo.headAngleRad() * 57.2958f,
                      cozmo.liftHeightMm(),
                      (unsigned long)cozmo.rxFrames(),
                      cozmo.inFlight());
    }
}
