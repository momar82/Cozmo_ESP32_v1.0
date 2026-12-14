/*
 * 02_QuickStart_HelloDrive.ino
 *
 * Minimal example demonstrating the CozmoMKR1000 C++ API.
 * Works out of the box on Arduino MKR1000 WiFi (WiFi101 FW 19.6.1).
 *
 * To use on other Arduino Wi-Fi boards, uncomment ONE line below BEFORE #include <CozmoMKR1000.h>:
 *   // #define COZMO_USE_WIFININA      // MKR WiFi 1010, Nano 33 IoT, UNO WiFi Rev2, Nano RP2040 Connect
 *   // #define COZMO_USE_WIFIS3        // Arduino UNO R4 WiFi
 *   // #define COZMO_USE_WIFI_GENERIC  // ESP32, ESP32-S3, Nano ESP32, Raspberry Pi Pico W
 */

#include <CozmoMKR1000.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "322979-8178041-59";

CozmoMKRClient cozmo;

void waitAlive(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        cozmo.update();
        delay(10);
    }
}

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 2500) delay(10);

    Serial.println("[MKR1000] Connecting directly to Cozmo Wi-Fi...");
    if (!cozmo.begin(COZMO_SSID, COZMO_PASS)) {
        Serial.println("[MKR1000] Wi-Fi join failed!");
        return;
    }
    if (!cozmo.connect(6000)) {
        Serial.println("[MKR1000] Cozmo UDP handshake failed!");
        return;
    }

    Serial.print("[Cozmo] Connected! Battery = ");
    Serial.print(cozmo.batteryVoltage(), 2);
    Serial.println(" V");

    // 1. Greet on OLED + Backpack RGB + Speaker
    cozmo.setBackpackColor(0, 255, 100);
    cozmo.showFace(FACE_HAPPY);
    cozmo.setVolume(65535);
    cozmo.playHelloVoice();
    waitAlive(600);

    // 2. Head & Lift check
    cozmo.setHeadAngle(0.25f);
    cozmo.setLiftHeight(75.0f, 3.0f, 20.0f, 0.75f);
    waitAlive(1000);
    cozmo.setLiftHeight(34.0f, 3.0f, 20.0f, 0.6f);
    waitAlive(800);

    // 3. Discover & light up BLE Light Cubes
    cozmo.setAccessoryDiscovery(true);
    waitAlive(1500);
    cozmo.connectAllCubes();
    waitAlive(1200);
    for (int slot = 1; slot <= CozmoMKRClient::MAX_CUBES; slot++) {
        if (cozmo.cubeInfo(slot).connected) {
            cozmo.setCubeSpin(slot, 0, 200, 255);
        }
    }

    // 4. Drive safely only if off charger
    if (!cozmo.isOnCharger()) {
        cozmo.enableStopOnCliff(true);
        cozmo.driveDistanceMm(100.0f, 85.0f);
        waitAlive(1800);
        cozmo.turnAngleDeg(-90.0f, 1.8f);
        waitAlive(1500);
        cozmo.stopAll();
    } else {
        Serial.println("[Cozmo] On charger — skipping wheel drive.");
    }

    cozmo.showText("MKR1000\nREADY", -1, -1, 2);
}

void loop() {
    cozmo.update();
    delay(10);
}
