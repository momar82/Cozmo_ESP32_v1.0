/*
 * Example 02: Drive, Head & Lift Motors
 *
 * Demonstrates direct motor control on Cozmo:
 *   - setHeadAngle() / moveHead()
 *   - setLiftHeight() / moveLift()
 *   - driveWheels() (left/right mm/s)
 *   - driveArcade() (throttle + steering)
 *   - stopAll()
 *
 * SAFETY: Place Cozmo on a flat table (NOT on his charger) with space around him!
 */
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

void waitUpdate(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        cozmo.update();
        delay(10);
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== CozmoESP32 Example 02: Drive & Motors ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);  // Hardware cliff safety ON
    cozmo.showFace(FACE_HAPPY);

    // 1. Tilt head up, then level
    Serial.println("1. Moving head...");
    cozmo.setHeadAngle(0.55f);   // Look up (+31 deg)
    waitUpdate(900);
    cozmo.setHeadAngle(0.0f);    // Level (0 deg)
    waitUpdate(700);

    // 2. Raise and lower the lift arm (32 mm .. 92 mm)
    Serial.println("2. Moving lift arm...");
    cozmo.setLiftHeight(85.0f);  // Raise high
    waitUpdate(1000);
    cozmo.setLiftHeight(32.0f);  // Lower to ground
    waitUpdate(1000);

    // 3. Drive forward using wheel speeds (mm/s, max ~200 mm/s)
    Serial.println("3. Driving forward...");
    for (int i = 0; i < 8; i++) {
        cozmo.driveWheels(100.0f, 100.0f);
        waitUpdate(100);
    }
    cozmo.stopAll();
    waitUpdate(400);

    // 4. Pivot left using arcade mixing (throttle=0, steering=+0.6)
    Serial.println("4. Spinning left...");
    for (int i = 0; i < 7; i++) {
        cozmo.driveArcade(0.0f, 0.6f);
        waitUpdate(100);
    }
    cozmo.stopAll();
    waitUpdate(400);

    // 5. Drive backward
    Serial.println("5. Driving backward...");
    for (int i = 0; i < 8; i++) {
        cozmo.driveWheels(-100.0f, -100.0f);
        waitUpdate(100);
    }
    cozmo.stopAll();
    Serial.println("Demo complete!");
}

void loop() {
    cozmo.update();
}
