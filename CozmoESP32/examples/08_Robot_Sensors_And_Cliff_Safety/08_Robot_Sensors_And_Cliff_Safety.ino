/*
 * Example 08: Robot Sensors, Cliff Safety & NV RAM Camera Calibration
 *
 * Reads every on-board robot sensor and reacts to physical interactions:
 *   - 4-channel Cliff Sensor + hardware auto-stop (enableStopOnCliff)
 *   - 3-axis Accelerometer & 3-axis Gyroscope
 *   - Battery voltage, Charger & Picked-Up status flags
 *   - Backpack Button press counter (Cozmo v1.5+ hardware)
 *   - Factory Camera Calibration from Cozmo NV RAM (fx, fy, cx, cy)
 */
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
uint32_t lastPrintMs = 0;
uint32_t lastBtnCount = 0;
bool wasPickedUp = false;

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== CozmoESP32 Example 08: Robot Sensors & Cliff Safety ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // Enable hardware cliff auto-stop and request factory camera calibration from NV RAM
    cozmo.enableStopOnCliff(true);
    cozmo.requestCameraCalibration();
    cozmo.showFace(FACE_NEUTRAL);
    Serial.println("Try lifting Cozmo, pressing his backpack button, or testing the cliff sensor!");
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected()) return;

    // React immediately when picked up
    bool picked = cozmo.isPickedUp();
    if (picked && !wasPickedUp) {
        Serial.println(">>> EVENT: Cozmo picked up!");
        cozmo.showFace(FACE_SURPRISED);
        cozmo.setBackpackBlink(255, 160, 0);
        cozmo.playBeep(120);
    } else if (!picked && wasPickedUp) {
        Serial.println(">>> EVENT: Cozmo placed down.");
        cozmo.showFace(FACE_NEUTRAL);
        cozmo.setBackpackColor(0, 210, 255);
    }
    wasPickedUp = picked;

    // React when backpack button is pressed
    if (cozmo.backpackButtonPressCount() > lastBtnCount) {
        lastBtnCount = cozmo.backpackButtonPressCount();
        Serial.printf(">>> EVENT: Backpack button pressed (#%lu)!\n", (unsigned long)lastBtnCount);
        cozmo.showFace(FACE_HAPPY);
        cozmo.playChirp(700.0f, 1800.0f, 160);
    }

    // Print full sensor snapshot every 1 second
    if (millis() - lastPrintMs >= 1000) {
        lastPrintMs = millis();
        Serial.printf("Batt=%.2fV (Chg=%d) | Cliff=[%u,%u,%u,%u] det=%d | Acc=(%.0f,%.0f,%.0f) | Gyro=(%.2f,%.2f,%.2f) | Btn=%d\n",
                      cozmo.batteryVoltage(),
                      cozmo.isOnCharger() ? 1 : 0,
                      cozmo.cliffRaw(0), cozmo.cliffRaw(1), cozmo.cliffRaw(2), cozmo.cliffRaw(3),
                      cozmo.isCliffDetected() ? 1 : 0,
                      cozmo.accelX(), cozmo.accelY(), cozmo.accelZ(),
                      cozmo.gyroX(), cozmo.gyroY(), cozmo.gyroZ(),
                      cozmo.backpackButtonPressed() ? 1 : 0);

        if (cozmo.hasCameraCalib()) {
            Serial.printf("  NV RAM Camera Calib: fx=%.1f fy=%.1f cx=%.1f cy=%.1f\n",
                          cozmo.camFocalX(), cozmo.camFocalY(),
                          cozmo.camCenterX(), cozmo.camCenterY());
        }
    }
}
