/*
 * Example 03: Hardware Path Tracking & Localization
 *
 * Uses Cozmo's on-board closed-loop path follower to drive a clean 150 mm square
 * while printing real-time odometry pose (X, Y, Heading).
 *
 * APIs demonstrated:
 *   - resetOrigin()          : Reset pose to (0, 0, 0 deg)
 *   - driveDistanceMm()      : Exact straight-line drive in millimeters
 *   - turnAngleDeg()         : Exact point-turn in degrees (+left, -right)
 *   - isPathing()            : True while robot is executing a path
 *   - poseX(), poseY(), poseAngleRad()
 *
 * SAFETY: Place Cozmo on a clear flat surface (not on the charger).
 */
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

void waitForPathDone(uint32_t timeoutMs = 5000) {
    uint32_t t0 = millis();
    // Wait briefly for robot to enter pathing state
    while (millis() - t0 < 250) {
        cozmo.update();
        delay(10);
    }
    while (cozmo.isPathing() && (millis() - t0 < timeoutMs)) {
        cozmo.update();
        delay(20);
    }
    uint32_t settle = millis();
    while (millis() - settle < 200) {
        cozmo.update();
        delay(10);
    }
}

void printPose(const char* label) {
    Serial.printf("[%s] Pose X=%.1f mm | Y=%.1f mm | Heading=%.1f deg\n",
                  label,
                  cozmo.poseX(),
                  cozmo.poseY(),
                  cozmo.poseAngleRad() * 57.2958f);
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== CozmoESP32 Example 03: Path Tracking & Localization ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    cozmo.enableStopOnCliff(true);
    cozmo.resetOrigin();
    for (int i = 0; i < 20; i++) { cozmo.update(); delay(15); }
    printPose("START");

    // Drive a 150 mm x 150 mm square
    for (int side = 1; side <= 4; side++) {
        Serial.printf("\nSide %d: Driving 150 mm forward...\n", side);
        cozmo.driveDistanceMm(150.0f, 100.0f);
        waitForPathDone();
        printPose("AFTER DRIVE");

        Serial.printf("Side %d: Turning +90 deg left...\n", side);
        cozmo.turnAngleDeg(90.0f, 2.0f);
        waitForPathDone();
        printPose("AFTER TURN");
    }

    Serial.println("\nSquare path complete!");
}

void loop() {
    cozmo.update();
}
