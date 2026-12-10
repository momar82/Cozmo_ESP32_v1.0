/*
 * Example 04: OLED Face Expressions, Text & Custom Graphics
 *
 * Cozmo has a 128x32 monochrome OLED face screen. This example shows:
 *   1. Multi-line centered text with showText()
 *   2. Built-in expressive faces with showFace()
 *   3. Custom shapes (circles, rectangles, lines, pixels) with CozmoDisplay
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
    Serial.println("\n=== CozmoESP32 Example 04: OLED Face & Text ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // 1. Display text (use \n for two lines)
    cozmo.showText("HELLO\nWORLD!", -1, -1, 2);
    waitUpdate(2000);

    // 2. Cycle through built-in expressions
    const CozmoFace faces[] = {
        FACE_HAPPY, FACE_WINK, FACE_HEARTS, FACE_SURPRISED,
        FACE_ANGRY, FACE_SAD, FACE_SLEEP, FACE_NEUTRAL
    };
    for (size_t i = 0; i < sizeof(faces) / sizeof(faces[0]); i++) {
        cozmo.showFace(faces[i]);
        waitUpdate(1200);
    }

    // 3. Draw custom graphics using CozmoDisplay (128x32 framebuffer)
    CozmoDisplay disp;
    disp.clear();
    disp.drawRect(0, 0, 128, 32, false, 1);           // Outer border
    disp.drawCircle(24, 16, 10, true, 1);             // Filled left eye
    disp.drawCircle(24, 16, 4, true, 0);              // Pupil cutout
    disp.drawText("ESP32", 46, 9, 2);                 // Label inside frame
    cozmo.displayImage(disp);
    Serial.println("Custom graphic displayed on Cozmo's OLED!");
}

void loop() {
    cozmo.update();
}
