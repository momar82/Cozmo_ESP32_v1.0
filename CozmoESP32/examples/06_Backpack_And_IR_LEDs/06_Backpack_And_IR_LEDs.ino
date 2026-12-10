/*
 * Example 06: Backpack RGB LEDs & Front IR Headlight
 *
 * Controls Cozmo's 5 backpack LEDs (3 center RGB LEDs + 2 red side LEDs)
 * and front infrared headlight:
 *   - setBackpackColor(r, g, b, includeSides)
 *   - setBackpackRGB(fr,fg,fb, mr,mg,mb, rr,rg,rb)  // 3 independent zones!
 *   - setBackpackPulse()  // Smooth hardware breathing
 *   - setBackpackBlink()  // Hardware flashing
 *   - setBackpackWave()   // Hardware staggered wave across Front->Middle->Rear
 *   - setBackpackPolice() // Red/Blue alternating strobe
 *   - setHeadLight(true/false)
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
    Serial.println("\n=== CozmoESP32 Example 06: Backpack & IR LEDs ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // 1. Front IR headlight ON
    Serial.println("1. IR Headlight ON");
    cozmo.setHeadLight(true);
    waitUpdate(1000);

    // 2. Solid Red, Green, Blue (with red side LEDs ON)
    Serial.println("2. Solid Red / Green / Blue");
    cozmo.setBackpackColor(255, 0, 0, true);    waitUpdate(1200);
    cozmo.setBackpackColor(0, 255, 0, false);   waitUpdate(1200);
    cozmo.setBackpackColor(0, 80, 255, false);  waitUpdate(1200);

    // 3. Independent 3-Zone RGB: Front=Red, Middle=Green, Rear=Blue
    Serial.println("3. 3-Zone custom RGB (Red / Green / Blue)");
    cozmo.setBackpackRGB(255, 0, 0,   0, 255, 0,   0, 0, 255);
    waitUpdate(2000);

    // 4. Hardware Breathing Pulse (Cyan)
    Serial.println("4. Hardware Breathe (Cyan)");
    cozmo.setBackpackPulse(0, 220, 255);
    waitUpdate(2500);

    // 5. Hardware Wave (Magenta)
    Serial.println("5. Hardware Wave (Magenta)");
    cozmo.setBackpackWave(255, 0, 220);
    waitUpdate(2500);

    // 6. Police Strobe
    Serial.println("6. Police Mode");
    cozmo.setBackpackPolice();
    waitUpdate(2500);

    // Turn off headlight, leave gentle cyan breathe
    cozmo.setHeadLight(false);
    cozmo.setBackpackPulse(0, 210, 255);
    Serial.println("LED demo complete!");
}

void loop() {
    cozmo.update();
}
