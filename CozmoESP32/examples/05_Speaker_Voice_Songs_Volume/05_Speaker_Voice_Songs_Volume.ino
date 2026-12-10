/*
 * Example 05: Speaker, Voice, Songs & Volume Control
 *
 * Plays audio directly out of Cozmo's built-in speaker (22,050 Hz, 8-bit u-law):
 *   - setVolume(0..65535)   : Set speaker volume (65535 = 100% MAX)
 *   - playHelloVoice()      : Plays Cozmo saying "Hello!"
 *   - playChirp()           : Frequency-sweep robot sound effect
 *   - playBeep() / playTone(): Pure musical notes and beeps
 *
 * NOTE: CozmoClient automatically fixes the ESP32 STA MTU (576 -> 1500) so
 * 762-byte OutputAudio frames transmit cleanly without IPv4 fragmentation.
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

void playMarioTheme() {
    const float notes[] = { 659.25f, 659.25f, 0, 659.25f, 0, 523.25f, 659.25f, 783.99f, 392.0f };
    const int   durs[]  = { 120,     120,     80,120,     80,120,     180,     260,     260    };
    for (int i = 0; i < 9; i++) {
        if (notes[i] > 1.0f) {
            cozmo.playTone(notes[i], durs[i], 1.0f);
        } else {
            waitUpdate(durs[i]);
        }
        waitUpdate(25);
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== CozmoESP32 Example 05: Speaker, Voice & Songs ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // 1. Set speaker to MAX volume (100% = 65535)
    cozmo.setVolume(65535);
    waitUpdate(200);

    // 2. Say "Hello!"
    Serial.println("Playing HELLO voice at 100% volume...");
    cozmo.showText("HELLO!", -1, -1, 2);
    cozmo.playHelloVoice();
    waitUpdate(600);

    // 3. Happy robot chirp
    Serial.println("Playing happy chirp...");
    cozmo.showFace(FACE_HAPPY);
    cozmo.playChirp(600.0f, 1800.0f, 180);
    waitUpdate(40);
    cozmo.playChirp(1100.0f, 2200.0f, 180);
    waitUpdate(600);

    // 4. Volume control demo: soft beep at 35% volume
    Serial.println("Lowering volume to 35% for a soft beep...");
    cozmo.setVolume(22937);
    cozmo.playBeep(150);
    waitUpdate(500);

    // 5. Restore MAX volume and play Mario theme
    Serial.println("Restoring 100% MAX volume and playing Mario!");
    cozmo.setVolume(65535);
    playMarioTheme();
    Serial.println("Audio demo complete!");
}

void loop() {
    cozmo.update();
}
