/*
 * Example 07: Light Cubes — BLE Discovery, LEDs & Cube Sensors
 *
 * Connects to up to 3 (or 5) Anki Cozmo Light Cubes over Cozmo's built-in
 * Bluetooth LE radio, sets custom LED colors & spin animations on each cube,
 * and reads live cube battery voltage, tap count, up-axis, and 3-axis accel.
 *
 * NOTE: Cubes are tracked by unique hardware factoryId so even two cubes with
 * the same icon (e.g. two Paperclip cubes) are controlled independently!
 */
#include <CozmoESP32.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;
uint32_t lastPrintMs = 0;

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
    Serial.println("\n=== CozmoESP32 Example 07: Light Cubes BLE LEDs & Sensors ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // 1. Enable BLE accessory discovery and wait 3 seconds for cubes to advertise
    Serial.println("Scanning for Light Cubes via Cozmo BLE...");
    cozmo.setAccessoryDiscovery(true);
    waitUpdate(3000);

    Serial.printf("Found %d available cube(s). Connecting all...\n", cozmo.availableCubeCount());
    cozmo.connectAllCubes();
    waitUpdate(2500);

    // 2. Assign distinct LED colors/animations to each connected cube
    const uint8_t palette[][3] = {
        {255, 0, 0},    // Cube 1: Red
        {0, 255, 0},    // Cube 2: Green
        {0, 140, 255},  // Cube 3: Blue
        {255, 200, 0},  // Slot 4: Yellow
        {255, 0, 220}   // Slot 5: Magenta
    };

    for (int slot = 1; slot <= CozmoClient::MAX_CUBES; slot++) {
        const auto& c = cozmo.cubeInfo(slot);
        if (c.connected) {
            Serial.printf("Slot %d CONNECTED (FactoryID=0x%08lX, Type=%u) -> Spin LED + Accel Stream\n",
                          slot, (unsigned long)c.factoryId, c.objectType);
            cozmo.setCubeSpin(slot, palette[slot - 1][0], palette[slot - 1][1], palette[slot - 1][2], 32);
            cozmo.streamCubeAccel(slot, true);
            waitUpdate(120);
        }
    }
}

void loop() {
    cozmo.update();

    if (cozmo.isConnected() && millis() - lastPrintMs >= 1000) {
        lastPrintMs = millis();
        Serial.println("--- Connected Cubes Telemetry ---");
        for (int slot = 1; slot <= CozmoClient::MAX_CUBES; slot++) {
            const auto& c = cozmo.cubeInfo(slot);
            if (!c.available && !c.connected) continue;
            Serial.printf("  Cube #%d [ID=0x%08lX] %s | Batt=%.2fV | Taps=%lu | UpAxis=%u | Moving=%d | Acc=(%.1f, %.1f, %.1f)\n",
                          slot,
                          (unsigned long)c.factoryId,
                          c.connected ? "CONN" : "AVAIL",
                          c.batteryLevel / 100.0f,
                          (unsigned long)c.tapCount,
                          c.upAxis,
                          c.moving ? 1 : 0,
                          c.accelX, c.accelY, c.accelZ);
        }
    }
}
