/*
 * Example 09: Camera Streaming, Cube Vision & Motion Detection
 *
 * Streams live 320x240 grayscale camera frames from Cozmo directly to the ESP32,
 * decodes them on-board at 160x120 (zero dynamic allocation per frame), and runs:
 *   1. cozmovision::detectMotion() -> Detects movement in front of Cozmo
 *   2. cozmovision::detectCube()   -> Detects Light Cube markers + distance (mm)
 */
#include <CozmoESP32.h>
#include <string.h>

const char* COZMO_SSID = "Cozmo_1054D8";
const char* COZMO_PASS = "YOUR_PASSWORD";

CozmoClient cozmo;

// Static 160x120 grayscale frame buffers (19.2 KB each)
static uint8_t currGray[cozmovision::HALF_PIXELS];
static uint8_t prevGray[cozmovision::HALF_PIXELS];
static bool hasPrevGray = false;

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("\n=== CozmoESP32 Example 09: Camera, Cube Vision & Motion ===");

    if (!cozmo.begin(COZMO_SSID, COZMO_PASS) || !cozmo.connect(5000)) {
        Serial.println("Connection failed.");
        return;
    }

    // Level head so camera looks straight ahead, turn on IR light & camera stream
    cozmo.setHeadAngle(0.05f);
    cozmo.setHeadLight(true);
    cozmo.enableCamera(true, false);  // Grayscale QVGA (fastest for on-board vision)
    Serial.println("Camera stream enabled! Wave your hand or place a Light Cube in front of Cozmo.");
}

void loop() {
    cozmo.update();
    if (!cozmo.isConnected() || !cozmo.hasNewFrame()) {
        return;
    }

    const auto& mini = cozmo.latestMiniGray();
    int w = cozmo.latestFrameWidth();
    int h = cozmo.latestFrameHeight();
    cozmo.consumeFrame();

    // Decode Cozmo's minimized JPEG into 160x120 grayscale directly on ESP32
    if (!cozmovision::decodeMiniGrayHalf(mini.data(), mini.size(), currGray, w, h)) {
        return;
    }

    // 1. Motion detection (compare current frame vs previous frame)
    if (hasPrevGray) {
        cozmovision::MotionResult mr = cozmovision::detectMotion(prevGray, currGray, 24);
        if (mr.detected) {
            Serial.printf("[MOTION] %.1f%% pixels changed | cx=%.2f (L=%.1f%% C=%.1f%% R=%.1f%%)\n",
                          mr.ratio * 100.0f, mr.cx,
                          mr.left * 100.0f, mr.center * 100.0f, mr.right * 100.0f);
        }
    }
    memcpy(prevGray, currGray, sizeof(prevGray));
    hasPrevGray = true;

    // 2. Light Cube visual detection (targetCubeId=0 accepts any cube)
    cozmovision::CubeDetection det;
    if (cozmovision::detectCube(currGray, det, 0, false)) {
        Serial.printf("[CUBE VISION] Cube #%d | score=%.2f | dist=%.0f mm | offsetX=%.2f\n",
                      det.cubeId, det.score, det.distMm, det.cx);
    }
}
