/*
 * CozmoMKR1000Test.ino
 *
 * Full-Featured Arduino MKR1000 (SAMD21 + ATWINC1500 / WiFi101) Cozmo Controller.
 * Connects directly to Cozmo's Wi-Fi access point (172.31.1.1:5551) with no PC Wi-Fi bridge.
 * Streams @JSON telemetry and accepts full Serial commands (115200 baud) for both
 * Arduino IDE Serial Monitor and the companion local Web Tester (cozmo_mkr_webapp.py).
 */

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include <CozmoMKR1000.h>

static char cozmoSsid[40] = "Cozmo_1054D8";
static char cozmoPass[40] = "322979-8178041-59";
static bool wifiSavedInFlash = false;

static const char* DEFAULT_COZMO_SSID = "Cozmo_1054D8";
static const char* DEFAULT_COZMO_PASS = "322979-8178041-59";
static const char* ALT_COZMO_SSID = "cozmo_105408";
static const char* ALT_COZMO_PASS = "322979-817041-59";

// ---- SAMD21 Internal Flash Persistent Wi-Fi Storage (survives power-off) ----
struct SavedWifiConfig {
    uint32_t magic;
    uint32_t version;
    char ssid[40];
    char pass[40];
    uint32_t checksum;
};

static constexpr uint32_t WIFI_FLASH_MAGIC = 0xC023051Fu;
static constexpr uint32_t WIFI_FLASH_VER   = 1u;

// Reserve one 256-byte aligned SAMD21 flash row (4 x 64-byte pages) in .rodata.
static const __attribute__((__aligned__(256))) uint8_t WIFI_FLASH_ROW[256] = { 0 };

static uint32_t wifiConfigChecksum(const SavedWifiConfig& cfg) {
    uint32_t h = 2166136261u;
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&cfg);
    size_t n = offsetof(SavedWifiConfig, checksum);
    for (size_t i = 0; i < n; i++) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static bool readWifiFromFlash(SavedWifiConfig& out) {
    volatile const uint8_t* src = reinterpret_cast<volatile const uint8_t*>(WIFI_FLASH_ROW);
    uint8_t* dst = reinterpret_cast<uint8_t*>(&out);
    for (size_t i = 0; i < sizeof(SavedWifiConfig); i++) {
        dst[i] = src[i];
    }
    if (out.magic != WIFI_FLASH_MAGIC || out.version != WIFI_FLASH_VER) return false;
    if (out.checksum != wifiConfigChecksum(out)) return false;
    out.ssid[sizeof(out.ssid) - 1] = '\0';
    out.pass[sizeof(out.pass) - 1] = '\0';
    return out.ssid[0] != '\0';
}

static bool writeWifiFlashRow(const uint8_t* data128) {
    // Prepare 2 pages (128 bytes = 32 uint32_t words)
    uint32_t words[32];
    memset(words, 0xFF, sizeof(words));
    if (data128) {
        memcpy(words, data128, 128);
    }

    uint32_t rowAddr = reinterpret_cast<uint32_t>(WIFI_FLASH_ROW);
    __disable_irq();
    NVMCTRL->CTRLB.bit.MANW = 1;
    while (!NVMCTRL->INTFLAG.bit.READY) {}

    // 1. Erase 256-byte row (ADDR is in 16-bit half-words on SAMD21)
    NVMCTRL->ADDR.reg = rowAddr >> 1;
    NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_ER;
    while (!NVMCTRL->INTFLAG.bit.READY) {}

    // 2. Program 2 x 64-byte pages (if writing data)
    if (data128) {
        for (uint32_t page = 0; page < 2; page++) {
            NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_PBC;
            while (!NVMCTRL->INTFLAG.bit.READY) {}

            volatile uint32_t* dst = reinterpret_cast<volatile uint32_t*>(rowAddr + page * 64u);
            for (uint32_t i = 0; i < 16; i++) {
                dst[i] = words[page * 16u + i];
            }

            NVMCTRL->ADDR.reg = (rowAddr + page * 64u) >> 1;
            NVMCTRL->CTRLA.reg = NVMCTRL_CTRLA_CMDEX_KEY | NVMCTRL_CTRLA_CMD_WP;
            while (!NVMCTRL->INTFLAG.bit.READY) {}
        }
    }
    __enable_irq();
    return true;
}

static bool saveWifiToFlash(const char* ssid, const char* pass) {
    if (!ssid || !ssid[0]) return false;
    SavedWifiConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = WIFI_FLASH_MAGIC;
    cfg.version = WIFI_FLASH_VER;
    strncpy(cfg.ssid, ssid, sizeof(cfg.ssid) - 1);
    if (pass) strncpy(cfg.pass, pass, sizeof(cfg.pass) - 1);
    cfg.checksum = wifiConfigChecksum(cfg);

    uint8_t buf[128];
    memset(buf, 0xFF, sizeof(buf));
    memcpy(buf, &cfg, sizeof(cfg));
    writeWifiFlashRow(buf);

    SavedWifiConfig verify;
    bool ok = readWifiFromFlash(verify) &&
              strcmp(verify.ssid, cfg.ssid) == 0 &&
              strcmp(verify.pass, cfg.pass) == 0;
    if (ok) {
        strncpy(cozmoSsid, cfg.ssid, sizeof(cozmoSsid) - 1);
        cozmoSsid[sizeof(cozmoSsid) - 1] = '\0';
        strncpy(cozmoPass, cfg.pass, sizeof(cozmoPass) - 1);
        cozmoPass[sizeof(cozmoPass) - 1] = '\0';
        wifiSavedInFlash = true;
    }
    return ok;
}

static void clearSavedWifiInFlash() {
    writeWifiFlashRow(nullptr);
    wifiSavedInFlash = false;
    strncpy(cozmoSsid, DEFAULT_COZMO_SSID, sizeof(cozmoSsid) - 1);
    cozmoSsid[sizeof(cozmoSsid) - 1] = '\0';
    strncpy(cozmoPass, DEFAULT_COZMO_PASS, sizeof(cozmoPass) - 1);
    cozmoPass[sizeof(cozmoPass) - 1] = '\0';
}

static void loadSavedWifiOnBoot() {
    SavedWifiConfig cfg;
    if (readWifiFromFlash(cfg)) {
        strncpy(cozmoSsid, cfg.ssid, sizeof(cozmoSsid) - 1);
        cozmoSsid[sizeof(cozmoSsid) - 1] = '\0';
        strncpy(cozmoPass, cfg.pass, sizeof(cozmoPass) - 1);
        cozmoPass[sizeof(cozmoPass) - 1] = '\0';
        wifiSavedInFlash = true;
        Serial.print("[Flash] Loaded saved Cozmo Wi-Fi: ");
        Serial.println(cozmoSsid);
    } else {
        wifiSavedInFlash = false;
        Serial.print("[Flash] No saved Wi-Fi in flash — using default: ");
        Serial.println(cozmoSsid);
    }
}

CozmoMKRClient cozmo;

uint32_t lastJsonMs = 0;
uint32_t lastBlinkMs = 0;
uint32_t lastReconnectMs = 0;
uint32_t driveWatchdogMs = 0;
bool driveActive = false;
float activeLeftMmps = 0.0f;
float activeRightMmps = 0.0f;
bool ledState = false;
String serialBuf = "";

// SAMD21 newlib-nano disables %f in sscanf; parse space-separated floats via strtod.
static int parseFloats(const char* s, float* out, int maxN) {
    int count = 0;
    const char* p = s;
    while (count < maxN && *p) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;
        char* end = nullptr;
        double v = strtod(p, &end);
        if (end == p) break;
        out[count++] = static_cast<float>(v);
        p = end;
    }
    return count;
}

// Single-frame 8 KB capture buffer (Cozmo 320x240 MiniGray frames are 3.5-6.5 KB; leaves >18 KB free SRAM!)
static constexpr uint16_t CAM_BUF_MAX = 8192;
static uint8_t  camFrameBuf[CAM_BUF_MAX];
static uint16_t camFrameLen = 0;
static uint32_t camActiveImageId = 0xFFFFFFFFu;
static int16_t  camLastChunkId = -1;
static uint32_t camLastChunkMs = 0;
static uint8_t  camFrameEnc = 0;
static uint8_t  camFrameRes = 4;
static bool     camFrameReady = false;
static uint32_t lastCamSentMs = 0;
static uint32_t camDropGap = 0;
static uint32_t camDropOver = 0;
static uint16_t camMaxChunkCount = 0;
static uint8_t  camDbgLeft = 0;

static void onCozmoImageChunk(uint32_t imageId, uint8_t encoding, uint8_t resolution,
                              uint8_t chunkCount, uint8_t chunkId,
                              const uint8_t* data, uint16_t len) {
    if (camDbgLeft > 0) {
        camDbgLeft--;
        Serial.print("[CamDbg] id="); Serial.print(imageId);
        Serial.print(" cid="); Serial.print(chunkId);
        Serial.print("/"); Serial.print(chunkCount);
        Serial.print(" len="); Serial.print(len);
        Serial.print(" enc="); Serial.print(encoding);
        Serial.print(" res="); Serial.print(resolution);
        Serial.print(" b0="); Serial.println(data && len > 0 ? data[0] : 255);
    }
    // Note: Cozmo sets chunkCount=0 on intermediate chunks and chunkCount=N ONLY on the final chunk!
    if (!data || len == 0 || camFrameReady) return;
    if (chunkCount > camMaxChunkCount) camMaxChunkCount = chunkCount;

    if (chunkId == 0) {
        if (millis() - lastCamSentMs < 220) {
            camActiveImageId = 0xFFFFFFFFu;
            return;
        }
        camActiveImageId = imageId;
        camLastChunkId = -1;
        camFrameLen = 0;
        camFrameEnc = encoding;
        camFrameRes = resolution;
    }

    if (imageId != camActiveImageId) {
        return;
    }
    // Ignore duplicate retransmitted chunks without aborting the frame
    if (static_cast<int16_t>(chunkId) <= camLastChunkId) {
        return;
    }
    if (static_cast<int16_t>(chunkId) != camLastChunkId + 1) {
        camDropGap++;
        camActiveImageId = 0xFFFFFFFFu;
        return;
    }
    if (static_cast<uint32_t>(camFrameLen) + len > CAM_BUF_MAX) {
        camDropOver++;
        camActiveImageId = 0xFFFFFFFFu;
        return;
    }

    memcpy(camFrameBuf + camFrameLen, data, len);
    camFrameLen += len;
    camLastChunkId = static_cast<int16_t>(chunkId);
    camLastChunkMs = millis();

    if (chunkCount > 0 && chunkId + 1 == chunkCount) {
        camActiveImageId = 0xFFFFFFFFu;
        camFrameReady = true;
    }
}

static void flushReadyCameraFrame() {
    if (!camFrameReady) return;
    static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

    // Paced 240-byte chunks (320 Base64 chars/line) prevent macOS USB-CDC tty buffer overruns.
    Serial.print("@F0 ");
    Serial.print(camFrameEnc); Serial.print(' ');
    Serial.print(camFrameRes); Serial.print(' ');
    Serial.println(camFrameLen);

    char outBuf[324];
    uint16_t i = 0;
    while (i < camFrameLen) {
        int o = 0;
        uint16_t end = (i + 240 < camFrameLen) ? (i + 240) : camFrameLen;
        while (i < end) {
            uint32_t b0 = camFrameBuf[i++];
            bool has1 = (i < camFrameLen);
            uint32_t b1 = has1 ? camFrameBuf[i++] : 0;
            bool has2 = (i < camFrameLen);
            uint32_t b2 = has2 ? camFrameBuf[i++] : 0;
            uint32_t triple = (b0 << 16) | (b1 << 8) | b2;
            outBuf[o++] = B64[(triple >> 18) & 0x3F];
            outBuf[o++] = B64[(triple >> 12) & 0x3F];
            outBuf[o++] = has1 ? B64[(triple >> 6) & 0x3F] : '=';
            outBuf[o++] = has2 ? B64[triple & 0x3F] : '=';
        }
        Serial.print("@FD ");
        Serial.write(reinterpret_cast<const uint8_t*>(outBuf), o);
        Serial.println();
        delay(2);
    }
    Serial.println("@F1");

    camFrameReady = false;
    lastCamSentMs = millis();
}

void printIP(IPAddress ip) {
    Serial.print(ip[0]); Serial.print('.');
    Serial.print(ip[1]); Serial.print('.');
    Serial.print(ip[2]); Serial.print('.');
    Serial.print(ip[3]);
}

void printHelp() {
    Serial.println("\n--- Arduino MKR1000 Cozmo Full Command API ---");
    Serial.println("  SCAN / CONNECT / STATUS / JSON / SSID <n> / PASS <p>");
    Serial.println("  TEST / CUBES / MOVE");
    Serial.println("  DRIVE <l> <r> | STOP | DIST <mm> <spd> | TURN <deg> <spd>");
    Serial.println("  LIFT <32..92> | HEAD <-25..44> | CLIFF <0|1> | ORIGIN");
    Serial.println("  FACE <NEUTRAL|HAPPY|ANGRY|SAD|SURPRISED|HEARTS|BLINK|WINK|SLEEP|LOOK_LEFT|LOOK_RIGHT|LOOK_UP|QUESTION>");
    Serial.println("  TEXT <msg> (use | for newline) | CLEAR");
    Serial.println("  VOL <0..100> | HELLO | BEEP | CHIRP <f1> <f2> <ms> | TONE <hz> <ms>");
    Serial.println("  LED_RGB <r> <g> <b> | LED_MODE <PULSE|BLINK|WAVE|POLICE|OFF> [r g b] | HEADLIGHT <0|1>");
    Serial.println("  CUBE_SCAN <0|1> | CUBE_CONNECT_ALL | CUBE_CONNECT <1..5> | CUBE_DISCONNECT_ALL");
    Serial.println("  CUBE_COLOR <slot> <r> <g> <b> | CUBE_MODE <slot> <PULSE|BLINK|SPIN|OFF> [r g b]");
    Serial.println("----------------------------------------------");
}

void waitKeepAlive(uint32_t ms) {
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        cozmo.update();
        delay(10);
    }
}

void printJsonTelemetry() {
    Serial.print("@JSON {\"wifi\":");
    Serial.print(WiFi.status() == WL_CONNECTED ? "true" : "false");
    Serial.print(",\"connected\":");
    Serial.print(cozmo.isConnected() ? "true" : "false");
    Serial.print(",\"ssid\":\"");
    Serial.print(cozmoSsid);
    Serial.print("\",\"wifiSaved\":");
    Serial.print(wifiSavedInFlash ? "true" : "false");
    Serial.print(",\"ip\":\"");
    if (WiFi.status() == WL_CONNECTED) {
        printIP(IPAddress(WiFi.localIP()));
    } else {
        Serial.print("0.0.0.0");
    }
    Serial.print("\",\"rssi\":");
    Serial.print(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0);
    Serial.print(",\"fw\":\"");
    Serial.print(WiFi.firmwareVersion());
    Serial.print("\",\"batt\":");
    Serial.print(cozmo.batteryVoltage(), 2);
    Serial.print(",\"charger\":");
    Serial.print(cozmo.isOnCharger() ? "true" : "false");
    Serial.print(",\"charging\":");
    Serial.print(cozmo.isCharging() ? "true" : "false");
    Serial.print(",\"moving\":");
    Serial.print(cozmo.isMoving() ? "true" : "false");
    Serial.print(",\"carrying\":");
    Serial.print(cozmo.isCarryingBlock() ? "true" : "false");
    Serial.print(",\"pickedUp\":");
    Serial.print(cozmo.isPickedUp() ? "true" : "false");
    Serial.print(",\"falling\":");
    Serial.print(cozmo.isFalling() ? "true" : "false");
    Serial.print(",\"cliff\":");
    Serial.print(cozmo.isCliffDetected() ? "true" : "false");
    Serial.print(",\"pathing\":");
    Serial.print(cozmo.isPathing() ? "true" : "false");
    Serial.print(",\"headDeg\":");
    Serial.print(cozmo.headAngleRad() * 57.2958f, 1);
    Serial.print(",\"liftMm\":");
    Serial.print(cozmo.liftHeightMm(), 1);
    Serial.print(",\"poseX\":");
    Serial.print(cozmo.poseX(), 1);
    Serial.print(",\"poseY\":");
    Serial.print(cozmo.poseY(), 1);
    Serial.print(",\"poseDeg\":");
    Serial.print(cozmo.poseAngleRad() * 57.2958f, 1);
    Serial.print(",\"cliffRaw\":[");
    for (int i = 0; i < 4; i++) {
        if (i > 0) Serial.print(',');
        Serial.print(cozmo.cliffRaw(i));
    }
    Serial.print("],\"accel\":[");
    Serial.print(cozmo.accelX(), 0); Serial.print(',');
    Serial.print(cozmo.accelY(), 0); Serial.print(',');
    Serial.print(cozmo.accelZ(), 0);
    Serial.print("],\"gyro\":[");
    Serial.print(cozmo.gyroX(), 2); Serial.print(',');
    Serial.print(cozmo.gyroY(), 2); Serial.print(',');
    Serial.print(cozmo.gyroZ(), 2);
    Serial.print("],\"btn\":");
    Serial.print(cozmo.backpackButtonPressed() ? "true" : "false");
    Serial.print(",\"btnCount\":");
    Serial.print(cozmo.backpackButtonPressCount());
    Serial.print(",\"vol\":");
    Serial.print((int)((uint32_t)cozmo.volume() * 100UL / 65535UL));
    Serial.print(",\"cam\":");
    Serial.print(cozmo.cameraEnabled() ? "true" : "false");
    Serial.print(",\"camChunks\":");
    Serial.print(cozmo.camChunksRx());
    Serial.print(",\"camDropGap\":");
    Serial.print(camDropGap);
    Serial.print(",\"camDropOver\":");
    Serial.print(camDropOver);
    Serial.print(",\"camMaxCnt\":");
    Serial.print(camMaxChunkCount);
    Serial.print(",\"rx\":");
    Serial.print(cozmo.rxFrames());
    Serial.print(",\"inFlight\":");
    Serial.print(cozmo.inFlight());
    Serial.print(",\"retx\":");
    Serial.print(cozmo.retransmits());
    Serial.print(",\"cubes\":[");
    bool first = true;
    for (int slot = 1; slot <= CozmoMKRClient::MAX_CUBES; slot++) {
        const auto& c = cozmo.cubeInfo(slot);
        if (!c.available && !c.connected) continue;
        if (!first) Serial.print(',');
        first = false;
        Serial.print("{\"slot\":"); Serial.print(slot);
        Serial.print(",\"avail\":"); Serial.print(c.available ? "true" : "false");
        Serial.print(",\"conn\":"); Serial.print(c.connected ? "true" : "false");
        Serial.print(",\"type\":"); Serial.print(c.objectType);
        Serial.print(",\"id\":\"0x"); Serial.print(c.factoryId, HEX);
        Serial.print("\",\"batt\":"); Serial.print(c.batteryLevel);
        Serial.print(",\"moving\":"); Serial.print(c.moving ? "true" : "false");
        Serial.print(",\"moves\":"); Serial.print(c.moveCount);
        Serial.print(",\"taps\":"); Serial.print(c.tapCount);
        Serial.print(",\"axis\":"); Serial.print(c.upAxis);
        Serial.print('}');
    }
    Serial.println("]}");
}

bool scanNetworks(bool autoSelectCozmo) {
    if (!cozmo.isConnected()) {
        WiFi.end();
        delay(150);
        WiFi.status();
    }
    Serial.println("[WiFi] Scanning nearby networks...");
    int n = WiFi.scanNetworks();
    if (n <= 0) {
        Serial.println("[WiFi] No networks found.");
        return false;
    }
    Serial.print("[WiFi] Found ");
    Serial.print(n);
    Serial.println(" network(s):");

    bool matched = false;
    for (int i = 0; i < n; i++) {
        String s = WiFi.SSID(i);
        long rssi = WiFi.RSSI(i);
        uint8_t enc = WiFi.encryptionType(i);
        String lower = s;
        lower.toLowerCase();
        bool isCozmo = lower.startsWith("cozmo_");

        Serial.print(isCozmo ? "  >>> [COZMO] " : "      ");
        Serial.print(s);
        Serial.print(" (");
        Serial.print(rssi);
        Serial.print(" dBm, enc=");
        Serial.print(enc);
        Serial.println(")");

        if (autoSelectCozmo && !matched) {
            if (wifiSavedInFlash) {
                if (s.equalsIgnoreCase(cozmoSsid)) {
                    matched = true;
                    Serial.print("[WiFi] Found saved Cozmo SSID: ");
                    Serial.println(cozmoSsid);
                }
            } else if (isCozmo) {
                matched = true;
                s.toCharArray(cozmoSsid, sizeof(cozmoSsid));
                Serial.print("[WiFi] Auto-selected Cozmo SSID: ");
                Serial.println(cozmoSsid);
            }
        }
    }
    return matched;
}

bool connectToCozmo() {
    Serial.print("[WiFi] Connecting to '");
    Serial.print(cozmoSsid);
    Serial.println("'...");

    bool joined = cozmo.begin(cozmoSsid, cozmoPass, 8000);
    if (!joined && !wifiSavedInFlash && strcmp(cozmoPass, ALT_COZMO_PASS) != 0) {
        Serial.println("[WiFi] Primary password failed — trying alternate password...");
        joined = cozmo.begin(cozmoSsid, ALT_COZMO_PASS, 8000);
        if (joined) {
            strncpy(cozmoPass, ALT_COZMO_PASS, sizeof(cozmoPass) - 1);
            cozmoPass[sizeof(cozmoPass) - 1] = '\0';
        }
    }
    if (!joined) {
        Serial.println("[WiFi] Failed to join Cozmo Wi-Fi.");
        return false;
    }

    Serial.print("[WiFi] Joined! MKR1000 IP: ");
    printIP(IPAddress(WiFi.localIP()));
    Serial.print(" | RSSI: ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");

    Serial.println("[Cozmo] Starting UDP handshake (172.31.1.1:5551)...");
    if (!cozmo.connect(6000)) {
        Serial.println("[Cozmo] UDP handshake timed out!");
        return false;
    }

    Serial.println("[Cozmo] CONNECTED via Arduino MKR1000!");
    digitalWrite(LED_BUILTIN, HIGH);
    cozmo.setBackpackColor(0, 255, 100);
    cozmo.showText("MKR1000\nONLINE", -1, -1, 2);
    waitKeepAlive(250);
    cozmo.playChirp(600.0f, 1300.0f, 180);
    waitKeepAlive(500);
    cozmo.enableCamera(true, false, 4 /* QVGA 320x240, decimated cleanly to ~3 FPS */);
    printJsonTelemetry();
    return true;
}

void printStatus() {
    Serial.print("[Status] WiFi=");
    Serial.print(WiFi.status() == WL_CONNECTED ? "OK" : "DISCONNECTED");
    Serial.print(" | Cozmo=");
    Serial.print(cozmo.isConnected() ? "CONNECTED" : "OFFLINE");
    if (cozmo.isConnected()) {
        Serial.print(" | Batt="); Serial.print(cozmo.batteryVoltage(), 2);
        Serial.print("V | Charger="); Serial.print(cozmo.isOnCharger() ? 1 : 0);
        Serial.print(" | Head="); Serial.print(cozmo.headAngleRad() * 57.2958f, 1);
        Serial.print("deg | Lift="); Serial.print(cozmo.liftHeightMm(), 1);
        Serial.print("mm | RX="); Serial.print(cozmo.rxFrames());
        Serial.print(" | InFlight="); Serial.print(cozmo.inFlight());
    }
    Serial.println();
    printJsonTelemetry();
}

void runHardwareTest() {
    if (!cozmo.isConnected()) {
        Serial.println("[Test] Not connected to Cozmo.");
        return;
    }
    Serial.println("[Test] 1/5 Head up + OLED faces + Backpack RGB...");
    cozmo.setHeadAngle(0.45f);
    cozmo.setBackpackColor(0, 120, 255);
    cozmo.showFace(FACE_HAPPY);
    waitKeepAlive(900);

    Serial.println("[Test] 2/5 Lift UP & DOWN...");
    cozmo.setBackpackColor(255, 160, 0);
    cozmo.showFace(FACE_SURPRISED);
    cozmo.setLiftHeight(85.0f);
    waitKeepAlive(900);
    cozmo.setLiftHeight(34.0f);
    waitKeepAlive(900);

    Serial.println("[Test] 3/5 Police LEDs + Hearts face...");
    cozmo.setBackpackPolice();
    cozmo.showFace(FACE_HEARTS);
    waitKeepAlive(1000);

    Serial.println("[Test] 4/5 Beep + Hello! voice...");
    cozmo.setBackpackColor(0, 255, 100);
    cozmo.showText("HELLO!", -1, -1, 2);
    cozmo.playBeep(150);
    waitKeepAlive(250);
    cozmo.playHelloVoice();

    Serial.println("[Test] 5/5 Done!");
    cozmo.showText("MKR1000\nREADY", -1, -1, 2);
    printJsonTelemetry();
}

void runMoveTest() {
    if (!cozmo.isConnected()) {
        Serial.println("[Move] Not connected to Cozmo.");
        return;
    }
    if (cozmo.isOnCharger()) {
        Serial.println("[Move] Cozmo is on the charger — remove from charger first!");
        return;
    }
    cozmo.enableStopOnCliff(true);
    Serial.println("[Move] Forward...");
    cozmo.driveWheels(90.0f, 90.0f);
    waitKeepAlive(700);
    cozmo.stopAll();
    waitKeepAlive(300);

    Serial.println("[Move] Backward...");
    cozmo.driveWheels(-90.0f, -90.0f);
    waitKeepAlive(700);
    cozmo.stopAll();
    waitKeepAlive(300);

    Serial.println("[Move] Spin Left / Right...");
    cozmo.driveWheels(-80.0f, 80.0f);
    waitKeepAlive(500);
    cozmo.driveWheels(80.0f, -80.0f);
    waitKeepAlive(500);
    cozmo.stopAll();
    Serial.println("[Move] Complete.");
}

void runCubeTest() {
    if (!cozmo.isConnected()) {
        Serial.println("[Cubes] Not connected to Cozmo.");
        return;
    }
    Serial.println("[Cubes] Enabling BLE cube discovery...");
    cozmo.setAccessoryDiscovery(true);
    waitKeepAlive(2200);

    int sent = cozmo.connectAllCubes();
    Serial.print("[Cubes] Available: "); Serial.print(cozmo.availableCubeCount());
    Serial.print(" | Connect sent: "); Serial.println(sent);
    waitKeepAlive(2400);

    // Second pass catches any late-advertising cubes
    cozmo.connectAllCubes();
    waitKeepAlive(1200);

    Serial.print("[Cubes] Connected: ");
    Serial.println(cozmo.connectedCubeCount());
    const uint8_t colors[4][3] = {
        {255, 0, 0}, {0, 255, 0}, {0, 80, 255}, {255, 0, 220}
    };
    int ci = 0;
    for (int slot = 1; slot <= CozmoMKRClient::MAX_CUBES; slot++) {
        const auto& c = cozmo.cubeInfo(slot);
        if (c.connected) {
            Serial.print("  Slot "); Serial.print(slot);
            Serial.print(" type="); Serial.print(c.objectType);
            Serial.print(" factoryId=0x"); Serial.println(c.factoryId, HEX);
            cozmo.setCubeColor(slot, colors[ci % 4][0], colors[ci % 4][1], colors[ci % 4][2]);
            ci++;
            waitKeepAlive(120);
        }
    }
    Serial.println("[Cubes] Done!");
    printJsonTelemetry();
}

bool showNamedFace(const String& name) {
    if (name == "NEUTRAL")    { cozmo.showFace(FACE_NEUTRAL); return true; }
    if (name == "HAPPY")      { cozmo.showFace(FACE_HAPPY); return true; }
    if (name == "ANGRY")      { cozmo.showFace(FACE_ANGRY); return true; }
    if (name == "SAD")        { cozmo.showFace(FACE_SAD); return true; }
    if (name == "SURPRISED")  { cozmo.showFace(FACE_SURPRISED); return true; }
    if (name == "HEARTS")     { cozmo.showFace(FACE_HEARTS); return true; }
    if (name == "BLINK")      { cozmo.showFace(FACE_BLINK); return true; }
    if (name == "WINK")       { cozmo.showFace(FACE_WINK); return true; }
    if (name == "SLEEP")      { cozmo.showFace(FACE_SLEEP); return true; }
    if (name == "LOOK_LEFT")  { cozmo.showFace(FACE_LOOK_LEFT); return true; }
    if (name == "LOOK_RIGHT") { cozmo.showFace(FACE_LOOK_RIGHT); return true; }
    if (name == "LOOK_UP")    { cozmo.showFace(FACE_LOOK_UP); return true; }
    if (name == "QUESTION")   { cozmo.showFace(FACE_QUESTION); return true; }
    return false;
}

void handleCommand(String line) {
    line.trim();
    if (line.length() == 0) return;

    String up = line;
    up.toUpperCase();

    if (up == "HELP" || up == "?") { printHelp(); return; }
    if (up == "SCAN") { scanNetworks(false); return; }
    if (up == "STATUS") { printStatus(); return; }
    if (up == "JSON") { printJsonTelemetry(); return; }
    if (up == "CONNECT") { connectToCozmo(); return; }
    if (up.startsWith("SSID ")) {
        String s = line.substring(5); s.trim();
        s.toCharArray(cozmoSsid, sizeof(cozmoSsid));
        Serial.print("[Config] SSID set to: "); Serial.println(cozmoSsid);
        return;
    }
    if (up.startsWith("PASS ")) {
        String p = line.substring(5); p.trim();
        p.toCharArray(cozmoPass, sizeof(cozmoPass));
        Serial.println("[Config] Password updated.");
        return;
    }
    if (up == "SAVE_WIFI") {
        bool ok = saveWifiToFlash(cozmoSsid, cozmoPass);
        Serial.println(ok ? "[Flash] Saved Cozmo Wi-Fi permanently to MKR1000 Flash!" : "[Flash] ERROR saving Wi-Fi!");
        printJsonTelemetry();
        return;
    }
    if (up.startsWith("WIFI_SAVE ")) {
        String rest = line.substring(10);
        int sep = rest.indexOf('|');
        String newSsid = (sep >= 0) ? rest.substring(0, sep) : rest;
        String newPass = (sep >= 0) ? rest.substring(sep + 1) : String(cozmoPass);
        newSsid.trim();
        newPass.trim();
        if (newSsid.length() == 0) {
            Serial.println("[Flash] ERROR: SSID cannot be empty.");
            return;
        }
        bool ok = saveWifiToFlash(newSsid.c_str(), newPass.c_str());
        if (ok) {
            Serial.print("[Flash] Permanently saved Cozmo Wi-Fi '");
            Serial.print(cozmoSsid);
            Serial.println("' to MKR1000 Flash (survives power-off).");
            if (cozmo.isConnected()) {
                cozmo.disconnect();
            }
            WiFi.end();
            delay(150);
            WiFi.status();
            printJsonTelemetry();
            connectToCozmo();
        } else {
            Serial.println("[Flash] ERROR: Flash verify failed!");
        }
        return;
    }
    if (up == "CLEAR_WIFI") {
        clearSavedWifiInFlash();
        Serial.print("[Flash] Cleared saved Wi-Fi. Reverted to default: ");
        Serial.println(cozmoSsid);
        printJsonTelemetry();
        return;
    }

    if (!cozmo.isConnected()) {
        Serial.println("[Cozmo] Not connected yet. Run SCAN or CONNECT.");
        return;
    }

    // High-level tests
    if (up == "TEST")  { runHardwareTest(); return; }
    if (up == "CUBES") { runCubeTest(); return; }
    if (up == "MOVE")  { runMoveTest(); return; }

    // Motors & path tracking
    if (up == "STOP" || up == "X") {
        driveActive = false;
        activeLeftMmps = 0.0f;
        activeRightMmps = 0.0f;
        cozmo.stopAll();
        Serial.println("[Motor] Stopped.");
        return;
    }
    if (up.startsWith("DRIVE ")) {
        float vals[2] = {0, 0};
        if (parseFloats(up.c_str() + 6, vals, 2) == 2) {
            activeLeftMmps = vals[0];
            activeRightMmps = vals[1];
            cozmo.driveWheels(activeLeftMmps, activeRightMmps);
            driveActive = (activeLeftMmps != 0.0f || activeRightMmps != 0.0f);
            driveWatchdogMs = millis();
        }
        return;
    }
    if (up.startsWith("DIST ")) {
        float vals[2] = {0, 95.0f};
        int n = parseFloats(up.c_str() + 5, vals, 2);
        if (n >= 1) {
            driveActive = false;
            cozmo.driveDistanceMm(vals[0], vals[1]);
            Serial.print("[Path] Drive "); Serial.print(vals[0], 0); Serial.println(" mm");
        }
        return;
    }
    if (up.startsWith("TURN ")) {
        float vals[2] = {0, 2.0f};
        int n = parseFloats(up.c_str() + 5, vals, 2);
        if (n >= 1) {
            driveActive = false;
            cozmo.turnAngleDeg(vals[0], vals[1]);
            Serial.print("[Path] Turn "); Serial.print(vals[0], 0); Serial.println(" deg");
        }
        return;
    }
    if (up == "CAMDBG") {
        camDbgLeft = 20;
        Serial.print("[CamDbg] ready="); Serial.print(camFrameReady ? 1 : 0);
        Serial.print(" active="); Serial.print(camActiveImageId);
        Serial.print(" lastCid="); Serial.println(camLastChunkId);
        return;
    }
    if (up.startsWith("CAM ")) {
        int mode = atoi(up.c_str() + 4);
        if (mode <= 0) {
            cozmo.enableCamera(false, false, 4);
            Serial.println("[Cam] Cozmo camera OFF");
        } else {
            cozmo.enableCamera(true, false, 4); // Clean QVGA 320x240 (~3 FPS)
            Serial.println("[Cam] Cozmo camera ON (320x240)");
        }
        printJsonTelemetry();
        return;
    }
    if (up.startsWith("LIFT ")) {
        float vals[2] = {34.0f, 0.0f};
        int n = parseFloats(up.c_str() + 5, vals, 2);
        if (n >= 1) {
            float mm = vals[0];
            float dur = (n >= 2 && vals[1] >= 0.0f) ? vals[1] : 0.0f;
            if (mm < 32.0f) mm = 32.0f;
            if (mm > 92.0f) mm = 92.0f;
            cozmo.setLiftHeight(mm, 3.0f, 20.0f, dur);
            Serial.print("[Lift] Target "); Serial.print(mm, 1); Serial.println(" mm");
        }
        return;
    }
    if (up.startsWith("HEAD ")) {
        float deg = atof(up.c_str() + 5);
        if (deg < -25.0f) deg = -25.0f;
        if (deg > 44.0f) deg = 44.0f;
        cozmo.setHeadAngle(deg * 0.01745329252f);
        Serial.print("[Head] Target "); Serial.print(deg, 1); Serial.println(" deg");
        return;
    }
    if (up.startsWith("CLIFF ")) {
        bool en = atoi(up.c_str() + 6) != 0;
        cozmo.enableStopOnCliff(en);
        Serial.print("[Cliff] Auto-stop "); Serial.println(en ? "ON" : "OFF");
        return;
    }
    if (up == "ORIGIN") {
        cozmo.resetOrigin();
        Serial.println("[Pose] Origin reset.");
        return;
    }

    // OLED display
    if (up == "CLEAR") {
        cozmo.clearScreen();
        Serial.println("[OLED] Cleared.");
        return;
    }
    if (up.startsWith("FACE ")) {
        String fn = up.substring(5); fn.trim();
        if (showNamedFace(fn)) {
            Serial.print("[OLED] Face "); Serial.println(fn);
        }
        return;
    }
    if (showNamedFace(up)) {
        Serial.print("[OLED] Face "); Serial.println(up);
        return;
    }
    if (up.startsWith("TEXT ")) {
        String msg = line.substring(5); msg.trim();
        msg.replace("|", "\n");
        cozmo.showText(msg.c_str(), -1, -1, 2);
        Serial.print("[OLED] Text: "); Serial.println(msg);
        return;
    }

    // Audio
    if (up.startsWith("VOL ")) {
        int pct = atoi(up.c_str() + 4);
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        uint16_t level = static_cast<uint16_t>((uint32_t)pct * 65535UL / 100UL);
        cozmo.setVolume(level);
        Serial.print("[Audio] Volume "); Serial.print(pct); Serial.println("%");
        return;
    }
    if (up == "HELLO") {
        cozmo.showText("HELLO!", -1, -1, 2);
        cozmo.playHelloVoice();
        return;
    }
    if (up == "BEEP") {
        cozmo.playBeep(160);
        Serial.println("[Audio] Beep.");
        return;
    }
    if (up.startsWith("CHIRP ")) {
        float vals[3] = {500.0f, 1400.0f, 220.0f};
        if (parseFloats(up.c_str() + 6, vals, 3) >= 2) {
            int ms = static_cast<int>(vals[2]);
            if (ms < 40) ms = 40;
            if (ms > 1500) ms = 1500;
            cozmo.playChirp(vals[0], vals[1], static_cast<uint32_t>(ms));
            Serial.println("[Audio] Chirp.");
        }
        return;
    }
    if (up.startsWith("TONE ")) {
        float vals[2] = {880.0f, 220.0f};
        if (parseFloats(up.c_str() + 5, vals, 2) >= 1) {
            int ms = static_cast<int>(vals[1]);
            if (ms < 40) ms = 40;
            if (ms > 1500) ms = 1500;
            cozmo.playTone(vals[0], static_cast<uint32_t>(ms), 1.0f);
            Serial.println("[Audio] Tone.");
        }
        return;
    }

    // Backpack & Headlight LEDs
    if (up.startsWith("HEADLIGHT ")) {
        bool en = atoi(up.c_str() + 10) != 0;
        cozmo.setHeadLight(en);
        Serial.print("[LED] Headlight "); Serial.println(en ? "ON" : "OFF");
        return;
    }
    if (up.startsWith("LED_RGB ")) {
        int r = 0, g = 0, b = 0;
        if (sscanf(up.c_str() + 8, "%d %d %d", &r, &g, &b) == 3) {
            cozmo.setBackpackColor((uint8_t)r, (uint8_t)g, (uint8_t)b, (r > 180 && g < 60 && b < 60));
            Serial.println("[LED] Backpack RGB updated.");
        }
        return;
    }
    if (up.startsWith("LED_MODE ")) {
        char mode[16] = {0};
        int r = 0, g = 200, b = 255;
        sscanf(up.c_str() + 9, "%15s %d %d %d", mode, &r, &g, &b);
        String m(mode);
        if (m == "POLICE")     cozmo.setBackpackPolice();
        else if (m == "PULSE") cozmo.setBackpackPulse((uint8_t)r, (uint8_t)g, (uint8_t)b);
        else if (m == "BLINK") cozmo.setBackpackBlink((uint8_t)r, (uint8_t)g, (uint8_t)b);
        else if (m == "WAVE")  cozmo.setBackpackWave((uint8_t)r, (uint8_t)g, (uint8_t)b);
        else if (m == "OFF")   cozmo.setBackpackLightsOff();
        Serial.print("[LED] Backpack mode "); Serial.println(m);
        return;
    }
    if (up.startsWith("LED ")) {
        String mode = up.substring(4); mode.trim();
        if (mode == "R")           cozmo.setBackpackColor(255, 0, 0, true);
        else if (mode == "G")      cozmo.setBackpackColor(0, 255, 0);
        else if (mode == "B")      cozmo.setBackpackColor(0, 80, 255);
        else if (mode == "POLICE") cozmo.setBackpackPolice();
        else if (mode == "PULSE")  cozmo.setBackpackPulse(0, 200, 255);
        else if (mode == "WAVE")   cozmo.setBackpackWave(0, 220, 255);
        else if (mode == "OFF")    cozmo.setBackpackLightsOff();
        return;
    }

    // Light Cubes (BLE)
    if (up.startsWith("CUBE_SCAN ")) {
        bool en = atoi(up.c_str() + 10) != 0;
        cozmo.setAccessoryDiscovery(en);
        Serial.print("[Cubes] Discovery "); Serial.println(en ? "ON" : "OFF");
        return;
    }
    if (up == "CUBE_CONNECT_ALL") {
        cozmo.setAccessoryDiscovery(true);
        int n = cozmo.connectAllCubes();
        Serial.print("[Cubes] ConnectAll sent: "); Serial.println(n);
        return;
    }
    if (up == "CUBE_DISCONNECT_ALL") {
        cozmo.disconnectAllCubes();
        Serial.println("[Cubes] Disconnected all.");
        return;
    }
    if (up.startsWith("CUBE_CONNECT ")) {
        int slot = atoi(up.c_str() + 13);
        cozmo.connectCube(slot);
        Serial.print("[Cubes] Connect slot "); Serial.println(slot);
        return;
    }
    if (up.startsWith("CUBE_COLOR ")) {
        int slot = 0, r = 0, g = 0, b = 0;
        if (sscanf(up.c_str() + 11, "%d %d %d %d", &slot, &r, &g, &b) == 4) {
            cozmo.setCubeColor(slot, (uint8_t)r, (uint8_t)g, (uint8_t)b);
            Serial.print("[Cubes] Color slot "); Serial.println(slot);
        }
        return;
    }
    if (up.startsWith("CUBE_MODE ")) {
        int slot = 0, r = 0, g = 200, b = 255;
        char mode[16] = {0};
        if (sscanf(up.c_str() + 10, "%d %15s %d %d %d", &slot, mode, &r, &g, &b) >= 2) {
            String m(mode);
            if (m == "PULSE")      cozmo.setCubePulse(slot, (uint8_t)r, (uint8_t)g, (uint8_t)b);
            else if (m == "BLINK") cozmo.setCubeBlink(slot, (uint8_t)r, (uint8_t)g, (uint8_t)b);
            else if (m == "SPIN")  cozmo.setCubeSpin(slot, (uint8_t)r, (uint8_t)g, (uint8_t)b);
            else if (m == "OFF")   cozmo.setCubeLightsOff(slot);
            Serial.print("[Cubes] Slot "); Serial.print(slot); Serial.print(" mode "); Serial.println(m);
        }
        return;
    }

    // Legacy quick keys
    if (up == "W") { cozmo.driveWheels(100.0f, 100.0f); waitKeepAlive(450); cozmo.stopAll(); return; }
    if (up == "S") { cozmo.driveWheels(-100.0f, -100.0f); waitKeepAlive(450); cozmo.stopAll(); return; }
    if (up == "A") { cozmo.driveWheels(-80.0f, 80.0f); waitKeepAlive(350); cozmo.stopAll(); return; }
    if (up == "D") { cozmo.driveWheels(80.0f, -80.0f); waitKeepAlive(350); cozmo.stopAll(); return; }
    if (up == "U") { cozmo.setLiftHeight(88.0f); return; }
    if (up == "J") { cozmo.setLiftHeight(33.0f); return; }
    if (up == "I") { cozmo.setHeadAngle(0.55f); return; }
    if (up == "M") { cozmo.setHeadAngle(-0.25f); return; }

    Serial.print("[Serial] Unknown command: ");
    Serial.println(line);
}

void setup() {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 2500) {
        delay(10);
    }

    Serial.println("\n=============================================");
    Serial.println("   Arduino MKR1000 -> Anki Cozmo Controller  ");
    Serial.println("=============================================");

    if (WiFi.status() == WL_NO_SHIELD) {
        Serial.println("[ERROR] WiFi101 shield / WINC1500 not detected!");
        while (true) {
            digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
            delay(150);
        }
    }

    Serial.print("[WiFi101] Firmware Version: ");
    Serial.println(WiFi.firmwareVersion());

    cozmo.setImageChunkCallback(onCozmoImageChunk);
    loadSavedWifiOnBoot();
    printHelp();
    if (wifiSavedInFlash) {
        Serial.print("[WiFi] Direct-connecting to saved Cozmo '");
        Serial.print(cozmoSsid);
        Serial.println("'...");
        if (!connectToCozmo()) {
            Serial.println("[WiFi] Saved Cozmo not reachable yet — will retry automatically every 6s.");
        }
    } else if (scanNetworks(true)) {
        connectToCozmo();
    } else {
        Serial.println("[WiFi] Waiting for a Cozmo_* network to appear...");
    }
    lastReconnectMs = millis();
}

void loop() {
    cozmo.update();
    if (camFrameReady) {
        flushReadyCameraFrame();
    }

    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            if (serialBuf.length() > 0) {
                handleCommand(serialBuf);
                serialBuf = "";
            }
        } else if (serialBuf.length() < 120) {
            serialBuf += c;
        }
    }

    uint32_t now = millis();
    if (camActiveImageId != 0xFFFFFFFFu && (now - camLastChunkMs) > 600) {
        camActiveImageId = 0xFFFFFFFFu;
        camLastChunkId = -1;
        camFrameLen = 0;
    }
    if (driveActive) {
        if (now - driveWatchdogMs > 1200) {
            driveActive = false;
            activeLeftMmps = 0.0f;
            activeRightMmps = 0.0f;
            cozmo.stopAll();
        } else {
            cozmo.driveWheels(activeLeftMmps, activeRightMmps);
        }
    }

    static bool wasConnected = false;
    bool isConnNow = cozmo.isConnected();
    if (wasConnected && !isConnNow) {
        camActiveImageId = 0xFFFFFFFFu;
        camFrameReady = false;
        driveActive = false;
        printJsonTelemetry();
        lastJsonMs = now;
    }
    wasConnected = isConnNow;

    if (isConnNow) {
        digitalWrite(LED_BUILTIN, HIGH);
        if (camActiveImageId == 0xFFFFFFFFu && now - lastJsonMs >= 500) {
            lastJsonMs = now;
            printJsonTelemetry();
        }
    } else {
        if (now - lastBlinkMs >= 400) {
            lastBlinkMs = now;
            ledState = !ledState;
            digitalWrite(LED_BUILTIN, ledState ? HIGH : LOW);
        }
        if (now - lastJsonMs >= 2000) {
            lastJsonMs = now;
            printJsonTelemetry();
        }
        if (now - lastReconnectMs >= 6000) {
            lastReconnectMs = now;
            if (scanNetworks(true)) {
                connectToCozmo();
            }
        }
    }
}
