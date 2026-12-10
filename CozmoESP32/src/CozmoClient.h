/*
 * CozmoClient.h
 *
 * Arduino client for the original Anki Cozmo robot, for ESP32 boards
 * (tested target: NodeMCU-32S / ESP-WROOM-32).
 *
 * Usage:
 *   CozmoClient cozmo;
 *   cozmo.begin("Cozmo_434CE0", "your-password");
 *   cozmo.connect();
 *   cozmo.driveArcade(0.5, 0.0);  // forward at half speed
 *   cozmo.update();               // call every loop()
 *
 * The robot is a Wi-Fi access point. The ESP32 joins it, then talks UDP to 172.31.1.1:5551.
 */
#ifndef COZMO_CLIENT_H
#define COZMO_CLIENT_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <deque>
#include <vector>

#include "CozmoProtocol.h"
#include "CozmoDisplay.h"

class CozmoClient {
public:
    enum State : uint8_t {
        IDLE,          // not connected to Wi-Fi
        WIFI_READY,    // joined the robot's Wi-Fi network
        CONNECTING,    // reset sent, waiting for the robot's connect packet
        CONNECTED,     // session established, pings running
    };

    // Joins the robot's Wi-Fi network. Returns true when the ESP32 has an IP address.
    bool begin(const char* ssid, const char* password, uint32_t timeoutMs = 20000);

    // Uses an already-connected Wi-Fi STA interface (safe for WIFI_AP_STA hotspot mode).
    bool attachWiFi();

    // Starts the Cozmo session (reset / connect handshake). Blocks up to timeoutMs.
    bool connect(uint32_t timeoutMs = 10000);

    // Starts a non-blocking Cozmo session handshake. Call update() repeatedly until isConnected().
    bool startConnect();

    // Must be called often (every loop). Reads robot replies and sends pings.
    void update();

    // Returns true while the session is connected.
    bool isConnected() const { return state_ == CONNECTED; }

    // Current state (IDLE, WIFI_READY, CONNECTING, CONNECTED).
    State state() const { return state_; }

    // Drive wheels directly. Speeds are in mm/s (the robot's maximum is about 200 mm/s).
    void driveWheels(float leftMmps, float rightMmps);

    // Arcade-style drive. throttle: -1 (full reverse) .. 1 (full forward).
    // steering: -1 (full right) .. 1 (full left). See CozmoProtocol.h.
    void driveArcade(float throttle, float steering);

    // Lift (the "arm"). radPerSec > 0 raises the arm, < 0 lowers it, 0 stops it.
    void moveLift(float radPerSec);

    // Set lift to specific absolute height in mm (min ~32 mm, max ~92 mm).
    void setLiftHeight(float heightMm, float maxSpeed = 3.0f, float accel = 20.0f, float duration = 0.0f);

    // Head (tilt). radPerSec > 0 tilts head up, < 0 tilts down, 0 stops it.
    void moveHead(float radPerSec);

    // Set head to specific absolute angle in radians (min ~ -0.43 rad, max ~ +0.77 rad).
    void setHeadAngle(float angleRad, float maxSpeed = 10.0f, float accel = 10.0f, float duration = 0.0f);

    // Turn Cozmo's front headlight LED on or off.
    void setHeadLight(bool enable);

    // ---- Backpack LED Control (3 center RGB LEDs + 2 red-only side LEDs) ----
    void setBackpackLights(const cozmoproto::LightState& left,
                           const cozmoproto::LightState& front,
                           const cozmoproto::LightState& middle,
                           const cozmoproto::LightState& rear,
                           const cozmoproto::LightState& right);
    void setCenterBackpackLights(const cozmoproto::LightState& front,
                                 const cozmoproto::LightState& middle,
                                 const cozmoproto::LightState& rear);
    void setSideBackpackLights(const cozmoproto::LightState& left,
                               const cozmoproto::LightState& right);
    void setBackpackColor(uint8_t r, uint8_t g, uint8_t b, bool includeSides = false);
    void setBackpackRGB(uint8_t fr, uint8_t fg, uint8_t fb,
                        uint8_t mr, uint8_t mg, uint8_t mb,
                        uint8_t rr, uint8_t rg, uint8_t rb);
    void setBackpackPulse(uint8_t r, uint8_t g, uint8_t b,
                          uint8_t onFrames = 6, uint8_t offFrames = 6,
                          uint8_t transOn = 18, uint8_t transOff = 18,
                          bool includeSides = false);
    void setBackpackBlink(uint8_t r, uint8_t g, uint8_t b,
                          uint8_t onFrames = 8, uint8_t offFrames = 8,
                          bool includeSides = false);
    void setBackpackWave(uint8_t r, uint8_t g, uint8_t b);
    void setBackpackPolice();
    void setBackpackLightsOff();

    // ---- Light Cube & Charger BLE Connection + LED + Sensors (up to 5 slots by factoryId) ----
    static constexpr int MAX_CUBES = 5;
    struct CubeInfo {
        bool available = false;
        bool connected = false;
        uint32_t factoryId = 0;   // Unique hardware serial number
        uint8_t objectType = 0;   // 1=Paperclip, 2=Lamp, 3=Deli Slicer, 13=Charger Platform
        uint32_t objectId = 0;    // Cozmo BLE slot ID while connected
        int8_t rssi = 0;
        uint32_t lastSeenMs = 0;
        uint8_t batteryLevel = 0; // 0=unknown, 1=low, 2=normal (from 0xCE ObjectPowerLevel)
        bool moving = false;
        uint32_t tapCount = 0;
        uint32_t lastTapMs = 0;
        uint8_t upAxis = 7;       // 0..5 = -X,+X,-Y,+Y,-Z,+Z, 7=unknown
        bool accelStreaming = false;
        float accelX = 0.0f;
        float accelY = 0.0f;
        float accelZ = 0.0f;
    };

    void setAccessoryDiscovery(bool enable);
    const CubeInfo& cubeInfo(int slotNum) const;  // slotNum: 1..MAX_CUBES
    int availableCubeCount() const;
    int connectedCubeCount() const;
    bool connectCube(int slotNum);
    int connectAllCubes();
    bool disconnectCube(int slotNum);
    void disconnectAllCubes();
    bool streamCubeAccel(int slotNum, bool enable);
    bool setCubeLights(int slotNum, const cozmoproto::LightState states4[4],
                       uint8_t rotationPeriodFrames = 0);
    bool setCubeColor(int slotNum, uint8_t r, uint8_t g, uint8_t b);
    bool setCubePulse(int slotNum, uint8_t r, uint8_t g, uint8_t b);
    bool setCubeBlink(int slotNum, uint8_t r, uint8_t g, uint8_t b);
    bool setCubeSpin(int slotNum, uint8_t r, uint8_t g, uint8_t b,
                     uint8_t rotationPeriodFrames = 32);
    bool setCubeLightsOff(int slotNum);

    // ---- Hardware Path Tracking, Cliff Safety & NV RAM ----
    void enableStopOnCliff(bool enable);
    void turnInPlaceAtSpeed(float wheelSpeedMmps, float wheelAccelMmps2, int16_t direction);
    void clearPath();
    bool driveDistanceMm(float distMm, float speedMmps = 95.0f);
    bool turnAngleDeg(float deg, float speedRadPerSec = 2.0f);
    void requestCameraCalibration();
    void resetOrigin();

    // Enable or disable Cozmo's camera stream (QVGA 320x240 grayscale by default).
    void enableCamera(bool enable, bool color = false);
    bool cameraEnabled() const { return cameraEnabled_; }

    // Camera frame access (latest completed JPEGMinimizedGray payload from Cozmo).
    bool hasNewFrame() const { return newFrameReady_; }
    void consumeFrame() { newFrameReady_ = false; }
    const std::vector<uint8_t>& latestMiniGray() const { return latestMiniGray_; }
    uint32_t frameCount() const { return frameCount_; }
    int latestFrameWidth() const { return latestFrameWidth_; }
    int latestFrameHeight() const { return latestFrameHeight_; }

    // Robot telemetry parsed from RobotState (0xF0) & sensor commands.
    bool hasRobotState() const { return stateReceived_; }
    float poseX() const { return poseX_; }
    float poseY() const { return poseY_; }
    float poseZ() const { return poseZ_; }
    float poseAngleRad() const { return poseAngleRad_; }
    float posePitchRad() const { return posePitchRad_; }
    float lwheelSpeed() const { return lwheelSpeed_; }
    float rwheelSpeed() const { return rwheelSpeed_; }
    float headAngleRad() const { return headAngleRad_; }
    float liftHeightMm() const;
    float accelX() const { return accelX_; }
    float accelY() const { return accelY_; }
    float accelZ() const { return accelZ_; }
    float gyroX() const { return gyroX_; }
    float gyroY() const { return gyroY_; }
    float gyroZ() const { return gyroZ_; }
    float batteryVoltage() const { return batteryVoltage_; }
    uint32_t robotStatus() const { return robotStatus_; }
    uint16_t cliffRaw(int idx) const { return (idx >= 0 && idx < 4) ? cliffData_[idx] : 0; }
    uint16_t cliffMin() const;
    uint8_t currPathSegment() const { return currPathSegment_; }
    bool isMoving() const { return (robotStatus_ & cozmoproto::STATUS_IS_MOVING) != 0; }
    bool isCarryingBlock() const { return (robotStatus_ & cozmoproto::STATUS_IS_CARRYING_BLOCK) != 0; }
    bool isPickedUp() const { return (robotStatus_ & cozmoproto::STATUS_IS_PICKED_UP) != 0; }
    bool isFalling() const { return (robotStatus_ & cozmoproto::STATUS_IS_FALLING) != 0; }
    bool isPathing() const { return (robotStatus_ & cozmoproto::STATUS_IS_PATHING) != 0; }
    bool isOnCharger() const { return (robotStatus_ & cozmoproto::STATUS_IS_ON_CHARGER) != 0; }
    bool isCharging() const { return (robotStatus_ & cozmoproto::STATUS_IS_CHARGING) != 0; }
    bool isCliffDetected() const { return (robotStatus_ & cozmoproto::STATUS_CLIFF_DETECTED) != 0; }
    bool backpackButtonPressed() const { return buttonPressed_; }
    uint32_t backpackButtonPressCount() const { return buttonPressCount_; }
    uint32_t headSerial() const { return serialHead_; }
    uint32_t bodySerial() const { return serialBody_; }
    uint32_t bodyHwVersion() const { return bodyHwVersion_; }
    bool hasCameraCalib() const { return hasCamCalib_; }
    float camFocalX() const { return camFx_; }
    float camFocalY() const { return camFy_; }
    float camCenterX() const { return camCx_; }
    float camCenterY() const { return camCy_; }
    uint8_t lastPathEventType() const { return lastPathEventType_; }
    uint16_t lastPathEventId() const { return lastPathEventId_; }

    // Display an RLE-encoded image on Cozmo's 128x32 OLED screen.
    bool displayImage(const uint8_t* rleData, uint16_t rleLen);

    // Display a CozmoDisplay framebuffer on the robot's screen.
    bool displayImage(const CozmoDisplay& display);

    // Draw and display centered or positioned text on Cozmo's screen.
    bool showText(const char* text, int x = -1, int y = -1, uint8_t scale = 2);

    // Show a built-in expressive face (e.g. FACE_HAPPY, FACE_ANGRY, FACE_HEARTS).
    bool showFace(CozmoFace face);

    // Clear the OLED face screen.
    bool clearScreen();

    // Audio controls
    void setVolume(uint16_t level = 65535); // 0 (mute) to 65535 (max)
    uint16_t volume() const { return volume_; }
    bool playAudioFrame(const uint8_t* samples744);
    void playTone(float freqHz, uint32_t durationMs = 200, float amplitude = 1.0f);
    void playChirp(float startFreq, float endFreq, uint32_t durationMs = 250);
    void playBeep(uint32_t durationMs = 150);
    void playHelloVoice();

    // Send robot enable and calibration sequence.
    void enableRobot();

    // Stop wheels and lift immediately.
    void stopAll();

    // Stop the robot and end the session. Wi-Fi stays connected.
    void disconnect();

    // Diagnostics for telemetry and debugging.
    uint16_t inFlight() const { return tracker_.inFlight(); }
    uint16_t nextSeq() const { return tracker_.nextSeq(); }
    uint16_t lastRobotAck() const { return lastRobotAck_; }
    uint32_t rxFrames() const { return rxFrames_; }
    uint32_t retransmits() const { return retransmits_; }

    // Maximum wheel speed used by driveArcade(), in mm/s.
    static constexpr float MAX_WHEEL_MMPS = 200.0f;

private:
    struct PendingFrame {
        uint16_t firstSeq;
        uint16_t lastSeq;
        std::vector<uint8_t> data;
    };

    void sendReset();
    void sendPing();
    void sendEnable();
    void sendSetOrigin();
    void sendSyncTime();
    void sendEnableAnimationState();
    void sendOutputSilence();
    bool sendSilenceFrame();
    void sendRobotVolume(uint16_t volume);
    bool sendOutputAudio(const uint8_t* samples);
    void sendHeadLight(bool enable);
    void sendLiftHeight(float heightMm, float maxSpeed, float accel, float duration);
    void sendHeadAngle(float angleRad, float maxSpeed, float accel, float duration);
    void handleImageChunk(const cozmoproto::RobotFrame& rf);
    void sendDrive(float leftMmps, float rightMmps, bool force);
    void sendLift(float radPerSec, bool force);
    void sendHead(float radPerSec, bool force);
    void initializeRobot();
    bool sendFrame(const uint8_t* buf, size_t len);
    bool sendEngineFrame(uint16_t firstSeq, uint16_t lastSeq, const uint8_t* buf, size_t len);
    void pruneAckedFrames();
    void retransmitUnacked();
    void readRobotPackets();

    WiFiUDP udp_;
    cozmoproto::SendTracker tracker_;
    State state_ = IDLE;

    uint32_t lastPingMs_ = 0;
    uint32_t lastResetMs_ = 0;
    uint32_t lastRobotMs_ = 0;
    uint32_t lastAckAdvanceMs_ = 0;
    uint32_t lastResendMs_ = 0;
    uint32_t lastDriveMs_ = 0;
    uint32_t lastLiftMs_ = 0;
    uint32_t lastHeadMs_ = 0;
    uint32_t pingCounter_ = 0;
    uint32_t rxFrames_ = 0;
    uint32_t retransmits_ = 0;
    uint16_t lastRobotAck_ = cozmoproto::OOB_SEQ;
    std::deque<PendingFrame> unackedFrames_;

    // Last values sent, so we only resend on change or as a heartbeat.
    float lastLeft_ = 0.0f;
    float lastRight_ = 0.0f;
    float lastLift_ = 0.0f;
    float lastHead_ = 0.0f;
    bool driveSentOnce_ = false;
    bool liftSentOnce_ = false;
    bool headSentOnce_ = false;

    // Screen RLE image cache for audio-display synchronisation (PyCozmo b"\x3F\x3F" default)
    std::vector<uint8_t> currentRleData_;
    int32_t audioFramesPlayed_ = 0;
    uint16_t volume_ = 65535;

    // RobotState telemetry (0xF0) & extra sensors
    bool stateReceived_ = false;
    float poseX_ = 0.0f;
    float poseY_ = 0.0f;
    float poseZ_ = 0.0f;
    float poseAngleRad_ = 0.0f;
    float posePitchRad_ = 0.0f;
    float lwheelSpeed_ = 0.0f;
    float rwheelSpeed_ = 0.0f;
    float headAngleRad_ = 0.0f;
    float liftAngleRad_ = 0.0f;
    float accelX_ = 0.0f;
    float accelY_ = 0.0f;
    float accelZ_ = 0.0f;
    float gyroX_ = 0.0f;
    float gyroY_ = 0.0f;
    float gyroZ_ = 0.0f;
    float batteryVoltage_ = 0.0f;
    uint32_t robotStatus_ = 0;
    uint16_t cliffData_[4] = {0, 0, 0, 0};
    uint8_t currPathSegment_ = 0;

    bool buttonPressed_ = false;
    uint32_t buttonPressCount_ = 0;
    uint32_t serialHead_ = 0;
    uint32_t serialBody_ = 0;
    uint32_t bodyHwVersion_ = 0;
    bool hasCamCalib_ = false;
    float camFx_ = 296.7f;
    float camFy_ = 296.7f;
    float camCx_ = 160.0f;
    float camCy_ = 120.0f;
    uint16_t nextPathEventId_ = 1;
    uint16_t lastPathEventId_ = 0;
    uint8_t lastPathEventType_ = 2;

    // Camera stream reassembly (0xF2 ImageChunk)
    bool cameraEnabled_ = false;
    bool newFrameReady_ = false;
    uint32_t frameCount_ = 0;
    int latestFrameWidth_ = 320;
    int latestFrameHeight_ = 240;
    uint32_t partialImageId_ = 0;
    bool partialActive_ = false;
    int16_t partialLastChunk_ = -1;
    uint8_t partialEncoding_ = 0;
    uint8_t partialResolution_ = 4;
    std::vector<uint8_t> partialData_;
    std::vector<uint8_t> latestMiniGray_;

    // Light Cubes tracked by unique factoryId (supports multiple cubes even of the same symbol)
    CubeInfo cubes_[MAX_CUBES];
    static const CubeInfo kEmptyCubeInfo_;
};

#endif  // COZMO_CLIENT_H
