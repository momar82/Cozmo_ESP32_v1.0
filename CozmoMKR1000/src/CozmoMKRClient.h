/*
 * CozmoMKRClient.h
 *
 * Arduino MKR1000 (SAMD21 + ATWINC1500 / WiFi101) client for the original Anki Cozmo robot.
 * Ported from Cozmo_ESP32_v1.0/CozmoESP32/src/CozmoClient.h for WiFi101 and 32 KB SRAM.
 *
 * The robot is a Wi-Fi access point. The MKR1000 joins it over WiFi101,
 * then talks UDP to 172.31.1.1:5551.
 */
#ifndef COZMO_MKR_CLIENT_H
#define COZMO_MKR_CLIENT_H

#include <Arduino.h>
#include <SPI.h>

// Portable Arduino Wi-Fi backend selector:
//   Default (no macro)     -> WiFi101 (Arduino MKR1000, MKR Zero + WiFi101, Zero/Due + WiFi101, Feather M0 WiFi)
//   COZMO_USE_WIFININA     -> WiFiNINA (Arduino MKR WiFi 1010, Nano 33 IoT, UNO WiFi Rev2, Nano RP2040 Connect)
//   COZMO_USE_WIFIS3       -> WiFiS3 (Arduino UNO R4 WiFi)
//   COZMO_USE_WIFI_GENERIC -> WiFi.h (ESP32, ESP32-S3, Arduino Nano ESP32, Raspberry Pi Pico W)
#if defined(COZMO_USE_WIFININA)
  #include <WiFiNINA.h>
  #include <WiFiUdp.h>
#elif defined(COZMO_USE_WIFIS3)
  #include <WiFiS3.h>
  #include <WiFiUdp.h>
#elif defined(COZMO_USE_WIFI_GENERIC)
  #include <WiFi.h>
  #include <WiFiUdp.h>
#else
  #define COZMO_USE_WIFI101 1
  #include <WiFi101.h>
  #include <WiFiUdp.h>
#endif

// SAMD Arduino.h defines min/max macros that collide with C++ STL headers.
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif
#include <deque>
#include <vector>

#include "CozmoProtocol.h"
#include "CozmoDisplay.h"

class CozmoMKRClient {
public:
    enum State : uint8_t {
        IDLE,          // not connected to Wi-Fi
        WIFI_READY,    // joined the robot's Wi-Fi network
        CONNECTING,    // reset sent, waiting for the robot's connect packet
        CONNECTED,     // session established, pings running
    };

    // Joins the robot's Wi-Fi network using WiFi101. Returns true when connected.
    bool begin(const char* ssid, const char* password, uint32_t timeoutMs = 15000);

    // Starts the Cozmo session (reset / connect handshake). Blocks up to timeoutMs.
    bool connect(uint32_t timeoutMs = 10000);

    // Starts a non-blocking Cozmo session handshake. Call update() repeatedly until isConnected().
    bool startConnect();

    // Must be called often (every loop). Reads robot replies and sends pings.
    void update();

    bool isConnected() const { return state_ == CONNECTED; }
    State state() const { return state_; }

    // Motors
    void driveWheels(float leftMmps, float rightMmps);
    void driveArcade(float throttle, float steering);
    void moveLift(float radPerSec);
    void setLiftHeight(float heightMm, float maxSpeed = 3.0f, float accel = 20.0f, float duration = 0.0f);
    void moveHead(float radPerSec);
    void setHeadAngle(float angleRad, float maxSpeed = 10.0f, float accel = 10.0f, float duration = 0.0f);
    void setHeadLight(bool enable);

    // Backpack LEDs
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

    // Light Cube BLE Connection + LEDs + Sensors
    static constexpr int MAX_CUBES = 5;
    struct CubeInfo {
        bool available = false;
        bool connected = false;
        uint32_t factoryId = 0;
        uint8_t objectType = 0;
        uint32_t objectId = 0;
        int8_t rssi = 0;
        uint32_t lastSeenMs = 0;
        uint8_t batteryLevel = 0;
        bool moving = false;
        uint32_t moveCount = 0;
        uint32_t lastMoveMs = 0;
        uint32_t tapCount = 0;
        uint32_t lastTapMs = 0;
        uint8_t upAxis = 7;
        bool accelStreaming = false;
        float accelX = 0.0f;
        float accelY = 0.0f;
        float accelZ = 0.0f;
    };

    void setAccessoryDiscovery(bool enable);
    const CubeInfo& cubeInfo(int slotNum) const;
    int availableCubeCount() const;
    int connectedCubeCount() const;
    bool connectCube(int slotNum);
    int connectAllCubes();
    bool disconnectCube(int slotNum);
    void disconnectAllCubes();
    bool setCubeLights(int slotNum, const cozmoproto::LightState states4[4],
                       uint8_t rotationPeriodFrames = 0);
    bool setCubeColor(int slotNum, uint8_t r, uint8_t g, uint8_t b);
    bool setCubePulse(int slotNum, uint8_t r, uint8_t g, uint8_t b);
    bool setCubeBlink(int slotNum, uint8_t r, uint8_t g, uint8_t b);
    bool setCubeSpin(int slotNum, uint8_t r, uint8_t g, uint8_t b,
                     uint8_t rotationPeriodFrames = 32);
    bool setCubeLightsOff(int slotNum);

    // On-board Cozmo camera (zero-RAM chunk streaming callback)
    typedef void (*ImageChunkCallback)(uint32_t imageId, uint8_t encoding, uint8_t resolution,
                                       uint8_t chunkCount, uint8_t chunkId,
                                       const uint8_t* data, uint16_t len);
    void setImageChunkCallback(ImageChunkCallback cb) { imageChunkCb_ = cb; }
    void enableCamera(bool enable, bool color = false, uint8_t resolution = 3);
    bool cameraEnabled() const { return cameraEnabled_; }
    uint32_t camChunksRx() const { return camChunksRx_; }

    // Path tracking & cliff safety
    void enableStopOnCliff(bool enable);
    void turnInPlaceAtSpeed(float wheelSpeedMmps, float wheelAccelMmps2, int16_t direction);
    void clearPath();
    bool driveDistanceMm(float distMm, float speedMmps = 95.0f);
    bool turnAngleDeg(float deg, float speedRadPerSec = 2.0f);
    void resetOrigin();

    // Telemetry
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

    // OLED Display (128x32)
    bool displayImage(const uint8_t* rleData, uint16_t rleLen);
    bool displayImage(const CozmoDisplay& display);
    bool showText(const char* text, int x = -1, int y = -1, uint8_t scale = 2);
    bool showFace(CozmoFace face);
    bool clearScreen();

    // Speaker Audio
    void setVolume(uint16_t level = 65535);
    uint16_t volume() const { return volume_; }
    bool playAudioFrame(const uint8_t* samples744);
    void playTone(float freqHz, uint32_t durationMs = 200, float amplitude = 1.0f);
    void playChirp(float startFreq, float endFreq, uint32_t durationMs = 250);
    void playBeep(uint32_t durationMs = 150);
    void playHelloVoice();

    // Session control
    void enableRobot();
    void stopAll();
    void disconnect();

    // Diagnostics
    uint16_t inFlight() const { return tracker_.inFlight(); }
    uint16_t nextSeq() const { return tracker_.nextSeq(); }
    uint16_t lastRobotAck() const { return lastRobotAck_; }
    uint32_t rxFrames() const { return rxFrames_; }
    uint32_t retransmits() const { return retransmits_; }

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

    float lastLeft_ = 0.0f;
    float lastRight_ = 0.0f;
    float lastLift_ = 0.0f;
    float lastHead_ = 0.0f;
    bool driveSentOnce_ = false;
    bool liftSentOnce_ = false;
    bool headSentOnce_ = false;

    std::vector<uint8_t> currentRleData_;
    int32_t audioFramesPlayed_ = 0;
    uint16_t volume_ = 65535;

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

    bool buttonPressed_ = false;
    uint32_t buttonPressCount_ = 0;
    uint16_t nextPathEventId_ = 1;

    bool cameraEnabled_ = false;
    uint32_t camChunksRx_ = 0;
    ImageChunkCallback imageChunkCb_ = nullptr;

    CubeInfo cubes_[MAX_CUBES];
    static const CubeInfo kEmptyCubeInfo_;
};

#endif  // COZMO_MKR_CLIENT_H
