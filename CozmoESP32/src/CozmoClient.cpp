/*
 * CozmoClient.cpp
 *
 * Arduino / ESP32 implementation of CozmoClient. Protocol details live in CozmoProtocol.cpp.
 */
#include "CozmoClient.h"
#include "CozmoAudioData.h"
#include <math.h>
#include <lwip/netif.h>

namespace {

// The robot always uses this address as its UDP server.
const IPAddress ROBOT_IP(172, 31, 1, 1);

// Pings are sent every 500 ms. The robot disconnects after 5 s without them.
constexpr uint32_t PING_INTERVAL_MS = 500;

// If the robot sends nothing for this long, treat the session as lost.
constexpr uint32_t ROBOT_TIMEOUT_MS = 3000;

// Commands are resent at this interval while moving, and slower when idle.
constexpr uint32_t HEARTBEAT_MS = 100;
constexpr uint32_t IDLE_HEARTBEAT_MS = 500;

// Retransmit unacknowledged command frames after this interval (matches PyCozmo's ACK_TIMEOUT).
constexpr uint32_t RESEND_INTERVAL_MS = 150;

// If the robot stops acknowledging our sequence window for this long, reset the session.
constexpr uint32_t WINDOW_STALL_TIMEOUT_MS = 4000;

// Largest robot frame we accept (camera chunks can be ~1050-1200 bytes).
constexpr size_t RX_BUFFER_SIZE = 1500;

// Cozmo's ESP8266 DHCP server advertises MTU=576 (Option 26). ESP32's lwIP honors it
// and IPv4-fragments any UDP packet > 548 bytes (including 762-byte OutputAudio frames
// and large DisplayImage frames), which Cozmo's ESP8266 silently drops.
// Restoring the STA netif MTU to 1500 allows unfragmented Cozmo frames (<= 1051 B).
void ensureStaMtu() {
    for (struct netif* n = netif_list; n != nullptr; n = n->next) {
        if (n->name[0] == 's' && n->name[1] == 't' && n->mtu < 1500) {
            n->mtu = 1500;
        }
    }
}

}  // namespace

const CozmoClient::CubeInfo CozmoClient::kEmptyCubeInfo_{};

bool CozmoClient::begin(const char* ssid, const char* password, uint32_t timeoutMs) {
    WiFi.mode(WIFI_STA);
    // Turn off Wi-Fi power saving so UDP replies are not delayed.
    WiFi.setSleep(false);
    WiFi.begin(ssid, password);

    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (millis() - start > timeoutMs) {
            state_ = IDLE;
            return false;
        }
        delay(200);
    }

    // Local UDP port for replies from the robot.
    ensureStaMtu();
    udp_.stop();
    udp_.begin(cozmoproto::ROBOT_PORT);
    state_ = WIFI_READY;
    return true;
}

bool CozmoClient::attachWiFi() {
    if (WiFi.status() != WL_CONNECTED) {
        state_ = IDLE;
        return false;
    }
    WiFi.setSleep(false);
    ensureStaMtu();
    udp_.stop();
    udp_.begin(cozmoproto::ROBOT_PORT);
    state_ = WIFI_READY;
    return true;
}

bool CozmoClient::startConnect() {
    if (state_ == IDLE) {
        return false;
    }
    ensureStaMtu();
    tracker_.reset();
    unackedFrames_.clear();
    pingCounter_ = 0;
    rxFrames_ = 0;
    retransmits_ = 0;
    lastRobotAck_ = cozmoproto::OOB_SEQ;
    driveSentOnce_ = false;
    liftSentOnce_ = false;
    headSentOnce_ = false;
    cameraEnabled_ = false;
    newFrameReady_ = false;
    partialActive_ = false;
    partialLastChunk_ = -1;
    partialData_.clear();
    for (int i = 0; i < MAX_CUBES; i++) {
        cubes_[i] = CubeInfo{};
    }
    uint32_t now = millis();
    lastRobotMs_ = now;
    lastResetMs_ = now;
    lastAckAdvanceMs_ = now;
    lastResendMs_ = now;
    state_ = CONNECTING;
    sendReset();
    return true;
}

bool CozmoClient::connect(uint32_t timeoutMs) {
    if (!startConnect()) {
        return false;
    }

    uint32_t start = millis();
    while (millis() - start < timeoutMs) {
        // Wait up to 250 ms for the robot's answer before sending another reset.
        uint32_t resetSent = millis();
        while (millis() - resetSent < 250) {
            readRobotPackets();
            if (state_ == CONNECTED) {
                return true;
            }
            delay(5);
        }
        sendReset();
        lastResetMs_ = millis();
    }

    state_ = WIFI_READY;
    return false;
}

void CozmoClient::update() {
    if (WiFi.status() != WL_CONNECTED) {
        state_ = IDLE;
        return;
    }

    readRobotPackets();

    uint32_t now = millis();

    if (state_ == CONNECTING) {
        if (now - lastResetMs_ >= 250) {
            sendReset();
            lastResetMs_ = now;
        }
        return;
    }

    if (state_ != CONNECTED) {
        return;
    }

    if (now - lastPingMs_ >= PING_INTERVAL_MS) {
        sendPing();
        lastPingMs_ = now;
    }

    // Retransmit unacknowledged command frames so a single dropped UDP packet never freezes Cozmo.
    if (!unackedFrames_.empty()) {
        if (now - lastResendMs_ >= RESEND_INTERVAL_MS) {
            retransmitUnacked();
            lastResendMs_ = now;
        }
        if (now - lastAckAdvanceMs_ > WINDOW_STALL_TIMEOUT_MS) {
            unackedFrames_.clear();
            state_ = WIFI_READY;
            return;
        }
    }

    // Silence from the robot means the session is gone.
    if (now - lastRobotMs_ > ROBOT_TIMEOUT_MS) {
        unackedFrames_.clear();
        state_ = WIFI_READY;
    }
}

void CozmoClient::readRobotPackets() {
    int size;
    while ((size = udp_.parsePacket()) > 0) {
        if (udp_.remoteIP() != ROBOT_IP) {
            // Ignore anything that is not from the robot.
            udp_.flush();
            continue;
        }

        uint8_t buf[RX_BUFFER_SIZE];
        size_t len = udp_.read(buf, sizeof(buf));

        cozmoproto::RobotFrame rf;
        if (!cozmoproto::decodeRobotFrame(buf, len, rf)) {
            continue;
        }

        uint32_t now = millis();
        lastRobotMs_ = now;
        rxFrames_++;
        if (rf.ack < cozmoproto::MAX_SEQ) {
            lastRobotAck_ = rf.ack;
        }

        uint16_t prevInFlight = tracker_.inFlight();
        tracker_.onRobotFrame(rf);
        if (tracker_.inFlight() < prevInFlight) {
            lastAckAdvanceMs_ = now;
            pruneAckedFrames();
        }

        if (rf.animStateSeen) {
            audioFramesPlayed_ = rf.audioFramesPlayed;
        }

        if (rf.stateSeen) {
            stateReceived_ = true;
            poseX_ = rf.poseX;
            poseY_ = rf.poseY;
            poseZ_ = rf.poseZ;
            poseAngleRad_ = rf.poseAngleRad;
            posePitchRad_ = rf.posePitchRad;
            lwheelSpeed_ = rf.lwheelSpeed;
            rwheelSpeed_ = rf.rwheelSpeed;
            headAngleRad_ = rf.headAngleRad;
            liftAngleRad_ = rf.liftAngleRad;
            accelX_ = rf.accelX;
            accelY_ = rf.accelY;
            accelZ_ = rf.accelZ;
            gyroX_ = rf.gyroX;
            gyroY_ = rf.gyroY;
            gyroZ_ = rf.gyroZ;
            batteryVoltage_ = rf.batteryVoltage;
            robotStatus_ = rf.robotStatus;
            for (int i = 0; i < 4; i++) cliffData_[i] = rf.cliffData[i];
            currPathSegment_ = rf.currPathSegment;
        }

        if (rf.imageChunkSeen) {
            handleImageChunk(rf);
        }

        auto isSupportedAccessory = [](int32_t t) {
            return (t >= 1 && t <= 3) || (t == cozmoproto::OBJ_TYPE_CHARGER);
        };

        if (rf.objectAvailableSeen && isSupportedAccessory(rf.availObjectType) &&
            rf.availFactoryId != 0) {
            int slot = -1;
            for (int i = 0; i < MAX_CUBES; i++) {
                if (cubes_[i].factoryId == rf.availFactoryId) {
                    slot = i;
                    break;
                }
            }
            if (slot < 0) {
                for (int i = 0; i < MAX_CUBES; i++) {
                    if (!cubes_[i].available && !cubes_[i].connected) {
                        slot = i;
                        break;
                    }
                }
            }
            if (slot >= 0) {
                CubeInfo& c = cubes_[slot];
                c.available = true;
                c.factoryId = rf.availFactoryId;
                c.objectType = static_cast<uint8_t>(rf.availObjectType);
                c.rssi = rf.availRssi;
                c.lastSeenMs = now;
            }
        }

        if (rf.objectConnSeen && isSupportedAccessory(rf.connObjectType)) {
            int slot = -1;
            if (rf.connFactoryId != 0) {
                for (int i = 0; i < MAX_CUBES; i++) {
                    if (cubes_[i].factoryId == rf.connFactoryId) {
                        slot = i;
                        break;
                    }
                }
            }
            if (slot < 0 && rf.connObjectId < static_cast<uint32_t>(MAX_CUBES)) {
                slot = static_cast<int>(rf.connObjectId);
            }
            if (slot >= 0) {
                CubeInfo& c = cubes_[slot];
                c.available = true;
                c.connected = rf.connConnected;
                if (rf.connFactoryId != 0) c.factoryId = rf.connFactoryId;
                c.objectType = static_cast<uint8_t>(rf.connObjectType);
                c.objectId = rf.connConnected ? rf.connObjectId : 0;
                if (!rf.connConnected) {
                    c.moving = false;
                    c.accelStreaming = false;
                }
                c.lastSeenMs = now;
            }
        }

        auto findByObjId = [&](uint32_t objId) -> CubeInfo* {
            for (int i = 0; i < MAX_CUBES; i++) {
                if (cubes_[i].connected && cubes_[i].objectId == objId) return &cubes_[i];
            }
            return nullptr;
        };

        if (rf.objectPowerSeen) {
            if (CubeInfo* c = findByObjId(rf.powerObjectId)) {
                c->batteryLevel = rf.powerBatteryLevel;
            }
        }
        if (rf.objectMovedSeen) {
            if (CubeInfo* c = findByObjId(rf.movedObjectId)) c->moving = true;
        }
        if (rf.objectStoppedSeen) {
            if (CubeInfo* c = findByObjId(rf.stoppedObjectId)) c->moving = false;
        }
        if (rf.objectTappedSeen) {
            if (CubeInfo* c = findByObjId(rf.tappedObjectId)) {
                c->tapCount += (rf.tappedCount > 0 ? rf.tappedCount : 1);
                c->lastTapMs = now;
            }
        }
        if (rf.objectUpAxisSeen) {
            if (CubeInfo* c = findByObjId(rf.upAxisObjectId)) c->upAxis = rf.upAxisValue;
        }
        if (rf.objectAccelSeen) {
            if (CubeInfo* c = findByObjId(rf.accelObjectId)) {
                c->accelX = rf.objAccelX;
                c->accelY = rf.objAccelY;
                c->accelZ = rf.objAccelZ;
            }
        }
        if (rf.buttonSeen) {
            if (rf.buttonPressed && !buttonPressed_) buttonPressCount_++;
            buttonPressed_ = rf.buttonPressed;
        }
        if (rf.delocalizedSeen && state_ == CONNECTED) {
            sendSetOrigin();
        }
        if (rf.pathEventSeen) {
            lastPathEventId_ = rf.pathEventId;
            lastPathEventType_ = rf.pathEventType;
        }
        if (rf.hwInfoSeen) {
            serialHead_ = rf.serialHead;
        }
        if (rf.bodyInfoSeen) {
            serialBody_ = rf.serialBody;
            bodyHwVersion_ = rf.bodyHwVersion;
        }
        if (rf.nvResultSeen && rf.nvTag == cozmoproto::NV_TAG_CAMERA_CALIB &&
            rf.nvResult == 0 && rf.nvData && rf.nvDataLen >= 20) {
            // CameraCalibration payload: uint16 nrows, uint16 ncols, float fx, fy, cx, cy
            auto rdF = [](const uint8_t* p) {
                uint32_t u = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                             (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
                float f = 0.0f;
                memcpy(&f, &u, sizeof(f));
                return f;
            };
            float fx = rdF(rf.nvData + 4);
            float fy = rdF(rf.nvData + 8);
            float cx = rdF(rf.nvData + 12);
            float cy = rdF(rf.nvData + 16);
            if (fx > 50.0f && fx < 1000.0f && fy > 50.0f && fy < 1000.0f) {
                camFx_ = fx; camFy_ = fy; camCx_ = cx; camCy_ = cy;
                hasCamCalib_ = true;
            }
        }

        if (rf.connectSeen && state_ == CONNECTING) {
            state_ = CONNECTED;
            lastPingMs_ = 0;  // send a ping straight away
            lastAckAdvanceMs_ = now;
            lastResendMs_ = now;
            initializeRobot();
        }
    }
}

bool CozmoClient::sendFrame(const uint8_t* buf, size_t len) {
    if (len > 540) {
        ensureStaMtu();
    }
    if (!udp_.beginPacket(ROBOT_IP, cozmoproto::ROBOT_PORT)) {
        return false;
    }
    udp_.write(buf, len);
    return udp_.endPacket() == 1;
}

bool CozmoClient::sendEngineFrame(uint16_t firstSeq, uint16_t lastSeq, const uint8_t* buf, size_t len) {
    if (unackedFrames_.empty()) {
        uint32_t now = millis();
        lastAckAdvanceMs_ = now;
        lastResendMs_ = now;
    }
    if (unackedFrames_.size() < cozmoproto::SEND_WINDOW_SIZE) {
        PendingFrame pf;
        pf.firstSeq = firstSeq;
        pf.lastSeq = lastSeq;
        pf.data.assign(buf, buf + len);
        unackedFrames_.push_back(std::move(pf));
    }
    return sendFrame(buf, len);
}

void CozmoClient::pruneAckedFrames() {
    uint16_t inFlight = tracker_.inFlight();
    if (inFlight == 0) {
        unackedFrames_.clear();
        return;
    }
    uint16_t expectedAck = static_cast<uint16_t>(
        (static_cast<uint32_t>(tracker_.nextSeq()) + cozmoproto::MAX_SEQ - inFlight) % cozmoproto::MAX_SEQ);
    while (!unackedFrames_.empty()) {
        uint16_t dist = static_cast<uint16_t>(
            (static_cast<uint32_t>(unackedFrames_.front().lastSeq) + cozmoproto::MAX_SEQ - expectedAck) % cozmoproto::MAX_SEQ);
        if (dist >= inFlight) {
            unackedFrames_.pop_front();
        } else {
            break;
        }
    }
}

void CozmoClient::retransmitUnacked() {
    uint16_t ackVal = static_cast<uint16_t>(tracker_.lastAckFromRobot() + 1);
    size_t count = 0;
    for (PendingFrame& pf : unackedFrames_) {
        if (pf.data.size() >= cozmoproto::FRAME_HEADER_SIZE) {
            pf.data[12] = static_cast<uint8_t>(ackVal & 0xFF);
            pf.data[13] = static_cast<uint8_t>((ackVal >> 8) & 0xFF);
            sendFrame(pf.data.data(), pf.data.size());
            retransmits_++;
        }
        if (++count >= 6) {
            break;
        }
    }
}

void CozmoClient::sendReset() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    size_t n = cozmoproto::encodeReset(buf);
    sendFrame(buf, n);
}

void CozmoClient::sendPing() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    // The ping time is only used for round-trip measurement, so milliseconds are enough.
    size_t n = cozmoproto::encodePing(buf, static_cast<double>(millis()), pingCounter_++,
                                 tracker_.lastAckFromRobot());
    sendFrame(buf, n);
}

void CozmoClient::sendEnable() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeEnable(buf, seq, tracker_.lastAckFromRobot());
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendSetOrigin() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSetOrigin(buf, seq, tracker_.lastAckFromRobot());
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendSyncTime() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSyncTime(buf, seq, tracker_.lastAckFromRobot(), 0);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendHeadLight(bool enable) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSetHeadLight(buf, seq, tracker_.lastAckFromRobot(), enable);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendEnableAnimationState() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeEnableAnimationState(buf, seq, tracker_.lastAckFromRobot());
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendOutputSilence() {
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeOutputSilence(buf, seq, tracker_.lastAckFromRobot());
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendLiftHeight(float heightMm, float maxSpeed, float accel, float duration) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSetLiftHeight(buf, seq, tracker_.lastAckFromRobot(),
                                               heightMm, maxSpeed, accel, duration);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::sendHeadAngle(float angleRad, float maxSpeed, float accel, float duration) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSetHeadAngle(buf, seq, tracker_.lastAckFromRobot(),
                                              angleRad, maxSpeed, accel, duration);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::enableCamera(bool enable, bool color) {
    if (state_ != CONNECTED) return;
    cameraEnabled_ = enable;
    if (!enable) {
        partialActive_ = false;
        partialData_.clear();
    }
    uint8_t buf[cozmoproto::kMaxFrameSize];
    if (tracker_.canSend()) {
        uint16_t seq1 = tracker_.take();
        size_t n1 = cozmoproto::encodeEnableCamera(buf, seq1, tracker_.lastAckFromRobot(),
                                                   enable ? 1 : 0, 4 /* QVGA 320x240 */);
        sendEngineFrame(seq1, seq1, buf, n1);
    }
    if (tracker_.canSend()) {
        uint16_t seq2 = tracker_.take();
        size_t n2 = cozmoproto::encodeEnableColorImages(buf, seq2, tracker_.lastAckFromRobot(), color);
        sendEngineFrame(seq2, seq2, buf, n2);
    }
}

float CozmoClient::liftHeightMm() const {
    return sinf(liftAngleRad_) * 66.0f + 45.0f;
}

uint16_t CozmoClient::cliffMin() const {
    uint16_t m = cliffData_[0];
    for (int i = 1; i < 4; i++) {
        if (cliffData_[i] < m) m = cliffData_[i];
    }
    return m;
}

void CozmoClient::handleImageChunk(const cozmoproto::RobotFrame& rf) {
    if (!rf.chunkData || rf.chunkDataLen == 0) return;

    if (rf.chunkId == 0) {
        partialActive_ = true;
        partialImageId_ = rf.imageId;
        partialEncoding_ = rf.imageEncoding;
        partialResolution_ = rf.imageResolution;
        partialLastChunk_ = -1;
        partialData_.clear();
        if (partialData_.capacity() < 12288) {
            partialData_.reserve(12288);
        }
    }

    if (!partialActive_) return;
    if (rf.imageId != partialImageId_ || rf.chunkId != partialLastChunk_ + 1) {
        partialActive_ = false;
        partialData_.clear();
        return;
    }

    // Cap single frame size at 28 KB to protect ESP32 RAM
    if (partialData_.size() + rf.chunkDataLen > 28672) {
        partialActive_ = false;
        partialData_.clear();
        return;
    }

    partialData_.insert(partialData_.end(), rf.chunkData, rf.chunkData + rf.chunkDataLen);
    partialLastChunk_ = rf.chunkId;

    if (rf.imageChunkCount > 0 && rf.chunkId + 1 == rf.imageChunkCount) {
        // Completed frame (encoding 8 = JPEGMinimizedGray)
        if (partialEncoding_ == 8 && partialData_.size() >= 2 && partialData_[0] == 0) {
            latestMiniGray_.swap(partialData_);
            switch (partialResolution_) {
                case 2: latestFrameWidth_ = 80;  latestFrameHeight_ = 60;  break;
                case 3: latestFrameWidth_ = 160; latestFrameHeight_ = 120; break;
                case 5: latestFrameWidth_ = 400; latestFrameHeight_ = 296; break;
                default: latestFrameWidth_ = 320; latestFrameHeight_ = 240; break;
            }
            frameCount_++;
            newFrameReady_ = true;
        }
        partialActive_ = false;
        partialData_.clear();
    }
}

void CozmoClient::initializeRobot() {
    // Send initialization sequence reverse-engineered from Anki Cozmo engine / PyCozmo:
    // 1. Enable (0x25) - sent twice to power up internal motor drivers & body board
    sendEnable();
    delay(20);
    sendEnable();
    delay(80);
    readRobotPackets();
    // 2. SetOrigin (0x45) - set coordinate frame origin
    sendSetOrigin();
    delay(20);
    // 3. SyncTime (0x4B) - timestamp sync, unlocks motor commands and telemetry
    sendSyncTime();
    delay(20);
    // 4. EnableAnimationState (0x9F) - enables screen display and animation pipeline
    sendEnableAnimationState();
    delay(20);
    // 5. OutputSilence + Blank Display - clocks the audio/display hardware pipeline
    currentRleData_ = {0x3F, 0x3F};
    sendSilenceFrame();
    delay(20);
    // 6. Set initial volume (0x64) - defaults to MAX 65535 (100% volume)
    sendRobotVolume(volume_);
    delay(20);
    // 7. Turn ON headlight (0x0B) - visual indicator that robot is active
    sendHeadLight(true);
    readRobotPackets();
}

void CozmoClient::setHeadLight(bool enable) {
    sendHeadLight(enable);
}

void CozmoClient::setCenterBackpackLights(const cozmoproto::LightState& front,
                                          const cozmoproto::LightState& middle,
                                          const cozmoproto::LightState& rear) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeLightStateCenter(buf, seq, tracker_.lastAckFromRobot(),
                                                  front, middle, rear);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::setSideBackpackLights(const cozmoproto::LightState& left,
                                        const cozmoproto::LightState& right) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeLightStateSide(buf, seq, tracker_.lastAckFromRobot(),
                                                left, right);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::setBackpackLights(const cozmoproto::LightState& left,
                                    const cozmoproto::LightState& front,
                                    const cozmoproto::LightState& middle,
                                    const cozmoproto::LightState& rear,
                                    const cozmoproto::LightState& right) {
    if (state_ != CONNECTED) return;
    if (tracker_.inFlight() + 2 > cozmoproto::SEND_WINDOW_SIZE) return;
    setCenterBackpackLights(front, middle, rear);
    setSideBackpackLights(left, right);
}

void CozmoClient::setBackpackColor(uint8_t r, uint8_t g, uint8_t b, bool includeSides) {
    cozmoproto::LightState center = cozmoproto::makeSolidLight(r, g, b);
    uint8_t sideRed = includeSides ? (r > g ? (r > b ? r : b) : (g > b ? g : b)) : 0;
    cozmoproto::LightState side = cozmoproto::makeSolidLight(sideRed, 0, 0);
    setBackpackLights(side, center, center, center, side);
}

void CozmoClient::setBackpackRGB(uint8_t fr, uint8_t fg, uint8_t fb,
                                 uint8_t mr, uint8_t mg, uint8_t mb,
                                 uint8_t rr, uint8_t rg, uint8_t rb) {
    setCenterBackpackLights(cozmoproto::makeSolidLight(fr, fg, fb),
                            cozmoproto::makeSolidLight(mr, mg, mb),
                            cozmoproto::makeSolidLight(rr, rg, rb));
}

void CozmoClient::setBackpackPulse(uint8_t r, uint8_t g, uint8_t b,
                                   uint8_t onFrames, uint8_t offFrames,
                                   uint8_t transOn, uint8_t transOff,
                                   bool includeSides) {
    cozmoproto::LightState center = cozmoproto::makePulseLight(r, g, b, onFrames, offFrames, transOn, transOff);
    cozmoproto::LightState side{};
    if (includeSides) {
        uint8_t sideRed = (r > g ? (r > b ? r : b) : (g > b ? g : b));
        side = cozmoproto::makePulseLight(sideRed, 0, 0, onFrames, offFrames, transOn, transOff);
    }
    setBackpackLights(side, center, center, center, side);
}

void CozmoClient::setBackpackBlink(uint8_t r, uint8_t g, uint8_t b,
                                   uint8_t onFrames, uint8_t offFrames,
                                   bool includeSides) {
    cozmoproto::LightState center = cozmoproto::makePulseLight(r, g, b, onFrames, offFrames, 0, 0);
    cozmoproto::LightState side{};
    if (includeSides) {
        uint8_t sideRed = (r > g ? (r > b ? r : b) : (g > b ? g : b));
        side = cozmoproto::makePulseLight(sideRed, 0, 0, onFrames, offFrames, 0, 0);
    }
    setBackpackLights(side, center, center, center, side);
}

void CozmoClient::setBackpackWave(uint8_t r, uint8_t g, uint8_t b) {
    // Hardware staggered breathing wave across Front -> Middle -> Rear (30 fps)
    cozmoproto::LightState f = cozmoproto::makePulseLight(r, g, b, 4, 14, 10, 10, 0);
    cozmoproto::LightState m = cozmoproto::makePulseLight(r, g, b, 4, 14, 10, 10, 12);
    cozmoproto::LightState rr = cozmoproto::makePulseLight(r, g, b, 4, 14, 10, 10, 24);
    cozmoproto::LightState side{};
    setBackpackLights(side, f, m, rr, side);
}

void CozmoClient::setBackpackPolice() {
    uint16_t red16  = cozmoproto::rgbToCozmo16(255, 0, 0);
    uint16_t blue16 = cozmoproto::rgbToCozmo16(0, 0, 255);
    cozmoproto::LightState front = cozmoproto::makePulseLight(255, 0, 0, 6, 6, 0, 0, 0, blue16);
    cozmoproto::LightState mid   = cozmoproto::makePulseLight(255, 255, 255, 2, 10, 0, 0, 3, 0);
    cozmoproto::LightState rear  = cozmoproto::makePulseLight(0, 0, 255, 6, 6, 0, 0, 0, red16);
    cozmoproto::LightState left  = cozmoproto::makePulseLight(255, 0, 0, 6, 6, 0, 0, 0, 0);
    cozmoproto::LightState right = cozmoproto::makePulseLight(255, 0, 0, 6, 6, 0, 0, 6, 0);
    setBackpackLights(left, front, mid, rear, right);
}

void CozmoClient::setBackpackLightsOff() {
    cozmoproto::LightState off{};
    setBackpackLights(off, off, off, off, off);
}

void CozmoClient::setAccessoryDiscovery(bool enable) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSetAccessoryDiscovery(buf, seq, tracker_.lastAckFromRobot(), enable);
    sendEngineFrame(seq, seq, buf, n);
}

const CozmoClient::CubeInfo& CozmoClient::cubeInfo(int slotNum) const {
    if (slotNum < 1 || slotNum > MAX_CUBES) return kEmptyCubeInfo_;
    return cubes_[slotNum - 1];
}

int CozmoClient::availableCubeCount() const {
    int n = 0;
    for (int i = 0; i < MAX_CUBES; i++) {
        if (cubes_[i].available) n++;
    }
    return n;
}

int CozmoClient::connectedCubeCount() const {
    int n = 0;
    for (int i = 0; i < MAX_CUBES; i++) {
        if (cubes_[i].connected) n++;
    }
    return n;
}

bool CozmoClient::connectCube(int slotNum) {
    if (state_ != CONNECTED || slotNum < 1 || slotNum > MAX_CUBES || !tracker_.canSend()) return false;
    const CubeInfo& c = cubes_[slotNum - 1];
    if (!c.available || c.factoryId == 0) return false;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeObjectConnect(buf, seq, tracker_.lastAckFromRobot(),
                                               c.factoryId, static_cast<uint8_t>(slotNum - 1));
    return sendEngineFrame(seq, seq, buf, n);
}

int CozmoClient::connectAllCubes() {
    int sent = 0;
    for (int i = 1; i <= MAX_CUBES; i++) {
        if (cubes_[i - 1].available && !cubes_[i - 1].connected) {
            if (connectCube(i)) sent++;
        }
    }
    return sent;
}

bool CozmoClient::disconnectCube(int slotNum) {
    if (state_ != CONNECTED || slotNum < 1 || slotNum > MAX_CUBES || !tracker_.canSend()) return false;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeObjectConnect(buf, seq, tracker_.lastAckFromRobot(),
                                               0, static_cast<uint8_t>(slotNum - 1));
    return sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::disconnectAllCubes() {
    for (int i = 1; i <= MAX_CUBES; i++) {
        if (cubes_[i - 1].connected) {
            disconnectCube(i);
        }
    }
}

bool CozmoClient::setCubeLights(int slotNum, const cozmoproto::LightState states4[4],
                                uint8_t rotationPeriodFrames) {
    if (state_ != CONNECTED || slotNum < 1 || slotNum > MAX_CUBES || !states4) return false;
    const CubeInfo& c = cubes_[slotNum - 1];
    if (!c.connected) return false;
    if (tracker_.inFlight() + 2 > cozmoproto::SEND_WINDOW_SIZE) return false;

    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq1 = tracker_.take();
    size_t n1 = cozmoproto::encodeCubeId(buf, seq1, tracker_.lastAckFromRobot(),
                                         c.objectId, rotationPeriodFrames);
    bool ok1 = sendEngineFrame(seq1, seq1, buf, n1);

    uint16_t seq2 = tracker_.take();
    size_t n2 = cozmoproto::encodeCubeLights(buf, seq2, tracker_.lastAckFromRobot(), states4);
    bool ok2 = sendEngineFrame(seq2, seq2, buf, n2);
    return ok1 && ok2;
}

bool CozmoClient::setCubeColor(int slotNum, uint8_t r, uint8_t g, uint8_t b) {
    cozmoproto::LightState s = cozmoproto::makeCubeSolidLight(r, g, b);
    cozmoproto::LightState states[4] = { s, s, s, s };
    return setCubeLights(slotNum, states, 0);
}

bool CozmoClient::setCubePulse(int slotNum, uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = cozmoproto::limitCubeColor16(cozmoproto::rgbToCozmo16(r, g, b));
    cozmoproto::LightState s{};
    s.onColor = c;
    s.offColor = 0;
    s.onFrames = 6;
    s.offFrames = 6;
    s.transitionOnFrames = 18;
    s.transitionOffFrames = 18;
    cozmoproto::LightState states[4] = { s, s, s, s };
    return setCubeLights(slotNum, states, 0);
}

bool CozmoClient::setCubeBlink(int slotNum, uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = cozmoproto::limitCubeColor16(cozmoproto::rgbToCozmo16(r, g, b));
    cozmoproto::LightState s{};
    s.onColor = c;
    s.offColor = 0;
    s.onFrames = 8;
    s.offFrames = 8;
    cozmoproto::LightState states[4] = { s, s, s, s };
    return setCubeLights(slotNum, states, 0);
}

bool CozmoClient::setCubeSpin(int slotNum, uint8_t r, uint8_t g, uint8_t b,
                              uint8_t rotationPeriodFrames) {
    uint16_t c = cozmoproto::limitCubeColor16(cozmoproto::rgbToCozmo16(r, g, b));
    cozmoproto::LightState active{};
    active.onColor = c;
    active.offColor = 0;
    active.onFrames = 5;
    active.offFrames = 18;
    active.transitionOnFrames = 4;
    active.transitionOffFrames = 8;
    cozmoproto::LightState off{};
    cozmoproto::LightState states[4] = { active, off, off, off };
    return setCubeLights(slotNum, states, rotationPeriodFrames);
}

bool CozmoClient::setCubeLightsOff(int slotNum) {
    cozmoproto::LightState off{};
    cozmoproto::LightState states[4] = { off, off, off, off };
    return setCubeLights(slotNum, states, 0);
}

bool CozmoClient::streamCubeAccel(int slotNum, bool enable) {
    if (state_ != CONNECTED || slotNum < 1 || slotNum > MAX_CUBES || !tracker_.canSend()) return false;
    CubeInfo& c = cubes_[slotNum - 1];
    if (!c.connected) return false;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeStreamObjectAccel(buf, seq, tracker_.lastAckFromRobot(),
                                                   c.objectId, enable);
    bool ok = sendEngineFrame(seq, seq, buf, n);
    if (ok) c.accelStreaming = enable;
    return ok;
}

void CozmoClient::enableStopOnCliff(bool enable) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeEnableStopOnCliff(buf, seq, tracker_.lastAckFromRobot(), enable);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::turnInPlaceAtSpeed(float wheelSpeedMmps, float wheelAccelMmps2, int16_t direction) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeTurnInPlaceAtSpeed(buf, seq, tracker_.lastAckFromRobot(),
                                                    wheelSpeedMmps, wheelAccelMmps2, direction);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::clearPath() {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeClearPath(buf, seq, tracker_.lastAckFromRobot());
    sendEngineFrame(seq, seq, buf, n);
}

bool CozmoClient::driveDistanceMm(float distMm, float speedMmps) {
    if (state_ != CONNECTED) return false;
    if (tracker_.inFlight() + 3 > cozmoproto::SEND_WINDOW_SIZE) return false;
    float spd = fabsf(speedMmps);
    if (spd < 20.0f) spd = 20.0f;
    if (spd > 180.0f) spd = 180.0f;
    float signedSpd = (distMm >= 0.0f) ? spd : -spd;

    float tx = poseX_ + distMm * cosf(poseAngleRad_);
    float ty = poseY_ + distMm * sinf(poseAngleRad_);
    uint8_t buf[cozmoproto::kMaxFrameSize];

    uint16_t s1 = tracker_.take();
    size_t n1 = cozmoproto::encodeClearPath(buf, s1, tracker_.lastAckFromRobot());
    sendEngineFrame(s1, s1, buf, n1);

    uint16_t s2 = tracker_.take();
    size_t n2 = cozmoproto::encodeAppendPathSegLine(buf, s2, tracker_.lastAckFromRobot(),
                                                    poseX_, poseY_, tx, ty,
                                                    signedSpd, 200.0f, 500.0f);
    sendEngineFrame(s2, s2, buf, n2);

    uint16_t s3 = tracker_.take();
    size_t n3 = cozmoproto::encodeExecutePath(buf, s3, tracker_.lastAckFromRobot(), nextPathEventId_++);
    return sendEngineFrame(s3, s3, buf, n3);
}

bool CozmoClient::turnAngleDeg(float deg, float speedRadPerSec) {
    if (state_ != CONNECTED) return false;
    if (tracker_.inFlight() + 3 > cozmoproto::SEND_WINDOW_SIZE) return false;
    float rad = deg * 0.01745329252f;
    float targetAngle = poseAngleRad_ + rad;
    while (targetAngle > 3.14159265f)  targetAngle -= 6.2831853f;
    while (targetAngle < -3.14159265f) targetAngle += 6.2831853f;
    float spd = fabsf(speedRadPerSec);
    if (spd < 0.5f) spd = 0.5f;
    if (spd > 4.0f) spd = 4.0f;
    float signedSpd = (deg >= 0.0f) ? spd : -spd;

    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t s1 = tracker_.take();
    size_t n1 = cozmoproto::encodeClearPath(buf, s1, tracker_.lastAckFromRobot());
    sendEngineFrame(s1, s1, buf, n1);

    uint16_t s2 = tracker_.take();
    size_t n2 = cozmoproto::encodeAppendPathSegPointTurn(buf, s2, tracker_.lastAckFromRobot(),
                                                         poseX_, poseY_, targetAngle, 0.035f,
                                                         signedSpd, 10.0f, 10.0f);
    sendEngineFrame(s2, s2, buf, n2);

    uint16_t s3 = tracker_.take();
    size_t n3 = cozmoproto::encodeExecutePath(buf, s3, tracker_.lastAckFromRobot(), nextPathEventId_++);
    return sendEngineFrame(s3, s3, buf, n3);
}

void CozmoClient::requestCameraCalibration() {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeNvStorageRead(buf, seq, tracker_.lastAckFromRobot(),
                                               cozmoproto::NV_TAG_CAMERA_CALIB);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::resetOrigin() {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    sendSetOrigin();
}

void CozmoClient::setLiftHeight(float heightMm, float maxSpeed, float accel, float duration) {
    sendLiftHeight(heightMm, maxSpeed, accel, duration);
}

void CozmoClient::setHeadAngle(float angleRad, float maxSpeed, float accel, float duration) {
    sendHeadAngle(angleRad, maxSpeed, accel, duration);
}

void CozmoClient::enableRobot() {
    initializeRobot();
}

void CozmoClient::sendDrive(float leftMmps, float rightMmps, bool force) {
    if (state_ != CONNECTED) {
        return;
    }
    uint32_t now = millis();
    bool moving = (leftMmps != 0.0f || rightMmps != 0.0f);
    bool changed = !driveSentOnce_ || leftMmps != lastLeft_ || rightMmps != lastRight_;
    uint32_t interval = moving ? HEARTBEAT_MS : IDLE_HEARTBEAT_MS;
    bool heartbeat = now - lastDriveMs_ >= interval;
    if (!force && !changed && !heartbeat) {
        return;
    }
    if (!tracker_.canSend()) {
        return;  // robot has not acknowledged enough packets yet
    }

    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeDriveWheels(buf, seq, tracker_.lastAckFromRobot(), leftMmps, rightMmps);
    sendEngineFrame(seq, seq, buf, n);

    lastLeft_ = leftMmps;
    lastRight_ = rightMmps;
    lastDriveMs_ = now;
    driveSentOnce_ = true;
}

void CozmoClient::sendLift(float radPerSec, bool force) {
    if (state_ != CONNECTED) {
        return;
    }
    uint32_t now = millis();
    bool moving = (radPerSec != 0.0f);
    bool changed = !liftSentOnce_ || radPerSec != lastLift_;
    uint32_t interval = moving ? HEARTBEAT_MS : IDLE_HEARTBEAT_MS;
    bool heartbeat = now - lastLiftMs_ >= interval;
    if (!force && !changed && !heartbeat) {
        return;
    }
    if (!tracker_.canSend()) {
        return;
    }

    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeMoveLift(buf, seq, tracker_.lastAckFromRobot(), radPerSec);
    sendEngineFrame(seq, seq, buf, n);

    lastLift_ = radPerSec;
    lastLiftMs_ = now;
    liftSentOnce_ = true;
}

void CozmoClient::sendHead(float radPerSec, bool force) {
    if (state_ != CONNECTED) {
        return;
    }
    uint32_t now = millis();
    bool moving = (radPerSec != 0.0f);
    bool changed = !headSentOnce_ || radPerSec != lastHead_;
    uint32_t interval = moving ? HEARTBEAT_MS : IDLE_HEARTBEAT_MS;
    bool heartbeat = now - lastHeadMs_ >= interval;
    if (!force && !changed && !heartbeat) {
        return;
    }
    if (!tracker_.canSend()) {
        return;
    }

    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeMoveHead(buf, seq, tracker_.lastAckFromRobot(), radPerSec);
    sendEngineFrame(seq, seq, buf, n);

    lastHead_ = radPerSec;
    lastHeadMs_ = now;
    headSentOnce_ = true;
}

void CozmoClient::driveWheels(float leftMmps, float rightMmps) {
    sendDrive(leftMmps, rightMmps, false);
}

void CozmoClient::driveArcade(float throttle, float steering) {
    float left = 0.0f;
    float right = 0.0f;
    cozmoproto::mixTankDrive(throttle, steering, left, right);
    driveWheels(left * MAX_WHEEL_MMPS, right * MAX_WHEEL_MMPS);
}

void CozmoClient::moveLift(float radPerSec) {
    sendLift(radPerSec, false);
}

void CozmoClient::moveHead(float radPerSec) {
    sendHead(radPerSec, false);
}

void CozmoClient::stopAll() {
    if (state_ != CONNECTED) {
        return;
    }
    // Stop is sent even if the window is full. Stopping the robot matters more than flow control.
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeStopAllMotors(buf, seq, tracker_.lastAckFromRobot());
    sendEngineFrame(seq, seq, buf, n);

    lastLeft_ = 0.0f;
    lastRight_ = 0.0f;
    lastLift_ = 0.0f;
    lastHead_ = 0.0f;
    driveSentOnce_ = true;
    liftSentOnce_ = true;
    headSentOnce_ = true;
    lastDriveMs_ = millis();
    lastLiftMs_ = millis();
    lastHeadMs_ = millis();
}

void CozmoClient::disconnect() {
    if (state_ == CONNECTED) {
        stopAll();
        uint8_t buf[cozmoproto::kMaxFrameSize];
        uint16_t seq = tracker_.take();
        size_t n = cozmoproto::encodeDisconnect(buf, seq, tracker_.lastAckFromRobot());
        sendFrame(buf, n);
    }
    unackedFrames_.clear();
    state_ = WIFI_READY;
}

bool CozmoClient::displayImage(const uint8_t* rleData, uint16_t rleLen) {
    if (state_ != CONNECTED || !rleData || rleLen == 0) {
        return false;
    }
    // Cache the current image for continuous display refresh and audio sync
    currentRleData_.assign(rleData, rleData + rleLen);

    // Send combined Silence + DisplayImage frame
    return sendSilenceFrame();
}

bool CozmoClient::sendSilenceFrame() {
    if (state_ != CONNECTED) return false;
    if (tracker_.inFlight() + 2 > cozmoproto::SEND_WINDOW_SIZE) return false;
    const uint8_t* rle = currentRleData_.empty() ? nullptr : currentRleData_.data();
    uint16_t rleLen = currentRleData_.empty() ? 0 : static_cast<uint16_t>(currentRleData_.size());

    size_t frameSize = cozmoproto::FRAME_HEADER_SIZE + 4 + 6 + (rleLen > 0 ? rleLen : 2);
    std::vector<uint8_t> buf(frameSize);
    uint16_t seq1 = tracker_.take();
    uint16_t seq2 = tracker_.take();
    size_t n = cozmoproto::encodeSilenceAndDisplay(
        buf.data(), seq1, seq2, tracker_.lastAckFromRobot(), rle, rleLen);
    return sendEngineFrame(seq1, seq2, buf.data(), n);
}

bool CozmoClient::displayImage(const CozmoDisplay& display) {
    std::vector<uint8_t> rle = display.encode();
    return displayImage(rle.data(), static_cast<uint16_t>(rle.size()));
}

bool CozmoClient::showText(const char* text, int x, int y, uint8_t scale) {
    CozmoDisplay d;
    d.drawText(text, x, y, scale);
    return displayImage(d);
}

bool CozmoClient::showFace(CozmoFace face) {
    CozmoDisplay d;
    d.drawFace(face);
    return displayImage(d);
}

bool CozmoClient::clearScreen() {
    static const uint8_t blankRLE[2] = {0x3F, 0x3F};
    return displayImage(blankRLE, 2);
}

namespace {

static inline uint8_t u_law_encode(int16_t sample) {
    uint16_t mask = 0x4000;
    int position = 14;
    uint8_t sign = 0;
    int32_t s = sample;
    if (s < 0) {
        s = -s;
        sign = 0x80;
    }
    s += 132;
    if (s > 0x7FFF) s = 0x7FFF;

    while ((s & mask) != mask && position >= 7) {
        mask >>= 1;
        position -= 1;
    }

    uint8_t lsb = (s >> (position - 4)) & 0x0F;
    return sign | ((position - 7) << 4) | lsb;
}

}  // namespace

void CozmoClient::sendRobotVolume(uint16_t volume) {
    if (state_ != CONNECTED || !tracker_.canSend()) return;
    uint8_t buf[cozmoproto::kMaxFrameSize];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeSetRobotVolume(buf, seq, tracker_.lastAckFromRobot(), volume);
    sendEngineFrame(seq, seq, buf, n);
}

void CozmoClient::setVolume(uint16_t level) {
    volume_ = level;
    sendRobotVolume(volume_);
}

bool CozmoClient::sendOutputAudio(const uint8_t* samples) {
    if (state_ != CONNECTED || !samples) return false;
    if (!tracker_.canSend()) return false;

    // Send OutputAudio (0x8E) ALONE in a 762-byte frame so it ALWAYS stays well under
    // Cozmo's 1051-byte max UDP frame limit (bundling DisplayImage caused frames >1051B
    // to be dropped by Cozmo's ESP8266, freezing ACKs and silencing the speaker).
    uint8_t buf[cozmoproto::FRAME_HEADER_SIZE + 4 + 744];
    uint16_t seq = tracker_.take();
    size_t n = cozmoproto::encodeOutputAudio(buf, seq, tracker_.lastAckFromRobot(), samples);
    return sendEngineFrame(seq, seq, buf, n);
}

bool CozmoClient::playAudioFrame(const uint8_t* samples744) {
    return sendOutputAudio(samples744);
}

void CozmoClient::playTone(float freqHz, uint32_t durationMs, float amplitude) {
    if (state_ != CONNECTED || durationMs == 0) return;
    if (amplitude < 0.0f) amplitude = 0.0f;
    if (amplitude > 1.0f) amplitude = 1.0f;

    sendRobotVolume(volume_);
    update();
    delay(10);

    // Prime audio pipeline with silence packet
    sendOutputSilence();
    update();
    delay(20);

    size_t numFrames = (durationMs + 32) / 33;
    if (numFrames == 0) numFrames = 1;

    uint8_t frameSamples[744];
    float phase = 0.0f;
    float phaseInc = (2.0f * (float)M_PI * freqHz) / 22050.0f;
    float amp16 = amplitude * 32700.0f;

    uint32_t nextFrameMs = millis();
    for (size_t f = 0; f < numFrames; f++) {
        for (size_t i = 0; i < 744; i++) {
            int16_t pcm = static_cast<int16_t>(sinf(phase) * amp16);
            frameSamples[i] = u_law_encode(pcm);
            phase += phaseInc;
            if (phase >= 2.0f * (float)M_PI) {
                phase -= 2.0f * (float)M_PI;
            }
        }
        uint32_t waitStart = millis();
        while (!tracker_.canSend() && millis() - waitStart < 300) {
            update();
            delay(5);
        }
        sendOutputAudio(frameSamples);
        nextFrameMs += 33;
        while ((int32_t)(nextFrameMs - millis()) > 0) {
            update();
            delay(4);
        }
    }
    sendOutputSilence();
    update();
    delay(33);
    sendOutputSilence();
    update();
}

void CozmoClient::playChirp(float startFreq, float endFreq, uint32_t durationMs) {
    if (state_ != CONNECTED || durationMs == 0) return;

    sendRobotVolume(volume_);
    update();
    delay(10);

    sendOutputSilence();
    update();
    delay(20);

    size_t totalSamples = (durationMs * 22050) / 1000;
    size_t numFrames = (totalSamples + 743) / 744;
    if (numFrames == 0) numFrames = 1;

    uint8_t frameSamples[744];
    float phase = 0.0f;
    size_t sampleIdx = 0;
    float amp16 = 32700.0f;

    uint32_t nextFrameMs = millis();
    for (size_t f = 0; f < numFrames; f++) {
        for (size_t i = 0; i < 744; i++) {
            float t = (float)sampleIdx / (float)(totalSamples > 0 ? totalSamples : 1);
            if (t > 1.0f) t = 1.0f;
            float currentFreq = startFreq + (endFreq - startFreq) * t;
            float phaseInc = (2.0f * (float)M_PI * currentFreq) / 22050.0f;
            int16_t pcm = static_cast<int16_t>(sinf(phase) * amp16);
            frameSamples[i] = u_law_encode(pcm);
            phase += phaseInc;
            if (phase >= 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
            sampleIdx++;
        }
        uint32_t waitStart = millis();
        while (!tracker_.canSend() && millis() - waitStart < 300) {
            update();
            delay(5);
        }
        sendOutputAudio(frameSamples);
        nextFrameMs += 33;
        while ((int32_t)(nextFrameMs - millis()) > 0) {
            update();
            delay(4);
        }
    }
    sendOutputSilence();
    update();
    delay(33);
    sendOutputSilence();
    update();
}

void CozmoClient::playBeep(uint32_t durationMs) {
    playTone(1100.0f, durationMs, 1.0f);
}

void CozmoClient::playHelloVoice() {
    if (state_ != CONNECTED) return;

    sendRobotVolume(volume_);
    update();
    delay(10);

    sendOutputSilence();
    update();
    delay(33);

    int32_t startPlayed = audioFramesPlayed_;
    uint32_t nextFrameMs = millis();
    for (size_t f = 0; f < HELLO_AUDIO_PACKETS; f++) {
        const uint8_t* packet = HELLO_AUDIO_DATA + (f * AUDIO_FRAME_SAMPLES);
        uint32_t waitStart = millis();
        while (!tracker_.canSend() && millis() - waitStart < 300) {
            update();
            delay(5);
        }
        sendOutputAudio(packet);
        nextFrameMs += 33;
        while ((int32_t)(nextFrameMs - millis()) > 0) {
            update();
            delay(4);
        }
        if (f % 10 == 0 || f == HELLO_AUDIO_PACKETS - 1) {
            Serial.printf("  [Voice Telemetry] Frame %d/%d sent | Cozmo audioFramesPlayed: %d | inFlight: %u\n",
                          (int)(f + 1), (int)HELLO_AUDIO_PACKETS, audioFramesPlayed_, tracker_.inFlight());
        }
    }
    for (int i = 0; i < 4; i++) {
        sendOutputSilence();
        uint32_t t0 = millis();
        while (millis() - t0 < 33) {
            update();
            delay(4);
        }
    }
    Serial.printf("  [Voice Telemetry] Completed. Delta frames played: %d\n",
                  audioFramesPlayed_ - startPlayed);
}
