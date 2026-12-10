/*
 * CozmoProtocol.cpp
 *
 * Encoding and decoding for the original Anki Cozmo UDP protocol.
 * See CozmoProtocol.h. No Arduino dependencies.
 */
#include "CozmoProtocol.h"

#include <string.h>
#include <math.h>

namespace cozmoproto {

namespace {

// Write a 16-bit value as little-endian.
inline void putU16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

// Write a 32-bit value as little-endian.
inline void putU32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

// Read a 16-bit little-endian value.
inline uint16_t getU16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

// Read a 32-bit little-endian value.
inline uint32_t getU32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

// Read a 32-bit little-endian IEEE 754 float.
inline float getFloat(const uint8_t* p) {
    uint32_t bits = getU32(p);
    float f = 0.0f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

// Write a 32-bit float as little-endian (IEEE 754 bit pattern).
inline void putFloat(uint8_t* p, float f) {
    uint32_t bits;
    memcpy(&bits, &f, sizeof(bits));
    putU32(p, bits);
}

// Write a 64-bit double as little-endian (IEEE 754 bit pattern).
inline void putDouble(uint8_t* p, double d) {
    uint64_t bits;
    memcpy(&bits, &d, sizeof(bits));
    for (int i = 0; i < 8; i++) {
        p[i] = static_cast<uint8_t>((bits >> (8 * i)) & 0xFF);
    }
}

// Write the 14-byte frame header.
// The robot expects first_seq, seq and ack to be sent as value + 1 (mod 65536).
// That is why OOB_SEQ (0xFFFF) is sent as 0x0000.
size_t putHeader(uint8_t* out, uint8_t frameType, uint16_t firstSeq, uint16_t seq, uint16_t ack) {
    memcpy(out, FRAME_ID, sizeof(FRAME_ID));
    out[7] = frameType;
    putU16(out + 8, static_cast<uint16_t>(firstSeq + 1));
    putU16(out + 10, static_cast<uint16_t>(seq + 1));
    putU16(out + 12, static_cast<uint16_t>(ack + 1));
    return FRAME_HEADER_SIZE;
}

// Python-style modulo: the result has the same sign as the divisor.
double pyMod(double x, double m) {
    return x - m * floor(x / m);
}

inline void putLightState(uint8_t* p, const LightState& s) {
    putU16(p + 0, s.onColor);
    putU16(p + 2, s.offColor);
    p[4] = s.onFrames;
    p[5] = s.offFrames;
    p[6] = s.transitionOnFrames;
    p[7] = s.transitionOffFrames;
    putU16(p + 8, static_cast<uint16_t>(s.offset));
}

}  // namespace

// ---- LED Helpers -------------------------------------------------------------

uint16_t rgbToCozmo16(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t r5 = static_cast<uint16_t>((static_cast<uint32_t>(r) * 31u) / 255u);
    uint16_t g5 = static_cast<uint16_t>((static_cast<uint32_t>(g) * 31u) / 255u);
    uint16_t b5 = static_cast<uint16_t>((static_cast<uint32_t>(b) * 31u) / 255u);
    return static_cast<uint16_t>((r5 << 10) | (g5 << 5) | b5);
}

uint16_t limitCubeColor16(uint16_t color16) {
    // Matches PyCozmo cube_lights.py weights (1.0, 1.4, 0.7) with a conservative 40.0 budget
    // so multi-channel colors (white, yellow, magenta) stay uniform even on older cube batteries.
    uint16_t r5 = (color16 >> 10) & 0x1Fu;
    uint16_t g5 = (color16 >> 5) & 0x1Fu;
    uint16_t b5 = color16 & 0x1Fu;
    float cost = 1.0f * r5 + 1.4f * g5 + 0.7f * b5;
    if (cost <= 40.0f) {
        return color16;
    }
    float scale = 40.0f / cost;
    uint16_t nr = static_cast<uint16_t>(r5 * scale);
    uint16_t ng = static_cast<uint16_t>(g5 * scale);
    uint16_t nb = static_cast<uint16_t>(b5 * scale);
    return static_cast<uint16_t>((color16 & 0x8000u) | (nr << 10) | (ng << 5) | nb);
}

LightState makeSolidLight(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = rgbToCozmo16(r, g, b);
    LightState ls;
    ls.onColor = c;
    ls.offColor = c;
    return ls;
}

LightState makeCubeSolidLight(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = limitCubeColor16(rgbToCozmo16(r, g, b));
    LightState ls;
    ls.onColor = c;
    ls.offColor = c;
    ls.onFrames = 30;  // STEADY_FRAMES (1 second at 30 fps) required by real cubes
    ls.offFrames = 0;
    return ls;
}

LightState makePulseLight(uint8_t r, uint8_t g, uint8_t b,
                          uint8_t onFrames, uint8_t offFrames,
                          uint8_t transOnFrames, uint8_t transOffFrames,
                          int16_t offset, uint16_t offColor16) {
    LightState ls;
    ls.onColor = rgbToCozmo16(r, g, b);
    ls.offColor = offColor16;
    ls.onFrames = onFrames;
    ls.offFrames = offFrames;
    ls.transitionOnFrames = transOnFrames;
    ls.transitionOffFrames = transOffFrames;
    ls.offset = offset;
    return ls;
}

// ---- Encoding ----------------------------------------------------------------

size_t encodeReset(uint8_t* out) {
    // Reset frame: first_seq = 0, seq = 0, ack = OOB, no packets.
    return putHeader(out, FRAME_RESET, 0, 0, OOB_SEQ);
}

size_t encodePing(uint8_t* out, double timeSentMs, uint32_t counter, uint16_t ack) {
    // Ping frames use OOB sequence numbers and carry the ping directly after the header.
    // Ping payload: double time (8 bytes), uint32 counter, uint32 last, uint8 unknown.
    size_t n = putHeader(out, FRAME_PING, OOB_SEQ, OOB_SEQ, ack);
    putDouble(out + n, timeSentMs);
    putU32(out + n + 8, counter);
    putU32(out + n + 12, 0);  // "last": not used by this client
    out[n + 16] = 0;          // "unknown": always 0 in PyCozmo
    return n + 17;
}

size_t encodeCommand(uint8_t* out, uint16_t seq, uint16_t ack, uint8_t commandId,
                     const uint8_t* payload, uint16_t payloadLen) {
    // Engine frame with one command packet:
    //   packet type (1) | length (2, = payload + 1 for the ID byte) | command ID (1) | payload
    size_t n = putHeader(out, FRAME_ENGINE, seq, seq, ack);
    out[n] = PKT_COMMAND;
    putU16(out + n + 1, static_cast<uint16_t>(payloadLen + 1));
    out[n + 3] = commandId;
    if (payloadLen > 0) {
        memcpy(out + n + 4, payload, payloadLen);
    }
    return n + 4 + payloadLen;
}

size_t encodeEnable(uint8_t* out, uint16_t seq, uint16_t ack) {
    return encodeCommand(out, seq, ack, CMD_ENABLE, nullptr, 0);
}

size_t encodeSetOrigin(uint8_t* out, uint16_t seq, uint16_t ack) {
    uint8_t payload[24];
    putU32(payload + 0, 0);
    putU32(payload + 4, 0);
    putU32(payload + 8, 1);  // pose_origin_id = 1
    putFloat(payload + 12, 0.0f);
    putFloat(payload + 16, 0.0f);
    putU32(payload + 20, 0x80000000);
    return encodeCommand(out, seq, ack, CMD_SET_ORIGIN, payload, sizeof(payload));
}

size_t encodeSyncTime(uint8_t* out, uint16_t seq, uint16_t ack, uint32_t timestamp) {
    uint8_t payload[8];
    putU32(payload + 0, timestamp);
    putU32(payload + 4, 0);
    return encodeCommand(out, seq, ack, CMD_SYNC_TIME, payload, sizeof(payload));
}

size_t encodeSetHeadLight(uint8_t* out, uint16_t seq, uint16_t ack, bool enable) {
    uint8_t payload[1] = { static_cast<uint8_t>(enable ? 1 : 0) };
    return encodeCommand(out, seq, ack, CMD_SET_HEAD_LIGHT, payload, 1);
}

size_t encodeLightStateCenter(uint8_t* out, uint16_t seq, uint16_t ack,
                              const LightState& front, const LightState& middle,
                              const LightState& rear, uint8_t unknown) {
    uint8_t payload[31];
    putLightState(payload + 0, front);
    putLightState(payload + 10, middle);
    putLightState(payload + 20, rear);
    payload[30] = unknown;
    return encodeCommand(out, seq, ack, CMD_LIGHT_STATE_CENTER, payload, sizeof(payload));
}

size_t encodeLightStateSide(uint8_t* out, uint16_t seq, uint16_t ack,
                            const LightState& left, const LightState& right,
                            uint8_t unknown) {
    uint8_t payload[21];
    putLightState(payload + 0, left);
    putLightState(payload + 10, right);
    payload[20] = unknown;
    return encodeCommand(out, seq, ack, CMD_LIGHT_STATE_SIDE, payload, sizeof(payload));
}

size_t encodeAnimBackpackLights(uint8_t* out, uint16_t seq, uint16_t ack,
                                const uint16_t colors5[5]) {
    uint8_t payload[10];
    for (int i = 0; i < 5; i++) {
        putU16(payload + i * 2, colors5[i]);
    }
    return encodeCommand(out, seq, ack, CMD_ANIM_BACKPACK_LIGHTS, payload, sizeof(payload));
}

size_t encodeSetAccessoryDiscovery(uint8_t* out, uint16_t seq, uint16_t ack, bool enable) {
    uint8_t payload[1] = { static_cast<uint8_t>(enable ? 1 : 0) };
    return encodeCommand(out, seq, ack, CMD_SET_ACCESSORY_DISCOVERY, payload, sizeof(payload));
}

size_t encodeObjectConnect(uint8_t* out, uint16_t seq, uint16_t ack,
                           uint32_t factoryId, uint8_t slot) {
    uint8_t payload[5];
    putU32(payload + 0, factoryId);
    payload[4] = slot;
    return encodeCommand(out, seq, ack, CMD_OBJECT_CONNECT, payload, sizeof(payload));
}

size_t encodeCubeId(uint8_t* out, uint16_t seq, uint16_t ack,
                    uint32_t objectId, uint8_t rotationPeriodFrames) {
    uint8_t payload[5];
    putU32(payload + 0, objectId);
    payload[4] = rotationPeriodFrames;
    return encodeCommand(out, seq, ack, CMD_CUBE_ID, payload, sizeof(payload));
}

size_t encodeCubeLights(uint8_t* out, uint16_t seq, uint16_t ack,
                        const LightState states4[4]) {
    uint8_t payload[40];
    for (int i = 0; i < 4; i++) {
        putLightState(payload + i * 10, states4[i]);
    }
    return encodeCommand(out, seq, ack, CMD_CUBE_LIGHTS, payload, sizeof(payload));
}

size_t encodeStreamObjectAccel(uint8_t* out, uint16_t seq, uint16_t ack,
                               uint32_t objectId, bool enable) {
    uint8_t payload[5];
    putU32(payload + 0, objectId);
    payload[4] = static_cast<uint8_t>(enable ? 1 : 0);
    return encodeCommand(out, seq, ack, CMD_STREAM_OBJECT_ACCEL, payload, sizeof(payload));
}

size_t encodeTurnInPlaceAtSpeed(uint8_t* out, uint16_t seq, uint16_t ack,
                                float wheelSpeedMmps, float wheelAccelMmps2, int16_t direction) {
    uint8_t payload[10];
    putFloat(payload + 0, wheelSpeedMmps);
    putFloat(payload + 4, wheelAccelMmps2);
    putU16(payload + 8, static_cast<uint16_t>(direction));
    return encodeCommand(out, seq, ack, CMD_TURN_IN_PLACE_SPEED, payload, sizeof(payload));
}

size_t encodeClearPath(uint8_t* out, uint16_t seq, uint16_t ack) {
    uint8_t payload[2] = { 0, 0 };
    return encodeCommand(out, seq, ack, CMD_CLEAR_PATH, payload, sizeof(payload));
}

size_t encodeAppendPathSegLine(uint8_t* out, uint16_t seq, uint16_t ack,
                               float fromX, float fromY, float toX, float toY,
                               float speedMmps, float accelMmps2, float decelMmps2) {
    uint8_t payload[28];
    putFloat(payload + 0, fromX);
    putFloat(payload + 4, fromY);
    putFloat(payload + 8, toX);
    putFloat(payload + 12, toY);
    putFloat(payload + 16, speedMmps);
    putFloat(payload + 20, accelMmps2);
    putFloat(payload + 24, decelMmps2);
    return encodeCommand(out, seq, ack, CMD_APPEND_PATH_LINE, payload, sizeof(payload));
}

size_t encodeAppendPathSegArc(uint8_t* out, uint16_t seq, uint16_t ack,
                              float centerX, float centerY, float radiusMm,
                              float startAngleRad, float sweepRad,
                              float speedMmps, float accelMmps2, float decelMmps2) {
    uint8_t payload[32];
    putFloat(payload + 0, centerX);
    putFloat(payload + 4, centerY);
    putFloat(payload + 8, radiusMm);
    putFloat(payload + 12, startAngleRad);
    putFloat(payload + 16, sweepRad);
    putFloat(payload + 20, speedMmps);
    putFloat(payload + 24, accelMmps2);
    putFloat(payload + 28, decelMmps2);
    return encodeCommand(out, seq, ack, CMD_APPEND_PATH_ARC, payload, sizeof(payload));
}

size_t encodeAppendPathSegPointTurn(uint8_t* out, uint16_t seq, uint16_t ack,
                                    float x, float y, float angleRad, float tolRad,
                                    float speedRadPerSec, float accelRadPerSec2, float decelRadPerSec2) {
    uint8_t payload[29];
    putFloat(payload + 0, x);
    putFloat(payload + 4, y);
    putFloat(payload + 8, angleRad);
    putFloat(payload + 12, tolRad);
    putFloat(payload + 16, speedRadPerSec);
    putFloat(payload + 20, accelRadPerSec2);
    putFloat(payload + 24, decelRadPerSec2);
    payload[28] = 0;
    return encodeCommand(out, seq, ack, CMD_APPEND_PATH_TURN, payload, sizeof(payload));
}

size_t encodeExecutePath(uint8_t* out, uint16_t seq, uint16_t ack, uint16_t eventId) {
    uint8_t payload[3];
    putU16(payload + 0, eventId);
    payload[2] = 0;
    return encodeCommand(out, seq, ack, CMD_EXECUTE_PATH, payload, sizeof(payload));
}

size_t encodeEnableStopOnCliff(uint8_t* out, uint16_t seq, uint16_t ack, bool enable) {
    uint8_t payload[1] = { static_cast<uint8_t>(enable ? 1 : 0) };
    return encodeCommand(out, seq, ack, CMD_ENABLE_STOP_CLIFF, payload, 1);
}

size_t encodeNvStorageRead(uint8_t* out, uint16_t seq, uint16_t ack, uint32_t tag) {
    uint8_t payload[12];
    putU32(payload + 0, tag);
    putU32(payload + 4, 0);  // length = 0 for read
    payload[8] = 0;          // NVOP_READ = 0
    payload[9] = 0;          // unknown
    putU16(payload + 10, 0); // empty varray length
    return encodeCommand(out, seq, ack, CMD_NV_STORAGE_OP, payload, sizeof(payload));
}

size_t encodeSetLiftHeight(uint8_t* out, uint16_t seq, uint16_t ack, float heightMm,
                           float maxSpeed, float accel, float duration) {
    uint8_t payload[17];
    putFloat(payload + 0, heightMm);
    putFloat(payload + 4, maxSpeed);
    putFloat(payload + 8, accel);
    putFloat(payload + 12, duration);
    payload[16] = 0;  // action_id (required in firmware 2381+)
    return encodeCommand(out, seq, ack, CMD_SET_LIFT_HEIGHT, payload, sizeof(payload));
}

size_t encodeSetHeadAngle(uint8_t* out, uint16_t seq, uint16_t ack, float angleRad,
                          float maxSpeed, float accel, float duration) {
    uint8_t payload[17];
    putFloat(payload + 0, angleRad);
    putFloat(payload + 4, maxSpeed);
    putFloat(payload + 8, accel);
    putFloat(payload + 12, duration);
    payload[16] = 0;  // action_id (required in firmware 2381+)
    return encodeCommand(out, seq, ack, CMD_SET_HEAD_ANGLE, payload, sizeof(payload));
}

size_t encodeDriveWheels(uint8_t* out, uint16_t seq, uint16_t ack, float leftMmps, float rightMmps) {
    uint8_t payload[16];
    putFloat(payload + 0, leftMmps);   // left wheel speed, mm/s
    putFloat(payload + 4, rightMmps);  // right wheel speed, mm/s
    putFloat(payload + 8, 0.0f);       // left acceleration (0 = robot default)
    putFloat(payload + 12, 0.0f);      // right acceleration
    return encodeCommand(out, seq, ack, CMD_DRIVE_WHEELS, payload, sizeof(payload));
}

size_t encodeMoveLift(uint8_t* out, uint16_t seq, uint16_t ack, float radPerSec) {
    uint8_t payload[4];
    putFloat(payload, radPerSec);
    return encodeCommand(out, seq, ack, CMD_MOVE_LIFT, payload, sizeof(payload));
}

size_t encodeMoveHead(uint8_t* out, uint16_t seq, uint16_t ack, float radPerSec) {
    uint8_t payload[4];
    putFloat(payload, radPerSec);
    return encodeCommand(out, seq, ack, CMD_MOVE_HEAD, payload, sizeof(payload));
}

size_t encodeStopAllMotors(uint8_t* out, uint16_t seq, uint16_t ack) {
    return encodeCommand(out, seq, ack, CMD_STOP_ALL_MOTORS, nullptr, 0);
}

size_t encodeSetRobotVolume(uint8_t* out, uint16_t seq, uint16_t ack, uint16_t volume) {
    uint8_t payload[2];
    putU16(payload, volume);
    return encodeCommand(out, seq, ack, CMD_SET_ROBOT_VOLUME, payload, sizeof(payload));
}

size_t encodeEnableCamera(uint8_t* out, uint16_t seq, uint16_t ack, uint8_t sendMode, uint8_t resolution) {
    uint8_t payload[2] = { sendMode, resolution };
    return encodeCommand(out, seq, ack, CMD_ENABLE_CAMERA, payload, sizeof(payload));
}

size_t encodeEnableColorImages(uint8_t* out, uint16_t seq, uint16_t ack, bool enable) {
    uint8_t payload[1] = { static_cast<uint8_t>(enable ? 1 : 0) };
    return encodeCommand(out, seq, ack, CMD_ENABLE_COLOR_IMAGES, payload, sizeof(payload));
}

size_t encodeOutputAudio(uint8_t* out, uint16_t seq, uint16_t ack, const uint8_t* samples) {
    return encodeCommand(out, seq, ack, CMD_OUTPUT_AUDIO, samples, 744);
}

size_t encodeOutputSilence(uint8_t* out, uint16_t seq, uint16_t ack) {
    return encodeCommand(out, seq, ack, CMD_OUTPUT_SILENCE, nullptr, 0);
}

size_t encodeEnableAnimationState(uint8_t* out, uint16_t seq, uint16_t ack) {
    return encodeCommand(out, seq, ack, CMD_ENABLE_ANIMATION_STATE, nullptr, 0);
}

size_t encodeDisplayImage(uint8_t* out, uint16_t seq, uint16_t ack, const uint8_t* rleData, uint16_t rleLen) {
    size_t n = putHeader(out, FRAME_ENGINE, seq, seq, ack);
    out[n] = PKT_COMMAND;
    putU16(out + n + 1, static_cast<uint16_t>(rleLen + 3));
    out[n + 3] = CMD_DISPLAY_IMAGE;
    putU16(out + n + 4, rleLen);
    if (rleData && rleLen > 0) {
        memcpy(out + n + 6, rleData, rleLen);
    }
    return n + 6 + rleLen;
}

size_t encodeAudioAndDisplay(uint8_t* out, uint16_t firstSeq, uint16_t lastSeq, uint16_t ack,
                             const uint8_t* audio744, const uint8_t* rleData, uint16_t rleLen) {
    size_t n = putHeader(out, FRAME_ENGINE, firstSeq, lastSeq, ack);

    // Packet 1: CMD_OUTPUT_AUDIO (0x8E), 744 samples
    out[n] = PKT_COMMAND;
    putU16(out + n + 1, 745);  // 744 samples + 1 ID byte
    out[n + 3] = CMD_OUTPUT_AUDIO;
    if (audio744) {
        memcpy(out + n + 4, audio744, 744);
    } else {
        memset(out + n + 4, 0x01, 744); // 0x01 is u-law silence (PCM 0)
    }
    n += 4 + 744; // 14 + 748 = 762

    // Packet 2: CMD_DISPLAY_IMAGE (0x97)
    out[n] = PKT_COMMAND;
    uint16_t rlePayload = (rleData && rleLen > 0) ? rleLen : 2;
    putU16(out + n + 1, static_cast<uint16_t>(rlePayload + 3));
    out[n + 3] = CMD_DISPLAY_IMAGE;
    putU16(out + n + 4, rlePayload);
    if (rleData && rleLen > 0) {
        memcpy(out + n + 6, rleData, rleLen);
    } else {
        out[n + 6] = 0x3F;
        out[n + 7] = 0x3F;
    }
    n += 6 + rlePayload;

    return n;
}

size_t encodeSilenceAndDisplay(uint8_t* out, uint16_t firstSeq, uint16_t lastSeq, uint16_t ack,
                               const uint8_t* rleData, uint16_t rleLen) {
    size_t n = putHeader(out, FRAME_ENGINE, firstSeq, lastSeq, ack);

    // Packet 1: CMD_OUTPUT_SILENCE (0x8F), 0 payload
    out[n] = PKT_COMMAND;
    putU16(out + n + 1, 1);  // 0 payload + 1 ID byte
    out[n + 3] = CMD_OUTPUT_SILENCE;
    n += 4; // 14 + 4 = 18

    // Packet 2: CMD_DISPLAY_IMAGE (0x97)
    out[n] = PKT_COMMAND;
    uint16_t rlePayload = (rleData && rleLen > 0) ? rleLen : 2;
    putU16(out + n + 1, static_cast<uint16_t>(rlePayload + 3));
    out[n + 3] = CMD_DISPLAY_IMAGE;
    putU16(out + n + 4, rlePayload);
    if (rleData && rleLen > 0) {
        memcpy(out + n + 6, rleData, rleLen);
    } else {
        out[n + 6] = 0x3F;
        out[n + 7] = 0x3F;
    }
    n += 6 + rlePayload;

    return n;
}

size_t encodeDisconnect(uint8_t* out, uint16_t seq, uint16_t ack) {
    // Engine frame with one disconnect packet (type 0x03, length 0, no ID byte).
    size_t n = putHeader(out, FRAME_ENGINE, seq, seq, ack);
    out[n] = PKT_DISCONNECT;
    putU16(out + n + 1, 0);
    return n + 3;
}

// ---- Decoding ------------------------------------------------------------------

bool decodeRobotFrame(const uint8_t* data, size_t len, RobotFrame& out) {
    if (len < FRAME_HEADER_SIZE || memcmp(data, FRAME_ID, sizeof(FRAME_ID)) != 0) {
        return false;
    }
    memset(&out, 0, sizeof(out));
    out.type = data[7];
    // Undo the +1 applied by the sender.
    out.seq = static_cast<uint16_t>(getU16(data + 10) - 1);
    out.ack = static_cast<uint16_t>(getU16(data + 12) - 1);
    out.availObjectType = -1;
    out.connObjectType = -1;

    if (out.type != FRAME_ROBOT) {
        return true;
    }

    // Robot frames contain packets: type (1) | length (2) | body (length bytes).
    size_t offset = FRAME_HEADER_SIZE;
    while (offset + 3 <= len) {
        uint8_t pktType = data[offset];
        uint16_t pktLen = getU16(data + offset + 1);
        offset += 3;
        if (offset + pktLen > len) {
            return false;  // truncated packet
        }
        if (pktType == PKT_CONNECT) {
            out.connectSeen = true;
        } else if (pktType == PKT_PING) {
            out.pingSeen = true;
        } else if (pktType == PKT_COMMAND && pktLen >= 1) {
            uint8_t cmdId = data[offset];
            const uint8_t* p = data + offset + 1;
            uint16_t bodyLen = static_cast<uint16_t>(pktLen - 1);
            if (cmdId == 0xB4 && bodyLen >= 8) {
                out.objectMovedSeen = true;
                out.movedObjectId = getU32(p + 4);
            } else if (cmdId == 0xB5 && bodyLen >= 8) {
                out.objectStoppedSeen = true;
                out.stoppedObjectId = getU32(p + 4);
            } else if (cmdId == 0xB6 && bodyLen >= 9) {
                out.objectTappedSeen = true;
                out.tappedObjectId = getU32(p + 4);
                out.tappedCount = p[8];
            } else if (cmdId == 0xC2) {
                out.delocalizedSeen = true;
            } else if (cmdId == 0xC6 && bodyLen >= 3) {
                out.pathEventSeen = true;
                out.pathEventId = getU16(p + 0);
                out.pathEventType = p[2];
            } else if (cmdId == 0xC9 && bodyLen >= 4) {
                out.hwInfoSeen = true;
                out.serialHead = getU32(p + 0);
            } else if (cmdId == 0xCD && bodyLen >= 12) {
                uint16_t dlen = getU16(p + 10);
                if (12 + dlen <= bodyLen) {
                    out.nvResultSeen = true;
                    out.nvTag = getU32(p + 0);
                    out.nvResult = static_cast<int8_t>(p[9]);
                    out.nvData = p + 12;
                    out.nvDataLen = dlen;
                }
            } else if (cmdId == 0xCE && bodyLen >= 9) {
                out.objectPowerSeen = true;
                out.powerObjectId = getU32(p + 0);
                out.powerBatteryLevel = p[8];
            } else if (cmdId == 0xD0 && bodyLen >= 13) {
                out.objectConnSeen = true;
                out.connObjectId = getU32(p + 0);
                out.connFactoryId = getU32(p + 4);
                out.connObjectType = static_cast<int32_t>(getU32(p + 8));
                out.connConnected = (p[12] != 0);
            } else if (cmdId == 0xD7 && bodyLen >= 9) {
                out.objectUpAxisSeen = true;
                out.upAxisObjectId = getU32(p + 4);
                out.upAxisValue = p[8];
            } else if (cmdId == 0xDB && bodyLen >= 1) {
                out.buttonSeen = true;
                out.buttonPressed = (p[0] != 0);
            } else if (cmdId == 0xED && bodyLen >= 8) {
                out.bodyInfoSeen = true;
                out.serialBody = getU32(p + 0);
                out.bodyHwVersion = getU32(p + 4);
            }
        } else if (pktType == PKT_EVENT && pktLen >= 1) {
            uint8_t eventId = data[offset];
            const uint8_t* p = data + offset + 1;
            uint16_t bodyLen = static_cast<uint16_t>(pktLen - 1);

            if (eventId == 0xF0 && bodyLen >= 80) {
                out.stateSeen = true;
                out.poseX = getFloat(p + 12);
                out.poseY = getFloat(p + 16);
                out.poseZ = getFloat(p + 20);
                out.poseAngleRad = getFloat(p + 24);
                out.posePitchRad = getFloat(p + 28);
                out.lwheelSpeed = getFloat(p + 32);
                out.rwheelSpeed = getFloat(p + 36);
                out.headAngleRad = getFloat(p + 40);
                out.liftAngleRad = getFloat(p + 44);
                out.accelX = getFloat(p + 48);
                out.accelY = getFloat(p + 52);
                out.accelZ = getFloat(p + 56);
                out.gyroX = getFloat(p + 60);
                out.gyroY = getFloat(p + 64);
                out.gyroZ = getFloat(p + 68);
                out.batteryVoltage = getFloat(p + 72);
                out.robotStatus = getU32(p + 76);
                if (bodyLen >= 88) {
                    out.cliffData[0] = getU16(p + 80);
                    out.cliffData[1] = getU16(p + 82);
                    out.cliffData[2] = getU16(p + 84);
                    out.cliffData[3] = getU16(p + 86);
                }
                if (bodyLen >= 91) {
                    out.currPathSegment = p[90];
                }
            } else if (eventId == 0xF1 && pktLen >= 13) {
                out.animStateSeen = true;
                out.audioFramesPlayed = static_cast<int32_t>(getU32(p + 8));
            } else if (eventId == 0xF2 && bodyLen >= 20) {
                uint16_t dlen = getU16(p + 18);
                if (20 + dlen <= bodyLen) {
                    out.imageChunkSeen = true;
                    out.imageId = getU32(p + 4);
                    out.imageEncoding = p[12];
                    out.imageResolution = p[13];
                    out.imageChunkCount = p[14];
                    out.chunkId = p[15];
                    out.chunkData = p + 20;
                    out.chunkDataLen = dlen;
                }
            } else if (eventId == 0xF3 && bodyLen >= 9) {
                out.objectAvailableSeen = true;
                out.availFactoryId = getU32(p + 0);
                out.availObjectType = static_cast<int32_t>(getU32(p + 4));
                out.availRssi = static_cast<int8_t>(p[8]);
            } else if (eventId == 0xF5 && bodyLen >= 20) {
                out.objectAccelSeen = true;
                out.accelObjectId = getU32(p + 4);
                out.objAccelX = getFloat(p + 8);
                out.objAccelY = getFloat(p + 12);
                out.objAccelZ = getFloat(p + 16);
            }
        }
        // Other packets (events, state updates) are skipped by length.
        offset += pktLen;
    }
    return true;
}

// ---- Sequence tracking ---------------------------------------------------------

void SendTracker::reset() {
    nextSeq_ = 0;
    expectedAck_ = 0;
    lastRobotSeq_ = 0;
}

uint16_t SendTracker::inFlight() const {
    return static_cast<uint16_t>((static_cast<uint32_t>(nextSeq_) + MAX_SEQ - expectedAck_) % MAX_SEQ);
}

bool SendTracker::canSend() const {
    return inFlight() < SEND_WINDOW_SIZE;
}

uint16_t SendTracker::take() {
    uint16_t seq = nextSeq_;
    nextSeq_ = static_cast<uint16_t>((nextSeq_ + 1) % MAX_SEQ);
    return seq;
}

void SendTracker::onRobotFrame(const RobotFrame& f) {
    if (f.seq < MAX_SEQ) {
        lastRobotSeq_ = f.seq;
    }
    // The robot's ack names the last packet of ours it has received.
    if (f.ack < MAX_SEQ) {
        uint16_t distance = static_cast<uint16_t>((static_cast<uint32_t>(f.ack) + MAX_SEQ - expectedAck_) % MAX_SEQ);
        if (distance < inFlight()) {
            expectedAck_ = static_cast<uint16_t>((f.ack + 1) % MAX_SEQ);
        }
    }
}

// ---- Driving helper --------------------------------------------------------------

// Returns (left, right) for a throttle r in 0..1 and angle theta in degrees.
// This is a direct port of XboxController/RCApp.get_motor_thrust in PyCozmo's rc.py,
// with one change: the output is clipped to 1.0. rc.py clips at 100 (a percentage),
// but its inputs are fractions, so the original never clips and can exceed full speed.
static void motorThrust(float r, float theta, float& left, float& right) {
    // Normalise theta to [-180, 180).
    theta = static_cast<float>(pyMod(theta + 180.0, 360.0) - 180.0);
    // Clamp r to [0, 1].
    if (r < 0.0f) r = 0.0f;
    if (r > 1.0f) r = 1.0f;

    float va = static_cast<float>(r * (45.0 - pyMod(theta, 90.0)) / 45.0);
    float vb = fminf(1.0f, fminf(2.0f * r + va, 2.0f * r - va));

    if (theta < -90.0f) {
        left = -vb;
        right = -va;
    } else if (theta < 0.0f) {
        left = -va;
        right = vb;
    } else if (theta < 90.0f) {
        left = vb;
        right = va;
    } else {
        left = va;
        right = -vb;
    }
}

void mixTankDrive(float throttle, float steering, float& left, float& right) {
    // Same steering convention as rc.py: positive steering turns the robot LEFT,
    // negative steering turns it RIGHT.
    // rc.py only turns while moving. For a classroom controller, a sideways push with
    // no forward/back input turns the robot on the spot (pivot), so handle that case here.
    if (throttle == 0.0f) {
        left = -steering;
        right = steering;
        if (left > 1.0f) left = 1.0f;
        if (left < -1.0f) left = -1.0f;
        if (right > 1.0f) right = 1.0f;
        if (right < -1.0f) right = -1.0f;
        return;
    }

    float r = throttle;
    float theta = -steering * 90.0f;
    if (r < 0.0f) {
        r = -r;
        theta += 180.0f;
    }
    motorThrust(r, theta, left, right);
}

}  // namespace cozmoproto
