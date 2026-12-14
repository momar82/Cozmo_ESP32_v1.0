/*
 * CozmoProtocol.h
 *
 * Byte-level encoding and decoding for the original Anki Cozmo UDP protocol.
 * This file has NO Arduino dependencies, so it can be unit-tested on a PC.
 *
 * Wire format and message IDs are taken from PyCozmo (github.com/zayfod/pycozmo),
 * protocol firmware 2381. All multi-byte values are little-endian.
 */
#ifndef COZMO_PROTOCOL_H
#define COZMO_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

namespace cozmoproto {

// ---- Constants --------------------------------------------------------------

// Robot address and port (the robot is the Wi-Fi access point and UDP server).
constexpr uint16_t ROBOT_PORT = 5551;

// Sequence numbers. The robot uses 0xFFFF for out-of-band packets.
constexpr uint16_t OOB_SEQ = 0xFFFF;
constexpr uint16_t MAX_SEQ = 0xFFFE;

// Flow control: maximum number of unacknowledged command packets.
constexpr uint16_t SEND_WINDOW_SIZE = 62;

// Frame header: 7-byte ID, 1-byte type, then first_seq, seq and ack (2 bytes each).
constexpr size_t FRAME_HEADER_SIZE = 14;
constexpr uint8_t FRAME_ID[7] = {'C', 'O', 'Z', 0x03, 'R', 'E', 0x01};

// Frame types (engine = the controller, robot = Cozmo).
enum FrameType : uint8_t {
    FRAME_RESET = 0x01,
    FRAME_FIN = 0x03,
    FRAME_ENGINE = 0x07,
    FRAME_ROBOT = 0x09,
    FRAME_PING = 0x0B,
};

// Packet types inside a frame.
enum PacketType : uint8_t {
    PKT_CONNECT = 0x02,
    PKT_DISCONNECT = 0x03,
    PKT_COMMAND = 0x04,
    PKT_EVENT = 0x05,
    PKT_PING = 0x0B,
};

// Command IDs we use (see protocol_declaration.py in PyCozmo).
enum CommandId : uint8_t {
    CMD_LIGHT_STATE_CENTER = 0x03, // 3x LightState (30B) + 1B unknown (front, middle, rear RGB)
    CMD_CUBE_LIGHTS        = 0x04, // 4x LightState (40B) for selected cube/charger
    CMD_OBJECT_CONNECT     = 0x05, // uint32 factory_id + uint8 slot (0..4)
    CMD_STREAM_OBJECT_ACCEL = 0x08, // uint32 object_id + bool enable
    CMD_SET_ACCESSORY_DISCOVERY = 0x0A, // 1 bool: enable BLE cube discovery
    CMD_SET_HEAD_LIGHT     = 0x0B, // 1 bool: enable front IR headlight
    CMD_CUBE_ID            = 0x10, // uint32 object_id + uint8 rotation_period_frames
    CMD_LIGHT_STATE_SIDE   = 0x11, // 2x LightState (20B) + 1B unknown (left, right red-only)
    CMD_ENABLE             = 0x25, // no payload (system enable)
    CMD_DRIVE_WHEELS       = 0x32, // 4 floats: left mm/s, right mm/s, left accel, right accel
    CMD_TURN_IN_PLACE_SPEED = 0x33, // 2 floats + int16: speed, accel, dir
    CMD_MOVE_LIFT          = 0x34, // 1 float: lift speed in rad/s (positive = up)
    CMD_MOVE_HEAD          = 0x35, // 1 float: head speed in rad/s (positive = up)
    CMD_SET_LIFT_HEIGHT    = 0x36, // 4 floats + action_id: height_mm, max_speed, accel, duration
    CMD_SET_HEAD_ANGLE     = 0x37, // 4 floats + action_id: angle_rad, max_speed, accel, duration
    CMD_STOP_ALL_MOTORS    = 0x3B, // no payload
    CMD_CLEAR_PATH         = 0x3C, // uint16 unknown (0)
    CMD_APPEND_PATH_LINE   = 0x3D, // 7 floats: from_x, from_y, to_x, to_y, speed, accel, decel
    CMD_APPEND_PATH_ARC    = 0x3E, // 8 floats: cx, cy, r, start_rad, sweep_rad, speed, accel, decel
    CMD_APPEND_PATH_TURN   = 0x3F, // 7 floats + 1 bool: x, y, angle, tol, speed, accel, decel, unk
    CMD_EXECUTE_PATH       = 0x41, // uint16 event_id + bool unknown
    CMD_SET_ORIGIN         = 0x45, // 24 bytes (localization origin)
    CMD_SYNC_TIME          = 0x4B, // 8 bytes (system time sync)
    CMD_ENABLE_CAMERA      = 0x4C, // 2 bytes: image_send_mode, image_resolution
    CMD_ENABLE_STOP_CLIFF  = 0x60, // 1 bool: stop automatically at cliff
    CMD_SET_ROBOT_VOLUME   = 0x64, // 1 uint16_t: level (0..65535)
    CMD_ENABLE_COLOR_IMAGES = 0x66, // 1 bool: enable color images
    CMD_NV_STORAGE_OP      = 0x81, // uint32 tag + int32 len + uint8 op + uint8 unk + varray
    CMD_OUTPUT_AUDIO       = 0x8E, // 744 bytes of u-law audio samples
    CMD_OUTPUT_SILENCE     = 0x8F, // audio/display clock sync (no payload)
    CMD_DISPLAY_IMAGE      = 0x97, // variable length RLE image
    CMD_ANIM_BACKPACK_LIGHTS = 0x98, // 5x uint16 RGB555 (left, front, middle, rear, right)
    CMD_ENABLE_ANIMATION_STATE = 0x9F // animation subsystem enable (no payload)
};

// Robot status bitmask flags in RobotState (0xF0).
enum RobotStatusFlag : uint32_t {
    STATUS_IS_MOVING           = 0x0001u,
    STATUS_IS_CARRYING_BLOCK   = 0x0002u,
    STATUS_IS_PICKING_PLACING  = 0x0004u,
    STATUS_IS_PICKED_UP        = 0x0008u,
    STATUS_IS_FALLING          = 0x0020u,
    STATUS_IS_ANIMATING        = 0x0040u,
    STATUS_IS_PATHING          = 0x0080u,
    STATUS_LIFT_IN_POS         = 0x0100u,
    STATUS_HEAD_IN_POS         = 0x0200u,
    STATUS_IS_ON_CHARGER       = 0x1000u,
    STATUS_IS_CHARGING         = 0x2000u,
    STATUS_CLIFF_DETECTED      = 0x4000u,
    STATUS_ARE_WHEELS_MOVING   = 0x8000u,
};

constexpr uint32_t NV_TAG_CAMERA_CALIB = 0x80000001u;
constexpr int32_t  OBJ_TYPE_CHARGER    = 13;

// 10-byte hardware LED state used by backpack LEDs (0x03/0x11) and Light Cubes (0x04).
// 1 frame = 33.3 ms (30 fps). Colors are 15-bit RGB555: (r5 << 10) | (g5 << 5) | b5.
struct LightState {
    uint16_t onColor = 0;
    uint16_t offColor = 0;
    uint8_t  onFrames = 0;
    uint8_t  offFrames = 0;
    uint8_t  transitionOnFrames = 0;
    uint8_t  transitionOffFrames = 0;
    int16_t  offset = 0;
};

// Convert 8-bit RGB (0..255) into Cozmo's 15-bit RGB555 color format.
uint16_t rgbToCozmo16(uint8_t r, uint8_t g, uint8_t b);

// Scale an RGB555 color to fit a Light Cube's 4-LED power budget (prevents color clipping on white/yellow).
uint16_t limitCubeColor16(uint16_t color16);

// Helper builders for LightState structs.
LightState makeSolidLight(uint8_t r, uint8_t g, uint8_t b);
LightState makeCubeSolidLight(uint8_t r, uint8_t g, uint8_t b);
LightState makePulseLight(uint8_t r, uint8_t g, uint8_t b,
                          uint8_t onFrames, uint8_t offFrames,
                          uint8_t transOnFrames, uint8_t transOffFrames,
                          int16_t offset = 0, uint16_t offColor16 = 0);

// ---- Encoding ----------------------------------------------------------------
// Each encoder writes into `out` and returns the number of bytes written.
// `out` must hold at least `kMaxFrameSize` bytes.

constexpr size_t kMaxFrameSize = 96;

// Reset frame that starts a session. Sent until the robot answers with a connect packet.
size_t encodeReset(uint8_t* out);

// Ping frame. Sent every 500 ms to keep the robot connected (it disconnects after 5 s without pings).
size_t encodePing(uint8_t* out, double timeSentMs, uint32_t counter, uint16_t ack);

// Command frame carrying one command packet.
size_t encodeCommand(uint8_t* out, uint16_t seq, uint16_t ack, uint8_t commandId,
                     const uint8_t* payload, uint16_t payloadLen);

// Convenience encoders for the commands we use.
size_t encodeEnable(uint8_t* out, uint16_t seq, uint16_t ack);
size_t encodeSetOrigin(uint8_t* out, uint16_t seq, uint16_t ack);
size_t encodeSyncTime(uint8_t* out, uint16_t seq, uint16_t ack, uint32_t timestamp = 0);
size_t encodeSetHeadLight(uint8_t* out, uint16_t seq, uint16_t ack, bool enable);
size_t encodeLightStateCenter(uint8_t* out, uint16_t seq, uint16_t ack,
                              const LightState& front, const LightState& middle,
                              const LightState& rear, uint8_t unknown = 0);
size_t encodeLightStateSide(uint8_t* out, uint16_t seq, uint16_t ack,
                            const LightState& left, const LightState& right,
                            uint8_t unknown = 0);
size_t encodeAnimBackpackLights(uint8_t* out, uint16_t seq, uint16_t ack,
                                const uint16_t colors5[5]);
size_t encodeSetAccessoryDiscovery(uint8_t* out, uint16_t seq, uint16_t ack, bool enable);
size_t encodeObjectConnect(uint8_t* out, uint16_t seq, uint16_t ack,
                           uint32_t factoryId, uint8_t slot);
size_t encodeCubeId(uint8_t* out, uint16_t seq, uint16_t ack,
                    uint32_t objectId, uint8_t rotationPeriodFrames = 0);
size_t encodeCubeLights(uint8_t* out, uint16_t seq, uint16_t ack,
                        const LightState states4[4]);
size_t encodeStreamObjectAccel(uint8_t* out, uint16_t seq, uint16_t ack,
                               uint32_t objectId, bool enable);
size_t encodeTurnInPlaceAtSpeed(uint8_t* out, uint16_t seq, uint16_t ack,
                                float wheelSpeedMmps, float wheelAccelMmps2, int16_t direction);
size_t encodeClearPath(uint8_t* out, uint16_t seq, uint16_t ack);
size_t encodeAppendPathSegLine(uint8_t* out, uint16_t seq, uint16_t ack,
                               float fromX, float fromY, float toX, float toY,
                               float speedMmps, float accelMmps2, float decelMmps2);
size_t encodeAppendPathSegArc(uint8_t* out, uint16_t seq, uint16_t ack,
                              float centerX, float centerY, float radiusMm,
                              float startAngleRad, float sweepRad,
                              float speedMmps, float accelMmps2, float decelMmps2);
size_t encodeAppendPathSegPointTurn(uint8_t* out, uint16_t seq, uint16_t ack,
                                    float x, float y, float angleRad, float tolRad,
                                    float speedRadPerSec, float accelRadPerSec2, float decelRadPerSec2);
size_t encodeExecutePath(uint8_t* out, uint16_t seq, uint16_t ack, uint16_t eventId);
size_t encodeEnableStopOnCliff(uint8_t* out, uint16_t seq, uint16_t ack, bool enable);
size_t encodeNvStorageRead(uint8_t* out, uint16_t seq, uint16_t ack, uint32_t tag);
size_t encodeSetLiftHeight(uint8_t* out, uint16_t seq, uint16_t ack, float heightMm,
                           float maxSpeed = 3.0f, float accel = 20.0f, float duration = 0.0f);
size_t encodeSetHeadAngle(uint8_t* out, uint16_t seq, uint16_t ack, float angleRad,
                          float maxSpeed = 10.0f, float accel = 10.0f, float duration = 0.0f);
size_t encodeDriveWheels(uint8_t* out, uint16_t seq, uint16_t ack, float leftMmps, float rightMmps);
size_t encodeMoveLift(uint8_t* out, uint16_t seq, uint16_t ack, float radPerSec);
size_t encodeMoveHead(uint8_t* out, uint16_t seq, uint16_t ack, float radPerSec);
size_t encodeStopAllMotors(uint8_t* out, uint16_t seq, uint16_t ack);
size_t encodeSetRobotVolume(uint8_t* out, uint16_t seq, uint16_t ack, uint16_t volume);
size_t encodeEnableCamera(uint8_t* out, uint16_t seq, uint16_t ack, uint8_t sendMode = 1, uint8_t resolution = 4);
size_t encodeEnableColorImages(uint8_t* out, uint16_t seq, uint16_t ack, bool enable);
size_t encodeOutputAudio(uint8_t* out, uint16_t seq, uint16_t ack, const uint8_t* samples);
size_t encodeOutputSilence(uint8_t* out, uint16_t seq, uint16_t ack);
size_t encodeEnableAnimationState(uint8_t* out, uint16_t seq, uint16_t ack);
size_t encodeDisplayImage(uint8_t* out, uint16_t seq, uint16_t ack, const uint8_t* rleData, uint16_t rleLen);

// Combined Audio and Display frame (770+ bytes):
// Packs OutputAudio (0x8E, 744 samples) and DisplayImage (0x97, rleData or \x3F\x3F)
// into a single UDP datagram. This combined frame is REQUIRED by Cozmo hardware to latch
// the DAC DMA and synchronize audio with the head display.
size_t encodeAudioAndDisplay(uint8_t* out, uint16_t firstSeq, uint16_t lastSeq, uint16_t ack,
                             const uint8_t* audio744, const uint8_t* rleData = nullptr, uint16_t rleLen = 0);

// Combined Silence and Display frame (26+ bytes):
// Packs OutputSilence (0x8F) and DisplayImage (0x97, rleData or \x3F\x3F) into a single UDP datagram.
size_t encodeSilenceAndDisplay(uint8_t* out, uint16_t firstSeq, uint16_t lastSeq, uint16_t ack,
                               const uint8_t* rleData = nullptr, uint16_t rleLen = 0);

// Disconnect frame. Send it on exit so the robot stops cleanly.
size_t encodeDisconnect(uint8_t* out, uint16_t seq, uint16_t ack);

// ---- Decoding ------------------------------------------------------------------

struct RobotFrame {
    uint8_t type;        // FrameType
    uint16_t seq;        // last packet sequence number from the robot
    uint16_t ack;        // last of our packet sequence numbers the robot acknowledged
    bool connectSeen;    // true if the frame contained a connect packet
    bool pingSeen;       // true if the frame contained a ping reply
    bool animStateSeen;  // true if AnimationState event (0xF1) was seen
    int32_t audioFramesPlayed; // audio frame playback counter from robot

    // RobotState event (0xF0)
    bool stateSeen;
    float poseX;
    float poseY;
    float poseZ;
    float poseAngleRad;
    float posePitchRad;
    float lwheelSpeed;
    float rwheelSpeed;
    float headAngleRad;
    float liftAngleRad;
    float accelX;
    float accelY;
    float accelZ;
    float gyroX;
    float gyroY;
    float gyroZ;
    float batteryVoltage;
    uint32_t robotStatus;
    uint16_t cliffData[4];
    uint8_t currPathSegment;

    // ImageChunk event (0xF2) - points into the caller's UDP buffer
    bool imageChunkSeen;
    uint32_t imageId;
    uint8_t imageEncoding;
    uint8_t imageResolution;
    uint8_t imageChunkCount;
    uint8_t chunkId;
    const uint8_t* chunkData;
    uint16_t chunkDataLen;

    // ObjectAvailable event (0xF3) - nearby Light Cube / charger advertised via robot BLE
    bool objectAvailableSeen;
    uint32_t availFactoryId;
    int32_t availObjectType;  // 1=Cube1, 2=Cube2, 3=Cube3, 13=Charger
    int8_t availRssi;

    // ObjectConnectionState command (0xD0) - cube/charger connect confirmation
    bool objectConnSeen;
    uint32_t connObjectId;
    uint32_t connFactoryId;
    int32_t connObjectType;
    bool connConnected;

    // Backpack button (0xDB, v1.5+ hardware)
    bool buttonSeen;
    bool buttonPressed;

    // Cube sensor events (0xCE power, 0xB4/B5 moved, 0xB6 tapped, 0xD7 axis, 0xF5 accel)
    bool objectPowerSeen;
    uint32_t powerObjectId;
    uint8_t powerBatteryLevel;

    bool objectMovedSeen;
    uint32_t movedObjectId;
    bool objectStoppedSeen;
    uint32_t stoppedObjectId;

    bool objectTappedSeen;
    uint32_t tappedObjectId;
    uint8_t tappedCount;

    bool objectUpAxisSeen;
    uint32_t upAxisObjectId;
    uint8_t upAxisValue;

    bool objectAccelSeen;
    uint32_t accelObjectId;
    float objAccelX;
    float objAccelY;
    float objAccelZ;

    // Path & Localization & Hardware/NV Info
    bool delocalizedSeen;
    bool pathEventSeen;
    uint16_t pathEventId;
    uint8_t pathEventType;  // 0=started, 1=interrupted, 2=completed

    bool hwInfoSeen;
    uint32_t serialHead;
    bool bodyInfoSeen;
    uint32_t serialBody;
    uint32_t bodyHwVersion;

    bool nvResultSeen;
    uint32_t nvTag;
    int8_t nvResult;
    const uint8_t* nvData;
    uint16_t nvDataLen;
};

// Parses a datagram sent by the robot. Returns false if it is not a valid robot frame.
bool decodeRobotFrame(const uint8_t* data, size_t len, RobotFrame& out);

// ---- Sequence tracking ---------------------------------------------------------

// Tracks our outgoing command packets so we never exceed the robot's window.
// We do not retransmit lost packets: the joystick sends fresh commands continuously.
class SendTracker {
public:
    void reset();
    // True if a new command packet may be sent now.
    bool canSend() const;
    // Returns the sequence number for the next packet and advances the counter.
    uint16_t take();
    // Last sequence number that will be used in the ack field of our frames.
    uint16_t lastAckFromRobot() const { return lastRobotSeq_; }
    // Updates acknowledgements from a robot frame.
    void onRobotFrame(const RobotFrame& f);
    // Number of packets sent and not yet acknowledged.
    uint16_t inFlight() const;
    // Seq value that the next packet will get.
    uint16_t nextSeq() const { return nextSeq_; }

private:
    uint16_t nextSeq_ = 0;       // seq for the next packet we send
    uint16_t expectedAck_ = 0;   // oldest sequence number not yet acknowledged
    uint16_t lastRobotSeq_ = 0;  // robot's last packet seq (sent back in our ack field)
};

// ---- Driving helper (mirrors rc.py in PyCozmo) ----------------------------------

// Converts forward speed and steering (both -1..1) into left and right wheel
// factors (-1..1) using the same tank-drive mix as PyCozmo's rc.py.
// Positive steering turns the robot left (as in rc.py); negative turns it right.
void mixTankDrive(float throttle, float steering, float& left, float& right);

}  // namespace cozmoproto

#endif  // COZMO_PROTOCOL_H
