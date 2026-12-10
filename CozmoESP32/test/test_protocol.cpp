/*
 * test_protocol.cpp
 *
 * Desktop unit test for CozmoProtocol. Build and run with:
 *   g++ -std=c++11 -Wall -I../src ../src/CozmoProtocol.cpp test_protocol.cpp -o test_protocol && ./test_protocol
 *
 * The expected bytes were generated with PyCozmo's own Python encoder
 * (pycozmo.frame.Frame and pycozmo.protocol_encoder), so passing this test means
 * the C++ encoder matches the reference implementation byte for byte.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "CozmoProtocol.h"

using namespace cozmoproto;

static int failures = 0;

static void toHex(const uint8_t* data, size_t len, char* out) {
    for (size_t i = 0; i < len; i++) {
        sprintf(out + 2 * i, "%02x", data[i]);
    }
    out[2 * len] = '\0';
}

static void expectHex(const char* name, const uint8_t* data, size_t len, const char* expected) {
    char actual[256];
    toHex(data, len, actual);
    if (strcmp(actual, expected) == 0) {
        printf("PASS  %s\n", name);
    } else {
        failures++;
        printf("FAIL  %s\n  expected %s\n  actual   %s\n", name, expected, actual);
    }
}

static void expectTrue(const char* name, bool value) {
    if (value) {
        printf("PASS  %s\n", name);
    } else {
        failures++;
        printf("FAIL  %s\n", name);
    }
}

static void expectNear(const char* name, float actual, float expected) {
    if (actual > expected - 1e-6f && actual < expected + 1e-6f) {
        printf("PASS  %s\n", name);
    } else {
        failures++;
        printf("FAIL  %s  expected %f actual %f\n", name, expected, actual);
    }
}

int main() {
    uint8_t buf[kMaxFrameSize];
    size_t n;

    // ---- Encoding: golden bytes from PyCozmo ----
    n = encodeReset(buf);
    expectHex("reset frame",
              buf, n, "434f5a0352450101010001000000");

    n = encodePing(buf, 1234.5, 7, 0);
    expectHex("ping frame",
              buf, n, "434f5a035245010b00000000010000000000004a9340070000000000000000");

    n = encodeDriveWheels(buf, 3, 5, 100.0f, -50.0f);
    expectHex("drive wheels (100, -50 mm/s), seq 3 ack 5",
              buf, n, "434f5a0352450107040004000600041100320000c842000048c20000000000000000");

    n = encodeMoveLift(buf, 4, 5, 0.8f);
    expectHex("move lift 0.8 rad/s, seq 4 ack 5",
              buf, n, "434f5a035245010705000500060004050034cdcc4c3f");

    n = encodeStopAllMotors(buf, 5, 5);
    expectHex("stop all motors, seq 5 ack 5",
              buf, n, "434f5a03524501070600060006000401003b");

    n = encodeDisconnect(buf, 6, 5);
    expectHex("disconnect, seq 6 ack 5",
              buf, n, "434f5a0352450107070007000600030000");

    // ---- LED & Cube encoding: golden bytes from PyCozmo ----
    expectTrue("rgbToCozmo16 red",   rgbToCozmo16(255, 0, 0)     == 0x7C00);
    expectTrue("rgbToCozmo16 green", rgbToCozmo16(0, 255, 0)     == 0x03E0);
    expectTrue("rgbToCozmo16 blue",  rgbToCozmo16(0, 0, 255)     == 0x001F);
    expectTrue("rgbToCozmo16 white", rgbToCozmo16(255, 255, 255) == 0x7FFF);
    expectTrue("limitCubeColor16 preserves pure red", limitCubeColor16(0x7C00) == 0x7C00);
    expectTrue("limitCubeColor16 scales full white within budget", limitCubeColor16(0x7FFF) < 0x7FFF);

    LightState lsRed = makeSolidLight(255, 0, 0);
    LightState lsGrn = makeSolidLight(0, 255, 0);
    LightState lsBlu = makeSolidLight(0, 0, 255);
    LightState lsOff{};
    n = encodeLightStateCenter(buf, 7, 5, lsRed, lsGrn, lsBlu);
    expectHex("LightStateCenter (R,G,B), seq 7 ack 5",
              buf, n, "434f5a035245010708000800060004200003007c007c000000000000e003e0030000000000001f001f0000000000000000");

    n = encodeLightStateSide(buf, 7, 5, lsRed, lsOff);
    expectHex("LightStateSide (Red,Off), seq 7 ack 5",
              buf, n, "434f5a035245010708000800060004160011007c007c0000000000000000000000000000000000");

    const uint16_t animCols[5] = { 0x7C00, 0x03E0, 0x001F, 0x7FFF, 0x0000 };
    n = encodeAnimBackpackLights(buf, 7, 5, animCols);
    expectHex("AnimBackpackLights, seq 7 ack 5",
              buf, n, "434f5a0352450107080008000600040b0098007ce0031f00ff7f0000");

    n = encodeObjectConnect(buf, 7, 5, 0x11223344u, 2);
    expectHex("ObjectConnect, seq 7 ack 5",
              buf, n, "434f5a0352450107080008000600040600054433221102");

    n = encodeCubeId(buf, 7, 5, 1u, 40);
    expectHex("CubeId, seq 7 ack 5",
              buf, n, "434f5a0352450107080008000600040600100100000028");

    LightState lsPulse = makePulseLight(255, 0, 0, 10, 12, 5, 6, -4, 0x001F);
    LightState cubeStates[4] = { lsPulse, lsOff, lsOff, lsOff };
    n = encodeCubeLights(buf, 7, 5, cubeStates);
    expectHex("CubeLights, seq 7 ack 5",
              buf, n, "434f5a035245010708000800060004290004007c1f000a0c0506fcff000000000000000000000000000000000000000000000000000000000000");

    // ---- Path, Cliff, Accel Stream, NV RAM encoding: golden bytes from PyCozmo ----
    n = encodeEnableStopOnCliff(buf, 7, 5, true);
    expectHex("EnableStopOnCliff(true)", buf, n, "434f5a03524501070800080006000402006001");

    n = encodeStreamObjectAccel(buf, 7, 5, 2u, true);
    expectHex("StreamObjectAccel(2, true)", buf, n, "434f5a0352450107080008000600040600080200000001");

    n = encodeTurnInPlaceAtSpeed(buf, 7, 5, 80.0f, 200.0f, 1);
    expectHex("TurnInPlaceAtSpeed", buf, n, "434f5a0352450107080008000600040b00330000a042000048430100");

    n = encodeClearPath(buf, 7, 5);
    expectHex("ClearPath", buf, n, "434f5a03524501070800080006000403003c0000");

    n = encodeAppendPathSegLine(buf, 7, 5, 0.0f, 0.0f, 100.0f, 0.0f, 80.0f, 200.0f, 200.0f);
    expectHex("AppendPathSegLine", buf, n, "434f5a0352450107080008000600041d003d00000000000000000000c842000000000000a0420000484300004843");

    n = encodeAppendPathSegPointTurn(buf, 7, 5, 0.0f, 0.0f, 1.5707963f, 0.05f, 2.0f, 10.0f, 10.0f);
    expectHex("AppendPathSegPointTurn", buf, n, "434f5a0352450107080008000600041e003f0000000000000000da0fc93fcdcc4c3d00000040000020410000204100");

    n = encodeExecutePath(buf, 7, 5, 1);
    expectHex("ExecutePath(1)", buf, n, "434f5a035245010708000800060004040041010000");

    n = encodeNvStorageRead(buf, 7, 5, NV_TAG_CAMERA_CALIB);
    expectHex("NvStorageOpReadCalib", buf, n, "434f5a0352450107080008000600040d0081010000800000000000000000");

    // ---- Decoding a robot frame with a connect packet ----
    // Header: type 9, first_seq 0 (sent as 1), seq 0 (sent as 1), ack OOB (sent as 0),
    // then a connect packet: type 0x02, length 0.
    const uint8_t connectFrame[] = {
        'C', 'O', 'Z', 0x03, 'R', 'E', 0x01,
        0x09,
        0x01, 0x00,  // first_seq + 1
        0x01, 0x00,  // seq + 1
        0x00, 0x00,  // ack + 1 (OOB)
        0x02, 0x00, 0x00,  // connect packet
    };
    RobotFrame rf;
    bool ok = decodeRobotFrame(connectFrame, sizeof(connectFrame), rf);
    expectTrue("decode connect frame: parses", ok);
    expectTrue("decode connect frame: connect seen", rf.connectSeen);
    expectTrue("decode connect frame: seq is 0", rf.seq == 0);
    expectTrue("decode connect frame: ack is OOB (0xFFFF)", rf.ack == 0xFFFF);

    // ---- Decoding a robot frame with a ping reply ----
    // Ping packet: type 0x0b, length 17, then 17 bytes of body.
    uint8_t pingReply[14 + 3 + 17];
    memcpy(pingReply, connectFrame, 14);
    pingReply[7] = 0x09;
    pingReply[10] = 0x05;  // seq = 4 (sent as 5)
    pingReply[12] = 0x04;  // ack = 3 (sent as 4)
    pingReply[14] = 0x0B;
    pingReply[15] = 17;
    pingReply[16] = 0;
    memset(pingReply + 17, 0, 17);
    ok = decodeRobotFrame(pingReply, sizeof(pingReply), rf);
    expectTrue("decode ping reply: parses", ok);
    expectTrue("decode ping reply: ping seen", rf.pingSeen);
    expectTrue("decode ping reply: seq is 4", rf.seq == 4);
    expectTrue("decode ping reply: ack is 3", rf.ack == 3);

    // Garbage must be rejected.
    const uint8_t bad[] = {'X', 'X', 'X', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    expectTrue("reject frame with wrong ID", !decodeRobotFrame(bad, sizeof(bad), rf));

    // ---- Decoding ObjectConnectionState (0xD0) and ObjectAvailable (0xF3) ----
    const uint8_t objConnFrame[] = {
        0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,
        0x04,0x0e,0x00,0xd0,0x01,0x00,0x00,0x00,0x44,0x33,0x22,0x11,0x03,0x00,0x00,0x00,0x01
    };
    ok = decodeRobotFrame(objConnFrame, sizeof(objConnFrame), rf);
    expectTrue("decode ObjectConnectionState: parses", ok && rf.objectConnSeen);
    expectTrue("decode ObjectConnectionState: fields",
               rf.connObjectId == 1 && rf.connFactoryId == 0x11223344u &&
               rf.connObjectType == 3 && rf.connConnected);

    const uint8_t objAvailFrame[] = {
        0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,
        0x05,0x0a,0x00,0xf3,0xdd,0xcc,0xbb,0xaa,0x02,0x00,0x00,0x00,0xc9
    };
    ok = decodeRobotFrame(objAvailFrame, sizeof(objAvailFrame), rf);
    expectTrue("decode ObjectAvailable: parses", ok && rf.objectAvailableSeen);
    expectTrue("decode ObjectAvailable: fields",
               rf.availFactoryId == 0xAABBCCDDu && rf.availObjectType == 2 && rf.availRssi == -55);

    const uint8_t btnFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x04,0x02,0x00,0xdb,0x01 };
    expectTrue("decode ButtonPressed", decodeRobotFrame(btnFrame, sizeof(btnFrame), rf) && rf.buttonSeen && rf.buttonPressed);

    const uint8_t pwrFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x04,0x0a,0x00,0xce,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x02 };
    expectTrue("decode ObjectPowerLevel", decodeRobotFrame(pwrFrame, sizeof(pwrFrame), rf) && rf.objectPowerSeen && rf.powerObjectId == 2 && rf.powerBatteryLevel == 2);

    const uint8_t tapFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x04,0x0d,0x00,0xb6,0x64,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x02,0x0a,0x00,0x01 };
    expectTrue("decode ObjectTapped", decodeRobotFrame(tapFrame, sizeof(tapFrame), rf) && rf.objectTappedSeen && rf.tappedObjectId == 2 && rf.tappedCount == 2);

    const uint8_t axisFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x04,0x0a,0x00,0xd7,0x64,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x05 };
    expectTrue("decode ObjectUpAxisChanged", decodeRobotFrame(axisFrame, sizeof(axisFrame), rf) && rf.objectUpAxisSeen && rf.upAxisObjectId == 2 && rf.upAxisValue == 5);

    const uint8_t pathFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x04,0x04,0x00,0xc6,0x01,0x00,0x02 };
    expectTrue("decode PathFollowingEvent", decodeRobotFrame(pathFrame, sizeof(pathFrame), rf) && rf.pathEventSeen && rf.pathEventId == 1 && rf.pathEventType == 2);

    const uint8_t accelFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x05,0x15,0x00,0xf5,0x64,0x00,0x00,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0xc0,0x3f,0x00,0x00,0x20,0xc0,0xcd,0xcc,0x1c,0x41 };
    expectTrue("decode ObjectAccel", decodeRobotFrame(accelFrame, sizeof(accelFrame), rf) && rf.objectAccelSeen && rf.accelObjectId == 2 && rf.objAccelX > 1.4f && rf.objAccelY < -2.4f && rf.objAccelZ > 9.7f);

    const uint8_t delocFrame[] = { 0x43,0x4f,0x5a,0x03,0x52,0x45,0x01,0x09,0x0b,0x00,0x0b,0x00,0x06,0x00,0x04,0x01,0x00,0xc2 };
    expectTrue("decode RobotDelocalized", decodeRobotFrame(delocFrame, sizeof(delocFrame), rf) && rf.delocalizedSeen);

    // ---- OutputAudio (0x8E) 762-byte frame ----
    {
        uint8_t samples[744];
        memset(samples, 0x55, sizeof(samples));
        uint8_t audioFrame[800];
        size_t an = encodeOutputAudio(audioFrame, 35, 100, samples);
        expectTrue("encodeOutputAudio size is 762", an == 762);
        const uint8_t expectedHdr[] = {
            0x43,0x4f,0x5a,0x03,0x52,0x45,0x01, 0x07,
            0x24,0x00, 0x24,0x00, 0x65,0x00,
            0x04, 0xe9,0x02, 0x8e, 0x55, 0x55
        };
        expectTrue("encodeOutputAudio header", memcmp(audioFrame, expectedHdr, sizeof(expectedHdr)) == 0);
        expectTrue("encodeOutputAudio tail byte", audioFrame[761] == 0x55);
    }

    // ---- Send window ----
    SendTracker t;
    t.reset();
    expectTrue("window starts empty", t.inFlight() == 0 && t.canSend());
    uint16_t s0 = t.take();
    uint16_t s1 = t.take();
    uint16_t s2 = t.take();
    expectTrue("seq numbers count up from 0", s0 == 0 && s1 == 1 && s2 == 2);
    expectTrue("3 packets in flight", t.inFlight() == 3);
    RobotFrame ackOne = {FRAME_ROBOT, 0, 1, false, false};  // robot acknowledges seq 1
    t.onRobotFrame(ackOne);
    expectTrue("ack of seq 1 leaves 1 in flight", t.inFlight() == 1);
    expectTrue("lastAckFromRobot tracks robot seq", t.lastAckFromRobot() == 0);

    t.reset();
    for (int i = 0; i < SEND_WINDOW_SIZE; i++) {
        t.take();
    }
    expectTrue("window full after 62 unacked packets", !t.canSend());

    // ---- Tank-drive mixing (matches rc.py behaviour) ----
    float l, r;
    mixTankDrive(0.0f, 0.0f, l, r);
    expectNear("mix: stopped -> left 0", l, 0.0f);
    expectNear("mix: stopped -> right 0", r, 0.0f);

    mixTankDrive(1.0f, 0.0f, l, r);
    expectNear("mix: forward -> left 1", l, 1.0f);
    expectNear("mix: forward -> right 1", r, 1.0f);

    mixTankDrive(-1.0f, 0.0f, l, r);
    expectNear("mix: reverse -> left -1", l, -1.0f);
    expectNear("mix: reverse -> right -1", r, -1.0f);

    mixTankDrive(0.0f, 1.0f, l, r);
    expectNear("mix: spin left -> left -1", l, -1.0f);
    expectNear("mix: spin left -> right 1", r, 1.0f);

    mixTankDrive(0.0f, -1.0f, l, r);
    expectNear("mix: spin right -> left 1", l, 1.0f);
    expectNear("mix: spin right -> right -1", r, -1.0f);

    mixTankDrive(1.0f, 1.0f, l, r);
    expectTrue("mix: never exceeds full speed", l <= 1.0f + 1e-6f && r <= 1.0f + 1e-6f
                                                 && l >= -1.0f - 1e-6f && r >= -1.0f - 1e-6f);

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL TESTS PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
