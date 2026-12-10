/*
 * CozmoHotspotController.ino
 *
 * All-in-One ESP32 (ESP-WROOM-32) Dual-Mode Hotspot, Vision & Cube Pickup Controller
 * for the original Anki Cozmo robot.
 *
 * Features:
 *   1. Dual-Mode Wi-Fi (WIFI_AP_STA):
 *      - STA connects to Cozmo's hotspot ("Cozmo_1054D8") & reliable UDP (172.31.1.1:5551).
 *      - SoftAP broadcasts "Cozmo_ESP32" (Pass: 12345678) hosting http://192.168.4.1.
 *   2. Onboard ESP32 Vision & Live Camera Stream:
 *      - Receives Cozmo's 320x240 grayscale camera frames over UDP.
 *      - Streams live JPEG frames at /api/cam.jpg with real-time bounding box overlay.
 *      - Detects Anki Light Cubes (Cube 1 Paperclip, Cube 2 Lamp, Cube 3 Deli Slicer)
 *        directly on the ESP32 (~8 FPS, 160x120 half-scale IDCT + template matching).
 *   3. Autonomous Cube Find, Move, Pick Up & Hold:
 *      - Searches 360 deg for Cube 3 (or any cube), visually servos straight into
 *        alignment, slides lift forks into the cube slots, lifts to 92 mm carry height,
 *        and holds the cube so you can carry it around or put it down on command.
 *   4. Full Manual Web, Serial, and optional Joystick Controls + Move Test.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <Update.h>
#include <CozmoClient.h>
#include <CozmoVision.h>
#include <math.h>

// ============================================================================
// Configuration Defaults
// ============================================================================
static const char* DEFAULT_COZMO_SSID = "cozmo_105408";
static const char* DEFAULT_COZMO_PASS = "322979-817041-59";

static const char* ALT_COZMO_SSID     = "Cozmo_1054D8";
static const char* ALT_COZMO_PASS     = "322979-8178041-59";

static const char* AP_SSID            = "Cozmo_ESP32";
static const char* AP_PASS            = "12345678";
static const IPAddress AP_IP(192, 168, 4, 1);
static const IPAddress AP_GW(192, 168, 4, 1);
static const IPAddress AP_MASK(255, 255, 255, 0);

static const int PIN_LED       = 2;
static const int PIN_JOY_X     = 34;
static const int PIN_JOY_Y     = 35;
static const int PIN_LIFT_UP   = 25;
static const int PIN_LIFT_DOWN = 26;

static const bool  INVERT_THROTTLE    = false;
static const bool  INVERT_STEERING    = false;
static const float JOY_DEADZONE       = 0.18f;
static const float DEFAULT_LIFT_SPEED = 1.1f;
static const float DEFAULT_HEAD_SPEED = 1.0f;

// Timing / watchdogs (ms)
static const uint32_t DRIVE_HOLD_WATCHDOG_MS = 700;
static const uint32_t DRIVE_TAP_STEP_MS      = 600;
static const uint32_t ACTUATOR_TAP_STEP_MS   = 500;
static const uint32_t MOTOR_MAX_RUN_MS       = 2500;
static const uint32_t WIFI_ATTEMPT_MS        = 10000;
static const uint32_t WIFI_RETRY_DELAY_MS    = 4000;
static const uint32_t VISION_MIN_INTERVAL_MS = 110;

// Cube handling geometry constants (matching PyCozmo cube_handling.py)
static const float LOOK_HEAD_ANGLE_RAD = -0.14f;  // -8 deg
static const float DOCK_HEAD_ANGLE_RAD = -0.30f;  // -17 deg
static const float LIFT_MIN_MM         = 32.0f;
static const float LIFT_CARRY_MM       = 92.0f;

// ============================================================================
// Global Objects & State
// ============================================================================
CozmoClient cozmo;
WebServer   server(80);
DNSServer   dnsServer;
Preferences prefs;

char cfgSsid[33] = "";
char cfgPass[65] = "";

String activeTargetSsid = "";
String activeTargetPass = "";
int    detectedChannel  = 1;

enum LinkState : uint8_t {
    LINK_SCAN_NEEDED = 0,
    LINK_WIFI_CONNECTING,
    LINK_COZMO_HANDSHAKE,
    LINK_CONNECTED,
    LINK_RETRY_WAIT
};

LinkState linkState       = LINK_SCAN_NEEDED;
uint32_t  linkStateMs     = 0;
bool      triedAltPass    = false;
bool      wasConnected    = false;
bool      headlightOn     = true;
bool      joystickEnabled = false;
bool      continuousMode  = false;

// ============================================================================
// Backpack & Light Cube LED State
// ============================================================================
enum LedMode : uint8_t {
    LED_OFF = 0,
    LED_SOLID,
    LED_BREATHE,
    LED_BLINK,
    LED_WAVE,
    LED_POLICE,
    LED_RAINBOW,
    LED_CUSTOM
};

LedMode  ledMode         = LED_BREATHE;
uint8_t  ledR            = 0;
uint8_t  ledG            = 210;
uint8_t  ledB            = 255;
bool     ledIncludeSides = false;
uint8_t  zoneF[3]        = { 255, 0, 0 };
uint8_t  zoneM[3]        = { 0, 255, 0 };
uint8_t  zoneR[3]        = { 0, 0, 255 };
float    ledRainbowHue   = 0.0f;
uint32_t lastRainbowMs   = 0;

// Motion control state
float    speedScale     = 0.75f;
float    cmdThrottle    = 0.0f;
float    cmdSteering    = 0.0f;
float    cmdLift        = 0.0f;
float    cmdHead        = 0.0f;
uint32_t driveExpireMs  = 0;
uint32_t liftExpireMs   = 0;
uint32_t headExpireMs   = 0;

int centreX = 2048;
int centreY = 2048;

int      soundVolumePct = 100;  // 0..100% (default MAX)
String   pendingSound   = "";
String   lastAction     = "Ready";

static inline uint16_t volumePctToU16(int pct) {
    pct = constrain(pct, 0, 100);
    return (pct >= 100) ? 65535u : static_cast<uint16_t>((pct * 65535L) / 100L);
}

// ============================================================================
// Vision & Autonomous Cube Pickup State
// ============================================================================
enum CubeMissionState : uint8_t {
    CM_IDLE = 0,
    CM_PREP,
    CM_SEARCH_WAIT,
    CM_SEARCH_TURN,
    CM_APPROACH,
    CM_FINAL_DOCK,
    CM_LIFT_CREEP,
    CM_LIFT_SETTLE,
    CM_HOLDING,
    CM_PUTDOWN_LOWER,
    CM_PUTDOWN_BACKOFF
};

CubeMissionState cubeState        = CM_IDLE;
uint32_t         cubeStateMs      = 0;
int              cubeTargetId     = 3;     // Default: Cube 3 (Deli Slicer)
bool             cubeStrictTarget = false; // Prefer Cube 3, or strict only Cube 3
int              cubeSearchSteps  = 0;
int              cubeHitStreak    = 0;
bool             cubeHeadTiltedDn = false;
uint32_t         cubeLastSeenMs   = 0;
float            cubeLastDistMm   = 200.0f;
float            cubeLastCx       = 0.0f;
uint32_t         cubeDockDurationMs = 700;

uint32_t         lastVisionMs     = 0;
uint32_t         visionFramesDone = 0;
cozmovision::CubeDetection lastDet;
cozmovision::MotionResult  lastMotion;
std::vector<uint8_t> grayHalfBuf;      // 19.2 KB current half-scale frame
std::vector<uint8_t> prevGrayHalfBuf;  // 19.2 KB previous frame for motion detection
bool hasPrevGray = false;

// ============================================================================
// Sensors Safety, Reactions, Living Eyes, Procedural Speech Anim, Face Track & Lab
// ============================================================================
bool     cliffSafetyOn     = true;
bool     reactionsEnabled  = false;
bool     livingEyesEnabled = false;
uint32_t lastBlinkMs       = 0;
bool     blinkClosed       = false;
uint32_t lastReactionMs    = 0;
bool     prevPickedUp      = false;
uint32_t prevBtnCount      = 0;
uint32_t prevCubeTaps[CozmoClient::MAX_CUBES] = {0};

// Procedural Speech Body Language (non-blocking port of cozmo-direct-control speech_anim.py)
bool     speechAnimActive   = false;
int      speechAnimTension  = 5;
uint32_t speechAnimEndMs    = 0;
uint32_t speechAnimNextMs   = 0;
int      speechAnimPhase    = 0;  // 0=idle, 1=outward, 2=inward
float    speechAnimHeadSpd  = 0.0f;
float    speechAnimLiftSpd  = 0.0f;
float    speechAnimWheelSpd = 0.0f;

// Face Tracking Bridge (receives cx,cy from browser MediaPipe.js or future ESP32-S3)
bool     faceTrackEnabled   = false;
bool     faceTrackVisible   = false;
float    faceTrackCx        = 0.0f;
float    faceTrackCy        = 0.0f;
uint32_t faceTrackSeenMs    = 0;

// Cozmo Lab Visual Program Runner (up to 24 blocks, executed non-blockingly on ESP32)
struct LabStep {
    String cmd;   // move, turn, arm, head, led, cubeled, mood, text, sound, speech, wait
    String arg1;
    String arg2;
    uint32_t durMs = 600;
};
std::vector<LabStep> labProgram;
bool     labRunning = false;
bool     labLoop    = false;
size_t   labIdx     = 0;
uint32_t labStepMs  = 0;
bool     labStepStarted = false;

// ============================================================================
// Scripted Movement Sequences (Test Move & Demo)
// ============================================================================
struct MotionStep {
    const char* label;
    float leftMmps;
    float rightMmps;
    float liftSpeed;
    float headSpeed;
    CozmoFace face;
    bool setFace;
    uint32_t durationMs;
};

static const MotionStep TEST_MOVE_STEPS[] = {
    { "1. Lift Arm UP",     0.0f,   0.0f,  1.4f,  0.5f, FACE_HAPPY,     true,  900 },
    { "2. Lift Arm DOWN",   0.0f,   0.0f, -1.4f,  0.0f, FACE_NEUTRAL,   false, 900 },
    { "3. Drive FORWARD",  90.0f,  90.0f,  0.0f,  0.0f, FACE_SURPRISED, true,  900 },
    { "   Pause",           0.0f,   0.0f,  0.0f,  0.0f, FACE_NEUTRAL,   false, 350 },
    { "4. Drive BACKWARD",-90.0f, -90.0f,  0.0f,  0.0f, FACE_WINK,      true,  900 },
    { "   Pause",           0.0f,   0.0f,  0.0f,  0.0f, FACE_NEUTRAL,   false, 350 },
    { "5. Spin LEFT",     -80.0f,  80.0f,  0.0f,  0.0f, FACE_HEARTS,    true,  700 },
    { "6. Spin RIGHT",     80.0f, -80.0f,  0.0f,  0.0f, FACE_HAPPY,     true,  700 },
    { "7. Head Nod UP",     0.0f,   0.0f,  0.0f,  0.9f, FACE_HAPPY,     false, 450 },
    { "8. Stop & Finish",   0.0f,   0.0f,  0.0f,  0.0f, FACE_HAPPY,     true,  250 }
};
static const int TEST_MOVE_COUNT = sizeof(TEST_MOVE_STEPS) / sizeof(TEST_MOVE_STEPS[0]);

static const MotionStep DEMO_STEPS[] = {
    { "Happy & Lift Up",    0.0f,   0.0f,  1.2f,  0.4f, FACE_HAPPY,     true,  1100 },
    { "Pause",              0.0f,   0.0f,  0.0f,  0.0f, FACE_NEUTRAL,   false,  500 },
    { "Lift Down",          0.0f,   0.0f, -1.2f,  0.0f, FACE_NEUTRAL,   true,  1100 },
    { "Forward",           75.0f,  75.0f,  0.0f,  0.0f, FACE_SURPRISED, true,  1000 },
    { "Pause",              0.0f,   0.0f,  0.0f,  0.0f, FACE_NEUTRAL,   false,  500 },
    { "Backward",         -75.0f, -75.0f,  0.0f,  0.0f, FACE_WINK,      true,  1000 },
    { "Pause",              0.0f,   0.0f,  0.0f,  0.0f, FACE_NEUTRAL,   false,  500 },
    { "Spin Left",        -70.0f,  70.0f,  0.0f,  0.0f, FACE_HEARTS,    true,   900 },
    { "Spin Right",        70.0f, -70.0f,  0.0f,  0.0f, FACE_HAPPY,     true,   900 },
    { "Rest",               0.0f,   0.0f,  0.0f,  0.0f, FACE_NEUTRAL,   true,  1500 }
};
static const int DEMO_STEP_COUNT = sizeof(DEMO_STEPS) / sizeof(DEMO_STEPS[0]);

bool     testMoveActive = false;
bool     demoActive     = false;
int      seqStepIdx     = 0;
uint32_t seqStepMs      = 0;

// ============================================================================
// Web Control Panel HTML (PROGMEM)
// ============================================================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Cozmo ESP32 Controller</title>
<style>
  :root {
    --bg: #0f172a;
    --card: #1e293b;
    --border: #334155;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --danger: #ef4444;
    --purple: #8b5cf6;
    --text: #f1f5f9;
    --muted: #94a3b8;
  }
  * { box-sizing: border-box; -webkit-user-select: none; user-select: none; -webkit-tap-highlight-color: transparent; }
  body {
    margin: 0; padding: 12px; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg); color: var(--text); max-width: 720px; margin-inline: auto;
  }
  h1 { margin: 0 0 8px; font-size: 1.25rem; display: flex; align-items: center; justify-content: space-between; gap: 8px; }
  .badge {
    font-size: 0.76rem; padding: 4px 10px; border-radius: 999px; font-weight: 700;
    background: #334155; color: #e2e8f0; white-space: nowrap;
  }
  .badge.ok { background: rgba(34,197,94,0.2); color: #4ade80; border: 1px solid #22c55e; }
  .badge.warn { background: rgba(245,158,11,0.2); color: #fbbf24; border: 1px solid #f59e0b; }
  .badge.err { background: rgba(239,68,68,0.2); color: #f87171; border: 1px solid #ef4444; }
  .card {
    background: var(--card); border: 1px solid var(--border); border-radius: 14px;
    padding: 14px; margin-bottom: 12px;
  }
  .card h2 { margin: 0 0 10px; font-size: 0.9rem; color: var(--accent); text-transform: uppercase; letter-spacing: .04em; }
  .status-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 6px 12px; font-size: 0.83rem; }
  .status-grid span { color: var(--muted); }
  .feedback {
    margin-top: 8px; padding: 7px 10px; border-radius: 8px; background: #0f172a;
    border: 1px solid var(--border); font-size: 0.8rem; color: #7dd3fc; font-family: monospace;
  }
  .cam-wrap {
    position: relative; width: 100%; max-width: 360px; aspect-ratio: 4 / 3;
    margin: 0 auto 10px; background: #020617; border: 1px solid var(--border);
    border-radius: 10px; overflow: hidden; display: flex; align-items: center; justify-content: center;
  }
  .cam-wrap canvas { width: 100%; height: 100%; display: block; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 340px; margin: 0 auto 10px; }
  button {
    border: 1px solid var(--border); background: #0f172a; color: var(--text);
    border-radius: 12px; padding: 13px 8px; font-size: 0.92rem; font-weight: 600;
    cursor: pointer; touch-action: none; transition: transform .06s, background .12s;
  }
  button:active, button.active { transform: scale(0.96); background: #0284c7; border-color: var(--accent); }
  button.stop { background: #7f1d1d; border-color: var(--danger); color: #fecaca; }
  button.stop:active { background: var(--danger); }
  button.primary { background: #0369a1; border-color: var(--accent); }
  button.ok { background: #14532d; border-color: var(--ok); color: #dcfce7; }
  button.purple { background: #4c1d95; border-color: var(--purple); color: #ede9fe; }
  .row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
  .row > button { flex: 1 1 85px; padding: 11px 8px; font-size: 0.86rem; }
  .split { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .col { display: flex; flex-direction: column; gap: 8px; }
  .slider-wrap { display: flex; align-items: center; gap: 10px; margin-top: 8px; font-size: 0.88rem; }
  input[type=range] { flex: 1; accent-color: var(--accent); }
  input[type=text], input[type=password] {
    width: 100%; padding: 10px 12px; border-radius: 10px; border: 1px solid var(--border);
    background: #0f172a; color: var(--text); font-size: 0.92rem;
    -webkit-user-select: text; user-select: text;
  }
  .net-list { margin-top: 8px; max-height: 150px; overflow-y: auto; display: flex; flex-direction: column; gap: 6px; }
  .net-item {
    display: flex; justify-content: space-between; align-items: center; padding: 8px 10px;
    background: #0f172a; border: 1px solid var(--border); border-radius: 8px; font-size: 0.85rem;
  }
  .net-item.cozmo { border-color: var(--ok); }
  .small { font-size: 0.78rem; color: var(--muted); }
  .swatch-row { display: flex; gap: 6px; flex-wrap: wrap; align-items: center; margin-bottom: 8px; }
  .swatch {
    width: 34px; height: 34px; border-radius: 50%; border: 2px solid var(--border);
    padding: 0; flex: 0 0 34px;
  }
  .color-input {
    width: 44px; height: 36px; border: 1px solid var(--border); border-radius: 8px;
    background: #0f172a; padding: 2px; cursor: pointer;
  }
  .zone-box {
    display: flex; align-items: center; gap: 6px; font-size: 0.8rem; color: var(--muted);
    background: #0f172a; padding: 6px 8px; border-radius: 10px; border: 1px solid var(--border);
  }
  .cube-card {
    padding: 10px; background: #0f172a; border: 1px solid var(--border);
    border-radius: 12px; margin-bottom: 8px;
  }
  .cube-card.conn { border-color: var(--ok); }
  .cube-hdr {
    display: flex; justify-content: space-between; align-items: center; gap: 8px;
    font-size: 0.86rem; margin-bottom: 6px;
  }
  .cube-ctrl { display: flex; gap: 5px; flex-wrap: wrap; align-items: center; margin-top: 6px; }
  .mini-sw {
    width: 26px; height: 26px; border-radius: 50%; border: 2px solid var(--border);
    padding: 0; flex: 0 0 26px;
  }
  .mini-btn { padding: 6px 8px; font-size: 0.76rem; border-radius: 8px; flex: 1 1 52px; }
  .guide-box {
    background: #0f172a; border: 1px solid var(--border); border-radius: 10px;
    padding: 9px 11px; margin-bottom: 10px; font-size: 0.8rem; color: var(--muted); line-height: 1.45;
  }
  .guide-box b { color: var(--text); }
  .tabs { display: flex; gap: 6px; margin-bottom: 12px; flex-wrap: wrap; }
  .tab-btn { flex: 1 1 82px; padding: 9px 6px; font-size: 0.8rem; border-radius: 10px; }
  .tab-btn.on { background: #0369a1; border-color: var(--accent); color: #fff; }
  .tab-pane { display: none; }
  .tab-pane.on { display: block; }
  .lab-item {
    display: flex; justify-content: space-between; align-items: center; gap: 6px;
    padding: 6px 9px; background: #0f172a; border: 1px solid var(--border);
    border-radius: 8px; margin-bottom: 5px; font-size: 0.8rem; font-family: monospace;
  }
</style>
</head>
<body>
  <h1>
    <span>Cozmo ESP32 Control</span>
    <span id="connBadge" class="badge warn">Checking...</span>
  </h1>

  <div class="card">
    <div class="status-grid">
      <div><span>Cozmo Wi-Fi:</span> <b id="stSsid">-</b></div>
      <div><span>Link:</span> <b id="stState">-</b></div>
      <div><span>Battery / Signal:</span> <b id="stBatt">-</b></div>
      <div><span>Packets:</span> <b id="stPkts">-</b></div>
    </div>
    <div id="cmdLog" class="feedback">Ready &mdash; tap for a step move, or hold to keep moving.</div>
  </div>

  <div class="tabs">
    <button class="tab-btn on" data-tab="leds" onclick="showTab('leds')">LEDs &amp; Cubes</button>
    <button class="tab-btn" data-tab="drive" onclick="showTab('drive')">Drive &amp; HUD</button>
    <button class="tab-btn" data-tab="sensors" onclick="showTab('sensors')">Sensors</button>
    <button class="tab-btn" data-tab="lab" onclick="showTab('lab')">Lab &amp; AI</button>
    <button class="tab-btn" data-tab="sys" onclick="showTab('sys')">Wi-Fi &amp; OTA</button>
  </div>

  <div id="pane-leds" class="tab-pane on">
  <div class="card">
    <h2>1. Cozmo Robot LED Control (Backpack + Headlight)</h2>
    <div class="swatch-row">
      <input id="ledPicker" class="color-input" type="color" value="#00d2ff" onchange="setLedHex(this.value)">
      <button class="swatch" style="background:#ef4444" title="Red" onclick="setLedHex('#ff0000')"></button>
      <button class="swatch" style="background:#22c55e" title="Green" onclick="setLedHex('#00ff00')"></button>
      <button class="swatch" style="background:#3b82f6" title="Blue" onclick="setLedHex('#0000ff')"></button>
      <button class="swatch" style="background:#06b6d4" title="Cyan" onclick="setLedHex('#00ffff')"></button>
      <button class="swatch" style="background:#eab308" title="Yellow" onclick="setLedHex('#ffff00')"></button>
      <button class="swatch" style="background:#f97316" title="Orange" onclick="setLedHex('#ff6a00')"></button>
      <button class="swatch" style="background:#a855f7" title="Purple" onclick="setLedHex('#c800ff')"></button>
      <button class="swatch" style="background:#ffffff" title="White" onclick="setLedHex('#ffffff')"></button>
      <button style="padding:8px 10px;font-size:0.8rem;" onclick="setLedMode('off')">OFF</button>
    </div>
    <div class="row" style="margin-bottom:8px;">
      <button onclick="setLedMode('solid')">Solid</button>
      <button onclick="setLedMode('breathe')">Breathe</button>
      <button onclick="setLedMode('blink')">Blink</button>
      <button onclick="setLedMode('wave')">Wave</button>
      <button class="purple" onclick="setLedMode('police')">Police</button>
      <button class="primary" onclick="setLedMode('rainbow')">Rainbow</button>
    </div>
    <div class="row" style="margin-bottom:8px;">
      <div class="zone-box">F<input id="zF" class="color-input" style="width:30px;height:26px" type="color" value="#ff0000"></div>
      <div class="zone-box">M<input id="zM" class="color-input" style="width:30px;height:26px" type="color" value="#00ff00"></div>
      <div class="zone-box">R<input id="zR" class="color-input" style="width:30px;height:26px" type="color" value="#0000ff"></div>
      <button style="flex:1 1 85px;padding:9px 8px;font-size:0.8rem;" onclick="applyZones()">3-Zone RGB</button>
    </div>
    <div class="row" style="margin-bottom:6px;">
      <button id="btnSides" onclick="toggleSides()">Sides (Red): OFF</button>
      <button id="btnLight" onclick="toggleLight()">Headlight: ON</button>
    </div>
    <div class="small">
      Mode: <b id="stLedMode">BREATHE</b> &middot; 3 center RGB LEDs (Front/Mid/Rear) + 2 outer red-only side LEDs + front IR headlight.
    </div>
  </div>

  <div class="card">
    <h2>2. Light Cubes LED Control (All 3 Cubes via Cozmo BLE)</h2>
    <div class="guide-box">
      <b>How to connect &amp; control all 3 cubes:</b><br>
      1. Ensure top badge is <b>COZMO CONNECTED</b> &amp; place cubes near Cozmo (tap/shake a cube if sleeping).<br>
      2. Click <b>Connect All Cubes</b> (or connect one by one below &mdash; each cube is tracked by its unique S/N, even if two share the same symbol).<br>
      3. Once <b>CONNECTED</b>, pick a color &amp; effect per cube or control all 3 together!
    </div>
    <div class="row" style="margin-bottom:8px;">
      <button class="ok" onclick="connectCubeBtn(0,1)">Connect All Cubes</button>
      <button onclick="connectCubeBtn(0,0)">Disconnect All</button>
      <button class="primary" onclick="api('/api/cube/demo','3-Cube RGB Demo')">RGB Demo (1/2/3)</button>
      <button style="flex:0 0 auto;padding:11px 10px;" onclick="api('/api/cube/discover','Scan Cubes')">Scan</button>
    </div>
    <div class="cube-card" style="margin-bottom:10px;border-color:var(--accent);">
      <div class="cube-hdr">
        <span><b>All Connected Cubes Together</b></span>
        <span id="stCubeCounts" class="small">0 / 0 connected</span>
      </div>
      <div class="cube-ctrl">
        <input id="cubeAllPicker" class="color-input" style="width:36px;height:28px" type="color" value="#00ffff" onchange="setCubeLed(0,this.value,'solid')">
        <button class="mini-sw" style="background:#ef4444" onclick="setCubeLed(0,'#ff0000','solid')"></button>
        <button class="mini-sw" style="background:#22c55e" onclick="setCubeLed(0,'#00ff00','solid')"></button>
        <button class="mini-sw" style="background:#3b82f6" onclick="setCubeLed(0,'#0000ff','solid')"></button>
        <button class="mini-sw" style="background:#06b6d4" onclick="setCubeLed(0,'#00ffff','solid')"></button>
        <button class="mini-sw" style="background:#eab308" onclick="setCubeLed(0,'#ffff00','solid')"></button>
        <button class="mini-sw" style="background:#a855f7" onclick="setCubeLed(0,'#c800ff','solid')"></button>
        <button class="mini-sw" style="background:#ffffff" onclick="setCubeLed(0,'#ffffff','solid')"></button>
      </div>
      <div class="cube-ctrl">
        <button class="mini-btn" onclick="setCubeLed(0,null,'solid')">Solid</button>
        <button class="mini-btn" onclick="setCubeLed(0,null,'pulse')">Pulse</button>
        <button class="mini-btn" onclick="setCubeLed(0,null,'blink')">Blink</button>
        <button class="mini-btn primary" onclick="setCubeLed(0,null,'spin')">Spin</button>
        <button class="mini-btn" onclick="setCubeLed(0,null,'off')">Off</button>
      </div>
    </div>
    <div id="cubeList">
      <div class="small">Listening for nearby Light Cubes via Cozmo BLE...</div>
    </div>
  </div>
  </div><!-- /pane-leds -->

  <div id="pane-drive" class="tab-pane">
  <div class="card">
    <h2>Direct Drive HUD, Camera &amp; Cube Pickup</h2>
    <div class="cam-wrap">
      <canvas id="camCanvas" width="320" height="240"></canvas>
    </div>
    <div class="status-grid" style="margin-bottom:10px;">
      <div><span>Cube Mission:</span> <b id="stCubeState">IDLE</b></div>
      <div><span>Vision:</span> <b id="stCubeDet">No cube</b></div>
    </div>
    <div class="row" style="margin-bottom:8px;">
      <button class="purple" onclick="startCubePickup(3)">&#128230; Find &amp; Hold Cube 3</button>
      <button class="primary" onclick="startCubePickup(0)">&#128230; Any Cube</button>
      <button class="ok" onclick="putDownCube()">&#11015; Put Down</button>
    </div>
    <div class="row">
      <button id="btnCam" onclick="toggleCamera()">Camera Live: OFF</button>
      <button id="btnTestMove" onclick="runMoveTest()">&#9654; Move Test</button>
      <button class="stop" onclick="stopAll()">&#9632; STOP</button>
    </div>
  </div>

  <div class="card">
    <h2>Drive (Click = Step | Hold = Continuous | WASD / Arrows)</h2>
    <div class="dpad">
      <button data-drive="1,0.5">&#8598; Arc L</button>
      <button data-drive="1,0">&#9650; Fwd</button>
      <button data-drive="1,-0.5">&#8599; Arc R</button>
      <button data-drive="0,1">&#9664; Left</button>
      <button class="stop" onclick="stopAll()">&#9632; STOP</button>
      <button data-drive="0,-1">Right &#9654;</button>
      <div></div>
      <button data-drive="-1,0">&#9660; Back</button>
      <div></div>
    </div>
    <div class="slider-wrap">
      <span>Speed: <b id="spdLbl">75%</b></span>
      <input id="spdSlider" type="range" min="20" max="100" step="5" value="75" oninput="setSpeed(this.value)">
    </div>
    <div class="row" style="margin-top:8px;">
      <button onclick="sendSimple('/api/path?move=100','Path +100mm')">+10cm</button>
      <button onclick="sendSimple('/api/path?move=-100','Path -100mm')">-10cm</button>
      <button onclick="sendSimple('/api/path?turn=90','Turn +90deg')">Turn 90&deg; L</button>
      <button onclick="sendSimple('/api/path?turn=-90','Turn -90deg')">Turn 90&deg; R</button>
    </div>
  </div>

  <div class="card">
    <h2>Arm (Lift) &amp; Head</h2>
    <div class="split">
      <div class="col">
        <button data-lift="1">&#9650; Arm UP (U)</button>
        <button onclick="sendSimple('/api/lift?v=0','Arm Stop')">&#9632; Arm Stop</button>
        <button data-lift="-1">&#9660; Arm DOWN (J)</button>
      </div>
      <div class="col">
        <button data-head="1">&#9650; Head UP (I)</button>
        <button onclick="sendSimple('/api/head?v=0','Head Stop')">&#9632; Head Stop</button>
        <button data-head="-1">&#9660; Head DOWN (M)</button>
      </div>
    </div>
    <div class="row" style="margin-top:10px;">
      <button id="btnDemo" class="primary" onclick="toggleDemo()">Loop Demo: OFF</button>
      <button id="btnEyes" onclick="toggleEyes()">Living Eyes: OFF</button>
      <button id="btnReact" onclick="toggleReact()">Reactions: OFF</button>
    </div>
  </div>

  <div class="card">
    <h2>OLED Screen Faces, Moods &amp; Text</h2>
    <div class="row" style="margin-bottom:8px;">
      <button onclick="sendSimple('/api/mood?name=HAPPY','Mood HAPPY')">Happy</button>
      <button onclick="sendSimple('/api/mood?name=EXCITED','Mood EXCITED')">Excited</button>
      <button onclick="sendSimple('/api/mood?name=SURPRISED','Mood SURPRISED')">Surprised</button>
      <button onclick="sendSimple('/api/mood?name=ANGRY','Mood ANGRY')">Angry</button>
      <button onclick="sendSimple('/api/mood?name=SAD','Mood SAD')">Sad</button>
      <button onclick="sendSimple('/api/mood?name=SLEEP','Mood SLEEP')">Sleep</button>
      <button onclick="sendSimple('/api/face?name=HEARTS','Face HEARTS')">Hearts</button>
      <button onclick="sendSimple('/api/face?name=WINK','Face WINK')">Wink</button>
    </div>
    <div class="row">
      <input id="oledMsg" type="text" placeholder="Text for Cozmo screen (use | for new line)" maxlength="32">
      <button class="primary" style="flex:0 0 95px;" onclick="sendText()">Show</button>
    </div>
  </div>

  <div class="card">
    <h2>Voice, Sound Effects &amp; Songs</h2>
    <div class="row" style="align-items:center;margin-bottom:10px;">
      <span class="small" style="min-width:92px;">Volume: <b id="volLbl">100%</b></span>
      <input id="volSlider" type="range" min="0" max="100" value="100" oninput="document.getElementById('volLbl').textContent=this.value+'%';" onchange="setVol(this.value)">
      <button style="flex:0 0 auto;padding:6px 10px;" onclick="setVol(0)">Mute</button>
      <button style="flex:0 0 auto;padding:6px 10px;" onclick="setVol(50)">50%</button>
      <button class="ok" style="flex:0 0 auto;padding:6px 10px;" onclick="setVol(100)">MAX</button>
    </div>
    <div class="row" style="margin-bottom:8px;">
      <button class="ok" onclick="sendSimple('/api/sound?name=HELLO','Voice HELLO')">Say Hello!</button>
      <button onclick="sendSimple('/api/sound?name=HAPPY','Happy Chirp')">Chirp</button>
      <button onclick="sendSimple('/api/sound?name=BEEP','Beep')">Beep</button>
      <button onclick="sendSimple('/api/sound?name=SIREN','Siren')">Siren</button>
      <button onclick="sendSimple('/api/sound?name=LASER','Laser')">Laser</button>
    </div>
    <div class="row">
      <button class="primary" onclick="sendSimple('/api/sound?name=STARWARS','Song Star Wars')">Star Wars</button>
      <button class="primary" onclick="sendSimple('/api/sound?name=MARIO','Song Mario')">Mario</button>
      <button class="primary" onclick="sendSimple('/api/sound?name=BIRTHDAY','Song Birthday')">Birthday</button>
      <button class="primary" onclick="sendSimple('/api/sound?name=ODE','Song Ode to Joy')">Ode to Joy</button>
    </div>
  </div>
  </div><!-- /pane-drive -->

  <div id="pane-sensors" class="tab-pane">
  <div class="card">
    <h2>Live Robot Sensors &amp; Localization</h2>
    <div class="status-grid" style="margin-bottom:10px;">
      <div><span>Pose (X, Y):</span> <b id="sPose">-</b></div>
      <div><span>Heading / Pitch:</span> <b id="sAng">-</b></div>
      <div><span>Head / Lift:</span> <b id="sJoint">-</b></div>
      <div><span>Cliff Raw [4]:</span> <b id="sCliff">-</b></div>
      <div><span>Accel (mm/s&sup2;):</span> <b id="sAcc">-</b></div>
      <div><span>Gyro (rad/s):</span> <b id="sGyro">-</b></div>
      <div><span>Backpack Btn:</span> <b id="sBtn">-</b></div>
      <div><span>Flags:</span> <b id="sFlags">-</b></div>
      <div><span>Motion Vision:</span> <b id="sMotion">-</b></div>
      <div><span>Cam Calib (NV):</span> <b id="sCalib">-</b></div>
    </div>
    <div class="row">
      <button id="btnCliffSafe" class="ok" onclick="toggleCliff()">Cliff Auto-Stop: ON</button>
      <button onclick="sendSimple('/api/path?origin=1','Reset Origin')">Reset Origin</button>
      <button onclick="sendSimple('/api/calib','Read NV Calib')">Read NV Calib</button>
    </div>
  </div>
  </div><!-- /pane-sensors -->

  <div id="pane-lab" class="tab-pane">
  <div class="card">
    <h2>Cozmo Lab (Visual Block Programming)</h2>
    <div class="row" style="margin-bottom:8px;">
      <select id="labCmd" style="padding:9px;border-radius:10px;background:#0f172a;color:var(--text);border:1px solid var(--border);flex:1 1 110px;">
        <option value="move">Move (mm)</option>
        <option value="turn">Turn (deg)</option>
        <option value="arm">Arm (0..10)</option>
        <option value="head">Head (0..10)</option>
        <option value="led">Robot LED</option>
        <option value="cubeled">Cube LED</option>
        <option value="mood">Mood</option>
        <option value="text">OLED Text</option>
        <option value="sound">Song/Sound</option>
        <option value="speech">Speech Anim</option>
        <option value="wait">Wait (ms)</option>
      </select>
      <input id="labArg1" type="text" placeholder="Value (e.g. 100, cyan, HAPPY)" style="flex:1 1 120px;">
      <input id="labArg2" type="text" placeholder="Arg2 (opt)" style="flex:0 1 85px;">
      <button class="primary" style="flex:0 0 auto;padding:10px 12px;" onclick="addLabStep()">+ Add</button>
    </div>
    <div id="labList" style="margin-bottom:8px;"><div class="small">Add blocks above or load a preset to run directly on ESP32.</div></div>
    <div class="row">
      <button class="ok" onclick="runLab(false)">&#9654; Run Once</button>
      <button class="primary" onclick="runLab(true)">&#8635; Run Loop</button>
      <button onclick="loadLabPreset()">Preset</button>
      <button onclick="clearLab()">Clear</button>
      <button class="stop" onclick="stopAll()">&#9632; Stop</button>
    </div>
  </div>

  <div class="card">
    <h2>LLM Tag Runner &amp; Procedural Speech Body Language</h2>
    <div class="col" style="margin-bottom:8px;">
      <input id="llmInput" type="text" value="[mood:happy] [led:cyan] [action:move:80] [action:turn_left:90] [speech7:Hello!]">
    </div>
    <div class="row" style="margin-bottom:10px;">
      <button class="purple" onclick="runLlmTags()">Execute LLM Tags</button>
    </div>
    <div class="slider-wrap" style="margin-bottom:8px;">
      <span>Speech Tension: <b id="tenLbl">6</b>/10</span>
      <input id="tenSlider" type="range" min="1" max="10" value="6" oninput="document.getElementById('tenLbl').textContent=this.value">
      <button class="primary" style="flex:0 0 auto;padding:9px 12px;" onclick="runSpeechAnim()">Play Gesture</button>
    </div>
  </div>
  </div><!-- /pane-lab -->

  <div id="pane-sys" class="tab-pane">
  <div class="card">
    <h2>Cozmo Wi-Fi Connection</h2>
    <div class="col" style="margin-bottom:8px;">
      <input id="cfgSsid" type="text" placeholder="Cozmo Wi-Fi SSID (e.g. Cozmo_1054D8)">
      <input id="cfgPass" type="text" placeholder="Cozmo Wi-Fi Password">
    </div>
    <div class="row">
      <button class="primary" onclick="saveWifi()">Save &amp; Connect</button>
      <button onclick="scanWifi()">Scan Nearby Wi-Fi</button>
    </div>
    <div id="netList" class="net-list"></div>
    <div class="small" style="margin-top:6px;">
      Hotspot: <b>Cozmo_ESP32</b> (192.168.4.1) &rarr; Cozmo UDP <b>172.31.1.1:5551</b>.
    </div>
  </div>

  <div class="card">
    <h2>Over-The-Air (OTA) Firmware Update</h2>
    <div class="small" style="margin-bottom:8px;">Upload a compiled <code>.bin</code> directly over Wi-Fi (no USB cable needed):</div>
    <div class="row">
      <input id="otaFile" type="file" accept=".bin" style="flex:1;color:var(--text);">
      <button class="purple" style="flex:0 0 auto;" onclick="uploadOta()">Flash OTA</button>
    </div>
    <div id="otaStatus" class="small" style="margin-top:6px;"></div>
  </div>
  </div><!-- /pane-sys -->

<script>
let holdTimer = null;
let lightOn = true;
let demoOn = false;
let camOn = false;
let camBusy = false;
let ledSides = false;
let ledModeCur = 'breathe';
let cliffSafe = true;
let eyesOn = false;
let reactOn = false;
let lastStatus = {};
let lastDet = { found: false };
let labSteps = [];

function showTab(name) {
  document.querySelectorAll('.tab-btn').forEach(b => b.classList.toggle('on', b.dataset.tab === name));
  document.querySelectorAll('.tab-pane').forEach(p => p.classList.toggle('on', p.id === 'pane-' + name));
}

const canvas = document.getElementById('camCanvas');
const ctx = canvas.getContext('2d');
function drawCamPlaceholder(msg) {
  ctx.fillStyle = '#020617';
  ctx.fillRect(0, 0, 320, 240);
  ctx.fillStyle = '#64748b';
  ctx.font = '14px sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText(msg, 160, 124);
}
drawCamPlaceholder('Tap "Camera Live" or "Find & Hold Cube 3"');

function refreshCameraFrame() {
  if (!camOn || camBusy) return;
  camBusy = true;
  const img = new Image();
  img.onload = () => {
    ctx.drawImage(img, 0, 0, 320, 240);
    // Direct Drive HUD Overlay (crosshair, battery, pose, angles, cliff & motion alerts)
    ctx.strokeStyle = 'rgba(56,189,248,0.45)';
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(150, 120); ctx.lineTo(170, 120); ctx.moveTo(160, 110); ctx.lineTo(160, 130); ctx.stroke();
    ctx.fillStyle = 'rgba(15,23,42,0.72)';
    ctx.fillRect(0, 0, 320, 20);
    ctx.fillRect(0, 222, 320, 18);
    ctx.fillStyle = '#38bdf8';
    ctx.font = 'bold 11px monospace';
    ctx.textAlign = 'left';
    const bV = lastStatus.battery ? lastStatus.battery.toFixed(2) + 'V' : '--';
    const hD = lastStatus.headDeg !== undefined ? Math.round(lastStatus.headDeg) + 'deg' : '--';
    const lM = lastStatus.liftMm !== undefined ? Math.round(lastStatus.liftMm) + 'mm' : '--';
    ctx.fillText(`BAT:${bV} HD:${hD} LF:${lM}`, 6, 14);
    if (lastStatus.cliffDet) {
      ctx.fillStyle = '#ef4444';
      ctx.fillText('CLIFF!', 268, 14);
    } else if (lastStatus.motion) {
      ctx.fillStyle = '#f59e0b';
      ctx.fillText(`MOT:${Math.round(lastStatus.motionPct||0)}%`, 246, 14);
    }
    ctx.fillStyle = '#94a3b8';
    ctx.fillText(`X:${Math.round(lastStatus.poseX||0)} Y:${Math.round(lastStatus.poseY||0)} ANG:${Math.round(lastStatus.poseDeg||0)}deg`, 6, 235);
    if (lastDet && lastDet.found) {
      const x = lastDet.x * 2, y = lastDet.y * 2, w = lastDet.w * 2, h = lastDet.h * 2;
      ctx.strokeStyle = lastDet.cubeId === 3 ? '#22c55e' : '#38bdf8';
      ctx.lineWidth = 3;
      ctx.strokeRect(x, y, w, h);
      ctx.fillStyle = 'rgba(15,23,42,0.8)';
      ctx.fillRect(x, Math.max(0, y - 20), Math.max(130, w), 19);
      ctx.fillStyle = '#4ade80';
      ctx.font = 'bold 12px monospace';
      ctx.textAlign = 'left';
      ctx.fillText(`CUBE ${lastDet.cubeId} ${Math.round(lastDet.distMm)}mm`, x + 4, Math.max(14, y - 6));
    }
    camBusy = false;
  };
  img.onerror = () => { camBusy = false; };
  img.src = '/api/cam.jpg?t=' + Date.now();
}
setInterval(refreshCameraFrame, 320);

function logCmd(msg) { document.getElementById('cmdLog').textContent = msg; }

function api(url, label) {
  return fetch(url)
    .then(r => r.text())
    .then(txt => { if (label) logCmd(label + ' -> ' + txt); return txt; })
    .catch(() => { if (label) logCmd(label + ' -> ERROR (check Wi-Fi Cozmo_ESP32)'); });
}

function sendSimple(url, label) { api(url, label); }
function runMoveTest() { clearHold(); api('/api/testmove', 'Move Test'); }
function stopAll() { clearHold(); api('/api/stop', 'STOP ALL'); }
function clearHold() { if (holdTimer) { clearInterval(holdTimer); holdTimer = null; } }

function startCubePickup(id) {
  clearHold();
  camOn = true;
  api(`/api/cube?mode=pickup&id=${id}`, id ? `Find & Hold Cube ${id}` : 'Find & Hold Any Cube');
}

function putDownCube() {
  clearHold();
  api('/api/cube?mode=putdown', 'Put Down Cube');
}

function toggleCamera() {
  camOn = !camOn;
  api('/api/cam?on=' + (camOn ? 1 : 0), 'Camera Live');
  document.getElementById('btnCam').textContent = 'Camera Live: ' + (camOn ? 'ON' : 'OFF');
  if (!camOn) drawCamPlaceholder('Camera paused');
}

function startDriveHold(t, s, label) {
  clearHold();
  const send = () => api(`/api/drive?t=${t}&s=${s}&hold=1`, label);
  send();
  holdTimer = setInterval(send, 200);
}

function stopDrive() {
  clearHold();
  api('/api/drive?t=0&s=0&hold=0', 'Drive Stop');
}

function setSpeed(pct) {
  document.getElementById('spdLbl').textContent = pct + '%';
  api('/api/speed?v=' + (pct / 100).toFixed(2), 'Speed ' + pct + '%');
}

function toggleLight() {
  lightOn = !lightOn;
  api('/api/light?on=' + (lightOn ? 1 : 0), 'Headlight');
  document.getElementById('btnLight').textContent = 'Headlight: ' + (lightOn ? 'ON' : 'OFF');
}

function setLedHex(hex) {
  document.getElementById('ledPicker').value = hex;
  const h = hex.replace('#', '');
  const m = (ledModeCur === 'off' || ledModeCur === 'police' || ledModeCur === 'rainbow' || ledModeCur === 'custom') ? 'solid' : ledModeCur;
  ledModeCur = m;
  api(`/api/led?hex=${h}&mode=${m}&sides=${ledSides ? 1 : 0}`, `Backpack LED ${hex} (${m})`);
}

function setLedMode(mode) {
  ledModeCur = mode;
  const h = document.getElementById('ledPicker').value.replace('#', '');
  api(`/api/led?hex=${h}&mode=${mode}&sides=${ledSides ? 1 : 0}`, `Backpack LED ${mode.toUpperCase()}`);
}

function toggleSides() {
  ledSides = !ledSides;
  document.getElementById('btnSides').textContent = 'Sides (Red): ' + (ledSides ? 'ON' : 'OFF');
  const h = document.getElementById('ledPicker').value.replace('#', '');
  api(`/api/led?hex=${h}&mode=${ledModeCur}&sides=${ledSides ? 1 : 0}`, 'Side Red LEDs');
}

function applyZones() {
  ledModeCur = 'custom';
  const f = document.getElementById('zF').value.replace('#', '');
  const m = document.getElementById('zM').value.replace('#', '');
  const r = document.getElementById('zR').value.replace('#', '');
  api(`/api/led?f=${f}&m=${m}&r=${r}&sides=${ledSides ? 1 : 0}`, 'Backpack 3-Zone RGB');
}

const cubeColors = { 0: '#00ffff', 1: '#ff0000', 2: '#00ff00', 3: '#0000ff', 4: '#ffff00' };
let lastCubeSig = '';

function connectCubeBtn(id, on) {
  const lbl = id === 0 ? (on ? 'Connect All Cubes' : 'Disconnect All Cubes')
                       : ((on ? 'Connect' : 'Disconnect') + ' Cube #' + id);
  api(`/api/cube/connect?id=${id}&on=${on ? 1 : 0}`, lbl).then(() => setTimeout(pollStatus, 700));
}

function setCubeLed(id, hex, mode) {
  if (hex) {
    cubeColors[id] = hex;
    const pk = document.getElementById(id === 0 ? 'cubeAllPicker' : ('cubePick' + id));
    if (pk) pk.value = hex;
  }
  const h = (cubeColors[id] || '#00ffff').replace('#', '');
  api(`/api/cube/led?id=${id}&hex=${h}&mode=${mode}`,
      `Cube ${id == 0 ? 'All' : ('#' + id)} LED ${mode.toUpperCase()}`);
}

function renderCubes(list) {
  const foundCnt = list.length;
  const connCnt = list.filter(c => c.conn).length;
  document.getElementById('stCubeCounts').textContent = `${connCnt} / ${foundCnt} connected`;

  const sig = list.map(c => `${c.slot}:${c.sn}:${c.conn ? 1 : 0}:${c.accOn ? 1 : 0}`).join('|');
  if (sig === lastCubeSig) {
    list.forEach(c => {
      const el = document.getElementById('cubeRssi' + c.slot);
      if (el) el.textContent = `${c.rssi} dBm`;
      const tel = document.getElementById('cubeTel' + c.slot);
      if (tel && c.conn) {
        const bTxt = c.batt > 10 ? ('Bat:' + (c.batt / 100).toFixed(2) + 'V') : 'Bat:?';
        const aTxt = c.accOn ? ` Acc:(${c.acc.join(',')})` : '';
        tel.textContent = `${bTxt} · Up:${c.axis} · Taps:${c.taps}${c.moving ? ' · MOV' : ''}${aTxt}`;
      }
    });
    return;
  }
  lastCubeSig = sig;

  const cl = document.getElementById('cubeList');
  if (!list.length) {
    cl.innerHTML = '<div class="small">No Light Cubes detected yet. Place cubes near Cozmo or tap a cube to wake it.</div>';
    return;
  }
  let html = '';
  list.forEach(c => {
    const col = cubeColors[c.slot] || '#00ffff';
    const badge = c.conn
      ? '<span class="badge ok">CONNECTED</span>'
      : '<span class="badge warn">FOUND</span>';
    const btn = c.conn
      ? `<button style="padding:6px 10px;font-size:0.78rem;" onclick="connectCubeBtn(${c.slot},0)">Disconnect</button>`
      : `<button class="ok" style="padding:6px 10px;font-size:0.78rem;" onclick="connectCubeBtn(${c.slot},1)">Connect</button>`;
    html += `<div class="cube-card${c.conn ? ' conn' : ''}">`;
    html += `<div class="cube-hdr"><span><b>Cube #${c.slot}</b> &middot; ${c.typeName} <span class="small">(S/N ${c.sn}) &middot; <span id="cubeRssi${c.slot}">${c.rssi} dBm</span></span></span><span style="display:flex;gap:6px;align-items:center;">${badge}${btn}</span></div>`;
    if (c.conn) {
      const bTxt = c.batt > 10 ? ('Bat:' + (c.batt / 100).toFixed(2) + 'V') : 'Bat:?';
      html += `<div class="small" style="display:flex;justify-content:space-between;align-items:center;margin-bottom:4px;"><span id="cubeTel${c.slot}">${bTxt} &middot; Up:${c.axis} &middot; Taps:${c.taps}</span><button style="padding:3px 7px;font-size:0.7rem;" onclick="api('/api/cube/accel?id=${c.slot}&on=${c.accOn?0:1}','Cube Accel')">Accel:${c.accOn?'ON':'OFF'}</button></div>`;
      html += `<div class="cube-ctrl">`;
      html += `<input id="cubePick${c.slot}" class="color-input" style="width:34px;height:26px" type="color" value="${col}" onchange="setCubeLed(${c.slot},this.value,'solid')">`;
      html += `<button class="mini-sw" style="background:#ef4444" onclick="setCubeLed(${c.slot},'#ff0000','solid')"></button>`;
      html += `<button class="mini-sw" style="background:#22c55e" onclick="setCubeLed(${c.slot},'#00ff00','solid')"></button>`;
      html += `<button class="mini-sw" style="background:#3b82f6" onclick="setCubeLed(${c.slot},'#0000ff','solid')"></button>`;
      html += `<button class="mini-sw" style="background:#06b6d4" onclick="setCubeLed(${c.slot},'#00ffff','solid')"></button>`;
      html += `<button class="mini-sw" style="background:#eab308" onclick="setCubeLed(${c.slot},'#ffff00','solid')"></button>`;
      html += `<button class="mini-sw" style="background:#a855f7" onclick="setCubeLed(${c.slot},'#c800ff','solid')"></button>`;
      html += `<button class="mini-sw" style="background:#ffffff" onclick="setCubeLed(${c.slot},'#ffffff','solid')"></button>`;
      html += `</div>`;
      html += `<div class="cube-ctrl">`;
      html += `<button class="mini-btn" onclick="setCubeLed(${c.slot},null,'solid')">Solid</button>`;
      html += `<button class="mini-btn" onclick="setCubeLed(${c.slot},null,'pulse')">Pulse</button>`;
      html += `<button class="mini-btn" onclick="setCubeLed(${c.slot},null,'blink')">Blink</button>`;
      html += `<button class="mini-btn primary" onclick="setCubeLed(${c.slot},null,'spin')">Spin</button>`;
      html += `<button class="mini-btn" onclick="setCubeLed(${c.slot},null,'off')">Off</button>`;
      html += `</div>`;
    }
    html += `</div>`;
  });
  cl.innerHTML = html;
}

function toggleDemo() {
  demoOn = !demoOn;
  api('/api/demo?on=' + (demoOn ? 1 : 0), 'Loop Demo');
  document.getElementById('btnDemo').textContent = 'Loop Demo: ' + (demoOn ? 'ON' : 'OFF');
}

function setVol(pct) {
  const v = Math.max(0, Math.min(100, parseInt(pct, 10) || 0));
  document.getElementById('volSlider').value = v;
  document.getElementById('volLbl').textContent = v + '%';
  api('/api/volume?level=' + v, 'Volume ' + v + '%');
}

function toggleCliff() {
  cliffSafe = !cliffSafe;
  api('/api/cliff?on=' + (cliffSafe ? 1 : 0), 'Cliff Safety');
  document.getElementById('btnCliffSafe').textContent = 'Cliff Auto-Stop: ' + (cliffSafe ? 'ON' : 'OFF');
}

function toggleEyes() {
  eyesOn = !eyesOn;
  api('/api/eyes?on=' + (eyesOn ? 1 : 0), 'Living Eyes');
  document.getElementById('btnEyes').textContent = 'Living Eyes: ' + (eyesOn ? 'ON' : 'OFF');
}

function toggleReact() {
  reactOn = !reactOn;
  api('/api/react?on=' + (reactOn ? 1 : 0), 'Reactions');
  document.getElementById('btnReact').textContent = 'Reactions: ' + (reactOn ? 'ON' : 'OFF');
}

function renderLab() {
  const el = document.getElementById('labList');
  if (!labSteps.length) { el.innerHTML = '<div class="small">Add blocks above or click Preset.</div>'; return; }
  el.innerHTML = labSteps.map((s, i) =>
    `<div class="lab-item"><span>${i+1}. <b>${s.c}</b> ${s.a1} ${s.a2}</span><button style="padding:3px 8px;font-size:0.72rem;" onclick="labSteps.splice(${i},1);renderLab()">&times;</button></div>`
  ).join('');
}
function addLabStep() {
  const c = document.getElementById('labCmd').value;
  const a1 = document.getElementById('labArg1').value.trim();
  const a2 = document.getElementById('labArg2').value.trim();
  if (!a1 && c !== 'wait') return;
  labSteps.push({ c, a1: a1 || '500', a2 });
  renderLab();
}
function loadLabPreset() {
  labSteps = [
    { c: 'mood', a1: 'HAPPY', a2: '' },
    { c: 'led', a1: 'cyan', a2: 'wave' },
    { c: 'cubeled', a1: 'ALL', a2: 'green' },
    { c: 'arm', a1: '10', a2: '' },
    { c: 'turn', a1: '90', a2: '' },
    { c: 'arm', a1: '0', a2: '' },
    { c: 'sound', a1: 'MARIO', a2: '' }
  ];
  renderLab();
}
function clearLab() { labSteps = []; renderLab(); }
function runLab(loop) {
  if (!labSteps.length) return;
  const p = labSteps.map(s => `${s.c}:${s.a1}${s.a2 ? ':' + s.a2 : ''}`).join(';');
  api(`/api/lab/run?loop=${loop?1:0}&p=${encodeURIComponent(p)}`, 'Run Cozmo Lab');
}
function runLlmTags() {
  const v = document.getElementById('llmInput').value.trim();
  if (!v) return;
  api('/api/llm?cmd=' + encodeURIComponent(v), 'LLM Tags');
}
function runSpeechAnim() {
  const t = document.getElementById('tenSlider').value;
  api(`/api/speechanim?t=${t}&ms=2500`, `Speech Gesture T=${t}`);
}
function uploadOta() {
  const f = document.getElementById('otaFile').files[0];
  if (!f) { document.getElementById('otaStatus').textContent = 'Select a .bin file first.'; return; }
  const st = document.getElementById('otaStatus');
  st.textContent = 'Uploading firmware... do not power off ESP32.';
  const fd = new FormData();
  fd.append('update', f, f.name);
  fetch('/update', { method: 'POST', body: fd })
    .then(r => r.text())
    .then(txt => { st.textContent = 'OTA Result: ' + txt; })
    .catch(() => { st.textContent = 'OTA connection closed (ESP32 may be rebooting).'; });
}

function sendText() {
  const v = document.getElementById('oledMsg').value.trim();
  if (!v) return;
  api('/api/text?msg=' + encodeURIComponent(v), 'Text "' + v + '"');
}

function saveWifi() {
  const s = document.getElementById('cfgSsid').value.trim();
  const p = document.getElementById('cfgPass').value.trim();
  if (!s) return;
  api(`/api/config?ssid=${encodeURIComponent(s)}&pass=${encodeURIComponent(p)}`, 'Save Wi-Fi').then(() => {
    setTimeout(pollStatus, 800);
  });
}

function scanWifi() {
  const el = document.getElementById('netList');
  el.innerHTML = '<div class="small">Scanning 2.4 GHz Wi-Fi...</div>';
  fetch('/api/scan').then(r => r.json()).then(list => {
    el.innerHTML = '';
    if (!list.length) { el.innerHTML = '<div class="small">No networks found.</div>'; return; }
    list.forEach(n => {
      const div = document.createElement('div');
      div.className = 'net-item' + (n.cozmo ? ' cozmo' : '');
      div.innerHTML = `<span><b>${n.ssid}</b> ${n.cozmo ? '(COZMO)' : ''} &middot; ${n.rssi} dBm</span>`;
      const btn = document.createElement('button');
      btn.textContent = 'Use';
      btn.style.padding = '5px 10px';
      btn.style.fontSize = '0.78rem';
      btn.onclick = () => { document.getElementById('cfgSsid').value = n.ssid; };
      div.appendChild(btn);
      el.appendChild(div);
    });
  }).catch(() => { el.innerHTML = '<div class="small">Scan failed.</div>'; });
}

document.querySelectorAll('[data-drive]').forEach(btn => {
  const [t, s] = btn.dataset.drive.split(',');
  const label = btn.textContent.trim();
  let downAt = 0;
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (_) {}
    downAt = Date.now();
    btn.classList.add('active');
    startDriveHold(t, s, 'Drive ' + label);
  });
  const end = () => {
    if (!downAt) return;
    const heldMs = Date.now() - downAt;
    downAt = 0;
    btn.classList.remove('active');
    clearHold();
    if (heldMs >= 240) stopDrive();
    else api(`/api/drive?t=${t}&s=${s}&hold=0`, 'Step ' + label);
  };
  btn.addEventListener('pointerup', end);
  btn.addEventListener('pointercancel', end);
});

document.querySelectorAll('[data-lift]').forEach(btn => {
  const v = btn.dataset.lift;
  const label = btn.textContent.trim();
  let downAt = 0;
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (_) {}
    downAt = Date.now();
    btn.classList.add('active');
    api(`/api/lift?v=${v}&hold=1`, label);
  });
  const end = () => {
    if (!downAt) return;
    const heldMs = Date.now() - downAt;
    downAt = 0;
    btn.classList.remove('active');
    if (heldMs >= 240) api('/api/lift?v=0', 'Arm Stop');
    else api(`/api/lift?v=${v}&hold=0`, 'Step ' + label);
  };
  btn.addEventListener('pointerup', end);
  btn.addEventListener('pointercancel', end);
});

document.querySelectorAll('[data-head]').forEach(btn => {
  const v = btn.dataset.head;
  const label = btn.textContent.trim();
  let downAt = 0;
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    try { btn.setPointerCapture(e.pointerId); } catch (_) {}
    downAt = Date.now();
    btn.classList.add('active');
    api(`/api/head?v=${v}&hold=1`, label);
  });
  const end = () => {
    if (!downAt) return;
    const heldMs = Date.now() - downAt;
    downAt = 0;
    btn.classList.remove('active');
    if (heldMs >= 240) api('/api/head?v=0', 'Head Stop');
    else api(`/api/head?v=${v}&hold=0`, 'Step ' + label);
  };
  btn.addEventListener('pointerup', end);
  btn.addEventListener('pointercancel', end);
});

const activeKeys = new Set();
window.addEventListener('keydown', e => {
  if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
  const k = e.key.toLowerCase();
  if (activeKeys.has(k)) return;
  activeKeys.add(k);
  if (k === 'w' || k === 'arrowup') startDriveHold(1, 0, 'Key Forward');
  else if (k === 's' || k === 'arrowdown') startDriveHold(-1, 0, 'Key Backward');
  else if (k === 'a' || k === 'arrowleft') startDriveHold(0, 1, 'Key Left');
  else if (k === 'd' || k === 'arrowright') startDriveHold(0, -1, 'Key Right');
  else if (k === ' ' || k === 'x') { e.preventDefault(); stopAll(); }
  else if (k === 'u') api('/api/lift?v=1&hold=1', 'Key Arm UP');
  else if (k === 'j') api('/api/lift?v=-1&hold=1', 'Key Arm DOWN');
  else if (k === 'i') api('/api/head?v=1&hold=1', 'Key Head UP');
  else if (k === 'm') api('/api/head?v=-1&hold=1', 'Key Head DOWN');
});
window.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  activeKeys.delete(k);
  if (['w','s','a','d','arrowup','arrowdown','arrowleft','arrowright'].includes(k)) stopDrive();
  else if (k === 'u' || k === 'j') api('/api/lift?v=0', 'Arm Stop');
  else if (k === 'i' || k === 'm') api('/api/head?v=0', 'Head Stop');
});

let filledConfig = false;
function pollStatus() {
  fetch('/api/status').then(r => r.json()).then(d => {
    lastStatus = d;
    document.getElementById('stSsid').textContent = d.activeSsid || d.cfgSsid || '-';
    document.getElementById('stState').textContent = d.linkState;
    const batt = d.battery > 0.5 ? (d.battery.toFixed(2) + 'V / ') : '';
    document.getElementById('stBatt').textContent = batt + (d.wifiConnected ? (d.rssi + ' dBm') : '-');
    document.getElementById('stPkts').textContent = `RX:${d.rxFrames} Q:${d.inFlight} Cam:${d.camFrames}`;
    document.getElementById('stCubeState').textContent = d.cubeState;

    lastDet = d.det || { found: false };
    document.getElementById('stCubeDet').textContent = lastDet.found
      ? `CUBE ${lastDet.cubeId} (${Math.round(lastDet.distMm)}mm, ${(lastDet.score*100).toFixed(0)}%)`
      : (d.camOn ? 'Searching...' : 'Camera off');

    const badge = document.getElementById('connBadge');
    if (d.cozmoConnected) {
      badge.textContent = 'COZMO CONNECTED';
      badge.className = 'badge ok';
    } else if (d.wifiConnected) {
      badge.textContent = 'HANDSHAKING...';
      badge.className = 'badge warn';
    } else {
      badge.textContent = 'SEARCHING COZMO';
      badge.className = 'badge err';
    }

    lightOn = !!d.headlight;
    demoOn = !!d.demo;
    camOn = !!d.camOn;
    document.getElementById('btnLight').textContent = 'Headlight: ' + (lightOn ? 'ON' : 'OFF');
    document.getElementById('btnDemo').textContent = 'Loop Demo: ' + (demoOn ? 'ON' : 'OFF');
    document.getElementById('btnCam').textContent = 'Camera Live: ' + (camOn ? 'ON' : 'OFF');
    document.getElementById('spdSlider').value = Math.round(d.speed * 100);
    document.getElementById('spdLbl').textContent = Math.round(d.speed * 100) + '%';
    if (typeof d.volumePct === 'number' && document.activeElement !== document.getElementById('volSlider')) {
      document.getElementById('volSlider').value = d.volumePct;
      document.getElementById('volLbl').textContent = d.volumePct + '%';
    }

    if (d.ledMode) {
      ledModeCur = d.ledMode.toLowerCase();
      document.getElementById('stLedMode').textContent = d.ledMode;
    }
    if (typeof d.ledSides === 'boolean') {
      ledSides = d.ledSides;
      document.getElementById('btnSides').textContent = 'Sides (Red): ' + (ledSides ? 'ON' : 'OFF');
    }
    if (Array.isArray(d.cubes)) {
      renderCubes(d.cubes);
    }

    // Update Sensors tab live fields
    if (d.poseX !== undefined) {
      document.getElementById('sPose').textContent = `${d.poseX.toFixed(0)}, ${d.poseY.toFixed(0)} mm`;
      document.getElementById('sAng').textContent = `${d.poseDeg.toFixed(0)}° / ${d.pitchDeg.toFixed(1)}°`;
      document.getElementById('sJoint').textContent = `${d.headDeg.toFixed(0)}° / ${d.liftMm.toFixed(0)}mm`;
      document.getElementById('sCliff').textContent = (d.cliff || []).join(', ') + (d.cliffDet ? ' [CLIFF!]' : '');
      document.getElementById('sAcc').textContent = (d.accel || []).join(', ');
      document.getElementById('sGyro').textContent = (d.gyro || []).join(', ');
      document.getElementById('sBtn').textContent = `${d.btn ? 'PRESSED' : 'Released'} (x${d.btnCnt || 0})`;
      const fl = [];
      if (d.onCharger) fl.push('Charger');
      if (d.charging) fl.push('Charging');
      if (d.pickedUp) fl.push('PickedUp');
      if (d.carrying) fl.push('Carrying');
      if (d.pathing) fl.push('Pathing');
      document.getElementById('sFlags').textContent = fl.length ? fl.join(', ') : 'Idle';
      document.getElementById('sMotion').textContent = d.motion ? `MOTION (${d.motionPct}% cx=${d.motionCx})` : `Calm (${d.motionPct}%)`;
      document.getElementById('sCalib').textContent = d.camCalib ? `fx=${d.camFx} fy=${d.camFy}` : 'Not read';
    }
    cliffSafe = !!d.cliffSafe;
    eyesOn = !!d.eyes;
    reactOn = !!d.react;
    document.getElementById('btnCliffSafe').textContent = 'Cliff Auto-Stop: ' + (cliffSafe ? 'ON' : 'OFF');
    document.getElementById('btnEyes').textContent = 'Living Eyes: ' + (eyesOn ? 'ON' : 'OFF');
    document.getElementById('btnReact').textContent = 'Reactions: ' + (reactOn ? 'ON' : 'OFF');

    if (!filledConfig) {
      document.getElementById('cfgSsid').value = d.activeSsid || d.cfgSsid || '';
      filledConfig = true;
    }
  }).catch(() => {});
}
pollStatus();
setInterval(pollStatus, 900);
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// Forward Declarations
// ============================================================================
void loadPreferences();
void savePreferences();
void resetPreferences();
void startSoftAP(int channel);
String scanForCozmoSSID(bool verbose);
void startWiFiAttempt();
void updateLinkStateMachine();
void onCozmoConnected();
void startTestMove();
void startCubePickup(int targetId, bool strict);
void startCubePutDown();
void cancelCubeMission();
void processVisionIfReady();
void updateCubeMission();
void updateScriptedSequence(const MotionStep* steps, int count, bool loopSeq);
void setupWebServer();
void handleSerialCommands();
void printHelpMenu();
void printStatus();
int  calibrateAnalogPin(int pin);
float normalizeAxis(int raw, int centre);
bool applyFaceByName(const String& faceName);
void playSoundByName(const String& soundName);
const char* linkStateName(LinkState s);
const char* cubeStateName(CubeMissionState s);
const char* ledModeName(LedMode m);
const char* cubeTypeName(uint8_t t);
const char* upAxisName(uint8_t a);
String jsonEscape(const String& in);
void applyBackpackLedState();
void updateLedEffects();
void hsvToRgb(float hDeg, uint8_t& r, uint8_t& g, uint8_t& b);
bool parseColorString(const String& raw, uint8_t& r, uint8_t& g, uint8_t& b);
LedMode parseLedMode(const String& raw, LedMode fallback);
void applyMoodByName(const String& mood);
void startSpeechAnim(int tension, uint32_t durationMs);
void updateSpeechAnim();
void updateReactionsAndEyes();
void updateFaceTrack();
void updateLabRunner();
void stopAllAutonomous();
int  enqueueLlmTags(const String& text);
void printSensors();

// ============================================================================
// Setup
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(400);

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);
    pinMode(PIN_LIFT_UP, INPUT_PULLUP);
    pinMode(PIN_LIFT_DOWN, INPUT_PULLUP);

    Serial.println("\n========================================================");
    Serial.println("  Cozmo ESP-WROOM-32 Hotspot + Vision & Cube Pickup     ");
    Serial.println("========================================================");

    loadPreferences();
    Serial.printf("[Config] Configured Cozmo SSID: '%s'\n", cfgSsid);

    centreX = calibrateAnalogPin(PIN_JOY_X);
    centreY = calibrateAnalogPin(PIN_JOY_Y);

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(false);

    activeTargetSsid = scanForCozmoSSID(true);
    activeTargetPass = String(cfgPass);
    triedAltPass = false;

    startSoftAP(detectedChannel);
    setupWebServer();
    startWiFiAttempt();

    printHelpMenu();
}

// ============================================================================
// Main Loop
// ============================================================================
void loop() {
    dnsServer.processNextRequest();
    server.handleClient();
    handleSerialCommands();

    cozmo.update();
    updateLinkStateMachine();

    if (cozmo.isConnected()) {
        digitalWrite(PIN_LED, HIGH);
    } else {
        digitalWrite(PIN_LED, (millis() / 250) % 2);
        delay(5);
        return;
    }

    // Decode & detect cube whenever a new camera frame arrives
    processVisionIfReady();

    // Update animated software LED effects (e.g. Rainbow) at a safe UDP rate
    updateLedEffects();

    // Auto-blinking eyes and autonomous sensor reactions (picked up, cliff, cube tap, motion)
    updateReactionsAndEyes();

    if (pendingSound.length() > 0) {
        String snd = pendingSound;
        pendingSound = "";
        playSoundByName(snd);
    }

    // Cozmo Lab / LLM Tag Program Runner
    if (labRunning) {
        updateLabRunner();
        if (speechAnimActive) updateSpeechAnim();
        delay(10);
        return;
    }

    // Procedural Speech Body Language
    if (speechAnimActive) {
        updateSpeechAnim();
        delay(10);
        return;
    }

    // Face Tracking Bridge (proportional head + wheel servoing)
    if (faceTrackEnabled) {
        updateFaceTrack();
        delay(10);
        return;
    }

    // Autonomous Cube Find/Approach/Dock/Lift/PutDown mission takes control while active
    // (When CM_HOLDING, manual driving works so you can drive around while holding the cube!)
    if (cubeState != CM_IDLE && cubeState != CM_HOLDING) {
        updateCubeMission();
        delay(10);
        return;
    }

    if (testMoveActive) {
        updateScriptedSequence(TEST_MOVE_STEPS, TEST_MOVE_COUNT, false);
        delay(10);
        return;
    }

    if (demoActive) {
        updateScriptedSequence(DEMO_STEPS, DEMO_STEP_COUNT, true);
        delay(10);
        return;
    }

    uint32_t now = millis();
    float activeThrottle = 0.0f;
    float activeSteering = 0.0f;
    float activeLift     = 0.0f;
    float activeHead     = 0.0f;

    bool joyActive = false;
    if (joystickEnabled) {
        float jSteer = normalizeAxis(analogRead(PIN_JOY_X), centreX);
        float jThrot = normalizeAxis(analogRead(PIN_JOY_Y), centreY);
        if (INVERT_STEERING) jSteer = -jSteer;
        if (INVERT_THROTTLE) jThrot = -jThrot;
        if (fabsf(jThrot) > 0.01f || fabsf(jSteer) > 0.01f) {
            joyActive = true;
            activeThrottle = jThrot * speedScale;
            activeSteering = -jSteer * speedScale;
        }
        if (digitalRead(PIN_LIFT_UP) == LOW) {
            activeLift = DEFAULT_LIFT_SPEED;
        } else if (digitalRead(PIN_LIFT_DOWN) == LOW) {
            activeLift = -DEFAULT_LIFT_SPEED;
        }
    }

    if (!joyActive) {
        if (!continuousMode && (cmdThrottle != 0.0f || cmdSteering != 0.0f) && now > driveExpireMs) {
            cmdThrottle = 0.0f;
            cmdSteering = 0.0f;
        }
        activeThrottle = cmdThrottle;
        activeSteering = cmdSteering;
    }

    if (activeLift == 0.0f) {
        if (cmdLift != 0.0f && now > liftExpireMs) {
            cmdLift = 0.0f;
        }
        activeLift = cmdLift;
    }

    if (cmdHead != 0.0f && now > headExpireMs) {
        cmdHead = 0.0f;
    }
    activeHead = cmdHead;

    cozmo.driveArcade(activeThrottle, activeSteering);
    // While holding a cube, don't overwrite the lift position unless user moves it manually
    if (cubeState != CM_HOLDING || activeLift != 0.0f) {
        cozmo.moveLift(activeLift);
    }
    cozmo.moveHead(activeHead);

    delay(10);
}

// ============================================================================
// Vision Processing & Autonomous Cube Pickup / Hold
// ============================================================================
void processVisionIfReady() {
    if (!cozmo.cameraEnabled() || !cozmo.hasNewFrame()) return;
    uint32_t now = millis();
    if (now - lastVisionMs < VISION_MIN_INTERVAL_MS) return;

    cozmo.consumeFrame();
    lastVisionMs = now;

    const std::vector<uint8_t>& mini = cozmo.latestMiniGray();
    if (mini.size() < 4) return;

    if (grayHalfBuf.size() != cozmovision::HALF_PIXELS) {
        grayHalfBuf.resize(cozmovision::HALF_PIXELS);
    }

    int decErr = 0;
    if (cozmovision::decodeMiniGrayHalf(mini.data(), mini.size(), grayHalfBuf.data(),
                                        cozmo.latestFrameWidth(), cozmo.latestFrameHeight(), &decErr)) {
        visionFramesDone++;
        if (hasPrevGray && prevGrayHalfBuf.size() == cozmovision::HALF_PIXELS) {
            lastMotion = cozmovision::detectMotion(prevGrayHalfBuf.data(), grayHalfBuf.data(), 24);
        }
        prevGrayHalfBuf = grayHalfBuf;
        hasPrevGray = true;

        cozmovision::CubeDetection det;
        bool ok = cozmovision::detectCube(grayHalfBuf.data(), det, cubeTargetId, cubeStrictTarget);
        lastDet = det;
        if (ok) {
            cubeLastSeenMs = now;
            cubeLastDistMm = det.distMm;
            cubeLastCx     = det.cx;
        }
    } else {
        static uint32_t lastErrLogMs = 0;
        if (now - lastErrLogMs > 1500) {
            lastErrLogMs = now;
            Serial.printf("[Vision] Decode fail err=%d size=%u res=%dx%d first=%02X %02X %02X %02X\n",
                          decErr, (unsigned)mini.size(),
                          cozmo.latestFrameWidth(), cozmo.latestFrameHeight(),
                          mini[0], mini[1], mini[2], mini[3]);
        }
    }
}

void startCubePickup(int targetId, bool strict) {
    if (!cozmo.isConnected()) {
        Serial.println("[Cube] Cannot start: Cozmo not connected.");
        return;
    }
    demoActive = false;
    testMoveActive = false;
    cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;

    cubeTargetId     = targetId;
    cubeStrictTarget = strict;
    cubeSearchSteps  = 0;
    cubeHitStreak    = 0;
    cubeHeadTiltedDn = false;
    cubeLastSeenMs   = 0;
    cubeLastDistMm   = 250.0f;
    cubeLastCx       = 0.0f;
    lastDet          = cozmovision::CubeDetection();

    cozmo.stopAll();
    cozmo.enableCamera(true, false);
    // Headlight OFF prevents harsh glare on white cube stickers at close range
    cozmo.setHeadLight(false);
    headlightOn = false;
    cozmo.setLiftHeight(LIFT_MIN_MM, 3.0f, 20.0f, 0.5f);
    cozmo.setHeadAngle(LOOK_HEAD_ANGLE_RAD, 8.0f, 10.0f, 0.3f);
    String findMsg = targetId > 0 ? ("FIND\nCUBE " + String(targetId)) : "FIND\nCUBE";
    cozmo.showText(findMsg.c_str(), -1, -1, 2);

    cubeState   = CM_PREP;
    cubeStateMs = millis();
    lastAction  = targetId > 0 ? ("Searching Cube " + String(targetId) + "...") : "Searching Any Cube...";
    Serial.printf("[Cube] Pickup mission STARTED (target=%d strict=%d)\n", targetId, strict ? 1 : 0);
}

void startCubePutDown() {
    if (!cozmo.isConnected()) return;
    demoActive = false;
    testMoveActive = false;
    cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;
    cozmo.driveWheels(0.0f, 0.0f);
    cozmo.setLiftHeight(LIFT_MIN_MM, 2.0f, 15.0f, 0.7f);
    cozmo.showText("PUTTING\nDOWN...", -1, -1, 2);
    cubeState   = CM_PUTDOWN_LOWER;
    cubeStateMs = millis();
    lastAction  = "Putting cube down...";
    Serial.println("[Cube] Put-down started.");
}

void cancelCubeMission() {
    cubeState = CM_IDLE;
    lastAction = "Stopped";
}

void updateCubeMission() {
    uint32_t now = millis();
    uint32_t elapsed = now - cubeStateMs;
    bool freshHit = lastDet.found && (now - cubeLastSeenMs < 260);

    switch (cubeState) {
        case CM_PREP:
            if (elapsed >= 750) {
                cubeState   = CM_SEARCH_WAIT;
                cubeStateMs = now;
                cubeHitStreak = 0;
                Serial.println("[Cube] Prep done -> looking for cube...");
            }
            break;

        case CM_SEARCH_WAIT:
            cozmo.driveWheels(0.0f, 0.0f);
            if (freshHit) {
                cubeHitStreak++;
                if (cubeHitStreak >= 2 || lastDet.score >= 0.58f) {
                    Serial.printf("[Cube] DETECTED Cube %d! dist=%.0fmm cx=%.2f score=%.2f -> APPROACHING\n",
                                  lastDet.cubeId, lastDet.distMm, lastDet.cx, lastDet.score);
                    cozmo.showFace(FACE_SURPRISED);
                    cubeState   = CM_APPROACH;
                    cubeStateMs = now;
                    lastAction  = "Found Cube " + String(lastDet.cubeId) + " -> Approaching";
                    break;
                }
            }
            if (elapsed >= 700) {
                cubeSearchSteps++;
                if (cubeSearchSteps == 13) {
                    // Second pass looking slightly lower for close cubes
                    Serial.println("[Cube] Full 360 scan at -8 deg done; tilting head to -17 deg for close scan.");
                    cozmo.setHeadAngle(DOCK_HEAD_ANGLE_RAD, 8.0f, 10.0f, 0.3f);
                    cubeHeadTiltedDn = true;
                    cubeStateMs = now;
                } else if (cubeSearchSteps >= 26) {
                    Serial.println("[Cube] Cube not found after full scan.");
                    cozmo.stopAll();
                    cozmo.showText("NO CUBE\nFOUND", -1, -1, 2);
                    cubeState = CM_IDLE;
                    lastAction = "Cube not found";
                } else {
                    cubeState   = CM_SEARCH_TURN;
                    cubeStateMs = now;
                }
            }
            break;

        case CM_SEARCH_TURN:
            // Turn ~28 degrees left in place, then pause for a sharp blur-free image
            cozmo.driveWheels(-75.0f, 75.0f);
            if (elapsed >= 300) {
                cozmo.driveWheels(0.0f, 0.0f);
                cubeHitStreak = 0;
                cubeState   = CM_SEARCH_WAIT;
                cubeStateMs = now;
            }
            break;

        case CM_APPROACH: {
            if (freshHit) {
                // Tilt head down once cube is within 175 mm so it stays in frame during docking
                if (!cubeHeadTiltedDn && lastDet.distMm < 175.0f) {
                    cozmo.setHeadAngle(DOCK_HEAD_ANGLE_RAD, 6.0f, 10.0f, 0.25f);
                    cubeHeadTiltedDn = true;
                    Serial.println("[Cube] Tilting head down (-17 deg) for close docking.");
                }

                // Ready for final straight fork-engagement dock?
                if (lastDet.distMm <= 88.0f && fabsf(lastDet.cx) <= 0.24f) {
                    float remainMm = lastDet.distMm - 40.0f;
                    if (remainMm < 24.0f) remainMm = 24.0f;
                    if (remainMm > 60.0f) remainMm = 60.0f;
                    cubeDockDurationMs = static_cast<uint32_t>((remainMm / 42.0f) * 1000.0f);
                    Serial.printf("[Cube] Aligned at %.0fmm (cx=%.2f) -> FINAL DOCK (%ums)\n",
                                  lastDet.distMm, lastDet.cx, cubeDockDurationMs);
                    cozmo.setLiftHeight(LIFT_MIN_MM, 3.0f, 20.0f, 0.2f);
                    cozmo.showText("DOCKING\nCUBE...", -1, -1, 2);
                    cubeState   = CM_FINAL_DOCK;
                    cubeStateMs = now;
                    lastAction  = "Docking with Cube...";
                    break;
                }

                // Closed-loop visual servoing
                if (fabsf(lastDet.cx) > 0.26f) {
                    // Turn in place toward cube so it never leaves the camera FOV
                    float turnSpd = fabsf(lastDet.cx) * 90.0f;
                    if (turnSpd < 36.0f) turnSpd = 36.0f;
                    if (turnSpd > 72.0f) turnSpd = 72.0f;
                    if (lastDet.cx < 0.0f) {
                        cozmo.driveWheels(-turnSpd, turnSpd); // Cube is LEFT -> spin LEFT
                    } else {
                        cozmo.driveWheels(turnSpd, -turnSpd); // Cube is RIGHT -> spin RIGHT
                    }
                } else {
                    // Drive smoothly forward while proportionally centering horizontally
                    float fwd = 32.0f + (lastDet.distMm - 80.0f) * 0.22f;
                    if (fwd < 34.0f) fwd = 34.0f;
                    if (fwd > 62.0f) fwd = 62.0f;
                    float steer = lastDet.cx * 55.0f;
                    cozmo.driveWheels(fwd + steer, fwd - steer);
                }

                static uint32_t lastLogMs = 0;
                if (now - lastLogMs > 450) {
                    lastLogMs = now;
                    Serial.printf("[Cube] Servo: Cube %d dist=%.0fmm cx=%.2f score=%.2f\n",
                                  lastDet.cubeId, lastDet.distMm, lastDet.cx, lastDet.score);
                }
            } else {
                uint32_t sinceSeen = now - cubeLastSeenMs;
                // If we were very close and centered and the marker dipped below the nose, dock!
                if (cubeLastDistMm <= 112.0f && fabsf(cubeLastCx) <= 0.28f && sinceSeen >= 280) {
                    float remainMm = cubeLastDistMm - 44.0f;
                    if (remainMm < 26.0f) remainMm = 26.0f;
                    if (remainMm > 58.0f) remainMm = 58.0f;
                    cubeDockDurationMs = static_cast<uint32_t>((remainMm / 42.0f) * 1000.0f);
                    Serial.printf("[Cube] Close blind-zone transition (last %.0fmm) -> FINAL DOCK (%ums)\n",
                                  cubeLastDistMm, cubeDockDurationMs);
                    cozmo.setLiftHeight(LIFT_MIN_MM, 3.0f, 20.0f, 0.2f);
                    cubeState   = CM_FINAL_DOCK;
                    cubeStateMs = now;
                    lastAction  = "Docking with Cube...";
                } else if (sinceSeen >= 320 && sinceSeen < 1700) {
                    // Stop momentarily to eliminate motion blur and re-acquire
                    cozmo.driveWheels(0.0f, 0.0f);
                } else if (sinceSeen >= 1700) {
                    Serial.println("[Cube] Lost sight during approach -> re-searching...");
                    cozmo.driveWheels(0.0f, 0.0f);
                    cubeHitStreak = 0;
                    cubeSearchSteps = 0;
                    cubeState   = CM_SEARCH_WAIT;
                    cubeStateMs = now;
                }
            }

            if (elapsed > 22000) {
                Serial.println("[Cube] Approach timeout.");
                cozmo.stopAll();
                cubeState = CM_IDLE;
                lastAction = "Approach timed out";
            }
            break;
        }

        case CM_FINAL_DOCK:
            // Slide straight into the cube's fork slots
            cozmo.driveWheels(42.0f, 42.0f);
            if (elapsed >= cubeDockDurationMs) {
                Serial.println("[Cube] Forks engaged -> LIFTING & HOLDING cube!");
                // Raise lift steadily over 0.75s while creeping forward gently (PyCozmo pickup profile)
                cozmo.setLiftHeight(LIFT_CARRY_MM, 1.8f, 15.0f, 0.75f);
                cozmo.driveWheels(30.0f, 30.0f);
                cubeState   = CM_LIFT_CREEP;
                cubeStateMs = now;
                lastAction  = "Lifting Cube...";
            }
            break;

        case CM_LIFT_CREEP:
            cozmo.driveWheels(30.0f, 30.0f);
            if (elapsed >= 350) {
                cozmo.driveWheels(0.0f, 0.0f);
                cubeState   = CM_LIFT_SETTLE;
                cubeStateMs = now;
            }
            break;

        case CM_LIFT_SETTLE:
            cozmo.driveWheels(0.0f, 0.0f);
            if (elapsed >= 750) {
                cozmo.setHeadAngle(0.05f, 8.0f, 10.0f, 0.3f);
                cozmo.showText("HOLDING\nCUBE!", -1, -1, 2);
                pendingSound = "HAPPY";
                cubeState   = CM_HOLDING;
                cubeStateMs = now;
                lastAction  = "Holding Cube (ready to drive or put down)";
                Serial.printf("[Cube] HOLDING CUBE! lift=%.1fmm carryingFlag=%d\n",
                              cozmo.liftHeightMm(), cozmo.isCarryingBlock() ? 1 : 0);
            }
            break;

        case CM_PUTDOWN_LOWER:
            cozmo.driveWheels(0.0f, 0.0f);
            if (elapsed >= 850) {
                cozmo.driveWheels(-48.0f, -48.0f);
                cubeState   = CM_PUTDOWN_BACKOFF;
                cubeStateMs = now;
            }
            break;

        case CM_PUTDOWN_BACKOFF:
            cozmo.driveWheels(-48.0f, -48.0f);
            if (elapsed >= 800) {
                cozmo.stopAll();
                cozmo.showText("CUBE\nPLACED", -1, -1, 2);
                cubeState  = CM_IDLE;
                lastAction = "Cube placed down";
                Serial.println("[Cube] Put-down complete.");
            }
            break;

        case CM_IDLE:
        case CM_HOLDING:
            break;
    }
}

// ============================================================================
// SoftAP Hotspot & Cozmo Wi-Fi Link State Machine
// ============================================================================
void startSoftAP(int channel) {
    if (channel < 1 || channel > 13) channel = 1;
    WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
    bool ok = WiFi.softAP(AP_SSID, AP_PASS, channel, 0, 4);
    dnsServer.start(53, "*", AP_IP);

    Serial.println("--------------------------------------------------------");
    Serial.printf("[Hotspot] ESP32 SoftAP %s\n", ok ? "ACTIVE" : "FAILED");
    Serial.printf("[Hotspot] SSID     : %s\n", AP_SSID);
    Serial.printf("[Hotspot] Password : %s\n", AP_PASS);
    Serial.printf("[Hotspot] Channel  : %d\n", channel);
    Serial.printf("[Hotspot] Web UI   : http://%s\n", WiFi.softAPIP().toString().c_str());
    Serial.println("--------------------------------------------------------");
}

String scanForCozmoSSID(bool verbose) {
    if (verbose) Serial.println("[WiFi] Scanning 2.4 GHz networks for Cozmo...");
    int n = WiFi.scanNetworks();
    String exactMatch = "";
    String unitMatch  = "";
    String anyCozmo   = "";
    int    matchedCh  = 1;

    String cfgUpper = String(cfgSsid);
    cfgUpper.toUpperCase();

    for (int i = 0; i < n; i++) {
        String ssid = WiFi.SSID(i);
        int rssi    = WiFi.RSSI(i);
        int ch      = WiFi.channel(i);
        String up   = ssid;
        up.toUpperCase();

        bool isCozmo = up.startsWith("COZMO_") || up.startsWith("COZMO");
        if (verbose) {
            if (isCozmo) {
                Serial.printf("  >>> [COZMO] %-22s | RSSI: %4d dBm | Ch: %2d\n", ssid.c_str(), rssi, ch);
            } else {
                Serial.printf("      [WiFi ] %-22s | RSSI: %4d dBm | Ch: %2d\n", ssid.c_str(), rssi, ch);
            }
        }

        if (up == cfgUpper) {
            exactMatch = ssid;
            matchedCh  = ch;
        } else if (up.indexOf("1054D8") >= 0 || up.indexOf("105408") >= 0) {
            if (unitMatch.isEmpty()) {
                unitMatch = ssid;
                if (exactMatch.isEmpty()) matchedCh = ch;
            }
        } else if (isCozmo && anyCozmo.isEmpty()) {
            anyCozmo = ssid;
            if (exactMatch.isEmpty() && unitMatch.isEmpty()) matchedCh = ch;
        }
    }

    WiFi.scanDelete();

    String chosen = "";
    if (!exactMatch.isEmpty()) {
        chosen = exactMatch;
    } else if (!unitMatch.isEmpty()) {
        chosen = unitMatch;
        if (verbose) {
            Serial.printf("[WiFi] Matched robot SSID '%s' (OLED 'D' often reads as '0').\n", chosen.c_str());
        }
    } else if (!anyCozmo.isEmpty()) {
        chosen = anyCozmo;
    } else {
        chosen = String(cfgSsid);
        if (verbose) {
            Serial.printf("[WiFi] Cozmo AP not seen yet. Will try '%s'.\n", chosen.c_str());
        }
    }

    detectedChannel = matchedCh;
    return chosen;
}

void startWiFiAttempt() {
    if (activeTargetSsid.isEmpty()) activeTargetSsid = String(cfgSsid);
    if (activeTargetPass.isEmpty()) activeTargetPass = String(cfgPass);

    Serial.printf("[WiFi] Joining Cozmo hotspot '%s'...\n", activeTargetSsid.c_str());
    WiFi.disconnect(false);
    delay(40);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    WiFi.begin(activeTargetSsid.c_str(), activeTargetPass.c_str());
    linkState   = LINK_WIFI_CONNECTING;
    linkStateMs = millis();
}

void updateLinkStateMachine() {
    uint32_t now = millis();

    if (cozmo.isConnected()) {
        if (!wasConnected) {
            wasConnected = true;
            linkState = LINK_CONNECTED;
            onCozmoConnected();
        }
        return;
    } else if (wasConnected) {
        wasConnected = false;
        Serial.println("[Cozmo] Session lost or window reset! Reconnecting...");
        cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;
        demoActive = false;
        testMoveActive = false;
        cubeState = CM_IDLE;
        if (WiFi.status() == WL_CONNECTED) {
            cozmo.attachWiFi();
            cozmo.startConnect();
            linkState = LINK_COZMO_HANDSHAKE;
            linkStateMs = now;
        } else {
            linkState = LINK_RETRY_WAIT;
            linkStateMs = now;
        }
        return;
    }

    switch (linkState) {
        case LINK_SCAN_NEEDED:
            activeTargetSsid = scanForCozmoSSID(true);
            activeTargetPass = String(cfgPass);
            triedAltPass = false;
            startWiFiAttempt();
            break;

        case LINK_WIFI_CONNECTING:
            if (WiFi.status() == WL_CONNECTED) {
                Serial.printf("[WiFi] Joined '%s' on Ch %d! ESP32 STA IP: %s (RSSI: %d dBm)\n",
                              WiFi.SSID().c_str(), WiFi.channel(),
                              WiFi.localIP().toString().c_str(), WiFi.RSSI());
                if (activeTargetPass != String(cfgPass) || activeTargetSsid != String(cfgSsid)) {
                    strncpy(cfgSsid, activeTargetSsid.c_str(), sizeof(cfgSsid) - 1);
                    cfgSsid[sizeof(cfgSsid) - 1] = '\0';
                    strncpy(cfgPass, activeTargetPass.c_str(), sizeof(cfgPass) - 1);
                    cfgPass[sizeof(cfgPass) - 1] = '\0';
                    savePreferences();
                    Serial.printf("[Config] Saved working credentials for '%s' to Flash.\n", cfgSsid);
                }

                if (cozmo.attachWiFi() && cozmo.startConnect()) {
                    Serial.println("[Cozmo] Sending UDP handshake to 172.31.1.1:5551...");
                    linkState = LINK_COZMO_HANDSHAKE;
                    linkStateMs = now;
                } else {
                    linkState = LINK_RETRY_WAIT;
                    linkStateMs = now;
                }
            } else if (now - linkStateMs >= WIFI_ATTEMPT_MS) {
                if (!triedAltPass && String(cfgPass) == String(DEFAULT_COZMO_PASS) &&
                    activeTargetPass != String(ALT_COZMO_PASS)) {
                    triedAltPass = true;
                    activeTargetPass = String(ALT_COZMO_PASS);
                    Serial.println("[WiFi] Primary password timed out; trying alternate password for this Cozmo...");
                    startWiFiAttempt();
                } else {
                    Serial.println("[WiFi] Could not join Cozmo Wi-Fi yet. Retrying soon...");
                    linkState = LINK_RETRY_WAIT;
                    linkStateMs = now;
                }
            }
            break;

        case LINK_COZMO_HANDSHAKE:
            if (WiFi.status() != WL_CONNECTED) {
                Serial.println("[WiFi] STA link dropped during handshake.");
                linkState = LINK_RETRY_WAIT;
                linkStateMs = now;
            } else if (now - linkStateMs >= 8000) {
                Serial.println("[Cozmo] Handshake timed out; restarting reset handshake...");
                cozmo.attachWiFi();
                cozmo.startConnect();
                linkStateMs = now;
            }
            break;

        case LINK_CONNECTED:
            break;

        case LINK_RETRY_WAIT:
            if (now - linkStateMs >= WIFI_RETRY_DELAY_MS) {
                linkState = LINK_SCAN_NEEDED;
            }
            break;
    }
}

void onCozmoConnected() {
    Serial.println("========================================================");
    Serial.println("   >>> SUCCESS: ESP32 CONNECTED TO COZMO ROBOT! <<<     ");
    Serial.printf ("   Cozmo Wi-Fi : %s (172.31.1.1:5551)\n", WiFi.SSID().c_str());
    Serial.printf ("   ESP32 WebUI : http://%s (Hotspot: %s)\n",
                  WiFi.softAPIP().toString().c_str(), AP_SSID);
    Serial.println("========================================================");

    cozmo.setHeadLight(true);
    headlightOn = true;
    cozmo.enableStopOnCliff(cliffSafetyOn);
    cozmo.requestCameraCalibration();
    cozmo.setVolume(volumePctToU16(soundVolumePct));
    cozmo.showText("ESP32\nREADY!", -1, -1, 2);
    applyBackpackLedState();

    uint32_t t0 = millis();
    while (millis() - t0 < 250) {
        cozmo.update();
        delay(10);
    }
    cozmo.moveHead(0.6f);
    t0 = millis();
    while (millis() - t0 < 220) {
        cozmo.update();
        delay(10);
    }
    cozmo.moveHead(0.0f);
    cozmo.update();
}

// ============================================================================
// Scripted Sequences & Sound Helpers
// ============================================================================
void startTestMove() {
    if (!cozmo.isConnected()) {
        Serial.println("[TestMove] Ignored: Cozmo not connected.");
        return;
    }
    cancelCubeMission();
    demoActive = false;
    testMoveActive = true;
    seqStepIdx = 0;
    seqStepMs = millis();
    lastAction = String("TestMove: ") + TEST_MOVE_STEPS[0].label;
    Serial.printf("[TestMove] STARTED! Step 1/%d: %s\n", TEST_MOVE_COUNT, TEST_MOVE_STEPS[0].label);
    if (TEST_MOVE_STEPS[0].setFace) {
        cozmo.showFace(TEST_MOVE_STEPS[0].face);
    }
}

void updateScriptedSequence(const MotionStep* steps, int count, bool loopSeq) {
    uint32_t now = millis();
    if (now - seqStepMs >= steps[seqStepIdx].durationMs) {
        seqStepIdx++;
        if (seqStepIdx >= count) {
            if (loopSeq) {
                seqStepIdx = 0;
            } else {
                testMoveActive = false;
                cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;
                cozmo.stopAll();
                cozmo.showText("TEST\nDONE!", -1, -1, 2);
                lastAction = "TestMove Complete";
                Serial.printf("[TestMove] COMPLETE! (rx=%u inFlight=%u rtx=%u)\n",
                              cozmo.rxFrames(), cozmo.inFlight(), cozmo.retransmits());
                return;
            }
        }
        seqStepMs = now;
        const MotionStep& s = steps[seqStepIdx];
        lastAction = String(loopSeq ? "Demo: " : "TestMove: ") + s.label;
        if (s.setFace) {
            cozmo.showFace(s.face);
        }
    }

    const MotionStep& cur = steps[seqStepIdx];
    cozmo.moveLift(cur.liftSpeed);
    cozmo.moveHead(cur.headSpeed);
    if (cur.leftMmps != 0.0f || cur.rightMmps != 0.0f) {
        cozmo.driveWheels(cur.leftMmps, cur.rightMmps);
    } else if (cur.liftSpeed == 0.0f && cur.headSpeed == 0.0f) {
        cozmo.stopAll();
    } else {
        cozmo.driveWheels(0.0f, 0.0f);
    }
}

bool applyFaceByName(const String& faceName) {
    String f = faceName;
    f.trim();
    f.toUpperCase();
    if (f == "HAPPY")                return cozmo.showFace(FACE_HAPPY);
    if (f == "ANGRY")                return cozmo.showFace(FACE_ANGRY);
    if (f == "SAD")                  return cozmo.showFace(FACE_SAD);
    if (f == "SURPRISED")            return cozmo.showFace(FACE_SURPRISED);
    if (f == "HEARTS" || f == "LOVE") return cozmo.showFace(FACE_HEARTS);
    if (f == "BLINK")                return cozmo.showFace(FACE_BLINK);
    if (f == "WINK")                 return cozmo.showFace(FACE_WINK);
    if (f == "SLEEP")                return cozmo.showFace(FACE_SLEEP);
    if (f == "QUESTION")             return cozmo.showFace(FACE_QUESTION);
    return cozmo.showFace(FACE_NEUTRAL);
}

void playSoundByName(const String& soundName) {
    if (!cozmo.isConnected()) return;
    String s = soundName;
    s.trim();
    s.toUpperCase();
    cozmo.setVolume(volumePctToU16(soundVolumePct));

    if (s == "HELLO") {
        cozmo.showText("HELLO!", -1, -1, 2);
        cozmo.playHelloVoice();
    } else if (s == "HAPPY") {
        cozmo.playChirp(600.0f, 1700.0f, 180);
        delay(40);
        cozmo.playChirp(1100.0f, 2200.0f, 180);
    } else if (s == "BEEP") {
        cozmo.playBeep(120);
        delay(60);
        cozmo.playBeep(120);
    } else if (s == "SIREN") {
        for (int i = 0; i < 2; i++) {
            cozmo.playTone(850.0f, 130, 1.0f);
            cozmo.playTone(1250.0f, 130, 1.0f);
        }
    } else if (s == "MUSIC") {
        cozmo.playTone(523.25f, 110, 1.0f);
        delay(20);
        cozmo.playTone(659.25f, 110, 1.0f);
        delay(20);
        cozmo.playTone(783.99f, 110, 1.0f);
        delay(20);
        cozmo.playTone(1046.50f, 200, 1.0f);
    } else if (s == "LASER") {
        for (int i = 0; i < 2; i++) {
            cozmo.playChirp(2500.0f, 400.0f, 110);
            delay(50);
        }
    } else if (s == "STARWARS") {
        const float n[] = { 440, 440, 440, 349.23f, 523.25f, 440, 349.23f, 523.25f, 440 };
        const int   d[] = { 300, 300, 300, 220,     100,     300, 220,     100,     500 };
        for (int i = 0; i < 9; i++) { cozmo.playTone(n[i], d[i], 1.0f); delay(35); }
    } else if (s == "MARIO") {
        const float n[] = { 659.25f, 659.25f, 0, 659.25f, 0, 523.25f, 659.25f, 783.99f, 392.0f };
        const int   d[] = { 120,     120,     80,120,     80,120,     180,     260,     260 };
        for (int i = 0; i < 9; i++) { if (n[i] > 1) cozmo.playTone(n[i], d[i], 1.0f); else delay(d[i]); delay(25); }
    } else if (s == "BIRTHDAY") {
        const float n[] = { 261.63f, 261.63f, 293.66f, 261.63f, 349.23f, 329.63f };
        const int   d[] = { 160,     120,     280,     280,     280,     420 };
        for (int i = 0; i < 6; i++) { cozmo.playTone(n[i], d[i], 1.0f); delay(30); }
    } else if (s == "ODE") {
        const float n[] = { 329.63f, 329.63f, 349.23f, 392.0f, 392.0f, 349.23f, 329.63f, 293.66f, 261.63f };
        const int   d[] = { 180,     180,     180,     180,    180,    180,     180,     180,     320 };
        for (int i = 0; i < 9; i++) { cozmo.playTone(n[i], d[i], 1.0f); delay(25); }
    }
}

// ============================================================================
// HTTP Web Server & REST API (192.168.4.1)
// ============================================================================
void setupWebServer() {
    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", INDEX_HTML);
    });

    server.on("/api/status", HTTP_GET, []() {
        bool freshDet = lastDet.found && (millis() - cubeLastSeenMs < 1200);
        String json = "{";
        json += "\"cfgSsid\":\"" + jsonEscape(String(cfgSsid)) + "\",";
        json += "\"activeSsid\":\"" + jsonEscape(WiFi.status() == WL_CONNECTED ? WiFi.SSID() : activeTargetSsid) + "\",";
        json += "\"wifiConnected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
        json += "\"cozmoConnected\":" + String(cozmo.isConnected() ? "true" : "false") + ",";
        json += "\"linkState\":\"" + String(linkStateName(linkState)) + "\",";
        json += "\"rssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0) + ",";
        json += "\"battery\":" + String(cozmo.batteryVoltage(), 2) + ",";
        json += "\"liftMm\":" + String(cozmo.liftHeightMm(), 1) + ",";
        json += "\"headDeg\":" + String(cozmo.headAngleRad() * 57.2958f, 1) + ",";
        json += "\"poseX\":" + String(cozmo.poseX(), 1) + ",";
        json += "\"poseY\":" + String(cozmo.poseY(), 1) + ",";
        json += "\"poseDeg\":" + String(cozmo.poseAngleRad() * 57.2958f, 1) + ",";
        json += "\"pitchDeg\":" + String(cozmo.posePitchRad() * 57.2958f, 1) + ",";
        json += "\"cliff\":[" + String(cozmo.cliffRaw(0)) + "," + String(cozmo.cliffRaw(1)) + "," +
                String(cozmo.cliffRaw(2)) + "," + String(cozmo.cliffRaw(3)) + "],";
        json += "\"cliffDet\":" + String(cozmo.isCliffDetected() ? "true" : "false") + ",";
        json += "\"cliffSafe\":" + String(cliffSafetyOn ? "true" : "false") + ",";
        json += "\"accel\":[" + String(cozmo.accelX(), 0) + "," + String(cozmo.accelY(), 0) + "," + String(cozmo.accelZ(), 0) + "],";
        json += "\"gyro\":[" + String(cozmo.gyroX(), 2) + "," + String(cozmo.gyroY(), 2) + "," + String(cozmo.gyroZ(), 2) + "],";
        json += "\"onCharger\":" + String(cozmo.isOnCharger() ? "true" : "false") + ",";
        json += "\"charging\":" + String(cozmo.isCharging() ? "true" : "false") + ",";
        json += "\"pickedUp\":" + String(cozmo.isPickedUp() ? "true" : "false") + ",";
        json += "\"pathing\":" + String(cozmo.isPathing() ? "true" : "false") + ",";
        json += "\"btn\":" + String(cozmo.backpackButtonPressed() ? "true" : "false") + ",";
        json += "\"btnCnt\":" + String(cozmo.backpackButtonPressCount()) + ",";
        json += "\"camCalib\":" + String(cozmo.hasCameraCalib() ? "true" : "false") + ",";
        json += "\"camFx\":" + String(cozmo.camFocalX(), 1) + ",";
        json += "\"camFy\":" + String(cozmo.camFocalY(), 1) + ",";
        json += "\"motion\":" + String(lastMotion.detected ? "true" : "false") + ",";
        json += "\"motionPct\":" + String(lastMotion.ratio * 100.0f, 1) + ",";
        json += "\"motionCx\":" + String(lastMotion.cx, 2) + ",";
        json += "\"react\":" + String(reactionsEnabled ? "true" : "false") + ",";
        json += "\"eyes\":" + String(livingEyesEnabled ? "true" : "false") + ",";
        json += "\"faceTrack\":" + String(faceTrackEnabled ? "true" : "false") + ",";
        json += "\"labRun\":" + String(labRunning ? "true" : "false") + ",";
        json += "\"carrying\":" + String(cozmo.isCarryingBlock() ? "true" : "false") + ",";
        json += "\"speed\":" + String(speedScale, 2) + ",";
        json += "\"volumePct\":" + String(soundVolumePct) + ",";
        json += "\"headlight\":" + String(headlightOn ? "true" : "false") + ",";
        json += "\"demo\":" + String(demoActive ? "true" : "false") + ",";
        json += "\"camOn\":" + String(cozmo.cameraEnabled() ? "true" : "false") + ",";
        json += "\"camFrames\":" + String(cozmo.frameCount()) + ",";
        json += "\"cubeState\":\"" + String(cubeStateName(cubeState)) + "\",";
        json += "\"rxFrames\":" + String(cozmo.rxFrames()) + ",";
        json += "\"inFlight\":" + String(cozmo.inFlight()) + ",";
        json += "\"retransmits\":" + String(cozmo.retransmits()) + ",";
        json += "\"ledMode\":\"" + String(ledModeName(ledMode)) + "\",";
        json += "\"ledSides\":" + String(ledIncludeSides ? "true" : "false") + ",";
        json += "\"cubes\":[";
        bool firstCube = true;
        for (int i = 1; i <= CozmoClient::MAX_CUBES; i++) {
            const CozmoClient::CubeInfo& ci = cozmo.cubeInfo(i);
            if (!ci.available && !ci.connected) continue;
            if (!firstCube) json += ",";
            firstCube = false;
            char snBuf[10];
            snprintf(snBuf, sizeof(snBuf), "%08X", (unsigned)ci.factoryId);
            json += "{\"slot\":" + String(i);
            json += ",\"type\":" + String(ci.objectType);
            json += ",\"typeName\":\"" + String(cubeTypeName(ci.objectType)) + "\"";
            json += ",\"sn\":\"" + String(snBuf) + "\"";
            json += ",\"avail\":" + String(ci.available ? "true" : "false");
            json += ",\"conn\":" + String(ci.connected ? "true" : "false");
            json += ",\"rssi\":" + String(ci.rssi);
            json += ",\"batt\":" + String(ci.batteryLevel);
            json += ",\"moving\":" + String(ci.moving ? "true" : "false");
            json += ",\"taps\":" + String(ci.tapCount);
            json += ",\"axis\":\"" + String(upAxisName(ci.upAxis)) + "\"";
            json += ",\"accOn\":" + String(ci.accelStreaming ? "true" : "false");
            json += ",\"acc\":[" + String(ci.accelX, 1) + "," + String(ci.accelY, 1) + "," + String(ci.accelZ, 1) + "]}";
        }
        json += "],";
        json += "\"det\":{\"found\":" + String(freshDet ? "true" : "false");
        if (freshDet) {
            json += ",\"cubeId\":" + String(lastDet.cubeId);
            json += ",\"score\":" + String(lastDet.score, 2);
            json += ",\"x\":" + String(lastDet.x);
            json += ",\"y\":" + String(lastDet.y);
            json += ",\"w\":" + String(lastDet.w);
            json += ",\"h\":" + String(lastDet.h);
            json += ",\"distMm\":" + String(lastDet.distMm, 1);
        }
        json += "}}";
        server.send(200, "application/json", json);
    });

    server.on("/api/cam", HTTP_GET, []() {
        bool en = server.hasArg("on") && server.arg("on") == "1";
        if (cozmo.isConnected()) {
            cozmo.enableCamera(en, false);
        }
        server.send(200, "text/plain", en ? "CAM ON" : "CAM OFF");
    });

    server.on("/api/cam.jpg", HTTP_GET, []() {
        const std::vector<uint8_t>& mini = cozmo.latestMiniGray();
        std::vector<uint8_t> jpeg;
        if (mini.size() < 4 ||
            !cozmovision::minigrayToJpeg(mini.data(), mini.size(),
                                         cozmo.latestFrameWidth(), cozmo.latestFrameHeight(), jpeg)) {
            server.send(204, "text/plain", "");
            return;
        }
        server.sendHeader("Cache-Control", "no-store");
        server.send_P(200, "image/jpeg", reinterpret_cast<const char*>(jpeg.data()), jpeg.size());
    });

    server.on("/api/cube", HTTP_GET, []() {
        String mode = server.hasArg("mode") ? server.arg("mode") : "pickup";
        if (mode == "putdown") {
            startCubePutDown();
            server.send(200, "text/plain", "PUTTING_DOWN");
        } else if (mode == "stop") {
            cancelCubeMission();
            if (cozmo.isConnected()) cozmo.stopAll();
            server.send(200, "text/plain", "STOPPED");
        } else {
            int id = server.hasArg("id") ? server.arg("id").toInt() : 3;
            startCubePickup(id, false);
            server.send(200, "text/plain", cozmo.isConnected() ? "STARTED" : "NOT_CONNECTED");
        }
    });

    server.on("/api/testmove", HTTP_GET, []() {
        if (!cozmo.isConnected()) {
            server.send(200, "text/plain", "NOT_CONNECTED");
            return;
        }
        startTestMove();
        server.send(200, "text/plain", "STARTED");
    });

    server.on("/api/drive", HTTP_GET, []() {
        float t = server.hasArg("t") ? server.arg("t").toFloat() : 0.0f;
        float s = server.hasArg("s") ? server.arg("s").toFloat() : 0.0f;
        bool hold = server.hasArg("hold") && server.arg("hold") == "1";

        if (t > 1.0f) t = 1.0f;
        if (t < -1.0f) t = -1.0f;
        if (s > 1.0f) s = 1.0f;
        if (s < -1.0f) s = -1.0f;

        demoActive = false;
        testMoveActive = false;
        if (cubeState != CM_HOLDING) cancelCubeMission();
        cmdThrottle = t * speedScale;
        cmdSteering = s * speedScale;
        if (t == 0.0f && s == 0.0f) {
            driveExpireMs = 0;
            if (cozmo.isConnected()) cozmo.driveArcade(0.0f, 0.0f);
        } else {
            driveExpireMs = millis() + (hold ? DRIVE_HOLD_WATCHDOG_MS : DRIVE_TAP_STEP_MS);
            if (cozmo.isConnected()) cozmo.driveArcade(cmdThrottle, cmdSteering);
        }
        server.send(200, "text/plain", cozmo.isConnected()
                    ? ("OK (Q=" + String(cozmo.inFlight()) + ")") : "NOT_CONNECTED");
    });

    server.on("/api/lift", HTTP_GET, []() {
        float v = server.hasArg("v") ? server.arg("v").toFloat() : 0.0f;
        bool hold = server.hasArg("hold") && server.arg("hold") == "1";
        if (v > 1.0f) v = 1.0f;
        if (v < -1.0f) v = -1.0f;
        demoActive = false;
        testMoveActive = false;
        cancelCubeMission();
        cmdLift = v * DEFAULT_LIFT_SPEED;
        liftExpireMs = (cmdLift == 0.0f) ? 0 : (millis() + (hold ? MOTOR_MAX_RUN_MS : ACTUATOR_TAP_STEP_MS));
        if (cozmo.isConnected()) cozmo.moveLift(cmdLift);
        server.send(200, "text/plain", cozmo.isConnected() ? "OK" : "NOT_CONNECTED");
    });

    server.on("/api/head", HTTP_GET, []() {
        float v = server.hasArg("v") ? server.arg("v").toFloat() : 0.0f;
        bool hold = server.hasArg("hold") && server.arg("hold") == "1";
        if (v > 1.0f) v = 1.0f;
        if (v < -1.0f) v = -1.0f;
        demoActive = false;
        testMoveActive = false;
        if (cubeState != CM_HOLDING) cancelCubeMission();
        cmdHead = v * DEFAULT_HEAD_SPEED;
        headExpireMs = (cmdHead == 0.0f) ? 0 : (millis() + (hold ? MOTOR_MAX_RUN_MS : ACTUATOR_TAP_STEP_MS));
        if (cozmo.isConnected()) cozmo.moveHead(cmdHead);
        server.send(200, "text/plain", cozmo.isConnected() ? "OK" : "NOT_CONNECTED");
    });

    server.on("/api/stop", HTTP_GET, []() {
        stopAllAutonomous();
        cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;
        if (cozmo.isConnected()) {
            cozmo.clearPath();
            cozmo.stopAll();
        }
        server.send(200, "text/plain", "STOPPED");
    });

    server.on("/api/path", HTTP_GET, []() {
        if (!cozmo.isConnected()) { server.send(200, "text/plain", "NOT_CONNECTED"); return; }
        stopAllAutonomous();
        if (server.hasArg("move")) {
            float mm = server.arg("move").toFloat();
            float spd = server.hasArg("spd") ? server.arg("spd").toFloat() : 95.0f;
            bool ok = cozmo.driveDistanceMm(mm, spd);
            server.send(200, "text/plain", ok ? ("MOVE " + String(mm, 0) + "mm") : "BUSY");
        } else if (server.hasArg("turn")) {
            float deg = server.arg("turn").toFloat();
            float spd = server.hasArg("spd") ? server.arg("spd").toFloat() : 2.0f;
            bool ok = cozmo.turnAngleDeg(deg, spd);
            server.send(200, "text/plain", ok ? ("TURN " + String(deg, 0) + "deg") : "BUSY");
        } else if (server.hasArg("origin")) {
            cozmo.resetOrigin();
            server.send(200, "text/plain", "ORIGIN_RESET");
        } else {
            cozmo.clearPath();
            server.send(200, "text/plain", "PATH_CLEARED");
        }
    });

    server.on("/api/cliff", HTTP_GET, []() {
        cliffSafetyOn = server.hasArg("on") && server.arg("on") == "1";
        if (cozmo.isConnected()) cozmo.enableStopOnCliff(cliffSafetyOn);
        server.send(200, "text/plain", cliffSafetyOn ? "CLIFF_SAFE_ON" : "CLIFF_SAFE_OFF");
    });

    server.on("/api/calib", HTTP_GET, []() {
        if (cozmo.isConnected()) cozmo.requestCameraCalibration();
        server.send(200, "text/plain", cozmo.isConnected() ? "REQUESTED" : "NOT_CONNECTED");
    });

    server.on("/api/cube/accel", HTTP_GET, []() {
        int id = server.hasArg("id") ? server.arg("id").toInt() : 0;
        bool on = server.hasArg("on") && server.arg("on") == "1";
        bool ok = cozmo.streamCubeAccel(id, on);
        server.send(200, "text/plain", ok ? (on ? "ACCEL_ON" : "ACCEL_OFF") : "ERR");
    });

    server.on("/api/mood", HTTP_GET, []() {
        String m = server.hasArg("name") ? server.arg("name") : "IDLE";
        if (cozmo.isConnected()) applyMoodByName(m);
        server.send(200, "text/plain", cozmo.isConnected() ? ("MOOD " + m) : "NOT_CONNECTED");
    });

    server.on("/api/speechanim", HTTP_GET, []() {
        int t = server.hasArg("t") ? server.arg("t").toInt() : 5;
        uint32_t ms = server.hasArg("ms") ? static_cast<uint32_t>(server.arg("ms").toInt()) : 2500;
        if (cozmo.isConnected()) startSpeechAnim(t, ms);
        server.send(200, "text/plain", cozmo.isConnected() ? ("SPEECH_ANIM T=" + String(t)) : "NOT_CONNECTED");
    });

    server.on("/api/react", HTTP_GET, []() {
        reactionsEnabled = server.hasArg("on") && server.arg("on") == "1";
        server.send(200, "text/plain", reactionsEnabled ? "REACTIONS_ON" : "REACTIONS_OFF");
    });

    server.on("/api/eyes", HTTP_GET, []() {
        livingEyesEnabled = server.hasArg("on") && server.arg("on") == "1";
        lastBlinkMs = millis();
        server.send(200, "text/plain", livingEyesEnabled ? "LIVING_EYES_ON" : "LIVING_EYES_OFF");
    });

    server.on("/api/track", HTTP_GET, []() {
        if (server.hasArg("on")) {
            faceTrackEnabled = (server.arg("on") == "1");
            if (!faceTrackEnabled && cozmo.isConnected()) cozmo.stopAll();
        }
        if (server.hasArg("found")) {
            faceTrackVisible = (server.arg("found") == "1");
            if (faceTrackVisible) {
                faceTrackCx = server.arg("cx").toFloat();
                faceTrackCy = server.arg("cy").toFloat();
                faceTrackSeenMs = millis();
            }
        }
        server.send(200, "text/plain", faceTrackEnabled ? "TRACK_ON" : "TRACK_OFF");
    });

    server.on("/api/llm", HTTP_GET, []() {
        String cmd = server.hasArg("cmd") ? server.arg("cmd") : "";
        if (!cozmo.isConnected()) { server.send(200, "text/plain", "NOT_CONNECTED"); return; }
        int cnt = enqueueLlmTags(cmd);
        server.send(200, "text/plain", cnt > 0 ? ("RUNNING " + String(cnt) + " TAGS") : "NO_VALID_TAGS");
    });

    server.on("/api/lab/run", HTTP_GET, []() {
        if (!cozmo.isConnected()) { server.send(200, "text/plain", "NOT_CONNECTED"); return; }
        String prog = server.hasArg("p") ? server.arg("p") : "";
        bool lp = server.hasArg("loop") && server.arg("loop") == "1";
        stopAllAutonomous();
        labProgram.clear();
        // Format: cmd:arg1:arg2;cmd:arg1:arg2;...
        int start = 0;
        while (start < (int)prog.length() && labProgram.size() < 24) {
            int semi = prog.indexOf(';', start);
            String tok = (semi >= 0) ? prog.substring(start, semi) : prog.substring(start);
            tok.trim();
            if (tok.length() > 0) {
                int c1 = tok.indexOf(':');
                int c2 = (c1 >= 0) ? tok.indexOf(':', c1 + 1) : -1;
                LabStep st;
                st.cmd  = (c1 >= 0) ? tok.substring(0, c1) : tok;
                st.arg1 = (c1 >= 0) ? ((c2 >= 0) ? tok.substring(c1 + 1, c2) : tok.substring(c1 + 1)) : "";
                st.arg2 = (c2 >= 0) ? tok.substring(c2 + 1) : "";
                st.cmd.toLowerCase();
                st.durMs = 700;
                if (st.cmd == "wait") st.durMs = static_cast<uint32_t>(constrain(st.arg1.toInt(), 100, 10000));
                else if (st.cmd == "move") st.durMs = static_cast<uint32_t>(constrain((int)(fabsf(st.arg1.toFloat()) * 14.0f) + 600, 700, 6000));
                else if (st.cmd == "turn") st.durMs = static_cast<uint32_t>(constrain((int)(fabsf(st.arg1.toFloat()) * 12.0f) + 600, 700, 5000));
                else if (st.cmd == "speech") st.durMs = static_cast<uint32_t>(constrain(st.arg2.toInt() > 0 ? st.arg2.toInt() : 2000, 500, 8000));
                else if (st.cmd == "sound") st.durMs = 1500;
                labProgram.push_back(st);
            }
            if (semi < 0) break;
            start = semi + 1;
        }
        if (!labProgram.empty()) {
            labLoop = lp;
            labIdx = 0;
            labStepStarted = false;
            labRunning = true;
            server.send(200, "text/plain", "LAB_STARTED (" + String(labProgram.size()) + " steps)");
        } else {
            server.send(200, "text/plain", "EMPTY_PROGRAM");
        }
    });

    // Web OTA firmware update endpoint (upload .bin directly from browser!)
    server.on("/update", HTTP_POST,
        []() {
            bool ok = !Update.hasError();
            server.sendHeader("Connection", "close");
            server.send(200, "text/plain", ok ? "OTA_OK_REBOOTING" : "OTA_FAIL");
            if (ok) { delay(300); ESP.restart(); }
        },
        []() {
            HTTPUpload& upload = server.upload();
            if (upload.status == UPLOAD_FILE_START) {
                Serial.printf("[OTA] Receiving firmware: %s\n", upload.filename.c_str());
                stopAllAutonomous();
                if (cozmo.isConnected()) cozmo.stopAll();
                if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
                    Update.printError(Serial);
                }
            } else if (upload.status == UPLOAD_FILE_WRITE) {
                if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
                    Update.printError(Serial);
                }
            } else if (upload.status == UPLOAD_FILE_END) {
                if (Update.end(true)) {
                    Serial.printf("[OTA] Update Success (%u bytes)! Rebooting...\n", (unsigned)upload.totalSize);
                } else {
                    Update.printError(Serial);
                }
            }
        }
    );

    server.on("/api/speed", HTTP_GET, []() {
        if (server.hasArg("v")) {
            float v = server.arg("v").toFloat();
            if (v < 0.1f) v = 0.1f;
            if (v > 1.0f) v = 1.0f;
            speedScale = v;
        }
        server.send(200, "text/plain", String(speedScale * 100.0f, 0) + "%");
    });

    server.on("/api/light", HTTP_GET, []() {
        headlightOn = server.hasArg("on") && server.arg("on") == "1";
        if (cozmo.isConnected()) cozmo.setHeadLight(headlightOn);
        server.send(200, "text/plain", headlightOn ? "ON" : "OFF");
    });

    server.on("/api/led", HTTP_GET, []() {
        if (server.hasArg("sides")) {
            ledIncludeSides = (server.arg("sides") == "1");
        }
        if (server.hasArg("f") && server.hasArg("m") && server.hasArg("r")) {
            parseColorString(server.arg("f"), zoneF[0], zoneF[1], zoneF[2]);
            parseColorString(server.arg("m"), zoneM[0], zoneM[1], zoneM[2]);
            parseColorString(server.arg("r"), zoneR[0], zoneR[1], zoneR[2]);
            ledMode = LED_CUSTOM;
        } else {
            if (server.hasArg("hex")) {
                parseColorString(server.arg("hex"), ledR, ledG, ledB);
            } else if (server.hasArg("color")) {
                parseColorString(server.arg("color"), ledR, ledG, ledB);
            } else if (server.hasArg("r") || server.hasArg("g") || server.hasArg("b")) {
                ledR = static_cast<uint8_t>(constrain(server.arg("r").toInt(), 0, 255));
                ledG = static_cast<uint8_t>(constrain(server.arg("g").toInt(), 0, 255));
                ledB = static_cast<uint8_t>(constrain(server.arg("b").toInt(), 0, 255));
            }
            if (server.hasArg("mode")) {
                ledMode = parseLedMode(server.arg("mode"), LED_SOLID);
            } else if (ledMode == LED_OFF) {
                ledMode = LED_SOLID;
            }
        }
        if (cozmo.isConnected()) {
            applyBackpackLedState();
        }
        server.send(200, "text/plain", cozmo.isConnected() ? String(ledModeName(ledMode)) : "NOT_CONNECTED");
    });

    server.on("/api/cube/discover", HTTP_GET, []() {
        if (cozmo.isConnected()) cozmo.setAccessoryDiscovery(true);
        server.send(200, "text/plain", cozmo.isConnected() ? "DISCOVERING" : "NOT_CONNECTED");
    });

    server.on("/api/cube/connect", HTTP_GET, []() {
        int id = server.hasArg("id") ? server.arg("id").toInt() : 0;
        bool on = !server.hasArg("on") || server.arg("on") == "1";
        if (!cozmo.isConnected()) {
            server.send(200, "text/plain", "NOT_CONNECTED");
            return;
        }
        if (id == 0) {
            if (on) {
                int sent = cozmo.connectAllCubes();
                server.send(200, "text/plain", sent > 0 ? ("CONNECTING " + String(sent)) : "ALL_CONNECTED_OR_NONE");
            } else {
                cozmo.disconnectAllCubes();
                server.send(200, "text/plain", "DISCONNECTED_ALL");
            }
            return;
        }
        bool ok = (id >= 1 && id <= CozmoClient::MAX_CUBES)
            ? (on ? cozmo.connectCube(id) : cozmo.disconnectCube(id))
            : false;
        server.send(200, "text/plain", ok ? (on ? "CONNECTING" : "DISCONNECTED") : "UNAVAILABLE");
    });

    server.on("/api/cube/demo", HTTP_GET, []() {
        static const uint8_t DEMO_RGB[4][3] = {
            { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 0 }
        };
        int applied = 0;
        if (cozmo.isConnected()) {
            for (int c = 1; c <= CozmoClient::MAX_CUBES; c++) {
                if (!cozmo.cubeInfo(c).connected) continue;
                const uint8_t* rgb = DEMO_RGB[(c - 1) % 4];
                if (cozmo.setCubeColor(c, rgb[0], rgb[1], rgb[2])) applied++;
            }
        }
        server.send(200, "text/plain", applied > 0 ? ("DEMO (" + String(applied) + " CUBES)") : "NO_CONNECTED_CUBE");
    });

    server.on("/api/cube/led", HTTP_GET, []() {
        int id = server.hasArg("id") ? server.arg("id").toInt() : 0;
        String mode = server.hasArg("mode") ? server.arg("mode") : "solid";
        mode.toLowerCase();
        uint8_t r = 0, g = 255, b = 255;
        if (server.hasArg("hex")) {
            parseColorString(server.arg("hex"), r, g, b);
        } else if (server.hasArg("color")) {
            parseColorString(server.arg("color"), r, g, b);
        } else if (server.hasArg("r") || server.hasArg("g") || server.hasArg("b")) {
            r = static_cast<uint8_t>(constrain(server.arg("r").toInt(), 0, 255));
            g = static_cast<uint8_t>(constrain(server.arg("g").toInt(), 0, 255));
            b = static_cast<uint8_t>(constrain(server.arg("b").toInt(), 0, 255));
        }

        int applied = 0;
        if (cozmo.isConnected()) {
            int first = (id >= 1 && id <= CozmoClient::MAX_CUBES) ? id : 1;
            int last  = (id >= 1 && id <= CozmoClient::MAX_CUBES) ? id : CozmoClient::MAX_CUBES;
            for (int c = first; c <= last; c++) {
                if (!cozmo.cubeInfo(c).connected) continue;
                bool ok = false;
                if (mode == "off")        ok = cozmo.setCubeLightsOff(c);
                else if (mode == "pulse") ok = cozmo.setCubePulse(c, r, g, b);
                else if (mode == "blink") ok = cozmo.setCubeBlink(c, r, g, b);
                else if (mode == "spin")  ok = cozmo.setCubeSpin(c, r, g, b, 32);
                else                      ok = cozmo.setCubeColor(c, r, g, b);
                if (ok) applied++;
            }
        }
        server.send(200, "text/plain", applied > 0 ? ("APPLIED (" + String(applied) + ")") : "NO_CONNECTED_CUBE");
    });

    server.on("/api/face", HTTP_GET, []() {
        String name = server.hasArg("name") ? server.arg("name") : "NEUTRAL";
        if (cozmo.isConnected()) applyFaceByName(name);
        server.send(200, "text/plain", cozmo.isConnected() ? ("FACE " + name) : "NOT_CONNECTED");
    });

    server.on("/api/text", HTTP_GET, []() {
        String msg = server.hasArg("msg") ? server.arg("msg") : "";
        msg.replace("|", "\n");
        if (cozmo.isConnected() && msg.length() > 0) {
            cozmo.showText(msg.c_str(), -1, -1, 2);
        }
        server.send(200, "text/plain", cozmo.isConnected() ? "SHOWN" : "NOT_CONNECTED");
    });

    server.on("/api/sound", HTTP_GET, []() {
        String name = server.hasArg("name") ? server.arg("name") : "BEEP";
        pendingSound = name;
        server.send(200, "text/plain", cozmo.isConnected() ? ("PLAY " + name) : "NOT_CONNECTED");
    });

    server.on("/api/volume", HTTP_GET, []() {
        int lvl = server.hasArg("level") ? server.arg("level").toInt() : 100;
        soundVolumePct = constrain(lvl, 0, 100);
        uint16_t raw = volumePctToU16(soundVolumePct);
        cozmo.setVolume(raw);
        lastAction = "Volume " + String(soundVolumePct) + "%";
        server.send(200, "text/plain", "VOL " + String(soundVolumePct) + "%");
    });

    server.on("/api/demo", HTTP_GET, []() {
        demoActive = server.hasArg("on") && server.arg("on") == "1";
        testMoveActive = false;
        cancelCubeMission();
        if (demoActive) {
            seqStepIdx = 0;
            seqStepMs = millis();
            if (cozmo.isConnected() && DEMO_STEPS[0].setFace) {
                cozmo.showFace(DEMO_STEPS[0].face);
            }
        } else {
            cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;
            if (cozmo.isConnected()) cozmo.stopAll();
        }
        server.send(200, "text/plain", demoActive ? "ON" : "OFF");
    });

    server.on("/api/scan", HTTP_GET, []() {
        int n = WiFi.scanNetworks();
        String json = "[";
        for (int i = 0; i < n; i++) {
            if (i > 0) json += ",";
            String s = WiFi.SSID(i);
            String u = s;
            u.toUpperCase();
            bool isCozmo = u.startsWith("COZMO");
            json += "{\"ssid\":\"" + jsonEscape(s) + "\",";
            json += "\"rssi\":" + String(WiFi.RSSI(i)) + ",";
            json += "\"ch\":" + String(WiFi.channel(i)) + ",";
            json += "\"cozmo\":" + String(isCozmo ? "true" : "false") + "}";
        }
        json += "]";
        WiFi.scanDelete();
        server.send(200, "application/json", json);
    });

    server.on("/api/config", HTTP_GET, []() {
        if (server.hasArg("ssid") && server.arg("ssid").length() > 0) {
            String s = server.arg("ssid");
            s.trim();
            strncpy(cfgSsid, s.c_str(), sizeof(cfgSsid) - 1);
            cfgSsid[sizeof(cfgSsid) - 1] = '\0';
        }
        if (server.hasArg("pass") && server.arg("pass").length() > 0) {
            String p = server.arg("pass");
            p.trim();
            strncpy(cfgPass, p.c_str(), sizeof(cfgPass) - 1);
            cfgPass[sizeof(cfgPass) - 1] = '\0';
        }
        savePreferences();
        cozmo.disconnect();
        wasConnected = false;
        activeTargetSsid = String(cfgSsid);
        activeTargetPass = String(cfgPass);
        triedAltPass = false;
        server.send(200, "text/plain", "SAVED");
        startWiFiAttempt();
    });

    server.onNotFound([]() {
        server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
        server.send(302, "text/plain", "");
    });

    server.begin();
    Serial.println("[Web] HTTP control server listening on port 80.");
}

// ============================================================================
// NVS Flash Storage
// ============================================================================
void loadPreferences() {
    prefs.begin("cozmo_hs", false);
    String s = prefs.getString("ssid", DEFAULT_COZMO_SSID);
    String p = prefs.getString("pass", DEFAULT_COZMO_PASS);
    prefs.end();

    strncpy(cfgSsid, s.c_str(), sizeof(cfgSsid) - 1);
    cfgSsid[sizeof(cfgSsid) - 1] = '\0';
    strncpy(cfgPass, p.c_str(), sizeof(cfgPass) - 1);
    cfgPass[sizeof(cfgPass) - 1] = '\0';
}

void savePreferences() {
    prefs.begin("cozmo_hs", false);
    prefs.putString("ssid", cfgSsid);
    prefs.putString("pass", cfgPass);
    prefs.end();
}

void resetPreferences() {
    strncpy(cfgSsid, DEFAULT_COZMO_SSID, sizeof(cfgSsid) - 1);
    cfgSsid[sizeof(cfgSsid) - 1] = '\0';
    strncpy(cfgPass, DEFAULT_COZMO_PASS, sizeof(cfgPass) - 1);
    cfgPass[sizeof(cfgPass) - 1] = '\0';
    savePreferences();
}

// ============================================================================
// Serial Command Processor
// ============================================================================
void handleSerialCommands() {
    if (!Serial.available()) return;

    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) return;

    String upper = line;
    upper.toUpperCase();

    if (upper == "FINDCUBE" || upper == "FINDCUBE3" || upper == "PICKUP") {
        startCubePickup(3, false);
        return;
    }
    if (upper == "FINDANY") {
        startCubePickup(0, false);
        return;
    }
    if (upper == "PUTDOWN") {
        startCubePutDown();
        return;
    }
    if (upper == "CAM ON" || upper == "CAM OFF") {
        bool en = (upper == "CAM ON");
        cozmo.enableCamera(en, false);
        Serial.printf("[Cam] Camera %s\n", en ? "ON" : "OFF");
        return;
    }
    if (upper == "TESTMOVE" || upper == "TEST") {
        startTestMove();
        return;
    }
    if (upper == "SCAN") {
        scanForCozmoSSID(true);
        return;
    }
    if (upper == "STATUS") {
        printStatus();
        return;
    }
    if (upper == "SENSORS") {
        printSensors();
        return;
    }
    if (upper == "CLIFF ON" || upper == "CLIFF OFF") {
        cliffSafetyOn = (upper == "CLIFF ON");
        if (cozmo.isConnected()) cozmo.enableStopOnCliff(cliffSafetyOn);
        Serial.printf("[Cliff] Auto-stop on cliff: %s\n", cliffSafetyOn ? "ON" : "OFF");
        return;
    }
    if (upper == "CALIB") {
        if (cozmo.isConnected()) cozmo.requestCameraCalibration();
        Serial.printf("[Calib] hasCalib=%d fx=%.1f fy=%.1f cx=%.1f cy=%.1f\n",
                      cozmo.hasCameraCalib() ? 1 : 0, cozmo.camFocalX(), cozmo.camFocalY(),
                      cozmo.camCenterX(), cozmo.camCenterY());
        return;
    }
    if (upper.startsWith("MOVE ")) {
        float mm = line.substring(5).toFloat();
        bool ok = cozmo.driveDistanceMm(mm, 95.0f);
        Serial.printf("[Path] Drive %.1fmm -> %s\n", mm, ok ? "STARTED" : "ERR");
        return;
    }
    if (upper.startsWith("TURN ")) {
        float deg = line.substring(5).toFloat();
        bool ok = cozmo.turnAngleDeg(deg, 2.0f);
        Serial.printf("[Path] Turn %.1fdeg -> %s\n", deg, ok ? "STARTED" : "ERR");
        return;
    }
    if (upper.startsWith("MOOD ")) {
        if (cozmo.isConnected()) applyMoodByName(line.substring(5));
        return;
    }
    if (upper == "REACT ON" || upper == "REACT OFF") {
        reactionsEnabled = (upper == "REACT ON");
        Serial.printf("[React] Autonomous reactions: %s\n", reactionsEnabled ? "ON" : "OFF");
        return;
    }
    if (upper == "EYES ON" || upper == "EYES OFF") {
        livingEyesEnabled = (upper == "EYES ON");
        Serial.printf("[Eyes] Living auto-blink eyes: %s\n", livingEyesEnabled ? "ON" : "OFF");
        return;
    }
    if (upper.startsWith("LLM ")) {
        int n = enqueueLlmTags(line.substring(4));
        Serial.printf("[LLM] Enqueued %d action tags\n", n);
        return;
    }
    if (upper.startsWith("SONG ")) {
        pendingSound = line.substring(5);
        return;
    }
    if (upper == "HELP" || line == "?") {
        printHelpMenu();
        return;
    }
    if (upper == "CONNECT") {
        cozmo.disconnect();
        wasConnected = false;
        linkState = LINK_SCAN_NEEDED;
        return;
    }
    if (upper == "RESETCFG") {
        resetPreferences();
        Serial.printf("[Config] Reset to defaults (%s). Reconnecting...\n", cfgSsid);
        cozmo.disconnect();
        wasConnected = false;
        linkState = LINK_SCAN_NEEDED;
        return;
    }
    if (upper.startsWith("SSID ")) {
        String s = line.substring(5);
        s.trim();
        strncpy(cfgSsid, s.c_str(), sizeof(cfgSsid) - 1);
        cfgSsid[sizeof(cfgSsid) - 1] = '\0';
        savePreferences();
        cozmo.disconnect();
        wasConnected = false;
        activeTargetSsid = s;
        activeTargetPass = String(cfgPass);
        triedAltPass = false;
        startWiFiAttempt();
        return;
    }
    if (upper.startsWith("PASS ")) {
        String p = line.substring(5);
        p.trim();
        strncpy(cfgPass, p.c_str(), sizeof(cfgPass) - 1);
        cfgPass[sizeof(cfgPass) - 1] = '\0';
        savePreferences();
        cozmo.disconnect();
        wasConnected = false;
        activeTargetPass = p;
        triedAltPass = true;
        startWiFiAttempt();
        return;
    }
    if (upper.startsWith("FACE ")) {
        if (cozmo.isConnected()) applyFaceByName(line.substring(5));
        return;
    }
    if (upper.startsWith("TEXT ")) {
        String msg = line.substring(5);
        msg.replace("|", "\n");
        if (cozmo.isConnected()) cozmo.showText(msg.c_str(), -1, -1, 2);
        return;
    }
    if (upper.startsWith("SOUND ")) {
        pendingSound = line.substring(6);
        return;
    }
    if (upper.startsWith("VOL ")) {
        String arg = upper.substring(4);
        arg.trim();
        if (arg == "MAX") soundVolumePct = 100;
        else if (arg == "MUTE" || arg == "OFF") soundVolumePct = 0;
        else soundVolumePct = constrain(arg.toInt(), 0, 100);
        cozmo.setVolume(volumePctToU16(soundVolumePct));
        Serial.printf("[Audio] Volume set to %d%% (%u)\n", soundVolumePct, (unsigned)volumePctToU16(soundVolumePct));
        return;
    }
    if (upper == "HELLO") {
        pendingSound = "HELLO";
        return;
    }
    if (upper == "LIGHT ON" || upper == "LIGHT OFF") {
        headlightOn = (upper == "LIGHT ON");
        if (cozmo.isConnected()) cozmo.setHeadLight(headlightOn);
        return;
    }
    if (upper.startsWith("LED ")) {
        String arg = line.substring(4);
        arg.trim();
        String aUp = arg;
        aUp.toUpperCase();
        if (aUp.startsWith("MODE ")) {
            ledMode = parseLedMode(arg.substring(5), ledMode);
        } else if (aUp == "SIDES ON" || aUp == "SIDES OFF") {
            ledIncludeSides = (aUp == "SIDES ON");
        } else if (aUp == "POLICE" || aUp == "RAINBOW" || aUp == "BREATHE" ||
                   aUp == "BLINK" || aUp == "WAVE" || aUp == "SOLID" || aUp == "OFF") {
            ledMode = parseLedMode(aUp, LED_SOLID);
        } else if (aUp.startsWith("ZONE ")) {
            String z = arg.substring(5);
            z.trim();
            int sp1 = z.indexOf(' ');
            int sp2 = (sp1 > 0) ? z.indexOf(' ', sp1 + 1) : -1;
            if (sp1 > 0 && sp2 > sp1) {
                parseColorString(z.substring(0, sp1), zoneF[0], zoneF[1], zoneF[2]);
                parseColorString(z.substring(sp1 + 1, sp2), zoneM[0], zoneM[1], zoneM[2]);
                parseColorString(z.substring(sp2 + 1), zoneR[0], zoneR[1], zoneR[2]);
                ledMode = LED_CUSTOM;
            }
        } else {
            if (parseColorString(arg, ledR, ledG, ledB)) {
                if (ledMode == LED_OFF || ledMode == LED_POLICE || ledMode == LED_RAINBOW || ledMode == LED_CUSTOM) {
                    ledMode = LED_SOLID;
                }
            }
        }
        if (cozmo.isConnected()) applyBackpackLedState();
        Serial.printf("[LED] Backpack mode=%s rgb=(%u,%u,%u) sides=%d\n",
                      ledModeName(ledMode), ledR, ledG, ledB, ledIncludeSides ? 1 : 0);
        return;
    }
    if (upper == "CUBES") {
        for (int i = 1; i <= CozmoClient::MAX_CUBES; i++) {
            const CozmoClient::CubeInfo& ci = cozmo.cubeInfo(i);
            Serial.printf("  Slot #%d: type=%s avail=%d conn=%d factory=0x%08X objId=%u rssi=%d\n",
                          i, cubeTypeName(ci.objectType), ci.available ? 1 : 0, ci.connected ? 1 : 0,
                          (unsigned)ci.factoryId, (unsigned)ci.objectId, ci.rssi);
        }
        return;
    }
    if (upper.startsWith("CUBE CONNECT ")) {
        String arg = line.substring(13);
        arg.trim();
        if (arg.equalsIgnoreCase("ALL")) {
            int sent = cozmo.connectAllCubes();
            Serial.printf("[Cube] Connect ALL -> SENT %d\n", sent);
        } else {
            int id = arg.toInt();
            bool ok = cozmo.connectCube(id);
            Serial.printf("[Cube] Connect Slot #%d -> %s\n", id, ok ? "SENT" : "NOT_FOUND");
        }
        return;
    }
    if (upper.startsWith("CUBE DISCONNECT ")) {
        String arg = line.substring(16);
        arg.trim();
        if (arg.equalsIgnoreCase("ALL")) {
            cozmo.disconnectAllCubes();
            Serial.println("[Cube] Disconnect ALL -> SENT");
        } else {
            int id = arg.toInt();
            bool ok = cozmo.disconnectCube(id);
            Serial.printf("[Cube] Disconnect Slot #%d -> %s\n", id, ok ? "SENT" : "ERR");
        }
        return;
    }
    if (upper == "CUBE DEMO") {
        static const uint8_t DEMO_RGB[4][3] = {
            { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 0 }
        };
        int n = 0;
        for (int c = 1; c <= CozmoClient::MAX_CUBES; c++) {
            if (!cozmo.cubeInfo(c).connected) continue;
            const uint8_t* rgb = DEMO_RGB[(c - 1) % 4];
            if (cozmo.setCubeColor(c, rgb[0], rgb[1], rgb[2])) n++;
        }
        Serial.printf("[Cube] RGB Demo applied to %d cubes\n", n);
        return;
    }
    if (upper.startsWith("CUBE LED ")) {
        String rest = line.substring(9);
        rest.trim();
        int sp1 = rest.indexOf(' ');
        if (sp1 > 0) {
            String targetStr = rest.substring(0, sp1);
            targetStr.toUpperCase();
            int id = (targetStr == "ALL") ? 0 : targetStr.toInt();
            String tail = rest.substring(sp1 + 1);
            tail.trim();
            int sp2 = tail.indexOf(' ');
            String colorStr = (sp2 > 0) ? tail.substring(0, sp2) : tail;
            String modeStr  = (sp2 > 0) ? tail.substring(sp2 + 1) : "SOLID";
            modeStr.trim();
            modeStr.toUpperCase();

            uint8_t r = 0, g = 255, b = 255;
            parseColorString(colorStr, r, g, b);
            int first = (id >= 1 && id <= CozmoClient::MAX_CUBES) ? id : 1;
            int last  = (id >= 1 && id <= CozmoClient::MAX_CUBES) ? id : CozmoClient::MAX_CUBES;
            for (int c = first; c <= last; c++) {
                if (!cozmo.cubeInfo(c).connected) continue;
                if (colorStr.equalsIgnoreCase("OFF") || modeStr == "OFF") cozmo.setCubeLightsOff(c);
                else if (modeStr == "PULSE") cozmo.setCubePulse(c, r, g, b);
                else if (modeStr == "BLINK") cozmo.setCubeBlink(c, r, g, b);
                else if (modeStr == "SPIN")  cozmo.setCubeSpin(c, r, g, b, 32);
                else                         cozmo.setCubeColor(c, r, g, b);
            }
            Serial.printf("[Cube] LED target=%s color=(%u,%u,%u) mode=%s\n",
                          targetStr.c_str(), r, g, b, modeStr.c_str());
        }
        return;
    }
    if (upper == "DEMO ON" || upper == "DEMO OFF") {
        demoActive = (upper == "DEMO ON");
        testMoveActive = false;
        cancelCubeMission();
        if (demoActive) {
            seqStepIdx = 0;
            seqStepMs = millis();
        } else if (cozmo.isConnected()) {
            cozmo.stopAll();
        }
        return;
    }
    if (upper == "JOY ON" || upper == "JOY OFF") {
        joystickEnabled = (upper == "JOY ON");
        if (joystickEnabled) {
            centreX = calibrateAnalogPin(PIN_JOY_X);
            centreY = calibrateAnalogPin(PIN_JOY_Y);
        }
        return;
    }

    for (size_t i = 0; i < line.length(); i++) {
        char c = tolower(line[i]);
        switch (c) {
            case 'w':
                demoActive = testMoveActive = false;
                if (cubeState != CM_HOLDING) cancelCubeMission();
                cmdThrottle = speedScale;
                cmdSteering = 0.0f;
                driveExpireMs = millis() + DRIVE_TAP_STEP_MS;
                break;
            case 's':
                demoActive = testMoveActive = false;
                if (cubeState != CM_HOLDING) cancelCubeMission();
                cmdThrottle = -speedScale;
                cmdSteering = 0.0f;
                driveExpireMs = millis() + DRIVE_TAP_STEP_MS;
                break;
            case 'a':
                demoActive = testMoveActive = false;
                if (cubeState != CM_HOLDING) cancelCubeMission();
                cmdThrottle = 0.0f;
                cmdSteering = speedScale;
                driveExpireMs = millis() + DRIVE_TAP_STEP_MS;
                break;
            case 'd':
                demoActive = testMoveActive = false;
                if (cubeState != CM_HOLDING) cancelCubeMission();
                cmdThrottle = 0.0f;
                cmdSteering = -speedScale;
                driveExpireMs = millis() + DRIVE_TAP_STEP_MS;
                break;
            case 'x':
            case ' ':
                demoActive = testMoveActive = false;
                cancelCubeMission();
                cmdThrottle = cmdSteering = cmdLift = cmdHead = 0.0f;
                if (cozmo.isConnected()) cozmo.stopAll();
                break;
            case 'u':
                demoActive = testMoveActive = false;
                cancelCubeMission();
                cmdLift = DEFAULT_LIFT_SPEED;
                liftExpireMs = millis() + MOTOR_MAX_RUN_MS;
                break;
            case 'j':
                demoActive = testMoveActive = false;
                cancelCubeMission();
                cmdLift = -DEFAULT_LIFT_SPEED;
                liftExpireMs = millis() + MOTOR_MAX_RUN_MS;
                break;
            case 'k':
                cmdLift = 0.0f;
                if (cozmo.isConnected()) cozmo.moveLift(0.0f);
                break;
            case 'i':
                demoActive = testMoveActive = false;
                cmdHead = DEFAULT_HEAD_SPEED;
                headExpireMs = millis() + MOTOR_MAX_RUN_MS;
                break;
            case 'm':
                demoActive = testMoveActive = false;
                cmdHead = -DEFAULT_HEAD_SPEED;
                headExpireMs = millis() + MOTOR_MAX_RUN_MS;
                break;
            case ',':
                cmdHead = 0.0f;
                if (cozmo.isConnected()) cozmo.moveHead(0.0f);
                break;
            case '1': speedScale = 0.2f; break;
            case '2': speedScale = 0.4f; break;
            case '3': speedScale = 0.6f; break;
            case '4': speedScale = 0.8f; break;
            case '5': speedScale = 1.0f; break;
            case 'h': printHelpMenu(); break;
        }
    }
}

// ============================================================================
// Utilities & Diagnostics
// ============================================================================
int calibrateAnalogPin(int pin) {
    long sum = 0;
    for (int i = 0; i < 32; i++) {
        sum += analogRead(pin);
        delay(2);
    }
    return static_cast<int>(sum / 32);
}

float normalizeAxis(int raw, int centre) {
    float val;
    if (raw >= centre) {
        val = (4095 == centre) ? 0.0f : static_cast<float>(raw - centre) / static_cast<float>(4095 - centre);
    } else {
        val = (0 == centre) ? 0.0f : static_cast<float>(raw - centre) / static_cast<float>(centre);
    }
    if (val > 1.0f)  val = 1.0f;
    if (val < -1.0f) val = -1.0f;
    return (fabsf(val) < JOY_DEADZONE) ? 0.0f : val;
}

const char* linkStateName(LinkState s) {
    switch (s) {
        case LINK_SCAN_NEEDED:     return "SCANNING";
        case LINK_WIFI_CONNECTING: return "JOINING_WIFI";
        case LINK_COZMO_HANDSHAKE: return "HANDSHAKING";
        case LINK_CONNECTED:       return "CONNECTED";
        case LINK_RETRY_WAIT:      return "WAITING_RETRY";
    }
    return "UNKNOWN";
}

const char* cubeStateName(CubeMissionState s) {
    switch (s) {
        case CM_IDLE:            return "IDLE";
        case CM_PREP:            return "PREPARING";
        case CM_SEARCH_WAIT:     return "SEARCHING";
        case CM_SEARCH_TURN:     return "TURNING";
        case CM_APPROACH:        return "APPROACHING";
        case CM_FINAL_DOCK:      return "DOCKING";
        case CM_LIFT_CREEP:      return "LIFTING";
        case CM_LIFT_SETTLE:     return "LIFTING";
        case CM_HOLDING:         return "HOLDING_CUBE";
        case CM_PUTDOWN_LOWER:   return "PUTTING_DOWN";
        case CM_PUTDOWN_BACKOFF: return "BACKING_OFF";
    }
    return "IDLE";
}

const char* cubeTypeName(uint8_t t) {
    switch (t) {
        case 1: return "Paperclip";
        case 2: return "Lamp";
        case 3: return "Deli Slicer";
        case 13: return "Charger Pad";
        default: return "Cube";
    }
}

const char* upAxisName(uint8_t a) {
    switch (a) {
        case 0: return "-X";
        case 1: return "+X";
        case 2: return "-Y";
        case 3: return "+Y";
        case 4: return "-Z";
        case 5: return "+Z";
        default: return "?";
    }
}

void stopAllAutonomous() {
    demoActive = false;
    testMoveActive = false;
    labRunning = false;
    speechAnimActive = false;
    faceTrackEnabled = false;
    cancelCubeMission();
}

void applyMoodByName(const String& mood) {
    String m = mood;
    m.trim();
    m.toUpperCase();
    if (m == "HAPPY" || m == "EXCITED") {
        cozmo.showFace(FACE_HAPPY);
        ledR = 0; ledG = 255; ledB = 120; ledMode = LED_BREATHE;
        applyBackpackLedState();
        startSpeechAnim(m == "EXCITED" ? 8 : 5, 1600);
        pendingSound = "HAPPY";
    } else if (m == "ANGRY") {
        cozmo.showFace(FACE_ANGRY);
        ledR = 255; ledG = 0; ledB = 0; ledMode = LED_BLINK;
        applyBackpackLedState();
        startSpeechAnim(9, 1800);
        pendingSound = "SIREN";
    } else if (m == "SAD") {
        cozmo.showFace(FACE_SAD);
        ledR = 0; ledG = 60; ledB = 255; ledMode = LED_BREATHE;
        applyBackpackLedState();
        cozmo.setHeadAngle(-0.35f, 3.0f, 8.0f, 0.4f);
        cozmo.setLiftHeight(LIFT_MIN_MM, 2.0f, 10.0f, 0.4f);
    } else if (m == "SLEEP" || m == "SLEEPY" || m == "YAWN") {
        cozmo.showFace(FACE_SLEEP);
        ledR = 40; ledG = 0; ledB = 140; ledMode = LED_BREATHE;
        applyBackpackLedState();
        cozmo.setHeadAngle(-0.25f, 2.0f, 6.0f, 0.5f);
    } else if (m == "SURPRISED") {
        cozmo.showFace(FACE_SURPRISED);
        ledR = 255; ledG = 220; ledB = 0; ledMode = LED_SOLID;
        applyBackpackLedState();
        cozmo.setHeadAngle(0.45f, 10.0f, 15.0f, 0.25f);
        pendingSound = "BEEP";
    } else {
        cozmo.showFace(FACE_NEUTRAL);
        ledR = 0; ledG = 210; ledB = 255; ledMode = LED_BREATHE;
        applyBackpackLedState();
    }
}

void startSpeechAnim(int tension, uint32_t durationMs) {
    speechAnimTension = constrain(tension, 1, 10);
    speechAnimActive  = true;
    speechAnimPhase   = 0;
    speechAnimEndMs   = millis() + constrain(durationMs, 300u, 15000u);
    speechAnimNextMs  = millis();
}

void updateSpeechAnim() {
    uint32_t now = millis();
    if (now >= speechAnimEndMs) {
        speechAnimActive = false;
        cozmo.moveHead(0.0f);
        cozmo.moveLift(0.0f);
        cozmo.driveWheels(0.0f, 0.0f);
        return;
    }
    if (now < speechAnimNextMs) return;

    float t = speechAnimTension / 10.0f;
    uint32_t twitchMs = static_cast<uint32_t>((0.30f - t * 0.18f) * 1000.0f) + random(0, 120);

    if (speechAnimPhase == 0) {
        // Outward expressive gesture
        float hBase = 0.08f + t * t * 1.4f;
        float aBase = 0.12f + t * t * 1.8f;
        speechAnimHeadSpd  = (random(0, 2) ? 1.0f : -1.0f) * (hBase + (random(0, 100) / 100.0f) * t * 1.4f);
        speechAnimLiftSpd  = (random(0, 2) ? 1.0f : -1.0f) * (aBase + (random(0, 100) / 100.0f) * t * 1.8f);
        speechAnimWheelSpd = (speechAnimTension >= 4 && random(0, 10) > 4)
            ? ((random(0, 2) ? 1.0f : -1.0f) * (12.0f + speechAnimTension * 3.5f))
            : 0.0f;
        cozmo.moveHead(speechAnimHeadSpd);
        cozmo.moveLift(speechAnimLiftSpd);
        if (speechAnimWheelSpd != 0.0f) cozmo.driveWheels(speechAnimWheelSpd, speechAnimWheelSpd);
        speechAnimPhase = 1;
        speechAnimNextMs = now + twitchMs;
    } else if (speechAnimPhase == 1) {
        // Return inward
        cozmo.moveHead(-speechAnimHeadSpd * 0.8f);
        cozmo.moveLift(-speechAnimLiftSpd * 0.8f);
        if (speechAnimWheelSpd != 0.0f) cozmo.driveWheels(-speechAnimWheelSpd * 0.8f, -speechAnimWheelSpd * 0.8f);
        speechAnimPhase = 2;
        speechAnimNextMs = now + twitchMs;
    } else {
        // Brief pause before next gesture
        cozmo.moveHead(0.0f);
        cozmo.moveLift(0.0f);
        if (speechAnimWheelSpd != 0.0f) cozmo.driveWheels(0.0f, 0.0f);
        speechAnimPhase = 0;
        uint32_t pauseMs = static_cast<uint32_t>((1.1f - t * 0.85f) * 1000.0f) + random(50, 250);
        speechAnimNextMs = now + pauseMs;
    }
}

void updateFaceTrack() {
    uint32_t now = millis();
    if (!faceTrackVisible || (now - faceTrackSeenMs > 900)) {
        cozmo.driveWheels(0.0f, 0.0f);
        cozmo.moveHead(0.0f);
        return;
    }
    // Proportional horizontal wheel tracking + vertical head tracking (deadzone 0.12)
    if (fabsf(faceTrackCx) > 0.12f) {
        float turn = constrain(faceTrackCx * 95.0f, -80.0f, 80.0f);
        cozmo.driveWheels(turn, -turn);
    } else {
        cozmo.driveWheels(0.0f, 0.0f);
    }
    if (fabsf(faceTrackCy) > 0.12f) {
        float hSpd = constrain(-faceTrackCy * 1.6f, -1.2f, 1.2f);
        cozmo.moveHead(hSpd);
    } else {
        cozmo.moveHead(0.0f);
    }
}

void updateReactionsAndEyes() {
    uint32_t now = millis();
    bool busy = (cubeState != CM_IDLE && cubeState != CM_HOLDING) || testMoveActive || demoActive || labRunning || speechAnimActive;

    // Auto-blinking Living Eyes while idle
    if (livingEyesEnabled && !busy) {
        if (!blinkClosed && now - lastBlinkMs > 3200) {
            cozmo.showFace(FACE_BLINK);
            blinkClosed = true;
            lastBlinkMs = now;
        } else if (blinkClosed && now - lastBlinkMs > 180) {
            cozmo.showFace(FACE_NEUTRAL);
            blinkClosed = false;
            lastBlinkMs = now;
        }
    }

    if (!reactionsEnabled || busy || (now - lastReactionMs < 2200)) {
        prevPickedUp = cozmo.isPickedUp();
        prevBtnCount = cozmo.backpackButtonPressCount();
        for (int i = 0; i < CozmoClient::MAX_CUBES; i++) prevCubeTaps[i] = cozmo.cubeInfo(i + 1).tapCount;
        return;
    }

    // 1. Picked up reaction
    bool picked = cozmo.isPickedUp();
    if (picked && !prevPickedUp) {
        lastReactionMs = now;
        cozmo.showFace(FACE_SURPRISED);
        cozmo.setBackpackBlink(255, 160, 0, 5, 5, true);
        pendingSound = "BEEP";
        lastAction = "React: Picked up!";
    }
    prevPickedUp = picked;

    // 2. Backpack button pressed reaction
    uint32_t btnCnt = cozmo.backpackButtonPressCount();
    if (btnCnt > prevBtnCount) {
        prevBtnCount = btnCnt;
        lastReactionMs = now;
        applyMoodByName("HAPPY");
        lastAction = "React: Backpack button!";
        return;
    }

    // 3. Cube tapped reaction
    for (int i = 0; i < CozmoClient::MAX_CUBES; i++) {
        uint32_t tc = cozmo.cubeInfo(i + 1).tapCount;
        if (tc > prevCubeTaps[i]) {
            prevCubeTaps[i] = tc;
            lastReactionMs = now;
            cozmo.showFace(FACE_HEARTS);
            cozmo.setCubeSpin(i + 1, 0, 255, 255, 28);
            pendingSound = "HAPPY";
            lastAction = "React: Cube #" + String(i + 1) + " tapped!";
            return;
        }
    }

    // 4. Camera motion reaction (when camera is active and robot is stationary)
    if (cozmo.cameraEnabled() && lastMotion.detected && !cozmo.isMoving()) {
        lastReactionMs = now;
        cozmo.showFace(FACE_SURPRISED);
        if (fabsf(lastMotion.cx) > 0.25f) {
            cozmo.turnAngleDeg(-lastMotion.cx * 25.0f, 2.0f);
        }
        lastAction = "React: Motion detected!";
    }
}

void updateLabRunner() {
    uint32_t now = millis();
    if (labIdx >= labProgram.size()) {
        if (labLoop && !labProgram.empty()) {
            labIdx = 0;
            labStepStarted = false;
        } else {
            labRunning = false;
            cozmo.stopAll();
            lastAction = "Lab Program Complete";
            return;
        }
    }
    const LabStep& s = labProgram[labIdx];
    if (!labStepStarted) {
        labStepStarted = true;
        labStepMs = now;
        lastAction = "Lab [" + String(labIdx + 1) + "/" + String(labProgram.size()) + "]: " + s.cmd + " " + s.arg1;
        if (s.cmd == "move") {
            cozmo.driveDistanceMm(s.arg1.toFloat(), 95.0f);
        } else if (s.cmd == "turn") {
            cozmo.turnAngleDeg(s.arg1.toFloat(), 2.0f);
        } else if (s.cmd == "arm") {
            float lvl = constrain(s.arg1.toFloat(), 0.0f, 10.0f);
            cozmo.setLiftHeight(LIFT_MIN_MM + (lvl / 10.0f) * (LIFT_CARRY_MM - LIFT_MIN_MM), 3.0f, 20.0f, 0.5f);
        } else if (s.cmd == "head") {
            float lvl = constrain(s.arg1.toFloat(), 0.0f, 10.0f);
            cozmo.setHeadAngle(-0.43f + (lvl / 10.0f) * 1.20f, 8.0f, 12.0f, 0.4f);
        } else if (s.cmd == "led") {
            if (parseColorString(s.arg1, ledR, ledG, ledB)) {
                ledMode = s.arg2.length() ? parseLedMode(s.arg2, LED_SOLID) : LED_SOLID;
            } else {
                ledMode = parseLedMode(s.arg1, LED_SOLID);
            }
            applyBackpackLedState();
        } else if (s.cmd == "cubeled") {
            int cid = s.arg1.equalsIgnoreCase("ALL") ? 0 : s.arg1.toInt();
            uint8_t r = 0, g = 255, b = 255;
            parseColorString(s.arg2, r, g, b);
            int f = (cid >= 1 && cid <= CozmoClient::MAX_CUBES) ? cid : 1;
            int l = (cid >= 1 && cid <= CozmoClient::MAX_CUBES) ? cid : CozmoClient::MAX_CUBES;
            for (int c = f; c <= l; c++) {
                if (cozmo.cubeInfo(c).connected) cozmo.setCubeColor(c, r, g, b);
            }
        } else if (s.cmd == "mood") {
            applyMoodByName(s.arg1);
        } else if (s.cmd == "face") {
            applyFaceByName(s.arg1);
        } else if (s.cmd == "text") {
            String msg = s.arg1;
            msg.replace("|", "\n");
            cozmo.showText(msg.c_str(), -1, -1, 2);
        } else if (s.cmd == "sound") {
            pendingSound = s.arg1;
        } else if (s.cmd == "speech") {
            int t = constrain(s.arg1.toInt() > 0 ? s.arg1.toInt() : 5, 1, 10);
            if (s.arg2.length() > 0) cozmo.showText(s.arg2.c_str(), -1, -1, 2);
            startSpeechAnim(t, s.durMs);
            pendingSound = "HAPPY";
        }
    }
    if (now - labStepMs >= s.durMs) {
        labIdx++;
        labStepStarted = false;
    }
}

int enqueueLlmTags(const String& text) {
    // Parses cozmo-direct-control tags: [mood:X] [led:X] [action:move:N] [action:turn_left:N]
    // [action:turn_right:N] [action:arm:N] [action:head:N] [speechX:text] [face_tracking:true/false]
    stopAllAutonomous();
    labProgram.clear();
    int pos = 0;
    while (pos < (int)text.length() && labProgram.size() < 24) {
        int ob = text.indexOf('[', pos);
        if (ob < 0) break;
        int cb = text.indexOf(']', ob + 1);
        if (cb < 0) break;
        String tag = text.substring(ob + 1, cb);
        tag.trim();
        pos = cb + 1;

        int c1 = tag.indexOf(':');
        if (c1 < 0) continue;
        String k = tag.substring(0, c1);
        String v = tag.substring(c1 + 1);
        k.toLowerCase();
        v.trim();

        LabStep st;
        if (k == "mood") {
            st.cmd = "mood"; st.arg1 = v; st.durMs = 1000;
            labProgram.push_back(st);
        } else if (k == "led") {
            st.cmd = "led"; st.arg1 = v; st.durMs = 300;
            labProgram.push_back(st);
        } else if (k == "cube_led") {
            int c2 = v.indexOf(':');
            st.cmd = "cubeled";
            st.arg1 = (c2 >= 0) ? v.substring(0, c2) : "ALL";
            st.arg2 = (c2 >= 0) ? v.substring(c2 + 1) : v;
            st.durMs = 350;
            labProgram.push_back(st);
        } else if (k == "face_tracking") {
            faceTrackEnabled = v.equalsIgnoreCase("true") || v == "1";
        } else if (k.startsWith("speech")) {
            int tension = 5;
            if (k.length() > 6) tension = constrain(k.substring(6).toInt(), 1, 10);
            st.cmd = "speech";
            st.arg1 = String(tension);
            st.arg2 = v.substring(0, 16);
            st.durMs = static_cast<uint32_t>(constrain((int)v.length() * 85 + 900, 1200, 5000));
            labProgram.push_back(st);
        } else if (k == "action") {
            int c2 = v.indexOf(':');
            if (c2 < 0) continue;
            String ak = v.substring(0, c2);
            float val = v.substring(c2 + 1).toFloat();
            ak.toLowerCase();
            if (ak == "move") {
                st.cmd = "move"; st.arg1 = String(val, 0);
                st.durMs = static_cast<uint32_t>(constrain((int)(fabsf(val) * 14.0f) + 600, 700, 6000));
                labProgram.push_back(st);
            } else if (ak == "turn_left" || ak == "turn_right") {
                float deg = (ak == "turn_left") ? fabsf(val) : -fabsf(val);
                st.cmd = "turn"; st.arg1 = String(deg, 0);
                st.durMs = static_cast<uint32_t>(constrain((int)(fabsf(deg) * 12.0f) + 600, 700, 5000));
                labProgram.push_back(st);
            } else if (ak == "arm") {
                st.cmd = "arm"; st.arg1 = String(val, 1); st.durMs = 700;
                labProgram.push_back(st);
            } else if (ak == "head") {
                st.cmd = "head"; st.arg1 = String(val, 1); st.durMs = 600;
                labProgram.push_back(st);
            }
        }
    }
    if (!labProgram.empty()) {
        labLoop = false;
        labIdx = 0;
        labStepStarted = false;
        labRunning = true;
    }
    return static_cast<int>(labProgram.size());
}

void printSensors() {
    Serial.println("\n--- Cozmo Live Sensors ---");
    Serial.printf("  Pose       : X=%.1fmm Y=%.1fmm Heading=%.1fdeg Pitch=%.1fdeg\n",
                  cozmo.poseX(), cozmo.poseY(), cozmo.poseAngleRad() * 57.2958f, cozmo.posePitchRad() * 57.2958f);
    Serial.printf("  Cliff Raw  : [%u, %u, %u, %u] | CliffDet=%d | SafeStop=%d\n",
                  cozmo.cliffRaw(0), cozmo.cliffRaw(1), cozmo.cliffRaw(2), cozmo.cliffRaw(3),
                  cozmo.isCliffDetected() ? 1 : 0, cliffSafetyOn ? 1 : 0);
    Serial.printf("  Accel/Gyro : Acc=(%.0f,%.0f,%.0f) | Gyro=(%.2f,%.2f,%.2f)\n",
                  cozmo.accelX(), cozmo.accelY(), cozmo.accelZ(),
                  cozmo.gyroX(), cozmo.gyroY(), cozmo.gyroZ());
    Serial.printf("  Flags/Btn  : Batt=%.2fV OnChg=%d Chg=%d Picked=%d Moving=%d Btn=%d(x%u)\n",
                  cozmo.batteryVoltage(), cozmo.isOnCharger() ? 1 : 0, cozmo.isCharging() ? 1 : 0,
                  cozmo.isPickedUp() ? 1 : 0, cozmo.isMoving() ? 1 : 0,
                  cozmo.backpackButtonPressed() ? 1 : 0, (unsigned)cozmo.backpackButtonPressCount());
    Serial.printf("  Cam Calib  : Ready=%d fx=%.1f fy=%.1f cx=%.1f cy=%.1f | Motion=%d(%.1f%%)\n",
                  cozmo.hasCameraCalib() ? 1 : 0, cozmo.camFocalX(), cozmo.camFocalY(),
                  cozmo.camCenterX(), cozmo.camCenterY(), lastMotion.detected ? 1 : 0, lastMotion.ratio * 100.0f);
    for (int i = 1; i <= CozmoClient::MAX_CUBES; i++) {
        const CozmoClient::CubeInfo& ci = cozmo.cubeInfo(i);
        if (!ci.available && !ci.connected) continue;
        Serial.printf("  Slot #%d %-11s: conn=%d batt=%u axis=%s mov=%d taps=%u acc=(%.1f,%.1f,%.1f)\n",
                      i, cubeTypeName(ci.objectType), ci.connected ? 1 : 0, ci.batteryLevel,
                      upAxisName(ci.upAxis), ci.moving ? 1 : 0, (unsigned)ci.tapCount,
                      ci.accelX, ci.accelY, ci.accelZ);
    }
    Serial.println("--------------------------\n");
}

const char* ledModeName(LedMode m) {
    switch (m) {
        case LED_OFF:     return "OFF";
        case LED_SOLID:   return "SOLID";
        case LED_BREATHE: return "BREATHE";
        case LED_BLINK:   return "BLINK";
        case LED_WAVE:    return "WAVE";
        case LED_POLICE:  return "POLICE";
        case LED_RAINBOW: return "RAINBOW";
        case LED_CUSTOM:  return "CUSTOM";
    }
    return "OFF";
}

LedMode parseLedMode(const String& raw, LedMode fallback) {
    String m = raw;
    m.trim();
    m.toUpperCase();
    if (m == "OFF")     return LED_OFF;
    if (m == "SOLID")   return LED_SOLID;
    if (m == "BREATHE" || m == "PULSE") return LED_BREATHE;
    if (m == "BLINK")   return LED_BLINK;
    if (m == "WAVE")    return LED_WAVE;
    if (m == "POLICE")  return LED_POLICE;
    if (m == "RAINBOW") return LED_RAINBOW;
    if (m == "CUSTOM")  return LED_CUSTOM;
    return fallback;
}

bool parseColorString(const String& raw, uint8_t& r, uint8_t& g, uint8_t& b) {
    String s = raw;
    s.trim();
    if (s.startsWith("#")) s = s.substring(1);
    String up = s;
    up.toUpperCase();

    if (up == "RED")     { r = 255; g = 0;   b = 0;   return true; }
    if (up == "GREEN")   { r = 0;   g = 255; b = 0;   return true; }
    if (up == "BLUE")    { r = 0;   g = 0;   b = 255; return true; }
    if (up == "CYAN")    { r = 0;   g = 255; b = 255; return true; }
    if (up == "MAGENTA" || up == "PURPLE") { r = 200; g = 0; b = 255; return true; }
    if (up == "YELLOW")  { r = 255; g = 255; b = 0;   return true; }
    if (up == "ORANGE")  { r = 255; g = 100; b = 0;   return true; }
    if (up == "PINK")    { r = 255; g = 40;  b = 140; return true; }
    if (up == "WHITE")   { r = 255; g = 255; b = 255; return true; }
    if (up == "OFF" || up == "BLACK") { r = 0; g = 0; b = 0; return true; }

    if (up.length() == 6) {
        char* endPtr = nullptr;
        unsigned long val = strtoul(up.c_str(), &endPtr, 16);
        if (endPtr && *endPtr == '\0') {
            r = static_cast<uint8_t>((val >> 16) & 0xFF);
            g = static_cast<uint8_t>((val >> 8) & 0xFF);
            b = static_cast<uint8_t>(val & 0xFF);
            return true;
        }
    }
    return false;
}

void hsvToRgb(float hDeg, uint8_t& r, uint8_t& g, uint8_t& b) {
    while (hDeg < 0.0f) hDeg += 360.0f;
    while (hDeg >= 360.0f) hDeg -= 360.0f;
    float c = 1.0f;
    float x = c * (1.0f - fabsf(fmodf(hDeg / 60.0f, 2.0f) - 1.0f));
    float rf = 0, gf = 0, bf = 0;
    if (hDeg < 60.0f)       { rf = c; gf = x; }
    else if (hDeg < 120.0f) { rf = x; gf = c; }
    else if (hDeg < 180.0f) { gf = c; bf = x; }
    else if (hDeg < 240.0f) { gf = x; bf = c; }
    else if (hDeg < 300.0f) { rf = x; bf = c; }
    else                    { rf = c; bf = x; }
    r = static_cast<uint8_t>(rf * 255.0f);
    g = static_cast<uint8_t>(gf * 255.0f);
    b = static_cast<uint8_t>(bf * 255.0f);
}

void applyBackpackLedState() {
    if (!cozmo.isConnected()) return;
    switch (ledMode) {
        case LED_OFF:
            cozmo.setBackpackLightsOff();
            break;
        case LED_SOLID:
            cozmo.setBackpackColor(ledR, ledG, ledB, ledIncludeSides);
            break;
        case LED_BREATHE:
            cozmo.setBackpackPulse(ledR, ledG, ledB, 6, 6, 18, 18, ledIncludeSides);
            break;
        case LED_BLINK:
            cozmo.setBackpackBlink(ledR, ledG, ledB, 8, 8, ledIncludeSides);
            break;
        case LED_WAVE:
            cozmo.setBackpackWave(ledR, ledG, ledB);
            break;
        case LED_POLICE:
            cozmo.setBackpackPolice();
            break;
        case LED_CUSTOM: {
            cozmoproto::LightState side = ledIncludeSides
                ? cozmoproto::makeSolidLight(255, 0, 0)
                : cozmoproto::LightState{};
            cozmo.setBackpackLights(
                side,
                cozmoproto::makeSolidLight(zoneF[0], zoneF[1], zoneF[2]),
                cozmoproto::makeSolidLight(zoneM[0], zoneM[1], zoneM[2]),
                cozmoproto::makeSolidLight(zoneR[0], zoneR[1], zoneR[2]),
                side);
            break;
        }
        case LED_RAINBOW:
            lastRainbowMs = 0;  // trigger immediate frame in updateLedEffects()
            break;
    }
}

void updateLedEffects() {
    if (ledMode != LED_RAINBOW || !cozmo.isConnected()) return;
    uint32_t now = millis();
    // Pace rainbow updates (~7 Hz) and yield if UDP window is busy
    if (now - lastRainbowMs < 140 || cozmo.inFlight() > 12) return;
    lastRainbowMs = now;

    uint8_t r1, g1, b1, r2, g2, b2, r3, g3, b3;
    hsvToRgb(ledRainbowHue, r1, g1, b1);
    hsvToRgb(ledRainbowHue + 120.0f, r2, g2, b2);
    hsvToRgb(ledRainbowHue + 240.0f, r3, g3, b3);
    cozmo.setBackpackRGB(r1, g1, b1, r2, g2, b2, r3, g3, b3);
    ledRainbowHue = fmodf(ledRainbowHue + 14.0f, 360.0f);
}

String jsonEscape(const String& in) {
    String out;
    out.reserve(in.length() + 4);
    for (size_t i = 0; i < in.length(); i++) {
        char c = in[i];
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (c >= 32) {
            out += c;
        }
    }
    return out;
}

void printHelpMenu() {
    Serial.println("\n--- Controls (Web UI at http://192.168.4.1 OR Serial) ---");
    Serial.println("  Cube  : FINDCUBE (Find, approach, pick up & hold Cube 3)");
    Serial.println("          FINDANY  (Any cube) | PUTDOWN (Lower & back off)");
    Serial.println("          CAM ON / CAM OFF (Stream Cozmo camera)");
    Serial.println("  Drive : W/S/A/D, X/Space (STOP), TESTMOVE");
    Serial.println("  Arm   : U/J/K | Head: I/M/, | Screen: FACE/TEXT | Audio: SOUND");
    Serial.println("  LEDs  : LED <COLOR|#RRGGBB> | LED MODE <SOLID|BREATHE|BLINK|WAVE|POLICE|RAINBOW|OFF>");
    Serial.println("          LED SIDES <ON|OFF> | LED ZONE <F_HEX> <M_HEX> <R_HEX> | LIGHT ON/OFF");
    Serial.println("          CUBES | CUBE CONNECT <1..3> | CUBE LED <1..3|ALL> <COLOR> [SOLID|PULSE|BLINK|SPIN|OFF]");
    Serial.println("  Wi-Fi : STATUS | SCAN | CONNECT | SSID <name> | PASS <pwd>");
    Serial.println("---------------------------------------------------------\n");
}

void printStatus() {
    Serial.println("\n--- Cozmo ESP32 Status ---");
    Serial.printf("  ESP32 Hotspot : %s (Pass: %s, IP: %s, Clients: %u)\n",
                  AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str(), WiFi.softAPgetStationNum());
    Serial.printf("  Cozmo Link    : %s | STA IP: %s | RSSI: %d dBm\n",
                  linkStateName(linkState), WiFi.localIP().toString().c_str(), WiFi.RSSI());
    Serial.printf("  Robot State   : Batt=%.2fV | Lift=%.1fmm | Head=%.2frad | Carrying=%d\n",
                  cozmo.batteryVoltage(), cozmo.liftHeightMm(), cozmo.headAngleRad(),
                  cozmo.isCarryingBlock() ? 1 : 0);
    Serial.printf("  UDP Telemetry : RX=%u | NextSeq=%u | RobotAck=%u | InFlight=%u | Rtx=%u\n",
                  cozmo.rxFrames(), cozmo.nextSeq(), cozmo.lastRobotAck(),
                  cozmo.inFlight(), cozmo.retransmits());
    Serial.printf("  Camera/Vision : Cam=%s | RawFrames=%u | Decoded=%u | CubeState=%s\n",
                  cozmo.cameraEnabled() ? "ON" : "OFF",
                  cozmo.frameCount(), visionFramesDone, cubeStateName(cubeState));
    if (lastDet.found) {
        Serial.printf("  Last Detection: Cube %d | score=%.2f | dist=%.0fmm | cx=%.2f | box=(%d,%d,%dx%d)\n",
                      lastDet.cubeId, lastDet.score, lastDet.distMm, lastDet.cx,
                      lastDet.x, lastDet.y, lastDet.w, lastDet.h);
    }
    Serial.println("--------------------------\n");
}
