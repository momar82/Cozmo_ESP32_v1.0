# Illustrated Guide: MKR1000 Web Tester over USB Serial & AI Missions

The **MKR1000 Web Tester** (`MKR1000WebTester/cozmo_mkr_webapp.py`) turns your laptop browser (`http://127.0.0.1:8765`) into a complete control room for **Anki Cozmo** over USB Serial — with **dual live cameras**, **real-time Cube QR & Charger Home AI recognition**, **multi-sensor cube carry detection**, **autonomous charger docking**, and **permanent MKR1000 Flash Wi-Fi configuration**.

![MKR1000 USB-Serial Web Tester Architecture](images/mkr1000/mkr1000_usb_serial_architecture.png)

---

## Why USB Serial Bridge for Arduino MKR1000?

Unlike the ESP32 (which supports simultaneous `WIFI_AP_STA` dual-mode hotspot), the Arduino MKR1000's **ATWINC1500** radio is **single-mode Wi-Fi**. By bridging over USB Serial (`115200` baud):
- Your **Arduino MKR1000** connects directly to Cozmo (`172.31.1.1:5551`) — your laptop stays on your normal Wi-Fi / internet!
- Your laptop runs **PyCozmo calibrated computer vision** (Cube 1/2/3 QR + Charger Home) at ~2.4 fps on Cozmo's live camera frames without taxing the SAMD21 MCU.
- You can attach a **second USB webcam** overhead to watch Cozmo, all 3 Light Cubes, and the Charger dock side-by-side with Cozmo's first-person view.

---

## Autonomous Cube Carry & Charger Pipeline

![Autonomous Cube Carry Detection and Charger Auto-Dock Flow](images/mkr1000/cube_carry_and_charger_flow.png)

---

## Tab-by-Tab Illustrated Tour (Real Hardware Captures)

### 1. Real-Time Vision, Cube Carry Detection & Autonomous Charger (`🎯 Vision & Charger`)

| Live Pink AI Box on Cube 3 (Deli Slicer) + Carry Controls | Dual Cyan AI Boxes on Cube 1 (Paperclip) + Auto-Docking onto Charger Ramp |
| :---: | :---: |
| ![Vision Tab Cube 3 Recognition](images/mkr1000/web_vision_cube3_and_carry.png) | ![Vision Tab Cube 1 and Charger Auto-Dock](images/mkr1000/web_vision_dual_cube1_and_docking.png) |

**What's inside this tab:**
- **Real-Time AI Overlay (`AI Box: ON/OFF`):** Uses PyCozmo's calibrated detectors on Cozmo's live 320×240 camera to draw labeled bounding boxes, distance (`mm`), bearing (`°`), and confidence scores for:
  - **Cube 1 (Paperclip)** — Cyan box
  - **Cube 2 (Anglepoise Lamp)** — Green box
  - **Cube 3 (Deli Slicer)** — Magenta/Pink box
  - **Charger Home (Battery Ring Sticker)** — Gold box + crosshair
- **Cube Pickup & Multi-Sensor Carry Detection ("Which Cube is Carried?"):**
  - Select **Any Visible Cube** or a specific cube (**Cube 1 / 2 / 3**) and click **🦾 Pick Up & Carry Cube**.
  - Cozmo searches 360° if needed, selects the **squarest front-facing side** of the cube, aligns squarely along the face normal, and executes Anki's synchronized **0.80 s smooth lift + 16 mm forward creep** (with 1 automatic retry).
  - **3-Layer Carry Verification:**
    1. **Camera Ground Check:** Tilts head `-12°` and verifies the cube is no longer sitting on the ground ahead.
    2. **Stationary Lift-Wiggle BLE Accelerometer Test:** Gently bounces the raised lift (`92 → 77 → 92 mm`) while wheels stay stationary and monitors every connected cube's monotonic BLE `moves` counter — **only the cube physically sitting on Cozmo's fork moves**, proving both **carry success** AND **exact Cube ID (`1`/`2`/`3` + BLE Slot + Factory ID)**!
    3. **Passive Real-Time Tracking:** Works even during manual driving/lifting, automatically clearing when the lift drops below `42 mm`.
  - Click **🔎 Verify Carry Now** anytime to check whether Cozmo is currently carrying a cube and which one it is, or **📦 Put Down Cube** to lower smoothly and back clear.
- **Autonomous Charger Control:**
  - **🚀 Force Leave Charger:** Temporarily disables cliff auto-stop (`CLIFF 0`) so the black charger lip does not trigger a false cliff stop, drives clear onto the table, and restores `CLIFF 1`.
  - **🔍 Search for Charger Only:** Scans 360° in 30° steps until **Charger Home** is detected and centers onto it.
  - **🔋 Search & Go To Charger (Auto-Dock):** Searches 360° → aligns to predock (`165 mm` straight ahead, backing straight up if already close!) → turns 180° (`177.7°`) → disables cliff stop (`CLIFF 0`) and reverses onto the charging contacts with seating nudge → restores `CLIFF 1`.
  - **🎬 Full Demo Button:** Chains the complete mission in one click: **Leave Charger → Pick Up & Verify Cube → Turn Right 90° → Drive Forward 120 mm → Drop Cube → Search & Dock Back on Charger**.

---

### 2. One-Click Full Auto Test Suite (`🧪 Full Auto Test`)

![Full Auto Test Suite Passing Live on MKR1000](images/mkr1000/web_full_auto_test.png)

Runs an automated 8-step hardware verification sequence across every MKR1000-supported Cozmo subsystem and displays live `PASS` / `SKIP` / `FAIL` badges:
1. MKR1000 Wi-Fi (`19.6.1`) + Cozmo UDP Session & Live Battery Telemetry
2. Head Tilt Motor (`-15° → +35° → +15°`)
3. Lift Arm Motor (`34 mm → 88 mm → 34 mm`)
4. 128×32 OLED Display (Faces + Multi-line Text)
5. Backpack RGB LEDs (Red / Blue / Wave / Police) + Front IR Headlight
6. Speaker Audio (100% Volume, Beep, Chirp, `"Hello!"` Voice)
7. Light Cubes BLE Discovery, Multi-Cube Connect (`4/4` supported) & Independent RGB + Spin
8. Wheel Motors & Cliff Auto-Stop (safely skipped automatically when on charger)

---

### 3. Direct Wheel Drive, Head/Lift & Dual Cameras (`🎮 Drive & Motors`)

![Drive and Motors Tab with Dual Live Cameras](images/mkr1000/web_drive_and_dual_cameras.png)

- **Direct Tank D-Pad + WASD Keyboard Drive** with adjustable speed (`40–200 mm/s`), step nudges (`Step Fwd/Back/Left/Right`), and instant `Space` / `■ STOP ALL` emergency stop.
- **Smart On-Charger Warning Banner:** Automatically appears whenever `On Charger` is `true` with a one-click **🚀 Force Leave Charger** button.
- **Precision Lift (`32–92 mm`) & Head (`-24° to +43°`) Sliders** + quick presets (`Down / Mid / Carry`, `Look Down / Level / Look Up`).
- **Hardware Closed-Loop Path Tracking:** Drive exact millimeters (`DIST`) or turn exact degrees (`TURN`), plus `Cliff Stop ON/OFF` and `Reset Origin`.

---

### 4. Permanent MKR1000 Flash Wi-Fi Setup, Live IMU & Serial Console (`📊 Sensors & Serial`)

![Sensors, Permanent Flash Wi-Fi Setup, and Live Serial Console](images/mkr1000/web_sensors_flash_wifi_serial.png)

- **MKR1000 Cozmo Wi-Fi (Saved Permanently in SAMD21 Flash):**
  - Jump here anytime via the **📶 Wi-Fi Setup** button in the top header.
  - Enter any new Cozmo's Wi-Fi Name (`Cozmo_XXXXXX`) and Password (with 👁 show/hide toggle) and click **💾 Save to MKR Flash & Connect**.
  - Credentials are written to a checksum-verified 256-byte SAMD21 Flash row — **they survive full MKR1000 power-off** and auto-connect directly to your new Cozmo on next power-on.
  - Click **Reset Default** (`CLEAR_WIFI`) to erase saved Flash credentials.
- **Live-RX Connection Watchdog:** The top status bar requires both fresh MKR1000 telemetry (`< 3.5 s`) and actively advancing Cozmo UDP `rx` packets (`< 4.5 s`), ensuring the UI never falsely displays "connected" if Cozmo powers off or goes out of range.
- **Live IMU & Cliff IR Readout:** Real-time 4-channel Cliff IR (`FL/FR/BL/BR`), 3-axis Accelerometer, 3-axis Gyroscope, UDP Retransmit count, and interactive **MKR1000 Live Serial Console**.

---

### 5. OLED Expressions, Speaker Audio & Multi-Cube BLE (`😊 OLED & Audio` & `💡 LEDs & 3 Cubes`)

- **13 Built-In OLED Expressions** (`Neutral`, `Happy`, `Angry`, `Sad`, `Surprised`, `Hearts`, `Blink`, `Wink`, `Sleep`, `Left`, `Right`, `Up`, `Question`) + custom 2-line text (`|` separator).
- **Audio Controls:** Volume slider (`0–100%`), `"Hello!"` Voice, Beep, Chirp, and custom frequency tones.
- **Backpack RGB + IR Headlight:** Color picker, quick solid swatches, Pulse / Blink / Wave / Police animations, and Front IR Headlight toggle.
- **Multi-Cube BLE Manager:** Scan BLE, Connect All, Rainbow All, and per-slot cards showing Cube Type (`Paperclip` / `Lamp` / `Deli Slicer`), Factory ID, Battery, Taps, Live Moving status, Up-Axis, and independent Red/Green/Blue/Purple/Spin/Pulse/Off buttons.

---

## Practical Tip for Best Autonomous Vision & Driving Results

> **Watch out for dark/black table mats or black stitched mouse-pad borders!**
> Cozmo's bottom infrared cliff sensors absorb 940 nm IR on dark black surfaces and trigger hardware `CLIFF_DETECTED`, stopping `DIST`/`TURN` path moves. For smooth cube pickup and charger auto-docking, place Cozmo, the charger, and your Light Cubes on a **plain light-colored desk or tabletop** (with a cube ~15–25 cm in front of Cozmo).
