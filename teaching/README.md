# Cozmo & ESP32 STEM Curriculum (13 × 90-Minute Lessons)

![Cozmo & ESP32 STEM Curriculum Banner](media/images/stem_course_banner.png)

Welcome to the official **Teaching Materials** pillar of `Cozmo_ESP32_v1.0`!
This complete, classroom-ready STEM robotics curriculum teaches high school students how to program and control an **Anki Cozmo robot** directly from an **ESP32 microcontroller** using the **Arduino IDE** — with **no smartphone app, no cloud account, and no PC server required**.

---

## Two-Level Differentiated Design

Every 90-minute lesson is built around **two parallel tracks** so teachers can run mixed-ability labs or deliver a two-year progression across Grade 10 and Grade 11:

| Track | Target Grade | Focus & Learning Style |
| :--- | :--- | :--- |
| 🟢 **Level 1 — Basic** | **Grade 10** | Simple step-by-step explanations, core hardware concepts, copy-and-modify Arduino sketches, immediate visual/physical feedback |
| 🟣 **Level 2 — Advanced** | **Grade 11** | Non-blocking `millis()` timing, finite state machines, closed-loop odometry math, multi-sensor fusion, proportional vision control, and engineering design challenges |

---

## Standard 90-Minute STEM Lesson Structure

Every lesson follows the same predictable classroom rhythm:

| Segment | Time | What Happens |
| :--- | :---: | :--- |
| **1. Objectives & Hook** | 15 min | 2–3 clear STEM objectives, animated GIF walkthrough, simple concept explanation & real-world robotics connection |
| **2. Grade 10 (Basic) Guided Lab** | 30 min | Wire/prepare robot, copy-ready Arduino code box, upload, test, and understand each line |
| **3. Grade 11 (Advanced) Engineering Lab** | 30 min | Deeper C++ algorithm, sensor/state-machine lab, copy-ready advanced code, and open-ended mini-challenge |
| **4. Closing & Exit Ticket** | 15 min | API cheat-sheet recap, Grade 10 & Grade 11 reflection questions, troubleshooting check, and preview of next lesson |

---

## Complete 13-Lesson Pacing Guide

### Unit 1 — Foundations (Lessons 01–04)
| # | Lesson | Time | Visuals Included | Core Skills |
| :-: | :--- | :-: | :--- | :--- |
| **01** | **[Setting Up Arduino IDE & Connecting to Cozmo](lessons/Lesson_01_Arduino_IDE_Setup.md)** | 90 min | Setup Workflow GIF + 5 IDE Screenshots | Install Arduino IDE 2.x, ESP32 board package, `CozmoESP32-v1.0.zip`, USB port, Cozmo Wi-Fi password |
| **02** | **[Introduction to the ESP32 Board](lessons/Lesson_02_Intro_to_ESP32.md)** | 90 min | ESP32 Parts GIF + Pinout Blueprint PNG | ESP-WROOM-32 chip, Wi-Fi/BLE antenna, 3.3V logic safety, EN/BOOT buttons, ADC1 vs digital GPIO, Serial Monitor |
| **03** | **[Meet Cozmo — Anatomy & All Robot Functions](lessons/Lesson_03_Intro_to_Cozmo.md)** | 90 min | Systems Tour GIF + Cozmo Anatomy PNG | All 9 actuators, 8 sensors, Light Cubes, Wi-Fi AP (`172.31.1.1:5551`), system architecture |
| **04** | **["Hello World!" — Your First Cozmo Program](lessons/Lesson_04_Hello_World.md)** | 90 min | UDP Handshake GIF + Serial Monitor PNG | `begin()`, `connect()`, `update()` heartbeat loop, `showText()`, `playHelloVoice()`, live battery telemetry |

### Unit 2 — Mastering Every Cozmo Function (Lessons 05–12)
| # | Lesson | Time | Visuals Included | Core Functions |
| :-: | :--- | :-: | :--- | :--- |
| **05** | **[Driving & Motors (Wheels, Lift & Head)](lessons/Lesson_05_Drive_and_Motors.md)** | 90 min | Motors GIF + Motors/Path Diagram | `driveWheels()`, `driveArcade()`, `setLiftHeight()`, `setHeadAngle()`, `stopAll()` |
| **06** | **[Path Tracking & Odometry (Exact Distance & Turns)](lessons/Lesson_06_Path_Tracking_and_Odometry.md)** | 90 min | Odometry Square GIF + Path Diagram | `resetOrigin()`, `driveDistanceMm()`, `turnAngleDeg()`, `poseX()`, `poseY()`, `poseAngleRad()` |
| **07** | **[OLED Face Display (Expressions, Text & Graphics)](lessons/Lesson_07_OLED_Face_and_Text.md)** | 90 min | OLED Faces GIF + OLED/Audio Diagram | `showFace()`, `showText()`, `CozmoDisplay` pixel/line/circle/rect drawing, `clearScreen()` |
| **08** | **[Speaker, Voice, Sound Effects, Songs & Volume](lessons/Lesson_08_Speaker_Voice_and_Audio.md)** | 90 min | Audio Waves GIF + OLED/Audio Diagram | `setVolume()`, `playHelloVoice()`, `playBeep()`, `playChirp()`, `playTone()`, custom melodies |
| **09** | **[Backpack RGB LEDs & Front IR Headlight](lessons/Lesson_09_Backpack_and_IR_LEDs.md)** | 90 min | Backpack RGB GIF + Real Hardware Photo | `setBackpackColor()`, `setBackpackRGB()`, `setBackpackPulse()`, `setBackpackWave()`, `setBackpackPolice()`, `setHeadLight()` |
| **10** | **[Light Cubes via Bluetooth LE (LEDs & Sensors)](lessons/Lesson_10_Light_Cubes_BLE.md)** | 90 min | 3 Cubes BLE GIF + Real 3-Cube Photo | `setAccessoryDiscovery()`, `connectAllCubes()`, `setCubeColor/Pulse/Blink/Spin()`, `cubeInfo().tapCount`, `upAxis`, `accelX/Y/Z` |
| **11** | **[Robot Sensors & Hardware Cliff Auto-Stop](lessons/Lesson_11_Sensors_and_Cliff_Safety.md)** | 90 min | Cliff Safety GIF + Sensors Diagram | `enableStopOnCliff()`, `cliffRaw()`, `cliffMin()`, `isPickedUp()`, `isFalling()`, `accel/gyro`, `backpackButtonPressed()` |
| **12** | **[Camera Stream, Motion Detection & Cube Vision](lessons/Lesson_12_Camera_and_Vision.md)** | 90 min | Vision Tracking GIF + Camera Diagram | `enableCamera()`, `decodeMiniGrayHalf()`, `detectMotion()`, `detectCube()`, proportional visual steering |

### Unit 3 — Capstone Integration (Lesson 13)
| # | Lesson | Time | Visuals Included | Core Skills |
| :-: | :--- | :-: | :--- | :--- |
| **13** | **[Capstone — Dual-Mode Web Hotspot Controller & Final Mission](lessons/Lesson_13_Capstone_Web_Hotspot.md)** | 90 min | Hotspot Architecture GIF + Web UI Screenshots | `WIFI_AP_STA`, `CozmoHotspotController.ino`, `http://192.168.4.1`, Web OTA, autonomous multi-sensor final mission |

---

## Classroom Setup & Safety Tips for Teachers

1. **Label Every Cozmo Kit:** Tape each robot's Wi-Fi name (`Cozmo_XXXXXX`) and password onto its box or charger so students never connect to a neighbor's robot by accident.
2. **Table Safety First:** Always test new driving sketches with Cozmo lifted off the table or inside a 1 m × 1 m arena with raised borders (and enable `cozmo.enableStopOnCliff(true)` in every driving lab!).
3. **Data USB Cables Only:** Cheap phone-charging cables have no data wires and will not show a COM/serial port in Arduino IDE. Verify every kit has a **data** Micro-USB cable before Lesson 01.
4. **3.3 V Voltage Rule:** Remind students in Lesson 02 and every wiring lab that ESP32 GPIO pins tolerate **3.3 V maximum** — never connect 5 V directly to an input pin.
5. **Charging Between Classes:** Keep Cozmo on his charger between periods; a full charge gives ~60–90 minutes of active classroom testing.

---

## Assessment Rubric (Recommended)

| Criteria | Grade 10 (Basic) — 25 pts each | Grade 11 (Advanced) — 25 pts each |
| :--- | :--- | :--- |
| **Hardware & Setup** | Clean connection, correct board/port, safe handling | Independent debugging via Serial Monitor & telemetry |
| **Code Execution** | Guided sketch compiles, uploads, and runs cleanly | Non-blocking logic / state machine runs reliably |
| **Understanding** | Explains each Cozmo function in plain words | Explains timing, math, thresholds, or sensor feedback |
| **Modification / Design** | Completes guided parameter change | Completes open-ended Engineering Challenge |

---

⬅ **[Back to Main Repository README](../README.md)** | ▶ **[Start Lesson 01: Arduino IDE Setup](lessons/Lesson_01_Arduino_IDE_Setup.md)**
