# Changelog — Cozmo_ESP32_v1.0

## v1.0.0 (2026-12-10)
### Added
- Complete **Anki / DDL Cozmo UDP protocol** library (`CozmoESP32`) tested against real Cozmo hardware (firmware `2381` and `2457`).
- **All 8 Robot & Cube Sensors:** Camera (`0x4C`/`0x66`/`0xF2`), 4-channel Cliff sensor + hardware auto-stop (`0x60`), 3-axis Accelerometer & Gyro (`0xF0`), Robot Battery & Charger state, Cube Battery voltage (`0xCE`), Cube Accelerometer stream (`0x08`/`0xF5`), Cube taps/motion/up-axis (`0xB4`/`0xB5`/`0xB6`/`0xD7`), and Backpack Button (`0xDB`).
- **All 9 Robot & Accessory Actuators:** Wheel motors (`0x32`/`0x33`/`0x3B`), Head motor (`0x35`/`0x37`), Lift motor (`0x34`/`0x36`), 128×32 OLED display with RLE encoder (`0x97`), Speaker audio (`0x8E`/`0x8F`/`0x64`) with 0–100% volume control, Backpack RGB + side LEDs (`0x03`/`0x11`/`0x98`), Front IR LED (`0x0B`), 5-slot BLE Light Cube LEDs (`0x05`/`0x10`/`0x04`/`0x0A`), and BLE Charger Platform LED support (`objectType == 13`).
- **Localization, Hardware Path Tracking & NV RAM:** `SetOrigin` (`0x45`), automatic re-origin on `RobotDelocalized` (`0xC2`), exact `driveDistanceMm()` & `turnAngleDeg()` path tracking (`0x3C`–`0x41`, `0xC6`), and factory camera calibration read from NV RAM (`0x81`/`0xCD`).
- **On-board ESP32 Vision:** Grayscale frame-difference motion detection (`CozmoVision::detectMotion`) and cube marker/blob detection (`CozmoVision::detectCube`).
- **Dual-Mode Wi-Fi Hotspot + 5-Tab Web Controller (`CozmoHotspotController.ino`):** Simultaneous `WIFI_AP_STA` (`Cozmo_ESP32` @ `192.168.4.1` + `Cozmo_XXXXXX` STA), Direct Drive HUD, Volume slider, LED & 3-Cube controller, Live Sensors dashboard, visual Cozmo Lab block runner, LLM action-tag runner, autonomous reactions, living eyes, 4 built-in songs, and Web OTA updates (`/update`).
- **10 Standalone Arduino IDE Examples** + **64 Passing C++ Protocol Unit Tests**.

### Fixed
- **Audio & Large Frame Reliability Fix (Critical):** Cozmo's ESP8266 DHCP server advertises Option 26 (`MTU = 576`), causing ESP32 lwIP to IPv4-fragment UDP packets > 548 B (such as 762-byte `OutputAudio 0x8E` frames), which Cozmo silently drops. `CozmoClient` now automatically restores the STA `netif->mtu` to `1500` so audio and large OLED frames transmit unfragmented with zero stalls.
- **Audio Gain Normalization:** Normalized the built-in `"Hello!"` voice waveform by 2.11× to 99% full scale and set default speaker volume to MAX (`65535`).
- **Multi-Cube Tracking & Color Accuracy:** Tracked up to 5 BLE accessories by unique `factoryId` (supporting multiple cubes of the same icon type) and tightened cube RGB555 current budget (`40.0`) so multi-channel colors (white/yellow/magenta) stay uniform across all 4 corner LEDs.
