# MKR1000 USB-Serial Web Tester + AI Vision & Autonomous Missions

A full-featured local web dashboard (`http://127.0.0.1:8765`) for controlling and testing **Anki Cozmo** through an **Arduino MKR1000** (or any WiFiNINA / WiFiS3 / ESP32 board) over USB Serial (`115200` baud).

Because the ATWINC1500 Wi-Fi chip on the MKR1000 is single-mode (STA-only), the MKR1000 connects **directly** to Cozmo's Wi-Fi access point (`172.31.1.1:5551`) while streaming live telemetry (`@JSON`) and 320×240 camera frames (`@F0`/`@FD`/`@F1`) over USB Serial to your laptop browser — requiring **zero PC Wi-Fi switching**.

## Quick Start

1. Flash `CozmoMKR1000/examples/01_MKR1000_FullController/01_MKR1000_FullController.ino` to your Arduino MKR1000 (make sure WINC1500 firmware is **19.6.1**).
2. Install Python dependencies:
   ```bash
   pip install -r requirements.txt
   ```
3. Launch the Web Tester:
   ```bash
   # macOS (auto-detects /dev/cu.usbmodem* if --port is omitted)
   python3 cozmo_mkr_webapp.py --port /dev/cu.usbmodem144301 --http-port 8765 --cam 0
   ```
4. Open **`http://127.0.0.1:8765`** in your browser!

## Features Included
- **6 Interactive Tabs:** Full Auto Test, Vision & Charger, Drive & Motors, OLED & Audio, LEDs & 3 Cubes, Sensors & Serial.
- **Dual Live Cameras:** Cozmo's on-board 320×240 camera (~2.4 fps over MKR1000) + optional overhead USB webcam.
- **Real-Time AI Vision:** PyCozmo calibrated **Cube 1 (Paperclip)**, **Cube 2 (Anglepoise Lamp)**, **Cube 3 (Deli Slicer)** QR recognition + **Charger Home** battery-marker recognition with live bounding boxes, distance, and bearing overlays.
- **Cube Pickup & Multi-Sensor Carry Detection:** Identifies whether Cozmo successfully carried a cube and **exactly which cube** (`Cube 1/2/3` + BLE Slot + Factory ID) using BLE cube accelerometer `moves` counters, stationary lift-wiggle testing, and camera ground-check.
- **Autonomous Charger Control:** **Force Leave Charger** (`CLIFF 0` over dark dock lip), **Search for Charger Only**, **Search & Go To Charger (Auto-Dock)**, and **1-Click Full Delivery Demo**.
- **Permanent Flash Wi-Fi Setup (`📶 Wi-Fi Setup`):** Save any new Cozmo SSID & password directly into the MKR1000's internal SAMD21 Flash so it survives power-off and auto-connects on next boot.

👉 See the full illustrated guide in [`../docs/MKR1000_WEB_TESTER_GUIDE.md`](../docs/MKR1000_WEB_TESTER_GUIDE.md) and the complete API & Board Matrix in [`../docs/MKR1000_API_AND_BOARDS.md`](../docs/MKR1000_API_AND_BOARDS.md).
