#!/usr/bin/env python3
"""
cozmo_mkr_webapp.py

Local Web Controller & Full Function Test Suite for Arduino MKR1000 -> Anki Cozmo.
- Bridges browser UI <-> Arduino MKR1000 over USB Serial (115200 baud)
- Arduino MKR1000 stays connected directly to Cozmo's Wi-Fi AP (172.31.1.1:5551)
- Streams an optional overhead USB camera (OpenCV) live inside the webpage so you can
  visually verify Cozmo and all Light Cubes responding in real time.

Usage:
    python3 cozmo_mkr_webapp.py [--port /dev/cu.usbmodem143301] [--http-port 8765] [--cam 0]
"""

from __future__ import annotations

import argparse
import base64
import collections
import glob
import json
import os
import select
import signal
import sys
import termios
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

try:
    import cv2
except ImportError:
    cv2 = None

from cozmo_vision_missions import CozmoMissionRunner, CubeCarryTracker, VisionRecognizer


# Standard 324-byte Cozmo JPEGMinimizedGray header (matches CozmoVision.cpp / PyCozmo header50)
COZMO_MINIGRAY_HEADER = bytes([
    0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x00, 0x00, 0x01,
    0x00, 0x01, 0x00, 0x00, 0xFF, 0xDB, 0x00, 0x43, 0x00, 0x10, 0x0B, 0x0C, 0x0E, 0x0C, 0x0A, 0x10,
    0x0E, 0x0D, 0x0E, 0x12, 0x11, 0x10, 0x13, 0x18, 0x28, 0x1A, 0x18, 0x16, 0x16, 0x18, 0x31, 0x23,
    0x25, 0x1D, 0x28, 0x3A, 0x33, 0x3D, 0x3C, 0x39, 0x33, 0x38, 0x37, 0x40, 0x48, 0x5C, 0x4E, 0x40,
    0x44, 0x57, 0x45, 0x37, 0x38, 0x50, 0x6D, 0x51, 0x57, 0x5F, 0x62, 0x67, 0x68, 0x67, 0x3E, 0x4D,
    0x71, 0x79, 0x70, 0x64, 0x78, 0x5C, 0x65, 0x67, 0x63, 0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x01, 0x28,
    0x01, 0x90, 0x01, 0x01, 0x11, 0x00, 0xFF, 0xC4, 0x00, 0xD2, 0x00, 0x00, 0x01, 0x05, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04,
    0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03,
    0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7D, 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
    0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08,
    0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16,
    0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
    0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
    0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6,
    0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4,
    0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA,
    0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA, 0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01,
    0x00, 0x00, 0x3F, 0x00,
])


def minigray_to_jpeg(mini: bytes, width: int = 320, height: int = 240) -> bytes | None:
    if len(mini) < 2 or mini[0] != 0:
        return None
    end = len(mini)
    while end > 1 and mini[end - 1] == 0xFF:
        end -= 1
    if end <= 1:
        return None
    hdr = bytearray(COZMO_MINIGRAY_HEADER)
    hdr[0x5E] = (height >> 8) & 0xFF
    hdr[0x5F] = height & 0xFF
    hdr[0x60] = (width >> 8) & 0xFF
    hdr[0x61] = width & 0xFF
    scan = mini[1:end].replace(b"\xFF", b"\xFF\x00")
    return bytes(hdr) + scan + b"\xFF\xD9"


RES_MAP = {2: (80, 60), 3: (160, 120), 4: (320, 240), 5: (400, 296)}


def find_mkr_port(preferred: str | None = None) -> str | None:
    if preferred and os.path.exists(preferred):
        return preferred
    candidates = sorted(glob.glob("/dev/cu.usbmodem*"))
    return candidates[0] if candidates else None


class MKRSerialBridge:
    """Thread-safe raw POSIX termios serial bridge for Arduino MKR1000."""

    def __init__(self, preferred_port: str | None = None):
        self.preferred_port = preferred_port
        self.port: str | None = None
        self.fd: int | None = None
        self.connected = False
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.telemetry: dict = {
            "wifi": False,
            "connected": False,
            "ssid": "",
            "ip": "0.0.0.0",
            "rssi": 0,
            "fw": "",
            "batt": 0.0,
            "charger": False,
            "charging": False,
            "moving": False,
            "pickedUp": False,
            "falling": False,
            "cliff": False,
            "pathing": False,
            "headDeg": 0.0,
            "liftMm": 0.0,
            "poseX": 0.0,
            "poseY": 0.0,
            "poseDeg": 0.0,
            "cliffRaw": [0, 0, 0, 0],
            "accel": [0, 0, 0],
            "gyro": [0, 0, 0],
            "btn": False,
            "btnCount": 0,
            "vol": 100,
            "rx": 0,
            "inFlight": 0,
            "retx": 0,
            "cubes": [],
        }
        self.last_telemetry_ts = 0.0
        self.last_rx_val = -1
        self.last_rx_advance_ts = 0.0
        self.logs: collections.deque[str] = collections.deque(maxlen=200)
        # Cozmo on-board camera reassembly (streamed chunk-by-chunk from MKR1000)
        self.cozmo_cam_lock = threading.Lock()
        self.cozmo_jpeg: bytes | None = None
        self.cozmo_frames = 0
        self.cozmo_frame_times: collections.deque[float] = collections.deque(maxlen=20)
        self._p_img_id = -1
        self._p_enc = 0
        self._p_res = 4
        self._p_last_chunk = -1
        self._p_buf = bytearray()
        self._f_active = False
        self._f_enc = 0
        self._f_res = 4
        self._f_expected = 0
        self._f_buf = bytearray()
        self.on_cozmo_frame = None
        self.on_telemetry = None
        self._stop = False
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop = True
        self._close()

    def _close(self) -> None:
        with self.write_lock:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
                self.fd = None
            self.connected = False
        with self.lock:
            self.telemetry["connected"] = False
            self.telemetry["wifi"] = False

    def _open(self) -> bool:
        port = find_mkr_port(self.preferred_port)
        if not port:
            return False
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = termios.B115200
            attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            with self.write_lock:
                self.fd = fd
                self.port = port
                self.connected = True
            self._append_log(f"[Bridge] Connected to MKR1000 on {port}")
            self.send_cmd("JSON")
            return True
        except OSError as exc:
            self._append_log(f"[Bridge] Open {port} failed: {exc}")
            return False

    def _append_log(self, line: str) -> None:
        ts = time.strftime("%H:%M:%S")
        with self.lock:
            self.logs.append(f"[{ts}] {line}")

    def send_cmd(self, cmd: str) -> bool:
        clean = cmd.strip()
        if not clean:
            return False
        with self.write_lock:
            if self.fd is None:
                return False
            try:
                os.write(self.fd, (clean + "\n").encode("utf-8"))
                if not clean.startswith("DRIVE ") and clean != "JSON":
                    self._append_log(f">>> {clean}")
                    time.sleep(0.03)
                return True
            except OSError:
                return False

    def get_cozmo_frame(self) -> bytes | None:
        with self.cozmo_cam_lock:
            return self.cozmo_jpeg

    def get_state(self) -> dict:
        with self.cozmo_cam_lock:
            now = time.time()
            recent = [t for t in self.cozmo_frame_times if now - t <= 2.5]
            cozmo_fps = round(len(recent) / 2.5, 1) if recent else 0.0
            cozmo_frames = self.cozmo_frames
        with self.lock:
            now = time.time()
            age = round(now - self.last_telemetry_ts, 2) if self.last_telemetry_ts else None
            rx_stale = round(now - self.last_rx_advance_ts, 2) if self.last_rx_advance_ts else None
            tel = dict(self.telemetry)
            # Never claim Cozmo is connected if MKR1000 telemetry is stale OR UDP RX stopped advancing!
            is_live = (
                self.connected
                and bool(tel.get("connected", False))
                and age is not None
                and age < 3.5
                and rx_stale is not None
                and rx_stale < 4.5
            )
            if not is_live:
                tel["connected"] = False
                if not self.connected or (age is not None and age >= 3.5):
                    tel["wifi"] = False
            return {
                "serialConnected": self.connected,
                "serialPort": self.port or "",
                "telemetryAgeSec": age,
                "rxStaleSec": rx_stale,
                "cozmoLive": is_live,
                "cozmoCamFrames": cozmo_frames,
                "cozmoCamFps": cozmo_fps,
                "telemetry": tel,
                "logs": list(self.logs)[-60:],
            }

    def _handle_cam_chunk(self, payload: str) -> None:
        parts = payload.split(" ", 5)
        if len(parts) != 6:
            return
        try:
            img_id = int(parts[0])
            enc = int(parts[1])
            res = int(parts[2])
            count = int(parts[3])
            cid = int(parts[4])
            raw = base64.b64decode(parts[5])
        except Exception:
            return

        if cid == 0:
            self._p_img_id = img_id
            self._p_enc = enc
            self._p_res = res
            self._p_last_chunk = -1
            self._p_buf = bytearray()

        if img_id != self._p_img_id or cid != self._p_last_chunk + 1:
            self._p_img_id = -1
            return

        self._p_buf.extend(raw)
        self._p_last_chunk = cid

        if count > 0 and cid + 1 == count:
            w, h = RES_MAP.get(self._p_res, (320, 240))
            jpg = None
            if self._p_enc == 8:
                jpg = minigray_to_jpeg(bytes(self._p_buf), w, h)
            elif len(self._p_buf) >= 2 and self._p_buf[0] == 0xFF and self._p_buf[1] == 0xD8:
                jpg = bytes(self._p_buf)
            if jpg:
                with self.cozmo_cam_lock:
                    self.cozmo_jpeg = jpg
                    self.cozmo_frames += 1
                    self.cozmo_frame_times.append(time.time())
            self._p_img_id = -1
            self._p_buf = bytearray()

    def _handle_complete_frame(self, payload: str) -> None:
        parts = payload.split(" ", 2)
        if len(parts) != 3:
            return
        try:
            enc = int(parts[0])
            res = int(parts[1])
            raw = base64.b64decode(parts[2])
        except Exception:
            return
        w, h = RES_MAP.get(res, (320, 240))
        jpg = None
        if enc == 8:
            jpg = minigray_to_jpeg(raw, w, h)
        elif len(raw) >= 2 and raw[0] == 0xFF and raw[1] == 0xD8:
            jpg = raw
        if jpg:
            with self.cozmo_cam_lock:
                self.cozmo_jpeg = jpg
                self.cozmo_frames += 1
                self.cozmo_frame_times.append(time.time())

    def _handle_line(self, line: str) -> None:
        if not line:
            return
        if line.startswith("@F0 "):
            parts = line[4:].strip().split()
            if len(parts) == 3:
                try:
                    self._f_enc = int(parts[0])
                    self._f_res = int(parts[1])
                    self._f_expected = int(parts[2])
                    self._f_buf = bytearray()
                    self._f_active = True
                except ValueError:
                    self._f_active = False
        elif line.startswith("@FD "):
            if self._f_active:
                try:
                    self._f_buf.extend(base64.b64decode(line[4:].strip()))
                except Exception:
                    self._f_active = False
        elif line == "@F1":
            if self._f_active and len(self._f_buf) == self._f_expected:
                w, h = RES_MAP.get(self._f_res, (320, 240))
                jpg = None
                if self._f_enc == 8:
                    jpg = minigray_to_jpeg(bytes(self._f_buf), w, h)
                elif len(self._f_buf) >= 2 and self._f_buf[0] == 0xFF and self._f_buf[1] == 0xD8:
                    jpg = bytes(self._f_buf)
                if jpg:
                    with self.cozmo_cam_lock:
                        self.cozmo_jpeg = jpg
                        self.cozmo_frames += 1
                        fid = self.cozmo_frames
                        self.cozmo_frame_times.append(time.time())
                    if self.on_cozmo_frame:
                        self.on_cozmo_frame(jpg, fid)
            self._f_active = False
            self._f_buf = bytearray()
        elif line.startswith("@FRAME "):
            self._handle_complete_frame(line[7:].strip())
        elif line.startswith("@CAM "):
            self._handle_cam_chunk(line[5:].strip())
        elif line.startswith("@JSON "):
            payload = line[6:].strip()
            try:
                data = json.loads(payload)
                with self.lock:
                    now = time.time()
                    rx_val = int(data.get("rx", 0))
                    if data.get("connected") and rx_val != self.last_rx_val:
                        self.last_rx_val = rx_val
                        self.last_rx_advance_ts = now
                    elif not data.get("connected"):
                        self.last_rx_val = -1
                        self.last_rx_advance_ts = 0.0
                    self.telemetry = data
                    self.last_telemetry_ts = now
                if self.on_telemetry:
                    self.on_telemetry(data)
            except json.JSONDecodeError:
                pass
        else:
            self._append_log(line)

    def _run(self) -> None:
        buf = bytearray()
        while not self._stop:
            if self.fd is None:
                if not self._open():
                    time.sleep(1.0)
                continue
            try:
                r, _, _ = select.select([self.fd], [], [], 0.25)
                if not r:
                    continue
                chunk = os.read(self.fd, 8192)
                if not chunk:
                    self._append_log("[Bridge] MKR1000 disconnected, retrying...")
                    self._close()
                    time.sleep(1.0)
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    raw, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    text = raw.decode("utf-8", errors="replace").strip("\r\n ")
                    self._handle_line(text)
            except BlockingIOError:
                continue
            except OSError:
                self._append_log("[Bridge] Serial I/O lost, reconnecting...")
                self._close()
                time.sleep(1.0)


class CameraStreamer:
    """Background OpenCV JPEG frame grabber for the overhead USB camera."""

    def __init__(self, initial_index: int = 0):
        self.cam_index = initial_index
        self.enabled = cv2 is not None
        self.latest_jpeg: bytes | None = None
        self.lock = threading.Lock()
        self._stop = False
        self._reopen = True
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        if cv2 is not None:
            self._thread.start()

    def stop(self) -> None:
        self._stop = True

    def set_camera(self, index: int) -> None:
        with self.lock:
            if index != self.cam_index:
                self.cam_index = index
                self._reopen = True

    def set_enabled(self, enabled: bool) -> None:
        with self.lock:
            self.enabled = enabled and (cv2 is not None)
            self._reopen = True

    def get_frame(self) -> bytes | None:
        with self.lock:
            return self.latest_jpeg

    def _run(self) -> None:
        cap = None
        while not self._stop:
            with self.lock:
                enabled = self.enabled
                reopen = self._reopen
                idx = self.cam_index
                self._reopen = False

            if not enabled:
                if cap is not None:
                    cap.release()
                    cap = None
                time.sleep(0.25)
                continue

            if reopen or cap is None or not cap.isOpened():
                if cap is not None:
                    cap.release()
                cap = cv2.VideoCapture(idx)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 960)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 540)
                time.sleep(0.2)
                if not cap.isOpened():
                    time.sleep(1.0)
                    continue

            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.1)
                continue

            # Resize gently for smooth low-latency MJPEG in browser
            h, w = frame.shape[:2]
            if w > 960:
                scale = 960.0 / w
                frame = cv2.resize(frame, (960, int(h * scale)))

            ok_jpg, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            if ok_jpg:
                with self.lock:
                    self.latest_jpeg = encoded.tobytes()
            time.sleep(0.05)

        if cap is not None:
            cap.release()


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <meta name="color-scheme" content="light dark">
  <title>Arduino MKR1000 · Cozmo Full Function Tester</title>
  <style>
    :root {
      --bg-light: #f3f6fb;
      --bg-dark: #0b1220;
      --surface-light: #ffffff;
      --surface-dark: #131c2e;
      --surface2-light: #e8eef7;
      --surface2-dark: #1c2942;
      --border-light: #d2dce9;
      --border-dark: #2a3b5c;
      --text-light: #101828;
      --text-dark: #eef2ff;
      --muted-light: #475467;
      --muted-dark: #94a3b8;
      --accent-light: #0284c7;
      --accent-dark: #38bdf8;
      --ok-light: #15803d;
      --ok-dark: #22c55e;
      --warn-light: #b45309;
      --warn-dark: #f59e0b;
      --danger-light: #b91c1c;
      --danger-dark: #ef4444;

      --bg: var(--bg-light);
      --surface: var(--surface-light);
      --surface2: var(--surface2-light);
      --border: var(--border-light);
      --text: var(--text-light);
      --muted: var(--muted-light);
      --accent: var(--accent-light);
      --ok: var(--ok-light);
      --warn: var(--warn-light);
      --danger: var(--danger-light);

      color-scheme: light dark;
      accent-color: var(--accent);
    }

    @media (prefers-color-scheme: dark) {
      :root {
        --bg: var(--bg-dark);
        --surface: var(--surface-dark);
        --surface2: var(--surface2-dark);
        --border: var(--border-dark);
        --text: var(--text-dark);
        --muted: var(--muted-dark);
        --accent: var(--accent-dark);
        --ok: var(--ok-dark);
        --warn: var(--warn-dark);
        --danger: var(--danger-dark);
      }
    }

    @supports (color: light-dark(white, black)) {
      :root {
        --bg: light-dark(var(--bg-light), var(--bg-dark));
        --surface: light-dark(var(--surface-light), var(--surface-dark));
        --surface2: light-dark(var(--surface2-light), var(--surface2-dark));
        --border: light-dark(var(--border-light), var(--border-dark));
        --text: light-dark(var(--text-light), var(--text-dark));
        --muted: light-dark(var(--muted-light), var(--muted-dark));
        --accent: light-dark(var(--accent-light), var(--accent-dark));
        --ok: light-dark(var(--ok-light), var(--ok-dark));
        --warn: light-dark(var(--warn-light), var(--warn-dark));
        --danger: light-dark(var(--danger-light), var(--danger-dark));
      }
    }

    * { box-sizing: border-box; }
    [hidden] { display: none !important; }
    body {
      margin: 0;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
      line-height: 1.4;
    }

    header {
      position: sticky;
      top: 0;
      z-index: 10;
      background: var(--surface);
      border-bottom: 1px solid var(--border);
      padding: 0.7rem 1rem;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 0.75rem;
    }

    .brand {
      display: flex;
      align-items: center;
      gap: 0.65rem;
      font-weight: 700;
      font-size: 1.05rem;
    }
    .brand small { font-weight: 500; color: var(--muted); font-size: 0.82rem; }

    .status-bar {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      gap: 0.5rem;
    }

    .pill {
      display: inline-flex;
      align-items: center;
      gap: 0.35rem;
      padding: 0.28rem 0.65rem;
      border-radius: 999px;
      font-size: 0.8rem;
      font-weight: 600;
      background: var(--surface2);
      border: 1px solid var(--border);
    }
    .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--muted); }
    .dot.ok { background: var(--ok); }
    .dot.warn { background: var(--warn); }
    .dot.bad { background: var(--danger); }

    main {
      max-width: 1440px;
      margin: 0 auto;
      padding: 1rem;
      display: grid;
      grid-template-columns: minmax(320px, 460px) 1fr;
      gap: 1rem;
      align-items: start;
    }
    @media (max-width: 980px) {
      main { grid-template-columns: 1fr; }
    }

    .card {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: 12px;
      overflow: hidden;
    }
    .card-hd {
      padding: 0.7rem 0.9rem;
      border-bottom: 1px solid var(--border);
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 0.5rem;
      font-weight: 700;
      font-size: 0.92rem;
    }
    .card-bd { padding: 0.85rem; }

    .cam-wrap {
      position: relative;
      background: #000;
      aspect-ratio: 16 / 9;
      display: flex;
      align-items: center;
      justify-content: center;
      overflow: hidden;
    }
    .cam-wrap img {
      width: 100%;
      height: 100%;
      object-fit: contain;
      display: block;
    }

    .metrics {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 0.5rem;
      margin-top: 0.75rem;
    }
    .metric {
      background: var(--surface2);
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 0.5rem 0.6rem;
    }
    .metric .k { font-size: 0.72rem; color: var(--muted); text-transform: uppercase; letter-spacing: 0.03em; }
    .metric .v { font-size: 1rem; font-weight: 700; font-variant-numeric: tabular-nums; }

    /* Accessible single-row scrollable tablist */
    .tablist {
      display: flex;
      overflow-x: auto;
      border-bottom: 1px solid var(--border);
      background: var(--surface);
      scroll-snap-type: inline proximity;
      scrollbar-width: thin;
    }
    .tablist [role="tab"] {
      flex: none;
      scroll-snap-align: start;
      position: relative;
      background: transparent;
      color: var(--muted);
      border: 0;
      padding: 0.8rem 1.05rem;
      font-size: 0.88rem;
      font-weight: 600;
      cursor: pointer;
      white-space: nowrap;
    }
    .tablist [role="tab"]:hover { color: var(--text); }
    .tablist [role="tab"][aria-selected="true"] {
      color: var(--accent);
    }
    .tablist [role="tab"][aria-selected="true"]::after {
      content: "";
      position: absolute;
      inset: auto 0 0;
      border-block-end: 3px solid var(--accent);
    }

    .panel-body { padding: 1rem; }

    button, input, select {
      font: inherit;
      color: inherit;
    }
    .btn {
      display: inline-flex;
      align-items: center;
      justify-content: center;
      gap: 0.4rem;
      padding: 0.52rem 0.85rem;
      border-radius: 8px;
      border: 1px solid var(--border);
      background: var(--surface2);
      color: var(--text);
      font-weight: 600;
      font-size: 0.85rem;
      cursor: pointer;
      user-select: none;
    }
    .btn:hover { filter: brightness(1.07); }
    .btn:active { transform: translateY(1px); }
    .btn.primary { background: var(--accent); color: #fff; border-color: transparent; }
    .btn.ok { background: var(--ok); color: #fff; border-color: transparent; }
    .btn.danger { background: var(--danger); color: #fff; border-color: transparent; }
    .btn.warn { background: var(--warn); color: #fff; border-color: transparent; }
    .btn.sm { padding: 0.35rem 0.6rem; font-size: 0.78rem; }

    .row { display: flex; flex-wrap: wrap; align-items: center; gap: 0.5rem; }
    .grid2 { display: grid; grid-template-columns: repeat(auto-fit, minmax(230px, 1fr)); gap: 0.85rem; }
    .grid3 { display: grid; grid-template-columns: repeat(auto-fit, minmax(110px, 1fr)); gap: 0.5rem; }

    .subcard {
      background: var(--surface2);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 0.8rem;
    }
    .subcard h3 {
      margin: 0 0 0.6rem;
      font-size: 0.86rem;
      text-transform: uppercase;
      letter-spacing: 0.04em;
      color: var(--muted);
    }

    input[type="text"], input[type="number"], input[type="password"] {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: 7px;
      padding: 0.45rem 0.65rem;
      min-width: 0;
    }
    input[type="range"] { width: 100%; }

    .dpad {
      display: grid;
      grid-template-columns: repeat(3, 68px);
      grid-template-rows: repeat(3, 52px);
      gap: 0.4rem;
      justify-content: center;
      margin: 0.5rem 0;
    }

    .test-list {
      display: flex;
      flex-direction: column;
      gap: 0.45rem;
      margin-top: 0.8rem;
    }
    .test-item {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 0.6rem;
      padding: 0.55rem 0.75rem;
      border-radius: 8px;
      background: var(--surface2);
      border: 1px solid var(--border);
      font-size: 0.86rem;
    }
    .badge {
      padding: 0.18rem 0.55rem;
      border-radius: 999px;
      font-size: 0.73rem;
      font-weight: 700;
      text-transform: uppercase;
    }
    .badge.pending { background: var(--surface); border: 1px solid var(--border); color: var(--muted); }
    .badge.running { background: var(--accent); color: #fff; }
    .badge.pass { background: var(--ok); color: #fff; }
    .badge.skip { background: var(--warn); color: #fff; }
    .badge.fail { background: var(--danger); color: #fff; }

    .cube-card {
      background: var(--surface);
      border: 1px solid var(--border);
      border-radius: 9px;
      padding: 0.7rem;
      margin-top: 0.55rem;
    }

    pre.console {
      color-scheme: dark;
      background: #060b14;
      color: #d1fae5;
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 0.65rem;
      height: 230px;
      overflow: auto;
      font-size: 0.78rem;
      margin: 0.5rem 0 0;
      white-space: pre-wrap;
      word-break: break-word;
    }

    .flags { display: flex; flex-wrap: wrap; gap: 0.35rem; margin-top: 0.5rem; }
    .flag {
      font-size: 0.75rem;
      padding: 0.2rem 0.5rem;
      border-radius: 6px;
      background: var(--surface);
      border: 1px solid var(--border);
      color: var(--muted);
    }
    .flag.on { background: var(--accent); color: #fff; border-color: transparent; font-weight: 600; }
    .flag.alert { background: var(--danger); color: #fff; border-color: transparent; font-weight: 600; }
  </style>
</head>
<body>
  <header>
    <div class="brand">
      <span>🤖 Arduino MKR1000 → Cozmo</span>
      <small>Full Function Web Tester (WiFi101 + USB Bridge)</small>
    </div>
    <div class="status-bar">
      <span class="pill"><span id="dot-usb" class="dot"></span><span id="lbl-usb">MKR USB: --</span></span>
      <span class="pill"><span id="dot-cozmo" class="dot"></span><span id="lbl-cozmo">Cozmo: OFFLINE</span></span>
      <span class="pill" id="lbl-batt">🔋 -- V</span>
      <span class="pill" id="lbl-cubes">🧊 0 Cubes</span>
      <span class="pill" id="pill-carry" hidden style="background:var(--ok);color:#fff;border-color:transparent;">🦾 Carrying: --</span>
      <button type="button" class="btn sm" onclick="openWifiSetup()" title="Set & save Cozmo Wi-Fi name and password to MKR1000 Flash">📶 Wi-Fi Setup</button>
      <button type="button" class="btn danger sm" onclick="emergencyStop()">⏹ STOP ALL</button>
    </div>
  </header>

  <main>
    <!-- Left column: Cozmo On-Board Camera + Overhead USB Camera + Telemetry -->
    <section class="card">
      <div class="card-hd">
        <span>🤖 Cozmo On-Board Camera <small id="lbl-cozmo-fps" style="color:var(--muted);font-weight:500;">(0 fps)</small></span>
        <div class="row">
          <button type="button" class="btn sm ok" onclick="sendCmd('CAM 1')">Cam ON</button>
          <button type="button" class="btn sm" onclick="sendCmd('CAM 0')">Cam OFF</button>
          <button type="button" class="btn sm primary" id="btn-overlay" onclick="toggleOverlay()">AI Box: ON</button>
        </div>
      </div>
      <div class="cam-wrap" style="aspect-ratio:4/3;">
        <img id="cozmo-cam-img" src="/api/cozmo_cam.mjpg" alt="Cozmo on-board 320x240 camera with live Cube and Charger recognition">
      </div>
      <div id="vision-strip" style="padding:0.45rem 0.7rem;border-top:1px solid var(--border);background:var(--surface2);font-size:0.78rem;display:flex;flex-wrap:wrap;gap:0.4rem;align-items:center;">
        <span style="color:var(--muted);">Vision: waiting for Cozmo camera...</span>
      </div>
      <div class="card-hd" style="border-top:1px solid var(--border);">
        <span>📷 Overhead USB Camera</span>
        <div class="row">
          <select id="cam-select" aria-label="USB Camera Index" onchange="switchCam(this.value)" style="padding:0.2rem 0.4rem;border-radius:6px;background:var(--surface2);border:1px solid var(--border);font-size:0.8rem;">
            <option value="0" selected>Cam 0 (USB)</option>
            <option value="1">Cam 1</option>
          </select>
          <button type="button" class="btn sm" id="btn-cam-toggle" onclick="toggleCam()">Pause</button>
        </div>
      </div>
      <div class="cam-wrap">
        <img id="cam-img" src="/api/cam.mjpg" alt="Live USB Camera view of Cozmo and Light Cubes">
      </div>
      <div class="card-bd">
        <div class="metrics">
          <div class="metric"><div class="k">Head Angle</div><div class="v" id="m-head">--°</div></div>
          <div class="metric"><div class="k">Lift Height</div><div class="v" id="m-lift">-- mm</div></div>
          <div class="metric"><div class="k">Wi-Fi RSSI</div><div class="v" id="m-rssi">-- dBm</div></div>
          <div class="metric"><div class="k">Pose (X, Y)</div><div class="v" id="m-pose">0, 0</div></div>
          <div class="metric"><div class="k">Heading</div><div class="v" id="m-yaw">0°</div></div>
          <div class="metric"><div class="k">RX / InFlight</div><div class="v" id="m-rx">0 / 0</div></div>
        </div>
        <div class="flags" id="status-flags">
          <span class="flag" id="f-charger">On Charger</span>
          <span class="flag" id="f-charging">Charging</span>
          <span class="flag" id="f-moving">Moving</span>
          <span class="flag" id="f-carrying">Carrying Cube</span>
          <span class="flag" id="f-picked">Picked Up</span>
          <span class="flag" id="f-cliff">Cliff</span>
          <span class="flag" id="f-pathing">Pathing</span>
          <span class="flag" id="f-btn">Button: 0</span>
        </div>
      </div>
    </section>

    <!-- Right column: 5-Tab Full Control & Test Suite -->
    <section class="card">
      <div class="tablist" role="tablist" aria-label="Cozmo MKR1000 Test Sections">
        <button type="button" role="tab" id="tab-auto" aria-selected="true">🧪 Full Auto Test</button>
        <button type="button" role="tab" id="tab-vision" aria-selected="false">🎯 Vision &amp; Charger</button>
        <button type="button" role="tab" id="tab-drive" aria-selected="false">🎮 Drive &amp; Motors</button>
        <button type="button" role="tab" id="tab-oled" aria-selected="false">😊 OLED &amp; Audio</button>
        <button type="button" role="tab" id="tab-leds" aria-selected="false">💡 LEDs &amp; 3 Cubes</button>
        <button type="button" role="tab" id="tab-diag" aria-selected="false">📊 Sensors &amp; Serial</button>
      </div>

      <!-- TAB 1: FULL AUTO TEST SUITE -->
      <div role="tabpanel" aria-labelledby="tab-auto">
        <div class="panel-body">
          <div class="row" style="justify-content:space-between;">
            <div>
              <strong>One-Click Full Cozmo Verification on Arduino MKR1000</strong>
              <div style="font-size:0.82rem;color:var(--muted);">Exercises every MKR1000-supported Cozmo subsystem and verifies live telemetry + cube responses.</div>
            </div>
            <div class="row">
              <label style="font-size:0.82rem;display:inline-flex;align-items:center;gap:0.35rem;">
                <input type="checkbox" id="chk-include-wheels"> Include wheel drive (off charger only)
              </label>
              <button type="button" class="btn primary" id="btn-run-all" onclick="runFullTestSuite()">▶ Run All Tests</button>
            </div>
          </div>

          <div class="test-list" id="test-list">
            <div class="test-item" data-step="link"><span>1. MKR1000 Wi-Fi (19.6.1) + Cozmo UDP Session &amp; Telemetry</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="head"><span>2. Head Tilt Motor (-15° → +35° → +15°)</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="lift"><span>3. Lift Arm Motor (34 mm → 88 mm → 34 mm)</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="oled"><span>4. 128×32 OLED Display (Faces + Multi-line Text)</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="leds"><span>5. Backpack RGB LEDs (Red / Blue / Wave / Police) + IR Headlight</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="audio"><span>6. Speaker Audio (100% Volume, Beep, Chirp, &quot;Hello!&quot; Voice)</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="cubes"><span>7. Light Cubes BLE Discovery, Connect &amp; Independent RGB + Spin</span><span class="badge pending">Pending</span></div>
            <div class="test-item" data-step="wheels"><span>8. Wheel Motors &amp; Cliff Auto-Stop (Skipped if on charger)</span><span class="badge pending">Pending</span></div>
          </div>

          <div class="row" style="margin-top:0.9rem;">
            <button type="button" class="btn sm" onclick="sendCmd('TEST')">Run On-Board MKR TEST</button>
            <button type="button" class="btn sm" onclick="sendCmd('CUBES')">Run On-Board MKR CUBES</button>
            <button type="button" class="btn sm" onclick="sendCmd('MOVE')">Run On-Board MKR MOVE</button>
            <button type="button" class="btn sm" onclick="sendCmd('CONNECT')">Reconnect Cozmo</button>
          </div>
        </div>
      </div>

      <!-- TAB 2: VISION, CUBES & AUTONOMOUS CHARGER -->
      <div role="tabpanel" aria-labelledby="tab-vision" hidden="until-found">
        <div class="panel-body">
          <!-- LIVE CUBE CARRY DETECTOR & PICKUP -->
          <div class="subcard" style="margin-bottom:0.85rem;">
            <h3>🧊 Cube Pickup &amp; Carry Detection (Which Cube is Carried?)</h3>
            <div id="carry-banner" style="padding:0.65rem 0.8rem;border-radius:8px;background:var(--surface);border:2px solid var(--border);margin-bottom:0.7rem;font-size:0.86rem;">
              <div class="row" style="justify-content:space-between;align-items:center;">
                <strong id="carry-title">⚪ Not Carrying Any Cube</strong>
                <span class="badge pending" id="carry-badge">Empty</span>
              </div>
              <div id="carry-cube-info" style="font-size:0.82rem;margin-top:0.25rem;font-weight:600;"></div>
              <div id="carry-detail" style="color:var(--muted);font-size:0.78rem;margin-top:0.2rem;">Lift is empty. Click <strong>Pick Up &amp; Carry Cube</strong> or lift a cube and click <strong>Verify Carry Now</strong>.</div>
            </div>
            <div class="row">
              <select id="sel-pickup-cube" aria-label="Target Cube to Pick Up" style="padding:0.42rem 0.55rem;border-radius:8px;border:1px solid var(--border);background:var(--surface);color:var(--text);font-size:0.84rem;font-weight:600;">
                <option value="0" selected>Any Visible Cube</option>
                <option value="1">Cube 1 (Paperclip)</option>
                <option value="2">Cube 2 (Lamp)</option>
                <option value="3">Cube 3 (Deli Slicer)</option>
              </select>
              <button type="button" class="btn primary" onclick="startPickupCube()">🦾 Pick Up &amp; Carry Cube</button>
              <button type="button" class="btn ok" onclick="startMission('verify_carry')">🔎 Verify Carry Now</button>
              <button type="button" class="btn" onclick="startMission('putdown_cube')">📦 Put Down Cube</button>
            </div>
            <div class="row" style="margin-top:0.55rem;">
              <button type="button" class="btn primary" style="background:#7c3aed;border-color:#7c3aed;" onclick="startFullDeliveryDemo()">🎬 Full Demo: Leave → Pick Cube → Right → Fwd → Drop → Dock</button>
            </div>
          </div>

          <div class="subcard" style="margin-bottom:0.85rem;">
            <h3>Autonomous Charger Control (via Arduino MKR1000)</h3>
            <div class="row">
              <button type="button" class="btn primary" onclick="startMission('go_to_charger')">🔋 Search &amp; Go To Charger</button>
              <button type="button" class="btn" onclick="startMission('search_charger')">🔍 Search for Charger Only</button>
              <button type="button" class="btn ok" onclick="startMission('leave_charger')">🚀 Force Leave Charger</button>
              <button type="button" class="btn danger" onclick="abortMission()">⏹ Abort</button>
            </div>
            <div id="mission-box" style="margin-top:0.7rem;padding:0.6rem 0.75rem;border-radius:8px;background:var(--surface);border:1px solid var(--border);font-size:0.84rem;">
              <strong>Mission Status:</strong> <span id="mission-phase">Idle</span>
              <div id="mission-detail" style="color:var(--muted);font-size:0.8rem;margin-top:0.2rem;">Ready. Place Cozmo within ~45 cm of the charger or cubes for best QR recognition.</div>
            </div>
          </div>

          <div class="grid2">
            <div class="subcard">
              <h3>Live Detected Light Cubes (QR Markers)</h3>
              <div id="vision-cubes-list" style="font-size:0.84rem;color:var(--muted);">No Light Cubes currently visible in Cozmo's camera.</div>
            </div>
            <div class="subcard">
              <h3>Live Detected Charger Home Marker</h3>
              <div id="vision-charger-box" style="font-size:0.84rem;color:var(--muted);">Charger Home marker not currently visible.</div>
            </div>
          </div>
        </div>
      </div>

      <!-- TAB 3: DRIVE & MOTORS -->
      <div role="tabpanel" aria-labelledby="tab-drive" hidden="until-found">
        <div class="panel-body">
          <div id="charger-warn" hidden style="margin-bottom:0.75rem;padding:0.55rem 0.75rem;border-radius:8px;background:var(--warn);color:#fff;font-size:0.84rem;font-weight:600;display:flex;align-items:center;justify-content:space-between;gap:0.5rem;">
            <span>⚠️ Cozmo is ON his charger (black lip trips cliff stop). Click Force Leave Charger to drive off!</span>
            <button type="button" class="btn sm" style="background:#fff;color:#111;border:0;" onclick="startMission('leave_charger')">🚀 Force Leave Charger</button>
          </div>
          <div class="grid2">
            <div class="subcard">
              <h3>Direct Wheel Drive (Hold or WASD)</h3>
              <label style="font-size:0.82rem;">Speed: <strong id="lbl-spd">110</strong> mm/s
                <input type="range" id="rng-spd" min="40" max="200" step="5" value="110" oninput="document.getElementById('lbl-spd').textContent=this.value">
              </label>
              <div class="dpad">
                <div></div>
                <button type="button" class="btn primary" onpointerdown="startDrive(1,1)" onpointerup="releaseDrive()" onpointercancel="releaseDrive()" onpointerleave="releaseDrive()">▲</button>
                <div></div>
                <button type="button" class="btn primary" onpointerdown="startDrive(-0.85,0.85)" onpointerup="releaseDrive()" onpointercancel="releaseDrive()" onpointerleave="releaseDrive()">◀</button>
                <button type="button" class="btn danger" onclick="stopDrive(true)">■</button>
                <button type="button" class="btn primary" onpointerdown="startDrive(0.85,-0.85)" onpointerup="releaseDrive()" onpointercancel="releaseDrive()" onpointerleave="releaseDrive()">▶</button>
                <div></div>
                <button type="button" class="btn primary" onpointerdown="startDrive(-1,-1)" onpointerup="releaseDrive()" onpointercancel="releaseDrive()" onpointerleave="releaseDrive()">▼</button>
                <div></div>
              </div>
              <div class="row" style="justify-content:center;margin-bottom:0.5rem;">
                <button type="button" class="btn sm" onclick="sendCmd('W')">Step Fwd</button>
                <button type="button" class="btn sm" onclick="sendCmd('S')">Step Back</button>
                <button type="button" class="btn sm" onclick="sendCmd('A')">Step Left</button>
                <button type="button" class="btn sm" onclick="sendCmd('D')">Step Right</button>
              </div>
              <div class="row" style="justify-content:center;">
                <button type="button" class="btn sm" onclick="sendCmd('CLIFF 1')">Cliff Stop ON</button>
                <button type="button" class="btn sm" onclick="sendCmd('CLIFF 0')">Cliff Stop OFF</button>
                <button type="button" class="btn sm" onclick="sendCmd('ORIGIN')">Reset Origin</button>
              </div>
            </div>

            <div class="subcard">
              <h3>Head &amp; Lift Precision Control</h3>
              <label style="font-size:0.82rem;">Lift Height: <strong id="lbl-lift-in">34</strong> mm
                <input type="range" id="rng-lift" min="32" max="92" step="1" value="34"
                  oninput="document.getElementById('lbl-lift-in').textContent=this.value"
                  onchange="sendCmd('LIFT ' + this.value)">
              </label>
              <div class="row" style="margin:0.35rem 0 0.85rem;">
                <button type="button" class="btn sm" onclick="setSlider('rng-lift','lbl-lift-in',32,'LIFT 32')">Down (32mm)</button>
                <button type="button" class="btn sm" onclick="setSlider('rng-lift','lbl-lift-in',62,'LIFT 62')">Mid (62mm)</button>
                <button type="button" class="btn sm" onclick="setSlider('rng-lift','lbl-lift-in',90,'LIFT 90')">Carry (90mm)</button>
              </div>

              <label style="font-size:0.82rem;">Head Angle: <strong id="lbl-head-in">15</strong>°
                <input type="range" id="rng-head" min="-24" max="43" step="1" value="15"
                  oninput="document.getElementById('lbl-head-in').textContent=this.value"
                  onchange="sendCmd('HEAD ' + this.value)">
              </label>
              <div class="row" style="margin-top:0.35rem;">
                <button type="button" class="btn sm" onclick="setSlider('rng-head','lbl-head-in',-20,'HEAD -20')">Look Down</button>
                <button type="button" class="btn sm" onclick="setSlider('rng-head','lbl-head-in',5,'HEAD 5')">Level</button>
                <button type="button" class="btn sm" onclick="setSlider('rng-head','lbl-head-in',38,'HEAD 38')">Look Up</button>
              </div>

              <h3 style="margin-top:0.95rem;">Hardware Path Tracking</h3>
              <div class="row">
                <input type="number" id="in-dist" value="100" style="width:82px;" aria-label="Distance mm">
                <button type="button" class="btn sm" onclick="sendCmd('DIST ' + document.getElementById('in-dist').value + ' 95')">Drive mm</button>
                <input type="number" id="in-turn" value="90" style="width:74px;" aria-label="Turn degrees">
                <button type="button" class="btn sm" onclick="sendCmd('TURN ' + document.getElementById('in-turn').value + ' 2.0')">Turn deg</button>
              </div>
            </div>
          </div>
        </div>
      </div>

      <!-- TAB 3: OLED & AUDIO -->
      <div role="tabpanel" aria-labelledby="tab-oled" hidden="until-found">
        <div class="panel-body">
          <div class="grid2">
            <div class="subcard">
              <h3>128×32 OLED Expressions (13 Built-In)</h3>
              <div class="grid3">
                <button type="button" class="btn sm" onclick="sendCmd('FACE NEUTRAL')">😐 Neutral</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE HAPPY')">😊 Happy</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE ANGRY')">😠 Angry</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE SAD')">😢 Sad</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE SURPRISED')">😮 Surprised</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE HEARTS')">😍 Hearts</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE BLINK')">😑 Blink</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE WINK')">😉 Wink</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE SLEEP')">😴 Sleep</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE LOOK_LEFT')">👀 Left</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE LOOK_RIGHT')">👀 Right</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE LOOK_UP')">🙄 Up</button>
                <button type="button" class="btn sm" onclick="sendCmd('FACE QUESTION')">❓ Question</button>
                <button type="button" class="btn sm danger" onclick="sendCmd('CLEAR')">Clear</button>
              </div>
              <h3 style="margin-top:0.85rem;">Custom OLED Text (use | for 2nd line)</h3>
              <div class="row">
                <input type="text" id="in-oled-text" value="MKR1000|ONLINE" style="flex:1;" aria-label="OLED message text">
                <button type="button" class="btn primary sm" onclick="sendCmd('TEXT ' + document.getElementById('in-oled-text').value)">Display</button>
              </div>
            </div>

            <div class="subcard">
              <h3>Speaker Audio &amp; Volume</h3>
              <label style="font-size:0.82rem;">Volume: <strong id="lbl-vol">100</strong>%
                <input type="range" id="rng-vol" min="0" max="100" step="5" value="100"
                  oninput="document.getElementById('lbl-vol').textContent=this.value"
                  onchange="sendCmd('VOL ' + this.value)">
              </label>
              <div class="row" style="margin-top:0.6rem;">
                <button type="button" class="btn ok" onclick="sendCmd('HELLO')">🗣️ &quot;Hello!&quot; Voice</button>
                <button type="button" class="btn" onclick="sendCmd('BEEP')">🔔 Beep</button>
                <button type="button" class="btn" onclick="sendCmd('CHIRP 500 1500 220')">🐦 Happy Chirp</button>
                <button type="button" class="btn" onclick="sendCmd('CHIRP 1200 350 300')">📉 Sad Chirp</button>
                <button type="button" class="btn warn" onclick="sendCmd('CHIRP 700 1600 450')">🚨 Siren</button>
              </div>
              <h3 style="margin-top:0.9rem;">Custom Tone Generator</h3>
              <div class="row">
                <input type="number" id="in-hz" value="880" min="150" max="3500" style="width:85px;" aria-label="Frequency Hz">
                <span style="font-size:0.8rem;color:var(--muted);">Hz</span>
                <input type="number" id="in-ms" value="250" min="50" max="1200" style="width:80px;" aria-label="Duration ms">
                <span style="font-size:0.8rem;color:var(--muted);">ms</span>
                <button type="button" class="btn primary sm" onclick="sendCmd('TONE ' + document.getElementById('in-hz').value + ' ' + document.getElementById('in-ms').value)">Play Tone</button>
              </div>
            </div>
          </div>
        </div>
      </div>

      <!-- TAB 4: LEDS & LIGHT CUBES -->
      <div role="tabpanel" aria-labelledby="tab-leds" hidden="until-found">
        <div class="panel-body">
          <div class="grid2">
            <div class="subcard">
              <h3>Backpack RGB LEDs &amp; Headlight</h3>
              <div class="row">
                <input type="color" id="in-bp-color" value="#00ff66" aria-label="Backpack RGB color" onchange="sendBackpackHex(this.value)">
                <button type="button" class="btn sm" onclick="sendCmd('LED_RGB 255 0 0')">Red</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_RGB 0 255 0')">Green</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_RGB 0 80 255')">Blue</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_RGB 255 0 220')">Purple</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_RGB 255 180 0')">Amber</button>
              </div>
              <div class="row" style="margin-top:0.55rem;">
                <button type="button" class="btn sm" onclick="sendCmd('LED_MODE PULSE 0 220 255')">Pulse</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_MODE BLINK 255 160 0')">Blink</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_MODE WAVE 0 255 140')">Wave</button>
                <button type="button" class="btn sm primary" onclick="sendCmd('LED_MODE POLICE')">🚨 Police</button>
                <button type="button" class="btn sm" onclick="sendCmd('LED_MODE OFF')">Off</button>
              </div>
              <h3 style="margin-top:0.9rem;">Front IR Headlight</h3>
              <div class="row">
                <button type="button" class="btn sm ok" onclick="sendCmd('HEADLIGHT 1')">Headlight ON</button>
                <button type="button" class="btn sm" onclick="sendCmd('HEADLIGHT 0')">Headlight OFF</button>
              </div>
            </div>

            <div class="subcard">
              <h3>Light Cubes (BLE Multi-Cube)</h3>
              <div class="row">
                <button type="button" class="btn sm primary" onclick="sendCmd('CUBE_SCAN 1')">Scan BLE</button>
                <button type="button" class="btn sm ok" onclick="sendCmd('CUBE_CONNECT_ALL')">Connect All</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBES')">🌈 Rainbow All</button>
                <button type="button" class="btn sm danger" onclick="sendCmd('CUBE_DISCONNECT_ALL')">Disconnect All</button>
              </div>
              <div id="cubes-container" style="margin-top:0.5rem;font-size:0.84rem;color:var(--muted);">
                Click <strong>Scan BLE</strong> or <strong>Connect All</strong> to discover nearby Light Cubes.
              </div>
            </div>
          </div>
        </div>
      </div>

      <!-- TAB 5: SENSORS & SERIAL -->
      <div role="tabpanel" aria-labelledby="tab-diag" hidden="until-found">
        <div class="panel-body">
          <div class="grid2">
            <div class="subcard">
              <h3>Live IMU &amp; Cliff Sensors</h3>
              <div style="font-size:0.84rem;font-variant-numeric:tabular-nums;" id="imu-box">
                Waiting for telemetry...
              </div>
              <h3 style="margin-top:0.85rem;">MKR1000 Cozmo Wi-Fi (Saved Permanently in Flash)</h3>
              <div id="wifi-flash-status" style="font-size:0.78rem;color:var(--muted);margin-bottom:0.45rem;">
                Saved credentials survive MKR1000 power-off and auto-connect on next boot.
              </div>
              <div class="row" style="margin-bottom:0.45rem;">
                <input type="text" id="in-ssid" placeholder="Cozmo Wi-Fi Name (e.g. Cozmo_1054D8)" style="flex:1;min-width:160px;" aria-label="Cozmo SSID">
                <input type="password" id="in-pass" placeholder="Cozmo Wi-Fi Password" style="flex:1;min-width:160px;" aria-label="Cozmo Password">
                <button type="button" class="btn sm" onclick="togglePassVisibility()" id="btn-show-pass" title="Show or hide password">👁</button>
              </div>
              <div class="row">
                <button type="button" class="btn sm ok" onclick="saveWifiPermanent()">💾 Save to MKR Flash &amp; Connect</button>
                <button type="button" class="btn sm" onclick="sendCmd('SCAN')">Scan</button>
                <button type="button" class="btn sm danger" onclick="clearSavedWifi()">Reset Default</button>
              </div>
            </div>

            <div class="subcard">
              <h3>MKR1000 Live Serial Console</h3>
              <div class="row">
                <input type="text" id="in-raw" placeholder="Type command (e.g. STATUS, HELP, HELLO)" style="flex:1;" onkeydown="if(event.key==='Enter')sendRaw()">
                <button type="button" class="btn sm primary" onclick="sendRaw()">Send</button>
              </div>
              <pre class="console" id="serial-log"></pre>
            </div>
          </div>
        </div>
      </div>
    </section>
  </main>

  <script>
    const tabs = [...document.querySelectorAll('[role="tab"]')];
    const panels = [...document.querySelectorAll('[role="tabpanel"]')];

    function selectTab(tab) {
      tabs.forEach((t, i) => {
        const active = t === tab;
        t.setAttribute('aria-selected', String(active));
        if (active) {
          panels[i].hidden = false;
          t.scrollIntoView({ block: 'nearest', inline: 'nearest' });
        } else {
          panels[i].hidden = 'until-found';
        }
      });
    }

    tabs.forEach((tab, idx) => {
      tab.addEventListener('click', () => selectTab(tab));
      tab.addEventListener('keydown', (e) => {
        let next = null;
        if (e.key === 'ArrowRight') next = tabs[(idx + 1) % tabs.length];
        else if (e.key === 'ArrowLeft') next = tabs[(idx - 1 + tabs.length) % tabs.length];
        else if (e.key === 'Home') next = tabs[0];
        else if (e.key === 'End') next = tabs[tabs.length - 1];
        if (next) {
          e.preventDefault();
          next.focus();
          selectTab(next);
        }
      });
    });

    panels.forEach((panel, idx) => {
      panel.addEventListener('beforematch', () => selectTab(tabs[idx]));
    });

    let latestState = null;
    let driveTimer = null;
    let driveStartedAt = 0;
    let releaseTimer = null;
    let camRunning = true;
    let overlayOn = true;

    async function emergencyStop() {
      stopDrive(false);
      await fetch('/api/mission/abort', { method: 'POST' }).catch(() => {});
      await sendCmd('STOP');
    }

    async function startMission(name, params = {}) {
      try {
        const res = await fetch('/api/mission/start', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ name, params })
        });
        const d = await res.json();
        if (!d.ok) {
          document.getElementById('mission-phase').textContent = 'Cannot start';
          document.getElementById('mission-detail').textContent = d.message || 'Error';
        }
      } catch (e) { console.error(e); }
    }

    function startPickupCube() {
      const cid = Number(document.getElementById('sel-pickup-cube').value || 0);
      startMission('pickup_cube', { cubeId: cid });
    }

    function startFullDeliveryDemo() {
      const cid = Number(document.getElementById('sel-pickup-cube').value || 0);
      startMission('full_cube_delivery', { cubeId: cid });
    }

    function openWifiSetup() {
      selectTab(document.getElementById('tab-diag'));
      setTimeout(() => document.getElementById('in-ssid').focus(), 100);
    }

    function togglePassVisibility() {
      const el = document.getElementById('in-pass');
      el.type = el.type === 'password' ? 'text' : 'password';
    }

    async function saveWifiPermanent() {
      const s = document.getElementById('in-ssid').value.trim();
      const p = document.getElementById('in-pass').value.trim();
      if (!s || !p) {
        document.getElementById('wifi-flash-status').textContent = '⚠️ Please enter both Cozmo Wi-Fi Name (SSID) and Password.';
        return;
      }
      document.getElementById('wifi-flash-status').textContent = `💾 Saving "${s}" to MKR1000 Flash & connecting...`;
      await sendCmd(`WIFI_SAVE ${s}|${p}`);
    }

    async function clearSavedWifi() {
      document.getElementById('wifi-flash-status').textContent = 'Resetting saved Flash Wi-Fi to built-in default...';
      await sendCmd('CLEAR_WIFI');
    }

    async function abortMission() {
      await fetch('/api/mission/abort', { method: 'POST' }).catch(() => {});
    }

    async function toggleOverlay() {
      overlayOn = !overlayOn;
      document.getElementById('btn-overlay').textContent = overlayOn ? 'AI Box: ON' : 'AI Box: OFF';
      await fetch('/api/vision/overlay', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ enabled: overlayOn })
      }).catch(() => {});
    }

    async function sendCmd(cmd) {
      try {
        await fetch('/api/cmd', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ cmd })
        });
      } catch (e) {
        console.error(e);
      }
    }

    function sendRaw() {
      const el = document.getElementById('in-raw');
      if (el.value.trim()) {
        sendCmd(el.value.trim());
        el.value = '';
      }
    }

    function applyWifi() {
      const s = document.getElementById('in-ssid').value.trim();
      const p = document.getElementById('in-pass').value.trim();
      if (s) sendCmd('SSID ' + s);
      if (p) sendCmd('PASS ' + p);
      setTimeout(() => sendCmd('CONNECT'), 200);
    }

    function setSlider(id, lblId, val, cmd) {
      document.getElementById(id).value = val;
      document.getElementById(lblId).textContent = val;
      sendCmd(cmd);
    }

    function hexToRgb(hex) {
      const n = parseInt(hex.slice(1), 16);
      return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
    }

    function sendBackpackHex(hex) {
      const [r, g, b] = hexToRgb(hex);
      sendCmd(`LED_RGB ${r} ${g} ${b}`);
    }

    function startDrive(lFactor, rFactor) {
      if (releaseTimer) { clearTimeout(releaseTimer); releaseTimer = null; }
      stopDrive(false);
      driveStartedAt = Date.now();
      const spd = Number(document.getElementById('rng-spd').value || 110);
      const l = Math.round(spd * lFactor);
      const r = Math.round(spd * rFactor);
      sendCmd(`DRIVE ${l} ${r}`);
      driveTimer = setInterval(() => sendCmd(`DRIVE ${l} ${r}`), 300);
    }

    function releaseDrive() {
      if (!driveTimer) return;
      const heldMs = Date.now() - driveStartedAt;
      const minPulse = 320;
      if (heldMs < minPulse) {
        clearInterval(driveTimer);
        driveTimer = null;
        releaseTimer = setTimeout(() => { releaseTimer = null; sendCmd('STOP'); }, minPulse - heldMs);
      } else {
        stopDrive(true);
      }
    }

    function stopDrive(sendStop = true) {
      if (releaseTimer) { clearTimeout(releaseTimer); releaseTimer = null; }
      if (driveTimer) {
        clearInterval(driveTimer);
        driveTimer = null;
      }
      if (sendStop) sendCmd('STOP');
    }

    window.addEventListener('keydown', (e) => {
      if (['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement.tagName)) return;
      if (e.repeat) return;
      const k = e.key.toLowerCase();
      if (k === 'w') startDrive(1, 1);
      else if (k === 's') startDrive(-1, -1);
      else if (k === 'a') startDrive(-0.8, 0.8);
      else if (k === 'd') startDrive(0.8, -0.8);
      else if (k === ' ') { e.preventDefault(); stopDrive(true); }
    });
    window.addEventListener('keyup', (e) => {
      if (['INPUT', 'TEXTAREA', 'SELECT'].includes(document.activeElement.tagName)) return;
      if (['w', 'a', 's', 'd'].includes(e.key.toLowerCase())) stopDrive(true);
    });

    async function switchCam(idx) {
      await fetch(`/api/cam/config?index=${encodeURIComponent(idx)}&enabled=${camRunning ? 1 : 0}`, { method: 'POST' });
      if (camRunning) {
        document.getElementById('cam-img').src = '/api/cam.mjpg?t=' + Date.now();
      }
    }

    async function toggleCam() {
      camRunning = !camRunning;
      const idx = document.getElementById('cam-select').value;
      document.getElementById('btn-cam-toggle').textContent = camRunning ? 'Pause' : 'Resume';
      await fetch(`/api/cam/config?index=${encodeURIComponent(idx)}&enabled=${camRunning ? 1 : 0}`, { method: 'POST' });
      document.getElementById('cam-img').src = camRunning ? ('/api/cam.mjpg?t=' + Date.now()) : '';
    }

    const cubeTypeNames = { 1: 'Cube 1 (Paperclip)', 2: 'Cube 2 (Lamp)', 3: 'Cube 3 (Deli Slicer)', 13: 'Charger' };
    let lastCubesJson = '';

    function renderCubes(cubes) {
      const key = JSON.stringify(cubes);
      if (key === lastCubesJson) return;
      lastCubesJson = key;
      const box = document.getElementById('cubes-container');
      if (!cubes || cubes.length === 0) {
        box.innerHTML = 'No Light Cubes discovered yet. Click <strong>Scan BLE</strong> or <strong>Connect All</strong>.';
        return;
      }
      box.innerHTML = cubes.map(c => {
        const name = cubeTypeNames[c.type] || `Type ${c.type}`;
        const status = c.conn ? '<span class="badge pass">Connected</span>' : '<span class="badge pending">Available</span>';
        const batt = c.batt === 2 ? 'OK' : (c.batt === 1 ? 'LOW' : '?');
        return `
          <div class="cube-card">
            <div class="row" style="justify-content:space-between;">
              <strong>Slot ${c.slot}: ${name}</strong>
              ${status}
            </div>
            <div style="font-size:0.76rem;color:var(--muted);margin:0.25rem 0 0.45rem;">
              ID: ${c.id} · Batt: ${batt} · Taps: ${c.taps} · Moving: ${c.moving ? 'YES' : 'no'} · Axis: ${c.axis}
            </div>
            <div class="row">
              ${c.conn ? `
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_COLOR ${c.slot} 255 0 0')">Red</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_COLOR ${c.slot} 0 255 0')">Green</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_COLOR ${c.slot} 0 80 255')">Blue</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_COLOR ${c.slot} 255 0 220')">Purple</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_MODE ${c.slot} SPIN 0 200 255')">Spin</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_MODE ${c.slot} PULSE 255 180 0')">Pulse</button>
                <button type="button" class="btn sm" onclick="sendCmd('CUBE_MODE ${c.slot} OFF')">Off</button>
              ` : `<button type="button" class="btn sm primary" onclick="sendCmd('CUBE_CONNECT ${c.slot}')">Connect Slot ${c.slot}</button>`}
            </div>
          </div>
        `;
      }).join('');
    }

    function setFlag(id, on, alertMode = false) {
      const el = document.getElementById(id);
      el.className = 'flag' + (on ? (alertMode ? ' alert' : ' on') : '');
    }

    async function pollState() {
      try {
        const res = await fetch('/api/state');
        const st = await res.json();
        latestState = st;
        const t = st.telemetry || {};

        document.getElementById('dot-usb').className = 'dot ' + (st.serialConnected ? 'ok' : 'bad');
        document.getElementById('lbl-usb').textContent = st.serialConnected
          ? `MKR USB (${t.fw || 'WINC'})` : 'MKR USB: OFFLINE';

        document.getElementById('dot-cozmo').className = 'dot ' + (t.connected ? 'ok' : (t.wifi ? 'warn' : 'bad'));
        document.getElementById('lbl-cozmo').textContent = t.connected
          ? `Cozmo: ${t.ssid} (${t.ip})` : (t.wifi ? 'Cozmo: Handshaking...' : 'Cozmo: OFFLINE');

        document.getElementById('lbl-batt').textContent = `🔋 ${Number(t.batt || 0).toFixed(2)}V`;
        const connCubes = (t.cubes || []).filter(c => c.conn).length;
        document.getElementById('lbl-cubes').textContent = `🧊 ${connCubes} / ${(t.cubes || []).length} Cubes`;

        document.getElementById('m-head').textContent = `${Number(t.headDeg || 0).toFixed(1)}°`;
        document.getElementById('m-lift').textContent = `${Number(t.liftMm || 0).toFixed(1)} mm`;
        document.getElementById('m-rssi').textContent = `${t.rssi || 0} dBm`;
        document.getElementById('m-pose').textContent = `${Math.round(t.poseX || 0)}, ${Math.round(t.poseY || 0)}`;
        document.getElementById('m-yaw').textContent = `${Math.round(t.poseDeg || 0)}°`;
        document.getElementById('m-rx').textContent = `${t.rx || 0} / ${t.inFlight || 0}`;
        const fps = Number(st.cozmoCamFps || 0).toFixed(1);
        document.getElementById('lbl-cozmo-fps').textContent = t.cam ? `(${fps} fps · ${st.cozmoCamFrames || 0}f)` : '(OFF)';

        setFlag('f-charger', t.charger);
        const cw = document.getElementById('charger-warn');
        cw.hidden = !t.charger;
        cw.style.display = t.charger ? 'flex' : 'none';

        // Update Vision & Mission UI
        const v = st.vision || {};
        const vcubes = v.cubes || [];
        const vch = v.charger || null;
        const vstrip = document.getElementById('vision-strip');
        const pills = [];
        vcubes.forEach(c => {
          pills.push(`<span class="badge pass">🧊 ${c.name}: ${Math.round(c.distMm)}mm (${c.bearingDeg >= 0 ? '+' : ''}${c.bearingDeg}°)</span>`);
        });
        if (vch) {
          pills.push(`<span class="badge running" style="background:#d97706;">🔋 CHARGER HOME: ${Math.round(vch.distMm)}mm (score ${vch.score})</span>`);
        }
        if (pills.length === 0) {
          vstrip.innerHTML = `<span style="color:var(--muted);">Vision (${v.ms || 0} ms): scanning for Cube QR &amp; Charger Home...</span>`;
        } else {
          vstrip.innerHTML = pills.join('') + `<span style="color:var(--muted);margin-left:auto;">${v.ms || 0} ms</span>`;
        }

        const vcList = document.getElementById('vision-cubes-list');
        if (vcubes.length === 0) {
          vcList.innerHTML = 'No Light Cube QR markers currently visible in Cozmo\'s camera.';
        } else {
          vcList.innerHTML = vcubes.map(c =>
            `<div class="cube-card" style="margin-top:0.35rem;"><strong>${c.name}</strong><div style="font-size:0.78rem;color:var(--muted);">Distance: ${c.distMm} mm · Bearing: ${c.bearingDeg >= 0 ? '+' : ''}${c.bearingDeg}° · Pos: (${c.fwdMm}, ${c.leftMm}, ${c.upMm}) mm</div></div>`
          ).join('');
        }

        const vchBox = document.getElementById('vision-charger-box');
        if (!vch) {
          vchBox.innerHTML = 'Charger Home marker not currently visible.<div style="font-size:0.78rem;margin-top:0.35rem;">Tip: Point Cozmo toward the charger\'s front battery sticker (15–45 cm away) or click <strong>Search for Charger</strong>.</div>';
        } else {
          vchBox.innerHTML =
            `<div class="cube-card" style="border-color:var(--warn);"><strong>🔋 Charger Home Detected!</strong>` +
            `<div style="font-size:0.8rem;margin-top:0.25rem;">Distance: <strong>${vch.distMm} mm</strong> · Score: <strong>${vch.score}</strong></div>` +
            `<div style="font-size:0.78rem;color:var(--muted);">Bearing: ${vch.bearingDeg >= 0 ? '+' : ''}${vch.bearingDeg}° · Facing: ${vch.facingDeg}° · Pos: (${vch.fwdMm}, ${vch.leftMm}, ${vch.upMm}) mm</div></div>`;
        }

        const m = st.mission || {};
        document.getElementById('mission-phase').textContent = m.active ? `⏳ ${m.phase}` : (m.phase || 'Idle');
        if (m.detail) document.getElementById('mission-detail').textContent = m.detail;

        // Update Cube Carry Detection Banner & Header Pill
        const carry = st.carry || {};
        const carryBanner = document.getElementById('carry-banner');
        const carryTitle = document.getElementById('carry-title');
        const carryBadge = document.getElementById('carry-badge');
        const carryInfo = document.getElementById('carry-cube-info');
        const carryDetail = document.getElementById('carry-detail');
        const pillCarry = document.getElementById('pill-carry');

        if (carry.carrying) {
          const slotTxt = carry.slot ? ` · BLE Slot ${carry.slot}` : '';
          const fidTxt = carry.factoryId ? ` (${carry.factoryId})` : '';
          carryBanner.style.borderColor = 'var(--ok)';
          carryTitle.textContent = `✅ SUCCESSFULLY CARRYING: ${carry.cubeName || 'Light Cube'}`;
          carryBadge.className = 'badge pass';
          carryBadge.textContent = carry.confidence === 'HIGH' ? 'Verified' : 'Detected';
          carryInfo.textContent = `Cube #${carry.cubeId || '?'}: ${carry.cubeName || 'Unknown'}${slotTxt}${fidTxt}` + (carry.method ? ` · via ${carry.method}` : '');
          carryDetail.textContent = carry.detail || '';
          pillCarry.hidden = false;
          pillCarry.textContent = `🦾 Carrying: ${carry.cubeName || ('Cube ' + (carry.cubeId || '?'))}`;
        } else if ((carry.lastOutcome || '').startsWith('failed')) {
          carryBanner.style.borderColor = 'var(--danger)';
          carryTitle.textContent = '❌ CARRY FAILED — No Cube Picked Up';
          carryBadge.className = 'badge fail';
          carryBadge.textContent = 'Failed';
          carryInfo.textContent = '';
          carryDetail.textContent = carry.detail || 'Cube was not successfully lifted.';
          pillCarry.hidden = true;
        } else {
          carryBanner.style.borderColor = 'var(--border)';
          carryTitle.textContent = '⚪ Not Carrying Any Cube';
          carryBadge.className = 'badge pending';
          carryBadge.textContent = carry.lastOutcome === 'put_down' ? 'Put Down' : 'Empty';
          carryInfo.textContent = '';
          carryDetail.textContent = carry.detail || 'Lift is empty. Click Pick Up & Carry Cube or Verify Carry Now.';
          pillCarry.hidden = true;
        }
        setFlag('f-carrying', Boolean(carry.carrying || t.carrying));

        setFlag('f-charging', t.charging);
        setFlag('f-moving', t.moving);
        setFlag('f-picked', t.pickedUp, true);
        setFlag('f-cliff', t.cliff, true);
        setFlag('f-pathing', t.pathing);
        document.getElementById('f-btn').textContent = `Button: ${t.btnCount || 0}`;
        setFlag('f-btn', t.btn);

        const cr = t.cliffRaw || [0,0,0,0];
        const ac = t.accel || [0,0,0];
        const gy = t.gyro || [0,0,0];
        document.getElementById('imu-box').innerHTML =
          `<div><strong>Cliff IR (FL/FR/BL/BR):</strong> ${cr.join(' · ')}</div>` +
          `<div><strong>Accel (X,Y,Z):</strong> ${ac.join(', ')}</div>` +
          `<div><strong>Gyro (X,Y,Z):</strong> ${gy.join(', ')}</div>` +
          `<div><strong>UDP Retransmits:</strong> ${t.retx || 0} · <strong>Volume:</strong> ${t.vol ?? 100}%</div>`;

        const wfEl = document.getElementById('wifi-flash-status');
        if (t.ssid) {
          const ssidInput = document.getElementById('in-ssid');
          if (!ssidInput.value && document.activeElement !== ssidInput) {
            ssidInput.placeholder = `Current: ${t.ssid}`;
          }
          wfEl.innerHTML = t.wifiSaved
            ? `<span style="color:var(--ok);font-weight:600;">💾 Saved in MKR Flash (survives power-off):</span> <strong>${t.ssid}</strong>`
            : `Active SSID: <strong>${t.ssid}</strong> (built-in default — click <strong>Save to MKR Flash</strong> to persist a new Cozmo).`;
        }

        renderCubes(t.cubes || []);

        const logEl = document.getElementById('serial-log');
        const nextLog = (st.logs || []).join('\n');
        if (logEl.textContent !== nextLog) {
          const atBottom = logEl.scrollTop + logEl.clientHeight >= logEl.scrollHeight - 25;
          logEl.textContent = nextLog;
          if (atBottom) logEl.scrollTop = logEl.scrollHeight;
        }
      } catch (e) {
        console.error(e);
      }
    }

    function setTestBadge(step, cls, text) {
      const el = document.querySelector(`.test-item[data-step="${step}"] .badge`);
      if (el) { el.className = 'badge ' + cls; el.textContent = text; }
    }

    const sleep = (ms) => new Promise(r => setTimeout(r, ms));

    async function runFullTestSuite() {
      const btn = document.getElementById('btn-run-all');
      btn.disabled = true;
      ['link','head','lift','oled','leds','audio','cubes','wheels'].forEach(s => setTestBadge(s, 'pending', 'Pending'));

      try {
        // 1. Link & telemetry
        setTestBadge('link', 'running', 'Running');
        await pollState();
        const t0 = latestState?.telemetry;
        if (!t0?.connected) {
          setTestBadge('link', 'fail', 'Offline');
          return;
        }
        setTestBadge('link', 'pass', `Pass (${t0.batt.toFixed(2)}V)`);

        // 2. Head tilt
        setTestBadge('head', 'running', 'Running');
        await sendCmd('HEAD -15'); await sleep(800);
        await sendCmd('HEAD 35');  await sleep(1300);
        await sendCmd('JSON');     await sleep(250);
        await pollState();
        const headUp = latestState?.telemetry?.headDeg || 0;
        await sendCmd('HEAD 18');  await sleep(500);
        setTestBadge('head', headUp > 10 ? 'pass' : 'fail', headUp > 10 ? `Pass (${headUp.toFixed(0)}°)` : `Check (${headUp.toFixed(0)}°)`);

        // 3. Lift arm
        setTestBadge('lift', 'running', 'Running');
        await sendCmd('LIFT 88'); await sleep(900);
        await pollState();
        const liftHigh = latestState?.telemetry?.liftMm || 0;
        await sendCmd('LIFT 34'); await sleep(800);
        setTestBadge('lift', liftHigh > 65 ? 'pass' : 'fail', liftHigh > 65 ? `Pass (${liftHigh.toFixed(0)}mm)` : `Check (${liftHigh.toFixed(0)}mm)`);

        // 4. OLED display
        setTestBadge('oled', 'running', 'Running');
        await sendCmd('FACE HAPPY'); await sleep(650);
        await sendCmd('FACE HEARTS'); await sleep(650);
        await sendCmd('TEXT MKR1000|WEB TEST'); await sleep(600);
        setTestBadge('oled', 'pass', 'Pass');

        // 5. Backpack LEDs + Headlight
        setTestBadge('leds', 'running', 'Running');
        await sendCmd('HEADLIGHT 1');
        await sendCmd('LED_RGB 255 0 0'); await sleep(450);
        await sendCmd('LED_RGB 0 120 255'); await sleep(450);
        await sendCmd('LED_MODE POLICE'); await sleep(800);
        await sendCmd('LED_RGB 0 255 100');
        setTestBadge('leds', 'pass', 'Pass');

        // 6. Audio
        setTestBadge('audio', 'running', 'Running');
        await sendCmd('VOL 100'); await sleep(150);
        await sendCmd('BEEP'); await sleep(450);
        await sendCmd('CHIRP 550 1450 200'); await sleep(450);
        await sendCmd('HELLO'); await sleep(1600);
        setTestBadge('audio', 'pass', 'Pass');

        // 7. Light Cubes BLE
        setTestBadge('cubes', 'running', 'Running');
        await sendCmd('CUBE_SCAN 1'); await sleep(1800);
        await sendCmd('CUBE_CONNECT_ALL'); await sleep(2200);
        await sendCmd('CUBE_CONNECT_ALL'); await sleep(1000);
        await pollState();
        const cubes = (latestState?.telemetry?.cubes || []).filter(c => c.conn);
        const palette = ['255 0 0', '0 255 0', '0 80 255', '255 0 220'];
        for (let i = 0; i < cubes.length; i++) {
          await sendCmd(`CUBE_COLOR ${cubes[i].slot} ${palette[i % palette.length]}`);
          await sleep(150);
        }
        setTestBadge('cubes', cubes.length > 0 ? 'pass' : 'skip', cubes.length > 0 ? `Pass (${cubes.length} cubes)` : '0 found');

        // 8. Wheels (only if checked AND not on charger)
        const allowWheels = document.getElementById('chk-include-wheels').checked;
        if (!allowWheels || latestState?.telemetry?.charger) {
          setTestBadge('wheels', 'skip', latestState?.telemetry?.charger ? 'On charger' : 'Skipped');
        } else {
          setTestBadge('wheels', 'running', 'Running');
          await sendCmd('CLIFF 1');
          await sendCmd('DRIVE 90 90'); await sleep(500);
          await sendCmd('DRIVE -90 -90'); await sleep(500);
          await sendCmd('STOP');
          setTestBadge('wheels', 'pass', 'Pass');
        }
      } finally {
        btn.disabled = false;
      }
    }

    setInterval(pollState, 600);
    pollState();
  </script>
</body>
</html>
"""


def make_handler(
    bridge: MKRSerialBridge,
    cam: CameraStreamer,
    vision: VisionRecognizer,
    missions: CozmoMissionRunner,
    carry: CubeCarryTracker,
):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send_json(self, obj: dict, status: int = 200) -> None:
            raw = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            parsed = urlparse(self.path)
            if parsed.path == "/":
                raw = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

            if parsed.path == "/api/state":
                st = bridge.get_state()
                st["vision"] = vision.get_result()
                st["mission"] = missions.get_status()
                st["carry"] = carry.get_state()
                self._send_json(st)
                return

            if parsed.path == "/api/cozmo_cam.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last_sent = None
                try:
                    while True:
                        jpg = vision.get_display_jpeg()
                        if jpg and jpg is not last_sent:
                            last_sent = jpg
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                                + jpg
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            if parsed.path == "/api/cam.mjpg":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    while True:
                        jpg = cam.get_frame()
                        if jpg:
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                + str(len(jpg)).encode("ascii")
                                + b"\r\n\r\n"
                                + jpg
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(0.08)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            parsed = urlparse(self.path)
            if parsed.path == "/api/cmd":
                length = int(self.headers.get("Content-Length", "0"))
                body = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    data = json.loads(body.decode("utf-8"))
                    cmd = str(data.get("cmd", ""))
                except Exception:
                    self._send_json({"ok": False, "error": "invalid json"}, 400)
                    return
                ok = bridge.send_cmd(cmd)
                self._send_json({"ok": ok, "cmd": cmd})
                return

            if parsed.path == "/api/mission/start":
                length = int(self.headers.get("Content-Length", "0"))
                body = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    payload = json.loads(body.decode("utf-8"))
                    name = str(payload.get("name", ""))
                    params = payload.get("params") or {}
                except Exception:
                    self._send_json({"ok": False, "message": "invalid json"}, 400)
                    return
                ok, msg = missions.start_mission(name, params)
                self._send_json({"ok": ok, "message": msg})
                return

            if parsed.path == "/api/mission/abort":
                missions.abort()
                self._send_json({"ok": True})
                return

            if parsed.path == "/api/vision/overlay":
                length = int(self.headers.get("Content-Length", "0"))
                body = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    en = bool(json.loads(body.decode("utf-8")).get("enabled", True))
                except Exception:
                    en = True
                vision.set_overlay(en)
                self._send_json({"ok": True, "enabled": en})
                return

            if parsed.path == "/api/cam/config":
                qs = parse_qs(parsed.query)
                if "index" in qs:
                    try:
                        cam.set_camera(int(qs["index"][0]))
                    except ValueError:
                        pass
                if "enabled" in qs:
                    cam.set_enabled(qs["enabled"][0] != "0")
                self._send_json({"ok": True, "index": cam.cam_index, "enabled": cam.enabled})
                return

            self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="Arduino MKR1000 Cozmo Full Function Web Tester")
    parser.add_argument("--port", default="/dev/cu.usbmodem143301", help="MKR1000 serial port")
    parser.add_argument("--http-port", type=int, default=8765, help="Local HTTP server port")
    parser.add_argument("--cam", type=int, default=0, help="Overhead USB camera index")
    args = parser.parse_args()

    bridge = MKRSerialBridge(args.port)
    carry = CubeCarryTracker(bridge)
    bridge.on_telemetry = carry.on_telemetry
    vision = VisionRecognizer(bridge, carry_tracker=carry)
    bridge.on_cozmo_frame = vision.submit_frame
    missions = CozmoMissionRunner(bridge, vision, carry_tracker=carry)

    bridge.start()
    vision.start()

    cam = CameraStreamer(args.cam)
    cam.start()

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), make_handler(bridge, cam, vision, missions, carry))

    def _graceful_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _graceful_shutdown)
    signal.signal(signal.SIGINT, _graceful_shutdown)

    print(
        f"MKR1000 Cozmo Web Tester running at http://127.0.0.1:{args.http_port} "
        f"(Vision: {'OK' if vision.available else vision.error})",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        missions.abort()
        vision.stop()
        cam.stop()
        bridge.stop()
        server.server_close()


if __name__ == "__main__":
    main()
