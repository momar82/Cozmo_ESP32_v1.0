#!/usr/bin/env python3
"""
cozmo_vision_missions.py

Real-time Light Cube (1/2/3) & Charger Home marker recognition using PyCozmo's
calibrated detectors, plus autonomous Charger missions (Force Leave Charger,
Search for Charger, and Search & Go To Charger / Auto-Dock) executed over the
Arduino MKR1000 USB-Serial bridge.
"""

from __future__ import annotations

import importlib.machinery
import importlib.util
import io
import math
import os
import sys
import threading
import time
import types
from typing import Any

import cv2
import numpy as np
from PIL import Image


def _load_pycozmo_vision():
    """Load PyCozmo camera, marker_detection, and charger_detection without requiring flatbuffers."""
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.abspath(os.path.join(here, "..", "..", "reference-sdks", "pycozmo-master-2", "pycozmo")),
        os.path.abspath(os.path.join(here, "..", "reference-sdks", "pycozmo-master-2", "pycozmo")),
    ]
    spec_installed = importlib.util.find_spec("pycozmo")
    if spec_installed and spec_installed.submodule_search_locations:
        candidates.extend(list(spec_installed.submodule_search_locations))

    pycozmo_dir = next((p for p in candidates if os.path.isdir(p) and os.path.isfile(os.path.join(p, "marker_detection.py"))), None)
    if not pycozmo_dir:
        raise FileNotFoundError(
            "PyCozmo vision modules not found. Install pycozmo (`pip install pycozmo`) or place pycozmo/ nearby."
        )

    pkg = sys.modules.get("pycozmo")
    if pkg is None:
        init_py = os.path.join(pycozmo_dir, "__init__.py")
        loader = importlib.machinery.SourceFileLoader("pycozmo", init_py)
        spec = importlib.machinery.ModuleSpec(
            "pycozmo", loader, origin=init_py, is_package=True
        )
        spec.submodule_search_locations = [pycozmo_dir]
        pkg = types.ModuleType("pycozmo")
        pkg.__file__ = init_py
        pkg.__path__ = [pycozmo_dir]
        pkg.__package__ = "pycozmo"
        pkg.__spec__ = spec
        sys.modules["pycozmo"] = pkg

    def _load(name: str):
        full = f"pycozmo.{name}"
        if full in sys.modules:
            return sys.modules[full]
        spec = importlib.util.spec_from_file_location(full, os.path.join(pycozmo_dir, f"{name}.py"))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[full] = mod
        spec.loader.exec_module(mod)
        setattr(pkg, name, mod)
        return mod

    cam_mod = _load("camera")
    marker_mod = _load("marker_detection")
    charger_mod = _load("charger_detection")
    return cam_mod, marker_mod, charger_mod


CUBE_COLORS_BGR = {
    1: (255, 220, 0),    # Cyan - Paperclip
    2: (60, 235, 90),    # Green - Anglepoise Lamp
    3: (230, 80, 255),   # Magenta - Deli Slicer
}
CUBE_SHORT_NAMES = {
    1: "Cube 1 (Paperclip)",
    2: "Cube 2 (Lamp)",
    3: "Cube 3 (Deli Slicer)",
}


def _wrap_deg(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


class CubeCarryTracker:
    """
    Multi-sensor Cube Carry Detector combining:
      1. BLE Light Cube accelerometer motion (moving + monotonic moves counter + objectType 1/2/3)
      2. Cozmo camera QR ground-check (cube disappeared from ground ahead after lifting)
      3. Cozmo firmware STATUS_IS_CARRYING_BLOCK flag + lift height telemetry
      4. Active lift-wiggle verification (stationary wheels + small lift bounce -> only carried cube moves!)
    """

    def __init__(self, bridge: Any):
        self.bridge = bridge
        self.lock = threading.Lock()
        self._prev_lift_mm: float = 34.0
        self._low_lift_since: float | None = None
        self._lift_rise_start_ts: float | None = None
        self._lift_rise_moves_snap: dict[int, int] = {}
        self._prev_moves: dict[int, int] = {}
        self._drive_sync_hits: dict[int, int] = {}
        self._recent_front_cube: dict | None = None
        self._recent_front_ts: float = 0.0
        self._ground_seen_streak: int = 0
        self._mission_active: bool = False
        self.state: dict = {
            "carrying": False,
            "verified": False,
            "cubeId": None,
            "cubeName": "",
            "slot": None,
            "factoryId": "",
            "confidence": "NONE",
            "method": "",
            "lastOutcome": "idle",
            "detail": "Not carrying any cube.",
            "updatedAt": 0.0,
        }

    def get_state(self) -> dict:
        with self.lock:
            return dict(self.state)

    def set_mission_active(self, active: bool) -> None:
        with self.lock:
            self._mission_active = active

    def get_recent_front_cube(self, max_age_sec: float = 5.0) -> dict | None:
        with self.lock:
            if self._recent_front_cube and (time.time() - self._recent_front_ts) <= max_age_sec:
                return dict(self._recent_front_cube)
            return None

    def set_verified_carry(
        self,
        cube_id: int | None,
        slot: int | None = None,
        factory_id: str = "",
        confidence: str = "HIGH",
        method: str = "BLE Motion + Camera Check",
        detail: str = "",
    ) -> None:
        name = CUBE_SHORT_NAMES.get(cube_id, f"Cube {cube_id}") if cube_id else "Unknown Cube"
        with self.lock:
            self.state = {
                "carrying": True,
                "verified": True,
                "cubeId": cube_id,
                "cubeName": name,
                "slot": slot,
                "factoryId": factory_id,
                "confidence": confidence,
                "method": method,
                "lastOutcome": "carrying",
                "detail": detail or f"Successfully carrying {name}!",
                "updatedAt": round(time.time(), 2),
            }
            self._ground_seen_streak = 0
            self._low_lift_since = None

    def set_failed_carry(self, outcome: str, detail: str) -> None:
        with self.lock:
            self.state = {
                "carrying": False,
                "verified": False,
                "cubeId": None,
                "cubeName": "",
                "slot": None,
                "factoryId": "",
                "confidence": "NONE",
                "method": "",
                "lastOutcome": outcome,
                "detail": detail,
                "updatedAt": round(time.time(), 2),
            }

    def clear_carry(self, outcome: str = "put_down", detail: str = "Cube put down. Lift is empty.") -> None:
        with self.lock:
            self.state = {
                "carrying": False,
                "verified": False,
                "cubeId": None,
                "cubeName": "",
                "slot": None,
                "factoryId": "",
                "confidence": "NONE",
                "method": "",
                "lastOutcome": outcome,
                "detail": detail,
                "updatedAt": round(time.time(), 2),
            }
            self._ground_seen_streak = 0
            self._drive_sync_hits.clear()

    def on_vision(self, vision_result: dict) -> None:
        now = time.time()
        cubes = vision_result.get("cubes") or []
        front_candidates = [
            c for c in cubes
            if c.get("distMm", 999) <= 170.0 and abs(c.get("bearingDeg", 99)) <= 30.0
        ]
        with self.lock:
            if front_candidates:
                closest = min(front_candidates, key=lambda c: c.get("distMm", 999))
                self._recent_front_cube = dict(closest)
                self._recent_front_ts = now

            # If passively marked carrying, check if that same cube is clearly still on the ground ahead
            if self.state["carrying"] and not self._mission_active and self.state["cubeId"]:
                cid = self.state["cubeId"]
                on_ground = any(
                    c.get("cubeId") == cid and c.get("distMm", 999) < 130.0 and c.get("upMm", 0) < 30.0
                    for c in cubes
                )
                if on_ground:
                    self._ground_seen_streak += 1
                    if self._ground_seen_streak >= 3:
                        self.state = {
                            "carrying": False,
                            "verified": False,
                            "cubeId": None,
                            "cubeName": "",
                            "slot": None,
                            "factoryId": "",
                            "confidence": "NONE",
                            "method": "Camera Ground Check",
                            "lastOutcome": "failed_still_on_ground",
                            "detail": f"Cube {cid} is still visible on the ground ahead — not carried.",
                            "updatedAt": round(now, 2),
                        }
                        self._ground_seen_streak = 0
                else:
                    self._ground_seen_streak = 0

    def on_telemetry(self, telemetry: dict) -> None:
        now = time.time()
        lift_mm = float(telemetry.get("liftMm", 34.0))
        fw_carrying = bool(telemetry.get("carrying", False))
        robot_moving = bool(telemetry.get("moving", False))
        ble_cubes = [c for c in (telemetry.get("cubes") or []) if c.get("conn") and c.get("type") in (1, 2, 3)]

        with self.lock:
            prev_moves_before = dict(self._prev_moves)
            moved_now: list[dict] = []
            for c in ble_cubes:
                slot = int(c.get("slot", 0))
                moves = int(c.get("moves", 0))
                prev_m = self._prev_moves.get(slot, moves)
                if moves > prev_m or c.get("moving", False):
                    moved_now.append(c)
                self._prev_moves[slot] = moves

            # 1. Detect lift lowered -> cube released
            if self.state["carrying"] and not self._mission_active:
                if lift_mm < 42.0:
                    if self._low_lift_since is None:
                        self._low_lift_since = now
                    elif (now - self._low_lift_since) >= 0.55:
                        old_name = self.state["cubeName"] or "cube"
                        self.state = {
                            "carrying": False,
                            "verified": False,
                            "cubeId": None,
                            "cubeName": "",
                            "slot": None,
                            "factoryId": "",
                            "confidence": "NONE",
                            "method": "Lift Height Telemetry",
                            "lastOutcome": "put_down",
                            "detail": f"Lift lowered ({lift_mm:.0f} mm) — {old_name} put down.",
                            "updatedAt": round(now, 2),
                        }
                        self._low_lift_since = None
                else:
                    self._low_lift_since = None

            # 2. Passive detection during manual lift rise (lift rises from <=52 mm to >=72 mm)
            if not self._mission_active and not self.state["carrying"]:
                if self._prev_lift_mm <= 52.0 and lift_mm > 52.0 and self._lift_rise_start_ts is None:
                    self._lift_rise_start_ts = now
                    self._lift_rise_moves_snap = prev_moves_before

                if self._lift_rise_start_ts is not None:
                    elapsed = now - self._lift_rise_start_ts
                    if lift_mm >= 72.0 and elapsed <= 3.0:
                        # Find cubes whose move counter increased or are moving during the lift
                        risen_cubes = [
                            c for c in ble_cubes
                            if int(c.get("moves", 0)) > self._lift_rise_moves_snap.get(int(c.get("slot", 0)), 0)
                            or c.get("moving", False)
                        ]
                        recent_cam = (
                            self._recent_front_cube
                            if self._recent_front_cube and (now - self._recent_front_ts) <= 4.5
                            else None
                        )
                        chosen = None
                        if recent_cam:
                            for c in risen_cubes:
                                if int(c.get("type", 0)) == int(recent_cam["cubeId"]):
                                    chosen = c
                                    break
                        if chosen is None and len(risen_cubes) == 1:
                            chosen = risen_cubes[0]

                        if chosen is not None:
                            cid = int(chosen["type"])
                            name = CUBE_SHORT_NAMES.get(cid, f"Cube {cid}")
                            conf = "HIGH" if (recent_cam and int(recent_cam["cubeId"]) == cid) else "MEDIUM"
                            meth = (
                                "Passive Lift + BLE Motion + Camera QR"
                                if conf == "HIGH"
                                else "Passive Lift + BLE Motion"
                            )
                            self.state = {
                                "carrying": True,
                                "verified": conf == "HIGH",
                                "cubeId": cid,
                                "cubeName": name,
                                "slot": int(chosen.get("slot", 0)),
                                "factoryId": str(chosen.get("id", "")),
                                "confidence": conf,
                                "method": meth,
                                "lastOutcome": "carrying",
                                "detail": f"Detected {name} lifted onto Cozmo's fork (Slot {chosen.get('slot')}, {chosen.get('id')}).",
                                "updatedAt": round(now, 2),
                            }
                            self._lift_rise_start_ts = None
                        elif fw_carrying and recent_cam:
                            cid = int(recent_cam["cubeId"])
                            name = CUBE_SHORT_NAMES.get(cid, f"Cube {cid}")
                            self.state = {
                                "carrying": True,
                                "verified": True,
                                "cubeId": cid,
                                "cubeName": name,
                                "slot": None,
                                "factoryId": "",
                                "confidence": "HIGH",
                                "method": "Firmware Carrying Flag + Camera QR",
                                "lastOutcome": "carrying",
                                "detail": f"Firmware confirmed carrying {name}.",
                                "updatedAt": round(now, 2),
                            }
                            self._lift_rise_start_ts = None
                    elif elapsed > 3.2 or lift_mm < 42.0:
                        self._lift_rise_start_ts = None

                # 3. Passive drive-sync detection (Cozmo drives while lift is raised >=68 mm and one cube moves with it)
                if not self.state["carrying"] and lift_mm >= 68.0 and robot_moving:
                    if len(moved_now) == 1:
                        c = moved_now[0]
                        slot = int(c.get("slot", 0))
                        self._drive_sync_hits[slot] = self._drive_sync_hits.get(slot, 0) + 1
                        if self._drive_sync_hits[slot] >= 2:
                            cid = int(c["type"])
                            name = CUBE_SHORT_NAMES.get(cid, f"Cube {cid}")
                            self.state = {
                                "carrying": True,
                                "verified": True,
                                "cubeId": cid,
                                "cubeName": name,
                                "slot": slot,
                                "factoryId": str(c.get("id", "")),
                                "confidence": "HIGH",
                                "method": "BLE Motion Sync While Driving",
                                "lastOutcome": "carrying",
                                "detail": f"{name} (Slot {slot}, {c.get('id')}) is moving in sync on Cozmo's raised lift!",
                                "updatedAt": round(now, 2),
                            }
                            self._drive_sync_hits.clear()
                    elif len(moved_now) == 0:
                        pass
                elif lift_mm < 60.0:
                    self._drive_sync_hits.clear()

            self._prev_lift_mm = lift_mm


class VisionRecognizer:
    """Runs PyCozmo Light Cube & Charger Home detection on Cozmo's camera frames."""

    def __init__(self, bridge: Any, carry_tracker: CubeCarryTracker | None = None):
        self.bridge = bridge
        self.carry_tracker = carry_tracker
        self.available = False
        self.error = ""
        self.overlay_enabled = True
        self.lock = threading.Lock()
        self._event = threading.Event()
        self._stop = False
        self._pending_jpeg: bytes | None = None
        self._pending_frame_id: int = 0
        self.annotated_jpeg: bytes | None = None
        self.result: dict = {
            "available": False,
            "overlay": True,
            "frameId": 0,
            "ms": 0.0,
            "cubes": [],
            "charger": None,
        }
        self._cam_mod = None
        self._marker_mod = None
        self._charger_mod = None
        try:
            self._cam_mod, self._marker_mod, self._charger_mod = _load_pycozmo_vision()
            self.available = True
            self.result["available"] = True
        except Exception as exc:
            self.error = str(exc)

        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        if self.available:
            self._thread.start()

    def stop(self) -> None:
        self._stop = True
        self._event.set()

    def set_overlay(self, enabled: bool) -> None:
        with self.lock:
            self.overlay_enabled = enabled
            self.result["overlay"] = enabled

    def submit_frame(self, jpeg_bytes: bytes, frame_id: int) -> None:
        if not self.available:
            return
        with self.lock:
            self._pending_jpeg = jpeg_bytes
            self._pending_frame_id = frame_id
        self._event.set()

    def get_result(self) -> dict:
        with self.lock:
            return dict(self.result)

    def get_display_jpeg(self) -> bytes | None:
        with self.lock:
            if self.overlay_enabled and self.annotated_jpeg is not None:
                return self.annotated_jpeg
        return self.bridge.get_cozmo_frame()

    def _run(self) -> None:
        calib = self._cam_mod.DEFAULT_CALIBRATION
        while not self._stop:
            self._event.wait(timeout=0.5)
            self._event.clear()
            if self._stop:
                break

            with self.lock:
                raw_jpg = self._pending_jpeg
                frame_id = self._pending_frame_id
                self._pending_jpeg = None

            if not raw_jpg:
                continue

            t0 = time.perf_counter()
            try:
                pil_img = Image.open(io.BytesIO(raw_jpg)).convert("L")
                head_deg = float(self.bridge.telemetry.get("headDeg", 0.0))
                head_rad = math.radians(head_deg)

                # 1. Detect Light Cube markers (Cube 1 Paperclip, Cube 2 Lamp, Cube 3 Deli Slicer)
                markers = self._marker_mod.observe_markers(pil_img, calib, head_rad, 0.0)
                cubes_out = []
                avoid_corners = []
                for m in markers:
                    corners_list = [[round(float(x), 1), round(float(y), 1)] for x, y in m.corners]
                    if m.cube is not None:
                        avoid_corners.append(np.array(m.corners, dtype=np.float64))
                        cube_num = int(m.cube.value)
                        fwd, left, up = m.position
                        nx, ny, nz = m.normal
                        cubes_out.append({
                            "cubeId": cube_num,
                            "name": CUBE_SHORT_NAMES.get(cube_num, f"Cube {cube_num}"),
                            "distMm": round(float(m.distance), 1),
                            "fwdMm": round(float(fwd), 1),
                            "leftMm": round(float(left), 1),
                            "upMm": round(float(up), 1),
                            "nx": round(float(nx), 4),
                            "ny": round(float(ny), 4),
                            "bearingDeg": round(math.degrees(math.atan2(left, fwd)), 1),
                            "corners": corners_list,
                        })

                # 2. Detect Charger Home marker (avoiding cube faces)
                ch = self._charger_mod.observe_charger(
                    pil_img, calib, head_rad, 0.0, avoid=avoid_corners
                )
                charger_out = None
                if ch is not None:
                    fwd, left, up = ch.position
                    nx, ny, nz = ch.normal
                    charger_out = {
                        "distMm": round(float(ch.distance), 1),
                        "fwdMm": round(float(fwd), 1),
                        "leftMm": round(float(left), 1),
                        "upMm": round(float(up), 1),
                        "nx": round(float(nx), 4),
                        "ny": round(float(ny), 4),
                        "score": round(float(ch.score), 2),
                        "bearingDeg": round(math.degrees(math.atan2(left, fwd)), 1),
                        "facingDeg": round(math.degrees(ch.facing), 1),
                        "corners": [[round(float(x), 1), round(float(y), 1)] for x, y in ch.corners],
                    }

                # 3. Draw crisp 2x (640x480) annotated BGR frame for the webpage
                gray_np = np.asarray(pil_img, dtype=np.uint8)
                bgr = cv2.cvtColor(gray_np, cv2.COLOR_GRAY2BGR)
                bgr = cv2.resize(bgr, (640, 480), interpolation=cv2.INTER_LINEAR)

                for c in cubes_out:
                    pts = np.array([[int(x * 2), int(y * 2)] for x, y in c["corners"]], dtype=np.int32)
                    col = CUBE_COLORS_BGR.get(c["cubeId"], (0, 255, 255))
                    cv2.polylines(bgr, [pts], True, col, 2, cv2.LINE_AA)
                    cx = int(np.mean(pts[:, 0]))
                    cy = int(np.mean(pts[:, 1]))
                    cv2.circle(bgr, (cx, cy), 4, col, -1)
                    tx = max(6, int(np.min(pts[:, 0])))
                    ty = max(22, int(np.min(pts[:, 1])) - 8)
                    label = f"C{c['cubeId']} {c['name'].split('(')[-1].rstrip(')')} {int(c['distMm'])}mm"
                    cv2.putText(bgr, label, (tx + 1, ty + 1), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(bgr, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 1, cv2.LINE_AA)

                if charger_out is not None:
                    pts = np.array([[int(x * 2), int(y * 2)] for x, y in charger_out["corners"]], dtype=np.int32)
                    col = (0, 195, 255)  # Bright gold/amber
                    cv2.polylines(bgr, [pts], True, col, 3, cv2.LINE_AA)
                    cx = int(np.mean(pts[:, 0]))
                    cy = int(np.mean(pts[:, 1]))
                    cv2.drawMarker(bgr, (cx, cy), col, cv2.MARKER_CROSS, 14, 2)
                    tx = max(6, int(np.min(pts[:, 0])))
                    ty = max(22, int(np.min(pts[:, 1])) - 10)
                    label = f"CHARGER HOME {int(charger_out['distMm'])}mm ({charger_out['score']:.2f})"
                    cv2.putText(bgr, label, (tx + 1, ty + 1), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(bgr, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)

                # Subtle HUD footer + Carrying badge
                carry_st = self.carry_tracker.get_state() if self.carry_tracker else {}
                if carry_st.get("carrying"):
                    cname = carry_st.get("cubeName") or "Cube"
                    cslot = f" [S{carry_st['slot']}]" if carry_st.get("slot") else ""
                    c_label = f"CARRYING: {cname}{cslot}"
                    cv2.rectangle(bgr, (8, 8), (min(632, 18 + len(c_label) * 11), 36), (18, 120, 48), -1)
                    cv2.rectangle(bgr, (8, 8), (min(632, 18 + len(c_label) * 11), 36), (80, 255, 130), 2)
                    cv2.putText(bgr, c_label, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2, cv2.LINE_AA)

                hud = f"Cubes:{len(cubes_out)}  Charger:{'YES' if charger_out else 'no'}"
                if carry_st.get("carrying"):
                    hud += f"  Carry:C{carry_st.get('cubeId') or '?'}"
                cv2.putText(bgr, hud, (10, 468), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(bgr, hud, (9, 467), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 255, 220), 1, cv2.LINE_AA)

                ok_jpg, enc_jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
                elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 1)

                new_result = {
                    "available": True,
                    "overlay": self.overlay_enabled,
                    "frameId": frame_id,
                    "ts": round(time.time(), 2),
                    "ms": elapsed_ms,
                    "cubes": cubes_out,
                    "charger": charger_out,
                }
                with self.lock:
                    if ok_jpg:
                        self.annotated_jpeg = enc_jpg.tobytes()
                    self.result = new_result
                if self.carry_tracker is not None:
                    self.carry_tracker.on_vision(new_result)
            except Exception as exc:
                self.bridge._append_log(f"[Vision] Decode/detect error: {exc}")


class CozmoMissionRunner:
    """Autonomous Charger & Cube Pickup/Carry missions via MKR1000."""

    def __init__(self, bridge: Any, vision: VisionRecognizer, carry_tracker: CubeCarryTracker | None = None):
        self.bridge = bridge
        self.vision = vision
        self.carry_tracker = carry_tracker
        self.lock = threading.Lock()
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self.status: dict = {
            "active": False,
            "mission": "",
            "phase": "Idle",
            "detail": "",
            "lastOutcome": "",
        }

    def get_status(self) -> dict:
        with self.lock:
            return dict(self.status)

    def _set_status(self, phase: str, detail: str = "", active: bool | None = None, outcome: str | None = None):
        with self.lock:
            self.status["phase"] = phase
            self.status["detail"] = detail
            if active is not None:
                self.status["active"] = active
            if outcome is not None:
                self.status["lastOutcome"] = outcome
        self.bridge._append_log(f"[Mission] {phase}" + (f" — {detail}" if detail else ""))

    def abort(self) -> None:
        self._cancel.set()
        self.bridge.send_cmd("STOP")
        self.bridge.send_cmd("CLIFF 1")
        with self.lock:
            if self.status["active"]:
                self.status["phase"] = "Aborting..."

    def start_mission(self, name: str, params: dict | None = None) -> tuple[bool, str]:
        params = params or {}
        with self.lock:
            if self.status["active"]:
                return False, f"Mission '{self.status['mission']}' is already running."
            if not self.bridge.telemetry.get("connected"):
                return False, "Cozmo is not connected via MKR1000."
            self._cancel.clear()
            self.status = {
                "active": True,
                "mission": name,
                "phase": "Starting",
                "detail": "",
                "lastOutcome": "",
            }

        target = {
            "leave_charger": lambda: self._run_leave_charger(),
            "search_charger": lambda: self._run_search_charger(),
            "go_to_charger": lambda: self._run_go_to_charger(),
            "pickup_cube": lambda: self._run_pickup_cube(int(params.get("cubeId", 0) or 0)),
            "verify_carry": lambda: self._run_verify_carry(),
            "putdown_cube": lambda: self._run_putdown_cube(),
            "full_cube_delivery": lambda: self._run_full_cube_delivery(int(params.get("cubeId", 0) or 0)),
        }.get(name)
        if target is None:
            with self.lock:
                self.status["active"] = False
            return False, f"Unknown mission: {name}"

        self._thread = threading.Thread(target=self._wrapper, args=(target,), daemon=True)
        self._thread.start()
        return True, "Started"

    def _wrapper(self, fn) -> None:
        if self.carry_tracker is not None:
            self.carry_tracker.set_mission_active(True)
        try:
            fn()
        except InterruptedError:
            self.bridge.send_cmd("STOP")
            self.bridge.send_cmd("CLIFF 1")
            self._set_status("Aborted", "Stopped by user", active=False, outcome="aborted")
        except Exception as exc:
            self.bridge.send_cmd("STOP")
            self.bridge.send_cmd("CLIFF 1")
            self._set_status("Error", str(exc), active=False, outcome="error")
        finally:
            if self.carry_tracker is not None:
                self.carry_tracker.set_mission_active(False)

    def _sleep(self, sec: float) -> None:
        end = time.time() + sec
        while time.time() < end:
            if self._cancel.is_set():
                raise InterruptedError()
            time.sleep(min(0.05, max(0.0, end - time.time())))

    def _wait_fresh_vision(self, min_frames: int = 2, timeout: float = 2.2) -> dict | None:
        """Wait for fresh annotated Cozmo camera frames and return best Charger observation."""
        start_id = self.vision.get_result().get("frameId", 0)
        seen_frames = 0
        best_charger = None
        last_id = start_id
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._cancel.is_set():
                raise InterruptedError()
            res = self.vision.get_result()
            fid = res.get("frameId", 0)
            if fid > last_id:
                last_id = fid
                seen_frames += 1
                ch = res.get("charger")
                if ch is not None:
                    if best_charger is None or ch["score"] > best_charger["score"]:
                        best_charger = ch
                if seen_frames >= min_frames and (best_charger is not None or seen_frames >= min_frames):
                    if best_charger is not None:
                        return best_charger
                    if seen_frames >= min_frames:
                        return None
            time.sleep(0.06)
        return best_charger

    def _wait_path_done(self, min_wait: float = 0.45, timeout: float = 4.0) -> None:
        self._sleep(min_wait)
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._cancel.is_set():
                raise InterruptedError()
            if not self.bridge.telemetry.get("pathing", False) and not self.bridge.telemetry.get("moving", False):
                return
            time.sleep(0.1)

    def _run_leave_charger(self) -> None:
        """Force Cozmo to drive off the charger (PyCozmo BehaviorDriveOffCharger)."""
        started_on_charger = bool(self.bridge.telemetry.get("charger", False))
        self._set_status(
            "Leaving charger",
            "Disabling cliff stop over dock lip and driving forward..."
            if started_on_charger
            else "Already off charger — forcing short forward roll...",
        )
        self.bridge.send_cmd("STOP")
        self.bridge.send_cmd("CLIFF 0")
        self.bridge.send_cmd("HEAD 5")
        self.bridge.send_cmd("LIFT 34")
        self.bridge.send_cmd("LED_RGB 0 200 255")
        self.bridge.send_cmd("TEXT LEAVING|CHARGER")
        self._sleep(0.35)

        t0 = time.time()
        cleared_at: float | None = None if started_on_charger else t0
        max_dur = 3.2 if started_on_charger else 1.15
        extra_after_clear = 1.05

        while True:
            if self._cancel.is_set():
                raise InterruptedError()
            now = time.time()
            self.bridge.send_cmd("DRIVE 72 72")
            on_ch = bool(self.bridge.telemetry.get("charger", False))
            if started_on_charger and not on_ch and cleared_at is None:
                cleared_at = now
                self._set_status("Clearing charger lip", "Off contacts — driving clear onto table...")
            if cleared_at is not None and (now - cleared_at) >= extra_after_clear:
                break
            if (now - t0) >= max_dur:
                break
            self._sleep(0.18)

        self.bridge.send_cmd("STOP")
        self._sleep(0.25)
        self.bridge.send_cmd("CLIFF 1")
        still_on = bool(self.bridge.telemetry.get("charger", False))
        if still_on:
            self.bridge.send_cmd("LED_RGB 255 160 0")
            self.bridge.send_cmd("TEXT STILL ON|CHARGER")
            self._set_status("Retry needed", "Cozmo still reports On Charger", active=False, outcome="failed")
        else:
            self.bridge.send_cmd("LED_RGB 0 255 100")
            self.bridge.send_cmd("TEXT OFF|CHARGER")
            self.bridge.send_cmd("CHIRP 600 1350 180")
            self._set_status("Off charger!", "Cozmo drove clear of the dock (cliff safety restored).", active=False, outcome="success")

    def _prepare_search(self) -> None:
        self.bridge.send_cmd("STOP")
        self.bridge.send_cmd("CLIFF 1")
        self.bridge.send_cmd("CAM 1")
        self.bridge.send_cmd("HEADLIGHT 0")
        self.bridge.send_cmd("LIFT 34")
        self.bridge.send_cmd("HEAD -5")
        self.bridge.send_cmd("LED_MODE PULSE 0 180 255")
        self.bridge.send_cmd("TEXT SEARCH|CHARGER")
        self._sleep(0.9)

    def _search_360_for_charger(self) -> dict | None:
        """Scan current heading and up to 12x30-deg turns until Charger Home is spotted."""
        self._set_status("Searching", "Checking current camera view for Charger Home...")
        ch = self._wait_fresh_vision(min_frames=2, timeout=2.0)
        if ch is not None:
            return ch

        for step in range(1, 13):
            self._set_status("Searching 360°", f"Step {step}/12 (+30° turn)...")
            self.bridge.send_cmd("TURN 30 1.8")
            self._wait_path_done(min_wait=0.55, timeout=2.5)
            self._sleep(0.35)
            ch = self._wait_fresh_vision(min_frames=2, timeout=2.0)
            if ch is not None:
                return ch
        return None

    def _run_search_charger(self) -> None:
        if self.bridge.telemetry.get("charger", False):
            self._set_status("On charger", "Already docked! Use 'Force Leave Charger' first.", active=False, outcome="skipped")
            return
        self._prepare_search()
        ch = self._search_360_for_charger()
        if ch is None:
            self.bridge.send_cmd("LED_RGB 255 80 0")
            self.bridge.send_cmd("TEXT CHARGER|NOT FOUND")
            self._set_status("Not found", "Completed 360° scan without seeing Charger Home marker.", active=False, outcome="failed")
            return

        bearing = ch["bearingDeg"]
        if abs(bearing) > 5.0:
            self._set_status("Centering", f"Charger at {ch['distMm']:.0f} mm, turning {bearing:+.1f}° to face it...")
            self.bridge.send_cmd(f"TURN {bearing:.1f} 1.6")
            self._wait_path_done(min_wait=0.4, timeout=2.5)

        self.bridge.send_cmd("LED_RGB 0 255 100")
        self.bridge.send_cmd("TEXT FOUND|CHARGER!")
        self.bridge.send_cmd("CHIRP 650 1500 200")
        self._set_status(
            "Charger found!",
            f"Charger Home spotted at {ch['distMm']:.0f} mm (score {ch['score']:.2f}, bearing {bearing:+.1f}°).",
            active=False,
            outcome="success",
        )

    def _run_go_to_charger(self) -> None:
        if self.bridge.telemetry.get("charger", False):
            self.bridge.send_cmd("CHIRP 650 1400 180")
            self._set_status("Already docked", "Cozmo is already on the charger!", active=False, outcome="success")
            return

        self._prepare_search()
        ch = self._search_360_for_charger()
        if ch is None:
            self.bridge.send_cmd("LED_RGB 255 80 0")
            self.bridge.send_cmd("TEXT CHARGER|NOT FOUND")
            self._set_status("Not found", "Could not find Charger Home marker in 360° scan.", active=False, outcome="failed")
            return

        # Approach & align to predock (~165 mm straight in front of Charger Home marker)
        PREDOCK_MM = 165.0
        for it in range(1, 7):
            fwd = ch["fwdMm"]
            left = ch["leftMm"]
            dist = ch["distMm"]
            bearing = ch["bearingDeg"]
            nx, ny = ch["nx"], ch["ny"]

            # Predock point 165mm out along charger's front normal
            tx = fwd + PREDOCK_MM * nx
            ty = left + PREDOCK_MM * ny
            err = math.hypot(tx, ty)

            self._set_status(
                f"Approaching predock ({it}/6)",
                f"Charger dist={dist:.0f}mm, bearing={bearing:+.1f}°, predock err={err:.0f}mm",
            )

            # Ready to turn 180 and dock?
            if (130.0 <= dist <= 195.0 and abs(bearing) <= 7.0 and err <= 32.0) or (err <= 22.0 and abs(bearing) <= 7.0):
                break

            # If already facing the charger squarely, just closer than 140mm -> reverse straight back!
            if dist < 140.0 and abs(bearing) <= 18.0:
                if abs(bearing) > 5.0:
                    self.bridge.send_cmd(f"TURN {bearing:.1f} 1.4")
                    self._wait_path_done(min_wait=0.35, timeout=2.0)
                back_mm = min(85.0, max(25.0, PREDOCK_MM - dist + 10.0))
                self._set_status("Backing to predock", f"Facing charger at {dist:.0f}mm — backing {back_mm:.0f}mm straight...")
                self.bridge.send_cmd(f"DIST -{back_mm:.0f} 60")
                self._wait_path_done(min_wait=0.5, timeout=3.0)
            elif abs(bearing) > 10.0 and dist > 200.0:
                self.bridge.send_cmd(f"TURN {bearing:.1f} 1.6")
                self._wait_path_done(min_wait=0.45, timeout=2.5)
            elif err > 28.0:
                move_angle = math.degrees(math.atan2(ty, tx))
                step_mm = min(err, 125.0)
                if abs(move_angle) > 105.0:
                    # Predock point is behind Cozmo -> drive in REVERSE so camera stays pointed at charger!
                    rev_turn = _wrap_deg(move_angle + 180.0)
                    if abs(rev_turn) > 7.0:
                        self.bridge.send_cmd(f"TURN {rev_turn:.1f} 1.6")
                        self._wait_path_done(min_wait=0.4, timeout=2.2)
                    self.bridge.send_cmd(f"DIST -{step_mm:.0f} 60")
                    self._wait_path_done(min_wait=0.55, timeout=3.2)
                    turn_back = _wrap_deg(bearing - rev_turn)
                    if abs(turn_back) > 7.0:
                        self.bridge.send_cmd(f"TURN {turn_back:.1f} 1.6")
                        self._wait_path_done(min_wait=0.4, timeout=2.2)
                else:
                    if abs(move_angle) > 7.0:
                        self.bridge.send_cmd(f"TURN {move_angle:.1f} 1.7")
                        self._wait_path_done(min_wait=0.4, timeout=2.5)
                    self.bridge.send_cmd(f"DIST {step_mm:.0f} 75")
                    self._wait_path_done(min_wait=0.55, timeout=3.5)
                    turn_back = _wrap_deg(bearing - move_angle)
                    if abs(turn_back) > 7.0:
                        self.bridge.send_cmd(f"TURN {turn_back:.1f} 1.7")
                        self._wait_path_done(min_wait=0.4, timeout=2.5)
            else:
                self.bridge.send_cmd(f"TURN {bearing:.1f} 1.4")
                self._wait_path_done(min_wait=0.35, timeout=2.0)

            self._sleep(0.45)
            next_ch = self._wait_fresh_vision(min_frames=2, timeout=2.2)
            if next_ch is None:
                # Small look wiggle if briefly lost
                self._set_status("Re-acquiring charger", "Scanning slightly to lock Charger Home...")
                for wdeg in (-15.0, 30.0, -15.0):
                    self.bridge.send_cmd(f"TURN {wdeg:.0f} 1.6")
                    self._wait_path_done(min_wait=0.4, timeout=2.0)
                    next_ch = self._wait_fresh_vision(min_frames=2, timeout=1.6)
                    if next_ch is not None:
                        break
                if next_ch is None:
                    self.bridge.send_cmd("LED_RGB 255 80 0")
                    self.bridge.send_cmd("TEXT LOST|CHARGER")
                    self._set_status("Lost sight", "Lost Charger Home during approach.", active=False, outcome="failed")
                    return
            ch = next_ch

        # Final centering before 180° turn
        if abs(ch["bearingDeg"]) > 4.0:
            self.bridge.send_cmd(f"TURN {ch['bearingDeg']:.1f} 1.4")
            self._wait_path_done(min_wait=0.35, timeout=2.0)

        # Turn 180° (adjusted for PyCozmo's TURN_SCALE = 1.013 -> 177.7°)
        self._set_status("Turning 180°", "Aligning rear treads with charger ramp...")
        self.bridge.send_cmd("TEXT DOCKING|180 TURN")
        self.bridge.send_cmd("LED_MODE PULSE 255 180 0")
        self.bridge.send_cmd("TURN 177.7 1.8")
        self._wait_path_done(min_wait=1.2, timeout=4.5)
        self._sleep(0.3)

        # Back slowly onto charger with cliff stop temporarily disabled for dark ramp
        self._set_status("Backing onto charger", "Reversing gently until charging contacts connect...")
        self.bridge.send_cmd("CLIFF 0")
        self.bridge.send_cmd("TEXT BACKING|TO DOCK")

        t0 = time.time()
        last_move_t = t0
        last_x = float(self.bridge.telemetry.get("poseX", 0.0))
        last_y = float(self.bridge.telemetry.get("poseY", 0.0))
        docked = False
        stalled = False

        while time.time() - t0 < 6.5:
            if self._cancel.is_set():
                raise InterruptedError()
            if self.bridge.telemetry.get("charger", False):
                docked = True
                break
            self.bridge.send_cmd("DRIVE -62 -62")
            self._sleep(0.16)

            px = float(self.bridge.telemetry.get("poseX", 0.0))
            py = float(self.bridge.telemetry.get("poseY", 0.0))
            if math.hypot(px - last_x, py - last_y) >= 3.5:
                last_x, last_y = px, py
                last_move_t = time.time()
            elif (time.time() - t0) > 1.0 and (time.time() - last_move_t) > 1.1:
                stalled = True
                break

        self.bridge.send_cmd("STOP")

        # Gentle seating nudge if stalled right at the contacts
        if not docked and stalled:
            self._set_status("Seating nudge", "Gently pulsing forward/back to seat contacts...")
            self.bridge.send_cmd("DRIVE 48 48")
            self._sleep(0.45)
            self.bridge.send_cmd("STOP")
            self._sleep(0.2)
            for _ in range(10):
                if self.bridge.telemetry.get("charger", False):
                    docked = True
                    break
                self.bridge.send_cmd("DRIVE -68 -68")
                self._sleep(0.18)
            self.bridge.send_cmd("STOP")

        self._sleep(0.4)
        self.bridge.send_cmd("CLIFF 1")
        if self.bridge.telemetry.get("charger", False):
            docked = True

        if docked:
            self.bridge.send_cmd("LED_RGB 0 255 100")
            self.bridge.send_cmd("FACE HAPPY")
            self.bridge.send_cmd("CHIRP 600 1550 240")
            self._set_status("Docked on charger!", "Cozmo successfully returned to his charger.", active=False, outcome="success")
        else:
            self.bridge.send_cmd("LED_RGB 255 120 0")
            self.bridge.send_cmd("TEXT DOCK|RETRY")
            self._set_status("Did not latch", "Stopped safely near charger (contacts not detected).", active=False, outcome="failed")

    # ---- Light Cube Pickup, Carry Verification & Put-Down Missions -----------

    def _snapshot_ble_moves(self) -> dict[int, int]:
        snap: dict[int, int] = {}
        for c in (self.bridge.telemetry.get("cubes") or []):
            if c.get("conn") and c.get("type") in (1, 2, 3):
                snap[int(c.get("slot", 0))] = int(c.get("moves", 0))
        return snap

    def _ble_cubes_moved_since(self, snap: dict[int, int]) -> list[dict]:
        moved = []
        for c in (self.bridge.telemetry.get("cubes") or []):
            if not c.get("conn") or c.get("type") not in (1, 2, 3):
                continue
            slot = int(c.get("slot", 0))
            moves = int(c.get("moves", 0))
            if moves > snap.get(slot, moves) or c.get("moving", False):
                moved.append(dict(c))
        return moved

    def _ensure_ble_cubes_connected(self) -> int:
        cubes = self.bridge.telemetry.get("cubes") or []
        conn = [c for c in cubes if c.get("conn") and c.get("type") in (1, 2, 3)]
        if conn:
            return len(conn)
        self._set_status("Connecting BLE cubes", "Scanning & connecting Light Cubes for accelerometer carry check...")
        self.bridge.send_cmd("CUBE_SCAN 1")
        self._sleep(1.3)
        self.bridge.send_cmd("CUBE_CONNECT_ALL")
        self._sleep(1.8)
        cubes = self.bridge.telemetry.get("cubes") or []
        return sum(1 for c in cubes if c.get("conn") and c.get("type") in (1, 2, 3))

    def _wait_fresh_cubes(self, target_cube_id: int = 0, min_frames: int = 2, timeout: float = 2.2) -> dict | None:
        """Wait for fresh camera frames and return best matching cube face (preferring squarest front face)."""
        start_id = self.vision.get_result().get("frameId", 0)
        seen_frames = 0
        best_cube = None
        best_cost = 1e9
        last_id = start_id
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._cancel.is_set():
                raise InterruptedError()
            res = self.vision.get_result()
            fid = res.get("frameId", 0)
            if fid > last_id:
                last_id = fid
                seen_frames += 1
                for c in (res.get("cubes") or []):
                    if target_cube_id and c.get("cubeId") != target_cube_id:
                        continue
                    nx = c.get("nx", -1.0)
                    ny = c.get("ny", 0.0)
                    face_ang = abs(_wrap_deg(math.degrees(math.atan2(-ny, -nx))))
                    # Prefer squarest front-facing marker (penalize oblique >45 deg faces strongly!)
                    cost = c["distMm"] + face_ang * 2.2
                    if cost < best_cost:
                        best_cost = cost
                        best_cube = dict(c)
                if seen_frames >= min_frames:
                    return best_cube
            time.sleep(0.06)
        return best_cube

    def _cube_on_ground_ahead(self, expected_cube_id: int = 0) -> dict | None:
        """Check camera (head tilted down) to see if a cube is still sitting on the ground ahead."""
        self.bridge.send_cmd("HEAD -12")
        self._sleep(0.45)
        start_id = self.vision.get_result().get("frameId", 0)
        last_id = start_id
        checked = 0
        deadline = time.time() + 2.0
        while time.time() < deadline and checked < 2:
            if self._cancel.is_set():
                raise InterruptedError()
            res = self.vision.get_result()
            fid = res.get("frameId", 0)
            if fid > last_id:
                last_id = fid
                checked += 1
                for c in (res.get("cubes") or []):
                    if c.get("distMm", 999) < 155.0 and c.get("upMm", 0) < 35.0:
                        if expected_cube_id == 0 or c.get("cubeId") == expected_cube_id:
                            return dict(c)
            time.sleep(0.06)
        return None

    def _verify_carry_sequence(
        self,
        expected_cube_id: int = 0,
        lift_before_moves: dict[int, int] | None = None,
        lower_on_fail: bool = True,
    ) -> dict:
        """
        Verify whether Cozmo is carrying a cube AND identify exactly which cube (1/2/3 + BLE slot):
          1. Check BLE motion during the lift (if provided).
          2. Check Cozmo camera: is the cube still sitting on the ground ahead?
          3. Perform stationary lift-wiggle bounce while monitoring BLE cube accelerometers:
             only the cube physically resting on Cozmo's lift moves!
        """
        lift_moved = self._ble_cubes_moved_since(lift_before_moves) if lift_before_moves is not None else []
        fw_carry = bool(self.bridge.telemetry.get("carrying", False))

        # Step 1: Camera ground check (if cube is still on the ground right ahead, pickup missed!)
        self._set_status("Verifying carry (camera)", "Checking if cube is still on the ground ahead...")
        still_ground = self._cube_on_ground_ahead(expected_cube_id)
        if still_ground is not None and (expected_cube_id == 0 or still_ground["cubeId"] == expected_cube_id):
            if lower_on_fail:
                self.bridge.send_cmd("LIFT 32 0.5")
            msg = (
                f"Carry FAILED: {still_ground['name']} is still sitting on the ground "
                f"({still_ground['distMm']:.0f} mm ahead)."
            )
            if self.carry_tracker:
                self.carry_tracker.set_failed_carry("failed_still_on_ground", msg)
            self.bridge.send_cmd("LED_RGB 255 80 0")
            self.bridge.send_cmd("TEXT PICKUP|MISSED")
            self.bridge.send_cmd("CHIRP 900 350 220")
            return {"carrying": False, "outcome": "failed_still_on_ground", "detail": msg}

        # Step 2: Stationary Lift-Wiggle BLE Verification (most accurate cube ID proof!)
        self._set_status("Verifying carry (BLE wiggle)", "Bouncing lift gently to identify carried cube via BLE accelerometer...")
        cur_lift = float(self.bridge.telemetry.get("liftMm", 90.0))
        hi_lift = max(78.0, min(92.0, cur_lift))
        lo_lift = max(58.0, hi_lift - 15.0)

        wiggle_before = self._snapshot_ble_moves()
        wiggle_moved_slots: dict[int, dict] = {}

        def _collect_wiggle():
            for c in self._ble_cubes_moved_since(wiggle_before):
                wiggle_moved_slots[int(c["slot"])] = c

        self.bridge.send_cmd(f"LIFT {lo_lift:.0f} 0.25")
        for _ in range(7):
            self._sleep(0.06)
            _collect_wiggle()
        self.bridge.send_cmd(f"LIFT {hi_lift:.0f} 0.25")
        for _ in range(9):
            self._sleep(0.06)
            _collect_wiggle()

        wiggle_moved = list(wiggle_moved_slots.values())
        ble_connected = [
            c for c in (self.bridge.telemetry.get("cubes") or [])
            if c.get("conn") and c.get("type") in (1, 2, 3)
        ]

        # Decide which cube is carried
        chosen_ble = None
        if len(wiggle_moved) == 1:
            chosen_ble = wiggle_moved[0]
        elif len(wiggle_moved) > 1 and expected_cube_id:
            for c in wiggle_moved:
                if int(c.get("type", 0)) == expected_cube_id:
                    chosen_ble = c
                    break
            if chosen_ble is None:
                chosen_ble = wiggle_moved[0]
        elif len(wiggle_moved) > 1:
            chosen_ble = wiggle_moved[0]
        elif lift_moved:
            if expected_cube_id:
                for c in lift_moved:
                    if int(c.get("type", 0)) == expected_cube_id:
                        chosen_ble = c
                        break
            if chosen_ble is None:
                chosen_ble = lift_moved[0]

        if chosen_ble is not None:
            cid = int(chosen_ble["type"])
            slot = int(chosen_ble["slot"])
            fid = str(chosen_ble.get("id", ""))
            cname = CUBE_SHORT_NAMES.get(cid, f"Cube {cid}")
            ev = []
            if wiggle_moved:
                ev.append("BLE Lift-Wiggle")
            if lift_moved:
                ev.append("BLE Lift-Motion")
            ev.append("Camera Ground Clear")
            if fw_carry:
                ev.append("Firmware Flag")
            method = " + ".join(ev)
            mismatch_note = (
                f" (expected Cube {expected_cube_id}, actually lifted {cname}!)"
                if (expected_cube_id and cid != expected_cube_id)
                else ""
            )
            detail = f"SUCCESS: Carrying {cname} (BLE Slot {slot}, {fid}){mismatch_note} — verified via {method}."
            if self.carry_tracker:
                self.carry_tracker.set_verified_carry(
                    cube_id=cid, slot=slot, factory_id=fid, confidence="HIGH", method=method, detail=detail
                )
            self.bridge.send_cmd(f"CUBE_COLOR {slot} 0 255 0")
            self.bridge.send_cmd("LED_RGB 0 255 100")
            self.bridge.send_cmd(f"TEXT CARRYING|CUBE {cid}")
            self.bridge.send_cmd("CHIRP 600 1600 220")
            return {
                "carrying": True,
                "cubeId": cid,
                "cubeName": cname,
                "slot": slot,
                "factoryId": fid,
                "outcome": "carrying",
                "detail": detail,
            }

        # Fallback if no BLE cubes were connected at all
        if not ble_connected and (fw_carry or expected_cube_id):
            cid = expected_cube_id or (
                (self.carry_tracker.get_recent_front_cube() or {}).get("cubeId") if self.carry_tracker else None
            )
            cname = CUBE_SHORT_NAMES.get(cid, "Unknown Cube") if cid else "Unknown Cube"
            detail = (
                f"Likely carrying {cname} (cube vanished from ground ahead; connect BLE cubes for 100% accelerometer confirmation)."
            )
            if self.carry_tracker:
                self.carry_tracker.set_verified_carry(
                    cube_id=cid, slot=None, factory_id="", confidence="MEDIUM",
                    method="Camera Ground Clear (No BLE connected)", detail=detail
                )
            self.bridge.send_cmd("LED_RGB 0 220 140")
            self.bridge.send_cmd(f"TEXT CARRY?|CUBE {cid or '?'}")
            return {"carrying": True, "cubeId": cid, "cubeName": cname, "outcome": "carrying", "detail": detail}

        # BLE cubes WERE connected, yet NONE moved during the lift or lift-wiggle -> NOT carrying!
        if lower_on_fail:
            self.bridge.send_cmd("LIFT 32 0.5")
        detail = (
            f"Not carrying any cube ({len(ble_connected)} connected BLE cube(s) stayed completely still during lift wiggle)."
        )
        if self.carry_tracker:
            self.carry_tracker.set_failed_carry("failed_no_cube_moved", detail)
        self.bridge.send_cmd("LED_RGB 255 110 0")
        self.bridge.send_cmd("TEXT NO CUBE|ON LIFT")
        self.bridge.send_cmd("CHIRP 850 380 200")
        return {"carrying": False, "outcome": "failed_no_cube_moved", "detail": detail}

    def _run_verify_carry(self) -> None:
        """Standalone verification: check right now if Cozmo is carrying a cube and which cube it is."""
        lift_mm = float(self.bridge.telemetry.get("liftMm", 34.0))
        if lift_mm < 55.0:
            detail = f"Lift is down ({lift_mm:.0f} mm) — Cozmo is not carrying a cube."
            if self.carry_tracker:
                self.carry_tracker.clear_carry("not_carrying", detail)
            self._set_status("Not carrying", detail, active=False, outcome="not_carrying")
            return

        self.bridge.send_cmd("STOP")
        self.bridge.send_cmd("CAM 1")
        self._ensure_ble_cubes_connected()
        recent = self.carry_tracker.get_recent_front_cube(max_age_sec=15.0) if self.carry_tracker else None
        expected_id = int(recent["cubeId"]) if recent else 0
        res = self._verify_carry_sequence(expected_cube_id=expected_id, lift_before_moves=None, lower_on_fail=False)
        if res["carrying"]:
            self._set_status(f"Carrying {res['cubeName']}!", res["detail"], active=False, outcome="success")
        else:
            self._set_status("Not carrying a cube", res["detail"], active=False, outcome="failed")

    def _run_putdown_cube(self) -> None:
        """Lower the lift smoothly to put down a carried cube and back clear."""
        self._set_status("Putting down cube", "Lowering lift smoothly to 32 mm...")
        self.bridge.send_cmd("STOP")
        self.bridge.send_cmd("CLIFF 1")
        self.bridge.send_cmd("LIFT 32 0.65")
        self._sleep(0.95)
        self._set_status("Backing clear", "Backing 38 mm away from cube...")
        self.bridge.send_cmd("DIST -38 55")
        self._wait_path_done(min_wait=0.5, timeout=2.8)
        self.bridge.send_cmd("STOP")
        if self.carry_tracker:
            self.carry_tracker.clear_carry("put_down", "Cube put down cleanly; lift is empty.")
        self.bridge.send_cmd("LED_RGB 0 200 255")
        self.bridge.send_cmd("TEXT CUBE|PUT DOWN")
        self.bridge.send_cmd("CHIRP 950 550 180")
        self._set_status("Cube put down", "Lowered lift and backed clear of cube.", active=False, outcome="success")

    def _run_pickup_cube(self, target_cube_id: int = 0) -> None:
        """Search for a Light Cube, dock squarely with it, lift it, and verify carry + exact cube ID."""
        if self.bridge.telemetry.get("charger", False):
            self._set_status("On charger", "Click 'Force Leave Charger' first before picking up a cube.", active=False, outcome="skipped")
            return

        label = CUBE_SHORT_NAMES.get(target_cube_id, "any Light Cube") if target_cube_id else "any Light Cube"
        self._set_status("Preparing pickup", f"Looking for {label}...")
        self.bridge.send_cmd("STOP")
        self.bridge.send_cmd("CLIFF 1")
        self.bridge.send_cmd("CAM 1")
        self.bridge.send_cmd("HEADLIGHT 0")
        self.bridge.send_cmd("LIFT 32")
        self.bridge.send_cmd("HEAD -8")
        self.bridge.send_cmd("LED_MODE PULSE 0 180 255")
        self.bridge.send_cmd(f"TEXT FIND|{('CUBE ' + str(target_cube_id)) if target_cube_id else 'ANY CUBE'}")
        self._ensure_ble_cubes_connected()
        self._sleep(0.6)

        # 1. Search current view + up to 360 deg
        cube = self._wait_fresh_cubes(target_cube_id=target_cube_id, min_frames=2, timeout=2.0)
        if cube is None:
            for step in range(1, 13):
                self._set_status("Searching for cube", f"Scanning 360° ({step}/12) for {label}...")
                self.bridge.send_cmd("TURN 30 1.8")
                self._wait_path_done(min_wait=0.55, timeout=2.5)
                self._sleep(0.35)
                cube = self._wait_fresh_cubes(target_cube_id=target_cube_id, min_frames=2, timeout=1.8)
                if cube is not None:
                    break

        if cube is None:
            self.bridge.send_cmd("LED_RGB 255 80 0")
            self.bridge.send_cmd("TEXT CUBE|NOT FOUND")
            if self.carry_tracker:
                self.carry_tracker.set_failed_carry("failed_not_found", f"Could not find {label} in 360° scan.")
            self._set_status("Cube not found", f"Completed 360° scan without seeing {label}.", active=False, outcome="failed")
            return

        locked_id = int(cube["cubeId"])
        locked_name = cube["name"]
        self._set_status("Cube locked", f"Spotted {locked_name} at {cube['distMm']:.0f} mm — aligning to fork...")

        # 2. Align & dock squarely along cube face normal (with up to 2 attempts if first lift misses)
        CUBE_HALF = 22.5
        PREDOCK_CENTER_MM = 140.0
        PICKUP_CENTER_MM = 44.0

        for attempt in range(1, 3):
            if attempt == 2:
                self._set_status(f"Retrying {locked_name} (2/2)", "Backing up 75 mm to re-align squarely with fork...")
                self.bridge.send_cmd("LIFT 32")
                self.bridge.send_cmd("HEAD -10")
                self.bridge.send_cmd("DIST -75 55")
                self._wait_path_done(min_wait=0.55, timeout=3.0)
                self._sleep(0.4)
                cube = self._wait_fresh_cubes(target_cube_id=locked_id, min_frames=2, timeout=2.0)
                if cube is None:
                    cube = self._wait_fresh_cubes(target_cube_id=0, min_frames=2, timeout=1.5)
                if cube is None:
                    break
                locked_id = int(cube["cubeId"])
                locked_name = cube["name"]

            for it in range(1, 7):
                fwd = cube["fwdMm"]
                left = cube["leftMm"]
                nx = cube.get("nx", -1.0)
                ny = cube.get("ny", 0.0)
                n_len = math.hypot(nx, ny) or 1.0
                ox, oy = nx / n_len, ny / n_len
                cx = fwd - CUBE_HALF * ox
                cy = left - CUBE_HALF * oy
                along = -(cx * ox + cy * oy)
                lat = ox * cy - oy * cx
                face_turn = _wrap_deg(math.degrees(math.atan2(-oy, -ox)))
                bearing = cube["bearingDeg"]

                self._set_status(
                    f"Docking {locked_name} ({it}/6)",
                    f"along={along:.0f}mm, lateral={lat:+.0f}mm, faceTurn={face_turn:+.1f}°",
                )

                # Close enough and aligned squarely? Drive final blind distance into fork hooks!
                if along <= 125.0 and abs(lat) <= 10.0 and abs(face_turn) <= 9.0:
                    rem = max(0.0, along - PICKUP_CENTER_MM)
                    if abs(bearing) > 2.5:
                        self.bridge.send_cmd(f"TURN {bearing:.1f} 1.2")
                        self._wait_path_done(min_wait=0.35, timeout=2.0)
                    if rem > 4.0:
                        self._set_status("Final approach", f"Sliding fork into {locked_name} ({rem:.0f} mm)...")
                        self.bridge.send_cmd(f"DIST {rem:.0f} 38")
                        self._wait_path_done(min_wait=0.55, timeout=3.0)
                    break

                goal_dist = PREDOCK_CENTER_MM if along > 160.0 else 105.0
                tx = cx + goal_dist * ox
                ty = cy + goal_dist * oy
                err = math.hypot(tx, ty)

                if along <= 115.0 and abs(lat) <= 18.0:
                    self.bridge.send_cmd("HEAD -15")
                else:
                    self.bridge.send_cmd("HEAD -9")

                if err > 18.0 and (abs(lat) > 10.0 or along > 150.0):
                    move_angle = math.degrees(math.atan2(ty, tx))
                    step_mm = min(err, 115.0)
                    if abs(move_angle) > 105.0:
                        # Reverse gently to square up without spinning away from the cube
                        rev_turn = _wrap_deg(move_angle + 180.0)
                        if abs(rev_turn) > 6.0:
                            self.bridge.send_cmd(f"TURN {rev_turn:.1f} 1.4")
                            self._wait_path_done(min_wait=0.35, timeout=2.0)
                        self.bridge.send_cmd(f"DIST -{step_mm:.0f} 55")
                        self._wait_path_done(min_wait=0.5, timeout=3.0)
                        turn_back = _wrap_deg(bearing - rev_turn)
                        if abs(turn_back) > 5.0:
                            self.bridge.send_cmd(f"TURN {turn_back:.1f} 1.4")
                            self._wait_path_done(min_wait=0.35, timeout=2.0)
                    else:
                        if abs(move_angle) > 6.0:
                            self.bridge.send_cmd(f"TURN {move_angle:.1f} 1.5")
                            self._wait_path_done(min_wait=0.4, timeout=2.2)
                        self.bridge.send_cmd(f"DIST {step_mm:.0f} 60")
                        self._wait_path_done(min_wait=0.5, timeout=3.2)
                        turn_back = _wrap_deg(bearing - move_angle)
                        if abs(turn_back) > 5.0:
                            self.bridge.send_cmd(f"TURN {turn_back:.1f} 1.5")
                            self._wait_path_done(min_wait=0.4, timeout=2.2)
                else:
                    if abs(bearing) > 3.0:
                        self.bridge.send_cmd(f"TURN {bearing:.1f} 1.2")
                        self._wait_path_done(min_wait=0.35, timeout=2.0)
                    step_mm = min(max(18.0, along - PICKUP_CENTER_MM), 65.0)
                    self.bridge.send_cmd(f"DIST {step_mm:.0f} 42")
                    self._wait_path_done(min_wait=0.5, timeout=3.0)
                    if along - step_mm <= PICKUP_CENTER_MM + 12.0:
                        break

                self._sleep(0.4)
                next_cube = self._wait_fresh_cubes(target_cube_id=locked_id, min_frames=2, timeout=2.0)
                if next_cube is None:
                    # Quick look-wiggle to re-acquire cube before giving up
                    self.bridge.send_cmd("HEAD -10")
                    for wdeg in (-16.0, 32.0, -16.0):
                        self.bridge.send_cmd(f"TURN {wdeg:.0f} 1.5")
                        self._wait_path_done(min_wait=0.35, timeout=2.0)
                        next_cube = self._wait_fresh_cubes(target_cube_id=locked_id, min_frames=2, timeout=1.4)
                        if next_cube is not None:
                            break
                if next_cube is None:
                    if along <= 130.0:
                        rem = max(0.0, along - PICKUP_CENTER_MM)
                        if rem > 4.0:
                            self.bridge.send_cmd(f"DIST {min(rem, 55.0):.0f} 38")
                            self._wait_path_done(min_wait=0.45, timeout=2.5)
                        break
                    self.bridge.send_cmd("LED_RGB 255 80 0")
                    self.bridge.send_cmd("TEXT LOST|CUBE")
                    if self.carry_tracker:
                        self.carry_tracker.set_failed_carry("failed_lost_sight", f"Lost sight of {locked_name} during approach.")
                    self._set_status("Lost cube", f"Lost sight of {locked_name} before docking.", active=False, outcome="failed")
                    return
                cube = next_cube

            # 3. Synchronized Anki/PyCozmo pickup: smooth 0.80s lift while creeping forward 16mm
            self._set_status(f"Lifting {locked_name}", "Raising lift smoothly (0.80s) while creeping fork under cube...")
            self.bridge.send_cmd("LED_MODE PULSE 255 200 0")
            self.bridge.send_cmd(f"TEXT LIFTING|CUBE {locked_id}")
            before_moves = self._snapshot_ble_moves()
            self.bridge.send_cmd("LIFT 92 0.80")
            self.bridge.send_cmd("DIST 16 32")
            self._sleep(1.2)
            self.bridge.send_cmd("STOP")

            # 4. Full Multi-Sensor Carry Verification (Camera ground check + BLE lift-wiggle)
            res = self._verify_carry_sequence(
                expected_cube_id=locked_id,
                lift_before_moves=before_moves,
                lower_on_fail=True,
            )
            if res["carrying"]:
                self._set_status(f"Carrying {res['cubeName']}!", res["detail"], active=False, outcome="success")
                return

        self._set_status("Pickup failed", res["detail"], active=False, outcome="failed")

    def _run_full_cube_delivery(self, target_cube_id: int = 0) -> None:
        """
        Full autonomous delivery sequence:
          1. Leave charger (if on charger)
          2. Search, pick up, and verify carrying a cube (identifying which cube)
          3. Turn right 90 deg, drive forward 120 mm, put down cube
          4. Search for Charger Home and dock back onto charger
        """
        # Step 1: Leave charger if currently docked
        if self.bridge.telemetry.get("charger", False):
            self._set_status("Demo 1/4: Leaving charger", "Driving off charger dock (cliff stop paused)...")
            self._run_leave_charger()
            if self.bridge.telemetry.get("charger", False):
                self._set_status("Demo stopped", "Could not leave charger — aborting delivery demo.", active=False, outcome="failed")
                return
            with self.lock:
                self.status["active"] = True
            self._sleep(0.4)

        # Step 2: Pick up cube & verify carry + cube ID
        self._set_status("Demo 2/4: Getting cube", "Searching for cube, docking, lifting & verifying carry...")
        self._run_pickup_cube(target_cube_id)
        with self.lock:
            self.status["active"] = True
        carry = self.carry_tracker.get_state() if self.carry_tracker else {}
        carried_label = carry.get("cubeName") or "Cube"
        if not carry.get("carrying"):
            self._set_status(
                "Demo 2/4: Pickup missed — returning to charger",
                f"{carry.get('detail', 'No cube carried.')} Proceeding to search for charger...",
            )
            self._sleep(0.5)
        else:
            # Step 3: Turn right 90 deg, move forward 120 mm, drop cube
            self._set_status(
                f"Demo 3/4: Carrying {carried_label}",
                f"Confirmed carrying {carried_label}! Turning right 90°...",
            )
            self.bridge.send_cmd(f"TEXT CARRY C{carry.get('cubeId') or '?'}|TURN RIGHT")
            self.bridge.send_cmd("TURN -90 1.6")
            self._wait_path_done(min_wait=0.8, timeout=3.5)
            self._sleep(0.3)

            self._set_status(
                f"Demo 3/4: Moving {carried_label} forward",
                "Driving forward 120 mm while carrying cube...",
            )
            self.bridge.send_cmd("DIST 120 75")
            self._wait_path_done(min_wait=0.7, timeout=3.5)
            self._sleep(0.3)

            self._set_status(f"Demo 3/4: Dropping {carried_label}", "Lowering lift and backing clear...")
            self._run_putdown_cube()
            with self.lock:
                self.status["active"] = True
            self._sleep(0.4)

        # Step 4: Search for charger and dock back
        self._set_status("Demo 4/4: Returning to charger", "Searching 360° for Charger Home and auto-docking...")
        self._run_go_to_charger()
