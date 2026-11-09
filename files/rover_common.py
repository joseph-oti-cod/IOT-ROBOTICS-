"""
rover_common.py - shared code for collect_data.py, train_model.py, ai_server.py

  * key / action / wheel-speed mapping (same W A S D logic as WVI V3)
  * RoverLink    : WebSocket client for the ESP32 (sequence numbers,
                   timestamps, heartbeat, acks, telemetry, auto-reconnect)
  * FrameGrabber : reads the phone's IP Webcam MJPEG stream
  * model        : small CNN used for behavioural cloning
"""

import json
import threading
import time

# ------------------------------------------------------------------
# Network defaults (rover access point). Change on the command line.
# ------------------------------------------------------------------
ESP_WS_URL = "ws://192.168.4.1:81/"
CAM_URL = "http://192.168.4.2:8080/video"      # IP Webcam app on the phone

# ------------------------------------------------------------------
# Actions and wheel speeds (percent, -100..100). The ESP32 applies its
# own caps, so these are only requests.
# ------------------------------------------------------------------
FWD_SPEED = 40
ARC_INNER = 12
TURN_SPEED = 35
REV_SPEED = 30

ACTIONS = ["STOP", "FORWARD", "FORWARD_LEFT", "FORWARD_RIGHT",
           "LEFT", "RIGHT", "REVERSE"]
# REVERSE is recorded but never learned: backing up is an ESP32 reflex.
TRAIN_CLASSES = ["STOP", "FORWARD", "FORWARD_LEFT", "FORWARD_RIGHT",
                 "LEFT", "RIGHT"]

WHEELS = {
    "STOP":          (0, 0),
    "FORWARD":       (FWD_SPEED, FWD_SPEED),
    "FORWARD_LEFT":  (ARC_INNER, FWD_SPEED),
    "FORWARD_RIGHT": (FWD_SPEED, ARC_INNER),
    "LEFT":          (-TURN_SPEED, TURN_SPEED),
    "RIGHT":         (TURN_SPEED, -TURN_SPEED),
    "REVERSE":       (-REV_SPEED, -REV_SPEED),
}

# Same 4-bit bitmask as WVI V3 so old CSV files stay comparable.
KEY_BITS = {"w": 0x01, "s": 0x02, "d": 0x04, "a": 0x08}


def keys_to_bits(keys):
    """Held keys -> bitmask. Opposite keys cancel (W+S, A+D)."""
    state = 0
    if "w" in keys and "s" not in keys:
        state |= 0x01
    elif "s" in keys and "w" not in keys:
        state |= 0x02
    if "d" in keys and "a" not in keys:
        state |= 0x04
    elif "a" in keys and "d" not in keys:
        state |= 0x08
    return state


def bits_to_action(bits):
    fwd, rev, right, left = bits & 1, bits & 2, bits & 4, bits & 8
    if rev:
        return "REVERSE"
    if fwd and left:
        return "FORWARD_LEFT"
    if fwd and right:
        return "FORWARD_RIGHT"
    if fwd:
        return "FORWARD"
    if left:
        return "LEFT"
    if right:
        return "RIGHT"
    return "STOP"


# ------------------------------------------------------------------
# Image preprocessing (shared by training and inference)
# ------------------------------------------------------------------
IMG_W, IMG_H = 128, 96


def prep_image(bgr):
    """uint8 BGR frame -> uint8 (IMG_H, IMG_W, 3)."""
    import cv2
    return cv2.resize(bgr, (IMG_W, IMG_H), interpolation=cv2.INTER_AREA)


def build_model(n_classes):
    import torch.nn as nn
    return nn.Sequential(
        nn.Conv2d(3, 16, 5, 2, 2), nn.BatchNorm2d(16), nn.ReLU(),
        nn.Conv2d(16, 32, 3, 2, 1), nn.BatchNorm2d(32), nn.ReLU(),
        nn.Conv2d(32, 64, 3, 2, 1), nn.BatchNorm2d(64), nn.ReLU(),
        nn.Conv2d(64, 64, 3, 2, 1), nn.BatchNorm2d(64), nn.ReLU(),
        nn.AdaptiveAvgPool2d((3, 4)), nn.Flatten(),
        nn.Dropout(0.3), nn.Linear(64 * 12, 64), nn.ReLU(),
        nn.Dropout(0.3), nn.Linear(64, n_classes),
    )


# ------------------------------------------------------------------
# WebSocket link to the ESP32
# ------------------------------------------------------------------
class RoverLink:
    """Talks to the ESP32. Sends a heartbeat every 250 ms (the ESP32 stops
    the rover if it hears nothing for 1 s) and keeps the latest telemetry."""

    def __init__(self, url=ESP_WS_URL):
        self.url = url
        self.ws = None
        self.connected = False
        self.telemetry = {}
        self.last_ack = None
        self.rtt_ms = None
        self.on_event = None          # optional callback(what, detail)
        self._seq = 1
        self._t0 = time.monotonic()
        self._lock = threading.Lock()
        self._pending = {}
        self._run = False

    # ---- lifecycle ---------------------------------------------------
    def start(self):
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def stop(self):
        self._run = False
        try:
            if self.ws:
                self.ws.close()
        except Exception:
            pass

    def wait_connected(self, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.connected and self.telemetry:
                return True
            time.sleep(0.1)
        return False

    # ---- internals ---------------------------------------------------
    def _now_ms(self):
        return int((time.monotonic() - self._t0) * 1000)

    def _loop(self):
        import websocket  # pip install websocket-client
        while self._run:
            self.ws = websocket.WebSocketApp(
                self.url,
                on_open=self._on_open,
                on_close=self._on_close,
                on_message=self._on_message,
                on_error=lambda ws, err: None,
            )
            self.ws.run_forever()
            self.connected = False
            time.sleep(1.0)

    def _on_open(self, ws):
        self.connected = True

    def _on_close(self, ws, code, msg):
        self.connected = False

    def _on_message(self, ws, message):
        try:
            m = json.loads(message)
        except ValueError:
            return
        kind = m.get("t")
        if kind == "tel":
            self.telemetry = m
        elif kind == "ack":
            self.last_ack = m
        elif kind == "pong":
            t = self._pending.pop(m.get("seq"), None)
            if t is not None:
                self.rtt_ms = (time.monotonic() - t) * 1000.0
        elif kind == "evt" and self.on_event:
            self.on_event(m.get("what"), m.get("detail"))

    def _heartbeat(self):
        while self._run:
            if self.connected:
                self.send({"t": "ping"}, track=True)
            time.sleep(0.25)

    # ---- public API --------------------------------------------------
    def send(self, obj, track=False):
        with self._lock:
            obj["seq"] = self._seq
            obj["ts"] = self._now_ms()
            self._seq += 1
            if track:
                if len(self._pending) > 50:
                    self._pending.clear()
                self._pending[obj["seq"]] = time.monotonic()
            try:
                self.ws.send(json.dumps(obj))
                return obj["seq"]
            except Exception:
                return None

    def drive(self, left, right, mode, dur=300, manual=False, rear_clear=False):
        msg = {"t": "drive", "mode": mode, "l": int(left), "r": int(right), "dur": int(dur)}
        if manual:
            msg["manual"] = True
        if rear_clear:
            msg["rearClear"] = True
        return self.send(msg)

    def stop_wheels(self, mode):
        return self.drive(0, 0, mode, dur=50)

    def estop(self):
        return self.send({"t": "estop"})

    def clear_estop(self):
        return self.send({"t": "clear_estop"})

    def set_mode(self, mode):
        return self.send({"t": "mode", "mode": mode})

    def cfg(self, **kw):
        msg = {"t": "cfg"}
        msg.update(kw)
        return self.send(msg)


# ------------------------------------------------------------------
# Phone camera (IP Webcam app, MJPEG over HTTP)
# ------------------------------------------------------------------
class FrameGrabber:
    def __init__(self, url=CAM_URL):
        self.url = url
        self._frame = None
        self._t = 0.0
        self._lock = threading.Lock()
        self._run = False

    def start(self):
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def stop(self):
        self._run = False

    def _loop(self):
        import cv2
        while self._run:
            cap = cv2.VideoCapture(self.url)
            if not cap.isOpened():
                time.sleep(1.0)
                continue
            while self._run:
                ok, frame = cap.read()
                if not ok:
                    break
                with self._lock:
                    self._frame = frame
                    self._t = time.monotonic()
            cap.release()
            time.sleep(0.5)

    def latest(self, max_age=0.6):
        """Returns (frame, age_seconds), or (None, None) if nothing fresh."""
        with self._lock:
            if self._frame is None:
                return None, None
            age = time.monotonic() - self._t
            if age > max_age:
                return None, age
            return self._frame.copy(), age
