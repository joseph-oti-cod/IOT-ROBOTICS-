"""
collect_data.py - PHASE 1: human drive + dataset recording  (WVI V4)

Upgrade of WVI_V3.py:
  * same W A S D multi-key control (opposites cancel) and the same event CSV
  * commands now go to the rover over Wi-Fi (WebSocket), not USB serial
  * the phone camera stream is recorded: every saved frame is labelled with
    the keys held at that moment (behavioural-cloning dataset)

Keys:   W A S D drive (combine for arcs)     R  start / stop recording
        E  emergency stop                    ESC  exit safely

Output: WVI_Recordings/session_YYYYmmdd_HHMMSS/
            frames/000001.jpg ...
            labels.csv   frame,timestamp,elapsed,l,r,bits,action,dist_cm
            events.csv   (WVI V3 columns)
"""

import argparse
import csv
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
from pynput import keyboard

from rover_common import (CAM_URL, ESP_WS_URL, KEY_BITS, WHEELS, FrameGrabber,
                          RoverLink, bits_to_action, keys_to_bits)

BIT_NAMES = {0x01: "FORWARD", 0x02: "REVERSE", 0x04: "RIGHT", 0x08: "LEFT"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--esp", default=ESP_WS_URL, help="rover WebSocket URL")
    ap.add_argument("--cam", default=CAM_URL, help="IP Webcam MJPEG URL")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent.parent / "WVI_Recordings"))
    ap.add_argument("--fps", type=float, default=10.0, help="frames saved per second")
    ap.add_argument("--idle-keep", type=int, default=5,
                    help="save only 1 in N frames while no key is held")
    ap.add_argument("--no-preview", action="store_true")
    args = ap.parse_args()

    session = Path(args.out) / datetime.now().strftime("session_%Y%m%d_%H%M%S")
    (session / "frames").mkdir(parents=True, exist_ok=True)

    link = RoverLink(args.esp)
    link.on_event = lambda what, detail: print(f"[rover] {what}: {detail}")
    link.start()
    grab = FrameGrabber(args.cam)
    grab.start()

    print("Connecting to the rover ...")
    if not link.wait_connected(10):
        print("Could not reach the rover. Check Wi-Fi (ESP32-Rover) and the URL:", args.esp)
        return
    print("Rover connected. Camera:", args.cam)
    input("Wheels clear and the E-stop within reach? Press Enter to arm ... ")
    link.clear_estop()
    time.sleep(0.3)
    link.set_mode("manual")
    time.sleep(0.3)
    if link.telemetry.get("estop"):
        print("E-stop is still latched (", link.telemetry.get("cause"), "). Release the button and retry.")
        link.stop()
        return

    start = time.monotonic()
    pressed = set()
    state = {"bits": 0, "recording": False, "quit": False, "moving": False}
    lock = threading.Lock()

    ev_file = open(session / "events.csv", "w", newline="", encoding="utf-8")
    ev = csv.writer(ev_file)
    ev.writerow(["Timestamp", "Elapsed_Time", "Event", "Key", "Keys_Held",
                 "Active_Directions", "State_Bits", "Arduino_Command"])
    lb_file = open(session / "labels.csv", "w", newline="", encoding="utf-8")
    lb = csv.writer(lb_file)
    lb.writerow(["frame", "timestamp", "elapsed", "l", "r", "bits", "action", "dist_cm"])

    def log_event(event, key):
        bits = state["bits"]
        names = [n for b, n in BIT_NAMES.items() if bits & b] or ["STOP"]
        ev.writerow([datetime.now().isoformat(timespec="milliseconds"),
                     round(time.monotonic() - start, 3), event, key,
                     "+".join(sorted(pressed)), "+".join(names), bits, format(bits, "X")])
        ev_file.flush()

    def push():
        """Send the current wheel request. Called on every key change and by the refresh thread."""
        action = bits_to_action(state["bits"])
        left, right = WHEELS[action]
        if left or right:
            link.drive(left, right, "manual", dur=300, manual=(action == "REVERSE"))
            state["moving"] = True
        elif state["moving"]:
            link.stop_wheels("manual")
            state["moving"] = False

    def refresher():
        while not state["quit"]:
            with lock:
                push()
            time.sleep(0.15)

    threading.Thread(target=refresher, daemon=True).start()

    def on_press(key):
        try:
            k = key.char.lower()
        except AttributeError:
            k = None
        if key == keyboard.Key.esc:
            with lock:
                pressed.clear()
                state["bits"] = 0
                log_event("EXIT", "ESC")
            state["quit"] = True
            return False
        if k == "e":
            link.estop()
            print("EMERGENCY STOP sent (clear it from the dashboard or restart this script)")
            log_event("ESTOP", "e")
        elif k == "r":
            state["recording"] = not state["recording"]
            print("RECORDING" if state["recording"] else "recording paused")
            log_event("REC_ON" if state["recording"] else "REC_OFF", "r")
        elif k in KEY_BITS and k not in pressed:
            with lock:
                pressed.add(k)
                state["bits"] = keys_to_bits(pressed)
                push()
                log_event("KEY_DOWN", k)

    def on_release(key):
        try:
            k = key.char.lower()
        except AttributeError:
            return
        if k in pressed:
            with lock:
                pressed.discard(k)
                state["bits"] = keys_to_bits(pressed)
                push()
                log_event("KEY_UP", k)

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    print("\nREADY. W A S D drive, R record on/off, E e-stop, ESC exit.")
    print("Session:", session)

    n = 0
    idle_count = 0
    period = 1.0 / args.fps
    next_t = time.monotonic()
    try:
        while not state["quit"]:
            now = time.monotonic()
            if now < next_t:
                time.sleep(min(0.005, next_t - now))
                continue
            next_t += period

            frame, age = grab.latest(max_age=0.5)
            tel = link.telemetry
            bits = state["bits"]
            action = bits_to_action(bits)

            if state["recording"] and frame is not None:
                keep = True
                if action == "STOP":
                    idle_count += 1
                    keep = (idle_count % max(1, args.idle_keep)) == 0
                if keep and not tel.get("estop"):
                    n += 1
                    name = f"{n:06d}.jpg"
                    cv2.imwrite(str(session / "frames" / name), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
                    left, right = WHEELS[action]
                    lb.writerow([name, datetime.now().isoformat(timespec="milliseconds"),
                                 round(time.monotonic() - start, 3), left, right, bits,
                                 action, tel.get("dist", -1)])
                    if n % 50 == 0:
                        lb_file.flush()

            if not args.no_preview and frame is not None:
                view = frame.copy()
                txt = f"{action}  dist {tel.get('dist', '-')} cm  frames {n}"
                cv2.putText(view, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                if state["recording"]:
                    cv2.circle(view, (view.shape[1] - 20, 20), 8, (0, 0, 255), -1)
                cv2.imshow("collect_data (keys work even if this window is not focused)", view)
                cv2.waitKey(1)
    except KeyboardInterrupt:
        pass
    finally:
        state["quit"] = True
        link.stop_wheels("manual")
        time.sleep(0.2)
        link.stop()
        grab.stop()
        listener.stop()
        ev_file.close()
        lb_file.close()
        cv2.destroyAllWindows()
        print(f"\nSaved {n} frames to {session}")


if __name__ == "__main__":
    main()
