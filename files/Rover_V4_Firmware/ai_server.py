"""
ai_server.py - PHASE 3: AI drives the rover (AUTO mode)

Runs on the laptop (same Wi-Fi as the rover). It reads the phone camera
stream, predicts a driving action with the trained CNN, and sends it to the
ESP32 as an `auto` mode drive command (~8 per second, each expires in 400 ms).

The ESP32 stays in charge of safety: it blocks forward motion near obstacles,
runs the stop / back up / turn right reflex, and stops if this program dies.
This program never arms itself: press A in the window.

Keys (click the video window first):
    A  arm AUTO mode (rover must not be in E-stop)
    SPACE  hand control back (manual mode, wheels stopped)
    E  emergency stop            Q  quit (stops the rover first)
"""

import argparse
import collections
import time

import cv2
import numpy as np
import torch

from rover_common import (CAM_URL, ESP_WS_URL, WHEELS, FrameGrabber, RoverLink,
                          build_model, prep_image)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="rover_model.pt")
    ap.add_argument("--esp", default=ESP_WS_URL)
    ap.add_argument("--cam", default=CAM_URL)
    ap.add_argument("--fps", type=float, default=8.0)
    ap.add_argument("--conf", type=float, default=0.60,
                    help="below this confidence the rover is told to stop")
    args = ap.parse_args()

    ckpt = torch.load(args.model, map_location="cpu")
    classes = ckpt["classes"]
    model = build_model(len(classes))
    model.load_state_dict(ckpt["state"])
    model.eval()

    link = RoverLink(args.esp)
    link.on_event = lambda what, detail: print(f"[rover] {what}: {detail}")
    link.start()
    grab = FrameGrabber(args.cam)
    grab.start()

    print("Connecting ...")
    if not link.wait_connected(10):
        print("Could not reach the rover:", args.esp)
        return
    print("Connected. Click the video window, then press A to arm AUTO.")

    armed = False
    arm_request_t = None
    message = "Press A to arm AUTO"
    recent = collections.deque(maxlen=3)
    period = 1.0 / args.fps
    next_t = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            if now < next_t:
                key = cv2.waitKey(5) & 0xFF
                if key != 255:
                    k = chr(key).lower() if key < 128 else ""
                    if k == "q":
                        break
                    if k == "e":
                        link.estop(); armed = False; message = "E-STOP sent"
                    elif k == " ":
                        armed = False
                        link.set_mode("manual"); link.stop_wheels("manual")
                        message = "Manual (handed back)"
                    elif k == "a" and not armed:
                        link.set_mode("auto")
                        arm_request_t = now
                        message = "Arming ..."
                continue
            next_t += period

            tel = link.telemetry
            fw_mode = tel.get("mode")

            if arm_request_t is not None:
                if fw_mode == "auto":
                    armed = True
                    arm_request_t = None
                    message = "AUTO armed"
                elif now - arm_request_t > 1.5:
                    arm_request_t = None
                    ack = link.last_ack or {}
                    message = "Arm refused: " + str(ack.get("reason", "no answer"))

            if armed and fw_mode != "auto":
                armed = False
                message = f"Rover left AUTO ({tel.get('hw')}). Press A to re-arm."

            frame, age = grab.latest(max_age=0.5)
            action, conf = "NO FRAME", 0.0
            if frame is not None:
                x = torch.from_numpy(prep_image(frame).astype(np.float32) / 255.0)
                x = x.permute(2, 0, 1).unsqueeze(0)
                with torch.no_grad():
                    p = torch.softmax(model(x), dim=1)[0]
                idx = int(p.argmax())
                action, conf = classes[idx], float(p[idx])
                recent.append(action if conf >= args.conf else "STOP")
                action = collections.Counter(recent).most_common(1)[0][0]
            else:
                recent.clear()

            if armed:
                if frame is None or action == "STOP":
                    link.drive(0, 0, "auto", dur=200)
                else:
                    left, right = WHEELS[action]
                    link.drive(left, right, "auto", dur=400)

            # ---- overlay ------------------------------------------------
            view = frame.copy() if frame is not None else np.zeros((240, 320, 3), np.uint8)
            colour = (0, 255, 0) if armed else (0, 200, 255)
            cv2.putText(view, f"{action} {conf * 100:.0f}%", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, colour, 2)
            cv2.putText(view, f"front {tel.get('dist', '-')} cm  mode {fw_mode}  hw {tel.get('hw')}",
                        (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1)
            cv2.putText(view, message, (10, view.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            cv2.imshow("ai_server", view)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.stop_wheels("auto")
            link.set_mode("manual")
            time.sleep(0.3)
        except Exception:
            pass
        link.stop()
        grab.stop()
        cv2.destroyAllWindows()
        print("Stopped. Rover returned to manual.")


if __name__ == "__main__":
    main()
