"""Follow the pink crocs with YOLO, and drive around obstacles with the ultrasonic sensor.

ESP32:  idf.py -DBENCH_TEST=follow build flash monitor
Laptop: python modes/follow_yolo.py   (from vision/, venv active, best.pt in vision/)

Keys (click the window first):
    space  arm / disarm   (starts DISARMED)
    a      obstacle avoidance on/off
    , / .  lower / raise the YOLO confidence threshold
    q/Esc  quit           (the ESP32 stops ~300 ms after commands stop)

States:
    FOLLOW  crocs seen: turn to face them, drive to keep them at the yellow line
    SEARCH  crocs lost for a while: turn in steps (stop, look, turn...) toward where they went
    AVOID   something close in front but the crocs are further away = an obstacle:
            back up, turn toward the crocs' side, drive past, then search again
The ESP32 also refuses to drive forward when the sonar reads < 25 cm, whatever we send.
"""
import struct
import socket
import time
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

from turret import ESP_IP, ESP_PORT, LISTEN_PORT, kd, ki, kp, pixel_to_angle, read_packets

HEADER  = struct.Struct('<HBBIff')   # frameId, chunkIndex, chunkCount, frameLen, heading, distanceCm
SEND_HZ = 20
MODEL   = Path(__file__).resolve().parent.parent / "best.pt"

# ---- detection ----
CONF        = 0.5    # YOLO confidence threshold (change live with , and .)
SECOND_SHOE = 0.6    # 2nd box counts as the other shoe if its confidence >= 60% of the best one's
SMOOTH      = 0.5    # how much of each new target heading to take

# ---- follow (same idea as turret.py: distance from where the shoe's bottom edge is) ----
FOLLOW_STOP_Y    = 0.75
FOLLOW_DEADZONE  = 0.05
FOLLOW_GAIN      = 3.0
FOLLOW_MAX_FWD   = 0.6
FOLLOW_MAX_BACK  = 0.4
FOLLOW_MAX_ANGLE = 15.0   # only drive when the crocs are within this many degrees of centre
LOST_S           = 0.4    # no crocs this long -> stop driving

# ---- search ----
SEARCH_AFTER_S  = 1.5     # no crocs this long -> start searching
SEARCH_STEP_DEG = 30.0    # turn this far...
SEARCH_PAUSE_S  = 0.8     # ...then hold still this long to look (a moving camera blurs)

# ---- obstacle avoidance ----
AVOID_CM      = 40.0      # sonar closer than this while the crocs look further away = obstacle
AVOID_BACK_S  = 0.5       # 1) reverse this long
AVOID_BACK    = -0.4
AVOID_TURN    = 50.0      # 2) turn this many degrees (toward the crocs' side)
AVOID_TURN_S  = 1.2       #    (give up waiting for the turn after this long)
AVOID_PASS_S  = 1.0       # 3) drive forward this long (the ESP32 still stops it if blocked)
AVOID_PASS    = 0.5


def detect(model, frame, conf):
    """-> (target_x or None, bottom_edge_0to1 or None, boxes [(x1, y1, x2, y2, conf)])"""
    r = model(frame, imgsz=320, conf=conf, verbose=False)[0]
    boxes = sorted(((*b, c) for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist())),
                   key=lambda b: b[4], reverse=True)[:2]
    if not boxes:
        return None, None, []
    if len(boxes) == 2 and boxes[1][4] < SECOND_SHOE * boxes[0][4]:
        boxes = boxes[:1]                                   # 2nd box too unsure: ignore it
    target_x = sum((b[0] + b[2]) / 2 for b in boxes) / len(boxes)   # between both shoes
    bottom = max(b[3] for b in boxes) / frame.shape[0]
    return target_x, bottom, boxes


def main():
    print(f"loading {MODEL} ...")
    model = YOLO(str(MODEL))
    model(np.zeros((240, 320, 3), np.uint8), imgsz=320, verbose=False)   # warm-up: 1st call is slow

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", LISTEN_PORT))

    def send_gains():
        sock.sendto(struct.pack('<fff', kp, ki, kd), (ESP_IP, ESP_PORT))

    current_id, chunks, chunk_meta = None, {}, (0.0, 999.0)
    heading, distance = 0.0, 999.0
    target, speed = None, 0.0
    armed, avoid_on, conf = False, True, CONF
    state = "SEARCH"
    last_seen = 0.0
    croc_side = 1.0               # +1 = crocs were last seen on the left, -1 = right
    last_search_step = 0.0
    avoid_phase, avoid_t0 = None, 0.0
    last_send = last_gains = last_report = time.monotonic()
    frames = shown_fps = 0
    infer_ms = 0.0

    print(__doc__.split("Keys")[1].split("States")[0])
    send_gains()

    while True:
        # ---------- receive: newest complete frame only ----------
        latest_jpeg = None
        for packet in read_packets(sock, 0.02):
            if len(packet) < HEADER.size:
                continue
            frame_id, index, count, frame_len, hdg, dist = HEADER.unpack_from(packet)
            if frame_id != current_id:
                current_id, chunks, chunk_meta = frame_id, {}, (hdg, dist)
            chunks[index] = packet[HEADER.size:]
            if len(chunks) == count:
                jpeg = b"".join(chunks[i] for i in range(count))
                chunks = {}
                if len(jpeg) == frame_len:
                    latest_jpeg, latest_meta = jpeg, chunk_meta

        frame = None
        if latest_jpeg is not None:
            frame = cv2.imdecode(np.frombuffer(latest_jpeg, np.uint8), cv2.IMREAD_COLOR)
            heading, distance = latest_meta

        now = time.monotonic()

        # ---------- detect ----------
        if frame is not None:
            frames += 1
            h, w = frame.shape[:2]
            t0 = time.perf_counter()
            croc_x, bottom, boxes = detect(model, frame, conf)
            infer_ms = 0.9 * infer_ms + 0.1 * (time.perf_counter() - t0) * 1000

            offset = None
            if croc_x is not None:
                offset = pixel_to_angle(croc_x, w)
                last_seen = now
                if abs(offset) > 3:
                    croc_side = 1.0 if offset > 0 else -1.0

            # ---- decide (AVOID runs on its own timer below, ignoring the camera) ----
            if state != "AVOID":
                if croc_x is not None:
                    state = "FOLLOW"
                    raw = heading + offset
                    target = raw if target is None else target + SMOOTH * (raw - target)

                    speed = 0.0
                    if abs(offset) < FOLLOW_MAX_ANGLE:
                        error = FOLLOW_STOP_Y - bottom        # + = too far away
                        if abs(error) > FOLLOW_DEADZONE:
                            speed = max(-FOLLOW_MAX_BACK, min(FOLLOW_MAX_FWD, FOLLOW_GAIN * error))

                    # Something close in front, but the crocs are still far = obstacle in the way.
                    crocs_far = bottom < FOLLOW_STOP_Y - 0.15
                    if armed and avoid_on and distance < AVOID_CM and crocs_far:
                        state, avoid_phase, avoid_t0 = "AVOID", "back", now
                        print(f"obstacle at {distance:.0f} cm: avoiding")

            # ---- draw ----
            view = frame.copy()
            cv2.line(view, (w // 2, 0), (w // 2, h), (255, 0, 0), 1)
            cv2.line(view, (0, int(FOLLOW_STOP_Y * h)), (w, int(FOLLOW_STOP_Y * h)), (0, 255, 255), 1)
            for x1, y1, x2, y2, c in boxes:
                cv2.rectangle(view, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
                cv2.putText(view, f"{c:.2f}", (int(x1), int(y1) - 3),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
            view = cv2.resize(view, (w * 2, h * 2), interpolation=cv2.INTER_NEAREST)
            lines = [("ARMED " if armed else "disarmed (space)  ") + state,
                     f"speed {speed:+.2f}  heading {heading:+6.1f}  target {target or 0:+6.1f}",
                     f"sonar {distance:5.0f} cm  avoid {'on' if avoid_on else 'OFF'} (a)",
                     f"conf {conf:.2f} (, .)  yolo {infer_ms:.0f} ms  {shown_fps} fps"]
            for i, text in enumerate(lines):
                colour = (0, 0, 255) if (i == 0 and armed) else (255, 255, 255)
                cv2.putText(view, text, (10, 25 + 25 * i), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, colour, 2, cv2.LINE_AA)
            cv2.imshow("follow", view)

        # ---------- time-based behaviour ----------
        if state == "AVOID":
            elapsed = now - avoid_t0
            if avoid_phase == "back":
                speed = AVOID_BACK                         # target unchanged: reverse straight
                if elapsed > AVOID_BACK_S:
                    avoid_phase, avoid_t0 = "turn", now
                    target = heading + croc_side * AVOID_TURN
            elif avoid_phase == "turn":
                speed = 0.0
                if abs(target - heading) < 5 or elapsed > AVOID_TURN_S:
                    avoid_phase, avoid_t0 = "pass", now
            elif avoid_phase == "pass":
                speed = AVOID_PASS
                if elapsed > AVOID_PASS_S:
                    # Crocs are now behind the obstacle's edge, back the way we turned.
                    state, avoid_phase, speed = "SEARCH", None, 0.0
                    croc_side = -croc_side
                    last_search_step = 0.0
        elif now - last_seen > SEARCH_AFTER_S:
            state, speed = "SEARCH", 0.0
            if now - last_search_step > SEARCH_PAUSE_S and abs((target or heading) - heading) < 5:
                target = heading + croc_side * SEARCH_STEP_DEG    # turn, then pause to look
                last_search_step = now
        elif now - last_seen > LOST_S:
            speed = 0.0                                    # briefly lost: hold still, keep facing

        # ---------- send ----------
        if armed and target is not None and now - last_send >= 1.0 / SEND_HZ:
            sock.sendto(struct.pack('<ff', speed, target), (ESP_IP, ESP_PORT))
            last_send = now
        if now - last_gains >= 1.0:
            send_gains()
            last_gains = now
        if now - last_report >= 1.0:
            shown_fps, frames, last_report = frames, 0, now

        # ---------- keys ----------
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            break
        elif key == ord(' '):
            armed = not armed
            target, speed, state = heading, 0.0, "SEARCH"
            print("ARMED" if armed else "disarmed")
        elif key == ord('a'):
            avoid_on = not avoid_on
            print(f"avoidance {'on' if avoid_on else 'off'}")
        elif key in (ord(','), ord('.')):
            conf = min(0.95, max(0.05, conf + (0.05 if key == ord('.') else -0.05)))
            print(f"conf {conf:.2f}")

    cv2.destroyAllWindows()
    print("stopped (the ESP32 failsafe stops the car in ~300 ms)")


if __name__ == "__main__":
    main()
