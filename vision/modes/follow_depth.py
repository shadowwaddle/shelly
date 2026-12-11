"""Follow the pink crocs (YOLO) and steer around obstacles (Depth Anything V2) at the same time.

ESP32:  idf.py -DBENCH_TEST=follow build flash monitor     (mode_follow.cpp: sonar in the header,
                                                            refuses to drive into < 25 cm)
Laptop (from vision/, venv active, best.pt in vision/):
    python modes/follow_depth.py                           # drive the car
    python modes/follow_depth.py --replay 20261204_123735  # run the same brain on a recording
    python modes/follow_depth.py --replay 20261204_123735 --save   # ...and save a video

Keys: space arm/disarm (starts DISARMED) | a avoidance on/off | , . YOLO confidence
      [ ] follow distance (stop line further / closer) | q quit
      (replay: space pause, n next recording)

How it decides, every frame:
  1. YOLO finds the crocs -> goal direction (remembered as an absolute gyro heading, so
     it stays right while the car turns or the crocs are briefly hidden).
  2. Depth Anything -> per-column "how far is it open" -> for every direction, the
     corridor the car's width needs (a sliding minimum over neighbouring columns).
  3. Goal corridor open (or the crocs are right there)? -> head for the crocs.
     Blocked? -> pick the open direction closest to the crocs and commit to it for a
     moment (DETOUR_HOLD_S), so it doesn't swing straight back into what it avoided.
     Nothing open? -> stop and turn in place toward the crocs' side.
  4. Speed: follow distance from the crocs' bottom edge (like turret.py), capped by how
     open the chosen corridor is and by the ultrasonic. Turns first, drives once facing.
"""
import csv
import socket
import struct
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO

from depthspace import DepthSpace
from turret import ESP_IP, ESP_PORT, HFOV_DEG, LISTEN_PORT, kd, ki, kp, pixel_to_angle, read_packets

HEADER  = struct.Struct('<HBBIff')   # must match mode_follow.cpp
SEND_HZ = 30
VISION  = Path(__file__).resolve().parent.parent
MODEL   = VISION / "best.pt"

# ---- crocs ----
CONF        = 0.5
SECOND_SHOE = 0.6     # 2nd box counts if its confidence >= 60% of the best
# Kalman tracking (constant-velocity model) of the crocs' bearing and bottom edge
BEARING_R  = 3.0 ** 2   # measurement noise: YOLO's aim point jitters ~3 deg
BEARING_Q  = 3000.0     # how quickly the crocs can change angular speed ((deg/s^2)^2 per s)
BOTTOM_R   = 0.02 ** 2  # bottom edge jitters ~2% of the image height
BOTTOM_Q   = 0.05
GATE_SIGMA = 3.0        # detections further than 3 sigma (and GATE_MIN_DEG) from the prediction
GATE_MIN_DEG = 30.0     #   are ignored as false positives...
GATE_RESET = 2          # ...unless that many come in a row (then they're real: re-lock onto them)
VEL_DECAY_S = 0.8       # unseen: the predicted motion fades out over about this long
MAX_BEARING_VEL = 90.0  # deg/s cap on the predicted angular speed
LEAD_S     = 0.15       # aim this far ahead in time: makes up for camera + Wi-Fi + processing lag
SWING_LEAD_S = 0.45     # turning: aim this far ahead along the way you're walking ("swing big")
MAX_SWING_DEG = 30.0    #   ...but never more than this past where you are now
TARGET_DEADBAND = 2.0 # don't move the heading target for changes smaller than this (deg):
                      # stops the PID chasing YOLO's box noise
LOST_S      = 0.5     # crocs unseen this long -> stop following forward
SEARCH_AFTER_S  = 1.0
SEARCH_STEP_DEG = 30.0    # (after the scan below finds nothing: turn in steps all the way round)
SCAN_OFFSETS    = (30, -30, 60, -60)   # lost: look side to side around where they were last,
                                       # wider each time, starting on the side they went
SEARCH_PAUSE_S  = 0.6     # sit still this long after each step: YOLO only sees you in sharp frames

# ---- follow distance (bottom edge of the crocs in the image, 0 top .. 1 bottom) ----
STOP_Y    = 0.85      # stop when the crocs' bottom edge reaches this line (bigger = closer)
DEADZONE  = 0.05
GAIN      = 3.0
MAX_FWD   = 0.85
MAX_BACK  = 0.3
MIN_MOVE  = 0.3       # motors don't turn below this: commands are mapped onto MIN_MOVE..1
ACCEL     = 2.5       # speed changes by at most this per second (smooth)...
DECEL     = 6.0       # ...slowing down is allowed faster (safety stops are instant)
MAX_TURN_RATE = 120.0  # deg/s: the heading we send moves at most this fast. Whipping around
                       # blurs the camera so badly YOLO can't see the crocs (test5).
TURN_SLOW_DEG = 55.0  # drive while turning: forward speed fades to 0 at this steering angle

# ---- obstacles (openness: 0 = blocked at the car, 1 = open to the horizon) ----
CAR_HALF   = 0.12     # half the car's width, as a fraction of image width (corridor check)
CLEAR      = 0.45     # a direction is "open" if its corridor is at least this open
STOP_OPEN  = 0.15     # corridor ahead below this -> no forward driving
SLOW_OPEN  = 0.55     # ...between STOP and SLOW: speed scales up linearly
DETOUR_SPEED  = 0.55
DETOUR_HOLD_S = 0.8   # keep a detour heading this long before reconsidering the crocs
BLOCKED_TURN  = 35.0  # nothing open: turn this far in place
SONAR_STOP = 25.0     # cm (the ESP32 enforces this too)
SONAR_SLOW = 50.0     # cm: cap speed below this
SONAR_SLOW_SPEED = 0.3
VIDEO_TIMEOUT_S = 0.3 # no new frame this long -> speed 0 (never drive on a frozen picture)
BOX_WIDEN  = 0.3      # widen croc boxes by this much when ignoring them (legs are wider)
IN_FRONT   = 0.05     # an obstacle only blocks the crocs if it's nearer than them by this much


class CVKalman:
    """Kalman filter for one quantity moving at roughly constant speed.
    State: [position, velocity]. predict() moves it forward in time (and grows the
    uncertainty), update() pulls it toward a measurement, weighted by how much
    the filter trusts the prediction vs. the measurement."""

    def __init__(self, q, r):
        self.q, self.r = q, r
        self.x = None              # [pos, vel]
        self.P = None              # 2x2 covariance (uncertainty)

    def reset(self, z):
        self.x = np.array([z, 0.0])
        self.P = np.diag([self.r, self.q])

    def predict(self, dt, decay_s=None, vmax=None):
        if self.x is None or dt <= 0:
            return
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        if decay_s:
            self.x[1] *= np.exp(-dt / decay_s)
        if vmax:
            self.x[1] = np.clip(self.x[1], -vmax, vmax)

    def gate(self, z, sigmas, minimum):
        return abs(z - self.x[0]) <= max(minimum, sigmas * np.sqrt(self.P[0, 0] + self.r))

    def update(self, z):
        S = self.P[0, 0] + self.r                  # predicted measurement variance
        K = self.P[:, 0] / S                       # Kalman gain
        self.x = self.x + K * (z - self.x[0])
        self.P = self.P - np.outer(K, self.P[0, :])


def angle_to_col(angle, w):
    """Inverse of pixel_to_angle: degrees (left +) -> column."""
    focal = (w / 2) / np.tan(np.radians(HFOV_DEG / 2))
    return w / 2 - focal * np.tan(np.radians(angle))


def detect(model, frame, conf):
    """-> (croc_x, bottom 0..1, boxes [(x1, y1, x2, y2, conf)]) or (None, None, [])"""
    r = model(frame, imgsz=320, conf=conf, verbose=False)[0]
    boxes = sorted(((*b, c) for b, c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist())),
                   key=lambda b: b[4], reverse=True)[:2]
    if not boxes:
        return None, None, []
    if len(boxes) == 2 and boxes[1][4] < SECOND_SHOE * boxes[0][4]:
        boxes = boxes[:1]
    x = sum((b[0] + b[2]) / 2 for b in boxes) / len(boxes)
    return x, max(b[3] for b in boxes) / frame.shape[0], boxes


class Brain:
    """All decisions. Same code for the live car and for --replay."""

    def __init__(self, yolo, depth):
        self.yolo, self.depth = yolo, depth
        self.pool = ThreadPoolExecutor(1)
        self.conf, self.avoid_on = CONF, True
        self.kf_bearing = CVKalman(BEARING_Q, BEARING_R)   # crocs' absolute heading (deg)
        self.kf_bottom = CVKalman(BOTTOM_Q, BOTTOM_R)      # crocs' bottom edge (0..1)
        self.kf_t, self.rejects = None, 0
        self.cmd = None             # heading actually sent (rate-limited version of target)
        self.goal = None            # = kf_bearing position (absolute heading of the crocs, deg)
        self.goal_vel = 0.0         # = kf_bearing velocity (deg/s)
        self.bottom_vel = 0.0
        self.croc_side = 1.0        # +1 left, -1 right: where they were last seen
        self.last_seen = -1e9
        self.bottom = None
        self.detour, self.detour_until = None, 0.0
        self.last_search = None
        self.scan_center, self.scan_i = None, 0
        self.target = None
        self.state = "SEARCH"
        self.moving = False         # follow hysteresis: currently closing the distance?
        self.speed_out, self.last_t = 0.0, None   # smoothed speed, before the motor mapping
        self.debug = {}

    def step(self, frame, heading, distance, now):
        """-> (speed, target_heading). frame may be None (no new frame: keep going)."""
        if frame is not None:
            self._see(frame, heading, now)
        return self._decide(heading, distance, now)

    # ---------- perception ----------
    def _see(self, frame, heading, now):
        h, w = frame.shape[:2]
        fut = self.pool.submit(self.depth.infer, frame) if self.avoid_on else None   # GPU...
        croc_x, bottom, boxes = detect(self.yolo, frame, self.conf)                  # ...CPU, in parallel
        if croc_x is not None:
            off = pixel_to_angle(croc_x, w)
            z = heading + off                       # where the crocs are, in gyro degrees
            self._predict(now)
            kb = self.kf_bearing
            if kb.x is None or now - self.last_seen > SEARCH_AFTER_S or self.rejects >= GATE_RESET:
                kb.reset(z)                          # (re)acquire
                self.kf_bottom.reset(bottom)
                self.rejects, accepted = 0, True
            elif kb.gate(z, GATE_SIGMA, GATE_MIN_DEG):
                kb.update(z)
                self.kf_bottom.update(bottom)
                self.rejects, accepted = 0, True
            else:
                self.rejects, accepted = self.rejects + 1, False   # implausible jump: ignore
            if accepted:
                self.last_seen = now
                if abs(off) > 3:
                    self.croc_side = 1.0 if off > 0 else -1.0
            self._sync()

        if fut is not None:
            wide = []
            for x1, y1, x2, y2, _ in boxes:
                pad = BOX_WIDEN * (x2 - x1)
                wide.append((x1 - pad, y1, x2 + pad, y2))
            prof, obs = self.depth.update(frame, wide, depth=fut.result())
            opn = self.depth.openness(h)
            k = int(2 * CAR_HALF * w) | 1
            erode = lambda v: cv2.erode(v.astype(np.float32).reshape(1, -1), np.ones((1, k), np.uint8),
                                        borderType=cv2.BORDER_REPLICATE).ravel()
            corridor = erode(opn)          # 0..1 of "open to the horizon": for choosing directions
            corridor_raw = erode(prof)     # same units as the crocs' 1 - bottom: for "in front of them?"
        else:
            prof = opn = corridor = corridor_raw = np.ones(w, np.float32)
            obs = np.zeros((h, w), np.uint8)
        self.w = w
        self.debug.update(frame=frame, boxes=boxes, profile=prof, obstacles=obs,
                          corridor=corridor, corridor_raw=corridor_raw, croc_x=croc_x)

    # ---------- tracking ----------
    def _predict(self, now):
        dt = 0.0 if self.kf_t is None else min(now - self.kf_t, 0.5)
        self.kf_t = now
        unseen = now - self.last_seen > 0.15
        self.kf_bearing.predict(dt, VEL_DECAY_S if unseen else None, MAX_BEARING_VEL)
        self.kf_bottom.predict(dt, VEL_DECAY_S if unseen else None, 1.0)
        # Moving sideways when lost? Search that way.
        if self.kf_bearing.x is not None and abs(self.kf_bearing.x[1]) > 8:
            self.croc_side = float(np.sign(self.kf_bearing.x[1]))
        self._sync()

    def _sync(self):
        if self.kf_bearing.x is not None:
            self.goal, self.goal_vel = (float(v) for v in self.kf_bearing.x)
            self.bottom, self.bottom_vel = (float(v) for v in self.kf_bottom.x)

    def reset(self):
        self.__init__(self.yolo, self.depth)
        self.depth.fit = self.depth.profile = None
        self.depth.history = []

    # ---------- decision ----------
    def _decide(self, heading, distance, now):
        if "corridor" not in self.debug:
            return 0.0, heading
        self._predict(now)
        w, corridor = self.w, self.debug["corridor"]
        col_angle = np.array([pixel_to_angle(c, w) for c in range(w)])
        seen = now - self.last_seen < LOST_S
        want, steer, safety_stop = 0.0, 0.0, False

        def open_at(angle, raw=False):
            c = int(np.clip(angle_to_col(angle, w), 0, w - 1))
            return (self.debug["corridor_raw"] if raw else corridor)[c]

        # Is the way to the crocs clear UP TO the crocs? (Their owner's legs and anything
        # behind them are at the crocs' distance or further, so they don't count.)
        def clear_to_crocs(angle):
            return seen and open_at(angle, raw=True) >= (1 - self.bottom) - IN_FRONT

        if self.goal is None or now - self.last_seen > SEARCH_AFTER_S:
            # ---- SEARCH: turn in steps toward where the crocs went, look, repeat ----
            self.state, self.detour, self.moving = "SEARCH", None, False
            if self.scan_center is None:             # just lost them: start a fresh scan
                self.scan_center = heading if self.goal is None else self.goal
                self.scan_i, self.target, self.last_search = 0, None, None
            arrived = self.target is not None and abs(self.target - heading) < 5
            if arrived and self.last_search is None:
                self.last_search = now               # stopped turning: start the look-pause
            if self.target is None or (arrived and now - self.last_search > SEARCH_PAUSE_S):
                if self.scan_i < len(SCAN_OFFSETS):  # side to side around the last spot...
                    self.target = self.scan_center + self.croc_side * SCAN_OFFSETS[self.scan_i]
                else:                                # ...then the full circle
                    self.target = heading + self.croc_side * SEARCH_STEP_DEG
                self.scan_i += 1
                self.last_search = None
            steer = self.target - heading

        elif not seen:
            # ---- briefly lost: turn to where the filter PREDICTS they are now (they
            # usually walked out of the side of the picture), but never drive blind ----
            self.state, self.detour, self.moving = "LOST", None, False
            self.scan_center = None
            steer = self.goal - heading

        else:
            self.scan_center = None
            swing = float(np.clip(self.goal_vel * SWING_LEAD_S, -MAX_SWING_DEG, MAX_SWING_DEG))
            goal_angle = self.goal + swing - heading     # aim ahead along the way they're walking
            close = self.bottom > STOP_Y - 0.1
            in_view = abs(goal_angle) < HFOV_DEG / 2

            if self.detour is not None and now < self.detour_until and open_at(self.detour - heading) >= STOP_OPEN:
                self.state, steer = "DETOUR", self.detour - heading      # keep the committed detour
            elif (not self.avoid_on or close or not in_view or open_at(goal_angle) >= CLEAR
                  or clear_to_crocs(goal_angle)):
                self.state, steer, self.detour = "FOLLOW", goal_angle, None
            else:
                ok = corridor >= CLEAR
                if ok.any():
                    # open direction closest to the crocs; small bonus for the side we last
                    # detoured to (stops left/right dithering)
                    cost = np.abs(col_angle - goal_angle)
                    if self.detour is not None:
                        cost -= 5.0 * (np.sign(col_angle) == np.sign(self.detour - heading))
                    c = int(np.argmin(np.where(ok, cost, np.inf)))
                    steer = float(col_angle[c])
                    self.state = "DETOUR"
                    self.detour, self.detour_until = heading + steer, now + DETOUR_HOLD_S
                elif self.bottom > STOP_Y - 0.2:
                    # Blocked, but the crocs are close: what's in the way is almost
                    # certainly their owner's legs. Stay, keep facing them.
                    self.state, steer = "WAIT", goal_angle
                else:
                    self.state, steer = "BLOCKED", self.croc_side * BLOCKED_TURN

            if self.state == "FOLLOW":
                err = STOP_Y - (self.bottom + self.bottom_vel * LEAD_S)   # + = too far away
                # Hysteresis: start only when clearly off, stop only when clearly there.
                if abs(err) > 1.6 * DEADZONE:
                    self.moving = True
                elif abs(err) < 0.6 * DEADZONE:
                    self.moving = False
                if self.moving:
                    want = float(np.clip(GAIN * err, -MAX_BACK, MAX_FWD))
            else:
                self.moving = False
                if self.state == "DETOUR":
                    want = DETOUR_SPEED

        # ---- drive while turning: fade forward speed with the steering angle ----
        if want > 0:
            want *= float(np.clip(1 - abs(steer) / TURN_SLOW_DEG, 0, 1))

        # ---- obstacle caps (forward only; reversing and turning are always allowed) ----
        if want > 0:
            following = self.state == "FOLLOW" and clear_to_crocs(steer)
            if self.avoid_on and not following:
                want = min(want, float(np.clip((open_at(steer) - STOP_OPEN) / (SLOW_OPEN - STOP_OPEN),
                                               0, 1)) * MAX_FWD)
            if distance < SONAR_SLOW and not following:   # following: the sonar sees the legs
                want = min(want, SONAR_SLOW_SPEED)
            if distance < SONAR_STOP:
                want, safety_stop = 0.0, True

        # ---- smooth the speed (ramps), except safety stops which are instant ----
        dt = 0.0 if self.last_t is None else min(now - self.last_t, 0.2)
        self.last_t = now
        if safety_stop or self.state in ("LOST", "SEARCH", "WAIT", "BLOCKED"):
            self.speed_out = 0.0 if want == 0 else want
        else:
            step = want - self.speed_out
            limit = (ACCEL if abs(want) > abs(self.speed_out) else DECEL) * dt
            self.speed_out += float(np.clip(step, -limit, limit))

        # ---- motor mapping: 0 stays 0, anything else lands in MIN_MOVE..1 ----
        v = self.speed_out
        speed = 0.0 if abs(v) < 0.03 else float(np.sign(v) * (MIN_MOVE + (1 - MIN_MOVE) * min(abs(v), 1)))

        # ---- heading target, with a deadband against box noise ----
        new_target = heading + steer
        if self.target is None or abs(new_target - self.target) > TARGET_DEADBAND or self.state == "SEARCH":
            self.target = new_target

        # ---- turn-rate limit: the sent heading slides toward the target, no snapping ----
        if self.cmd is None or abs(self.cmd - heading) > 90:
            self.cmd = heading
        self.cmd += float(np.clip(self.target - self.cmd, -MAX_TURN_RATE * dt, MAX_TURN_RATE * dt))

        self.debug.update(state=self.state, speed=speed, steer=steer, distance=distance)
        return speed, self.cmd

    # ---------- drawing ----------
    def draw(self, heading, armed=None):
        dbg = self.debug
        frame = dbg["frame"]
        h, w = frame.shape[:2]
        view = frame.copy()
        tint = view.copy()
        tint[dbg["obstacles"] > 0] = (0, 0, 255)
        view = cv2.addWeighted(view, 0.7, tint, 0.3, 0)
        prof = dbg["profile"]
        pts = np.array([[x, int(h - 1 - p * (h - 1))] for x, p in enumerate(prof)], np.int32)
        cv2.polylines(view, [pts], False, (0, 255, 0), 2)
        # corridor openness along the bottom: green = open, red = blocked
        for x, v in enumerate(dbg["corridor"]):
            colour = (0, 200, 0) if v >= CLEAR else (0, 165, 255) if v >= STOP_OPEN else (0, 0, 255)
            cv2.line(view, (x, h - 6), (x, h - 1), colour, 1)
        for x1, y1, x2, y2, c in dbg["boxes"]:
            cv2.rectangle(view, (int(x1), int(y1)), (int(x2), int(y2)), (255, 0, 255), 2)
        cv2.line(view, (0, int(STOP_Y * h)), (w, int(STOP_Y * h)), (0, 255, 255), 1)
        # goal (crocs) and chosen direction
        # Where the crocs are (solid) or were last seen (hollow, while LOST). Hidden when searching.
        if self.goal is not None and dbg.get("state") not in ("SEARCH", None):
            gx = int(np.clip(angle_to_col(self.goal - heading, w), 0, w - 1))
            if dbg.get("state") == "LOST":
                cv2.rectangle(view, (gx - 3, 0), (gx + 3, 20), (255, 0, 255), 1)
            else:
                cv2.line(view, (gx, 0), (gx, 20), (255, 0, 255), 3)
        if "steer" in dbg and dbg["steer"] is not None:
            sx = int(np.clip(angle_to_col(dbg["steer"], w), 0, w - 1))
            sp = dbg.get("speed", 0)
            cv2.arrowedLine(view, (w // 2, h - 10), (sx, int(h - 10 - 40 - 80 * max(sp, 0))),
                            (255, 255, 255), 2, tipLength=0.2)

        depth = self.depth.depth
        dview = (cv2.applyColorMap(cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8),
                                   cv2.COLORMAP_INFERNO) if depth is not None and self.avoid_on
                 else np.zeros_like(view))
        both = cv2.resize(np.hstack([view, dview]), None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        head = "" if armed is None else ("ARMED  " if armed else "disarmed (space)  ")
        lines = [f"{head}{dbg.get('state', '')}",
                 f"speed {dbg.get('speed', 0):+.2f}  steer {dbg.get('steer') or 0:+5.1f} deg",
                 f"sonar {dbg.get('distance', 999):4.0f} cm   avoid {'on' if self.avoid_on else 'OFF'}"
                 f"   conf {self.conf:.2f}"]
        for i, t in enumerate(lines):
            colour = (0, 0, 255) if (i == 0 and armed) else (255, 255, 255)
            cv2.putText(both, t, (10, 28 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2, cv2.LINE_AA)
        return both


def make_brain():
    print("loading YOLO + Depth Anything ...")
    yolo = YOLO(str(MODEL))
    depth = DepthSpace()
    blank = np.zeros((240, 320, 3), np.uint8)
    yolo(blank, imgsz=320, verbose=False)        # warm-up: first calls are slow
    depth.infer(blank)
    return Brain(yolo, depth)


def handle_common_keys(key, brain):
    global STOP_Y
    if key in (ord('['), ord(']')):
        STOP_Y = float(np.clip(STOP_Y + (0.02 if key == ord(']') else -0.02), 0.4, 0.98))
        print(f"follow stop line {STOP_Y:.2f}  (bigger = gets closer)")
    elif key == ord('a'):
        brain.avoid_on = not brain.avoid_on
        print(f"avoidance {'on' if brain.avoid_on else 'OFF'}")
    elif key in (ord(','), ord('.')):
        brain.conf = float(np.clip(brain.conf + (0.05 if key == ord('.') else -0.05), 0.05, 0.95))
        print(f"conf {brain.conf:.2f}")


# ---------------------------------------------------------------------------
def replay(names, save):
    brain = make_brain()
    for name in names:
        folder = VISION / "recordings" / name
        files = sorted(folder.glob("*.jpg"))
        headings = {}
        if (folder / "log.csv").exists():
            with open(folder / "log.csv") as f:
                for row in csv.DictReader(f):
                    headings[int(row["frame"])] = (float(row["heading"]), float(row["time_s"]))
        print(f"{name}: {len(files)} frames")
        writer, paused, i = None, False, 0
        brain.reset()
        while i < len(files):
            frame = cv2.imread(str(files[i]))
            heading, t = headings.get(i, (0.0, i / 20))
            brain.step(frame, heading, 999.0, t)       # no sonar in recordings
            view = brain.draw(heading)
            cv2.putText(view, f"{name} {i}/{len(files)}", (10, view.shape[0] - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            if save:
                if writer is None:
                    out = VISION / "follow_out"
                    out.mkdir(exist_ok=True)
                    writer = cv2.VideoWriter(str(out / f"{name}.mp4"), cv2.VideoWriter_fourcc(*"avc1"),
                                             20, (view.shape[1], view.shape[0]))
                writer.write(view)
            if "--headless" in sys.argv:
                i += 1
                continue
            cv2.imshow("follow_depth (replay)", view)
            key = cv2.waitKey(0 if paused else 1) & 0xFF
            if key in (ord('q'), 27):
                return
            if key == ord(' '):
                paused = not paused
            if key == ord('n'):
                break
            handle_common_keys(key, brain)
            if not paused or key == ord('.'):
                i += 1
        if writer:
            writer.release()
            print(f"  saved {VISION / 'follow_out' / (name + '.mp4')}")


def live():
    brain = make_brain()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # Big receive buffer: while YOLO + depth run (~25 ms) packets queue up here instead of
    # being dropped (one dropped packet = the whole frame is lost).
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind(("0.0.0.0", LISTEN_PORT))
    last_warn = [0.0]

    def send(data):
        """Send to the ESP32; if it isn't on the network (yet), warn every 2 s instead of crashing."""
        try:
            sock.sendto(data, (ESP_IP, ESP_PORT))
        except OSError as e:
            if time.monotonic() - last_warn[0] > 2.0:
                print(f"can't reach the ESP32 at {ESP_IP} ({e.strerror}): is it on the hotspot? "
                      f"Check the IP it prints in the monitor vs ESP_IP in turret.py")
                last_warn[0] = time.monotonic()

    send_gains = lambda: send(struct.pack('<fff', kp, ki, kd))
    send_gains()

    current_id, chunks, meta = None, {}, (0.0, 999.0)
    heading, distance = 0.0, 999.0
    armed = False
    last_send = last_gains = last_fps = last_frame = time.monotonic()
    frozen = False
    frames = fps = 0
    print(__doc__.split("Keys")[1].split("How")[0])

    while True:
        latest = None
        for packet in read_packets(sock, 0.01):
            if len(packet) < HEADER.size:
                continue
            fid, idx, count, flen, hdg, dist = HEADER.unpack_from(packet)
            if fid != current_id:
                current_id, chunks, meta = fid, {}, (hdg, dist)
            chunks[idx] = packet[HEADER.size:]
            if len(chunks) == count:
                jpeg = b"".join(chunks[k] for k in range(count))
                chunks = {}
                if len(jpeg) == flen:
                    latest, latest_meta = jpeg, meta

        frame = None
        if latest is not None:
            frame = cv2.imdecode(np.frombuffer(latest, np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                heading, distance = latest_meta
                frames += 1
                gap = time.monotonic() - last_frame
                last_frame = time.monotonic()
                if frozen:
                    print(f"video back after {gap:.1f} s")
                    frozen = False

        now = time.monotonic()
        speed, target = brain.step(frame, heading, distance, now)
        if now - last_frame > VIDEO_TIMEOUT_S:
            speed = 0.0          # frozen video: hold still (keep the heading) until frames return
            if not frozen:
                print(f"VIDEO FROZEN (no frame for {VIDEO_TIMEOUT_S} s): stopping")
                frozen = True
        if frame is not None:
            view = brain.draw(heading, armed)
            cv2.putText(view, f"{fps} fps", (view.shape[1] - 90, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow("follow_depth", view)

        if armed and now - last_send >= 1.0 / SEND_HZ:
            send(struct.pack('<ff', speed, target))
            last_send = now
        if now - last_gains >= 1.0:
            send_gains()
            last_gains = now
        if now - last_fps >= 1.0:
            fps, frames, last_fps = frames, 0, now

        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            break
        if key == ord(' '):
            armed = not armed
            brain.target, brain.cmd, brain.detour = heading, None, None
            print("ARMED" if armed else "disarmed")
        handle_common_keys(key, brain)

    cv2.destroyAllWindows()
    print("stopped (the ESP32 failsafe stops the car in ~300 ms)")


if __name__ == "__main__":
    if "--replay" in sys.argv:
        names = [a for a in sys.argv[sys.argv.index("--replay") + 1:] if not a.startswith("--")]
        if not names:
            names = sorted(p.name for p in (VISION / "recordings").iterdir()
                           if p.is_dir() and any(p.glob("*.jpg")))
        replay(names, "--save" in sys.argv)
    else:
        live()
