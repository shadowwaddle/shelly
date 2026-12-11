"""Turret mode: the car spins in place to keep the pink shoes in the middle.

Run (from vision/, with the venv active):
    python modes/turret.py
then flash/reset the ESP32 with:  idf.py -DBENCH_TEST=turret build flash monitor

Keys (click the camera window first):
    space  arm / disarm   (starts DISARMED: the car won't move until you press it)
    1 / 2  Kp down / up
    3 / 4  Kd down / up
    click  on the shoe in the camera window: set the pink sliders from its colour
    f      follow on/off: also drive forward/back to keep the shoe at the yellow line
    w      grey-world white balance on/off (on by default: removes the pink/purple tint)
    m      switch mask: R-G (default, good for pastel pink on grey) / HSV
    , / .  test without pink: move the target 30 deg left / right (when armed)
    p      print the current thresholds (to copy into the settings below)
    q/Esc  quit           (the ESP32 stops ~300 ms after commands stop)

What it does every frame:
  1. Rebuild the JPEG from UDP chunks. Each chunk also carries the gyro heading
     at the moment the ESP32 grabbed the frame.
  2. HSV threshold for pink -> clean up -> find blobs.
  3. Biggest blob (or the midpoint of two shoes) -> pixel x -> angle from centre.
  4. target = heading_at_capture + angle, smoothed, sent back as '<ff' (speed 0).
"""
import math
import socket
import struct
import time

import cv2
import numpy as np

# ---- network ----
ESP_IP      = "172.20.10.3"
ESP_PORT    = 5001                       # ESP32 listens here
LISTEN_PORT = 5000                       # ESP32 sends frames here
HEADER      = struct.Struct('<HBBIf')    # frameId, chunkIndex, chunkCount, frameLen, heading
SEND_HZ     = 20

# ---- camera geometry ----
HFOV_DEG = 55.0    # OV2640 horizontal field of view: MEASURE THIS (see bottom of file)

# ---- pink detection (OpenCV HSV: H 0-179, S/V 0-255) ----
# If H_LO > H_HI the range wraps around red (e.g. 165..10).
PINK_H_LO, PINK_H_HI = 140, 175
PINK_S_MIN, PINK_V_MIN = 70, 60
# R-G mode (default, better for pastel pink on grey): R-G > RG_MIN, B-G > BG_MIN, brightness > BRIGHT_MIN
RG_MIN, BG_MIN, BRIGHT_MIN = 30, 0, 120
MIN_AREA      = 150      # px at 320x240; smaller blobs are noise
SECOND_SHOE   = 0.3      # 2nd blob counts as the other shoe if >= 30% of the biggest
SMOOTH        = 0.5      # 0..1, how much of each new target to take (1 = no smoothing)
KERNEL        = np.ones((5, 5), np.uint8)

# ---- follow mode (f): drive forward/back to keep the shoes at a set distance ----
# Distance comes from WHERE the bottom of the shoe is in the image, not its size:
# the floor is flat and the camera is fixed, so the closer the shoe, the lower it
# appears. (Size changes when you turn your foot; the bottom edge barely does.)
FOLLOW_STOP_Y    = 0.75   # stop when the shoe's bottom edge is here (0 = top, 1 = bottom)
FOLLOW_DEADZONE  = 0.05   # close enough: within +/- this of STOP_Y, don't drive
FOLLOW_GAIN      = 3.0    # speed per unit of error (error 0.2 -> speed 0.6)
FOLLOW_MAX_FWD   = 0.6    # top speed forward (-1..1)
FOLLOW_MAX_BACK  = 0.4    # top speed backward
FOLLOW_MAX_ANGLE = 15.0   # only drive when the shoe is within this many degrees of centre
FOLLOW_LOST_S    = 0.4    # no shoe for this long -> speed 0

# ---- PID gains (sent live, like teleop) ----
kp, ki, kd = 0.1, 0.0, 0.007
GAIN_STEP  = 1.25
KD_MIN     = 0.0005


def pixel_to_angle(cx, width):
    """Pixel column -> degrees from the image centre. Left = positive (like the gyro)."""
    focal_px = (width / 2) / math.tan(math.radians(HFOV_DEG / 2))
    return -math.degrees(math.atan((cx - width / 2) / focal_px))


def grey_world(bgr):
    """Remove a colour tint by assuming the scene averages out to grey.
    Each channel is scaled so its average matches the overall average:
    a pink tint (R and B too high, G too low) gets G boosted and R, B pulled down."""
    img = bgr.astype(np.float32)
    means = img.reshape(-1, 3).mean(axis=0)      # average B, G, R
    img *= means.mean() / np.maximum(means, 1)   # scale each channel (max: avoid / 0)
    return np.clip(img, 0, 255).astype(np.uint8)


def pink_mask(bgr, mode):
    return redness_mask(bgr) if mode == "R-G" else hsv_mask(bgr)


def redness_mask(bgr):
    """Pastel pink vs grey: pink has R well above G (grey has R = G), and B above G
    (which rules out skin, wood and orange, where B is low). Brightness rules out dark brown."""
    rg_min = cv2.getTrackbarPos("R-G min", "pink")
    bg_min = cv2.getTrackbarPos("B-G min", "pink")
    bright_min = cv2.getTrackbarPos("Bright min", "pink")

    b, g, r = cv2.split(cv2.GaussianBlur(bgr, (5, 5), 0).astype(np.int16))   # int16: allows negatives
    mask = ((r - g > rg_min) & (b - g > bg_min) & ((r + g + b) // 3 > bright_min))
    mask = mask.astype(np.uint8) * 255

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    return mask


def hsv_mask(bgr):
    h_lo = cv2.getTrackbarPos("H lo", "pink")
    h_hi = cv2.getTrackbarPos("H hi", "pink")
    s_min = cv2.getTrackbarPos("S min", "pink")
    v_min = cv2.getTrackbarPos("V min", "pink")

    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    if h_lo <= h_hi:
        mask = cv2.inRange(hsv, (h_lo, s_min, v_min), (h_hi, 255, 255))
    else:   # wraps past 179 back to 0
        mask = cv2.inRange(hsv, (h_lo, s_min, v_min), (179, 255, 255)) | \
               cv2.inRange(hsv, (0, s_min, v_min), (h_hi, 255, 255))

    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)    # remove specks
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)   # fill holes
    return mask


def find_shoes(mask):
    """Return (target_x, list_of_boxes) or (None, []) if nothing pink enough."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blobs = sorted((c for c in contours if cv2.contourArea(c) >= MIN_AREA),
                   key=cv2.contourArea, reverse=True)[:2]
    if not blobs:
        return None, []

    def centre_x(c):
        m = cv2.moments(c)
        return m["m10"] / m["m00"]

    boxes = [cv2.boundingRect(c) for c in blobs]
    if len(blobs) == 2 and cv2.contourArea(blobs[1]) >= SECOND_SHOE * cv2.contourArea(blobs[0]):
        return (centre_x(blobs[0]) + centre_x(blobs[1])) / 2, boxes   # between both shoes
    return centre_x(blobs[0]), boxes[:1]


def read_packets(sock, wait):
    """Yield every packet that's waiting: wait up to `wait` s for the first one,
    then grab the rest without waiting, until the socket is empty."""
    sock.settimeout(wait)
    while True:
        try:
            packet, _ = sock.recvfrom(2048)
        except (socket.timeout, BlockingIOError):
            return  
        yield packet
        sock.settimeout(0)   # 0 = don't wait: raises BlockingIOError when empty


def main():
    global kp, kd

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", LISTEN_PORT))

    cv2.namedWindow("turret")
    cv2.namedWindow("pink")
    cv2.createTrackbar("H lo", "pink", PINK_H_LO, 179, lambda _: None)
    cv2.createTrackbar("H hi", "pink", PINK_H_HI, 179, lambda _: None)
    cv2.createTrackbar("S min", "pink", PINK_S_MIN, 255, lambda _: None)
    cv2.createTrackbar("V min", "pink", PINK_V_MIN, 255, lambda _: None)
    cv2.createTrackbar("R-G min", "pink", RG_MIN, 100, lambda _: None)
    cv2.createTrackbar("B-G min", "pink", BG_MIN, 100, lambda _: None)
    cv2.createTrackbar("Bright min", "pink", BRIGHT_MIN, 255, lambda _: None)

    # Click on the shoe in the "turret" window -> set the sliders from its colour.
    last = {"frame": None, "mode": "R-G", "grey_world": True}

    def on_click(event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or last["frame"] is None:
            return
        frame = last["frame"]
        fh, fw = frame.shape[:2]
        x, y = min(x // 2, fw - 1), min(y // 2, fh - 1)          # window is shown 2x bigger
        patch = frame[max(y - 3, 0):y + 4, max(x - 3, 0):x + 4]   # 7x7 around the click
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        h, s, v = (int(n) for n in np.median(hsv, axis=0))       # median ignores odd pixels
        b, g, r = (int(n) for n in np.median(patch.reshape(-1, 3), axis=0))
        print(f"clicked  H {h} S {s} V {v}   |   R {r} G {g} B {b}  "
              f"(R-G {r - g}, B-G {b - g}, bright {(r + g + b) // 3})")

        if last["mode"] == "HSV":
            cv2.setTrackbarPos("H lo", "pink", (h - 10) % 180)   # % 180 wraps around red
            cv2.setTrackbarPos("H hi", "pink", (h + 10) % 180)
            cv2.setTrackbarPos("S min", "pink", max(s - 40, 15))
            cv2.setTrackbarPos("V min", "pink", max(v - 70, 20))
        else:   # R-G: thresholds at about half of what the shoe has
            cv2.setTrackbarPos("R-G min", "pink", max((r - g) // 2, 5))
            cv2.setTrackbarPos("B-G min", "pink", max((b - g) // 2 - 5, 0))
            cv2.setTrackbarPos("Bright min", "pink", max((r + g + b) // 3 - 60, 20))
        print("  -> sliders set (press p to print them)")

    cv2.setMouseCallback("turret", on_click)

    def send_gains():
        sock.sendto(struct.pack('<fff', kp, ki, kd), (ESP_IP, ESP_PORT))

    current_id, chunks, chunk_heading = None, {}, 0.0
    heading   = 0.0       # latest heading the ESP32 reported
    target    = None      # absolute heading we want (None = nothing seen yet)
    armed     = False
    follow    = False     # f: also drive forward/back, not just turn
    speed     = 0.0
    last_seen = 0.0       # time.monotonic() when a shoe was last seen
    last_send = last_gains = last_report = time.monotonic()
    frames = shown_fps = 0

    print(__doc__.split("Keys")[1].split("What")[0])   # print the key help
    send_gains()

    while True:
        # ---------- 1) read EVERY waiting chunk, keep only the newest full frame ----------
        # Reading one packet per loop is too slow (waitKey alone can take ~10 ms),
        # so packets would pile up and we'd be looking at old frames = lag.
        latest_jpeg = None
        for packet in read_packets(sock, 0.02):
            if len(packet) < HEADER.size:
                continue
            frame_id, index, count, frame_len, hdg = HEADER.unpack_from(packet)
            if frame_id != current_id:
                current_id, chunks, chunk_heading = frame_id, {}, hdg
            chunks[index] = packet[HEADER.size:]

            if len(chunks) == count:
                jpeg = b"".join(chunks[i] for i in range(count))
                chunks = {}
                if len(jpeg) == frame_len:
                    latest_jpeg, latest_heading = jpeg, chunk_heading   # older ones get replaced

        frame = None
        if latest_jpeg is not None:
            frame = cv2.imdecode(np.frombuffer(latest_jpeg, np.uint8), cv2.IMREAD_COLOR)
            heading = latest_heading

        # ---------- 2-4) detect, convert to a target heading ----------
        if frame is not None:
            frames += 1
            if last["grey_world"]:
                frame = grey_world(frame)
            last["frame"] = frame
            h, w = frame.shape[:2]
            mask = pink_mask(frame, last["mode"])
            shoe_x, boxes = find_shoes(mask)

            offset = None
            if shoe_x is not None:
                offset = pixel_to_angle(shoe_x, w)
                raw = heading + offset                      # where the shoe was, in gyro degrees
                target = raw if target is None else target + SMOOTH * (raw - target)
                last_seen = time.monotonic()
            # no shoe: keep the old target (the car holds still)

            # ---- follow: speed from how low the shoe is in the image ----
            bottom = max(y + bh for (x, y, bw, bh) in boxes) / h if boxes else None
            speed = 0.0
            if follow and bottom is not None and abs(offset) < FOLLOW_MAX_ANGLE:
                error = FOLLOW_STOP_Y - bottom          # + = shoe too high = too far away
                if abs(error) > FOLLOW_DEADZONE:
                    speed = max(-FOLLOW_MAX_BACK, min(FOLLOW_MAX_FWD, FOLLOW_GAIN * error))
            # (shoe off to the side: speed 0, just turn to face it first)

            # ---- draw ----
            view = frame.copy()
            cv2.line(view, (w // 2, 0), (w // 2, h), (255, 0, 0), 1)
            if follow:   # where the shoe's bottom edge should sit
                stop_y = int(FOLLOW_STOP_Y * h)
                cv2.line(view, (0, stop_y), (w, stop_y), (0, 255, 255), 1)
            for (x, y, bw, bh) in boxes:
                cv2.rectangle(view, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
            if shoe_x is not None:
                cv2.circle(view, (int(shoe_x), h // 2), 5, (255, 255, 255), -1)
            view = cv2.resize(view, (w * 2, h * 2), interpolation=cv2.INTER_NEAREST)

            state = "ARMED" if armed else "disarmed (space)"
            lines = [state,
                     f"heading {heading:+7.1f}  target {target if target is not None else 0:+7.1f}",
                     f"offset {offset:+5.1f} deg" if offset is not None else "no pink",
                     (f"FOLLOW speed {speed:+.2f}  bottom {bottom:.2f}" if bottom is not None
                      else "FOLLOW (no shoe)") if follow else "turret only (f = follow)",
                     f"kp {kp:.4f}  kd {kd:.4f}  {shown_fps} fps  mask {last['mode']} (m)"]
            for i, text in enumerate(lines):
                colour = (0, 0, 255) if (i == 0 and armed) else (255, 255, 255)
                cv2.putText(view, text, (10, 25 + 25 * i), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, colour, 2, cv2.LINE_AA)
            cv2.imshow("turret", view)
            cv2.imshow("pink", mask)

        # ---------- send the command at SEND_HZ ----------
        now = time.monotonic()
        if now - last_seen > FOLLOW_LOST_S:
            speed = 0.0   # lost the shoe (or frames stopped): never drive blind
        if armed and target is not None and now - last_send >= 1.0 / SEND_HZ:
            sock.sendto(struct.pack('<ff', speed, target), (ESP_IP, ESP_PORT))
            last_send = now
        if now - last_gains >= 1.0:          # resend gains in case one was lost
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
            if armed:
                target = heading   # start from "stay where you are" until pink is seen
            print("ARMED" if armed else "disarmed")
        elif key in (ord('1'), ord('2'), ord('3'), ord('4')):
            if   key == ord('1'): kp /= GAIN_STEP
            elif key == ord('2'): kp *= GAIN_STEP
            elif key == ord('3'): kd = 0.0 if kd / GAIN_STEP < KD_MIN else kd / GAIN_STEP
            elif key == ord('4'): kd = KD_MIN if kd == 0.0 else kd * GAIN_STEP
            send_gains()
            print(f"kp {kp:.4f}  kd {kd:.4f}")
        elif key == ord('f'):
            follow = not follow
            speed = 0.0
            print("follow ON: drives to keep the shoe at the yellow line" if follow
                  else "follow off: turret only")
        elif key == ord('w'):
            last["grey_world"] = not last["grey_world"]
            print(f"grey-world white balance: {'on' if last['grey_world'] else 'off'}")
        elif key == ord('m'):
            last["mode"] = "HSV" if last["mode"] == "R-G" else "R-G"
            print(f"mask mode: {last['mode']}")
        elif key in (ord(','), ord('.')) and target is not None:
            # Mechanics test without pink: jump the target 30 deg left (,) or right (.)
            target += 30.0 if key == ord(',') else -30.0
            print(f"test: target {target:+.1f}")
        elif key == ord('p'):
            pos = lambda name: cv2.getTrackbarPos(name, "pink")
            print(f"PINK_H_LO, PINK_H_HI = {pos('H lo')}, {pos('H hi')}\n"
                  f"PINK_S_MIN, PINK_V_MIN = {pos('S min')}, {pos('V min')}\n"
                  f"RG_MIN, BG_MIN, BRIGHT_MIN = {pos('R-G min')}, {pos('B-G min')}, {pos('Bright min')}")

    cv2.destroyAllWindows()
    print("stopped (the ESP32 failsafe stops the car in ~300 ms)")


if __name__ == "__main__":
    main()

# Measuring HFOV_DEG:
#   Put the car square to a wall, distance D from the lens. Look at the stream
#   and mark where the left and right edges of the image land on the wall;
#   measure that width W.   HFOV = 2 * atan((W / 2) / D)   (in degrees).
