"""Drive the car with the keyboard and record what the camera sees.

ESP32:  idf.py -DBENCH_TEST=turret build flash monitor
        (the turret firmware = teleop + camera stream: same '<ff' speed/heading commands)
Laptop: python modes/record.py   (from vision/, venv active)

Keys (pynput, like teleop: needs the same macOS Accessibility/Input Monitoring permission):
    W / S   drive forward / back
    A / D   turn left / right
    R       turn +90 deg
    V       start / stop recording
    Esc     quit   (the ESP32 stops ~300 ms after commands stop)

Each recording goes in vision/recordings/<date_time>/:
    000000.jpg, 000001.jpg ...   the exact JPEGs the ESP32 sent (no re-compression)
    log.csv                      frame, time_s, heading, speed, target
Play one back in OpenCV just like a video file:
    cap = cv2.VideoCapture("recordings/<date_time>/%06d.jpg")
"""
import csv
import socket
import struct
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from pynput import keyboard

# Same protocol and settings as turret mode, kept in one place.
from turret import ESP_IP, ESP_PORT, HEADER, LISTEN_PORT, kd, ki, kp, read_packets

SEND_HZ   = 20
DRIVE_PWR = 0.6    # gentler than teleop: less motion blur in the footage
TURN_RATE = 90     # deg/s the target moves while A/D is held

RECORDINGS = Path(__file__).resolve().parent.parent / "recordings"


class Recorder:
    """Writes each frame's JPEG bytes to a numbered file, plus one CSV row."""

    def __init__(self):
        self.folder = RECORDINGS / datetime.now().strftime("%Y%m%d_%H%M%S")
        self.folder.mkdir(parents=True)
        self.csv_file = open(self.folder / "log.csv", "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["frame", "time_s", "heading", "speed", "target"])
        self.count = 0
        self.t0 = time.monotonic()
        print(f"\nrecording -> {self.folder}")

    def add(self, jpeg, heading, speed, target):
        (self.folder / f"{self.count:06d}.jpg").write_bytes(jpeg)
        self.csv.writerow([self.count, f"{time.monotonic() - self.t0:.3f}",
                           f"{heading:.2f}", f"{speed:.2f}", f"{target:.2f}"])
        self.count += 1

    def close(self):
        self.csv_file.close()
        print(f"\nsaved {self.count} frames to {self.folder}")


def main():
    # ---- keyboard (pynput): held keys for driving, taps for one-shot keys ----
    held, taps = set(), set()

    def on_press(key):
        try:
            c = key.char.lower()
        except AttributeError:
            return
        if c not in held:
            taps.add(c)          # only on the first press, not key-repeat
        held.add(c)

    def on_release(key):
        if key == keyboard.Key.esc:
            return False         # stops the listener -> main loop exits
        try:
            held.discard(key.char.lower())
        except AttributeError:
            pass

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    # ---- network ----
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", LISTEN_PORT))
    sock.sendto(struct.pack('<fff', kp, ki, kd), (ESP_IP, ESP_PORT))

    current_id, chunks, chunk_heading = None, {}, 0.0
    heading, target, speed = 0.0, None, 0.0
    recorder = None
    last_send = last_gains = time.monotonic()

    print(__doc__.split("Keys")[1].split("Each")[0])

    try:
        while listener.running:
            # ---- receive: keep only the newest complete frame (same as turret) ----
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
                        latest_jpeg, heading = jpeg, chunk_heading

            if latest_jpeg is not None:
                if target is None:
                    target = heading     # first frame: start by holding the current heading
                if recorder:
                    recorder.add(latest_jpeg, heading, speed, target)

                frame = cv2.imdecode(np.frombuffer(latest_jpeg, np.uint8), cv2.IMREAD_COLOR)
                if frame is not None:
                    h, w = frame.shape[:2]
                    view = cv2.resize(frame, (w * 2, h * 2), interpolation=cv2.INTER_NEAREST)
                    if recorder:
                        cv2.circle(view, (25, 25), 10, (0, 0, 255), -1)
                        cv2.putText(view, f"REC {recorder.count}", (45, 33),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    cv2.imshow("record", view)

            # ---- one-shot keys ----
            if 'v' in taps:
                if recorder:
                    recorder.close()
                    recorder = None
                else:
                    recorder = Recorder()
            if 'r' in taps and target is not None:
                target += 90
            taps.clear()

            # ---- drive command at SEND_HZ ----
            now = time.monotonic()
            if target is not None and now - last_send >= 1.0 / SEND_HZ:
                dt = now - last_send
                last_send = now
                speed = (DRIVE_PWR if 'w' in held else 0.0) - (DRIVE_PWR if 's' in held else 0.0)
                if 'a' in held: target += TURN_RATE * dt
                if 'd' in held: target -= TURN_RATE * dt
                sock.sendto(struct.pack('<ff', speed, target), (ESP_IP, ESP_PORT))
                print(f"\rspeed {speed:+.2f}  heading {heading:+7.1f}  target {target:+7.1f}  "
                      f"{'REC ' + str(recorder.count) if recorder else '         '}   ",
                      end="", flush=True)
            if now - last_gains >= 1.0:
                sock.sendto(struct.pack('<fff', kp, ki, kd), (ESP_IP, ESP_PORT))
                last_gains = now

            cv2.waitKey(1)   # lets the window redraw
    except KeyboardInterrupt:
        pass
    finally:
        if recorder:
            recorder.close()
        cv2.destroyAllWindows()
        print("\nstopped (the ESP32 failsafe stops the car in ~300 ms)")


if __name__ == "__main__":
    main()
