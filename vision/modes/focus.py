"""Focus helper: shows the camera with a live sharpness score. Turn the lens for the highest number.

ESP32:  idf.py -DBENCH_TEST=turret build flash monitor   (any firmware that streams frames)
Laptop: python modes/focus.py   (from vision/, venv active)   q = quit

How to focus:
  1. Point the camera at something with sharp edges (printed text, a checkerboard)
     at the distance you care about (about 0.5-1 m for following shoes).
  2. Turn the lens in small steps (about 1/8 turn), waiting a second after each.
  3. The score climbs as it gets sharper, then drops once you go past focus.
     Go back to the peak. Only compare scores for the SAME scene: the number
     depends on what's in view, not just on focus.

Sharpness = variance of the Laplacian: the Laplacian responds to edges, and a
sharp image has strong edges (high variance); a blurry one has weak edges (low).
"""
import socket

import cv2
import numpy as np

from turret import HEADER, LISTEN_PORT, read_packets


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", LISTEN_PORT))
    current_id, chunks = None, {}
    best = 0.0
    smooth = None
    print(__doc__.split("How")[1].split("Sharpness")[0])

    while True:
        latest = None
        for packet in read_packets(sock, 0.02):
            if len(packet) < HEADER.size:
                continue
            frame_id, index, count, frame_len, _ = HEADER.unpack_from(packet)
            if frame_id != current_id:
                current_id, chunks = frame_id, {}
            chunks[index] = packet[HEADER.size:]
            if len(chunks) == count:
                jpeg = b"".join(chunks[i] for i in range(count))
                chunks = {}
                if len(jpeg) == frame_len:
                    latest = jpeg

        if latest is not None:
            frame = cv2.imdecode(np.frombuffer(latest, np.uint8), cv2.IMREAD_COLOR)
            if frame is not None:
                h, w = frame.shape[:2]
                # Score only the middle half: that's what you're pointing at.
                centre = cv2.cvtColor(frame[h // 4:3 * h // 4, w // 4:3 * w // 4], cv2.COLOR_BGR2GRAY)
                score = cv2.Laplacian(centre, cv2.CV_64F).var()
                smooth = score if smooth is None else 0.8 * smooth + 0.2 * score   # steadier number
                best = max(best, smooth)

                view = cv2.resize(frame, (w * 2, h * 2), interpolation=cv2.INTER_LINEAR)
                cv2.rectangle(view, (w // 2, h // 2), (3 * w // 2, 3 * h // 2), (0, 255, 255), 1)
                cv2.putText(view, f"sharpness {smooth:6.0f}   best {best:6.0f}", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                cv2.imshow("focus", view)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('r'):
            best = 0.0   # new scene: reset the best

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
