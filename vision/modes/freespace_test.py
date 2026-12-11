"""Try the floor/free-space obstacle detector on recordings (no car needed).

From vision/, venv active:
    python modes/freespace_test.py                      # play every recording
    python modes/freespace_test.py 20261204_123735      # just one (or several)
    python modes/freespace_test.py --save               # also write videos to vision/freespace_out/
    python modes/freespace_test.py --save --headless    # only write the videos, no window

Keys: space pause, n next recording, q/Esc quit.
Left: camera + overlay (red = not floor, green line = where the floor ends, cyan box =
the strip it learns the floor from, magenta = YOLO crocs, ignored as obstacles).
Right: the raw floor mask. Bars at the top: free space left / centre / right.
"""
import sys
from pathlib import Path

import cv2
import numpy as np

from freespace import FreeSpace, draw, sectors, suggest

VISION = Path(__file__).resolve().parent.parent
RECORDINGS = VISION / "recordings"
OUT = VISION / "freespace_out"
FPS = 20


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    save = "--save" in sys.argv
    headless = "--headless" in sys.argv
    folders = [RECORDINGS / a for a in args] if args else \
              sorted(p for p in RECORDINGS.iterdir() if p.is_dir() and any(p.glob("*.jpg")))

    model = None
    if (VISION / "best.pt").exists() and "--no-yolo" not in sys.argv:
        from ultralytics import YOLO
        model = YOLO(str(VISION / "best.pt"))

    for folder in folders:
        files = sorted(folder.glob("*.jpg"))
        if not files:
            print(f"no frames in {folder}")
            continue
        print(f"{folder.name}: {len(files)} frames")
        fs = FreeSpace()
        writer = None
        paused = False
        i = 0
        while i < len(files):
            frame = cv2.imread(str(files[i]))
            if frame is None:
                i += 1
                continue
            boxes = []
            if model is not None:
                r = model(frame, imgsz=320, conf=0.5, verbose=False)[0]
                boxes = r.boxes.xyxy.tolist()
            profile, mask = fs.update(frame, boxes)
            sec = sectors(profile)
            view = draw(frame, profile, mask, sec, suggest(sec), boxes)
            both = np.hstack([view, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
            both = cv2.resize(both, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
            cv2.putText(both, f"{folder.name}  {i}/{len(files)}", (10, both.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)

            if save:
                if writer is None:
                    OUT.mkdir(exist_ok=True)
                    size = (both.shape[1], both.shape[0])
                    writer = cv2.VideoWriter(str(OUT / f"{folder.name}.mp4"),
                                             cv2.VideoWriter_fourcc(*"avc1"), FPS, size)  # H.264: plays in QuickTime
                    if not writer.isOpened():
                        writer = cv2.VideoWriter(str(OUT / f"{folder.name}.mp4"),
                                                 cv2.VideoWriter_fourcc(*"mp4v"), FPS, size)
                writer.write(both)
            if headless:
                i += 1
                continue

            cv2.imshow("free space", both)
            key = cv2.waitKey(0 if paused else 1000 // FPS) & 0xFF
            if key in (ord('q'), 27):
                if writer: writer.release()
                return
            if key == ord(' '):
                paused = not paused
            if key == ord('n'):
                break
            if not paused or key == ord('.'):
                i += 1

        if writer:
            writer.release()
            print(f"  saved {OUT / (folder.name + '.mp4')}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
