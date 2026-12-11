"""Camera obstacle detection with Depth Anything V2 (monocular depth).

Depth Anything gives "relative inverse depth" for every pixel: bigger = nearer, but in
arbitrary units (unknown scale AND offset, different every frame). So we never use the
numbers directly, only compare them to the floor in the same frame:

  1. Floor model. On flat floor with a fixed camera, inverse depth grows linearly as you
     go DOWN the image: d_floor(y) = a*y + b. Fit a, b to the bottom part of the image
     (robustly: rows that don't fit, e.g. an obstacle's base, are dropped and refit).
  2. Obstacle pixels: nearer than the floor at their row, d > d_floor(y) + margin.
     (A wall/leg/box is a vertical surface: its depth stays the same going up the
     image while the floor behind it gets further, so it stands out above the model.)
  3. Per column, take the nearest obstacle and ask "at which row is the floor this
     near?": y_eq = (d - b) / a. That row is where the obstacle stands. Profile value
     = (h - y_eq) / h, i.e. the same meaning as freespace.py: 0 = blocked right at the
     car, bigger = the path is open further. No obstacle = open up to the horizon.

Doesn't see: thin chair legs (often), glass, and anything when the frame is corrupted.
The ultrasonic stays as the emergency stop.
"""
import cv2
import numpy as np
import torch
from transformers import AutoModelForDepthEstimation

MODEL_ID  = "depth-anything/Depth-Anything-V2-Small-hf"   # Apache-2.0, ~100 MB
IN_SIZE   = (266, 196)    # model input (multiples of 14). 21 ms on an M-series GPU
FIT_ROWS  = (0.55, 1.0)   # rows used to fit the floor (fraction of image height)
FIT_COLS  = (0.2, 0.8)    # columns used to fit the floor
MARGIN    = 0.06          # obstacle if nearer than the floor by > 6% of the floor's depth range
MIN_RUN   = 6             # need this many obstacle pixels in a column (ignores specks)
SMOOTH_COLS = 9           # median filter over columns
MIN_HEIGHT  = 0.05        # obstacle blobs shorter than this (of image height) are floor noise
IGNORE_BOTTOM = 0.10      # bottom 10% of the image: the model's floor depth bends here and reads
                          # as a fake obstacle across the whole width. That zone is right at the
                          # bumper, which the ultrasonic covers anyway.
HISTORY     = 3           # profile = per-column median of the last 3 frames: one-frame glitches vanish
FIT_BLEND   = 0.3         # floor model: how much of each new fit to take
HORIZON_OK  = (0.15, 0.7) # the camera is fixed, so the floor's horizon must be in this band
                          # of the image height; fits outside it are garbage (flat depth maps)
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD  = np.array([0.229, 0.224, 0.225], np.float32)


def pick_device():
    if torch.backends.mps.is_available():
        return "mps"
    return "cuda" if torch.cuda.is_available() else "cpu"


class DepthSpace:
    def __init__(self, device=None):
        self.device = device or pick_device()
        self.model = AutoModelForDepthEstimation.from_pretrained(MODEL_ID).eval().to(self.device)
        self.fit = None        # (a, b) floor model, blended over frames
        self.profile = None
        self.history = []      # last few profiles (median filter)
        self.depth = None      # last depth map (image size), for drawing

    @torch.no_grad()
    def infer(self, bgr):
        rgb = cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), IN_SIZE).astype(np.float32) / 255
        x = torch.from_numpy(((rgb - MEAN) / STD).transpose(2, 0, 1))[None].to(self.device)
        d = self.model(pixel_values=x).predicted_depth[0].float().cpu().numpy()
        return cv2.resize(d, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_LINEAR)

    def _fit_floor(self, d):
        h, w = d.shape
        y0, y1 = int(FIT_ROWS[0] * h), int(FIT_ROWS[1] * h)
        x0, x1 = int(FIT_COLS[0] * w), int(FIT_COLS[1] * w)
        ys = np.arange(y0, y1, dtype=np.float32)
        rows = np.median(d[y0:y1, x0:x1], axis=1)
        keep = np.ones_like(ys, bool)
        for _ in range(3):                      # fit, drop rows that don't fit, refit
            a, b = np.polyfit(ys[keep], rows[keep], 1)
            res = rows - (a * ys + b)
            mad = np.median(np.abs(res[keep])) + 1e-6
            keep = np.abs(res) < 3 * mad
            if keep.sum() < 10:
                break
        span = a * h                            # floor depth range over the image height
        # Sanity: the floor must get nearer going down, by a meaningful amount,
        # and its horizon must be where a fixed camera's horizon can be.
        if a <= 0 or span < 0.3 * (np.percentile(d, 98) - np.percentile(d, 2) + 1e-6):
            return None
        if not HORIZON_OK[0] * h < -b / a < HORIZON_OK[1] * h:
            return None
        return a, b

    def update(self, bgr, ignore_boxes=(), depth=None):
        """-> (profile, obstacle_mask)
        profile: 0..1 per column, like freespace.py (bigger = open further).
        obstacle_mask: uint8, 255 = obstacle pixel.
        depth: pass infer(bgr) if you already ran it (e.g. in a thread, next to YOLO)."""
        h, w = bgr.shape[:2]
        d = cv2.GaussianBlur(self.infer(bgr) if depth is None else depth, (5, 5), 0)
        self.depth = d

        fit = self._fit_floor(d)
        if fit is not None:
            self.fit = fit if self.fit is None else tuple(
                (1 - FIT_BLEND) * o + FIT_BLEND * n for o, n in zip(self.fit, fit))
        elif self.fit is None:
            # No floor visible and no history (e.g. starting right in front of a wall):
            # assume everything is close.
            self.profile = np.zeros(w, np.float32)
            return self.profile, np.full((h, w), 255, np.uint8)
        a, b = self.fit

        ys = np.arange(h, dtype=np.float32)[:, None]
        floor = a * ys + b
        obstacle = d > floor + MARGIN * a * h
        obstacle[int((1 - IGNORE_BOTTOM) * h):] = False
        for x1b, y1b, x2b, y2b in ignore_boxes:
            # The crocs we follow (and the legs above them) are not obstacles.
            obstacle[:int(y2b), max(int(x1b), 0):int(x2b)] = False
        obstacle = cv2.morphologyEx(obstacle.astype(np.uint8), cv2.MORPH_OPEN,
                                    np.ones((3, 3), np.uint8))
        # Real obstacles stand up (legs, boards, furniture). Thin horizontal bands, mostly
        # where the floor's depth bends near the bottom edge, are removed by a tall opening.
        tall = max(3, int(MIN_HEIGHT * h))
        obstacle = cv2.morphologyEx(obstacle, cv2.MORPH_OPEN, np.ones((tall, 1), np.uint8)).astype(bool)

        # Nearest obstacle per column (90th percentile of its depth: robust to specks).
        d_obs = np.where(obstacle, d, -np.inf)
        count = obstacle.sum(axis=0)
        near = np.sort(d_obs, axis=0)[-max(MIN_RUN, 1)]         # MIN_RUN-th nearest pixel
        horizon = -b / a                                        # row where the floor is "infinitely far"
        y_eq = np.where(count >= MIN_RUN, (near - b) / a, horizon)
        prof = np.clip((h - y_eq) / h, 0.0, 1.0).astype(np.float32)
        prof = cv2.medianBlur((prof * 255).astype(np.uint8).reshape(1, -1),
                              SMOOTH_COLS | 1).ravel() / 255.0

        if self.profile is None:
            self.history = []
        self.history = (self.history + [prof])[-HISTORY:]
        self.profile = np.median(np.stack(self.history), axis=0).astype(np.float32)
        return self.profile, obstacle.astype(np.uint8) * 255

    def openness(self, h):
        """Profile scaled so 1 = open all the way to the horizon (what steering uses)."""
        return np.clip(self.profile / self.horizon_frac(h), 0.0, 1.0)

    def horizon_frac(self, h):
        """Profile value of 'open all the way to the horizon' (the max in practice)."""
        if self.fit is None:
            return 1.0
        a, b = self.fit
        return float(np.clip((h + b / a) / h, 0.05, 1.0))
