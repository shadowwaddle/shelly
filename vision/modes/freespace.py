"""Camera obstacle detection: find the floor, then see how far it reaches in each direction.

Idea ("appearance-based obstacle detection"):
  1. The strip just in front of the car (bottom-centre of the image) is assumed to be floor.
     Build a colour histogram of it (Lab a/b + coarse lightness), blended over frames.
  2. Back-project that histogram over the whole image -> "looks like floor" mask.
  3. For every column, scan UP from the bottom until the floor ends. Flat floor + fixed
     camera means: the higher the floor reaches, the further away the obstacle is.
  4. Result: a free-space profile across the image (0 = blocked right at the car,
     1 = floor all the way to the top). Steer toward the side with the most.

Things that fool it: obstacles the same colour as the floor, glass, strong shadows,
and the floor itself changing (rug -> tile looks like a wall). The ultrasonic stays
as the emergency stop for all of those.
"""
import cv2
import numpy as np

SAMPLE_Y0   = 0.82    # reference strip: bottom 18% of the image...
SAMPLE_X    = (0.30, 0.70)   # ...middle 40% of the width
LEARN_RATE  = 0.1     # how fast the floor histogram adapts (0..1)
MIN_SHARE   = 0.004   # a colour bin is "floor" if it holds >= 0.4% of the floor sample
EDGE_LO, EDGE_HI = 30, 90   # Canny thresholds: a strong edge also ends the floor
GAP_ROWS    = 6       # non-floor runs shorter than this (texture, specks) are ignored
SMOOTH_COLS = 15      # median filter width over the per-column profile
SHIFT       = (4, 2, 2)   # bin size as a bit shift: L in bins of 16, a/b in bins of 4

# Sectors for steering: left / centre / right thirds
SECTORS = (("left", 0.0, 0.33), ("centre", 0.33, 0.67), ("right", 0.67, 1.0))


class FreeSpace:
    def __init__(self):
        self.hist = None   # learned floor histogram (float32)

    def update(self, bgr, ignore_boxes=()):
        """-> (profile, mask)
        profile: float array, one value per column, 0..1 = how far up the floor reaches.
        mask:    uint8 0/255, the floor mask (after cleanup).
        ignore_boxes: (x1, y1, x2, y2) regions to treat as floor (e.g. the crocs we follow)."""
        h, w = bgr.shape[:2]
        lab = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2Lab)

        # 1) learn the floor from the strip in front of the car
        y0 = int(SAMPLE_Y0 * h)
        x0, x1 = int(SAMPLE_X[0] * w), int(SAMPLE_X[1] * w)
        # Histogram by hand (cv2.calcBackProject returns zeros for 3-channel histograms
        # in this OpenCV version). Bin index of every pixel = its L, a, b shifted down.
        L, A, B = (lab[..., i] >> SHIFT[i] for i in range(3))
        bins = tuple(256 >> s for s in SHIFT)
        sample = (L[y0:h, x0:x1], A[y0:h, x0:x1], B[y0:h, x0:x1])
        hist = np.zeros(bins, np.float32)
        np.add.at(hist, sample, 1)
        hist /= hist.sum()                                  # -> share of the sample per bin
        self.hist = hist if self.hist is None else (1 - LEARN_RATE) * self.hist + LEARN_RATE * hist

        # 2) back-project: a pixel is floor if its colour bin (or a neighbouring bin:
        #    noise and small lighting changes) is common in the floor sample.
        #    Grown in a/b only (not lightness): the camera is nearly grey, so lightness
        #    is what separates floor from walls.
        floor_bins = self.hist >= MIN_SHARE
        padded = np.pad(floor_bins, ((0, 0), (1, 1), (1, 1)))
        grown = np.zeros_like(floor_bins)
        for da in (0, 1, 2):
            for db in (0, 1, 2):
                grown |= padded[:, da:da + bins[1], db:db + bins[2]]
        mask = grown[L, A, B].astype(np.uint8) * 255
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        # vertical close: bridge small non-floor gaps (carpet texture) in each column
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((GAP_ROWS, 3), np.uint8))

        # Edges: where a wall/leg/box meets the floor there is usually a strong edge,
        # even when both are the same grey. Blur first so carpet texture doesn't count.
        grey = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (7, 7), 0)
        edges = cv2.Canny(grey, EDGE_LO, EDGE_HI)
        edges = cv2.dilate(edges, np.ones((3, 3), np.uint8))
        mask[edges > 0] = 0
        for x1b, y1b, x2b, y2b in ignore_boxes:
            mask[int(y1b):int(y2b), int(x1b):int(x2b)] = 255

        # 3) per column: rows of floor counted up from the bottom until the first non-floor
        not_floor = (mask[::-1] == 0)                       # row 0 = bottom of image
        first_block = np.where(not_floor.any(axis=0), not_floor.argmax(axis=0), h)
        profile = first_block.astype(np.float32) / h
        k = SMOOTH_COLS | 1
        profile = cv2.medianBlur((profile * 255).astype(np.uint8).reshape(1, -1), k).ravel() / 255.0
        return profile, mask


def sectors(profile):
    """-> {"left": free, "centre": free, "right": free}, free = 20th percentile of the
    profile in that third (a low percentile: a narrow obstacle still counts)."""
    w = len(profile)
    return {name: float(np.percentile(profile[int(a * w):int(b * w)], 20))
            for name, a, b in SECTORS}


def suggest(sec, clear=0.35):
    """Simple decision: go straight if the centre is clear, else the freer side."""
    if sec["centre"] >= clear:
        return "straight"
    return "left" if sec["left"] >= sec["right"] else "right"


def draw(bgr, profile, mask, sec, decision, boxes=()):
    """Overlay for debugging: red = blocked, green line = where the floor ends."""
    h, w = bgr.shape[:2]
    view = bgr.copy()
    tint = view.copy()
    tint[mask == 0] = (0, 0, 255)
    view = cv2.addWeighted(view, 0.65, tint, 0.35, 0)

    pts = np.array([[x, int(h - 1 - p * (h - 1))] for x, p in enumerate(profile)], np.int32)
    cv2.polylines(view, [pts], False, (0, 255, 0), 2)
    y0 = int(SAMPLE_Y0 * h)
    cv2.rectangle(view, (int(SAMPLE_X[0] * w), y0), (int(SAMPLE_X[1] * w), h - 1), (255, 255, 0), 1)
    for x1, y1, x2, y2 in boxes:
        cv2.rectangle(view, (int(x1), int(y1)), (int(x2), int(y2)), (255, 0, 255), 2)

    # sector bars along the top
    for name, a, b in SECTORS:
        xa, xb = int(a * w) + 4, int(b * w) - 4
        v = sec[name]
        colour = (0, 200, 0) if v >= 0.35 else (0, 165, 255) if v >= 0.2 else (0, 0, 255)
        cv2.rectangle(view, (xa, 4), (xa + int((xb - xa) * v), 14), colour, -1)
        cv2.rectangle(view, (xa, 4), (xb, 14), (255, 255, 255), 1)

    arrow = {"straight": (0, -30), "left": (-30, -10), "right": (30, -10)}[decision]
    c = (w // 2, h - 20)
    cv2.arrowedLine(view, c, (c[0] + arrow[0], c[1] + arrow[1]), (255, 255, 255), 2, tipLength=0.4)
    cv2.putText(view, decision, (w // 2 - 30, h - 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255), 1, cv2.LINE_AA)
    return view
