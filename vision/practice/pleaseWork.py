import cv2
import numpy as np

# Practice for doing back projection without using open cv functions, if this works it'll probably work in c++
# Want to try to run the cv on my esp 32...

cap = cv2.VideoCapture("/Users/shadowwaddle/Projects/car/vision/practice/dibfloor.MP4")
if not cap.isOpened():
    print("Error: could not open video")
    exit()

frame_count = 0

# get UV Helper
def getUV(y, x):    
    Y, U, V = YUV[y, x]
    return U, V

# Building the histogram
def buildHistogram(x0, y0, w, h):
    counts = np.zeros((32, 32), dtype=np.int32)
    for row in range(y0, y0+h):
        for col in range(x0, x0+h):
            U, V = getUV(row, col)
            counts[U >> 3, V >> 3] += 1
    maxCount = 1
    for row in range(32):
        for col in range(w):
            maxCount = max(maxCount, counts[row, col])
    for row in range(32):
        for col in range(w):
            hist[row, col] = counts[row, col] * 255 // maxCount

# Back project
def backProject():
    h, w = score.shape
    for row in range(h):
        for col in range(w):
            U, V = getUV(row, col)
            score[row, col] = hist[U >> 3, V >> 3]

while True:
    ret, frame = cap.read()
    if not ret:
        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)   # rewind to the start
        continue

    frame = cv2.resize(frame, (80, 60), interpolation=cv2.INTER_AREA)

    YUV = cv2.cvtColor(frame, cv2.COLOR_BGR2YUV)
    hist = np.zeros((32, 32), dtype=np.int32)
    score = np.zeros((60, 80), dtype=np.int32)

    buildHistogram(30, 50, 20, 10)
    backProject()

    cv2.imshow("score", score.astype(np.uint8))
    cv2.waitKey(1)

cap.release()
cv2.destroyAllWindows()

