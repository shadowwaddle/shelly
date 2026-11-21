import cv2
import numpy as np

cap = cv2.VideoCapture("/Users/shadowwaddle/Projects/car/vision/practice/dibfloor.MP4")
if not cap.isOpened():
    print("Error: could not open video")
    exit()

frame_count = 0
while True:
    ret, f = cap.read()
    if not ret:
        break

    frame = cv2.resize(f, (320, 240))
    frame = frame[100:, :]

    cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(frame, cv2.COLOR_HSV2BGR)

    # channels [0,1] = H and S;  bins [30, 32];  ranges: H is 0-180 in OpenCV, S is 0-256
    hist = cv2.calcHist([hsv], [0, 1], None, [30, 32], [0, 180, 0, 256])
    cv2.normalize(hist, hist, 0, 255, cv2.NORM_MINMAX)  # scale so scores are 0-255

    score = cv2.calcBackProject([hsv], [0, 1], hist, [0, 180, 0, 256], 1)
    # then: blur `score` a little, threshold it → floor mask
    

    cv2.imshow("Video Player", hsv)
    if cv2.waitKey(33) & 0xFF == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()