"""Show the ESP32 camera stream in a window.

Run this first, then reset/flash the ESP32 running test_view.
Press q in the window (or Ctrl+C) to quit.
"""
import socket
import struct
import time

import cv2
import numpy as np

LISTEN_PORT = 5000
HEADER = struct.Struct('<HBBI')   # frameId, chunkIndex, chunkCount, frameLen  (matches ChunkHeader)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", LISTEN_PORT))
sock.settimeout(0.5)              # so the window stays responsive if nothing arrives
print(f"listening on port {LISTEN_PORT}... (q to quit)")

current_id = None   # frame we're assembling
chunks = {}         # chunkIndex -> bytes
shown = dropped = 0
last_report = time.monotonic()

while True:
    try:
        packet, addr = sock.recvfrom(2048)
    except socket.timeout:
        packet = None

    if packet and len(packet) >= HEADER.size:
        frame_id, index, count, frame_len = HEADER.unpack_from(packet)
        data = packet[HEADER.size:]

        # A newer frame started: whatever we had is incomplete, throw it away.
        if frame_id != current_id:
            if chunks:
                dropped += 1
            current_id = frame_id
            chunks = {}

        chunks[index] = data

        # Got every chunk? Glue them in order and decode the JPEG.
        if len(chunks) == count:
            jpeg = b"".join(chunks[i] for i in range(count))
            chunks = {}
            if len(jpeg) == frame_len:
                img = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    cv2.imshow("ESP32 camera", img)
                    shown += 1
                else:
                    dropped += 1   # bytes arrived but weren't a valid JPEG
            else:
                dropped += 1

    if cv2.waitKey(1) & 0xFF == ord('q'):   # also lets the window redraw
        break

    now = time.monotonic()
    if now - last_report >= 1.0:
        print(f"\r{shown} fps shown, {dropped} dropped   ", end="", flush=True)
        shown = dropped = 0
        last_report = now

cv2.destroyAllWindows()
print()
