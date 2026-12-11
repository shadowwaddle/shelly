from pathlib import Path
import math
import struct
import socket
import time

DEST     = ("127.0.0.1", 5000)
PACKET_SIZE = 1400
HEADER      = struct.Struct('<HBBIf')
CHUNK_DATA  = PACKET_SIZE - HEADER.size

HERE = Path(__file__).resolve().parent
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

folder = HERE.parent / "recordings" / "20261204_123617"

files = sorted(folder.glob("*.jpg"))
if not files:
    raise SystemExit("No files found in this folder")

print(len(files))

frame_id = 0
try:
    while True:
        for file in files:
            jpg = files[file].read_bytes()
            chunk_count = math.ceil(len(jpg) / CHUNK_DATA)
            for chunk in range(chunk_count):
                start = chunk * CHUNK_DATA
                end = start + CHUNK_DATA
                header_bytes = HEADER.pack(frame_id, chunk, chunk_count, len(jpg), 0.0)
                packet = header_bytes + jpg[start:end]
                sock.sendto(packet, DEST)
                print(chunk, len(packet))
                # Setting frame Id
                
                # Set speed at 20fps, 1 frame every 1/20 second which is 0.05 seconds
                time.sleep(0.05)
            
except KeyboardInterrupt:
    print("Keyboard interrupt")
finally:
    sock.close()
