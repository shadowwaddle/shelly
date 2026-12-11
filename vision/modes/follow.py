import math
import socket
import struct

ESP_IP = "..."
LISTEN_PORT = 5000

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind( ("0.0.0.0", LISTEN_PORT) )

    try:
        while True:
            packet, _ = sock.recvfrom(2048)
            print(len(packet))
    except KeyboardInterrupt:
        print("Stopped")
    finally:
        sock.close()



    # Loop to receive frames
    
if __name__ == "__main__":
    main()