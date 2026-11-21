import socket
import struct
import time

from pynput import keyboard

# ---- settings ----
ESP_IP     = "172.20.10.3"   # from the ESP32 monitor's "got IP" line
ESP_PORT   = 5001            # the port UdpLink listens on
SEND_HZ    = 20              # packets per second
DRIVE_PWR  = 1            # forward/back power when W/S held (-1..1)
TURN_RATE  = 180            # degrees per second the target moves when A/D held

# ---- live PID tuning (sent to the ESP32 as '<fff' = 12 bytes) ----
# Start values: keep these the same as headingPid(...) in test_teleop.cpp
kp, ki, kd = 0.1, 0.0, 0.005
GAIN_STEP  = 1.25          # each tap multiplies/divides a gain by this
KD_MIN     = 0.0005        # tapping 3 below this sets Kd to exactly 0; 4 from 0 jumps back here

# ---- keyboard: keep a set of keys currently held ----
held = set()

def on_press(key):
    try:
        held.add(key.char.lower())
    except AttributeError:
        pass  # special key (shift, arrows...) with no .char

def on_release(key):
    if key == keyboard.Key.esc:
        return False  # stops the listener -> main loop exits
    try:
        held.discard(key.char.lower())
    except AttributeError:
        pass

listener = keyboard.Listener(on_press=on_press, on_release=on_release)
listener.start()

# ---- UDP ----
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# ---- main loop ----
target_heading = 0.0
dt = 1.0 / SEND_HZ
print("W/S = drive, A/D = turn, R = +90 deg, Esc = quit")
print("1/2 = Kp down/up   3/4 = Kd down/up")

def send_gains():
    sock.sendto(struct.pack('<fff', kp, ki, kd), (ESP_IP, ESP_PORT))

was_held = set()           # keys held last loop, for one-shot (tap) keys
last_gains_send = 0.0
send_gains()

try:
    while listener.running:
        # Forward / back: plain power
        speed = 0.0
        if 'w' in held: speed += DRIVE_PWR
        if 's' in held: speed -= DRIVE_PWR

        # Left / right: move the TARGET; the ESP32's PID turns the car to it.
        # Convention: positive heading = left (counter-clockwise), like the gyro.
        if 'a' in held: target_heading += TURN_RATE * dt
        if 'd' in held: target_heading -= TURN_RATE * dt

        # One-shot keys: true only on the loop where the key went down
        tapped = held - was_held
        was_held = set(held)

        # Rotates car 90 degrees
        if 'r' in tapped:
            target_heading += 90

        # Gain tuning
        changed = True
        if   '1' in tapped: kp /= GAIN_STEP
        elif '2' in tapped: kp *= GAIN_STEP
        elif '3' in tapped: kd = 0.0 if kd / GAIN_STEP < KD_MIN else kd / GAIN_STEP
        elif '4' in tapped: kd = KD_MIN if kd == 0.0 else kd * GAIN_STEP
        else: changed = False

        # Send on change, and once a second anyway in case a packet was lost (UDP)
        now = time.monotonic()
        if changed or now - last_gains_send > 1.0:
            send_gains()
            last_gains_send = now

        # '<ff' = two little-endian 4-byte floats, matching WireCommand
        sock.sendto(struct.pack('<ff', speed, target_heading), (ESP_IP, ESP_PORT))

        print(f"\rspeed {speed:+.2f}  target {target_heading:+7.1f} deg  "
              f"kp {kp:.4f}  kd {kd:.4f}  keys {sorted(held)}   ",
              end="", flush=True)
        time.sleep(dt)
except KeyboardInterrupt:
    pass  # Ctrl+C also quits

print("\nstopped (the ESP32 failsafe will stop the car in ~300 ms)")