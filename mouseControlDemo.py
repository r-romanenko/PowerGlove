import time
import pydirectinput

# ---------------- Connection settings ----------------
# The glove sends its data over ESP-NOW to the receiver ESP32
# (esp_now_receiver.ino), which is plugged into this computer by USB and
# forwards each line to this serial port. Check Device Manager > Ports for
# the receiver's COM number.
SERIAL_PORT = 'COM4'
BAUD_RATE = 115200

SENSITIVITY = 40.0  # Increased so small movements translate to whole pixels

# Disable PyDirectInput's built-in delay
pydirectinput.PAUSE = 0
pydirectinput.FAILSAFE = True


class SerialSource:
    """Reads 'yaw,pitch,index,middle,ring,pinky' lines from the receiver ESP32's USB serial port."""

    def __init__(self):
        import serial
        self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print(f"Connected to receiver on {SERIAL_PORT}! Letting IMU settle...")
        time.sleep(2)
        self.ser.reset_input_buffer()

    def read_line(self):
        if self.ser.in_waiting > 0:
            # errors='ignore' prevents weird startup bytes from silently breaking the script
            return self.ser.readline().decode('utf-8', errors='ignore').strip()
        return None

    def close(self):
        self.ser.close()


def wrap_angle(delta):
    """Keep an angle change in [-180, 180] so crossing the +/-180 boundary
    doesn't look like a huge jump."""
    return (delta + 180.0) % 360.0 - 180.0


try:
    source = SerialSource()
except Exception as e:
    print(f"Error opening serial port {SERIAL_PORT}: {e}")
    exit()

prev_yaw = None
prev_pitch = None
FINGER_NAMES = ["Index", "Middle", "Ring", "Pinky"]
prev_fingers = [0, 0, 0, 0]  # 1 = pressed, 0 = released
startup_discard = 20  # Throw away the first 20 readings

while True:
    try:
        line = source.read_line()
        if not line:
            continue

        # Format: yaw,pitch,index,middle,ring,pinky
        parts = line.split(',')
        if len(parts) == 6:
            yaw = float(parts[0])
            pitch = float(parts[1])
            fingers = [int(p) for p in parts[2:6]]

            if startup_discard > 0:
                startup_discard -= 1
                prev_yaw = yaw
                prev_pitch = pitch
                continue

            if prev_yaw is not None and prev_pitch is not None:
                # Calculate movement
                dx = wrap_angle(yaw - prev_yaw) * SENSITIVITY
                dy = wrap_angle(pitch - prev_pitch) * SENSITIVITY

                move_x = int(dx)
                move_y = int(dy)

                # Only send command if movement is at least 1 pixel
                if move_x != 0 or move_y != 0:
                    pydirectinput.moveRel(-move_x * 3, -move_y * 2, relative=True)

            for i, name in enumerate(FINGER_NAMES):
                if fingers[i] != prev_fingers[i]:
                    print(f"{name} {'PRESSED' if fingers[i] else 'released'}")

            # Index finger = left click
            if fingers[0] == 1 and prev_fingers[0] == 0:
                pydirectinput.mouseDown()
                print("Left Click DOWN")
            elif fingers[0] == 0 and prev_fingers[0] == 1:
                pydirectinput.mouseUp()
                print("Left Click UP")

            # Middle finger = right click
            if fingers[1] == 1 and prev_fingers[1] == 0:
                pydirectinput.mouseDown(button='right')
                print("Right Click DOWN")
            elif fingers[1] == 0 and prev_fingers[1] == 1:
                pydirectinput.mouseUp(button='right')
                print("Right Click UP")

            # Ring finger = 'w' (move forward)
            if fingers[2] == 1 and prev_fingers[2] == 0:
                pydirectinput.keyDown('w')
                print("W DOWN")
            elif fingers[2] == 0 and prev_fingers[2] == 1:
                pydirectinput.keyUp('w')
                print("W UP")

            # Pinky finger = 'space' (jump)
            if fingers[3] == 1 and prev_fingers[3] == 0:
                pydirectinput.keyDown('space')
                print("Space DOWN")
            elif fingers[3] == 0 and prev_fingers[3] == 1:
                pydirectinput.keyUp('space')
                print("Space UP")

            prev_yaw = yaw
            prev_pitch = pitch
            prev_fingers = fingers

        else:
            print(f"Ignored line (expected 6 values): {line}")

    except ValueError:
        pass  # Silently ignore non-number text like "BNO08x Found!"
    except KeyboardInterrupt:
        print("\nExiting...")
        source.close()
        break
