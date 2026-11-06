
"""
==================================================
WVI - WIRELESS VISION INTERFACE
VERSION 3.0
==================================================

Features:
1. Multi-key keyboard control
2. Arduino serial communication
3. CSV data recording
4. Timestamp logging
5. Simultaneous directional control
6. Safe shutdown

CONTROLS:
W = Forward
S = Reverse
D = Right
A = Left
ESC = Exit
"""

import time
import csv
import serial

from pathlib import Path
from datetime import datetime
from pynput import keyboard


# ================================================
# 1. SYSTEM CONFIGURATION
# ================================================

SERIAL_PORT = "COM12"
BAUD_RATE = 9600

KEY_BITS = {
    "w": 0x01,  # Forward
    "s": 0x02,  # Reverse
    "d": 0x04,  # Right
    "a": 0x08   # Left
}

BIT_DIRECTIONS = {
    0x01: "FORWARD",
    0x02: "REVERSE",
    0x04: "RIGHT",
    0x08: "LEFT"
}


# ================================================
# 2. CSV CONFIGURATION
# ================================================

SCRIPT_DIR = Path(__file__).resolve().parent

LOG_FOLDER = SCRIPT_DIR / "WVI_Recordings"
LOG_FOLDER.mkdir(exist_ok=True)

filename = datetime.now().strftime(
    "WVI_V3_%Y%m%d_%H%M%S.csv"
)

CSV_PATH = LOG_FOLDER / filename


# ================================================
# 3. KEYBOARD STATE
# ================================================

pressed_keys = set()

last_state = 0

start_time = time.monotonic()


# ================================================
# 4. CSV LOGGER
# ================================================

csv_file = None
writer = None


def record_event(event, key, state):

    elapsed = time.monotonic() - start_time

    timestamp = datetime.now().isoformat(
        timespec="milliseconds"
    )

    held_keys = "+".join(sorted(pressed_keys))

    active_directions = []

    for bit, direction in BIT_DIRECTIONS.items():

        if state & bit:
            active_directions.append(direction)

    direction_text = "+".join(active_directions)

    if not direction_text:
        direction_text = "STOP"

    command = format(state, "X")

    writer.writerow([
        timestamp,
        round(elapsed, 3),
        event,
        key,
        held_keys,
        direction_text,
        state,
        command
    ])

    csv_file.flush()


# ================================================
# 5. MOVEMENT STATE CALCULATION
# ================================================

def calculate_state():

    state = 0

    # Forward and reverse cancel if both held
    if "w" in pressed_keys and "s" not in pressed_keys:
        state |= 0x01

    elif "s" in pressed_keys and "w" not in pressed_keys:
        state |= 0x02

    # Left and right cancel if both held
    if "d" in pressed_keys and "a" not in pressed_keys:
        state |= 0x04

    elif "a" in pressed_keys and "d" not in pressed_keys:
        state |= 0x08

    return state


# ================================================
# 6. UPDATE ARDUINO
# ================================================

def update_movement(event, key):

    global last_state

    new_state = calculate_state()

    # Send command only when movement changes
    if new_state != last_state:

        command = format(new_state, "X")

        arduino.write(command.encode("ascii"))

        last_state = new_state

        active = []

        for bit, direction in BIT_DIRECTIONS.items():

            if new_state & bit:
                active.append(direction)

        if active:
            print("Movement:", " + ".join(active))
        else:
            print("Movement: STOP")

    record_event(event, key, new_state)


# ================================================
# 7. KEY PRESS HANDLER
# ================================================

def on_press(key):

    try:
        pressed = key.char.lower()

    except AttributeError:
        pressed = None

    # ESC exits the program
    if key == keyboard.Key.esc:

        pressed_keys.clear()

        arduino.write(b"0")

        record_event("EXIT", "ESC", 0)

        return False

    if pressed in KEY_BITS:

        # Ignore repeated key-down events
        if pressed not in pressed_keys:

            pressed_keys.add(pressed)

            update_movement("KEY_DOWN", pressed)


# ================================================
# 8. KEY RELEASE HANDLER
# ================================================

def on_release(key):

    try:
        released = key.char.lower()

    except AttributeError:
        released = None

    if released in KEY_BITS:

        if released in pressed_keys:

            pressed_keys.remove(released)

            update_movement("KEY_UP", released)


# ================================================
# 9. MAIN PROGRAM
# ================================================

def main():

    global arduino
    global csv_file
    global writer

    print("\n====================================")
    print(" WVI - WIRELESS VISION INTERFACE")
    print(" VERSION 3.0")
    print("====================================")

    print("\nConnecting to Arduino...")

    try:

        arduino = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=1
        )

        time.sleep(2)

        arduino.write(b"0")

        print("Arduino connected successfully!")

    except serial.SerialException as error:

        print("Arduino connection failed:")
        print(error)

        return

    # Open CSV recording
    csv_file = open(
        CSV_PATH,
        "w",
        newline="",
        encoding="utf-8"
    )

    writer = csv.writer(csv_file)

    writer.writerow([
        "Timestamp",
        "Elapsed_Time",
        "Event",
        "Key",
        "Keys_Held",
        "Active_Directions",
        "State_Bits",
        "Arduino_Command"
    ])

    print("\nCONTROLS")
    print("W = Forward")
    print("S = Reverse")
    print("D = Right")
    print("A = Left")
    print("Combine keys for simultaneous movement")
    print("ESC = Exit")

    print("\nCSV recording active.")
    print("Recording:", CSV_PATH)

    print("\nWVI V3 READY!\n")

    try:

        with keyboard.Listener(
            on_press=on_press,
            on_release=on_release
        ) as listener:

            listener.join()

    except KeyboardInterrupt:

        print("\nKeyboard interruption detected.")

    finally:

        # Stop all movement
        pressed_keys.clear()

        if arduino.is_open:

            arduino.write(b"0")
            arduino.close()

        csv_file.close()

        print("\n====================================")
        print(" WVI V3 SHUTDOWN")
        print("====================================")

        print("Arduino disconnected.")
        print("CSV recording saved.")
        print("File:", CSV_PATH)


# ================================================
# 10. PROGRAM ENTRY POINT
# ================================================

if __name__ == "__main__":

    main()
