# WVI - Wireless Vision Interface (Version 3.0, Multi-key Control)

Hold several keys at once; the Arduino receives one complete movement state. Every key event is logged to CSV so the keyboard actions can later label a phone-camera dataset.

## Controls
| Keys        | Arduino output  |
|-------------|-----------------|
| W           | Forward LED     |
| S           | Reverse LED     |
| D           | Right LED       |
| A           | Left LED        |
| W + D       | Forward + Right |
| W + A       | Forward + Left  |
| S + D       | Reverse + Right |
| S + A       | Reverse + Left  |
| Release all | All LEDs OFF    |
| ESC         | Exit safely     |

Opposites cancel: W + S cancels forward/reverse, A + D cancels left/right.

## Folder structure
```
WVI_V3/
├── WVI_V3.py
├── requirements.txt
├── README.md
├── WVI_V3_Firmware/
│   └── WVI_V3_Firmware.ino
└── WVI_Recordings/
```

## Serial protocol
One hexadecimal character is a 4-bit bitmask (9600 baud):

| Bit | Value | Direction |
|-----|-------|-----------|
| 0   | 1     | Forward   |
| 1   | 2     | Reverse   |
| 2   | 4     | Right     |
| 3   | 8     | Left      |

Example: W + D = 0101 = `5`. `0` = stop.

## Hardware
D4 Forward, D5 Reverse, D6 Right, D7 Left, each LED through a 220-330 ohm resistor to common GND.

## Run
1. Upload `WVI_V3_Firmware/WVI_V3_Firmware.ino` to the Arduino Uno.
2. `python -m pip install -r requirements.txt`
3. Check `SERIAL_PORT` in `WVI_V3.py` (default `COM12`); close the Arduino Serial Monitor.
4. `python WVI_V3.py`
5. Test W, A, S, D individually, then W+D and W+A, then release one key while holding another.

## CSV columns
`Timestamp, Elapsed_Time, Event, Key, Keys_Held, Active_Directions, State_Bits, Arduino_Command`

## Note
Still a keyboard-and-LED test system. For the rover, keep this architecture and replace the LED outputs with motor-driver commands.
