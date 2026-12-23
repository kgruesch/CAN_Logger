#!/usr/bin/env python3
"""
Capture the ESP32 CAN logger's serial output to a file.

  SPACE  -> sends a space to the ESP (toggles its logger on/off, same as in Termite)
  q      -> stop and close the file

Usage:   python canlog.py COM5
Needs:   pip install pyserial
"""
import sys
import time
import threading
import datetime

import serial

try:
    import msvcrt          # Windows
    def get_key():
        return msvcrt.getwch() if msvcrt.kbhit() else None
except ImportError:        # Linux / macOS: fall back to Enter-terminated input
    import select
    def get_key():
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            return " " if line.strip() == "" else line.strip()[0]
        return None

if len(sys.argv) < 2:
    sys.exit("usage: python canlog.py <port>   e.g. COM5 or /dev/ttyACM0")

# Open with DTR/RTS low so opening the port doesn't reset the ESP32-S3
ser = serial.Serial()
ser.port = sys.argv[1]
ser.baudrate = 115200       # ignored by native USB, harmless
ser.timeout = 0.1
ser.dtr = False
ser.rts = False
ser.open()

fname = datetime.datetime.now().strftime("canlog_%Y%m%d_%H%M%S.txt")
out = open(fname, "w", buffering=1)   # line-buffered
print(f"Logging to {fname}")
print("SPACE = toggle ESP logger, q = quit\n")

stop = threading.Event()
stats = {"lines": 0, "marks": 0, "logger": "unknown"}


def reader():
    buf = b""
    while not stop.is_set():
        try:
            chunk = ser.read(4096)
        except serial.SerialException:
            print("\nSerial port lost.")
            stop.set()
            return
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode("utf-8", errors="replace").rstrip("\r")
            out.write(line + "\n")
            stats["lines"] += 1
            if " MARK " in line:
                stats["marks"] += 1
            elif line.startswith("Logger On"):
                stats["logger"] = "ON"
            elif line.startswith("Logger Off"):
                stats["logger"] = "OFF"


t = threading.Thread(target=reader, daemon=True)
t.start()

last_status = 0
try:
    while not stop.is_set():
        k = get_key()
        if k == " ":
            ser.write(b" ")
        elif k and k.lower() == "q":
            break
        if time.time() - last_status > 0.5:
            last_status = time.time()
            print(f"\rlogger: {stats['logger']:<7} lines: {stats['lines']:<8} marks: {stats['marks']:<4}",
                  end="", flush=True)
        time.sleep(0.02)
except KeyboardInterrupt:
    pass
finally:
    stop.set()
    t.join(timeout=1)
    out.close()
    ser.close()
    print(f"\nSaved {stats['lines']} lines to {fname}")
