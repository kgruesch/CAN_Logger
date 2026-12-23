#!/usr/bin/env python3
"""
Capture the ESP32 CAN logger's serial output to a file, and automatically
run can_diff.py on quit if MARK_START / MARK_END windows were recorded.

  <hex ID> + Enter -> set single-frame filter ID (e.g. 264 + Enter)
  *                -> toggle Log All IDs mode
  SPACE            -> toggle logger ON/OFF
  q                -> quit, save file, and run can_diff.py

Usage:   python canlog.py COM5
Needs:   pip install pyserial
"""
import os
import sys
import time
import threading
import datetime
import subprocess
import serial

try:
    import msvcrt  # Windows
    def get_key():
        if not msvcrt.kbhit():
            return None
        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):  # swallow arrow/function key prefix
            msvcrt.getwch()
            return None
        return ch
except ImportError:  # Linux / macOS: Enter-terminated input
    import select
    def get_key():
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            return " " if line == "\n" else line
        return None

if len(sys.argv) < 2:
    sys.exit("usage: python canlog.py <port>   e.g. COM5 or /dev/ttyACM0")

# Open with DTR/RTS low so opening the port doesn't reset the ESP32-S3
ser = serial.Serial()
ser.port = sys.argv[1]
ser.baudrate = 115200
ser.timeout = 0.1
ser.dtr = False
ser.rts = False
ser.open()

fname = datetime.datetime.now().strftime("canlog_%Y%m%d_%H%M%S.txt")
out = open(fname, "w", buffering=1)
print(f"Logging to {fname}")
print("Controls: [hex ID + Enter] = filter ID | [*] = all IDs | [SPACE] = start/stop | [q] = quit & analyze\n")

stop = threading.Event()
stats = {
    "lines": 0,
    "marks": 0,
    "logger": "OFF",
    "filter": "0x000",
    "id_buf": "",
}
quit_with_q = False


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
            if " MARK_START " in line:
                stats["marks"] += 1
            elif line.startswith("Logger On"):
                stats["logger"] = "ON"
            elif line.startswith("Logger Off"):
                stats["logger"] = "OFF"
            elif "ENABLED" in line and "All" in line:
                stats["filter"] = "ALL"
            elif "DISABLED" in line and "All" in line:
                stats["filter"] = stats["last_id"] if "last_id" in stats else "SINGLE"


t = threading.Thread(target=reader, daemon=True)
t.start()

last_status = 0
try:
    while not stop.is_set():
        k = get_key()
        if k is not None:
            # Handle multi-character line input on POSIX fallback
            if len(k) > 1:
                stripped = k.strip()
                if stripped.lower() == "q":
                    quit_with_q = True
                    break
                elif stripped == "*":
                    ser.write(b"*")
                elif stripped:
                    ser.write((stripped + "\n").encode("utf-8"))
                    stats["last_id"] = f"0x{stripped.upper()}"
                    stats["filter"] = stats["last_id"]
            else:
                if k == " ":
                    ser.write(b" ")
                elif k == "*":
                    stats["id_buf"] = ""
                    ser.write(b"*")
                elif k.lower() == "q":
                    quit_with_q = True
                    break
                elif k in ("\r", "\n"):
                    if stats["id_buf"]:
                        hex_id = stats["id_buf"].upper()
                        ser.write((hex_id + "\n").encode("utf-8"))
                        stats["last_id"] = f"0x{hex_id}"
                        stats["filter"] = stats["last_id"]
                        stats["id_buf"] = ""
                elif k == "\x08":  # Backspace
                    stats["id_buf"] = stats["id_buf"][:-1]
                elif k.lower() in "0123456789abcdef":
                    if len(stats["id_buf"]) < 3:
                        stats["id_buf"] += k.upper()

        if time.time() - last_status > 0.25:
            last_status = time.time()
            typing = f" typing: {stats['id_buf']}_" if stats["id_buf"] else ""
            status = (
                f"\rlogger: {stats['logger']:<4} "
                f"filter: {stats['filter']:<7} "
                f"lines: {stats['lines']:<8} "
                f"marks: {stats['marks']:<4}"
                f"{typing:<16}"
            )
            print(status, end="", flush=True)
        time.sleep(0.02)
except KeyboardInterrupt:
    pass
finally:
    stop.set()
    t.join(timeout=1)
    out.flush()
    out.close()
    ser.close()
    print(f"\nSaved {stats['lines']} lines to {fname}")

    if quit_with_q and stats["marks"] > 0:
        diff_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "can_diff.py")
        if os.path.exists(diff_script):
            print(f"\nRunning can_diff.py on {fname}...\n")
            subprocess.run([sys.executable, diff_script, fname], check=False)
        else:
            print(f"\nNote: {diff_script} not found; skipping auto-diff.")
