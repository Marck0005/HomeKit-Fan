"""Serial port <-> project folder bridge.

Logs the ESP32 output to capture.log and sends it every new line added to
commands.txt. It only passes text over the serial port: it does not run
anything on the PC. Close it with Ctrl+C.

Usage: python bridge.py [COMx]
"""
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

HERE = Path(__file__).resolve().parent
COMMANDS = HERE / "commands.txt"
LOG = HERE / "capture.log"
ESPRESSIF_VID = 0x303A
VIDS = {ESPRESSIF_VID, 0x10C4, 0x1A86, 0x0403}  # Espressif, CP210x, CH340, FTDI


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    ports = [p for p in list_ports.comports() if p.vid in VIDS]
    ports.sort(key=lambda p: p.vid != ESPRESSIF_VID)
    return ports[0].device if ports else None


def main():
    COMMANDS.touch()
    position = COMMANDS.stat().st_size  # ignore old commands
    with open(LOG, "ab", buffering=0) as log:
        def note(text):
            print(text, flush=True)
            log.write(f"\n## {time.strftime('%H:%M:%S')} {text}\n".encode())

        warned = False
        while True:
            port = find_port()
            if not port:
                if not warned:
                    note("ESP32 not found, waiting...")
                    warned = True
                time.sleep(1)
                continue
            try:
                with serial.Serial(port, 115200, timeout=0.1, write_timeout=5) as s:
                    note(f"Connected to {port}")
                    warned = False
                    while True:
                        data = s.read(4096)
                        if data:
                            log.write(data)
                            text = data.decode("utf-8", "replace")
                            sys.stdout.write(text.encode("ascii", "replace").decode())
                            sys.stdout.flush()
                        with open(COMMANDS, "rb") as f:
                            f.seek(position)
                            pending = f.read()
                        end = pending.rfind(b"\n") + 1
                        if end:
                            position += end
                            for line in pending[:end].splitlines():
                                if line.strip():
                                    s.write(line.strip() + b"\n")
            except (serial.SerialException, OSError) as e:
                if not warned:
                    note(f"Port not available: {e}")
                    warned = True
                time.sleep(1)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
