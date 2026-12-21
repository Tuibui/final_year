#!/usr/bin/env python3
"""Read the GL-V per-beam status from the ESP8266 IO-Link master over USB serial.

The ESP prints lines like
  [BEAM] 01 |....##..........| 40  blocked  2  beams 5-6  OSSD OFF
This script parses them into a list of 40 booleans (True = blocked), beam 1 first.
NON-SAFETY demo data: never use it in place of the OSSD outputs.
"""
import argparse
import re
import sys
import time

import serial

DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0"
BEAM_RE = re.compile(r"\[BEAM\] (\d+) \|([.#]+)\| (\d+).*OSSD (ON|OFF)")


def parse(line):
    """Return (blocked list beam1..N, ossd_on) or None."""
    m = BEAM_RE.search(line)
    if not m:
        return None
    first, bar, ossd = int(m.group(1)), m.group(2), m.group(4) == "ON"
    blocked = [c == "#" for c in bar]
    if first != 1:                       # 'f' flipped view on the ESP: beam 40 printed first
        blocked.reverse()
    return blocked, ossd


def lines(port, baud=115200):
    s = serial.Serial(None, baud, timeout=1)
    s.port = port
    s.dtr = s.rts = False                # keep the ESP from resetting on open
    s.open()
    buf = b""
    while True:
        buf += s.read(512)
        *done, buf = buf.split(b"\n")
        for raw in done:
            yield raw.decode(errors="replace").strip()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--raw", action="store_true", help="print every line from the ESP")
    a = ap.parse_args()
    last = None
    for line in lines(a.port):
        if a.raw:
            print(line, flush=True)
            continue
        r = parse(line)
        if r is None:
            if line.startswith(("[OP] STOP", "[ISDU]")):
                print(time.strftime("%H:%M:%S"), line, flush=True)
            continue
        blocked, ossd = r
        if (blocked, ossd) != last:
            idx = [i + 1 for i, b in enumerate(blocked) if b]
            print(time.strftime("%H:%M:%S"), "".join("#" if b else "." for b in blocked),
                  "blocked", idx or "-", "OSSD", "ON" if ossd else "OFF", flush=True)
            last = (blocked, ossd)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
    except serial.SerialException as e:
        sys.exit(f"serial error: {e}\nIs the user in group dialout? Is another program using the port?")
