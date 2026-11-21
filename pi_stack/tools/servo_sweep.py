#!/usr/bin/env python3
"""Step the lift servo across its range so you can see where it actually lifts.

    python3 servo_sweep.py                 # 100 -> -90 in 10 deg steps, 1.2 s apart
    python3 servo_sweep.py --from 95 --to 20 --step 5 --hold 1.5

Talks the same ASCII protocol as serial_base.py (V / S / Z / D / E) straight to
the ESP32, so nothing else may hold /dev/esp32 while this runs.
"""
import argparse
import os
import select
import termios
import time
import tty


def open_port(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = termios.B921600 if baud == 921600 else termios.B115200
    a[5] = termios.B921600 if baud == 921600 else termios.B115200
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def drain(fd):
    out = b''
    while True:
        r, _, _ = select.select([fd], [], [], 0.05)
        if not r:
            break
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            break
        if not chunk:
            break
        out += chunk
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/esp32')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--from', dest='lo', type=int, default=100)
    ap.add_argument('--to', dest='hi', type=int, default=-90)
    ap.add_argument('--step', type=int, default=10)
    ap.add_argument('--hold', type=float, default=1.2)
    args = ap.parse_args()

    fd = open_port(args.port, args.baud)
    drain(fd)
    step = -abs(args.step) if args.hi < args.lo else abs(args.step)
    angles = list(range(args.lo, args.hi + step, step))
    print('sweeping %s: %s' % (args.port, angles))
    try:
        for a in angles:
            os.write(fd, ('S %d\n' % a).encode())
            time.sleep(args.hold)
            drain(fd)
            print('  S %+4d' % a, flush=True)
    finally:
        os.write(fd, b'S 50\n')          # leave it somewhere safe
        time.sleep(0.4)
        drain(fd)
        os.close(fd)
    print('done; servo left at S 50')


if __name__ == '__main__':
    main()
