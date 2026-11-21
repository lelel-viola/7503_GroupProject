"""Spin the wheels for N seconds over the serial link and report what the encoders saw."""
import os
import sys
import termios
import time
import tty

PORT = '/dev/esp32'
vx = float(sys.argv[1]) if len(sys.argv) > 1 else 0.15
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0

fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
tty.setraw(fd)
a = termios.tcgetattr(fd)
a[4] = a[5] = termios.B921600
a[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
termios.tcsetattr(fd, termios.TCSANOW, a)

buf = b''


def pump():
    global buf
    try:
        buf += os.read(fd, 4096)
    except OSError:
        pass
    out = []
    while b'\n' in buf:
        line, buf = buf.split(b'\n', 1)
        out.append(line.decode('ascii', 'ignore').strip())
    return out


def counts(frames):
    last = None
    for f in frames:
        if f.startswith('E '):
            parts = f.split()
            last = [int(x) for x in parts[1:5]] if len(parts) >= 5 else last
    return last


pump()
start = None
for _ in range(6):                     # E is answered once per command; retry
    os.write(fd, b'E\n')
    time.sleep(0.25)
    start = counts(pump()) or start
    if start:
        break

print('spinning vx=%.2f for %.1f s (watch the wheels)' % (vx, secs))
t_end = time.time() + secs
while time.time() < t_end:
    os.write(fd, ('V %.3f 0 0\n' % vx).encode())
    time.sleep(0.05)
os.write(fd, b'V 0 0 0\n')
time.sleep(0.5)
end = None
for _ in range(6):
    os.write(fd, b'E\n')
    time.sleep(0.25)
    end = counts(pump()) or end
    if end:
        break
os.close(fd)

print('encoder start', start)
print('encoder end  ', end)
if start and end:
    d = [e - s for s, e in zip(start, end)]
    print('delta        ', d, ' (counts per wheel, 1040/rev -> %.3f rev)' % (sum(abs(x) for x in d) / 4.0 / 1040.0))
else:
    print('no E frame came back -- is /dev/esp32 the chassis?')
