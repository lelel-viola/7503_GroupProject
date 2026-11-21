"""Measure the Pi 5 EXT5V rail idle vs under motor load, over the real chassis."""
import os
import re
import statistics
import subprocess
import termios
import time
import tty

PORT = '/dev/esp32'


def rail():
    out = subprocess.run(['vcgencmd', 'pmic_read_adc'], capture_output=True, text=True).stdout
    m = re.search(r'EXT5V_V\s+volt\(\d+\)=([0-9.]+)V', out)
    return float(m.group(1)) if m else float('nan')


def sample(n, gap=0.12):
    v = []
    for _ in range(n):
        v.append(rail())
        time.sleep(gap)
    return v


def main():
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    a[4] = a[5] = termios.B921600
    a[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    termios.tcsetattr(fd, termios.TCSANOW, a)

    idle = sample(8, 0.15)
    print('idle   n=%d  min %.3f  median %.3f  max %.3f' % (len(idle), min(idle), statistics.median(idle), max(idle)))

    load = []
    t_end = time.time() + 6.0
    next_v = time.time()
    while time.time() < t_end:
        os.write(fd, b'V 0.12 0 0\n')
        if time.time() >= next_v:
            load.append(rail())
            next_v += 0.2
        time.sleep(0.05)
    os.write(fd, b'V 0 0 0\n')
    print('load   n=%d  min %.3f  median %.3f  max %.3f' % (len(load), min(load), statistics.median(load), max(load)))

    # servo + motors together: this is the lift moment that killed a run
    mix = []
    t_end = time.time() + 12.0
    next_v = time.time()
    k = 0
    while time.time() < t_end:
        os.write(fd, b'V 0.12 0 0\n')
        if int(time.time() * 2) % 2 == 0 and k % 2 == 0:
            os.write(fd, b'S 90\n')
        elif k % 2 == 1:
            os.write(fd, b'S 50\n')
        k += 1
        if time.time() >= next_v:
            mix.append(rail())
            next_v += 0.1
        time.sleep(0.05)
    os.write(fd, b'V 0 0 0\n')
    os.write(fd, b'S 50\n')
    low = [v for v in mix if v < 4.80]
    print('mix    n=%d  min %.3f  median %.3f  max %.3f  under4.80 %d' % (
        len(mix), min(mix), statistics.median(mix), max(mix), len(low)))

    time.sleep(0.6)
    after = sample(5, 0.15)
    print('after  n=%d  min %.3f  median %.3f  max %.3f' % (len(after), min(after), statistics.median(after), max(after)))
    print('drop under load: %.3f V' % (statistics.median(idle) - min(load)))
    print('throttled:', subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True).stdout.strip())
    os.close(fd)


main()
