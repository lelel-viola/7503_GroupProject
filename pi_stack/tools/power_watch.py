"""Log the Pi 5 5 V rail at 5 Hz so a crash leaves a breadcrumb."""
import os
import re
import subprocess
import time

OUT = os.path.expanduser('~/dase7503/logs/power.csv')


def rail():
    out = subprocess.run(['vcgencmd', 'pmic_read_adc'], capture_output=True, text=True).stdout
    vals = {}
    for name in ('EXT5V_V', 'VDD_CORE_A', 'VDD_CORE_V'):
        m = re.search(name + r'\s+\w+\((\d+)\)=([0-9.]+)', out)
        if m:
            vals[name] = float(m.group(2))
    return vals


def main():
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    t0 = time.time()
    with open(OUT, 'w') as f:
        f.write('t,ext5v,core_a,core_v,load1,throttled\n')
        while True:
            v = rail()
            load = open('/proc/loadavg').read().split()[0]
            thr = subprocess.run(['vcgencmd', 'get_throttled'],
                                 capture_output=True, text=True).stdout.strip().split('=')[-1]
            f.write('%.1f,%.3f,%.3f,%.3f,%s,%s\n' % (
                time.time() - t0, v.get('EXT5V_V', 0.0), v.get('VDD_CORE_A', 0.0),
                v.get('VDD_CORE_V', 0.0), load, thr))
            f.flush()
            time.sleep(0.2)


main()
