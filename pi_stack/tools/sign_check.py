import json, time, urllib.request
PI = "http://192.168.43.51:8097"
def tel():
    return json.loads(urllib.request.urlopen(PI + "/telemetry.json", timeout=3).read())
def drive(vx, vy, wz):
    b = json.dumps({"vx": vx, "vy": vy, "wz": wz}).encode()
    urllib.request.urlopen(urllib.request.Request(PI + "/drive", b, {"Content-Type": "application/json"}), timeout=2).read()
def hold(vx, vy, wz, secs):
    t0 = time.time()
    while time.time() - t0 < secs:
        drive(vx, vy, wz); time.sleep(0.08)
    drive(0, 0, 0)
def probe(name, vx, vy, wz, secs=1.2):
    hold(0, 0, 0, 0.3)
    a = tel()["raw"]; yaw0 = tel()["odom"]["yaw"]
    hold(vx, vy, wz, secs)
    time.sleep(0.25)
    b = tel()["raw"]; yaw1 = tel()["odom"]["yaw"]
    print(f"{name:10s} cmd(vx {vx:+.2f} vy {vy:+.2f} wz {wz:+.2f}) -> raw vy {b['vy']:+.4f} wz {b['wz']:+.4f} vx {b['vx']:+.4f}   dyaw {yaw1-yaw0:+.3f}")
probe("A 左移", 0, 0.10, 0)
time.sleep(0.5)
probe("Q 左转", 0, 0, 0.30)
time.sleep(0.5)
probe("W 前进", 0.10, 0, 0)