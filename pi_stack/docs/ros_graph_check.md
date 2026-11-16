> 这些命令在 WSL 的 **Humble** 里验证过；Pi 5 上是 `ros-jazzy-*`，把 `humble` 换成 `jazzy` 即可。

# Real ROS 2 graph check for the QR pipeline

`tests/sim_harness.py` stubs ROS out completely, so it cannot catch anything that only
breaks on a real graph: QoS compatibility, message field validation, `cv_bridge`, or the
OpenCV build itself. This check runs the **real** `qr_node` and feeds it a synthetic
`/camera/image_raw` frame, then reads the pose back from `/qr_detection`.

Nothing here touches the robot; it runs in seconds on the Pi or in WSL.

## 1. OpenCV and numpy versions (do this first, it is the usual failure)

```bash
python3 -c "import cv2, numpy; print(cv2.__version__, hasattr(cv2, 'QRCodeEncoder'), numpy.__version__)"
```

Required: `cv2` from **contrib** wheels, version ≥ 4.6, and `numpy < 2`.

* Ubuntu 22.04's `apt install python3-opencv` gives **OpenCV 4.5.4 without contrib**, and
  its detector is built without QUIRC. `qr_node` then starts fine, logs
  `Library QUIRC is not linked. No decoding is performed.` and never publishes a
  detection. Do not use it.
* OpenCV 5.x pulls in numpy 2.x, and `cv_bridge` then dies with
  `AttributeError: _ARRAY_API not found` inside the image callback.

Working combination (checked 2026-11-17):

```bash
pip3 install --user "numpy==1.26.4" "opencv-contrib-python==4.10.0.84"
```

## 2. Run the node

```bash
source /opt/ros/jazzy/setup.bash
cd ~/7503_GroupProject/pi_stack
export PYTHONPATH=$PWD/src/qr_scanner:$PYTHONPATH
python3 -m qr_scanner.qr_node
```

Expect: `listening on /camera/image_raw, publishing /qr_detected, decoding at most 5.0 Hz`.

## 3. Feed it a frame

```bash
source /opt/ros/jazzy/setup.bash
cd ~/7503_GroupProject/pi_stack
python3 tools/publish_fake_qr.py --text RACKA_4X6M --plate-px 60 --offset-px -30
```

The script exits 0 when a detection arrives and prints the JSON the game manager would
dock on, plus the error against its own geometry:

```
detection: {'fwd': 0.681, 'left': 0.035, 'up': 0.068, 'bearing': 0.051, 'size_px': 42.6, 'text': 'RACKA_4X6M'}
  expected fwd ~0.674 m, got 0.681 m (err 0.7 cm)
  expected left +0.035 m, got +0.035 m
```

Two conventions worth remembering, both bite when you write your own test:

* `qr_node` measures the **code** (inside the quiet zone), so `--plate-px` includes the
  4-module quiet zone and the expected distance uses the smaller code width.
* `left` is positive towards the robot's left, i.e. a plate drawn left of the optical
  axis (`--offset-px -30`) comes back as `left = +0.035`.

Other useful knobs: `--plate some.png` to use a photo of the printed plate instead of a
rendered one, `--qr-side` to match the real print size, `--rate`, `--timeout`.

## 4. What a pass means

* Detection text matches `--text`, so decoding works with the installed OpenCV build.
* `fwd` error stays under ~1 cm at 0.7 m, so the `solvePnP` path agrees with the
  distances the docking controller expects. `tests/test_qr_geometry.py` covers the same
  geometry across 0.25–1.2 m without needing a graph.
* The process does not raise on `CameraInfo` — `p` must have 12 elements, `k` 9.
