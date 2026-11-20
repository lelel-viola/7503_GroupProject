#!/usr/bin/env python3
"""Render the mission's QR labels as PNG cards you can show on a screen.

The official plates are 50 mm squares glued to a bracket; you can rehearse the
whole camera path without them by putting a card on a laptop screen at a
measured distance.  Every card carries a 100 mm ruler bar, so a tape measure
over that bar tells you the card's true scale even if the browser zooms.

    python3 make_qr_cards.py                      # all five labels into qr_cards/
    python3 make_qr_cards.py --mm 50 --out /tmp   # 50 mm label, custom directory
    python3 make_qr_cards.py --serve 8091         # render, then serve over HTTP

Labels used by the game manager (see pi_stack/docs/micro_ros_contract.md):
    START, END, RACKA_<code>, RACKB_<code>, RACKC_<code>, RACKD_<code>
Any text works for a bench test; the node only compares the prefix.

Drawing uses cv2.QRCodeEncoder, so there is no dependency beyond OpenCV.
"""
import argparse
import http.server
import os
import socketserver
import sys

import cv2
import numpy as np

PX_PER_MM = 96.0 / 25.4          # CSS pixel at the 96 dpi reference
RULER_MM = 100.0

FRAME_MM = 8.0                   # white quiet zone the decoder needs
LABELS = ['START', 'END', 'RACKA_4X6M', 'RACKB_4X6M', 'RACKC_4X6M', 'RACKD_4X6M']


def qr_bitmap(text):
    """Return a black/white uint8 bitmap of `text` as a QR code.

    OpenCV 4.6 returns the bitmap array directly; some builds return
    (version, size, bitmap) instead, so accept both shapes.
    """
    enc = cv2.QRCodeEncoder.create()
    res = enc.encode(text)
    bitmap = res[-1] if isinstance(res, tuple) else res
    arr = np.array(bitmap, dtype=np.uint8)
    if arr.ndim != 2:                      # flattened row-major
        side = int(round(arr.size ** 0.5))
        arr = arr.reshape(side, side)
    # Drop OpenCV's white quiet zone: the node measures the plate as the black
    # square, so the rendered code - not the padded bitmap - must be `mm` wide.
    dark = np.argwhere(arr < 128)
    if dark.size:
        y0, x0 = dark.min(axis=0)
        y1, x1 = dark.max(axis=0) + 1
        arr = arr[y0:y1, x0:x1]
    return arr, arr.shape[0]


def make_card(text, mm, out_path):
    """Write one card: QR square of `mm` millimetres plus a 100 mm ruler bar."""
    raster, size = qr_bitmap(text)
    qr_px = int(round(mm * PX_PER_MM))
    # nearest neighbour keeps module edges crisp; interpolating would blur them
    big = cv2.resize(raster, (qr_px, qr_px), interpolation=cv2.INTER_NEAREST)
    big = np.where(big > 127, 255, 0).astype(np.uint8)

    pad = 28
    ruler_px = int(round(RULER_MM * PX_PER_MM))
    w = max(qr_px, ruler_px) + 2 * pad
    h = qr_px + 2 * pad + 96
    img = np.full((h, w, 3), 255, np.uint8)

    x0 = (w - qr_px) // 2
    y0 = pad
    img[y0:y0 + qr_px, x0:x0 + qr_px] = cv2.cvtColor(big, cv2.COLOR_GRAY2BGR)

    # ruler
    ry = y0 + qr_px + 26
    rx = (w - ruler_px) // 2
    cv2.rectangle(img, (rx, ry), (rx + ruler_px, ry + 7), (0, 0, 0), -1)
    for t in range(0, int(RULER_MM) + 1, 10):
        x = rx + int(round(t * PX_PER_MM))
        cv2.line(img, (x, ry - 8), (x, ry + 7), (0, 0, 0), 1)

    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, f'{text}   {mm:.0f} mm plate', (pad, h - 52), font, 0.55,
                (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(img, 'the bar must measure 100 mm; tell me the real length',
                (pad, h - 28), font, 0.42, (70, 70, 70), 1, cv2.LINE_AA)
    cv2.imwrite(out_path, img)
    return out_path, size


def serve(directory, port):
    handler = lambda *a, **k: http.server.SimpleHTTPRequestHandler(
        *a, directory=directory, **k)
    with socketserver.TCPServer(('0.0.0.0', port), handler) as httpd:
        print(f'serving {directory} on http://<this-host>:{port}/', flush=True)
        httpd.serve_forever()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mm', type=float, default=50.0,
                    help='plate edge in millimetres (the official plate is 50)')
    ap.add_argument('--out', default='qr_cards')
    ap.add_argument('--labels', nargs='*', default=LABELS)
    ap.add_argument('--serve', type=int, default=0,
                    help='after rendering, serve the directory on this port')
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    for text in args.labels:
        path = os.path.join(args.out, f'{text}.png')
        _, size = make_card(text, args.mm, path)
        print(f'{path}  {args.mm:.0f} mm  {size}x{size} modules')

    if args.serve:
        serve(args.out, args.serve)


if __name__ == '__main__':
    sys.exit(main())
