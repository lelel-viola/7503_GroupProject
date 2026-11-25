"""QR decoding helpers.

OpenCV's QRCodeDetector is tried first because it handled perspective and
blur better than zbar in our synthetic tests. pyzbar (ZBar) is kept as a
fallback since it often wins on clean, high-contrast captures.
"""

import cv2
import numpy as np


def _candidates(gray):
    """Yield increasingly aggressive preprocessed variants of a gray image."""
    yield gray

    height, width = gray.shape[:2]
    if max(height, width) < 640:
        scale = 2
        yield cv2.resize(gray, (width * scale, height * scale),
                         interpolation=cv2.INTER_CUBIC)

    # Adaptive threshold copes with uneven lighting on the game field.
    yield cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        cv2.THRESH_BINARY, 31, 5)


def order_corners(pts):
    """Sort 4 points as top-left, top-right, bottom-right, bottom-left."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    total = pts.sum(axis=1)
    diff = pts[:, 0] - pts[:, 1]
    return np.array([pts[np.argmin(total)], pts[np.argmax(diff)],
                     pts[np.argmax(total)], pts[np.argmin(diff)]])


def _candidates_scaled(gray):
    """Like _candidates but also yields the scale factor of each variant."""
    yield gray, 1.0
    height, width = gray.shape[:2]
    # A small plate is only ~3 px per module at 0.4 m on a 640x480 frame; decoding the
    # 2x upscaled frame raised the success rate at 0.45 m from 83 % to 100 % in tests.
    if max(height, width) <= 640:
        yield cv2.resize(gray, (width * 2, height * 2),
                         interpolation=cv2.INTER_CUBIC), 2.0
    yield cv2.adaptiveThreshold(
        gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
        cv2.THRESH_BINARY, 31, 5), 1.0


def _detect(gray, detector, down, ox, oy):
    """Try every preprocessing candidate on one buffer, return (text, corners)."""
    for candidate, scale in _candidates_scaled(gray):
        try:
            data, points, _straight = detector.detectAndDecode(candidate)
        except cv2.error:
            continue
        if data and points is not None and np.asarray(points).size >= 8:
            corners = order_corners(np.asarray(points).reshape(-1, 2) / (scale * down))
            corners = corners + np.array([ox, oy], float)
            return data, corners
    return None, None


def _detect_zbar(gray, down, ox, oy):
    try:
        from PIL import Image
        from pyzbar.pyzbar import decode as zbar_decode
    except ImportError:
        return None, None
    for candidate, scale in _candidates_scaled(gray):
        try:
            results = zbar_decode(Image.fromarray(candidate))
        except Exception:
            continue
        if results:
            r = results[0]
            poly = [(p.x, p.y) for p in r.polygon]
            if len(poly) != 4:
                x, y, w, h = r.rect
                poly = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]
            corners = order_corners(np.asarray(poly, float) / (scale * down))
            corners = corners + np.array([ox, oy], float)
            return r.data.decode('utf-8', errors='replace'), corners
    return None, None


# The plate always ends up low in the frame (the camera looks slightly up), so the
# crop is taken from 45 % of the height down.  480x360 keeps the plate at native
# pixels and costs ~40 % less than the whole 640x480 frame.
ROI_W, ROI_H, ROI_TOP = 480, 360, 0.45


def decode_qr_ex(image_bgr, max_width=640):
    """Decode a QR code and also return its four corners.

    Returns ``(text, corners)`` where corners is a 4x2 float array in the pixel
    coordinates of the ORIGINAL image (top-left, top-right, bottom-right,
    bottom-left), or ``(None, None)``.  The corners let the robot compute where
    the plate is (see geometry.py), not only what it says.
    """
    if image_bgr is None or image_bgr.size == 0:
        return None, None

    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    detector = cv2.QRCodeDetector()
    h, w = gray.shape[:2]

    # 1. the lower-middle crop, at native resolution
    if w >= ROI_W and h >= ROI_H:
        x0 = (w - ROI_W) // 2
        y0 = max(0, min(h - ROI_H, int(h * ROI_TOP)))
        crop = gray[y0:y0 + ROI_H, x0:x0 + ROI_W]
        data, corners = _detect(crop, detector, 1.0, x0, y0)
        if data:
            return data, corners
        data, corners = _detect_zbar(crop, 1.0, x0, y0)
        if data:
            return data, corners

    # 2. the whole frame, downscaled only if it is wider than max_width
    down = 1.0
    if max_width and w > max_width:
        down = max_width / w
        gray = cv2.resize(gray, None, fx=down, fy=down, interpolation=cv2.INTER_AREA)
    data, corners = _detect(gray, detector, down, 0, 0)
    if data:
        return data, corners
    return _detect_zbar(gray, down, 0, 0)


def decode_qr(image_bgr, max_width=640):
    """Return the first decoded QR string in the image, or None.

    Frames wider than max_width are downscaled first: on the Pi 5 this cut
    the per-frame cost from ~80 ms to ~25 ms, and a QR that fills a useful
    part of the frame still decodes at half resolution.
    """
    text, _corners = decode_qr_ex(image_bgr, max_width)
    return text
