# SPDX-License-Identifier: Apache-2.0
"""Desktop emulation of the parts of the OpenMV API that openmv/main.py uses.

This lets the *unmodified* `openmv/main.py` run on a PC: `run_main()` reads the
file, installs fake `sensor` and `pyb` modules, and executes it. Every call to
`sensor.snapshot()` hands control back to the caller, which supplies the next
camera frame and gets a record of everything main.py computed for the previous
frame (masks, lane points, steering vector, PID state, wheel speeds).

Only the behaviour main.py relies on is emulated, following the OpenMV
firmware semantics as closely as is practical:

* Pixels are stored as RGB565 (each channel quantised to 5/6/5 bits).
* LAB thresholds use standard CIELAB (sRGB, D65), L 0..100, A/B -128..127,
  rounded to integers, as in OpenMV's lookup tables.
* `rotation_corr(corners=...)` is a 4-point homography that maps the corners
  to (0, 0), (w-1, 0), (w-1, h-1), (0, h-1), sampled nearest-neighbour; source
  pixels outside the frame become black.
* `dilate`/`erode` use a (2*size+1)^2 square kernel with edge clamping and the
  firmware's default thresholds.
* `find_blobs` uses 4-connected flood fill, the `pixels_threshold` and
  `area_threshold` filters, and OpenMV's bounding-box merge (with `margin`).

Known simplifications: the `x_stride`/`y_stride` seed skipping is not modelled
(it only matters for blobs of one or two pixels, far below the thresholds in
use), and the drawing helpers only cover what main.py calls.

Requires: numpy. No OpenMV hardware or firmware needed.
"""

import math
import re
import sys
import types
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
MAIN_PY = REPO_ROOT / "openmv" / "main.py"

WIDTH, HEIGHT = 160, 120   # QQVGA, as configured by main.py


# =============================================================================
# Colour handling
# =============================================================================

def to_rgb565(rgb):
    """Quantise an HxWx3 uint8 RGB array to the values RGB565 can represent."""
    rgb = np.asarray(rgb, dtype=np.uint8)
    r5 = (rgb[..., 0] >> 3).astype(np.int32)
    g6 = (rgb[..., 1] >> 2).astype(np.int32)
    b5 = (rgb[..., 2] >> 3).astype(np.int32)
    out = np.empty_like(rgb)
    out[..., 0] = np.round(r5 * 255 / 31)
    out[..., 1] = np.round(g6 * 255 / 63)
    out[..., 2] = np.round(b5 * 255 / 31)
    return out


def _build_lab_table():
    """LAB value (L, A, B as int) for every one of the 65536 RGB565 colours."""
    idx = np.arange(65536)
    r = ((idx >> 11) & 0x1F) * 255 / 31
    g = ((idx >> 5) & 0x3F) * 255 / 63
    b = (idx & 0x1F) * 255 / 31
    c = np.stack([r, g, b], axis=-1) / 255.0
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    m = np.array([[0.4124, 0.3576, 0.1805],
                  [0.2126, 0.7152, 0.0722],
                  [0.0193, 0.1192, 0.9505]])
    xyz = lin @ m.T / np.array([0.95047, 1.0, 1.08883])
    f = np.where(xyz > 0.008856, np.cbrt(xyz), 7.787 * xyz + 16 / 116)
    lab = np.stack([116 * f[:, 1] - 16,
                    500 * (f[:, 0] - f[:, 1]),
                    200 * (f[:, 1] - f[:, 2])], axis=-1)
    return np.round(lab).astype(np.int16)


_LAB_TABLE = _build_lab_table()


def rgb_to_lab(rgb):
    """HxWx3 RGB (already RGB565-quantised) -> HxWx3 int LAB."""
    rgb = np.asarray(rgb)
    idx = ((rgb[..., 0].astype(np.int32) >> 3) << 11) \
        | ((rgb[..., 1].astype(np.int32) >> 2) << 5) \
        | (rgb[..., 2].astype(np.int32) >> 3)
    return _LAB_TABLE[idx]


def threshold_mask(rgb, thresholds, invert=False):
    """True where a pixel falls inside ANY of the LAB threshold tuples.

    A tuple may be (L_min, L_max) or (L_min, L_max, A_min, A_max, B_min, B_max);
    missing bounds default to the full range and min/max are re-ordered if
    swapped, like the firmware does.
    """
    lab = rgb_to_lab(rgb)
    full = (0, 100, -128, 127, -128, 127)
    hit = np.zeros(lab.shape[:2], dtype=bool)
    for t in thresholds:
        t = tuple(t) + full[len(t):]
        ok = np.ones_like(hit)
        for ch in range(3):
            lo, hi = sorted((t[2 * ch], t[2 * ch + 1]))
            ok &= (lab[..., ch] >= lo) & (lab[..., ch] <= hi)
        hit |= ok
    return ~hit if invert else hit


# =============================================================================
# Geometry
# =============================================================================

def homography(src, dst):
    """3x3 H with H @ (x, y, 1) ~ (u, v, 1) for four point correspondences."""
    a, b = [], []
    for (x, y), (u, v) in zip(src, dst):
        a.append([x, y, 1, 0, 0, 0, -u * x, -u * y]); b.append(u)
        a.append([0, 0, 0, x, y, 1, -v * x, -v * y]); b.append(v)
    h = np.linalg.solve(np.array(a, float), np.array(b, float))
    return np.append(h, 1.0).reshape(3, 3)


def corners_homography(corners, w=WIDTH, h=HEIGHT):
    """Raw-frame -> corrected-frame homography used by rotation_corr(corners=)."""
    return homography(corners, [(0, 0), (w - 1, 0), (w - 1, h - 1), (0, h - 1)])


def apply_h(hmat, x, y):
    """Apply a homography to coordinate arrays; returns (u, v, denominator)."""
    d = hmat[2, 0] * x + hmat[2, 1] * y + hmat[2, 2]
    u = (hmat[0, 0] * x + hmat[0, 1] * y + hmat[0, 2]) / d
    v = (hmat[1, 0] * x + hmat[1, 1] * y + hmat[1, 2]) / d
    return u, v, d


# =============================================================================
# Blobs
# =============================================================================

class Blob:
    """Subset of OpenMV's image.blob."""

    def __init__(self, x0, y0, x1, y1, pixels, sx, sy):
        self._x0, self._y0, self._x1, self._y1 = x0, y0, x1, y1
        self._pixels, self._sx, self._sy = pixels, sx, sy   # sums for centroid

    def rect(self):
        return (self._x0, self._y0, self._x1 - self._x0 + 1, self._y1 - self._y0 + 1)

    def x(self): return self._x0
    def y(self): return self._y0
    def w(self): return self._x1 - self._x0 + 1
    def h(self): return self._y1 - self._y0 + 1
    def pixels(self): return self._pixels
    def area(self): return self.w() * self.h()
    def cx(self): return int(math.floor(self._sx / self._pixels + 0.5))
    def cy(self): return int(math.floor(self._sy / self._pixels + 0.5))

    def merge(self, other):
        self._x0 = min(self._x0, other._x0); self._y0 = min(self._y0, other._y0)
        self._x1 = max(self._x1, other._x1); self._y1 = max(self._y1, other._y1)
        self._pixels += other._pixels
        self._sx += other._sx; self._sy += other._sy


def _overlap(a, b, margin):
    ax, ay, aw, ah = a.rect()
    bx, by, bw, bh = b.rect()
    ax -= margin; ay -= margin; aw += 2 * margin; ah += 2 * margin
    return ax < bx + bw and ay < by + bh and bx < ax + aw and by < ay + ah


def _components(mask):
    """4-connected components of a boolean array -> list of (ys, xs) lists."""
    h, w = mask.shape
    seen = np.zeros_like(mask)
    comps = []
    for sy, sx in zip(*np.nonzero(mask)):        # row-major, like the firmware scan
        if seen[sy, sx]:
            continue
        seen[sy, sx] = True
        stack, ys, xs = [(sy, sx)], [], []
        while stack:
            y, x = stack.pop()
            ys.append(y); xs.append(x)
            for ny, nx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        comps.append((ys, xs))
    return comps


# =============================================================================
# Image
# =============================================================================

def _clip_roi(roi, w, h):
    if roi is None:
        return 0, 0, w, h
    x, y, rw, rh = roi
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(w, x + rw), min(h, y + rh)
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


class Image:
    """Subset of OpenMV's image.Image for an RGB565 frame."""

    def __init__(self, rgb):
        self.px = to_rgb565(rgb)
        self.clean = None        # copy taken right after rotation_corr (for figures)

    def width(self): return self.px.shape[1]
    def height(self): return self.px.shape[0]

    def copy(self):
        return Image(self.px.copy())

    # --- geometry -------------------------------------------------------------
    def rotation_corr(self, corners=None, **kwargs):
        if kwargs or corners is None:
            raise NotImplementedError("only rotation_corr(corners=...) is emulated")
        h, w = self.px.shape[:2]
        inv = np.linalg.inv(corners_homography(corners, w, h))
        u, v = np.meshgrid(np.arange(w, dtype=float), np.arange(h, dtype=float))
        sx, sy, _ = apply_h(inv, u, v)
        sx = np.floor(sx + 0.5).astype(int)
        sy = np.floor(sy + 0.5).astype(int)
        ok = (sx >= 0) & (sx < w) & (sy >= 0) & (sy < h)
        out = np.zeros_like(self.px)
        out[ok] = self.px[sy[ok], sx[ok]]
        self.px = out
        self.clean = out.copy()
        return self

    # --- binary images --------------------------------------------------------
    def binary(self, thresholds, invert=False, copy=False):
        hit = threshold_mask(self.px, thresholds, invert)
        out = np.where(hit[..., None], np.uint8(255), np.uint8(0)).repeat(3, axis=2)
        if copy:
            return Image(out)
        self.px = out
        return self

    def mask(self):
        """Boolean view of a binary image (any non-black pixel is set)."""
        return self.px.any(axis=2)

    def _set_mask(self, m):
        self.px = np.where(m[..., None], np.uint8(255), np.uint8(0)).repeat(3, axis=2)

    def _neighbour_count(self, size):
        k = 2 * size + 1
        m = np.pad(self.mask().astype(np.int32), size, mode="edge")
        win = np.lib.stride_tricks.sliding_window_view(m, (k, k))
        return win.sum(axis=(2, 3))

    def dilate(self, size, threshold=0):
        m = self.mask()
        count = self._neighbour_count(size)          # centre is 0 for unset pixels
        self._set_mask(m | (count > threshold))
        return self

    def erode(self, size, threshold=None):
        if threshold is None:
            threshold = (2 * size + 1) ** 2 - 1
        m = self.mask()
        count = self._neighbour_count(size) - 1      # "don't count the centre pixel"
        self._set_mask(m & ~(count < threshold))
        return self

    # --- blobs ----------------------------------------------------------------
    def find_blobs(self, thresholds, invert=False, roi=None, x_stride=2, y_stride=1,
                   area_threshold=10, pixels_threshold=10, merge=False, margin=0,
                   **_ignored):
        h, w = self.px.shape[:2]
        rx, ry, rw, rh = _clip_roi(roi, w, h)
        if rw == 0 or rh == 0:
            return []
        hit = threshold_mask(self.px[ry:ry + rh, rx:rx + rw], thresholds, invert)
        blobs = []
        for ys, xs in _components(hit):
            ys = np.asarray(ys) + ry
            xs = np.asarray(xs) + rx
            b = Blob(int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()),
                     len(xs), float(xs.sum()), float(ys.sum()))
            if b.pixels() >= pixels_threshold and b.area() >= area_threshold:
                blobs.append(b)
        if merge:
            merged = True
            while merged:
                merged = False
                i = 0
                while i < len(blobs):
                    j = i + 1
                    while j < len(blobs):
                        if _overlap(blobs[i], blobs[j], margin):
                            blobs[i].merge(blobs.pop(j))
                            merged = True
                        else:
                            j += 1
                    i += 1
        return blobs

    # --- drawing (writes into the frame, exactly like the firmware) -----------
    def _put(self, x, y, color):
        h, w = self.px.shape[:2]
        if 0 <= x < w and 0 <= y < h:
            self.px[y, x] = color

    @staticmethod
    def _rgb(color):
        return to_rgb565(np.array([[color]], np.uint8))[0, 0]

    def draw_rectangle(self, *args, color=(255, 255, 255), thickness=1, fill=False, **_):
        x, y, rw, rh = args[0] if len(args) == 1 else args
        color = self._rgb(color)
        for t in range(thickness):
            for i in range(x + t, x + rw - t):
                self._put(i, y + t, color); self._put(i, y + rh - 1 - t, color)
            for j in range(y + t, y + rh - t):
                self._put(x + t, j, color); self._put(x + rw - 1 - t, j, color)
        return self

    def draw_cross(self, x, y, color=(255, 255, 255), size=5, thickness=1, **_):
        color = self._rgb(color)
        for d in range(-size, size + 1):
            self._put(x + d, y, color); self._put(x, y + d, color)
        return self

    def draw_line(self, x0, y0, x1, y1, color=(255, 255, 255), thickness=1, **_):
        n = max(abs(x1 - x0), abs(y1 - y0), 1)
        color = self._rgb(color)
        for i in range(n + 1):
            self._put(round(x0 + (x1 - x0) * i / n), round(y0 + (y1 - y0) * i / n), color)
        return self

    def draw_arrow(self, x0, y0, x1, y1, color=(255, 255, 255), size=10, thickness=1, **_):
        return self.draw_line(x0, y0, x1, y1, color)


# =============================================================================
# Running main.py
# =============================================================================

class StopRun(Exception):
    """Raised from sensor.snapshot() to end a run."""


class UartPeer:
    """Default UART peer: behaves like the Teensy with the kill switch on.

    Answers the handshake with 'a', then sends the start character, and stores
    every [left, right] byte pair main.py writes.
    """

    def __init__(self):
        self.to_camera = []
        self.from_camera = []
        self.commands = []          # list of (left_byte, right_byte)
        self._handshaken = False

    def receive(self, byte):
        if not self._handshaken:
            self._handshaken = True
            self.to_camera += [ord("a"), ord("1")]
            return
        self.from_camera.append(byte)
        if len(self.from_camera) == 2:
            self.on_command(*self.from_camera)
            self.from_camera = []

    def on_command(self, left_byte, right_byte):
        self.commands.append((left_byte, right_byte))


def _make_modules(snapshot, peer):
    sensor = types.ModuleType("sensor")
    sensor.RGB565, sensor.GRAYSCALE, sensor.QQVGA = "RGB565", "GRAYSCALE", "QQVGA"
    for name in ("reset", "set_pixformat", "set_framesize", "skip_frames",
                 "set_auto_gain", "set_auto_whitebal", "set_auto_exposure"):
        setattr(sensor, name, lambda *a, **k: None)
    sensor.width = lambda: WIDTH
    sensor.height = lambda: HEIGHT
    sensor.get_exposure_us = lambda: 10000
    sensor.snapshot = snapshot

    class UART:
        def __init__(self, *args, **kwargs): pass
        def writechar(self, c): peer.receive(int(c) & 0xFF)
        def any(self): return len(peer.to_camera)
        def readchar(self): return peer.to_camera.pop(0) if peer.to_camera else -1

    pyb = types.ModuleType("pyb")
    pyb.UART = UART
    return {"sensor": sensor, "pyb": pyb}


def set_constant(source, name, value):
    """Replace the top-level `NAME = ...` line in main.py's source."""
    pattern = re.compile(r"^%s = .*$" % re.escape(name), re.M)
    new, n = pattern.subn("%s = %s" % (name, value), source, count=1)
    if n != 1:
        raise KeyError("constant %s not found in main.py" % name)
    return new


def load_config(overrides=None):
    """Execute only main.py's CONFIGURATION block and return its constants."""
    src = MAIN_PY.read_text()
    for k, v in (overrides or {}).items():
        src = set_constant(src, k, v)
    start = src.index("TESTING =")
    end = src.index("# SETUP")
    ns = {"math": math}
    exec(src[start:end], ns)
    return {k: v for k, v in ns.items() if k.isupper()}


# Names main.py only assigns on some code paths; cleared before every frame so
# a record never shows a stale value from an earlier frame.
_TRANSIENT = ("final_x", "final_y", "error", "pid", "left_x", "left_y",
              "right_x", "right_y", "obstacle_weight", "left_dist", "right_dist")


def _record(ns):
    blob = ns.get("obstacle_blob")
    rec = {
        "img": ns["img"].px.copy(),            # corrected frame + main.py's grid overlay
        "clean": ns["img"].clean,              # corrected frame before any drawing
        "right_mask": ns["right_mask"].mask(),
        "left_mask": ns["left_mask"].mask(),
        "obstacle_mask": ns["obstacle_mask"].mask(),
        "left_points": list(ns["left_points"]),
        "right_points": list(ns["right_points"]),
        "obstacle": None if blob is None else {
            "rect": blob.rect(), "cx": blob.cx(), "cy": blob.cy(), "area": blob.area()},
        "detected": ns["detected"],
        "point_count": ns["point_count"],
        "left_overall": ns["left_overall"],
        "right_overall": ns["right_overall"],
        "angle": ns["angle"],
        "mod": ns["mod"],
        "base_speed": ns["base_speed"],
        "integral": ns["integral"],
        "prev_error": ns["prev_error"],
        "left_val": ns["left_val"],
        "right_val": ns["right_val"],
    }
    for k in _TRANSIENT:
        rec[k] = ns.get(k)
    return rec


def run_main(frame_source, n_frames, peer=None, overrides=None):
    """Run openmv/main.py (robot mode, TESTING = False) for n_frames frames.

    frame_source(i) must return the i-th raw camera frame as an HxWx3 uint8
    RGB array (160x120). It is called once per main-loop iteration, *after*
    main.py has sent the wheel speeds for frame i-1 to `peer`, so a closed-loop
    simulation can advance the robot inside frame_source.

    overrides: {"CONSTANT": "python literal"} replacements applied to main.py's
    configuration lines before running (e.g. a different colour threshold).

    Returns (records, config): one dict per processed frame, and main.py's
    configuration constants plus the sampling-grid rectangles.
    """
    peer = peer or UartPeer()
    src = MAIN_PY.read_text()
    src = set_constant(src, "TESTING", "False")
    for k, v in (overrides or {}).items():
        src = set_constant(src, k, v)

    ns = {"__name__": "chomper_main", "print": lambda *a, **k: None}
    records = []
    calls = [0]

    def snapshot():
        i = calls[0]
        calls[0] += 1
        if i > 0:
            records.append(_record(ns))
        if i == n_frames:
            raise StopRun()
        for k in _TRANSIENT:
            ns.pop(k, None)
        return Image(frame_source(i))

    saved = {k: sys.modules.get(k) for k in ("sensor", "pyb")}
    sys.modules.update(_make_modules(snapshot, peer))
    try:
        exec(compile(src, str(MAIN_PY), "exec"), ns)
    except StopRun:
        pass
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v

    config = {k: v for k, v in ns.items() if k.isupper()}
    for k in ("common_rects", "left_rects", "right_rects"):
        config[k] = ns[k]
    return records, config
