# SPDX-License-Identifier: Apache-2.0
"""Render the static figures in docs/assets/.

pipeline.png
    openmv/main.py's per-frame pipeline on a real 160x120 frame from
    CHOMPER's camera (docs/assets/chomper_frame.png), with the shipped
    configuration. The frame was saved from the OpenMV IDE after the
    perspective warp, so main.py runs on it with rotation_corr set to the
    identity.

perspective.png
    What rotation_corr(corners=PERSPECTIVE_CORNERS) does, on a raw frame
    rendered by sim.py from the camera model implied by the shipped corners.

Usage (from the repository root):
    python3 docs/visualization/make_figures.py
"""

import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from openmv_emu import (REPO_ROOT, WIDTH, HEIGHT, Image as OmvImage,  # noqa: E402
                        load_config, run_main)
from sim import Camera, demo_track                                            # noqa: E402

ASSETS = REPO_ROOT / "docs" / "assets"
REAL_FRAME = ASSETS / "chomper_frame.png"

IDENTITY_CORNERS = "[(0, 0), (%d, 0), (%d, %d), (0, %d)]" % (
    WIDTH - 1, WIDTH - 1, HEIGHT - 1, HEIGHT - 1)

SCALE = 3
PW, PH = WIDTH * SCALE, HEIGHT * SCALE
GAP = 16
TITLE_H = 54
BG = (255, 255, 255)
INK = (20, 22, 26)
SUB = (90, 95, 100)
YEL = (255, 200, 0)
BLU = (40, 120, 255)
MAG = (230, 40, 200)
RED = (230, 30, 30)


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(name, size)
    except OSError:
        return ImageFont.load_default(size)


F_TITLE, F_SUB, F_TXT, F_MONO = font(17, True), font(13), font(15), font(14)


def up(rgb):
    return Image.fromarray(np.asarray(rgb, np.uint8)).resize((PW, PH), Image.NEAREST)


def dim(rgb, k=0.55):
    return (np.asarray(rgb, float) * k + 255 * (1 - k) * 0.25).astype(np.uint8)


def sp(p):
    return (p[0] * SCALE + SCALE // 2, p[1] * SCALE + SCALE // 2)


def rect(d, r, col, w=2):
    x, y, rw, rh = r
    d.rectangle([x * SCALE, y * SCALE, (x + rw) * SCALE - 1, (y + rh) * SCALE - 1],
                outline=col, width=w)


def cross(d, p, col, r=6):
    x, y = sp(p)
    for c, w in (((0, 0, 0), 5), (col, 3)):
        d.line([(x - r, y), (x + r, y)], fill=c, width=w)
        d.line([(x, y - r), (x, y + r)], fill=c, width=w)


def arrow(d, p0, p1, col, w=3, head=11):
    (x0, y0), (x1, y1) = p0, p1
    d.line([p0, p1], fill=col, width=w)
    if math.hypot(x1 - x0, y1 - y0) < 2:
        return
    a = math.atan2(y1 - y0, x1 - x0)
    d.polygon([p1, (x1 + head * math.cos(a + 2.7), y1 + head * math.sin(a + 2.7)),
               (x1 + head * math.cos(a - 2.7), y1 + head * math.sin(a - 2.7))], fill=col)


def panel(img, title, subtitle):
    out = Image.new("RGB", (PW, PH + TITLE_H), BG)
    d = ImageDraw.Draw(out)
    d.text((0, 4), title, font=F_TITLE, fill=INK)
    d.text((0, 26), subtitle, font=F_SUB, fill=SUB)
    out.paste(img, (0, TITLE_H))
    return out


def grid(panels, cols):
    """Panels in rows of `cols`; a short last row is centred."""
    rows = math.ceil(len(panels) / cols)
    w = cols * PW + (cols - 1) * GAP + 2 * GAP
    h = rows * (PH + TITLE_H) + (rows - 1) * GAP + 2 * GAP
    sheet = Image.new("RGB", (w, h), BG)
    for k, p in enumerate(panels):
        row, col = divmod(k, cols)
        in_row = min(cols, len(panels) - row * cols)
        x0 = (w - (in_row * PW + (in_row - 1) * GAP)) // 2
        sheet.paste(p, (x0 + col * (PW + GAP), GAP + row * (PH + TITLE_H + GAP)))
    return sheet


def mask_image(rec):
    """Blue / yellow / obstacle masks over black."""
    out = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    out[rec["right_mask"]] = BLU
    out[rec["left_mask"]] = YEL
    out[rec["obstacle_mask"]] = MAG
    return out


def point_vector(p, pos, left_lane, cfg):
    """One lane point's term in main.py's get_vector(), in image coordinates.

    main.py rotates the offset (x, y) to (-y, x) for the left lane and (y, -x)
    for the right, divides by its clamped distance term, and finally draws the
    steering arrow as (-final_y, -final_x) * 10, which is the sum of these
    rotated terms / point_count * 10 in image space.
    """
    x, y = p[0] - pos[0], p[1] - pos[1]
    dist = math.hypot(x, y)
    dist *= min(cfg["VECTOR_FAR_CLAMP"], max(dist, cfg["VECTOR_NEAR_CLAMP"])) / cfg["VECTOR_DIST_SCALE"]
    rx, ry = (-y, x) if left_lane else (y, -x)
    return rx / dist, ry / dist


def pipeline_figure():
    frame = np.asarray(Image.open(REAL_FRAME).convert("RGB"))
    recs, cfg = run_main(lambda i: frame, 1, overrides={"PERSPECTIVE_CORNERS": IDENTITY_CORNERS})
    rec = recs[0]
    pos = cfg["POSITION"]
    clean = rec["clean"]
    panels = []

    # (a) the real frame
    panels.append(panel(up(clean), "(a) CHOMPER camera frame, 160×120",
                        "saved from the OpenMV IDE after the perspective warp"))

    # (b) colour masks
    n_b, n_y, n_o = (int(rec[k].sum()) for k in ("right_mask", "left_mask", "obstacle_mask"))
    panels.append(panel(up(mask_image(rec)), "(b) Colour masks",
                        "LAB threshold, dilate + erode: blue %d px, yellow %d px, obstacle %d px"
                        % (n_b, n_y, n_o)))

    # (c) sampling grid and the largest blob in each cell
    left_m, right_m = OmvImage(np.zeros_like(frame)), OmvImage(np.zeros_like(frame))
    left_m._set_mask(rec["left_mask"])
    right_m._set_mask(rec["right_mask"])
    img = up(dim(clean))
    d = ImageDraw.Draw(img)
    for r in cfg["common_rects"]:
        rect(d, r, (235, 235, 235), 1)
    for r in cfg["left_rects"]:
        rect(d, r, YEL, 2)
    for r in cfg["right_rects"]:
        rect(d, r, BLU, 2)
    lane_min = cfg["LANE_BLOB_MIN_PIXELS"]
    for searches, mask, col in (((cfg["common_rects"] + cfg["left_rects"]), left_m, YEL),
                                ((cfg["common_rects"] + cfg["right_rects"]), right_m, BLU)):
        for r in searches:
            blobs = mask.find_blobs([(90, 100)], merge=True, margin=1,
                                    pixels_threshold=lane_min, roi=r)
            if blobs:
                b = max(blobs, key=lambda b: b.pixels())
                rect(d, b.rect(), col, 1)
                cross(d, (b.cx(), b.cy()), col, 4)
    panels.append(panel(img, "(c) Sampling grid: largest blob per cell",
                        "white: both colours (far band)  yellow: left only  blue: right only"))

    # (d) lane points, their vector terms, and the steering vector
    img = up(dim(clean))
    d = ImageDraw.Draw(img)
    for pts, left, col in ((rec["left_points"], True, YEL), (rec["right_points"], False, BLU)):
        for p in pts:
            vx, vy = point_vector(p, pos, left, cfg)
            arrow(d, sp(p), (sp(p)[0] + vx * 7, sp(p)[1] + vy * 7), col, w=2, head=7)
            cross(d, p, col, 5)
    tip = (pos[0] + int(-rec["final_y"] * 10), pos[1] + int(-rec["final_x"] * 10))
    arrow(d, sp(pos), sp(tip), (0, 0, 0), w=7, head=15)
    arrow(d, sp(pos), sp(tip), RED, w=4, head=13)
    cross(d, pos, (255, 255, 255), 8)
    panels.append(panel(img, "(d) Lane points → steering vector",
                        "arrows: each point's rotated, distance-weighted term; red: mean ×10"))

    # (e) what main.py computed
    img = Image.new("RGB", (PW, PH), (246, 247, 249))
    d = ImageDraw.Draw(img)
    rows = [
        ("lane points (left / right)", "%d / %d" % (len(rec["left_points"]), len(rec["right_points"]))),
        ("steering vector (fwd, left)", "(%+.2f, %+.2f)" % (rec["final_x"], rec["final_y"])),
        ("vector length (clamped)", "%.2f" % rec["mod"]),
        ("base speed", "%.1f" % rec["base_speed"]),
        ("heading angle", "%+.1f°" % math.degrees(rec["angle"])),
        ("error = sin(angle)", "%+.3f" % rec["error"]),
        ("PID output", "%+.1f" % rec["pid"]),
        ("left / right command", "%+d / %+d" % (int(rec["left_val"] + 100) - 100,
                                                int(rec["right_val"] + 100) - 100)),
        ("bytes sent to the Teensy", "%d, %d" % (int(rec["left_val"] + 100),
                                                 int(rec["right_val"] + 100))),
    ]
    y = 22
    for k, v in rows:
        d.text((18, y), k, font=F_TXT, fill=SUB)
        d.text((PW - 18, y), v, font=F_MONO, fill=INK, anchor="ra")
        y += 34
    panels.append(panel(img, "(e) What main.py computed",
                        "openmv/main.py, shipped configuration, rotation_corr = identity"))

    out = ASSETS / "pipeline.png"
    grid(panels, 3).save(out, optimize=True)
    return out


def perspective_figure():
    track = demo_track()
    cfg = load_config()
    corners = cfg["PERSPECTIVE_CORNERS"]
    cam = Camera(corners)
    raw = cam.render(track, track.start_pose())

    img = up(raw)
    d = ImageDraw.Draw(img)
    pts = [sp(c) for c in corners]
    d.line(pts + [pts[0]], fill=(255, 40, 40), width=3)
    for k, (c, p) in enumerate(zip(corners, pts)):
        d.ellipse([p[0] - 5, p[1] - 5, p[0] + 5, p[1] + 5], fill=(255, 40, 40))
        tx = min(max(p[0] + 6, 4), PW - 70)
        d.text((tx, p[1] + 6), "%d %s" % (k + 1, str(c)), font=F_SUB, fill=(255, 255, 255),
               stroke_width=2, stroke_fill=(0, 0, 0))
    a = panel(img, "(a) Raw camera frame + PERSPECTIVE_CORNERS",
              "corners 1-4: top-left, top-right, bottom-right, bottom-left")

    corrected = OmvImage(raw).rotation_corr(corners=corners).px
    img = up(corrected)
    d = ImageDraw.Draw(img)
    cross(d, cfg["POSITION"], (255, 255, 255), 8)
    d.text((sp(cfg["POSITION"])[0] + 12, sp(cfg["POSITION"])[1] - 8), "POSITION",
           font=F_SUB, fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    b = panel(img, "(b) After rotation_corr(corners=...)",
              "the quadrilateral fills the frame; the lane tapes are parallel")
    out = ASSETS / "perspective.png"
    grid([a, b], 2).save(out, optimize=True)
    return out


def main():
    for f in (pipeline_figure(), perspective_figure()):
        im = Image.open(f)
        print("wrote %s (%dx%d, %.0f kB)" % (f, im.size[0], im.size[1], f.stat().st_size / 1e3))


if __name__ == "__main__":
    main()
