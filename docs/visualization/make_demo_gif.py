# SPDX-License-Identifier: Apache-2.0
"""Render docs/assets/algorithm_demo.gif: openmv/main.py in a closed loop.

This is a SIMULATION, not robot footage. The unmodified openmv/main.py runs
on the desktop (see openmv_emu.py) and steers a simulated robot (sim.py)
around a synthetic track. Each GIF frame is one main.py iteration:

* top: the perspective-corrected camera frame main.py worked on, with its
  sampling grid, the lane points it found, the obstacle blob and the
  steering vector (drawn exactly like main.py's TESTING arrow);
* bottom: a map of the course, the [left, right] wheel speeds main.py sent,
  and the heading error / PID values behind them.

Usage (from the repository root):
    python3 docs/visualization/make_demo_gif.py [--frames 280] [--out PATH]
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from openmv_emu import REPO_ROOT, WIDTH, HEIGHT  # noqa: E402
from sim import BOX_TOP_RGB, run_closed_loop     # noqa: E402

SCALE = 3                                 # 160x120 -> 480x360
OUT_W = WIDTH * SCALE
BANNER_H = 24
HUD_H = 150
FPS = 20                                  # the simulator assumes 20 camera frames / s

LEFT_COL = (255, 214, 0)                  # overlay colours
RIGHT_COL = (70, 160, 255)
OBST_COL = (255, 70, 220)
VEC_COL = (255, 40, 40)
BG = (24, 26, 30)
FG = (230, 232, 235)
DIM = (140, 145, 150)


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(name, size)
    except OSError:
        return ImageFont.load_default(size)


F_SMALL, F_MED, F_BOLD = font(11), font(13), font(13, bold=True)


def mode_of(rec, cfg):
    """Which branch of main.py's control section produced this frame's speeds."""
    if abs(rec["angle"]) < cfg["HEADING_DEADBAND"]:
        return "STRAIGHT", "heading inside deadband"
    if rec["point_count"] != 0:
        if abs(rec["angle"]) >= cfg["SPIN_TURN_ANGLE"]:
            return "SPIN TURN", "heading error >= 85 deg"
        return "PID", "left = base - pid, right = base + pid"
    return "LOST LANE", "no lane points in the grid"


# -----------------------------------------------------------------------------
# Camera panel
# -----------------------------------------------------------------------------

def s(p):
    """Corrected-image pixel -> panel pixel (centre of the upscaled pixel)."""
    return (p[0] * SCALE + SCALE // 2, p[1] * SCALE + SCALE // 2)


def cross(d, p, col, r=5, w=2):
    x, y = s(p)
    d.line([(x - r, y), (x + r, y)], fill=(0, 0, 0), width=w + 2)
    d.line([(x, y - r), (x, y + r)], fill=(0, 0, 0), width=w + 2)
    d.line([(x - r, y), (x + r, y)], fill=col, width=w)
    d.line([(x, y - r), (x, y + r)], fill=col, width=w)


def arrow(d, p0, p1, col, w=3, head=10):
    (x0, y0), (x1, y1) = p0, p1
    d.line([p0, p1], fill=col, width=w)
    ang = math.atan2(y1 - y0, x1 - x0)
    if math.hypot(x1 - x0, y1 - y0) < 2:
        return
    for da in (2.6, -2.6):
        d.line([p1, (x1 + head * math.cos(ang + da), y1 + head * math.sin(ang + da))],
               fill=col, width=w)


def camera_panel(rec, cfg):
    img = Image.fromarray(rec["clean"]).resize((OUT_W, HEIGHT * SCALE), Image.NEAREST)
    over = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(over)

    # Sampling grid, coloured by which lane each cell is searched for.
    for rects, col in ((cfg["common_rects"], (255, 255, 255, 70)),
                       (cfg["left_rects"], LEFT_COL + (110,)),
                       (cfg["right_rects"], RIGHT_COL + (110,))):
        for x, y, w, h in rects:
            d.rectangle([x * SCALE, y * SCALE, (x + w) * SCALE - 1, (y + h) * SCALE - 1],
                        outline=col, width=1)
    img = Image.alpha_composite(img.convert("RGBA"), over)
    d = ImageDraw.Draw(img)

    # Obstacle: blob box and the lane it was folded into.
    obst = rec["obstacle"]
    if obst is not None and rec["detected"] != 0:
        x, y, w, h = obst["rect"]
        d.rectangle([x * SCALE, y * SCALE, (x + w) * SCALE - 1, (y + h) * SCALE - 1],
                    outline=OBST_COL, width=2)
        side = "left" if rec["detected"] == 1 else "right"
        n = rec["obstacle_weight"]
        label = "obstacle -> %s lane (x%d)" % (side, n)
        tx = min(max(2, x * SCALE), OUT_W - 6 - d.textlength(label, font=F_SMALL))
        ty = max(2, y * SCALE - 16)
        d.rectangle([tx - 2, ty - 1, tx + d.textlength(label, font=F_SMALL) + 2, ty + 13],
                    fill=(0, 0, 0))
        d.text((tx, ty), label, font=F_SMALL, fill=OBST_COL)

    # Lane points (obstacle copies are drawn once, as a ring).
    o = (obst["cx"], obst["cy"]) if obst else None
    for pts, col in ((rec["left_points"], LEFT_COL), (rec["right_points"], RIGHT_COL)):
        for p in set(pts):
            if p == o:
                x, y = s(p)
                d.ellipse([x - 8, y - 8, x + 8, y + 8], outline=(0, 0, 0), width=4)
                d.ellipse([x - 8, y - 8, x + 8, y + 8], outline=col, width=2)
            else:
                cross(d, p, col)

    # Robot reference point and steering vector (main.py's TESTING arrow).
    pos = cfg["POSITION"]
    if rec["final_x"] is not None:
        tip = (pos[0] + int(-rec["final_y"] * 10), pos[1] + int(-rec["final_x"] * 10))
        arrow(d, s(pos), s(tip), (0, 0, 0), w=6, head=12)
        arrow(d, s(pos), s(tip), VEC_COL, w=3, head=11)
    cross(d, pos, (255, 255, 255), r=7)

    mode, _ = mode_of(rec, cfg)
    tw = d.textlength(mode, font=F_BOLD)
    d.rectangle([6, 6, 14 + tw, 26], fill=(0, 0, 0))
    d.text((10, 8), mode, font=F_BOLD, fill=FG)
    return img.convert("RGB")


# -----------------------------------------------------------------------------
# HUD
# -----------------------------------------------------------------------------

class MiniMap:
    def __init__(self, track, camera, poses, size):
        self.size = size
        pts = np.array([p[:2] for p in poses])
        lo = pts.min(axis=0) - 110
        hi = pts.max(axis=0) + 110
        span = (hi - lo).max()
        self.lo = (lo + hi) / 2 - span / 2
        self.k = (size - 8) / span
        base = Image.new("RGB", (size, size), (52, 55, 60))
        d = ImageDraw.Draw(base)
        for tape, col in ((track.left_tape, LEFT_COL), (track.right_tape, RIGHT_COL)):
            d.line([self.px(p) for p in tape[::3]], fill=col, width=2)
        for (cx, cy), yaw, side, _h in track.obstacles:
            c, s_, r = math.cos(yaw), math.sin(yaw), side / 2
            d.polygon([self.px((cx + c * a - s_ * b, cy + s_ * a + c * b))
                       for a, b in ((-r, -r), (r, -r), (r, r), (-r, r))], fill=BOX_TOP_RGB,
                      outline=OBST_COL)
        self.base = base
        self.camera = camera

    def px(self, p):
        return (4 + (p[0] - self.lo[0]) * self.k, self.size - 4 - (p[1] - self.lo[1]) * self.k)

    def draw(self, poses, i):
        img = self.base.copy()
        d = ImageDraw.Draw(img)
        pose = poses[i]
        # Area covered by the corrected camera frame.
        fov = [self.camera.ground_point(pose, u, v)
               for u, v in ((0, 0), (WIDTH - 1, 0), (WIDTH - 1, HEIGHT - 1), (0, HEIGHT - 1))]
        over = Image.new("RGBA", img.size, (0, 0, 0, 0))
        ImageDraw.Draw(over).polygon([self.px(p) for p in fov], fill=(255, 255, 255, 45),
                                     outline=(255, 255, 255, 120))
        img = Image.alpha_composite(img.convert("RGBA"), over).convert("RGB")
        d = ImageDraw.Draw(img)
        if i > 0:
            d.line([self.px(p[:2]) for p in poses[:i + 1]], fill=(255, 255, 255), width=1)
        x, y, th = pose
        tri = [(x + 14 * math.cos(th), y + 14 * math.sin(th)),
               (x + 9 * math.cos(th + 2.5), y + 9 * math.sin(th + 2.5)),
               (x + 9 * math.cos(th - 2.5), y + 9 * math.sin(th - 2.5))]
        d.polygon([self.px(p) for p in tri], fill=VEC_COL)
        return img


def bar(d, x, y0, h, value, label):
    """Vertical -100..100 bar with zero in the middle."""
    w = 26
    mid = y0 + h // 2
    d.rectangle([x, y0, x + w, y0 + h], outline=DIM, fill=(40, 43, 48))
    end = mid - int(round(value / 100 * (h // 2)))
    col = (80, 200, 120) if value >= 0 else (235, 90, 80)
    if end != mid:
        d.rectangle([x + 2, min(mid, end), x + w - 2, max(mid, end)], fill=col)
    d.line([x - 3, mid, x + w + 3, mid], fill=FG, width=1)
    d.text((x + w / 2, y0 - 3), label, font=F_BOLD, fill=FG, anchor="mb")
    d.text((x + w / 2, y0 + h + 4), "%+d" % int(value), font=F_MED, fill=FG, anchor="mt")


def hud(rec, cfg, minimap, poses, i):
    img = Image.new("RGB", (OUT_W, HUD_H), BG)
    img.paste(minimap.draw(poses, i), (0, 0))
    d = ImageDraw.Draw(img)

    # Wheel speeds exactly as sent (main.py sends int(speed + 100)).
    left_sent = int(rec["left_val"] + cfg["SPEED_OFFSET"]) - cfg["SPEED_OFFSET"]
    right_sent = int(rec["right_val"] + cfg["SPEED_OFFSET"]) - cfg["SPEED_OFFSET"]
    bx = HUD_H + 14
    bar(d, bx, 20, 100, left_sent, "L")
    bar(d, bx + 44, 20, 100, right_sent, "R")

    # Heading error and PID.
    tx = bx + 100
    ang = math.degrees(rec["angle"])
    err = rec["error"]
    mode, why = mode_of(rec, cfg)
    rows = [("heading", "%+6.1f°" % ang if rec["point_count"] else "  n/a"),
            ("error = sin", "%+.2f" % err if err is not None else "  -"),
            ("PID out", "%+.1f" % rec["pid"] if rec["pid"] is not None else "  -"),
            ("base speed", "%.0f" % rec["base_speed"]),
            ("lane pts L/R", "%d / %d" % (len(set(rec["left_points"])),
                                          len(set(rec["right_points"]))))]
    y = 8
    for k, v in rows:
        d.text((tx, y), k, font=F_SMALL, fill=DIM)
        d.text((OUT_W - 8, y), v, font=F_MED, fill=FG, anchor="ra")
        y += 17

    # Heading gauge, -90..+90 deg, with the deadband and spin-turn zones shaded.
    gx0, gx1, gy = tx, OUT_W - 8, y + 10
    d.rectangle([gx0, gy, gx1, gy + 10], fill=(40, 43, 48), outline=DIM)

    def gx(a):
        return gx0 + (a / (math.pi / 2) + 1) / 2 * (gx1 - gx0)
    db, sp = cfg["HEADING_DEADBAND"], cfg["SPIN_TURN_ANGLE"]
    d.rectangle([gx(-db), gy + 1, gx(db), gy + 9], fill=(70, 100, 70))
    d.rectangle([gx0 + 1, gy + 1, gx(-sp), gy + 9], fill=(120, 60, 60))
    d.rectangle([gx(sp), gy + 1, gx1 - 1, gy + 9], fill=(120, 60, 60))
    a = rec["angle"]
    d.polygon([(gx(a), gy - 1), (gx(a) - 5, gy - 8), (gx(a) + 5, gy - 8)], fill=VEC_COL)
    d.text((gx0, gy + 13), "right", font=F_SMALL, fill=DIM)
    d.text((gx1, gy + 13), "left", font=F_SMALL, fill=DIM, anchor="ra")
    d.text(((gx0 + gx1) / 2, gy + 13), "heading", font=F_SMALL, fill=DIM, anchor="ma")
    d.text((tx, HUD_H - 16), why, font=F_SMALL, fill=DIM)
    return img


def banner(i, n):
    img = Image.new("RGB", (OUT_W, BANNER_H), (150, 30, 30))
    d = ImageDraw.Draw(img)
    d.text((8, BANNER_H / 2), "SIMULATION – not robot footage", font=F_BOLD,
           fill=(255, 255, 255), anchor="lm")
    d.text((OUT_W - 8, BANNER_H / 2), "main.py frame %3d/%d" % (i + 1, n), font=F_SMALL,
           fill=(255, 225, 225), anchor="rm")
    return img


def compose(rec, cfg, minimap, poses, i, n):
    frame = Image.new("RGB", (OUT_W, BANNER_H + HEIGHT * SCALE + HUD_H), BG)
    frame.paste(banner(i, n), (0, 0))
    frame.paste(camera_panel(rec, cfg), (0, BANNER_H))
    frame.paste(hud(rec, cfg, minimap, poses, i), (0, BANNER_H + HEIGHT * SCALE))
    return frame


def save_gif(frames, path, colours=128):
    # One shared palette (taken from a spread of frames) keeps colours stable
    # between frames and lets the GIF encoder store only what changed.
    sample = [frames[k] for k in np.linspace(0, len(frames) - 1, 12).astype(int)]
    w, h = sample[0].size
    sheet = Image.new("RGB", (w, h * len(sample)))
    for k, f in enumerate(sample):
        sheet.paste(f, (0, k * h))
    pal = sheet.quantize(colours, method=Image.Quantize.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    q[0].save(path, save_all=True, append_images=q[1:], duration=int(1000 / FPS),
              loop=0, optimize=True, disposal=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--frames", type=int, default=280)
    ap.add_argument("--out", default=str(REPO_ROOT / "docs" / "assets" / "algorithm_demo.gif"))
    args = ap.parse_args()

    print("running openmv/main.py in closed loop for %d frames..." % args.frames)
    track, camera, poses, records, cfg = run_closed_loop(args.frames)
    minimap = MiniMap(track, camera, poses, HUD_H)
    frames = [compose(r, cfg, minimap, poses, i, len(records)) for i, r in enumerate(records)]
    save_gif(frames, args.out)
    print("wrote %s (%d frames, %.1f MB)" % (args.out, len(frames),
                                              Path(args.out).stat().st_size / 1e6))


if __name__ == "__main__":
    main()
