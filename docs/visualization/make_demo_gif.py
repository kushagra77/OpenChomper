# SPDX-License-Identifier: Apache-2.0
"""Render docs/assets/algorithm_demo.gif: openmv/main.py driving a simulated lap.

openmv/main.py runs unmodified on the desktop (see openmv_emu.py) and steers a
simulated robot (sim.py) around a closed track with two U-turns, two chicanes
and three boxes. The GIF shows one full lap, starting and ending at the same
point on the track, so it loops lap to lap. Each GIF frame is one main.py
iteration (every STEP-th one is kept):

* top: the perspective-corrected camera frame main.py worked on, with its
  sampling grid, the lane points it found, the obstacle blob and the
  steering vector (drawn exactly like main.py's TESTING arrow);
* bottom: a map of the lap with the robot, the ground area the camera frame
  covers and the lane points projected back onto the floor, the [left,
  right] wheel speeds main.py sent, and the heading error / PID values.

Usage (from the repository root):
    python3 docs/visualization/make_demo_gif.py [--out PATH]
"""

import argparse
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from openmv_emu import REPO_ROOT, WIDTH, HEIGHT  # noqa: E402
from sim import demo_track, run_closed_loop     # noqa: E402

SCALE = 3                                 # 160x120 -> 480x360
OUT_W = WIDTH * SCALE
BANNER_H = 24
HUD_H = 200
MAP_W = 280                               # lap map, left part of the HUD
CAMERA_FPS = 20                           # the simulator assumes 20 camera frames / s
STEP = 2                                  # keep every STEP-th main.py frame
FRAME_MS = 40                             # GIF frame time: 2 frames / 40 ms = 2.5x real time
START_S = 250                             # lap start/finish line, world units along the track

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

    mode, why = mode_of(rec, cfg)
    tw = d.textlength(mode, font=F_BOLD)
    ww = d.textlength(why, font=F_SMALL)
    d.rectangle([6, 6, 22 + tw + ww, 26], fill=(0, 0, 0))
    d.text((10, 8), mode, font=F_BOLD, fill=FG)
    d.text((18 + tw, 10), why, font=F_SMALL, fill=DIM)
    return img.convert("RGB")


# -----------------------------------------------------------------------------
# HUD
# -----------------------------------------------------------------------------

class MiniMap:
    """Map of the lap, turned so the long axis of the course runs across the
    panel. Draws the robot, its trail, the ground area covered by
    the corrected camera frame and main.py's lane points on the floor."""

    def __init__(self, track, camera, size):
        self.w, self.h = size
        self.camera = camera
        pts = np.concatenate([track.left_tape, track.right_tape])
        span = pts.max(axis=0) - pts.min(axis=0)
        self.rot = math.pi / 2 if span[1] > span[0] else 0.0
        r = self._rotate(pts)
        lo, hi = r.min(axis=0) - 12, r.max(axis=0) + 12
        self.k = min((self.w - 8) / (hi - lo)[0], (self.h - 8) / (hi - lo)[1])
        self.lo, self.hi = lo, hi
        base = Image.new("RGB", (self.w, self.h), (52, 55, 60))
        d = ImageDraw.Draw(base)
        for tape, col in ((track.left_tape, LEFT_COL), (track.right_tape, RIGHT_COL)):
            d.line([self.px(p) for p in tape[::3]] + [self.px(tape[0])], fill=col, width=2)
        for (cx, cy), yaw, side, _h in track.obstacles:
            c, s_, r = math.cos(yaw), math.sin(yaw), side / 2
            d.polygon([self.px((cx + c * a - s_ * b, cy + s_ * a + c * b))
                       for a, b in ((-r, -r), (r, -r), (r, r), (-r, r))], fill=OBST_COL,
                      outline=(255, 255, 255))
        self.base = base

    def _rotate(self, p):
        p = np.asarray(p, float)
        c, s_ = math.cos(self.rot), math.sin(self.rot)
        return np.stack([c * p[..., 0] + s_ * p[..., 1], -s_ * p[..., 0] + c * p[..., 1]], axis=-1)

    def px(self, p):
        x, y = self._rotate(p)
        cx = (self.w - (self.hi[0] - self.lo[0]) * self.k) / 2
        cy = (self.h - (self.hi[1] - self.lo[1]) * self.k) / 2
        return (cx + (x - self.lo[0]) * self.k, self.h - cy - (y - self.lo[1]) * self.k)

    def draw(self, poses, i, trail_from, rec):
        img = self.base.copy()
        pose = poses[i]
        # Ground area covered by the corrected camera frame.
        fov = [self.camera.ground_point(pose, u, v)
               for u, v in ((0, 0), (WIDTH - 1, 0), (WIDTH - 1, HEIGHT - 1), (0, HEIGHT - 1))]
        over = Image.new("RGBA", img.size, (0, 0, 0, 0))
        ImageDraw.Draw(over).polygon([self.px(p) for p in fov], fill=(255, 255, 255, 50),
                                     outline=(255, 255, 255, 150))
        img = Image.alpha_composite(img.convert("RGBA"), over).convert("RGB")
        d = ImageDraw.Draw(img)
        if i > trail_from:
            d.line([self.px(p[:2]) for p in poses[trail_from:i + 1]], fill=(255, 255, 255), width=1)
        # main.py's lane points, projected from the camera frame onto the floor.
        for pts, col in ((rec["left_points"], LEFT_COL), (rec["right_points"], RIGHT_COL)):
            for u, v in set(pts):
                x, y = self.px(self.camera.ground_point(pose, u, v))
                d.ellipse([x - 2, y - 2, x + 2, y + 2], fill=col, outline=(0, 0, 0))
        # Robot: a triangle of fixed screen size at the wheel axle.
        x, y, th = pose
        (cx, cy), (fx, fy) = self.px((x, y)), self.px((x + math.cos(th), y + math.sin(th)))
        a = math.atan2(fy - cy, fx - cx)
        tri = [(cx + 10 * math.cos(a), cy + 10 * math.sin(a)),
               (cx + 7 * math.cos(a + 2.5), cy + 7 * math.sin(a + 2.5)),
               (cx + 7 * math.cos(a - 2.5), cy + 7 * math.sin(a - 2.5))]
        d.polygon(tri, fill=VEC_COL, outline=(0, 0, 0))
        return img


def hbar(d, x0, x1, y, value, label):
    """Horizontal -100..100 bar with zero in the middle."""
    h = 14
    mid = (x0 + x1) // 2
    d.text((x0 - 6, y + h / 2), label, font=F_BOLD, fill=FG, anchor="rm")
    d.rectangle([x0, y, x1, y + h], outline=DIM, fill=(40, 43, 48))
    end = mid + int(round(value / 100 * ((x1 - x0) // 2)))
    col = (80, 200, 120) if value >= 0 else (235, 90, 80)
    if end != mid:
        d.rectangle([min(mid, end), y + 2, max(mid, end), y + h - 2], fill=col)
    d.line([mid, y - 2, mid, y + h + 2], fill=FG, width=1)
    d.text((OUT_W - 8, y + h / 2), "%+d" % int(value), font=F_MED, fill=FG, anchor="rm")


def hud(rec, cfg, minimap, poses, i, lap_start):
    img = Image.new("RGB", (OUT_W, HUD_H), BG)
    img.paste(minimap.draw(poses, i, lap_start, rec), (0, 0))
    d = ImageDraw.Draw(img)
    tx = MAP_W + 14

    # Wheel speeds exactly as sent (main.py sends int(speed + 100)).
    left_sent = int(rec["left_val"] + cfg["SPEED_OFFSET"]) - cfg["SPEED_OFFSET"]
    right_sent = int(rec["right_val"] + cfg["SPEED_OFFSET"]) - cfg["SPEED_OFFSET"]
    d.text((tx, 6), "wheel commands", font=F_SMALL, fill=DIM)
    hbar(d, tx + 16, OUT_W - 40, 24, left_sent, "L")
    hbar(d, tx + 16, OUT_W - 40, 44, right_sent, "R")

    # Heading error and PID.
    ang = math.degrees(rec["angle"])
    err = rec["error"]
    rows = [("heading", "%+.1f°" % ang if rec["point_count"] else "-"),
            ("error = sin", "%+.2f" % err if err is not None else "-"),
            ("PID out", "%+.1f" % rec["pid"] if rec["pid"] is not None else "-"),
            ("base speed", "%.0f" % rec["base_speed"]),
            ("lane pts L/R", "%d / %d" % (len(set(rec["left_points"])),
                                          len(set(rec["right_points"])))),
            ("lap time", "%.1f s" % ((i - lap_start) / CAMERA_FPS))]
    y = 68
    for k, v in rows:
        d.text((tx, y), k, font=F_SMALL, fill=DIM)
        d.text((OUT_W - 8, y), v, font=F_MED, fill=FG, anchor="ra")
        y += 15

    # Heading gauge, -90..+90 deg, with the deadband and spin-turn zones shaded.
    gx0, gx1, gy = tx, OUT_W - 8, y + 8
    d.rectangle([gx0, gy, gx1, gy + 8], fill=(40, 43, 48), outline=DIM)

    def gx(a):
        return gx0 + (1 - a / (math.pi / 2)) / 2 * (gx1 - gx0)
    db, sp = cfg["HEADING_DEADBAND"], cfg["SPIN_TURN_ANGLE"]
    d.rectangle([gx(db), gy + 1, gx(-db), gy + 7], fill=(70, 100, 70))
    d.rectangle([gx0 + 1, gy + 1, gx(sp), gy + 7], fill=(120, 60, 60))
    d.rectangle([gx(-sp), gy + 1, gx1 - 1, gy + 7], fill=(120, 60, 60))
    a = rec["angle"]
    d.polygon([(gx(a), gy - 1), (gx(a) - 5, gy - 7), (gx(a) + 5, gy - 7)], fill=VEC_COL)
    d.text((gx0, gy + 10), "left", font=F_SMALL, fill=DIM)
    d.text((gx1, gy + 10), "right", font=F_SMALL, fill=DIM, anchor="ra")
    d.text(((gx0 + gx1) / 2, gy + 10), "heading", font=F_SMALL, fill=DIM, anchor="ma")
    return img


def banner(k, n):
    img = Image.new("RGB", (OUT_W, BANNER_H), (150, 30, 30))
    d = ImageDraw.Draw(img)
    d.text((8, BANNER_H / 2), "ALGORITHM SIMULATION", font=F_BOLD,
           fill=(255, 255, 255), anchor="lm")
    d.text((OUT_W - 8, BANNER_H / 2), "openmv/main.py  frame %3d/%d" % (k + 1, n),
           font=F_SMALL, fill=(255, 225, 225), anchor="rm")
    return img


def compose(rec, cfg, minimap, poses, i, lap_start, lap_frames):
    frame = Image.new("RGB", (OUT_W, BANNER_H + HEIGHT * SCALE + HUD_H), BG)
    frame.paste(banner(i - lap_start, lap_frames), (0, 0))
    frame.paste(camera_panel(rec, cfg), (0, BANNER_H))
    frame.paste(hud(rec, cfg, minimap, poses, i, lap_start), (0, BANNER_H + HEIGHT * SCALE))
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
    q[0].save(path, save_all=True, append_images=q[1:], duration=FRAME_MS,
              loop=0, optimize=True, disposal=1)


def lap_window(track, poses):
    """Frames [k0, k1) of the first full lap from the start/finish line at
    START_S. The robot crosses the same line at k0 and k1, so the GIF loops
    seamlessly."""
    lap = len(track.centre) - 1
    total, last, k0 = 0, None, None
    for k, (x, y, _th) in enumerate(poses):
        s_ = track.progress(x, y) % lap
        if last is not None:
            total += (s_ - last + lap // 2) % lap - lap // 2     # unwrap
        last = s_
        if k0 is None and total >= START_S:
            k0 = k
        if total >= START_S + lap:
            return k0, k
    raise RuntimeError("the robot did not complete a lap; raise --frames")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--frames", type=int, default=880,
                    help="main.py frames to simulate (must cover one lap plus the start)")
    ap.add_argument("--out", default=str(REPO_ROOT / "docs" / "assets" / "algorithm_demo.gif"))
    args = ap.parse_args()

    print("running openmv/main.py in closed loop for %d frames..." % args.frames)
    track, camera, poses, records, cfg = run_closed_loop(args.frames, track=demo_track())
    k0, k1 = lap_window(track, poses)
    print("lap: frames %d-%d, %d frames = %.1f s at %d fps"
          % (k0, k1, k1 - k0, (k1 - k0) / CAMERA_FPS, CAMERA_FPS))
    minimap = MiniMap(track, camera, (MAP_W, HUD_H))
    frames = [compose(records[i], cfg, minimap, poses, i, k0, k1 - k0)
              for i in range(k0, k1, STEP)]
    save_gif(frames, args.out)
    print("wrote %s (%d frames, %.1f MB)" % (args.out, len(frames),
                                              Path(args.out).stat().st_size / 1e6))


if __name__ == "__main__":
    main()
