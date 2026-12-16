# SPDX-License-Identifier: Apache-2.0
"""A small synthetic world for closed-loop tests of openmv/main.py.

Everything here is a model built for visualisation:

* `Track`        - a flat floor with a yellow left tape and a blue right tape
                   (rasterised top-down) plus magenta box obstacles.
* `Camera`       - renders the raw 160x120 camera frame with a pinhole model
                   recovered from main.py's PERSPECTIVE_CORNERS: the floor maps
                   through exactly the homography that rotation_corr() undoes,
                   so after main.py's warp the floor appears top-down with
                   1 corrected-image pixel = 1 world unit. Boxes are ray-cast in
                   3D, so (as on the real robot) they smear upwards in the
                   corrected view.
* `TeensyModel`  - a transcription of teensy/src/main.cpp's command path
                   (byte decode, deadband, minimum command, slew limit,
                   averaging, PWMServo angle), with constants read from the
                   .cpp file.
* `Robot`        - differential-drive kinematics with a first-order motor lag.

World units are corrected-image pixels (roughly a centimetre on CHOMPER's
real mount, but nothing depends on that). One simulation step = one camera
frame.
"""

import math
import re
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from openmv_emu import REPO_ROOT, WIDTH, HEIGHT, apply_h, corners_homography

TEENSY_CPP = REPO_ROOT / "teensy" / "src" / "main.cpp"

# Colours chosen to fall inside main.py's shipped LAB thresholds.
FLOOR_RGB = (150, 155, 155)       # LAB ~ (63, -2, -2): matches no threshold
YELLOW_RGB = (238, 230, 196)      # LAB ~ (91, -3, 17): YELLOW_THRESHOLD (pale, as
                                  # the tape reads on CHOMPER's locked exposure)
BLUE_RGB = (35, 100, 165)         # LAB ~ (42, 2, -40): BLUE_THRESHOLD
BOX_TOP_RGB = (80, 40, 84)        # LAB ~ (22, 25, -17): OBSTACLE_THRESHOLD
BOX_SIDE_RGB = (66, 32, 68)       # darker sides, still inside OBSTACLE_THRESHOLD


# =============================================================================
# Track
# =============================================================================

class Track:
    """Centre line built from straight and arc segments, plus two lane tapes.

    segments: list of ("straight", length) or ("arc", radius, degrees), where
    positive degrees turn left. The robot starts at arc length 0 facing along
    the track; `lead_in` world units of straight track are drawn behind it
    (use 0 for a closed loop, see close_loop()).
    """

    def __init__(self, segments, half_width=72, tape_width=6, lead_in=250,
                 obstacles=(), scale=2.0, seed=1):
        self.half_width = half_width
        self.tape_width = tape_width
        self.scale = scale                      # raster pixels per world unit

        # Dense centre line (one point per world unit).
        x, y, th = 0.0, -float(lead_in), math.pi / 2
        pts, heads = [(x, y)], [th]
        segs = ([("straight", lead_in)] if lead_in else []) + list(segments)
        for seg in segs:
            if seg[0] == "straight":
                n = max(1, int(round(seg[1])))
                step = seg[1] / n
                for _ in range(n):
                    x += step * math.cos(th); y += step * math.sin(th)
                    pts.append((x, y)); heads.append(th)
            else:
                radius, deg = seg[1], seg[2]
                n = int(round(abs(math.radians(deg)) * radius))
                dth = math.radians(deg) / n
                chord = 2 * radius * math.sin(abs(dth) / 2)
                for _ in range(n):
                    th += dth / 2
                    x += chord * math.cos(th); y += chord * math.sin(th)
                    th += dth / 2
                    pts.append((x, y)); heads.append(th)
        self.centre = np.array(pts)
        self.heading = np.array(heads)
        self.s0 = int(lead_in)                  # index of the start pose

        normal = np.stack([-np.sin(self.heading), np.cos(self.heading)], axis=1)
        self.left_tape = self.centre + half_width * normal
        self.right_tape = self.centre - half_width * normal

        # Box obstacles: (arc length from start, lateral offset (+ = left),
        # footprint side, height) -> (centre xy, yaw, side, height).
        self.obstacles = []
        for s, lateral, size, height in obstacles:
            i = self.s0 + int(s)
            c = self.centre[i] + lateral * normal[i]
            self.obstacles.append((c, float(self.heading[i]), size, height))

        self._rasterise(seed)

    def start_pose(self):
        x, y = self.centre[self.s0]
        return float(x), float(y), float(self.heading[self.s0])

    def progress(self, x, y):
        """Arc length (world units from the start) of the centre-line point
        nearest to (x, y)."""
        d = (self.centre[:, 0] - x) ** 2 + (self.centre[:, 1] - y) ** 2
        return int(np.argmin(d)) - self.s0

    def _rasterise(self, seed):
        margin = self.half_width + 200
        self.xmin = self.centre[:, 0].min() - margin
        self.xmax = self.centre[:, 0].max() + margin
        self.ymin = self.centre[:, 1].min() - margin
        self.ymax = self.centre[:, 1].max() + margin
        w = int((self.xmax - self.xmin) * self.scale)
        h = int((self.ymax - self.ymin) * self.scale)

        # Floor with a faint, low-frequency texture so motion is visible.
        rng = np.random.default_rng(seed)
        noise = rng.normal(0, 1, (h // 40 + 2, w // 40 + 2))
        tex = np.asarray(Image.fromarray(((noise * 40) + 128).clip(0, 255).astype(np.uint8))
                         .resize((w, h), Image.BICUBIC), dtype=np.float32)
        floor = np.array(FLOOR_RGB, np.float32) + ((tex - 128) / 128 * 6)[..., None]
        img = Image.fromarray(floor.clip(0, 255).astype(np.uint8))

        draw = ImageDraw.Draw(img)
        tw = max(1, int(round(self.tape_width * self.scale)))
        for tape, rgb in ((self.left_tape, YELLOW_RGB), (self.right_tape, BLUE_RGB)):
            draw.line([self.to_raster(p) for p in tape[::4]], fill=rgb, width=tw, joint="curve")
        img = img.filter(ImageFilter.GaussianBlur(0.6 * self.scale))   # soft tape edges
        self.raster = np.asarray(img, dtype=np.float32)

    def to_raster(self, p):
        return ((p[0] - self.xmin) * self.scale, (self.ymax - p[1]) * self.scale)

    def sample(self, x, y):
        """Bilinear sample of the floor colour at world coordinates (arrays)."""
        h, w = self.raster.shape[:2]
        c = np.clip((x - self.xmin) * self.scale, 0, w - 1.001)
        r = np.clip((self.ymax - y) * self.scale, 0, h - 1.001)
        c0, r0 = np.floor(c).astype(int), np.floor(r).astype(int)
        fc, fr = (c - c0)[..., None], (r - r0)[..., None]
        R = self.raster
        return (R[r0, c0] * (1 - fc) * (1 - fr) + R[r0, c0 + 1] * fc * (1 - fr)
                + R[r0 + 1, c0] * (1 - fc) * fr + R[r0 + 1, c0 + 1] * fc * fr)


# =============================================================================
# Camera
# =============================================================================

class Camera:
    """Renders the raw camera frame for a robot pose.

    main.py's corners define a homography H from raw pixels to the corrected
    (top-down) image. Assuming square pixels and a centred principal point,
    H factors into a pinhole camera K [r1 r2 t]; for CHOMPER's corners this
    gives f ~ 128 px (about a 64 degree horizontal field of view, close to the
    OpenMV H7's stock lens), a camera ~83 units above the floor, tilted ~45
    degrees down. Rays through each raw pixel are intersected with the floor
    (which reproduces H exactly) and with any boxes.

    Robot frame: corrected pixel (u, v) lies `axle_v - v` units ahead of the
    wheel axle and `centre_u - u` units to its left. The axle is placed under
    the recovered camera position.
    """

    def __init__(self, corners, centre_u=(WIDTH - 1) / 2, supersample=3):
        hmat = corners_homography(corners)
        self.f, rot, self.cam = _pinhole_from_homography(hmat)
        self.axle_v = self.cam[1]
        self.centre_u = centre_u
        n = supersample
        xs = (np.arange(WIDTH * n) + 0.5) / n - 0.5
        ys = (np.arange(HEIGHT * n) + 0.5) / n - 0.5
        gx, gy = np.meshgrid(xs, ys)
        u, v, d = apply_h(hmat, gx, gy)
        assert (d > 0).all(), "part of the raw frame is above the horizon"
        self.ahead = self.axle_v - v      # floor hit, units ahead of the axle
        self.left = centre_u - u          # floor hit, units to the left
        # Ray directions in the corrected frame (u right, v back, z down).
        rays = np.stack([(gx - (WIDTH - 1) / 2) / self.f,
                         (gy - (HEIGHT - 1) / 2) / self.f,
                         np.ones_like(gx)], axis=-1) @ rot   # = R^T d per pixel
        self.ray = rays
        self.n = n

    def ground_point(self, pose, u, v):
        """World coordinates of corrected pixel (u, v) for a robot pose."""
        x, y, th = pose
        a, l = self.axle_v - v, self.centre_u - u
        return (x + a * math.cos(th) - l * math.sin(th),
                y + a * math.sin(th) + l * math.cos(th))

    def to_corrected(self, pose, wx, wy):
        """Inverse of ground_point: world point -> corrected pixel (u, v)."""
        x, y, th = pose
        dx, dy = wx - x, wy - y
        a = dx * math.cos(th) + dy * math.sin(th)
        l = -dx * math.sin(th) + dy * math.cos(th)
        return self.centre_u - l, self.axle_v - a

    def render(self, track, pose):
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        wx = x + self.ahead * c - self.left * s
        wy = y + self.ahead * s + self.left * c
        rgb = track.sample(wx, wy)
        for box in track.obstacles:
            self._draw_box(rgb, pose, *box)
        n = self.n
        rgb = rgb.reshape(HEIGHT, n, WIDTH, n, 3).mean(axis=(1, 3))
        return rgb.round().clip(0, 255).astype(np.uint8)

    def _draw_box(self, rgb, pose, centre, yaw, size, height):
        """Ray-cast one box (in place). Slab test in the box's own frame."""
        bu, bv = self.to_corrected(pose, *centre)
        rel = yaw - pose[2]                       # box yaw relative to the robot
        # Box axes expressed in the corrected frame (u right, v back).
        ax1 = np.array([-math.sin(rel), -math.cos(rel)])  # along its "forward"
        ax2 = np.array([-math.cos(rel), math.sin(rel)])   # along its "left"
        o = self.cam[:2] - np.array([bu, bv])
        o1, o2 = o @ ax1, o @ ax2
        d1 = self.ray[..., :2] @ ax1
        d2 = self.ray[..., :2] @ ax2
        dz = self.ray[..., 2]
        oz = self.cam[2]                          # negative: above the floor
        half = size / 2
        with np.errstate(divide="ignore", invalid="ignore"):
            t_lo, t_hi = [], []
            for oo, dd, lo, hi in ((o1, d1, -half, half), (o2, d2, -half, half),
                                   (oz, dz, -height, 0.0)):
                ta, tb = (lo - oo) / dd, (hi - oo) / dd
                t_lo.append(np.minimum(ta, tb)); t_hi.append(np.maximum(ta, tb))
        t_enter = np.maximum.reduce(t_lo)
        t_exit = np.minimum.reduce(t_hi)
        hit = (t_enter <= t_exit) & (t_exit > 0)
        top = hit & (t_lo[2] >= np.maximum(t_lo[0], t_lo[1]))
        rgb[hit] = BOX_SIDE_RGB
        rgb[top] = BOX_TOP_RGB


def _pinhole_from_homography(hmat, cx=(WIDTH - 1) / 2, cy=(HEIGHT - 1) / 2):
    """Focal length, rotation and camera centre from a floor homography.

    G = H^-1 maps floor (u, v) to raw pixels and equals K [r1 r2 t] up to
    scale. f is chosen so that |r1| = |r2| (bisection); the camera centre is
    returned in corrected-frame coordinates (u, v, z) with z pointing down.
    """
    g = np.linalg.inv(hmat)

    def cols(f):
        k_inv = np.linalg.inv(np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]]))
        return k_inv @ g

    lo, hi = 20.0, 2000.0
    for _ in range(100):
        mid = (lo + hi) / 2
        m = cols(mid)
        if np.linalg.norm(m[:, 0]) > np.linalg.norm(m[:, 1]):
            lo = mid
        else:
            hi = mid
    f = (lo + hi) / 2
    m = cols(f)
    m /= (np.linalg.norm(m[:, 0]) + np.linalg.norm(m[:, 1])) / 2
    if m[2, 2] < 0:
        m = -m
    r1, r2, t = m[:, 0], m[:, 1], m[:, 2]
    r1 = r1 / np.linalg.norm(r1)
    r2 = r2 - (r2 @ r1) * r1                       # remove the tiny skew
    r2 /= np.linalg.norm(r2)
    rot = np.stack([r1, r2, np.cross(r1, r2)], axis=1)
    centre = -rot.T @ t
    return f, rot, centre


# =============================================================================
# Teensy command path (teensy/src/main.cpp)
# =============================================================================

def load_teensy_constants(path=TEENSY_CPP):
    """Numeric `const` values from main.cpp, e.g. {'SLEW_LIMIT': 75, ...}."""
    consts = {}
    pat = re.compile(r"^const\s+[\w ]+?\s+(\w+)\s*=\s*([-\d.]+)\s*;", re.M)
    for name, val in pat.findall(Path(path).read_text()):
        consts[name] = float(val) if "." in val else int(val)
    return consts


class TeensyModel:
    """Transcription of main.cpp's receive -> writeMotor() path.

    Assumes the kill switch is on and the motors are wired so that no
    SWAP/REVERSED flag is needed. `loops_per_frame` is how many times loop()
    runs between camera frames; the real loop runs far more often, but the
    averaging converges within ~8 passes, so 50 is plenty.
    """

    def __init__(self, loops_per_frame=50):
        k = load_teensy_constants()
        self.k = k
        self.loops = loops_per_frame
        self.left_cmd = 0.0
        self.right_cmd = 0.0
        # PWMServo.read() returns the last written angle; with the kill switch
        # off at boot, stop() has already settled both outputs at neutral.
        self.left_angle = k["SERVO_NEUTRAL"]
        self.right_angle = k["SERVO_NEUTRAL"]

    def receive(self, left_byte, right_byte):
        self.left_cmd = left_byte - self.k["SPEED_OFFSET"]
        self.right_cmd = right_byte - self.k["SPEED_OFFSET"]

    def command_to_angle(self, command):
        k = self.k
        if abs(command) <= k["COMMAND_DEADBAND"]:
            command = 0
        elif abs(command) < k["MIN_COMMAND"]:
            command = -k["MIN_COMMAND"] if command < 0 else k["MIN_COMMAND"]
        return int(k["SERVO_NEUTRAL"] + (command / k["MAX_COMMAND"]) * k["SERVO_SPAN"])

    def write_motor(self, prev, command):
        signal = self.command_to_angle(command)
        slew = self.k["SLEW_LIMIT"]
        if signal - prev > slew:
            signal = prev + slew
        elif prev - signal > slew:
            signal = prev - slew
        signal = (prev + signal) // 2           # C int division; values are positive
        return max(0, min(180, signal))         # PWMServo clamps to 0..180

    def step(self):
        """Run loop() for one camera frame; returns servo angles (left, right)."""
        for _ in range(self.loops):
            self.left_angle = self.write_motor(self.left_angle, self.left_cmd)
            self.right_angle = self.write_motor(self.right_angle, self.right_cmd)
        return self.left_angle, self.right_angle

    def angle_to_unit(self, angle):
        """Servo angle -> normalised motor drive, -1..1."""
        return (angle - self.k["SERVO_NEUTRAL"]) / self.k["SERVO_SPAN"]


# =============================================================================
# Robot
# =============================================================================

class Robot:
    """Differential drive. Wheel speed follows drive * max_wheel_speed with a
    first-order lag (motor + chassis inertia)."""

    def __init__(self, pose, wheel_base=14.0, max_wheel_speed=9.0, lag=0.5):
        self.x, self.y, self.th = pose
        self.wheel_base = wheel_base
        self.max_wheel_speed = max_wheel_speed   # world units per frame at full drive
        self.lag = lag                           # fraction of the gap closed per frame
        self.vl = self.vr = 0.0

    @property
    def pose(self):
        return (self.x, self.y, self.th)

    def step(self, left_drive, right_drive):
        self.vl += (left_drive * self.max_wheel_speed - self.vl) * self.lag
        self.vr += (right_drive * self.max_wheel_speed - self.vr) * self.lag
        v = (self.vl + self.vr) / 2
        w = (self.vr - self.vl) / self.wheel_base
        self.th += w / 2
        self.x += v * math.cos(self.th)
        self.y += v * math.sin(self.th)
        self.th += w / 2


# =============================================================================
# The course used for docs/assets/algorithm_demo.gif
# =============================================================================

def close_loop(segments, adjust, start_heading=math.pi / 2):
    """Return `segments` with the two straights at indices `adjust` lengthened
    or shortened so the course ends exactly where it starts. The turns must
    add up to +360 degrees, and the two straights must not be parallel."""
    x = y = 0.0
    th = start_heading
    dirs = {}
    for k, seg in enumerate(segments):
        if seg[0] == "straight":
            dirs[k] = (math.cos(th), math.sin(th))
            x += seg[1] * math.cos(th)
            y += seg[1] * math.sin(th)
        else:
            r, a = seg[1], math.radians(seg[2])
            sign = 1 if a > 0 else -1
            cx, cy = x - sign * r * math.sin(th), y + sign * r * math.cos(th)
            th += a
            x, y = cx + sign * r * math.sin(th), cy - sign * r * math.cos(th)
    assert abs(th - start_heading - 2 * math.pi) < 1e-9, "turns must add up to +360 degrees"
    i, j = adjust
    a, b = np.linalg.solve(np.array([dirs[i], dirs[j]]).T, [-x, -y])
    out = list(segments)
    out[i] = ("straight", segments[i][1] + a)
    out[j] = ("straight", segments[j][1] + b)
    assert out[i][1] > 0 and out[j][1] > 0, "course cannot be closed with these straights"
    return out


# A closed lap, driven anticlockwise: two 180 degree U-turns (centre radius
# 310) joined by straights, each with a right-left chicane of 60 degree
# corners (radius 220). 310 is the tightest U-turn radius at which main.py
# keeps the whole robot inside the tapes in this model.
U_TURN_RADIUS = 310
CHICANE_RADIUS = 220
SEGMENTS = [
    ("straight", 350),
    ("arc", CHICANE_RADIUS, -60), ("straight", 30), ("arc", CHICANE_RADIUS, 60),
    ("straight", 150),
    ("arc", U_TURN_RADIUS, 180),
    ("straight", 250),
    ("arc", CHICANE_RADIUS, -60), ("straight", 30), ("arc", CHICANE_RADIUS, 60),
    ("straight", 350),
    ("arc", U_TURN_RADIUS, 180),
    ("straight", 100),
]


def demo_track():
    """The closed lap used for docs/assets/algorithm_demo.gif.

    Lane: tape centres 144 units apart (DRC tracks are 1-2 m wide and use
    36 mm tape; here a tape is 6 units). Boxes: 40 x 40 footprint, 50 tall.
    """
    segments = close_loop(SEGMENTS, adjust=(0, 2))
    starts = np.cumsum([0] + [s[1] if s[0] == "straight" else abs(math.radians(s[2])) * s[1]
                              for s in segments])
    # Boxes: (arc length from the start, lateral offset (+ = left), side, height).
    obstacles = [
        (180, 45, 40, 50),                  # first straight, near the left tape
        (starts[6] + 130, -40, 40, 50),     # after the first U-turn, near the right tape
        (starts[10] + 180, 45, 40, 50),     # after the second chicane, near the left tape
    ]
    return Track(segments, lead_in=0, obstacles=obstacles)


def run_closed_loop(n_frames, track=None, overrides=None, robot_kwargs=None):
    """Drive the unmodified openmv/main.py around `track` for n_frames.

    Loop per frame: main.py sends [left, right] -> TeensyModel decodes and
    shapes them -> Robot moves one frame -> Camera renders the next raw frame
    -> main.py's sensor.snapshot() returns it.

    Returns (track, camera, poses, records, config).
    """
    from openmv_emu import UartPeer, load_config, run_main

    track = track or demo_track()
    config = load_config(overrides)
    camera = Camera(config["PERSPECTIVE_CORNERS"])
    teensy = TeensyModel()
    robot = Robot(track.start_pose(), **(robot_kwargs or {}))
    poses = []

    class TeensyPeer(UartPeer):
        def on_command(self, left_byte, right_byte):
            super().on_command(left_byte, right_byte)
            teensy.receive(left_byte, right_byte)

    def frame_source(i):
        if i > 0:
            left_angle, right_angle = teensy.step()
            robot.step(teensy.angle_to_unit(left_angle), teensy.angle_to_unit(right_angle))
        poses.append(robot.pose)
        return camera.render(track, robot.pose)

    records, config = run_main(frame_source, n_frames, peer=TeensyPeer(), overrides=overrides)
    return track, camera, poses[:len(records)], records, config
