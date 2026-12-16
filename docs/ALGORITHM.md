# How CHOMPER Drives

This document walks through the control algorithm in [`openmv/main.py`](../openmv/main.py) and the motor path in [`teensy/src/main.cpp`](../teensy/src/main.cpp), one stage at a time. Constant names refer to the configuration blocks at the top of those files. The values quoted are the shipped defaults.

The figures come from the desktop tools in [`visualization/`](visualization/). They run the **unmodified** `openmv/main.py` against an emulation of the OpenMV API (see [Desktop emulator and simulation](#desktop-emulator-and-simulation)).

<p align="center">
  <img src="assets/algorithm_demo.gif" width="480"
       alt="Simulation, not robot footage: the unmodified openmv/main.py steering a simulated robot along a synthetic track with a yellow left tape, a blue right tape and one purple box. The corrected camera view shows the sampling grid, detected lane points and the red steering vector. Below are a course map, the left and right wheel commands and the heading error.">
  <br>
  <em><b>Simulation, not robot footage.</b> The real <code>main.py</code> runs in closed loop on a synthetic track: corrected camera view with grid, lane points, obstacle and steering vector (top), and course map, wheel commands and heading (bottom).</em>
</p>

## Contents

1. [System overview](#1-system-overview)
2. [One frame, start to finish](#2-one-frame-start-to-finish)
3. [Perspective correction](#3-perspective-correction)
4. [Colour masks](#4-colour-masks)
5. [The sampling grid](#5-the-sampling-grid)
6. [The steering vector](#6-the-steering-vector)
7. [Obstacles](#7-obstacles)
8. [Heading angle and fallbacks](#8-heading-angle-and-fallbacks)
9. [PID and speed](#9-pid-and-speed)
10. [From numbers to wheels: UART and the Teensy](#10-from-numbers-to-wheels-uart-and-the-teensy)
11. [Desktop emulator and simulation](#desktop-emulator-and-simulation)
12. [Known quirks](#known-quirks)

## 1. System overview

The camera is the brain. It turns every frame into a pair of wheel speeds. The Teensy only shapes those speeds into motor-driver pulses and enforces the wireless kill switch.

```mermaid
flowchart LR
    cam["OpenMV Cam H7<br/>openmv/main.py<br/>vision, steering vector, PID"]
    teensy["Teensy 4.0<br/>teensy/src/main.cpp<br/>command shaping, kill switch"]
    drv["Dual motor driver<br/>RC servo-PWM inputs"]
    ml["Left N20 motor"]
    mr["Right N20 motor"]
    tx["Hobby RC transmitter<br/>switch channel"]
    rx["RC receiver<br/>one channel"]

    cam -- "UART 9600 8N1<br/>left+100, right+100 per frame" --> teensy
    teensy -- "handshake ack 'a'<br/>start '1' on switch-on" --> cam
    teensy -- "pin 6: left PWM" --> drv
    teensy -- "pin 7: right PWM" --> drv
    drv --> ml
    drv --> mr
    tx -. radio .-> rx
    rx -- "pin 5: pulse, 2 ms = run" --> teensy
```

## 2. One frame, start to finish

Everything below runs once per camera frame (160x120, QQVGA). The PID has no clock: one frame is one time step.

```mermaid
flowchart TD
    A["sensor.snapshot()"] --> B["rotation_corr: warp to top-down view"]
    B --> C["binary + dilate + erode<br/>blue, yellow and obstacle masks"]
    C --> D["Sampling grid: largest blob per cell<br/>gives left and right lane points"]
    D --> E{"Obstacle blob<br/>in OBSTACLE_ROI?"}
    E -- yes --> F["Assign it to the left or right lane<br/>and append it several times"]
    E -- no --> G
    F --> G{"Any lane points?"}
    G -- no --> L{"Whole-frame blob counts"}
    L -- "more yellow" --> L1["Spin right"]
    L -- "more blue" --> L2["Spin left"]
    L -- tie --> L3["Straight at FALLBACK_SPEED"]
    G -- yes --> H["Steering vector:<br/>mean of rotated, distance-weighted terms"]
    H --> I{"Vector points<br/>backwards?"}
    I -- yes --> I1["angle = +90 or -90 degrees"]
    I -- no --> I2["angle = atan(left / forward)"]
    I1 --> J{"Size of angle"}
    I2 --> J
    J -- "under 5 degrees" --> K1["Drive straight, reset PID"]
    J -- "85 degrees or more" --> K2["Spin turn at PURE_TURN_SPEED"]
    J -- otherwise --> K3["PID on sin(angle)<br/>left = base - pid, right = base + pid"]
    K1 --> M["Clamp to -100..100<br/>send two bytes: speed + 100"]
    K2 --> M
    K3 --> M
    L1 --> M
    L2 --> M
    L3 --> M
```

## 3. Perspective correction

```python
img = sensor.snapshot().rotation_corr(corners=PERSPECTIVE_CORNERS)
```

The camera looks forward and down, so in the raw image the two lane tapes converge towards the top and a centimetre near the robot covers many more pixels than a centimetre far away. `rotation_corr(corners=...)` fixes that with a homography: the quadrilateral `PERSPECTIVE_CORNERS = [(32, 4), (128, 4), (160, 51), (0, 51)]` (top-left, top-right, bottom-right, bottom-left) is stretched to fill the whole 160x120 frame.

The point is to make the floor **planar and metric**. In the corrected view:

- parallel tapes are parallel, and a straight lane is two vertical lines near the frame edges,
- a pixel offset means roughly the same ground distance everywhere, so the distance weighting in the steering vector is meaningful,
- the robot's position is a fixed point, `POSITION = (80, 100)`, and every lane point can be measured from it.

<p align="center">
  <img src="assets/perspective.png" width="760"
       alt="Two panels from the simulator. Left: a synthetic raw camera frame with the four PERSPECTIVE_CORNERS drawn as a red trapezoid around converging yellow and blue tapes. Right: the same frame after rotation_corr, where the tapes are parallel and a box appears stretched upwards.">
  <br>
  <em>Synthetic example (no uncorrected frame from CHOMPER was available). The trapezoid in (a) becomes the whole frame in (b). The camera model is the pinhole camera implied by the shipped corners (see <a href="#desktop-emulator-and-simulation">below</a>).</em>
</p>

Two consequences are worth knowing:

- Only rows 4 to 51 of the raw frame are used. Everything below row 51 (the floor just in front of the robot) is thrown away, and the top of the corrected image is upsampled from a narrow strip, so it is blurrier.
- The warp is only correct for things lying **on the floor**. A tall object such as an obstacle box is smeared away from the camera into a long blob, as in panel (b). The obstacle logic, with its area-based weighting, works with those large smeared blobs.

The corners depend on camera height and tilt. Re-measure them with `calibrate.py` whenever the mount changes (see the README).

## 4. Colour masks

```python
right_mask    = make_mask(img, BLUE_THRESHOLD)       # right lane
left_mask     = make_mask(img, YELLOW_THRESHOLD)     # left lane
obstacle_mask = make_mask(img, OBSTACLE_THRESHOLD)   # obstacles
```

Each threshold is a LAB box `(L_min, L_max, A_min, A_max, B_min, B_max)` (OpenMV uses CIELAB: L 0..100, A and B -128..127). LAB separates brightness (L) from colour (A: green to magenta, B: blue to yellow), so a colour box tolerates lighting changes better than an RGB box. `binary(..., copy=True)` produces a black and white mask, and `dilate(2)` followed by `erode(2)` (a morphological close) bridges small gaps and fills holes so a tape segment becomes one solid blob.

![The vision pipeline on a real CHOMPER frame](assets/pipeline.png)

*The pipeline on a real 160x120 frame from CHOMPER's camera, produced by running the unmodified `main.py` on it. (a) The frame as saved from the OpenMV IDE. It already looks perspective-corrected (the tapes sit at the frame edges where the corners map them, and the image is smoother vertically than horizontally, like a stretched trapezoid), so `rotation_corr` was set to the identity for this figure. (b) With the shipped example thresholds, blue is found but the yellow tape, which reads almost white in this frame, gives just 1 pixel. (c) For the remaining panels **the yellow threshold was tweaked** to `(77, 100, -8, 8, -6, 20)`, which is effectively a brightness threshold. It finds the tape but also floor glare. (d) The sampling grid and the largest blob in each cell. (e) Each lane point's steering term and their mean, the red steering vector. Five of the eleven "yellow" points are glare (ringed), and they drag the vector to the right. (f) The numbers `main.py` computed in both cases.*

Panel (b) is the most useful lesson in the figure: **the thresholds shipped in `main.py` are examples**. They were tuned for one venue, and on this frame they miss the yellow tape entirely. Panel (e) shows the cost of a sloppy threshold: glare becomes lane points and pulls the robot off course. Calibrate under race lighting, as described in the README.

## 5. The sampling grid

Rather than fitting lines, `main.py` asks a simple question many times: *is there a piece of tape in this small square, and where is its centre?*

| Cells | Area (corrected image) | Searched for | Count |
| --- | --- | --- | --- |
| `common_rects` | x 0..160, y 0..82 (the far half) | both blue and yellow | 8 x 4 |
| `left_rects` | x 0..62, y 80..122 (near left) | yellow only | 3 x 2 |
| `right_rects` | x 100..162, y 80..122 (near right) | blue only | 3 x 2 |

Cells start every 20 px and are `20 + GRID_OVERLAP = 22` px wide, so neighbours overlap by 2 px and a tape lying on a cell border is not lost. In every cell `get_blob()` takes the **largest** blob of at least `LANE_BLOB_MIN_PIXELS` and records its centroid as one lane point.

Why this layout:

- **Robust to broken, curved and partial lines.** Each cell is independent. Missing tape just means fewer points, and a curve is simply points along the curve. No line model has to fit.
- **Far band, both colours.** In a bend either tape can sweep across the whole width of the far view (for example, the left tape crossing in front during a right turn), so the far band looks for both colours everywhere.
- **Near corners, one colour each.** Close to the robot, the left tape should only be on the left and the right tape only on the right. Restricting the near cells means a tape on the wrong side near the robot is ignored, rather than producing a push in the wrong direction.
- **Nothing in the middle near the robot.** The bottom-centre window around `POSITION` is not searched.
- **Points, not lines, feed the controller.** A long, clearly visible tape produces many points and so dominates the steering vector. A glimpse of tape produces one point.

The grid is drawn into the frame on every pass, even with `TESTING = False`. That matters, because the whole-frame blob counts used by the lost-lane fallback ([section 8](#8-heading-angle-and-fallbacks)) are taken afterwards on the same image. It is kept that way because CHOMPER was tuned with it.

## 6. The steering vector

This is the heart of the algorithm. Every lane point contributes one small vector, and the robot follows their average.

For a point `p` and the robot reference `POSITION`, in image coordinates (x right, y down):

```
(x, y) = p - POSITION
r      = sqrt(x^2 + y^2)

left lane:   term = (-y,  x) / dist        (offset rotated one way)
right lane:  term = ( y, -x) / dist        (and the other way)

dist = r * clamp(r, VECTOR_NEAR_CLAMP, VECTOR_FAR_CLAMP) / VECTOR_DIST_SCALE
     = r * clamp(r, 22.4, 80) / 200
```

**The 90 degree rotations.** Rotating the offset by 90 degrees makes each term *tangent* to the circle around the robot that passes through that point. The two lanes rotate in opposite directions, chosen so that:

- a yellow point straight to the **left** of the robot gives a term pointing **forward**, and so does a blue point straight to the **right**: lanes running alongside the robot say "keep going",
- a yellow point straight **ahead** gives a term pointing **right**, and a blue point ahead gives one pointing **left**: a boundary crossing in front means the track bends, and the robot is pushed away from that boundary, round the bend,
- points in between blend the two, so each term roughly follows the local direction of the tape.

The result behaves like a simple potential or flow field that streams *along* the corridor between the tapes. This is why it copes with a single visible lane: one tape alone still says which way the corridor runs. Panel (e) of the pipeline figure draws every term at its lane point.

**Distance weighting.** Dividing the rotated offset (length `r`) by `dist` leaves a term of length `200 / clamp(r, 22.4, 80)`:

| Distance from `POSITION` | Term length |
| --- | --- |
| up to 22.4 px | 8.9 (maximum) |
| 40 px | 5.0 |
| 80 px or more | 2.5 (minimum) |

Near tape pulls about 3.6 times harder than far tape. The near clamp prevents a single point right next to the robot from dominating, and the far clamp stops distant points from fading to nothing.

**Combining.** `get_vector()` sums the terms per lane. The two sums are added, divided by the number of points and converted to robot axes:

```python
final_x = -(left_y + right_y) / point_count    # forward component (image y points down)
final_y = -(left_x + right_x) / point_count    # leftward component (image x points right)
```

With `TESTING = True`, `main.py` draws this vector as the red arrow from `POSITION`, scaled by 10.

## 7. Obstacles

Obstacles are not handled by a separate planner. `main.py` folds the obstacle into one of the lane boundaries, and the steering vector does the rest.

1. Find the largest obstacle-coloured blob in `OBSTACLE_ROI = (10, 20, 150, 80)`, that is x 10..160 and y 20..100.
2. **Weight:** `OBSTACLE_BASE_WEIGHT = 3` copies, plus one more for every `OBSTACLE_WEIGHT_AREA_STEP = 200` px of bounding-box area above `OBSTACLE_WEIGHT_AREA = 3000`. A big (or close, and so heavily smeared) box counts many times.
3. **Which boundary does it belong to?** The decision uses the lane the robot can see more of:

   | More points in | Distance measured | Obstacle added to |
   | --- | --- | --- |
   | left lane | mean x distance to left points with x < 0.6 x 160 | **left** lane if under 70 px, else right |
   | right lane | mean x distance to right points with x > 0.4 x 160 | **left** lane if over 70 px, else right |
   | neither (equal) | - | **right** lane |

   In words: an obstacle near the left tape is treated as part of the left boundary, and anything else as part of the right boundary.
4. Append the obstacle centroid to that lane's points `weight` times. Added to the right lane, its terms push left, so the robot passes it on the **left**. Added to the left lane, the robot passes it on the **right**.
5. If no lane is visible and no obstacle was tracked on the previous frame, the obstacle is ignored. If one was being tracked (`detected`), it is kept as a right-lane boundary, so the robot keeps steering left around it even when the tapes have dropped out of view.

The first frames of the GIF at the top show this: the box ahead and to the right is added to the right lane (`x3` and more as it grows) and the robot drifts left around it.

## 8. Heading angle and fallbacks

**Heading.** The heading error is the angle of the steering vector from straight ahead:

```python
angle = atan(final_y / final_x)     # 0 = straight, positive = turn left
```

**Backwards vectors.** If `final_x <= 0`, the flow points sideways or backwards, for example when the robot faces a tape head-on. The angle is then forced to plus or minus 90 degrees:

- if the raw angle is steeper than `BACKWARD_TURN_ANGLE` (50 degrees), turn away from the lane with more points (more left points gives -90 degrees, a right turn),
- otherwise turn towards the side the vector leans to.

**Spin turns.** At `abs(angle) >= SPIN_TURN_ANGLE` (85 degrees), which includes every backwards case, the robot turns on the spot: one wheel at `+PURE_TURN_SPEED` and the other at `-PURE_TURN_SPEED` (25).

**Lost lanes.** If no grid cell found any lane point, the robot counts blue and yellow blobs in the **whole** frame (`img.find_blobs` on the colour image). This catches tape the grid does not look at, such as tape in the unsearched bottom-centre window or on the wrong side near the robot:

- more yellow blobs (the left boundary): spin right, away from it,
- more blue blobs (the right boundary): spin left,
- a tie, including seeing nothing at all: drive straight at `FALLBACK_SPEED` (65) and hope to reacquire the lanes.

## 9. PID and speed

**PID on `sin(angle)`.** The error is `sin(angle)` rather than the angle itself. It is near-linear for small corrections and saturates smoothly towards plus or minus 1 for large ones:

```python
error    = sin(angle)
integral = min(MAX_INTEGRAL, integral + error)
pid      = KP * error + KD * (error - prev_error) + KI * integral     # KP 40, KI 0, KD 1
left     = base_speed - pid
right    = base_speed + pid
```

Positive `pid` speeds up the right wheel and slows the left one, turning left. There is no `dt`: the gains are per frame, so the same gains behave differently if the frame rate changes. The OpenMV runs slower while tethered to the IDE.

**Deadband.** If `abs(angle) < HEADING_DEADBAND` (5 degrees), the robot drives straight at `max(base_speed, STRAIGHT_SPEED_FRACTION * MAX_SPEED)`, at least 59.5, and the PID state is reset. This removes wobble on straights. It also means small heading errors are not corrected until they exceed 5 degrees. In the simulation the robot spends most of its time in this mode and cuts the inside of bends.

**Speed from vector strength.** The steering vector's length `mod` is clamped to `[MIN_VECTOR_MAG, MAX_VECTOR_MAG] = [2, 11]` and sets the base speed:

```python
base_speed = MIN_SPEED + mod / MAX_VECTOR_MAG * (MAX_SPEED - MIN_SPEED)   # 40 + mod/11 * 45
```

A long vector means many nearby lane points that agree, so the robot is confident and goes faster. A short one means the points are far away or pull in different directions (a sharp bend, a crossing tape, an obstacle), so it slows down. Because each term is at most 8.9 long, their mean is too. In practice `base_speed` therefore ranges from about 48 (at `mod = 2`) to about 77, never quite reaching `MAX_SPEED`.

Finally both speeds are clamped to -100..100.

## 10. From numbers to wheels: UART and the Teensy

**Camera side.** Each frame `main.py` sends two bytes, `int(left + 100)` and `int(right + 100)`, so 0 is full reverse, 100 is stop and 200 is full forward. There is no header or checksum. The Teensy relies on the bytes arriving in pairs. The full byte table is in the README's UART Protocol section.

**Start and stop.** At boot the camera sends `0x01` and waits for the Teensy's `'a'`. It only starts driving when the Teensy sends `'1'`, which happens each time the kill switch is turned on. The camera resets its PID state at that moment.

**Teensy command path** (`loop()` and `writeMotor()`):

| Step | What happens | Constants |
| --- | --- | --- |
| Kill switch | Drive only while the RC pulse reads exactly 2 ms (measured with `millis()` in an interrupt). Anything else stops both motors, and on the on-to-off transition the receive buffer is flushed. | `KILL_SWITCH_RUN_WIDTH_MS = 2` |
| Decode | `byte - 100` gives the command in -100..100 | `SPEED_OFFSET = 100` |
| Deadband | `abs(cmd) <= 5` becomes 0 | `COMMAND_DEADBAND = 5` |
| Minimum command | 5 < `abs(cmd)` < 20 becomes plus or minus 20, so the N20s overcome static friction | `MIN_COMMAND = 20` |
| Servo mapping | `angle = int(92 + cmd / 100 * 88)`: -100 gives 4 (about 1022 us), 0 gives 92 (about 1511 us), +100 gives 180 (2000 us) | `SERVO_NEUTRAL`, `SERVO_SPAN` |
| Slew limit | At most 75 degrees of change per `writeMotor()` call | `SLEW_LIMIT = 75` |
| Smoothing | New output is the integer average of the previous and the slew-limited angle | - |
| Wiring | `SWAP_MOTORS`, `*_REVERSED` remap commands to motors without touching the control code | - |

`loop()` calls `writeMotor()` on every pass, and it makes many passes per camera frame. The slew limit and the averaging therefore act per pass and settle within a few microseconds. They guard against single-pass jumps rather than smoothing motion over frames. All the frame-to-frame smoothness comes from the camera-side controller and the motors' own inertia.

## Desktop emulator and simulation

[`docs/visualization/`](visualization/) contains the tools that produced every figure here. They double as a **desktop test harness** for `main.py`.

| File | What it is |
| --- | --- |
| [`openmv_emu.py`](visualization/openmv_emu.py) | Emulates the parts of the OpenMV API `main.py` uses (`sensor`, `pyb.UART`, and `Image.rotation_corr / binary / dilate / erode / find_blobs / draw_*`) with RGB565 pixels, OpenMV's LAB conversion and blob merging. `run_main()` executes the **unmodified** `openmv/main.py` (with `TESTING = False`) and records every intermediate value per frame. |
| [`sim.py`](visualization/sim.py) | A synthetic world: a track with tapes and box obstacles, a camera, a transcription of the Teensy command path (constants read from `main.cpp`), and a differential-drive robot. `run_closed_loop()` connects them to `main.py`. |
| [`make_figures.py`](visualization/make_figures.py) | Builds `pipeline.png` (real frame) and `perspective.png` (synthetic). |
| [`make_demo_gif.py`](visualization/make_demo_gif.py) | Builds `algorithm_demo.gif` (closed-loop simulation). |

Regenerate everything from the repository root (needs Python 3 with NumPy and Pillow; no OpenMV hardware):

```bash
python3 docs/visualization/make_figures.py && python3 docs/visualization/make_demo_gif.py
```

To try your own changes, edit `openmv/main.py` and rerun. For other frames, call `openmv_emu.run_main(lambda i: my_rgb_array, 1, overrides={...})` and inspect the returned records.

**What the simulation assumes.** These are modelling choices for illustration, not measurements of CHOMPER:

- **Camera.** The shipped corners are consistent with a pinhole camera with a focal length of about 128 px (about a 64 degree horizontal field of view, close to the OpenMV H7's stock lens), about 83 units above the floor and tilted about 45 degrees down. Here 1 unit is one corrected-image pixel. The simulator renders raw frames through that camera, ray-casting boxes in 3D, and `main.py`'s own `rotation_corr` turns them back into a top-down view.
- **World.** Tape centres are 144 units apart and tapes are 6 units wide. The box is 40 x 40 x 50 units and coloured to sit inside `OBSTACLE_THRESHOLD`. The floor and tape colours sit inside the example thresholds.
- **Robot.** 20 camera frames per second, 50 Teensy `loop()` passes per frame, top wheel speed of 5 units per frame, 14-unit wheel base, and a first-order motor lag (half the gap closed per frame). The emulator models the kill switch as always on.
- **Emulation details.** Nearest-neighbour warp, 4-connected blobs, and OpenMV's documented threshold, morphology and merge rules. The `x_stride` seed skipping of `find_blobs` is not modelled. It only affects blobs of one or two pixels.

Because the controller code is the real file, the behaviour in the GIF (straight-line driving in the deadband, corner cutting, the leftward swerve around the box) is what `main.py` does in this world. How closely it matches the real robot depends on how well the world and plant above match reality.

## Known quirks

These are deliberate non-changes. The code is kept identical to what CHOMPER raced, and they are listed so you can decide whether to change them in your own fork.

- **`MAX_SPEED` is unreachable in PID mode.** The steering vector's length cannot exceed about 8.9, below `MAX_VECTOR_MAG = 11`, so `base_speed` tops out around 77 ([section 9](#9-pid-and-speed)).
- **Integral clamp is one-sided.** `integral = min(MAX_INTEGRAL, ...)` has no lower bound. This is harmless while `KI = 0`.
- **Obstacle distance averaging.** The mean lane distance divides by *all* points in the lane, including those outside `OBSTACLE_LANE_FRACTION` that were not summed. Distances therefore read smaller when many points are excluded.
- **Kill-switch timing uses `millis()`.** A pulse of T ms reads as floor(T) or floor(T)+1. Only a pulse of exactly 2.0 ms always reads "run", and an "off" pulse longer than 1.0 ms can occasionally read 2. Check your transmitter's endpoints, or measure with `micros()` and a range in your fork.
- **Stale commands after the kill switch.** While the switch is off, the Teensy stops reading Serial1 after one flush, so the camera's commands queue in the receive buffer until it is turned on again. Because the protocol has no header, a flush or overflow in the middle of a byte pair could leave left and right swapped. This has not been observed on hardware. A sync byte would make the link robust.
- **Integer averaging in `writeMotor()`.** A target approached from below settles 1 degree short, for example 91 instead of neutral 92 after reversing.
