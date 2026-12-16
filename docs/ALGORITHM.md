# How CHOMPER Drives

In this document I walk you through the control algorithm in [`openmv/main.py`](../openmv/main.py) and the motor path in [`teensy/src/main.cpp`](../teensy/src/main.cpp), one stage at a time. Constant names refer to the configuration blocks at the top of those files, and the values quoted are the shipped defaults.

I produced every figure with the desktop tools in [`visualization/`](visualization/), which run `openmv/main.py` itself against an emulation of the OpenMV API (see [Desktop emulator and simulation](#desktop-emulator-and-simulation)).

<p align="center">
  <img src="assets/algorithm_demo.gif" width="480"
       alt="Algorithm simulation: openmv/main.py driving a simulated robot around a closed track with a pale yellow left tape, a blue right tape, two U-turns, two chicanes and three purple boxes. The corrected camera view shows the sampling grid, detected lane points and the red steering vector. Below are a lap map, the left and right wheel commands and the heading error.">
  <br>
  <em>The exact code from <code>openmv/main.py</code> driving a simulated track. Top: the corrected camera view with the sampling grid, lane points, obstacle and steering vector. Bottom: the lap map with the camera's ground footprint and lane points, the wheel commands and the heading error.</em>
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
12. [Design notes](#design-notes)

## 1. System overview

The camera is the brain: it turns every frame into a pair of wheel speeds. The Teensy shapes those speeds into motor-driver pulses and enforces the wireless kill switch.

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

The camera looks forward and down, so in the raw image the two lane tapes converge towards the top and a centimetre near the robot covers many more pixels than a centimetre far away. I correct the camera's perspective with a single warp, so you only need to measure the four corner points once. `rotation_corr(corners=...)` applies a homography: the quadrilateral `PERSPECTIVE_CORNERS = [(32, 4), (128, 4), (160, 51), (0, 51)]` (top-left, top-right, bottom-right, bottom-left) is stretched to fill the whole 160x120 frame.

The warp makes the floor **planar and metric**. In the corrected view:

- parallel tapes are parallel, and a straight lane is two vertical lines near the frame edges,
- a pixel offset means the same ground distance everywhere, so the distance weighting in the steering vector is meaningful,
- the robot's position is a fixed point, `POSITION = (80, 100)`, and every lane point can be measured from it.

<p align="center">
  <img src="assets/perspective.png" width="760"
       alt="Two panels from the simulator. Left: a raw camera frame with the four PERSPECTIVE_CORNERS drawn as a red trapezoid around converging yellow and blue tapes. Right: the same frame after rotation_corr, where the tapes are parallel and a box appears stretched upwards.">
  <br>
  <em>The warp applied to a raw view. The simulator renders (a) through the pinhole camera that the shipped corners describe (see <a href="#desktop-emulator-and-simulation">below</a>); the trapezoid in (a) becomes the whole frame in (b).</em>
</p>

Two properties of the warp shape the rest of the pipeline:

- It uses rows 4 to 51 of the raw frame. The corrected view starts beyond the floor directly in front of the robot, and its top is upsampled from a narrow strip.
- It maps **the floor** to a top-down view. A tall object such as an obstacle box stretches away from the camera into a long blob, as in panel (b). The obstacle logic weights obstacles by area, so these large blobs push the robot firmly.

The corners follow camera height and tilt; you measure them with `calibrate.py` for your mount (see the README).

## 4. Colour masks

```python
right_mask    = make_mask(img, BLUE_THRESHOLD)       # right lane
left_mask     = make_mask(img, YELLOW_THRESHOLD)     # left lane
obstacle_mask = make_mask(img, OBSTACLE_THRESHOLD)   # obstacles
```

Each threshold is a LAB box `(L_min, L_max, A_min, A_max, B_min, B_max)` (OpenMV uses CIELAB: L 0..100, A and B -128..127). LAB separates brightness (L) from colour (A: green to magenta, B: blue to yellow), so a colour box tolerates lighting changes better than an RGB box. `binary(..., copy=True)` produces a black and white mask, and `dilate(2)` followed by `erode(2)` (a morphological close) bridges small gaps and fills holes so a tape segment becomes one solid blob.

The shipped `YELLOW_THRESHOLD = (77, 100, -8, 8, -6, 20)` matches the yellow tape as CHOMPER's locked exposure sees it: bright and nearly neutral. You calibrate all three thresholds for your venue as described in the [README](../README.md#2-colour-thresholds).

![The vision pipeline on a real CHOMPER frame](assets/pipeline.png)

*`main.py` with its shipped configuration on a real 160x120 frame from CHOMPER's camera. (a) The frame, which I saved from the OpenMV IDE after the perspective warp; for this figure `rotation_corr` is the identity. (b) The blue, yellow and obstacle masks after dilate and erode. (c) The sampling grid and the largest blob each cell finds. (d) Each lane point's steering term and their mean, the red steering vector. (e) The values `main.py` computes, down to the two bytes it sends to the Teensy.*

## 5. The sampling grid

Rather than fitting lines, I ask a simple question many times: *is there a piece of tape in this small square, and where is its centre?*

| Cells | Area (corrected image) | Searched for | Count |
| --- | --- | --- | --- |
| `common_rects` | x 0..160, y 0..82 (the far half) | both blue and yellow | 8 x 4 |
| `left_rects` | x 0..62, y 80..122 (near left) | yellow only | 3 x 2 |
| `right_rects` | x 100..162, y 80..122 (near right) | blue only | 3 x 2 |

Cells start every 20 px and are `20 + GRID_OVERLAP = 22` px wide, so neighbours overlap by 2 px and a tape lying on a cell border is not lost. In every cell `get_blob()` takes the **largest** blob of at least `LANE_BLOB_MIN_PIXELS` and records its centroid as one lane point.

I chose this layout for five reasons:

- **Robust to broken, curved and partial lines.** Each cell is independent. Missing tape means fewer points, and a curve becomes points along the curve. No line model has to fit.
- **Far band, both colours.** In a bend either tape can sweep across the whole width of the far view (for example, the left tape crossing in front during a right turn), so the far band looks for both colours everywhere.
- **Near corners, one colour each.** Close to the robot, the left tape belongs on the left and the right tape on the right. The near cells ignore a tape on the wrong side, so it never pushes the robot the wrong way.
- **Nothing in the middle near the robot.** The bottom-centre window around `POSITION` is not searched.
- **Points, not lines, feed the controller.** A long, clearly visible tape produces many points and dominates the steering vector. A glimpse of tape produces one point.

I draw the grid into the frame on every pass, including with `TESTING = False`, before the whole-frame blob counts of the lost-lane fallback ([section 8](#8-heading-angle-and-fallbacks)) run on the same image. CHOMPER is tuned with the overlay in place.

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
- points in between blend the two, so each term tracks the local direction of the tape.

The result behaves like a simple potential or flow field that streams *along* the corridor between the tapes, which is why a single visible lane is enough: one tape alone says which way the corridor runs. Panel (d) of the pipeline figure draws every term at its lane point.

**Distance weighting.** Dividing the rotated offset (length `r`) by `dist` leaves a term of length `200 / clamp(r, 22.4, 80)`:

| Distance from `POSITION` | Term length |
| --- | --- |
| up to 22.4 px | 8.9 (maximum) |
| 40 px | 5.0 |
| 80 px or more | 2.5 (minimum) |

Near tape pulls about 3.6 times harder than far tape. The near clamp keeps a single point right next to the robot from dominating, and the far clamp keeps distant points in play.

**Combining.** `get_vector()` sums the terms per lane. The two sums are added, divided by the number of points and converted to robot axes:

```python
final_x = -(left_y + right_y) / point_count    # forward component (image y points down)
final_y = -(left_x + right_x) / point_count    # leftward component (image x points right)
```

With `TESTING = True`, `main.py` draws this vector as the red arrow from `POSITION`, scaled by 10.

## 7. Obstacles

I don't use a separate planner for obstacles. `main.py` folds the obstacle into one of the lane boundaries, and the steering vector does the rest.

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

The GIF at the top shows both cases. The box after the first U-turn sits near the right tape: `main.py` adds it to the right lane (`x3`, growing as the box gets closer) and the robot passes it on the left. The other two boxes sit near the left tape; `main.py` adds them to the left lane and the robot passes them on the right.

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
- a tie, including seeing nothing at all: drive straight at `FALLBACK_SPEED` (65) until the lanes reappear.

## 9. PID and speed

**PID on `sin(angle)`.** The error is `sin(angle)` rather than the angle itself. It is near-linear for small corrections and saturates smoothly towards plus or minus 1 for large ones:

```python
error    = sin(angle)
integral = min(MAX_INTEGRAL, integral + error)
pid      = KP * error + KD * (error - prev_error) + KI * integral     # KP 40, KI 0, KD 1
left     = base_speed - pid
right    = base_speed + pid
```

Positive `pid` speeds up the right wheel and slows the left one, turning left. There is no `dt`: the gains are per frame, so you tune them at your racing frame rate.

**Deadband.** If `abs(angle) < HEADING_DEADBAND` (5 degrees), the robot drives straight at `max(base_speed, STRAIGHT_SPEED_FRACTION * MAX_SPEED)`, at least 59.5, and the PID state resets. This keeps the robot steady on straights.

**Speed from vector strength.** The steering vector's length `mod` is clamped to `[MIN_VECTOR_MAG, MAX_VECTOR_MAG] = [2, 11]` and sets the base speed:

```python
base_speed = MIN_SPEED + mod / MAX_VECTOR_MAG * (MAX_SPEED - MIN_SPEED)   # 40 + mod/11 * 45
```

A long vector means many nearby lane points that agree, so the robot goes faster. A short one means the points are far away or pull in different directions (a sharp bend, a crossing tape, an obstacle), so it slows down.

Finally both speeds are clamped to -100..100.

## 10. From numbers to wheels: UART and the Teensy

**Camera side.** Each frame `main.py` sends one fixed pair of bytes, `int(left + 100)` then `int(right + 100)`, so 0 is full reverse, 100 is stop and 200 is full forward. The full byte table is in the README's [UART Protocol](../README.md#uart-protocol) section.

**Start and stop.** At boot the camera sends `0x01` and waits for the Teensy's `'a'`. It only starts driving when the Teensy sends `'1'`, which happens each time the kill switch is turned on. The camera resets its PID state at that moment.

**Teensy command path** (`loop()` and `writeMotor()`):

| Step | What happens | Constants |
| --- | --- | --- |
| Kill switch | Drive while the RC pulse is 2 ms wide (measured in an interrupt). Any other width stops both motors, and on the on-to-off transition the receive buffer is flushed. | `KILL_SWITCH_RUN_WIDTH_MS = 2` |
| Decode | `byte - 100` gives the command in -100..100 | `SPEED_OFFSET = 100` |
| Deadband | `abs(cmd) <= 5` becomes 0 | `COMMAND_DEADBAND = 5` |
| Minimum command | 5 < `abs(cmd)` < 20 becomes plus or minus 20, so the N20s overcome static friction | `MIN_COMMAND = 20` |
| Servo mapping | `angle = int(92 + cmd / 100 * 88)`: -100 gives 4 (about 1022 us), 0 gives 92 (about 1511 us), +100 gives 180 (2000 us) | `SERVO_NEUTRAL`, `SERVO_SPAN` |
| Slew limit | At most 75 degrees of change per `writeMotor()` call | `SLEW_LIMIT = 75` |
| Smoothing | New output is the integer average of the previous and the slew-limited angle | - |
| Wiring | `SWAP_MOTORS`, `*_REVERSED` remap commands to motors without touching the control code | - |

`loop()` calls `writeMotor()` on every pass, many times per camera frame, so the output settles on each new command within a few passes.

## Desktop emulator and simulation

[`docs/visualization/`](visualization/) contains the tools that produced every figure here. They double as a **desktop test harness** for `main.py`.

| File | What it is |
| --- | --- |
| [`openmv_emu.py`](visualization/openmv_emu.py) | Emulates the parts of the OpenMV API `main.py` uses (`sensor`, `pyb.UART`, and `Image.rotation_corr / binary / dilate / erode / find_blobs / draw_*`) with RGB565 pixels, OpenMV's LAB conversion and blob merging. `run_main()` executes `openmv/main.py` as written (with `TESTING = False`) and records every intermediate value per frame. |
| [`sim.py`](visualization/sim.py) | The simulated world: a closed track with tapes and box obstacles, a camera, a transcription of the Teensy command path (constants read from `main.cpp`), and a differential-drive robot. `run_closed_loop()` connects them to `main.py`. |
| [`make_figures.py`](visualization/make_figures.py) | Builds `pipeline.png` (real frame) and `perspective.png` (simulated raw frame). |
| [`make_demo_gif.py`](visualization/make_demo_gif.py) | Builds `algorithm_demo.gif` (one closed-loop lap). |

Regenerate everything from the repository root (Python 3 with NumPy and Pillow; no OpenMV hardware):

```bash
python3 docs/visualization/make_figures.py && python3 docs/visualization/make_demo_gif.py
```

To try your own changes, edit `openmv/main.py` and rerun. For other frames, call `openmv_emu.run_main(lambda i: my_rgb_array, 1, overrides={...})` and inspect the returned records.

**The simulated world.**

- **Camera.** The shipped corners describe a pinhole camera with a focal length of about 128 px (about a 64 degree horizontal field of view, close to the OpenMV H7's stock lens), about 83 units above the floor and tilted about 45 degrees down. One unit is one corrected-image pixel. The simulator renders raw frames through that camera, ray-casting boxes in 3D, and `main.py`'s own `rotation_corr` turns them back into a top-down view.
- **Track.** A closed lap, driven anticlockwise: two 180 degree U-turns with a centre radius of 310 units and two right-left chicanes of 60 degree corners with a radius of 220 units. Tape centres are 144 units apart and tapes are 6 units wide. Three 40 x 40 x 50 unit boxes stand on the straights, two near the left tape and one near the right. The floor, tape and box colours sit inside the shipped thresholds.
- **Robot.** 20 camera frames per second, 50 Teensy `loop()` passes per frame, a top wheel speed of 9 units per frame, a 14-unit wheel base, and a first-order motor lag (half the gap closed per frame). The kill switch is on throughout.
- **GIF.** One full lap of 771 `main.py` frames (38.55 s at 20 fps), from a start line 250 units into the course back to the same line, so the GIF loops lap to lap. It shows every second frame at 2.5x real time, so the lap plays in 15.4 s. The map marks the robot, the ground area of the corrected camera frame and every lane point projected back onto the floor.
- **Emulation details.** Nearest-neighbour warp, 4-connected blobs, and OpenMV's documented threshold, morphology and merge rules.

Because the controller is the real `main.py`, the GIF shows exactly what it does on this track: driving straight inside the deadband, steering through the chicanes and U-turns, and passing each box on the open side.

## Design notes

- **Kill switch.** The Teensy drives while the RC receiver pulse is 2 ms wide. Set your transmitter's switch channel so "on" outputs a 2 ms pulse and "off" a 1 ms pulse.
- **Thresholds.** You calibrate the colour thresholds at each venue ([README: Calibration](../README.md#calibration)).
- **Bench mode.** `main.py` ships with `TESTING = True` for bench work. Set `TESTING = False` to drive.
- **UART.** Every frame is one fixed two-byte pair, left then right, each speed sent as `speed + 100`.
