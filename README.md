# OpenChomper

OpenChomper is the open-source firmware for **CHOMPER**, my camera-guided racing droid for the **Droid Racing Challenge (DRC) 2024**, a university competition run by UNSW and QUT. CHOMPER follows a track bounded by a yellow line on the left and a blue line on the right, and steers around purple obstacles.

I kept the robot simple. An OpenMV H7 camera does all of the vision and high-level control, and a Teensy 4.0 handles motor output and safety. There is no single-board computer, no ROS and no map: every frame becomes a pair of wheel speeds.

<p align="center">
  <img src="docs/assets/algorithm_demo.gif" width="480"
       alt="Algorithm simulation: openmv/main.py driving a simulated robot around a closed track with a pale yellow left tape, a blue right tape, a hairpin U-turn and three purple boxes. The corrected camera view shows the sampling grid, detected lane points and the red steering vector. Below are a lap map, the left and right wheel commands and the heading error.">
  <br>
  <em>The exact code from <code>openmv/main.py</code> driving a simulated track.</em>
</p>

For a step-by-step explanation of the algorithm, with figures and diagrams, see **[docs/ALGORITHM.md](docs/ALGORITHM.md)**.

## Purpose

I wrote this repository as a compact, readable reference for anyone starting out in DRC or a similar line-following race. It shows you how to:

- turn colour blob tracking on a perspective-corrected image into a steering command,
- close the loop with a simple PID on heading error,
- split vision and motor control across two microcontrollers with a tiny UART protocol,
- add a wireless kill switch using a spare RC receiver channel.

## System Architecture

```
 +------------------+   UART 9600 8N1    +------------------+  servo PWM   +--------------------+     +-------------+
 |   OpenMV H7      |  left, right bytes |   Teensy 4.0     |  pins 6, 7   | Dual motor driver  | --> | 2x N20 DC   |
 |  vision + PID    | -----------------> |  motor control   | -----------> | (RC PWM input)     |     | motors      |
 |  (openmv/)       | <----------------- |  + kill switch   |              +--------------------+     +-------------+
 +------------------+  handshake/start   |  (teensy/)       |
                                         +------------------+
                                                  ^ PWM, pin 5
                                         +------------------+
                                         | RC receiver      |  <-- hobby transmitter switch
                                         | (1 channel)      |      (wireless enable / kill)
                                         +------------------+
```

| Block | Hardware | Responsibility | Code |
| --- | --- | --- | --- |
| Vision and control | OpenMV Cam H7 | Lane and obstacle detection, steering vector, PID, wheel speeds | [`openmv/main.py`](openmv/main.py) |
| Motor control and safety | Teensy 4.0 | UART receive, kill switch, deadband, slew limiting, smoothing, PWM out | [`teensy/src/main.cpp`](teensy/src/main.cpp) |
| Actuation | Dual motor driver + 2x N20 motors | Differential drive | - |
| Wireless enable | Hobby RC receiver channel | Enables or kills the motors | - |

## Hardware

- **Camera / main controller:** OpenMV Cam H7.
- **Motor controller:** Teensy 4.0.
- **Motor driver:** a dual brushed motor driver that takes RC servo-style PWM inputs (1000-2000 us, about 1500 us is stop).
- **Motors:** 2x N20 micro gear motors (differential drive).
- **Kill switch:** a hobby RC transmitter and receiver. One receiver channel connects to the Teensy.
- Battery, regulator and chassis of your choice.

> [!NOTE]
> The CHOMPER chassis CAD is not part of this repository. Any small differential-drive chassis with a forward-facing, downward-tilted camera works. You set the perspective corners for your own camera mount (see [Calibration](#calibration)).

### Wiring

| From | To | Notes |
| --- | --- | --- |
| OpenMV P4 (UART3 TX) | Teensy pin 0 (RX1) | Camera to Teensy commands |
| OpenMV P5 (UART3 RX) | Teensy pin 1 (TX1) | Handshake and start signal |
| OpenMV GND | Teensy GND | Common ground is required |
| Teensy pin 6 | Motor driver channel for the **left** wheel | `LEFT_MOTOR_PIN` |
| Teensy pin 7 | Motor driver channel for the **right** wheel | `RIGHT_MOTOR_PIN` |
| RC receiver signal | Teensy pin 5 | `KILL_SWITCH_PIN` |

> [!IMPORTANT]
> Teensy 4.0 I/O is **3.3 V only and not 5 V tolerant**. Most RC receivers output a 3.3 V signal even when powered from 5 V; confirm yours before connecting it, and use a level shifter or divider if it outputs 5 V.

If your motors are swapped or spin the wrong way, leave the wiring and the control code alone and set the motor configuration flags described in [Motor direction](#3-motor-direction).

## How the Vision Pipeline Works

All of this runs on the OpenMV in [`openmv/main.py`](openmv/main.py), once per frame, at QQVGA resolution (160x120). [docs/ALGORITHM.md](docs/ALGORITHM.md) covers each step in more depth.

![The vision pipeline on a real CHOMPER frame](docs/assets/pipeline.png)

*`openmv/main.py` processing a real frame from CHOMPER's camera: (a) the frame, (b) the colour masks, (c) the sampling grid and the blob each cell finds, (d) the lane points and the red steering vector, (e) the wheel commands it computes. I saved the frame from the OpenMV IDE after the perspective warp, so for this figure `rotation_corr` is set to the identity. [docs/ALGORITHM.md](docs/ALGORITHM.md#3-perspective-correction) shows the warp itself.*

1. **Perspective correction.** `rotation_corr(corners=PERSPECTIVE_CORNERS)` warps a quadrilateral of the raw frame into a top-down view of the track in front of the robot. The robot's reference point is `POSITION = (80, 100)` in that corrected view.
2. **Colour masks.** I threshold the image in LAB space three times: blue for the right lane, yellow for the left lane and purple for obstacles. A dilate followed by an erode cleans up each mask.
3. **Dual-lane sampling grid.** Instead of fitting lines, I sample the masks on a grid of 20x20 px cells, each 2 px larger so neighbouring cells overlap:
   - a full-width band across the top (far) part of the view is searched for **both** colours,
   - cells in the bottom-left corner are searched for **yellow** only,
   - cells in the bottom-right corner are searched for **blue** only.

   The centroid of the largest blob in each cell becomes a lane point. This keeps the result stable when lines are broken, curved or partly out of view.
4. **Obstacles.** I assign the largest purple blob in `OBSTACLE_ROI` to the left or right lane, based on which lane is more visible and how far the obstacle is from it. I then add it to that lane's points several times (`OBSTACLE_BASE_WEIGHT`, plus more for large obstacles), so the robot treats it as part of that boundary and steers around it.
5. **Steering vector.** Each lane point produces a vector: the offset from `POSITION` to the point, rotated 90 degrees (left and right lanes rotate in opposite directions) and divided by a clamped distance term, so nearer points pull harder. This works like a simple potential field. The averaged sum gives a forward component and a lateral component. Their angle is the **heading error**. Their magnitude `mod` (clamped to `[MIN_VECTOR_MAG, MAX_VECTOR_MAG]`) sets the forward speed `MIN_SPEED + mod / MAX_VECTOR_MAG * (MAX_SPEED - MIN_SPEED)`. If the vector points backwards, the heading error saturates at +/-90 degrees.
6. **PID and mixing.** The error `sin(heading)` feeds a PID that runs once per frame:
   - inside `HEADING_DEADBAND` (5 degrees), the robot drives straight at no less than `STRAIGHT_SPEED_FRACTION * MAX_SPEED` and the PID resets,
   - at or beyond `SPIN_TURN_ANGLE` (85 degrees), it turns on the spot at `PURE_TURN_SPEED`,
   - otherwise `left = base - pid` and `right = base + pid`.
7. **Lost lanes.** If no grid cell sees a lane, I count lane blobs across the whole frame. The robot spins on the spot away from the boundary with more blobs (mostly yellow: turn right, mostly blue: turn left), or drives straight at `FALLBACK_SPEED` if the counts are equal.
8. **Output.** I clamp both speeds to -100..100 and send them to the Teensy.

## How the Teensy Firmware Works

[`teensy/src/main.cpp`](teensy/src/main.cpp) is a small Arduino (PlatformIO) program:

- **Handshake.** At boot it waits for the camera's first byte, then replies with `'a'`.
- **Kill switch.** An interrupt on pin 5 measures the RC receiver's pulse width in milliseconds. The robot drives while the pulse is 2 ms (`KILL_SWITCH_RUN_WIDTH_MS`, switch on); any other width, including no signal, stops the motors. When the switch goes from off to on, the Teensy sends `'1'` to the camera, which resets its PID state and starts driving. When the switch turns off, the Teensy discards buffered commands.
- **Command shaping.** Each -100..100 command maps to a PWMServo angle around `SERVO_NEUTRAL`:
  - **Deadband:** commands with `|cmd| <= COMMAND_DEADBAND` (5) become zero.
  - **Minimum command:** smaller non-zero commands rise to `MIN_COMMAND` (20) so the N20s overcome static friction.
  - **Slew limiting:** the output changes by at most `SLEW_LIMIT` (75 degrees of servo angle) per update.
  - **Smoothing:** the new output is averaged with the previous one before it is written.
- **Wiring configuration.** `SWAP_MOTORS`, `LEFT_MOTOR_REVERSED` and `RIGHT_MOTOR_REVERSED` adapt the firmware to your wiring. The control code always calls `setLeft(left)` and `setRight(right)`.

## UART Protocol

9600 baud, 8N1, OpenMV UART3 to Teensy Serial1.

| Direction | Bytes | When | Meaning |
| --- | --- | --- | --- |
| Camera to Teensy | `0x01` | Once at camera boot | Handshake request |
| Teensy to camera | `'a'` (`0x61`) | Once, in reply to the handshake | Handshake acknowledge |
| Teensy to camera | `'1'` (`0x31`) | Each time the kill switch turns on | Start driving and reset PID state |
| Teensy to camera | any other byte | Not sent by the shipped firmware | Camera stops driving |
| Camera to Teensy | `[left, right]` | Every frame while driving | Wheel speeds as `speed + 100`, so 0 = full reverse, 100 = stop, 200 = full forward |

Every frame carries exactly one fixed byte pair: left first, then right. Power both boards together; the camera spends 2 s settling its exposure before it sends the handshake, which gives the Teensy time to boot.

## Repository Layout

```
openmv/
  main.py          # lane following, obstacle handling, PID, UART output
  calibrate.py     # helper for perspective corners and colour thresholds
teensy/
  platformio.ini   # Teensy 4.0, Arduino framework, PWMServo
  src/main.cpp     # motor control, kill switch, UART receive
docs/
  ALGORITHM.md     # step-by-step algorithm walkthrough
  assets/          # figures, demo GIF and a real camera frame
  visualization/   # desktop OpenMV emulator, simulator and figure generators
```

### Desktop emulator and figures

[`docs/visualization/`](docs/visualization/) runs `openmv/main.py` on a PC. It emulates the OpenMV API and provides a simulated track and robot, and it produces every figure and the GIF in these docs. Use it to check a change to `main.py` before you flash it. Regenerate the assets from the repository root (Python 3, NumPy and Pillow):

```bash
python3 docs/visualization/make_figures.py && python3 docs/visualization/make_demo_gif.py
```

[docs/ALGORITHM.md](docs/ALGORITHM.md#desktop-emulator-and-simulation) lists the simulator's camera, track and robot parameters.

## Getting Started

### 1. Flash the Teensy

Install [PlatformIO](https://platformio.org/) (the VS Code extension or the CLI), then:

```bash
cd teensy
pio run -t upload
```

PlatformIO fetches the `PWMServo` library automatically. The USB serial monitor (`pio device monitor`) shows `READY` at boot and `Established connection!` once the camera's handshake arrives. Set `DEBUG_SERIAL = true` to also print every received command.

### 2. Set up the camera

1. Install the [OpenMV IDE](https://openmv.io/pages/download) and connect the OpenMV H7.
2. Open [`openmv/main.py`](openmv/main.py) and run it from the IDE. It ships with `TESTING = True`, the bench mode: it skips the Teensy handshake, sends no motor commands, draws detections into the frame buffer view and prints the error, PID output and wheel speeds.
3. Calibrate the camera (next section).
4. Set `TESTING = False` and save the script to the camera (**Tools > Save open script to OpenMV Cam (as main.py)**) so it runs on power-up.

> [!WARNING]
> With `TESTING = False` the robot drives as soon as the kill switch turns on. Run it first with the wheels off the ground, and confirm that turning the switch off stops the motors.

## Calibration

### 1. Perspective corners

`PERSPECTIVE_CORNERS` in `main.py` sets which part of the raw image is warped to a top-down view, in the order top-left, top-right, bottom-right, bottom-left. The corners follow your camera's height and tilt, so you measure them once per camera mount.

1. Run [`openmv/calibrate.py`](openmv/calibrate.py) with `USE_PERSPECTIVE = False` and `BINARIZE = False`. Place the robot on a straight section of track and read pixel coordinates from the IDE frame buffer. Pick a trapezoid that follows the two lane lines.
2. Set `USE_PERSPECTIVE = True` and enter your corners. In the corrected view the two lines are parallel and vertical.
3. Copy the corners into `PERSPECTIVE_CORNERS` in `main.py`.

### 2. Colour thresholds

Colour thresholds depend on lighting, so you calibrate `BLUE_THRESHOLD`, `YELLOW_THRESHOLD` and `OBSTACLE_THRESHOLD` at each venue. The shipped values are calibrated to CHOMPER's camera.

1. With the camera on the track, open **Tools > Machine Vision > Threshold Editor** in the OpenMV IDE, choose the frame buffer as the source and switch to LAB.
2. Adjust the sliders until only the target colour is white. Do this for blue, yellow and the obstacle colour.
3. Paste each threshold into `THRESHOLD` in `calibrate.py` with `BINARIZE = True`. Move the robot around the track and confirm that both halves of the view find their line; the script prints how many frames lost a line.
4. Copy the final values into `main.py`.

`main.py` locks gain, white balance and exposure after a 2 s settling period at boot. Calibrate under the lighting you race in, and use `EXPOSURE_TIME_SCALE` to darken or brighten the locked exposure.

### 3. Motor direction

With the robot on a stand and `DEBUG_SERIAL = true`, send a gentle forward command to both wheels. For example, run `main.py` with `TESTING = False` on a straight track section, or temporarily send a fixed command.

1. If the **left** command turns the **right** wheel, set `SWAP_MOTORS = true`.
2. If a wheel then spins backwards, set `LEFT_MOTOR_REVERSED` or `RIGHT_MOTOR_REVERSED` to `true` for that wheel.

All three default to `false`. If your motor driver stops at a pulse other than about 1500 us, adjust `SERVO_NEUTRAL`.

## Tuning

All tunables are grouped at the top of each file.

| Parameter | File | Default | Effect |
| --- | --- | --- | --- |
| `KP`, `KI`, `KD` | `main.py` | 40, 0, 1 | PID gains on `sin(heading error)`, per frame. Increase `KP` if the robot drifts wide in corners; lower it if it oscillates on straights. |
| `MAX_INTEGRAL` | `main.py` | 10 | Integral cap (applies when `KI > 0`) |
| `MAX_SPEED`, `MIN_SPEED` | `main.py` | 85, 40 | Forward speed range, scaled by steering-vector strength |
| `STRAIGHT_SPEED_FRACTION` | `main.py` | 0.7 | Minimum speed on straights, as a fraction of `MAX_SPEED` |
| `PURE_TURN_SPEED` | `main.py` | 25 | Wheel speed for on-the-spot turns |
| `FALLBACK_SPEED` | `main.py` | 65 | Speed when no lane is visible |
| `HEADING_DEADBAND`, `SPIN_TURN_ANGLE` | `main.py` | 5 deg, 85 deg | Where the robot switches between straight, PID and spin-turn modes |
| `OBSTACLE_*` | `main.py` | see file | How strongly obstacles push the robot and how they are assigned to a lane |
| `LANE_BLOB_MIN_PIXELS`, `OBSTACLE_BLOB_MIN_PIXELS` | `main.py` | 10, 10 | Raise these to reject small false detections |
| `COMMAND_DEADBAND`, `MIN_COMMAND` | `main.cpp` | 5, 20 | Motor deadband and minimum effective command |
| `SLEW_LIMIT` | `main.cpp` | 75 | Maximum output change per update. Lower it for gentler acceleration. |

Tips:

- Tune with `TESTING = True` first and watch the red steering arrow and the printed PID values in the IDE.
- Start with a lower `MAX_SPEED`, confirm clean laps, then raise it.
- The PID runs once per frame, and the OpenMV runs slower while connected to the IDE, so give your gains a final check on the untethered robot.

## License

Released under the [Apache License 2.0](LICENSE). Copyright 2024 Kushagra Javeri.

## Author's Note

CHOMPER was our entry for DRC 2024, and I, Kushagra Javeri, wrote the firmware. I'm releasing the code to help new teams get a robot moving quickly and to give them a simple baseline to improve on.

If you find this work useful, I would love to know about it! Tag me on any relevant posts or let me know :)

If you have any personal queries, suggestions, or would like to collaborate, feel free to reach out:
* **Email:** [kushagrazaveri@gmail.com](mailto:kushagrazaveri@gmail.com)
* **LinkedIn:** [Kushagra Javeri](https://www.linkedin.com/in/kushagra-javeri-7a273a1b6)
