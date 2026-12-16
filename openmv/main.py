# CHOMPER - OpenMV H7 lane follower for the Droid Racing Challenge (DRC) 2024.
#
# Copyright 2024 Kushagra Javeri
# SPDX-License-Identifier: Apache-2.0
#
# Every frame this script:
#   1. Perspective-corrects the QQVGA image into a top-down view.
#   2. Thresholds blue (right lane), yellow (left lane) and purple (obstacle).
#   3. Samples the lane masks on a grid of small ROIs; each hit is a lane point.
#   4. Sums one vector per lane point into a steering vector.
#   5. Runs a PID on the heading error and mixes it into left/right speeds.
#   6. Sends both speeds (-100..100, offset by +100) to the Teensy over UART.
#
# See README.md for the full description, the UART protocol and calibration.

import sensor, math
from pyb import UART

# =============================================================================
# CONFIGURATION: everything you are expected to tune lives here.
# =============================================================================

# Bench mode. When True the script skips the Teensy handshake, never sends
# motor commands, draws detections into the frame buffer and prints debug
# values. Set to False on the robot.
TESTING = True

# --- Camera ------------------------------------------------------------------
# Auto exposure runs for 2 s at boot, then is locked at (value * this scale).
EXPOSURE_TIME_SCALE = 1.0

# Perspective correction: the four corners (top-left, top-right, bottom-right,
# bottom-left) of the region in the raw 160x120 frame that gets stretched to
# fill the whole output frame. They depend on camera height and tilt, so
# re-measure them with calibrate.py whenever the camera mount changes.
PERSPECTIVE_CORNERS = [(32, 4), (128, 4), (160, 51), (0, 51)]

# Where the robot sits in the corrected image. Lane vectors are measured from
# this point.
POSITION = (80, 100)

# --- Colour thresholds (LAB: L_min, L_max, A_min, A_max, B_min, B_max) -------
# EXAMPLE VALUES ONLY. They were tuned for one venue's lighting and will not
# work out of the box on your track. Recalibrate them with the OpenMV IDE
# Threshold Editor (see README.md).
BLUE_THRESHOLD = [(24, 100, -27, 8, -64, -15)]     # right lane line
YELLOW_THRESHOLD = [(65, 96, -14, 54, 11, 77)]     # left lane line
OBSTACLE_THRESHOLD = [(0, 30, 3, 68, -22, 5)]      # purple obstacles

# --- Blob detection ----------------------------------------------------------
MASK_CLOSE_SIZE = 2           # dilate then erode each mask by this many px
GRID_OVERLAP = 2              # extra px on each 20x20 sampling cell
# Minimum blob size inside a sampling cell / the obstacle ROI. CHOMPER raced
# with the OpenMV default of 10. If you get false detections, try raising them
# (around 140 for lanes and 600 for obstacles is a reasonable start).
LANE_BLOB_MIN_PIXELS = 10
OBSTACLE_BLOB_MIN_PIXELS = 10
OBSTACLE_ROI = (10, 20, 150, 80)   # (x, y, w, h) searched for obstacles

# --- Steering vector ---------------------------------------------------------
# Each lane point contributes a vector perpendicular to the line from POSITION
# to the point, weighted by distance. The distance is clamped to
# [VECTOR_NEAR_CLAMP, VECTOR_FAR_CLAMP] and divided by VECTOR_DIST_SCALE.
VECTOR_NEAR_CLAMP = math.sqrt(500)
VECTOR_FAR_CLAMP = 80.0
VECTOR_DIST_SCALE = 200
MIN_VECTOR_MAG = 2            # steering vector magnitude is clamped to
MAX_VECTOR_MAG = 11           # [MIN, MAX] and used to scale forward speed

# --- PID (runs once per frame, so dt = 1 frame) ------------------------------
KP = 40
KI = 0
KD = 1
MAX_INTEGRAL = 10             # upper bound on the integral term

# --- Speeds (motor command units, -100..100) ---------------------------------
MAX_SPEED = 85                # forward speed when the steering vector is strongest
MIN_SPEED = 40                # forward speed when the steering vector is weakest
STRAIGHT_SPEED_FRACTION = 0.7 # inside the heading deadband, go at least this * MAX_SPEED
PURE_TURN_SPEED = 25          # wheel speed for an on-the-spot turn
FALLBACK_SPEED = 65           # straight-ahead speed when no lane is visible

# --- Heading ------------------------------------------------------------------
HEADING_DEADBAND = math.radians(5)    # below this, drive straight and reset PID
SPIN_TURN_ANGLE = math.radians(85)    # at or above this, turn on the spot
BACKWARD_TURN_ANGLE = math.radians(50)  # see the steering-vector section below

# --- Obstacles ----------------------------------------------------------------
# An obstacle is added to one lane's point list several times, which pushes the
# steering vector away from it.
OBSTACLE_BASE_WEIGHT = 3          # copies added for a normal-sized obstacle
OBSTACLE_WEIGHT_AREA = 3000       # above this blob area the weight grows by 1...
OBSTACLE_WEIGHT_AREA_STEP = 200   # ...for every this many extra px of area
OBSTACLE_LANE_FRACTION = 0.6      # only compare against lane points in this fraction of the width
OBSTACLE_LANE_DISTANCE = 70       # average x distance (px) that decides the side

# --- UART link to the Teensy -------------------------------------------------
UART_BUS = 3
UART_BAUD = 9600
HANDSHAKE_BYTE = 1            # sent once at boot
START_CHAR = ord('1')         # Teensy sends this when the wireless switch enables driving
SPEED_OFFSET = 100            # speed -100..100 is sent as one byte 0..200

# =============================================================================
# SETUP
# =============================================================================

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)        # 160x120
WIDTH = sensor.width()
HEIGHT = sensor.height()
sensor.skip_frames(time=2000)             # let auto gain/exposure settle
sensor.set_auto_gain(False)               # must be off for colour tracking
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(
    False, exposure_us=int(sensor.get_exposure_us() * EXPOSURE_TIME_SCALE)
)

uart = UART(UART_BUS, UART_BAUD, timeout_char=1000)

# Handshake: announce ourselves, then (on the robot) block until the Teensy
# answers. Driving stays disabled until the Teensy sends START_CHAR.
uart.writechar(HANDSHAKE_BYTE)
speaking = True    # True while we are allowed to drive
if not TESTING:
    print("Waiting for Teensy handshake...")
    while uart.any() == 0:
        pass
    speaking = False
    print("Handshake received:", uart.readchar())

# Sampling grid, in corrected-image coordinates. Cells start every 20 px and
# are CELL = 22 px wide, so neighbours overlap by GRID_OVERLAP px. Each cell is
# searched for its largest blob, whose centroid becomes one lane point.
#   common_rects: 8 x 4 cells, x 0..160, y 0..82: full-width band across the
#                 top (far) part of the view, searched for both lanes because
#                 in a bend either tape can sweep across the whole width.
#   left_rects:   3 x 2 cells, x 0..62, y 80..122: bottom-left corner,
#                 searched for the yellow (left) lane only.
#   right_rects:  3 x 2 cells, x 100..162, y 80..122: bottom-right corner,
#                 searched for the blue (right) lane only.
# The bottom-centre window around POSITION is not searched.
CELL = 20 + GRID_OVERLAP
common_rects = []
left_rects = []
right_rects = []
for i in range(0, WIDTH - 10, 20):
    for j in range(0, 70, 20):
        common_rects.append((i, j, CELL, CELL))
for i in range(0, 50, 20):
    for j in range(80, HEIGHT - 10, 20):
        left_rects.append((i, j, CELL, CELL))
        right_rects.append((i + 100, j, CELL, CELL))

right_search = common_rects + right_rects
left_search = common_rects + left_rects
all_rects = common_rects + right_rects + left_rects

# Which lane the obstacle was assigned to on the previous frame.
OBSTACLE_NONE = 0
OBSTACLE_LEFT = 1
OBSTACLE_RIGHT = 2

MASK_WHITE = [(90, 100)]      # matches white pixels in a binarised mask


def get_vector(points, left_lane=False):
    """Sum of one steering term per lane point, in image coordinates
    (x right, y down).

    Each term is the offset (x, y) from POSITION to the point, rotated 90
    degrees: (-y, x) for the left lane and (y, -x) for the right lane. A tape
    running alongside the robot on its own side therefore yields a forward
    term, and a tape crossing in front pushes the robot away from it.

    The rotated offset is divided by
        dist = |offset| * clamp(|offset|, NEAR, FAR) / VECTOR_DIST_SCALE,
    so each term has length VECTOR_DIST_SCALE / clamp(|offset|): about 8.9 for
    points closer than VECTOR_NEAR_CLAMP, 2.5 beyond VECTOR_FAR_CLAMP. Nearer
    points pull harder."""
    totx = 0
    toty = 0
    for point in points:
        x = point[0] - POSITION[0]
        y = point[1] - POSITION[1]
        actual_dist = math.sqrt(x**2 + y**2)
        dist = actual_dist * (
            min(VECTOR_FAR_CLAMP, max(actual_dist, VECTOR_NEAR_CLAMP)) / VECTOR_DIST_SCALE
        )
        if left_lane:
            x, y = -y, x
        else:
            x, y = y, -x
        totx += x / dist
        toty += y / dist
    return (totx, toty)


def get_blob(img, roi, pixels):
    """Largest white blob in roi, or None."""
    blobs = img.find_blobs(MASK_WHITE, merge=True, margin=1,
                           pixels_threshold=pixels, roi=roi)
    blobs.sort(key=lambda b: b.pixels())
    if len(blobs) != 0:
        return blobs[-1]
    return None


# Binary mask of one colour. Dilate then erode (a morphological "close") fills
# small gaps and holes in the tape so each cell sees one solid blob.
def make_mask(img, threshold):
    mask = img.binary(threshold, copy=True)
    mask.dilate(MASK_CLOSE_SIZE)
    mask.erode(MASK_CLOSE_SIZE)
    return mask


# =============================================================================
# MAIN LOOP
# =============================================================================

integral = 0
prev_error = 0
detected = OBSTACLE_NONE

while True:
    # --- Start/stop from the Teensy (wireless switch) ------------------------
    if not TESTING and uart.any() != 0:
        if uart.readchar() == START_CHAR:
            speaking = True
            integral = 0
            prev_error = 0
        else:
            speaking = False

    if not speaking:
        integral = 0
        prev_error = 0
        continue

    # --- Vision --------------------------------------------------------------
    # Warp to a top-down view, threshold each colour into its own binary mask,
    # then sample the lane masks cell by cell (see the sampling grid above).
    img = sensor.snapshot().rotation_corr(corners=PERSPECTIVE_CORNERS)
    if TESTING:
        img.draw_cross(POSITION[0], POSITION[1], size=3)

    right_mask = make_mask(img, BLUE_THRESHOLD)
    left_mask = make_mask(img, YELLOW_THRESHOLD)
    obstacle_mask = make_mask(img, OBSTACLE_THRESHOLD)
    right_points = []
    left_points = []
    obstacle_blob = get_blob(obstacle_mask, OBSTACLE_ROI, OBSTACLE_BLOB_MIN_PIXELS)

    for r in right_search:
        blob = get_blob(right_mask, r, LANE_BLOB_MIN_PIXELS)
        if blob is None:
            continue
        right_points.append((blob.cx(), blob.cy()))
        if TESTING:
            img.draw_rectangle(blob.rect(), color=(0, 0, 255))
            img.draw_cross(blob.cx(), blob.cy(), color=(0, 0, 255))
    for r in left_search:
        blob = get_blob(left_mask, r, LANE_BLOB_MIN_PIXELS)
        if blob is None:
            continue
        left_points.append((blob.cx(), blob.cy()))
        if TESTING:
            img.draw_rectangle(blob.rect(), color=(255, 255, 0))
            img.draw_cross(blob.cx(), blob.cy(), color=(255, 255, 0))

    # --- Obstacle handling ---------------------------------------------------
    # Decide which lane the obstacle belongs to, then add it to that lane's
    # points with a weight that grows with its size. The robot then steers
    # around it as if it were part of that boundary: added to the left lane
    # it is passed on the right, added to the right lane it is passed on the
    # left (the default when the lane counts are equal).
    # Note: the average distances below divide by the number of ALL points in
    # that lane, including those outside OBSTACLE_LANE_FRACTION that were not
    # summed.
    if obstacle_blob is not None:
        area = obstacle_blob.area()
        if area > OBSTACLE_WEIGHT_AREA:
            obstacle_weight = OBSTACLE_BASE_WEIGHT + \
                (area - OBSTACLE_WEIGHT_AREA) // OBSTACLE_WEIGHT_AREA_STEP
        else:
            obstacle_weight = OBSTACLE_BASE_WEIGHT

        add_left = False
        if len(left_points) > len(right_points):
            # Mostly seeing the left lane: if the obstacle is close to it,
            # treat it as part of the left boundary.
            left_dist = 0
            for p in left_points:
                if p[0] < OBSTACLE_LANE_FRACTION * WIDTH:
                    left_dist += abs(obstacle_blob.cx() - p[0])
            left_dist /= len(left_points)
            if left_dist < OBSTACLE_LANE_DISTANCE:
                add_left = True
            if TESTING:
                print("obstacle-left lane dist:", left_dist)
        elif len(left_points) < len(right_points):
            # Mostly seeing the right lane: if the obstacle is far from it,
            # treat it as part of the left boundary.
            right_dist = 0
            for p in right_points:
                if p[0] > (1 - OBSTACLE_LANE_FRACTION) * WIDTH:
                    right_dist += abs(obstacle_blob.cx() - p[0])
            right_dist /= len(right_points)
            if TESTING:
                print("obstacle-right lane dist:", right_dist)
            if right_dist > OBSTACLE_LANE_DISTANCE:
                add_left = True

        if len(left_points) + len(right_points) == 0 and detected == OBSTACLE_NONE:
            # No lane context and nothing tracked last frame: ignore it.
            pass
        elif add_left:
            detected = OBSTACLE_LEFT
            for _ in range(obstacle_weight):
                left_points.append((obstacle_blob.cx(), obstacle_blob.cy()))
            if TESTING:
                img.draw_rectangle(obstacle_blob.rect(), color=(255, 255, 0))
                img.draw_cross(obstacle_blob.cx(), obstacle_blob.cy(), color=(255, 255, 0))
        else:
            detected = OBSTACLE_RIGHT
            for _ in range(obstacle_weight):
                right_points.append((obstacle_blob.cx(), obstacle_blob.cy()))
            if TESTING:
                img.draw_rectangle(obstacle_blob.rect(), color=(0, 0, 255))
                img.draw_cross(obstacle_blob.cx(), obstacle_blob.cy(), color=(0, 0, 255))
    else:
        detected = OBSTACLE_NONE

    # Sampling grid overlay. It is drawn before the whole-frame blob count
    # below, which is how CHOMPER was tuned, so it is not gated on TESTING.
    for r in all_rects:
        img.draw_rectangle(r, color=(0, 255, 0))

    # Whole-frame lane blob counts, used only when no grid cell sees a lane.
    # They threshold the colour image directly (no dilate/erode), with the
    # find_blobs defaults, after the grid lines above were drawn into it.
    point_count = len(left_points) + len(right_points)
    right_overall = len(img.find_blobs(BLUE_THRESHOLD, merge=True))
    left_overall = len(img.find_blobs(YELLOW_THRESHOLD, merge=True))

    # --- Steering vector -----------------------------------------------------
    # angle is the heading error: 0 = straight ahead, +pi/2 = hard left
    # (positive PID output speeds up the right wheel).
    angle = math.pi / 2
    mod = MIN_VECTOR_MAG
    if point_count != 0:
        left_x, left_y = get_vector(left_points, left_lane=True)
        right_x, right_y = get_vector(right_points, left_lane=False)
        # Mean term, re-expressed in robot axes: image y points down and
        # image x points right, so final_x = forward and final_y = left.
        final_x = -1 * (left_y + right_y) / point_count
        final_y = -1 * (left_x + right_x) / point_count

        if TESTING:
            img.draw_arrow(POSITION[0], POSITION[1],
                           POSITION[0] + int(-final_y * 10),
                           POSITION[1] + int(-final_x * 10),
                           color=(255, 0, 0), size=10, thickness=1)
        if final_x != 0:
            angle = math.atan(final_y / final_x)
        if final_x <= 0:
            # Vector points backwards: turn hard. For steep angles, turn away
            # from the lane we see more of; otherwise follow the vector's side.
            if abs(angle) > BACKWARD_TURN_ANGLE:
                if len(left_points) > len(right_points):
                    angle = -math.pi / 2
                else:
                    angle = math.pi / 2
            elif final_y > 0:
                angle = math.pi / 2
            else:
                angle = -math.pi / 2
        mod = math.sqrt(final_x**2 + final_y**2)

    # --- Control -------------------------------------------------------------
    # Forward speed grows with the steering vector's length: many near,
    # agreeing lane points give a long vector, far or conflicting points a
    # short one. Every get_vector() term is at most about 8.9 long, so their
    # mean stays below MAX_VECTOR_MAG and base_speed below MAX_SPEED.
    mod = min(MAX_VECTOR_MAG, max(MIN_VECTOR_MAG, mod))
    base_speed = MIN_SPEED + mod / MAX_VECTOR_MAG * (MAX_SPEED - MIN_SPEED)

    if abs(angle) < HEADING_DEADBAND:
        # Close enough to straight: drive straight and reset the PID.
        integral = 0
        prev_error = 0
        left_val = max(base_speed, STRAIGHT_SPEED_FRACTION * MAX_SPEED)
        right_val = max(base_speed, STRAIGHT_SPEED_FRACTION * MAX_SPEED)
    elif point_count != 0:
        error = math.sin(angle)
        integral += error
        integral = min(MAX_INTEGRAL, integral)   # upper bound only (KI = 0 as shipped)
        pid = KP * error + KD * (error - prev_error) + KI * integral
        prev_error = error
        if TESTING:
            print("error:", error, "pid:", pid)
        if abs(angle) >= SPIN_TURN_ANGLE:
            # Very large heading error (including every backwards vector,
            # which was saturated to +/-90 degrees above): turn on the spot.
            # The PID state above is still updated.
            if angle > 0:
                left_val = -PURE_TURN_SPEED
                right_val = PURE_TURN_SPEED
            else:
                left_val = PURE_TURN_SPEED
                right_val = -PURE_TURN_SPEED
        else:
            left_val = base_speed - pid
            right_val = base_speed + pid
    else:
        # No lane points in the grid: spin on the spot away from the boundary
        # with more blobs anywhere in the frame (mostly yellow = left
        # boundary -> turn right, mostly blue -> turn left), or drive straight
        # if it is a tie (including when nothing is visible at all).
        integral = 0
        prev_error = 0
        if left_overall > right_overall:
            left_val = PURE_TURN_SPEED
            right_val = -PURE_TURN_SPEED
        elif left_overall < right_overall:
            left_val = -PURE_TURN_SPEED
            right_val = PURE_TURN_SPEED
        else:
            left_val = FALLBACK_SPEED
            right_val = FALLBACK_SPEED

    left_val = max(-100, min(left_val, 100))
    right_val = max(-100, min(right_val, 100))

    if TESTING:
        print("left:", left_val, "right:", right_val)
    else:
        uart.writechar(int(left_val + SPEED_OFFSET))
        uart.writechar(int(right_val + SPEED_OFFSET))
