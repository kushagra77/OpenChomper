# CHOMPER - OpenMV calibration helper.
#
# Copyright 2024 Kushagra Javeri
# SPDX-License-Identifier: Apache-2.0
#
# Run this from the OpenMV IDE (not saved to the camera as main.py) to check
# the perspective correction and a colour threshold before racing. It splits
# the view into a left and a right half, finds blobs in each, draws them, and
# prints a running count of frames where fewer than two blobs were found
# (i.e. a lane line was lost) plus the frame rate.
#
# Typical workflow (see README.md):
#   1. USE_PERSPECTIVE = False: view the raw frame and pick the four corners
#      of the track region you want to see top-down.
#   2. USE_PERSPECTIVE = True: check the corrected view looks rectangular and
#      copy PERSPECTIVE_CORNERS into main.py.
#   3. Tune a threshold in the OpenMV IDE Threshold Editor, paste it into
#      THRESHOLD, and check that both lines are found reliably.

import sensor, time

# =============================================================================
# CONFIGURATION
# =============================================================================

# Apply the same perspective correction as main.py. Keep these corners in sync
# with PERSPECTIVE_CORNERS in main.py.
USE_PERSPECTIVE = True
PERSPECTIVE_CORNERS = [(32, 4), (128, 4), (160, 51), (0, 51)]

# Binarise the image with THRESHOLD before looking for blobs. When False, the
# script instead looks for bright regions (L = 90..100) in the raw image.
BINARIZE = True
THRESHOLD = [(24, 100, -27, 8, -64, -15)]   # LAB threshold under test (example: blue)

# Minimum blob size (pixels) in the left and right halves.
LEFT_MIN_PIXELS = 40
RIGHT_MIN_PIXELS = 50

# =============================================================================

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)        # 160x120, same as main.py
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_auto_exposure(False)

clock = time.clock()

LEFT_ROI = (0, 0, 80, 120)     # left half of the view: expect the yellow line
RIGHT_ROI = (80, 0, 80, 120)   # right half of the view: expect the blue line
WHITE = [(90, 100)]            # L range only: white pixels of the binarised
                               # image, or bright regions when BINARIZE is False
missed_frames = 0              # frames where fewer than two blobs were found

while True:
    clock.tick()

    img = sensor.snapshot()
    if USE_PERSPECTIVE:
        img.rotation_corr(corners=PERSPECTIVE_CORNERS)
    if BINARIZE:
        img.binary(THRESHOLD)

    blobs = img.find_blobs(WHITE, merge=True, margin=10,
                           pixels_threshold=LEFT_MIN_PIXELS, roi=LEFT_ROI)
    blobs.extend(img.find_blobs(WHITE, merge=True, margin=10,
                                pixels_threshold=RIGHT_MIN_PIXELS, roi=RIGHT_ROI))

    for b in blobs:
        img.draw_rectangle(b.rect(), color=(255, 0, 0))
        img.draw_cross(b.cx(), b.cy(), color=(255, 0, 0), size=1)
    if len(blobs) < 2:
        missed_frames += 1
        print("frames with a missing line:", missed_frames)
    img.draw_rectangle(LEFT_ROI, color=(0, 255, 0))
    img.draw_rectangle(RIGHT_ROI, color=(0, 255, 0))
    print("fps:", clock.fps())
