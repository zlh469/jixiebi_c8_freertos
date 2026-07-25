# ganju.py - OpenMV citrus detector for jixiebi_c8_freertos.
#
# STM32 UART protocol:
#   $ORANGE,found,dx,dy,dist_mm,conf,w,h\n
#
# detected example:
#   $ORANGE,1,-18,7,230,82,92,88
#
# not detected:
#   $ORANGE,0,0,0,0,0,0,0

import sensor
import time
from pyb import UART, LED

UART_ID = 3
UART_BAUD = 115200

FRAME_W = 320
FRAME_H = 240
FRAME_CX = FRAME_W // 2
FRAME_CY = FRAME_H // 2

# LAB thresholds for orange/yellow-orange citrus. Tune these with OpenMV IDE
# Threshold Editor under your actual light if detection is unstable.
ORANGE_THRESHOLDS = [
    (20, 95, 5, 70, 18, 90),
    (35, 100, -5, 55, 35, 100),
    (10, 80, 18, 80, 10, 70),
]

FRUIT_DIAMETER_MM = 70

# Calibrate with:
#   focal = fruit_pixel_diameter * known_distance_mm / real_fruit_diameter_mm
FOCAL_LENGTH_PX = 520

MIN_PIXELS = 220
MIN_AREA = 220
MIN_DENSITY = 0.28
MIN_ROUNDNESS = 0.48
SEND_PERIOD_MS = 70
LOST_SEND_PERIOD_MS = 160
LOST_HOLD_MS = 450


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def setup_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=2000)

    # These defaults are more tolerant outdoors/indoors than hard-locking all
    # camera controls. If thresholding jumps too much, set them False manually.
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    sensor.set_auto_exposure(True)


def blob_score(blob):
    w = blob.w()
    h = blob.h()
    if w <= 0 or h <= 0:
        return 0

    aspect = min(w, h) / max(w, h)
    density = blob.density()
    if aspect < MIN_ROUNDNESS or density < MIN_DENSITY:
        return 0

    center_dx = abs(blob.cx() - FRAME_CX)
    center_dy = abs(blob.cy() - FRAME_CY)
    center_score = max(0, 30 - ((center_dx + center_dy) // 8))
    area_score = min(blob.pixels() // 35, 55)
    shape_score = int(aspect * 25) + int(density * 20)
    return clamp(area_score + shape_score + center_score, 0, 99)


def estimate_distance_mm(blob):
    fruit_px = (blob.w() + blob.h()) / 2
    if fruit_px <= 1:
        return 0
    return int((FRUIT_DIAMETER_MM * FOCAL_LENGTH_PX) / fruit_px)


def find_best_orange(img):
    blobs = img.find_blobs(
        ORANGE_THRESHOLDS,
        pixels_threshold=MIN_PIXELS,
        area_threshold=MIN_AREA,
        merge=True,
        margin=10,
    )

    best = None
    best_score = 0
    for blob in blobs:
        score = blob_score(blob)
        if score > best_score:
            best = blob
            best_score = score

    return best, best_score


def send_target(uart, found, dx=0, dy=0, dist=0, conf=0, w=0, h=0):
    uart.write("$ORANGE,%d,%d,%d,%d,%d,%d,%d\n" %
               (found, dx, dy, dist, conf, w, h))


setup_camera()
uart = UART(UART_ID, UART_BAUD, timeout_char=1000)
led = LED(2)
clock = time.clock()
last_send = time.ticks_ms()
last_good = {
    "valid": False,
    "dx": 0,
    "dy": 0,
    "dist": 0,
    "conf": 0,
    "w": 0,
    "h": 0,
    "ms": 0,
}

while True:
    clock.tick()
    img = sensor.snapshot()
    blob, conf = find_best_orange(img)
    now = time.ticks_ms()

    if blob:
        cx = blob.cx()
        cy = blob.cy()
        dx = cx - FRAME_CX
        dy = cy - FRAME_CY
        dist = estimate_distance_mm(blob)

        last_good["valid"] = True
        last_good["dx"] = dx
        last_good["dy"] = dy
        last_good["dist"] = dist
        last_good["conf"] = conf
        last_good["w"] = blob.w()
        last_good["h"] = blob.h()
        last_good["ms"] = now

        img.draw_rectangle(blob.rect(), color=(255, 0, 0))
        img.draw_cross(cx, cy, color=(0, 255, 0))
        img.draw_cross(FRAME_CX, FRAME_CY, color=(255, 255, 255))
        img.draw_string(2, 2, "ORANGE D:%d C:%d" % (dist, conf),
                        color=(255, 255, 255))

        led.on()
        if time.ticks_diff(now, last_send) >= SEND_PERIOD_MS:
            send_target(uart, 1, dx, dy, dist, conf, blob.w(), blob.h())
            last_send = now
    else:
        if last_good["valid"] and time.ticks_diff(now, last_good["ms"]) <= LOST_HOLD_MS:
            img.draw_rectangle(
                (FRAME_CX + last_good["dx"] - last_good["w"] // 2,
                 FRAME_CY + last_good["dy"] - last_good["h"] // 2,
                 last_good["w"],
                 last_good["h"]),
                color=(255, 0, 0)
            )
            img.draw_cross(FRAME_CX + last_good["dx"], FRAME_CY + last_good["dy"], color=(0, 255, 0))
            img.draw_cross(FRAME_CX, FRAME_CY, color=(255, 255, 255))
            img.draw_string(2, 2, "ORANGE HOLD D:%d C:%d" % (last_good["dist"], last_good["conf"]),
                            color=(255, 255, 255))

            led.on()
            if time.ticks_diff(now, last_send) >= SEND_PERIOD_MS:
                send_target(uart, 1, last_good["dx"], last_good["dy"],
                            last_good["dist"], last_good["conf"], last_good["w"], last_good["h"])
                last_send = now
        else:
            img.draw_cross(FRAME_CX, FRAME_CY, color=(255, 255, 255))
            img.draw_string(2, 2, "NO ORANGE", color=(255, 255, 255))

            led.off()
            if time.ticks_diff(now, last_send) >= LOST_SEND_PERIOD_MS:
                send_target(uart, 0, 0, 0, 0, 0, 0, 0)
                last_send = now
