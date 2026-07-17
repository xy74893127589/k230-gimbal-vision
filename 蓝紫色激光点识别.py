
import time, os, sys

from media.sensor import *
from media.display import *
from media.media import *
from machine import FPIOA
from machine import Pin


sensor_id = 2
sensor = None

# GPIO32 -> relay/laser control, pull up first.
fpioa = FPIOA()
fpioa.set_function(32, FPIOA.GPIO32)
relay_pin = Pin(32, Pin.OUT, pull=Pin.PULL_UP, drive=7)
relay_pin.high()

# Display mode: "VIRT", "LCD", or "HDMI"
DISPLAY_MODE = "LCD"

# Low capture resolution greatly improves blob detection FPS.
IMAGE_WIDTH = 320
IMAGE_HEIGHT = 240
PROCESS_INTERVAL = 2
PRINT_INTERVAL = 20
MAX_LOST_FRAMES = 5

# Camera exposure settings for laser detection.
LASER_EXPOSURE_US = 3000
LASER_GAIN_DB = 0

# LAB thresholds measured on the target setup.
PURPLE_THRESHOLD = [(50, 55, 27, 127, -79, -21)]
OVEREXPOSED_THRESHOLD = [(94, 100, -26, 5, -11, 1)]

# Blob filters.
MIN_PURPLE_AREA = 20
MAX_PURPLE_AREA = 2500
MAX_PURPLE_BOX_SIZE = 36
LASER_ROI_SIZE = 28
MIN_PURPLE_AREA_INIT = 8
MIN_PURPLE_AREA_TRACK = 20
MAX_PURPLE_BOX_SIZE_INIT = 45
MAX_PURPLE_BOX_SIZE_TRACK = 36
LASER_ROI_SIZE_INIT = 40
LASER_ROI_SIZE_TRACK = 28
MIN_HOT_AREA = 2
MAX_HOT_AREA = 350
HOT_BOX_MIN_SIZE = 12

last_purple_center = None
last_laser_roi = None
last_hot_rect = None
last_hot_center = None
last_target_center = None
lost_frames = 0


def blob_value(blob, index, name, default=0):
    try:
        return blob[index]
    except Exception:
        pass

    try:
        value = getattr(blob, name)
        return value() if callable(value) else value
    except Exception:
        return default


def blob_rect(blob):
    x = int(blob_value(blob, 0, "x"))
    y = int(blob_value(blob, 1, "y"))
    w = int(blob_value(blob, 2, "w", 1))
    h = int(blob_value(blob, 3, "h", 1))
    return (x, y, w, h)


def blob_center(blob):
    return (
        int(blob_value(blob, 5, "cx")),
        int(blob_value(blob, 6, "cy")),
    )


def blob_pixels(blob):
    x, y, w, h = blob_rect(blob)
    return int(blob_value(blob, 4, "pixels", w * h))


def distance2(p1, p2):
    dx = p1[0] - p2[0]
    dy = p1[1] - p2[1]
    return dx * dx + dy * dy


def clamp(value, low, high):
    return max(low, min(high, value))


def make_fixed_roi_at_center(center, size, img_width, img_height):
    cx, cy = center
    size = min(size, img_width, img_height)
    x1 = int(clamp(cx - size // 2, 0, img_width - size))
    y1 = int(clamp(cy - size // 2, 0, img_height - size))
    return (x1, y1, size, size)


def select_best_purple_blob(blobs):
    global last_purple_center

    best_blob = None
    best_score = -999999

    for blob in blobs:
        x, y, w, h = blob_rect(blob)
        pixels = blob_pixels(blob)

        if pixels < MIN_PURPLE_AREA or pixels > MAX_PURPLE_AREA:
            continue
        if w <= 0 or h <= 0:
            continue
        if w > MAX_PURPLE_BOX_SIZE or h > MAX_PURPLE_BOX_SIZE:
            continue

        center = blob_center(blob)
        shape_ratio = min(w, h) / max(w, h)
        density = pixels / max(w * h, 1)
        score = pixels + shape_ratio * 80 + density * 60

        if last_purple_center:
            score -= distance2(center, last_purple_center) * 0.02

        if score > best_score:
            best_score = score
            best_blob = blob

    return best_blob


def make_laser_roi(blob, img_width, img_height, max_box_size, roi_size):
    x, y, w, h = blob_rect(blob)
    cx, cy = blob_center(blob)

    if w > max_box_size or h > max_box_size:
        return None

    return make_fixed_roi_at_center((cx, cy), roi_size, img_width, img_height)


def select_best_hot_blob(blobs, roi_center):
    best_blob = None
    best_score = -999999

    for blob in blobs:
        x, y, w, h = blob_rect(blob)
        pixels = blob_pixels(blob)

        if pixels < MIN_HOT_AREA or pixels > MAX_HOT_AREA:
            continue
        if w <= 0 or h <= 0:
            continue

        center = blob_center(blob)
        shape_ratio = min(w, h) / max(w, h)
        score = pixels + shape_ratio * 50 - distance2(center, roi_center) * 0.05

        if score > best_score:
            best_score = score
            best_blob = blob

    return best_blob


def make_visible_hot_rect(hot_blob):
    x, y, w, h = blob_rect(hot_blob)
    cx, cy = blob_center(hot_blob)

    box_w = max(w, HOT_BOX_MIN_SIZE)
    box_h = max(h, HOT_BOX_MIN_SIZE)
    x1 = max(int(cx - box_w // 2), 0)
    y1 = max(int(cy - box_h // 2), 0)
    x2 = min(x1 + box_w, IMAGE_WIDTH - 1)
    y2 = min(y1 + box_h, IMAGE_HEIGHT - 1)

    return (x1, y1, max(x2 - x1, 1), max(y2 - y1, 1))


def find_hot_blob_in_roi(img, roi, roi_center):
    hot_blobs = img.find_blobs(
        OVEREXPOSED_THRESHOLD,
        roi=roi,
        pixels_threshold=MIN_HOT_AREA,
        area_threshold=MIN_HOT_AREA,
        merge=True,
    )
    return select_best_hot_blob(hot_blobs, roi_center)


def find_best_laser_target(img, purple_blobs):
    global last_purple_center, last_target_center

    if last_target_center:
        min_purple_area = MIN_PURPLE_AREA_TRACK
        max_purple_box_size = MAX_PURPLE_BOX_SIZE_TRACK
        laser_roi_size = LASER_ROI_SIZE_TRACK
    else:
        min_purple_area = MIN_PURPLE_AREA_INIT
        max_purple_box_size = MAX_PURPLE_BOX_SIZE_INIT
        laser_roi_size = LASER_ROI_SIZE_INIT

    best_target = None
    best_score = -999999

    for purple_blob in purple_blobs:
        x, y, w, h = blob_rect(purple_blob)
        pixels = blob_pixels(purple_blob)

        if pixels < min_purple_area or pixels > MAX_PURPLE_AREA:
            continue
        if w <= 0 or h <= 0:
            continue
        if w > max_purple_box_size or h > max_purple_box_size:
            continue

        purple_center = blob_center(purple_blob)
        laser_roi = make_laser_roi(purple_blob, IMAGE_WIDTH, IMAGE_HEIGHT, max_purple_box_size, laser_roi_size)
        if not laser_roi:
            continue

        hot_blob = find_hot_blob_in_roi(img, laser_roi, purple_center)
        if not hot_blob:
            continue

        hot_center = blob_center(hot_blob)
        shape_ratio = min(w, h) / max(w, h)
        density = pixels / max(w * h, 1)
        score = pixels + shape_ratio * 80 + density * 60

        if last_purple_center:
            score -= distance2(purple_center, last_purple_center) * 0.02

        # Prefer the exposure point closest to the blue-purple halo center.
        score -= distance2(hot_center, purple_center) * 0.05

        if score > best_score:
            best_score = score
            best_target = (purple_blob, laser_roi, hot_blob)

    return best_target


if DISPLAY_MODE == "VIRT":
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080
elif DISPLAY_MODE == "LCD":
    DISPLAY_WIDTH = 800
    DISPLAY_HEIGHT = 480
elif DISPLAY_MODE == "HDMI":
    DISPLAY_WIDTH = 1920
    DISPLAY_HEIGHT = 1080
else:
    raise ValueError("Unknown DISPLAY_MODE")


try:
    sensor = Sensor(id=sensor_id)
    sensor.reset()

    sensor.set_framesize(width=IMAGE_WIDTH, height=IMAGE_HEIGHT, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)

    try:
        sensor.set_auto_exposure(False, exposure_us=LASER_EXPOSURE_US)
        print("Manual exposure:", LASER_EXPOSURE_US, "us")
    except Exception as e:
        print("Set exposure failed:", e)

    try:
        sensor.set_auto_gain(False, gain_db=LASER_GAIN_DB)
        print("Manual gain:", LASER_GAIN_DB, "dB")
    except Exception as e:
        print("Set gain failed:", e)

    try:
        sensor.set_auto_whitebal(False)
        print("Auto white balance off")
    except Exception as e:
        print("Set white balance failed:", e)

    if DISPLAY_MODE == "VIRT":
        Display.init(Display.VIRT, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, fps=60)
    elif DISPLAY_MODE == "LCD":
        Display.init(Display.ST7701, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
    elif DISPLAY_MODE == "HDMI":
        Display.init(Display.LT9611, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

    MediaManager.init()
    sensor.run()

    frame_count = 0
    display_x = round((DISPLAY_WIDTH - IMAGE_WIDTH) / 2)
    display_y = round((DISPLAY_HEIGHT - IMAGE_HEIGHT) / 2)
    fps = time.clock()

    while True:
        os.exitpoint()
        fps.tick()

        img = sensor.snapshot(chn=CAM_CHN_ID_0)
        frame_count += 1

        if frame_count % PROCESS_INTERVAL == 0:
            purple_blobs = img.find_blobs(
                PURPLE_THRESHOLD,
                pixels_threshold=MIN_PURPLE_AREA_INIT,
                area_threshold=MIN_PURPLE_AREA_INIT,
                merge=True,
            )

            best_target = find_best_laser_target(img, purple_blobs)

            if best_target:
                best_purple, laser_roi, hot_blob = best_target
                purple_center = blob_center(best_purple)
                last_purple_center = purple_center
                last_hot_center = blob_center(hot_blob)
                last_laser_roi = make_fixed_roi_at_center(
                    last_hot_center,
                    LASER_ROI_SIZE,
                    IMAGE_WIDTH,
                    IMAGE_HEIGHT,
                )
                last_hot_rect = make_visible_hot_rect(hot_blob)
                last_target_center = last_hot_center

                if frame_count % PRINT_INTERVAL == 0:
                    print(
                        "Hot Center: X={}, Y={}".format(
                            last_target_center[0],
                            last_target_center[1],
                        )
                    )
                lost_frames = 0
            else:
                reacquired = False
                if last_laser_roi and last_target_center:
                    hot_blob = find_hot_blob_in_roi(img, last_laser_roi, last_target_center)
                    if hot_blob:
                        last_hot_center = blob_center(hot_blob)
                        last_laser_roi = make_fixed_roi_at_center(
                            last_hot_center,
                            LASER_ROI_SIZE,
                            IMAGE_WIDTH,
                            IMAGE_HEIGHT,
                        )
                        last_hot_rect = make_visible_hot_rect(hot_blob)
                        last_target_center = last_hot_center
                        lost_frames = 0
                        reacquired = True
                        if frame_count % PRINT_INTERVAL == 0:
                            print(
                                "Hot Center reacquired: X={}, Y={}".format(
                                    last_target_center[0],
                                    last_target_center[1],
                                )
                            )

                if not reacquired:
                    lost_frames += 1
                    if lost_frames > MAX_LOST_FRAMES:
                        last_laser_roi = None
                        last_hot_rect = None
                        last_hot_center = None
                        last_target_center = None
                if frame_count % PRINT_INTERVAL == 0:
                    print("Hot Center: not found, lost_frames={}".format(lost_frames))

        if last_laser_roi:
            img.draw_rectangle(last_laser_roi, color=(255, 255, 255), thickness=1)

        if last_hot_rect:
            img.draw_rectangle(last_hot_rect, color=(0, 255, 0), thickness=3)

        if last_target_center:
            img.draw_cross(
                last_target_center[0],
                last_target_center[1],
                color=(255, 0, 0),
                thickness=2,
            )

        img.draw_string_advanced(
            IMAGE_WIDTH - 92,
            0,
            24,
            "FPS:%s" % int(fps.fps()),
            color=(255, 0, 0),
        )

        Display.show_image(
            img,
            x=display_x,
            y=display_y,
        )

except KeyboardInterrupt as e:
    print("User stopped:", e)
except BaseException as e:
    print("Exception:", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()

    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()




