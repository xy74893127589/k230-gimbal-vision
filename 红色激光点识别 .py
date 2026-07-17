#减低曝光点，GPIO32关闭
import time, os, sys

from media.sensor import *
from media.display import *
from media.media import *
from machine import FPIOA
from machine import Pin


sensor_id = 2
sensor = None

# GPIO32 -> relay/laser control, pull down first.
fpioa = FPIOA()
fpioa.set_function(32, FPIOA.GPIO32)
relay_pin = Pin(32, Pin.OUT, pull=Pin.PULL_DOWN, drive=7)
relay_pin.low()

# Display mode: "VIRT", "LCD", or "HDMI"
DISPLAY_MODE = "LCD"

# Low capture resolution greatly improves blob detection FPS.
IMAGE_WIDTH = 320
IMAGE_HEIGHT = 240
PROCESS_INTERVAL = 3
PRINT_INTERVAL = 20
MAX_LOST_FRAMES = 5

# Camera exposure settings for laser detection.
LASER_EXPOSURE_US = 1000
LASER_GAIN_DB = 0

# LAB thresholds measured on the target setup.
RED_THRESHOLD = [(56, 65, 26, 67, -3, 20)]
OVEREXPOSED_THRESHOLD = [(75, 100, -8, 26, -7, 16)]

# Blob filters.
MIN_RED_AREA = 20
MAX_RED_AREA = 2500
MAX_RED_BOX_SIZE = 45
LASER_ROI_SIZE = 56
MIN_HOT_AREA = 2
MAX_HOT_AREA = 350
HOT_BOX_MIN_SIZE = 12

last_red_center = None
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


def select_best_red_blob(blobs):
    global last_red_center

    best_blob = None
    best_score = -999999

    for blob in blobs:
        x, y, w, h = blob_rect(blob)
        pixels = blob_pixels(blob)

        if pixels < MIN_RED_AREA or pixels > MAX_RED_AREA:
            continue
        if w <= 0 or h <= 0:
            continue
        if w > MAX_RED_BOX_SIZE or h > MAX_RED_BOX_SIZE:
            continue

        center = blob_center(blob)
        shape_ratio = min(w, h) / max(w, h)
        density = pixels / max(w * h, 1)
        score = pixels + shape_ratio * 80 + density * 60

        if last_red_center:
            score -= distance2(center, last_red_center) * 0.02

        if score > best_score:
            best_score = score
            best_blob = blob

    return best_blob


def make_laser_roi(blob, img_width, img_height):
    x, y, w, h = blob_rect(blob)
    cx, cy = blob_center(blob)

    if w > MAX_RED_BOX_SIZE or h > MAX_RED_BOX_SIZE:
        return None

    return make_fixed_roi_at_center((cx, cy), LASER_ROI_SIZE, img_width, img_height)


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


def find_best_laser_target(img, red_blobs):
    global last_red_center

    best_target = None
    best_score = -999999

    for red_blob in red_blobs:
        x, y, w, h = blob_rect(red_blob)
        pixels = blob_pixels(red_blob)

        if pixels < MIN_RED_AREA or pixels > MAX_RED_AREA:
            continue
        if w <= 0 or h <= 0:
            continue
        if w > MAX_RED_BOX_SIZE or h > MAX_RED_BOX_SIZE:
            continue

        red_center = blob_center(red_blob)
        laser_roi = make_laser_roi(red_blob, IMAGE_WIDTH, IMAGE_HEIGHT)
        if not laser_roi:
            continue

        hot_blob = find_hot_blob_in_roi(img, laser_roi, red_center)
        if not hot_blob:
            continue

        hot_center = blob_center(hot_blob)
        shape_ratio = min(w, h) / max(w, h)
        density = pixels / max(w * h, 1)
        score = pixels + shape_ratio * 80 + density * 60

        if last_red_center:
            score -= distance2(red_center, last_red_center) * 0.02

        # Prefer the exposure point closest to the red spot center.
        score -= distance2(hot_center, red_center) * 0.05

        if score > best_score:
            best_score = score
            best_target = (red_blob, laser_roi, hot_blob)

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
    fps = time.clock()

    while True:
        os.exitpoint()
        fps.tick()

        img = sensor.snapshot(chn=CAM_CHN_ID_0)
        frame_count += 1

        if frame_count % PROCESS_INTERVAL == 0:
            red_blobs = img.find_blobs(
                RED_THRESHOLD,
                pixels_threshold=MIN_RED_AREA,
                area_threshold=MIN_RED_AREA,
                merge=True,
            )

            best_target = find_best_laser_target(img, red_blobs)

            if best_target:
                best_red, laser_roi, hot_blob = best_target
                red_center = blob_center(best_red)
                last_red_center = red_center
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
            IMAGE_WIDTH - 140,
            0,
            30,
            "fps:%s" % int(fps.fps()),
            color=(0, 255, 0),
        )

        Display.show_image(
            img,
            x=round((DISPLAY_WIDTH - IMAGE_WIDTH) / 2),
            y=round((DISPLAY_HEIGHT - IMAGE_HEIGHT) / 2),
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





