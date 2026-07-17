# 立创·庐山派-K230-CanMV开发板资料与相关扩展板软硬件资料官网全部开源
# 开发板官网：www.lckfb.com
# 技术支持常驻论坛，任何技术问题欢迎随时交流学习
# 立创论坛：www.jlc-bbs.com/lckfb
# 关注bilibili账号：【立创开发板】，掌握我们的最新动态！
# 不靠卖板赚钱，以培养中国工程师为己任

import time, os, sys

from media.sensor import *
from media.display import *
from media.media import *
from gimbal_control import GimbalController

picture_width = 400
picture_height = 240

sensor_id = 2
sensor = None
gimbal = None

# 显示模式选择：可以是 "VIRT"、"LCD" 或 "HDMI"
DISPLAY_MODE = "VIRT"

BLACK_THRESHOLD = [(0, 60, -40, 40, -40, 40)]
RECT_BINARY_THRESHOLD = [(120, 255)]
BLACK_GRAY_MAX = 85
WHITE_GRAY_MIN = 140
MIN_RING_SIZE = 12
SHOW_BINARY_IMAGE = True


def gray_value(pixel):
    if isinstance(pixel, tuple):
        r, g, b = pixel[0], pixel[1], pixel[2]
        return (r * 30 + g * 59 + b * 11) // 100
    return pixel


def is_black(img, x, y):
    if x < 0 or y < 0 or x >= img.width() or y >= img.height():
        return False
    return gray_value(img.get_pixel(x, y)) < BLACK_GRAY_MAX


def is_white(img, x, y):
    if x < 0 or y < 0 or x >= img.width() or y >= img.height():
        return False
    return gray_value(img.get_pixel(x, y)) > WHITE_GRAY_MIN


def shrink_roi(rect_tuple, img_w, img_h, margin):
    x, y, w, h = rect_tuple
    x = max(0, x + margin)
    y = max(0, y + margin)
    w = min(img_w - x, w - margin * 2)
    h = min(img_h - y, h - margin * 2)
    if w <= 0 or h <= 0:
        return None
    return (x, y, w, h)


def check_white_between_rect_and_ring(img, rect_tuple, ring_tuple):
    rx, ry, rw, rh = rect_tuple
    x, y, w, h = ring_tuple
    cx = x + w // 2
    cy = y + h // 2

    points = (
        ((rx + x) // 2, cy),
        ((rx + rw + x + w) // 2, cy),
        (cx, (ry + y) // 2),
        (cx, (ry + rh + y + h) // 2),
    )

    white_count = 0
    for px, py in points:
        if is_white(img, px, py):
            white_count += 1
    return white_count >= 3


def check_black_ring_white_center(img, rect_tuple, blob):
    x, y, w, h = blob.rect()
    if w < MIN_RING_SIZE or h < MIN_RING_SIZE:
        return False

    ratio = w / h
    if ratio < 0.65 or ratio > 1.55:
        return False

    area = w * h
    density = blob.pixels() / area
    if density < 0.12 or density > 0.75:
        return False

    cx = x + w // 2
    cy = y + h // 2
    center_samples = (
        (cx, cy),
        (cx - w // 10, cy),
        (cx + w // 10, cy),
        (cx, cy - h // 10),
        (cx, cy + h // 10),
    )

    white_center = 0
    for px, py in center_samples:
        if is_white(img, px, py):
            white_center += 1
    if white_center < 4:
        return False

    black_ring_samples = (
        (cx, y + h // 8),
        (cx, y + h * 7 // 8),
        (x + w // 8, cy),
        (x + w * 7 // 8, cy),
        (x + w // 4, y + h // 4),
        (x + w * 3 // 4, y + h // 4),
        (x + w // 4, y + h * 3 // 4),
        (x + w * 3 // 4, y + h * 3 // 4),
    )

    black_count = 0
    for px, py in black_ring_samples:
        if is_black(img, px, py):
            black_count += 1
    if black_count < 5:
        return False

    return check_white_between_rect_and_ring(img, rect_tuple, blob.rect())


def find_black_ring_in_rect(img, rect_tuple):
    x, y, w, h = rect_tuple
    margin = max(4, min(w, h) // 12)
    roi = shrink_roi(rect_tuple, img.width(), img.height(), margin)
    if roi is None:
        return None

    blobs = img.find_blobs(
        BLACK_THRESHOLD,
        False,
        roi,
        x_stride=2,
        y_stride=2,
        pixels_threshold=40,
        area_threshold=80,
        merge=True,
        margin=3
    )

    best_blob = None
    best_area = 0
    for blob in blobs:
        bx, by, bw, bh = blob.rect()
        if bx <= x + margin or by <= y + margin:
            continue
        if bx + bw >= x + w - margin or by + bh >= y + h - margin:
            continue
        if check_black_ring_white_center(img, rect_tuple, blob):
            area = bw * bh
            if area > best_area:
                best_area = area
                best_blob = blob

    return best_blob

# 根据模式设置显示宽高
if DISPLAY_MODE == "VIRT":
    # 虚拟显示器模式
    DISPLAY_WIDTH = ALIGN_UP(1920, 16)
    DISPLAY_HEIGHT = 1080
elif DISPLAY_MODE == "LCD":
    # 3.1寸屏幕模式
    DISPLAY_WIDTH = 800
    DISPLAY_HEIGHT = 480
elif DISPLAY_MODE == "HDMI":
    # HDMI扩展板模式
    DISPLAY_WIDTH = 1920
    DISPLAY_HEIGHT = 1080
else:
    raise ValueError("未知的 DISPLAY_MODE，请选择 'VIRT', 'LCD' 或 'HDMI'")

try:
    try:
        gimbal = GimbalController()
    except ValueError as e:
        print("Gimbal control disabled:", e)

    # 构造一个具有默认配置的摄像头对象
    sensor = Sensor(id=sensor_id)
    # 重置摄像头sensor
    sensor.reset()

    # 无需进行镜像翻转
    # 设置水平镜像
    # sensor.set_hmirror(False)
    # 设置垂直翻转
    # sensor.set_vflip(False)

    # 设置通道0的输出尺寸为1920x1080
    sensor.set_framesize(width=picture_width, height=picture_height, chn=CAM_CHN_ID_0)
    # 设置通道0的输出像素格式为RGB565
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)

    # 根据模式初始化显示器
    if DISPLAY_MODE == "VIRT":
        Display.init(Display.VIRT, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, fps=60)
    elif DISPLAY_MODE == "LCD":
        Display.init(Display.ST7701, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
    elif DISPLAY_MODE == "HDMI":
        Display.init(Display.LT9611, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

    # 初始化媒体管理器
    MediaManager.init()
    # 启动传感器
    sensor.run()

    while True:
        os.exitpoint()

        # 捕获通道0的图像
        img = sensor.snapshot(chn=CAM_CHN_ID_0)

        # 查找线段并绘制
        img_binary = img.to_grayscale(copy=True)
        img_binary = img_binary.binary(RECT_BINARY_THRESHOLD, invert=False)
        rects = img_binary.find_rects(threshold=5000)
        display_img = img_binary.to_rgb565() if SHOW_BINARY_IMAGE else img
        count = 0  # 初始化线段计数器
        gimbal_target = None

        print("------矩形统计开始------")
        for rect in rects:
            rect_tuple = rect.rect()
            ring = find_black_ring_in_rect(img, rect_tuple)
            if ring:
                bx, by, bw, bh = ring.rect()
                cx = bx + bw // 2
                cy = by + bh // 2
                radius = (bw + bh) // 4

                display_img.draw_rectangle(bx, by, bw, bh, color=(255, 0, 0), thickness=2)
                display_img.draw_circle(cx, cy, radius, color=(0, 255, 0), thickness=2)
                display_img.draw_cross(cx, cy, color=(0, 255, 0), size=10, thickness=2)
                print(f"Ring in Rect {count}: center=({cx},{cy}), r={radius}")
                if gimbal_target is None:
                    gimbal_target = (cx, cy)
             # 若想获取更详细的四个顶点，可使用 rect.corners()，该函数会返回一个有四个元祖的列表，每个元组代表矩形的四个顶点，从左上角开始，按照顺时针排序。
            display_img.draw_rectangle(rect.rect(), color=(1, 147, 230), thickness=3)  # 绘制线段
            print(f"Rect {count}: {rect}")  # 打印线段信息
            count += 1  # 更新计数器
        print("---------END---------")

        if gimbal is not None:
            gimbal.update(gimbal_target)

        # 显示捕获的图像，中心对齐，居中显示
        Display.show_image(display_img, x=int((DISPLAY_WIDTH - picture_width) / 2), y=int((DISPLAY_HEIGHT - picture_height) / 2))

except KeyboardInterrupt as e:
    print("用户停止: ", e)
except BaseException as e:
    print(f"异常: {e}")
finally:
    if gimbal is not None:
        gimbal.close()
    # 停止传感器运行
    if isinstance(sensor, Sensor):
        sensor.stop()
    # 反初始化显示模块
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    # 释放媒体缓冲区
    MediaManager.deinit()
