# Find Rects Example
#
# This example shows off how to find rectangles in the image using the quad threshold
# detection code from our April Tags code. The quad threshold detection algorithm
# detects rectangles in an extremely robust way and is much better than Hough
# Transform based methods. For example, it can still detect rectangles even when lens
# distortion causes those rectangles to look bent. Rounded rectangles are no problem!
# (But, given this the code will also detect small radius circles too)...

#x,y互换了位置使用屏幕时
#使用 cv_lite.rgb888_find_rectangles_with_corners（8.2）(cx=243,cy=158)
import time, os, gc, sys,math
from math import atan,sqrt,atan2,sqrt
from media.sensor import *
from media.display import *
from media.media import *
import cv_lite
from time import ticks_ms
from machine import Pin
from machine import FPIOA
from machine import TOUCH

# 实例化FPIOA
fpioa = FPIOA()
# GPIO32 configured as a normal output for relay/laser control.
fpioa.set_function(32, FPIOA.GPIO32)
relay_pin = Pin(32, Pin.OUT, pull=Pin.PULL_UP, drive=7)
relay_pin.high()

DETECT_WIDTH = ALIGN_UP(800, 16)
DETECT_HEIGHT = 480
lst=[[1,2],[1,2],[1,2],[1,2]]
sensor = None
#image_shape = [480,800]  # 高，宽
image_shape = [320,480]  # 高，宽
# -------------------------------
# 可调参数（建议调试时调整）/ Adjustable parameters (recommended for tuning)
# -------------------------------
canny_thresh1       = 50        # Canny 边缘检测低阈值 / Canny edge low threshold
canny_thresh2       = 150       # Canny 边缘检测高阈值 / Canny edge high threshold
approx_epsilon      = 0.04      # 多边形拟合精度（比例） / Polygon approximation precision (ratio)
area_min_ratio      = 0.001     # 最小面积比例（0~1） / Minimum area ratio (0~1)
max_angle_cos       = 0.5       # 最大角余弦（值越小越接近矩形） / Max cosine of angle (smaller closer to rectangle)
gaussian_blur_size  = 5         # 高斯模糊核大小（奇数） / Gaussian blur kernel size (odd number)
length_threshold=120
HOLLOW_CENTER_TOLERANCE = 35      # 内外框中心允许偏差，越小越严格
HOLLOW_ASPECT_TOLERANCE = 0.35    # 内外框宽高比允许偏差
HOLLOW_AREA_RATIO_MIN = 1.25      # 外框面积至少要比内框大这么多
HOLLOW_AREA_RATIO_MAX = 8.0       # 外框/内框面积过大时认为不是同一个黑框
TARGET_ASPECT_MIN = 1.05          # 目标整体宽高比下限
TARGET_ASPECT_MAX = 2.40          # 目标整体宽高比上限
CENTER_SMOOTH_ALPHA = 0.35        # 中心点平滑系数，新数据占比
TOUCH_HOLD_MS = 800
TOUCH_RELEASE_GRACE_MS = 600
TOUCH_REARM_RELEASE_MS = 1000
last=0



def split_to_2d(arr, cols=1):
    return [arr[i:i + cols] for i in range(0, len(arr), cols)]
def get_vertices(rect):
    x, y, w, h = rect
    # 计算四个顶点坐标
    top_left = (x, y)
    top_right = (x + w, y)
    bottom_right = (x + w, y + h)
    bottom_left = (x, y + h)
    return [top_left, top_right, bottom_right, bottom_left]
def find_max(arr):
    max_size=0
    for s in range (len(arr)):
        if arr[s][2]*arr[s][3] > max_size:
            max_blob=arr[s]
            max_size = arr[s][2]*arr[s][3]
    return max_blob

 # 定义一个函数来判断两条线段是否平行
def are_segments_parallel(theta1, theta2, tolerance=30):
    # 计算角度差
    angle_difference = abs(theta1 - theta2)
    if(angle_difference>180):angle_difference=angle_difference-180
    # 检查角度差是否为0度或180度（考虑浮点数精度）
    return math.isclose(angle_difference, 0, abs_tol=tolerance) or math.isclose(angle_difference, 180, abs_tol=tolerance)
def are_segments_vertical(theta1, theta2, tolerance=30):
    # 计算角度差
    angle_difference = abs(theta1 - theta2)
    if(angle_difference>180):angle_difference=angle_difference-180
    # 检查角度差是否为0度或180度（考虑浮点数精度）
    return math.isclose(angle_difference, 90, abs_tol=tolerance)
def find_intersection(x1, y1, x2, y2, x3, y3, x4, y4):
    def calculate_determinant(A, B):
        return A[0] * B[1] - A[1] * B[0]

    # 向量 AB 和 AC
    AB = (x2 - x1, y2 - y1)
    AC = (x3 - x1, y3 - y1)
    # 向量 CD
    CD = (x4 - x3, y4 - y3)

    # 计算叉积 determinant(AB, CD)
    det = calculate_determinant(AB, CD)

    if det == 0:
        # 直线平行或共线，没有唯一交点
        return None

    # 向量 DA
    DA = (x1 - x4, y1 - y4)

    # 计算参数 t 和 u
    t = calculate_determinant(AC, CD) / det
    u = calculate_determinant(AC, AB) / det

    # 计算交点坐标
    intersection_x = x1 + t * AB[0]
    intersection_y = y1 + t * AB[1]

    return int(intersection_x), int(intersection_y)


def read_touch_points(tp):
    try:
        points = tp.read(1)
        if len(points) > 0:
            return points
    except Exception:
        pass

    try:
        return tp.read()
    except Exception:
        return []

def rect_to_corners(rect):
    corners = [[0, 0], [0, 0], [0, 0], [0, 0]]
    for i in range(4):
        corners[i][0] = rect[2 * i + 4]
        corners[i][1] = rect[2 * i + 5]
    return corners

def rect_area(corners):
    area = 0
    for i in range(4):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % 4]
        area += x1 * y2 - x2 * y1
    return abs(area) / 2

def rect_center(corners):
    return (sum(p[0] for p in corners) / 4, sum(p[1] for p in corners) / 4)

def rect_diagonal_center(corners):
    center = find_intersection(
        corners[0][0], corners[0][1], corners[2][0], corners[2][1],
        corners[1][0], corners[1][1], corners[3][0], corners[3][1]
    )
    if center:
        return center
    return rect_center(corners)

def calculate_distance(p1, p2):
    return sqrt(pow(p1[0] - p2[0], 2) + pow(p1[1] - p2[1], 2))

def rect_side_lengths(corners):
    return [
        sqrt(pow(corners[0][0]-corners[1][0],2)+pow(corners[0][1]-corners[1][1],2)),
        sqrt(pow(corners[2][0]-corners[3][0],2)+pow(corners[2][1]-corners[3][1],2)),
        sqrt(pow(corners[0][0]-corners[3][0],2)+pow(corners[0][1]-corners[3][1],2)),
        sqrt(pow(corners[1][0]-corners[2][0],2)+pow(corners[1][1]-corners[2][1],2))
    ]

def rect_aspect(corners):
    lengths = rect_side_lengths(corners)
    w = (lengths[0] + lengths[1]) / 2
    h = (lengths[2] + lengths[3]) / 2
    return max(w, h) / max(min(w, h), 1)

def is_standard_rect(corners, area_threshold):
    lengths = rect_side_lengths(corners)
    len1, len2, len3, len4 = lengths[0], lengths[1], lengths[2], lengths[3]
    area = rect_area(corners)
    aspect = rect_aspect(corners)

    if not (area > area_threshold and len1 > 30 and len2 > 30 and len3 > 30 and len4 > 30):
        return False
    if abs(len1 - len2) >= length_threshold or abs(len3 - len4) >= length_threshold:
        return False
    if aspect < TARGET_ASPECT_MIN or aspect > TARGET_ASPECT_MAX:
        return False

    theta1 = math.degrees(math.atan2(corners[0][1]-corners[1][1], corners[0][0]-corners[1][0]))
    theta2 = math.degrees(math.atan2(corners[2][1]-corners[3][1], corners[2][0]-corners[3][0]))
    theta3 = math.degrees(math.atan2(corners[0][1]-corners[3][1], corners[0][0]-corners[3][0]))
    theta4 = math.degrees(math.atan2(corners[1][1]-corners[2][1], corners[1][0]-corners[2][0]))

    return (are_segments_vertical(theta1, theta3) and
            are_segments_parallel(theta1, theta2) and
            are_segments_parallel(theta3, theta4))

def build_rect_candidate(rect, area_threshold):
    corners = rect_to_corners(rect)
    if not is_standard_rect(corners, area_threshold):
        return None
    center = rect_diagonal_center(corners)
    return {
        "rect": rect,
        "corners": corners,
        "area": rect_area(corners),
        "center": center,
        "aspect": rect_aspect(corners)
    }

def choose_hollow_rect_pair(rects, area_threshold):
    candidates = []
    for rect in rects:
        candidate = build_rect_candidate(rect, area_threshold)
        if candidate:
            candidates.append(candidate)

    best_pair = None
    best_score = -1
    for outer in candidates:
        for inner in candidates:
            if outer is inner or outer["area"] <= inner["area"]:
                continue
            area_ratio = outer["area"] / max(inner["area"], 1)
            if area_ratio < HOLLOW_AREA_RATIO_MIN or area_ratio > HOLLOW_AREA_RATIO_MAX:
                continue

            center_dist = calculate_distance(outer["center"], inner["center"])
            if center_dist > HOLLOW_CENTER_TOLERANCE:
                continue

            aspect_diff = abs(outer["aspect"] - inner["aspect"])
            if aspect_diff > HOLLOW_ASPECT_TOLERANCE:
                continue

            score = outer["area"] - center_dist * 60 - aspect_diff * 300
            if score > best_score:
                best_score = score
                best_pair = (outer, inner)

    return best_pair

def choose_fallback_rect(rects, area_threshold):
    best = None
    best_area = 0
    for rect in rects:
        candidate = build_rect_candidate(rect, area_threshold)
        if candidate and candidate["area"] > best_area:
            best = candidate
            best_area = candidate["area"]
    return best

#def are_segments_vertical(len1, len2, tolerance=0.2):
#        # 计算角度差
#        len_bili = 1en1/1en2
#        if(angle_difference>180):angle_difference=angle_difference-180
#        # 检查角度差是否为0度或180度（考虑浮点数精度）
#        return math.isclose(angle_difference, 90, abs_tol=tolerance)
def camera_init():
    global sensor

    # construct a Sensor object with default configure
    sensor = Sensor()
    # sensor reset
    sensor.reset()
    # set hmirror
    # sensor.set_hmirror(False)
    # sensor vflip
    # sensor.set_vflip(False)

    # set chn0 output size
#    sensor.set_framesize(width=DETECT_WIDTH,height=DETECT_HEIGHT)
    sensor.set_framesize(width=480, height=320)
    # 摄像头使用 RGB565 采集；矩形检测前再转换为 RGB888。
    sensor.set_pixformat(Sensor.RGB565)

    # use IDE as display output
    #使用时x，y坐标在UI上发生改变，真实坐标不变
    Display.init(Display.ST7701, width= DETECT_WIDTH, height = DETECT_HEIGHT,fps=100,to_ide = True)

#    Display.init(Display.VIRT, width= DETECT_WIDTH, height = DETECT_HEIGHT,fps=100,to_ide = True)

    # init media manager
    MediaManager.init()
    # sensor start run
    sensor.run()

def camera_deinit():
    global sensor
    # sensor stop run
    sensor.stop()
    # deinit display
    Display.deinit()
    # sleep
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    # release media buffer
    MediaManager.deinit()

def capture_picture():#UI显示上x和y对调

    fps = time.clock()
    tp = TOUCH(0)
    edit_mode = False
    touch_start_time = 0
    last_touch_seen_time = 0
    touch_latched = False
    touch_need_release = False
    touch_release_start_time = 0
    last_touch_time = 0
    S_THRESHOLD = 2000  # 默认阈值
    THRESHOLD_MIN = 500  # 最小阈值
    THRESHOLD_MAX = 10000  # 最大阈值
    THRESHOLD_STEP = 500  # 调整步长
    DEBOUNCE_DELAY = 200  # 200ms消抖
    frame_count = 0
    PRINT_INTERVAL = 10
    last_center = None


    while True:
        fps.tick()
        rect_flag=0
        current_time = ticks_ms()

        try:
            os.exitpoint()
            global sensor
#            global S
            img = sensor.snapshot()
            frame_count += 1
            points = read_touch_points(tp)
            current_time = ticks_ms()
            long_press_triggered = False
            # cv_lite 的矩形检测接口要求 RGB888，保留转换后的图像对象以确保数组引用有效。
            img_rgb888 = img.to_rgb888()
            img_np = img_rgb888.to_numpy_ref()
            rects = cv_lite.rgb888_find_rectangles_with_corners(
                image_shape, img_np,
                canny_thresh1, canny_thresh2,
                approx_epsilon,
                area_min_ratio,
                max_angle_cos,
                gaussian_blur_size
            )
            if len(points) > 0:
                last_touch_seen_time = current_time
                touch_release_start_time = 0
                if not touch_need_release:
                    if touch_start_time == 0:
                        touch_start_time = current_time
                    if (not touch_latched) and time.ticks_diff(current_time, touch_start_time) > TOUCH_HOLD_MS:
                        edit_mode = not edit_mode
                        touch_latched = True
                        touch_need_release = True
                        long_press_triggered = True
                        last_touch_time = current_time
                        print("edit mode:", edit_mode)
                        time.sleep_ms(300)
            else:
                if touch_need_release:
                    if touch_release_start_time == 0:
                        touch_release_start_time = current_time
                    if time.ticks_diff(current_time, touch_release_start_time) > TOUCH_REARM_RELEASE_MS:
                        touch_start_time = 0
                        touch_latched = False
                        touch_need_release = False
                        touch_release_start_time = 0
                else:
                    if touch_start_time != 0 and time.ticks_diff(current_time, last_touch_seen_time) <= TOUCH_RELEASE_GRACE_MS:
                        pass
                    else:
                        touch_start_time = 0
                        touch_latched = False
            touch_active = (touch_start_time != 0)

            if edit_mode and len(points) > 0 and (not touch_latched) and (not long_press_triggered) and time.ticks_diff(current_time, last_touch_time) > DEBOUNCE_DELAY:
                if points[0].x < DETECT_WIDTH // 2:
                    S_THRESHOLD = max(THRESHOLD_MIN, S_THRESHOLD - THRESHOLD_STEP)
                    print(f"阈值减少到: {S_THRESHOLD}")
                else:
                    S_THRESHOLD = min(THRESHOLD_MAX, S_THRESHOLD + THRESHOLD_STEP)
                    print(f"阈值增加到: {S_THRESHOLD}")
                last_touch_time = current_time

            if frame_count % PRINT_INTERVAL == 0:
                print("rects",rects)
            c = None
            inner_c = None
            intersection = None
            if(rects):
                hollow_pair = choose_hollow_rect_pair(rects, S_THRESHOLD)
                if hollow_pair:
                    outer_rect, inner_rect = hollow_pair
                    c = outer_rect["corners"]
                    inner_c = inner_rect["corners"]
                    rect_flag = 1
                else:
                    fallback_rect = choose_fallback_rect(rects, S_THRESHOLD)
                    if fallback_rect:
                        c = fallback_rect["corners"]
                        rect_flag = 1
                    else:
                        rect_flag = 0

                if rect_flag == 1:
                    intersection = find_intersection(c[0][0], c[0][1], c[2][0], c[2][1], c[1][0], c[1][1], c[3][0], c[3][1])
                    if not intersection:
                        center_x, center_y = rect_center(c)
                        intersection = (int(center_x), int(center_y))
                    last_center = intersection
                    for s in range (4):
                        lst[s][0]=c[s][0]
                        lst[s][1]=c[s][1]
                else:
                    last_center = None
            else:
                rect_flag=0
                last_center = None
            if rect_flag==1:#识别出标准矩形
                img.draw_circle(intersection[0], intersection[1], 2, color=(255, 0, 0), fill=True, thickness=1)
#                global last_dot
#                distance = math.sqrt((intersection[0] - last_dot[0]) ** 2 + (intersection[1] - last_dot[1]) ** 2)
                # 如果距离小于或等于阈值，则发送数据
#                print("(cx=%s,cy=%s)"%(last_dot[0], last_dot[1]))
                if frame_count % PRINT_INTERVAL == 0:
                    print("(cx=%s,cy=%s)"%(intersection[0], intersection[1]))
                img.draw_string_advanced(0,0,30,"(x=%s,y=%s)"%(intersection[0], intersection[1]),color=(255, 255, 0),scale=3)
#                if distance <= 100 or last_dot[0]==0 :#坐标变换合理时
#                    for s in range (1,5):
#                           if s == 4:
#                               s=0
#                           img.draw_line(c[s-1][0],c[s-1][1],c[s][0],c[s][1],color=(0, 255, 0),thickness=3)#img.draw_edges(c)等价 画矩形外框
#                           img.draw_circle(c[s-1][0],c[s-1][1],2,color=(0, 0, 255),fill=True,thickness=3)
#                    img.draw_string_advanced(0,0,50,"(x=%s,y=%s)"%(intersection[0], intersection[1]),color=(255, 255, 0),scale=3)
##                   print("(cx=%s,cy=%s)"%(intersection[0], intersection[1]))
#                    last_dot=intersection
                for s in range (1,5):
                       if s == 4:
                           s=0
                       img.draw_line(c[s-1][0],c[s-1][1],c[s][0],c[s][1],color=(0, 255, 0),thickness=3)#img.draw_edges(c)等价 画矩形外框
                       img.draw_circle(c[s-1][0],c[s-1][1],2,color=(0, 0, 255),fill=True,thickness=3)
                if inner_c:
                    for s in range (1,5):
                           if s == 4:
                               s=0
                           img.draw_line(inner_c[s-1][0],inner_c[s-1][1],inner_c[s][0],inner_c[s][1],color=(255, 0, 0),thickness=2)
                           img.draw_circle(inner_c[s-1][0],inner_c[s-1][1],2,color=(0, 0, 255),fill=True,thickness=2)
                img.draw_string_advanced(340,0,30,"fps:%s"%int(fps.fps()),color=(0, 255, 0))
                img.draw_string_advanced(10,80,30,"TP:%s"%len(points),color=(255, 0, 0))
                if edit_mode:
                    img.draw_string_advanced(10,40,30,"EDIT S:{}".format(S_THRESHOLD),color=(255, 0, 0))
                elif touch_active:
                    img.draw_string_advanced(10,40,30,"HOLD",color=(255, 0, 0))
                Display.show_image(img) # Take a picture and display the image.
            else:
                img.draw_string_advanced(340,0,30,"fps:%s"%int(fps.fps()),color=(0, 255, 0))
                img.draw_string_advanced(10, 0, 30, "S_THRESHOLD:{}".format(S_THRESHOLD), color=(255, 0, 0))
                img.draw_string_advanced(10,80,30,"TP:%s"%len(points),color=(255, 0, 0))
                if edit_mode:
                    img.draw_string_advanced(10,40,30,"EDIT",color=(255, 0, 0))
                elif touch_active:
                    img.draw_string_advanced(10,40,30,"HOLD",color=(255, 0, 0))
                Display.show_image(img)
#            print("fps",fps.fps())

        except KeyboardInterrupt as e:
            print("user stop: ", e)
            break
        except BaseException as e:
            print(f"Exception {e}")
            break

def main():
    os.exitpoint(os.EXITPOINT_ENABLE)
    camera_is_init = False
    try:
        print("camera init")
        camera_init()
        camera_is_init = True
        print("camera capture")
        capture_picture()
    except Exception as e:
        print(f"Exception {e}")
    finally:
        if camera_is_init:
            print("camera deinit")
            camera_deinit()

if __name__ == "__main__":
    main()
