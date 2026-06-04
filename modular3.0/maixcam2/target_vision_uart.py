import os

from maix import app, camera, display, image, time

import vision_common
from uart_link import describe_stm32_uart, open_stm32_uart


CAPTURE_WIDTH = 1280
CAPTURE_HEIGHT = 720
CAMERA_FPS = 60
CAMERA_BUFF_NUM = 1
UART_ENABLE_RX = True
CAPTURE_DIR = "/root/capture_dataset"
LINE_BUF_LIMIT = 96

PROTOCOL_SIZE = 640
CONF_THRESHOLD = 0.15
IOU_THRESHOLD = 0.45
MIN_YOLO_AREA = 16

ROI_PADDING_SCALE = 0.50
ROI_MIN_PADDING = 24
ROI_MIN_SIZE = 24
ROI_RESCAN_INTERVAL_FRAMES = 8  # Lower YOLO rate; tune back to 3 or 5 if refine loses lock.
REFINE_MAX_MISS_FRAMES = 3
REFINE_MIN_QUALITY = 0.40

ROI_TRACK_MIN_W = 160
ROI_TRACK_MIN_H = 120
ROI_FALLBACK_SCALE = 1.55
YOLO_CONFIRM_EXPAND_MAX_QUALITY = 0.65
BLACK_YOLO_SEARCH_SCALE_X = 2.60
BLACK_YOLO_SEARCH_SCALE_Y = 2.30

BLACK_THRESHOLDS = [[0, 51, -65, 8, -16, 5]]
LASER_THRESHOLDS = [
    [0, 100, -128, 127, -19, 127],
]
LASER_INVERT = True

BLACK_BLOB_PIXELS_THRESHOLD = 30
BLACK_BLOB_AREA_THRESHOLD = 80
BLACK_MERGE_MARGIN = 14
BLACK_FRAME_MIN_IMAGE_AREA_RATIO = 0.012
BLACK_FRAME_MAX_IMAGE_AREA_RATIO = 0.100
BLACK_HOLLOW_MIN_EDGE_RATIO = 0.035
BLACK_HOLLOW_INNER_MAX_RATIO = 0.26
BLACK_HOLLOW_MIN_EDGES = 3
LASER_BLOB_PIXELS_THRESHOLD = 2
LASER_BLOB_AREA_THRESHOLD = 8
LASER_MERGE_MARGIN = 2
LASER_TRACK_ROI_SIZE = 96
LASER_TRACK_KEEP_FRAMES = 10
LASER_TRACK_PREDICT_GAIN = 1.0
LASER_TRACK_MAX_SIDE = 48
LASER_TRACK_MAX_AREA_RATIO = 0.12
LASER_TRACK_MAX_ASPECT = 3.20
LASER_TRACK_MIN_COMPACT = 0.12
LASER_MAX_SIDE = 40
LASER_MAX_AREA_RATIO = 0.04
LASER_MAX_ASPECT = 2.20
LASER_MIN_COMPACT = 0.22
LASER_SCORE_TARGET_PIXELS = 18
LASER_PAPER_INSET_PX = 0
LASER_GATE_MIN_W = 12
LASER_GATE_MIN_H = 12

LASER_STATE_NO_TARGET = "NO_TARGET"
LASER_STATE_SEARCH_PAPER = "SEARCH_PAPER"
LASER_STATE_LOCKED = "LOCKED"
LASER_STATE_LOST = "LOST"

WARMUP_FRAMES = 5
DISPLAY_INTERVAL_MS = 200
PRINT_INTERVAL_MS = 1000
ERROR_RETRY_MS = 1000
LOOP_SLEEP_MS = 0
SHOW_DISPLAY = True

DISPLAY_TEXT_SCALE = 2.2
DISPLAY_TEXT_THICKNESS = 2
DISPLAY_LINE_HEIGHT = 42
DISPLAY_TEXT_X = 8
DISPLAY_TEXT_Y = 8
DISPLAY_CROSS_SIZE = 18
DISPLAY_CROSS_THICKNESS = 4
DISPLAY_RECT_THICKNESS = 4
DISPLAY_LABEL_SCALE = 2.0
DISPLAY_LABEL_THICKNESS = 2
DISPLAY_LABEL_OFFSET = 8

STATE_INIT = "INIT"
STATE_WARMUP = "WARMUP"
STATE_FULL_SCAN = "FULL_SCAN"
STATE_ROI_TRACK = "ROI_TRACK"
STATE_ROI_LOST = "ROI_LOST"
STATE_ERROR = "ERROR"

g_serial = None

COLOR_YELLOW = getattr(image, "COLOR_YELLOW", image.COLOR_WHITE)
COLOR_BLUE = getattr(image, "COLOR_BLUE", image.COLOR_WHITE)
COLOR_BLACK = getattr(image, "COLOR_BLACK", image.COLOR_WHITE)


def now_ms():
    return vision_common.now_ms()


def sleep_loop():
    if LOOP_SLEEP_MS > 0:
        time.sleep_ms(LOOP_SLEEP_MS)


def init_display():
    if not SHOW_DISPLAY:
        return None

    try:
        return display.Display()
    except Exception as exc:
        print("display disabled: {}".format(exc))
        return None


def ensure_dir(path):
    try:
        if not os.path.exists(path):
            makedirs = getattr(os, "makedirs", None)
            if makedirs is not None:
                makedirs(path)
            else:
                os.mkdir(path)
        return True
    except Exception as exc:
        print("mkdir failed {}: {}".format(path, exc))
        return False


def send_line(serial_dev, text):
    if serial_dev is None:
        return
    line = "{}\n".format(text)
    serial_dev.write_str(line)
    print("tx:", text)


def read_uart_lines(serial_dev, ctx):
    try:
        data = serial_dev.read()
    except Exception as exc:
        print("uart read failed:", exc)
        return []

    if not data:
        return []

    lines = []
    for byte in data:
        value = byte
        if not isinstance(value, int):
            value = ord(value)

        if value == 10 or value == 13:
            if len(ctx["line"]) > 0:
                lines.append(ctx["line"])
                ctx["line"] = ""
            continue

        if value < 32 or value > 126:
            continue

        if len(ctx["line"]) < LINE_BUF_LIMIT:
            ctx["line"] += chr(value)
        else:
            ctx["line"] = ""

    return lines


def parse_cap_command(line):
    parts = line.strip().split()
    if len(parts) != 2 or parts[0] != "CAP":
        return None

    try:
        request_id = int(parts[1])
    except Exception:
        return None

    if request_id < 0:
        return None

    return request_id


def clear_tracking_context(ctx, reason):
    ctx["roi"] = None
    ctx["last_yolo_rect"] = None
    ctx["last_yolo_seed_target"] = empty_uart_target()
    ctx["last_target"] = empty_target()
    reset_laser_context(ctx, LASER_STATE_NO_TARGET, reason)
    ctx["refine_miss"] = 0
    ctx["max_refine_miss"] = 0
    ctx["last_rescan_reason"] = reason


def save_capture(ctx, request_id):
    if not ensure_dir(CAPTURE_DIR):
        send_line(ctx.get("serial"), "CAP ERR {} mkdir_failed".format(request_id))
        return

    img = ctx.get("latest_img")
    if img is None:
        try:
            img = ctx["camera"].read()
            ctx["latest_img"] = img
        except Exception as exc:
            print("capture read failed:", exc)
            img = None

    if img is None:
        send_line(ctx.get("serial"), "CAP ERR {} no_frame".format(request_id))
        return

    filename = "v_{:06d}.jpg".format(request_id)
    path = os.path.join(CAPTURE_DIR, filename)
    try:
        img.save(path)
        ctx["capture_count"] += 1
        ctx["last_capture_file"] = filename
        send_line(ctx.get("serial"), "CAP OK {} {}".format(request_id, filename))
        print("saved:", path)
    except Exception as exc:
        ctx["capture_errors"] += 1
        print("save failed {}: {}".format(path, exc))
        send_line(ctx.get("serial"), "CAP ERR {} save_failed".format(request_id))


def process_uart_line(ctx, line, state):
    text = line.strip()
    ctx["rx_cmd_count"] += 1
    ctx["last_rx_line"] = text
    print("rx:", text)

    if text == "PING":
        send_line(ctx.get("serial"), "PONG")
        return state

    if text == "ROI RESET":
        clear_tracking_context(ctx, "uart_roi_reset")
        send_line(ctx.get("serial"), "ROI OK RESET")
        if state == STATE_WARMUP:
            return state
        return enter_state(ctx, state, STATE_FULL_SCAN, "uart_roi_reset")

    request_id = parse_cap_command(text)
    if request_id is not None:
        save_capture(ctx, request_id)
        return state

    send_line(ctx.get("serial"), "ERR CMD unknown")
    return state


def poll_uart_commands(ctx, state):
    serial_dev = ctx.get("serial")
    if (serial_dev is None) or (UART_ENABLE_RX is False):
        return state

    for line in read_uart_lines(serial_dev, ctx):
        state = process_uart_line(ctx, line, state)

    return state


def init_context():
    global g_serial

    g_serial = open_stm32_uart(enable_rx=UART_ENABLE_RX)
    model_path = vision_common.find_model_path()
    detector, detector_name = vision_common.init_detector(model_path)
    cam = camera.Camera(
        CAPTURE_WIDTH,
        CAPTURE_HEIGHT,
        detector.input_format(),
        fps=CAMERA_FPS,
        buff_num=CAMERA_BUFF_NUM,
    )
    disp = init_display()

    print("MaixCAM2 target vision UART2")
    print("uart={}".format(describe_stm32_uart()))
    print("camera={}x{} fps={} buff={}".format(CAPTURE_WIDTH, CAPTURE_HEIGHT, CAMERA_FPS, CAMERA_BUFF_NUM))
    print(
        "detector={} input={}x{} detect_on=high_res_auto_resize".format(
            detector_name,
            detector.input_width(),
            detector.input_height(),
        )
    )
    print("pipeline=1280x720_camera -> 640_yolo_roi -> roi_refine + laser_refine -> UART2_$P")
    print("protocol=$P,<seq>,<target_valid>,<target_x>,<target_y>,<laser_valid>,<laser_x>,<laser_y>,<area>*<cs> coords=0..639")

    now = now_ms()
    return {
        "serial": g_serial,
        "detector": detector,
        "detector_name": detector_name,
        "camera": cam,
        "display": disp,
        "state_enter_ms": now,
        "frame_count": 0,
        "fps": 0.0,
        "fps_window_frames": 0,
        "fps_window_ms": now,
        "last_display_ms": 0,
        "last_print_ms": 0,
        "roi": None,
        "last_yolo_rect": None,
        "last_yolo_seed_target": empty_uart_target(),
        "last_target": empty_target(),
        "last_laser": empty_laser(),
        "laser_state": LASER_STATE_NO_TARGET,
        "laser_gate": None,
        "laser_gate_source": "none",
        "laser_track_valid": 0,
        "laser_track_x": 0,
        "laser_track_y": 0,
        "laser_track_vx": 0,
        "laser_track_vy": 0,
        "laser_track_frame": -LASER_TRACK_KEEP_FRAMES,
        "last_rescan_reason": "startup",
        "last_error": "",
        "yolo_frames": 0,
        "yolo_hits": 0,
        "yolo_miss": 0,
        "refine_frames": 0,
        "refine_hits": 0,
        "refine_miss": 0,
        "max_refine_miss": 0,
        "roi_update_frame": -ROI_RESCAN_INTERVAL_FRAMES,
        "last_yolo_frame": -ROI_RESCAN_INTERVAL_FRAMES,
        "last_tx_seq": 0,
        "tx_ok_frames": 0,
        "tx_empty_frames": 0,
        "tx_seed_frames": 0,
        "warmup_left": WARMUP_FRAMES,
        "line": "",
        "latest_img": None,
        "rx_cmd_count": 0,
        "last_rx_line": "-",
        "capture_count": 0,
        "capture_errors": 0,
        "last_capture_file": "-",
    }


def enter_state(ctx, current, next_state, reason=""):
    if current != next_state:
        if reason:
            print("state {} -> {}: {}".format(current, next_state, reason))
        else:
            print("state {} -> {}".format(current, next_state))
        if ctx is not None:
            ctx["state_enter_ms"] = now_ms()
    return next_state


def update_frame_stats(ctx):
    now = now_ms()
    ctx["frame_count"] += 1
    ctx["fps_window_frames"] += 1

    start = ctx.get("fps_window_ms", 0)
    if now > 0 and start > 0:
        elapsed = now - start
        if elapsed >= 1000:
            ctx["fps"] = (ctx["fps_window_frames"] * 1000.0) / float(elapsed)
            ctx["fps_window_frames"] = 0
            ctx["fps_window_ms"] = now


def interval_due(ctx, key, interval_ms):
    now = now_ms()
    last = ctx.get(key, 0)
    if last == 0 or (now - last) >= interval_ms:
        ctx[key] = now
        return True
    return False


def clamp(value, min_value, max_value):
    try:
        number = int(value)
    except Exception:
        number = 0

    if number < min_value:
        return min_value
    if number > max_value:
        return max_value
    return number


def clamp_float(value, min_value, max_value):
    try:
        number = float(value)
    except Exception:
        number = 0.0

    if number < min_value:
        return min_value
    if number > max_value:
        return max_value
    return number


def img_width(img):
    try:
        return int(img.width())
    except Exception:
        return CAPTURE_WIDTH


def img_height(img):
    try:
        return int(img.height())
    except Exception:
        return CAPTURE_HEIGHT


def obj_area(obj):
    width = max(0, int(getattr(obj, "w", 0)))
    height = max(0, int(getattr(obj, "h", 0)))
    return width * height


def rect_area(rect):
    if rect is None:
        return 0
    return max(0, int(rect.get("w", 0))) * max(0, int(rect.get("h", 0)))


def rect_center(rect):
    return rect["x"] + (rect["w"] // 2), rect["y"] + (rect["h"] // 2)


def rect_corners(rect):
    x0 = rect["x"]
    y0 = rect["y"]
    x1 = rect["x"] + rect["w"]
    y1 = rect["y"] + rect["h"]
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def average_points_center(points, fallback_rect=None):
    sum_x = 0.0
    sum_y = 0.0
    count = 0
    if points is not None:
        for point in points:
            try:
                x = point[0]
                y = point[1]
            except Exception:
                continue
            sum_x += float(x)
            sum_y += float(y)
            count += 1

    if count <= 0:
        if fallback_rect is not None:
            return rect_center(fallback_rect)
        return 0, 0

    return int(sum_x / float(count)), int(sum_y / float(count))


def normalized_quad_points(quad):
    points = []
    if quad is None:
        return points

    for point in quad:
        try:
            points.append((float(point[0]), float(point[1])))
        except Exception:
            continue
        if len(points) >= 4:
            break
    return points


def ordered_quad_points(points):
    if points is None or len(points) < 4:
        return None

    top_left = min(points, key=lambda p: p[0] + p[1])
    bottom_right = max(points, key=lambda p: p[0] + p[1])
    top_right = max(points, key=lambda p: p[0] - p[1])
    bottom_left = min(points, key=lambda p: p[0] - p[1])

    ordered = [top_left, top_right, bottom_right, bottom_left]
    if len(set(ordered)) < 4:
        ordered = sorted(points, key=lambda p: p[1])
        top = sorted(ordered[:2], key=lambda p: p[0])
        bottom = sorted(ordered[2:4], key=lambda p: p[0])
        ordered = [top[0], top[1], bottom[1], bottom[0]]

    return ordered


def line_intersection(a, b, c, d):
    x1, y1 = a
    x2, y2 = b
    x3, y3 = c
    x4, y4 = d
    denom = ((x1 - x2) * (y3 - y4)) - ((y1 - y2) * (x3 - x4))
    if abs(denom) < 0.000001:
        return None

    det_ab = (x1 * y2) - (y1 * x2)
    det_cd = (x3 * y4) - (y3 * x4)
    px = ((det_ab * (x3 - x4)) - ((x1 - x2) * det_cd)) / denom
    py = ((det_ab * (y3 - y4)) - ((y1 - y2) * det_cd)) / denom
    return px, py


def point_reasonably_inside_rect(point, rect):
    if point is None or rect is None:
        return True

    x, y = point
    margin_x = max(4.0, float(rect["w"]) * 0.20)
    margin_y = max(4.0, float(rect["h"]) * 0.20)
    return (
        x >= (float(rect["x"]) - margin_x)
        and x <= (float(rect["x"] + rect["w"]) + margin_x)
        and y >= (float(rect["y"]) - margin_y)
        and y <= (float(rect["y"] + rect["h"]) + margin_y)
    )


def quad_center(quad, fallback_rect=None):
    points = normalized_quad_points(quad)
    if len(points) < 4:
        return average_points_center(points, fallback_rect)

    ordered = ordered_quad_points(points)
    if ordered is not None:
        center = line_intersection(ordered[0], ordered[2], ordered[1], ordered[3])
        if center is not None and point_reasonably_inside_rect(center, fallback_rect):
            return int(center[0]), int(center[1])

    return average_points_center(points, fallback_rect)


def trusted_quad_center_for_rect(rect):
    if rect is None:
        return None

    points = normalized_quad_points(rect.get("quad"))
    if len(points) < 4:
        return None

    ordered = ordered_quad_points(points)
    if ordered is None:
        return None

    center = line_intersection(ordered[0], ordered[2], ordered[1], ordered[3])
    if center is None or not point_reasonably_inside_rect(center, rect):
        return None

    bbox_cx, bbox_cy = rect_center(rect)
    max_dx = max(6.0, float(rect["w"]) * 0.22)
    max_dy = max(6.0, float(rect["h"]) * 0.22)
    if abs(center[0] - float(bbox_cx)) > max_dx or abs(center[1] - float(bbox_cy)) > max_dy:
        return None

    return int(center[0]), int(center[1])


def target_center_from_black_rect(rect):
    if rect is None:
        return 0, 0, "none"

    center = trusted_quad_center_for_rect(rect)
    if center is not None:
        cx, cy = center
        return cx, cy, "quad_center"

    cx, cy = rect_center(rect)
    return cx, cy, "bbox_center"


def geometry_center(rect):
    quad = rect.get("quad") if rect is not None else None
    if quad is not None:
        return quad_center(quad, rect)

    center = rect.get("blob_center") if rect is not None else None
    if center is not None:
        return int(center[0]), int(center[1])

    return rect_center(rect)


def clamp_rect(rect, width, height):
    if rect is None or width <= 0 or height <= 0:
        return None

    x0 = clamp(rect.get("x", 0), 0, width - 1)
    y0 = clamp(rect.get("y", 0), 0, height - 1)
    x1 = clamp(rect.get("x", 0) + rect.get("w", 0), x0 + 1, width)
    y1 = clamp(rect.get("y", 0) + rect.get("h", 0), y0 + 1, height)
    return {"x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0}


def rect_from_center(cx, cy, width, height, img_width_value, img_height_value):
    width = max(ROI_TRACK_MIN_W, int(width))
    height = max(ROI_TRACK_MIN_H, int(height))
    width = min(width, img_width_value)
    height = min(height, img_height_value)

    x0 = int(cx - (width // 2))
    y0 = int(cy - (height // 2))
    if x0 < 0:
        x0 = 0
    if y0 < 0:
        y0 = 0
    if x0 + width > img_width_value:
        x0 = img_width_value - width
    if y0 + height > img_height_value:
        y0 = img_height_value - height

    return {"x": x0, "y": y0, "w": width, "h": height}


def rect_around_point(cx, cy, width, height, img_width_value, img_height_value):
    width = min(max(1, int(width)), img_width_value)
    height = min(max(1, int(height)), img_height_value)

    x0 = int(cx - (width // 2))
    y0 = int(cy - (height // 2))
    if x0 < 0:
        x0 = 0
    if y0 < 0:
        y0 = 0
    if x0 + width > img_width_value:
        x0 = img_width_value - width
    if y0 + height > img_height_value:
        y0 = img_height_value - height

    return {"x": x0, "y": y0, "w": width, "h": height}


def rect_from_scaled_rect(rect, scale_x, scale_y, img_width_value, img_height_value):
    if rect is None:
        return None

    cx, cy = rect_center(rect)
    width = int(float(rect["w"]) * float(scale_x))
    height = int(float(rect["h"]) * float(scale_y))
    return rect_around_point(cx, cy, width, height, img_width_value, img_height_value)


def rect_union(a, b):
    if a is None:
        return b
    if b is None:
        return a

    x0 = min(a["x"], b["x"])
    y0 = min(a["y"], b["y"])
    x1 = max(a["x"] + a["w"], b["x"] + b["w"])
    y1 = max(a["y"] + a["h"], b["y"] + b["h"])
    return {"x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0}


def rect_contains_point(rect, x, y):
    if rect is None:
        return False
    return (
        x >= rect["x"]
        and y >= rect["y"]
        and x < (rect["x"] + rect["w"])
        and y < (rect["y"] + rect["h"])
    )


def rect_intersection_area(a, b):
    if a is None or b is None:
        return 0
    x0 = max(a["x"], b["x"])
    y0 = max(a["y"], b["y"])
    x1 = min(a["x"] + a["w"], b["x"] + b["w"])
    y1 = min(a["y"] + a["h"], b["y"] + b["h"])
    if x1 <= x0 or y1 <= y0:
        return 0
    return (x1 - x0) * (y1 - y0)


def rect_intersection(a, b):
    if a is None or b is None:
        return None

    x0 = max(a["x"], b["x"])
    y0 = max(a["y"], b["y"])
    x1 = min(a["x"] + a["w"], b["x"] + b["w"])
    y1 = min(a["y"] + a["h"], b["y"] + b["h"])
    if x1 <= x0 or y1 <= y0:
        return None
    return {"x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0}


def inset_rect(rect, x_ratio, y_ratio):
    x_inset = int(rect["w"] * x_ratio)
    y_inset = int(rect["h"] * y_ratio)
    w = rect["w"] - (2 * x_inset)
    h = rect["h"] - (2 * y_inset)
    if w <= 0 or h <= 0:
        return None
    return {
        "x": rect["x"] + x_inset,
        "y": rect["y"] + y_inset,
        "w": w,
        "h": h,
    }


def inset_rect_by_px(rect, inset_px):
    if rect is None:
        return None

    inset = max(0, int(inset_px))
    w = rect["w"] - (2 * inset)
    h = rect["h"] - (2 * inset)
    if w <= 0 or h <= 0:
        return None

    return {
        "x": rect["x"] + inset,
        "y": rect["y"] + inset,
        "w": w,
        "h": h,
    }


def blob_attr_value(blob, names, index, default=None):
    for name in names:
        try:
            value = getattr(blob, name)
            if callable(value):
                value = value()
            return value
        except Exception:
            pass

    try:
        return blob[index]
    except Exception:
        return default


def blob_rect(blob, width, height):
    x = blob_attr_value(blob, ("x",), 0, 0)
    y = blob_attr_value(blob, ("y",), 1, 0)
    w = blob_attr_value(blob, ("w", "width"), 2, 0)
    h = blob_attr_value(blob, ("h", "height"), 3, 0)
    return clamp_rect({"x": int(x), "y": int(y), "w": int(w), "h": int(h)}, width, height)


def normalize_corner(point):
    try:
        return int(point[0]), int(point[1])
    except Exception:
        return None


def blob_corners(blob, rect):
    corners = None
    try:
        corners = blob.corners()
    except Exception:
        try:
            corners = getattr(blob, "corners")
            if callable(corners):
                corners = corners()
        except Exception:
            corners = None

    quad = []
    if corners is not None:
        for point in corners:
            normalized = normalize_corner(point)
            if normalized is not None:
                quad.append(normalized)
            if len(quad) >= 4:
                break

    if len(quad) >= 4:
        return quad

    return None


def attach_blob_geometry(rect, blob):
    if rect is None:
        return None

    quad = blob_corners(blob, rect)
    if quad is not None:
        rect["quad"] = quad
    rect["blob_center"] = blob_center(blob, rect)
    return rect


def blob_pixels(blob, rect):
    value = blob_attr_value(blob, ("pixels",), 4, None)
    if value is None:
        return rect_area(rect)
    try:
        return max(1, int(value))
    except Exception:
        return rect_area(rect)


def blob_center(blob, rect):
    cx = blob_attr_value(blob, ("cx",), 5, None)
    cy = blob_attr_value(blob, ("cy",), 6, None)
    if cx is None or cy is None:
        return rect_center(rect)
    try:
        return int(cx), int(cy)
    except Exception:
        return rect_center(rect)


def safe_find_blobs(
    img,
    thresholds,
    roi=None,
    pixels_threshold=10,
    area_threshold=10,
    merge=True,
    margin=0,
    invert=False,
):
    kwargs = {
        "pixels_threshold": pixels_threshold,
        "area_threshold": area_threshold,
    }
    if invert:
        kwargs["invert"] = True
    if roi is not None:
        kwargs["roi"] = [roi["x"], roi["y"], roi["w"], roi["h"]]

    if merge is not None:
        kwargs_with_merge = dict(kwargs)
        kwargs_with_merge["merge"] = merge
        kwargs_with_merge["margin"] = margin
        try:
            return img.find_blobs(thresholds, **kwargs_with_merge), ""
        except TypeError:
            pass
        except Exception as exc:
            return [], str(exc)

    try:
        return img.find_blobs(thresholds, **kwargs), ""
    except Exception as exc:
        return [], str(exc)


def select_best_object(objects):
    return vision_common.select_best_yolo_object(objects, min_area=MIN_YOLO_AREA)


def rect_from_obj(obj, width, height):
    x = clamp(getattr(obj, "x", 0), 0, width - 1)
    y = clamp(getattr(obj, "y", 0), 0, height - 1)
    w = clamp(getattr(obj, "w", 0), 0, width - x)
    h = clamp(getattr(obj, "h", 0), 0, height - y)
    if w <= 0 or h <= 0:
        return None
    return {"x": x, "y": y, "w": w, "h": h}


def make_roi_from_rect(rect, width, height):
    if rect is None:
        return None

    pad = max(ROI_MIN_PADDING, int(max(rect["w"], rect["h"]) * ROI_PADDING_SCALE))
    x0 = clamp(rect["x"] - pad, 0, width - 1)
    y0 = clamp(rect["y"] - pad, 0, height - 1)
    x1 = clamp(rect["x"] + rect["w"] + pad, 0, width)
    y1 = clamp(rect["y"] + rect["h"] + pad, 0, height)
    roi = {"x": x0, "y": y0, "w": x1 - x0, "h": y1 - y0, "padding": pad}

    if roi["w"] < ROI_MIN_SIZE or roi["h"] < ROI_MIN_SIZE:
        return None
    return roi


def make_black_search_roi(roi, yolo_rect, width, height):
    search_roi = clamp_rect(roi, width, height)
    yolo_search = rect_from_scaled_rect(
        yolo_rect,
        BLACK_YOLO_SEARCH_SCALE_X,
        BLACK_YOLO_SEARCH_SCALE_Y,
        width,
        height,
    )
    if yolo_search is not None:
        search_roi = rect_union(search_roi, yolo_search)

    search_roi = clamp_rect(search_roi, width, height)
    if search_roi is None or search_roi["w"] < ROI_MIN_SIZE or search_roi["h"] < ROI_MIN_SIZE:
        return None
    return search_roi


def empty_target():
    return {
        "valid": 0,
        "x": 0,
        "y": 0,
        "quality": 0.0,
        "source": "none",
        "reason": "",
        "black_rect": None,
        "paper_rect": None,
    }


def empty_laser():
    return {
        "valid": 0,
        "x": 0,
        "y": 0,
        "quality": 0.0,
        "area": 0,
        "source": "none",
        "reason": "",
        "rect": None,
        "state": LASER_STATE_NO_TARGET,
        "gate": None,
        "gate_source": "none",
    }


def reset_laser_context(ctx, state=LASER_STATE_NO_TARGET, reason="no_target"):
    laser = empty_laser()
    laser["state"] = state
    laser["reason"] = reason
    if ctx is not None:
        ctx["last_laser"] = laser
        ctx["laser_state"] = state
        ctx["laser_gate"] = None
        ctx["laser_gate_source"] = "none"
        ctx["laser_track_valid"] = 0
        ctx["laser_track_x"] = 0
        ctx["laser_track_y"] = 0
        ctx["laser_track_vx"] = 0
        ctx["laser_track_vy"] = 0
        ctx["laser_track_frame"] = int(ctx.get("frame_count", 0)) - LASER_TRACK_KEEP_FRAMES
    return laser


def update_laser_context(ctx, laser, state, gate=None, gate_source="none"):
    if laser is None:
        laser = empty_laser()
    laser["state"] = state
    laser["gate"] = gate
    laser["gate_source"] = gate_source
    if ctx is not None:
        ctx["laser_state"] = state
        ctx["laser_gate"] = gate
        ctx["laser_gate_source"] = gate_source
        if laser.get("valid", 0) != 0:
            if ctx.get("laser_track_valid", 0) != 0:
                ctx["laser_track_vx"] = int(laser["x"]) - int(ctx.get("laser_track_x", laser["x"]))
                ctx["laser_track_vy"] = int(laser["y"]) - int(ctx.get("laser_track_y", laser["y"]))
            else:
                ctx["laser_track_vx"] = 0
                ctx["laser_track_vy"] = 0
            ctx["laser_track_valid"] = 1
            ctx["laser_track_x"] = int(laser["x"])
            ctx["laser_track_y"] = int(laser["y"])
            ctx["laser_track_frame"] = int(ctx.get("frame_count", 0))
    return laser


def black_frame_score(rect, roi):
    if rect is None or roi is None:
        return -1.0

    if rect["w"] < 40 or rect["h"] < 30:
        return -1.0

    aspect = float(rect["w"]) / float(max(1, rect["h"]))
    if aspect < 0.80 or aspect > 2.60:
        return -1.0

    roi_area = max(1, rect_area(roi))
    area_ratio = float(rect_area(rect)) / float(roi_area)
    if area_ratio < 0.025 or area_ratio > 0.90:
        return -1.0

    roi_cx, roi_cy = rect_center(roi)
    cx, cy = geometry_center(rect)
    dx = abs(cx - roi_cx) / float(max(1, roi["w"]))
    dy = abs(cy - roi_cy) / float(max(1, roi["h"]))
    center_score = clamp_float(1.0 - ((dx + dy) * 1.6), 0.0, 1.0)
    aspect_score = clamp_float(1.0 - (abs(aspect - 1.55) / 1.55), 0.0, 1.0)
    size_score = clamp_float(area_ratio / 0.20, 0.0, 1.0)
    return (0.45 * size_score) + (0.35 * aspect_score) + (0.20 * center_score)


def black_frame_image_area_reason(rect, width, height):
    frame_area = max(1, int(width) * int(height))
    ratio = float(rect_area(rect)) / float(frame_area)
    if ratio < BLACK_FRAME_MIN_IMAGE_AREA_RATIO:
        return "black_frame_image_area_small"
    if ratio > BLACK_FRAME_MAX_IMAGE_AREA_RATIO:
        return "black_frame_image_area_large"
    return ""


def black_pixel_ratio_in_roi(img, roi, width, height):
    roi = clamp_rect(roi, width, height)
    if roi is None or rect_area(roi) <= 0:
        return 0.0, ""

    blobs, err = safe_find_blobs(
        img,
        BLACK_THRESHOLDS,
        roi=roi,
        pixels_threshold=1,
        area_threshold=1,
        merge=True,
        margin=0,
    )
    if err:
        return 0.0, err

    pixels = 0
    for blob in blobs:
        rect = blob_rect(blob, width, height)
        pixels += blob_pixels(blob, rect)

    return clamp_float(float(pixels) / float(max(1, rect_area(roi))), 0.0, 1.0), ""


def black_hollow_score(img, rect, width, height):
    rect = clamp_rect(rect, width, height)
    if rect is None:
        return -1.0, "black_hollow_no_rect"
    if rect["w"] < 40 or rect["h"] < 30:
        return -1.0, "black_hollow_small"

    min_side = min(rect["w"], rect["h"])
    edge = clamp(int(float(min_side) * 0.16), 5, 28)
    if rect["w"] <= edge * 4 or rect["h"] <= edge * 4:
        return -1.0, "black_hollow_small"

    x = rect["x"]
    y = rect["y"]
    w = rect["w"]
    h = rect["h"]
    edge_rois = [
        {"x": x, "y": y, "w": w, "h": edge},
        {"x": x, "y": y + h - edge, "w": w, "h": edge},
        {"x": x, "y": y, "w": edge, "h": h},
        {"x": x + w - edge, "y": y, "w": edge, "h": h},
    ]

    ratios = []
    for edge_roi in edge_rois:
        ratio, err = black_pixel_ratio_in_roi(img, edge_roi, width, height)
        if err:
            return -1.0, "black_hollow_blob_error"
        ratios.append(ratio)

    edge_hits = 0
    for ratio in ratios:
        if ratio >= BLACK_HOLLOW_MIN_EDGE_RATIO:
            edge_hits += 1

    horizontal_hits = 0
    if ratios[0] >= BLACK_HOLLOW_MIN_EDGE_RATIO:
        horizontal_hits += 1
    if ratios[1] >= BLACK_HOLLOW_MIN_EDGE_RATIO:
        horizontal_hits += 1

    vertical_hits = 0
    if ratios[2] >= BLACK_HOLLOW_MIN_EDGE_RATIO:
        vertical_hits += 1
    if ratios[3] >= BLACK_HOLLOW_MIN_EDGE_RATIO:
        vertical_hits += 1

    if edge_hits < BLACK_HOLLOW_MIN_EDGES or horizontal_hits <= 0 or vertical_hits <= 0:
        return -1.0, "black_hollow_edge_low"

    inner = inset_rect_by_px(rect, edge * 2)
    inner = clamp_rect(inner, width, height)
    if inner is None or inner["w"] < 8 or inner["h"] < 8:
        return -1.0, "black_hollow_inner_small"

    inner_ratio, err = black_pixel_ratio_in_roi(img, inner, width, height)
    if err:
        return -1.0, "black_hollow_blob_error"
    edge_score = clamp_float(
        sum(ratios) / float(max(1, len(ratios) * BLACK_HOLLOW_MIN_EDGE_RATIO * 4.0)),
        0.0,
        1.0,
    )
    inner_score = clamp_float(1.0 - (inner_ratio / BLACK_HOLLOW_INNER_MAX_RATIO), 0.0, 1.0)
    hit_score = clamp_float(float(edge_hits) / 4.0, 0.0, 1.0)
    return (0.45 * edge_score) + (0.35 * hit_score) + (0.20 * inner_score), "black_hollow_ok"


def black_frame_component_for_union(rect, roi, width, height):
    if rect is None or roi is None:
        return False
    if rect_area(rect) < BLACK_BLOB_AREA_THRESHOLD:
        return False

    frame_area = max(1, int(width) * int(height))
    if float(rect_area(rect)) / float(frame_area) > BLACK_FRAME_MAX_IMAGE_AREA_RATIO:
        return False

    roi_cx, roi_cy = rect_center(roi)
    cx, cy = geometry_center(rect)
    max_dx = float(max(1, roi["w"])) * 0.55
    max_dy = float(max(1, roi["h"])) * 0.55
    if abs(cx - roi_cx) > max_dx or abs(cy - roi_cy) > max_dy:
        return False

    return True


def select_black_frame(img, roi, width, height):
    blobs, err = safe_find_blobs(
        img,
        BLACK_THRESHOLDS,
        roi=roi,
        pixels_threshold=BLACK_BLOB_PIXELS_THRESHOLD,
        area_threshold=BLACK_BLOB_AREA_THRESHOLD,
        merge=False,
        margin=0,
    )
    if err:
        return None, 0.0, "black_blob_error"

    rects = []
    best = None
    best_score = -1.0
    reject_reason = "black_frame_miss"

    for blob in blobs:
        rect = attach_blob_geometry(blob_rect(blob, width, height), blob)
        if rect is None or rect_area(rect) <= 0:
            continue
        rects.append(rect)

        area_reason = black_frame_image_area_reason(rect, width, height)
        if area_reason:
            reject_reason = area_reason
            continue

        score = black_frame_score(rect, roi)
        if score < 0.0:
            reject_reason = "black_frame_score_low"
            continue
        hollow_score, hollow_reason = black_hollow_score(img, rect, width, height)
        if hollow_score < 0.0:
            reject_reason = hollow_reason
            continue
        score = (0.65 * score) + (0.35 * hollow_score)
        if score > best_score:
            best_score = score
            best = rect

    if best is not None and best_score >= 0.35:
        return best, best_score, "black_frame_hollow_blob"

    # Some tape frames return as separate edge blobs. A conservative union keeps
    # the probe usable without adding a full contour pipeline.
    union = None
    for rect in rects:
        if not black_frame_component_for_union(rect, roi, width, height):
            continue
        union = rect_union(union, rect)

    union = clamp_rect(union, width, height)
    if union is None:
        return None, 0.0, reject_reason

    union_area_reason = black_frame_image_area_reason(union, width, height)
    if union_area_reason:
        return None, 0.0, union_area_reason

    union_score = black_frame_score(union, roi)
    if union_score < 0.0:
        return None, 0.0, "black_frame_score_low"

    union_hollow_score, union_hollow_reason = black_hollow_score(img, union, width, height)
    if union_hollow_score < 0.0:
        return None, 0.0, union_hollow_reason

    union_score = (0.65 * union_score) + (0.35 * union_hollow_score)
    if union_score >= 0.35:
        return union, union_score, "black_frame_hollow_union"

    return None, 0.0, reject_reason


def laser_rect_usable(rect):
    return rect is not None and rect["w"] >= LASER_GATE_MIN_W and rect["h"] >= LASER_GATE_MIN_H


def inset_rect_px(rect, inset_px, width, height):
    rect = clamp_rect(rect, width, height)
    if rect is None:
        return None

    inset = max(0, int(inset_px))
    if inset <= 0:
        return rect if laser_rect_usable(rect) else None

    if rect["w"] <= (2 * inset + LASER_GATE_MIN_W) or rect["h"] <= (2 * inset + LASER_GATE_MIN_H):
        return rect if laser_rect_usable(rect) else None

    gate = {
        "x": rect["x"] + inset,
        "y": rect["y"] + inset,
        "w": rect["w"] - (2 * inset),
        "h": rect["h"] - (2 * inset),
    }
    gate = clamp_rect(gate, width, height)
    return gate if laser_rect_usable(gate) else None


def laser_gate_rect_from_target(target, width, height):
    if target is None or target.get("valid", 0) == 0:
        return None, "none", "no_target"

    rect = target.get("paper_rect")
    gate = inset_rect_px(rect, LASER_PAPER_INSET_PX, width, height)
    if laser_rect_usable(gate):
        return gate, "paper_rect", "paper_gate"

    return None, "none", "no_paper_gate"


def append_laser_roi(rois, name, rect, width, height, gate_rect=None):
    roi = clamp_rect(rect, width, height)
    if gate_rect is not None:
        roi = rect_intersection(roi, gate_rect)
    if roi is None or roi["w"] < 4 or roi["h"] < 4:
        return

    rois.append((name, roi))


def laser_search_rois(img, ctx, gate_rect, gate_source):
    width = img_width(img)
    height = img_height(img)
    rois = []
    if gate_rect is None:
        return rois

    if ctx is not None and ctx.get("laser_track_valid", 0) != 0:
        age_frames = int(ctx.get("frame_count", 0)) - int(ctx.get("laser_track_frame", -LASER_TRACK_KEEP_FRAMES))
        if 0 <= age_frames <= LASER_TRACK_KEEP_FRAMES:
            pred_x = int(float(ctx.get("laser_track_x", 0)) + (float(ctx.get("laser_track_vx", 0)) * LASER_TRACK_PREDICT_GAIN))
            pred_y = int(float(ctx.get("laser_track_y", 0)) + (float(ctx.get("laser_track_vy", 0)) * LASER_TRACK_PREDICT_GAIN))
            pred_x = clamp(pred_x, 0, width - 1)
            pred_y = clamp(pred_y, 0, height - 1)
            if rect_contains_point(gate_rect, pred_x, pred_y):
                append_laser_roi(
                    rois,
                    "laser_predict",
                    rect_around_point(
                        pred_x,
                        pred_y,
                        LASER_TRACK_ROI_SIZE,
                        LASER_TRACK_ROI_SIZE,
                        width,
                        height,
                    ),
                    width,
                    height,
                    gate_rect,
                )

    last_laser = ctx.get("last_laser", empty_laser()) if ctx is not None else empty_laser()
    if last_laser.get("valid", 0) != 0 and rect_contains_point(gate_rect, last_laser["x"], last_laser["y"]):
        append_laser_roi(
            rois,
            "laser_last",
            rect_around_point(
                last_laser["x"],
                last_laser["y"],
                LASER_TRACK_ROI_SIZE,
                LASER_TRACK_ROI_SIZE,
                width,
                height,
            ),
            width,
            height,
            gate_rect,
        )

    append_laser_roi(rois, gate_source, gate_rect, width, height, gate_rect)
    return rois


def laser_candidate_score(rect, pixels, area, aspect, compact, center_x, center_y, search_roi, max_side, local_search):
    long_side = max(rect["w"], rect["h"])
    compact_score = clamp_float(compact, 0.0, 1.0)
    round_score = clamp_float(1.0 / float(max(1.0, aspect)), 0.0, 1.0)
    size_score = clamp_float(float(pixels) / float(LASER_SCORE_TARGET_PIXELS), 0.0, 1.0)
    side_score = clamp_float(1.0 - (float(long_side) / float(max(1, max_side)) * 0.55), 0.0, 1.0)

    if local_search != 0 and search_roi is not None:
        roi_cx, roi_cy = rect_center(search_roi)
        dx = abs(float(center_x) - float(roi_cx)) / float(max(1, search_roi["w"]))
        dy = abs(float(center_y) - float(roi_cy)) / float(max(1, search_roi["h"]))
        proximity_score = clamp_float(1.0 - ((dx + dy) * 2.0), 0.0, 1.0)
        return (
            (0.30 * compact_score)
            + (0.25 * round_score)
            + (0.20 * size_score)
            + (0.15 * proximity_score)
            + (0.10 * side_score)
        )

    return (
        (0.35 * compact_score)
        + (0.30 * round_score)
        + (0.20 * size_score)
        + (0.15 * side_score)
    )


def detect_laser_in_roi(img, search_roi, source, gate_rect):
    if search_roi is None or search_roi["w"] < 4 or search_roi["h"] < 4:
        laser = empty_laser()
        laser["reason"] = "no_laser_roi"
        return laser
    if gate_rect is None:
        laser = empty_laser()
        laser["reason"] = "no_paper_gate"
        return laser

    width = img_width(img)
    height = img_height(img)
    blobs, err = safe_find_blobs(
        img,
        LASER_THRESHOLDS,
        roi=search_roi,
        pixels_threshold=LASER_BLOB_PIXELS_THRESHOLD,
        area_threshold=LASER_BLOB_AREA_THRESHOLD,
        merge=True,
        margin=LASER_MERGE_MARGIN,
        invert=LASER_INVERT,
    )
    if err:
        laser = empty_laser()
        laser["reason"] = "laser_blob_error"
        return laser

    best = None
    best_score = -1.0
    gate_area = max(1, rect_area(gate_rect))
    local_search = 1 if (source == "laser_last" or source == "laser_predict") else 0
    max_area_ratio = LASER_TRACK_MAX_AREA_RATIO if local_search != 0 else LASER_MAX_AREA_RATIO
    max_side = LASER_TRACK_MAX_SIDE if local_search != 0 else LASER_MAX_SIDE
    max_aspect = LASER_TRACK_MAX_ASPECT if local_search != 0 else LASER_MAX_ASPECT
    min_compact = LASER_TRACK_MIN_COMPACT if local_search != 0 else LASER_MIN_COMPACT
    area_base = rect_area(search_roi) if local_search != 0 else gate_area
    max_area = max(LASER_BLOB_AREA_THRESHOLD, int(float(max(1, area_base)) * max_area_ratio))
    reject_reason = "laser_miss"

    for blob in blobs:
        rect = attach_blob_geometry(blob_rect(blob, width, height), blob)
        if rect is None:
            continue

        cx, cy = geometry_center(rect)
        if not rect_contains_point(gate_rect, cx, cy):
            reject_reason = "outside_paper"
            continue

        area = rect_area(rect)
        if area < LASER_BLOB_AREA_THRESHOLD:
            reject_reason = "laser_area_small"
            continue
        if area > max_area:
            reject_reason = "laser_area_large"
            continue
        if rect["w"] > max_side or rect["h"] > max_side:
            reject_reason = "laser_side_large"
            continue

        long_side = max(rect["w"], rect["h"])
        short_side = max(1, min(rect["w"], rect["h"]))
        aspect = float(long_side) / float(short_side)
        if aspect > max_aspect:
            reject_reason = "laser_streak"
            continue

        pixels = blob_pixels(blob, rect)
        compact = float(pixels) / float(max(1, area))
        if compact < min_compact:
            reject_reason = "laser_not_compact"
            continue

        center_x, center_y = geometry_center(rect)
        score = laser_candidate_score(
            rect,
            pixels,
            area,
            aspect,
            compact,
            center_x,
            center_y,
            search_roi,
            max_side,
            local_search,
        )
        if score > best_score:
            best_score = score
            best = {
                "rect": rect,
                "pixels": pixels,
                "area": area,
                "compact": compact,
                "aspect": aspect,
                "center_x": center_x,
                "center_y": center_y,
                "score": score,
            }

    if best is None:
        laser = empty_laser()
        laser["reason"] = reject_reason
        return laser

    cx = best["center_x"]
    cy = best["center_y"]
    quality = 0.45 + (0.35 * clamp_float(float(best["pixels"]) / float(max_area), 0.0, 1.0))
    quality += 0.20 * clamp_float(best["compact"], 0.0, 1.0)
    quality = clamp_float(quality, 0.0, 1.0)
    return {
        "valid": 1,
        "x": cx,
        "y": cy,
        "quality": quality,
        "area": best["area"],
        "source": source,
        "reason": "laser_blob_point",
        "rect": best["rect"],
    }


def detect_laser(img, ctx, target=None):
    width = img_width(img)
    height = img_height(img)
    gate_rect, gate_source, gate_reason = laser_gate_rect_from_target(target, width, height)
    if gate_rect is None:
        laser = empty_laser()
        laser["source"] = "paper_gate"
        laser["reason"] = gate_reason
        return update_laser_context(ctx, laser, LASER_STATE_NO_TARGET, None, gate_source)

    if ctx is not None:
        ctx["laser_state"] = LASER_STATE_SEARCH_PAPER
        ctx["laser_gate"] = gate_rect
        ctx["laser_gate_source"] = gate_source

    last_reason = "laser_miss"
    for source, search_roi in laser_search_rois(img, ctx, gate_rect, gate_source):
        laser = detect_laser_in_roi(img, search_roi, source, gate_rect)
        if laser.get("valid", 0) != 0:
            return update_laser_context(ctx, laser, LASER_STATE_LOCKED, gate_rect, gate_source)
        last_reason = "{}:{}".format(source, laser.get("reason", "laser_miss"))

    laser = empty_laser()
    laser["reason"] = last_reason
    laser["source"] = gate_source
    return update_laser_context(ctx, laser, LASER_STATE_LOST, gate_rect, gate_source)


def make_target(valid, x, y, quality, source, reason, black_rect=None, paper_rect=None):
    return {
        "valid": int(valid),
        "x": int(x),
        "y": int(y),
        "quality": float(quality),
        "source": source,
        "reason": reason,
        "black_rect": black_rect,
        "paper_rect": paper_rect,
    }


def empty_uart_target():
    return {
        "valid": 0,
        "x": 0,
        "y": 0,
        "dx": 0,
        "dy": 0,
        "area": 0,
    }


def empty_protocol_point():
    return {
        "valid": 0,
        "x": 0,
        "y": 0,
    }


def empty_uart_pair():
    return {
        "valid": 0,
        "target_valid": 0,
        "target_x": 0,
        "target_y": 0,
        "laser_valid": 0,
        "laser_x": 0,
        "laser_y": 0,
        "dx": 0,
        "dy": 0,
        "area": 0,
    }


def map_coord_to_protocol(value, capture_size):
    max_input = max(1, int(capture_size) - 1)
    number = vision_common.clamp_int(value, 0, max_input)
    max_output = PROTOCOL_SIZE - 1
    mapped = ((number * max_output) + (max_input // 2)) // max_input
    return vision_common.clamp_int(mapped, 0, max_output)


def protocol_area_from_rect(rect):
    if rect is None:
        return 0

    area = rect_area(rect)
    source_area = max(1, (CAPTURE_WIDTH - 1) * (CAPTURE_HEIGHT - 1))
    scaled_area = (area * (PROTOCOL_SIZE - 1) * (PROTOCOL_SIZE - 1)) // source_area
    return vision_common.clamp_int(scaled_area, 0, 65535)


def make_protocol_point_from_center(valid, x, y):
    if valid == 0:
        return empty_protocol_point()

    out_x = map_coord_to_protocol(x, CAPTURE_WIDTH)
    out_y = map_coord_to_protocol(y, CAPTURE_HEIGHT)
    return {
        "valid": 1,
        "x": out_x,
        "y": out_y,
    }


def protocol_area_from_target(target):
    area_rect = target.get("black_rect")
    if area_rect is None:
        area_rect = target.get("paper_rect")

    return protocol_area_from_rect(area_rect)


def make_protocol_target_from_refine(target):
    if not refine_hit(target):
        return empty_protocol_point()

    return make_protocol_point_from_center(1, target["x"], target["y"])


def make_protocol_laser_from_refine(laser):
    if laser is None or laser.get("valid", 0) == 0:
        return empty_protocol_point()

    return make_protocol_point_from_center(1, laser["x"], laser["y"])


def make_uart_pair_from_refine(target, laser):
    pair = empty_uart_pair()
    target_point = make_protocol_target_from_refine(target)
    laser_point = make_protocol_laser_from_refine(laser)

    pair["target_valid"] = target_point["valid"]
    pair["target_x"] = target_point["x"]
    pair["target_y"] = target_point["y"]
    pair["laser_valid"] = laser_point["valid"]
    pair["laser_x"] = laser_point["x"]
    pair["laser_y"] = laser_point["y"]

    if pair["target_valid"] != 0:
        pair["area"] = vision_common.clamp_int(protocol_area_from_target(target), 0, 65535)

    if pair["target_valid"] != 0 and pair["laser_valid"] != 0:
        pair["valid"] = 1
        pair["dx"] = vision_common.clamp_int(pair["target_x"] - pair["laser_x"], -32768, 32767)
        pair["dy"] = vision_common.clamp_int(pair["target_y"] - pair["laser_y"], -32768, 32767)

    return pair


def make_uart_target_from_yolo_rect(rect):
    if rect is None:
        return empty_uart_target()

    cx, cy = rect_center(rect)
    point = make_protocol_point_from_center(1, cx, cy)
    return {
        "valid": point["valid"],
        "x": point["x"],
        "y": point["y"],
        "dx": 0,
        "dy": 0,
        "area": protocol_area_from_rect(rect),
    }


def send_uart_pair(ctx, seq, pair, reason):
    serial_dev = None
    if ctx is not None:
        serial_dev = ctx.get("serial")
    if serial_dev is None:
        serial_dev = g_serial
    if serial_dev is None:
        return seq

    frame = vision_common.build_pair_frame(
        seq,
        pair["target_valid"],
        pair["target_x"],
        pair["target_y"],
        pair["laser_valid"],
        pair["laser_x"],
        pair["laser_y"],
        pair["area"],
    )
    serial_dev.write_str(frame)

    if ctx is not None:
        ctx["last_tx_seq"] = seq
        if pair["valid"] != 0:
            ctx["tx_ok_frames"] += 1
        else:
            ctx["tx_empty_frames"] += 1
        if reason == "yolo_seed":
            ctx["tx_seed_frames"] += 1

    return (seq + 1) & 0xFFFF


def send_empty(ctx, seq, reason):
    return send_uart_pair(ctx, seq, empty_uart_pair(), reason)


def send_empty_heartbeat(seq):
    try:
        return send_uart_pair(None, seq, empty_uart_pair(), "error_heartbeat")
    except Exception as exc:
        print("error heartbeat failed: {}".format(exc))
        return seq


def refine_roi(img, roi, yolo_rect=None):
    if roi is None:
        target = empty_target()
        target["reason"] = "no_roi"
        return target

    width = img_width(img)
    height = img_height(img)
    roi = clamp_rect(roi, width, height)
    if roi is None or roi["w"] < ROI_MIN_SIZE or roi["h"] < ROI_MIN_SIZE:
        target = empty_target()
        target["reason"] = "roi_small"
        return target

    black_search_roi = make_black_search_roi(roi, yolo_rect, width, height)
    if black_search_roi is None:
        target = empty_target()
        target["reason"] = "black_search_roi_small"
        return target

    black_rect, black_quality, black_reason = select_black_frame(img, black_search_roi, width, height)
    if black_rect is None:
        target = empty_target()
        target["reason"] = black_reason
        return target

    center_x, center_y, center_source = target_center_from_black_rect(black_rect)
    paper_rect = inset_rect(black_rect, 0.17, 0.20)
    paper_rect = clamp_rect(paper_rect, width, height)
    if paper_rect is None or paper_rect["w"] < 12 or paper_rect["h"] < 12:
        return make_target(
            1,
            center_x,
            center_y,
            0.45,
            "black_frame_hollow",
            "{} {} paper_rect_small".format(black_reason, center_source),
            black_rect=black_rect,
            paper_rect=paper_rect,
        )

    fallback_quality = clamp_float(0.45 + (0.20 * black_quality), 0.45, 0.65)
    return make_target(
        1,
        center_x,
        center_y,
        fallback_quality,
        "black_frame_hollow",
        "{} {} paper_gate_inset".format(black_reason, center_source),
        black_rect=black_rect,
        paper_rect=paper_rect,
    )


def refine_hit(target):
    return target.get("valid", 0) != 0 and target.get("quality", 0.0) >= REFINE_MIN_QUALITY


def make_roi_from_refine_target(target, current_roi, width, height):
    cx = target["x"]
    cy = target["y"]
    black_rect = target.get("black_rect")

    if black_rect is not None:
        scale = ROI_FALLBACK_SCALE
        roi_w = int(float(black_rect["w"]) * scale)
        roi_h = int(float(black_rect["h"]) * scale)
    elif current_roi is not None:
        roi_w = int(float(current_roi["w"]) * 1.15)
        roi_h = int(float(current_roi["h"]) * 1.15)
    else:
        roi_w = ROI_TRACK_MIN_W
        roi_h = ROI_TRACK_MIN_H

    return rect_from_center(cx, cy, roi_w, roi_h, width, height)


def update_roi_from_refine(ctx, img, target):
    if not refine_hit(target):
        return False

    roi = make_roi_from_refine_target(target, ctx.get("roi"), img_width(img), img_height(img))
    if roi is None:
        return False

    ctx["roi"] = roi
    ctx["roi_update_frame"] = ctx["frame_count"]
    return True


def maybe_expand_roi_with_yolo(ctx, yolo_roi):
    if yolo_roi is None:
        return

    target = ctx.get("last_target", empty_target())
    if not refine_hit(target):
        ctx["roi"] = yolo_roi
        ctx["roi_update_frame"] = ctx["frame_count"]
        return

    if target.get("quality", 0.0) > YOLO_CONFIRM_EXPAND_MAX_QUALITY:
        return

    current_roi = ctx.get("roi")
    if current_roi is None:
        return

    overlap = rect_intersection_area(current_roi, yolo_roi)
    contains_target = rect_contains_point(yolo_roi, target["x"], target["y"])
    if overlap <= 0 and not contains_target:
        return

    width = CAPTURE_WIDTH
    height = CAPTURE_HEIGHT
    merged = clamp_rect(rect_union(current_roi, yolo_roi), width, height)
    if merged is None:
        return

    max_w = min(width, max(current_roi["w"] * 2, ROI_TRACK_MIN_W))
    max_h = min(height, max(current_roi["h"] * 2, ROI_TRACK_MIN_H))
    if merged["w"] > max_w or merged["h"] > max_h:
        return

    ctx["roi"] = merged
    ctx["roi_update_frame"] = ctx["frame_count"]


def run_yolo_scan(ctx, img, apply_roi=True):
    ctx["yolo_frames"] += 1
    ctx["last_yolo_frame"] = ctx["frame_count"]
    objects = ctx["detector"].detect(img, conf_th=CONF_THRESHOLD, iou_th=IOU_THRESHOLD)
    if objects is None:
        objects = []

    best, raw_count, candidate_count = select_best_object(objects)
    if best is None:
        ctx["yolo_miss"] += 1
        ctx["last_yolo_seed_target"] = empty_uart_target()
        ctx["last_rescan_reason"] = "yolo_miss raw={} cand={}".format(raw_count, candidate_count)
        return False

    width = img_width(img)
    height = img_height(img)
    rect = rect_from_obj(best, width, height)
    roi = make_roi_from_rect(rect, width, height)
    if roi is None:
        ctx["yolo_miss"] += 1
        ctx["last_yolo_seed_target"] = empty_uart_target()
        ctx["last_rescan_reason"] = "bad_yolo_rect"
        return False

    ctx["last_yolo_rect"] = rect
    ctx["last_yolo_seed_target"] = make_uart_target_from_yolo_rect(rect)
    ctx["yolo_hits"] += 1
    if apply_roi:
        ctx["roi"] = roi
        ctx["roi_update_frame"] = ctx["frame_count"]
        ctx["refine_miss"] = 0
        ctx["last_rescan_reason"] = "yolo_hit_seed"
    else:
        maybe_expand_roi_with_yolo(ctx, roi)
        ctx["last_rescan_reason"] = "yolo_hit_confirm"
    return True


def rescan_due(ctx):
    if ctx.get("roi") is None:
        ctx["last_rescan_reason"] = "no_roi"
        return True

    elapsed_frames = ctx["frame_count"] - ctx.get("last_yolo_frame", 0)
    if elapsed_frames >= ROI_RESCAN_INTERVAL_FRAMES:
        ctx["last_rescan_reason"] = "periodic_{}f".format(elapsed_frames)
        return True

    return False


def update_refine_stats(ctx, target):
    ctx["refine_frames"] += 1
    if refine_hit(target):
        ctx["refine_hits"] += 1
        ctx["refine_miss"] = 0
        return

    ctx["refine_miss"] += 1
    if ctx["refine_miss"] > ctx["max_refine_miss"]:
        ctx["max_refine_miss"] = ctx["refine_miss"]


def draw_text_rows(
    img,
    rows,
    x,
    y,
    line_height=DISPLAY_LINE_HEIGHT,
    color=image.COLOR_WHITE,
    scale=DISPLAY_TEXT_SCALE,
    thickness=DISPLAY_TEXT_THICKNESS,
):
    for index, row in enumerate(rows):
        row_y = y + (index * line_height)
        img.draw_string(x + 2, row_y + 2, row, color=COLOR_BLACK, scale=scale, thickness=thickness)
        img.draw_string(x, row_y, row, color=color, scale=scale, thickness=thickness)


def draw_cross(img, x, y, color, size=DISPLAY_CROSS_SIZE, thickness=DISPLAY_CROSS_THICKNESS):
    img.draw_line(x - size, y, x + size, y, color=color, thickness=thickness)
    img.draw_line(x, y - size, x, y + size, color=color, thickness=thickness)


def draw_rect_dict(img, rect, color, thickness=DISPLAY_RECT_THICKNESS):
    if rect is None:
        return
    img.draw_rect(rect["x"], rect["y"], rect["w"], rect["h"], color=color, thickness=thickness)


def draw_label(img, rect, label, color):
    if rect is None:
        return

    x = rect["x"] + DISPLAY_LABEL_OFFSET
    y = rect["y"] + DISPLAY_LABEL_OFFSET
    img.draw_string(
        x + 2,
        y + 2,
        label,
        color=COLOR_BLACK,
        scale=DISPLAY_LABEL_SCALE,
        thickness=DISPLAY_LABEL_THICKNESS,
    )
    img.draw_string(
        x,
        y,
        label,
        color=color,
        scale=DISPLAY_LABEL_SCALE,
        thickness=DISPLAY_LABEL_THICKNESS,
    )


def draw_labeled_rect(img, rect, color, label):
    draw_rect_dict(img, rect, color)
    draw_label(img, rect, label, color)


def format_roi(roi):
    if roi is None:
        return "none"
    return "{},{} {}x{}".format(roi["x"], roi["y"], roi["w"], roi["h"])


def draw_overlay(ctx, img, state):
    disp = ctx.get("display")
    if disp is None:
        return
    if not interval_due(ctx, "last_display_ms", DISPLAY_INTERVAL_MS):
        return

    try:
        target = ctx.get("last_target", empty_target())
        laser = ctx.get("last_laser", empty_laser())
        pair = make_uart_pair_from_refine(target, laser)

        draw_labeled_rect(img, ctx.get("last_yolo_rect"), image.COLOR_RED, "YOLO")
        draw_labeled_rect(img, ctx.get("roi"), COLOR_YELLOW, "ROI")
        black_rect = target.get("black_rect")
        laser_gate = ctx.get("laser_gate")
        draw_rect_dict(img, black_rect, image.COLOR_WHITE, thickness=2)
        draw_rect_dict(img, laser_gate, COLOR_BLUE, thickness=2)
        if black_rect is not None:
            black_cx, black_cy = geometry_center(black_rect)
            draw_cross(img, black_cx, black_cy, image.COLOR_WHITE, size=8, thickness=2)

        if target["valid"] != 0:
            draw_cross(img, target["x"], target["y"], COLOR_BLUE)
        if laser["valid"] != 0:
            draw_cross(img, laser["x"], laser["y"], image.COLOR_RED, size=10, thickness=2)

        roi = ctx.get("roi")
        draw_text_rows(
            img,
            [
                "S {} FPS {:.1f}".format(state, ctx["fps"]),
                "TX {} P{} E{} S{}".format(
                    ctx["last_tx_seq"],
                    ctx["tx_ok_frames"],
                    ctx["tx_empty_frames"],
                    ctx["tx_seed_frames"],
                ),
                "ROI {}".format(format_roi(roi)),
                "YOLO {}/{} {}".format(ctx["yolo_hits"], ctx["yolo_frames"], ctx["last_rescan_reason"]),
                "C{} {},{} Q{:.2f} {}".format(
                    target["valid"],
                    target["x"],
                    target["y"],
                    target["quality"],
                    target["source"],
                ),
                "L{} {},{} Q{:.2f} {}".format(
                    laser["valid"],
                    laser["x"],
                    laser["y"],
                    laser["quality"],
                    laser.get("state", ctx.get("laser_state", LASER_STATE_NO_TARGET)),
                ),
                "P{} d{},{}".format(
                    pair["valid"],
                    pair["dx"],
                    pair["dy"],
                ),
            ],
            DISPLAY_TEXT_X,
            DISPLAY_TEXT_Y,
        )
        disp.show(img)
    except Exception as exc:
        print("display draw failed: {}".format(exc))


def print_status(ctx, state):
    if not interval_due(ctx, "last_print_ms", PRINT_INTERVAL_MS):
        return

    target = ctx.get("last_target", empty_target())
    laser = ctx.get("last_laser", empty_laser())
    pair = make_uart_pair_from_refine(target, laser)
    roi = ctx.get("roi")
    if roi is None:
        roi_text = "none"
    else:
        roi_text = "{},{},{},{}".format(roi["x"], roi["y"], roi["w"], roi["h"])
    laser_gate = ctx.get("laser_gate")
    if laser_gate is None:
        laser_gate_text = "none"
    else:
        laser_gate_text = "{},{},{},{}".format(
            laser_gate["x"],
            laser_gate["y"],
            laser_gate["w"],
            laser_gate["h"],
        )

    print(
        "state={} fps={:.1f} frame={} tx_seq={} tx_pair={} tx_empty={} tx_seed={} yolo={}/{} miss={} roi={} target_valid={} target_raw={},{} target_proto={},{} quality={:.2f} refine={}/{} miss={}/{} rescan={} source={} reason={} laser_valid={} laser_raw={},{} laser_proto={},{} laser_q={:.2f} laser_area={} laser_state={} laser_gate={} laser_gate_source={} laser_source={} laser_reason={} pair={} dx={} dy={}".format(
            state,
            ctx["fps"],
            ctx["frame_count"],
            ctx["last_tx_seq"],
            ctx["tx_ok_frames"],
            ctx["tx_empty_frames"],
            ctx["tx_seed_frames"],
            ctx["yolo_hits"],
            ctx["yolo_frames"],
            ctx["yolo_miss"],
            roi_text,
            target["valid"],
            target["x"],
            target["y"],
            pair["target_x"],
            pair["target_y"],
            target["quality"],
            ctx["refine_hits"],
            ctx["refine_frames"],
            ctx["refine_miss"],
            ctx["max_refine_miss"],
            ctx["last_rescan_reason"],
            target["source"],
            target["reason"],
            laser["valid"],
            laser["x"],
            laser["y"],
            pair["laser_x"],
            pair["laser_y"],
            laser["quality"],
            laser["area"],
            laser.get("state", ctx.get("laser_state", LASER_STATE_NO_TARGET)),
            laser_gate_text,
            laser.get("gate_source", ctx.get("laser_gate_source", "none")),
            laser["source"],
            laser["reason"],
            pair["valid"],
            pair["dx"],
            pair["dy"],
        )
    )


def main():
    state = STATE_INIT
    ctx = None
    current_img = None
    seq = 0

    while not app.need_exit():
        try:
            if state == STATE_INIT:
                ctx = init_context()
                state = enter_state(ctx, state, STATE_WARMUP)

            elif state == STATE_WARMUP:
                current_img = ctx["camera"].read()
                ctx["latest_img"] = current_img
                state = poll_uart_commands(ctx, state)
                update_frame_stats(ctx)
                ctx["warmup_left"] -= 1
                ctx["last_target"] = empty_target()
                reset_laser_context(ctx, LASER_STATE_NO_TARGET, "warmup")
                seq = send_empty(ctx, seq, "warmup")
                draw_overlay(ctx, current_img, state)
                print_status(ctx, state)
                if ctx["warmup_left"] <= 0:
                    state = enter_state(ctx, state, STATE_FULL_SCAN, "warmup_done")
                sleep_loop()

            elif state == STATE_FULL_SCAN:
                current_img = ctx["camera"].read()
                ctx["latest_img"] = current_img
                state = poll_uart_commands(ctx, state)
                if state != STATE_FULL_SCAN:
                    draw_overlay(ctx, current_img, state)
                    print_status(ctx, state)
                    sleep_loop()
                    continue
                update_frame_stats(ctx)
                if run_yolo_scan(ctx, current_img):
                    ctx["last_target"] = empty_target()
                    reset_laser_context(ctx, LASER_STATE_NO_TARGET, "yolo_seed_wait_refine")
                    seq = send_empty(ctx, seq, "yolo_seed_wait_refine")
                    state = enter_state(ctx, state, STATE_ROI_TRACK, "yolo_hit")
                else:
                    ctx["last_target"] = empty_target()
                    reset_laser_context(ctx, LASER_STATE_NO_TARGET, "full_scan_miss")
                    seq = send_empty(ctx, seq, "full_scan_miss")
                draw_overlay(ctx, current_img, state)
                print_status(ctx, state)
                sleep_loop()

            elif state == STATE_ROI_TRACK:
                current_img = ctx["camera"].read()
                ctx["latest_img"] = current_img
                state = poll_uart_commands(ctx, state)
                if state != STATE_ROI_TRACK:
                    draw_overlay(ctx, current_img, state)
                    print_status(ctx, state)
                    sleep_loop()
                    continue
                update_frame_stats(ctx)

                target = refine_roi(current_img, ctx.get("roi"), ctx.get("last_yolo_rect"))
                ctx["last_target"] = target
                update_refine_stats(ctx, target)
                target_ok = refine_hit(target)
                if target_ok:
                    ctx["last_laser"] = detect_laser(current_img, ctx, target)
                    update_roi_from_refine(ctx, current_img, target)
                    seq = send_uart_pair(ctx, seq, make_uart_pair_from_refine(target, ctx["last_laser"]), "refine")
                else:
                    reset_laser_context(ctx, LASER_STATE_NO_TARGET, "refine_miss")
                    seq = send_empty(ctx, seq, "refine_miss")

                yolo_needed = rescan_due(ctx)
                if not target_ok and ctx["refine_miss"] > 0:
                    ctx["last_rescan_reason"] = "refine_miss_{}".format(ctx["refine_miss"])
                    yolo_needed = True

                if yolo_needed:
                    run_yolo_scan(ctx, current_img, apply_roi=(not target_ok))

                if not target_ok and ctx["refine_miss"] >= REFINE_MAX_MISS_FRAMES:
                    state = enter_state(ctx, state, STATE_ROI_LOST, target["reason"])

                draw_overlay(ctx, current_img, state)
                print_status(ctx, state)
                sleep_loop()

            elif state == STATE_ROI_LOST:
                state = poll_uart_commands(ctx, state)
                if state != STATE_ROI_LOST:
                    sleep_loop()
                    continue
                seq = send_empty(ctx, seq, "roi_lost")
                clear_tracking_context(ctx, "refine_lost")
                state = enter_state(ctx, state, STATE_FULL_SCAN, "refine_lost")

            elif state == STATE_ERROR:
                seq = send_empty_heartbeat(seq)
                time.sleep_ms(ERROR_RETRY_MS)
                state = enter_state(ctx, state, STATE_INIT, "retry")

        except Exception as exc:
            if ctx is not None:
                ctx["last_error"] = str(exc)
            print("runtime error in {}: {}".format(state, exc))
            state = enter_state(ctx, state, STATE_ERROR)


if __name__ == "__main__":
    main()
