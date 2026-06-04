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

ROI_PADDING_SCALE = 0.35
ROI_MIN_PADDING = 24
ROI_MIN_SIZE = 24
ROI_RESCAN_INTERVAL_FRAMES = 3
REFINE_MAX_MISS_FRAMES = 3
REFINE_MIN_QUALITY = 0.40

ROI_TRACK_MIN_W = 160
ROI_TRACK_MIN_H = 120
ROI_GEOMETRY_SCALE = 1.25
ROI_FALLBACK_SCALE = 1.55
ROI_HARD_MAX_YOLO_AREA_RATIO = 2.5
ROI_HARD_MAX_IMAGE_AREA_RATIO = 0.35
YOLO_CONFIRM_EXPAND_MAX_QUALITY = 0.65
YOLO_FORCE_RESET_MIN_IOU = 0.08
YOLO_FORCE_RESET_CENTER_RATIO = 0.70
YOLO_FORCE_RESET_MAX_AREA_RATIO = 3.0
YOLO_FALLBACK_KEEP_FRAMES = 12
BLACK_YOLO_CENTER_MAX_RATIO = 0.55
BLACK_YOLO_MIN_AREA_RATIO = 0.50
BLACK_YOLO_MAX_AREA_RATIO = 18.0
BLACK_YOLO_MIN_SIZE_RATIO = 0.75
GEOMETRY_GAIN_X = 1.0
GEOMETRY_GAIN_Y = 1.0
GEOMETRY_OFFSET_X = 0
GEOMETRY_OFFSET_Y = 0

BLACK_THRESHOLDS = [[0, 45, -20, 20, -20, 20]]
WHITE_THRESHOLDS = [[45, 100, -20, 20, -50, 20]]
LASER_THRESHOLDS = [
    [0, 100, -116, 127, -13, 127],
]
LASER_INVERT = True

BLACK_BLOB_PIXELS_THRESHOLD = 30
BLACK_BLOB_AREA_THRESHOLD = 80
BLACK_MERGE_MARGIN = 14
WHITE_BLOB_PIXELS_THRESHOLD = 30
WHITE_BLOB_AREA_THRESHOLD = 80
WHITE_MERGE_MARGIN = 8
LASER_BLOB_PIXELS_THRESHOLD = 2
LASER_BLOB_AREA_THRESHOLD = 8
LASER_MERGE_MARGIN = 2
LASER_TRACK_ROI_SIZE = 96
LASER_TRACK_KEEP_FRAMES = 10
LASER_TRACK_PREDICT_GAIN = 1.0
LASER_TRACK_MAX_SIDE = 96
LASER_TRACK_MAX_AREA_RATIO = 0.35
LASER_TRACK_MAX_ASPECT = 8.0
LASER_TRACK_MIN_COMPACT = 0.05
LASER_MAX_SIDE = 40
LASER_MAX_AREA_RATIO = 0.04
LASER_MAX_ASPECT = 2.40
LASER_MIN_COMPACT = 0.20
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
COLOR_GREEN = getattr(image, "COLOR_GREEN", image.COLOR_WHITE)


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


def quad_center(quad, fallback_rect=None):
    if quad is None or len(quad) < 4:
        if fallback_rect is not None:
            return rect_center(fallback_rect)
        return 0, 0

    sum_x = 0.0
    sum_y = 0.0
    count = 0
    for point in quad:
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
        "white_rect": None,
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


def select_black_frame(img, roi, width, height):
    blobs, err = safe_find_blobs(
        img,
        BLACK_THRESHOLDS,
        roi=roi,
        pixels_threshold=BLACK_BLOB_PIXELS_THRESHOLD,
        area_threshold=BLACK_BLOB_AREA_THRESHOLD,
        merge=True,
        margin=BLACK_MERGE_MARGIN,
    )
    if err:
        return None, 0.0, "black_blob_error"

    rects = []
    best = None
    best_score = -1.0

    for blob in blobs:
        rect = attach_blob_geometry(blob_rect(blob, width, height), blob)
        if rect is None or rect_area(rect) <= 0:
            continue
        rects.append(rect)

        score = black_frame_score(rect, roi)
        if score > best_score:
            best_score = score
            best = rect

    if best is not None and best_score >= 0.35:
        return best, best_score, "black_frame_blob"

    # Some tape frames return as separate edge blobs. A conservative union keeps
    # the probe usable without adding a full contour pipeline.
    union = None
    for rect in rects:
        if rect_area(rect) < BLACK_BLOB_AREA_THRESHOLD:
            continue
        union = rect_union(union, rect)

    union = clamp_rect(union, width, height)
    union_score = black_frame_score(union, roi)
    if union is not None and union_score >= 0.35:
        return union, union_score, "black_frame_union"

    return None, 0.0, "black_frame_miss"


def white_paper_score(rect, black_rect):
    if rect is None or black_rect is None:
        return -1.0

    if rect["w"] < 30 or rect["h"] < 20:
        return -1.0

    black_area = max(1, rect_area(black_rect))
    area_ratio = float(rect_area(rect)) / float(black_area)
    if area_ratio < 0.12 or area_ratio > 0.90:
        return -1.0

    width_ratio = float(rect["w"]) / float(max(1, black_rect["w"]))
    height_ratio = float(rect["h"]) / float(max(1, black_rect["h"]))
    if width_ratio < 0.35 or width_ratio > 0.96 or height_ratio < 0.28 or height_ratio > 0.96:
        return -1.0

    margin_left = rect["x"] - black_rect["x"]
    margin_top = rect["y"] - black_rect["y"]
    margin_right = (black_rect["x"] + black_rect["w"]) - (rect["x"] + rect["w"])
    margin_bottom = (black_rect["y"] + black_rect["h"]) - (rect["y"] + rect["h"])
    if margin_left <= 1 or margin_top <= 1 or margin_right <= 1 or margin_bottom <= 1:
        return -1.0

    black_cx, black_cy = geometry_center(black_rect)
    white_cx, white_cy = geometry_center(rect)
    dx = abs(white_cx - black_cx) / float(max(1, black_rect["w"]))
    dy = abs(white_cy - black_cy) / float(max(1, black_rect["h"]))
    if dx > 0.32 or dy > 0.32:
        return -1.0

    area_score = clamp_float(1.0 - (abs(area_ratio - 0.50) / 0.50), 0.0, 1.0)
    margin_score = clamp_float(1.0 - ((dx + dy) * 2.0), 0.0, 1.0)
    size_score = clamp_float(min(width_ratio / 0.70, height_ratio / 0.55), 0.0, 1.0)
    return (0.45 * area_score) + (0.35 * margin_score) + (0.20 * size_score)


def select_white_paper(img, black_rect, width, height):
    blobs, err = safe_find_blobs(
        img,
        WHITE_THRESHOLDS,
        roi=black_rect,
        pixels_threshold=WHITE_BLOB_PIXELS_THRESHOLD,
        area_threshold=WHITE_BLOB_AREA_THRESHOLD,
        merge=True,
        margin=WHITE_MERGE_MARGIN,
    )
    if err:
        return None, 0.0, "white_blob_error"

    best = None
    best_score = -1.0
    for blob in blobs:
        rect = attach_blob_geometry(blob_rect(blob, width, height), blob)
        if rect is None or rect_area(rect) <= 0:
            continue

        score = white_paper_score(rect, black_rect)
        if score > best_score:
            best_score = score
            best = rect

    if best is not None and best_score >= 0.30:
        return best, best_score, "white_paper_blob"

    return None, 0.0, "white_paper_miss"


def fit_black_white_geometry(black_rect, white_rect, black_quality, white_quality):
    black_cx, black_cy = geometry_center(black_rect)
    white_cx, white_cy = geometry_center(white_rect)

    target_x = int(black_cx + (GEOMETRY_GAIN_X * (white_cx - black_cx)) + GEOMETRY_OFFSET_X)
    target_y = int(black_cy + (GEOMETRY_GAIN_Y * (white_cy - black_cy)) + GEOMETRY_OFFSET_Y)

    dx = abs(white_cx - black_cx) / float(max(1, black_rect["w"]))
    dy = abs(white_cy - black_cy) / float(max(1, black_rect["h"]))
    center_score = clamp_float(1.0 - ((dx + dy) * 2.0), 0.0, 1.0)
    quality = 0.62 + (0.12 * clamp_float(black_quality, 0.0, 1.0))
    quality += 0.14 * clamp_float(white_quality, 0.0, 1.0)
    quality += 0.08 * center_score
    quality = clamp_float(quality, 0.65, 0.86)

    return target_x, target_y, quality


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

    if target.get("source", "") == "black_frame_fallback":
        return None, "none", "untrusted_black_fallback"
    if target.get("source", "") == "black_frame_yolo_constrained":
        return None, "none", "untrusted_black_yolo"

    for source in ("white_rect", "paper_rect"):
        rect = target.get(source)
        gate = inset_rect_px(rect, LASER_PAPER_INSET_PX, width, height)
        if laser_rect_usable(gate):
            return gate, source, "paper_gate"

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
    max_area = max(LASER_BLOB_AREA_THRESHOLD, int(float(gate_area) * max_area_ratio))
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
        score = float(area)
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
        "reason": "laser_blob_center",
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


def make_target(valid, x, y, quality, source, reason, black_rect=None, paper_rect=None, white_rect=None):
    return {
        "valid": int(valid),
        "x": int(x),
        "y": int(y),
        "quality": float(quality),
        "source": source,
        "reason": reason,
        "black_rect": black_rect,
        "paper_rect": paper_rect,
        "white_rect": white_rect,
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
    if area_rect is None:
        area_rect = target.get("white_rect")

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


def refine_roi(img, roi):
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

    black_rect, black_quality, black_reason = select_black_frame(img, roi, width, height)
    if black_rect is None:
        target = empty_target()
        target["reason"] = black_reason
        return target

    white_rect, white_quality, white_reason = select_white_paper(img, black_rect, width, height)
    if white_rect is not None:
        target_x, target_y, quality = fit_black_white_geometry(
            black_rect,
            white_rect,
            black_quality,
            white_quality,
        )
        return make_target(
            1,
            target_x,
            target_y,
            quality,
            "black_white_geometry",
            "{} {}".format(black_reason, white_reason),
            black_rect=black_rect,
            paper_rect=white_rect,
            white_rect=white_rect,
        )

    paper_rect = inset_rect(black_rect, 0.17, 0.20)
    paper_rect = clamp_rect(paper_rect, width, height)
    if paper_rect is None or paper_rect["w"] < 12 or paper_rect["h"] < 12:
        cx, cy = rect_center(black_rect)
        return make_target(
            1,
            cx,
            cy,
            0.45,
            "black_frame_fallback",
            "{} paper_rect_small".format(white_reason),
            black_rect=black_rect,
            paper_rect=paper_rect,
        )

    cx, cy = rect_center(paper_rect)
    fallback_quality = clamp_float(0.45 + (0.20 * black_quality), 0.45, 0.65)
    return make_target(
        1,
        cx,
        cy,
        fallback_quality,
        "black_frame_fallback",
        "{} {}".format(black_reason, white_reason),
        black_rect=black_rect,
        paper_rect=paper_rect,
    )


def refine_hit(target):
    if target.get("source", "") == "black_frame_fallback":
        return False
    return target.get("valid", 0) != 0 and target.get("quality", 0.0) >= REFINE_MIN_QUALITY


def make_target_from_yolo(ctx, img, reason):
    if ctx is None:
        return empty_target()

    rect = ctx.get("last_yolo_rect")
    if rect is None:
        target = empty_target()
        target["reason"] = "no_yolo_rect"
        return target

    age_frames = int(ctx.get("frame_count", 0)) - int(ctx.get("last_yolo_frame", -YOLO_FALLBACK_KEEP_FRAMES))
    if age_frames < 0 or age_frames > YOLO_FALLBACK_KEEP_FRAMES:
        target = empty_target()
        target["reason"] = "stale_yolo"
        return target

    width = img_width(img)
    height = img_height(img)
    rect = clamp_rect(rect, width, height)
    if rect is None:
        target = empty_target()
        target["reason"] = "bad_yolo_rect"
        return target

    roi = make_roi_from_rect(rect, width, height)
    if roi is None:
        roi = rect

    cx, cy = rect_center(rect)
    return make_target(
        1,
        cx,
        cy,
        REFINE_MIN_QUALITY,
        "yolo_fallback",
        reason,
        paper_rect=roi,
    )


def recent_yolo_roi(ctx, img):
    if ctx is None:
        return None

    rect = ctx.get("last_yolo_rect")
    if rect is None:
        return None

    age_frames = int(ctx.get("frame_count", 0)) - int(ctx.get("last_yolo_frame", -YOLO_FALLBACK_KEEP_FRAMES))
    if age_frames < 0 or age_frames > YOLO_FALLBACK_KEEP_FRAMES:
        return None

    width = img_width(img)
    height = img_height(img)
    rect = clamp_rect(rect, width, height)
    if rect is None:
        return None

    roi = make_roi_from_rect(rect, width, height)
    if roi is None:
        return rect
    return roi


def promote_black_frame_with_yolo(ctx, img, target):
    if target is None or target.get("source", "") != "black_frame_fallback":
        return target

    black_rect = target.get("black_rect")
    if black_rect is None:
        return target

    yolo_rect = ctx.get("last_yolo_rect") if ctx is not None else None
    if yolo_rect is None:
        target["reason"] = "{} no_recent_yolo".format(target.get("reason", ""))
        return target

    age_frames = int(ctx.get("frame_count", 0)) - int(ctx.get("last_yolo_frame", -YOLO_FALLBACK_KEEP_FRAMES))
    if age_frames < 0 or age_frames > YOLO_FALLBACK_KEEP_FRAMES:
        target["reason"] = "{} stale_yolo".format(target.get("reason", ""))
        return target

    width = img_width(img)
    height = img_height(img)
    black_rect = clamp_rect(black_rect, width, height)
    yolo_rect = clamp_rect(yolo_rect, width, height)
    if black_rect is None or yolo_rect is None:
        target["reason"] = "{} bad_constraint_rect".format(target.get("reason", ""))
        return target

    yolo_cx, yolo_cy = rect_center(yolo_rect)
    if not rect_contains_point(black_rect, yolo_cx, yolo_cy):
        target["reason"] = "{} yolo_outside_black".format(target.get("reason", ""))
        return target

    black_cx, black_cy = geometry_center(black_rect)
    center_dx = abs(yolo_cx - black_cx) / float(max(1, black_rect["w"]))
    center_dy = abs(yolo_cy - black_cy) / float(max(1, black_rect["h"]))
    if center_dx > BLACK_YOLO_CENTER_MAX_RATIO or center_dy > BLACK_YOLO_CENTER_MAX_RATIO:
        target["reason"] = "{} yolo_far_from_black".format(target.get("reason", ""))
        return target

    area_ratio = float(rect_area(black_rect)) / float(max(1, rect_area(yolo_rect)))
    if area_ratio < BLACK_YOLO_MIN_AREA_RATIO or area_ratio > BLACK_YOLO_MAX_AREA_RATIO:
        target["reason"] = "{} yolo_black_area_ratio".format(target.get("reason", ""))
        return target

    if black_rect["w"] < int(float(yolo_rect["w"]) * BLACK_YOLO_MIN_SIZE_RATIO):
        target["reason"] = "{} black_w_small_for_yolo".format(target.get("reason", ""))
        return target
    if black_rect["h"] < int(float(yolo_rect["h"]) * BLACK_YOLO_MIN_SIZE_RATIO):
        target["reason"] = "{} black_h_small_for_yolo".format(target.get("reason", ""))
        return target

    target["black_rect"] = black_rect
    target["source"] = "black_frame_yolo_constrained"
    target["quality"] = clamp_float(max(target.get("quality", 0.0), REFINE_MIN_QUALITY + 0.05), 0.0, 0.70)
    target["reason"] = "{} yolo_constrained".format(target.get("reason", ""))
    return target


def guard_roi_before_refine(ctx, img):
    if ctx is None:
        return ""

    width = img_width(img)
    height = img_height(img)
    roi = clamp_rect(ctx.get("roi"), width, height)
    if roi is None:
        ctx["roi"] = None
        return ""

    ctx["roi"] = roi
    roi_area = max(1, rect_area(roi))
    yolo_roi = recent_yolo_roi(ctx, img)
    if yolo_roi is not None:
        yolo_area = max(1, rect_area(yolo_roi))
        overlap = rect_intersection_area(roi, yolo_roi)
        if overlap <= 0 or float(roi_area) > (float(yolo_area) * ROI_HARD_MAX_YOLO_AREA_RATIO):
            ctx["roi"] = yolo_roi
            ctx["roi_update_frame"] = ctx["frame_count"]
            ctx["last_rescan_reason"] = "roi_guard_yolo_reset"
            return "roi_guard_yolo_reset"
        return ""

    image_area = max(1, width * height)
    if float(roi_area) > (float(image_area) * ROI_HARD_MAX_IMAGE_AREA_RATIO):
        ctx["roi"] = None
        ctx["last_rescan_reason"] = "roi_guard_full_clear"
        return "roi_guard_full_clear"

    return ""


def make_roi_from_refine_target(target, current_roi, width, height):
    cx = target["x"]
    cy = target["y"]
    black_rect = target.get("black_rect")
    source = target.get("source", "")

    if black_rect is not None:
        scale = ROI_GEOMETRY_SCALE if source == "black_white_geometry" else ROI_FALLBACK_SCALE
        roi_w = int(float(black_rect["w"]) * scale)
        roi_h = int(float(black_rect["h"]) * scale)
    elif current_roi is not None:
        roi_w = int(float(current_roi["w"]) * 1.15)
        roi_h = int(float(current_roi["h"]) * 1.15)
    else:
        roi_w = ROI_TRACK_MIN_W
        roi_h = ROI_TRACK_MIN_H

    return rect_from_center(cx, cy, roi_w, roi_h, width, height)


def constrained_black_roi_update_allowed(ctx, img, target, roi):
    if target.get("black_rect") is None:
        return False

    yolo_roi = recent_yolo_roi(ctx, img)
    if yolo_roi is None:
        return False

    width = img_width(img)
    height = img_height(img)
    yolo_rect = clamp_rect(ctx.get("last_yolo_rect"), width, height) if ctx is not None else None
    if yolo_rect is None:
        return False

    yolo_cx, yolo_cy = rect_center(yolo_rect)
    if not rect_contains_point(roi, yolo_cx, yolo_cy):
        return False

    if rect_intersection_area(roi, yolo_roi) <= 0:
        return False

    image_area = max(1, width * height)
    roi_area = max(1, rect_area(roi))
    if float(roi_area) > (float(image_area) * ROI_HARD_MAX_IMAGE_AREA_RATIO):
        return False

    return True


def update_roi_from_refine(ctx, img, target):
    if not refine_hit(target):
        return False

    source = target.get("source", "")
    if source != "black_white_geometry" and source != "black_frame_yolo_constrained":
        return False

    roi = make_roi_from_refine_target(target, ctx.get("roi"), img_width(img), img_height(img))
    if roi is None:
        return False
    if source == "black_frame_yolo_constrained":
        if not constrained_black_roi_update_allowed(ctx, img, target, roi):
            return False

    ctx["roi"] = roi
    ctx["roi_update_frame"] = ctx["frame_count"]
    return True


def maybe_expand_roi_with_yolo(ctx, yolo_roi, target=None):
    if yolo_roi is None:
        return "yolo_no_roi"

    if target is None:
        target = ctx.get("last_target", empty_target())
    if not refine_hit(target):
        ctx["roi"] = yolo_roi
        ctx["roi_update_frame"] = ctx["frame_count"]
        return "yolo_reset_refine_miss"

    current_roi = ctx.get("roi")
    if current_roi is None:
        ctx["roi"] = yolo_roi
        ctx["roi_update_frame"] = ctx["frame_count"]
        return "yolo_reset_no_roi"

    overlap = rect_intersection_area(current_roi, yolo_roi)
    contains_target = rect_contains_point(yolo_roi, target["x"], target["y"])
    current_area = max(1, rect_area(current_roi))
    yolo_area = max(1, rect_area(yolo_roi))
    union_area = max(1, current_area + yolo_area - overlap)
    iou = float(overlap) / float(union_area)
    roi_too_large = float(current_area) > (float(yolo_area) * YOLO_FORCE_RESET_MAX_AREA_RATIO)
    yolo_cx, yolo_cy = rect_center(yolo_roi)
    center_dx = abs(int(target["x"]) - yolo_cx) / float(max(1, yolo_roi["w"]))
    center_dy = abs(int(target["y"]) - yolo_cy) / float(max(1, yolo_roi["h"]))
    far_from_yolo = (center_dx > YOLO_FORCE_RESET_CENTER_RATIO) or (center_dy > YOLO_FORCE_RESET_CENTER_RATIO)

    if (not contains_target) or (overlap <= 0) or (iou < YOLO_FORCE_RESET_MIN_IOU) or roi_too_large or far_from_yolo:
        ctx["roi"] = yolo_roi
        ctx["roi_update_frame"] = ctx["frame_count"]
        return "yolo_force_reset"

    if target.get("quality", 0.0) > YOLO_CONFIRM_EXPAND_MAX_QUALITY:
        return "yolo_keep_refine"

    return "yolo_keep_refine"


def yolo_reset_reason(reason):
    return (
        reason == "yolo_force_reset"
        or reason == "yolo_reset_refine_miss"
        or reason == "yolo_reset_no_roi"
    )


def run_yolo_scan(ctx, img, apply_roi=True, target=None):
    ctx["yolo_frames"] += 1
    ctx["last_yolo_frame"] = ctx["frame_count"]
    objects = ctx["detector"].detect(img, conf_th=CONF_THRESHOLD, iou_th=IOU_THRESHOLD)
    if objects is None:
        objects = []

    best, raw_count, candidate_count = select_best_object(objects)
    if best is None:
        ctx["yolo_miss"] += 1
        ctx["last_yolo_rect"] = None
        ctx["last_yolo_seed_target"] = empty_uart_target()
        ctx["last_rescan_reason"] = "yolo_miss raw={} cand={}".format(raw_count, candidate_count)
        return False

    width = img_width(img)
    height = img_height(img)
    rect = rect_from_obj(best, width, height)
    roi = make_roi_from_rect(rect, width, height)
    if roi is None:
        ctx["yolo_miss"] += 1
        ctx["last_yolo_rect"] = None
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
        ctx["last_rescan_reason"] = maybe_expand_roi_with_yolo(ctx, roi, target)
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
        white_rect = target.get("white_rect")
        laser_gate = ctx.get("laser_gate")
        draw_rect_dict(img, black_rect, image.COLOR_WHITE, thickness=2)
        draw_rect_dict(img, white_rect, COLOR_GREEN, thickness=2)
        draw_rect_dict(img, laser_gate, COLOR_BLUE, thickness=2)
        if black_rect is not None:
            black_cx, black_cy = geometry_center(black_rect)
            draw_cross(img, black_cx, black_cy, image.COLOR_WHITE, size=8, thickness=2)
        if white_rect is not None:
            white_cx, white_cy = geometry_center(white_rect)
            draw_cross(img, white_cx, white_cy, COLOR_GREEN, size=8, thickness=2)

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

                guard_reason = guard_roi_before_refine(ctx, current_img)
                if guard_reason:
                    refine_target = empty_target()
                    refine_target["reason"] = guard_reason
                else:
                    refine_target = refine_roi(current_img, ctx.get("roi"))
                    refine_target = promote_black_frame_with_yolo(ctx, current_img, refine_target)
                update_refine_stats(ctx, refine_target)
                refine_ok = refine_hit(refine_target)

                yolo_needed = rescan_due(ctx)
                if not refine_ok and ctx["refine_miss"] > 0:
                    if refine_target.get("source", "") == "black_frame_fallback" and recent_yolo_roi(ctx, current_img) is not None:
                        if not yolo_needed:
                            ctx["last_rescan_reason"] = "black_fallback_yolo_hold"
                    else:
                        ctx["last_rescan_reason"] = "refine_miss_{}".format(ctx["refine_miss"])
                        yolo_needed = True

                if yolo_needed:
                    yolo_hit = run_yolo_scan(ctx, current_img, apply_roi=(not refine_ok), target=refine_target)
                    if refine_ok and yolo_hit and yolo_reset_reason(ctx.get("last_rescan_reason", "")):
                        refine_target = empty_target()
                        refine_target["reason"] = ctx.get("last_rescan_reason", "yolo_reset")
                        refine_ok = False

                target = refine_target
                target_ok = refine_ok
                if not target_ok:
                    target = make_target_from_yolo(ctx, current_img, "refine_miss_yolo_fallback")
                    target_ok = refine_hit(target)

                ctx["last_target"] = target
                if target_ok:
                    ctx["last_laser"] = detect_laser(current_img, ctx, target)
                    if target.get("source", "") != "yolo_fallback":
                        update_roi_from_refine(ctx, current_img, target)
                    seq = send_uart_pair(ctx, seq, make_uart_pair_from_refine(target, ctx["last_laser"]), target.get("source", "refine"))
                else:
                    reset_laser_context(ctx, LASER_STATE_NO_TARGET, "refine_miss")
                    seq = send_empty(ctx, seq, "refine_miss")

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
