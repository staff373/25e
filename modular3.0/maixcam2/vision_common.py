import os

from maix import nn, time


MODEL_FILENAME = "target_yolo.mud"
MODEL_TYPE = "YOLO11"  # AUTO, YOLO11, YOLOv8, YOLOv5, YOLO26
TARGET_CLASS_IDS = ()  # Empty means accept every class.
MIN_TARGET_AREA = 16


def checksum(payload):
    value = 0
    for ch in payload:
        value ^= ord(ch)
    return value


def build_pair_frame(seq, target_valid, target_x, target_y, laser_valid, laser_x, laser_y, area):
    payload = "P,{},{},{},{},{},{},{},{}".format(
        seq,
        target_valid,
        target_x,
        target_y,
        laser_valid,
        laser_x,
        laser_y,
        area,
    )
    return "${}*{:02X}\r\n".format(payload, checksum(payload))


def clamp_int(value, min_value, max_value):
    try:
        number = int(value)
    except Exception:
        number = 0

    if number < min_value:
        return min_value
    if number > max_value:
        return max_value
    return number


def now_ms():
    try:
        return int(time.ticks_ms())
    except Exception:
        try:
            return int(time.ticks_us() // 1000)
        except Exception:
            try:
                return int(time.time() * 1000)
            except Exception:
                return 0


def file_exists(path):
    try:
        return os.path.exists(path)
    except Exception:
        try:
            fp = open(path, "rb")
            fp.close()
            return True
        except Exception:
            return False


def script_dir():
    try:
        return os.path.dirname(os.path.abspath(__file__))
    except Exception:
        return "."


def find_model_path(model_filename=MODEL_FILENAME):
    base_dir = script_dir()
    candidates = [
        os.path.join(base_dir, model_filename),
        model_filename,
        "/root/maixcam2/{}".format(model_filename),
        "/root/models/{}".format(model_filename),
    ]

    for path in candidates:
        if file_exists(path):
            return path

    raise RuntimeError("model not found: put {} in maixcam2 folder".format(model_filename))


def detector_candidates(model_type=MODEL_TYPE):
    preferred = ["YOLO11", "YOLOv8", "YOLOv5", "YOLO26"]
    if model_type != "AUTO":
        preferred = [model_type]

    candidates = []
    for name in preferred:
        cls = getattr(nn, name, None)
        if cls is not None:
            candidates.append((name, cls))

    if len(candidates) == 0:
        raise RuntimeError("no supported detector class for MODEL_TYPE={}".format(model_type))

    return candidates


def init_detector(model_path, model_type=MODEL_TYPE):
    last_error = None
    for name, cls in detector_candidates(model_type):
        try:
            print("loading detector={} model={}".format(name, model_path))
            detector = cls(model=model_path, dual_buff=True)
            return detector, name
        except Exception as exc:
            last_error = exc
            print("detector {} failed: {}".format(name, exc))

    raise RuntimeError("load detector failed: {}".format(last_error))


def allowed_class(obj, target_class_ids=TARGET_CLASS_IDS):
    if len(target_class_ids) == 0:
        return True
    return getattr(obj, "class_id", -1) in target_class_ids


def obj_area(obj):
    width = max(0, int(getattr(obj, "w", 0)))
    height = max(0, int(getattr(obj, "h", 0)))
    return width * height


def select_best_yolo_object(objects, min_area=MIN_TARGET_AREA, target_class_ids=TARGET_CLASS_IDS):
    best = None
    best_rank = -1.0
    raw_count = 0
    candidate_count = 0

    for obj in objects:
        raw_count += 1
        if not allowed_class(obj, target_class_ids):
            continue

        area = obj_area(obj)
        if area < min_area:
            continue

        candidate_count += 1
        score = float(getattr(obj, "score", 0.0))
        rank = (score * 100000.0) + float(area)
        if rank > best_rank:
            best_rank = rank
            best = obj

    return best, raw_count, candidate_count
