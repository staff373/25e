import os

from maix import app, camera, display, image, time


CAPTURE_WIDTH = 1280
CAPTURE_HEIGHT = 720
CAMERA_FPS = 60
CAMERA_BUFF_NUM = 1

START_DELAY_MS = 10000
SAVE_INTERVAL_MS = 2000
CAPTURE_DIR = "/root/yolo_dataset_capture"
FILENAME_PREFIX = "sample_"
FILENAME_EXT = ".jpg"

YOLO_TRAIN_SIZE = 640

LOOP_SLEEP_MS = 1
DISPLAY_TEXT_SCALE = 2.0
DISPLAY_TEXT_THICKNESS = 2
DISPLAY_LINE_HEIGHT = 40

STATE_INIT = "INIT"
STATE_RUNNING = "RUNNING"
STATE_ERROR = "ERROR"

COLOR_BLACK = getattr(image, "COLOR_BLACK", image.COLOR_WHITE)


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


def sleep_loop():
    if LOOP_SLEEP_MS > 0:
        time.sleep_ms(LOOP_SLEEP_MS)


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


def is_sample_name(name):
    if not name.endswith(FILENAME_EXT):
        return False
    if not name.startswith(FILENAME_PREFIX):
        return False

    start = len(FILENAME_PREFIX)
    end = len(name) - len(FILENAME_EXT)
    stem = name[start:end]
    if len(stem) == 0:
        return False

    for ch in stem:
        if ch < "0" or ch > "9":
            return False

    return True


def scan_dataset_state(path):
    max_index = 0
    count = 0

    if not ensure_dir(path):
        return 1, 0

    try:
        for name in os.listdir(path):
            if is_sample_name(name):
                count += 1
                start = len(FILENAME_PREFIX)
                end = len(name) - len(FILENAME_EXT)
                value = int(name[start:end])
                if value > max_index:
                    max_index = value
    except Exception as exc:
        print("scan dir failed {}: {}".format(path, exc))

    return max_index + 1, count


def init_display():
    try:
        return display.Display()
    except Exception as exc:
        print("display disabled: {}".format(exc))
        return None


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


def draw_text_rows(img, rows, x, y):
    for index, row in enumerate(rows):
        row_y = y + (index * DISPLAY_LINE_HEIGHT)
        img.draw_string(
            x + 2,
            row_y + 2,
            row,
            color=COLOR_BLACK,
            scale=DISPLAY_TEXT_SCALE,
            thickness=DISPLAY_TEXT_THICKNESS,
        )
        img.draw_string(
            x,
            row_y,
            row,
            color=image.COLOR_WHITE,
            scale=DISPLAY_TEXT_SCALE,
            thickness=DISPLAY_TEXT_THICKNESS,
        )


def draw_overlay(ctx, img, state):
    disp = ctx.get("display")
    if disp is None or img is None:
        return

    now = now_ms()
    first_ms = ctx.get("first_capture_ms", now)
    next_ms = ctx.get("next_capture_ms", first_ms)
    if now < first_ms:
        remain_ms = first_ms - now
        countdown_label = "start {:.1f}s".format(remain_ms / 1000.0)
    else:
        remain_ms = max(0, next_ms - now)
        countdown_label = "next {:.1f}s".format(remain_ms / 1000.0)

    rows = [
        "DATASET {} FPS {:.1f}".format(state, ctx.get("fps", 0.0)),
        "count {:04d} session {:04d}".format(ctx.get("total_count", 0), ctx.get("session_saved", 0)),
        "{} file {}{:04d}{}".format(
            countdown_label,
            FILENAME_PREFIX,
            ctx.get("next_index", 1),
            FILENAME_EXT,
        ),
        "{}x{} train {}".format(CAPTURE_WIDTH, CAPTURE_HEIGHT, YOLO_TRAIN_SIZE),
        "dir {}".format(CAPTURE_DIR),
    ]
    draw_text_rows(img, rows, 8, 8)

    try:
        disp.show(img)
    except Exception as exc:
        print("display show failed: {}".format(exc))


def save_capture(ctx, img):
    if img is None:
        ctx["last_error"] = "no_frame"
        ctx["save_errors"] += 1
        return False

    filename = "{}{:04d}{}".format(FILENAME_PREFIX, ctx["next_index"], FILENAME_EXT)
    path = os.path.join(CAPTURE_DIR, filename)

    try:
        img.save(path)
        ctx["next_index"] += 1
        ctx["total_count"] += 1
        ctx["session_saved"] += 1
        ctx["last_saved"] = path
        ctx["last_error"] = ""
        print("saved {}".format(path))
        return True
    except Exception as exc:
        ctx["last_error"] = "save_failed {}".format(exc)
        ctx["save_errors"] += 1
        print("save failed {}: {}".format(path, exc))
        return False


def enter_state(ctx, current, next_state, reason=""):
    if current != next_state:
        if reason:
            print("state {} -> {}: {}".format(current, next_state, reason))
        else:
            print("state {} -> {}".format(current, next_state))
        if ctx is not None:
            ctx["state_enter_ms"] = now_ms()
    return next_state


def init_context():
    if not ensure_dir(CAPTURE_DIR):
        raise RuntimeError("capture dir unavailable: {}".format(CAPTURE_DIR))

    cam = camera.Camera(
        CAPTURE_WIDTH,
        CAPTURE_HEIGHT,
        fps=CAMERA_FPS,
        buff_num=CAMERA_BUFF_NUM,
    )
    disp = init_display()
    now = now_ms()
    next_index, total_count = scan_dataset_state(CAPTURE_DIR)

    print("MaixCAM2 YOLO dataset capture")
    print("camera={}x{} fps={} buff={}".format(CAPTURE_WIDTH, CAPTURE_HEIGHT, CAMERA_FPS, CAMERA_BUFF_NUM))
    print("first_capture={}ms interval={}ms".format(START_DELAY_MS, SAVE_INTERVAL_MS))
    print("dir={} next={}{:04d}{} total={}".format(CAPTURE_DIR, FILENAME_PREFIX, next_index, FILENAME_EXT, total_count))
    print("training target input={}x{}".format(YOLO_TRAIN_SIZE, YOLO_TRAIN_SIZE))

    return {
        "camera": cam,
        "display": disp,
        "state_enter_ms": now,
        "frame_count": 0,
        "fps": 0.0,
        "fps_window_frames": 0,
        "fps_window_ms": now,
        "first_capture_ms": now + START_DELAY_MS,
        "next_capture_ms": now + START_DELAY_MS,
        "next_index": next_index,
        "total_count": total_count,
        "session_saved": 0,
        "save_errors": 0,
        "last_saved": "",
        "last_error": "",
    }


def main():
    state = STATE_INIT
    ctx = None

    while not app.need_exit():
        try:
            if state == STATE_INIT:
                ctx = init_context()
                state = enter_state(ctx, state, STATE_RUNNING)

            elif state == STATE_RUNNING:
                img = ctx["camera"].read()
                update_frame_stats(ctx)

                now = now_ms()
                if now >= ctx["next_capture_ms"]:
                    save_capture(ctx, img)
                    ctx["next_capture_ms"] = now + SAVE_INTERVAL_MS

                draw_overlay(ctx, img, state)
                sleep_loop()

            elif state == STATE_ERROR:
                time.sleep_ms(1000)
                state = enter_state(ctx, state, STATE_INIT, "retry")

        except Exception as exc:
            if ctx is not None:
                ctx["last_error"] = str(exc)
            print("dataset capture error in {}: {}".format(state, exc))
            state = enter_state(ctx, state, STATE_ERROR)


if __name__ == "__main__":
    main()
