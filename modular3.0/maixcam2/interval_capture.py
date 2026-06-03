import os

from maix import app, camera, display, image, time


CAPTURE_WIDTH = 1280
CAPTURE_HEIGHT = 720
CAMERA_FPS = 60
CAMERA_BUFF_NUM = 1
CAPTURE_INTERVAL_MS = 10000
CAPTURE_DIR = "/root/roi_threshold_samples"

WARMUP_FRAMES = 5
LOOP_SLEEP_MS = 1
DISPLAY_INTERVAL_MS = 500
DISPLAY_TEXT_SCALE = 2.0
DISPLAY_TEXT_THICKNESS = 2
DISPLAY_LINE_HEIGHT = 40

STATE_INIT = "INIT"
STATE_WARMUP = "WARMUP"
STATE_WAIT_NEXT = "WAIT_NEXT"
STATE_CAPTURE = "CAPTURE"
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
    if not name.endswith(".jpg"):
        return False
    if not name.startswith("sample_"):
        return False

    stem = name[7:-4]
    if len(stem) == 0:
        return False

    for ch in stem:
        if ch < "0" or ch > "9":
            return False

    return True


def scan_next_index(path):
    max_index = 0

    if not ensure_dir(path):
        return 1

    try:
        for name in os.listdir(path):
            if is_sample_name(name):
                value = int(name[7:-4])
                if value > max_index:
                    max_index = value
    except Exception as exc:
        print("scan dir failed {}: {}".format(path, exc))

    return max_index + 1


def init_display():
    try:
        return display.Display()
    except Exception as exc:
        print("display disabled: {}".format(exc))
        return None


def interval_due(ctx, key, interval_ms):
    now = now_ms()
    last = ctx.get(key, 0)
    if last == 0 or (now - last) >= interval_ms:
        ctx[key] = now
        return True
    return False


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
    if disp is None:
        return
    if not interval_due(ctx, "last_display_ms", DISPLAY_INTERVAL_MS):
        return

    now = now_ms()
    remain_ms = ctx.get("next_capture_ms", now) - now
    if remain_ms < 0:
        remain_ms = 0

    draw_text_rows(
        img,
        [
            "CAP {} FPS {:.1f}".format(state, ctx.get("fps", 0.0)),
            "next {:.1f}s saved {}".format(remain_ms / 1000.0, ctx.get("save_count", 0)),
            "dir {}".format(CAPTURE_DIR),
            "file sample_{:04d}.jpg".format(ctx.get("next_index", 1)),
        ],
        8,
        8,
    )

    try:
        disp.show(img)
    except Exception as exc:
        print("display show failed: {}".format(exc))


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


def save_capture(ctx, img):
    if img is None:
        ctx["last_error"] = "no_frame"
        ctx["save_errors"] += 1
        return False

    filename = "sample_{:04d}.jpg".format(ctx["next_index"])
    path = os.path.join(CAPTURE_DIR, filename)

    try:
        img.save(path)
        ctx["next_index"] += 1
        ctx["save_count"] += 1
        ctx["last_saved"] = path
        ctx["last_error"] = ""
        print("saved {}".format(path))
        return True
    except Exception as exc:
        ctx["last_error"] = "save_failed {}".format(exc)
        ctx["save_errors"] += 1
        print("save failed {}: {}".format(path, exc))
        return False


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
    next_index = scan_next_index(CAPTURE_DIR)

    print("MaixCAM2 interval capture")
    print("camera={}x{} fps={} buff={}".format(CAPTURE_WIDTH, CAPTURE_HEIGHT, CAMERA_FPS, CAMERA_BUFF_NUM))
    print("interval={}ms".format(CAPTURE_INTERVAL_MS))
    print("dir={} next=sample_{:04d}.jpg".format(CAPTURE_DIR, next_index))

    return {
        "camera": cam,
        "display": disp,
        "state_enter_ms": now,
        "frame_count": 0,
        "fps": 0.0,
        "fps_window_frames": 0,
        "fps_window_ms": now,
        "last_display_ms": 0,
        "latest_img": None,
        "next_capture_ms": now + CAPTURE_INTERVAL_MS,
        "next_index": next_index,
        "save_count": 0,
        "save_errors": 0,
        "last_saved": "",
        "last_error": "",
        "warmup_left": WARMUP_FRAMES,
    }


def main():
    state = STATE_INIT
    ctx = None

    while not app.need_exit():
        try:
            if state == STATE_INIT:
                ctx = init_context()
                state = enter_state(ctx, state, STATE_WARMUP)

            elif state == STATE_WARMUP:
                img = ctx["camera"].read()
                ctx["latest_img"] = img
                update_frame_stats(ctx)
                ctx["warmup_left"] -= 1
                draw_overlay(ctx, img, state)
                if ctx["warmup_left"] <= 0:
                    ctx["next_capture_ms"] = now_ms() + CAPTURE_INTERVAL_MS
                    state = enter_state(ctx, state, STATE_WAIT_NEXT, "warmup_done")
                sleep_loop()

            elif state == STATE_WAIT_NEXT:
                img = ctx["camera"].read()
                ctx["latest_img"] = img
                update_frame_stats(ctx)
                draw_overlay(ctx, img, state)

                if now_ms() >= ctx["next_capture_ms"]:
                    state = enter_state(ctx, state, STATE_CAPTURE, "interval_due")
                sleep_loop()

            elif state == STATE_CAPTURE:
                img = ctx.get("latest_img")
                if img is None:
                    img = ctx["camera"].read()
                    ctx["latest_img"] = img

                save_capture(ctx, img)
                ctx["next_capture_ms"] = now_ms() + CAPTURE_INTERVAL_MS
                draw_overlay(ctx, img, state)
                state = enter_state(ctx, state, STATE_WAIT_NEXT, "capture_done")
                sleep_loop()

            elif state == STATE_ERROR:
                time.sleep_ms(1000)
                state = enter_state(ctx, state, STATE_INIT, "retry")

        except Exception as exc:
            if ctx is not None:
                ctx["last_error"] = str(exc)
            print("interval capture error in {}: {}".format(state, exc))
            state = enter_state(ctx, state, STATE_ERROR)


if __name__ == "__main__":
    main()
