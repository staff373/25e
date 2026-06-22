from maix import app, camera, display, image, time  # 导入 MaixPy 的应用退出、相机、屏幕、图像和计时接口。
from config import CAM_FPS, CAM_H, CAM_W, DISPLAY_EVERY, PRINT_EVERY  # 导入主循环需要的相机和刷新参数。
from overlay import draw_overlay  # 导入屏幕 overlay 绘制函数。
from protocol import format_result  # 导入机器可解析结果格式化函数。
from vision_black_frame import detect_black_frame  # 导入黑框识别函数。
from vision_tracker import apply_tracking, current_track_hint  # 导入跟踪状态机函数。

cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_BGR888, fps=CAM_FPS)  # 创建 BGR 相机，便于无拷贝交给 OpenCV。
disp = display.Display()  # 创建屏幕显示对象。
cam.skip_frames(10)  # 丢弃刚启动的前几帧，等待曝光和白平衡稳定。
frame_id = 0  # 初始化帧号。
fps = 0.0  # 初始化帧率显示值。
last_frame_ms = time.ticks_ms()  # 记录上一帧时间，用于估算 FPS。

while not app.need_exit():  # 主循环持续运行，直到用户从系统退出应用。
    t0 = time.ticks_ms()  # 记录本帧开始时间。
    img = cam.read()  # 从相机读取一帧图像。
    if img is None:  # 判断相机是否暂时没有返回图像。
        continue  # 没有图像时跳过本轮，避免后续处理空对象。
    frame_id += 1  # 更新帧号。
    cv_img = image.image2cv(img, ensure_bgr=True, copy=False)  # 把 Maix 图像转为 OpenCV 图像，BGR 相机下无拷贝更快。
    raw_result = detect_black_frame(cv_img, frame_id, current_track_hint())  # 识别黑框并加入锁定提示约束。
    result = apply_tracking(raw_result)  # 套用搜索、跟踪、保持和丢失状态机。
    latency_ms = time.ticks_ms() - t0  # 计算本帧采集和识别延迟。
    now_ms = time.ticks_ms()  # 读取当前时间，用于估算 FPS。
    dt_ms = now_ms - last_frame_ms  # 计算与上一帧的时间间隔。
    if dt_ms > 0:  # 避免除零。
        fps = 1000.0 / dt_ms  # 用相邻帧间隔估算瞬时 FPS。
    last_frame_ms = now_ms  # 更新上一帧时间。
    if frame_id % DISPLAY_EVERY == 0:  # 按配置间隔更新屏幕，识别循环仍然每帧运行。
        draw_overlay(img, result, fps, latency_ms)  # 把识别结果画到屏幕上。
        disp.show(img)  # 显示带 overlay 的图像。
    if frame_id % PRINT_EVERY == 0:  # 按固定间隔打印机器可解析状态。
        print(format_result(result, fps, latency_ms))  # 输出视觉结果，后续可替换为 UART 发送。
