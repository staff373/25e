from maix import image  # 导入 MaixPy 图像模块，用于颜色常量和 overlay 绘制。
from config import CAM_H, CAM_W, TEXT_LINE_STEP, TEXT_SCALE, TEXT_THICKNESS  # 导入屏幕显示相关参数。
from vision_common import clamp_int  # 导入坐标限幅函数。


def draw_overlay(img, result, fps, latency_ms):  # 定义屏幕叠加显示函数。
    img.draw_cross(CAM_W // 2, CAM_H // 2, image.COLOR_WHITE, 8, 1)  # 绘制画面中心十字，作为云台误差零点。
    roi = result.get("roi", [0, 0, 0, 0])  # 读取本帧搜索区域。
    if roi[2] > roi[0] and roi[3] > roi[1] and (roi[0] > 0 or roi[1] > 0 or roi[2] < CAM_W or roi[3] < CAM_H):  # 判断是否为局部 ROI。
        rx0 = clamp_int(roi[0], 0, CAM_W - 1)  # 限幅 ROI 左边界，避免绘图坐标越界。
        ry0 = clamp_int(roi[1], 0, CAM_H - 1)  # 限幅 ROI 上边界，避免绘图坐标越界。
        rx1 = clamp_int(roi[2] - 1, 0, CAM_W - 1)  # 限幅 ROI 右边界，避免绘图坐标越界。
        ry1 = clamp_int(roi[3] - 1, 0, CAM_H - 1)  # 限幅 ROI 下边界，避免绘图坐标越界。
        img.draw_line(rx0, ry0, rx1, ry0, image.COLOR_YELLOW, 1)  # 画出 ROI 上边界。
        img.draw_line(rx1, ry0, rx1, ry1, image.COLOR_YELLOW, 1)  # 画出 ROI 右边界。
        img.draw_line(rx1, ry1, rx0, ry1, image.COLOR_YELLOW, 1)  # 画出 ROI 下边界。
        img.draw_line(rx0, ry1, rx0, ry0, image.COLOR_YELLOW, 1)  # 画出 ROI 左边界。
    if result["valid"]:  # 判断当前帧是否有可用黑框结果。
        corners = result["corners"]  # 读取四个角点。
        edge_color = image.COLOR_GREEN if result["fresh"] else image.COLOR_YELLOW  # 新鲜结果用绿色，HOLD 结果用黄色。
        for i in range(4):  # 遍历黑框四条边。
            p1 = corners[i]  # 读取当前边起点。
            p2 = corners[(i + 1) % 4]  # 读取当前边终点。
            img.draw_line(p1[0], p1[1], p2[0], p2[1], edge_color, 2)  # 画出识别或保持的黑框边。
        img.draw_line(corners[0][0], corners[0][1], corners[2][0], corners[2][1], image.COLOR_BLUE, 1)  # 画第一条对角线。
        img.draw_line(corners[1][0], corners[1][1], corners[3][0], corners[3][1], image.COLOR_BLUE, 1)  # 画第二条对角线。
        inner_corners = result.get("inner_corners", [])  # 读取内框四角。
        if result.get("inner_valid") and inner_corners:  # 判断是否有可信内框可显示。
            for i in range(4):  # 遍历内框四条边。
                p1 = inner_corners[i]  # 读取内框当前边起点。
                p2 = inner_corners[(i + 1) % 4]  # 读取内框当前边终点。
                img.draw_line(p1[0], p1[1], p2[0], p2[1], image.COLOR_BLUE, 2)  # 用蓝色画出内框边界。
            img.draw_cross(result["inner_cx"], result["inner_cy"], image.COLOR_BLUE, 7, 1)  # 用蓝色十字标出内框中心。
        img.draw_cross(result["cx"], result["cy"], image.COLOR_RED, 10, 2)  # 用红色十字标出黑框中心点。
        status_color = edge_color  # 有效结果使用边框颜色显示状态。
    else:  # 处理没有可用黑框的情况。
        status_color = image.COLOR_RED  # 无效结果用红色显示状态。
    line1 = "id={} fps={:.1f} lat={} v={} f={}".format(result["frame_id"], fps, latency_ms, result["valid"], result["fresh"])  # 组织第一行状态文字。
    line2 = "cx={} cy={} ex={} ey={}".format(result["cx"], result["cy"], result["err_x"], result["err_y"])  # 组织第二行中心和误差文字。
    line3 = "state={} miss={} cand={}".format(result["state"], result["miss_count"], result["candidate_count"])  # 组织第三行跟踪状态文字。
    line4 = "iv={} cd={:.1f} ti={:.2f} s={}".format(result["inner_valid"], result["center_delta"], result["thickness_imbalance"], result["smoothed"])  # 组织第四行内框和厚度状态文字。
    line5 = "c={:.2f} br={:.2f} in={:.2f} sb={:.2f}".format(result["confidence"], result["border_black"], result["inner_white"], result["side_black_min"])  # 组织第五行结构评分文字。
    img.draw_string(2, 2, line1, status_color, TEXT_SCALE, TEXT_THICKNESS)  # 在屏幕左上角显示帧率、新鲜度和有效状态。
    img.draw_string(2, 2 + TEXT_LINE_STEP, line2, status_color, TEXT_SCALE, TEXT_THICKNESS)  # 按配置行距显示中心点和误差。
    img.draw_string(2, 2 + TEXT_LINE_STEP * 2, line3, status_color, TEXT_SCALE, TEXT_THICKNESS)  # 按配置行距显示跟踪状态和候选数量。
    img.draw_string(2, 2 + TEXT_LINE_STEP * 3, line4, status_color, TEXT_SCALE, TEXT_THICKNESS)  # 按配置行距显示内框和厚度状态。
    img.draw_string(2, 2 + TEXT_LINE_STEP * 4, line5, status_color, TEXT_SCALE, TEXT_THICKNESS)  # 按配置行距显示外框和白底比例。
