import cv2  # 导入 OpenCV，用于灰度阈值、形态学、轮廓检测和透视校验。
import numpy as np  # 导入 NumPy，用于给 OpenCV 构造透视变换矩阵和掩膜。
from config import (  # 导入黑框识别相关可调参数。
    APPROX_EPS_RATIO,  # 导入四边形拟合精度比例。
    BLACK_MAX,  # 导入黑色阈值上限。
    BLUR_SIZE,  # 导入灰度模糊核大小。
    BORDER_BAND_RATIO,  # 导入透视校验边框检测带宽。
    CAM_H,  # 导入相机高度。
    CAM_W,  # 导入相机宽度。
    EDGE_FIT_ENABLE,  # 导入四边边缘拟合开关。
    EDGE_FIT_MAX_DIST,  # 导入边缘拟合点距离门限。
    EDGE_FIT_MIN_POINTS,  # 导入每条边最少拟合点数。
    INNER_CENTER_WEIGHT,  # 导入内框中心融合权重。
    INNER_EDGE_MAX_BLACK_RATIO,  # 导入内框边界黑色比例阈值。
    INNER_REQUIRED_MIN_SIZE_PX,  # 导入强制要求内框的尺寸阈值。
    INNER_THICK_MAX_RATIO,  # 导入黑框厚度最大比例。
    INNER_THICK_MIN_RATIO,  # 导入黑框厚度最小比例。
    MAX_AREA_RATIO,  # 导入最大外框面积占比。
    MAX_ASPECT_RATIO,  # 导入投影长宽比上限。
    MAX_CENTER_JUMP_PX,  # 导入锁定后中心允许跳变上限。
    MAX_INNER_OUTER_CENTER_DELTA_RATIO,  # 导入内外中心最大偏差比例。
    MAX_THICKNESS_IMBALANCE,  # 导入相对边厚度不均衡上限。
    MIN_AREA_RATIO,  # 导入最小外框面积占比。
    MIN_BORDER_BLACK_RATIO,  # 导入边框黑色像素最低比例。
    MIN_INNER_WHITE_RATIO,  # 导入内部白色像素最低比例。
    MIN_SIDE_BLACK_RATIO,  # 导入单边黑色像素最低比例。
    MIN_SIDE_PX,  # 导入外框最短边像素下限。
    MORPH_SIZE,  # 导入形态学闭运算核大小。
    TRACK_ROI_MARGIN_PX,  # 导入锁定后 ROI 额外扩边像素。
    TRACK_ROI_SCALE,  # 导入锁定后允许跳变范围比例。
    WARP_H,  # 导入透视校验图高度。
    WARP_W,  # 导入透视校验图宽度。
    WHITE_MIN,  # 导入白纸内部亮度下限。
)  # 结束黑框识别参数导入。
from vision_common import clamp_int, point_distance  # 导入通用限幅和距离函数。


def point_line_distance(point, a, b):  # 定义点到直线距离函数，用于给四边收集边缘点。
    px, py = point  # 读取待测点坐标。
    ax, ay = a  # 读取线段起点坐标。
    bx, by = b  # 读取线段终点坐标。
    dx = float(bx - ax)  # 计算线段横向向量。
    dy = float(by - ay)  # 计算线段纵向向量。
    den = (dx * dx + dy * dy) ** 0.5  # 计算线段长度。
    if den < 1.0:  # 判断线段是否退化。
        return 9999.0  # 退化线段直接返回极大距离。
    return abs(dy * px - dx * py + bx * ay - by * ax) / den  # 返回点到直线距离。


def point_projection_ratio(point, a, b):  # 定义点在线段方向上的投影比例函数。
    px, py = point  # 读取待测点坐标。
    ax, ay = a  # 读取线段起点坐标。
    bx, by = b  # 读取线段终点坐标。
    dx = float(bx - ax)  # 计算线段横向向量。
    dy = float(by - ay)  # 计算线段纵向向量。
    den = dx * dx + dy * dy  # 计算线段长度平方。
    if den < 1.0:  # 判断线段是否退化。
        return -1.0  # 退化线段返回无效投影比例。
    return ((px - ax) * dx + (py - ay) * dy) / den  # 返回点在线段方向上的投影比例。


def fitted_line_coeff(points):  # 定义点集直线拟合函数，返回一般式直线系数。
    pts = np.float32(points).reshape(-1, 1, 2)  # 把边缘点转换成 OpenCV fitLine 输入形状。
    line = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01)  # 用最小二乘方式拟合边缘直线。
    vx = float(line[0][0])  # 读取拟合直线方向向量 x。
    vy = float(line[1][0])  # 读取拟合直线方向向量 y。
    x0 = float(line[2][0])  # 读取拟合直线经过点 x。
    y0 = float(line[3][0])  # 读取拟合直线经过点 y。
    return [vy, -vx, vx * y0 - vy * x0]  # 返回直线一般式 A*x+B*y+C=0。


def line_coeff_intersection(l1, l2):  # 定义两条一般式直线交点函数。
    a1, b1, c1 = l1  # 读取第一条直线系数。
    a2, b2, c2 = l2  # 读取第二条直线系数。
    den = a1 * b2 - a2 * b1  # 计算交点公式分母。
    if abs(den) < 0.001:  # 判断两条拟合线是否近似平行。
        return None  # 平行时无法得到稳定交点。
    x = (b1 * c2 - b2 * c1) / den  # 计算交点 x 坐标。
    y = (c1 * a2 - c2 * a1) / den  # 计算交点 y 坐标。
    return [clamp_int(x, 0, CAM_W - 1), clamp_int(y, 0, CAM_H - 1)]  # 返回限幅后的交点坐标。


def track_roi_rect(track_hint, frame_w, frame_h):  # 定义锁定后 ROI 计算函数。
    if track_hint is None or not track_hint.get("corners"):  # 判断当前是否没有可用跟踪提示。
        return [0, 0, frame_w, frame_h]  # 没有提示时返回全图搜索区域。
    corners = track_hint["corners"]  # 读取上一帧可信四角。
    xs = [p[0] for p in corners]  # 提取四角 x 坐标。
    ys = [p[1] for p in corners]  # 提取四角 y 坐标。
    center_x = int(track_hint["cx"])  # 读取上一帧中心 x。
    center_y = int(track_hint["cy"])  # 读取上一帧中心 y。
    base_w = max(1, max(xs) - min(xs))  # 计算上一帧黑框宽度。
    base_h = max(1, max(ys) - min(ys))  # 计算上一帧黑框高度。
    roi_w = int(base_w * TRACK_ROI_SCALE + TRACK_ROI_MARGIN_PX * 2)  # 按比例和额外边距计算 ROI 宽度。
    roi_h = int(base_h * TRACK_ROI_SCALE + TRACK_ROI_MARGIN_PX * 2)  # 按比例和额外边距计算 ROI 高度。
    x0 = clamp_int(center_x - roi_w * 0.5, 0, frame_w - 1)  # 计算 ROI 左边界。
    y0 = clamp_int(center_y - roi_h * 0.5, 0, frame_h - 1)  # 计算 ROI 上边界。
    x1 = clamp_int(center_x + roi_w * 0.5, 1, frame_w)  # 计算 ROI 右边界。
    y1 = clamp_int(center_y + roi_h * 0.5, 1, frame_h)  # 计算 ROI 下边界。
    if x1 <= x0 + 4 or y1 <= y0 + 4:  # 判断 ROI 是否异常过小。
        return [0, 0, frame_w, frame_h]  # ROI 异常时退回全图，避免裁剪出错。
    return [x0, y0, x1, y1]  # 返回有效 ROI。


def order_points_clockwise(points):  # 定义四角排序函数，输出左上、右上、右下、左下。
    pts = [[float(p[0]), float(p[1])] for p in points]  # 把 OpenCV 点转换成普通浮点列表。
    top_left = min(pts, key=lambda p: p[0] + p[1])  # 用 x+y 最小值估计左上角。
    bottom_right = max(pts, key=lambda p: p[0] + p[1])  # 用 x+y 最大值估计右下角。
    top_right = max(pts, key=lambda p: p[0] - p[1])  # 用 x-y 最大值估计右上角。
    bottom_left = min(pts, key=lambda p: p[0] - p[1])  # 用 x-y 最小值估计左下角。
    ordered = [top_left, top_right, bottom_right, bottom_left]  # 按顺时针顺序组织四个角点。
    return [[clamp_int(p[0], 0, CAM_W - 1), clamp_int(p[1], 0, CAM_H - 1)] for p in ordered]  # 返回屏幕内的整数角点。


def polygon_area(points):  # 定义多边形面积函数，用于给候选黑框打分。
    area = 0.0  # 初始化鞋带公式面积累加值。
    count = len(points)  # 记录多边形顶点数量。
    for i in range(count):  # 遍历每条边。
        x1, y1 = points[i]  # 读取当前顶点。
        x2, y2 = points[(i + 1) % count]  # 读取下一顶点，最后一个点回到第一个点。
        area += x1 * y2 - x2 * y1  # 累加鞋带公式的有向面积项。
    return abs(area) * 0.5  # 返回无符号面积。


def line_intersection(a, b, c, d):  # 定义两条线段所在直线的交点函数，用于对角线求中心。
    x1, y1 = a  # 读取第一条直线的第一个点。
    x2, y2 = b  # 读取第一条直线的第二个点。
    x3, y3 = c  # 读取第二条直线的第一个点。
    x4, y4 = d  # 读取第二条直线的第二个点。
    den = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)  # 计算两直线交点公式的分母。
    if abs(den) < 0.001:  # 判断两条对角线是否几乎平行。
        cx = (a[0] + b[0] + c[0] + d[0]) * 0.25  # 平行异常时退回四角平均中心。
        cy = (a[1] + b[1] + c[1] + d[1]) * 0.25  # 平行异常时退回四角平均中心。
        return [clamp_int(cx, 0, CAM_W - 1), clamp_int(cy, 0, CAM_H - 1)]  # 返回限幅后的退化中心。
    px = ((x1 * y2 - y1 * x2) * (x3 - x4) - (x1 - x2) * (x3 * y4 - y3 * x4)) / den  # 计算交点 x 坐标。
    py = ((x1 * y2 - y1 * x2) * (y3 - y4) - (y1 - y2) * (x3 * y4 - y3 * x4)) / den  # 计算交点 y 坐标。
    return [clamp_int(px, 0, CAM_W - 1), clamp_int(py, 0, CAM_H - 1)]  # 返回限幅后的交点。


def transform_point(matrix, point):  # 定义透视变换点函数，用于把拉正图坐标映射回原图。
    src = np.float32([[[float(point[0]), float(point[1])]]])  # 把单点转换成 OpenCV 透视变换输入格式。
    dst = cv2.perspectiveTransform(src, matrix)  # 执行透视点变换。
    return [clamp_int(dst[0][0][0], 0, CAM_W - 1), clamp_int(dst[0][0][1], 0, CAM_H - 1)]  # 返回限幅后的原图坐标。


def transform_points(matrix, points):  # 定义透视变换多点函数，用于把内框四角映射回原图。
    return [transform_point(matrix, point) for point in points]  # 逐点执行透视变换并返回列表。


def find_inner_edge_forward(ratios, limit):  # 定义从一侧向内寻找黑白转折的函数。
    seen_black = False  # 记录是否已经看见过明显黑边。
    max_i = min(len(ratios), max(2, int(limit)))  # 限制搜索范围，避免扫到另一侧黑边。
    for i in range(1, max_i):  # 从边缘向内部逐行或逐列扫描。
        if ratios[i] >= INNER_EDGE_MAX_BLACK_RATIO:  # 判断当前位置是否仍像黑胶带。
            seen_black = True  # 标记已经进入过黑胶带区域。
        if seen_black and ratios[i] < INNER_EDGE_MAX_BLACK_RATIO:  # 判断是否从黑胶带转入白纸区域。
            return i  # 返回内框边界位置。
    return -1  # 没找到稳定转折时返回无效。


def thickness_ok(a, b, base):  # 定义相对两侧黑框厚度一致性检查函数。
    ra = float(a) / max(1.0, float(base))  # 计算第一侧厚度比例。
    rb = float(b) / max(1.0, float(base))  # 计算第二侧厚度比例。
    avg = max(1.0, (float(a) + float(b)) * 0.5)  # 计算两侧平均厚度。
    imbalance = abs(float(a) - float(b)) / avg  # 计算两侧厚度不均衡比例。
    in_range = INNER_THICK_MIN_RATIO <= ra <= INNER_THICK_MAX_RATIO and INNER_THICK_MIN_RATIO <= rb <= INNER_THICK_MAX_RATIO  # 判断两侧厚度比例是否在合理范围。
    return in_range and imbalance <= MAX_THICKNESS_IMBALANCE, imbalance  # 返回厚度是否可信和不均衡值。


def contour_to_corners(contour):  # 定义轮廓转四角函数，优先用真实四边形，失败再用最小外接矩形。
    hull = cv2.convexHull(contour)  # 计算轮廓凸包，减少胶带边缘毛刺对角点的影响。
    perimeter = cv2.arcLength(hull, True)  # 计算凸包周长，作为多边形拟合精度基准。
    if perimeter > 1.0:  # 确认凸包有效，避免空轮廓触发异常。
        approx = cv2.approxPolyDP(hull, APPROX_EPS_RATIO * perimeter, True)  # 用周长比例拟合多边形。
        if len(approx) == 4 and cv2.isContourConvex(approx):  # 接受凸四边形作为靶纸外框候选。
            return order_points_clockwise(approx.reshape(-1, 2).tolist()), "quad"  # 返回排序后的真实四角。
    rect = cv2.minAreaRect(contour)  # 在四边形拟合失败时计算最小面积外接矩形。
    box = cv2.boxPoints(rect)  # 把最小外接矩形转换成四个角点。
    return order_points_clockwise(box.tolist()), "minrect"  # 返回排序后的兜底四角。


def refine_corners_with_edges(contour, corners, mode):  # 定义四边边缘拟合修正函数。
    if not EDGE_FIT_ENABLE:  # 判断是否关闭边缘拟合。
        return corners, mode  # 关闭时直接返回原始角点和模式。
    points = contour.reshape(-1, 2).tolist()  # 把轮廓点展开成普通点列表。
    fitted_lines = []  # 初始化四条拟合直线列表。
    for i in range(4):  # 遍历四条候选边。
        a = corners[i]  # 读取当前边起点。
        b = corners[(i + 1) % 4]  # 读取当前边终点。
        side_points = []  # 初始化当前边的拟合点集。
        for point in points:  # 遍历轮廓上的所有点。
            ratio = point_projection_ratio(point, a, b)  # 计算点在当前边方向上的投影比例。
            if ratio < -0.08 or ratio > 1.08:  # 过滤明显不在当前边延长范围附近的点。
                continue  # 跳过不属于当前边的点。
            dist = point_line_distance(point, a, b)  # 计算点到当前边所在直线的距离。
            if dist <= EDGE_FIT_MAX_DIST:  # 判断点是否足够靠近当前边。
                side_points.append(point)  # 把该点加入当前边拟合点集。
        if len(side_points) < EDGE_FIT_MIN_POINTS:  # 判断当前边点数是否足够拟合。
            return corners, mode  # 任意一条边点数不足时退回原始角点。
        fitted_lines.append(fitted_line_coeff(side_points))  # 拟合当前边并保存直线系数。
    refined = []  # 初始化修正后的角点列表。
    for i in range(4):  # 遍历四个角。
        prev_line = fitted_lines[(i - 1) % 4]  # 读取前一条边的拟合直线。
        curr_line = fitted_lines[i]  # 读取当前边的拟合直线。
        point = line_coeff_intersection(prev_line, curr_line)  # 计算相邻两条边的交点。
        if point is None:  # 判断拟合直线是否无法稳定相交。
            return corners, mode  # 任意角点无法求出时退回原始角点。
        refined.append(point)  # 保存修正后的角点。
    if polygon_area(refined) < polygon_area(corners) * 0.45:  # 判断修正后面积是否异常缩水。
        return corners, mode  # 面积异常时退回原始角点。
    return order_points_clockwise(refined), "edgefit"  # 返回排序后的边缘拟合角点和模式。


def check_frame_pattern(gray, corners):  # 定义靶纸结构校验函数，过滤普通黑块并提取内框。
    src = np.float32(corners)  # 把候选四角转换成 OpenCV 透视变换输入格式。
    dst = np.float32([[0, 0], [WARP_W - 1, 0], [WARP_W - 1, WARP_H - 1], [0, WARP_H - 1]])  # 定义标准化靶纸四角。
    matrix = cv2.getPerspectiveTransform(src, dst)  # 计算候选区域到标准靶纸平面的透视变换矩阵。
    inv_matrix = cv2.getPerspectiveTransform(dst, src)  # 计算标准靶纸平面回到原图的透视矩阵。
    warped = cv2.warpPerspective(gray, matrix, (WARP_W, WARP_H))  # 把候选区域拉正，便于检查黑框和白底。
    border_x = max(4, int(WARP_W * BORDER_BAND_RATIO))  # 计算左右黑框检测带宽度。
    border_y = max(4, int(WARP_H * BORDER_BAND_RATIO))  # 计算上下黑框检测带高度。
    border_mask = np.zeros((WARP_H, WARP_W), dtype=np.uint8)  # 创建外圈检测掩膜。
    border_mask[:border_y, :] = 255  # 标记上边框检测带。
    border_mask[WARP_H - border_y:, :] = 255  # 标记下边框检测带。
    border_mask[:, :border_x] = 255  # 标记左边框检测带。
    border_mask[:, WARP_W - border_x:] = 255  # 标记右边框检测带。
    inner_mask = np.zeros((WARP_H, WARP_W), dtype=np.uint8)  # 创建内部白纸检测掩膜。
    inner_mask[border_y:WARP_H - border_y, border_x:WARP_W - border_x] = 255  # 标记去掉边框后的纸面内部区域。
    border_dark = cv2.inRange(warped, 0, BLACK_MAX)  # 在拉正图里提取黑色边框像素。
    inner_light = cv2.inRange(warped, WHITE_MIN, 255)  # 在拉正图里提取白色纸面像素。
    border_pixels = max(1, cv2.countNonZero(border_mask))  # 统计外圈检测带像素数。
    inner_pixels = max(1, cv2.countNonZero(inner_mask))  # 统计内部检测区像素数。
    border_black = cv2.countNonZero(cv2.bitwise_and(border_dark, border_dark, mask=border_mask)) / float(border_pixels)  # 计算外圈黑色比例。
    inner_white = cv2.countNonZero(cv2.bitwise_and(inner_light, inner_light, mask=inner_mask)) / float(inner_pixels)  # 计算内部白色比例。
    top_black = cv2.countNonZero(border_dark[:border_y, :]) / float(max(1, border_y * WARP_W))  # 计算上边黑色比例。
    bottom_black = cv2.countNonZero(border_dark[WARP_H - border_y:, :]) / float(max(1, border_y * WARP_W))  # 计算下边黑色比例。
    left_black = cv2.countNonZero(border_dark[:, :border_x]) / float(max(1, border_x * WARP_H))  # 计算左边黑色比例。
    right_black = cv2.countNonZero(border_dark[:, WARP_W - border_x:]) / float(max(1, border_x * WARP_H))  # 计算右边黑色比例。
    side_black_min = min(top_black, bottom_black, left_black, right_black)  # 取四条边里最弱的一边作为连续性证据。
    row_ratios = [cv2.countNonZero(border_dark[y:y + 1, :]) / float(WARP_W) for y in range(WARP_H)]  # 计算每一行黑色比例。
    col_ratios = [cv2.countNonZero(border_dark[:, x:x + 1]) / float(WARP_H) for x in range(WARP_W)]  # 计算每一列黑色比例。
    inner_top = find_inner_edge_forward(row_ratios, WARP_H * 0.35)  # 从上往下寻找内框上边。
    inner_bottom_rev = find_inner_edge_forward(list(reversed(row_ratios)), WARP_H * 0.35)  # 从下往上寻找内框下边。
    inner_left = find_inner_edge_forward(col_ratios, WARP_W * 0.35)  # 从左往右寻找内框左边。
    inner_right_rev = find_inner_edge_forward(list(reversed(col_ratios)), WARP_W * 0.35)  # 从右往左寻找内框右边。
    inner_bottom = WARP_H - 1 - inner_bottom_rev if inner_bottom_rev >= 0 else -1  # 把反向下边坐标转回正向坐标。
    inner_right = WARP_W - 1 - inner_right_rev if inner_right_rev >= 0 else -1  # 把反向右边坐标转回正向坐标。
    inner_basic = inner_top > 0 and inner_left > 0 and inner_bottom > inner_top and inner_right > inner_left  # 判断四条内框边界是否齐全且顺序合理。
    top_thick = inner_top if inner_basic else 0  # 计算上边黑胶带厚度。
    bottom_thick = WARP_H - 1 - inner_bottom if inner_basic else 0  # 计算下边黑胶带厚度。
    left_thick = inner_left if inner_basic else 0  # 计算左边黑胶带厚度。
    right_thick = WARP_W - 1 - inner_right if inner_basic else 0  # 计算右边黑胶带厚度。
    vertical_ok, vertical_imbalance = thickness_ok(top_thick, bottom_thick, WARP_H) if inner_basic else (False, 1.0)  # 检查上下黑框厚度是否合理。
    horizontal_ok, horizontal_imbalance = thickness_ok(left_thick, right_thick, WARP_W) if inner_basic else (False, 1.0)  # 检查左右黑框厚度是否合理。
    inner_valid = 1 if inner_basic and vertical_ok and horizontal_ok else 0  # 综合判断内框是否可信。
    inner_center_warp = [(inner_left + inner_right) * 0.5, (inner_top + inner_bottom) * 0.5] if inner_valid else [-1, -1]  # 计算拉正图内框中心。
    inner_corners_warp = [[inner_left, inner_top], [inner_right, inner_top], [inner_right, inner_bottom], [inner_left, inner_bottom]] if inner_valid else []  # 计算拉正图内框四角。
    inner_center = transform_point(inv_matrix, inner_center_warp) if inner_valid else [-1, -1]  # 把内框中心映射回原图。
    inner_corners = transform_points(inv_matrix, inner_corners_warp) if inner_valid else []  # 把内框四角映射回原图。
    outer_ok = border_black >= MIN_BORDER_BLACK_RATIO and inner_white >= MIN_INNER_WHITE_RATIO and side_black_min >= MIN_SIDE_BLACK_RATIO  # 判断外框、白底和四边连续性是否有效。
    return {  # 返回结构校验结果和内框信息。
        "ok": outer_ok,  # 返回外框结构是否通过。
        "border_black": border_black,  # 返回外圈黑色比例。
        "inner_white": inner_white,  # 返回内部白色比例。
        "side_black_min": side_black_min,  # 返回四边最弱黑色比例。
        "inner_valid": inner_valid,  # 返回内框是否可信。
        "inner_center": inner_center,  # 返回原图内框中心。
        "inner_corners": inner_corners,  # 返回原图内框四角。
        "top_thick": top_thick,  # 返回上边黑胶带厚度。
        "bottom_thick": bottom_thick,  # 返回下边黑胶带厚度。
        "left_thick": left_thick,  # 返回左边黑胶带厚度。
        "right_thick": right_thick,  # 返回右边黑胶带厚度。
        "thickness_imbalance": max(vertical_imbalance, horizontal_imbalance),  # 返回最大厚度不均衡比例。
    }  # 结束结构校验结果字典。


def empty_result(frame_id, reason, candidate_count=0, roi=None):  # 定义无效识别结果，保证每帧都有一致字段。
    return {  # 返回字典，方便 overlay 和日志共用。
        "frame_id": frame_id,  # 记录当前帧号。
        "valid": 0,  # 标记本帧没有有效黑框。
        "fresh": 0,  # 标记本帧不是新鲜识别结果。
        "cx": -1,  # 无效时中心 x 用 -1。
        "cy": -1,  # 无效时中心 y 用 -1。
        "err_x": 0,  # 无效时横向误差置 0。
        "err_y": 0,  # 无效时纵向误差置 0。
        "confidence": 0.0,  # 无效时置信度置 0。
        "corners": [],  # 无效时不返回角点。
        "mode": "none",  # 无效时不返回拟合模式。
        "state": "SEARCH",  # 无效默认处于搜索状态。
        "reason": reason,  # 记录无效原因，便于现场调参。
        "miss_count": 0,  # 无效默认没有保持计数。
        "candidate_count": candidate_count,  # 记录本帧通过基础过滤的候选数量。
        "score": 0.0,  # 无效时候选评分置 0。
        "border_black": 0.0,  # 无效时边框黑色比例置 0。
        "inner_white": 0.0,  # 无效时内部白色比例置 0。
        "side_black_min": 0.0,  # 无效时四边最小黑色比例置 0。
        "inner_valid": 0,  # 无效时内框有效位为 0。
        "inner_cx": -1,  # 无效时内框中心 x 为 -1。
        "inner_cy": -1,  # 无效时内框中心 y 为 -1。
        "center_delta": 0.0,  # 无效时内外中心偏差置 0。
        "thickness_imbalance": 1.0,  # 无效时厚度不均衡置为最大风险值。
        "size_px": 0,  # 无效时靶框尺寸估计置 0。
        "inner_corners": [],  # 无效时不返回内框四角。
        "roi": roi if roi is not None else [0, 0, 0, 0],  # 记录本帧搜索区域，便于判断 ROI 是否过窄。
        "smoothed": 0,  # 无效时中心平滑标记置 0。
    }  # 结束无效结果字典。


def track_allowed_distance(track_hint):  # 定义锁定后允许中心跳变距离函数。
    if track_hint is None:  # 判断当前是否没有上一帧锁定信息。
        return 0.0  # 没有锁定信息时不需要距离门限。
    size_px = max(1.0, float(track_hint.get("size_px", 1)))  # 读取上一帧靶框尺寸估计。
    return max(float(MAX_CENTER_JUMP_PX), size_px * float(TRACK_ROI_SCALE))  # 返回固定门限和尺寸比例门限中的较大值。


def detect_black_frame(cv_img, frame_id, track_hint):  # 定义黑框检测函数，输入 OpenCV BGR 图像并返回中心点。
    frame_h, frame_w = cv_img.shape[:2]  # 读取当前图像尺寸，便于按面积比例过滤。
    frame_area = float(frame_w * frame_h)  # 计算整幅图像面积。
    full_gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)  # 把彩色图转换成全图灰度图，黑框检测不依赖红色。
    roi = track_roi_rect(track_hint, frame_w, frame_h)  # 根据锁定状态计算本帧搜索 ROI。
    roi_x0, roi_y0, roi_x1, roi_y1 = roi  # 展开 ROI 边界，后续把局部轮廓还原为全图坐标。
    search_gray = full_gray[roi_y0:roi_y1, roi_x0:roi_x1]  # 从全图灰度图裁出搜索区域。
    blur = cv2.GaussianBlur(search_gray, (BLUR_SIZE, BLUR_SIZE), 0)  # 对搜索区域做轻微模糊，降低噪点。
    mask = cv2.inRange(blur, 0, BLACK_MAX)  # 提取低亮度区域，得到黑色候选掩膜。
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (MORPH_SIZE, MORPH_SIZE))  # 创建矩形形态学核。
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 闭运算连接黑胶带角落和小断裂。
    found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)  # 查找外部轮廓，优先拿靶纸外边界。
    contours = found[0] if len(found) == 2 else found[1]  # 兼容 OpenCV 3 和 OpenCV 4 的返回格式。
    best = None  # 初始化最佳候选。
    best_score = 0.0  # 初始化最佳候选分数。
    candidate_count = 0  # 初始化通过基础过滤的候选数量。
    allowed_dist = track_allowed_distance(track_hint)  # 计算锁定状态下的中心跳变门限。
    hint_center = [track_hint["cx"], track_hint["cy"]] if track_hint is not None else None  # 读取上一帧中心作为跟踪提示。
    for contour in contours:  # 遍历所有黑色外部轮廓。
        contour = contour + np.array([[[roi_x0, roi_y0]]], dtype=contour.dtype)  # 把 ROI 内轮廓坐标还原成全图坐标。
        area = cv2.contourArea(contour)  # 计算当前轮廓面积。
        area_ratio = area / frame_area  # 计算当前轮廓占整幅图像的面积比例。
        if area_ratio < MIN_AREA_RATIO or area_ratio > MAX_AREA_RATIO:  # 过滤太小或太大的黑色区域。
            continue  # 跳过明显不合理候选。
        x, y, w, h = cv2.boundingRect(contour)  # 计算当前轮廓的水平外接矩形。
        if w < MIN_SIDE_PX or h < MIN_SIDE_PX:  # 过滤过窄或过矮的候选。
            continue  # 跳过中心点精度不足的候选。
        aspect_ratio = max(float(w) / float(h), float(h) / float(w))  # 计算长宽比，允许靶纸有透视形变。
        if aspect_ratio > MAX_ASPECT_RATIO:  # 过滤过细的黑线、桌边或阴影。
            continue  # 跳过不符合靶纸形状的候选。
        candidate_count += 1  # 统计通过基础过滤的候选数量。
        corners, mode = contour_to_corners(contour)  # 提取候选四角。
        corners, mode = refine_corners_with_edges(contour, corners, mode)  # 用四边边缘点拟合修正角点。
        quad_area = polygon_area(corners)  # 计算四角围成的面积。
        if quad_area < frame_area * MIN_AREA_RATIO:  # 确认四角面积仍然足够大。
            continue  # 跳过拟合异常的候选。
        outer_center = line_intersection(corners[0], corners[2], corners[1], corners[3])  # 用外框两条对角线交点作为候选外框中心。
        if hint_center is not None and point_distance(outer_center, hint_center) > allowed_dist:  # 锁定后过滤离上一中心过远的候选。
            continue  # 跳过可能由杂物造成的远距离误切换。
        pattern = check_frame_pattern(full_gray, corners)  # 检查候选是否有外框、白底、四边证据和内框证据。
        if not pattern["ok"]:  # 判断候选是否不像 A4 黑框靶纸。
            continue  # 跳过普通黑块、暗背景或杂物。
        size_px = int(max(1.0, quad_area ** 0.5))  # 用四边形面积平方根估计靶框尺寸。
        center_delta = point_distance(outer_center, pattern["inner_center"]) if pattern["inner_valid"] else 9999.0  # 计算内外框中心偏差。
        center_delta_limit = max(4.0, float(size_px) * MAX_INNER_OUTER_CENTER_DELTA_RATIO)  # 按靶框尺寸计算允许中心偏差。
        inner_center_ok = pattern["inner_valid"] and center_delta <= center_delta_limit  # 判断内框中心是否和外框中心一致。
        if size_px >= INNER_REQUIRED_MIN_SIZE_PX and not inner_center_ok:  # 中近距离内框应该可见且中心一致。
            continue  # 内框不可信时拒绝中近距离候选，减少杂物误识别。
        if inner_center_ok:  # 判断是否可以使用内框中心增强定位。
            center = [clamp_int(outer_center[0] * (1.0 - INNER_CENTER_WEIGHT) + pattern["inner_center"][0] * INNER_CENTER_WEIGHT, 0, CAM_W - 1), clamp_int(outer_center[1] * (1.0 - INNER_CENTER_WEIGHT) + pattern["inner_center"][1] * INNER_CENTER_WEIGHT, 0, CAM_H - 1)]  # 融合外框中心和内框中心。
        else:  # 处理远距离内框不可用或偏差过大的情况。
            center = outer_center  # 回退到外框中心，避免远距离内框不稳造成硬失败。
        track_bonus = 1.0  # 初始化跟踪加分系数。
        if hint_center is not None and allowed_dist > 0.0:  # 判断是否处于锁定跟踪阶段。
            center_dist = point_distance(center, hint_center)  # 计算候选中心到上一中心的距离。
            track_bonus += max(0.0, 1.0 - center_dist / allowed_dist) * 0.25  # 离上一中心越近，候选得分略高。
        shape_penalty = 1.0 - min(aspect_ratio / MAX_ASPECT_RATIO, 1.0) * 0.15  # 对过度细长的候选做轻微扣分。
        inner_bonus = 1.18 if inner_center_ok else 0.92  # 内框可信时加分，内框不可用时轻微降权但远距离不硬杀。
        score = quad_area * shape_penalty * (0.50 + pattern["border_black"] * 0.22 + pattern["inner_white"] * 0.14 + pattern["side_black_min"] * 0.16 + pattern["inner_valid"] * 0.16) * track_bonus * inner_bonus  # 综合面积、结构、内框和跟踪连续性打分。
        if score > best_score:  # 判断当前候选是否比已有候选更可信。
            best_score = score  # 更新最佳分数。
            best = (corners, mode, area_ratio, quad_area / frame_area, center, pattern, center_delta if pattern["inner_valid"] else 0.0, score, size_px)  # 保存最佳候选信息。
    if best is None:  # 判断是否完全没有找到有效黑框。
        return empty_result(frame_id, "no_frame", candidate_count, roi)  # 返回无效结果，并带上候选数量和搜索区域。
    corners, mode, area_ratio, quad_ratio, center, pattern, center_delta, score, size_px = best  # 展开最佳候选信息。
    err_x = center[0] - frame_w // 2  # 计算目标中心相对画面中心的横向误差。
    err_y = center[1] - frame_h // 2  # 计算目标中心相对画面中心的纵向误差。
    confidence = min(0.99, 0.22 + pattern["border_black"] * 0.28 + pattern["inner_white"] * 0.20 + pattern["side_black_min"] * 0.14 + pattern["inner_valid"] * 0.12 + min(quad_ratio * 3.0, 0.12))  # 给现场观察用的粗略置信度。
    return {  # 返回有效识别结果。
        "frame_id": frame_id,  # 记录当前帧号。
        "valid": 1,  # 标记本帧黑框有效。
        "fresh": 1,  # 标记本帧来自当前图像识别。
        "cx": center[0],  # 记录靶纸中心 x 坐标。
        "cy": center[1],  # 记录靶纸中心 y 坐标。
        "err_x": err_x,  # 记录相对画面中心的横向误差。
        "err_y": err_y,  # 记录相对画面中心的纵向误差。
        "confidence": confidence,  # 记录粗略置信度。
        "corners": corners,  # 记录四个角点用于屏幕 overlay。
        "mode": mode,  # 记录使用四边形拟合还是最小外接矩形兜底。
        "state": "SEARCH",  # 初始状态由跟踪器随后覆盖。
        "reason": "ok",  # 记录有效原因。
        "miss_count": 0,  # 新鲜识别结果的丢失计数为 0。
        "candidate_count": candidate_count,  # 记录本帧通过基础过滤的候选数量。
        "score": score,  # 记录候选综合评分。
        "border_black": pattern["border_black"],  # 记录边框黑色比例。
        "inner_white": pattern["inner_white"],  # 记录内部白色比例。
        "side_black_min": pattern["side_black_min"],  # 记录四条边里最弱的黑色比例。
        "inner_valid": pattern["inner_valid"],  # 记录内框是否可信。
        "inner_cx": pattern["inner_center"][0],  # 记录内框中心 x 坐标。
        "inner_cy": pattern["inner_center"][1],  # 记录内框中心 y 坐标。
        "center_delta": center_delta,  # 记录内外框中心偏差。
        "thickness_imbalance": pattern["thickness_imbalance"],  # 记录黑框厚度最大不均衡。
        "size_px": size_px,  # 记录靶框尺寸估计。
        "inner_corners": pattern["inner_corners"],  # 记录内框四角用于 overlay。
        "roi": roi,  # 记录本帧搜索区域。
        "smoothed": 0,  # 新鲜检测默认未平滑，跟踪器后续可能改成 1。
    }  # 结束有效结果字典。
