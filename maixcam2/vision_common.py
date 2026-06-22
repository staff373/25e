def clamp_int(value, low, high):  # 定义整数限幅函数，避免绘图坐标越界。
    return max(low, min(high, int(round(value))))  # 把输入值四舍五入后限制在指定闭区间内。


def point_distance(a, b):  # 定义两点距离函数，用于跟踪和候选评分。
    dx = float(a[0] - b[0])  # 计算横向差值。
    dy = float(a[1] - b[1])  # 计算纵向差值。
    return (dx * dx + dy * dy) ** 0.5  # 返回欧氏距离。
