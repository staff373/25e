from config import (  # 导入跟踪状态机需要的可调参数。
    ACQUIRE_FRAMES,  # 导入连续锁定帧数。
    CAM_H,  # 导入相机高度，用于中心平滑限幅。
    CAM_W,  # 导入相机宽度，用于中心平滑限幅。
    HOLD_FRAMES,  # 导入短暂丢失保持帧数。
    MAX_CENTER_JUMP_PX,  # 导入锁定后中心允许跳变上限。
    MAX_SIZE_CHANGE_RATIO,  # 导入锁定后尺寸允许变化比例。
    SMOOTH_ALPHA,  # 导入中心点平滑系数。
    TRACK_ROI_SCALE,  # 导入锁定后允许跳变范围比例。
)  # 结束跟踪参数导入。
from vision_common import clamp_int, point_distance  # 导入通用限幅和距离函数。

track_state = "SEARCH"  # 记录当前跟踪状态，启动时先全图搜索。
last_valid_result = None  # 记录最近一次可信中心，HOLD 状态会复用它。
miss_count = 0  # 记录锁定后连续丢失帧数。
acquire_count = 0  # 记录搜索阶段连续识别到候选的帧数。


def track_allowed_distance(track_hint):  # 定义锁定后允许中心跳变距离函数。
    if track_hint is None:  # 判断当前是否没有上一帧锁定信息。
        return 0.0  # 没有锁定信息时不需要距离门限。
    size_px = max(1.0, float(track_hint.get("size_px", 1)))  # 读取上一帧靶框尺寸估计。
    return max(float(MAX_CENTER_JUMP_PX), size_px * float(TRACK_ROI_SCALE))  # 返回固定门限和尺寸比例门限中的较大值。


def is_consistent_with_track(raw_result, tracked_result):  # 定义锁定状态下的新结果一致性检查。
    if tracked_result is None:  # 判断是否还没有上一可信结果。
        return True  # 没有上一结果时默认一致。
    center_dist = point_distance([raw_result["cx"], raw_result["cy"]], [tracked_result["cx"], tracked_result["cy"]])  # 计算中心跳变距离。
    allowed_dist = track_allowed_distance(tracked_result)  # 计算当前允许跳变距离。
    old_size = max(1.0, float(tracked_result.get("size_px", 1)))  # 读取上一可信结果的尺寸。
    new_size = max(1.0, float(raw_result.get("size_px", 1)))  # 读取新结果的尺寸。
    size_change = abs(new_size - old_size) / old_size  # 计算尺寸变化比例。
    return center_dist <= allowed_dist and size_change <= MAX_SIZE_CHANGE_RATIO  # 同时满足中心和尺寸门限才认为一致。


def smooth_center(result, previous_result):  # 定义中心点平滑函数，降低远处轻微晃动造成的输出抖动。
    if previous_result is None or not previous_result.get("valid"):  # 判断是否没有上一可信结果。
        return result  # 没有上一结果时直接返回当前结果。
    cx = int(round(SMOOTH_ALPHA * result["cx"] + (1.0 - SMOOTH_ALPHA) * previous_result["cx"]))  # 对中心 x 做指数平滑。
    cy = int(round(SMOOTH_ALPHA * result["cy"] + (1.0 - SMOOTH_ALPHA) * previous_result["cy"]))  # 对中心 y 做指数平滑。
    result["cx"] = clamp_int(cx, 0, CAM_W - 1)  # 更新限幅后的平滑中心 x。
    result["cy"] = clamp_int(cy, 0, CAM_H - 1)  # 更新限幅后的平滑中心 y。
    result["err_x"] = result["cx"] - CAM_W // 2  # 根据平滑中心更新横向误差。
    result["err_y"] = result["cy"] - CAM_H // 2  # 根据平滑中心更新纵向误差。
    result["smoothed"] = 1  # 标记该结果已经过中心平滑。
    return result  # 返回平滑后的结果。


def apply_tracking(raw_result):  # 定义搜索、跟踪、保持和丢失状态机。
    global track_state, last_valid_result, miss_count, acquire_count  # 声明会修改的全局跟踪状态。
    if raw_result["valid"] and track_state in ("TRACK", "HOLD") and not is_consistent_with_track(raw_result, last_valid_result):  # 判断锁定后是否出现不可信跳变。
        raw_result["valid"] = 0  # 把跳变候选降级为无效结果。
        raw_result["fresh"] = 0  # 跳变候选不作为新鲜可用结果。
        raw_result["reason"] = "jump"  # 标记无效原因是中心或尺寸跳变。
    if raw_result["valid"]:  # 判断本帧是否有可信候选。
        miss_count = 0  # 有新鲜候选时清零丢失计数。
        acquire_count += 1  # 增加连续识别计数。
        result = raw_result.copy()  # 复制结果，避免修改原始检测字典影响调试。
        if track_state in ("SEARCH", "LOST") and acquire_count < ACQUIRE_FRAMES:  # 搜索阶段需要连续多帧确认。
            result["valid"] = 0  # 未达到确认帧数前不对外声明有效。
            result["fresh"] = 0  # 未确认结果不作为新鲜控制输入。
            result["state"] = "SEARCH"  # 保持搜索状态。
            result["reason"] = "acquiring"  # 标记正在连续确认目标。
            last_valid_result = raw_result.copy()  # 保存候选作为下一帧一致性参考。
            return result  # 返回正在确认的结果。
        result = smooth_center(result, last_valid_result) if track_state in ("TRACK", "HOLD") else result  # 锁定后对中心点做轻量平滑。
        track_state = "TRACK"  # 达到确认条件后进入跟踪状态。
        result["state"] = "TRACK"  # 标记本帧为跟踪状态。
        result["miss_count"] = 0  # 跟踪成功时丢失计数为 0。
        result["reason"] = "ok"  # 跟踪成功时原因标记为 ok。
        last_valid_result = result.copy()  # 保存本帧结果作为后续 HOLD 和一致性检查基准。
        return result  # 返回新鲜跟踪结果。
    acquire_count = 0  # 本帧没有可信候选时清零连续确认计数。
    if last_valid_result is not None and track_state in ("TRACK", "HOLD") and miss_count < HOLD_FRAMES:  # 判断是否允许短暂保持上一中心。
        miss_count += 1  # 增加连续丢失帧数。
        track_state = "HOLD"  # 进入短暂保持状态。
        result = last_valid_result.copy()  # 复制上一可信结果作为短暂输出。
        result["frame_id"] = raw_result["frame_id"]  # 使用当前帧号，避免日志看起来停住。
        result["fresh"] = 0  # 标记该结果不是当前帧新鲜识别。
        result["state"] = "HOLD"  # 标记当前为保持状态。
        result["miss_count"] = miss_count  # 记录已经连续丢失多少帧。
        result["candidate_count"] = raw_result["candidate_count"]  # 保留当前帧候选数量，便于判断是否完全没候选。
        result["reason"] = raw_result["reason"] if raw_result["reason"] == "jump" else "hold"  # 标记保持原因。
        return result  # 返回短暂保持结果。
    track_state = "LOST"  # 超过保持帧数后进入丢失状态。
    miss_count = HOLD_FRAMES  # 把丢失计数固定在保持上限，避免数值无限增长。
    result = raw_result.copy()  # 复制无效结果用于补状态字段。
    result["state"] = "LOST"  # 标记当前目标已丢失。
    result["miss_count"] = miss_count  # 输出丢失帧数上限。
    return result  # 返回丢失结果。


def current_track_hint():  # 定义当前跟踪提示获取函数。
    if last_valid_result is not None and track_state in ("TRACK", "HOLD"):  # 判断是否已有锁定结果可用于约束候选。
        return last_valid_result  # 返回最近可信结果作为跟踪提示。
    return None  # 搜索阶段不使用跟踪提示，避免错过重新入场的靶纸。
