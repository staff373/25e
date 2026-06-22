# MaixCAM2 黑框中心识别

## 目标

识别 E 题 A4 靶纸四周黑色外框，使用外框两条对角线交点作为靶纸中心点，避开红色靶心受光照影响的问题。

## 文件

- `app.yaml`：MaixPy App 打包描述文件。
- `config.py`：现场可调参数文件，优先修改这里。
- `main.py`：MaixCAM2 运行入口，只保留相机采集、主循环和模块调用。
- `vision_common.py`：通用限幅和距离函数。
- `vision_black_frame.py`：黑框、内框、中心融合和候选评分。
- `vision_tracker.py`：`SEARCH`、`TRACK`、`HOLD`、`LOST` 跟踪状态机。
- `overlay.py`：屏幕 overlay 绘制。
- `protocol.py`：机器可解析输出格式。
- `vision_laser.py`：激光点识别占位文件，当前未接入主循环。
- `comm.py`：通信占位文件，当前未接入主循环。
- `README.md`：本说明文件。

## 打包

在本目录执行：

```powershell
maixtool release
```

生成的离线包位于 `dist/` 目录。安装、下载、部署按现场工具链执行。

## 运行依赖

- 目标设备：MaixCAM2。
- 固件：需要支持 MaixPy `camera`、`display`、`image` 和 `cv2`。
- 不需要 YOLO 模型，不需要 `.mud`、`.onnx`、`.axmodel`。

## 输出格式

程序每隔 `PRINT_EVERY` 帧输出一行：

```text
V,frame_id,valid,fresh,cx,cy,err_x,err_y,confidence,fps,latency_ms,state,miss_count,candidate_count,score,mode,border_black,inner_white,side_black_min,inner_valid,inner_cx,inner_cy,center_delta,thickness_imbalance,smoothed
```

字段含义：

- `valid`：`1` 表示当前结果可用于短时控制，`0` 表示不可用。
- `fresh`：`1` 表示当前帧新识别到黑框，`0` 表示正在搜索、确认或短暂保持旧中心。
- `cx,cy`：黑框中心点在图像中的像素坐标。
- `err_x,err_y`：中心点相对画面中心的像素误差。
- `confidence`：现场观察用粗略置信度，不作为严格概率。
- `fps`：当前估算帧率。
- `latency_ms`：本帧采集和识别耗时。
- `state`：`SEARCH`、`TRACK`、`HOLD` 或 `LOST`。
- `miss_count`：锁定后连续丢失帧数。
- `candidate_count`：本帧通过基础面积、尺寸和长宽比过滤的候选数量。
- `score`：候选综合评分，用于比较候选稳定性。
- `mode`：`quad` 表示四边形拟合，`minrect` 表示最小外接矩形兜底。
- `border_black`：透视拉正后外圈黑色比例。
- `inner_white`：透视拉正后内部白色比例。
- `side_black_min`：四条边中最弱一边的黑色比例。
- `inner_valid`：`1` 表示识别到可信内框，`0` 表示内框不可用或远距离回退外框。
- `inner_cx,inner_cy`：内框中心在原图中的像素坐标。
- `center_delta`：内框中心和外框中心的像素偏差。
- `thickness_imbalance`：上下或左右黑框厚度最大不均衡比例。
- `smoothed`：`1` 表示中心点经过平滑输出，`0` 表示未平滑。

## 现场调参

优先调整 `config.py` 中的常量：

- `BLACK_MAX`：黑色阈值。黑框识别断裂时调大，阴影误检多时调小。
- `MIN_AREA_RATIO`：最小靶框面积占比。远距离看不到靶时调小，误检文字/小黑块时调大。
- `MAX_ASPECT_RATIO`：投影后长宽比上限。斜视靶纸丢失时调大，误检长黑线时调小。
- `MORPH_SIZE`：闭运算核大小。黑框断裂时调大，黑色区域粘连严重时调小。
- `MIN_BORDER_BLACK_RATIO`：透视拉正后外圈黑色最低比例。杂物误识别时调大，远处黑框断裂时调小。
- `MIN_INNER_WHITE_RATIO`：透视拉正后内部白色最低比例。暗背景误识别时调大，白纸受阴影影响时调小。
- `MIN_SIDE_BLACK_RATIO`：四条边各自的最低黑色证据。杂物误识别时调大，远端边框断裂时调小。
- `INNER_EDGE_MAX_BLACK_RATIO`：寻找内框边界时的黑白转折阈值。内框找不到时调高或调低都要现场观察 `inner_valid`。
- `INNER_THICK_MIN_RATIO`、`INNER_THICK_MAX_RATIO`、`MAX_THICKNESS_IMBALANCE`：黑胶带厚度合理性参数。
- `INNER_REQUIRED_MIN_SIZE_PX`：中近距离强制要求内框的尺寸阈值。远端频繁丢失时调大，杂物误识别时调小。
- `MAX_INNER_OUTER_CENTER_DELTA_RATIO`：内外框中心允许偏差比例。误识别多时调小，内框抖动大时调大。
- `INNER_CENTER_WEIGHT`：内框可靠时中心融合权重。内框稳定时调大，内框抖动时调小。
- `EDGE_FIT_ENABLE`、`EDGE_FIT_MAX_DIST`、`EDGE_FIT_MIN_POINTS`：四边边缘点直线拟合参数。
- `ACQUIRE_FRAMES`：连续识别确认帧数。误识别多时调大，首次锁定慢时调小。
- `HOLD_FRAMES`：短暂丢失保持帧数。远处晃动丢失时调大，中心不应保持太久时调小。
- `MAX_CENTER_JUMP_PX`、`TRACK_ROI_SCALE`、`TRACK_ROI_MARGIN_PX`、`MAX_SIZE_CHANGE_RATIO`：锁定后 ROI 和跳变过滤参数。
- `SMOOTH_ALPHA`：中心点平滑系数。输出抖动时调小，跟踪变慢时调大。
- `DISPLAY_EVERY`：屏幕刷新间隔。识别循环仍然每帧运行。
- `TEXT_SCALE`、`TEXT_THICKNESS`、`TEXT_LINE_STEP`：屏幕调试文字大小、粗细和行距。

## 代码注释要求

后续修改 `.py` 文件时，每一行非空业务代码都要配中文注释，说明该行的目的、调参含义或现场风险；不要只写“赋值”“调用函数”这类无信息注释。

## 最小验证

1. 静态对准 A4 靶纸，屏幕应显示绿色黑框边线、蓝色对角线和红色中心十字。
2. 红色中心十字应压在手工靶心附近；若存在固定偏差，后续再加入 `offset_x, offset_y`。
3. 轻微晃动时，状态应在 `TRACK` 和短暂 `HOLD` 之间切换，不应立即变成 `LOST`。
4. 拿黑色杂物进入画面时，`candidate_count` 可以增加，但 `valid` 不应轻易变成 `1`。
5. 中近距离时 `inner_valid` 应稳定为 `1`，蓝色内框应贴近黑胶带和白纸交界。
6. 进入 `TRACK` 后，屏幕应出现黄色 ROI 框，表示只在上一帧附近搜索。
7. 稳定后再把 `err_x,err_y` 接入云台闭环。
