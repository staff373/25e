# modular3.0 模块调用说明

## 1. 主体调用关系

### 初始化顺序

`main.c` 当前初始化顺序：

1. `Motion_Init()`
2. `AppSensor_Init()`
3. `Imu_Init()`
4. `Vision_Init()`
5. `Gimbal_Init()`
6. `Aim_Init()`
7. `Turn_Init()`
8. `Track_Init()`
9. `Task_Init()`
10. `BT_Init()`

### 运行时主线

1. `Imu_Poll()`：刷新 JY61P 解析缓存。
2. `Vision_Poll()`：维持 USART2 接收开关，解析 MaixCAM `$P` 两点坐标帧，并轮询 `app_vision_tools` 的 `CAP` 调试采图状态。
3. `Gimbal_Poll()`：刷新二维云台忙闲状态。
4. `Aim_Poll()`：执行一次瞄准或连续跟踪骨架。
5. `AppSensor_Poll()`：刷新五路灰度状态。
6. `Turn_Poll()`：若正在直角转弯，按剩余角度角速度曲线和 duty 斜坡持续输出四轮 duty。
7. `Track_Poll()`：执行第一问循迹跑圈状态机；转弯阶段不再做循迹，右角点首帧后先 `Motion_Stop()` 保持 `CORNER_BRAKE_MS`，再进入 `CORNER_WAIT` 原地静置。
8. `Task_Poll()`：观察当前题目的完成、停止和错误状态。
9. `BT_Poll()`：处理蓝牙命令。
10. `Motion_Poll()`：更新编码器计数。

## 2. 模块基础功能

### `bsp_dcmotor`

- 功能：单个直流电机的 PWM 占空比和方向脚输出。
- 关键接口：
  - `BSP_DCMotor_Init`
  - `BSP_DCMotor_SetDuty`
  - `BSP_DCMotor_Stop`
- 调用者：`app_motion`

### `bsp_encoder`

- 功能：单个编码器的增量计数、累计计数、角速度采样。
- 关键接口：
  - `BSP_Encoder_Init`
  - `BSP_Encoder_Update`
  - `BSP_Encoder_GetAccumCount`
  - `BSP_Encoder_GetDeltaCount`
- 调用者：`app_motion`

### `bsp_sensor`

- 功能：读取五路灰度，计算压缩状态 `0x00 ~ 0x1F`，并给出归一化误差和角点类型。
- 关键接口：
  - `Sensor_InitWithConfig`
  - `Sensor_Read`
  - `Sensor_GetRawState`
  - `Sensor_GetNormError`
  - `Sensor_GetStateType`
- 调用者：`app_sensor`

### `bsp_jy61p`

- 功能：JY61P 单字节 UART 接收、姿态帧解析、在线状态维护。
- 关键接口：
  - `BSP_JY61P_Init`
  - `BSP_JY61P_Update`
  - `BSP_JY61P_HandleRxCplt`
  - `BSP_JY61P_HandleUartError`
- 调用者：`app_imu`

### `bsp_stepper`

- 功能：双轴 STEP/DIR/EN 步进驱动，按 PWM 周期精确计步，支持相对步数、剩余步数、保持使能、停止和急停。
- 当前绑定：
  - X：`TIM9_CH2/PE6`，`PE15 DIR`，`PB13 EN`
  - Y：`TIM12_CH1/PB14`，`PC13 DIR`，`PD15 EN`
- 关键接口：
  - `BSP_Stepper_MoveSteps`
  - `BSP_Stepper_Stop`
  - `BSP_Stepper_EmergencyStop`
  - `BSP_Stepper_SetHoldEnabled`
  - `BSP_Stepper_GetPosition`
  - `BSP_Stepper_GetRemaining`
- 调用者：`app_gimbal`

### `pid_core`

- 功能：只保留简单 PID 数学计算，不接 HAL、不接串口、不接遥测。
- 关键接口：
  - `PID_Core_Init`
  - `PID_Core_Reset`
  - `PID_Core_Calculate`
- 调用者：`app_track` 灰度 PID 巡线；`app_turn` 角速度闭环输出倍率。

## 3. 应用层模块

### `app_motion`

- 功能：底盘四轮 duty 直控；编码器只做观测，不做速度闭环。
- 对外接口：
  - `Motion_Init`
  - `Motion_Poll`
  - `Motion_SetDuty4(lf, rf, lb, rb)`
  - `Motion_Stop`
  - `Motion_GetDuty`
  - `Motion_GetEncoderAccum`
  - `Motion_GetEncoderDelta`
- 主要调用者：
  - `app_track`：循迹输出四轮 duty
  - `app_turn`：直角弯输出四轮 duty
  - `app_bt`：手动 `MOTOR` 命令直控

### `app_sensor`

- 功能：把 `bsp_sensor` 包装成比赛用接口，直接输出 raw 状态、归一化误差和左右角点方向。
- 对外接口：
  - `AppSensor_Init`
  - `AppSensor_Poll`
  - `AppSensor_ReadNow`
  - `AppSensor_GetRawState`
  - `AppSensor_GetNormError`
  - `AppSensor_GetStateType`
  - `AppSensor_GetCornerDirection`
  - `AppSensor_FormatStatus`
- 主要调用者：
  - `app_track`
  - `app_bt`

### `app_imu`

- 功能：维护 JY61P 当前 yaw、gyro_z、online。
- 对外接口：
  - `Imu_Init`
  - `Imu_Poll`
  - `Imu_HandleRxCplt`
  - `Imu_HandleUartError`
  - `Imu_IsOnline`
  - `Imu_GetYawDeg`
  - `Imu_GetGyroZDps`
  - `Imu_FormatStatus`
- 主要调用者：
  - `app_turn`
  - `app_track`
  - `app_bt`

### `app_vision`

- 功能：保留 USART2 MaixCAM 接收开关，使用 128 字节行缓冲接收并解析 `$P,<seq>,<target_valid>,<target_x>,<target_y>,<laser_valid>,<laser_x>,<laser_y>,<area>*<cs>` 两点坐标帧；两点同时有效时计算 `dx=target_x-laser_x`、`dy=target_y-laser_y`，维护在线、新鲜度、有效目标和坏帧计数。当前正式 MaixCAM2 坐标系为 `0..639`。
- 文件边界：`app_vision.c` 是正式 `$P` 两点目标链路；`app_vision_tools.c` 集中维护 `CAP` 采图、自动采图、`VISION STREAM` 逐帧蓝牙上报；开关在 `app_vision_config.h`。
- 对外接口：
  - `Vision_Init`
  - `Vision_Poll`
  - `Vision_HandleRxCplt`
  - `Vision_HandleUartError`
  - `Vision_SetEnabled`
  - `Vision_IsEnabled`
  - `Vision_IsOnline`
  - `Vision_GetTarget`
  - `Vision_GetState`
  - `Vision_GetStateName`
  - `Vision_FormatStatus`
- 调试工具接口在 `app_vision_tools.h`：
  - `Vision_CaptureRequest`
  - `Vision_CaptureAutoStart`
  - `Vision_CaptureAutoStop`
  - `Vision_CaptureTakeNotice`
  - `Vision_StreamSetEnabled`
  - `Vision_StreamTakeLine`
  - `Vision_StreamFormatStatus`
- 主要调用者：
  - `app_bt`
  - `app_aim`

### `app_gimbal`

- 功能：二维云台应用层，封装 X/Y 相对步数移动、保持使能、软件零点、像素误差到步数的 2x2 标定矩阵；云台方向和矩阵属于控制侧待标定项。
- 对外接口：
  - `Gimbal_Init`
  - `Gimbal_Poll`
  - `Gimbal_MoveRelativeSteps`
  - `Gimbal_MoveByPixelError`
  - `Gimbal_Zero`
  - `Gimbal_Stop`
  - `Gimbal_EStop`
  - `Gimbal_SetCalibration`
  - `Gimbal_FormatStatus`
- 主要调用者：
  - `app_aim`
  - `app_bt`

### `app_aim`

- 功能：瞄准策略骨架，消费 `Vision_GetTarget`，只按新视觉 `seq` 更新 3 帧中值滤波，再通过 `app_gimbal` 执行预追踪、一次瞄准、连续跟踪或第三问 X 轴整圈搜索瞄准；当前锁定阈值为 `2px`，退出观察阈值为 `4px`，第三问运动中发现、停稳确认和锁定确认都按新视觉帧计数到 3。
- 对外接口：
  - `Aim_Init`
  - `Aim_Poll`
  - `Aim_StartPretrack`
  - `Aim_StartOnce`
  - `Aim_StartTrack`
  - `Aim_StartQuestion3`
  - `Aim_Stop`
  - `Aim_FormatStatus`
- 主要调用者：
  - `app_bt`

### `maixcam2`

- 功能：MaixCAM2 侧脚本模块，不参与 STM32 固件构建。
- 文件：
  - `README.md`：UART2 接线、协议和烟测方法。
  - `uart_link.py`：统一配置 `/dev/ttyS2` 和 `B0/B1` pinmap。
  - `stm32_uart_smoke.py`：使用 UART2 每 100ms 发送 `$P` 测试帧。
  - `vision_common.py`：模型查找、detector 初始化和 `$P` checksum/组帧公共工具。
  - `target_vision_uart.py`：1280x720 采集，低频 640 YOLO 建 ROI，ROI 内传统视觉 refine 靶心，同时检测当前激光点后发送 `$P`。
  - `roi_probe.py`：兼容入口，转到 `target_vision_uart.py`。
- 烟测入口：MaixCAM2 运行脚本后，STM32 蓝牙发送 `VISION?` 查看 `online`、`rx`、`ok`、`seq`、`dx`。

### `app_turn`

- 功能：执行固定目标角度的直角弯，外侧前进、内侧反转；按剩余角度 `0/15/.../90` 度角速度限制曲线线性插值，用 yaw 进度推算 `rate_meas` 并通过 `pid_core` 闭环调输出倍率，再用输出斜坡降低转弯抖动。
- 对外接口：
  - `Turn_Init`
  - `Turn_Poll`
  - `Turn_Start(direction)`
  - `Turn_Stop`
  - `Turn_IsActive`
  - `Turn_WasLastTimeout`
  - `Turn_SetParam`
  - `Turn_GetParam`
  - `Turn_FormatStatus`
- 主要调用者：
  - `app_track`
  - `app_bt`

### `app_track`

- 功能：第一问循迹跑圈状态机，负责灰度 PID 巡线、`CENTER_BIAS` 居中态固定纠偏、右角点触发、角点后定时前进、可选角点停车等待、右转切换、恢复直行和圈数统计。JY61P 不参与巡线，只由 `app_turn` 用于转弯。
- 对外接口：
  - `Track_Init`
  - `Track_Poll`
  - `Track_Start`
  - `Track_Stop`
  - `Track_GetState`
  - `Track_GetStateName`
  - `Track_GetStopReasonName`
  - `Track_IsRunning`
  - `Track_SetTargetLaps`
  - `Track_GetTargetLaps`
  - `Track_GetLapsDone`
  - `Track_GetCornerCount`
  - `Track_GetElapsedMs`
  - `Track_SetParam`
  - `Track_GetParam`
  - `Track_FormatStatus`
- 状态说明：
  - `IDLE`：初始化后未开跑
  - `LINE_FOLLOW`：正常循迹，灰度 PID + `CENTER_BIAS` 控制左右轮差速
  - `CORNER_BRAKE`：右角点后立即停车保持 `CORNER_BRAKE_MS`
  - `CORNER_WAIT`：刹车保持后继续静置 `CORNER_WAIT_MS`，到时再启动转弯
  - `TURNING`：直角弯执行中
  - `RECOVER_LINE`：转弯后按基础 duty 直行恢复
  - `FINISHED`：目标圈数完成后自动停车
  - `STOPPED`：命令停止或保护停机

### `app_task`

- 功能：多题顶层调度，当前支持 `Q1_TRACK`、`Q2_AIM_STATIC`、`Q3_AIM_X_REV_SCAN`、`ADV1_AIM_TRACK` 和 `ADV_TRACK_TEST`，负责选择题目、启动当前题目、停止、复位和汇总完成/失败原因。
- 对外接口：
  - `Task_Init`
  - `Task_Poll`
  - `Task_Select`
  - `Task_SelectQuestion`
  - `Task_Start`
  - `Task_Stop`
  - `Task_Reset`
  - `Task_GetMode`
  - `Task_GetModeName`
  - `Task_GetState`
  - `Task_GetStateName`
  - `Task_GetStopReason`
  - `Task_GetStopReasonName`
  - `Task_GetElapsedMs`
  - `Task_FormatStatus`
- 状态说明：
  - `IDLE`：没有选择题目
  - `SELECTED`：已选择题目，等待启动
  - `RUNNING`：当前题目运行中
  - `FINISHED`：当前题目正常完成
  - `STOPPED`：用户停止
  - `ERROR`：启动失败、子任务异常停止或不支持的题目

### `app_bt`

- 功能：UART5 蓝牙 ASCII 行命令入口，同时托管 UART 回调分发。
- 文件边界：`app_bt.c` 只保留 UART5 DMA、行队列、`BT_Init/BT_Poll` 和 HAL UART 回调；`app_bt_commands.c` 负责命令解析、参数白名单和状态输出。
- 对外接口：
  - `BT_Init`
  - `BT_Poll`
- 内部负责：
  - `HAL_UARTEx_RxEventCallback`：处理 UART5 DMA 空闲接收
  - `HAL_UART_RxCpltCallback`：分发给 `app_imu` 和 `app_vision`
  - `HAL_UART_ErrorCallback`：分发串口错误恢复

## 4. 常用调用场景

### 手动直控电机

1. 蓝牙发送：`MOTOR 30 30 30 30`
2. `app_bt` 解析后调用 `Motion_SetDuty4`
3. `app_motion` 直接下发到 `bsp_dcmotor`

### 云台定步烟测

1. 蓝牙发送：`GIMBAL?`
2. 蓝牙发送：`GIMBAL EN 1`
3. 低速小步数测试：`GIMBAL MOVE X 20 200`、`GIMBAL MOVE Y 20 200`
4. 用 `GIMBAL?` 查看 `x_pos/y_pos` 和 `x_rem/y_rem`
5. 异常时发送：`GIMBAL ESTOP`

### 视觉瞄准骨架

1. MaixCAM 发送 `$P` 两点坐标帧，`app_vision` 更新 `dx/dy`
2. `app_gimbal` 上电默认加载半增益像素到步数矩阵；蓝牙仍可用 `GIMBAL CAL SET a b c d` 覆盖
3. `AIM ONCE` 调用 `Aim_StartOnce`，误差超阈值时经 `Gimbal_MoveByPixelError` 发一段定步运动
4. `TASK 2` / `TASK 3` / `TASK ADV1` 选择后由 `app_task` 调用 `Aim_StartPretrack()`，先自动打开视觉接收，云台再按视觉误差预追踪，但不做任务完成判定
5. `TASK 2` + `TASK START` 由 `app_task` 启动 `Q2_AIM_STATIC`，内部调用同一套 `Aim_StartOnce(2000)` 并等待 `LOCKED` 或 `ERROR`
6. `TASK 3` + `TASK START` 由 `app_task` 启动 `Q3_AIM_X_REV_SCAN`，先只动 X 轴按固定方向整圈搜索；运动中看到至少 3 个新的有效视觉帧后停止搜索，停稳 100ms 后再静止确认 3 个新有效帧，最后进入同一套滤波和分段增益闭环
7. `AIM TRACK` / ADV1 跟踪默认每约 25ms 在云台空闲时按最新像素误差发一小段定步运动，直线闭环默认 `AIM_TRACK_SPEED_SPS=3500`、`AIM_TRACK_GAIN_SCALE=1.60`

### 自动循迹

1. 蓝牙发送：`TRACK START`
2. `app_bt` 通过 `app_task` 选择并启动 `Q1_TRACK`
3. `app_task` 调用 `Track_Start`
4. `app_track` 在 `LINE_FOLLOW` 中周期调用 `AppSensor_ReadNow`
5. 灰度 `norm` 进入 `pid_core`，输出 `line` 修正，再叠加 `CENTER_BIAS`
6. 左右轮 duty 修正经 `Motion_SetDuty4` 下发到底盘
7. 识别右角点后进入 `CORNER_BRAKE`，停车保持后进入 `CORNER_WAIT`，再启动右转
8. 每完成 4 个有效转弯计 1 圈，达到 `LAPS` 后自动停车

### 自动直角弯

1. `app_sensor` 识别到右角点 `00111/01111`；左角点当前由 `app_track` 忽略
2. `app_track` 进入 `CORNER_BRAKE`，立即 `Motion_Stop()` 并保持 `CORNER_BRAKE_MS`
3. 进入 `CORNER_WAIT`，继续停车等待 `CORNER_WAIT_MS`
4. 时间到后调用现有 `Turn_Start(TURN_DIR_RIGHT)`
5. `app_turn` 在 `Turn_Poll` 中持续看 `Imu_GetYawDeg`，用 yaw 进度推算角速度并闭环调整输出倍率
6. 到达 `TURN_ANGLE` 附近后进入内部 `SETTLE`，按 `TURN_RAMP` 把输出降到 0；超时 `MAX_TURN_MS` 直接停车
7. `app_track` 进入 `RECOVER_LINE`

## 5. 蓝牙白名单参数归属

| 参数 | 归属模块 | 注释说明 |
| --- | --- | --- |
| `BASE` | `app_track` | 循迹基础速度，直线和出弯恢复都靠它 |
| `KP` | `app_track` | 灰度 PID 比例强度 |
| `KD` | `app_track` | 灰度 PID 微分阻尼强度 |
| `CENTER_BIAS` / `BIAS` | `app_track` | 居中态固定纠偏 duty，NORMAL 默认 `-0.8`，ADV 默认 `1.3` |
| `CORNER_BRAKE_MS` | `app_track` | 右角点后停车保持时间，NORMAL/ADV 默认 `100ms` |
| `CORNER_WAIT_MS` | `app_track` | 刹车保持后继续静置等待时间，NORMAL/ADV 默认 `80ms` |
| `RECOVER_MS` | `app_track` | 转完后先直走多久，再回循迹 |
| `TURN_OUT` | `app_turn` | 外侧轮前进速度，决定转弯快慢 |
| `TURN_IN` | `app_turn` | 内侧轮反转强度，决定转弯利索程度 |
| `TURN_ANGLE` | `app_turn` | 目标 yaw 角度，决定转多少度停 |
| `MAX_TURN_MS` | `app_turn` | 超时保护，防止异常时一直转 |
| `TURN_RAMP` | `app_turn` | 每 10ms 最大 duty 改变量，降低转弯输出台阶 |
| `TURN_RATE_SCALE` | `app_turn` | `TURN_R0~TURN_R90` 角速度限制曲线整体倍率 |
| `TURN_RATE_KP` | `app_turn` | 角速度闭环比例增益 |
| `TURN_RATE_ENABLE/KI/KD/MIN_SCALE/MAX_SCALE/I_LIMIT/FILTER` | `app_turn` | 角速度闭环使能、增益、倍率限幅、积分限幅和滤波参数 |
| `TURN_STOP_RATE` | `app_turn` | 内部 `SETTLE` 阶段放行的 gyro_z 阈值 |
| `TURN_R0/R15/.../R90` | `app_turn` | 剩余角度每 15 度一个最大 gyro_z 标定点，中间线性插值 |
| `LAPS` / `N` | `app_track` | 目标圈数，范围 1~5 |
| `AIM_TRACK_INTERVAL_MS/SPEED_SPS/GAIN_SCALE` | `app_aim` | 预追踪和直线视觉闭环节拍、速度和增益倍率 |
| `AIM_TURN_INTERVAL_MS` | `app_aim` | 转弯前馈发步节拍，默认 `15ms` |
| `AIM_TURN_FF_X/Y_PER_DEG` | `app_aim` | `TURNING` 阶段按 yaw 进度产生的云台步数/度 |
| `AIM_TURN_FF_GYRO_X/Y` | `app_aim` | `TURNING` 阶段按 gyro_z 和时间补偿的云台步数前馈 |

蓝牙 `GET/GET1/GET2` 当前是现场 ADV 调参快照，回显以 `ADV_TURN_*` 和瞄准参数为主；普通 `TURN_*` 仍可通过 `SET TURN_*` 修改，但不在当前 `GET` 快照里完整展开。
