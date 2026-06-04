# 项目地图

## 目标
- 当前工程：STM32F407 HAL 竞赛版 `hal3.0`，目标是 E 题简易自行瞄准装置的底盘循迹、静态瞄准、动态跟踪与现场蓝牙调参。
- 当前固件主线：`app_task` 多题调度；四轮 duty 直控；五路灰度 PID 循迹；JY61P yaw 直角弯；UART5 蓝牙 ASCII 命令；USART2 MaixCAM `$P` 两点视觉帧；TIM9/TIM12 双轴步进云台。
- 基本要求（1）：小车沿 100cm 正方形黑线自动循迹，圈数 `N/LAPS=1~5` 可设，默认只接受右角点，4 个角点计 1 圈，到圈数自动停车。
- 基本要求（2）（3）：`TASK 2`/`TASK 3` 选择后先进入 `AIM_STATE_PRETRACK` 预追踪；`TASK START` 后分别执行静态闭环或 X 轴整圈搜索后静态闭环；`app_aim` 以最新 raw 误差和 3 帧中值误差共同确认锁定。
- 发挥（1）当前入口：`TASK ADV1`/`TASK A1` 选择后先预追踪，`TASK START` 同时启动 ADV 循迹和 `Aim_StartTrack()` 连续视觉跟踪；`TASK ADVTRACK`/`TASK AT` 是 ADV 巡线-only 测试入口。
- 后续发挥（2）可复用 ADV1 组合并改目标圈数；发挥（3）应在 `app_aim` 增加圆轨迹相位目标，不把画圆逻辑放进 `app_track` 或 `app_gimbal`。
- 非目标：不做 Flash 参数保存，不把 PC/LLM 自动调参链路放回固件，不在 ISR/HAL callback 中做业务决策。

## 硬件
- MCU/board：STM32F407xx，CubeMX 工程文件 `hal3.0.ioc`，CMake target 为 `hal3_0`。
- Motors：四轮 TB 驱动由 `app_motion` 统一拥有；前轮 PWM `TIM2 CH3/CH4`，后轮 PWM `TIM1 CH3/CH4`，方向脚绑定在 `Core/Inc/main.h` 和 `app_motion.c`。
- Encoders：四路编码器由 `app_motion` 观测；LF `TIM3`，RF `TIM4`，LB `TIM5`，RB `TIM8`。
- Sensors：五路灰度输入为 `PC0/PC1/PC2/PC3/PB9`，由 `bsp_sensor` 和 `app_sensor` 读取。
- UART：`UART5` 115200 蓝牙；`USART3` 115200 JY61P；`USART2` 115200 MaixCAM/视觉。
- DMA/IRQ：UART5 RX 使用 `DMA1_Stream0 ReceiveToIdle`；USART3 配 `DMA1_Stream1` 但 JY61P BSP 当前走单字节 IT；USART2 走单字节 IT。
- Stepper/Gimbal：X 轴 `TIM9_CH2/PE6` + `PE15 DIR` + `PB13 EN`，X/Y 正向 DIR 当前均为 `GPIO_PIN_RESET`；Y 轴 `TIM12_CH1/PB14` + `PC13 DIR` + `PD15 EN`；Update IRQ 用于按 PWM 周期计步；现场实测 `GIMBAL MOVE X <负步数>` 和 `GIMBAL MOVE Y <负步数>` 都是顺时针转。
- MaixCAM2：`B0/UART2_TX` 接 STM32 `PD6/USART2_RX`，`B1/UART2_RX` 接 STM32 `PD5/USART2_TX`，两板共地；MaixPy UART 设备 `/dev/ttyS2`，波特率 `115200`。
- MaixCAM2 正式视觉：`APP_MODE="vision_track"`，链路为 `1280x720 camera -> 640 YOLO ROI seed -> ROI refine + laser refine -> UART2 $P`；`target_yolo.mud` 指向 `red_circle_new_640_maixcam2_*.axmodel`，目标中心和激光点均映射为 `0..639` 协议坐标。

## 代码地图
- `Core/`、`Drivers/`、`cmake/stm32cubemx/` 是 CubeMX/HAL 骨架和生成入口，尽量只维护 `USER CODE` 区。
- `CMakeLists.txt` 把 `modular3.0/` 下用户模块编进 `hal3_0`。
- `modular3.0/bsp_*` 是硬件薄封装：DC motor、encoder、gray sensor、JY61P、STEP/DIR/EN stepper。
- `modular3.0/pid_core` 是平台无关 PID 数学核，当前供 `app_track` 灰度 PID 循迹和 `app_turn` 角速度闭环使用。
- `modular3.0/app_motion` 统一拥有四轮 PWM/方向脚和编码器观测；其他模块通过 `Motion_*` 接口输出底盘动作。
- `modular3.0/app_sensor`、`app_imu`、`app_vision` 分别包装灰度、JY61P、MaixCAM 状态。
- `modular3.0/app_track` 拥有循迹跑圈状态机；`app_turn` 拥有 90 度直角弯；`app_task` 只做多题组合调度。
- `modular3.0/app_gimbal` 拥有二维云台相对步数、保持使能、软件零点和 2x2 像素误差到步数矩阵。
- `modular3.0/app_aim` 消费 `Vision_GetTarget()` 并调用 `app_gimbal`，实现一次瞄准、连续跟踪和第三问 X 轴搜索。
- `modular3.0/app_bt/app_bt.c` 负责 UART5 DMA、行队列和 HAL UART callback 托管；`app_bt_commands.c` 负责 ASCII 命令解析与分发。
- `modular3.0/app_vision/app_vision.c` 负责正式 `$P,<seq>,<target_valid>,<target_x>,<target_y>,<laser_valid>,<laser_x>,<laser_y>,<area>*<cs>` 解析；`valid` 表示目标和激光两点同时有效；`app_vision_tools.c` 只放 `CAP`/`CAP AUTO`/`VISION STREAM` 调试工具。
- `modular3.0/maixcam2` 是 MaixCAM2 侧项目根；`main.py` 按 `app_config.py` 选择 `vision_track`、`dataset_capture`、`interval_capture`、`roi_probe` 或 `capture`，当前默认 `APP_MODE = "vision_track"`；`uart_link.py` 统一配置 UART2 `/dev/ttyS2` 和 `B0/B1` pinmap；`vision_common.py` 负责模型查找、detector 初始化和 `$P` 组帧。
- 模块接口速查在 `modular3.0/MODULE_GUIDE.md`；总览、命令和参数说明在 `README_COMPETITION.md`；`README.md` 要求可调参数后保留简洁中文注释。

## 运行路径
- `main.c` 初始化顺序：HAL/clock/GPIO/DMA/TIM/UART 后，依次 `Motion_Init`、`AppSensor_Init`、`Imu_Init`、`Vision_Init`、`Gimbal_Init`、`Aim_Init`、`Turn_Init`、`Track_Init`、`Task_Init`、`BT_Init`。
- 主循环顺序：`Imu_Poll` -> `Vision_Poll` -> `Gimbal_Poll` -> `Aim_Poll` -> `AppSensor_Poll` -> `Turn_Poll` -> `Track_Poll` -> `Task_Poll` -> `BT_Poll` -> `Motion_Poll`。
- 循迹状态机：`IDLE/LINE_FOLLOW/CORNER_BRAKE/CORNER_WAIT/TURNING/RECOVER_LINE/FINISHED/STOPPED`。
- 普通循迹 preset：`BASE=33`、`KP=60`、`KD=8`、`CENTER_BIAS=-0.8`、`CORNER_BRAKE_MS=100`、`CORNER_WAIT_MS=80`、`RECOVER_MS=0`、`LEFT_TRIM/RIGHT_TRIM=0.89/1.00`。
- ADV 循迹 preset：`BASE=30`、`KP=50`、`KD=8`、`CENTER_BIAS=1.3`、`CORNER_BRAKE_MS=100`、`CORNER_WAIT_MS=80`、`RECOVER_MS=0`、`LEFT_TRIM/RIGHT_TRIM=0.95/1.00`。
- 角点链：灰度右角点 -> `CORNER_BRAKE` 停车保持 -> `CORNER_WAIT` 原地静置 -> `Turn_Start(TURN_DIR_RIGHT)` -> `app_turn` 按 yaw 进度角速度闭环限速转弯 -> `RECOVER_LINE`。
- 转弯默认值：`TURN_OUT=55`、`TURN_IN=-4`、`TURN_ANGLE=88`、`TURN_RAMP=3.0`、`TURN_RATE_SCALE=0.60`、`TURN_RATE_KP/KI/KD=0.010/0/0`、`TURN_RATE_ENABLE=1`、`TURN_RATE_MIN/MAX_SCALE=0.75/1.15`、`TURN_RATE_FILTER=0.30`、`TURN_STOP_RATE=25`、`MAX_TURN_MS=90000`。
- ADV 专属转弯：`ADV_TURN_SCOPE` 默认 `3`，表示 ADV 任务每圈第 3 个弯使用 `ADV_TURN_*`；默认覆盖 `OUT=50`、`IN=-8`、`ANGLE=88`、`RAMP=3.0`、`RATE_SCALE=0.60`、`RATE_KP/KI/KD=0.010/0/0`、`RATE_MIN/MAX_SCALE=0.75/1.15`、`RATE_I_LIMIT=600`、`RATE_FILTER=0.30`、`R0/R15/R30/R45/R60/R75/R90=60/60/60/60/60/75/90`；未覆盖项仍沿用 `TURN_*`，普通 Q1 和手动 `TURN L/R` 仍使用 `TURN_*`。
- 转弯角速度曲线：`TURN_R0/R15/R30/R45/R60/R75/R90=30/30/30/45/60/75/75` deg/s。
- 瞄准链：MaixCAM `$P` 两点帧 -> `app_vision` 计算 `dx=target_x-laser_x`、`dy=target_y-laser_y` -> `app_aim` 3 帧中值滤波/状态机 -> `app_gimbal` -> `bsp_stepper` -> TIM9/TIM12 STEP。
- `app_gimbal` 默认半增益矩阵：`[-1.07 -0.05; -0.04 -0.91]`，一次瞄准默认移动速度 `1000 sps`、加速度 `6000 sps^2`。
- `app_aim` 锁定阈值 `2px`，退出观察阈值 `4px`，锁定确认 3 个新有效帧；Q3 默认 X 轴搜索 `2400` 步、`1000 sps`、停稳 `100ms`。
- `Aim_StartPretrack/Once/Track/Question3` 会先 `Vision_SetEnabled(1U)`，避免此前 `VISION OFF` 后选题不接收坐标帧。
- ADV/预追踪动态瞄准默认参数：`AIM_TRACK_INTERVAL_MS=25`、`AIM_TRACK_SPEED_SPS=3500`、`AIM_TRACK_GAIN_SCALE=1.60`、`AIM_LINE_PRED_X/Y=1.8/0.30`，`AIM_TURN_INTERVAL_MS=15`，`AIM_TURN_FF_X/Y_PER_DEG=10.0/0`，`AIM_TURN_FF_GYRO_X/Y=0.70/0`，`AIM_TURN_FF_MAX_STEP=600`，`AIM_TURN_FF_SPEED_SPS=4000`；固定转弯预打 `AIM_TURN_PREFEED_X/Y` 已废弃。
- 蓝牙链：UART5 ReceiveToIdle DMA -> `HAL_UARTEx_RxEventCallback` in `app_bt` -> 行队列 -> `BT_Poll` -> `app_bt_commands`。
- 普通 UART 回调由 `app_bt` 托管并分发到 `Imu_HandleRxCplt`、`Vision_HandleRxCplt`；错误回调同样分发恢复。
- 步进链：`HAL_TIM_PeriodElapsedCallback` 在 `bsp_stepper.c` 中转给 `BSP_Stepper_TIM_PeriodElapsedCallback` 计步、调速、停机。

## 接入规则
- 新底盘行为优先接入 `app_track`、`app_turn`、`app_motion`、`app_sensor` 等应用层模块；BSP 只做硬件薄封装。
- 多题选择、总启动/总停止、总完成/失败原因归 `app_task`；单题能力留在对应 app 模块。
- 新蓝牙命令接入 `app_bt_commands.c`，再调用对应 app 模块公开接口；不要在 HAL callback 里解析业务命令。
- 新视觉协议解析归 `app_vision`；正式瞄准策略归 `app_aim`；云台运动语义归 `app_gimbal`。
- `app_track` 负责圈数/停车和循迹状态；`app_turn` 负责角度转弯；两者不要直接调用 `app_gimbal`。
- ADV 动态瞄准上下文由 `app_task` 通过 `Aim_UpdateTrackHint()` 喂给 `app_aim`；`CORNER_BRAKE/CORNER_WAIT` 阶段云台进入 `TURN_WAIT_HOLD` 不做固定预打，`TURNING` 阶段才按真实 yaw/gyro 进入 `TURN_FEED` 连续小步前馈。
- MaixCAM2 正式入口是 `target_vision_uart.py`：`FULL_SCAN` 只用 640 YOLO 建 ROI，并持续发送 `$P target=0 laser=0` 等待精定位；`ROI_TRACK` 每帧在高分辨率 ROI 内做黑框 refine，白底/白纸检测已移除，纸面门控由黑框内缩得到的 `paper_rect` 提供，同时检测当前激光点，发送同步 `$P` 两点帧；target miss 或 laser miss 时 `valid=0`，不沿用旧点；周期或 miss 时低频 YOLO rescan；`ROI_LOST`/`ERROR` 发空帧后恢复；正式模式同时监听 `PING`、`CAP <id>`、`ROI RESET`。
- MaixCAM2 当前视觉优先任务：YOLO 只做红圆粗定位和 ROI seed；`ROI_TRACK` 先用当前 ROI 和 YOLO 扩大区的 union 搜索空心黑框，黑框候选必须通过边缘黑像素和内部非黑的空心校验；红圆中心按赛题几何关系等效为黑框中心，正式 `target_x/y` 优先使用可信黑框四边形对角线交点，角点不可信时退回 bbox 中心，不用空心黑框 blob 质心。
- MaixCAM2 后续待完成：如果四边形中心在大角度近景仍有系统偏差，再做透视校正，用靶纸标准中心反投影回图像坐标。
- MaixCAM2 正式激光点必须先通过当前帧 `paper_rect` 纸面门控；禁止用 `full`、`track_roi`、`black_rect` 或红色目标图案回退作为正式 `laser_valid=1` 来源；完整纸面搜索保持保守形状过滤，局部预测/上一帧小窗口允许更宽松的移动 blob 过滤。
- MaixCAM2 激光坐标使用现场阈值：在当前纸面门控内按 `LASER_THRESHOLDS = [[0,100,-128,127,-19,127]]` 且 `invert=True` 找 blob；优先搜索最近有效激光的预测/上一帧 `96x96` 小窗口，短时丢帧仍保留搜索记忆但不复用旧坐标，未命中再搜索完整纸面门控；激光候选按紧凑度、圆度、适中像素量和局部预测接近度评分，不再按最大面积选择。
- 正式视觉只保留 `target_vision_uart.py` 两点链路；不保留旧单点正式链路。
- STM32 控制侧只接收 `$P` 两点协议，不再用固定目标点标定；云台极性、像素到步数矩阵和 `AIM_*` 动态跟踪参数仍需现场标定。
- `CAP`/`CAP AUTO`/`VISION STREAM` 是一次性调试/采数入口，不接入 `app_task` 比赛任务链路，且运行时不能阻塞底盘轮询。
- 新硬件驱动先放入 `bsp_*`，应用策略放入 `app_*`；不要让 BSP 依赖比赛状态机。
- 保持 `main.c` 只做初始化和固定轮询调度，不把复杂状态机塞进主循环。

## 验证
- 最小构建：
  ```powershell
  cmake --preset Debug
  cmake --build --preset Debug
  ```
- VSCode 默认构建任务：`STM32: Build hal3 Debug`；烧录任务：`STM32: Flash hal3 Debug ELF`，目标 `build/Debug/hal3_0.elf`。
- 蓝牙基础烟测：`PING`、`STATUS`、`TASK?`、`SENSOR?`、`IMU?`、`VISION?`、`GIMBAL?`、`AIM?`、`GET`、`GET1`、`GET2`。
- 底盘烟测顺序：先 `MOTOR lf rf lb rb` 校四轮方向，再 `TURN L/R` + `TURN?`，最后 `TASK 1`/`TASK START` 或 `TRACK START`。
- Q1 循迹烟测：观察 `TRACK?` 的 `state`、`preset`、`raw`、`corner`、圈数和 stop reason；需要灰度误差细节时看 `SENSOR?`，参数回显用 `GET`。
- MaixCAM2 链路烟测：运行 `modular3.0/maixcam2/stm32_uart_smoke.py`，蓝牙 `VISION?` 应看到 `online=1`、`rx/ok/seq` 增长、`pair=1`、`dx` 变化。
- MaixCAM2 正式视觉烟测：上传整个 `modular3.0/maixcam2` 文件夹并运行 `main.py`；终端应看到 `FULL_SCAN/ROI_TRACK`、YOLO rescan、refine quality、`target_proto`、`laser_proto`、`pair/dx/dy` 和 `tx_pair/tx_empty`，蓝牙 `VISION STREAM ON` 应持续输出 `OK VRAW`，蓝牙 `CAP` 应触发 Maix 端 `rx: CAP` 和 `CAP OK/ERR` 回包。
- MaixCAM2 打包/静态检查：`python -m py_compile` 显式检查 `modular3.0/maixcam2/*.py`；`app.yaml` 只应打包当前 `vision_track` 两点链路相关文件，正式入口残留旧单点链路时应删除。
- STM32 逐帧视觉调试：`VISION STREAM ON` 后应按成功解析 `$P` 帧输出 `OK VRAW`，调完必须 `VISION STREAM OFF`。
- 云台烟测：硬件限位未确认前只用低速小步数，如 `GIMBAL MOVE X 20 200`、`GIMBAL MOVE Y 20 200`、`GIMBAL ZERO`、`GIMBAL STOP`/`GIMBAL ESTOP`。
- 发挥（1）烟测：`TASK ADV1` 后确认 `AIM? state=PRETRACK` 且误差收敛；`TASK START` 后确认 `TASK? mode=ADV1_AIM_TRACK`、`TRACK? preset=ADV`、`AIM? state=TRACKING`，完成时 `app_task` 应停止底盘和瞄准。

## 护栏
- `app_motion` 是电机和编码器所有权边界，其他模块不要直接操作四轮 PWM/方向脚。
- `app_task` 只做多题顶层调度，不直接操作 GPIO/PWM/UART，也不承载循迹或瞄准细节。
- `app_bt` 是 UART5 收发和 HAL UART callback 分发点，避免重复定义 HAL UART callback。
- `app_vision_tools` 只承载采图和逐帧流调试，不承载正式视觉/瞄准策略。
- 传统视觉 refine 和激光点检测只在 MaixCAM2 侧产生 `$P`，不要把传统视觉逻辑放进 STM32 `app_aim`，也不要让 STM32 同时兼容两套正式视觉协议。
- `Track_SetParam`、`Turn_SetParam`、`Aim_SetParam` 的白名单参数只在运行期生效，不保存 Flash。
- 基本要求（1）调试时不要启动瞄准/云台动作；基本要求（2）（3）和发挥题的瞄准策略应在 `app_aim` 内维护。
- `Drivers/`、CubeMX 生成初始化函数、`Core/Src/stm32f4xx_it.c`、HAL 库源码不要加入业务逻辑。
- MaixCAM2 侧脚本修改后按整个 `modular3.0/maixcam2` 文件夹上传/运行，不假设 MaixVision 支持热加载或单文件烧录。
