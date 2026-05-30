# 项目地图

## 目标
- 当前工程：STM32F407 HAL 竞赛版 `hal3.0`，目标是 E 题简易自行瞄准装置的底盘循迹、静态瞄准、动态跟踪与现场蓝牙调参。
- 当前固件主线：`app_task` 多题调度；四轮 duty 直控；五路灰度 PID 循迹；JY61P yaw 直角弯；UART5 蓝牙 ASCII 命令；USART2 MaixCAM `$V` 视觉帧；TIM9/TIM12 双轴步进云台。
- 基本要求（1）：小车沿 100cm 正方形黑线自动循迹，圈数 `N/LAPS=1~5` 可设，默认只接受右角点，4 个角点计 1 圈，到圈数自动停车。
- 基本要求（2）（3）：`TASK 2` 做静态闭环瞄准，`TASK 3` 做 X 轴整圈搜索后静态闭环；`app_aim` 以最新 raw 误差和 3 帧中值误差共同确认锁定。
- 发挥（1）当前入口：`TASK ADV1`/`TASK A1` 后 `TASK START`，同时启动 ADV 循迹和 `Aim_StartTrack()` 连续视觉跟踪；`TASK ADVTRACK`/`TASK AT` 是 ADV 巡线-only 测试入口。
- 后续发挥（2）可复用 ADV1 组合并改目标圈数；发挥（3）应在 `app_aim` 增加圆轨迹相位目标，不把画圆逻辑放进 `app_track` 或 `app_gimbal`。
- 非目标：不做 Flash 参数保存，不把 PC/LLM 自动调参链路放回固件，不在 ISR/HAL callback 中做业务决策。

## 硬件
- MCU/board：STM32F407xx，CubeMX 工程文件 `hal3.0.ioc`，CMake target 为 `hal3_0`。
- Motors：四轮 TB 驱动由 `app_motion` 统一拥有；前轮 PWM `TIM2 CH3/CH4`，后轮 PWM `TIM1 CH3/CH4`，方向脚绑定在 `Core/Inc/main.h` 和 `app_motion.c`。
- Encoders：四路编码器由 `app_motion` 观测；LF `TIM3`，RF `TIM4`，LB `TIM5`，RB `TIM8`。
- Sensors：五路灰度输入为 `PC0/PC1/PC2/PC3/PB9`，由 `bsp_sensor` 和 `app_sensor` 读取。
- UART：`UART5` 115200 蓝牙；`USART3` 115200 JY61P；`USART2` 115200 MaixCAM/视觉。
- DMA/IRQ：UART5 RX 使用 `DMA1_Stream0 ReceiveToIdle`；USART3 配 `DMA1_Stream1` 但 JY61P BSP 当前走单字节 IT；USART2 走单字节 IT。
- Stepper/Gimbal：X 轴 `TIM9_CH2/PE6` + `PE15 DIR` + `PB13 EN`；Y 轴 `TIM12_CH1/PB14` + `PC13 DIR` + `PD15 EN`；Update IRQ 用于按 PWM 周期计步。
- MaixCAM Pro：A19/TX 接 STM32 `PD6/USART2_RX`，A18/RX 可接 `PD5/USART2_TX`，两板共地；MaixPy UART 设备 `/dev/ttyS1`。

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
- `modular3.0/app_vision/app_vision.c` 负责正式 `$V,<seq>,<valid>,<x>,<y>,<dx>,<dy>,<area>*<cs>` 解析；`app_vision_tools.c` 只放 `CAP`/`CAP AUTO`/`VISION STREAM` 调试工具。
- `modular3.0/maixcam_pro` 是 MaixCAM Pro 侧项目根；`main.py` 按 `app_config.py` 选择 `capture` 或 `yolo`，当前默认 `APP_MODE = "yolo"`。
- `modular3.0/maixcam_pro_debug` 是历史调试图片/样本复盘目录，不参与 STM32 构建或 MaixCAM 正式入口。
- 模块接口速查在 `modular3.0/MODULE_GUIDE.md`；总览、命令和参数说明在 `README_COMPETITION.md`；`README.md` 要求可调参数后保留简洁中文注释。

## 运行路径
- `main.c` 初始化顺序：HAL/clock/GPIO/DMA/TIM/UART 后，依次 `Motion_Init`、`AppSensor_Init`、`Imu_Init`、`Vision_Init`、`Gimbal_Init`、`Aim_Init`、`Turn_Init`、`Track_Init`、`Task_Init`、`BT_Init`。
- 主循环顺序：`Imu_Poll` -> `Vision_Poll` -> `Gimbal_Poll` -> `Aim_Poll` -> `AppSensor_Poll` -> `Turn_Poll` -> `Track_Poll` -> `Task_Poll` -> `BT_Poll` -> `Motion_Poll`。
- 循迹状态机：`IDLE/LINE_FOLLOW/CORNER_ADVANCE/CORNER_WAIT/TURNING/RECOVER_LINE/FINISHED/STOPPED`。
- 普通循迹 preset：`BASE=33`、`KP=60`、`KD=8`、`CENTER_BIAS=-0.8`、`CORNER_ADVANCE_MS=20`、`CORNER_WAIT_ENABLE/MS=0/0`、`RECOVER_MS=0`、`LEFT_TRIM/RIGHT_TRIM=0.89/1.00`。
- ADV 循迹 preset：`BASE=26`、`KP=50`、`KD=8`、`CENTER_BIAS=1.3`、`CORNER_ADVANCE_MS=50`、`CORNER_WAIT_ENABLE/MS=0/0`、`RECOVER_MS=0`、`LEFT_TRIM/RIGHT_TRIM=0.95/1.00`。
- 角点链：灰度右角点 -> `CORNER_ADVANCE` 按 `BASE/BASE` 前进 -> 可选 `CORNER_WAIT` 原地停等 -> `Turn_Start(TURN_DIR_RIGHT)` -> `app_turn` 按 yaw 进度角速度闭环限速转弯 -> `RECOVER_LINE`。
- 转弯默认值：`TURN_OUT=55`、`TURN_IN=-4`、`TURN_ANGLE=95`、`TURN_RAMP=3.0`、`TURN_RATE_SCALE=0.60`、`TURN_RATE_KP/KI/KD=0.010/0/0`、`TURN_RATE_ENABLE=1`、`TURN_RATE_MIN/MAX_SCALE=0.75/1.15`、`TURN_RATE_FILTER=0.30`、`TURN_STOP_RATE=25`、`MAX_TURN_MS=90000`。
- 转弯角速度曲线：`TURN_R0/R15/R30/R45/R60/R75/R90=30/30/30/45/60/75/75` deg/s。
- 瞄准链：MaixCAM `$V` -> `app_vision` -> `app_aim` 3 帧中值滤波/状态机 -> `app_gimbal` -> `bsp_stepper` -> TIM9/TIM12 STEP。
- `app_gimbal` 默认半增益矩阵：`[-1.07 -0.05; 0.04 0.91]`，默认移动速度 `1000 sps`、加速度 `6000 sps^2`。
- `app_aim` 锁定阈值 `2px`，退出观察阈值 `4px`，锁定确认 3 个新有效帧；Q3 默认 X 轴搜索 `2400` 步、`1000 sps`、停稳 `100ms`。
- ADV 动态瞄准默认参数：`AIM_LINE_PRED_X/Y=1.0/0.15`，`AIM_TURN_PREFEED_X/Y=320/0`，`AIM_TURN_FF_X/Y_PER_DEG=7.5/0`，`AIM_TURN_FF_GYRO_X/Y=0.40/0`，`AIM_TURN_FF_MAX_STEP=300`，`AIM_TURN_FF_SPEED_SPS=4000`。
- 蓝牙链：UART5 ReceiveToIdle DMA -> `HAL_UARTEx_RxEventCallback` in `app_bt` -> 行队列 -> `BT_Poll` -> `app_bt_commands`。
- 普通 UART 回调由 `app_bt` 托管并分发到 `Imu_HandleRxCplt`、`Vision_HandleRxCplt`；错误回调同样分发恢复。
- 步进链：`HAL_TIM_PeriodElapsedCallback` 在 `bsp_stepper.c` 中转给 `BSP_Stepper_TIM_PeriodElapsedCallback` 计步、调速、停机。

## 接入规则
- 新底盘行为优先接入 `app_track`、`app_turn`、`app_motion`、`app_sensor` 等应用层模块；BSP 只做硬件薄封装。
- 多题选择、总启动/总停止、总完成/失败原因归 `app_task`；单题能力留在对应 app 模块。
- 新蓝牙命令接入 `app_bt_commands.c`，再调用对应 app 模块公开接口；不要在 HAL callback 里解析业务命令。
- 新视觉协议解析归 `app_vision`；正式瞄准策略归 `app_aim`；云台运动语义归 `app_gimbal`。
- `app_track` 负责圈数/停车和循迹状态；`app_turn` 负责角度转弯；两者不要直接调用 `app_gimbal`。
- ADV 动态瞄准上下文由 `app_task` 通过 `Aim_UpdateTrackHint()` 喂给 `app_aim`；`app_aim` 将 `CORNER_ADVANCE/CORNER_WAIT/TURNING/RECOVER_LINE` 视为转弯相关阶段，再决定视觉预测或转弯前馈。
- MaixCAM 第一版保持 `320x240` 全图坐标；激光等效瞄准点 `aim_x/aim_y` 优先在 MaixCAM 侧校准，接入激光后 `dx/dy` 不应继续默认相对画面中心。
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
- Q1 循迹烟测：观察 `TRACK?` 的 `preset`、`raw/norm/corner`、`kp/kd/center_bias`、`corner_advance_ms`、`corner_wait_enable/ms`、`line/corr`、圈数和 stop reason。
- MaixCAM 链路烟测：运行 `modular3.0/maixcam_pro/stm32_uart_smoke.py`，蓝牙 `VISION?` 应看到 `online=1`、`rx/ok/seq` 增长、`dx` 变化。
- MaixCAM YOLO 烟测：上传整个 `modular3.0/maixcam_pro` 文件夹，确认 `target_yolo.mud` 和 `.cvimodel` 在项目根；蓝牙 `VISION?` 检查 `valid/x/y/dx/dy/area` 合理。
- STM32 逐帧视觉调试：`VISION STREAM ON` 后应按成功解析 `$V` 帧输出 `OK VRAW`，调完必须 `VISION STREAM OFF`。
- 云台烟测：硬件限位未确认前只用低速小步数，如 `GIMBAL MOVE X 20 200`、`GIMBAL MOVE Y 20 200`、`GIMBAL ZERO`、`GIMBAL STOP`/`GIMBAL ESTOP`。
- 发挥（1）烟测：`TASK ADV1`、`TASK START` 后确认 `TASK? mode=ADV1_AIM_TRACK`、`TRACK? preset=ADV`、`AIM? state=TRACKING`，完成时 `app_task` 应停止底盘和瞄准。

## 护栏
- `app_motion` 是电机和编码器所有权边界，其他模块不要直接操作四轮 PWM/方向脚。
- `app_task` 只做多题顶层调度，不直接操作 GPIO/PWM/UART，也不承载循迹或瞄准细节。
- `app_bt` 是 UART5 收发和 HAL UART callback 分发点，避免重复定义 HAL UART callback。
- `app_vision_tools` 只承载采图和逐帧流调试，不承载正式视觉/瞄准策略。
- `Track_SetParam`、`Turn_SetParam`、`Aim_SetParam` 的白名单参数只在运行期生效，不保存 Flash。
- 基本要求（1）调试时不要启动瞄准/云台动作；基本要求（2）（3）和发挥题的瞄准策略应在 `app_aim` 内维护。
- `Drivers/`、CubeMX 生成初始化函数、`Core/Src/stm32f4xx_it.c`、HAL 库源码不要加入业务逻辑。
- MaixCAM Pro 侧脚本修改后按整个 `modular3.0/maixcam_pro` 文件夹上传/运行，不假设 MaixVision 支持热加载或单文件烧录。
