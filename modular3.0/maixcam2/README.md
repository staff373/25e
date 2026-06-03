# MaixCAM2 UART2 Vision Module

This folder is the MaixCAM2-side runtime for the STM32F407
`hal3.0/modular3.0` codebase.

## Hardware Link

- MaixCAM2 `B0 / UART2_TX` -> STM32 `PD6 / USART2_RX`
- MaixCAM2 `B1 / UART2_RX` <- STM32 `PD5 / USART2_TX`
- Common `GND` is required
- Baudrate: `115200`, `8N1`
- MaixPy device: `/dev/ttyS2`

The scripts configure MaixCAM2 `B0/B1` with `pinmap` before opening the UART.
The formal vision path sends MaixCAM2 TX frames and also listens on RX for
STM32 control commands such as `PING`, `CAP <id>`, and `ROI RESET`.

For the no-eMMC MaixCAM2 board, keep the flashed SD card inserted while running.

## Files

- `main.py`: app entrypoint; selects the runtime from `app_config.py`.
- `app_config.py`: set `APP_MODE` to `vision_track`, `dataset_capture`,
  `interval_capture`, `roi_probe`, or `capture`.
- `dataset_capture.py`: 1280x720 YOLO dataset capture tool. It starts saving
  after 10 seconds, then saves one clean image every 2 seconds to
  `/root/yolo_dataset_capture`. File names continue from the largest existing
  `sample_####.jpg`.
- `interval_capture.py`: 1280x720 threshold-tuning capture tool. It saves one
  image every 10 seconds to `/root/roi_threshold_samples`.
- `target_vision_uart.py`: formal runtime. It captures 1280x720 frames, uses
  the 640 YOLO model as a low-rate ROI seed, refines the target inside the ROI
  with traditional black-frame/white-paper geometry, detects the current laser
  point, maps both points back to 0..639 protocol coordinates, and sends `$P`
  frames to STM32 over UART2.
- `roi_probe.py`: compatibility entrypoint that runs `target_vision_uart.py`.
- `uart_link.py`: shared UART2 pinmap/device setup for STM32 link scripts.
- `vision_common.py`: shared model discovery, detector loading, and `$P`
  frame/checksum helpers.
- `stm32_uart_smoke.py`: sends synthetic `$P` frames over UART2 for link checks.
- `capture_uart.py`: UART-triggered capture tool over the STM32 USART2 link.
- `target_yolo.mud`: MaixCAM2 model descriptor.
- `red_circle_new_640_maixcam2_npu.axmodel`: current MaixCAM2 NPU model.
- `red_circle_new_640_maixcam2_vnpu.axmodel`: current MaixCAM2 VNPU model.
- `red_circle_new_640_maixcam2.labels.txt`: label file.

## Runtime Behavior

- Current app mode is `APP_MODE = "vision_track"` for the formal STM32 UART
  target output path. It does not run a per-frame pure YOLO protocol loop.
- The default chain is `1280x720 camera -> 640 YOLO ROI seed -> ROI refine ->
  laser refine -> UART2 $P`.
- Set `APP_MODE` to `"dataset_capture"` for YOLO dataset collection,
  `"interval_capture"` for threshold samples, or `"capture"` for UART-triggered
  captures.
- Dataset capture stores 1280x720 source images; the next YOLO
  training/deployment target input is 640x640.
- YOLO detector class is `YOLO11`.
- In `vision_track` mode, camera size is `1280x720`; YOLO still uses the model
  input size from `target_yolo.mud` as a low-rate ROI seed.
- UART output remains in the STM32 0..639 coordinate protocol.
  High-resolution target centers and laser points are mapped to 0..639 before
  transmission. STM32 recomputes `dx/dy` as `target - laser`.
- In `FULL_SCAN`, YOLO is only used to seed the ROI. The script sends
  `target_valid=0` until ROI refine produces a confirmed target.
- UART protocol is the two-point STM32 vision protocol:

```text
$P,<seq>,<target_valid>,<target_x>,<target_y>,<laser_valid>,<laser_x>,<laser_y>,<area>*<cs>\r\n
```

`cs` is XOR of all bytes between `$` and `*`, excluding both delimiters.

## MaixVision Usage

Upload/run this whole `maixcam2` folder as one MaixPy app/project. Do not run a
single Python file without the model assets next to it.

Recommended first check:

1. Upload the whole folder through MaixVision.
2. Run `stm32_uart_smoke.py`.
3. On STM32, check that `VISION?` shows `online=1`, `rx/ok/seq` increasing, and
   `pair=1` plus changing `dx`.
4. Run `main.py` with `APP_MODE = "dataset_capture"` to save YOLO training
   images under `/root/yolo_dataset_capture`.
5. Run `main.py` with `APP_MODE = "interval_capture"` to save threshold-tuning
   images every 10 seconds under `/root/roi_threshold_samples`.
6. Run `main.py` with `APP_MODE = "vision_track"` for the real STM32 UART
   runtime; terminal status should show `FULL_SCAN`/`ROI_TRACK`, YOLO rescan,
   refine quality, `target_proto`, `laser_proto`, `pair`, `dx/dy`, and UART tx
   sequence counters.

If MaixVision installs it as an app, the suggested app id is `vision-track`.
