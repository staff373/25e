APP_MODE = "vision_track"

# APP_MODE values:
# - "capture": UART2-triggered image capture tool.
# - "vision_track": 1280x720 camera, 640 YOLO ROI seed, ROI refine, STM32 UART output.
# - "roi_probe": compatibility alias for "vision_track".
# - "interval_capture": 1280x720 threshold-tuning samples, one image every 10s.
# - "dataset_capture": 1280x720 YOLO dataset images, first save after 10s,
#   then every 2s. Training/deployment target input is 640x640.
