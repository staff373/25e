import app_config


def main():
    mode = getattr(app_config, "APP_MODE", "capture")

    if mode == "capture":
        import capture_uart

        capture_uart.main()
        return

    if mode == "vision_track" or mode == "roi_probe":
        import target_vision_uart

        target_vision_uart.main()
        return

    if mode == "interval_capture":
        import interval_capture

        interval_capture.main()
        return

    if mode == "dataset_capture":
        import dataset_capture

        dataset_capture.main()
        return

    raise RuntimeError("unknown APP_MODE: {}".format(mode))


if __name__ == "__main__":
    main()
