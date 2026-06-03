import target_vision_uart


def main():
    print("legacy entry disabled: using target_vision_uart runtime")
    target_vision_uart.main()


if __name__ == "__main__":
    main()
