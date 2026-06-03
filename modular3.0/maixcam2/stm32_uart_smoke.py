from maix import app, time

from uart_link import describe_stm32_uart, open_stm32_uart

FRAME_INTERVAL_MS = 100
FRAME_CENTER_X = 320
FRAME_CENTER_Y = 320
LASER_X = 320
LASER_Y = 320


def checksum(payload):
    value = 0
    for ch in payload:
        value ^= ord(ch)
    return value


def build_pair_frame(seq, target_valid, target_x, target_y, laser_valid, laser_x, laser_y, area):
    payload = "P,{},{},{},{},{},{},{},{}".format(
        seq,
        target_valid,
        target_x,
        target_y,
        laser_valid,
        laser_x,
        laser_y,
        area,
    )
    return "${}*{:02X}\r\n".format(payload, checksum(payload))


def init_uart2():
    return open_stm32_uart(enable_rx=True)


def main():
    serial = init_uart2()
    seq = 0
    sweep = -80
    step = 8

    print("MaixCAM2 STM32 UART2 smoke test")
    print("TX: UART2_TX -> STM32 PD6/USART2_RX")
    print("RX: UART2_RX <- STM32 PD5/USART2_TX")
    print("port:", describe_stm32_uart())

    while not app.need_exit():
        x = FRAME_CENTER_X + sweep
        y = FRAME_CENTER_Y
        area = 350
        frame = build_pair_frame(seq, 1, x, y, 1, LASER_X, LASER_Y, area)
        serial.write_str(frame)
        print("sent:", frame.strip())

        seq = (seq + 1) & 0xFFFF
        sweep += step
        if sweep >= 80 or sweep <= -80:
            step = -step

        time.sleep_ms(FRAME_INTERVAL_MS)


if __name__ == "__main__":
    main()
