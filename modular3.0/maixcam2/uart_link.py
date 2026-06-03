from maix import err, pinmap, uart


UART_DEVICE = "/dev/ttyS2"
UART_BAUDRATE = 115200
UART_TX_PIN = "B0"
UART_RX_PIN = "B1"
UART_TX_FUNC = "UART2_TX"
UART_RX_FUNC = "UART2_RX"


def configure_stm32_uart_pins(enable_rx=True):
    err.check_raise(
        pinmap.set_pin_function(UART_TX_PIN, UART_TX_FUNC),
        "set {} {} failed".format(UART_TX_PIN, UART_TX_FUNC),
    )
    if enable_rx:
        err.check_raise(
            pinmap.set_pin_function(UART_RX_PIN, UART_RX_FUNC),
            "set {} {} failed".format(UART_RX_PIN, UART_RX_FUNC),
        )


def open_stm32_uart(enable_rx=True):
    configure_stm32_uart_pins(enable_rx)
    return uart.UART(UART_DEVICE, UART_BAUDRATE)


def describe_stm32_uart():
    return "{} baud={} tx={}/{} rx={}/{}".format(
        UART_DEVICE,
        UART_BAUDRATE,
        UART_TX_PIN,
        UART_TX_FUNC,
        UART_RX_PIN,
        UART_RX_FUNC,
    )
