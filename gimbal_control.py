import struct
import time

from machine import FPIOA, UART


# Pin placeholders requested for the initial integration. Replace them with
# K230 IO numbers after the board wiring is finalized.
UART_TX_PIN = "PAxx"
UART_RX_PIN = "PBxx"
UART_BAUDRATE = 460800

# Camera optical-axis calibration point. Tune these after the camera and laser
# are rigidly mounted; they do not have to be the exact image center.
AIM_X = 200
AIM_Y = 120

# Visual outer-loop tuning. Commands are normalized rates in [-1000, 1000].
YAW_KP = 5.0
PITCH_KP = 5.0
YAW_SIGN = 1
PITCH_SIGN = -1
DEAD_BAND_X = 2
DEAD_BAND_Y = 2
FILTER_ALPHA = 0.35
MAX_RATE_COMMAND = 1000
MAX_RATE_CHANGE = 180
SEND_INTERVAL_MS = 20

PACKET_MAGIC = b"\xAA\x55"
PACKET_VERSION = 1
PACKET_TYPE_TRACKING = 1
FLAG_TARGET_VALID = 0x01


def clamp(value, low, high):
    return max(low, min(high, value))


def crc16_ccitt(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_tracking_packet(sequence, target, error, rate, timestamp_ms):
    valid = target is not None
    target_x, target_y = target if valid else (-1, -1)
    error_x, error_y = error if valid else (0, 0)
    yaw_rate, pitch_rate = rate if valid else (0, 0)
    flags = FLAG_TARGET_VALID if valid else 0

    payload = struct.pack(
        "<2sBBBBhhhhhhI",
        PACKET_MAGIC,
        PACKET_VERSION,
        PACKET_TYPE_TRACKING,
        sequence & 0xFF,
        flags,
        int(error_x),
        int(error_y),
        int(yaw_rate),
        int(pitch_rate),
        int(target_x),
        int(target_y),
        timestamp_ms & 0xFFFFFFFF,
    )
    return payload + struct.pack("<H", crc16_ccitt(payload))


class GimbalController:
    def __init__(self, tx_pin=UART_TX_PIN, rx_pin=UART_RX_PIN):
        if not isinstance(tx_pin, int) or not isinstance(rx_pin, int):
            raise ValueError(
                "replace UART_TX_PIN='PAxx' and UART_RX_PIN='PBxx' "
                "with K230 IO numbers"
            )

        self._fpioa = FPIOA()
        self._fpioa.set_function(tx_pin, FPIOA.UART2_TXD)
        self._fpioa.set_function(rx_pin, FPIOA.UART2_RXD)
        self._uart = UART(
            UART.UART2,
            baudrate=UART_BAUDRATE,
            bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE,
        )

        self._sequence = 0
        self._filtered_error = None
        self._last_rate = (0, 0)
        self._last_send_ms = time.ticks_ms() - SEND_INTERVAL_MS

    def _filter_error(self, error_x, error_y):
        if self._filtered_error is None:
            filtered_x = float(error_x)
            filtered_y = float(error_y)
        else:
            filtered_x = (
                FILTER_ALPHA * error_x
                + (1.0 - FILTER_ALPHA) * self._filtered_error[0]
            )
            filtered_y = (
                FILTER_ALPHA * error_y
                + (1.0 - FILTER_ALPHA) * self._filtered_error[1]
            )
        self._filtered_error = (filtered_x, filtered_y)
        return filtered_x, filtered_y

    def _calculate_rate(self, error_x, error_y):
        if abs(error_x) <= DEAD_BAND_X:
            error_x = 0
        if abs(error_y) <= DEAD_BAND_Y:
            error_y = 0

        requested_yaw = int(clamp(
            YAW_SIGN * YAW_KP * error_x,
            -MAX_RATE_COMMAND,
            MAX_RATE_COMMAND,
        ))
        requested_pitch = int(clamp(
            PITCH_SIGN * PITCH_KP * error_y,
            -MAX_RATE_COMMAND,
            MAX_RATE_COMMAND,
        ))

        yaw_rate = int(clamp(
            requested_yaw,
            self._last_rate[0] - MAX_RATE_CHANGE,
            self._last_rate[0] + MAX_RATE_CHANGE,
        ))
        pitch_rate = int(clamp(
            requested_pitch,
            self._last_rate[1] - MAX_RATE_CHANGE,
            self._last_rate[1] + MAX_RATE_CHANGE,
        ))
        self._last_rate = (yaw_rate, pitch_rate)
        return self._last_rate

    def update(self, target):
        now = time.ticks_ms()
        if time.ticks_diff(now, self._last_send_ms) < SEND_INTERVAL_MS:
            return False

        if target is None:
            self._filtered_error = None
            self._last_rate = (0, 0)
            error = (0, 0)
            rate = (0, 0)
        else:
            raw_error_x = int(target[0]) - AIM_X
            raw_error_y = int(target[1]) - AIM_Y
            filtered_x, filtered_y = self._filter_error(raw_error_x, raw_error_y)
            error = (int(round(filtered_x)), int(round(filtered_y)))
            rate = self._calculate_rate(filtered_x, filtered_y)

        packet = build_tracking_packet(
            self._sequence,
            target,
            error,
            rate,
            now,
        )
        self._uart.write(packet)
        self._sequence = (self._sequence + 1) & 0xFF
        self._last_send_ms = now
        return True

    def close(self):
        if self._uart is not None:
            self._uart.deinit()
            self._uart = None
