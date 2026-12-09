# compat.py - hàm thời gian của MicroPython, có bản thay thế để chạy thử trên PC (CPython).
# Trên ESP32 dùng thẳng time.ticks_ms() / ticks_us() / sleep_ms().
# Bộ mô phỏng (tests/sim_robot.py) thay các hàm này bằng đồng hồ ảo trước khi import firmware.
import time

try:
    ticks_ms = time.ticks_ms
    ticks_us = time.ticks_us
    ticks_diff = time.ticks_diff
    ticks_add = time.ticks_add
    sleep_ms = time.sleep_ms
    sleep_us = time.sleep_us
    ON_DEVICE = True
except AttributeError:          # CPython
    ON_DEVICE = False
    _t0 = time.monotonic()

    def ticks_ms():
        return int((time.monotonic() - _t0) * 1000)

    def ticks_us():
        return int((time.monotonic() - _t0) * 1000000)

    def ticks_diff(a, b):
        return a - b

    def ticks_add(a, b):
        return a + b

    def sleep_ms(ms):
        time.sleep(ms / 1000)

    def sleep_us(us):
        time.sleep(us / 1000000)

try:
    from micropython import const
except ImportError:
    def const(x):
        return x
