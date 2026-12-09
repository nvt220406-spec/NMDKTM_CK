# mpu.py - con quay MPU qua SPI (mpu_spi.h): khởi tạo, hiệu chuẩn offset, tích phân góc yaw.
from machine import Pin, SPI
import struct
import config as C
from compat import ticks_us, ticks_diff, sleep_ms

MPU_CONFIG = 0x1A
MPU_PWR_MGMT_1 = 0x6B
MPU_GYRO_CONFIG = 0x1B
MPU_ACCEL_XOUT_H = 0x3B


def wrap180(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


class Gyro:
    def __init__(self, log):
        self.log = log
        self.ready = False
        self.offset = 0
        self.yaw_angle = 0.0      # mpuYawAngle (gói +-180)
        self.yaw_total = 0.0      # mpuYawTotal (không gói, vd 720 sau 2 vòng)
        self.rate = 0.0           # mpuYawRateZ (đã lọc, deg/s)
        self.last_rate = 0.0      # mpuLastGyroRateZ
        self.filt_rate = 0.0      # mpuFilteredYawRateZ
        self.saturations = 0
        self.last_us = 0
        self._buf = bytearray(14)
        self._cmd = bytearray([MPU_ACCEL_XOUT_H | 0x80])
        self._wbuf = bytearray(2)

    def init(self):
        self.cs = Pin(C.MPU_CS, Pin.OUT, value=1)
        self.spi = SPI(C.MPU_SPI_ID, baudrate=1000000, polarity=1, phase=1,
                       sck=Pin(C.MPU_SCK), mosi=Pin(C.MPU_MOSI), miso=Pin(C.MPU_MISO))
        sleep_ms(100)
        self._write(MPU_PWR_MGMT_1, 0x00)
        self._write(MPU_CONFIG, C.MPU_DLPF_CFG)
        self._write(MPU_GYRO_CONFIG, C.MPU_GYRO_CONFIG_VALUE)
        sleep_ms(100)
        self.ready = True
        self.log("MPU SPI ready. Mode 3 will calibrate the gyro while the robot is still.")

    def _write(self, reg, value):
        w = self._wbuf
        w[0] = reg & 0x7F
        w[1] = value
        self.cs.value(0)
        self.spi.write(w)
        self.cs.value(1)

    def read_gz(self):
        """Đọc 14 byte từ ACCEL_XOUT_H, trả về gz (int16, big-endian)."""
        self.cs.value(0)
        self.spi.write(self._cmd)
        self.spi.readinto(self._buf, 0x00)
        self.cs.value(1)
        return struct.unpack_from(">h", self._buf, 12)[0]

    def reset_yaw(self):
        self.yaw_angle = 0.0
        self.yaw_total = 0.0
        self.last_rate = 0.0
        self.filt_rate = 0.0
        self.rate = 0.0
        self.saturations = 0
        self.last_us = ticks_us()

    def calibrate(self, idle=None):
        """calibrateMPUHeadingReference(): robot đứng yên ~3 s, lấy offset gz, đặt hướng hiện tại = 0.
        idle(): gọi giữa các mẫu (gửi ESP-NOW), không ảnh hưởng phép đo."""
        if not self.ready:
            return False
        self.log("MPU calibration: keep the robot still for about 3 seconds.")
        s = 0
        lo = 32767
        hi = -32768
        n = C.MPU_CALIBRATION_SAMPLES
        for _ in range(n):
            gz = self.read_gz()
            s += gz
            if gz < lo:
                lo = gz
            if gz > hi:
                hi = gz
            if idle is not None:
                idle()
            sleep_ms(10)
        self.offset = int(s / n)
        self.reset_yaw()
        self.log("MPU GZ offset: %d" % self.offset)
        self.log("MPU GZ noise range: %d" % (hi - lo))
        self.log("Current heading saved as the mode 3 reference.")
        return True

    def update(self):
        """updateMPUYaw(): đọc gz, lọc tốc độ góc, tích phân hình thang. Trả về dt (s)."""
        gz = self.read_gz()
        now = ticks_us()
        if self.last_us == 0:
            dt = 0.002
        else:
            dt = ticks_diff(now, self.last_us) / 1000000.0
        if dt <= 0.0 or dt > 0.1:
            dt = 0.002
        self.last_us = now
        if gz > 32000 or gz < -32000:
            self.saturations += 1
        raw = C.MPU_YAW_SIGN * (gz - self.offset) / C.MPU_GYRO_LSB_PER_DPS
        if -0.5 < raw < 0.5:
            raw = 0.0
        self.filt_rate += C.MPU_GYRO_FILTER_ALPHA * (raw - self.filt_rate)
        self.rate = self.filt_rate
        rate_int = raw if C.MPU_INTEGRATE_RAW_RATE else self.rate
        delta = (rate_int + self.last_rate) * 0.5 * dt * C.MPU_YAW_SCALE
        self.last_rate = rate_int
        self.yaw_angle = wrap180(self.yaw_angle + delta)
        self.yaw_total += delta
        return dt
