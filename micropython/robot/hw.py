# hw.py - phần cứng: động cơ TB6612 (motors.h), encoder (encoders.h), IR (sensors.h / adc.h), nút nhấn.
from machine import Pin, PWM, ADC
import config as C
from compat import sleep_ms


# ----------------------------------------------------------------------------- động cơ
class Motors:
    """motor_run() / motor_stop() / motor_brake() của bản C++."""

    def __init__(self):
        self.ain1 = Pin(C.AIN1, Pin.OUT, value=0)
        self.ain2 = Pin(C.AIN2, Pin.OUT, value=0)
        self.bin1 = Pin(C.BIN1, Pin.OUT, value=0)
        self.bin2 = Pin(C.BIN2, Pin.OUT, value=0)
        self.stby = Pin(C.STBY, Pin.OUT, value=0)
        self.pwma = PWM(Pin(C.PWMA), freq=C.MOTOR_PWM_FREQ, duty_u16=0)
        self.pwmb = PWM(Pin(C.PWMB), freq=C.MOTOR_PWM_FREQ, duty_u16=0)
        self._dir_l = 0           # 1 tiến, -1 lùi, 2 phanh, 0 chưa đặt
        self._dir_r = 0
        self._stby = 0
        self.pwm_l = 0.0          # Lệnh cuối cùng, cho PacketTelemetry
        self.pwm_r = 0.0

    def _standby(self, on):
        if self._stby != on:
            self.stby.value(on)
            self._stby = on

    @staticmethod
    def _duty(v):
        v = int(v)                # analogWrite() cắt phần thập phân
        if v < 0:
            v = -v
        if v > 255:
            v = 255
        return v * 257            # 8 bit -> 16 bit

    def run(self, left, right):
        self.pwm_l = left
        self.pwm_r = right
        self._standby(1)
        d = 1 if left > 0 else -1
        if d != self._dir_l:
            self.ain1.value(1 if d > 0 else 0)
            self.ain2.value(0 if d > 0 else 1)
            self._dir_l = d
        self.pwma.duty_u16(self._duty(left))
        d = 1 if right > 0 else -1
        if d != self._dir_r:
            self.bin1.value(1 if d > 0 else 0)
            self.bin2.value(0 if d > 0 else 1)
            self._dir_r = d
        self.pwmb.duty_u16(self._duty(right))

    def stop(self):
        """Thả trôi: PWM 0, TB6612 ngủ."""
        self.pwm_l = 0.0
        self.pwm_r = 0.0
        self.pwma.duty_u16(0)
        self.pwmb.duty_u16(0)
        self._standby(0)

    def brake(self):
        """Phanh ngắn mạch (short brake) cả hai bánh."""
        self.pwm_l = 0.0
        self.pwm_r = 0.0
        self._standby(1)
        self.ain1.value(1)
        self.ain2.value(1)
        self.bin1.value(1)
        self.bin2.value(1)
        self._dir_l = 2
        self._dir_r = 2
        self.pwma.duty_u16(65535)
        self.pwmb.duty_u16(65535)

    def brake_pulse(self, ms):
        """Rung phanh để báo chế độ (brakeMotorsForModeFeedback)."""
        self.brake()
        sleep_ms(ms)
        self.stop()


# ----------------------------------------------------------------------------- encoder
class Encoders:
    """Hai encoder bánh xe. val_l / val_r = số xung từ lần reset gần nhất (encoder1_val / encoder2_val).

    Ưu tiên bộ đếm phần cứng PCNT (machine.Encoder, MicroPython >= 1.26) vì ngắt Python
    không theo kịp ~3000 xung/s mỗi bánh khi chạy nhanh. Không có thì dùng ngắt Pin,
    giải mã giống hệt ISR encoder1() / encoder2() của bản C++ (ngắt CHANGE trên kênh A).
    """

    def __init__(self):
        self.total_l = 0          # Bộ đếm cộng dồn cho HMI (encoder1_total)
        self.total_r = 0
        self._base_l = 0
        self._base_r = 0
        self.hw = False
        pa_l = Pin(C.C1_LEFT, Pin.IN)
        pb_l = Pin(C.C2_LEFT, Pin.IN)
        pa_r = Pin(C.C1_RIGHT, Pin.IN)
        pb_r = Pin(C.C2_RIGHT, Pin.IN)
        if not C.ENC_FORCE_IRQ:
            try:
                from machine import Encoder
                # phases=2: đếm cả sườn lên và xuống của kênh A, cùng độ phân giải với ISR CHANGE.
                self._el = Encoder(0, pa_l, pb_l, phases=2)
                self._er = Encoder(1, pa_r, pb_r, phases=2)
                self.hw = True
            except Exception:
                self.hw = False
        if not self.hw:
            self._cnt = [0, 0]
            cnt = self._cnt

            def isr_left(p, a=pa_l, b=pb_l, cnt=cnt):
                if a.value() != b.value():
                    cnt[0] -= 1
                else:
                    cnt[0] += 1

            def isr_right(p, a=pa_r, b=pb_r, cnt=cnt):
                if a.value() != b.value():
                    cnt[1] += 1
                else:
                    cnt[1] -= 1

            trig = Pin.IRQ_RISING | Pin.IRQ_FALLING
            for pin, h in ((pa_l, isr_left), (pa_r, isr_right)):
                try:
                    pin.irq(trigger=trig, handler=h, hard=True)
                except (TypeError, ValueError):
                    pin.irq(trigger=trig, handler=h)

    def _raw(self):
        if self.hw:
            return C.ENC_LEFT_SIGN * self._el.value(), C.ENC_RIGHT_SIGN * self._er.value()
        c = self._cnt
        return c[0], c[1]

    def pair(self):
        """(trái, phải) từ lần reset gần nhất: readEncoderPair()."""
        l, r = self._raw()
        return l - self._base_l, r - self._base_r

    def reset(self):
        """reset_encoder(): cộng vào bộ đếm tổng rồi đặt lại 0."""
        l, r = self._raw()
        self.total_l += l - self._base_l
        self.total_r += r - self._base_r
        self._base_l = l
        self._base_r = r

    def position_cm(self):
        """velocityTestPositionCm(): quãng đường trung bình hai bánh (cm, có dấu)."""
        l, r = self._raw()
        return (l - self._base_l + r - self._base_r) * (0.5 * C.CM_PER_COUNT)

    def totals(self):
        """Tổng xung từ lúc khởi động (cho PacketMapState)."""
        l, r = self.pair()
        return self.total_l + l, self.total_r + r


# ----------------------------------------------------------------------------- IR
class IR:
    """5 cảm biến hồng ngoại, ADC 12 bit (0..4095), suy hao 11 dB như analogRead()."""

    def __init__(self):
        self.adc = []
        for p in C.IR_PINS:
            try:
                a = ADC(Pin(p), atten=ADC.ATTN_11DB)
            except TypeError:
                a = ADC(Pin(p))
                a.atten(ADC.ATTN_11DB)
            self.adc.append(a)
        if hasattr(self.adc[0], "read"):
            self.readers = [a.read for a in self.adc]
        else:
            self.readers = [(lambda a=a: a.read_u16() >> 4) for a in self.adc]

    def raw(self, i):
        return self.readers[i]()

    def avg(self, i, n):
        """wallReadRaw() / wallRawAverage(): trung bình n lần đọc."""
        rd = self.readers[i]
        s = 0
        for _ in range(n):
            s += rd()
        return s // n


def ir_distance_cm(raw):
    """getDistance() của adc.h: raw ADC -> cm, -1 khi xa hơn bảng."""
    ar = C.ADC_TABLE_RAW
    dv = C.ADC_TABLE_CM
    if raw > ar[0]:
        return float(dv[0])
    if raw < ar[-1]:
        return -1.0
    for i in range(len(ar) - 1):
        if ar[i] >= raw >= ar[i + 1]:
            return dv[i] + (raw - ar[i]) * (dv[i + 1] - dv[i]) / (ar[i + 1] - ar[i])
    return 0.0


# ----------------------------------------------------------------------------- nút nhấn
class Buttons:
    def __init__(self):
        self.b1 = Pin(C.BUTTON_1, Pin.IN, Pin.PULL_UP)
        self.b2 = Pin(C.BUTTON_2, Pin.IN, Pin.PULL_UP)

    def b1_up(self):
        """digitalRead(button_1) == HIGH (không nhấn)."""
        return self.b1.value() == 1

    def b2_down(self):
        return self.b2.value() == 0
