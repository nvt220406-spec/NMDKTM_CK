"""Bộ mô phỏng CPython cho firmware MicroPython (micropython/robot).

Thay các module chỉ có trên ESP32 (machine, network, espnow, micropython) bằng bản giả,
thay đồng hồ của compat.py bằng đồng hồ ảo, và mô phỏng robot hai bánh trong một mê
cung 16x16 thật (tường 1.2 cm, ô 17.9 cm): động cơ bậc nhất, encoder, con quay, 5 cảm
biến IR dò tia tới tường / cột, va chạm thân robot với tường.

Dùng:
    sim = Sim(seed)          # trước khi import firmware
    from app import App      # firmware thật, không sửa
"""
from __future__ import annotations

import math
import os
import random
import struct
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_DIR = os.path.join(HERE, "..", "robot")
GATEWAY_DIR = os.path.join(HERE, "..", "gateway")
HMI_DIR = os.path.join(HERE, "..", "..", "hmi")

CELL = 17.9
HALF_T = 0.6               # nửa bề dày tường
TRACK = 8.7
SIM_DT = 0.0005            # bước tích phân vật lý 0.5 ms

# Mô hình động cơ "thật" (khác chút so với bù thuận của firmware: KS 9, KV 3.6)
KS_TRUE = (8.0, 8.6)       # PWM chết (trái, phải)
KV_TRUE = (3.45, 3.55)     # PWM / (cm/s)
TAU_RUN = 0.055
TAU_BRAKE = 0.012
TAU_COAST = 0.25
GYRO_OFFSET = -37          # offset gz thật (LSB)

# IR: vị trí cảm biến trong hệ robot (tiến x, trái y), hướng tia (độ, + = trái)
IR_GEOM = ((3.2, 3.0, 90.0), (3.5, 2.0, 45.0), (4.0, 0.0, 0.0), (3.5, -2.0, -45.0), (3.2, -3.0, -90.0))
IR_PINS = (36, 39, 34, 35, 32)
ADC_RAW = (3800, 2500, 1500, 900, 600, 400, 200)
ADC_CM = (2, 4, 6, 8, 10, 15, 20)
TBL_L = (3073.0, 2427.0, 1909.0, 1476.0, 1226.0, 1084.0, 982.0)   # theo khoảng cách 2.35..8.35 cm
TBL_R = (3084.0, 2485.0, 1994.0, 1507.0, 1189.0, 1006.0, 888.0)

BODY = ((0.0, 4.2), (3.5, 4.2))   # hai hình tròn thân robot: (tâm phía trước trục, bán kính)


def _interp(xs, ys, x):
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            return ys[i] + (x - xs[i]) * (ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i])
    return None


def side_raw(d, tbl):
    """Khoảng cách tia (cm) -> raw cho IR bên, khớp bảng WALL_TABLE của firmware."""
    ds = [2.35 + i for i in range(7)]
    if d <= ds[0]:
        return tbl[0] + (ds[0] - d) * 600
    v = _interp(ds, tbl, d)
    if v is not None:
        return v
    return tbl[-1] * math.exp(-(d - ds[-1]) / 4.0)


def front_raw(d):
    """Khoảng cách tia (cm) -> raw cho IR trước / chéo (bảng adc.h, lệch 1.65 cm)."""
    t = d + 1.65
    if t <= ADC_CM[0]:
        return ADC_RAW[0]
    v = _interp(ADC_CM, ADC_RAW, t)
    if v is not None:
        return v
    return ADC_RAW[-1] * math.exp(-(t - ADC_CM[-1]) / 5.0)


# ============================================================================ đồng hồ ảo
class Clock:
    def __init__(self, sim):
        self.sim = sim
        self.us = 1_000_000

    def advance(self, us):
        self.us += us
        if self.us > self.sim.deadline:
            self.sim.deadline = 1 << 62
            raise TimeoutError("virtual deadline passed inside the firmware")
        self.sim.physics_to(self.us)

    def ticks_us(self):
        self.advance(40)               # mỗi lần đọc đồng hồ coi như tốn 40 us tính toán
        return self.us

    def ticks_ms(self):
        self.advance(10)
        return self.us // 1000

    @staticmethod
    def ticks_diff(a, b):
        return a - b

    @staticmethod
    def ticks_add(a, b):
        return a + b

    def sleep_ms(self, ms):
        self.advance(int(ms * 1000))

    def sleep_us(self, us):
        self.advance(int(us))


# ============================================================================ mô phỏng
class Sim:
    def __init__(self, seed=1, maze=None):
        self.rnd = random.Random(seed)
        self.deadline = 1 << 62        # loop_until() đặt: quá hạn thì báo lỗi (firmware kẹt)
        self.clock = Clock(self)
        self.t_phys = self.clock.us
        self.pins = {}                 # chân ra: giá trị
        self.pwm = {}                  # chân PWM: duty_u16
        self.buttons = {16: 1, 17: 1}  # 1 = nhả
        self.hand = None               # (chỉ số IR, t bắt đầu us, t kết thúc us)
        self.events = []               # (t_us, hàm) theo thời gian ảo
        self.air = []                  # (t_us, mac robot, bytes) robot gửi qua ESP-NOW
        self.robot_inbox = []          # (mac, bytes) gửi tới robot
        self.robot_mac = b"\x24\x6f\x28\x11\x22\x33"
        self.collisions = []
        self._ir_cache = {}
        self._coll_next = 0
        self.truth = maze if maze is not None else self._make_maze(seed)
        self._build_boxes()
        self.place(1, 1, 1, from_back_wall=True)
        self._install_modules()

    # ------------------------------------------------------------------ mê cung
    def _make_maze(self, seed):
        sys.path.insert(0, HMI_DIR)
        from mock_robot import DemoRobot
        return DemoRobot(seed=seed).true

    def wall(self, i, j):
        return self.truth[i][j] in (2, 3)

    def _build_boxes(self):
        """Hộp chữ nhật (east0, east1, north0, north1) của tường và cột, nhóm theo ô."""
        boxes = []
        for i in range(33):
            for j in range(33):
                if i % 2 == 0 and j % 2 == 0:          # cột
                    e = (j // 2) * CELL
                    n = -(i // 2) * CELL
                    boxes.append((e - HALF_T, e + HALF_T, n - HALF_T, n + HALF_T, i, j))
                elif i % 2 == 0 and self.wall(i, j):   # tường ngang
                    n = -(i // 2) * CELL
                    e0 = ((j - 1) // 2) * CELL
                    boxes.append((e0 - HALF_T, e0 + CELL + HALF_T, n - HALF_T, n + HALF_T, i, j))
                elif j % 2 == 0 and i % 2 == 1 and self.wall(i, j):  # tường dọc
                    e = (j // 2) * CELL
                    n0 = -((i - 1) // 2) * CELL
                    boxes.append((e - HALF_T, e + HALF_T, n0 - CELL - HALF_T, n0 + HALF_T, i, j))
        self.near = {}
        for r in range(16):
            for c in range(16):
                for rad in (1, 2):
                    e0, e1 = (c - rad) * CELL - 1, (c + 1 + rad) * CELL + 1
                    n1, n0 = -(r - rad) * CELL + 1, -(r + 1 + rad) * CELL - 1
                    self.near[(r, c, rad)] = [b[:4] for b in boxes
                                              if b[1] >= e0 and b[0] <= e1 and b[3] >= n0 and b[2] <= n1]

    def _cell_rc(self, e, n):
        c = min(15, max(0, int(e // CELL)))
        r = min(15, max(0, int((-n) // CELL)))
        return r, c

    # ------------------------------------------------------------------ đặt robot
    def place(self, cx, cy, h, from_back_wall=False):
        """Đặt robot ở ô (cx, cy) hướng h (0 N, 1 E, 2 S, 3 W). from_back_wall: đuôi sát tường sau."""
        self.th = (90.0, 0.0, 270.0, 180.0)[h]
        e = (cy - 1) * CELL + CELL / 2
        n = -((cx - 1) * CELL + CELL / 2)
        if from_back_wall:
            back = CELL / 2 - (HALF_T + 3.5 + 0.9)    # trục cách mặt tường sau 3.5 + 0.9 cm
            e -= back * math.cos(math.radians(self.th))
            n -= back * math.sin(math.radians(self.th))
        self.e, self.n = e, n
        self.vl = self.vr = 0.0
        self._ir_cache.clear()

    def pose_cell(self):
        r, c = self._cell_rc(self.e, self.n)
        return r + 1, c + 1

    # ------------------------------------------------------------------ vật lý
    def _wheel_cmd(self, in1, in2, pwm_pin):
        if not self.pins.get(14, 0):                 # STBY thấp: thả trôi
            return "coast", 0.0
        a, b = self.pins.get(in1, 0), self.pins.get(in2, 0)
        duty = self.pwm.get(pwm_pin, 0) / 257.0
        if a and b:
            return "brake", 0.0
        if not a and not b:
            return "coast", 0.0
        return "run", duty if a else -duty

    def physics_to(self, t_us):
        while self.t_phys + SIM_DT * 1e6 <= t_us:
            self.t_phys += SIM_DT * 1e6
            self._step(SIM_DT)
            while self.events and self.events[0][0] <= self.t_phys:
                _, fn = self.events.pop(0)
                fn()

    def _step(self, dt):
        cmds = (self._wheel_cmd(26, 27, 25), self._wheel_cmd(12, 13, 23))
        v = [self.vl, self.vr]
        for k in (0, 1):
            mode, pwm = cmds[k]
            if mode == "run":
                mag = abs(pwm) - KS_TRUE[k]
                tgt = (mag / KV_TRUE[k] if mag > 0 else 0.0) * (1 if pwm > 0 else -1)
                if mag <= 0 and abs(v[k]) < 0.5:
                    tgt = 0.0
                v[k] += (tgt - v[k]) * dt / TAU_RUN
            elif mode == "brake":
                v[k] -= v[k] * min(1.0, dt / TAU_BRAKE)
            else:
                v[k] -= v[k] * dt / TAU_COAST
        self.vl, self.vr = v
        vc = 0.5 * (v[0] + v[1])
        w = (v[1] - v[0]) / TRACK                    # rad/s, + = trái
        th = math.radians(self.th)
        self.e += vc * math.cos(th) * dt
        self.n += vc * math.sin(th) * dt
        self.th += math.degrees(w * dt)
        self.dist_l = getattr(self, "dist_l", 0.0) + v[0] * dt
        self.dist_r = getattr(self, "dist_r", 0.0) + v[1] * dt
        self.omega = math.degrees(w)
        if self.t_phys >= self._coll_next:
            self._coll_next = self.t_phys + 2000
            self._check_collision()

    def _check_collision(self):
        th = math.radians(self.th)
        r, c = self._cell_rc(self.e, self.n)
        boxes = self.near[(r, c, 1)]
        for fwd, rad in BODY:
            pe = self.e + fwd * math.cos(th)
            pn = self.n + fwd * math.sin(th)
            for e0, e1, n0, n1 in boxes:
                dx = max(e0 - pe, 0.0, pe - e1)
                dy = max(n0 - pn, 0.0, pn - n1)
                if dx * dx + dy * dy < rad * rad:
                    if not self.collisions or self.t_phys - self.collisions[-1][0] > 200000:
                        self.collisions.append((self.t_phys, self.pose_cell(), round(self.e, 1),
                                                round(self.n, 1), round(self.th % 360, 1)))
                    return

    # ------------------------------------------------------------------ cảm biến
    def _ray(self, k):
        fx, fy, ang = IR_GEOM[k]
        th = math.radians(self.th)
        c, s = math.cos(th), math.sin(th)
        pe = self.e + fx * c - fy * s
        pn = self.n + fx * s + fy * c
        a = th + math.radians(ang)
        de, dn = math.cos(a), math.sin(a)
        r, cc = self._cell_rc(self.e, self.n)
        best = 99.0
        ide = 1.0 / de if abs(de) > 1e-9 else 1e12
        idn = 1.0 / dn if abs(dn) > 1e-9 else 1e12
        for e0, e1, n0, n1 in self.near[(r, cc, 2 if k == 2 else 1)]:
            t1 = (e0 - pe) * ide
            t2 = (e1 - pe) * ide
            if t1 > t2:
                t1, t2 = t2, t1
            t3 = (n0 - pn) * idn
            t4 = (n1 - pn) * idn
            if t3 > t4:
                t3, t4 = t4, t3
            tmin = t1 if t1 > t3 else t3
            tmax = t2 if t2 < t4 else t4
            if tmax >= max(tmin, 0.0) and tmin < best:
                best = max(tmin, 0.0)
        return best

    def ir_raw(self, k):
        h = self.hand
        if h and h[0] == k and h[1] <= self.clock.us <= h[2]:
            return 3000 + self.rnd.randint(-20, 20)
        key = (k, int(self.t_phys))
        v = self._ir_cache.get(key)
        if v is None:
            d = self._ray(k)
            if k == 0:
                v = side_raw(d, TBL_L)
            elif k == 4:
                v = side_raw(d, TBL_R)
            else:
                v = front_raw(d)
            if len(self._ir_cache) > 64:
                self._ir_cache.clear()
            self._ir_cache[key] = v
        return max(0, min(4095, int(v + self.rnd.gauss(0, 6))))

    def gyro_gz(self):
        w = getattr(self, "omega", 0.0)
        gz = w / 1.0048 * 32.8 + GYRO_OFFSET + self.rnd.gauss(0, 3)
        return max(-32768, min(32767, int(round(gz))))

    # ------------------------------------------------------------------ kịch bản
    def at(self, t_us, fn):
        self.events.append((t_us, fn))
        self.events.sort(key=lambda x: x[0])

    def press(self, button_pin, after_ms, hold_ms=150):
        t = self.clock.us + after_ms * 1000
        self.at(t, lambda: self.buttons.__setitem__(button_pin, 0))
        self.at(t + hold_ms * 1000, lambda: self.buttons.__setitem__(button_pin, 1))

    def hand_on(self, ir_index, after_ms, hold_ms=300):
        t = self.clock.us + after_ms * 1000
        self.hand = (ir_index, t, t + hold_ms * 1000)

    def turn_wheels(self, counts):
        """Xoay hai bánh bằng tay (chọn chế độ)."""
        self.dist_l = getattr(self, "dist_l", 0.0) + counts * CM_PER_COUNT
        self.dist_r = getattr(self, "dist_r", 0.0) + counts * CM_PER_COUNT

    # ------------------------------------------------------------------ module giả
    def _install_modules(self):
        sim = self

        # ---- micropython
        mp = types.ModuleType("micropython")
        mp.const = lambda x: x
        mp.native = lambda f: f
        mp.viper = lambda f: f
        mp.alloc_emergency_exception_buf = lambda n: None
        mp.kbd_intr = lambda c: None
        sys.modules["micropython"] = mp

        # ---- machine
        m = types.ModuleType("machine")

        class Pin:
            IN, OUT, PULL_UP = 1, 2, 3
            IRQ_RISING, IRQ_FALLING = 1, 2

            def __init__(self, pin, mode=None, pull=None, value=None):
                self.id = pin
                if value is not None:
                    sim.pins[pin] = value

            def value(self, v=None):
                if v is None:
                    if self.id in sim.buttons:
                        return sim.buttons[self.id]
                    return sim.pins.get(self.id, 0)
                sim.pins[self.id] = v

            def irq(self, *a, **k):
                pass

        class PWM:
            def __init__(self, pin, freq=1000, duty_u16=0):
                self.id = pin.id
                sim.pwm[self.id] = duty_u16

            def duty_u16(self, v=None):
                if v is None:
                    return sim.pwm.get(self.id, 0)
                sim.pwm[self.id] = int(v)

        class ADC:
            ATTN_11DB = 3

            def __init__(self, pin, atten=None):
                self.k = IR_PINS.index(pin.id)

            def read(self):
                return sim.ir_raw(self.k)

        class SPI:
            def __init__(self, *a, **k):
                pass

            def write(self, b):
                pass

            def readinto(self, buf, w=0):
                buf[:] = bytes(len(buf))
                struct.pack_into(">h", buf, 12, sim.gyro_gz())

        class Encoder:
            def __init__(self, idx, pa, pb, phases=1):
                self.idx = idx

            def value(self):
                if self.idx == 0:   # firmware nhân ENC_LEFT_SIGN = -1
                    return -int(getattr(sim, "dist_l", 0.0) / CM_PER_COUNT)
                return int(getattr(sim, "dist_r", 0.0) / CM_PER_COUNT)

        class UART:
            def __init__(self, *a, **k):
                pass

        m.Pin, m.PWM, m.ADC, m.SPI, m.Encoder, m.UART = Pin, PWM, ADC, SPI, Encoder, UART
        sys.modules["machine"] = m

        # ---- network
        net = types.ModuleType("network")
        net.STA_IF = 0

        class WLAN:
            PM_NONE = 0

            def __init__(self, i):
                pass

            def active(self, v=None):
                return True

            def disconnect(self):
                pass

            def config(self, *a, **k):
                if a and a[0] == "mac":
                    return sim.robot_mac
                return None

        net.WLAN = WLAN
        sys.modules["network"] = net

        # ---- espnow (phía robot)
        en = types.ModuleType("espnow")

        class ESPNow:
            def __init__(self):
                self.tx = 0

            def active(self, v=None):
                return True

            def config(self, **k):
                pass

            def add_peer(self, mac, *a, **k):
                pass

            def send(self, mac, msg, sync=True):
                self.tx += 1
                sim.air.append((sim.clock.us, sim.robot_mac, bytes(msg)))
                return True

            def stats(self):
                return (self.tx, self.tx, 0, 0, 0)

            def any(self):
                return bool(sim.robot_inbox)

            def irecv(self, timeout=0):
                if sim.robot_inbox:
                    return sim.robot_inbox.pop(0)
                return None, None

        en.ESPNow = ESPNow
        sys.modules["espnow"] = en

        # ---- đồng hồ ảo cho compat.py (trước khi import firmware)
        if ROBOT_DIR not in sys.path:
            sys.path.insert(0, ROBOT_DIR)
        import compat
        compat.ticks_ms = self.clock.ticks_ms
        compat.ticks_us = self.clock.ticks_us
        compat.ticks_diff = self.clock.ticks_diff
        compat.ticks_add = self.clock.ticks_add
        compat.sleep_ms = self.clock.sleep_ms
        compat.sleep_us = self.clock.sleep_us


CM_PER_COUNT = 2.0 * 1.025 * 3.14159 / 406.0
