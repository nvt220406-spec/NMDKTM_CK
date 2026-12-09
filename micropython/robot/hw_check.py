# hw_check.py - kiểm tra phần cứng trước khi chạy firmware (chạy từ REPL / Thonny):
#     import hw_check
#     hw_check.encoders()   # đẩy robot TIẾN bằng tay: cả hai số đếm phải TĂNG
#     hw_check.ir()         # 5 giá trị raw, đưa tay lại gần thì raw phải tăng
#     hw_check.gyro()       # xoay robot sang TRÁI: yaw phải TĂNG
#     hw_check.motors()     # mỗi bánh quay TIẾN 0.5 s (nhấc robot lên trước)
#     hw_check.loop_time()  # thời gian một tick điều khiển (phải < VEL_CONTROL_PERIOD_US)
# Ctrl-C để thoát từng phép thử.
import config as C
from compat import ticks_ms, ticks_us, ticks_diff, sleep_ms


def encoders(seconds=20):
    from hw import Encoders
    e = Encoders()
    print("Encoder:", "PCNT (machine.Encoder)" if e.hw else "Pin IRQ")
    print("Push the robot FORWARD by hand: both counts must go UP.")
    print("If one goes down, flip ENC_LEFT_SIGN / ENC_RIGHT_SIGN in config.py.")
    t = ticks_ms()
    while ticks_diff(ticks_ms(), t) < seconds * 1000:
        l, r = e.pair()
        print("left %6d  right %6d  dist %.2f cm" % (l, r, e.position_cm()))
        sleep_ms(200)


def ir(seconds=20):
    from hw import IR, ir_distance_cm
    s = IR()
    print("IR_1 left, IR_2 front-left, IR_3 front, IR_4 front-right, IR_5 right")
    t = ticks_ms()
    while ticks_diff(ticks_ms(), t) < seconds * 1000:
        raw = [s.avg(i, 8) for i in range(5)]
        print(" ".join("%4d" % v for v in raw), "|", " ".join("%5.1f" % ir_distance_cm(v) for v in raw))
        sleep_ms(250)


def gyro(seconds=20):
    from mpu import Gyro
    g = Gyro(print)
    g.init()
    g.calibrate()
    print("Turn the robot LEFT by hand: yaw must go UP (else MPU_YAW_SIGN = -1.0).")
    t = ticks_ms()
    tp = t
    while ticks_diff(ticks_ms(), t) < seconds * 1000:
        g.update()
        if ticks_diff(ticks_ms(), tp) >= 200:
            tp = ticks_ms()
            print("yaw %.2f  total %.2f  rate %.1f dps" % (g.yaw_angle, g.yaw_total, g.rate))
        sleep_ms(2)


def motors(pwm=80):
    from hw import Motors, Encoders
    m = Motors()
    e = Encoders()
    print("Lift the robot. Left wheel forward, then right wheel forward.")
    for name, l, r in (("left", pwm, 0), ("right", 0, pwm)):
        e.reset()
        m.run(l, r)
        sleep_ms(500)
        m.stop()
        cl, cr = e.pair()
        print("%s: counts left %d, right %d (the moving wheel must be > 0)" % (name, cl, cr))
        sleep_ms(300)


def loop_time(n=200):
    """Đo thời gian phần tính toán của một tick move_cells (không có động cơ)."""
    from hw import IR, Encoders
    from mpu import Gyro
    s = IR()
    e = Encoders()
    g = Gyro(print)
    g.init()
    worst = 0
    tot = 0
    for _ in range(n):
        t0 = ticks_us()
        g.update()
        e.pair()
        s.avg(0, C.WALL_IR_SAMPLES)
        s.avg(2, C.WALL_IR_SAMPLES)
        s.avg(4, C.WALL_IR_SAMPLES)
        x = 0.0
        for k in range(60):                    # ~ số phép tính số thực của một tick
            x = x * 0.5 + k * 0.25
        dt = ticks_diff(ticks_us(), t0)
        tot += dt
        if dt > worst:
            worst = dt
        sleep_ms(2)
    print("sensor + math per tick: avg %d us, worst %d us (period %d us)" % (
        tot // n, worst, C.VEL_CONTROL_PERIOD_US))
