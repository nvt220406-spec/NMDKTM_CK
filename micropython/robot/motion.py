# motion.py - điều khiển chuyển động "motion v2" (motion_v2.h + các hàm dùng chung của
# velocity_test.h, straight_test.h, wall_test.h, motors.h near_wall()).
#
#   move_cells(d)   đi thẳng d cm: biên dạng vận tốc hình thang + PD vị trí + bù thuận,
#                   PID hướng theo con quay, căn giữa hành lang bằng IR qua bộ quan sát
#                   độ lệch tâm (tránh vật cản hai bên), dừng khi gặp tường phía trước.
#                   Có chế độ khám phá liên tục (on_sense) và nối đường cong (cua).
#   curve_turn()    cua 90 độ không dừng, độ cong tăng / giảm dần.
#   turn_by(deg)    quay tại chỗ theo biên dạng góc + con quay.
#
# Hướng là tuyệt đối: heading_ref là góc yaw (không gói) mà robot phải giữ trên hướng
# mê cung hiện tại. Mỗi lần quay cộng đúng +-90 / 180 nên sai số quay không cộng dồn.
import math
import config as C
import protocol as P
from compat import ticks_ms, ticks_us, ticks_diff, ticks_add, sleep_ms
from hw import ir_distance_cm
import prefs

PERIOD_US = C.VEL_CONTROL_PERIOD_US
DT = PERIOD_US / 1000000.0
RAD = math.pi / 180.0


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wall_table_offset(table, raw):
    """wallTableOffset(): raw -> (độ lệch cm, độ dốc raw/cm, bị chặn ở đầu bảng?)."""
    offs = C.WALL_TABLE_OFFSETS_CM
    n = len(offs)
    for i in range(n - 1):
        a = table[i]
        b = table[i + 1]
        if (a <= raw <= b) or (b <= raw <= a):
            step = offs[i + 1] - offs[i]
            t = (raw - a) / (b - a) if b != a else 0.0
            return offs[i] + t * step, abs(b - a) / step, False
    last = n - 1
    if abs(raw - table[0]) < abs(raw - table[last]):
        return offs[0], abs(table[1] - table[0]) / (offs[1] - offs[0]), True
    return offs[last], abs(table[last] - table[last - 1]) / (offs[last] - offs[last - 1]), True


def side_offset(table, raw, min_raw):
    """wallSideOffset(): (độ lệch, trọng số) của một bên tường, None nếu không thấy tường."""
    if raw <= min_raw:
        return None
    off, slope, clamped = wall_table_offset(table, raw)
    return off + C.WALL_CENTRE_BIAS_CM, (0.25 * slope if clamped else slope)


class Motion:
    def __init__(self, motors, enc, ir, gyro, buttons, telem, log):
        self.motors = motors
        self.enc = enc
        self.ir = ir
        self.gyro = gyro
        self.btn = buttons
        self.telem = telem
        self.log = log
        self.heading_ref = 0.0        # v2HeadingRef
        self.nominal_ref = 0.0        # v2NominalRef
        self.move_count = 0
        self.front_blocked = False    # v2FrontBlocked
        self.pending_start_cm = 0.0   # v2PendingStartCm
        self.aborted = False          # v2Aborted
        self.cont_passed = 0
        self.cont_revoked = False
        self.curve_mode = False       # v2CurveMode (nút 2, lưu flash)
        self.curve_mode_loaded = False
        self.moving = False           # v2Moving: đoạn trước kết thúc khi vẫn đang chạy
        self.carry_end_cm = 0.0
        self.curve_pending = 0.0
        self.curve_undo_deg = 0.0
        self.curve_allowed = False
        self.late_ticks = 0           # số tick trễ hơn 1 chu kỳ (riêng bản MicroPython)

    # ------------------------------------------------------------------ tiện ích
    def start_pending(self):
        return self.pending_start_cm > 0.0

    def curve_mode_button(self, advance):
        """curveModeButton(): in kiểu quay, nút 2 đổi IN-PLACE <-> CURVE (lưu flash)."""
        if not self.curve_mode_loaded:
            self.curve_mode = bool(prefs.get("curve", False))
            self.curve_mode_loaded = True
        if advance:
            self.curve_mode = not self.curve_mode
            prefs.put("curve", self.curve_mode)
        self.log("Turn style: %s  (button 2 = change)" % (
            "CURVE (smooth 90 deg turns)" if self.curve_mode else "IN-PLACE (stop and turn)"))

    def begin(self):
        """v2Begin(): gọi ngay sau khi hiệu chuẩn con quay."""
        self.enc.reset()
        self.gyro.reset_yaw()
        self.heading_ref = 0.0
        self.nominal_ref = 0.0
        self.move_count = 0
        self.aborted = False
        self.moving = False
        self.carry_end_cm = 0.0
        self.curve_pending = 0.0
        self.curve_undo_deg = 0.0
        self.log.flush()
        if C.V2_START_FROM_BACK_WALL:
            self.pending_start_cm = C.V2_START_EXTRA_CM
            self.log("Start against the back wall: first move +%.1f cm." % self.pending_start_cm)
        else:
            self.pending_start_cm = 0.0
        self.log("Motion v2: heading reference set (yaw 0 = start heading).")

    def wait_tick(self, nxt):
        """velocityWaitTick(): chờ tới tick kế tiếp; trễ quá 1 chu kỳ thì không đuổi theo."""
        while True:
            rem = ticks_diff(nxt, ticks_us())
            if rem <= 0:
                break
            if rem > 1500:
                sleep_ms(1)
        nxt = ticks_add(nxt, PERIOD_US)
        now = ticks_us()
        if ticks_diff(now, nxt) > PERIOD_US:
            nxt = ticks_add(now, PERIOD_US)
            self.late_ticks += 1
        return nxt

    def observe_yaw(self, ms):
        """straightObserveYaw(): tiếp tục tích phân yaw, không đổi động cơ."""
        t0 = ticks_ms()
        while ticks_diff(ticks_ms(), t0) < ms:
            self.gyro.update()
            self.telem.pump(1)
            sleep_ms(2)

    def wall_still_offset(self, yaw_rel):
        """wallStillOffset(): robot đứng yên, 32 mẫu mỗi bên. None nếu không có tường."""
        rl = self.ir.avg(C.IR_1, 32)
        rr = self.ir.avg(C.IR_5, 32)
        s = 0.0
        sw = 0.0
        a = side_offset(C.WALL_TABLE_IR1, rl, C.WALL_LEFT_MIN_RAW)
        if a is not None:
            s += a[1] * a[0]
            sw += a[1]
        a = side_offset(C.WALL_TABLE_IR5, rr, C.WALL_RIGHT_MIN_RAW)
        if a is not None:
            s += a[1] * a[0]
            sw += a[1]
        if sw <= 0.0:
            return None
        return s / sw + C.WALL_YAW_CM_PER_DEG * yaw_rel

    def _stop_requested(self, abort_armed):
        """Nút 1 (nhả rồi nhấn) hoặc STOP từ HMI. Trả về (abort_armed mới, lý do hoặc None)."""
        if self.btn.b1_up():
            abort_armed = True
        elif abort_armed:
            return abort_armed, "ABORT (button 1)"
        if self.telem.remote_stop:
            return abort_armed, "ABORT (HMI STOP)"
        return abort_armed, None

    # ------------------------------------------------------------------ đi thẳng
    def move_cells(self, dist_cm, max_speed=C.V2_STRAIGHT_SPEED, accel=C.V2_STRAIGHT_ACCEL,
                   settle_ms=C.V2_STRAIGHT_SETTLE_MS, decel=-1.0, on_sense=None,
                   start_speed=0.0, end_speed=0.0, start_offset_cm=0.0, walls=True):
        """v2MoveCells(). Trả về False khi hết giờ / bị dừng / tường trước chặn sớm (< 60 %).
        walls=False: bỏ căn giữa bằng IR bên (mode test 5 / 6 chỉ dùng con quay)."""
        self.front_blocked = False
        self.cont_passed = 0
        self.cont_revoked = False
        self.curve_pending = 0.0
        self.curve_undo_deg = 0.0
        if self.aborted:
            return False
        moving_start = start_speed > 0.0 and self.moving
        if not moving_start:
            start_speed = 0.0
            start_offset_cm = 0.0
        dist_cm += self.pending_start_cm
        self.pending_start_cm = 0.0
        enc = self.enc
        if moving_start:
            pos_base = self.carry_end_cm
        else:
            enc.reset()
            pos_base = 0.0
        self.moving = False
        gyro = self.gyro
        ir = self.ir
        motors = self.motors
        telem = self.telem
        gyro.update()

        yaw_i_lim = C.STRAIGHT_YAW_I_MAX_PWM / C.STRAIGHT_YAW_KI if C.STRAIGHT_YAW_KI > 0 else 0.0
        bw = C.WALL_OBS_BW_PER_CM
        obs_l1 = 2.0 * bw
        obs_l2 = bw * bw / RAD
        tables = (C.WALL_TABLE_IR1, C.WALL_TABLE_IR5)
        mins = (C.WALL_LEFT_MIN_RAW, C.WALL_RIGHT_MIN_RAW) if walls else (99999, 99999)
        cell = C.CELL_LEN_CM
        max_pwm_lim = C.V2_MAX_PWM

        offset_start = None if (moving_start or not walls) else self.wall_still_offset(gyro.yaw_total - self.heading_ref)
        offset_model = 0.0 if offset_start is None else offset_start
        model_valid = True
        heading_learned = 0.0
        heading_target = 0.0
        seen_from = [None, None]
        rejected_for = [0.0, 0.0]
        dist_since_used = 0.0
        ticks_used = ticks_both = ticks_all = rejected = relocks = ticks_sat = 0
        max_pwm = 0.0
        max_abs_offset = 0.0
        first_wall = None             # (vị trí, độ lệch đọc, mô hình)
        relock_pos = None
        relock_jump = 0.0
        rr_n = [0, 0, 0]
        rr_sum = [0, 0, 0]
        rr_min = [4095, 4095, 4095]
        rr_max = [0, 0, 0]

        target_pos = 0.0
        target_speed = start_speed
        dist_nominal = dist_cm
        seg_start = -start_offset_cm
        decel_now = decel if decel > 0.0 else accel
        exit_moving = end_speed > 0.0
        exit_speed = end_speed if exit_moving else 0.0
        left_moving = False
        curve_deg = 0.0
        curve_sense = on_sense is not None and self.curve_mode
        front_from = C.V2_CURVE_FRONT_FROM_END_CM if curve_sense else C.V2_RUNREAD_FRONT_FROM_END_CM
        front_to = C.V2_CURVE_FRONT_TO_END_CM if curve_sense else C.V2_RUNREAD_FRONT_TO_END_CM
        sense_done = False
        check_armed = False
        check_end = 0.0
        check_sum = 0
        check_n = 0
        late_armed = False
        late_sum = 0
        late_n = 0
        late_l = late_r = 0
        late_rec = -1
        cont_log = []                 # [pos, v, v_late, L, F, R, check, late, why, late_why]
        check_rec = -1
        timeout_start = ticks_ms()
        profile_done = False
        prev_pos_error = 0.0
        yaw_integral = 0.0
        prev_pos = 0.0
        left_moved = right_moved = moving_start
        abort_armed = self.btn.b1_up()
        result = "ok"
        ok = True
        start_ms = ticks_ms()
        settle_start = 0
        late0 = self.late_ticks
        cpc = 0.5 * C.CM_PER_COUNT

        if moving_start:
            prev_pos = enc.position_cm() - pos_base
            prev_pos_error = -prev_pos

        nxt = ticks_us()
        while True:
            nxt = self.wait_tick(nxt)
            gyro.update()
            yaw_rel = gyro.yaw_total - self.heading_ref

            abort_armed, why_stop = self._stop_requested(abort_armed)
            if why_stop:
                result = why_stop
                ok = False
                self.aborted = True
                break
            now_ms = ticks_ms()
            if ticks_diff(now_ms, timeout_start) > C.V2_MOVE_TIMEOUT_MS:
                result = "TIMEOUT"
                ok = False
                break
            if profile_done and ticks_diff(now_ms, settle_start) >= settle_ms:
                break

            # ---- Biên dạng vận tốc ----
            prev_target_speed = target_speed
            if not profile_done:
                remaining = dist_cm - target_pos
                if remaining < 0.0:
                    remaining = 0.0
                allowed = math.sqrt(exit_speed * exit_speed + 2.0 * decel_now * remaining)
                if allowed > max_speed:
                    allowed = max_speed
                if allowed < C.VEL_TEST_MIN_SPEED:
                    allowed = C.VEL_TEST_MIN_SPEED
                if target_speed < allowed:
                    target_speed = target_speed + accel * DT
                    if target_speed > allowed:
                        target_speed = allowed
                else:
                    target_speed = allowed
                target_pos += target_speed * DT
                if target_pos >= dist_cm and exit_moving:
                    target_pos = dist_cm          # cua tiếp theo: thoát ngay, động cơ giữ lệnh tick này
                    left_moving = True
                    break
                if target_pos >= dist_cm:
                    target_pos = dist_cm
                    target_speed = 0.0
                    profile_done = True
                    settle_start = ticks_ms()
            target_accel = (target_speed - prev_target_speed) / DT

            # ---- Điều khiển tiến (PD vị trí + bù thuận) ----
            l_cnt, r_cnt = enc.pair()
            pos = (l_cnt + r_cnt) * cpc - pos_base
            ds = pos - prev_pos
            prev_pos = pos
            pos_error = target_pos - pos
            pos_error_rate = (pos_error - prev_pos_error) / DT
            prev_pos_error = pos_error
            forward = C.VEL_POS_KP * pos_error + C.VEL_POS_KD * pos_error_rate
            if target_speed > 0.01:
                forward += C.VEL_FF_KS + C.VEL_FF_KV * target_speed + C.VEL_FF_KA * target_accel

            # ---- IR ----
            raw_l = ir.avg(0, C.WALL_IR_SAMPLES)
            raw_r = ir.avg(4, C.WALL_IR_SAMPLES)
            raw_f = ir.avg(2, C.WALL_IR_SAMPLES)
            in_side = dist_nominal - C.V2_RUNREAD_SIDE_FROM_END_CM <= pos <= dist_nominal - C.V2_RUNREAD_SIDE_TO_END_CM
            in_front = dist_nominal - front_from <= pos <= dist_nominal - front_to
            if in_side:
                for i, v in ((0, raw_l), (2, raw_r)):
                    rr_sum[i] += v
                    rr_n[i] += 1
                    if v < rr_min[i]:
                        rr_min[i] = v
                    if v > rr_max[i]:
                        rr_max[i] = v
            if in_front:
                rr_sum[1] += raw_f
                rr_n[1] += 1
                if raw_f < rr_min[1]:
                    rr_min[1] = raw_f
                if raw_f > rr_max[1]:
                    rr_max[1] = raw_f

            # ---- Khám phá liên tục ----
            if on_sense is not None and not profile_done:
                # Cơ hội thứ hai cho ô vừa đi vào: tường ở phía xa của nó?
                if check_armed and pos >= check_end - C.V2_CONT_CHECK_FROM_END_CM:
                    if pos <= check_end - C.V2_CONT_CHECK_TO_END_CM:
                        check_sum += raw_f
                        check_n += 1
                    else:
                        check_armed = False
                        chk = int(check_sum / check_n + 0.5) if check_n else -1
                        if check_rec >= 0:
                            cont_log[check_rec][6] = chk
                        if chk > C.V2_CONT_CHECK_RAW:
                            dist_nominal = check_end   # có tường: dừng ở tâm ô đó, phanh gấp
                            dist_cm = dist_nominal
                            decel_now = C.V2_CONT_EMERGENCY_DECEL
                            sense_done = True
                            self.cont_revoked = True
                            if check_rec >= 0:
                                cont_log[check_rec][8] = "X"
                # Quyết định cho ô sắp vào, ở cuối cửa sổ đọc.
                if not sense_done and pos >= dist_nominal - front_to:
                    sense_done = True
                    avg = [int(rr_sum[i] / rr_n[i] + 0.5) if rr_n[i] else -1 for i in range(3)]
                    self.curve_allowed = curve_sense and (dist_nominal - C.V2_CURVE_EXPLORE_RADIUS_CM - pos >= 0.2)
                    why = on_sense(avg[0], avg[1], avg[2]) if (rr_n[0] and rr_n[1] and rr_n[2]) else "n"
                    self.curve_allowed = False
                    rec = -1
                    if len(cont_log) < C.V2_CONT_LOG_MAX:
                        rec = len(cont_log)
                        cont_log.append([pos - seg_start, target_speed, 0.0, avg[0], avg[1], avg[2], -1, -1, why, ""])
                    if why == "S":
                        # Đi tiếp thẳng qua ô: đoạn dài thêm một ô, cửa sổ đọc bắt đầu lại.
                        check_end = dist_nominal
                        check_armed = True
                        check_sum = 0
                        check_n = 0
                        check_rec = rec
                        seg_start = dist_nominal
                        dist_nominal += cell
                        dist_cm = dist_nominal
                        sense_done = False
                        self.cont_passed += 1
                        timeout_start = ticks_ms()
                        rr_n = [0, 0, 0]
                        rr_sum = [0, 0, 0]
                        rr_min = [4095, 4095, 4095]
                        rr_max = [0, 0, 0]
                    elif why == "L" or why == "R":
                        # Cua ở ô này: kết thúc đoạn khi còn chạy, tại điểm bắt đầu cung.
                        curve_deg = 90.0 if why == "L" else -90.0
                        exit_moving = True
                        exit_speed = C.V2_CURVE_EXPLORE_SPEED
                        dist_cm = dist_nominal - C.V2_CURVE_EXPLORE_RADIUS_CM
                        check_armed = False
                    elif why == "F":
                        # Phía trước chưa rõ: phanh như khi dừng, đọc lại gần tâm ô.
                        late_armed = True
                        late_sum = 0
                        late_n = 0
                        late_l = avg[0]
                        late_r = avg[2]
                        late_rec = rec
            # Quyết định muộn (cả khi biên dạng đã xong mà robot còn chậm hơn).
            if on_sense is not None and late_armed and (profile_done or pos >= dist_nominal - C.V2_CONT_LATE_FROM_END_CM):
                if not profile_done and pos <= dist_nominal - C.V2_CONT_LATE_TO_END_CM:
                    late_sum += raw_f
                    late_n += 1
                else:
                    late_armed = False
                    late = int(late_sum / late_n + 0.5) if late_n else -1
                    why = on_sense(late_l, -1, late_r) if 0 <= late <= C.V2_CONT_LATE_RAW else "F"
                    if late_rec >= 0:
                        r_ = cont_log[late_rec]
                        r_[7] = late
                        r_[9] = why
                        r_[2] = target_speed
                    if why == "S":
                        check_end = dist_nominal
                        check_armed = False    # lần đọc này đã là cơ hội thứ hai
                        check_sum = 0
                        check_n = 0
                        check_rec = late_rec
                        seg_start = dist_nominal
                        dist_nominal += cell
                        dist_cm = dist_nominal
                        sense_done = False
                        self.cont_passed += 1
                        timeout_start = ticks_ms()
                        rr_n = [0, 0, 0]
                        rr_sum = [0, 0, 0]
                        rr_min = [4095, 4095, 4095]
                        rr_max = [0, 0, 0]
                        profile_done = False
            if raw_f > C.WALL_FRONT_STOP_RAW:
                result = "front wall"
                if pos - seg_start < 0.6 * (dist_nominal - seg_start):
                    ok = False
                    self.front_blocked = True
                    result = "FRONT WALL EARLY"
                break

            # ---- Xử lý khe tường + bộ quan sát độ lệch tâm (tránh vật cản hai bên) ----
            if not profile_done:
                yaw_corr = yaw_rel - heading_learned
                gate = C.WALL_GATE_CM + C.WALL_GATE_GROW_PER_CM * dist_since_used
                s = 0.0
                sw = 0.0
                sides = 0
                for side in (0, 1):
                    a = side_offset(tables[side], raw_l if side == 0 else raw_r, mins[side])
                    if a is None:
                        seen_from[side] = None
                        rejected_for[side] = 0.0
                        continue
                    off, w = a
                    if seen_from[side] is None:
                        seen_from[side] = -1e6 if (pos < 0.5 and not moving_start) else pos
                    if pos - seen_from[side] < C.WALL_REACQUIRE_CM:
                        continue
                    off += C.WALL_YAW_CM_PER_DEG * yaw_corr
                    if model_valid and abs(off - offset_model) > gate:
                        if ds > 0.0:
                            rejected_for[side] += ds
                        if rejected_for[side] < C.WALL_RELOCK_CM:
                            rejected += 1
                            continue
                        if relock_pos is None:
                            relock_pos = pos
                            relock_jump = off - offset_model
                        offset_model = off
                        relocks += 1
                    rejected_for[side] = 0.0
                    s += w * off
                    sw += w
                    sides += 1
                ticks_all += 1
                if sw > 0.0:
                    ticks_used += 1
                    if sides == 2:
                        ticks_both += 1
                    centre_now = s / sw
                    if first_wall is None:
                        first_wall = (pos, centre_now, offset_model)
                    if not model_valid:
                        offset_model = centre_now
                        model_valid = True
                    elif ds > 0.0:
                        innov = centre_now - offset_model
                        offset_model += -RAD * yaw_corr * ds + obs_l1 * innov * ds
                        heading_learned = _clamp(heading_learned + obs_l2 * innov * ds,
                                                 -C.V2_LEARN_MAX_DEG, C.V2_LEARN_MAX_DEG)
                    dist_since_used = 0.0
                else:
                    if model_valid:
                        offset_model += -RAD * yaw_corr * ds
                    if ds > 0.0:
                        f = ds / C.V2_LEARN_FADE_CM
                        heading_learned -= heading_learned * (f if f < 1.0 else 1.0)
                        dist_since_used += ds
                if model_valid and abs(offset_model) > max_abs_offset:
                    max_abs_offset = abs(offset_model)
                blend = pos / C.WALL_BLEND_IN_CM
                blend = 0.0 if blend < 0.0 else (1.0 if blend > 1.0 else blend)
                corr = C.WALL_KP * offset_model if model_valid else 0.0
                corr = _clamp(corr, -C.WALL_MAX_CORR_DEG, C.WALL_MAX_CORR_DEG)
                heading_target = heading_learned + blend * corr
            else:
                heading_target = heading_learned   # đang dừng: chỉ vuông góc với hành lang

            # ---- PID hướng theo con quay ----
            yaw_err = yaw_rel - heading_target
            yaw_integral = _clamp(yaw_integral + yaw_err * DT, -yaw_i_lim, yaw_i_lim)
            rotation = C.STRAIGHT_YAW_KP * yaw_err + C.STRAIGHT_YAW_KI * yaw_integral + C.STRAIGHT_YAW_KD * gyro.rate
            rotation = _clamp(rotation, -C.STRAIGHT_YAW_MAX_CORR, C.STRAIGHT_YAW_MAX_CORR)

            # ---- Đẩy khởi động + cân bằng bánh ----
            if not left_moved and abs(l_cnt) >= C.VEL_START_BOOST_COUNTS:
                left_moved = True
            if not right_moved and abs(r_cnt) >= C.VEL_START_BOOST_COUNTS:
                right_moved = True
            boost_win = not profile_done and ticks_diff(ticks_ms(), start_ms) < C.VEL_START_BOOST_MAX_MS
            pwm_l = forward * (1.0 - C.VEL_WHEEL_BALANCE) + rotation + (C.VEL_START_BOOST_PWM if boost_win and not left_moved else 0.0)
            pwm_r = forward * (1.0 + C.VEL_WHEEL_BALANCE) - rotation + (C.VEL_START_BOOST_PWM if boost_win and not right_moved else 0.0)
            al = abs(pwm_l)
            ar = abs(pwm_r)
            if al > max_pwm_lim or ar > max_pwm_lim:
                ticks_sat += 1
            if al > max_pwm:
                max_pwm = al
            if ar > max_pwm:
                max_pwm = ar
            motors.run(_clamp(pwm_l, -max_pwm_lim, max_pwm_lim), _clamp(pwm_r, -max_pwm_lim, max_pwm_lim))
            telem.tick(P.PHASE_STRAIGHT, pos - seg_start)

        if left_moving:
            self.moving = True
            self.carry_end_cm = pos_base + dist_cm
            self.curve_pending = curve_deg
        else:
            motors.brake()
            self.observe_yaw(C.V2_BRAKE_MS)
            motors.stop()
            if curve_deg != 0.0:
                self.curve_undo_deg = curve_deg
                self.cont_revoked = True

        # Cập nhật mốc hướng: chỉ khi có tường hai bên trong phần lớn đoạn đi.
        ref_update = ticks_all > 0 and ticks_both * 100 >= ticks_all * C.V2_REF_MIN_BOTH_PCT
        step = C.V2_REF_GAIN * heading_learned if ref_update else 0.0
        self.heading_ref = _clamp(self.heading_ref + step, self.nominal_ref - C.V2_REF_MAX_DEG,
                                  self.nominal_ref + C.V2_REF_MAX_DEG)

        pos_final = enc.position_cm() - pos_base
        self.move_count += 1
        if not left_moving:
            self.log.flush()
        defer = left_moving
        t = ["MOVE %d: %s, dist %.1f/%.1f cm, offset start %s end %.2f max %.2f, learned %.2f ref %.2f, "
             "yaw err %.2f, walls used %d%% (both %d%%)%s, rej %d relock %d, pwm max %.0f sat %d ms" % (
                 self.move_count, result, pos_final, dist_cm,
                 "-" if offset_start is None else "%.2f" % offset_start, offset_model, max_abs_offset,
                 heading_learned, self.heading_ref - self.nominal_ref, gyro.yaw_total - self.heading_ref,
                 100 * ticks_used // ticks_all if ticks_all else 0, 100 * ticks_both // ticks_all if ticks_all else 0,
                 " ref+" if ref_update else " ref=", rejected, relocks, max_pwm, ticks_sat * PERIOD_US // 1000)]
        if first_wall is None:
            t.append(", first wall -")
        else:
            t.append(", first wall at %.1f cm read %.2f model %.2f" % first_wall)
        if relock_pos is not None:
            t.append(", relock at %.1f cm jump %.2f" % (relock_pos, relock_jump))
        if moving_start:
            t.append(", in moving at %.0f cm/s" % start_speed)
        if left_moving:
            t.append(", out moving at %.0f cm/s (lag %.2f cm)" % (exit_speed, dist_cm - pos_final))
            if curve_deg != 0.0:
                t.append(" -> curve %.0f" % curve_deg)
        elif curve_deg != 0.0:
            t.append(", CURVE %.0f CANCELLED (stopped)" % curve_deg)
        if rr_n[0] > 0 or rr_n[1] > 0:
            thr = (C.WALL_DETECT_LEFT_RAW, C.WALL_DETECT_FRONT_RAW, C.WALL_DETECT_RIGHT_RAW)
            t.append(", RUNREAD n %d/%d" % (rr_n[0], rr_n[1]))
            for i in range(3):
                if rr_n[i] == 0:
                    continue
                a = int(rr_sum[i] / rr_n[i] + 0.5)
                t.append(" %s %s%d (%d-%d)" % ("LFR"[i], "wall " if a > thr[i] else "open ", a, rr_min[i], rr_max[i]))
        if on_sense is not None:
            t.append(", cells %d" % (self.cont_passed + (1 if ok and not self.cont_revoked else 0)))
            if self.cont_revoked:
                t.append(" (last one taken back)")
        late = self.late_ticks - late0
        if late:
            t.append(", late ticks %d" % late)
        self.log.line("".join(t), defer)
        for i, c in enumerate(cont_log):
            s = "CONT %d %s: at %.1f cm v %.1f, L %d F %d R %d" % (i + 1, c[8], c[0], c[1], c[3], c[4], c[5])
            if c[6] >= 0:
                s += ", check F %d" % c[6]
            if c[9]:
                s += ", late F %d -> %s" % (c[7], c[9])
                if c[9] == "S":
                    s += " from v %.1f" % c[2]
            self.log.line(s, defer)
        if not left_moving:
            enc.reset()
        return ok

    # ------------------------------------------------------------------ cua 90 độ
    def curve_turn(self, delta_deg, speed, radius_cm):
        """v2CurveTurn(): cung 90 độ tốc độ không đổi, vào và ra khi vẫn chạy."""
        if self.aborted:
            return False
        if not self.moving:
            self.log.flush()
            self.log("CURVE: the robot is not moving, curve skipped.")
            return False
        s = 1.0 if delta_deg >= 0.0 else -1.0
        angle = abs(delta_deg) * RAD
        f = _clamp(C.V2_CURVE_RAMP_FRAC, 0.02, 0.49)

        def theta_unit(u, k, lr, ln):
            if u <= 0.0:
                return 0.0
            if u >= ln:
                return angle
            if u < lr:
                return k * u * u / (2.0 * lr)
            if u <= ln - lr:
                return k * (lr * 0.5 + (u - lr))
            e = ln - u
            return angle - k * e * e / (2.0 * lr)

        k1 = angle / (1.0 - f)
        x1 = 0.0
        nn = 200
        for i in range(nn):
            x1 += math.cos(theta_unit((i + 0.5) / nn, k1, f, 1.0)) / nn
        L = radius_cm / x1            # chiều dài cung (cm)
        kmax = k1 / L                 # độ cong lớn nhất (1/cm)
        lr = f * L                    # đoạn tăng / giảm độ cong

        start_ref = self.heading_ref
        self.nominal_ref += delta_deg
        self.heading_ref += delta_deg
        gyro = self.gyro
        enc = self.enc
        motors = self.motors
        gyro.update()
        start_err = gyro.yaw_total - start_ref
        b_half = C.TURN_TRACK_CM * 0.5
        pos_base = self.carry_end_cm
        self.moving = False
        target_pos = 0.0
        max_err = 0.0
        max_pwm = 0.0
        max_rate = 0.0
        ticks_sat = 0
        abort_armed = self.btn.b1_up()
        result = "ok"
        done = False
        pos = enc.position_cm() - pos_base
        prev_pos_error = -pos
        lim = C.V2_MAX_PWM
        deg = 180.0 / math.pi
        start_ms = ticks_ms()
        nxt = ticks_us()
        while True:
            nxt = self.wait_tick(nxt)
            gyro.update()
            abort_armed, why_stop = self._stop_requested(abort_armed)
            if why_stop:
                result = why_stop
                self.aborted = True
                break
            if ticks_diff(ticks_ms(), start_ms) > C.V2_CURVE_TIMEOUT_MS:
                result = "TIMEOUT"
                self.aborted = True
                break
            target_pos += speed * DT
            if target_pos >= L:
                done = True
                break
            pos = enc.position_cm() - pos_base
            d = _clamp(pos, 0.0, L)
            if d <= 0.0 or d >= L:
                kappa = 0.0
            elif d < lr:
                kappa = kmax * d / lr
            elif d <= L - lr:
                kappa = kmax
            else:
                kappa = kmax * (L - d) / lr
            theta_set = s * theta_unit(d, kmax, lr, L) * deg
            rate_set = s * speed * kappa * deg
            err = theta_set - (gyro.yaw_total - start_ref)
            if abs(err) > max_err:
                max_err = abs(err)
            if abs(gyro.rate) > max_rate:
                max_rate = abs(gyro.rate)
            if 0.0 < d < lr:
                dkds = kmax / lr
            elif L - lr < d < L:
                dkds = -kmax / lr
            else:
                dkds = 0.0
            rotation = C.TURN_KP * err + C.TURN_KD * (rate_set - gyro.rate)
            rotation += s * (C.VEL_FF_KV * speed * kappa * b_half + C.VEL_FF_KA * speed * speed * dkds * b_half)
            pos_error = target_pos - pos
            pos_error_rate = (pos_error - prev_pos_error) / DT
            prev_pos_error = pos_error
            forward = C.VEL_POS_KP * pos_error + C.VEL_POS_KD * pos_error_rate + C.VEL_FF_KS + C.VEL_FF_KV * speed
            pwm_l = (forward - rotation) * (1.0 - C.VEL_WHEEL_BALANCE)
            pwm_r = (forward + rotation) * (1.0 + C.VEL_WHEEL_BALANCE)
            if abs(pwm_l) > lim or abs(pwm_r) > lim:
                ticks_sat += 1
            if abs(pwm_l) > max_pwm:
                max_pwm = abs(pwm_l)
            if abs(pwm_r) > max_pwm:
                max_pwm = abs(pwm_r)
            motors.run(_clamp(pwm_l, -lim, lim), _clamp(pwm_r, -lim, lim))
            self.telem.tick(P.PHASE_TURN, pos)

        end_pos = enc.position_cm() - pos_base
        end_err = gyro.yaw_total - self.heading_ref
        if done:
            self.moving = True
            self.carry_end_cm = pos_base + L
        else:
            motors.brake()
            self.observe_yaw(C.V2_BRAKE_MS)
            motors.stop()
            self.log.flush()
        self.log.line("CURVE %.0f: %s, R %.2f cm, arc %.2f cm at %.0f cm/s, peak set %.0f deg/s (seen %.0f), "
                      "err start %.2f max %.2f end %.2f deg, lag %.2f cm, pwm max %.0f sat %d ms, %d ms" % (
                          delta_deg, result, radius_cm, L, speed, speed * kmax * deg, max_rate, start_err,
                          max_err, end_err, L - end_pos, max_pwm, ticks_sat * PERIOD_US // 1000,
                          ticks_diff(ticks_ms(), start_ms)), done)
        if not done:
            enc.reset()
        return done

    # ------------------------------------------------------------------ quay tại chỗ
    def turn_by(self, delta_deg):
        """v2TurnBy(): + = trái (yaw tăng), - = phải; kết thúc trên heading_ref + delta."""
        self.moving = False
        enc = self.enc
        gyro = self.gyro
        motors = self.motors
        enc.reset()
        gyro.update()
        self.nominal_ref += delta_deg
        self.heading_ref += delta_deg
        start_yaw = gyro.yaw_total
        target_yaw = self.heading_ref
        turn_angle = abs(target_yaw - start_yaw)
        s = 1.0 if target_yaw >= start_yaw else -1.0
        half_track = C.TURN_TRACK_CM * 0.5 * RAD
        i_lim = C.TURN_I_MAX_PWM / C.TURN_KI if C.TURN_KI > 0 else 0.0
        lim = C.TURN_TEST_MAX_PWM
        prof_angle = 0.0
        prof_rate = 0.0
        profile_done = turn_angle < 0.05
        integral = 0.0
        prev_pos = 0.0
        left_moved = right_moved = False
        abort_armed = self.btn.b1_up()
        result = "ok"
        ok = True
        max_over = 0.0
        settle_ms = -1
        done_since = None
        start_ms = ticks_ms()
        settle_start = start_ms
        cpc = 0.5 * C.CM_PER_COUNT
        nxt = ticks_us()
        while True:
            nxt = self.wait_tick(nxt)
            gyro.update()
            yaw = gyro.yaw_total
            rate = gyro.rate
            abort_armed, why_stop = self._stop_requested(abort_armed)
            if why_stop:
                result = why_stop
                ok = False
                self.aborted = True
                break
            if ticks_diff(ticks_ms(), start_ms) > C.TURN_TEST_TIMEOUT_MS:
                result = "TIMEOUT"
                ok = False
                break
            prev_rate = prof_rate
            if not profile_done:
                rem = turn_angle - prof_angle
                if rem < 0.0:
                    rem = 0.0
                allowed = math.sqrt(2.0 * C.V2_TURN_ACCEL * rem)
                if allowed > C.V2_TURN_RATE:
                    allowed = C.V2_TURN_RATE
                if allowed < C.TURN_TEST_MIN_RATE:
                    allowed = C.TURN_TEST_MIN_RATE
                if prof_rate < allowed:
                    prof_rate = prof_rate + C.V2_TURN_ACCEL * DT
                    if prof_rate > allowed:
                        prof_rate = allowed
                else:
                    prof_rate = allowed
                prof_angle += prof_rate * DT
                if prof_angle >= turn_angle:
                    prof_angle = turn_angle
                    prof_rate = 0.0
                    profile_done = True
                    settle_start = ticks_ms()
            prof_accel = (prof_rate - prev_rate) / DT
            angle_set = start_yaw + s * prof_angle
            rate_set = s * prof_rate
            error = angle_set - yaw
            if profile_done:
                now = ticks_ms()
                if abs(error) < C.V2_TURN_DONE_DEG and abs(rate) < C.TURN_DONE_DPS:
                    if done_since is None:
                        done_since = now
                    if settle_ms < 0:
                        settle_ms = ticks_diff(now, settle_start)
                    if ticks_diff(now, done_since) >= C.V2_TURN_DONE_HOLD_MS:
                        break
                else:
                    done_since = None
                if ticks_diff(now, settle_start) >= C.TURN_TEST_SETTLE_MS:
                    break
            holding = profile_done and abs(error) < C.V2_TURN_DONE_DEG
            if holding:
                integral = 0.0
            elif profile_done:
                integral = _clamp(integral + error * DT, -i_lim, i_lim)
            rotation = C.TURN_KP * error + C.TURN_KI * integral + C.TURN_KD * (rate_set - rate)
            if prof_rate > 0.01:
                rotation += s * (C.TURN_FF_KS + C.TURN_FF_KV * prof_rate * half_track +
                                 C.TURN_FF_KA * prof_accel * half_track)
            rotation = _clamp(rotation, -lim, lim)
            l_cnt, r_cnt = enc.pair()
            pos = (l_cnt + r_cnt) * cpc
            pos_rate = (pos - prev_pos) / DT
            prev_pos = pos
            forward = -C.VEL_POS_KP * pos - C.VEL_POS_KD * pos_rate
            if not left_moved and abs(l_cnt) >= C.VEL_START_BOOST_COUNTS:
                left_moved = True
            if not right_moved and abs(r_cnt) >= C.VEL_START_BOOST_COUNTS:
                right_moved = True
            boost_win = not profile_done and ticks_diff(ticks_ms(), start_ms) < C.VEL_START_BOOST_MAX_MS
            boost_l = -s * C.VEL_START_BOOST_PWM if boost_win and not left_moved else 0.0
            boost_r = s * C.VEL_START_BOOST_PWM if boost_win and not right_moved else 0.0
            if holding:
                motors.brake()
            else:
                motors.run(_clamp((forward - rotation) * (1.0 - C.VEL_WHEEL_BALANCE) + boost_l, -lim, lim),
                           _clamp((forward + rotation) * (1.0 + C.VEL_WHEEL_BALANCE) + boost_r, -lim, lim))
            past = s * (yaw - target_yaw)
            if past > max_over:
                max_over = past
            self.telem.tick(P.PHASE_TURN, pos)

        motors.brake()
        self.observe_yaw(C.V2_BRAKE_MS)
        motors.stop()
        self.log.flush()
        self.log("TURN %.0f: %s, from err %.2f to err %.2f deg, overshoot %.2f, settle %d ms, total %d ms, "
                 "centre drift %.2f cm" % (delta_deg, result, start_yaw - (target_yaw - delta_deg),
                                           gyro.yaw_total - target_yaw, max_over, settle_ms,
                                           ticks_diff(ticks_ms(), start_ms), enc.position_cm()))
        enc.reset()
        return ok

    def rotate(self, h, target):
        """v2Rotate(): quay từ hướng h sang target, trả về hướng mới."""
        diff = (target - h + 4) % 4
        if diff == 1:
            self.turn_by(-90.0)
        elif diff == 2:
            self.near_wall()          # ngõ cụt luôn có tường trước: lùi ra trước khi quay đầu
            self.turn_by(180.0 if C.V2_UTURN_LEFT else -180.0)
        elif diff == 3:
            self.turn_by(90.0)
        return target

    def near_wall(self):
        """near_wall(): quá gần tường trước thì lùi ra tới ~3 cm."""
        t0 = ticks_ms()
        while ticks_diff(ticks_ms(), t0) < 1500:
            d = ir_distance_cm(self.ir.avg(C.IR_3, 5))
            if d < 0 or d > 17.0:
                self.motors.stop()
                return
            err = d - 3.0
            if err >= -0.3:
                break
            if err < -1.0:
                self.motors.run(-80, -75)
            else:
                self.motors.run(-55, -50)
            sleep_ms(10)
        self.motors.stop()
        sleep_ms(100)
