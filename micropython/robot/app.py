# app.py - chương trình chính của robot: setup() + loop() của Mouse_MAKER_2026.ino, cộng với
#   chọn chế độ bằng bánh xe + nút 1 (switches.h, motors.h modeDetentFeedback),
#   kích hoạt bằng tay che cảm biến chéo (hand_trigger.h),
#   khám phá liên tục (exploreContinue), chạy nhanh (profile.h executePlannedPath),
#   GOTO ô chọn trên HMI (goto_target.h), mode 3 / 4 / 8 (mpu_spi.h, ir_test.h),
#   mode 5 / 6 / 7 / 9 (bản rút gọn dùng bộ điều khiển v2, xem README).
#
# Giá trị click giữ như bản C++: 0 rảnh, 1 khám phá, 3 chạy nhanh, 4 mode 3, 5 mode 4,
# 6 mode 8, 7 GOTO. Mode byte gửi lên HMI suy ra từ click (telem.mode_byte()).
import gc
import config as C
import state as st
import protocol as P
import maze as M
import prefs
from compat import ticks_ms, ticks_us, ticks_diff, sleep_ms
from log import log
from hw import Motors, Encoders, IR, Buttons, ir_distance_cm
from mpu import Gyro, wrap180
from telem import Telem
from motion import Motion


def step_cell(x, y, h, n=1):
    """stepCell(): NORTH -> x-1, SOUTH -> x+1, EAST -> y+1, WEST -> y-1."""
    if h == C.NORTH:
        return x - n, y
    if h == C.SOUTH:
        return x + n, y
    if h == C.EAST:
        return x, y + n
    return x, y - n


def fast_split_path(path, max_segs=128):
    """fastSplitPath(): chuỗi F/L/R -> [(số lần quay phải 0..3, số ô thẳng), ...]."""
    segs = []
    i = 0
    n = len(path)
    while i < n and len(segs) < max_segs:
        q = 0
        while i < n and (path[i] == "L" or path[i] == "R"):
            q += 1 if path[i] == "R" else -1
            i += 1
        f = 0
        while i < n and path[i] == "F":
            f += 1
            i += 1
        segs.append((q % 4, f))
    return segs


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class App:
    def __init__(self):
        self.motors = Motors()            # Trước tiên: TB6612 ngủ, động cơ tắt.
        self.telem = Telem(log)
        self.telem.start()                # Sớm nhất có thể để log khởi động lên được HMI.
        log.sink = self.telem.log_write
        self.gyro = Gyro(log)
        self.gyro.init()
        self.enc = Encoders()
        self.ir = IR()
        self.btn = Buttons()
        self.motion = Motion(self.motors, self.enc, self.ir, self.gyro, self.btn, self.telem, log)
        self.telem.bind(self.ir, self.enc, self.motors, self.gyro, M, self.motion)
        log("Encoders: %s" % ("hardware PCNT (machine.Encoder)" if self.enc.hw else "Pin IRQ (software)"))
        # Chọn chế độ (switches.h)
        mode = prefs.get("mode", C.MODE_IDLE)
        self.selected = mode if isinstance(mode, int) and C.MODE_IDLE <= mode <= C.MODE_LAST else C.MODE_IDLE
        self.enc_prev = self._enc_sum()
        self.enc_rem = 0
        self.confirm_latched = False
        self.print_selected_mode()
        # GOTO
        self.goto_cmd_seq = 0
        self.goto_have_cmd = False
        self.goto_steps = 0
        self.goto_start_ms = 0
        # Mode 3 / 4 / 8
        self.exit_armed = False
        self.latch2 = False
        self.yh_integral = 0.0
        self.yh_pwm = 0.0
        self.yh_settled = False
        self.t_start = 0
        self.t_print = 0
        self.snaps = []

    # ================================================================== setup()
    def setup(self):
        sleep_ms(200)
        if self.btn.b2_down():
            log("BUTTON_2 held -> clearing flash...")
            M.clear_flash(log)
            sleep_ms(1000)
        if C.ENABLE_LOAD_FROM_FLASH:
            if M.load_flash(log):
                st.saved_map_available = True
                M.finalize_unknown()
                log("Loaded maze from flash.")
                if M.build_planned_path(st.goal_x1, st.goal_y1, C.FAST_START_HEADING, st.goal_x2, st.goal_y2):
                    st.fast_run_ready = True
                    M.print_path_compact(log)
                else:
                    log("Saved map exists, but path build failed.")
                self.telem.send_map_state()
                self.telem.send_path()
            else:
                log("No usable maze in flash.")
        else:
            log("Load from flash is disabled.")
        gc.collect()

    # ================================================================== loop()
    def loop_once(self):
        self.process_remote_commands()
        self.telem.idle_heartbeat()
        c = st.click
        if c == 0:
            self.idle_step()
            self.telem.pump(4)
            sleep_ms(2)
            return
        if c == 1:
            self.explore_step()
        elif c == 3:
            self.execute_planned_path()
            st.click = 0
            self.telem.run_finished()
            self.telem.send_map_state()
            self.reset_mode_selection()
        elif c == st.CLICK_GOTO:
            self.goto_step()
        elif c == 4:
            if not self.yaw_hold_step():
                st.click = 0
                self.reset_mode_selection()
        elif c == 5:
            if not self.gyro_test_step():
                st.click = 0
                self.reset_mode_selection()
        elif c == 6:
            if not self.ir_test_step():
                st.click = 0
                self.reset_mode_selection()
        self.telem.pump(4)

    def _pump(self):
        self.telem.pump(1)

    def calibrate(self):
        return self.gyro.calibrate(self._pump)

    # ================================================================== chọn chế độ (switches.h)
    def _enc_sum(self):
        l, r = self.enc.totals()
        return l + r

    def print_selected_mode(self):
        log("Selected mode: %d (%s)" % (self.selected, C.MODE_NAMES[self.selected]))

    def mode_feedback(self, mode):
        """modeDetentFeedback(): rung phanh theo mẫu xung để nhận ra chế độ không cần nhìn log."""
        pulses = ((120,), (300,), (120, 120), (100, 100, 100), (300, 300), (300, 100), (300, 100, 100),
                  (300, 100, 100, 100), (300, 300, 100), (300, 300, 100, 100))[mode]
        for i, ms in enumerate(pulses):
            if i:
                # Khoảng nghỉ: 150 ms sau xung dài, 110 ms sau xung ngắn (mode 2: 140 ms).
                sleep_ms(140 if mode == C.MODE_FAST_RUN else (150 if pulses[i - 1] >= 300 else 110))
            self.motors.brake_pulse(ms)

    def update_mode_selection(self):
        now = self._enc_sum()
        self.enc_rem += now - self.enc_prev
        self.enc_prev = now
        thr = C.MODE_ENCODER_COUNTS_PER_STEP * 2
        changed = False
        while self.enc_rem >= thr:
            self.enc_rem -= thr
            if self.selected < C.MODE_LAST:
                self.selected += 1
                changed = True
                self.mode_feedback(self.selected)
                self.enc_prev = self._enc_sum()
        while self.enc_rem <= -thr:
            self.enc_rem += thr
            if self.selected > C.MODE_IDLE:
                self.selected -= 1
                changed = True
                self.mode_feedback(self.selected)
                self.enc_prev = self._enc_sum()
        if changed:
            self.print_selected_mode()

    def poll_mode_confirmation(self):
        self.update_mode_selection()
        if self.btn.b1_up():
            self.confirm_latched = False
            return -1
        if self.confirm_latched:
            return -1
        sleep_ms(30)
        if self.btn.b1_up():
            return -1
        self.confirm_latched = True
        prefs.put("mode", self.selected)
        log("Confirming mode %d" % self.selected)
        return self.selected

    def begin_selected_mode(self):
        self.enc_prev = self._enc_sum()
        self.enc_rem = 0

    def reset_mode_selection(self):
        self.enc_prev = self._enc_sum()
        self.enc_rem = 0
        self.confirm_latched = not self.btn.b1_up()
        self.print_selected_mode()

    # ================================================================== tay kích hoạt (hand_trigger.h)
    def wait_hand(self, on_button2=None):
        """+1 tay che IR_4 (phải), -1 che IR_2 (trái), 0 huỷ (nút 1 / STOP từ HMI)."""
        btn = self.btn
        ir = self.ir
        tl = self.telem
        log("Waiting: cover IR_4 (front-right) = right, IR_2 (front-left) = left. Button 1 = cancel.")
        tl.remote_stop = False
        if on_button2 is not None:
            on_button2(False)
        b2_latched = btn.b2_down()
        cancel_armed = btn.b1_up()
        side = 0
        cover_start = 0
        last_print = ticks_ms()
        while True:                                   # Pha 1: chờ tay che một cảm biến chéo.
            tl.pump(2)
            if tl.remote_stop:
                log("Hand trigger cancelled (HMI STOP).")
                return 0
            if btn.b1_up():
                cancel_armed = True
            elif cancel_armed:
                sleep_ms(30)
                if not btn.b1_up():
                    log("Hand trigger cancelled.")
                    while not btn.b1_up():
                        sleep_ms(5)
                    return 0
            if on_button2 is not None:
                if not btn.b2_down():
                    b2_latched = False
                elif not b2_latched:
                    sleep_ms(30)
                    if btn.b2_down():
                        b2_latched = True
                        on_button2(True)
            raw_l = ir.avg(C.IR_2, 4)
            raw_r = ir.avg(C.IR_4, 4)
            lc = raw_l > C.HAND_TRIGGER_RAW
            rc = raw_r > C.HAND_TRIGGER_RAW
            now_side = (1 if rc else -1) if lc != rc else 0     # Che cả hai = không rõ.
            if now_side == 0:
                side = 0
            elif now_side != side:
                side = now_side
                cover_start = ticks_ms()
            elif ticks_diff(ticks_ms(), cover_start) >= C.HAND_COVER_MS:
                break
            if ticks_diff(ticks_ms(), last_print) >= C.HAND_WAIT_PRINT_MS:
                last_print = ticks_ms()
                log("  IR_2 raw %d, IR_4 raw %d (trigger > %d)" % (raw_l, raw_r, C.HAND_TRIGGER_RAW))
            sleep_ms(5)

        log("Hand on %s. Take your hand away." % ("IR_4 (right)" if side > 0 else "IR_2 (left)"))
        ch = C.IR_4 if side > 0 else C.IR_2
        t2 = ticks_ms()
        release_start = t2
        last_print = t2
        cancel_armed = btn.b1_up()
        while True:                                   # Pha 2: chờ bỏ tay ra (có giới hạn thời gian).
            tl.pump(2)
            if tl.remote_stop:
                log("Hand trigger cancelled (HMI STOP).")
                return 0
            raw = ir.avg(ch, 4)
            if raw > C.HAND_RELEASE_RAW:
                release_start = ticks_ms()
            elif ticks_diff(ticks_ms(), release_start) >= C.HAND_RELEASE_MS:
                break
            if btn.b1_up():
                cancel_armed = True
            elif cancel_armed:
                log("Hand trigger cancelled.")
                while not btn.b1_up():
                    sleep_ms(5)
                return 0
            if ticks_diff(ticks_ms(), t2) > C.HAND_RELEASE_TIMEOUT_MS:
                log("Sensor still covered (raw %d > %d) - something is too close. Cancelled." % (
                    raw, C.HAND_RELEASE_RAW))
                return 0
            if ticks_diff(ticks_ms(), last_print) >= C.HAND_WAIT_PRINT_MS:
                last_print = ticks_ms()
                log("  waiting for release, raw %d" % raw)
            sleep_ms(5)
        t = ticks_ms()
        while ticks_diff(ticks_ms(), t) < C.HAND_START_DELAY_MS:
            tl.pump(2)
            sleep_ms(5)
        return side

    # ================================================================== robot rảnh: chọn và bắt đầu chế độ
    def reset_maze_to_default(self):
        """resetMazeToDefault()."""
        M.reset_default()
        st.cx = 1
        st.cy = 1
        st.heading = C.EAST
        st.planned_path = ""
        st.saved_map_available = False
        st.fast_run_ready = False
        self.enc.reset()

    def idle_step(self):
        mode = self.poll_mode_confirmation()
        if mode < 0:
            return
        mo = self.motion
        tl = self.telem
        if mode == C.MODE_EXPLORE:
            self.begin_selected_mode()
            if self.wait_hand(mo.curve_mode_button) == 0:
                self.reset_mode_selection()
            elif not self.calibrate():
                log("MPU is not ready; explore could not start.")
                self.reset_mode_selection()
            else:
                self.reset_maze_to_default()
                M.clear_visited()
                st.robot_pose_valid = False
                mo.begin()
                st.click = 1
                tl.run_started()
                tl.send_map_state()
                gc.collect()
        elif mode == C.MODE_FAST_RUN:
            if not st.fast_run_ready:
                log("Fast run is unavailable: no saved path.")
                return
            self.begin_selected_mode()
            if self.wait_hand(mo.curve_mode_button) == 0:
                self.reset_mode_selection()
            elif not self.calibrate():
                log("MPU is not ready; fast run could not start.")
                self.reset_mode_selection()
            else:
                mo.begin()
                st.robot_pose_valid = False
                st.click = 3
                tl.run_started()
                gc.collect()
        elif mode == C.MODE_YAW_HOLD:
            self.begin_selected_mode()
            if self.calibrate():
                self.yaw_hold_start()
                st.click = 4
            else:
                log("MPU is not ready; mode 3 could not start.")
        elif mode == C.MODE_GYRO_TEST:
            self.begin_selected_mode()
            if self.calibrate():
                self.gyro_test_start()
                st.click = 5
            else:
                log("MPU is not ready; mode 4 could not start.")
        elif mode in (C.MODE_STRAIGHT_TEST, C.MODE_VELOCITY_TEST, C.MODE_TURN_TEST, C.MODE_WALL_TEST):
            self.begin_selected_mode()
            side = self.wait_hand()
            if side != 0:
                if not self.calibrate():
                    log("MPU is not ready; mode %d could not start." % mode)
                else:
                    self.run_test_move(mode, side)
            self.reset_mode_selection()
        elif mode == C.MODE_IR_TEST:
            self.begin_selected_mode()
            sleep_ms(500)
            if self.calibrate():
                self.ir_test_start()
                st.click = 6
            else:
                log("MPU is not ready; mode 8 could not start.")
        elif mode == C.MODE_IDLE:
            log("Mode 0 is idle. Select mode 1-9 first.")

    # ================================================================== khám phá (click == 1)
    def explore_continue(self, raw_l, raw_f, raw_r):
        """exploreContinue(): gọi trong vòng điều khiển ~6 cm trước tâm ô sắp vào (C).
        'S' đi thẳng qua C không dừng; 'L' / 'R' cua ở C (chế độ CURVE); ký tự khác = dừng ở C."""
        h = st.heading
        nx, ny = step_cell(st.cx, st.cy, h)
        if nx * 2 - 1 == st.goal_x2 and ny * 2 - 1 == st.goal_y2:
            return "G"
        curve_try = self.motion.curve_allowed
        front_wall = raw_f >= C.V2_CONT_FRONT_RAW
        if front_wall and not curve_try:
            return "F"
        saved = M.get_walls4(nx, ny)
        if front_wall:
            M.update_front(nx, ny, h)
        else:
            M.clear_front(nx, ny, h)
        if raw_l > C.V2_CONT_LEFT_RAW:
            M.update_left(nx, ny, h)
        else:
            M.clear_left(nx, ny, h)
        if raw_r > C.V2_CONT_RIGHT_RAW:
            M.update_right(nx, ny, h)
        else:
            M.clear_right(nx, ny, h)
        M.flood(st.goal_x2, st.goal_y2)
        front_open = M.can_move(nx, ny, h)        # Tường đã biết (biên, đã đo) thắng lần đọc khi chạy.
        best = M.choose_best(nx, ny, h)
        if front_open and best == h:
            st.cx = nx
            st.cy = ny
            M.mark_visited(nx, ny)
            self.telem.send_map_state()
            return "S"
        if curve_try:
            diff = (best - h + 4) % 4
            if diff == 1 or diff == 3:
                st.cx = nx
                st.cy = ny
                st.heading = best
                M.mark_visited(nx, ny)
                self.telem.send_map_state()
                return "R" if diff == 1 else "L"
        M.put_walls4(nx, ny, saved)
        if front_wall:
            return "F"
        return "T" if front_open else "W"

    def explore_step(self):
        mo = self.motion
        tl = self.telem
        M.detect_update(self.ir, log, st.cx, st.cy, st.heading)
        M.mark_visited(st.cx, st.cy)
        tl.send_map_state()
        M.flood(st.goal_x2, st.goal_y2)
        target = M.choose_best(st.cx, st.cy, st.heading)
        st.heading = mo.rotate(st.heading, target)
        gc.collect()                              # Dọn rác lúc đứng yên, tránh GC giữa đoạn chạy.
        if C.V2_CONT_ENABLE:
            speed = min(C.V2_STRAIGHT_SPEED, C.V2_CURVE_EXPLORE_SPEED) if mo.curve_mode else C.V2_STRAIGHT_SPEED
            R = C.V2_CURVE_EXPLORE_RADIUS_CM
            moved_ok = mo.move_cells(C.CELL_LEN_CM, speed, C.V2_STRAIGHT_ACCEL, C.V2_STRAIGHT_SETTLE_MS,
                                     C.V2_CONT_DECEL, self.explore_continue)
            while moved_ok and mo.moving and mo.curve_pending != 0.0 and not mo.aborted:
                if not mo.curve_turn(mo.curve_pending, C.V2_CURVE_EXPLORE_SPEED, R):
                    moved_ok = False
                    break
                moved_ok = mo.move_cells(C.CELL_LEN_CM - R, speed, C.V2_STRAIGHT_ACCEL, C.V2_STRAIGHT_SETTLE_MS,
                                         C.V2_CONT_DECEL, self.explore_continue,
                                         C.V2_CURVE_EXPLORE_SPEED, 0.0, R)
            log.flush()
            if mo.curve_undo_deg != 0.0:
                st.heading = (st.heading + (1 if mo.curve_undo_deg > 0.0 else 3)) % 4
                log("Curve: stopped before the arc, heading put back.")
            if mo.cont_revoked:
                log("Continuous: wall seen late, stopped on that cell.")
                moved_ok = False
        else:
            moved_ok = mo.move_cells(C.CELL_LEN_CM)
        mo.near_wall()
        if mo.front_blocked:
            M.update_front(st.cx, st.cy, st.heading)
            log("Front wall found while moving: added to the map.")
        if mo.aborted:
            self.motors.stop()
            log("Explore stopped (button 1 / HMI STOP).")
            st.click = 0
            tl.send_map_state()
            self.reset_mode_selection()
            return
        if moved_ok:
            st.cx, st.cy = step_cell(st.cx, st.cy, st.heading)
        tl.send_map_state()

        if st.cx * 2 - 1 == st.goal_x2 and st.cy * 2 - 1 == st.goal_y2:
            self.motors.stop()
            M.finalize_unknown()
            log("Reached goal. Finalized unknown walls.")
            st.robot_pose_valid = True
            tl.run_finished()
            log("Maze saved to flash." if M.save_flash() else "Maze save FAILED.")
            if M.build_planned_path(st.goal_x1, st.goal_y1, C.FAST_START_HEADING, st.goal_x2, st.goal_y2):
                st.fast_run_ready = True
                M.print_path_compact(log)
            else:
                log("Cannot build fast path.")
            st.click = 0
            tl.send_map_state()
            tl.send_path()
            self.reset_mode_selection()

    # ================================================================== chạy nhanh (click == 3)
    def execute_planned_path(self):
        mo = self.motion
        tl = self.telem
        t0 = ticks_ms()
        curves = mo.curve_mode
        R = C.V2_CURVE_FAST_RADIUS_CM
        if curves:
            log("FAST RUN (v2): %s, %.0f cm/s, turns CURVE (R %.2f cm, %.0f cm/s)" % (
                st.planned_path, C.V2_FAST_SPEED, R, C.V2_CURVE_FAST_SPEED))
        else:
            log("FAST RUN (v2): %s, %.0f cm/s, turns IN-PLACE" % (st.planned_path, C.V2_FAST_SPEED))
        px = (st.goal_x1 + 1) // 2
        py = (st.goal_y1 + 1) // 2
        ph = C.FAST_START_HEADING
        tl.set_pose(px, py, ph)
        tl.send_map_state()
        straight_cut = False
        segs = fast_split_path(st.planned_path)
        n = len(segs)
        k = 0
        while k < n and not mo.aborted:
            q, f = segs[k]
            if q != 0:
                if mo.moving:
                    # CURVE: đoạn thẳng trước đã kết thúc khi còn chạy, ở điểm đầu cung.
                    if not mo.curve_turn(-90.0 if q == 1 else 90.0, C.V2_CURVE_FAST_SPEED, R):
                        straight_cut = True
                        break
                elif q == 1:
                    mo.turn_by(-90.0)
                elif q == 2:
                    mo.turn_by(180.0 if C.V2_UTURN_LEFT else -180.0)
                else:
                    mo.turn_by(90.0)
            ph = (ph + q) % 4
            if f > 0 and not mo.aborted:
                start_moving = mo.moving
                curve_next = curves and k + 1 < n and segs[k + 1][1] > 0 and segs[k + 1][0] in (1, 3)
                dist = C.CELL_LEN_CM * f - (R if start_moving else 0.0) - (R if curve_next else 0.0)
                ok = True
                if dist > 0.05 or not start_moving or not curve_next:
                    ok = mo.move_cells(dist, C.V2_FAST_SPEED, C.V2_FAST_ACCEL, C.V2_FAST_SETTLE_MS, -1.0, None,
                                       C.V2_CURVE_FAST_SPEED if start_moving else 0.0,
                                       C.V2_CURVE_FAST_SPEED if curve_next else 0.0,
                                       R if start_moving else 0.0)
                # dist ~ 0 giữa hai cung (một ô, R = nửa ô): cung nối thẳng vào cung.
                if not ok:
                    if not mo.aborted:
                        log.flush()
                        log("Fast run: straight did not finish, stopping.")
                    straight_cut = True
                    break
                px, py = step_cell(px, py, ph, f)
                tl.set_pose(px, py, ph)
                tl.send_map_state()
            k += 1
        if mo.moving:                         # Không nên xảy ra (đoạn cuối luôn dừng); vẫn dừng cho chắc.
            self.motors.brake()
            mo.observe_yaw(C.V2_BRAKE_MS)
            mo.moving = False
            self.enc.reset()
        self.motors.stop()
        log.flush()
        st.robot_pose_valid = k >= n and not mo.aborted and not straight_cut
        if st.robot_pose_valid:
            st.cx = px
            st.cy = py
            st.heading = ph
        log("%s, %.2f s" % ("FAST RUN STOPPED (button 1 / HMI)" if mo.aborted else "FAST RUN DONE",
                            ticks_diff(ticks_ms(), t0) / 1000.0))

    # ================================================================== GOTO (goto_target.h)
    def process_remote_commands(self):
        """Lệnh từ HMI: chỉ bắt đầu GOTO khi robot rảnh. STOP đã được trả lời trong telem."""
        tl = self.telem
        while True:
            r = tl.take_command()
            if r is None:
                break
            c, age = r
            cseq, cmd = c[0], c[1]
            if self.goto_have_cmd and cseq == self.goto_cmd_seq:
                continue                          # HMI gửi lại khi robot đang bận.
            if cmd != P.CMD_GOTO:
                continue
            self.goto_have_cmd = True
            self.goto_cmd_seq = cseq
            if st.click != 0 or age > 1000:
                log("HMI goto refused: robot busy.")
                tl.send_ack(cseq, P.CMD_GOTO, P.ACK_BUSY)
                continue
            self.start_goto(c)
            if st.click != 0:
                return
        if st.click == 0:
            tl.remote_stop = False                # STOP lúc rảnh: không có gì để dừng.

    def start_goto(self, c):
        cseq, _, tx, ty, opt = c
        tl = self.telem
        from_start = bool(opt & P.GOTO_FROM_START)
        log("HMI: goto (%d,%d)%s" % (tx, ty, " from the start cell." if from_start else " from here."))
        if not M.cell_in_maze(tx, ty):
            tl.send_ack(cseq, P.CMD_GOTO, P.ACK_BAD_TARGET)
            return
        if not M.any_seen():
            log("Goto refused: no map yet (explore first).")
            tl.send_ack(cseq, P.CMD_GOTO, P.ACK_NO_MAP)
            return
        if not from_start and not st.robot_pose_valid:
            log("Goto refused: robot position unknown. Put it on the start cell and pick 'from start'.")
            tl.send_ack(cseq, P.CMD_GOTO, P.ACK_NO_POSE)
            return
        sx = (st.goal_x1 + 1) // 2 if from_start else st.cx
        sy = (st.goal_y1 + 1) // 2 if from_start else st.cy
        sh = C.FAST_START_HEADING if from_start else st.heading
        if sx == tx and sy == ty:
            tl.send_ack(cseq, P.CMD_GOTO, P.ACK_ALREADY_THERE)
            return
        restored = M.restore_unseen()
        M.flood(2 * tx - 1, 2 * ty - 1)
        d = M.dist_at(sx, sy)
        if d < 0:
            M.finalize_unknown()
            log("Goto refused: no route to that cell.")
            tl.send_ack(cseq, P.CMD_GOTO, P.ACK_UNREACHABLE)
            return
        log("Goto: %d unseen walls back to unknown, route %d cells (if the unknown walls are open)." % (restored, d))

        tl.send_ack(cseq, P.CMD_GOTO, P.ACK_WAIT_HAND)
        st.goto_target_x = tx
        st.goto_target_y = ty
        tl.send_map_state()
        self.begin_selected_mode()
        if self.wait_hand() == 0 or not self.calibrate():
            M.finalize_unknown()
            st.goto_target_x = st.goto_target_y = 0
            log("Goto cancelled.")
            tl.send_map_state()
            tl.send_ack(cseq, P.CMD_GOTO, P.ACK_CANCELLED)
            self.reset_mode_selection()
            return
        st.cx = sx
        st.cy = sy
        st.heading = sh
        self.motion.begin()
        if not from_start:
            self.motion.pending_start_cm = 0.0    # Đứng ở tâm ô, không tựa tường sau.
            log("Goto from a cell centre: no start extra.")
        st.robot_pose_valid = False
        self.goto_steps = 0
        self.goto_start_ms = ticks_ms()
        st.click = st.CLICK_GOTO
        tl.run_started()
        tl.send_map_state()
        tl.send_ack(cseq, P.CMD_GOTO, P.ACK_STARTED)
        gc.collect()

    def goto_finish(self, result):
        tl = self.telem
        self.motors.stop()
        M.finalize_unknown()
        at_cell = result == P.ACK_DONE or result == P.ACK_UNREACHABLE
        st.robot_pose_valid = at_cell
        name = {P.ACK_DONE: "DONE", P.ACK_UNREACHABLE: "NO ROUTE", P.ACK_ABORTED: "STOPPED"}.get(result, "FAILED")
        log("GOTO %s at (%d,%d), %d moves, %.2f s" % (name, st.cx, st.cy, self.goto_steps,
                                                    ticks_diff(ticks_ms(), self.goto_start_ms) / 1000.0))
        if at_cell:
            if M.save_flash():
                st.saved_map_available = True
                log("Maze saved to flash.")
            else:
                log("Maze save FAILED.")
            if M.build_planned_path(st.goal_x1, st.goal_y1, C.FAST_START_HEADING, st.goal_x2, st.goal_y2):
                st.fast_run_ready = True
                M.print_path_compact(log)
            else:
                log("Cannot build fast path.")
        st.click = 0
        st.goto_target_x = st.goto_target_y = 0
        tl.run_finished()
        tl.send_map_state()
        tl.send_path()
        tl.send_ack(self.goto_cmd_seq, P.CMD_GOTO, result)
        self.reset_mode_selection()

    def goto_step(self):
        mo = self.motion
        tl = self.telem
        tx = st.goto_target_x
        ty = st.goto_target_y
        if st.cx == tx and st.cy == ty:
            self.goto_finish(P.ACK_DONE)
            return
        if not M.cell_seen(st.cx, st.cy):
            M.detect_update(self.ir, log, st.cx, st.cy, st.heading)
            M.mark_visited(st.cx, st.cy)
            tl.send_map_state()
        M.flood(2 * tx - 1, 2 * ty - 1)
        if M.dist_at(st.cx, st.cy) < 0:
            self.goto_finish(P.ACK_UNREACHABLE)
            return
        first = M.choose_best(st.cx, st.cy, st.heading)
        nx, ny = step_cell(st.cx, st.cy, first)
        gc.collect()
        if M.cell_seen(nx, ny):
            # Phần nhanh: chỉ qua các ô đã thấy, dừng ở ô cuối (hoặc ở đích). Cùng hướng = một đoạn.
            segs = []
            x, y, h = st.cx, st.cy, st.heading
            while not (x == tx and y == ty) and len(segs) < 64:
                d = M.choose_best(x, y, h)
                x2, y2 = step_cell(x, y, d)
                if not M.cell_seen(x2, y2):
                    break
                if segs and segs[-1][0] == d:
                    segs[-1][1] += 1
                else:
                    segs.append([d, 1])
                x, y, h = x2, y2, d
            for d, cnt in segs:
                st.heading = mo.rotate(st.heading, d)
                ok = mo.move_cells(C.CELL_LEN_CM * cnt, C.V2_FAST_SPEED, C.V2_FAST_ACCEL, C.V2_FAST_SETTLE_MS)
                self.goto_steps += 1
                if mo.aborted:
                    self.goto_finish(P.ACK_ABORTED)
                    return
                if not ok:
                    log("Goto: fast straight did not finish (wall where the map has none?).")
                    self.goto_finish(P.ACK_FAILED)
                    return
                st.cx, st.cy = step_cell(st.cx, st.cy, st.heading, cnt)
                tl.send_map_state()
            return
        # Bước khám phá vào ô chưa thấy (như mode khám phá).
        st.heading = mo.rotate(st.heading, first)
        moved_ok = mo.move_cells(C.CELL_LEN_CM)
        self.goto_steps += 1
        mo.near_wall()
        if mo.front_blocked:
            M.update_front(st.cx, st.cy, st.heading)
            log("Front wall found while moving: added to the map.")
        if mo.aborted:
            self.goto_finish(P.ACK_ABORTED)
            return
        if moved_ok:
            st.cx, st.cy = step_cell(st.cx, st.cy, st.heading)
        tl.send_map_state()

    # ================================================================== mode 3: giữ hướng (mpu_spi.h)
    def yaw_hold_start(self):
        self.exit_armed = self.btn.b1_up()
        self.yh_integral = 0.0
        self.yh_pwm = 0.0
        self.yh_settled = False
        self.t_print = ticks_ms()
        self.motors.stop()

    def yaw_hold_step(self):
        if self.btn.b1_up():
            self.exit_armed = True
        elif self.exit_armed:
            self.motors.stop()
            return False
        g = self.gyro
        dt = g.update()
        err = wrap180(g.yaw_angle)               # mpuYawTarget = 0
        ae = abs(err)
        if self.yh_settled and ae > C.YAW_PID_EXIT_HOLD_DEG:
            self.yh_settled = False
        if self.yh_settled:
            self.yh_integral = 0.0
            self.yh_pwm = 0.0
            self.motors.brake()
        elif ae <= C.YAW_PID_ENTER_HOLD_DEG:
            self.yh_integral = 0.0
            self.yh_pwm = 0.0
            self.motors.brake()
            if abs(g.rate) <= C.YAW_PID_SETTLE_RATE_DPS:
                self.yh_settled = True
        else:
            self.yh_integral = _clamp(self.yh_integral + err * dt, -80.0, 80.0)
            mx = float(C.YAW_PID_MAX_PWM)
            u = _clamp(C.YAW_PID_KP * err + C.YAW_PID_KI * self.yh_integral + C.YAW_PID_KD * g.rate, -mx, mx)
            if abs(u) > 1.0:
                mag = _clamp(abs(u) + C.YAW_PID_MIN_PWM, float(C.YAW_PID_MIN_PWM), mx)
                req = mag if u > 0.0 else -mag
                step = C.YAW_PWM_SLEW_PER_SECOND * dt   # applyYawHoldPWM(): giới hạn tốc độ đổi PWM
                if req > self.yh_pwm + step:
                    self.yh_pwm += step
                elif req < self.yh_pwm - step:
                    self.yh_pwm -= step
                else:
                    self.yh_pwm = req
                self.motors.run(self.yh_pwm, -self.yh_pwm)
            else:
                self.yh_pwm = 0.0
                self.motors.brake()
        if ticks_diff(ticks_ms(), self.t_print) >= 100:
            self.t_print = ticks_ms()
            log("Mode 3 yaw: %.2f" % g.yaw_angle)
        sleep_ms(5)
        return True

    # ================================================================== mode 4: thử con quay (động cơ tắt)
    def _gyro_zero(self):
        g = self.gyro
        g.yaw_angle = 0.0
        g.yaw_total = 0.0
        g.last_rate = 0.0
        g.filt_rate = 0.0
        g.saturations = 0
        self.t_start = ticks_ms()
        self.t_print = self.t_start
        log("Gyro test: zeroed. t, yaw, total, rate, drift, sat")

    def gyro_test_start(self):
        self.motors.stop()
        self.exit_armed = self.btn.b1_up()
        self.latch2 = self.btn.b2_down()
        self.gyro.last_us = ticks_us()
        self._gyro_zero()

    def gyro_test_step(self):
        if self.btn.b1_up():
            self.exit_armed = True
        elif self.exit_armed:
            self.motors.stop()
            return False
        g = self.gyro
        g.update()
        p = self.btn.b2_down()
        if p and not self.latch2:
            self._gyro_zero()
        self.latch2 = p
        now = ticks_ms()
        if ticks_diff(now, self.t_print) >= C.GYRO_TEST_PRINT_MS:
            self.t_print = now
            el = ticks_diff(now, self.t_start) / 1000.0
            drift = g.yaw_total * 60.0 / el if el > 1.0 else 0.0
            log("t=%.1fs yaw=%.2f total=%.2f rate=%.1fdps drift=%.3fdeg/min sat=%d" % (
                el, g.yaw_angle, g.yaw_total, g.rate, drift, g.saturations))
        sleep_ms(2)
        return True

    # ================================================================== mode 8: thử IR (ir_test.h)
    @staticmethod
    def _cm_text(raw):
        cm = ir_distance_cm(raw)
        return " far" if cm < 0 else "%.1f" % cm

    def _print_snap(self, i, s):
        raw, noise, yaw = s
        log("SNAP %d | raw %s | noise %s | cm %s | yaw %.2f" % (
            i, " ".join("%.0f" % v for v in raw), " ".join("%d" % v for v in noise),
            " ".join(self._cm_text(int(v)) for v in raw), yaw))

    def _take_snap(self):
        if len(self.snaps) >= C.IR_SNAPSHOT_MAX:
            log("Snapshot table full; leave mode 8 (button 1) to print it.")
            return
        rd = self.ir.readers
        s = [0] * 5
        lo = [4095] * 5
        hi = [0] * 5
        n = C.IR_SNAPSHOT_SAMPLES
        for _ in range(n):
            for i in range(5):
                v = rd[i]()
                s[i] += v
                if v < lo[i]:
                    lo[i] = v
                if v > hi[i]:
                    hi[i] = v
            self.gyro.update()
            sleep_ms(2)
        snap = ([v / n for v in s], [hi[i] - lo[i] for i in range(5)], self.gyro.yaw_angle)
        self._print_snap(len(self.snaps), snap)
        self.snaps.append(snap)

    def ir_test_start(self):
        self.motors.stop()
        self.exit_armed = self.btn.b1_up()
        self.latch2 = self.btn.b2_down()
        self.snaps = []
        g = self.gyro
        g.yaw_angle = 0.0
        g.yaw_total = 0.0
        g.last_rate = 0.0
        g.filt_rate = 0.0
        g.last_us = ticks_us()
        self.t_print = ticks_ms()
        log("IR test: button 2 = snapshot, button 1 = leave. Yaw is zero now.")
        log("Order: IR_1 left, IR_2 front-left, IR_3 front, IR_4 front-right, IR_5 right")
        log("raw1 raw2 raw3 raw4 raw5 | cm1 cm2 cm3 cm4 cm5 | yaw")

    def ir_test_step(self):
        if self.btn.b1_up():
            self.exit_armed = True
        elif self.exit_armed:
            log("===== IR SNAPSHOTS =====")
            log("n | raw IR_1..IR_5 | noise | cm | yaw")
            for i, s in enumerate(self.snaps):
                self._print_snap(i, s)
            if not self.snaps:
                log("(no snapshots)")
            self.motors.stop()
            return False
        self.gyro.update()
        p = self.btn.b2_down()
        if p and not self.latch2:
            sleep_ms(150)
            self._take_snap()
        self.latch2 = p
        now = ticks_ms()
        if ticks_diff(now, self.t_print) >= C.IR_TEST_PRINT_MS:
            self.t_print = now
            raw = [self.ir.avg(i, 8) for i in range(5)]
            log("%s |%s | yaw %.2f" % (" ".join("%d" % v for v in raw),
                                       "".join(" " + self._cm_text(v) for v in raw), self.gyro.yaw_angle))
        sleep_ms(2)
        return True

    # ================================================================== mode 5 / 6 / 7 / 9 (rút gọn)
    def run_test_move(self, mode, side):
        """Bản C++ có bộ test riêng (straight_test.h, velocity_test.h, turn_test.h, wall_test.h)
        với nhiều biến thể; bản MicroPython chạy cùng phép thử bằng bộ điều khiển v2 và in log MOVE / TURN."""
        mo = self.motion
        mo.begin()
        mo.pending_start_cm = 0.0
        gc.collect()
        if mode == C.MODE_STRAIGHT_TEST:
            log("Mode 5: straight %.1f cm at %.0f cm/s, gyro only." % (C.STRAIGHT_TEST_DIST_CM, C.V2_STRAIGHT_SPEED))
            mo.move_cells(C.STRAIGHT_TEST_DIST_CM, C.V2_STRAIGHT_SPEED, C.V2_STRAIGHT_ACCEL, walls=False)
        elif mode == C.MODE_VELOCITY_TEST:
            log("Mode 6: speed profile %.1f cm, %.0f cm/s, %.0f cm/s2, gyro only." % (
                C.VEL_TEST_DIST_CM, C.VEL_TEST_MAX_SPEED, C.VEL_TEST_ACCEL))
            mo.move_cells(C.VEL_TEST_DIST_CM, C.VEL_TEST_MAX_SPEED, C.VEL_TEST_ACCEL, walls=False)
        elif mode == C.MODE_TURN_TEST:
            a = -C.TURN_TEST_ANGLE_DEG if side > 0 else C.TURN_TEST_ANGLE_DEG
            log("Mode 7: turn in place %.0f deg (%s)." % (a, "right" if side > 0 else "left"))
            mo.turn_by(a)
        else:
            log("Mode 9: corridor %.1f cm at %.0f cm/s, IR centring + gyro." % (C.WALL_TEST_DIST_CM, C.WALL_TEST_MAX_SPEED))
            mo.move_cells(C.WALL_TEST_DIST_CM, C.WALL_TEST_MAX_SPEED, C.WALL_TEST_ACCEL)
        self.motors.stop()
        log.flush()
        if mo.late_ticks:
            log("Control loop: %d late ticks in total since boot." % mo.late_ticks)


def run():
    a = App()
    a.setup()
    while True:
        a.loop_once()
