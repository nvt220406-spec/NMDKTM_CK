# telem.py - ESP-NOW tới gateway (telemetry.h). Giữ nguyên định dạng gói của bản C++.
#
# Bản C++ có một task riêng trên lõi 0 gửi gói. MicroPython chỉ có một luồng, nên:
#   - các hàm send_* chỉ CHÉP gói vào hàng đợi (không chờ radio);
#   - pump(n) gửi tối đa n gói, được gọi ở vòng loop() chính, ở mỗi tick 5 ms của vòng
#     điều khiển (tick()), và trong các vòng chờ (chờ tay, hiệu chuẩn...);
#   - lệnh từ HMI (PacketCommand) được đọc trong pump(); STOP đặt remote_stop ngay và
#     được trả lời ngay, giống callback nhận của bản C++.
# Gói không gửi được (bộ đệm ESP-NOW đầy) thì để lần sau; hàng đợi đầy thì bỏ gói mới.
import struct
import config as C
import state as st
import protocol as P
from compat import ticks_ms, ticks_diff
from hw import ir_distance_cm

BROADCAST = b"\xff\xff\xff\xff\xff\xff"


class Telem:
    def __init__(self, log):
        self.log = log
        self.ready = False
        self.e = None
        self.peer = BROADCAST if C.TELEM_USE_BROADCAST else C.TELEM_GATEWAY_MAC
        self.seq = 0
        self.dropped = 0
        self.log_dropped = 0
        self.queue = []                 # gói map / path / ack, theo thứ tự
        self.sample = None              # gói telemetry mới nhất (ghi đè)
        self.logbuf = bytearray()
        self.log_first_ms = 0
        self.cmds = []                  # (PacketCommand tuple, thời điểm nhận)
        self.remote_stop = False        # STOP từ HMI, các vòng chạy kiểm tra như nút 1
        self.ack = None                 # (cmd_seq, cmd, result) cuối cùng, để gửi lại khi HMI hỏi lại
        self.ack_pending = False
        self.run_done = False           # Mode byte = DONE cho tới lần chạy sau
        self.pose_override = None       # (x, y, h) khi chạy nhanh (cx/cy không đổi)
        self.last_tick_ms = 0
        self.last_idle_map = 0
        self.last_idle_path = 0
        self._map = bytearray(P.MAP_STATE_SIZE)
        self._tel = bytearray(P.TELEMETRY_SIZE)
        self.ir = self.enc = self.maze = self.motion = self.motors = self.gyro = None

    def bind(self, ir, enc, motors, gyro, maze, motion):
        self.ir, self.enc, self.motors, self.gyro, self.maze, self.motion = ir, enc, motors, gyro, maze, motion

    # ------------------------------------------------------------------ khởi động
    def start(self):
        if not C.TELEMETRY_ENABLE:
            self.log("Telemetry disabled (TELEMETRY_ENABLE False).")
            return
        try:
            import network
            import espnow
            sta = network.WLAN(network.STA_IF)
            sta.active(True)
            try:
                sta.disconnect()
            except Exception:
                pass
            sta.config(channel=C.TELEM_WIFI_CHANNEL)
            try:
                sta.config(pm=sta.PM_NONE)          # không ngủ modem: trễ thấp
            except Exception:
                pass
            try:
                sta.config(txpower=C.TELEM_TX_POWER_DBM)
            except Exception:
                pass
            e = espnow.ESPNow()
            e.active(True)
            try:
                e.add_peer(self.peer)
            except OSError:
                pass                                 # đã có
            self.e = e
            self.ready = True
            mac = sta.config("mac")
            self.log("ESP-NOW telemetry on, channel %d, %s, robot MAC %s" % (
                C.TELEM_WIFI_CHANNEL, "broadcast" if C.TELEM_USE_BROADCAST else "unicast",
                ":".join("%02X" % b for b in mac)))
        except Exception as ex:
            self.log("ESP-NOW init FAILED: telemetry off (%s)" % ex)

    # ------------------------------------------------------------------ gửi
    def _radio(self, data):
        """Đóng dấu seq (byte 1-2) rồi gửi. False = bộ đệm radio đầy, thử lại sau.

        ESPNow.send() của MicroPython CHỜ khi bộ đệm ESP-NOW đầy (gateway tắt / ngoài tầm
        thì mỗi gói unicast thử lại nhiều lần), nên trước khi gửi kiểm tra số gói chưa có
        phản hồi (tx_pkts - tx_responses trong stats()) để không bao giờ chặn vòng điều khiển."""
        try:
            s = self.e.stats()
            if s[0] - s[1] >= C.TELEM_MAX_INFLIGHT:
                return False
        except (AttributeError, OSError):
            pass
        data[1] = self.seq & 0xFF
        data[2] = (self.seq >> 8) & 0xFF
        try:
            self.e.send(self.peer, data, False)
        except OSError:
            return False
        self.seq = (self.seq + 1) & 0xFFFF
        return True

    def pump(self, budget=4):
        """Gửi tối đa budget gói; đọc lệnh từ HMI."""
        if not self.ready:
            return
        self.poll_rx()
        while budget > 0:
            budget -= 1
            if self.ack_pending:
                a = self.ack
                pkt = bytearray(struct.pack(P.CMD_ACK_FMT, P.MSG_CMD_ACK, 0, a[0], a[1], a[2]))
                if not self._radio(pkt):
                    return
                self.ack_pending = False
            elif self.queue:
                if not self._radio(self.queue[0]):
                    return
                self.queue.pop(0)
            elif self.sample is not None:
                if not self._radio(self.sample):
                    return
                self.sample = None
            elif self.logbuf:
                n = len(self.logbuf)
                if n > P.LOG_MAX:
                    cut = P.LOG_MAX
                    nl = bytes(self.logbuf[:P.LOG_MAX]).rfind(b"\n")
                    if nl > 0:
                        cut = nl + 1
                elif self.logbuf[-1] == 10 or ticks_diff(ticks_ms(), self.log_first_ms) >= 20:
                    cut = n                          # dòng trọn vẹn, hoặc đã chờ 20 ms
                else:
                    return
                pkt = bytearray(b"\x04\x00\x00") + self.logbuf[:cut]
                if not self._radio(pkt):
                    return
                self.logbuf = self.logbuf[cut:]
                self.log_first_ms = ticks_ms()
            else:
                return

    def log_write(self, text):
        """telemLogWrite(): chép vào bộ đệm, không bao giờ chờ."""
        if not (self.ready and C.TELEM_FORWARD_LOG):
            return
        b = text.encode() if isinstance(text, str) else text
        room = C.TELEM_LOG_RING_BYTES - len(self.logbuf)
        if len(b) > room:
            self.log_dropped += len(b) - room
            b = b[:room]
        if b:
            if not self.logbuf:
                self.log_first_ms = ticks_ms()
            self.logbuf += b

    def _queue(self, pkt):
        if not self.ready:
            return
        if len(self.queue) >= C.TELEM_TX_QUEUE_LEN:
            self.dropped += 1
            return
        self.queue.append(pkt)

    # ------------------------------------------------------------------ gói tin
    def mode_byte(self):
        c = st.click
        if c == 1:
            return P.MODE_EXPLORE
        if c == 3:
            return P.MODE_FAST_RUN
        if c == st.CLICK_GOTO:
            return P.MODE_GOTO
        if c >= 4:
            return P.MODE_TEST
        return P.MODE_DONE if self.run_done else P.MODE_IDLE

    def _ir_mm(self, raw):
        cm = ir_distance_cm(raw)
        return -1 if cm < 0 else int(cm * 10.0 + 0.5)

    def run_started(self):
        self.run_done = False
        self.pose_override = None

    def run_finished(self):
        self.run_done = True

    def set_pose(self, x, y, h):
        self.pose_override = (x, y, h & 3)

    def send_map_state(self):
        """telemSendMapState(): PacketMapState 200 byte."""
        if not self.ready:
            return
        if self.pose_override:
            x, y, h = self.pose_override
        else:
            x, y, h = st.cx, st.cy, st.heading
        ir = self.ir
        mm = [self._ir_mm(ir.raw(i)) for i in range(5)]
        el, er = self.enc.totals()
        flags = ((P.FLAG_FAST_READY if st.fast_run_ready else 0) |
                 (P.FLAG_SAVED_MAP if st.saved_map_available else 0) |
                 (P.FLAG_BACK_START if self.motion.start_pending() else 0) |
                 (P.FLAG_POSE_VALID if st.robot_pose_valid else 0))
        m = self.maze
        struct.pack_into(P.MAP_STATE_FMT, self._map, 0, P.MSG_MAP_STATE, 0, x, y, h, self.mode_byte(),
                         mm[0], mm[1], mm[2], mm[3], mm[4], el, er,
                         (st.goal_x1 + 1) // 2, (st.goal_y1 + 1) // 2,
                         (st.goal_x2 + 1) // 2, (st.goal_y2 + 1) // 2, flags,
                         m.walls, st.goto_target_x, st.goto_target_y, m.visited)
        self._queue(bytearray(self._map))

    def send_path(self):
        """telemSendPath(): plannedPath chia thành các mẩu <= 220 ký tự."""
        if not self.ready:
            return
        path = st.planned_path.encode()
        n = len(path)
        count = max(1, (n + P.PATH_CHUNK - 1) // P.PATH_CHUNK)
        for idx in range(count):
            part = path[idx * P.PATH_CHUNK:(idx + 1) * P.PATH_CHUNK]
            pkt = bytearray(struct.pack(P.PATH_HEADER_FMT, P.MSG_PATH, 0, n, idx, count,
                                        C.FAST_START_HEADING)) + part
            self._queue(pkt)

    def tick(self, phase, pos_cm):
        """telemetryTick(): gọi mỗi tick điều khiển; chỉ làm việc thật mỗi 50 ms. Luôn gửi <= 1 gói."""
        if not self.ready:
            return
        now = ticks_ms()
        if ticks_diff(now, self.last_tick_ms) >= C.TELEMETRY_PERIOD_MS:
            self.last_tick_ms = now
            ir = self.ir
            raw = [ir.raw(i) for i in range(5)]
            mm = [self._ir_mm(r) for r in raw]
            d = int(round(pos_cm * 10.0))
            if d > 32767:
                d = 32767
            elif d < -32768:
                d = -32768
            yaw = self.gyro.yaw_total % 360.0
            if yaw > 180.0:
                yaw -= 360.0
            mt = self.motors
            struct.pack_into(P.TELEMETRY_FMT, self._tel, 0, P.MSG_TELEMETRY, 0, self.mode_byte(),
                             now & 0xFFFFFFFF, mm[0], mm[1], mm[2], mm[3], mm[4],
                             raw[0], raw[1], raw[2], raw[3], raw[4],
                             int(round(mt.pwm_l)), int(round(mt.pwm_r)), d,
                             int(round(yaw * 100.0)), phase)
            self.sample = bytearray(self._tel)
        self.pump(1)

    def idle_heartbeat(self):
        """telemIdleHeartbeat(): robot rảnh thì gửi lại map mỗi 1 s, path mỗi 5 s."""
        if st.click != 0 or not self.ready:
            return
        now = ticks_ms()
        if ticks_diff(now, self.last_idle_map) >= C.TELEM_IDLE_MAP_MS:
            self.last_idle_map = now
            self.send_map_state()
        if ticks_diff(now, self.last_idle_path) >= C.TELEM_IDLE_PATH_MS:
            self.last_idle_path = now
            self.send_path()

    # ------------------------------------------------------------------ lệnh từ HMI
    def send_ack(self, cmd_seq, cmd, result):
        self.ack = (cmd_seq & 0xFFFF, cmd, result)
        self.ack_pending = True

    def poll_rx(self):
        e = self.e
        while e.any():
            mac, msg = e.irecv(0)
            if msg is None:
                return
            if len(msg) != P.COMMAND_SIZE or msg[0] != P.MSG_COMMAND:
                continue
            _, cseq, cmd, tx, ty, opt = struct.unpack(P.COMMAND_FMT, msg)
            a = self.ack
            if a is not None and cseq == a[0] and cmd == a[1]:
                self.ack_pending = True              # HMI gửi lại: câu trả lời bị mất, trả lời lại
                continue
            if cmd == P.CMD_STOP:
                self.remote_stop = True
                self.send_ack(cseq, P.CMD_STOP, P.ACK_STOPPED)
                continue
            if len(self.cmds) < 4:
                self.cmds.append(((cseq, cmd, tx, ty, opt), ticks_ms()))

    def take_command(self):
        """telemTakeCommand(): (lệnh, tuổi ms) hoặc None."""
        if not self.cmds:
            return None
        c, t = self.cmds.pop(0)
        return c, ticks_diff(ticks_ms(), t)
