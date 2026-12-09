"""Chạy firmware MicroPython (micropython/robot + micropython/gateway) trong bộ mô phỏng CPython.

    python3 micropython/tests/run_sim.py [seed] [thư_mục_làm_việc]

Kịch bản (firmware thật, đồng hồ ảo, robot ảo trong mê cung ngẫu nhiên):
  1. chọn mode 1 bằng xoay bánh + nút 1, tay che IR_4  -> khám phá tới đích (IN-PLACE)
  2. đặt lại ở ô xuất phát, mode 2                       -> chạy nhanh
  3. lệnh GOTO từ HMI (qua gateway MicroPython)          -> tới ô chọn
  4. GOTO rồi STOP giữa chừng                            -> ACK_STOPPED + ACK_ABORTED
  5. mê cung khác, nút 2 bật CURVE: khám phá + chạy nhanh bằng cua
Mọi gói robot gửi đi qua Gateway.on_packet() -> khung USB -> hmi/protocol.py FrameParser +
decode_payload(): kiểm tra CRC, kích thước, seq liên tục, bản đồ khớp mê cung thật,
đường chạy nhanh khớp hmi/floodfill.build_path().
"""
from __future__ import annotations

import importlib.util
import io
import os
import sys
import tempfile
import time
import faulthandler

faulthandler.dump_traceback_later(240, exit=True)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim as S  # noqa: E402

sys.path.insert(0, S.HMI_DIR)
import protocol as H  # noqa: E402  (hmi/protocol.py)
from floodfill import build_path  # noqa: E402

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 3
work = sys.argv[2] if len(sys.argv) > 2 else tempfile.mkdtemp(prefix="mp_sim_")
os.makedirs(work, exist_ok=True)
os.chdir(work)
for f in ("maze.bin", "mode.txt"):
    if os.path.exists(f):
        os.remove(f)

sim = S.Sim(seed)
# Tên "protocol" đã là hmi/protocol.py; firmware cũng có protocol.py -> nạp firmware trước.
sys.modules.pop("protocol", None)
while S.HMI_DIR in sys.path:
    sys.path.remove(S.HMI_DIR)
sys.path.insert(0, S.ROBOT_DIR)
import config as C  # noqa: E402
import state as st  # noqa: E402
import maze as M  # noqa: E402
from app import App  # noqa: E402
import protocol as FP  # noqa: E402  (firmware protocol)
assert FP is not H

# Gateway MicroPython (logic thật), nạp theo đường dẫn vì tên tệp là main.py
spec = importlib.util.spec_from_file_location("gateway_main", os.path.join(S.GATEWAY_DIR, "main.py"))
GW = importlib.util.module_from_spec(spec)
spec.loader.exec_module(GW)


class GwESPNow:
    def __init__(self):
        self.sent = []

    def add_peer(self, mac, *a, **k):
        pass

    def send(self, mac, msg, sync=True):
        self.sent.append((mac, bytes(msg)))
        sim.robot_inbox.append((b"\xfc\xe8\xc0\x74\x7f\x38", bytes(msg)))
        return True

    def stats(self):
        return (0, 0, 0, 0, 0)


usb = bytearray()
gw = GW.Gateway(GwESPNow(), usb.extend, b"\xfc\xe8\xc0\x74\x7f\x38", lambda: sim.clock.us // 1000)
parser = H.FrameParser()
decoded = []            # (t_ms, packet)
log_text = []
acks = []
last_map = [None]
path_asm = H.PathAssembler()
last_path = [None]
seq_prev = [None]
seq_gaps = [0]
counts = {}


def pump_gateway():
    while sim.air:
        _, mac, msg = sim.air.pop(0)
        gw.on_packet(mac, msg)
    gw.poll_heartbeat()
    if usb:
        frames = parser.feed(bytes(usb))
        usb.clear()
        for p in frames:
            pk = H.decode_payload(p)        # ValueError nếu sai kích thước
            name = type(pk).__name__
            counts[name] = counts.get(name, 0) + 1
            if name != "GatewayInfo":
                if seq_prev[0] is not None and pk.seq != (seq_prev[0] + 1) & 0xFFFF:
                    seq_gaps[0] += 1
                seq_prev[0] = pk.seq
            if name == "LogText":
                log_text.append(pk.text)
            elif name == "CmdAck":
                acks.append(pk)
            elif name == "MapState":
                last_map[0] = pk
            elif name == "PathChunk":
                r = path_asm.add(pk)
                if r is not None:
                    last_path[0] = r


real_stdout = sys.stdout
usb_log = io.StringIO()


def loop_until(app, cond, max_s, what):
    t_end = sim.clock.us + max_s * 1_000_000
    sim.deadline = t_end + 2_000_000
    sys.stdout = usb_log
    try:
        while not cond():
            app.loop_once()
            pump_gateway()
            if sim.clock.us > t_end:
                raise TimeoutError(what)
    finally:
        sys.stdout = real_stdout
        sim.deadline = 1 << 62


def run_for(app, seconds):
    t_end = sim.clock.us + seconds * 1_000_000
    loop_until(app, lambda: sim.clock.us >= t_end, seconds + 1, "run_for")


def send_cmd(cseq, cmd, target=(0, 0), opt=0):
    gw.on_serial(H.encode_frame(H.build_command(cseq, cmd, target, opt)))


def check(cond, msg):
    print(("  OK   " if cond else "  FAIL ") + msg)
    if not cond:
        check.failed += 1


check.failed = 0


def map_vs_truth(pk, truth):
    """Mọi tường quanh ô đã thăm trong bản đồ HMI phải khớp mê cung thật."""
    bad = []
    for (x, y) in sorted(pk.visited or ()):
        mx, my = 2 * x - 1, 2 * y - 1
        for i, j in ((mx - 1, my), (mx + 1, my), (mx, my - 1), (mx, my + 1)):
            known = pk.grid[i][j] in (2, 3)
            if known != (truth[i][j] in (2, 3)):
                bad.append((x, y, i, j))
    return bad


def logs():
    return "".join(log_text)


def section(t):
    print("\n=== " + t + " ===")


t_wall0 = time.time()
sys.stdout = usb_log
app = App()
app.setup()
sys.stdout = real_stdout
pump_gateway()
mo = app.motion

# ------------------------------------------------------------------ 1. khám phá IN-PLACE
section("1. Explore (IN-PLACE turns), seed %d" % seed)
run_for(app, 0.3)
sim.turn_wheels(C.MODE_ENCODER_COUNTS_PER_STEP * 3 // 2)       # bánh xoay 1 nấc -> mode 1
run_for(app, 1.0)
check(app.selected == C.MODE_EXPLORE, "wheel turn selects mode 1 (got %d)" % app.selected)
sim.press(16, 100)
sim.hand_on(3, 900)
loop_until(app, lambda: st.click == 1, 10, "explore start")
t0 = sim.clock.us
loop_until(app, lambda: st.click == 0, 900, "explore end")
t_explore = (sim.clock.us - t0) / 1e6
run_for(app, 1.5)
L = logs()
check("Reached goal. Finalized unknown walls." in L, "reached the goal in %.1f s (virtual)" % t_explore)
check(sim.pose_cell() == (8, 8), "robot physically on (8,8): %s" % (sim.pose_cell(),))
check(not sim.collisions, "no collisions %s" % sim.collisions[:3])
check(st.fast_run_ready and os.path.exists("maze.bin"), "fast path built, map saved")
pk = last_map[0]
check(pk is not None and pk.mode == H.MODE_DONE, "HMI MapState mode DONE")
bad = map_vs_truth(pk, sim.truth)
check(not bad, "%d visited cells, map walls match the real maze (%d wrong)" % (len(pk.visited), len(bad)))
check(last_path[0] == st.planned_path, "HMI PacketPath == firmware plannedPath (%d chars)" % len(st.planned_path))
check(build_path(pk.grid, (1, 1), 1, (8, 8)) == st.planned_path, "hmi/floodfill.build_path() on the HMI map gives the same path")
cont = L.count("CONT ")
print("  info: MOVE lines %d, CONT lines %d, late ticks %d" % (L.count("MOVE "), cont, mo.late_ticks))

# ------------------------------------------------------------------ 2. chạy nhanh
section("2. Fast run (IN-PLACE)")
sim.place(1, 1, 1, from_back_wall=True)
sim.collisions.clear()
sim.turn_wheels(C.MODE_ENCODER_COUNTS_PER_STEP * 3 // 2)       # mode 1 -> 2
run_for(app, 1.0)
check(app.selected == C.MODE_FAST_RUN, "mode 2 selected")
sim.press(16, 100)
sim.hand_on(1, 900)                                    # tay che IR_2 lần này
loop_until(app, lambda: st.click == 3, 10, "fast start")
t0 = sim.clock.us
loop_until(app, lambda: st.click == 0, 300, "fast end")
t_fast = (sim.clock.us - t0) / 1e6
run_for(app, 1.5)
L = logs()
check("FAST RUN DONE" in L, "fast run done in %.1f s (virtual)" % t_fast)
check(sim.pose_cell() == (8, 8), "robot physically on (8,8): %s" % (sim.pose_cell(),))
check(not sim.collisions, "no collisions %s" % sim.collisions[:3])
check(last_map[0].flags & H.FLAG_POSE_VALID, "pose valid after fast run")

# ------------------------------------------------------------------ 3. GOTO từ HMI
section("3. GOTO from the HMI")
seen = sorted(last_map[0].visited)
target = max(seen, key=lambda c: abs(c[0] - 8) + abs(c[1] - 8))      # ô đã thấy xa nhất
n_ack = len(acks)
send_cmd(101, H.CMD_GOTO, target, 0)
sim.hand_on(3, 800)              # firmware chờ tay ngay trong loop(): hẹn trước thời điểm đưa tay
loop_until(app, lambda: any(a.result in H.ACK_FINAL for a in acks[n_ack:]), 300, "goto end")
run_for(app, 1.0)
res = [a.result for a in acks[n_ack:]]
check(res[:2] == [H.ACK_WAIT_HAND, H.ACK_STARTED] and res[-1] == H.ACK_DONE, "acks %s" % res)
check(sim.pose_cell() == target, "robot physically on target %s: %s" % (target, sim.pose_cell()))
check(not sim.collisions, "no collisions %s" % sim.collisions[:3])
send_cmd(101, H.CMD_GOTO, target, 0)                    # gửi lại: robot trả lời lại ACK cũ
run_for(app, 0.5)
check(acks[-1].cmd_seq == 101 and acks[-1].result == H.ACK_DONE, "resent command -> same ACK again")

# ------------------------------------------------------------------ 4. GOTO + STOP
section("4. GOTO then STOP")
n_ack = len(acks)
send_cmd(102, H.CMD_GOTO, (8, 8), 0)
sim.hand_on(3, 800)
# STOP ~1.2 s sau khi bắt đầu chạy (tay 0.3 s + nhả 0.15 s + chờ 0.5 s + hiệu chuẩn 3 s), giữa một đoạn chạy
sim.at(sim.clock.us + 6_200_000, lambda: send_cmd(103, H.CMD_STOP))
loop_until(app, lambda: any(a.result in H.ACK_FINAL for a in acks[n_ack:] if a.cmd == H.CMD_GOTO), 10, "abort")
run_for(app, 1.0)
res = [(a.cmd, a.result) for a in acks[n_ack:]]
check((H.CMD_STOP, H.ACK_STOPPED) in res and (H.CMD_GOTO, H.ACK_ABORTED) in res, "acks %s" % res)
check(abs(sim.vl) < 0.5 and abs(sim.vr) < 0.5 and st.click == 0, "robot stopped, idle")
check(not sim.collisions, "no collisions %s" % sim.collisions[:3])

# ------------------------------------------------------------------ giao thức
section("Protocol (robot -> MicroPython gateway -> HMI parser)")
check(parser.crc_errors == 0 and parser.bad_len == 0, "frames %d, CRC errors %d" % (parser.frames, parser.crc_errors))
check(seq_gaps[0] == 0, "shared seq continuous (gaps %d)" % seq_gaps[0])
print("  info: packets", counts, "telem dropped", app.telem.dropped, "log dropped", app.telem.log_dropped)
check("(log:" not in logs() and app.telem.log_dropped == 0, "no log bytes dropped")

# ------------------------------------------------------------------ 5. CURVE trên mê cung khác
section("5. CURVE explore + fast run (new maze, seed %d)" % (seed + 10))
sim2_truth = S.Sim._make_maze(sim, seed + 10)
sim.truth = sim2_truth
sim._build_boxes()
sim.place(1, 1, 1, from_back_wall=True)
sim.collisions.clear()
os.remove("maze.bin")
sim.turn_wheels(-C.MODE_ENCODER_COUNTS_PER_STEP * 3 // 2)      # mode 2 -> 1
run_for(app, 1.0)
check(app.selected == C.MODE_EXPLORE, "mode 1 selected")
sim.press(16, 100)
sim.press(17, 500)                                     # nút 2 lúc chờ tay: IN-PLACE -> CURVE
sim.hand_on(3, 1200)
loop_until(app, lambda: st.click == 1, 10, "curve explore start")
check(mo.curve_mode, "button 2 switched to CURVE")
t0 = sim.clock.us
n_log = len(log_text)
loop_until(app, lambda: st.click == 0, 900, "curve explore end")
t_explore2 = (sim.clock.us - t0) / 1e6
run_for(app, 1.5)
L2 = "".join(log_text[n_log:])
check("Reached goal." in L2, "reached the goal in %.1f s (virtual), %d curves" % (t_explore2, L2.count("CURVE ")))
check(sim.pose_cell() == (8, 8), "robot physically on (8,8): %s" % (sim.pose_cell(),))
check(not sim.collisions, "no collisions %s" % sim.collisions[:3])
bad = map_vs_truth(last_map[0], sim.truth)
check(not bad, "%d visited cells, map matches the real maze (%d wrong)" % (len(last_map[0].visited), len(bad)))

sim.place(1, 1, 1, from_back_wall=True)
sim.turn_wheels(C.MODE_ENCODER_COUNTS_PER_STEP * 3 // 2)
run_for(app, 1.0)
sim.press(16, 100)
sim.hand_on(3, 900)
loop_until(app, lambda: st.click == 3, 10, "curve fast start")
t0 = sim.clock.us
n_log = len(log_text)
loop_until(app, lambda: st.click == 0, 300, "curve fast end")
t_fast2 = (sim.clock.us - t0) / 1e6
run_for(app, 1.5)
L3 = "".join(log_text[n_log:])
check("FAST RUN DONE" in L3, "curve fast run done in %.1f s (virtual), %d curves" % (t_fast2, L3.count("CURVE ")))
check(sim.pose_cell() == (8, 8), "robot physically on (8,8): %s" % (sim.pose_cell(),))
check(not sim.collisions, "no collisions %s" % sim.collisions[:3])

with open("robot_log.txt", "w") as f:
    f.write(logs())
with open("robot_usb.txt", "w") as f:
    f.write(usb_log.getvalue())
print("\nLogs: %s/robot_log.txt (via HMI parser), robot_usb.txt (USB)" % work)
print("Wall time %.0f s. %s" % (time.time() - t_wall0, "ALL PASSED" if check.failed == 0 else "%d FAILED" % check.failed))
sys.exit(1 if check.failed else 0)
