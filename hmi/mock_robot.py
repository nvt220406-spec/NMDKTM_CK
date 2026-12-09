"""Demo / mock robot: produces the same serial bytes as robot + gateway.

Pure Python (no Qt). main.py calls tick() every TICK_MS and feeds the bytes
into the normal FrameParser, so demo mode tests the whole receive path
(framing, CRC, decode, seq tracking) without any ESP32.

The robot logic mirrors the firmware: read L/F/R walls at each cell
(detect_update_maze), flood fill with unknown walls open, choose the best
direction (straight wins ties), turn, move one cell; at the goal finalize
unknown walls, build plannedPath from the start, then a fast run. After that
it waits ~25 s for HMI commands (goto a picked cell, STOP) like the firmware
in IDLE/DONE (goto_target.h): a hand trigger is faked 1.5 s after WAIT_HAND.
"""
from __future__ import annotations

import math
import random

from floodfill import (DIRS, best_direction, blocked, build_path, compress_path, flood_fill,
                       restore_unseen)
from protocol import (ACK_ALREADY_THERE, ACK_ABORTED, ACK_BAD_TARGET, ACK_BUSY, ACK_CANCELLED,
                      ACK_DONE, ACK_NO_MAP, ACK_NO_POSE, ACK_STARTED, ACK_STOPPED, ACK_UNREACHABLE,
                      ACK_WAIT_HAND, CELLS, CMD_GOTO, CMD_STOP, FLAG_BACK_START, FLAG_FAST_READY,
                      FLAG_POSE_VALID, FLAG_SAVED_MAP, GOTO_FROM_START, M_HUNKNOWN, M_HWALL, M_OPEN,
                      M_VUNKNOWN, M_VWALL, MODE_DONE, MODE_EXPLORE, MODE_FAST_RUN, MODE_GOTO,
                      MODE_IDLE, Command, build_cmd_ack, build_gateway_info, build_log,
                      build_map_state, build_path_chunks, build_telemetry, decode_payload,
                      default_grid, encode_frame)

TICK_MS = 50
EAST = 1
CELL_MM = 250
IDLE_WAIT_S = 25.0       # wait for HMI commands after the fast run, then a new maze


class Stopped(Exception):
    """STOP from the HMI (or button 1) during a move or turn."""

# adc.h table (raw -> cm), used backwards to make raw values from distances.
ADC_RAW = [3800, 2500, 1500, 900, 600, 400, 200]
ADC_CM = [2, 4, 6, 8, 10, 15, 20]


def mm_to_raw(mm: float) -> int:
    cm = mm / 10.0
    if cm <= ADC_CM[0]:
        return ADC_RAW[0]
    for i in range(len(ADC_CM) - 1):
        if cm <= ADC_CM[i + 1]:
            f = (cm - ADC_CM[i]) / (ADC_CM[i + 1] - ADC_CM[i])
            return int(ADC_RAW[i] + f * (ADC_RAW[i + 1] - ADC_RAW[i]))
    return 120


def slot(cx: int, cy: int, h: int) -> tuple[int, int]:
    dr, dc = DIRS[h]
    return 2 * cx - 1 + dr, 2 * cy - 1 + dc


class DemoRobot:
    def __init__(self, seed: int | None = None, corrupt_rate: float = 0.004):
        self.rnd = random.Random(seed)
        self.corrupt_rate = corrupt_rate
        self.t_ms = 0
        self.seq = 0
        self.gw_rx = 0
        self.start = (1, 1)
        self.goal = (8, 8)
        self._out: list[bytes] = []
        self._cmds: list[Command] = []
        self._stop = False
        self._idle = False         # True while waiting for commands (IDLE / DONE)
        self._last_ack: tuple | None = None
        self._handled_seq: int | None = None   # firmware gotoCmdSeq: queued resends are skipped
        self.visited: set = set()
        self.target = None
        self.pose_valid = False
        self.path = ""
        self.mode = MODE_IDLE
        self.known = default_grid()
        self.pose = (self.start[0], self.start[1], EAST)
        self.enc = [0.0, 0.0]
        self._last_d = 0.0
        self._first_move = False
        self.moves = 0
        self._new_maze()
        self._gen = self._script()

    def receive(self, payload: bytes):
        """Command from the HMI (what the gateway would send over ESP-NOW)."""
        try:
            c = decode_payload(payload)
        except ValueError:
            return
        if not isinstance(c, Command):
            return
        if self._last_ack and self._last_ack[0] == c.cmd_seq and self._last_ack[1] == c.cmd:
            self._ack(c.cmd_seq, c.cmd, self._last_ack[2])      # resend: repeat the answer
            return
        if c.cmd == CMD_STOP:
            self._stop = True
            self._ack(c.cmd_seq, CMD_STOP, ACK_STOPPED)
        elif c.cmd == CMD_GOTO:
            self._cmds.append(c)

    # ------------------------------------------------------------------ public
    def tick(self) -> bytes:
        self.t_ms += TICK_MS
        if not self._idle:
            while self._cmds:                                  # firmware: loop() is busy
                c = self._cmds.pop(0)
                if c.cmd_seq == self._handled_seq:
                    continue
                self._handled_seq = c.cmd_seq
                self._log("HMI goto refused: robot busy.\n")
                self._ack(c.cmd_seq, CMD_GOTO, ACK_BUSY)
        next(self._gen)
        frames = bytearray()
        for p in self._out:
            f = bytearray(encode_frame(p))
            if self.rnd.random() < self.corrupt_rate:      # radio noise -> CRC error in the HMI
                f[self.rnd.randrange(3, len(f))] ^= 0x5A
            frames += f
            self.gw_rx += 1
        self._out = []
        if self.t_ms % 1000 < TICK_MS:                     # gateway heartbeat, 1 Hz
            frames += encode_frame(build_gateway_info(1, bytes([0xDE, 0x40, 0x00, 0x00, 0x00, 0x01]),
                                                      1, self.t_ms, self.gw_rx, 0))
        return bytes(frames)

    # ------------------------------------------------------------------ maze
    def _new_maze(self):
        """Random maze with a few loops; start cell open to the EAST only."""
        g = default_grid()
        for i in range(1, 32):
            for j in range(1, 32):
                if g[i][j] == M_HUNKNOWN:
                    g[i][j] = M_HWALL
                elif g[i][j] == M_VUNKNOWN:
                    g[i][j] = M_VWALL
        seen = {self.start}
        stack = [self.start]
        while stack:                                       # recursive backtracker
            x, y = stack[-1]
            nbrs = [(h, x + dr, y + dc) for h, (dr, dc) in enumerate(DIRS)
                    if 1 <= x + dr <= CELLS and 1 <= y + dc <= CELLS and (x + dr, y + dc) not in seen]
            if not nbrs:
                stack.pop()
                continue
            h, nx, ny = self.rnd.choice(nbrs)
            i, j = slot(x, y, h)
            g[i][j] = M_OPEN
            seen.add((nx, ny))
            stack.append((nx, ny))
        for _ in range(40):                                # loops: more than one route
            x, y, h = self.rnd.randint(2, 15), self.rnd.randint(2, 15), self.rnd.randrange(4)
            i, j = slot(x, y, h)
            g[i][j] = M_OPEN
        for h in range(4):                                 # open goal area a bit
            i, j = slot(*self.goal, h)
            if self.rnd.random() < 0.5:
                g[i][j] = M_OPEN
        i, j = slot(1, 1, 2)
        g[i][j] = M_HWALL                                  # start: wall to the SOUTH
        i, j = slot(1, 1, EAST)
        g[i][j] = M_OPEN                                   # ... open to the EAST
        d = flood_fill(g, self.start)
        for x in range(1, CELLS + 1):                      # reconnect anything cut off
            for y in range(1, CELLS + 1):
                if d[x][y] < 0:
                    for h in range(4):
                        dr, dc = DIRS[h]
                        if 1 <= x + dr <= CELLS and 1 <= y + dc <= CELLS and (x + dr, y + dc) != (1, 1):
                            i, j = slot(x, y, h)
                            g[i][j] = M_OPEN
                    d = flood_fill(g, self.start)
        self.true = g

    def _true_wall(self, cx, cy, h) -> bool:
        i, j = slot(cx, cy, h)
        return self.true[i][j] in (M_HWALL, M_VWALL)

    # ------------------------------------------------------------------ packets
    def _emit(self, payload: bytes):
        self._out.append(payload)
        self.seq = (self.seq + 1) & 0xFFFF

    def _ack(self, cmd_seq, cmd, result):
        self._last_ack = (cmd_seq, cmd, result)
        self._emit(build_cmd_ack(self.seq, cmd_seq, cmd, result))

    def _log(self, text: str):
        for k in range(0, len(text), 200):
            self._emit(build_log(self.seq, text[k:k + 200]))

    def _ir(self, cx, cy, h, d_mm=0.0):
        """Fake IR readings at distance d_mm past the centre of (cx, cy) along h."""
        dr, dc = DIRS[h]
        cells_ahead = int((d_mm + 32 + CELL_MM / 2) // CELL_MM)       # side sensors 3.2 cm ahead
        sx, sy = cx + dr * cells_ahead, cy + dc * cells_ahead
        sx, sy = min(max(sx, 1), CELLS), min(max(sy, 1), CELLS)
        n = lambda s: self.rnd.gauss(0, s)
        left = 48 + n(2) if self._true_wall(sx, sy, (h + 3) % 4) else -1
        right = 47 + n(2) if self._true_wall(sx, sy, (h + 1) % 4) else -1
        dx_ = int((d_mm + 60 + CELL_MM / 2) // CELL_MM)
        qx, qy = min(max(cx + dr * dx_, 1), CELLS), min(max(cy + dc * dx_, 1), CELLS)
        fl = 74 + n(4) if self._true_wall(qx, qy, (h + 3) % 4) else -1
        fr = 76 + n(4) if self._true_wall(qx, qy, (h + 1) % 4) else -1
        m, x, y = 0, cx, cy                                            # cells to the next front wall
        while not self._true_wall(x, y, h) and m < 16:
            x, y, m = x + dr, y + dc, m + 1
        nose = CELL_MM / 2 - 6 + CELL_MM * m - d_mm - 65
        front = nose + n(3) if nose < 200 else -1
        mm = [left, fl, front, fr, right]
        raw = [mm_to_raw(v) if v >= 0 else 110 + int(n(15)) for v in mm]
        return tuple(int(round(v)) for v in mm), tuple(max(0, min(4095, r)) for r in raw)

    def _telemetry(self, mode, ir, pwm_l, pwm_r, d_mm, yaw_deg, phase):
        yaw = (yaw_deg + 180) % 360 - 180
        self._emit(build_telemetry(self.seq, mode, self.t_ms, ir[0], ir[1], int(pwm_l), int(pwm_r),
                                   int(d_mm), int(round(yaw * 100)), phase))

    def _map(self, mode, flags=0):
        self.mode = mode
        cx, cy, h = self.pose
        ir_mm, _ = self._ir(cx, cy, h)
        flags |= (FLAG_BACK_START if self._first_move else 0) | (FLAG_POSE_VALID if self.pose_valid else 0)
        if self.path:
            flags |= FLAG_SAVED_MAP | FLAG_FAST_READY
        self._emit(build_map_state(self.seq, cx, cy, h, mode, ir_mm, int(self.enc[0]), int(self.enc[1]),
                                   self.start, self.goal, flags, self.known, self.target, self.visited))

    def _check_stop(self):
        if self._stop:
            self._stop = False
            raise Stopped

    # ------------------------------------------------------------------ motion
    def _yaw_of(self, h):
        return -(h - EAST) * 90.0              # firmware: + = left, start heading = yaw 0

    def _turn(self, mode, diff):
        cx, cy, h = self.pose
        delta = {1: -90.0, 2: 180.0, 3: 90.0}[diff]
        ticks = 9 if diff != 2 else 13
        y0 = self._yaw_of(h)
        s = 1 if delta > 0 else -1
        for k in range(1, ticks + 1):
            self._check_stop()
            f = k / ticks
            rot = 165 * math.sin(math.pi * f) + self.rnd.gauss(0, 4)
            self._telemetry(mode, self._ir(cx, cy, h), -s * rot, s * rot, 0,
                            y0 + delta * (0.5 - 0.5 * math.cos(math.pi * f)), 2)
            yield
        nh = (h + {1: 1, 2: 2, 3: 3}[diff]) % 4
        self.pose = (cx, cy, nh)
        self._log(f"TURN {delta:+.0f}: ok, from err {self.rnd.gauss(0, .3):.2f} to err "
                  f"{self.rnd.gauss(0, .4):.2f} deg, overshoot {abs(self.rnd.gauss(.6, .4)):.2f}, "
                  f"settle {self.rnd.randint(40, 90)} ms\n")

    def _straight(self, mode, cells, fast=False):
        cx, cy, h = self.pose
        ticks = cells * (3 if fast else 6) + 3
        extra = 75.0 if self._first_move else 0.0     # V2_START_EXTRA_CM: start against the back wall
        self._first_move = False
        dist = cells * CELL_MM + extra
        peak = 215 if fast else 150
        for k in range(1, ticks + 1):
            self._check_stop()
            f = k / ticks
            d = dist * (0.5 - 0.5 * math.cos(math.pi * f))
            base = 45 + (peak - 45) * math.sin(math.pi * f)
            corr = self.rnd.gauss(0, 6)
            self.enc[0] += (d - self._last_d) * 6.3
            self.enc[1] += (d - self._last_d) * 6.3
            self._last_d = d
            self._telemetry(mode, self._ir(cx, cy, h, d - extra), base + corr, base - corr, d,
                            self._yaw_of(h) + self.rnd.gauss(0, 0.4), 1)
            yield
        self._last_d = 0.0
        dr, dc = DIRS[h]
        self.pose = (cx + dr * cells, cy + dc * cells, h)
        self.moves += 1
        self._log(f"MOVE {self.moves}: ok, dist {dist / 10 + self.rnd.gauss(0, .1):.1f}/{dist / 10:.1f} cm, "
                  f"offset end {self.rnd.gauss(0, .3):.2f}, pwm max {peak + self.rnd.randint(-8, 8)}\n")

    def _pause(self, seconds):
        for _ in range(int(seconds * 1000 / TICK_MS)):
            yield

    # ------------------------------------------------------------------ script
    def _script(self):
        while True:
            ok = yield from self._explore()
            if ok:
                yield from self._pause(2.0)
                yield from self._fast_run()
            yield from self._wait_commands(IDLE_WAIT_S)
            self._new_maze()

    def _wait_commands(self, seconds):
        """IDLE / DONE: take goto commands (goto_target.h) until `seconds` pass with none."""
        self._idle = True
        left = seconds
        while left > 0:
            if self._cmds:
                c = self._cmds.pop(0)
                if c.cmd_seq == self._handled_seq:
                    continue
                self._handled_seq = c.cmd_seq
                self._idle = False
                yield from self._goto(c)
                self._idle = True
                left = seconds
            else:
                self._stop = False                       # STOP while idle: nothing to stop
                left -= TICK_MS / 1000
                k = round(left * 1000 / TICK_MS)
                if k % 20 == 0:                          # telemIdleHeartbeat(): map 1 s, path 5 s
                    self._map(self.mode if self.mode in (MODE_IDLE, MODE_DONE) else MODE_IDLE)
                if k % 100 == 0 and self.path:
                    for chunk in build_path_chunks(self.seq, self.path, EAST):
                        self._emit(chunk)
            yield
        self._idle = False

    def _sense(self):
        """detect_update_maze(): L / F / R walls of the current cell, cell marked seen."""
        cx, cy, h = self.pose
        parts = []
        for name, rel in (("L", (h + 3) % 4), ("F", h), ("R", (h + 1) % 4)):
            i, j = slot(cx, cy, rel)
            wall = self._true_wall(cx, cy, rel)
            if wall:
                self.known[i][j] = M_HWALL if i % 2 == 0 else M_VWALL
            elif self.known[i][j] in (M_HUNKNOWN, M_VUNKNOWN):
                self.known[i][j] = M_OPEN
            parts.append(f"{name} {'wall' if wall else 'open'}")
        self.visited.add((cx, cy))
        self._log(f"WALLS cell {cx},{cy} h {'NESW'[h]}: {', '.join(parts)}\n")

    def _finalize(self):
        for row in self.known:                               # finalizeUnknownWalls()
            for j, v in enumerate(row):
                if v == M_VUNKNOWN:
                    row[j] = M_VWALL
                elif v == M_HUNKNOWN:
                    row[j] = M_HWALL

    def _explore(self):
        self.known = default_grid()
        self.visited = set()
        self.target = None
        self.path = ""
        self.pose_valid = False
        self.pose = (self.start[0], self.start[1], EAST)
        self.enc = [0.0, 0.0]
        self._last_d = 0.0
        self.moves = 0
        self._first_move = False
        self._log("Selected mode: 1 (explore)\nMaze reset to default.\n")
        self._map(MODE_IDLE)
        yield from self._pause(1.0)
        self._first_move = True
        self._stop = False
        self._map(MODE_EXPLORE)
        try:
            while True:
                cx, cy, h = self.pose
                self._sense()
                self._map(MODE_EXPLORE)
                yield
                dist = flood_fill(self.known, self.goal)
                nh = best_direction(self.known, dist, cx, cy, h)
                if blocked(self.known, cx, cy, nh):
                    self._log("No route to the goal.\n")
                    self._map(MODE_IDLE)
                    return False
                diff = (nh - h) % 4
                if diff:
                    yield from self._turn(MODE_EXPLORE, diff)
                yield from self._straight(MODE_EXPLORE, 1)
                self._map(MODE_EXPLORE)
                if self.pose[:2] == self.goal:
                    break
        except Stopped:
            self._first_move = False
            self._log("Explore stopped (button 1 / HMI STOP).\n")
            self._map(MODE_IDLE)
            return False
        self._finalize()
        self.pose_valid = True
        self.path = build_path(self.known, self.start, EAST, self.goal)
        self._log("Reached goal. Finalized unknown walls.\nMaze saved to flash.\n"
                  f"PATH RAW: {self.path}\nPATH COMPACT: {compress_path(self.path)}\n")
        self._map(MODE_DONE)
        for chunk in build_path_chunks(self.seq, self.path, EAST):
            self._emit(chunk)
        yield
        return True

    def _fast_run(self):
        if not self.path:
            return
        self.pose = (self.start[0], self.start[1], EAST)
        self.pose_valid = False
        self.enc = [0.0, 0.0]
        self._first_move = True
        self._stop = False
        self._log(f"Selected mode: 2 (fast run)\nFAST RUN (v2): {self.path}, 50 cm/s\n")
        self._map(MODE_FAST_RUN)
        t0 = self.t_ms
        i, p = 0, self.path
        try:
            while i < len(p):
                q = 0
                while i < len(p) and p[i] in "LR":
                    q += 1 if p[i] == "R" else -1
                    i += 1
                q %= 4
                if q:
                    yield from self._turn(MODE_FAST_RUN, q)
                n = 0
                while i < len(p) and p[i] == "F":
                    n += 1
                    i += 1
                if n:
                    yield from self._straight(MODE_FAST_RUN, n, fast=True)
                    self._map(MODE_FAST_RUN)
        except Stopped:
            self._first_move = False
            self._log("FAST RUN STOPPED (button 1 / HMI)\n")
            self._map(MODE_DONE)
            return
        self.pose_valid = True
        self._log(f"FAST RUN DONE, {(self.t_ms - t0) / 1000:.2f} s\n")
        self._map(MODE_DONE)
        yield

    # ------------------------------------------------------------------ goto (goto_target.h)
    def _goto(self, c: Command):
        tx, ty = c.target
        from_start = bool(c.options & GOTO_FROM_START)
        idle_mode = self.mode if self.mode in (MODE_IDLE, MODE_DONE) else MODE_IDLE
        self._log(f"HMI: goto ({tx},{ty}) {'from the start cell' if from_start else 'from here'}.\n")
        if not (1 <= tx <= CELLS and 1 <= ty <= CELLS):
            self._ack(c.cmd_seq, CMD_GOTO, ACK_BAD_TARGET)
            return
        if not self.visited:
            self._ack(c.cmd_seq, CMD_GOTO, ACK_NO_MAP)
            return
        if not from_start and not self.pose_valid:
            self._ack(c.cmd_seq, CMD_GOTO, ACK_NO_POSE)
            return
        start = (self.start[0], self.start[1], EAST) if from_start else self.pose
        if start[:2] == (tx, ty):
            self._ack(c.cmd_seq, CMD_GOTO, ACK_ALREADY_THERE)
            return
        self.known = restore_unseen(self.known, self.visited)
        if flood_fill(self.known, (tx, ty))[start[0]][start[1]] < 0:
            self._finalize()
            self._ack(c.cmd_seq, CMD_GOTO, ACK_UNREACHABLE)
            return
        self._ack(c.cmd_seq, CMD_GOTO, ACK_WAIT_HAND)
        self.target = (tx, ty)
        self._map(idle_mode)
        self._log("Waiting: cover IR_4 (front-right) = right, IR_2 (front-left) = left. Button 1 = cancel.\n")
        self._stop = False
        for _ in range(int(1.5 * 1000 / TICK_MS)):              # demo: the "hand" comes after 1.5 s
            if self._stop:
                self._stop = False
                self._finalize()
                self.target = None
                self._log("Hand trigger cancelled (HMI STOP).\n")
                self._map(idle_mode)
                self._ack(c.cmd_seq, CMD_GOTO, ACK_CANCELLED)
                return
            yield
        self.pose = start
        self._first_move = from_start
        self.pose_valid = False
        self.enc = [0.0, 0.0]
        self._map(MODE_GOTO)
        self._ack(c.cmd_seq, CMD_GOTO, ACK_STARTED)
        t0 = self.t_ms
        result = ACK_DONE
        try:
            while self.pose[:2] != (tx, ty):
                cx, cy, h = self.pose
                if (cx, cy) not in self.visited:
                    self._sense()
                    self._map(MODE_GOTO)
                    yield
                dist = flood_fill(self.known, (tx, ty))
                if dist[cx][cy] < 0:
                    result = ACK_UNREACHABLE
                    break
                first = best_direction(self.known, dist, cx, cy, h)
                dr, dc = DIRS[first]
                if (cx + dr, cy + dc) in self.visited:
                    # fast part: seen cells only, one straight per direction
                    segs, x, y, hh = [], cx, cy, h
                    while (x, y) != (tx, ty):
                        d = best_direction(self.known, dist, x, y, hh)
                        x2, y2 = x + DIRS[d][0], y + DIRS[d][1]
                        if (x2, y2) not in self.visited:
                            break
                        if segs and segs[-1][0] == d:
                            segs[-1][1] += 1
                        else:
                            segs.append([d, 1])
                        x, y, hh = x2, y2, d
                    for d, n in segs:
                        diff = (d - self.pose[2]) % 4
                        if diff:
                            yield from self._turn(MODE_GOTO, diff)
                        yield from self._straight(MODE_GOTO, n, fast=True)
                        self._map(MODE_GOTO)
                else:
                    diff = (first - h) % 4
                    if diff:
                        yield from self._turn(MODE_GOTO, diff)
                    yield from self._straight(MODE_GOTO, 1)
                    self._map(MODE_GOTO)
        except Stopped:
            result = ACK_ABORTED
            self._first_move = False
        self._finalize()
        self.pose_valid = result in (ACK_DONE, ACK_UNREACHABLE)
        if self.pose_valid:
            self.path = build_path(self.known, self.start, EAST, self.goal)
        name = {ACK_DONE: "DONE", ACK_UNREACHABLE: "NO ROUTE", ACK_ABORTED: "STOPPED"}[result]
        self._log(f"GOTO {name} at ({self.pose[0]},{self.pose[1]}), {(self.t_ms - t0) / 1000:.2f} s\n")
        self.target = None
        self._map(MODE_DONE)
        if self.path:
            for chunk in build_path_chunks(self.seq, self.path, EAST):
                self._emit(chunk)
        self._ack(c.cmd_seq, CMD_GOTO, result)

if __name__ == "__main__":
    from protocol import FrameParser, decode_payload, MapState, PathChunk

    robot = DemoRobot(seed=3, corrupt_rate=0.0)
    parser = FrameParser()
    kinds: dict[str, int] = {}
    modes = []
    for _ in range(4000):
        for payload in parser.feed(robot.tick()):
            pkt = decode_payload(payload)
            kinds[type(pkt).__name__] = kinds.get(type(pkt).__name__, 0) + 1
            if isinstance(pkt, MapState) and (not modes or modes[-1] != pkt.mode):
                modes.append(pkt.mode)
            if isinstance(pkt, PathChunk):
                print("path:", compress_path(pkt.text))
    print(kinds, "modes:", modes, "crc errors:", parser.crc_errors)
