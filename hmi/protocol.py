"""Binary protocol robot <-> ESP-NOW <-> gateway <-> USB <-> PC.

Mirror of Mouse_MAKER_2026/telemetry_protocol.h (C++ packed structs, little-endian).
Pure Python (no Qt), so it can be tested on its own:  python protocol.py

Serial frame, both directions (the HMI sends PacketCommand the same way):
    [0xAA][0x55][LEN][PAYLOAD (LEN = 1..250)][CRC8]
    CRC8 = CRC-8/ATM (poly 0x07, init 0x00) over LEN + PAYLOAD.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

SYNC = b"\xAA\x55"
MAX_PAYLOAD = 250

MSG_MAP_STATE = 0x01
MSG_PATH = 0x02
MSG_TELEMETRY = 0x03
MSG_LOG = 0x04
MSG_CMD_ACK = 0x05
MSG_GATEWAY = 0x10
MSG_COMMAND = 0x20      # HMI -> robot

MAZE_DIM = 33          # maze[33][33]
CELLS = 16             # 16 x 16 logical cells, numbered 1..16
WALL_BYTES = 136       # 544 walls * 2 bits
PATH_CHUNK = 220
LOG_MAX = 240

MODE_IDLE, MODE_EXPLORE, MODE_DONE, MODE_FAST_RUN, MODE_TEST, MODE_GOTO = range(6)
MODE_NAMES = {
    MODE_IDLE: "IDLE",
    MODE_EXPLORE: "EXPLORE",
    MODE_DONE: "DONE",
    MODE_FAST_RUN: "FAST RUN",
    MODE_TEST: "TEST",
    MODE_GOTO: "GOTO",
}
RUN_MODES = (MODE_EXPLORE, MODE_FAST_RUN, MODE_GOTO)
PHASE_NAMES = {0: "idle", 1: "straight", 2: "turn"}
HEADING_NAMES = "NESW"   # NORTH=0, EAST=1, SOUTH=2, WEST=3

FLAG_FAST_READY = 0x01
FLAG_SAVED_MAP = 0x02
FLAG_BACK_START = 0x04   # next straight starts against the back wall (+7.5 cm)
FLAG_POSE_VALID = 0x08   # cx, cy, heading is where the robot stands (goto "from here" allowed)

# Commands (PacketCommand.cmd) and answers (PacketCmdAck.result)
CMD_GOTO, CMD_STOP = 1, 2
GOTO_FROM_START = 0x01
(ACK_WAIT_HAND, ACK_STARTED, ACK_DONE, ACK_CANCELLED, ACK_ABORTED, ACK_UNREACHABLE, ACK_BUSY,
 ACK_BAD_TARGET, ACK_NO_POSE, ACK_NO_MAP, ACK_ALREADY_THERE, ACK_STOPPED, ACK_FAILED) = range(13)
ACK_FINAL = (ACK_DONE, ACK_CANCELLED, ACK_ABORTED, ACK_UNREACHABLE, ACK_BUSY, ACK_BAD_TARGET,
             ACK_NO_POSE, ACK_NO_MAP, ACK_ALREADY_THERE, ACK_FAILED)
VISITED_BYTES = 32

WALL_OPEN, WALL_KNOWN, WALL_UNKNOWN = 0, 1, 2

# maze[][] values (firmware)
M_OPEN, M_POST, M_VWALL, M_HWALL, M_VUNKNOWN, M_HUNKNOWN = 0, 1, 2, 3, 4, 5

# ---- struct layouts (sizes asserted against the C++ static_asserts) ----
# PacketMapState: type, seq, cx, cy, heading, mode, ir_mm[5], enc_l, enc_r,
#                 start_cx, start_cy, goal_cx, goal_cy, flags, walls[136],
#                 target_cx, target_cy, visited[32]
MAP_STATE = struct.Struct("<BHBBBB5hiiBBBBB136sBB32s")
MAP_STATE_V1 = struct.Struct("<BHBBBB5hiiBBBBB136s")   # firmware before goto (no target / visited)
# PacketPath header: type, seq, path_len, chunk_idx, chunk_count, start_heading (+ chunk text)
PATH_HEADER = struct.Struct("<BHHBBB")
# PacketTelemetry: type, seq, mode, t_ms, ir_mm[5], ir_raw[5], pwm_l, pwm_r, d_mm, yaw_cdeg, phase
TELEMETRY = struct.Struct("<BHBI5h5HhhhhB")
# PacketLog header: type, seq (+ text)
LOG_HEADER = struct.Struct("<BH")
# PacketGatewayInfo: type, status, mac[6], channel, uptime_ms, rx_ok, rx_dropped
GATEWAY = struct.Struct("<BB6sBIII")
# PacketCmdAck: type, seq, cmd_seq, cmd, result
CMD_ACK = struct.Struct("<BHHBB")
# PacketCommand: type, cmd_seq, cmd, target_cx, target_cy, options
COMMAND = struct.Struct("<BHBBBB")

assert MAP_STATE.size == 200
assert MAP_STATE_V1.size == 166
assert CMD_ACK.size == 7
assert COMMAND.size == 7
assert PATH_HEADER.size == 8
assert TELEMETRY.size == 37
assert LOG_HEADER.size == 3
assert GATEWAY.size == 21


# --------------------------------------------------------------------------- CRC
def _make_crc_table() -> list[int]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return table


_CRC_TABLE = _make_crc_table()


def crc8(data: bytes | bytearray | memoryview, crc: int = 0) -> int:
    for b in data:
        crc = _CRC_TABLE[crc ^ b]
    return crc


def encode_frame(payload: bytes) -> bytes:
    """Gateway-side framing (used by the demo robot and the tests)."""
    if not 1 <= len(payload) <= MAX_PAYLOAD:
        raise ValueError(f"payload length {len(payload)} out of range")
    ln = bytes([len(payload)])
    return SYNC + ln + payload + bytes([crc8(payload, crc8(ln))])


# --------------------------------------------------------------------------- maze grid
def default_grid() -> list[list[int]]:
    """Same as maze_default[][] in maze_1.h: border walls known, inner walls unknown."""
    g = [[M_OPEN] * MAZE_DIM for _ in range(MAZE_DIM)]
    for i in range(MAZE_DIM):
        for j in range(MAZE_DIM):
            if i % 2 == 0 and j % 2 == 0:
                g[i][j] = M_POST
            elif i % 2 == 0:            # horizontal wall slot
                g[i][j] = M_HWALL if i in (0, MAZE_DIM - 1) else M_HUNKNOWN
            elif j % 2 == 0:            # vertical wall slot
                g[i][j] = M_VWALL if j in (0, MAZE_DIM - 1) else M_VUNKNOWN
    return g


def _wall_slots():
    """(i, j, horizontal) for k = 0..543 in the firmware packing order."""
    for r in range(17):
        for c in range(16):
            yield 2 * r, 2 * c + 1, True
    for r in range(16):
        for c in range(17):
            yield 2 * r + 1, 2 * c, False


_WALL_SLOTS = list(_wall_slots())
assert len(_WALL_SLOTS) == 544


def pack_walls(grid: list[list[int]]) -> bytes:
    out = bytearray(WALL_BYTES)
    for k, (i, j, _h) in enumerate(_WALL_SLOTS):
        v = grid[i][j]
        code = WALL_OPEN if v == M_OPEN else WALL_UNKNOWN if v in (M_VUNKNOWN, M_HUNKNOWN) else WALL_KNOWN
        out[k >> 2] |= code << ((k & 3) * 2)
    return bytes(out)


def unpack_walls(walls: bytes) -> list[list[int]]:
    """136 bytes -> 33x33 grid with the firmware maze[][] values (0..5)."""
    g = [[M_OPEN] * MAZE_DIM for _ in range(MAZE_DIM)]
    for i in range(0, MAZE_DIM, 2):
        for j in range(0, MAZE_DIM, 2):
            g[i][j] = M_POST
    for k, (i, j, horizontal) in enumerate(_WALL_SLOTS):
        code = (walls[k >> 2] >> ((k & 3) * 2)) & 0x3
        if code == WALL_KNOWN:
            g[i][j] = M_HWALL if horizontal else M_VWALL
        elif code == WALL_UNKNOWN:
            g[i][j] = M_HUNKNOWN if horizontal else M_VUNKNOWN
    return g


def pack_visited(cells) -> bytes:
    out = bytearray(VISITED_BYTES)
    for cx, cy in cells:
        i = (cx - 1) * CELLS + (cy - 1)
        out[i >> 3] |= 1 << (i & 7)
    return bytes(out)


def unpack_visited(data: bytes) -> frozenset:
    return frozenset((i // CELLS + 1, i % CELLS + 1) for i in range(CELLS * CELLS)
                     if (data[i >> 3] >> (i & 7)) & 1)


ALL_CELLS = frozenset((x, y) for x in range(1, CELLS + 1) for y in range(1, CELLS + 1))


# --------------------------------------------------------------------------- packets
@dataclass
class MapState:
    seq: int
    cx: int
    cy: int
    heading: int
    mode: int
    ir_mm: tuple
    enc_l: int
    enc_r: int
    start: tuple          # (cx, cy) logical
    goal: tuple           # (cx, cy) logical
    flags: int
    grid: list = field(repr=False)
    target: tuple | None = None          # goto target cell, None = none
    visited: frozenset | None = field(default=None, repr=False)   # None: old firmware


@dataclass
class PathChunk:
    seq: int
    path_len: int
    chunk_idx: int
    chunk_count: int
    start_heading: int
    text: str


@dataclass
class Telemetry:
    seq: int
    mode: int
    t_ms: int
    ir_mm: tuple
    ir_raw: tuple
    pwm_l: int
    pwm_r: int
    d_mm: int
    yaw_cdeg: int
    phase: int


@dataclass
class LogText:
    seq: int
    text: str


@dataclass
class CmdAck:
    seq: int
    cmd_seq: int
    cmd: int
    result: int


@dataclass
class Command:
    cmd_seq: int
    cmd: int
    target: tuple
    options: int


@dataclass
class GatewayInfo:
    status: int
    mac: str
    channel: int
    uptime_ms: int
    rx_ok: int
    rx_dropped: int


def decode_payload(p: bytes):
    """Payload bytes -> packet dataclass. Raises ValueError on a bad packet."""
    if not p:
        raise ValueError("empty payload")
    t = p[0]
    if t == MSG_MAP_STATE:
        if len(p) == MAP_STATE_V1.size:
            (_, seq, cx, cy, hd, mode, i1, i2, i3, i4, i5, el, er,
             scx, scy, gcx, gcy, flags, walls) = MAP_STATE_V1.unpack(p)
            return MapState(seq, cx, cy, hd & 3, mode, (i1, i2, i3, i4, i5), el, er,
                            (scx, scy), (gcx, gcy), flags, unpack_walls(walls))
        if len(p) != MAP_STATE.size:
            raise ValueError(f"MapState length {len(p)}")
        (_, seq, cx, cy, hd, mode, i1, i2, i3, i4, i5, el, er,
         scx, scy, gcx, gcy, flags, walls, tcx, tcy, vis) = MAP_STATE.unpack(p)
        return MapState(seq, cx, cy, hd & 3, mode, (i1, i2, i3, i4, i5), el, er,
                        (scx, scy), (gcx, gcy), flags, unpack_walls(walls),
                        (tcx, tcy) if tcx and tcy else None, unpack_visited(vis))
    if t == MSG_CMD_ACK:
        if len(p) != CMD_ACK.size:
            raise ValueError(f"CmdAck length {len(p)}")
        _, seq, cseq, cmd, res = CMD_ACK.unpack(p)
        return CmdAck(seq, cseq, cmd, res)
    if t == MSG_COMMAND:
        if len(p) != COMMAND.size:
            raise ValueError(f"Command length {len(p)}")
        _, cseq, cmd, tcx, tcy, opt = COMMAND.unpack(p)
        return Command(cseq, cmd, (tcx, tcy), opt)
    if t == MSG_PATH:
        if len(p) < PATH_HEADER.size:
            raise ValueError("Path too short")
        _, seq, plen, idx, cnt, sh = PATH_HEADER.unpack_from(p)
        text = p[PATH_HEADER.size:].decode("ascii", errors="replace")
        return PathChunk(seq, plen, idx, cnt, sh & 3, text)
    if t == MSG_TELEMETRY:
        if len(p) != TELEMETRY.size:
            raise ValueError(f"Telemetry length {len(p)}")
        v = TELEMETRY.unpack(p)
        return Telemetry(v[1], v[2], v[3], tuple(v[4:9]), tuple(v[9:14]),
                         v[14], v[15], v[16], v[17], v[18])
    if t == MSG_LOG:
        if len(p) < LOG_HEADER.size:
            raise ValueError("Log too short")
        _, seq = LOG_HEADER.unpack_from(p)
        return LogText(seq, p[LOG_HEADER.size:].decode("utf-8", errors="replace"))
    if t == MSG_GATEWAY:
        if len(p) != GATEWAY.size:
            raise ValueError(f"GatewayInfo length {len(p)}")
        _, st, mac, ch, up, ok, drop = GATEWAY.unpack(p)
        return GatewayInfo(st, ":".join(f"{b:02X}" for b in mac), ch, up, ok, drop)
    raise ValueError(f"unknown msg_type 0x{t:02X}")


# ---- builders (demo robot + tests); seq is filled in like the robot's sender task
def build_map_state(seq, cx, cy, heading, mode, ir_mm, enc_l, enc_r, start, goal, flags, grid,
                    target=None, visited=()) -> bytes:
    tcx, tcy = target if target else (0, 0)
    return MAP_STATE.pack(MSG_MAP_STATE, seq & 0xFFFF, cx, cy, heading, mode, *ir_mm,
                          enc_l, enc_r, start[0], start[1], goal[0], goal[1], flags,
                          pack_walls(grid), tcx, tcy, pack_visited(visited))


def build_cmd_ack(seq, cmd_seq, cmd, result) -> bytes:
    return CMD_ACK.pack(MSG_CMD_ACK, seq & 0xFFFF, cmd_seq & 0xFFFF, cmd, result)


def build_command(cmd_seq, cmd, target=(0, 0), options=0) -> bytes:
    """HMI -> robot payload (frame it with encode_frame before writing to the gateway)."""
    return COMMAND.pack(MSG_COMMAND, cmd_seq & 0xFFFF, cmd, target[0], target[1], options)


def build_path_chunks(seq, path: str, start_heading: int) -> list[bytes]:
    data = path.encode("ascii")
    count = max(1, (len(data) + PATH_CHUNK - 1) // PATH_CHUNK)
    out = []
    for idx in range(count):
        part = data[idx * PATH_CHUNK:(idx + 1) * PATH_CHUNK]
        out.append(PATH_HEADER.pack(MSG_PATH, (seq + idx) & 0xFFFF, len(data), idx, count,
                                    start_heading) + part)
    return out


def build_telemetry(seq, mode, t_ms, ir_mm, ir_raw, pwm_l, pwm_r, d_mm, yaw_cdeg, phase) -> bytes:
    return TELEMETRY.pack(MSG_TELEMETRY, seq & 0xFFFF, mode, t_ms & 0xFFFFFFFF, *ir_mm, *ir_raw,
                          pwm_l, pwm_r, d_mm, yaw_cdeg, phase)


def build_log(seq, text: str) -> bytes:
    return LOG_HEADER.pack(MSG_LOG, seq & 0xFFFF) + text.encode("utf-8")[:LOG_MAX]


def build_gateway_info(status, mac: bytes, channel, uptime_ms, rx_ok, rx_dropped) -> bytes:
    return GATEWAY.pack(MSG_GATEWAY, status, mac, channel, uptime_ms & 0xFFFFFFFF,
                        rx_ok & 0xFFFFFFFF, rx_dropped & 0xFFFFFFFF)


# --------------------------------------------------------------------------- stream parser
class FrameParser:
    """Byte stream -> payloads. Finds 0xAA 0x55, checks LEN and CRC8, resyncs on errors."""

    MAX_BUFFER = 8192

    def __init__(self):
        self.buf = bytearray()
        self.frames = 0
        self.crc_errors = 0
        self.bad_len = 0
        self.skipped_bytes = 0

    def reset(self):
        self.buf.clear()

    def feed(self, data: bytes) -> list[bytes]:
        buf = self.buf
        buf += data
        out: list[bytes] = []
        while True:
            idx = buf.find(SYNC)
            if idx < 0:
                # Keep a trailing 0xAA: it may be the first half of the next header.
                keep = 1 if buf and buf[-1] == 0xAA else 0
                self.skipped_bytes += len(buf) - keep
                del buf[:len(buf) - keep]
                break
            if idx:
                self.skipped_bytes += idx
                del buf[:idx]
            if len(buf) < 3:
                break
            ln = buf[2]
            if ln == 0 or ln > MAX_PAYLOAD:
                self.bad_len += 1
                del buf[:1]          # not a real header: look for the next one
                continue
            total = 3 + ln + 1
            if len(buf) < total:
                break
            if crc8(memoryview(buf)[2:3 + ln]) == buf[3 + ln]:
                out.append(bytes(buf[3:3 + ln]))
                self.frames += 1
                del buf[:total]
            else:
                self.crc_errors += 1
                del buf[:1]          # resync: the real frame may start inside this one
        if len(buf) > self.MAX_BUFFER:   # garbage with no header for a long time
            self.skipped_bytes += len(buf) - 1
            del buf[:-1]
        return out


class PathAssembler:
    """Joins PacketPath chunks (1 or 2) into the full plannedPath string."""

    def __init__(self):
        self._parts: dict[int, str] = {}
        self._len = -1
        self._count = 0

    def add(self, c: PathChunk) -> str | None:
        if c.path_len != self._len or c.chunk_count != self._count or c.chunk_idx == 0:
            self._parts = {}
            self._len, self._count = c.path_len, c.chunk_count
        self._parts[c.chunk_idx] = c.text
        if len(self._parts) == self._count:
            text = "".join(self._parts[i] for i in range(self._count))
            self._parts = {}
            if len(text) == self._len:
                return text
        return None


# --------------------------------------------------------------------------- self test
if __name__ == "__main__":
    import random

    g = default_grid()
    rnd = random.Random(1)
    for i in range(1, MAZE_DIM - 1):
        for j in range(1, MAZE_DIM - 1):
            if (i + j) % 2 == 1:
                g[i][j] = rnd.choice([0, 2, 4]) if i % 2 else rnd.choice([0, 3, 5])
    assert unpack_walls(pack_walls(g)) == g, "wall round trip"

    payloads = [
        build_map_state(7, 3, 4, 1, MODE_EXPLORE, (50, 80, -1, 75, 48), -1234, 5678, (1, 1), (8, 8), 3, g),
        *build_path_chunks(8, "F" * 150 + "RFL" * 30, 1),
        build_telemetry(10, MODE_FAST_RUN, 123456, (40, 60, 100, 60, 40), (900, 700, 300, 690, 880),
                        -120, 200, 1234, -9000, 1),
        build_log(11, "MOVE 1: ok, dist 25.0/25.0 cm\n"),
        build_gateway_info(1, bytes([0x24, 0x6F, 0x28, 1, 2, 3]), 1, 5000, 99, 0),
        build_map_state(12, 2, 4, 0, MODE_GOTO, (1, 2, 3, 4, 5), 0, 0, (1, 1), (8, 8), 12, g,
                        (5, 9), {(1, 1), (1, 2), (16, 16), (8, 3)}),
        build_cmd_ack(13, 4321, CMD_GOTO, ACK_WAIT_HAND),
        build_command(4321, CMD_GOTO, (5, 9), GOTO_FROM_START),
    ]
    frames = [encode_frame(p) for p in payloads]
    corrupt = bytearray(encode_frame(payloads[3]))
    corrupt[5] ^= 0xFF                      # one bad frame between frame 0 and 1
    stream = b"\x00garbage\xAA" + frames[0] + bytes(corrupt) + b"".join(frames[1:])

    parser = FrameParser()
    got = []
    for i in range(0, len(stream), 7):     # feed in small pieces like readyRead does
        got += parser.feed(stream[i:i + 7])
    assert got == payloads, (len(got), len(payloads))
    assert parser.crc_errors >= 1
    pkts = [decode_payload(p) for p in got]
    m = pkts[-3]
    assert m.target == (5, 9) and m.visited == {(1, 1), (1, 2), (16, 16), (8, 3)}, m
    assert pkts[-2] == CmdAck(13, 4321, CMD_GOTO, ACK_WAIT_HAND)
    assert pkts[-1] == Command(4321, CMD_GOTO, (5, 9), GOTO_FROM_START)
    old = decode_payload(MAP_STATE_V1.pack(MSG_MAP_STATE, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0,
                                           1, 1, 8, 8, 0, pack_walls(g)))
    assert old.visited is None and old.target is None
    asm = PathAssembler()
    full = [asm.add(p) for p in pkts if isinstance(p, PathChunk)]
    assert full[-1] == "F" * 150 + "RFL" * 30
    print("protocol self test OK:", [type(p).__name__ for p in pkts],
          "crc errors", parser.crc_errors)
