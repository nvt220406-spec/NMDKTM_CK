# protocol.py - giao thức nhị phân robot <-> ESP-NOW <-> gateway <-> USB <-> PC.
# Bản MicroPython của Mouse_MAKER_2026/telemetry_protocol.h. Bố cục byte GIỮ NGUYÊN
# (little-endian, không đệm) để hmi/protocol.py trên máy tính đọc được như cũ.
import struct

MSG_MAP_STATE = 0x01
MSG_PATH = 0x02
MSG_TELEMETRY = 0x03
MSG_LOG = 0x04
MSG_CMD_ACK = 0x05
MSG_GATEWAY = 0x10
MSG_COMMAND = 0x20

WALL_BYTES = 136
PATH_CHUNK = 220
LOG_MAX = 240
VISITED_BYTES = 32

MODE_IDLE = 0
MODE_EXPLORE = 1
MODE_DONE = 2
MODE_FAST_RUN = 3
MODE_TEST = 4
MODE_GOTO = 5

PHASE_IDLE = 0
PHASE_STRAIGHT = 1
PHASE_TURN = 2

FLAG_FAST_READY = 0x01
FLAG_SAVED_MAP = 0x02
FLAG_BACK_START = 0x04
FLAG_POSE_VALID = 0x08

CMD_GOTO = 1
CMD_STOP = 2
GOTO_FROM_START = 0x01

ACK_WAIT_HAND = 0
ACK_STARTED = 1
ACK_DONE = 2
ACK_CANCELLED = 3
ACK_ABORTED = 4
ACK_UNREACHABLE = 5
ACK_BUSY = 6
ACK_BAD_TARGET = 7
ACK_NO_POSE = 8
ACK_NO_MAP = 9
ACK_ALREADY_THERE = 10
ACK_STOPPED = 11
ACK_FAILED = 12

# Định dạng struct (khớp static_assert của bản C++ và hmi/protocol.py)
MAP_STATE_FMT = "<BHBBBB5hiiBBBBB136sBB32s"      # 200 byte
PATH_HEADER_FMT = "<BHHBBB"                      # 8 byte
TELEMETRY_FMT = "<BHBI5h5HhhhhB"                 # 37 byte
CMD_ACK_FMT = "<BHHBB"                           # 7 byte
COMMAND_FMT = "<BHBBBB"                          # 7 byte
GATEWAY_FMT = "<BB6sBIII"                        # 21 byte

MAP_STATE_SIZE = struct.calcsize(MAP_STATE_FMT)
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FMT)
PATH_HEADER_SIZE = struct.calcsize(PATH_HEADER_FMT)
CMD_ACK_SIZE = struct.calcsize(CMD_ACK_FMT)
COMMAND_SIZE = struct.calcsize(COMMAND_FMT)
assert MAP_STATE_SIZE == 200 and TELEMETRY_SIZE == 37 and PATH_HEADER_SIZE == 8
assert CMD_ACK_SIZE == 7 and COMMAND_SIZE == 7


def wall_code(v):
    """2-bit code của một giá trị maze[][]: 0 mở, 1 có tường, 2 chưa biết."""
    if v == 0:
        return 0
    if v == 4 or v == 5:
        return 2
    return 1


def wall_slots():
    """Chỉ số maze (i*33+j) của 544 vị trí tường theo đúng thứ tự tpPackWalls()."""
    out = []
    for r in range(17):
        for c in range(16):
            out.append((2 * r) * 33 + 2 * c + 1)
    for r in range(16):
        for c in range(17):
            out.append((2 * r + 1) * 33 + 2 * c)
    return out


def crc8(data, crc=0):
    """CRC-8/ATM (đa thức 0x07, init 0), dùng cho khung serial của gateway."""
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc
